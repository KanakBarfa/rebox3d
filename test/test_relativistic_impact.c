// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_sphere.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"

static const double c = 100.0;
static const float radius = 0.5f;

static r3WorldDef ImpactWorldDef( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = c;
	def.gravityModel = r3_gravityModelOff;
	def.enableSleep = false;
	return def;
}

static r3BodyId MakeImpactBody( r3WorldId world, r3Pos position, r3Vec3 velocity, float mass,
								bool bullet, r3ShapeId* shapeId )
{
	r3BodyDef def = r3DefaultBodyDef();
	def.type = r3_dynamicBody;
	def.position = position;
	def.isBullet = bullet;
	r3BodyId body = r3CreateBody( world, &def );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.enableCustomFiltering = true;
	r3Sphere sphere = { .radius = radius };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );
	r3Shape_SetFriction( shape, 0.0f );
	r3Shape_SetRestitution( shape, 1.0f );
	if ( shapeId != NULL )
	{
		*shapeId = shape;
	}
	r3MassData massData = r3Body_GetMassData( body );
	massData.mass = mass;
	r3Body_SetMassData( body, massData );
	r3Body_SetLinearVelocity( body, velocity );
	return body;
}

static r3Vec4d BoostAlongAxis( r3Vec4d p, int axis, double beta )
{
	double gamma = 1.0 / sqrt( 1.0 - beta * beta );
	double component = axis == 0 ? p.x : ( axis == 1 ? p.y : p.z );
	double boosted = gamma * ( component + beta * p.w );
	p.w = gamma * ( p.w + beta * component );
	if ( axis == 0 )
	{
		p.x = boosted;
	}
	else if ( axis == 1 )
	{
		p.y = boosted;
	}
	else
	{
		p.z = boosted;
	}
	return p;
}

static r3Vec3d OracleVelocity( r3Vec4d p )
{
	return (r3Vec3d){ c * p.x / p.w, c * p.y / p.w, c * p.z / p.w };
}

// Transform each center worldline, evaluating both at the same lab time.
// In the COM frame each center is at (xAtZero, 0, 0) at t*=0.
static r3Pos LabCenter( double xAtZero, double vxCOM, int axis, double beta, double labTime )
{
	double gamma = 1.0 / sqrt( 1.0 - beta * beta );
	if ( axis == 0 )
	{
		double properCoordinateTime =
			( labTime / gamma - beta * xAtZero / c ) / ( 1.0 + beta * vxCOM / c );
		double xCOM = xAtZero + vxCOM * properCoordinateTime;
		return (r3Pos){ gamma * ( xCOM + beta * c * properCoordinateTime ), 0.0, 0.0 };
	}

	double comTime = labTime / gamma;
	return (r3Pos){ xAtZero + vxCOM * comTime, beta * c * labTime, 0.0 };
}

static int CheckBodyImpact( r3BodyId body, r3Pos start, r3Vec3d incoming, r3Vec4d expected,
							double hitTime, double endTime, double incomingW, double initialMass )
{
	double outgoingMassRatio =
		sqrt( 1.0 - r3Dot3d( OracleVelocity( expected ), OracleVelocity( expected ) ) / ( c * c ) );
	r3Vec3d out = OracleVelocity( expected );
	r3Vec3d measured = r3ToVec3d( r3Body_GetLinearVelocity( body ) );
	ENSURE( r3Length3d( r3Sub3d( measured, out ) ) < 2e-6 * c );
	r3Vec3d p = r3ToVec3d( r3Body_GetMomentum( body ) );
	ENSURE( r3Length3d( r3Sub3d( p, (r3Vec3d){ expected.x, expected.y, expected.z } ) ) <
			3e-6 * expected.w );
	r3Pos position = r3Body_GetPosition( body );
	ENSURE_SMALL(
		(double)position.x - start.x - hitTime * incoming.x - ( endTime - hitTime ) * out.x, 5e-5 );
	ENSURE_SMALL(
		(double)position.y - start.y - hitTime * incoming.y - ( endTime - hitTime ) * out.y, 5e-5 );
	ENSURE_SMALL(
		(double)position.z - start.z - hitTime * incoming.z - ( endTime - hitTime ) * out.z, 5e-5 );
	double properTime =
		hitTime * initialMass * c / incomingW + ( endTime - hitTime ) * outgoingMassRatio;
	ENSURE_SMALL( r3Body_GetProperTime( body ) - properTime, 3e-7 );
	return 0;
}

static int HeadOnWorldImpactTest( void )
{
	const struct
	{
		double massA, massB, comMomentum, boost;
		int boostAxis, subSteps;
		bool bullet, contracted;
	} cases[] = {
		{ 1.0, 1.0, 75.0, 0.0, 0, 1, false, true },
		{ 1.0, 3.0, 95.0, 0.0, 0, 4, false, true },
		{ 1.0, 3.0, 95.0, 0.55, 0, 3, true, true },
		{ 1.0, 1.0, 75.0, 0.65, 1, 4, false, true },
		{ 1.0, 1.0, 99.0 / sqrt( 1.0 - 0.99 * 0.99 ), 0.0, 0, 1, true, true },
		{ 1.0, 1.0, 75.0, 0.0, 0, 1, false, false },
		{ 1.0, 3.0, 0.5, 0.0, 0, 1, false, true },
	};

	for ( int i = 0; i < ARRAY_COUNT( cases ); ++i )
	{
		double ma = cases[i].massA, mb = cases[i].massB;
		double pc = cases[i].comMomentum;
		double wa = hypot( ma * c, pc ), wb = hypot( mb * c, pc );
		double boost = cases[i].boost;
		int axis = cases[i].boostAxis;
		r3Vec4d incomingA = BoostAlongAxis( (r3Vec4d){ pc, 0.0, 0.0, wa }, axis, boost );
		r3Vec4d incomingB = BoostAlongAxis( (r3Vec4d){ -pc, 0.0, 0.0, wb }, axis, boost );
		r3Vec4d expectedA = BoostAlongAxis( (r3Vec4d){ -pc, 0.0, 0.0, wa }, axis, boost );
		r3Vec4d expectedB = BoostAlongAxis( (r3Vec4d){ pc, 0.0, 0.0, wb }, axis, boost );
		r3Vec3d va = OracleVelocity( incomingA ), vb = OracleVelocity( incomingB );
		double halfA = radius * ma * c / wa, halfB = radius * mb * c / wb;
		r3Pos startA = LabCenter( -halfA, c * pc / wa, axis, boost, -0.125 );
		r3Pos startB = LabCenter( halfB, -c * pc / wb, axis, boost, -0.125 );
		// Along the x-axis, the normal is x for collinear velocities and for the
		// mirror-symmetric equal-mass transverse boost. Evaluate the x supports.
		double width = radius * ( sqrt( 1.0 - ( va.x / c ) * ( va.x / c ) ) +
								  sqrt( 1.0 - ( vb.x / c ) * ( vb.x / c ) ) );
		if ( !cases[i].contracted )
		{
			width = 2.0 * radius;
		}
		double impact = ( (double)startB.x - (double)startA.x - width ) / ( va.x - vb.x );
		ENSURE( 0.0 < impact && impact < 0.25 );
		if ( axis == 1 )
		{
			// The common-lab-time transverse run has a different contact time,
			// even though the reflected momenta here agree after transforming.
			ENSURE( fabs( impact - 0.125 ) > 1e-4 );
		}

		r3WorldDef def = ImpactWorldDef();
		def.contractShapes = cases[i].contracted;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId a =
			MakeImpactBody( world, startA, r3Vec3From3d( va ), (float)ma, cases[i].bullet, NULL );
		r3BodyId b =
			MakeImpactBody( world, startB, r3Vec3From3d( vb ), (float)mb, cases[i].bullet, NULL );
		double beforeEnergy = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
		r3Vec3 beforeMomentum = r3Add( r3Body_GetMomentum( a ), r3Body_GetMomentum( b ) );
		r3World_Step( world, 0.25f, cases[i].subSteps );
		ENSURE( CheckBodyImpact( a, startA, va, expectedA, impact, 0.25, incomingA.w, ma ) == 0 );
		ENSURE( CheckBodyImpact( b, startB, vb, expectedB, impact, 0.25, incomingB.w, mb ) == 0 );
		double afterEnergy = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
		r3Vec3 afterMomentum = r3Add( r3Body_GetMomentum( a ), r3Body_GetMomentum( b ) );
		ENSURE_SMALL( afterEnergy / beforeEnergy - 1.0, 2e-12 );
		ENSURE( r3Length( r3Sub( afterMomentum, beforeMomentum ) ) < 2e-7 * beforeEnergy / c );
		r3DestroyWorld( world );
	}
	return 0;
}

static int ObliqueWorldImpactTest( void )
{
	const double speed = 80.0;
	const double gamma = 1.0 / sqrt( 1.0 - speed * speed / ( c * c ) );
	const double y = 0.4, z = 0.3;
	// Identical aligned ellipsoids have a Minkowski difference with twice
	// their radii. Use its implicit surface to compute both TOI and normal.
	double longitudinal = 2.0 * radius / gamma;
	double transverse = 2.0 * radius;
	double x = longitudinal * sqrt( 1.0 - ( y * y + z * z ) / ( transverse * transverse ) );
	r3Vec3d gradient = { x / ( longitudinal * longitudinal ), y / ( transverse * transverse ),
						 z / ( transverse * transverse ) };
	r3Vec3d n = r3Scale3d( 1.0 / r3Length3d( gradient ), gradient );
	r3Vec3d va = { speed, 0.0, 0.0 };
	const float restitutions[] = { 1.0f, 0.35f, 0.0f };
	for ( int i = 0; i < ARRAY_COUNT( restitutions ); ++i )
	{
		double r = restitutions[i];
		// Equal masses split the heat symmetrically so both COM energies stay
		// fixed, while their invariant masses grow as normal momentum is lost.
		r3Vec3d reflected = r3Sub3d( va, r3Scale3d( ( 1.0 + r ) * speed * n.x, n ) );
		r3Vec4d expected = { gamma * reflected.x, gamma * reflected.y, gamma * reflected.z,
							 gamma * c };
		double heat =
			( gamma * sqrt( 1.0 - r3Dot3d( reflected, reflected ) / ( c * c ) ) - 1.0 ) * c * c;

		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3Pos startA = { -3.0, 0.0, 0.0 }, startB = { 3.0, y, z };
		r3ShapeId shapeA, shapeB;
		r3BodyId a =
			MakeImpactBody( world, startA, (r3Vec3){ speed, 0.0f, 0.0f }, 1.0f, true, &shapeA );
		r3BodyId b =
			MakeImpactBody( world, startB, (r3Vec3){ -speed, 0.0f, 0.0f }, 1.0f, false, &shapeB );
		r3Shape_SetRestitution( shapeA, restitutions[i] );
		r3Shape_SetRestitution( shapeB, restitutions[i] );
		r3World_Step( world, 0.125f, 3 );
		double hit = ( 6.0 - x ) / ( 2.0 * speed );
		ENSURE( CheckBodyImpact( a, startA, va, expected, hit, 0.125, gamma * c, 1.0 ) == 0 );
		expected.x = -expected.x;
		expected.y = -expected.y;
		expected.z = -expected.z;
		ENSURE( CheckBodyImpact( b, startB, r3Scale3d( -1.0, va ), expected, hit, 0.125, gamma * c,
								 1.0 ) == 0 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( a ) - heat, 1e-3 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( b ) - heat, 1e-3 );
		ENSURE_SMALL( ( r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b ) ) /
							  ( 2.0 * gamma * c * c ) -
						  1.0,
					  2e-12 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int ScalarBoostedObliqueTest( void )
{
	const double ma = 1.0, mb = 3.0;
	r3Vec4d coA = { 55.0, 40.0, -25.0,
					sqrt( 55.0 * 55.0 + 40.0 * 40.0 + 25.0 * 25.0 + ( ma * c ) * ( ma * c ) ) };
	r3Vec4d coB = { -coA.x, -coA.y, -coA.z,
					sqrt( 55.0 * 55.0 + 40.0 * 40.0 + 25.0 * 25.0 + ( mb * c ) * ( mb * c ) ) };
	const double boosts[] = { 0.0, -0.72, sqrt( 1.0 - 1.0 / ( 24000.0 * 24000.0 ) ) };
	const double restitutions[] = { 1.0, 0.35 };
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double boost = boosts[i];
		r3Vec3d normal = { 0.6, 0.8, 0.0 };
		r3Vec4d labTransfer =
			BoostAlongAxis( (r3Vec4d){ normal.x, normal.y, normal.z, 0.0 }, 0, boost );
		r3Vec3d labNormal = { labTransfer.x, labTransfer.y, labTransfer.z };
		labNormal = r3Scale3d( 1.0 / r3Length3d( labNormal ), labNormal );
		for ( int j = 0; j < ARRAY_COUNT( restitutions ); ++j )
		{
			double restitution = restitutions[j];
			r3Vec4d a = BoostAlongAxis( coA, 0, boost );
			r3Vec4d b = BoostAlongAxis( coB, 0, boost );
			double normalMomentum = normal.x * coA.x + normal.y * coA.y;
			double px = coA.x - ( 1.0 + restitution ) * normalMomentum * normal.x;
			double py = coA.y - ( 1.0 + restitution ) * normalMomentum * normal.y;
			double pz = coA.z;
			double pSquared = px * px + py * py + pz * pz;
			double coldA = sqrt( pSquared + ma * ma * c * c );
			double coldB = sqrt( pSquared + mb * mb * c * c );
			double share = ( coA.w + coB.w - coldA - coldB ) / 2.0;
			double hotA = coldA + share, hotB = coldB + share;
			r3Vec4d expectedA = BoostAlongAxis( (r3Vec4d){ px, py, pz, hotA }, 0, boost );
			r3Vec4d expectedB = BoostAlongAxis( (r3Vec4d){ -px, -py, -pz, hotB }, 0, boost );
			double incomingW = a.w + b.w;
			double heat[2];
			ENSURE( r3ResolveRelativisticSphereImpact( &a, ma, &b, mb, c, labNormal, restitution,
													   heat ) );
			ENSURE_SMALL( heat[0] - c * ( sqrt( hotA * hotA - pSquared ) - ma * c ), 2e-8 );
			ENSURE_SMALL( heat[1] - c * ( sqrt( hotB * hotB - pSquared ) - mb * c ), 2e-8 );
			if ( restitution == 1.0 )
			{
				ENSURE( heat[0] == 0.0 && heat[1] == 0.0 );
			}
			ENSURE_SMALL( ( a.w + b.w ) / incomingW - 1.0, 2e-12 );
			ENSURE_SMALL( a.x - expectedA.x, expectedA.w * 2e-12 );
			ENSURE_SMALL( b.x - expectedB.x, expectedB.w * 2e-12 );
			ENSURE_SMALL( a.y - expectedA.y, 2e-10 );
			ENSURE_SMALL( b.y - expectedB.y, 2e-10 );
			ENSURE( a.z == expectedA.z && b.z == expectedB.z );
			double hotMassA = ma + heat[0] / ( c * c );
			double hotMassB = mb + heat[1] / ( c * c );
			ENSURE( !r3ResolveRelativisticSphereImpact( &a, hotMassA, &b, hotMassB, c, labNormal,
														restitution, heat ) );
		}
	}
	return 0;
}

static bool RejectSpherePair( r3ShapeId a, r3ShapeId b, void* context )
{
	MAYBE_UNUSED( a );
	MAYBE_UNUSED( b );
	MAYBE_UNUSED( context );
	return false;
}

static int GrazingAndFilteredImpactTest( void )
{
	// An exact tangency and the nearest representable transverse miss must both
	// leave the canonical momentum untouched. The other cases disable collision
	// using the normal world switches and filters.
	const float offsets[] = { 1.0f, nextafterf( 1.0f, 2.0f ), 0.0f, 0.0f, 0.0f };
	for ( int i = 0; i < ARRAY_COUNT( offsets ); ++i )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeId shapeA;
		r3BodyId a = MakeImpactBody( world, (r3Pos){ -4.0, 0.0, 0.0 },
									 (r3Vec3){ 99.0f, 0.0f, 0.0f }, 1.0f, true, &shapeA );
		r3BodyId b = MakeImpactBody( world, (r3Pos){ 4.0, offsets[i], 0.0 },
									 (r3Vec3){ -99.0f, 0.0f, 0.0f }, 1.0f, true, NULL );
		if ( i == 2 )
		{
			r3World_EnableContinuous( world, false );
		}
		else if ( i == 3 )
		{
			r3Filter filter = r3Shape_GetFilter( shapeA );
			filter.maskBits = 0;
			r3Shape_SetFilter( shapeA, filter, true );
		}
		else if ( i == 4 )
		{
			r3World_SetCustomFilterCallback( world, RejectSpherePair, NULL );
		}

		double initialEnergy = r3Body_GetTotalEnergy( a );
		r3Vec3 p = r3Body_GetMomentum( a );
		r3World_Step( world, 0.125f, 1 );
		ENSURE( r3Body_GetTotalEnergy( a ) == initialEnergy );
		ENSURE( r3LengthSquared( r3Sub( r3Body_GetMomentum( a ), p ) ) == 0.0f );
		ENSURE( r3LengthSquared( r3Add( r3Body_GetMomentum( b ), p ) ) == 0.0f );
		ENSURE_SMALL( r3Body_GetPosition( a ).x - ( -4.0 + 0.125 * 99.0 ), 2e-6 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int TouchingImpactTest( void )
{
	for ( int continuous = 0; continuous <= 1; ++continuous )
	{
		r3WorldDef def = ImpactWorldDef();
		def.contractShapes = false;
		def.enableContinuous = continuous != 0;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeId shapeA, shapeB;
		r3BodyId a =
			MakeImpactBody( world, (r3Pos){ -0.5, 0.0, 0.0 }, r3Vec3_zero, 1.0f, false, &shapeA );
		r3BodyId b =
			MakeImpactBody( world, (r3Pos){ 0.5, 0.0, 0.0 }, r3Vec3_zero, 1.0f, false, &shapeB );
		// Start with a cached classical contact and migrate the pair to the
		// scalar drift by changing the materials without moving either body.
		r3World_SetEnergyAccounting( world, false );
		r3Shape_SetRestitution( shapeA, 0.0f );
		r3Shape_SetRestitution( shapeB, 0.0f );
		r3World_Step( world, 0.0f, 1 );
		r3ContactData data;
		ENSURE( r3Body_GetContactData( a, &data, 1 ) == 1 );
		r3World_SetEnergyAccounting( world, true );
		r3Shape_SetRestitution( shapeA, 1.0f );
		r3Shape_SetRestitution( shapeB, 1.0f );
		r3Body_SetLinearVelocity( a, (r3Vec3){ 30.0f, 0.0f, 0.0f } );
		r3Body_SetLinearVelocity( b, (r3Vec3){ -30.0f, 0.0f, 0.0f } );
		r3World_Step( world, 0.125f, 2 );
		ENSURE( r3Body_GetLinearVelocity( a ).x == -30.0f );
		ENSURE( r3Body_GetLinearVelocity( b ).x == 30.0f );
		ENSURE( r3Body_GetContactData( a, &data, 1 ) == 0 );
		ENSURE_SMALL( r3Body_GetPosition( a ).x - ( -0.5 - 0.125 * 30.0 ), 1e-6 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int CappedSphereImpactTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.maximumLinearSpeed = 60.0f;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId a = MakeImpactBody( world, (r3Pos){ -3.0, 0.0, 0.0 }, (r3Vec3){ 50.0f, 0.0f, 0.0f },
								 10.0f, false, NULL );
	r3BodyId b = MakeImpactBody( world, r3Pos_zero, r3Vec3_zero, 1.0f, false, NULL );
	double before = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
	r3World_Step( world, 0.125f, 1 );
	ENSURE_SMALL( r3Body_GetSpeed( b ) - 60.0, 1e-12 );
	ENSURE( r3Body_GetSpeed( a ) < 50.0 );
	double loss = before - ( r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b ) );
	r3EnergyBudget budget = r3World_GetEnergyBudget( world );
	ENSURE( loss > 0.0 );
	ENSURE_SMALL( budget.speedCapLoss - loss, 1e-9 );
	ENSURE( budget.heatAdded == 0.0 );
	r3DestroyWorld( world );
	return 0;
}

static int EnergyAuditHeatTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3ShapeId shape;
	r3BodyId a =
		MakeImpactBody( world, (r3Pos){ -3, 0, 0 }, (r3Vec3){ 40, 0, 0 }, 1.0f, false, &shape );
	r3Shape_SetRestitution( shape, 0.25f );
	r3BodyId b =
		MakeImpactBody( world, (r3Pos){ 3, 0, 0 }, (r3Vec3){ -40, 0, 0 }, 1.0f, false, &shape );
	r3Shape_SetRestitution( shape, 0.25f );
	r3World_Step( world, 0.125f, 2 );
	r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
	ENSURE( audit.valid && audit.heatAdded > 1.0 );
	ENSURE_SMALL( audit.heatAdded - r3Body_GetInternalEnergy( a ) - r3Body_GetInternalEnergy( b ),
				  1e-10 );
	ENSURE_SMALL( audit.energyChange, 1e-9 );
	ENSURE_SMALL( audit.unresolvedEnergy, 1e-9 );
	ENSURE_SMALL( audit.after.momentum[0] - audit.before.momentum[0], 1e-10 );
	r3DestroyWorld( world );
	return 0;
}

static int SleepingImpactTargetTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableSleep = true;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId a = MakeImpactBody( world, (r3Pos){ -5.0, 0.0, 0.0 }, (r3Vec3){ 80.0f, 0.0f, 0.0f },
								 1.0f, true, NULL );
	r3BodyId b = MakeImpactBody( world, r3Pos_zero, r3Vec3_zero, 1.0f, false, NULL );
	r3BodyId miss =
		MakeImpactBody( world, (r3Pos){ 0.0, 1.01, 0.0 }, r3Vec3_zero, 1.0f, false, NULL );
	r3Body_SetAwake( b, false );
	r3Body_SetAwake( miss, false );
	ENSURE( !r3Body_IsAwake( b ) && !r3Body_IsAwake( miss ) );
	r3World_Step( world, 0.125f, 1 );
	ENSURE( r3Body_IsAwake( b ) && !r3Body_IsAwake( miss ) );
	ENSURE_SMALL( r3Body_GetSpeed( a ), 1e-10 );
	ENSURE( r3Body_GetLinearVelocity( b ).x == 80.0f );
	double hitTime = ( 5.0 - radius * ( 0.6 + 1.0 ) ) / 80.0;
	ENSURE_SMALL( r3Body_GetProperTime( b ) - ( hitTime + ( 0.125 - hitTime ) * 0.6 ), 1e-10 );
	ENSURE_SMALL( r3Body_GetProperTime( miss ) - 0.125, 1e-10 );
	r3DestroyWorld( world );
	return 0;
}

static int SequentialSphereImpactTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.workerCount = 4;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId a = MakeImpactBody( world, (r3Pos){ -4.0, 0.0, 0.0 }, (r3Vec3){ 80.0f, 0.0f, 0.0f },
								 1.0f, true, NULL );
	r3BodyId b = MakeImpactBody( world, r3Pos_zero, r3Vec3_zero, 1.0f, false, NULL );
	r3BodyId target =
		MakeImpactBody( world, (r3Pos){ 3.0, 0.0, 0.0 }, r3Vec3_zero, 1.0f, false, NULL );
	r3World_Step( world, 0.125f, 1 );
	ENSURE_SMALL( r3Body_GetSpeed( a ), 1e-10 );
	ENSURE_SMALL( r3Body_GetSpeed( b ), 1e-10 );
	ENSURE( r3Body_GetLinearVelocity( target ).x == 80.0f );
	ENSURE_SMALL( r3Body_GetPosition( a ).x + 0.8, 1e-6 );
	ENSURE_SMALL( r3Body_GetPosition( b ).x - 2.2, 1e-6 );
	ENSURE_SMALL( r3Body_GetPosition( target ).x - 7.6, 1e-6 );
	r3DestroyWorld( world );
	return 0;
}

static int TranslatedStepBoundaryImpactTest( void )
{
	const double origins[] = { 0.0, 512.0 };
	for ( int i = 0; i < ARRAY_COUNT( origins ); ++i )
	{
		// End the first step 1e-6 short of contact. At x = 512 the single-precision
		// position rounds to a small overlap, but the next step must still bounce.
		double x = origins[i];
		r3WorldDef def = ImpactWorldDef();
		def.enableSleep = true;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId a = MakeImpactBody( world, (r3Pos){ x, 0.0, 0.0 }, (r3Vec3){ 80.0f, 0.0f, 0.0f },
									 1.0f, false, NULL );
		r3BodyId b =
			MakeImpactBody( world, (r3Pos){ x + 2.0, 0.0, 0.0 }, r3Vec3_zero, 1.0f, false, NULL );
		r3Body_SetAwake( b, false );
		r3World_Step( world, ( 2.0f - 0.800001f ) / 80.0f, 1 );
		ENSURE( r3Body_GetLinearVelocity( a ).x == 80.0f );
		ENSURE( !r3Body_IsAwake( b ) );

		r3World_Step( world, 0.0625f, 1 );
		ENSURE( r3Body_IsAwake( b ) );
		ENSURE_SMALL( r3Body_GetSpeed( a ), 1e-10 );
		ENSURE( r3Body_GetLinearVelocity( b ).x == 80.0f );
		ENSURE_SMALL( r3Body_GetPosition( b ).x - x - 7.0, 1e-4 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int OffsetSphereMassCenterTest( void )
{
	for ( int shiftMassCenter = 0; shiftMassCenter <= 1; ++shiftMassCenter )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.67f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		// These parameters reproduce a one-ULP difference in the automatic COM.
		r3Sphere sphere = { .center = { 0.037f, 0.0f, 0.0f }, .radius = radius };
		r3BodyId bodies[2];
		for ( int i = 0; i < ARRAY_COUNT( bodies ); ++i )
		{
			bodyDef.position.x = i == 0 ? -5.0 : 5.0;
			bodies[i] = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( bodies[i], &shapeDef, &sphere );
			if ( shiftMassCenter )
			{
				r3MassData mass = r3Body_GetMassData( bodies[i] );
				mass.center.x += 0.01f;
				r3Body_SetMassData( bodies[i], mass );
			}
			r3Body_SetLinearVelocity( bodies[i], (r3Vec3){ i == 0 ? 80.0f : -80.0f, 0.0f, 0.0f } );
		}
		r3World_Step( world, 0.125f, 1 );
		// Identical COM offsets on both bodies shift both surfaces equally.
		// Their separation at impact is still .6 and their speeds exchange.
		ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[0] ).x + 80.0, 1e-5 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[1] ).x - 80.0, 1e-5 );
		ENSURE_SMALL( r3Body_GetPosition( bodies[0] ).x + 5.6, 2e-5 );
		ENSURE_SMALL( r3Body_GetPosition( bodies[1] ).x - 5.6, 2e-5 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int AcceleratedImpactConvergenceTest( void )
{
	const double speed = 25.0, force = 75.0, hitTime = 0.317;
	double p0 = speed / sqrt( 1.0 - speed * speed / ( c * c ) );
	double hitP = p0 + force * hitTime;
	double g0 = hypot( 1.0, p0 / c );
	double hitGamma = hypot( 1.0, hitP / c );
	double halfSeparation = radius / hitGamma + c * c / force * ( hitGamma - g0 );
	double previousError = 1.0;
	printf( "  accelerated impact time errors (s):" );
	for ( int level = 0; level < 4; ++level )
	{
		int steps = 8 << level;
		float dt = 0.5f / steps;
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId a = MakeImpactBody( world, (r3Pos){ -halfSeparation, 0.0, 0.0 },
									 (r3Vec3){ speed, 0.0f, 0.0f }, 1.0f, false, NULL );
		r3BodyId b = MakeImpactBody( world, (r3Pos){ halfSeparation, 0.0, 0.0 },
									 (r3Vec3){ -speed, 0.0f, 0.0f }, 1.0f, false, NULL );
		double measuredHitTime = 0.0;
		for ( int i = 0; i < steps; ++i )
		{
			double before = r3Body_GetPosition( a ).x;
			r3Body_ApplyForceToCenter( a, (r3Vec3){ force, 0.0f, 0.0f }, true );
			r3Body_ApplyForceToCenter( b, (r3Vec3){ -force, 0.0f, 0.0f }, true );
			r3World_Step( world, dt, 1 );
			if ( measuredHitTime == 0.0 && r3Body_GetMomentum( a ).x < 0.0f )
			{
				double p = p0 + force * ( i + 1 ) * dt;
				double driftSpeed = c * p / hypot( c, p );
				double dx = r3Body_GetPosition( a ).x - before;
				// dx = v * t_in - v * (dt - t_in) for the reflected drift.
				measuredHitTime = (double)i * dt + 0.5 * ( dt + dx / driftSpeed );
			}
		}
		// The exact force reverses the incoming COM momentum at t_hit, so
		// p_final = -p0 + F(t_final - 2t_hit) for the continuously forced model.
		double finalMomentum = r3Body_GetMomentum( a ).x;
		double inferredTimeFromMomentum = 0.5 * ( 0.5 - ( finalMomentum + p0 ) / force );
		ENSURE( finalMomentum < 0.0 );
		// The kick uses a discrete momentum at impact, so this inference also
		// measures substep quantization of the force. Use a first-order bound.
		ENSURE( fabs( inferredTimeFromMomentum - hitTime ) < dt );
		ENSURE( measuredHitTime > 0.0 );
		double error = fabs( measuredHitTime - hitTime );
		printf( " %.6g", error );
		ENSURE( error < dt );
		ENSURE( error < 0.7 * previousError );
		previousError = error;
		r3DestroyWorld( world );
	}
	printf( "\n" );
	return 0;
}

static int InelasticWorldImpactTest( void )
{
	const struct
	{
		float restitution;
		double boost;
		double initialHeatA;
		double initialHeatB;
	} cases[] = {
		{ 0.0f, 0.0, 0.0, 0.0 },   { 0.0f, 0.55, 0.0, 0.0 },		{ 0.35f, 0.0, 0.0, 0.0 },
		{ 0.35f, 0.55, 0.0, 0.0 }, { 0.35f, -0.55, 3200.0, 500.0 },
	};

	for ( int i = 0; i < ARRAY_COUNT( cases ); ++i )
	{
		const double dryA = 1.0, dryB = 3.0, p = 95.0;
		double preHeatA = cases[i].initialHeatA, preHeatB = cases[i].initialHeatB;
		double mA = dryA + preHeatA / ( c * c ), mB = dryB + preHeatB / ( c * c );
		double beta = cases[i].boost;
		double wA = hypot( p, mA * c ), wB = hypot( p, mB * c );
		r3Vec4d inA = BoostAlongAxis( (r3Vec4d){ p, 0.0, 0.0, wA }, 0, beta );
		r3Vec4d inB = BoostAlongAxis( (r3Vec4d){ -p, 0.0, 0.0, wB }, 0, beta );
		r3Vec3d velA = OracleVelocity( inA ), velB = OracleVelocity( inB );

		// Independent oracle in the COM frame. Split the energy available after
		// reserving the two cold outgoing mass shells, then boost the hot momenta.
		double outgoingP = cases[i].restitution * p;
		double coldW_A = hypot( outgoingP, mA * c ), coldW_B = hypot( outgoingP, mB * c );
		double share = 0.5 * ( wA + wB - coldW_A - coldW_B );
		double hotW_A = coldW_A + share, hotW_B = coldW_B + share;
		double hotA = sqrt( hotW_A * hotW_A - outgoingP * outgoingP ) / c;
		double hotB = sqrt( hotW_B * hotW_B - outgoingP * outgoingP ) / c;
		r3Vec4d outA = BoostAlongAxis( (r3Vec4d){ -outgoingP, 0.0, 0.0, hotW_A }, 0, beta );
		r3Vec4d outB = BoostAlongAxis( (r3Vec4d){ outgoingP, 0.0, 0.0, hotW_B }, 0, beta );

		r3Pos startA = LabCenter( -radius * mA * c / wA, c * p / wA, 0, beta, -0.125 );
		r3Pos startB = LabCenter( radius * mB * c / wB, -c * p / wB, 0, beta, -0.125 );
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeId shapeA, shapeB;
		r3BodyId a = MakeImpactBody( world, startA, r3Vec3From3d( velA ), dryA, false, &shapeA );
		r3BodyId b = MakeImpactBody( world, startB, r3Vec3From3d( velB ), dryB, false, &shapeB );
		r3Shape_SetRestitution( shapeA, cases[i].restitution );
		r3Shape_SetRestitution( shapeB, cases[i].restitution );
		r3Body_SetInternalEnergy( a, preHeatA );
		r3Body_SetInternalEnergy( b, preHeatB );
		double energy = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
		double momentum = (double)r3Body_GetMomentum( a ).x + r3Body_GetMomentum( b ).x;
		r3World_Step( world, 0.25f, 3 );
		double heatA = r3Body_GetInternalEnergy( a );
		double heatB = r3Body_GetInternalEnergy( b );
		ENSURE_SMALL( ( heatA - preHeatA ) / ( c * c ) - ( hotA - mA ), 2e-7 );
		ENSURE_SMALL( ( heatB - preHeatB ) / ( c * c ) - ( hotB - mB ), 2e-7 );
		ENSURE( heatA > preHeatA && heatB > preHeatB );
		ENSURE_SMALL( r3Body_GetRestMass( a ) - hotA, 4e-7 );
		ENSURE_SMALL( r3Body_GetRestMass( b ) - hotB, 4e-7 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( a ).x - c * outA.x / outA.w, 1e-5 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( b ).x - c * outB.x / outB.w, 1e-5 );
		ENSURE_SMALL( r3Body_GetProperTime( a ) - 0.125 * c * ( mA / inA.w + hotA / outA.w ),
					  2e-7 );
		ENSURE_SMALL( r3Body_GetProperTime( b ) - 0.125 * c * ( mB / inB.w + hotB / outB.w ),
					  2e-7 );
		double resultEnergy = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
		double resultMomentum = (double)r3Body_GetMomentum( a ).x + r3Body_GetMomentum( b ).x;
		ENSURE_SMALL( resultEnergy / energy - 1.0, 2e-12 );
		ENSURE_SMALL( resultMomentum - momentum, 2e-7 * energy / c );

		r3EnergyBudget budget = r3World_GetEnergyBudget( world );
		ENSURE_SMALL( budget.heatAdded - ( ( heatA - preHeatA ) + ( heatB - preHeatB ) ), 1e-10 );
		ENSURE( budget.externalWork == 0.0 && budget.dampingLoss == 0.0 &&
				budget.speedCapLoss == 0.0 );
		if ( outgoingP == 0.0 )
		{
			ENSURE_SMALL( r3Body_GetLinearVelocity( a ).x - beta * c, 1e-5 );
			ENSURE_SMALL( r3Body_GetLinearVelocity( b ).x - beta * c, 1e-5 );
			ENSURE_SMALL( r3Body_GetRestMass( a ) + r3Body_GetRestMass( b ) - ( wA + wB ) / c,
						  6e-7 );
		}

		// Fully inelastic spheres can remain overlapped as they drift together.
		// Neither such an overlap nor a separating partial impact generates more heat.
		r3World_Step( world, 0.125f, 2 );
		ENSURE( r3Body_GetInternalEnergy( a ) == heatA && r3Body_GetInternalEnergy( b ) == heatB );
		ENSURE( r3World_GetEnergyBudget( world ).heatAdded == 0.0 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int UnheatedInelasticSweepTest( void )
{
	// Equal masses. Body B starts at rest, so the incoming COM boost is known.
	double incomingP = 40.0 / sqrt( 1.0 - 0.4 * 0.4 );
	double beta = incomingP / ( hypot( incomingP, c ) + c );
	double outgoingP = 0.5 * beta * c / sqrt( 1.0 - beta * beta );
	double outgoingW = hypot( outgoingP, c );
	for ( int trial = 0; trial < 4; ++trial )
	{
		bool wall = trial == 3;
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = false;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef body = r3DefaultBodyDef();
		body.type = r3_dynamicBody;
		body.position.x = -4.0;
		body.linearVelocity.x = 40.0f;
		body.isBullet = trial == 1;
		r3BodyId a = r3CreateBody( world, &body );
		body.position.x = 0.0;
		body.linearVelocity.x = 0.0f;
		body.isBullet = false;
		body.type = wall ? r3_staticBody : r3_dynamicBody;
		r3BodyId b = r3CreateBody( world, &body );
		r3ShapeDef shape = r3DefaultShapeDef();
		shape.enableHitEvents = true;
		shape.baseMaterial.friction = 0.0f;
		shape.baseMaterial.restitution = 0.5f;
		if ( trial == 2 )
		{
			r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
			r3CreateHullShape( a, &shape, &cube.base );
			r3CreateHullShape( b, &shape, &cube.base );
		}
		else
		{
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( a, &shape, &sphere );
			r3CreateSphereShape( b, &shape, &sphere );
		}
		r3Body_SetMassData( a, (r3MassData){ .mass = 1.0f } );
		if ( !wall )
		{
			r3Body_SetMassData( b, (r3MassData){ .mass = 1.0f } );
		}
		r3World_Step( world, 0.2f, 4 );
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 1 && events.hitEvents[0].hasImpactTime );
		double expectedA = wall ? -0.5 * incomingP : BoostAlongAxis( (r3Vec4d){ -outgoingP, 0, 0, outgoingW }, 0, beta ).x;
		double expectedB = wall ? 0.0 : BoostAlongAxis( (r3Vec4d){ outgoingP, 0, 0, outgoingW }, 0, beta ).x;
		ENSURE_SMALL( r3Body_GetMomentum( a ).x - expectedA, 1e-5 );
		ENSURE_SMALL( r3Body_GetMomentum( b ).x - expectedB, 1e-5 );
		ENSURE( r3Body_GetPosition( a ).x < r3Body_GetPosition( b ).x );
		ENSURE( r3Body_GetInternalEnergy( a ) == 0.0 && r3Body_GetInternalEnergy( b ) == 0.0 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int RotatingBulletFallbackTest( void )
{
	for ( int strict = 0; strict <= 1; ++strict )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.gravity = r3Vec3_zero;
		def.relativityFallbackPolicy = strict ? r3_relativityFallbackStrict : r3_relativityFallbackCompatibility;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef body = r3DefaultBodyDef();
		body.position = (r3Pos){ 1.41421356, 1.41421356, 0.0 };
		r3ShapeDef shape = r3DefaultShapeDef();
		r3Sphere obstacle = { .radius = 0.25f };
		r3ShapeId target = r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &obstacle );
		body.type = r3_dynamicBody;
		body.position = (r3Pos){ 0 };
		body.angularVelocity.z = 7.853982f;
		body.allowFastRotation = true;
		body.isBullet = true;
		r3BodyId rotor = r3CreateBody( world, &body );
		r3Capsule capsule = { { -2.0f, 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f }, 0.125f };
		r3ShapeId blade = r3CreateCapsuleShape( rotor, &shape, &capsule );
		r3World_Step( world, 0.2f, 1 );
		r3RelativityFallbackEntry entry = r3World_GetRelativityFallbackReport( world ).entries[r3_fallbackContinuousPoseClamp];
		ENSURE( entry.classicalCount == 1 - strict && entry.skippedCount == strict );
		ENSURE( R3_ID_EQUALS( entry.shapeIdA, target ) || R3_ID_EQUALS( entry.shapeIdB, target ) );
		ENSURE( R3_ID_EQUALS( entry.shapeIdA, blade ) || R3_ID_EQUALS( entry.shapeIdB, blade ) );
		r3Vec3 direction = r3RotateVector( r3Body_GetRotation( rotor ), r3Vec3_axisX );
		ENSURE( strict ? direction.y > direction.x : direction.y < direction.x );
		r3DestroyWorld( world );
	}
	return 0;
}

static int ContractedRotatingBulletClearanceTest( void )
{
	for ( int strict = 0; strict <= 1; ++strict )
	{
		r3WorldDef def = ImpactWorldDef();
		def.speedOfLight = 10.0;
		def.relativityFallbackPolicy = strict ? r3_relativityFallbackStrict : r3_relativityFallbackCompatibility;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef body = r3DefaultBodyDef();
		body.position.x = 1.6;
		r3BoxHull wall = r3MakeBoxHull( 0.1f, 10.0f, 10.0f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		r3CreateHullShape( r3CreateBody( world, &body ), &shapeDef, &wall.base );
		body.type = r3_dynamicBody;
		body.position.x = 0.0;
		body.linearVelocity.x = 8.0f;
		body.angularVelocity.x = 10.0f;
		body.isBullet = true;
		r3BodyId mover = r3CreateBody( world, &body );
		r3BoxHull box = r3MakeBoxHull( 1.0f, 0.2f, 0.15f );
		r3CreateHullShape( mover, &shapeDef, &box.base );
		r3World_Step( world, 0.1f, 1 );
		ENSURE_SMALL( r3Body_GetPosition( mover ).x - 0.8, 1e-6 );
		ENSURE( r3Body_ComputeAABB( mover ).upperBound.x < 1.5f );
		r3RelativityFallbackEntry entry = r3World_GetRelativityFallbackReport( world ).entries[r3_fallbackContinuousPoseClamp];
		ENSURE( entry.classicalCount == 0 && entry.skippedCount == 0 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int DormantKinematicWallSweepTest( void )
{
	r3Vec3 awakeVelocity = r3Vec3_zero;
	for ( int awake = 1; awake >= 0; --awake )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.speedOfLight = 10.0;
		def.gravity = r3Vec3_zero;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef body = r3DefaultBodyDef();
		body.type = r3_kinematicBody;
		body.isAwake = awake != 0;
		r3BodyId wall = r3CreateBody( world, &body );
		ENSURE( r3Body_IsAwake( wall ) == ( awake != 0 ) );
		r3BoxHull box = r3MakeBoxHull( 0.1f, 3.0f, 3.0f );
		r3ShapeDef shape = r3DefaultShapeDef();
		shape.enableHitEvents = true;
		shape.baseMaterial.friction = 0.3f;
		shape.baseMaterial.restitution = 1.0f;
		r3CreateHullShape( wall, &shape, &box.base );
		body.type = r3_dynamicBody;
		body.isAwake = true;
		body.isBullet = true;
		body.position.x = -2.0;
		body.linearVelocity = (r3Vec3){ 8.0f, 1.0f, 0.0f };
		r3BodyId mover = r3CreateBody( world, &body );
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( mover, &shape, &sphere );
		r3World_Step( world, 0.5f, 1 );
		r3Vec3 v = r3Body_GetLinearVelocity( mover );
		ENSURE( v.x < -7.9f && v.y < 1.0f );
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 1 && events.hitEvents[0].hasImpactTime );
		if ( awake )
		{
			awakeVelocity = v;
		}
		else
		{
			ENSURE_SMALL( r3Distance( awakeVelocity, v ), 1e-6 );
		}
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int PhysicalLightSpeedImpactTest( void )
{
	const double lightSpeed = 299792458.0;
	double w = hypot( 80.0, lightSpeed );
	r3Vec4d a = { 80.0, 0.0, 0.0, w };
	r3Vec4d b = { -80.0, 0.0, 0.0, w };
	double heat[2];
	ENSURE( r3ResolveRelativisticSphereImpact( &a, 1.0, &b, 1.0, lightSpeed,
											   (r3Vec3d){ 1.0, 0.0, 0.0 }, 0.25, heat ) );
	// The Newtonian limit releases half the difference in squared momentum per
	// unit mass, even at speeds where lab energy is almost all rest energy.
	double expectedHeat = 0.5 * ( 80.0 * 80.0 - 20.0 * 20.0 );
	ENSURE_SMALL( a.x + 20.0, 1e-12 );
	ENSURE_SMALL( b.x - 20.0, 1e-12 );
	ENSURE_SMALL( heat[0] - expectedHeat, 1e-9 );
	ENSURE_SMALL( heat[1] - expectedHeat, 1e-9 );
	return 0;
}

static int HeatedMassLifecycleTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableSleep = true;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId body =
		MakeImpactBody( world, r3Pos_zero, (r3Vec3){ 30.0f, 0.0f, 0.0f }, 2.0f, false, NULL );
	r3MassData cold = r3Body_GetMassData( body );
	double cSquared = c * c;
	r3Body_SetInternalEnergy( body, 0.5 * cSquared );
	ENSURE( r3Body_GetRestMass( body ) == 2.5f );
	ENSURE( r3Body_GetMassData( body ).mass == 2.0f );
	ENSURE( r3Body_GetLinearVelocity( body ).x == 30.0f );
	double gamma = 1.0 / sqrt( 1.0 - 0.3 * 0.3 );
	ENSURE_SMALL( r3Body_GetGamma( body ) - gamma, 2e-12 );
	ENSURE_SMALL( r3Body_GetTotalEnergy( body ) / cSquared - gamma * 2.5, 2e-12 );
	ENSURE_SMALL( r3Body_GetKineticEnergy( body ) / cSquared - ( gamma - 1.0 ) * 2.5, 2e-12 );
	ENSURE_SMALL( r3Body_GetInverseMass( body ) - 1.0 / 2.5, 2e-7 );
	ENSURE_SMALL( r3Body_GetRestRotationalInertia( body ).cx.x / cold.inertia.cx.x - 1.25, 2e-7 );
	ENSURE_SMALL( r3Body_GetWorldInverseRotationalInertia( body ).cx.x * cold.inertia.cx.x - 0.8,
				  2e-7 );

	r3World_SetRelativityMode( world, r3_relativityOff );
	ENSURE( r3Body_GetRestMass( body ) == 2.0f && r3Body_GetInverseMass( body ) == 0.5f );
	r3World_SetRelativityMode( world, r3_relativitySpecial );
	r3World_SetSpeedOfLight( world, 2.0 * c );
	ENSURE( r3Body_GetRestMass( body ) == 2.125f );
	ENSURE( r3Body_GetLinearVelocity( body ).x == 30.0f );
	r3World_SetSpeedOfLight( world, c );
	ENSURE( r3Body_GetRestMass( body ) == 2.5f );

	// A cold mass-data edit keeps the heat and reprojects the original velocity.
	cold.mass = 3.0f;
	r3Body_SetMassData( body, cold );
	ENSURE( r3Body_GetRestMass( body ) == 3.5f );
	ENSURE( r3Body_GetLinearVelocity( body ).x == 30.0f );
	r3Body_SetAwake( body, false );
	ENSURE_SMALL( r3Body_GetTotalEnergy( body ) / cSquared - 3.5, 1e-12 );
	r3World_Step( world, 0.125f, 1 );
	ENSURE_SMALL( r3Body_GetProperTime( body ) - 0.125, 1e-12 );
	r3Body_Disable( body );
	r3Body_Enable( body );
	r3Body_ApplyLinearImpulseToCenter( body, (r3Vec3){ 70.0f, 0.0f, 0.0f }, true );
	ENSURE_SMALL( r3Body_GetGamma( body ) - hypot( 1.0, 70.0 / ( 3.5 * c ) ), 2e-12 );
	ENSURE_SMALL( r3Body_GetMomentum( body ).x - 70.0, 1e-5 );
	r3Body_SetInternalEnergy( body, -1.0 );
	ENSURE( r3Body_GetInternalEnergy( body ) == 0.5 * cSquared );
	double energy = r3Body_GetTotalEnergy( body );
	double speed = r3Body_GetSpeed( body );
	r3Body_SetInternalEnergy( body, 1e160 );
	ENSURE( r3Body_GetInternalEnergy( body ) == 0.5 * cSquared );
	ENSURE( r3Body_GetTotalEnergy( body ) == energy && r3Body_GetSpeed( body ) == speed );
	ENSURE( r3Body_GetRestRotationalInertia( body ).cy.x == 0.0f );
	r3World_SetEnergyAccounting( world, false );
	ENSURE( r3Body_GetRestMass( body ) == 3.5f );
	r3DestroyWorld( world );
	return 0;
}

static int ExternalEnergyBudgetTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.maximumLinearSpeed = 40.0f;
	def.gravityModel = r3_gravityModelUniformForce;
	def.gravity = (r3Vec3){ 8.0f, 0.0f, 0.0f };
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearDamping = 1.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3MassData massData = { .mass = 2.0f };
	r3Body_SetMassData( body, massData );
	r3Body_SetInternalEnergy( body, 0.5 * c * c );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 20.0f, 0.0f, 0.0f } );
	double p0 = r3Body_GetMomentum( body ).x;
	double before = r3Body_GetTotalEnergy( body );
	r3Body_ApplyForceToCenter( body, (r3Vec3){ 1200.0f, 0.0f, 0.0f }, true );
	r3World_Step( world, 0.25f, 1 );

	double mC = 2.5 * c;
	double pKick = p0 + ( 1200.0 + 2.5 * 8.0 ) * 0.25;
	double pDamped = pKick / 1.25;
	double kicked = hypot( pKick, mC ) * c;
	double damped = hypot( pDamped, mC ) * c;
	double end = r3Body_GetTotalEnergy( body );
	r3EnergyBudget budget = r3World_GetEnergyBudget( world );
	ENSURE_SMALL( r3Body_GetSpeed( body ) - 40.0, 1e-12 );
	ENSURE_SMALL( budget.externalWork - ( kicked - before ), 1e-3 );
	ENSURE_SMALL( budget.dampingLoss - ( kicked - damped ), 1e-3 );
	ENSURE_SMALL( budget.speedCapLoss - ( damped - end ), 1e-3 );
	ENSURE( budget.externalWork > 0.0 && budget.dampingLoss > 0.0 && budget.speedCapLoss > 0.0 );
	ENSURE( budget.heatAdded == 0.0 );
	ENSURE_SMALL( end - before - ( budget.externalWork - budget.dampingLoss - budget.speedCapLoss ),
				  2e-9 );
	r3World_Step( world, 0.0f, 1 );
	budget = r3World_GetEnergyBudget( world );
	ENSURE( budget.externalWork == 0.0 && budget.dampingLoss == 0.0 && budget.speedCapLoss == 0.0 );
	r3DestroyWorld( world );
	return 0;
}

static int KickInducedSphereImpactTest( void )
{
	for ( int damping = 0; damping <= 1; ++damping )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeId shapeA, shapeB;
		r3BodyId a = MakeImpactBody( world, (r3Pos){ -0.35, 0.0, 0.0 },
									 (r3Vec3){ 80.0f, 0.0f, 0.0f }, 1.0f, false, &shapeA );
		r3BodyId b = MakeImpactBody( world, (r3Pos){ 0.35, 0.0, 0.0 },
									 (r3Vec3){ -80.0f, 0.0f, 0.0f }, 1.0f, false, &shapeB );
		r3Shape_SetRestitution( shapeA, 0.5f );
		r3Shape_SetRestitution( shapeB, 0.5f );
		double before = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
		// The kick reduces each inward proper momentum from 133 1/3 to 75.
		// The combined contracted width grows from .6 to .8 across the .7 gap.
		if ( damping )
		{
			r3Body_SetLinearDamping( a, 56.0f / 9.0f );
			r3Body_SetLinearDamping( b, 56.0f / 9.0f );
		}
		else
		{
			r3Body_ApplyForceToCenter( a, (r3Vec3){ -466.66667f, 0.0f, 0.0f }, true );
			r3Body_ApplyForceToCenter( b, (r3Vec3){ 466.66667f, 0.0f, 0.0f }, true );
		}
		r3World_Step( world, 0.125f, 1 );
		double hotMass = sqrt( 125.0 * 125.0 - 37.5 * 37.5 ) / c;
		double heat = ( hotMass - 1.0 ) * c * c;
		ENSURE_SMALL( r3Body_GetLinearVelocity( a ).x + 30.0, 1e-5 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( b ).x - 30.0, 1e-5 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( a ) - heat, 1e-3 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( b ) - heat, 1e-3 );
		ENSURE_SMALL( r3Body_GetProperTime( a ) - 0.125 * hotMass * c / 125.0, 1e-8 );
		ENSURE_SMALL( r3Body_GetProperTime( b ) - r3Body_GetProperTime( a ), 1e-12 );
		r3EnergyBudget budget = r3World_GetEnergyBudget( world );
		ENSURE_SMALL( budget.heatAdded - 2.0 * heat, 2e-3 );
		ENSURE_SMALL( r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b ) - before -
						  ( budget.externalWork - budget.dampingLoss ),
					  1e-9 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int MixedStaticSphereSweepTest( void )
{
	const float wallPositions[] = { -2.0f, -5.5f, -2.0f };
	for ( int i = 0; i < ARRAY_COUNT( wallPositions ); ++i )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId a = MakeImpactBody( world, (r3Pos){ -4.0, 0.0, 0.0 },
									 (r3Vec3){ 80.0f, 0.0f, 0.0f }, 1.0f, false, NULL );
		r3Pos startB = { i == 2 ? -8.0 : 4.0, 0.0, 0.0 };
		r3Vec3 velocityB = { i == 2 ? 90.0f : -80.0f, 0.0f, 0.0f };
		r3BodyId b = MakeImpactBody( world, startB, velocityB, 1.0f, true, NULL );
		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.position.x = wallPositions[i];
		r3BodyId wall = r3CreateBody( world, &wallDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		// Rolling resistance keeps this fixture on the clip-and-handoff path.
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		shapeDef.enablePreSolveEvents = true;
		r3Sphere sphere = { .radius = radius };
		r3CreateSphereShape( wall, &shapeDef, &sphere );

		r3World_Step( world, 0.125f, 2 );
		if ( i == 0 )
		{
			// Each body meets the wall first and uses the contracted CCD clipping rule.
			ENSURE_SMALL( r3Body_GetPosition( a ).x + 2.8, 1e-4 );
			ENSURE_SMALL( r3Body_GetPosition( b ).x + 1.2, 1e-4 );
			ENSURE( r3Body_GetLinearVelocity( a ).x == 80.0f );
			ENSURE( r3Body_GetLinearVelocity( b ).x == -80.0f );
		}
		else if ( i == 1 )
		{
			// The wall lies behind the start of A's inbound sweep. It can only
			// be hit on the outbound segment created by the sphere impact.
			ENSURE_SMALL( r3Body_GetPosition( a ).x + 4.7, 1e-4 );
			ENSURE_SMALL( r3Body_GetPosition( b ).x - 6.6, 1e-4 );
			ENSURE( r3Body_GetLinearVelocity( a ).x == -80.0f );
			ENSURE( r3Body_GetLinearVelocity( b ).x == 80.0f );
		}
		else
		{
			// B catches A after A stops at the wall. B clips against A first.
			double width = radius * ( 0.6 + sqrt( 1.0 - 0.9 * 0.9 ) );
			double ax = r3Body_GetPosition( a ).x;
			ENSURE_SMALL( ax + 2.8, 1e-4 );
			ENSURE_SMALL( ax - r3Body_GetPosition( b ).x - width, 1e-4 );
			ENSURE( r3Body_GetLinearVelocity( b ).x == 90.0f );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int BoostedObliqueInelasticWorldTest( void )
{
	const double beta = 0.6, comSpeed = 70.0, y = 0.5;
	const float restitution = 0.35f;
	double w = c / sqrt( 1.0 - ( comSpeed / c ) * ( comSpeed / c ) );
	double p = w * comSpeed / c;
	r3Vec4d incomingA = BoostAlongAxis( (r3Vec4d){ p, 0.0, 0.0, w }, 2, beta );
	r3Vec4d incomingB = BoostAlongAxis( (r3Vec4d){ -p, 0.0, 0.0, w }, 2, beta );
	r3Vec3d va = OracleVelocity( incomingA ), vb = OracleVelocity( incomingB );

	// The boost is perpendicular to the collision plane. The lab ellipsoids
	// are reflections across z and their Minkowski sum in that plane has
	// principal radii 2r sqrt(1 - vx^2/c^2) and 2r.
	double rx = 2.0 * radius * sqrt( 1.0 - ( va.x / c ) * ( va.x / c ) );
	double ry = 2.0 * radius;
	double x = rx * sqrt( 1.0 - ( y / ry ) * ( y / ry ) );
	double hit = ( 6.0 - x ) / ( va.x - vb.x );
	r3Vec3d n = { x / ( rx * rx ), y / ( ry * ry ), 0.0 };
	n = r3Scale3d( 1.0 / r3Length3d( n ), n );
	r3Vec3d out =
		r3Sub3d( (r3Vec3d){ p, 0.0, 0.0 }, r3Scale3d( ( 1.0 + restitution ) * p * n.x, n ) );
	r3Vec4d expectedA = BoostAlongAxis( (r3Vec4d){ out.x, out.y, 0.0, w }, 2, beta );
	r3Vec4d expectedB = BoostAlongAxis( (r3Vec4d){ -out.x, -out.y, 0.0, w }, 2, beta );
	double heat = c * ( sqrt( w * w - r3Dot3d( out, out ) ) - c );

	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3Pos posA = { -3.0, 0.0, -2.0 }, posB = { 3.0, y, -2.0 };
	r3ShapeId shapeA, shapeB;
	r3BodyId a = MakeImpactBody( world, posA, r3Vec3From3d( va ), 1.0f, false, &shapeA );
	r3BodyId b = MakeImpactBody( world, posB, r3Vec3From3d( vb ), 1.0f, false, &shapeB );
	r3Shape_SetRestitution( shapeA, restitution );
	r3Shape_SetRestitution( shapeB, restitution );
	double before = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );
	r3Vec3 momentum = r3Add( r3Body_GetMomentum( a ), r3Body_GetMomentum( b ) );
	r3World_Step( world, 0.125f, 3 );
	ENSURE( CheckBodyImpact( a, posA, va, expectedA, hit, 0.125, incomingA.w, 1.0 ) == 0 );
	ENSURE( CheckBodyImpact( b, posB, vb, expectedB, hit, 0.125, incomingB.w, 1.0 ) == 0 );
	ENSURE_SMALL( r3World_GetEnergyBudget( world ).heatAdded - 2.0 * heat, 5e-3 );
	ENSURE_SMALL( ( r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b ) ) / before - 1.0,
				  2e-12 );
	ENSURE( r3Length( r3Sub( r3Add( r3Body_GetMomentum( a ), r3Body_GetMomentum( b ) ),
							 momentum ) ) < 2e-7 * before / c );
	r3DestroyWorld( world );
	return 0;
}

// Independent head-on reference: boost to COM and split released energy there.
static void OracleHeadOnHeat( r3Vec4d* a, double* massA, r3Vec4d* b, double* massB,
							  double restitution )
{
	double beta = ( a->x + b->x ) / ( a->w + b->w );
	r3Vec4d comA = BoostAlongAxis( *a, 0, -beta );
	r3Vec4d comB = BoostAlongAxis( *b, 0, -beta );
	double p = restitution * comA.x;
	double coldA = hypot( p, *massA * c ), coldB = hypot( p, *massB * c );
	double share = ( comA.w + comB.w - coldA - coldB ) / 2.0;
	double wA = coldA + share, wB = coldB + share;
	*massA = sqrt( wA * wA - p * p ) / c;
	*massB = sqrt( wB * wB - p * p ) / c;
	*a = BoostAlongAxis( (r3Vec4d){ -p, 0.0, 0.0, wA }, 0, beta );
	*b = BoostAlongAxis( (r3Vec4d){ p, 0.0, 0.0, wB }, 0, beta );
}

static int SequentialInelasticSphereImpactTest( void )
{
	const float restitution = 0.5f;
	const float positions[] = { -4.0f, 0.0f, 2.5f };
	r3Vec4d expected[] = {
		{ 80.0 / 0.6, 0.0, 0.0, c / 0.6 }, { 0.0, 0.0, 0.0, c }, { 0.0, 0.0, 0.0, c } };
	double masses[] = { 1.0, 1.0, 1.0 };
	double totalEnergy = c * ( expected[0].w + expected[1].w + expected[2].w );
	double totalMomentum = expected[0].x;
	OracleHeadOnHeat( expected, masses, expected + 1, masses + 1, restitution );
	double firstTime = ( 4.0 - radius * ( 1.0 + 0.6 ) ) / 80.0;
	double secondWidth = radius * ( 1.0 + masses[1] * c / expected[1].w );
	double nextTime = ( positions[2] - secondWidth ) / OracleVelocity( expected[1] ).x;
	OracleHeadOnHeat( expected + 1, masses + 1, expected + 2, masses + 2, restitution );

	r3WorldDef def = ImpactWorldDef();
	def.workerCount = 4;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId bodies[ARRAY_COUNT( positions )];
	for ( int i = 0; i < ARRAY_COUNT( bodies ); ++i )
	{
		r3ShapeId shape;
		bodies[i] =
			MakeImpactBody( world, (r3Pos){ positions[i], 0.0, 0.0 },
							(r3Vec3){ i == 0 ? 80.0f : 0.0f, 0.0f, 0.0f }, 1.0f, false, &shape );
		r3Shape_SetRestitution( shape, restitution );
	}
	r3World_Step( world, (float)( firstTime + nextTime + 0.003 ), 1 );
	double energy = 0.0, momentum = 0.0, heat = 0.0;
	for ( int i = 0; i < ARRAY_COUNT( bodies ); ++i )
	{
		ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[i] ).x - OracleVelocity( expected[i] ).x,
					  2e-5 );
		double bodyHeat = r3Body_GetInternalEnergy( bodies[i] );
		ENSURE_SMALL( bodyHeat - ( masses[i] - 1.0 ) * c * c, 1e-7 );
		heat += bodyHeat;
		energy += r3Body_GetTotalEnergy( bodies[i] );
		momentum += r3Body_GetMomentum( bodies[i] ).x;
	}
	ENSURE_SMALL( energy / totalEnergy - 1.0, 2e-12 );
	ENSURE_SMALL( momentum - totalMomentum, 2e-5 );
	ENSURE_SMALL( r3World_GetEnergyBudget( world ).heatAdded - heat, 1e-9 );
	r3DestroyWorld( world );
	return 0;
}

static int EnergyAccountingCollisionToggleTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.contractShapes = false;
	def.enableEnergyAccounting = false;
	r3WorldId world = r3CreateWorld( &def );
	r3Pos posA = { -0.5, 0.0, 0.0 }, posB = { 0.5, 0.0, 0.0 };
	r3Vec3 va = { 30.0f, 0.0f, 0.0f }, vb = { -30.0f, 0.0f, 0.0f };
	r3ShapeId shapeA, shapeB;
	r3BodyId a = MakeImpactBody( world, posA, va, 1.0f, false, &shapeA );
	r3BodyId b = MakeImpactBody( world, posB, vb, 1.0f, false, &shapeB );
	r3Shape_SetRestitution( shapeA, 0.5f );
	r3Shape_SetRestitution( shapeB, 0.5f );
	r3World_Step( world, 0.0625f, 2 );
	ENSURE( r3Body_GetLinearVelocity( a ).x <= r3Body_GetLinearVelocity( b ).x );
	ENSURE( r3Body_GetInternalEnergy( a ) == 0.0 && r3Body_GetInternalEnergy( b ) == 0.0 );
	ENSURE( r3World_GetEnergyBudget( world ).heatAdded == 0.0 );

	r3World_SetEnergyAccounting( world, true );
	r3Body_SetTransform( a, posA, r3Quat_identity );
	r3Body_SetTransform( b, posB, r3Quat_identity );
	r3Body_SetLinearVelocity( a, va );
	r3Body_SetLinearVelocity( b, vb );
	r3World_Step( world, 0.0625f, 2 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( a ).x + 15.0, 1e-5 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( b ).x - 15.0, 1e-5 );
	double heat = r3Body_GetInternalEnergy( a ) + r3Body_GetInternalEnergy( b );
	ENSURE( heat > 0.0 );
	ENSURE_SMALL( r3World_GetEnergyBudget( world ).heatAdded - heat, 1e-10 );
	r3DestroyWorld( world );
	return 0;
}

static int SweptConvexImpactAtSpeed( float speed, float restitution )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableEnergyAccounting = true;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -4.0;
	r3BodyId a = r3CreateBody( world, &bodyDef );
	bodyDef.position.x = 4.0;
	r3BodyId b = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = restitution;
	shapeDef.baseMaterial.userMaterialId = 203;
	shapeDef.enableHitEvents = true;
	r3Capsule capsule = { { 0, -0.75f, 0 }, { 0, 0.75f, 0 }, 0.5f };
	r3ShapeId shapeA = r3CreateCapsuleShape( a, &shapeDef, &capsule );
	r3BoxHull box = r3MakeBoxHull( 0.5f, 1.0f, 0.6f );
	r3ShapeId shapeB = r3CreateHullShape( b, &shapeDef, &box.base );
	// Put a non-contacting child at the head of A's shape list. The capsule,
	// rather than the representative shape of the body, must produce the hit.
	r3Sphere child = { { 0, 3, 0 }, 0.2f };
	shapeDef.density = 0.0f;
	r3CreateSphereShape( a, &shapeDef, &child );

	r3MassData mass = r3Body_GetMassData( a );
	mass.mass = 1.0f;
	r3Body_SetMassData( a, mass );
	mass = r3Body_GetMassData( b );
	mass.mass = 1.0f;
	r3Body_SetMassData( b, mass );
	r3Body_SetLinearVelocity( a, (r3Vec3){ speed, 0, 0 } );
	r3Body_SetLinearVelocity( b, (r3Vec3){ -speed, 0, 0 } );
	double energy = r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b );

	double incoming = r3Body_GetSpeed( a );
	double halfWidth = 0.5 / r3Body_GetGamma( a );
	float dt = (float)( 6.0 / incoming );
	double hitTime = ( 4.0 - halfWidth ) / incoming;
	double outgoing = restitution * incoming;
	double ending = halfWidth + outgoing * ( dt - hitTime );
	r3World_Step( world, dt, 1 );
	ENSURE_SMALL( r3Body_GetPosition( a ).x + ending, 2e-5 );
	ENSURE_SMALL( r3Body_GetPosition( b ).x - ending, 2e-5 );
	ENSURE( r3Body_GetLinearVelocity( a ).x < 0.0f && r3Body_GetLinearVelocity( b ).x > 0.0f );
	ENSURE_SMALL( r3Body_GetSpeed( a ) - outgoing, 1e-5 );
	ENSURE_SMALL( r3Body_GetSpeed( b ) - outgoing, 1e-5 );
	ENSURE_SMALL( ( r3Body_GetTotalEnergy( a ) + r3Body_GetTotalEnergy( b ) ) / energy - 1.0,
				  1e-9 );
	if ( restitution < 1.0f )
	{
		double expectedHeat =
			0.5 * energy * sqrt( 1.0 - ( outgoing / c ) * ( outgoing / c ) ) - c * c;
		ENSURE_SMALL( r3Body_GetInternalEnergy( a ) - expectedHeat, 1e-5 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( b ) - expectedHeat, 1e-5 );
		ENSURE_SMALL( r3World_GetEnergyBudget( world ).heatAdded - 2.0 * expectedHeat, 2e-5 );
	}
	r3ContactEvents events = r3World_GetContactEvents( world );
	ENSURE( events.hitCount == 1 );
	const r3ContactHitEvent* hit = events.hitEvents;
	ENSURE( R3_ID_EQUALS( hit->shapeIdA, shapeA ) && R3_ID_EQUALS( hit->shapeIdB, shapeB ) );
	ENSURE( R3_IS_NULL( hit->contactId ) && hit->userMaterialIdA == 203 );
	ENSURE_SMALL( hit->approachSpeed - 2.0 * incoming, 1e-5 );
	ENSURE_SMALL( hit->normal.x - 1.0, 1e-5 );
	ENSURE_SMALL( hit->point.x, 1e-6 );
	r3DestroyWorld( world );
	return 0;
}

static int SweptConvexImpactTest( void )
{
	ENSURE( SweptConvexImpactAtSpeed( 5.0f, 1.0f ) == 0 );
	ENSURE( SweptConvexImpactAtSpeed( 60.0f, 1.0f ) == 0 );
	ENSURE( SweptConvexImpactAtSpeed( 100.0f, 1.0f ) == 0 );
	ENSURE( SweptConvexImpactAtSpeed( 60.0f, 0.4f ) == 0 );
	return 0;
}

static int ContractedStaticTriangleSweepTest( void )
{
	for ( int mode = 0; mode < 4; ++mode )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef staticDef = r3DefaultBodyDef();
		r3BodyId ground = r3CreateBody( world, &staticDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		bool elastic = mode >= 2;
		if ( elastic )
		{
			shapeDef.baseMaterial.friction = 0.0f;
			shapeDef.baseMaterial.restitution = 1.0f;
			shapeDef.baseMaterial.userMaterialId = 321;
			shapeDef.enableHitEvents = true;
		}
		r3MeshData* mesh = NULL;
		r3HeightFieldData* grid = NULL;
		if ( mode % 2 == 0 )
		{
			r3Vec3 vertices[] = { { 0, 0, 0 }, { 0, 0, 4 }, { 4, 0, 0 }, { 4, 0, 4 } };
			int32_t indices[] = { 0, 1, 2, 3, 2, 1 };
			r3MeshDef meshDef = {
				.vertices = vertices,
				.stride = sizeof( r3Vec3 ),
				.indices = indices,
				.vertexCount = 4,
				.triangleCount = 2,
			};
			mesh = r3CreateMesh( &meshDef, NULL, 0 );
			ENSURE( mesh != NULL );
			r3CreateMeshShape( ground, &shapeDef, mesh, r3Vec3_one );
		}
		else
		{
			float heights[25] = { 0 };
			uint8_t materials[16] = { 0 };
			r3HeightFieldDef fieldDef = {
				.heights = heights,
				.materialIndices = materials,
				.scale = r3Vec3_one,
				.countX = 5,
				.countZ = 5,
				.globalMaximumHeight = 1.0f,
			};
			grid = r3CreateHeightField( &fieldDef );
			ENSURE( grid != NULL );
			r3CreateHeightFieldShape( ground, &shapeDef, grid );
		}

		r3BodyDef movingDef = r3DefaultBodyDef();
		movingDef.type = r3_dynamicBody;
		movingDef.position = (r3Pos){ 1.4, 5.0, 1.4 };
		movingDef.linearVelocity.y = -80.0f;
		r3BodyId moving = r3CreateBody( world, &movingDef );
		r3Capsule capsule = { { 0, 0, -0.5f }, { 0, 0, 0.5f }, 0.5f };
		shapeDef.baseMaterial.userMaterialId = 432;
		r3ShapeId shape = r3CreateCapsuleShape( moving, &shapeDef, &capsule );
		double energy = r3Body_GetTotalEnergy( moving );
		r3World_Step( world, 0.125f, 1 );
		// The capsule falls through the plane's y in the unconstrained sweep.
		// Its lab-time radius along y is .5 sqrt(1 - .8^2) = .3.
		if ( elastic )
		{
			ENSURE_SMALL( r3Body_GetPosition( moving ).y - 5.6, 2e-5 );
			ENSURE_SMALL( r3Body_GetLinearVelocity( moving ).y - 80.0, 2e-5 );
			ENSURE_SMALL( r3Body_GetTotalEnergy( moving ) / energy - 1.0, 1e-9 );
			r3ContactEvents events = r3World_GetContactEvents( world );
			ENSURE( events.hitCount == 1 );
			ENSURE( events.hitEvents[0].userMaterialIdA == 321 &&
					events.hitEvents[0].userMaterialIdB == 432 );
			ENSURE_SMALL( events.hitEvents[0].normal.y - 1.0f, 2e-5f );
		}
		else
		{
			ENSURE_SMALL( r3Body_GetPosition( moving ).y - 0.3, 2e-5 );
			r3World_Step( world, 0.00001f, 1 );
			r3ContactData data;
			ENSURE( r3Shape_GetContactData( shape, &data, 1 ) == 1 && data.manifoldCount > 0 );
			ENSURE_SMALL( data.manifolds[0].normal.y - 1.0f, 2e-5f );
		}
		r3DestroyWorld( world );
		if ( mesh != NULL )
		{
			r3DestroyMesh( mesh );
		}
		if ( grid != NULL )
		{
			r3DestroyHeightField( grid );
		}
	}
	return 0;
}

static int ContractedManifoldRefreshTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3World_SetContactRecycleDistance( world, 10.0f );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.position.x = 0.8;
	r3BodyId wall = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	shapeDef.baseMaterial.friction = 0.0f;
	r3Sphere wallSphere = { .radius = 0.25f };
	r3CreateSphereShape( wall, &shapeDef, &wallSphere );

	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId moving = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .radius = 1.0f };
	r3ShapeId shape = r3CreateSphereShape( moving, &shapeDef, &sphere );
	r3World_Step( world, 0.00001f, 1 );

	r3ContactData data;
	ENSURE( r3Shape_GetContactData( shape, &data, 1 ) == 1 );
	ENSURE( data.manifoldCount == 1 && data.manifolds[0].pointCount == 1 );
	ENSURE_SMALL( fabs( data.manifolds[0].normal.x ) - 1.0, 2e-5 );
	ENSURE_SMALL( data.manifolds[0].points[0].separation + 0.05, 2e-5 );
	ENSURE( r3World_GetContactEvents( world ).beginCount == 1 );

	// Shrink x by editing only the speed. A rigid pose recycle would keep
	// the contact, even though the newly contracted surfaces clear.
	r3Body_SetLinearVelocity( moving, (r3Vec3){ 99, 0, 0 } );
	r3World_Step( world, 0.00001f, 1 );
	ENSURE( r3Shape_GetContactData( shape, &data, 1 ) == 0 );
	ENSURE( r3World_GetContactEvents( world ).endCount == 1 );
	r3DestroyWorld( world );
	return 0;
}

static int RelativisticRestingStackTest( void )
{
	for ( int warm = 0; warm < 2; ++warm )
	{
		r3WorldDef def = ImpactWorldDef();
		def.gravityModel = r3_gravityModelUniformForce;
		def.gravity = (r3Vec3){ 0, -10, 0 };
		r3WorldId world = r3CreateWorld( &def );
		r3World_EnableWarmStarting( world, warm != 0 );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.density = 1.0f;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position.y = -0.5;
		r3BodyId ground = r3CreateBody( world, &bodyDef );
		r3BoxHull floor = r3MakeBoxHull( 200.0f, 0.5f, 3.0f );
		r3CreateHullShape( ground, &shapeDef, &floor.base );

		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		bodyDef.type = r3_dynamicBody;
		bodyDef.linearVelocity = (r3Vec3){ 60, 0, 0 };
		bodyDef.position.y = 0.5;
		r3BodyId lower = r3CreateBody( world, &bodyDef );
		r3CreateHullShape( lower, &shapeDef, &cube.base );
		bodyDef.position.y = 1.5;
		r3BodyId upper = r3CreateBody( world, &bodyDef );
		r3CreateHullShape( upper, &shapeDef, &cube.base );

		double energy = r3Body_GetTotalEnergy( lower ) + r3Body_GetTotalEnergy( upper );
		for ( int i = 0; i < 60; ++i )
		{
			r3World_Step( world, 1.0f / 60.0f, 4 );
		}

		ENSURE_SMALL( r3Body_GetPosition( lower ).y - 0.5, 2e-4 );
		ENSURE_SMALL( r3Body_GetPosition( upper ).y - 1.5, 2e-4 );
		ENSURE_SMALL( r3Body_GetPosition( upper ).x - 60.0, 3e-4 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( upper ).y, 2e-5 );
		ENSURE_SMALL( r3Body_GetTotalEnergy( lower ) + r3Body_GetTotalEnergy( upper ) - energy,
					  1e-5 );
		r3ContactData contact;
		ENSURE( r3Body_GetContactData( upper, &contact, 1 ) == 1 );
		ENSURE( contact.manifoldCount == 1 && contact.manifolds[0].pointCount == 4 );
		double impulse = 0.0;
		for ( int k = 0; k < 4; ++k )
		{
			impulse += contact.manifolds[0].points[k].totalNormalImpulse;
		}
		ENSURE_SMALL( impulse - 10.0 / 60.0, 2e-5 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int FastPersistentNormalTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableContinuous = false;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	r3WorldId world = r3CreateWorld( &def );

	r3BodyDef body = r3DefaultBodyDef();
	body.position.x = -0.5;
	r3BodyId wall = r3CreateBody( world, &body );
	r3BoxHull floor = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
	r3ShapeDef shape = r3DefaultShapeDef();
	shape.density = 1.0f;
	shape.baseMaterial.friction = 0.0f;
	shape.baseMaterial.restitution = 0.0f;
	r3CreateHullShape( wall, &shape, &floor.base );

	body.type = r3_dynamicBody;
	body.position.x = 0.06;
	body.linearVelocity = (r3Vec3){ -99.0f, 1.0f, 0.0f };
	body.motionLocks.angularX = true;
	body.motionLocks.angularY = true;
	body.motionLocks.angularZ = true;
	r3BodyId ball = r3CreateBody( world, &body );
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( ball, &shape, &sphere );

	r3EnergyMomentumV1 before = r3Body_GetEnergyMomentumV1( ball );
	r3World_Step( world, 1.0f / 120.0f, 1 );
	r3EnergyMomentumV1 after = r3Body_GetEnergyMomentumV1( ball );
	// The impulse takes the ball from high gamma to nearly rest along
	// the normal. The tangential canonical momentum stays the same.
	ENSURE( fabs( before.momentum[0] ) > 100.0 );
	ENSURE_SMALL( after.momentum[0], 1e-7 );
	ENSURE_SMALL( after.momentum[1] - before.momentum[1], 2e-6 );
	r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
	for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
	{
		ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
	}
	r3DestroyWorld( world );
	return 0;
}

static int InitialConvexPenetrationTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId staticBody = r3CreateBody( world, &bodyDef );
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = 0.95;
	r3BodyId moving = r3CreateBody( world, &bodyDef );
	r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.0f;
	r3CreateHullShape( staticBody, &shapeDef, &cube.base );
	r3CreateHullShape( moving, &shapeDef, &cube.base );
	double incoming = r3Body_GetTotalEnergy( moving );
	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( world, 1.0f / 60.0f, 1 );
	}
	ENSURE( r3Body_GetPosition( moving ).x > 0.998 );
	ENSURE( r3Body_GetSpeed( moving ) == 0.0 );
	ENSURE( r3Body_GetTotalEnergy( moving ) == incoming );
	r3DestroyWorld( world );
	return 0;
}

static int CheckSimultaneousConvexRestitution( double gap )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.enableHitEvents = true;
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3BodyId bodies[3];
	float speed = 30.0f;
	double spacing = 0.5 + 0.5 * sqrt( 1.0 - ( speed / c ) * ( speed / c ) );
	double energy = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		bodyDef.position.x = ( i - 1 ) * ( spacing + gap );
		bodyDef.linearVelocity.x = ( 1 - i ) * speed;
		bodies[i] = r3CreateBody( world, &bodyDef );
		r3CreateHullShape( bodies[i], &shapeDef, &cube.base );
		energy += r3Body_GetTotalEnergy( bodies[i] );
	}

	r3World_Step( world, 1.0f / 60.0f, 1 );
	double energyAfter = 0.0;
	double momentumAfter = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[i] ).x - ( i - 1 ) * speed, 2e-4 );
		energyAfter += r3Body_GetTotalEnergy( bodies[i] );
		momentumAfter += r3Body_GetMomentum( bodies[i] ).x;
	}
	ENSURE_SMALL( energyAfter / energy - 1.0, 2e-7 );
	ENSURE_SMALL( momentumAfter, 1e-5 );
	if ( gap > 0.0 )
	{
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 2 );
		for ( int i = 0; i < events.hitCount; ++i )
		{
			ENSURE_SMALL( events.hitEvents[i].approachSpeed - speed, 2e-4 );
		}
	}
	r3DestroyWorld( world );
	return 0;
}

static int SimultaneousConvexRestitutionTest( void )
{
	ENSURE( CheckSimultaneousConvexRestitution( 0.0 ) == 0 );
	ENSURE( CheckSimultaneousConvexRestitution( 0.2 ) == 0 );
	return 0;
}

static int BakedCompoundImpactTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3SurfaceMaterial material = r3DefaultSurfaceMaterial();
	material.friction = 0.0f;
	material.restitution = 1.0f;
	material.userMaterialId = 42;
	r3CompoundSphereDef children[2] = {
		{ .sphere = { { 0.0f, 3.0f, 0.0f }, 0.5f }, .material = r3DefaultSurfaceMaterial() },
		{ .sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f }, .material = material },
	};
	r3CompoundDef compoundDef = { .spheres = children, .sphereCount = 2 };
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId target = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId targetShape = r3CreateBakedCompoundShape( target, &shapeDef, compound );
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -4.0;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId visitor = r3CreateBody( world, &bodyDef );
	shapeDef.enableHitEvents = true;
	shapeDef.baseMaterial = material;
	shapeDef.baseMaterial.userMaterialId = 21;
	r3Capsule capsule = {
		.center1 = { 0.0f, -0.5f, 0.0f }, .center2 = { 0.0f, 0.5f, 0.0f }, .radius = 0.5f };
	r3ShapeId visitorShape = r3CreateCapsuleShape( visitor, &shapeDef, &capsule );
	double energy = r3Body_GetTotalEnergy( visitor );
	r3World_Step( world, 0.1f, 1 );

	ENSURE_SMALL( r3Body_GetPosition( visitor ).x + 5.6, 2e-5 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( visitor ).x + 80.0, 2e-5 );
	ENSURE_SMALL( r3Body_GetTotalEnergy( visitor ) / energy - 1.0, 1e-10 );
	r3ContactEvents events = r3World_GetContactEvents( world );
	ENSURE( events.hitCount == 1 );
	ENSURE( R3_ID_EQUALS( events.hitEvents[0].shapeIdA, targetShape ) );
	ENSURE( R3_ID_EQUALS( events.hitEvents[0].shapeIdB, visitorShape ) );
	ENSURE( events.hitEvents[0].userMaterialIdA == 42 &&
			events.hitEvents[0].userMaterialIdB == 21 );
	ENSURE_SMALL( events.hitEvents[0].normal.x + 1.0, 1e-5 );

	r3DestroyWorld( world );
	r3DestroyCompound( compound );
	return 0;
}

static int OffCenterNormalSpinTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableContinuous = false;
	r3WorldId world = r3CreateWorld( &def );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.position.y = -0.5;
	r3BodyId floor = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.0f;
	r3BoxHull box = r3MakeBoxHull( 5.0f, 0.5f, 5.0f );
	r3CreateHullShape( floor, &shapeDef, &box.base );

	bodyDef.type = r3_dynamicBody;
	bodyDef.position.y = 0.5;
	bodyDef.linearVelocity.y = -4.0f;
	r3BodyId ball = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .center = { 0.5f, 0.0f, 0.0f }, .radius = 0.5f };
	r3CreateSphereShape( ball, &shapeDef, &sphere );
	r3MassData mass = { .mass = 1.0f, .inertia = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
	r3Body_SetMassData( ball, mass );
	double momentum = r3Body_GetMomentum( ball ).y;
	double inverseGamma = 1.0 / r3Body_GetGamma( ball );
	r3World_Step( world, 0.001f, 1 );

	double impulse = r3Body_GetMomentum( ball ).y - momentum;
	r3Vec3 spin = r3Body_GetAngularVelocity( ball );
	ENSURE( impulse > 2.0 && spin.z > 1.0 );
	ENSURE_SMALL( spin.z - 0.5 * inverseGamma * impulse, 2e-4 );
	ENSURE_SMALL( spin.x, 5e-5 );
	ENSURE_SMALL( spin.y, 1e-5 );
	r3DestroyWorld( world );
	return 0;
}

static double TotalEnergyWithSpin( r3BodyId body )
{
	r3Vec3 spin =
		r3InvRotateVector( r3Body_GetRotation( body ), r3Body_GetAngularVelocity( body ) );
	r3Matrix3 inertia = r3Body_GetRestRotationalInertia( body );
	double spinEnergy = 0.5 * r3Dot( spin, r3MulMV( inertia, spin ) );
	double restEnergy = r3Body_GetMassData( body ).mass * c * c + r3Body_GetInternalEnergy( body );
	double total = r3Body_GetTotalEnergy( body );
	double growth = spinEnergy * ( 2.0 * restEnergy + spinEnergy );
	return total + growth / ( hypot( total, sqrt( growth ) ) + total );
}

static int StaticFrictionHeatTest( void )
{
	const float friction[] = { 0.0f, 0.65f, 0.65f, 0.65f };
	double energy[ARRAY_COUNT( friction )];
	double heat[ARRAY_COUNT( friction )];
	double referenceSpinMomentum = 0.0;
	for ( int trial = 0; trial < ARRAY_COUNT( friction ); ++trial )
	{
		r3WorldDef def = ImpactWorldDef();
		def.gravityModel = r3_gravityModelUniformForce;
		def.gravity.y = -10.0f;
		def.enableContinuous = false;
		def.enableEnergyAccounting = trial != 2;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position.y = -0.5f;
		r3BodyId floor = r3CreateBody( world, &bodyDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = friction[trial];
		shapeDef.density = 1.0f;
		r3BoxHull box = r3MakeBoxHull( 20.0f, 0.5f, 4.0f );
		r3CreateHullShape( floor, &shapeDef, &box.base );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position.y = 0.5f;
		bool nearRolling = trial == 3;
		bodyDef.linearVelocity.x = nearRolling ? 0.03f : 60.0f;
		r3BodyId ball = r3CreateBody( world, &bodyDef );
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( ball, &shapeDef, &sphere );
		double beforeMomentum = r3Body_GetMomentum( ball ).x;
		double beforeMass = r3Body_GetRestMass( ball );
		double inverseGamma = 1.0 / r3Body_GetGamma( ball );

		float dt = 1.0f / 64.0f;
		r3World_Step( world, dt, 1 );
		energy[trial] = TotalEnergyWithSpin( ball );
		r3BodyEnergyBreakdown breakdown = r3Body_GetEnergyBreakdown( ball );
		ENSURE_SMALL( breakdown.labSpinInclusiveEnergy - energy[trial], 1e-7 );
		heat[trial] = r3Body_GetInternalEnergy( ball );
		ENSURE_SMALL( r3World_GetEnergyBudget( world ).heatAdded - heat[trial], 1e-12 );
		ENSURE_SMALL( r3Body_GetLinearVelocity( ball ).y, 1e-5 );
		r3Matrix3 inertia = r3Body_GetRestRotationalInertia( ball );
		double spinMomentum = inertia.cz.z * r3Body_GetAngularVelocity( ball ).z;
		if ( nearRolling )
		{
			r3Vec3 pointVelocity =
				r3Body_GetLocalPointVelocity( ball, (r3Vec3){ 0.0f, -sphere.radius, 0.0f } );
			ENSURE_SMALL( pointVelocity.x, 5e-5 );
			ENSURE_SMALL( r3Body_GetLinearVelocity( ball ).x - 0.03 / 1.4, 5e-5 );
		}
		else if ( friction[trial] > 0.0f )
		{
			double impulse = beforeMomentum - r3Body_GetMomentum( ball ).x;
			double expected = friction[trial] * beforeMass * def.gravity.y * -dt;
			ENSURE_SMALL( impulse - expected, 5e-6 );
			ENSURE_SMALL( spinMomentum - referenceSpinMomentum +
							  inverseGamma * sphere.radius * impulse,
						  1e-5 );
			r3ContactData contact;
			ENSURE( r3Body_GetContactData( ball, &contact, 1 ) == 1 );
			ENSURE_SMALL( fabs( contact.manifolds[0].frictionImpulse.x ) - impulse, 5e-6 );
		}
		else
		{
			referenceSpinMomentum = spinMomentum;
		}
		r3DestroyWorld( world );
	}

	ENSURE( heat[0] == 0.0 && heat[1] > 0.0 && heat[2] == 0.0 && heat[3] > 0.0 );
	ENSURE_SMALL( energy[0] - energy[1], 5e-6 );
	ENSURE( energy[2] < energy[0] );
	return 0;
}

static int MovingSupportFrictionTest( void )
{
	const struct
	{
		r3Vec3 wallVelocity;
		r3Vec3 ballVelocity;
		bool contractShapes;
	} cases[] = {
		{ { 60.0f, 0.0f, 0.0f }, { 20.0f, 0.0f, 30.0f }, true },
		{ { 30.0f, 0.0f, 0.0f }, { 70.0f, 0.0f, 0.0f }, true },
		{ { 60.0f, 20.0f, 0.0f }, { 20.0f, 20.0f, 12.0f }, false },
	};
	for ( int i = 0; i < ARRAY_COUNT( cases ); ++i )
	{
		r3Vec3 wallVelocity = cases[i].wallVelocity;
		r3Vec3d wallSpeed = r3ToVec3d( wallVelocity );
		double wallGamma = 1.0 / sqrt( 1.0 - r3Dot3d( wallSpeed, wallSpeed ) / ( c * c ) );
		r3Vec3d axis = r3Scale3d( 1.0 / r3Length3d( wallSpeed ), wallSpeed );
		r3Vec3d referenceMomentum = { 0 };
		double referenceEnergy = 0.0;
		double referenceWork = 0.0;
		for ( int trial = 0; trial < 2; ++trial )
		{
			r3WorldDef def = ImpactWorldDef();
			def.gravityModel = r3_gravityModelUniformForce;
			def.gravity.y = -10.0f;
			def.enableContinuous = false;
			def.contractShapes = cases[i].contractShapes;
			r3WorldId world = r3CreateWorld( &def );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_kinematicBody;
			bodyDef.position.y = -0.5f;
			bodyDef.linearVelocity = wallVelocity;
			r3BodyId wall = r3CreateBody( world, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.friction = trial == 0 ? 0.0f : 0.65f;
			shapeDef.density = 1.0f;
			r3BoxHull box = r3MakeBoxHull( 20.0f, 0.5f, 20.0f );
			r3CreateHullShape( wall, &shapeDef, &box.base );

			bodyDef.type = r3_dynamicBody;
			bodyDef.position.y = 0.5f;
			bodyDef.linearVelocity = cases[i].ballVelocity;
			r3BodyId ball = r3CreateBody( world, &bodyDef );
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( ball, &shapeDef, &sphere );
			r3World_Step( world, 1.0f / 64.0f, 1 );

			r3Vec3d momentum = r3ToVec3d( r3Body_GetMomentum( ball ) );
			double energy = TotalEnergyWithSpin( ball );
			r3EnergyBudget budget = r3World_GetEnergyBudget( world );
			if ( trial == 0 )
			{
				referenceMomentum = momentum;
				referenceEnergy = energy;
				referenceWork = budget.externalWork;
				r3DestroyWorld( world );
				continue;
			}

			r3ContactData contact;
			ENSURE( r3Body_GetContactData( ball, &contact, 1 ) == 1 );
			const r3Manifold* manifold = contact.manifolds;
			ENSURE( manifold->pointCount == 1 );
			double normalImpulse = manifold->points[0].totalNormalImpulse;
			r3Vec3d delta = r3Sub3d( momentum, referenceMomentum );

			// Independently project the lab impulse and plane into the wall frame.
			r3Vec3d labNormal = r3ToVec3d( manifold->normal );
			double shrink = 1.0 / wallGamma - 1.0;
			r3Vec3d restNormal =
				r3Add3d( labNormal, r3Scale3d( shrink * r3Dot3d( labNormal, axis ), axis ) );
			r3Vec3d restImpulse =
				r3Add3d( delta, r3Scale3d( shrink * r3Dot3d( delta, axis ), axis ) );
			double expected =
				shapeDef.baseMaterial.friction * normalImpulse * r3Length3d( restNormal );
			ENSURE( expected > 0.03 );
			ENSURE_SMALL( r3Dot3d( restImpulse, restNormal ), 4e-6 );
			ENSURE_SMALL( r3Length3d( restImpulse ) - expected, 5e-6 );
			ENSURE_SMALL( r3Length3d( delta ) - r3Length( manifold->frictionImpulse ), 5e-6 );
			ENSURE( i != 2 || fabs( delta.y ) > 0.001 );

			double work = budget.externalWork - referenceWork;
			ENSURE( i == 1 ? work < 0.0 : work > 0.0 );
			ENSURE_SMALL( ( energy - referenceEnergy ) - work, 1e-5 );
			ENSURE_SMALL( work - r3Dot3d( wallSpeed, delta ), 2e-4 );
			ENSURE( budget.heatAdded > 0.0 );
			ENSURE_SMALL( budget.heatAdded - r3Body_GetInternalEnergy( ball ), 1e-12 );
			r3DestroyWorld( world );
		}
	}
	return 0;
}

static int RotatingSupportFrictionTest( void )
{
	double referenceEnergy = 0.0;
	double referenceWork = 0.0;
	for ( int trial = 0; trial < 2; ++trial )
	{
		r3WorldDef def = ImpactWorldDef();
		def.enableContinuous = false;
		def.gravityModel = r3_gravityModelUniformForce;
		def.gravity.y = -10.0f;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.type = r3_kinematicBody;
		wallDef.position.y = -0.5;
		wallDef.linearVelocity.x = 60.0f;
		wallDef.angularVelocity.y = 5.0f;
		r3BodyId wall = r3CreateBody( world, &wallDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = trial == 0 ? 0.0f : 0.65f;
		r3BoxHull box = r3MakeBoxHull( 10.0f, 0.5f, 5.0f );
		r3CreateHullShape( wall, &shapeDef, &box.base );

		r3BodyId balls[2];
		double positions[] = { -3.0, 3.0 };
		for ( int i = 0; i < 2; ++i )
		{
			r3BodyDef ballDef = r3DefaultBodyDef();
			ballDef.type = r3_dynamicBody;
			ballDef.position = (r3Pos){ positions[i], 0.5, 0.0 };
			balls[i] = r3CreateBody( world, &ballDef );
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( balls[i], &shapeDef, &sphere );

			// The rotating material point moves tangentially to the plane.
			// Its rest arm is 1.25 times the lab arm along the boost.
			r3Vec3 speed = r3Body_GetWorldPointVelocity( wall, (r3Pos){ positions[i], 0.0, 0.0 } );
			ENSURE_SMALL( speed.x - 60.0, 1e-6 );
			ENSURE_SMALL( speed.z + 1.25 * wallDef.angularVelocity.y * positions[i], 1e-6 );
		}

		r3World_Step( world, 1.0f / 64.0f, 1 );
		double energy = TotalEnergyWithSpin( balls[0] ) + TotalEnergyWithSpin( balls[1] );
		r3EnergyBudget budget = r3World_GetEnergyBudget( world );
		if ( trial == 0 )
		{
			referenceEnergy = energy;
			referenceWork = budget.externalWork;
		}
		else
		{
			r3Vec3 pA = r3Body_GetMomentum( balls[0] );
			r3Vec3 pB = r3Body_GetMomentum( balls[1] );
			ENSURE( pA.x > 0.0f && pB.x > 0.0f && pA.z > 0.0f && pB.z < 0.0f );
			double work = budget.externalWork - referenceWork;
			ENSURE_SMALL( work - ( 60.0 * ( pA.x + pB.x ) + 18.75 * ( pA.z - pB.z ) ), 3e-5 );
			ENSURE_SMALL( energy - referenceEnergy - work, 2e-5 );
			ENSURE( r3Body_GetInternalEnergy( balls[0] ) > 0.0 &&
					r3Body_GetInternalEnergy( balls[1] ) > 0.0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int PairFrictionEnergyTest( void )
{
	const double boosts[] = { 0.0, 0.8, -0.995 };
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		const double beta = boosts[i];
		r3Vec3d referenceMomentum = { 0 };
		double referenceEnergy = 0.0;
		for ( int trial = 0; trial < 2; ++trial )
		{
			r3WorldDef def = ImpactWorldDef();
			def.enableContinuous = false;
			def.contractShapes = false;
			r3WorldId world = r3CreateWorld( &def );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.friction = trial == 0 ? 0.0f : 0.8f;
			shapeDef.density = 1.0f;

			r3BodyId bodies[2];
			double coldMass[] = { 1.0, 0.75 };
			for ( int j = 0; j < 2; ++j )
			{
				r3BodyDef bodyDef = r3DefaultBodyDef();
				bodyDef.type = r3_dynamicBody;
				double sign = j == 0 ? 1.0 : -1.0;
				bodyDef.position.y = -0.5 * sign;
				r3Vec4d p = r3MomentumFromVelocity( (r3Vec3d){ sign * 24.0, sign * 6.0, 0.0 },
													coldMass[j], c, def.maxGamma, c );
				bodyDef.linearVelocity =
					r3Vec3From3d( r3VelocityFromMomentum( BoostAlongAxis( p, 2, beta ), c ) );
				bodies[j] = r3CreateBody( world, &bodyDef );
				if ( j == 0 )
				{
					r3BoxHull box = r3MakeBoxHull( 5.0f, 0.5f, 5.0f );
					r3CreateHullShape( bodies[j], &shapeDef, &box.base );
				}
				else
				{
					r3Sphere sphere = { .radius = 0.5f };
					r3CreateSphereShape( bodies[j], &shapeDef, &sphere );
				}
				r3MassData mass = { .mass = (float)coldMass[j],
									.inertia = { { 0.2f, 0, 0 }, { 0, 0.2f, 0 }, { 0, 0, 0.2f } } };
				r3Body_SetMassData( bodies[j], mass );
			}
			r3World_Step( world, 1.0f / 128.0f, 1 );

			r3Vec3d pA = r3ToVec3d( r3Body_GetMomentum( bodies[0] ) );
			r3Vec3d pB = r3ToVec3d( r3Body_GetMomentum( bodies[1] ) );
			r3Vec3d momentum = r3Add3d( pA, pB );
			double energy = TotalEnergyWithSpin( bodies[0] ) + TotalEnergyWithSpin( bodies[1] );
			r3EnergyBudget budget = r3World_GetEnergyBudget( world );
			if ( trial == 0 )
			{
				referenceMomentum = momentum;
				referenceEnergy = energy;
				ENSURE( budget.heatAdded == 0.0 );
			}
			else
			{
				ENSURE_SMALL( r3Length3d( r3Sub3d( momentum, referenceMomentum ) ), 1.5e-4 );
				ENSURE_SMALL( energy - referenceEnergy, 4e-5 );
				ENSURE_SMALL( budget.externalWork, 1e-12 );
				double heat = 0.0;
				double labShares[2];
				for ( int j = 0; j < 2; ++j )
				{
					r3BodyId body = bodies[j];
					double added = r3Body_GetInternalEnergy( body );
					ENSURE( added > 0.0 );
					heat += added;
					r3Vec3 localSpin = r3InvRotateVector( r3Body_GetRotation( body ),
														  r3Body_GetAngularVelocity( body ) );
					r3Matrix3 inertia = r3Body_GetRestRotationalInertia( body );
					double spin = 0.5 * r3Dot( localSpin, r3MulMV( inertia, localSpin ) );
					ENSURE( spin > 0.01 );
					double hotMass = coldMass[j] + ( added / c ) / c;
					double hotRestEnergy = hotMass * c * c + spin;
					double coldRestEnergy = coldMass[j] * c * c + spin * hotMass / coldMass[j];
					double numerator =
						( hotRestEnergy - coldRestEnergy ) * ( hotRestEnergy + coldRestEnergy );
					double hot = TotalEnergyWithSpin( body );
					labShares[j] = numerator / ( hot + sqrt( hot * hot - numerator ) );
				}
				ENSURE_SMALL( labShares[0] - labShares[1], 4e-6 );
				ENSURE_SMALL( budget.heatAdded - heat, 1e-12 );
			}
			r3DestroyWorld( world );
		}
	}
	return 0;
}

static int KinematicWallEnergyTest( void )
{
	for ( int mode = 0; mode < 2; ++mode )
	{
		r3WorldDef def = ImpactWorldDef();
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = mode == 0 ? 1.0f : 0.4f;
		shapeDef.enableHitEvents = true;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;
		bodyDef.linearVelocity.x = 20.0f;
		r3BodyId wall = r3CreateBody( world, &bodyDef );
		r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
		r3ShapeId wallShape = r3CreateHullShape( wall, &shapeDef, &box.base );

		bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = 4.0;
		bodyDef.angularVelocity.z = 1.0f;
		r3BodyId ball = r3CreateBody( world, &bodyDef );
		r3Sphere sphere = { .radius = 0.5f };
		r3ShapeId ballShape = r3CreateSphereShape( ball, &shapeDef, &sphere );

		double incoming = r3Body_GetTotalEnergy( ball );
		double restitution = shapeDef.baseMaterial.restitution;
		double gammaWall = 1.0 / sqrt( 1.0 - 0.2 * 0.2 );
		double wallFrameOutgoing = restitution * 20.0;
		double expectedSpeed =
			( 20.0 + wallFrameOutgoing ) / ( 1.0 + 20.0 * wallFrameOutgoing / ( c * c ) );
		double impactTime = ( 4.0 - 0.5 - 0.5 / gammaWall ) / 20.0;
		double expectedHeat =
			incoming *
			( gammaWall * sqrt( 1.0 - ( wallFrameOutgoing / c ) * ( wallFrameOutgoing / c ) ) -
			  1.0 );
		r3World_Step( world, 0.25f, 1 );
		ENSURE_SMALL(
			r3Body_GetPosition( ball ).x - ( 4.0 + ( 0.25 - impactTime ) * expectedSpeed ), 2e-5 );
		ENSURE_SMALL( r3Body_GetSpeed( ball ) - expectedSpeed, 2e-6 );
		ENSURE_SMALL( r3Body_GetSpeed( wall ) - 20.0, 1e-8 );
		// The body is at rest before impact and advances its spin at the outgoing
		// proper-time rate for the rest of this same substep.
		double beta = expectedSpeed / c;
		double spinAngle = impactTime + ( 0.25 - impactTime ) * sqrt( 1.0 - beta * beta );
		r3Vec3 axis = r3RotateVector( r3Body_GetRotation( ball ), r3Vec3_axisX );
		ENSURE_SMALL( axis.x - cos( spinAngle ), 2e-6 );
		ENSURE_SMALL( axis.y - sin( spinAngle ), 2e-6 );
		ENSURE_SMALL( r3Body_GetProperTime( ball ) - spinAngle, 2e-6 );
		ENSURE_SMALL( r3Body_GetInternalEnergy( ball ) - expectedHeat, 2e-6 );
		r3EnergyBudget budget = r3World_GetEnergyBudget( world );
		ENSURE_SMALL( budget.heatAdded - expectedHeat, 2e-6 );
		ENSURE_SMALL( r3Body_GetTotalEnergy( ball ) - incoming - budget.externalWork, 2e-6 );
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 1 && R3_ID_EQUALS( events.hitEvents[0].shapeIdA, wallShape ) &&
				R3_ID_EQUALS( events.hitEvents[0].shapeIdB, ballShape ) );
		ENSURE_SMALL( events.hitEvents[0].normal.x - 1.0f, 1e-5 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int KinematicWallMaterialTest( void )
{
	// Oblique sliding, a conveyor at a swept sleeping body, rolling resistance,
	// and inelastic impacts with and without energy accounting.
	for ( int trial = 0; trial < 6; ++trial )
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = trial != 3;
		def.enableSleep = trial == 1;
		r3WorldId world = r3CreateWorld( &def );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.enableHitEvents = true;
		shapeDef.baseMaterial.friction = trial == 2 ? 0.0f : 0.4f;
		shapeDef.baseMaterial.restitution = trial == 5 ? 0.0f : ( trial >= 3 ? 0.4f : 1.0f );
		shapeDef.baseMaterial.rollingResistance = trial == 2 ? 0.006f : 0.0f;
		// The normal component should be projected out.
		shapeDef.baseMaterial.tangentVelocity =
			( trial == 1 || trial == 5 ) ? (r3Vec3){ 40.0f, 6.0f, 0.0f } : r3Vec3_zero;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;
		bodyDef.linearVelocity.x = 20.0f;
		r3BodyId wall = r3CreateBody( world, &bodyDef );
		r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
		r3ShapeId wallShape = r3CreateHullShape( wall, &shapeDef, &box.base );

		bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = 4.0;
		bodyDef.isAwake = trial != 1;
		bodyDef.isBullet = trial >= 2;
		bodyDef.linearVelocity.y = trial == 0 || trial == 3 || trial == 4 ? 6.0f : 0.0f;
		bodyDef.angularVelocity.z = ( trial == 2 || trial == 4 ) ? 3.0f : 0.0f;
		r3BodyId ball = r3CreateBody( world, &bodyDef );
		shapeDef.baseMaterial.tangentVelocity = r3Vec3_zero;
		shapeDef.baseMaterial.rollingResistance = 0.0f;
		r3Sphere sphere = { .radius = 0.5f };
		r3ShapeId ballShape = r3CreateSphereShape( ball, &shapeDef, &sphere );
		ENSURE( trial != 1 || !r3Body_IsAwake( ball ) );

		float dt = 0.20f;
		r3World_Step( world, dt, 1 );
		ENSURE( r3Body_IsAwake( ball ) );
		ENSURE_SMALL( r3Body_GetPosition( wall ).x - 20.0 * dt, 2e-6 );
		ENSURE( r3Body_GetPosition( ball ).x >
				r3Body_GetPosition( wall ).x + ( trial == 5 ? 0.98 : 1.1 ) );
		ENSURE( r3Body_GetLinearVelocity( ball ).x > ( trial == 5 ? 19.99f : 20.0f ) );
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 1 );
		const r3ContactHitEvent* hit = events.hitEvents;
		ENSURE( hit->hasImpactTime && hit->impactTime > 0.15 && hit->impactTime < 0.152 );
		ENSURE( R3_ID_EQUALS( hit->shapeIdA, wallShape ) &&
				R3_ID_EQUALS( hit->shapeIdB, ballShape ) );
		ENSURE_SMALL( hit->normal.x - 1.0, 1e-5 );
		ENSURE( hit->approachSpeed > 19.9f );
		r3Vec3 v = r3Body_GetLinearVelocity( ball );
		r3Vec3 spin = r3Body_GetAngularVelocity( ball );
		if ( trial == 0 || trial == 3 || trial == 4 )
		{
			ENSURE( v.y < 5.0f && v.y > 0.0f && spin.z > 1.0f );
		}
		else if ( trial == 1 || trial == 5 )
		{
			ENSURE( v.y > 1.0f && v.y < 6.0f && spin.z < -1.0f );
			ENSURE( r3Body_GetRotation( ball ).v.z < -0.02f );
		}
		else
		{
			ENSURE( fabsf( v.y ) < 1e-5f && spin.z > 0.0f && spin.z < 2.0f );
			// Apply the old spin before TOI and the reduced spin on the residual drift.
			double angle =
				3.0 * hit->impactTime + spin.z * ( r3Body_GetProperTime( ball ) - hit->impactTime );
			ENSURE_SMALL( r3Body_GetRotation( ball ).v.z - sin( 0.5 * angle ), 2e-6 );
		}

		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int reason = 0; reason < r3_relativityFallbackReasonCount; ++reason )
		{
			ENSURE( report.entries[reason].classicalCount == 0 &&
					report.entries[reason].skippedCount == 0 );
		}
		if ( def.enableEnergyAccounting )
		{
			r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
			ENSURE( audit.valid && audit.heatAdded > 0.01 && audit.externalWork > 0.0 );
			ENSURE_SMALL( audit.unresolvedEnergy, 4e-5 );
			ENSURE_SMALL( audit.heatAdded - r3Body_GetInternalEnergy( ball ), 1e-8 );
			if ( trial == 1 )
			{
				ENSURE( audit.speedCapLoss > 0.0 );
				// No initial tangential slip and no prescribed wall translation along y.
				// The surface drive does work on the ball's acquired y momentum.
				double expectedWork =
					20.0 * audit.after.momentum[0] + 6.0 * audit.after.momentum[1];
				ENSURE_SMALL( audit.externalWork - expectedWork, 1e-5 );
			}
		}
		else
		{
			ENSURE( r3Body_GetInternalEnergy( ball ) == 0.0 );
		}
		if ( trial == 5 )
		{
			// Load the contact after an inelastic swept hit while the conveyor
			// continues to run through the persistent contact solver.
			r3Pos position = r3Body_GetPosition( ball );
			position.x = r3Body_GetPosition( wall ).x + 0.978;
			r3Body_SetTransform( ball, position, r3Body_GetRotation( ball ) );
			r3Body_ApplyForceToCenter( ball, (r3Vec3){ -20.0f, 0.0f, 0.0f }, true );
			r3World_Step( world, 1.0f / 64.0f, 1 );
			ENSURE( r3Body_GetLinearVelocity( ball ).x > 19.9f );
			report = r3World_GetRelativityFallbackReport( world );
			for ( int reason = 0; reason < r3_relativityFallbackReasonCount; ++reason )
			{
				ENSURE( report.entries[reason].classicalCount == 0 &&
						report.entries[reason].skippedCount == 0 );
			}
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int SweptImpactIntoTouchingPairTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.enableHitEvents = true;
	r3BoxHull cube = r3MakeBoxHull( 0.0625f, 0.0625f, 0.0625f );
	const float offsets[] = { -0.25f, 0.0f, 0.125f };
	r3BodyId bodies[3];
	for ( int i = 0; i < 3; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = offsets[i];
		bodyDef.linearVelocity.x = i == 0 ? 3.0f : 0.0f;
		bodies[i] = r3CreateBody( world, &bodyDef );
		r3CreateHullShape( bodies[i], &shapeDef, &cube.base );
	}

	double energy = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		energy += r3Body_GetTotalEnergy( bodies[i] );
	}
	r3World_Step( world, 0.125f, 1 );
	ENSURE( r3World_GetContactEvents( world ).hitCount == 2 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[0] ).x, 1e-6 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[1] ).x, 1e-6 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( bodies[2] ).x - 3.0, 1e-6 );
	ENSURE( r3Body_GetPosition( bodies[2] ).x - r3Body_GetPosition( bodies[1] ).x > 0.125f );
	double outgoingEnergy = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		outgoingEnergy += r3Body_GetTotalEnergy( bodies[i] );
	}
	ENSURE_SMALL( outgoingEnergy - energy, 1e-10 );
	r3DestroyWorld( world );
	return 0;
}

static int CloseInelasticConvexImpactTest( void )
{
	const float gaps[] = { 0.00025f, 0.001f };
	double firstHeat = 0.0;
	for ( int i = 0; i < 2; ++i )
	{
		r3WorldDef def = ImpactWorldDef();
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.4f;
		shapeDef.enableHitEvents = true;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.linearVelocity.x = 80.0f;
		r3BodyId incoming = r3CreateBody( world, &bodyDef );
		bodyDef.linearVelocity.x = 0.0f;
		bodyDef.position.x = 0.8f + gaps[i];
		r3BodyId target = r3CreateBody( world, &bodyDef );
		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3CreateHullShape( incoming, &shapeDef, &cube.base );
		r3CreateHullShape( target, &shapeDef, &cube.base );
		double energy = r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target );
		double momentum = r3Body_GetMomentum( incoming ).x;
		r3World_Step( world, 0.01f, 1 );
		double heat = r3Body_GetInternalEnergy( incoming ) + r3Body_GetInternalEnergy( target );
		ENSURE( heat > 0.0 && r3World_GetContactEvents( world ).hitCount == 1 );
		ENSURE_SMALL( r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target ) - energy,
					  1e-9 );
		ENSURE_SMALL( r3Body_GetMomentum( incoming ).x + r3Body_GetMomentum( target ).x - momentum,
					  2e-5 );
		ENSURE_SMALL( r3Body_GetSpeed( incoming ) - 100.0 / 3.0, 2e-6 );
		ENSURE_SMALL( r3Body_GetSpeed( target ) - 700.0 / 11.0, 2e-6 );
		if ( i == 0 )
		{
			firstHeat = heat;
		}
		else
		{
			ENSURE_SMALL( heat - firstHeat, 1e-9 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int StaticWallImpactBoundaryTest( void )
{
	const float starts[] = { -10.499f, -10.5f, -10.501f, -0.51f, -10.5f, -10.499f };
	for ( int i = 0; i < ARRAY_COUNT( starts ); ++i )
	{
		r3WorldDef def = ImpactWorldDef();
		def.contractShapes = false;
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.4f;
		shapeDef.enableHitEvents = true;
		if ( i == 5 )
		{
			shapeDef.filter = (r3Filter){ .groupIndex = 1 };
		}
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position.x = 0.5f;
		r3BodyId wall = r3CreateBody( world, &bodyDef );
		r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
		shapeDef.baseMaterial.friction = 0.6f;
		r3CreateHullShape( wall, &shapeDef, &box.base );
		shapeDef.baseMaterial.friction = 0.0f;
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = starts[i];
		bodyDef.linearVelocity.x = 80.0f;
		int count = i == 4 ? 2 : 1;
		r3BodyId balls[2];
		double energy[2];
		r3Sphere sphere = { .radius = 0.5f };
		for ( int j = 0; j < count; ++j )
		{
			bodyDef.position.y = j == 0 ? -1.0f : 1.0f;
			balls[j] = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( balls[j], &shapeDef, &sphere );
			energy[j] = r3Body_GetTotalEnergy( balls[j] );
		}
		int impactStep = i == 2 ? 1 : 0;
		for ( int step = 0; step <= impactStep; ++step )
		{
			r3World_Step( world, 0.125f, 1 );
			ENSURE( r3World_GetContactEvents( world ).hitCount ==
					( step == impactStep ? count : 0 ) );
		}
		for ( int j = 0; j < count; ++j )
		{
			ENSURE_SMALL( r3Body_GetSpeed( balls[j] ) - 32.0, 2e-6 );
			ENSURE_SMALL( r3Body_GetTotalEnergy( balls[j] ) - energy[j], 1e-9 );
			ENSURE( r3Body_GetInternalEnergy( balls[j] ) > 0.0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int SleepingKinematicImpactTest( void )
{
	for ( int bullet = 0; bullet < 2; ++bullet )
	{
		r3WorldDef def = ImpactWorldDef();
		def.enableSleep = true;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.enableHitEvents = true;
		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.type = r3_kinematicBody;
		wallDef.linearVelocity.x = 20.0f;
		r3BodyId wall = r3CreateBody( world, &wallDef );
		r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
		// The default mix with the spheres' zero friction is frictionless.
		shapeDef.baseMaterial.friction = 0.6f;
		r3CreateHullShape( wall, &shapeDef, &box.base );
		shapeDef.baseMaterial.friction = 0.0f;
		r3BodyDef ballDef = r3DefaultBodyDef();
		ballDef.type = r3_dynamicBody;
		ballDef.isBullet = bullet != 0;
		r3BodyId balls[2];
		r3Sphere sphere = { .radius = 0.5f };
		for ( int i = 0; i < 2; ++i )
		{
			ballDef.position = (r3Pos){ 4.0 + 2.0 * i, 2.0 * i - 1.0, 0.0 };
			balls[i] = r3CreateBody( world, &ballDef );
			r3CreateSphereShape( balls[i], &shapeDef, &sphere );
			r3Body_SetAwake( balls[i], false );
			ENSURE( !r3Body_IsAwake( balls[i] ) );
		}
		r3World_Step( world, 0.4f, 1 );
		ENSURE( r3World_GetContactEvents( world ).hitCount == 2 );
		double speed = 40.0 / 1.04;
		for ( int i = 0; i < 2; ++i )
		{
			double x = 4.0 + 2.0 * i;
			double time = ( x - 0.5 - 0.5 * sqrt( 0.96 ) ) / 20.0;
			ENSURE( r3Body_IsAwake( balls[i] ) );
			ENSURE_SMALL( r3Body_GetSpeed( balls[i] ) - speed, 2e-6 );
			ENSURE_SMALL( r3Body_GetPosition( balls[i] ).x - ( x + ( 0.4 - time ) * speed ), 2e-5 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int KickInducedConvexImpactTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId incoming = r3CreateBody( world, &bodyDef );
	bodyDef.position.x = 0.95f;
	bodyDef.linearVelocity.x = 0.0f;
	r3BodyId target = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.enableHitEvents = true;
	r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CreateHullShape( incoming, &shapeDef, &cube.base );
	r3CreateHullShape( target, &shapeDef, &cube.base );

	double energy = r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target );
	double h = 0.125;
	double momentum = 30.0 / sqrt( 0.91 );
	float force = (float)( ( momentum - 80.0 / sqrt( 0.36 ) ) / h );
	r3Body_ApplyForceToCenter( incoming, (r3Vec3){ force, 0.0f, 0.0f }, true );
	r3World_Step( world, (float)h, 1 );

	ENSURE( r3World_GetContactEvents( world ).hitCount == 1 );
	ENSURE_SMALL( r3Body_GetSpeed( incoming ), 2e-5 );
	ENSURE_SMALL( r3Body_GetSpeed( target ) - 30.0, 2e-5 );
	ENSURE_SMALL( r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target ) - energy -
					  r3World_GetEnergyBudget( world ).externalWork,
				  1e-9 );
	r3DestroyWorld( world );
	return 0;
}

static int CheckSleepingImpactCascade( bool intermediateAwake )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableSleep = true;
	r3WorldId world = r3CreateWorld( &def );
	const r3Pos positions[] = {
		{ -3.0, 0.0, 0.0 }, { 0.0, 0.6, 0.0 }, { 1.8, 2.0, 0.0 }, { 250.0, 0.0, 0.0 } };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.enableHitEvents = true;
	r3Sphere sphere = { .radius = 0.5f };
	r3BodyId bodies[4];
	double energy = 0.0;
	for ( int i = 0; i < 4; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = positions[i];
		bodyDef.isAwake = i == 0 || ( i == 1 && intermediateAwake );
		bodyDef.linearVelocity.x = i == 0 ? 40.0f : 0.0f;
		bodies[i] = r3CreateBody( world, &bodyDef );
		r3CreateSphereShape( bodies[i], &shapeDef, &sphere );
		energy += r3Body_GetTotalEnergy( bodies[i] );
	}
	double momentum = r3Body_GetMomentum( bodies[0] ).x;
	r3World_Step( world, 0.2f, 1 );

	ENSURE( r3World_GetContactEvents( world ).hitCount == 2 );
	ENSURE( r3Body_IsAwake( bodies[1] ) && r3Body_IsAwake( bodies[2] ) &&
			!r3Body_IsAwake( bodies[3] ) );
	ENSURE( r3Body_GetSpeed( bodies[2] ) > 30.0 );
	double outgoingEnergy = 0.0, px = 0.0, py = 0.0;
	for ( int i = 0; i < 4; ++i )
	{
		outgoingEnergy += r3Body_GetTotalEnergy( bodies[i] );
		r3Vec3 p = r3Body_GetMomentum( bodies[i] );
		px += p.x;
		py += p.y;
	}
	ENSURE_SMALL( outgoingEnergy - energy, 1e-9 );
	ENSURE_SMALL( px - momentum, 2e-6 );
	ENSURE_SMALL( py, 2e-6 );
	r3DestroyWorld( world );
	return 0;
}

static int SleepingImpactCascadeTest( void )
{
	ENSURE( CheckSleepingImpactCascade( false ) == 0 );
	ENSURE( CheckSleepingImpactCascade( true ) == 0 );
	return 0;
}

static int KinematicMeshContactHandoffTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity.y = 20.0f;
	r3BodyId wall = r3CreateBody( world, &bodyDef );
	r3Vec3 vertices[] = { { -3, 0, -3 }, { -3, 0, 3 }, { 3, 0, -3 }, { 3, 0, 3 } };
	int32_t indices[] = { 0, 1, 2, 3, 2, 1 };
	r3MeshDef meshDef = {
		.vertices = vertices,
		.stride = sizeof( r3Vec3 ),
		.indices = indices,
		.vertexCount = 4,
		.triangleCount = 2,
	};
	r3MeshData* mesh = r3CreateMesh( &meshDef, NULL, 0 );
	ENSURE( mesh != NULL );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableHitEvents = true;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	r3CreateMeshShape( wall, &shapeDef, mesh, r3Vec3_one );
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.y = 0.506f;
	r3BodyId ball = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( ball, &shapeDef, &sphere );
	r3World_Step( world, 0.125f, 1 );

	ENSURE( r3World_GetContactEvents( world ).hitCount == 1 );
	ENSURE_SMALL( r3Body_GetSpeed( ball ) - 40.0, 2e-6 );
	ENSURE( r3Body_GetPosition( ball ).y > r3Body_GetPosition( wall ).y + sphere.radius );
	r3DestroyWorld( world );
	r3DestroyMesh( mesh );
	return 0;
}

static int CheckWallKickImpact( int wallType )
{
	for ( int useSphere = 0; useSphere < 2; ++useSphere )
	{
		r3WorldDef def = ImpactWorldDef();
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.enableHitEvents = true;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position.x = 0.95f;
		double wallSpeed = wallType == 2 ? -5.0 : 0.0;
		if ( wallType == 2 )
		{
			bodyDef.type = r3_kinematicBody;
			bodyDef.linearVelocity.x = (float)wallSpeed;
		}
		r3BodyId wall = r3CreateBody( world, &bodyDef );
		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3MeshData* mesh = NULL;
		if ( wallType == 1 )
		{
			r3Vec3 vertices[] = {
				{ -0.5f, -2, -2 }, { -0.5f, -2, 2 }, { -0.5f, 2, -2 }, { -0.5f, 2, 2 } };
			int32_t indices[] = { 0, 1, 2, 3, 2, 1 };
			r3MeshDef meshDef = {
				.vertices = vertices,
				.stride = sizeof( r3Vec3 ),
				.indices = indices,
				.vertexCount = 4,
				.triangleCount = 2,
			};
			mesh = r3CreateMesh( &meshDef, NULL, 0 );
			ENSURE( mesh != NULL );
			r3CreateMeshShape( wall, &shapeDef, mesh, r3Vec3_one );
		}
		else
		{
			r3CreateHullShape( wall, &shapeDef, &cube.base );
		}
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = 0.0f;
		bodyDef.linearVelocity.x = 80.0f;
		r3BodyId visitor = r3CreateBody( world, &bodyDef );
		if ( useSphere )
		{
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( visitor, &shapeDef, &sphere );
		}
		else
		{
			r3CreateHullShape( visitor, &shapeDef, &cube.base );
		}

		double energy = r3Body_GetTotalEnergy( visitor );
		double h = 0.125;
		double mass = r3Body_GetRestMass( visitor );
		float force = (float)( mass * ( 30.0 / sqrt( 0.91 ) - 80.0 / sqrt( 0.36 ) ) / h );
		r3Body_ApplyForceToCenter( visitor, (r3Vec3){ force, 0.0f, 0.0f }, true );
		r3World_Step( world, (float)h, 1 );

		ENSURE( r3World_GetContactEvents( world ).hitCount == 1 );
		double wallFrameSpeed = ( 30.0 - wallSpeed ) / ( 1.0 - 30.0 * wallSpeed / ( c * c ) );
		double reflected =
			( wallSpeed - wallFrameSpeed ) / ( 1.0 - wallFrameSpeed * wallSpeed / ( c * c ) );
		ENSURE_SMALL( r3Body_GetLinearVelocity( visitor ).x - reflected, 2e-5 );
		ENSURE_SMALL( r3Body_GetPosition( visitor ).x - h * reflected, 2e-5 );
		ENSURE_SMALL( r3Body_GetTotalEnergy( visitor ) - energy -
						  r3World_GetEnergyBudget( world ).externalWork,
					  2e-9 );
		r3DestroyWorld( world );
		if ( mesh != NULL )
		{
			r3DestroyMesh( mesh );
		}
	}
	return 0;
}

static int WallKickImpactTest( void )
{
	ENSURE( CheckWallKickImpact( 0 ) == 0 );
	ENSURE( CheckWallKickImpact( 1 ) == 0 );
	ENSURE( CheckWallKickImpact( 2 ) == 0 );
	return 0;
}

static int StaticWallRedirectsToSleepingTargetTest( void )
{
	r3WorldDef def = ImpactWorldDef();
	def.enableSleep = true;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.position.x = 0.5f;
	r3BodyId wall = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.enableHitEvents = true;
	r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
	r3CreateHullShape( wall, &shapeDef, &box.base );

	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -2.0f;
	bodyDef.linearVelocity.x = 40.0f;
	r3BodyId incoming = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( incoming, &shapeDef, &sphere );
	bodyDef.position.x = -4.0f;
	bodyDef.linearVelocity.x = 0.0f;
	bodyDef.isAwake = false;
	r3BodyId target = r3CreateBody( world, &bodyDef );
	r3CreateSphereShape( target, &shapeDef, &sphere );

	r3World_Step( world, 0.2f, 1 );
	ENSURE( r3World_GetContactEvents( world ).hitCount == 2 && r3Body_IsAwake( target ) );
	ENSURE_SMALL( r3Body_GetSpeed( incoming ), 1e-8 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( target ).x + 40.0f, 2e-5 );
	r3DestroyWorld( world );
	return 0;
}

static int DistinctImpactTimesAtHighSpeedTest( void )
{
	r3Pos reference[3];
	for ( int fast = 0; fast < 2; ++fast )
	{
		float scale = fast ? 100000.0f : 1.0f;
		r3WorldDef def = ImpactWorldDef();
		def.speedOfLight *= scale;
		def.maximumLinearSpeed = 80.0f * scale;
		r3WorldId world = r3CreateWorld( &def );
		double spacing = 0.5 + 0.5 * sqrt( 0.91 );
		const double positions[] = { -spacing - 0.2, 0.0, spacing + 0.38 };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.enableHitEvents = true;
		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3BodyId bodies[3];
		for ( int i = 0; i < 3; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position.x = positions[i];
			bodyDef.linearVelocity.x = ( 1 - i ) * 30.0f * scale;
			bodies[i] = r3CreateBody( world, &bodyDef );
			r3CreateHullShape( bodies[i], &shapeDef, &cube.base );
		}
		r3World_Step( world, 0.03f / scale, 1 );
		r3ContactEvents events = r3World_GetContactEvents( world );
		ENSURE( events.hitCount == 3 );
		ENSURE_SMALL( events.hitEvents[1].approachSpeed / scale - 60.0, 1e-5 );
		for ( int i = 0; i < 3; ++i )
		{
			r3Pos position = r3Body_GetPosition( bodies[i] );
			if ( fast )
			{
				ENSURE_SMALL( position.x - reference[i].x, 2e-6 );
			}
			else
			{
				reference[i] = position;
			}
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int SimultaneousSleepingTargetsTest( void )
{
	double referenceSpeed = 0.0;
	for ( int sleeping = 0; sleeping < 2; ++sleeping )
	{
		r3WorldDef def = ImpactWorldDef();
		def.enableSleep = true;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.enableHitEvents = true;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.linearVelocity.x = 20.0f;
		r3BodyId incoming = r3CreateBody( world, &bodyDef );
		r3BoxHull box = r3MakeBoxHull( 0.25f, 2.0f, 2.0f );
		r3CreateHullShape( incoming, &shapeDef, &box.base );
		r3BodyId receivers[2];
		r3Sphere sphere = { .radius = 0.25f };
		bodyDef.linearVelocity = r3Vec3_zero;
		bodyDef.isAwake = sleeping == 0;
		for ( int i = 0; i < 2; ++i )
		{
			bodyDef.position = (r3Pos){ 2.0, 2.0 * i - 1.0, 0.0 };
			receivers[i] = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( receivers[i], &shapeDef, &sphere );
			ENSURE( r3Body_IsAwake( receivers[i] ) == !sleeping );
		}

		r3MassData massData = r3Body_GetMassData( incoming );
		massData.mass = r3Body_GetMass( receivers[0] );
		r3Body_SetMassData( incoming, massData );
		double energy = r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( receivers[0] ) +
						r3Body_GetTotalEnergy( receivers[1] );
		double momentum = r3Body_GetMomentum( incoming ).x;
		r3World_Step( world, 0.4f, 1 );
		ENSURE( r3World_GetContactEvents( world ).hitCount == 2 );
		ENSURE( r3Body_IsAwake( receivers[0] ) && r3Body_IsAwake( receivers[1] ) );
		ENSURE_SMALL( r3Body_GetSpeed( receivers[0] ) - r3Body_GetSpeed( receivers[1] ), 2e-6 );
		if ( sleeping )
		{
			ENSURE_SMALL( r3Body_GetSpeed( receivers[0] ) - referenceSpeed, 2e-6 );
		}
		else
		{
			referenceSpeed = r3Body_GetSpeed( receivers[0] );
		}
		ENSURE_SMALL( r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( receivers[0] ) +
						  r3Body_GetTotalEnergy( receivers[1] ) - energy,
					  1e-9 );
		ENSURE_SMALL( (double)r3Body_GetMomentum( incoming ).x +
						  r3Body_GetMomentum( receivers[0] ).x +
						  r3Body_GetMomentum( receivers[1] ).x - momentum,
					  2e-6 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int SleepingTargetAfterTwoWallReflectionsTest( void )
{
	const int substeps[] = { 1, 4 };
	for ( int n = 0; n < ARRAY_COUNT( substeps ); ++n )
	{
		r3Pos referencePosition = r3Pos_zero;
		double referenceSpeed = 0.0;
		for ( int sleeping = 0; sleeping < 2; ++sleeping )
		{
			r3WorldDef def = ImpactWorldDef();
			def.enableSleep = true;
			def.workerCount = sleeping ? 4 : 1;
			r3WorldId world = r3CreateWorld( &def );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.friction = 0.0f;
			shapeDef.baseMaterial.restitution = 1.0f;
			shapeDef.enableHitEvents = true;
			r3BoxHull box = r3MakeBoxHull( 0.25f, 8.0f, 2.0f );
			r3BodyDef wallDef = r3DefaultBodyDef();
			wallDef.position.x = 2.25;
			r3BodyId right = r3CreateBody( world, &wallDef );
			r3CreateHullShape( right, &shapeDef, &box.base );
			wallDef.position.x = -2.25;
			r3BodyId left = r3CreateBody( world, &wallDef );
			r3CreateHullShape( left, &shapeDef, &box.base );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.linearVelocity = (r3Vec3){ 20.0f, 8.0f, 0.0f };
			r3Sphere sphere = { .radius = 0.25f };
			r3BodyId incoming = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( incoming, &shapeDef, &sphere );
			bodyDef.linearVelocity = r3Vec3_zero;
			bodyDef.isAwake = sleeping == 0;
			bodyDef.position = (r3Pos){ 0.0, 2.808, 0.0 };
			r3BodyId target = r3CreateBody( world, &bodyDef );
			r3ShapeId targetShape = r3CreateSphereShape( target, &shapeDef, &sphere );
			ENSURE( r3Body_IsAwake( target ) == !sleeping );

			const float dt = 0.4f;
			double energy = r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target );
			r3World_Step( world, dt, substeps[n] );
			ENSURE( r3World_GetContactEvents( world ).hitCount == 3 );
			ENSURE( r3Body_IsAwake( target ) );
			ENSURE( r3Body_GetSpeed( target ) > 20.0 );
			ENSURE( r3Body_GetProperTime( target ) < dt );
			ENSURE_SMALL( r3Body_GetTotalEnergy( incoming ) + r3Body_GetTotalEnergy( target ) -
							  energy,
						  1e-8 );

			r3Pos position = r3Body_GetPosition( target );
			r3RayResult hit =
				r3World_CastRayClosest( world, (r3Pos){ position.x, position.y, position.z + 1.0 },
										(r3Vec3){ 0, 0, -2 }, r3DefaultQueryFilter() );
			ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, targetShape ) );
			r3BodyEvents moves = r3World_GetBodyEvents( world );
			ENSURE( moves.moveCount == 2 );
			if ( sleeping )
			{
				ENSURE_SMALL( position.x - referencePosition.x, 2e-6 );
				ENSURE_SMALL( position.y - referencePosition.y, 2e-6 );
				ENSURE_SMALL( r3Body_GetSpeed( target ) - referenceSpeed, 2e-6 );
			}
			else
			{
				referencePosition = position;
				referenceSpeed = r3Body_GetSpeed( target );
			}
			r3DestroyWorld( world );
		}
	}
	return 0;
}

static int SweptFrictionHandoffTest( void )
{
	for ( int sleeping = 0; sleeping < 2; ++sleeping )
	{
		for ( int bullet = 0; bullet < 2; ++bullet )
		{
			r3WorldDef def = ImpactWorldDef();
			def.enableSleep = true;
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			r3WorldId world = r3CreateWorld( &def );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.friction = 0.5f;
			r3Sphere sphere = { .radius = 0.5f };
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position.x = -4.0;
			bodyDef.linearVelocity = (r3Vec3){ 40.0f, 1.0f, 0.0f };
			bodyDef.isBullet = bullet != 0;
			r3BodyId a = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( a, &shapeDef, &sphere );
			bodyDef.position = r3Pos_zero;
			bodyDef.linearVelocity = r3Vec3_zero;
			bodyDef.isBullet = false;
			bodyDef.isAwake = sleeping == 0;
			r3BodyId b = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( b, &shapeDef, &sphere );

			double px = r3Body_GetEnergyMomentumV1( a ).momentum[0];
			r3World_Step( world, 0.2f, 4 );
			ENSURE( r3Body_IsAwake( b ) );
			ENSURE( r3Body_GetPosition( a ).x < -0.8 );
			ENSURE( r3Body_GetEnergyMomentumV1( a ).momentum[0] == px );
			ENSURE( r3Body_GetEnergyMomentumV1( b ).momentum[0] == 0.0 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			ENSURE( report.entries[r3_fallbackContinuousPoseClamp].skippedCount == 0 );

			r3World_Step( world, 1.0f / 60.0f, 4 );
			ENSURE( r3Body_GetLinearVelocity( b ).x > 1.0f );
			ENSURE_SMALL( r3Body_GetEnergyMomentumV1( a ).momentum[0] +
							  r3Body_GetEnergyMomentumV1( b ).momentum[0] - px, 1e-9 );
			ENSURE( r3Body_GetInternalEnergy( a ) + r3Body_GetInternalEnergy( b ) > 0.0 );
			r3DestroyWorld( world );
		}
	}
	return 0;
}

typedef struct SweptPreSolve
{
	bool allow;
	bool sawImpact;
} SweptPreSolve;

static bool TestSweptPreSolve( r3ShapeId a, r3ShapeId b, r3Pos point, r3Vec3 normal, void* context )
{
	(void)a;
	(void)b;
	SweptPreSolve* test = context;
	test->sawImpact = test->sawImpact || ( point.x > -0.6 && point.x < -0.4 && fabsf( normal.x ) > 0.99f );
	return test->allow;
}

static int PreSolveSweptImpactTest( void )
{
	for ( int kinematic = 0; kinematic < 2; ++kinematic )
	{
		for ( int allow = 0; allow < 2; ++allow )
		{
			r3WorldDef def = ImpactWorldDef();
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			r3WorldId world = r3CreateWorld( &def );
			SweptPreSolve callback = { .allow = allow != 0 };
			r3World_SetPreSolveCallback( world, TestSweptPreSolve, &callback );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.friction = kinematic ? 0.4f : 0.0f;
			shapeDef.baseMaterial.tangentVelocity.y = kinematic ? 5.0f : 0.0f;
			shapeDef.baseMaterial.restitution = 1.0f;
			shapeDef.enablePreSolveEvents = true;
			shapeDef.enableHitEvents = true;
			r3Sphere sphere = { .radius = 0.5f };
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = kinematic ? r3_kinematicBody : r3_dynamicBody;
			r3BodyId target = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( target, &shapeDef, &sphere );
			shapeDef.baseMaterial.tangentVelocity.y = 0.0f;
			bodyDef.type = r3_dynamicBody;
			bodyDef.position.x = -4.0;
			bodyDef.linearVelocity.x = 40.0f;
			r3BodyId incoming = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( incoming, &shapeDef, &sphere );

			r3World_Step( world, 0.2f, 4 );
			ENSURE( callback.sawImpact );
			r3ContactEvents hits = r3World_GetContactEvents( world );
			ENSURE( hits.hitCount == allow );
			if ( allow )
			{
				ENSURE( hits.hitEvents[0].hasImpactTime );
				ENSURE( kinematic ? r3Body_GetLinearVelocity( incoming ).x < -39.0f &&
										r3Body_GetLinearVelocity( incoming ).y > 1.0f
								  : r3Body_GetLinearVelocity( target ).x > 39.0f );
			}
			else
			{
				ENSURE( r3Body_GetPosition( incoming ).x > 3.9 );
				ENSURE( r3Body_GetLinearVelocity( incoming ).y == 0.0f );
			}
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			ENSURE( report.entries[r3_fallbackContinuousPoseClamp].skippedCount == 0 );
			r3DestroyWorld( world );
		}
	}
	return 0;
}

static int FilterJointSweptImpactTest( void )
{
	for ( int filterTarget = 0; filterTarget < 2; ++filterTarget )
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		shapeDef.enableHitEvents = true;
		r3Sphere sphere = { .radius = 0.5f };
		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId unrelated = r3CreateBody( world, &bodyDef );
		bodyDef.type = r3_dynamicBody;
		r3BodyId target = r3CreateBody( world, &bodyDef );
		r3CreateSphereShape( target, &shapeDef, &sphere );
		bodyDef.position.x = -4.0;
		bodyDef.linearVelocity.x = 40.0f;
		r3BodyId incoming = r3CreateBody( world, &bodyDef );
		r3CreateSphereShape( incoming, &shapeDef, &sphere );
		r3FilterJointDef joint = r3DefaultFilterJointDef();
		joint.base.bodyIdA = incoming;
		joint.base.bodyIdB = filterTarget ? target : unrelated;
		r3CreateFilterJoint( world, &joint );
		r3World_Step( world, 0.2f, 4 );
		ENSURE( r3World_GetContactEvents( world ).hitCount == ( filterTarget ? 0 : 1 ) );
		ENSURE( filterTarget ? r3Body_GetLinearVelocity( target ).x == 0.0f : r3Body_GetLinearVelocity( target ).x > 39.0f );
		r3DestroyWorld( world );
	}
	return 0;
}

static int LinearLockContactAndJointTest( void )
{
	// 1. Sloped static wall CCD reflection with linearZ lock preserves pz == 0 and energy.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.position = (r3Pos){ 1.0, 0.0, 0.0 };
		wallDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.25f * R3_PI );
		r3BodyId wall = r3CreateBody( world, &wallDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		r3BoxHull box = r3MakeBoxHull( 0.2f, 2.0f, 2.0f );
		r3CreateHullShape( wall, &shapeDef, &box.base );

		r3BodyDef moverDef = r3DefaultBodyDef();
		moverDef.type = r3_dynamicBody;
		moverDef.position = (r3Pos){ -3.0, 0.0, 0.0 };
		moverDef.linearVelocity = (r3Vec3){ 40.0f, 0.0f, 6.0f };
		moverDef.isBullet = true;
		r3BodyId mover = r3CreateBody( world, &moverDef );
		shapeDef.density = 1.0f;
		shapeDef.enableHitEvents = true;
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( mover, &shapeDef, &sphere );
		r3EnergyMomentumV1 beforeLock = r3Body_GetEnergyMomentumV1( mover );
		r3Body_SetMotionLocks( mover, (r3MotionLocks){ .linearZ = true } );
		r3EnergyMomentumV1 afterLock = r3Body_GetEnergyMomentumV1( mover );
		ENSURE( beforeLock.momentum[2] > 1.0 && afterLock.momentum[2] == 0.0 );
		ENSURE( beforeLock.momentum[0] == afterLock.momentum[0] );

		r3World_Step( world, 0.2f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		r3Vec3 v = r3Body_GetLinearVelocity( mover );
		ENSURE( v.x < -39.0f );
		ENSURE_SMALL( v.z, 1e-6 );
		ENSURE_SMALL( r3Body_GetEnergyMomentumV1( mover ).momentum[2], 1e-9 );
		ENSURE_SMALL( r3Body_GetPosition( mover ).z, 1e-6 );
		r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
		ENSURE( audit.valid );
		ENSURE_SMALL( audit.unresolvedEnergy, 1e-8 );
		ENSURE( r3World_GetContactEvents( world ).hitCount == 1 );
		r3DestroyWorld( world );
	}

	// 2. Moving kinematic wall CCD with linearZ lock + friction/conveyor/rolling + energy audit.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.type = r3_kinematicBody;
		wallDef.position = (r3Pos){ 0.0, 0.0, 0.0 };
		wallDef.linearVelocity = (r3Vec3){ 5.0f, 0.0f, 0.0f };
		r3BodyId wall = r3CreateBody( world, &wallDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.restitution = 0.5f;
		shapeDef.baseMaterial.friction = 0.3f;
		shapeDef.baseMaterial.rollingResistance = 0.005f;
		shapeDef.baseMaterial.tangentVelocity = (r3Vec3){ 0.0f, 3.0f, 0.0f };
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( wall, &shapeDef, &sphere );

		r3BodyDef moverDef = r3DefaultBodyDef();
		moverDef.type = r3_dynamicBody;
		moverDef.position = (r3Pos){ -4.0, 0.0, 0.0 };
		moverDef.linearVelocity = (r3Vec3){ 40.0f, 0.0f, 0.0f };
		moverDef.motionLocks.linearZ = true;
		r3BodyId mover = r3CreateBody( world, &moverDef );
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.tangentVelocity = r3Vec3_zero;
		shapeDef.enableHitEvents = true;
		r3CreateSphereShape( mover, &shapeDef, &sphere );

		r3World_Step( world, 0.2f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		r3Vec3 v = r3Body_GetLinearVelocity( mover );
		ENSURE( v.x < -10.0f );
		ENSURE( v.y > 0.5f );
		ENSURE_SMALL( v.z, 1e-6 );
		ENSURE( r3LengthSquared( r3Body_GetAngularVelocity( mover ) ) > 0.0f );
		ENSURE( r3Body_GetInternalEnergy( mover ) > 0.0 );
		r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
		ENSURE( audit.valid );
		ENSURE( audit.heatAdded > 0.0 );
		ENSURE_SMALL( audit.unresolvedEnergy, 1e-8 );
		ENSURE( r3World_GetContactEvents( world ).hitCount == 1 );
		r3DestroyWorld( world );
	}

	// 3. Persistent off-center contact + distance joint with linearZ lock.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = true;
		def.enableContinuous = false;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef staticDef = r3DefaultBodyDef();
		r3BodyId ground = r3CreateBody( world, &staticDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.restitution = 0.0f;
		shapeDef.baseMaterial.friction = 0.2f;
		r3BoxHull floorBox = r3MakeBoxHull( 4.0f, 0.5f, 4.0f );
		r3CreateHullShape( ground, &shapeDef, &floorBox.base );

		staticDef.position = (r3Pos){ 2.0, 2.0, 2.0 };
		r3BodyId anchor = r3CreateBody( world, &staticDef );

		r3BodyDef boxDef = r3DefaultBodyDef();
		boxDef.type = r3_dynamicBody;
		boxDef.position = (r3Pos){ 0.0, 0.95, 0.0 };
		boxDef.linearVelocity = (r3Vec3){ 0.0f, -4.0f, 0.0f };
		boxDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.2f );
		boxDef.motionLocks.linearZ = true;
		r3BodyId boxBody = r3CreateBody( world, &boxDef );
		shapeDef.density = 1.0f;
		r3BoxHull bodyHull = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3CreateHullShape( boxBody, &shapeDef, &bodyHull.base );

		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = anchor;
		joint.base.bodyIdB = boxBody;
		joint.length = 2.0f;
		joint.enableSpring = true;
		joint.hertz = 4.0f;
		joint.dampingRatio = 0.5f;
		r3CreateDistanceJoint( world, &joint );

		for ( int s = 0; s < 16; ++s )
		{
			r3World_Step( world, 1.0f / 60.0f, 4 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}
		}
		ENSURE_SMALL( r3Body_GetPosition( boxBody ).z, 1e-6 );
		ENSURE_SMALL( r3Body_GetEnergyMomentumV1( boxBody ).momentum[2], 1e-9 );
		ENSURE( r3Body_GetPosition( boxBody ).y > 0.7 );
		ENSURE( r3LengthSquared( r3Body_GetAngularVelocity( boxBody ) ) > 0.0f );
		r3DestroyWorld( world );
	}
	return 0;
}

static int CoupledContactJointTest( void )
{
	// 1. Coupled contact + distance joint island solves together without fallback.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.gravityModel = r3_gravityModelUniformForce;
		def.gravity = (r3Vec3){ 0.0f, -10.0f, 0.0f };
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef staticDef = r3DefaultBodyDef();
		r3BodyId ground = r3CreateBody( world, &staticDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.3f;
		r3BoxHull floorBox = r3MakeBoxHull( 6.0f, 0.5f, 6.0f );
		r3CreateHullShape( ground, &shapeDef, &floorBox.base );

		staticDef.position = (r3Pos){ 0.0, 3.0, 0.0 };
		r3BodyId pivot = r3CreateBody( world, &staticDef );

		r3BodyDef ballDef = r3DefaultBodyDef();
		ballDef.type = r3_dynamicBody;
		ballDef.position = (r3Pos){ 0.0, 1.0, 0.0 };
		ballDef.linearVelocity = (r3Vec3){ 4.0f, -2.0f, 0.0f };
		r3BodyId a = r3CreateBody( world, &ballDef );
		shapeDef.density = 1.0f;
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( a, &shapeDef, &sphere );

		ballDef.position = (r3Pos){ 2.0, 1.0, 0.0 };
		ballDef.linearVelocity = r3Vec3_zero;
		r3BodyId b = r3CreateBody( world, &ballDef );
		r3CreateSphereShape( b, &shapeDef, &sphere );

		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = pivot;
		joint.base.bodyIdB = a;
		joint.length = 2.0f;
		r3CreateDistanceJoint( world, &joint );

		joint.base.bodyIdA = a;
		joint.base.bodyIdB = b;
		joint.length = 2.0f;
		r3CreateDistanceJoint( world, &joint );

		for ( int s = 0; s < 30; ++s )
		{
			r3World_Step( world, 1.0f / 60.0f, 4 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}
		}
		ENSURE( r3Body_GetPosition( a ).y >= 0.95 );
		ENSURE( r3Body_GetPosition( b ).y >= 0.95 );
		ENSURE( r3Body_GetLinearVelocity( b ).x > 0.5f );
		double span =
			r3Distance( r3ToVec3( r3Body_GetPosition( a ) ), r3ToVec3( r3Body_GetPosition( b ) ) );
		ENSURE_SMALL( span - 2.0, 0.05 );
		r3DestroyWorld( world );
	}

	// 2. Swept impact on a jointed body wakes a sleeping partner and shares momentum via handoff.
	{
		for ( int sleeping = 0; sleeping < 2; ++sleeping )
		{
			r3WorldDef def = ImpactWorldDef();
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			def.enableSleep = true;
			r3WorldId world = r3CreateWorld( &def );

			r3BodyDef staticDef = r3DefaultBodyDef();
			staticDef.position = (r3Pos){ 4.0, 0.0, 0.0 };
			r3BodyId wall = r3CreateBody( world, &staticDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.restitution = 0.0f;
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( wall, &shapeDef, &sphere );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = (r3Pos){ 0.0, 0.0, 0.0 };
			bodyDef.linearVelocity = (r3Vec3){ 30.0f, 0.0f, 0.0f };
			r3BodyId lead = r3CreateBody( world, &bodyDef );
			shapeDef.density = 1.0f;
			r3CreateSphereShape( lead, &shapeDef, &sphere );

			bodyDef.position = (r3Pos){ -2.0, 0.0, 0.0 };
			bodyDef.linearVelocity = sleeping ? r3Vec3_zero : (r3Vec3){ 30.0f, 0.0f, 0.0f };
			bodyDef.isAwake = sleeping == 0;
			r3BodyId partner = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( partner, &shapeDef, &sphere );

			r3DistanceJointDef joint = r3DefaultDistanceJointDef();
			joint.base.bodyIdA = lead;
			joint.base.bodyIdB = partner;
			joint.length = 2.0f;
			r3CreateDistanceJoint( world, &joint );

			r3World_Step( world, 0.2f, 4 );
			ENSURE( r3Body_IsAwake( partner ) );
			ENSURE( r3Body_GetPosition( lead ).x <= 3.05 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}

			r3World_Step( world, 1.0f / 60.0f, 4 );
			ENSURE( r3Body_GetPosition( lead ).x <= 3.05 );
			ENSURE( r3Body_GetLinearVelocity( lead ).x < 5.0f );
			r3DestroyWorld( world );
		}
	}

	// 3. Jointed dynamic body struck by moving kinematic wall resolves natively with energy audit.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableEnergyAccounting = true;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef staticDef = r3DefaultBodyDef();
		staticDef.position = (r3Pos){ 0.0, 2.0, 0.0 };
		r3BodyId anchor = r3CreateBody( world, &staticDef );

		r3BodyDef bobDef = r3DefaultBodyDef();
		bobDef.type = r3_dynamicBody;
		bobDef.position = (r3Pos){ 0.0, 0.0, 0.0 };
		r3BodyId bob = r3CreateBody( world, &bobDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.restitution = 0.8f;
		shapeDef.baseMaterial.friction = 0.3f;
		shapeDef.enableHitEvents = true;
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( bob, &shapeDef, &sphere );

		r3BodyDef partnerDef = r3DefaultBodyDef();
		partnerDef.type = r3_dynamicBody;
		partnerDef.position = (r3Pos){ 0.0, 2.0, 2.0 };
		r3BodyId partner = r3CreateBody( world, &partnerDef );
		r3CreateSphereShape( partner, &shapeDef, &sphere );

		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = anchor;
		joint.base.bodyIdB = bob;
		joint.length = 2.0f;
		r3CreateDistanceJoint( world, &joint );

		joint.base.bodyIdA = bob;
		joint.base.bodyIdB = partner;
		joint.length = sqrtf( 8.0f );
		r3CreateDistanceJoint( world, &joint );

		r3BodyDef paddleDef = r3DefaultBodyDef();
		paddleDef.type = r3_kinematicBody;
		paddleDef.position = (r3Pos){ -2.5, 0.0, 0.0 };
		paddleDef.linearVelocity = (r3Vec3){ 25.0f, 0.0f, 0.0f };
		r3BodyId paddle = r3CreateBody( world, &paddleDef );
		r3BoxHull box = r3MakeBoxHull( 0.5f, 1.0f, 1.0f );
		r3CreateHullShape( paddle, &shapeDef, &box.base );

		r3World_Step( world, 0.08f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		ENSURE( r3World_GetContactEvents( world ).hitCount >= 1 );
		ENSURE( r3Length( r3Body_GetLinearVelocity( bob ) ) > 10.0f );
		ENSURE( r3Body_GetLinearVelocity( bob ).x > 5.0f );
		ENSURE( r3Length( r3Body_GetLinearVelocity( partner ) ) > 0.5f );
		r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
		ENSURE( audit.valid && audit.externalWork > 0.0 && audit.heatAdded > 0.0 );
		ENSURE_SMALL( audit.unresolvedEnergy, 1e-8 );
		r3DestroyWorld( world );
	}

	// 4. Breakable joint in a coupled contact+joint island triggers on the step contact loads it.
	{
		r3WorldDef def = ImpactWorldDef();
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.enableContinuous = false;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef staticDef = r3DefaultBodyDef();
		r3BodyId ground = r3CreateBody( world, &staticDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull floorBox = r3MakeBoxHull( 4.0f, 0.5f, 4.0f );
		r3CreateHullShape( ground, &shapeDef, &floorBox.base );

		staticDef.position = (r3Pos){ 0.0, 3.0, 0.0 };
		r3BodyId anchor = r3CreateBody( world, &staticDef );

		r3BodyDef ballDef = r3DefaultBodyDef();
		ballDef.type = r3_dynamicBody;
		ballDef.position = (r3Pos){ 0.0, 0.99, 0.0 };
		ballDef.linearVelocity = (r3Vec3){ 0.0f, -10.0f, 0.0f };
		r3BodyId ball = r3CreateBody( world, &ballDef );
		shapeDef.density = 1.0f;
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( ball, &shapeDef, &sphere );

		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = anchor;
		joint.base.bodyIdB = ball;
		joint.length = 2.0f;
		joint.base.forceThreshold = 1.0f;
		r3CreateDistanceJoint( world, &joint );

		r3World_Step( world, 1.0f / 60.0f, 4 );
		ENSURE( r3World_GetJointEvents( world ).count == 1 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int DynamicPairRollingAndConveyorTest( void )
{
	// 1. Dynamic-dynamic rolling resistance conserves four-momentum and turns spin into heat.
	{
		double referenceEnergyChange = 0.0;
		double referenceUnresolved = 0.0;
		for ( int trial = 0; trial < 2; ++trial )
		{
			r3WorldDef def = ImpactWorldDef();
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			def.enableEnergyAccounting = true;
			def.enableContinuous = false;
			r3WorldId world = r3CreateWorld( &def );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.friction = 0.0f;
			shapeDef.baseMaterial.rollingResistance = trial == 0 ? 0.0f : 0.3f;
			r3Sphere sphere = { .radius = 0.5f };

			r3BodyDef defA = r3DefaultBodyDef();
			defA.type = r3_dynamicBody;
			defA.position = (r3Pos){ 0.0, 0.0, 0.0 };
			defA.linearVelocity = (r3Vec3){ 20.0f, 0.2f, 0.0f };
			defA.angularVelocity = (r3Vec3){ 0.0f, 0.0f, 12.0f };
			r3BodyId a = r3CreateBody( world, &defA );
			r3CreateSphereShape( a, &shapeDef, &sphere );

			r3BodyDef defB = r3DefaultBodyDef();
			defB.type = r3_dynamicBody;
			defB.position = (r3Pos){ 0.0, 0.99, 0.0 };
			defB.linearVelocity = (r3Vec3){ 20.0f, -0.2f, 0.0f };
			defB.angularVelocity = (r3Vec3){ 0.0f, 0.0f, -8.0f };
			r3BodyId b = r3CreateBody( world, &defB );
			r3CreateSphereShape( b, &shapeDef, &sphere );

			float initialDeltaSpin =
				fabsf( r3Body_GetAngularVelocity( b ).z - r3Body_GetAngularVelocity( a ).z );
			r3World_Step( world, 1.0f / 60.0f, 1 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}
			r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
			ENSURE( audit.valid );
			for ( int axis = 0; axis < 3; ++axis )
			{
				ENSURE_SMALL( audit.after.momentum[axis] - audit.before.momentum[axis], 1e-9 );
			}
			if ( trial == 0 )
			{
				referenceEnergyChange = audit.energyChange;
				referenceUnresolved = audit.unresolvedEnergy;
			}
			else
			{
				float finalDeltaSpin =
					fabsf( r3Body_GetAngularVelocity( b ).z - r3Body_GetAngularVelocity( a ).z );
				ENSURE( finalDeltaSpin < initialDeltaSpin - 0.1f );
				ENSURE( audit.heatAdded > 0.0 );
				// Spin, inertia and the orientation used by the audit are floats.
				ENSURE_SMALL( audit.energyChange - referenceEnergyChange, 2e-6 );
				ENSURE_SMALL( audit.unresolvedEnergy - referenceUnresolved, 2e-6 );
			}
			r3DestroyWorld( world );
		}
	}

	// 2. Dynamic-dynamic conveyor drive conserves spatial momentum and audits drive work + heat.
	{
		double referenceEnergyChange = 0.0;
		double referenceUnresolved = 0.0;
		for ( int trial = 0; trial < 2; ++trial )
		{
			r3WorldDef def = ImpactWorldDef();
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			def.enableEnergyAccounting = true;
			def.enableContinuous = false;
			r3WorldId world = r3CreateWorld( &def );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.friction = trial == 0 ? 0.0f : 0.6f;
			r3Sphere sphere = { .radius = 0.5f };

			r3BodyDef defA = r3DefaultBodyDef();
			defA.type = r3_dynamicBody;
			defA.position = (r3Pos){ 0.0, 0.0, 0.0 };
			defA.linearVelocity = (r3Vec3){ 15.0f, 0.4f, 0.0f };
			r3BodyId a = r3CreateBody( world, &defA );
			shapeDef.baseMaterial.tangentVelocity = (r3Vec3){ 6.0f, 0.0f, 0.0f };
			r3CreateSphereShape( a, &shapeDef, &sphere );

			r3BodyDef defB = r3DefaultBodyDef();
			defB.type = r3_dynamicBody;
			defB.position = (r3Pos){ 0.0, 0.99, 0.0 };
			defB.linearVelocity = (r3Vec3){ 15.0f, -0.4f, 0.0f };
			r3BodyId b = r3CreateBody( world, &defB );
			shapeDef.baseMaterial.tangentVelocity = r3Vec3_zero;
			r3CreateSphereShape( b, &shapeDef, &sphere );

			r3World_Step( world, 1.0f / 60.0f, 1 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}
			r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
			ENSURE( audit.valid );
			for ( int axis = 0; axis < 3; ++axis )
			{
				ENSURE_SMALL( audit.after.momentum[axis] - audit.before.momentum[axis], 1e-9 );
			}
			if ( trial == 0 )
			{
				referenceEnergyChange = audit.energyChange;
				referenceUnresolved = audit.unresolvedEnergy;
			}
			else
			{
				ENSURE( r3Body_GetLinearVelocity( b ).x > 15.1f );
				ENSURE( r3Body_GetLinearVelocity( a ).x < 14.9f );
				ENSURE( audit.externalWork > 0.0 && audit.heatAdded > 0.0 );
				ENSURE_SMALL( ( audit.energyChange - referenceEnergyChange ) - audit.externalWork,
							  2e-6 );
				ENSURE_SMALL( audit.unresolvedEnergy - referenceUnresolved, 2e-6 );
			}
			r3DestroyWorld( world );
		}
	}

	// 3. Static support rolling resistance + conveyor drive in strict SR.
	{
		double referenceEnergyChange = 0.0;
		double referenceUnresolved = 0.0;
		for ( int trial = 0; trial < 2; ++trial )
		{
			r3WorldDef def = ImpactWorldDef();
			def.relativityFallbackPolicy = r3_relativityFallbackStrict;
			def.enableEnergyAccounting = true;
			def.enableContinuous = false;
			r3WorldId world = r3CreateWorld( &def );

			r3BodyDef groundDef = r3DefaultBodyDef();
			r3BodyId ground = r3CreateBody( world, &groundDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.friction = trial == 0 ? 0.0f : 0.5f;
			shapeDef.baseMaterial.rollingResistance = trial == 0 ? 0.0f : 0.3f;
			shapeDef.baseMaterial.tangentVelocity = (r3Vec3){ 7.0f, 0.0f, 0.0f };
			r3BoxHull floorBox = r3MakeBoxHull( 4.0f, 0.5f, 4.0f );
			r3CreateHullShape( ground, &shapeDef, &floorBox.base );

			r3BodyDef ballDef = r3DefaultBodyDef();
			ballDef.type = r3_dynamicBody;
			ballDef.position = (r3Pos){ 0.0, 0.99, 0.0 };
			ballDef.linearVelocity = (r3Vec3){ 0.0f, -2.0f, 0.0f };
			ballDef.angularVelocity = (r3Vec3){ 0.0f, 0.0f, 10.0f };
			r3BodyId ball = r3CreateBody( world, &ballDef );
			shapeDef.density = 1.0f;
			shapeDef.baseMaterial.tangentVelocity = r3Vec3_zero;
			r3Sphere sphere = { .radius = 0.5f };
			r3CreateSphereShape( ball, &shapeDef, &sphere );

			r3World_Step( world, 1.0f / 60.0f, 1 );
			r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
			for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
			{
				ENSURE( report.entries[i].classicalCount == 0 &&
						report.entries[i].skippedCount == 0 );
			}
			r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
			ENSURE( audit.valid );
			if ( trial == 0 )
			{
				referenceEnergyChange = audit.energyChange;
				referenceUnresolved = audit.unresolvedEnergy;
			}
			else
			{
				ENSURE( r3Body_GetLinearVelocity( ball ).x > 0.05f );
				ENSURE( audit.externalWork > 0.0 && audit.heatAdded > 0.0 );
				ENSURE_SMALL( ( audit.energyChange - referenceEnergyChange ) - audit.externalWork,
							  2e-6 );
				ENSURE_SMALL( audit.unresolvedEnergy - referenceUnresolved, 2e-6 );
			}
			r3DestroyWorld( world );
		}
	}
	return 0;
}

int RelativisticImpactTest( void )
{
	RUN_SUBTEST( ScalarBoostedObliqueTest );
	RUN_SUBTEST( HeadOnWorldImpactTest );
	RUN_SUBTEST( SweptConvexImpactTest );
	RUN_SUBTEST( ContractedStaticTriangleSweepTest );
	RUN_SUBTEST( ContractedManifoldRefreshTest );
	RUN_SUBTEST( RelativisticRestingStackTest );
	RUN_SUBTEST( FastPersistentNormalTest );
	RUN_SUBTEST( InitialConvexPenetrationTest );
	RUN_SUBTEST( SimultaneousConvexRestitutionTest );
	RUN_SUBTEST( DistinctImpactTimesAtHighSpeedTest );
	RUN_SUBTEST( SweptImpactIntoTouchingPairTest );
	RUN_SUBTEST( CloseInelasticConvexImpactTest );
	RUN_SUBTEST( ObliqueWorldImpactTest );
	RUN_SUBTEST( GrazingAndFilteredImpactTest );
	RUN_SUBTEST( TouchingImpactTest );
	RUN_SUBTEST( CappedSphereImpactTest );
	RUN_SUBTEST( EnergyAuditHeatTest );
	RUN_SUBTEST( SleepingImpactTargetTest );
	RUN_SUBTEST( SequentialSphereImpactTest );
	RUN_SUBTEST( TranslatedStepBoundaryImpactTest );
	RUN_SUBTEST( OffsetSphereMassCenterTest );
	RUN_SUBTEST( AcceleratedImpactConvergenceTest );
	RUN_SUBTEST( InelasticWorldImpactTest );
	RUN_SUBTEST( UnheatedInelasticSweepTest );
	RUN_SUBTEST( RotatingBulletFallbackTest );
	RUN_SUBTEST( ContractedRotatingBulletClearanceTest );
	RUN_SUBTEST( DormantKinematicWallSweepTest );
	RUN_SUBTEST( PhysicalLightSpeedImpactTest );
	RUN_SUBTEST( HeatedMassLifecycleTest );
	RUN_SUBTEST( ExternalEnergyBudgetTest );
	RUN_SUBTEST( KickInducedSphereImpactTest );
	RUN_SUBTEST( KickInducedConvexImpactTest );
	RUN_SUBTEST( WallKickImpactTest );
	RUN_SUBTEST( MixedStaticSphereSweepTest );
	RUN_SUBTEST( OffCenterNormalSpinTest );
	RUN_SUBTEST( StaticFrictionHeatTest );
	RUN_SUBTEST( MovingSupportFrictionTest );
	RUN_SUBTEST( RotatingSupportFrictionTest );
	RUN_SUBTEST( PairFrictionEnergyTest );
	RUN_SUBTEST( KinematicWallEnergyTest );
	RUN_SUBTEST( KinematicWallMaterialTest );
	RUN_SUBTEST( StaticWallImpactBoundaryTest );
	RUN_SUBTEST( SleepingKinematicImpactTest );
	RUN_SUBTEST( SleepingImpactCascadeTest );
	RUN_SUBTEST( SimultaneousSleepingTargetsTest );
	RUN_SUBTEST( StaticWallRedirectsToSleepingTargetTest );
	RUN_SUBTEST( SleepingTargetAfterTwoWallReflectionsTest );
	RUN_SUBTEST( KinematicMeshContactHandoffTest );
	RUN_SUBTEST( BakedCompoundImpactTest );
	RUN_SUBTEST( BoostedObliqueInelasticWorldTest );
	RUN_SUBTEST( SequentialInelasticSphereImpactTest );
	RUN_SUBTEST( EnergyAccountingCollisionToggleTest );
	RUN_SUBTEST( SweptFrictionHandoffTest );
	RUN_SUBTEST( PreSolveSweptImpactTest );
	RUN_SUBTEST( FilterJointSweptImpactTest );
	RUN_SUBTEST( LinearLockContactAndJointTest );
	RUN_SUBTEST( CoupledContactJointTest );
	RUN_SUBTEST( DynamicPairRollingAndConveyorTest );
	return 0;
}
