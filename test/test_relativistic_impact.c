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

int RelativisticImpactTest( void )
{
	RUN_SUBTEST( ScalarBoostedObliqueTest );
	RUN_SUBTEST( HeadOnWorldImpactTest );
	RUN_SUBTEST( SweptConvexImpactTest );
	RUN_SUBTEST( ContractedStaticTriangleSweepTest );
	RUN_SUBTEST( ContractedManifoldRefreshTest );
	RUN_SUBTEST( RelativisticRestingStackTest );
	RUN_SUBTEST( InitialConvexPenetrationTest );
	RUN_SUBTEST( SimultaneousConvexRestitutionTest );
	RUN_SUBTEST( ObliqueWorldImpactTest );
	RUN_SUBTEST( GrazingAndFilteredImpactTest );
	RUN_SUBTEST( TouchingImpactTest );
	RUN_SUBTEST( CappedSphereImpactTest );
	RUN_SUBTEST( SleepingImpactTargetTest );
	RUN_SUBTEST( SequentialSphereImpactTest );
	RUN_SUBTEST( TranslatedStepBoundaryImpactTest );
	RUN_SUBTEST( OffsetSphereMassCenterTest );
	RUN_SUBTEST( AcceleratedImpactConvergenceTest );
	RUN_SUBTEST( InelasticWorldImpactTest );
	RUN_SUBTEST( PhysicalLightSpeedImpactTest );
	RUN_SUBTEST( HeatedMassLifecycleTest );
	RUN_SUBTEST( ExternalEnergyBudgetTest );
	RUN_SUBTEST( KickInducedSphereImpactTest );
	RUN_SUBTEST( MixedStaticSphereSweepTest );
	RUN_SUBTEST( KinematicWallEnergyTest );
	RUN_SUBTEST( BakedCompoundImpactTest );
	RUN_SUBTEST( BoostedObliqueInelasticWorldTest );
	RUN_SUBTEST( SequentialInelasticSphereImpactTest );
	RUN_SUBTEST( EnergyAccountingCollisionToggleTest );
	return 0;
}
