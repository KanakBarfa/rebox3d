// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "body.h"
#include "contact.h"
#include "ctz.h"
#include "island.h"
#include "joint.h"
#include "math_internal.h"
#include "physics_world.h"
#include "relativistic_constraint.h"
#include "relativistic_geometry.h"
#include "relativistic_solver.h"
#include "shape.h"
#include "solver.h"

_Static_assert( r3_relativityFallbackReasonCount <= 32, "fallback reason mask is too small" );

typedef struct r3RelativisticNormalConstraint
{
	r3Contact* contact;
	r3Manifold* manifold;
	r3ManifoldPoint* point;
	r3MomentumAxis velocity;
	double impulse;
	double lastImpulse;
	double totalImpulse;
	double incoming;
	double target;
	bool sweptWall;
	bool coupled;
	bool skip;
} r3RelativisticNormalConstraint;

static uint32_t r3MomentumContactFallbackReasons( const r3World* world, const r3Contact* contact )
{
	uint32_t reasons = 0;
	bool dynamic = false;
	for ( int i = 0; i < 2; ++i )
	{
		const r3Body* body = world->bodies.data + contact->edges[i].bodyId;
		if ( body->type == r3_staticBody )
		{
			continue;
		}
		if ( body->setIndex != r3_awakeSet )
		{
			reasons |= 1u << r3_fallbackContactUnsupportedPair;
		}
		if ( body->type == r3_dynamicBody )
		{
			dynamic = true;
			if ( body->mass <= 0.0f )
			{
				reasons |= 1u << r3_fallbackContactMasslessBody;
			}
		}
	}
	return dynamic ? reasons : reasons | ( 1u << r3_fallbackContactUnsupportedPair );
}

static void r3PrepareContactJoints( r3StepContext* context )
{
	r3World* world = context->world;
	if ( r3GetIdCount( &world->jointIdPool ) == 0 )
	{
		return;
	}

	// Capture the joint list before the asynchronous island split can change
	// island membership. Read immutable graph slots during the solver stages.
	bool* jointMask =
		r3StackAlloc( &world->stack, world->joints.count * sizeof( bool ), "SR joint mask" );
	memset( jointMask, 0, world->joints.count * sizeof( bool ) );
	uint8_t* islands = r3StackAlloc( &world->stack, world->islands.count, "SR contact islands" );
	memset( islands, 0, world->islands.count );
	int jointCount = 0;
	for ( int i = 0; i < context->relativisticNormalCount; ++i )
	{
		r3RelativisticNormalConstraint* row = context->relativisticNormals + i;
		int islandId = row->contact->islandId;
		if ( islandId == R3_NULL_INDEX )
		{
			continue;
		}
		if ( islands[islandId] == 0 )
		{
			islands[islandId] = 1;
			const r3Island* island = world->islands.data + islandId;
			for ( int j = 0; j < island->joints.count; ++j )
			{
				int id = island->joints.data[j].jointId;
				r3Joint* joint = world->joints.data + id;
				if ( joint->type != r3_filterJoint &&
					 r3GetJointSim( world, joint )->solverPath == r3_jointSolverMomentum )
				{
					islands[islandId] = 2;
					jointMask[id] = true;
					++jointCount;
				}
			}
		}
		row->coupled = islands[islandId] == 2;
	}
	r3StackFree( &world->stack, islands );
	if ( jointCount == 0 )
	{
		r3StackFree( &world->stack, jointMask );
		return;
	}

	context->coupledSrJointMask = jointMask;
	context->coupledSrJointCount = jointCount;
	context->coupledSrJoints =
		r3StackAlloc( &world->stack, jointCount * sizeof( r3JointSim* ), "SR contact joints" );
	int index = 0;
	for ( int id = 0; id < world->joints.count; ++id )
	{
		if ( jointMask[id] )
		{
			context->coupledSrJoints[index++] = r3GetJointSim( world, world->joints.data + id );
		}
	}
	R3_ASSERT( index == jointCount );
}

typedef struct r3NormalRange
{
	int start, count;
} r3NormalRange;

static void r3GroupContactIslands( r3StepContext* context )
{
	r3World* world = context->world;
	int count = context->relativisticNormalCount;
	r3RelativisticNormalConstraint* rows = context->relativisticNormals;
	if ( count < 2 || context->coupledSrJointCount > 0 )
	{
		return;
	}
	int first = rows[0].contact->islandId;
	bool separate = false;
	for ( int i = 0; i < count; ++i )
	{
		int islandId = rows[i].contact->islandId;
		if ( islandId == R3_NULL_INDEX )
		{
			return;
		}
		separate = separate || islandId != first;
	}
	if ( !separate )
	{
		return;
	}

	// Pack disjoint islands before the asynchronous island split. Each
	// island keeps the original contact/point order on every worker count.
	int islandCount = world->islands.count;
	r3NormalRange* ranges =
		r3StackAlloc( &world->stack, islandCount * sizeof( r3NormalRange ), "SR island ranges" );
	memset( ranges, 0, islandCount * sizeof( r3NormalRange ) );
	for ( int i = 0; i < count; ++i )
	{
		++ranges[rows[i].contact->islandId].count;
	}
	int offset = 0;
	for ( int i = 0; i < islandCount; ++i )
	{
		int rowCount = ranges[i].count;
		ranges[i] = (r3NormalRange){ .start = offset };
		offset += rowCount;
	}
	R3_ASSERT( offset == count );

	r3RelativisticNormalConstraint* grouped = r3StackAlloc(
		&world->stack, count * sizeof( r3RelativisticNormalConstraint ), "SR island row order" );
	for ( int i = 0; i < count; ++i )
	{
		r3NormalRange* range = ranges + rows[i].contact->islandId;
		grouped[range->start + range->count++] = rows[i];
	}
	memcpy( rows, grouped, count * sizeof( r3RelativisticNormalConstraint ) );
	r3StackFree( &world->stack, grouped );

	int rangeCount = 0;
	for ( int i = 0; i < islandCount; ++i )
	{
		if ( ranges[i].count > 0 )
		{
			ranges[rangeCount++] = ranges[i];
		}
	}
	context->srNormalRanges = ranges;
	context->srNormalRangeCount = rangeCount;
}

void r3PrepareRelativisticNormals( r3StepContext* context )
{
	r3World* world = context->world;
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return;
	}

	int rowCount = 0;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		r3Contact* contact = world->contacts.data + i;
		contact->flags &= ~r3_simClassicalResponse;
		if ( contact->setIndex != r3_awakeSet || contact->colorIndex == R3_NULL_INDEX )
		{
			continue;
		}

		int pointCount = 0;
		for ( int j = 0; j < contact->manifoldCount; ++j )
		{
			pointCount += contact->manifolds[j].pointCount;
		}
		if ( pointCount == 0 )
		{
			continue;
		}

		uint32_t reasons = r3MomentumContactFallbackReasons( world, contact );
		if ( reasons == 0 )
		{
			contact->flags |= r3_simRelativisticNormal;
			rowCount += pointCount;
			continue;
		}

		bool allow =
			r3AllowsClassicalResponse( world->relativityMode, world->relativityFallbackPolicy );
		if ( allow )
		{
			contact->flags |= r3_simClassicalResponse;
		}
		else
		{
			for ( int j = 0; j < contact->manifoldCount; ++j )
			{
				r3Manifold* manifold = contact->manifolds + j;
				manifold->frictionImpulse = r3Vec3_zero;
				manifold->rollingImpulse = r3Vec3_zero;
				manifold->twistImpulse = 0.0f;
				for ( int k = 0; k < manifold->pointCount; ++k )
				{
					r3ManifoldPoint* point = manifold->points + k;
					point->normalImpulse = 0.0f;
					point->totalNormalImpulse = 0.0f;
					point->normalVelocity = 0.0f;
				}
			}
		}
		const r3Shape* a = world->shapes.data + contact->shapeIdA;
		const r3Shape* b = world->shapes.data + contact->shapeIdB;
		for ( ; reasons != 0; reasons &= reasons - 1 )
		{
			r3RelativityFallbackEntry* entry =
				world->relativityFallbackReport.entries + r3CTZ32( reasons );
			r3ReportShapeFallback( entry, world->worldId, a, b, !allow );
		}
	}

	if ( rowCount == 0 )
	{
		return;
	}

	r3RelativisticNormalConstraint* rows =
		r3StackAlloc( &world->stack, rowCount * sizeof( r3RelativisticNormalConstraint ),
					  "relativistic contact normals" );
	context->relativisticNormals = rows;
	context->relativisticNormalCount = rowCount;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		r3Contact* contact = world->contacts.data + i;
		if ( ( contact->flags & r3_simRelativisticNormal ) == 0 )
		{
			continue;
		}

		r3MomentumBody a = r3MakeMomentumBody( context, contact->edges[0].bodyId );
		r3MomentumBody b = r3MakeMomentumBody( context, contact->edges[1].bodyId );
		for ( int j = 0; j < contact->manifoldCount; ++j )
		{
			r3Manifold* manifold = contact->manifolds + j;
			r3Vec3d normal = r3ToVec3d( manifold->normal );
			normal = r3Scale3d( 1.0 / r3Length3d( normal ), normal );
			for ( int k = 0; k < manifold->pointCount; ++k )
			{
				r3ManifoldPoint* point = manifold->points + k;
				double impulse = world->enableWarmStarting && point->persisted
									 ? fmax( 0.0, point->normalImpulse )
									 : 0.0;
				*rows++ = (r3RelativisticNormalConstraint){
					.contact = contact,
					.manifold = manifold,
					.point = point,
					.velocity = { .a = a, .b = b, .normal = normal },
					.impulse = impulse,
					.sweptWall = r3ContactUsesSweptWall( world, contact, point->triangleIndex ),
				};
			}
		}
	}
	R3_ASSERT( rows == context->relativisticNormals + rowCount );
	r3PrepareContactJoints( context );
	r3GroupContactIslands( context );
}

typedef struct r3FrictionBody
{
	r3MomentumBody* body;
	r3Vec4d before;
	r3Vec3d velocity;
	r3Quat pose;
	double spinEnergy;
	double effectiveW;
} r3FrictionBody;

static r3FrictionBody r3MakeFrictionBody( r3World* world, r3MomentumBody* body, r3Vec3 anchor )
{
	r3FrictionBody result = { .body = body };
	if ( body->sim == NULL )
	{
		return result;
	}

	double c = world->speedOfLight;
	r3SyncMomentumBody( world, body );
	result.before = body->sim->momentum;
	result.effectiveW = result.before.w;
	result.velocity = r3VelocityFromMomentum( result.before, c );
	const r3BodySim* sim = body->sim;
	const r3BodyState* state = body->state;
	r3Contraction contraction = r3GetBodyContraction( world, body->body, sim );
	r3Vec3d arm = r3RemoveContraction( contraction, r3ToVec3d( anchor ) );
	double clockRate = body->restMomentum > 0.0 ? body->restMomentum / result.before.w : 1.0;
	r3Vec3d spinSpeed =
		r3LabSpinVelocity( contraction, clockRate, r3ToVec3d( state->angularVelocity ), arm );
	result.velocity = r3Add3d( result.velocity, spinSpeed );
	if ( body->restMomentum == 0.0 )
	{
		return result;
	}

	result.pose = r3MulQuat( state->deltaRotation, sim->transform.q );
	double massScale = ( body->restMomentum / c ) / body->body->mass;
	result.spinEnergy =
		r3RestSpinEnergy( sim->inertia, massScale, result.pose, state->angularVelocity );
	result.effectiveW =
		r3EnergyOverCWithSpin( result.before, body->restMomentum, result.spinEnergy, c );
	return result;
}

typedef struct r3FrictionTrial
{
	r3Vec4d momentum;
	r3Vec3d delta;
	double effectiveW;
	double spinEnergy;
	double spinMomentumSquaredChange;
	double labEnergyOverCChange;
} r3FrictionTrial;

static r3FrictionTrial r3TrialFrictionImpulse( const r3FrictionBody* side,
											   const r3AngularImpulseAxis* angular,
											   r3Vec3d direction, double impulse, double c )
{
	r3FrictionTrial trial = { 0 };
	const r3MomentumBody* body = side->body;
	if ( body->restMomentum == 0.0 )
	{
		return trial;
	}

	r3Vec3d p = r3SpatialMomentum( side->before );
	trial.momentum = r3ConstraintMomentum( body, r3Scale3d( impulse, direction ) );
	r3Vec3d q = r3SpatialMomentum( trial.momentum );
	trial.delta = r3Sub3d( q, p );
	r3Vec3 spin = body->state->angularVelocity;
	r3Vec3 nextSpin = r3Add( spin, r3Vec3From3d( r3Scale3d( impulse, angular->spinDelta ) ) );
	r3Vec3 localSpin = r3InvRotateVector( side->pose, spin );
	r3Vec3 localChange = r3InvRotateVector( side->pose, r3Sub( nextSpin, spin ) );
	r3Matrix3 inertia = body->sim->inertia;
	double massScale = ( body->restMomentum / c ) / body->body->mass;
	double spinChange =
		massScale *
		r3Dot( localChange, r3MulMV( inertia, r3MulAdd( localSpin, 0.5f, localChange ) ) );
	trial.spinEnergy = fmax( 0.0, side->spinEnergy + spinChange );
	trial.effectiveW =
		r3EnergyOverCWithSpin( trial.momentum, body->restMomentum, trial.spinEnergy, c );
	trial.spinMomentumSquaredChange =
		( spinChange / c ) *
		( 2.0 * body->restMomentum + ( side->spinEnergy + trial.spinEnergy ) / c );
	double labMomentumSquaredChange =
		r3Dot3d( trial.delta, r3Add3d( q, p ) ) + trial.spinMomentumSquaredChange;
	trial.labEnergyOverCChange = labMomentumSquaredChange / ( side->effectiveW + trial.effectiveW );
	return trial;
}

typedef struct r3FrictionHeat
{
	r3Vec4d momentum;
	double energy;
	double restMomentum;
} r3FrictionHeat;

// Prepare both thermal updates before committing either side of the impulse.
static bool r3PrepareFrictionHeat( const r3MomentumBody* side, const r3FrictionTrial* trial,
								   double lostMomentumSquared, double c, r3FrictionHeat* result )
{
	if ( lostMomentumSquared == 0.0 )
	{
		return true;
	}

	double restEnergy = side->restMomentum * c;
	double effectiveMomentum = side->restMomentum + trial->spinEnergy / c;
	double energyGrowth =
		c * ( lostMomentumSquared /
			  ( hypot( effectiveMomentum, sqrt( lostMomentumSquared ) ) + effectiveMomentum ) );

	double oldHeat = side->sim->internalEnergy;
	double newHeat =
		oldHeat + r3HeatAtFixedSpinMomentum( restEnergy, trial->spinEnergy, energyGrowth );
	double mass = side->body->mass + ( newHeat / c ) / c;
	double scale = mass / side->body->mass;
	if ( newHeat <= oldHeat || !isfinite( newHeat ) || mass > FLT_MAX || scale > FLT_MAX ||
		 !r3IsValidMatrix3( r3MulSM( (float)scale, side->sim->inertia ) ) )
	{
		return false;
	}

	r3Vec4d momentum = r3MomentumFromSpatial( r3SpatialMomentum( trial->momentum ), mass, c );
	*result = (r3FrictionHeat){ momentum, newHeat, mass * c };
	return isfinite( r3TotalEnergy( momentum, c ) );
}

static void r3CommitFrictionHeat( r3World* world, r3EnergyStepWork* budget, r3MomentumBody* side,
								  const r3FrictionHeat* heat )
{
	if ( heat->restMomentum == 0.0 )
	{
		return;
	}

	budget->legacy.heatAdded += heat->energy - side->sim->internalEnergy;
	side->sim->internalEnergy = heat->energy;
	side->sim->momentum = heat->momentum;
	side->state->linearVelocity =
		r3SolverVelocityFromMomentum( heat->momentum, world->speedOfLight );
	side->state->angularVelocity =
		r3MulSV( (float)( side->restMomentum / heat->restMomentum ), side->state->angularVelocity );
	side->restMomentum = heat->restMomentum;
	r3RefreshBodyEffectiveMass( world, side->body, side->sim );
}

static r3Contraction r3FrictionFrame( const r3FrictionBody* a, const r3FrictionBody* b, double c,
									  r3Vec3d* beta, bool pair, bool driven )
{
	r3Vec3d p;
	double w;
	double inverseGamma;
	if ( pair )
	{
		// Freeze the two-body center-of-momentum frame during the friction pass.
		r3Vec3d pA = r3SpatialMomentum( a->before );
		r3Vec3d pB = r3SpatialMomentum( b->before );
		p = r3Add3d( pA, pB );
		w = a->effectiveW + b->effectiveW;
		double length = r3Length3d( p );
		inverseGamma = 1.0;
		if ( length > 0.0 )
		{
			r3Vec3d axis = r3Scale3d( 1.0 / length, p );
			double deficitA =
				r3MomentumDeficit( a->effectiveW, r3Dot3d( pA, axis ), r3Cross3d( pA, axis ),
								   a->body->restMomentum + a->spinEnergy / c );
			double deficitB =
				r3MomentumDeficit( b->effectiveW, r3Dot3d( pB, axis ), r3Cross3d( pB, axis ),
								   b->body->restMomentum + b->spinEnergy / c );
			inverseGamma = sqrt( ( ( deficitA + deficitB ) / w ) * ( 1.0 + length / w ) );
		}
	}
	else
	{
		const r3FrictionBody* support = a->body->restMomentum > 0.0 ? b : a;
		// A rotating support uses the instantaneous inertial frame of the
		// material point. The translating case can read gamma from momentum.
		if ( driven || ( support->body->state != NULL &&
						 r3LengthSquared( support->body->state->angularVelocity ) > 0.0f ) )
		{
			p = support->velocity;
			w = c;
			double speed = r3Length3d( p );
			double ratio = speed / c;
			inverseGamma = speed < c ? sqrt( ( ( c - speed ) / c ) * ( 1.0 + ratio ) ) : 0.0;
		}
		else
		{
			p = r3SpatialMomentum( support->before );
			w = support->before.w;
			inverseGamma = w > 0.0 ? c / w : 1.0;
		}
	}

	double magnitude = r3Length3d( p );
	*beta = magnitude > 0.0 ? r3Scale3d( 1.0 / w, p ) : (r3Vec3d){ 0 };
	return (r3Contraction){
		.axis = magnitude > 0.0 ? r3Scale3d( 1.0 / magnitude, p ) : (r3Vec3d){ 0 },
		.inverseGamma = inverseGamma,
	};
}

// Momentum squared available for heat when the support does lab work
// v_support · Δp. Factor the squares to retain small losses at high speed.
static double r3SupportHeat( const r3FrictionBody* side, const r3FrictionTrial* trial,
							 r3Contraction frame, r3Vec3d beta, double workOverC )
{
	if ( side->effectiveW + workOverC <= 0.0 )
	{
		return 0.0;
	}

	r3Vec3d p = r3SpatialMomentum( side->before );
	r3Vec3d workAxis = {
		fma( side->effectiveW, beta.x, -p.x ),
		fma( side->effectiveW, beta.y, -p.y ),
		fma( side->effectiveW, beta.z, -p.z ),
	};
	r3Vec3d restDelta = r3ApplyContraction( frame, trial->delta );
	return 2.0 * r3Dot3d( workAxis, trial->delta ) - r3Dot3d( restDelta, restDelta ) -
		   trial->spinMomentumSquaredChange;
}

typedef struct r3SlidingContact
{
	r3Vec3 anchorA, anchorB;
	r3Vec3d conveyor;
	double friction, normalImpulse;
	r3EnergyStepWork* budgetA;
	r3EnergyStepWork* budgetB;
} r3SlidingContact;

static r3Vec3 r3SolveSlidingFriction( r3World* world, r3MomentumAxis* normal,
									  r3SlidingContact contact )
{
	if ( contact.normalImpulse <= 0.0 || contact.friction <= 0.0 )
	{
		return r3Vec3_zero;
	}

	double c = world->speedOfLight;
	r3FrictionBody a = r3MakeFrictionBody( world, &normal->a, contact.anchorA );
	r3FrictionBody b = r3MakeFrictionBody( world, &normal->b, contact.anchorB );
	bool pair = a.body->restMomentum > 0.0 && b.body->restMomentum > 0.0;
	bool driven = r3Dot3d( contact.conveyor, contact.conveyor ) > 0.0;
	if ( driven && !pair )
	{
		// Attribute the relative drive to the prescribed support.
		if ( a.body->restMomentum == 0.0 )
		{
			a.velocity = r3Add3d( a.velocity, contact.conveyor );
		}
		else
		{
			b.velocity = r3Sub3d( b.velocity, contact.conveyor );
		}
	}
	if ( r3Length3d( a.velocity ) >= c || r3Length3d( b.velocity ) >= c )
	{
		// The frozen-boost geometry can overestimate a fast surface speed.
		return r3Vec3_zero;
	}
	r3Vec3d beta;
	r3Contraction frame = r3FrictionFrame( &a, &b, c, &beta, pair, driven );
	double rateA = 1.0 - r3Dot3d( a.velocity, beta ) / c;
	double rateB = 1.0 - r3Dot3d( b.velocity, beta ) / c;
	if ( frame.inverseGamma <= 0.0 || rateA <= 0.0 || rateB <= 0.0 )
	{
		return r3Vec3_zero;
	}

	// A plane moving with the contact frame has a rest normal parallel to
	// C * n. Transform the point velocities before projecting onto the plane.
	r3Vec3d restNormal = r3ApplyContraction( frame, normal->normal );
	double normalScale = r3Length3d( restNormal );
	restNormal = r3Scale3d( 1.0 / normalScale, restNormal );
	r3Vec3d frameVelocity = r3Scale3d( c, beta );
	r3Vec3d relative =
		r3Sub3d( r3Scale3d( frame.inverseGamma / rateB, r3Sub3d( b.velocity, frameVelocity ) ),
				 r3Scale3d( frame.inverseGamma / rateA, r3Sub3d( a.velocity, frameVelocity ) ) );
	if ( driven && pair )
	{
		// The conveyor is a prescribed relative slip, so map its lab
		// offset with the boost's velocity derivative at the midpoint
		// of the contact velocities. This keeps the law symmetric in A/B.
		double rate = 0.5 * ( rateA + rateB );
		r3Vec3d average = r3Scale3d( 0.5, r3Add3d( a.velocity, b.velocity ) );
		double rateChange = r3Dot3d( contact.conveyor, beta ) / ( c * rate );
		r3Vec3d offset =
			r3Add3d( contact.conveyor, r3Scale3d( rateChange, r3Sub3d( average, frameVelocity ) ) );
		relative = r3Sub3d( relative, r3Scale3d( frame.inverseGamma / rate, offset ) );
	}
	r3Vec3d slip = r3RemoveContraction( frame, relative );
	slip = r3Sub3d( slip, r3Scale3d( r3Dot3d( slip, restNormal ), restNormal ) );
	double slipSpeed = r3Length3d( slip );
	if ( slipSpeed <= 1.0e-9 )
	{
		return r3Vec3_zero;
	}

	// The Coulomb disk is in the contact frame. Apply an equal and opposite
	// lab impulse along the boosted tangent, and stop at zero projected slip.
	r3Vec3d restDirection = r3Scale3d( -1.0 / slipSpeed, slip );
	r3Vec3d labDirection = r3RemoveContraction( frame, restDirection );
	double tangentScale = r3Length3d( labDirection );
	r3Vec3d direction = r3Scale3d( 1.0 / tangentScale, labDirection );
	double limit = contact.friction * contact.normalImpulse * normalScale * tangentScale;
	r3MomentumAxis tangent = {
		.a = *a.body,
		.b = *b.body,
		.normal = direction,
		.angularA = r3MakeAngularImpulseAxis( world, a.body, contact.anchorA, direction ),
		.angularB = r3MakeAngularImpulseAxis( world, b.body, contact.anchorB, direction ),
	};
	double lower = 0.0;
	r3MomentumAxisLimits( world, &tangent, &lower, &limit );
	double target = r3Dot3d( contact.conveyor, direction );
	double impulse = r3SolveMomentumAxis( &tangent, c, target, 0.0, lower, limit );
	if ( impulse <= 0.0 )
	{
		return r3Vec3_zero;
	}

	r3FrictionTrial trialA =
		r3TrialFrictionImpulse( &a, &tangent.angularA, direction, -impulse, c );
	r3FrictionTrial trialB = r3TrialFrictionImpulse( &b, &tangent.angularB, direction, impulse, c );
	double heatA = 0.0;
	double heatB = 0.0;
	double workOverC = 0.0;
	if ( pair )
	{
		// Equal lab energy increments at fixed lab momenta are also equal
		// energy increments in the frozen center-of-momentum frame.
		// The actuators supply the requested relative impulse. A lab-fixed
		// guide can absorb part of it without doing work.
		workOverC = impulse * target / c;
		double share =
			0.5 * ( workOverC - ( trialA.labEnergyOverCChange + trialB.labEnergyOverCChange ) );
		if ( share <= 0.0 )
		{
			return r3Vec3_zero;
		}
		heatA = share * ( 2.0 * trialA.effectiveW + share );
		heatB = share * ( 2.0 * trialB.effectiveW + share );
	}
	else if ( a.body->restMomentum > 0.0 )
	{
		workOverC = r3Dot3d( beta, trialA.delta );
		heatA = r3SupportHeat( &a, &trialA, frame, beta, workOverC );
	}
	else
	{
		workOverC = r3Dot3d( beta, trialB.delta );
		heatB = r3SupportHeat( &b, &trialB, frame, beta, workOverC );
	}

	if ( !isfinite( heatA ) || !isfinite( heatB ) || heatA < 0.0 || heatB < 0.0 ||
		 heatA + heatB <= 0.0 )
	{
		return r3Vec3_zero;
	}

	r3FrictionHeat updateA = { 0 };
	r3FrictionHeat updateB = { 0 };
	if ( ( contact.budgetA != NULL || contact.budgetB != NULL ) &&
		 ( !r3PrepareFrictionHeat( a.body, &trialA, heatA, c, &updateA ) ||
		   !r3PrepareFrictionHeat( b.body, &trialB, heatB, c, &updateB ) ) )
	{
		return r3Vec3_zero;
	}

	r3ApplyMomentumAxisImpulse( &tangent, impulse, c );
	r3CommitFrictionHeat( world, contact.budgetA, a.body, &updateA );
	r3CommitFrictionHeat( world, contact.budgetB, b.body, &updateB );
	if ( pair )
	{
		if ( contact.budgetA != NULL )
		{
			contact.budgetA->legacy.externalWork += 0.5 * workOverC * c;
		}
		if ( contact.budgetB != NULL )
		{
			contact.budgetB->legacy.externalWork += 0.5 * workOverC * c;
		}
	}
	else
	{
		r3EnergyStepWork* supportWork =
			a.body->restMomentum > 0.0 ? contact.budgetA : contact.budgetB;
		if ( supportWork != NULL )
		{
			supportWork->legacy.externalWork += workOverC * c;
		}
	}
	return r3Vec3From3d( r3Scale3d( impulse, direction ) );
}

static r3Vec3 r3SolveRollingResistance( r3World* world, r3MomentumAxis* normal, double limit,
										r3EnergyStepWork* budgetA, r3EnergyStepWork* budgetB )
{
	if ( limit <= 0.0 )
	{
		return r3Vec3_zero;
	}

	r3FrictionBody bodyA = r3MakeFrictionBody( world, &normal->a, r3Vec3_zero );
	r3FrictionBody bodyB = r3MakeFrictionBody( world, &normal->b, r3Vec3_zero );
	bool pair = normal->a.restMomentum > 0.0 && normal->b.restMomentum > 0.0;
	r3Vec3d omegaA =
		normal->a.state != NULL ? r3ToVec3d( normal->a.state->angularVelocity ) : (r3Vec3d){ 0 };
	if ( normal->a.restMomentum > 0.0 )
	{
		omegaA = r3Scale3d( normal->a.restMomentum / bodyA.before.w, omegaA );
	}
	r3Vec3d omegaB =
		normal->b.state != NULL ? r3ToVec3d( normal->b.state->angularVelocity ) : (r3Vec3d){ 0 };
	if ( normal->b.restMomentum > 0.0 )
	{
		omegaB = r3Scale3d( normal->b.restMomentum / bodyB.before.w, omegaB );
	}

	r3Vec3d slip = r3Sub3d( omegaB, omegaA );
	slip = r3Sub3d( slip, r3Scale3d( r3Dot3d( slip, normal->normal ), normal->normal ) );
	double speed = r3Length3d( slip );
	if ( speed <= 1e-9 )
	{
		return r3Vec3_zero;
	}

	r3Vec3d axis = r3Scale3d( -1.0 / speed, slip );
	r3AngularImpulseAxis angularA = r3MakeTorqueAxis( &normal->a, axis );
	r3AngularImpulseAxis angularB = r3MakeTorqueAxis( &normal->b, axis );
	double derivative = angularA.inverseGamma * r3Dot3d( axis, angularA.spinDelta ) +
						angularB.inverseGamma * r3Dot3d( axis, angularB.spinDelta );
	if ( derivative <= 0.0 )
	{
		return r3Vec3_zero;
	}

	double impulse = fmin( limit, speed / derivative );
	double c = world->speedOfLight;
	r3FrictionTrial trialA =
		r3TrialFrictionImpulse( &bodyA, &angularA, (r3Vec3d){ 0 }, -impulse, c );
	r3FrictionTrial trialB =
		r3TrialFrictionImpulse( &bodyB, &angularB, (r3Vec3d){ 0 }, impulse, c );
	if ( pair )
	{
		double share = -0.5 * ( trialA.labEnergyOverCChange + trialB.labEnergyOverCChange );
		if ( share <= 0.0 )
		{
			return r3Vec3_zero;
		}
		double heatLossA = share * ( 2.0 * trialA.effectiveW + share );
		double heatLossB = share * ( 2.0 * trialB.effectiveW + share );
		r3FrictionHeat updateA = { 0 };
		r3FrictionHeat updateB = { 0 };
		if ( ( budgetA != NULL || budgetB != NULL ) &&
			 ( !r3PrepareFrictionHeat( &normal->a, &trialA, heatLossA, c, &updateA ) ||
			   !r3PrepareFrictionHeat( &normal->b, &trialB, heatLossB, c, &updateB ) ) )
		{
			return r3Vec3_zero;
		}
		r3ApplyBodyAxisImpulse( &normal->a, &angularA, (r3Vec3d){ 0 }, -impulse, c );
		r3ApplyBodyAxisImpulse( &normal->b, &angularB, (r3Vec3d){ 0 }, impulse, c );
		r3CommitFrictionHeat( world, budgetA, &normal->a, &updateA );
		r3CommitFrictionHeat( world, budgetB, &normal->b, &updateB );
		return r3Vec3From3d( r3Scale3d( impulse, axis ) );
	}

	bool dynamicB = normal->b.restMomentum > 0.0;
	r3MomentumBody* dynamic = dynamicB ? &normal->b : &normal->a;
	const r3FrictionTrial* trial = dynamicB ? &trialB : &trialA;
	const r3FrictionBody* body = dynamicB ? &bodyB : &bodyA;
	const r3AngularImpulseAxis* angular = dynamicB ? &angularB : &angularA;
	r3EnergyStepWork* budget = dynamicB ? budgetB : budgetA;
	r3Vec3d wallSpin = dynamicB ? omegaA : omegaB;
	double signedImpulse = dynamicB ? impulse : -impulse;
	double workOverC = signedImpulse * r3Dot3d( angular->torque, wallSpin ) / c;
	double loss = workOverC - trial->labEnergyOverCChange;
	r3FrictionHeat heat = { 0 };
	if ( loss <= 0.0 ||
		 ( budget != NULL && !r3PrepareFrictionHeat( dynamic, trial,
													 loss * ( 2.0 * body->effectiveW + workOverC +
															  trial->labEnergyOverCChange ),
													 c, &heat ) ) )
	{
		return r3Vec3_zero;
	}
	r3ApplyBodyAxisImpulse( dynamic, angular, (r3Vec3d){ 0 }, signedImpulse, c );
	r3CommitFrictionHeat( world, budget, dynamic, &heat );
	if ( budget != NULL )
	{
		budget->legacy.externalWork += c * workOverC;
	}
	return r3Vec3From3d( r3Scale3d( signedImpulse, angular->torque ) );
}

void r3SolveSweptWallMaterial( r3World* world, r3MomentumAxis* normal, double impulse,
							   r3Vec3 wallAnchor, r3Vec3 bodyAnchor, r3Vec3 conveyor,
							   double friction, double rollingLength, r3EnergyStepWork* budget )
{
	r3Vec3d drive = r3ToVec3d( conveyor );
	drive = r3Sub3d( drive, r3Scale3d( r3Dot3d( drive, normal->normal ), normal->normal ) );
	r3SolveSlidingFriction( world, normal,
							(r3SlidingContact){
								.anchorA = wallAnchor,
								.anchorB = bodyAnchor,
								.conveyor = drive,
								.friction = friction,
								.normalImpulse = impulse,
								.budgetB = budget,
							} );
	r3SolveRollingResistance( world, normal, impulse * rollingLength, NULL, budget );
}

static double r3NormalSeparation( const r3RelativisticNormalConstraint* row )
{
	r3Vec3 a = row->velocity.a.state != NULL ? row->velocity.a.state->deltaPosition : r3Vec3_zero;
	r3Vec3 b = row->velocity.b.state != NULL ? row->velocity.b.state->deltaPosition : r3Vec3_zero;
	return row->point->separation + r3Dot3d( r3ToVec3d( r3Sub( b, a ) ), row->velocity.normal );
}

static void r3RecoverNormalPenetration( r3RelativisticNormalConstraint* row, double limit )
{
	double depth = -r3NormalSeparation( row ) - 0.25 * R3_LINEAR_SLOP;
	if ( depth <= 0.0 )
	{
		return;
	}

	// Split positional correction from physical impulses. Use the lab
	// energies as inertial weights without changing either body's momentum.
	double ia = row->velocity.a.restMomentum > 0.0 ? 1.0 / row->velocity.a.sim->momentum.w : 0.0;
	double ib = row->velocity.b.restMomentum > 0.0 ? 1.0 / row->velocity.b.sim->momentum.w : 0.0;
	r3Vec3d normal = row->velocity.normal;
	r3Vec3d a = r3ApplyLinearMotionLocks( row->velocity.a.body->flags, normal );
	r3Vec3d b = r3ApplyLinearMotionLocks( row->velocity.b.body->flags, normal );
	double weight = ia * r3Dot3d( a, a ) + ib * r3Dot3d( b, b );
	if ( weight == 0.0 )
	{
		return;
	}

	double correction = fmin( 0.25 * depth, limit ) / weight;
	if ( ( ( row->velocity.a.body->flags | row->velocity.b.body->flags ) &
		   ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
	{
		// A near-tangent guide can turn a small normal correction into
		// a large translation. Bound the actual movement as well.
		double movement = fmax( ia * r3Length3d( a ), ib * r3Length3d( b ) );
		correction = fmin( correction, limit / movement );
	}
	if ( ia > 0.0 )
	{
		row->velocity.a.state->deltaPosition = r3Sub(
			row->velocity.a.state->deltaPosition, r3Vec3From3d( r3Scale3d( ia * correction, a ) ) );
	}
	if ( ib > 0.0 )
	{
		row->velocity.b.state->deltaPosition = r3Add(
			row->velocity.b.state->deltaPosition, r3Vec3From3d( r3Scale3d( ib * correction, b ) ) );
	}
}

static void r3CapNormalBody( r3StepContext* context, const r3MomentumBody* side )
{
	if ( side->restMomentum == 0.0 )
	{
		return;
	}

	r3World* world = context->world;
	r3Vec4d before = side->sim->momentum;
	double c = world->speedOfLight;
	r3Vec4d after = r3ClampMomentum( before, side->restMomentum / c, c, world->maxGamma,
									 world->maxLinearSpeed );
	if ( after.w != before.w )
	{
		side->sim->momentum = after;
		side->state->linearVelocity = r3SolverVelocityFromMomentum( after, c );
		side->state->flags |= r3_isSpeedCapped;
		if ( context->energyBudgets != NULL )
		{
			r3EnergyStepWork* budget = context->energyBudgets + side->body->localIndex;
			double cap = r3EnergyChangeAtFixedMass( after, before, c );
			budget->legacy.speedCapLoss += cap;
			r3Quat pose = r3MulQuat( side->state->deltaRotation, side->sim->transform.q );
			double spin =
				r3MeasureBodySpin( side->body, side->sim, pose, side->state->angularVelocity, c );
			r3Vec4d beforeCap = r3MomentumWithSpin( before, side->restMomentum, spin, c );
			r3Vec4d afterCap = r3MomentumWithSpin( after, side->restMomentum, spin, c );
			budget->speedCapLossCorrection +=
				r3EnergyChangeAtFixedMass( afterCap, beforeCap, c ) - cap;
		}
	}
}

static void r3SolveContactSweeps( r3StepContext* context, r3RelativisticNormalConstraint* rows,
								  int rowCount, bool useBias )
{
	double c = context->world->speedOfLight;
	int jointCount = context->coupledSrJointCount;
	for ( int sweep = 0; sweep < 48; ++sweep )
	{
		bool forward = ( sweep & 1 ) == 0;
		for ( int j = 0; j < jointCount; ++j )
		{
			r3SolveJoint( context->coupledSrJoints[forward ? j : jointCount - 1 - j], context,
						  useBias );
		}

		bool changed = false;
		for ( int j = 0; j < rowCount; ++j )
		{
			r3RelativisticNormalConstraint* row = rows + ( forward ? j : rowCount - 1 - j );
			if ( row->skip || ( !useBias && !row->coupled ) )
			{
				continue;
			}
			double impulse = r3SolveNormalImpulse( &row->velocity, row->impulse, row->target, c );
			changed = changed || impulse != 0.0;
			row->impulse += impulse;
			if ( jointCount == 0 )
			{
				r3ApplyNormalImpulse( &row->velocity, impulse );
			}
			else
			{
				r3ApplyMomentumAxisImpulse( &row->velocity, impulse, c );
			}
		}
		if ( !changed && ( jointCount == 0 || sweep >= 7 ) )
		{
			break;
		}
	}
}

static void r3SolveNormalRange( r3StepContext* context, r3RelativisticNormalConstraint* rows,
								int count, bool firstSubstep )
{
	r3World* world = context->world;
	double c = world->speedOfLight;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		r3SyncMomentumBody( world, &row->velocity.a );
		r3SyncMomentumBody( world, &row->velocity.b );
		row->velocity.angularA = r3MakeAngularImpulseAxis(
			world, &row->velocity.a, row->point->anchorA, row->velocity.normal );
		row->velocity.angularB = r3MakeAngularImpulseAxis(
			world, &row->velocity.b, row->point->anchorB, row->velocity.normal );
		double derivative;
		double speed = r3MomentumAxisSpeed( &row->velocity, 0.0, c, &derivative );
		double separation = r3NormalSeparation( row );
		// Leave entry into a swept wall to CCD. Its wall-frame response
		// accounts for heat and external work.
		double tolerance = 8.0e-8 * r3GetLengthUnitsPerMeter();
		row->skip = derivative <= 0.0 ||
					( row->sweptWall && separation >= -tolerance &&
					  ( separation > tolerance || speed < -world->restitutionThreshold ) );
		if ( row->skip )
		{
			row->impulse = 0.0;
			continue;
		}
		row->target = -fmax( 0.0, separation ) / context->h;
		bool newTouch = !row->point->persisted || row->point->normalImpulse == 0.0f;
		bool reachingContact = separation <= 0.25 * R3_LINEAR_SLOP ||
							   ( !world->enableContinuous &&
								 separation + context->h * speed <= 0.25 * R3_LINEAR_SLOP );
		if ( firstSubstep && newTouch && world->restitutionIterations > 0 && reachingContact &&
			 speed < -world->restitutionThreshold )
		{
			row->target = -speed * row->contact->restitution;
		}
		row->incoming = fmin( row->incoming, speed );
	}

	for ( int i = 0; i < count; ++i )
	{
		if ( context->coupledSrJointCount == 0 )
		{
			r3ApplyNormalImpulse( &rows[i].velocity, rows[i].impulse );
		}
		else
		{
			r3ApplyMomentumAxisImpulse( &rows[i].velocity, rows[i].impulse, c );
		}
	}

	r3SolveContactSweeps( context, rows, count, true );
	if ( context->coupledSrJointCount == 0 )
	{
		// Friction and the drift use the cached lab velocities. Publish them
		// now that the normal-only iterations are finished.
		for ( int i = 0; i < count; ++i )
		{
			const r3MomentumAxis* axis = &rows[i].velocity;
			if ( axis->a.restMomentum > 0.0 )
			{
				axis->a.state->linearVelocity =
					r3SolverVelocityFromMomentum( axis->a.sim->momentum, c );
			}
			if ( axis->b.restMomentum > 0.0 )
			{
				axis->b.state->linearVelocity =
					r3SolverVelocityFromMomentum( axis->b.sim->momentum, c );
			}
		}
	}

	if ( context->coupledSrJointCount > 0 )
	{
		r3BitSet* jointStateBitSet = &world->taskContexts.data[0].jointStateBitSet;
		for ( int j = 0; j < context->coupledSrJointCount; ++j )
		{
			r3JointSim* joint = context->coupledSrJoints[j];
			if ( ( joint->forceThreshold < FLT_MAX || joint->torqueThreshold < FLT_MAX ) &&
				 r3GetBit( jointStateBitSet, joint->jointId ) == false )
			{
				float force, torque;
				r3GetJointReaction( world, joint, context->inv_h, &force, &torque );
				if ( force >= joint->forceThreshold || torque >= joint->torqueThreshold )
				{
					r3SetBit( jointStateBitSet, joint->jointId );
				}
			}
		}
	}

	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		if ( row->skip || row->impulse <= 0.0 ||
			 ( row->contact->friction <= 0.0f && row->contact->rollingResistance <= 0.0f ) )
		{
			continue;
		}
		r3MomentumAxis* axis = &row->velocity;
		r3EnergyStepWork* a = context->energyBudgets != NULL && axis->a.restMomentum > 0.0
								  ? context->energyBudgets + axis->a.body->localIndex
								  : NULL;
		r3EnergyStepWork* b = context->energyBudgets != NULL && axis->b.restMomentum > 0.0
								  ? context->energyBudgets + axis->b.body->localIndex
								  : NULL;
		r3Vec3d drive = r3ToVec3d( row->contact->tangentVelocity );
		drive = r3Sub3d( drive, r3Scale3d( r3Dot3d( drive, axis->normal ), axis->normal ) );
		r3Vec3 tangent = r3SolveSlidingFriction( world, axis,
												 (r3SlidingContact){
													 .anchorA = row->point->anchorA,
													 .anchorB = row->point->anchorB,
													 .conveyor = drive,
													 .friction = row->contact->friction,
													 .normalImpulse = row->impulse,
													 .budgetA = a,
													 .budgetB = b,
												 } );
		row->manifold->frictionImpulse = r3Add( row->manifold->frictionImpulse, tangent );
		if ( row->contact->rollingResistance > 0.0f )
		{
			r3Vec3 rolling = r3SolveRollingResistance(
				world, axis, row->impulse * row->contact->rollingResistance, a, b );
			row->manifold->rollingImpulse = r3Add( row->manifold->rollingImpulse, rolling );
		}
	}

	double correctionLimit = 0.25 * world->contactSpeed * context->h;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		row->totalImpulse += row->impulse;
		row->lastImpulse = row->impulse;
		if ( row->velocity.a.restMomentum > 0.0 )
		{
			row->velocity.a.restMomentum =
				r3BodyMomentumMass( row->velocity.a.body, row->velocity.a.sim, c ) * c;
		}
		if ( row->velocity.b.restMomentum > 0.0 )
		{
			row->velocity.b.restMomentum =
				r3BodyMomentumMass( row->velocity.b.body, row->velocity.b.sim, c ) * c;
		}
		r3CapNormalBody( context, &row->velocity.a );
		r3CapNormalBody( context, &row->velocity.b );
		r3RecoverNormalPenetration( row, correctionLimit );
		if ( !world->enableWarmStarting && !row->coupled )
		{
			row->impulse = 0.0;
		}
	}
}

void r3SolveRelativisticNormals( r3StepContext* context, bool firstSubstep )
{
	r3SolveNormalRange( context, context->relativisticNormals, context->relativisticNormalCount,
						firstSubstep );
}

void r3SolveRelativisticNormalRanges( r3StepContext* context, int start, int count )
{
	for ( int i = start; i < start + count; ++i )
	{
		r3NormalRange range = context->srNormalRanges[i];
		r3SolveNormalRange( context, context->relativisticNormals + range.start, range.count,
							context->firstSrSubstep );
	}
}

void r3RelaxRelativisticContactJoints( r3StepContext* context )
{
	if ( context->coupledSrJointCount == 0 )
	{
		return;
	}

	r3World* world = context->world;
	r3RelativisticNormalConstraint* rows = context->relativisticNormals;
	int count = context->relativisticNormalCount;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		if ( row->coupled && !row->skip )
		{
			// Preserve the rebound target as the joint bias is relaxed. A contact
			// that left the manifold keeps its already applied impact impulse.
			double separation = r3NormalSeparation( row );
			row->skip = separation > R3_LINEAR_SLOP && row->target > 0.0;
			if ( row->target <= 0.0 )
			{
				row->target = -fmax( 0.0, separation ) / context->h;
			}
			r3SyncMomentumBody( world, &row->velocity.a );
			r3SyncMomentumBody( world, &row->velocity.b );
		}
	}

	r3SolveContactSweeps( context, rows, count, false );

	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		if ( row->coupled )
		{
			row->totalImpulse += row->impulse - row->lastImpulse;
			row->lastImpulse = row->impulse;
			r3CapNormalBody( context, &row->velocity.a );
			r3CapNormalBody( context, &row->velocity.b );
			if ( !world->enableWarmStarting )
			{
				row->impulse = 0.0;
			}
		}
	}
}

void r3FinishRelativisticNormals( r3StepContext* context )
{
	int count = context->relativisticNormalCount;
	if ( count == 0 )
	{
		return;
	}

	r3World* world = context->world;
	r3TaskContext* task = world->taskContexts.data;
	r3RelativisticNormalConstraint* rows = context->relativisticNormals;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		row->point->normalImpulse = (float)row->lastImpulse;
		row->point->totalNormalImpulse = (float)row->totalImpulse;
		row->point->normalVelocity = (float)row->incoming;
		if ( ( row->contact->flags & r3_simEnableHitEvent ) != 0 && row->totalImpulse > 0.0 &&
			 -row->incoming > world->hitEventThreshold )
		{
			r3SetBit( &task->hitEventBitSet, row->contact->contactId );
			task->hasHitEvents = true;
		}
		row->contact->flags &= ~r3_simRelativisticNormal;
	}

	if ( context->srNormalRanges != NULL )
	{
		r3StackFree( &world->stack, context->srNormalRanges );
	}
	if ( context->coupledSrJoints != NULL )
	{
		r3StackFree( &world->stack, context->coupledSrJoints );
		r3StackFree( &world->stack, context->coupledSrJointMask );
	}
	r3StackFree( &world->stack, context->relativisticNormals );
	context->relativisticNormals = NULL;
	context->relativisticNormalCount = 0;
}

typedef struct r3GroupMomentum
{
	r3MomentumBody body;
	r3Vec4d incoming;
	r3Vec3d delta;
} r3GroupMomentum;

static r3Vec4d r3GroupRestitutionMomentum( const r3GroupMomentum* body, double scale )
{
	r3Vec3d p = r3Add3d( r3SpatialMomentum( body->incoming ), r3Scale3d( scale, body->delta ) );
	return (r3Vec4d){ p.x, p.y, p.z, hypot( r3Length3d( p ), body->body.restMomentum ) };
}

static double r3GroupEnergyChange( const r3GroupMomentum* bodies, int count, double scale,
								   double c )
{
	double change = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		r3Vec4d after = r3GroupRestitutionMomentum( bodies + i, scale );
		change += r3EnergyChangeAtFixedMass( bodies[i].incoming, after, c );
	}
	return change;
}

bool r3SolveElasticImpactGroup( r3StepContext* context, const r3ImpactNormal* normals,
								int normalCount, const int* indices, int bodyCount,
								r3Vec4d* outgoing )
{
	r3World* world = context->world;
	double c = world->speedOfLight;
	r3GroupMomentum* bodies = r3StackAlloc( &world->stack, bodyCount * sizeof( r3GroupMomentum ),
											"impact group momenta" );
	r3RelativisticNormalConstraint* rows =
		r3StackAlloc( &world->stack, normalCount * sizeof( r3RelativisticNormalConstraint ),
					  "impact group normals" );
	for ( int i = 0; i < bodyCount; ++i )
	{
		int index = indices[i];
		r3BodySim* sim = r3ImpactSim( context, index );
		r3MomentumBody body = { .body = world->bodies.data + sim->bodyId,
								.sim = sim,
								.state = r3ImpactState( context, index ) };
		body.restMomentum = r3BodyMomentumMass( body.body, body.sim, c ) * c;
		bodies[i] = (r3GroupMomentum){ .body = body, .incoming = body.sim->momentum };
	}

	for ( int i = 0; i < normalCount; ++i )
	{
		const r3ImpactNormal* normal = normals + i;
		rows[i] = (r3RelativisticNormalConstraint){
			.velocity =
				{
					.a = bodies[normal->indexA].body,
					.b = bodies[normal->indexB].body,
					.normal = normal->normal,
				},
		};
	}

	// Compress the entire contact group by solving for nonnegative impulses
	// that stop closure along all active normals.
	for ( int iteration = 0; iteration < 64; ++iteration )
	{
		bool changed = false;
		for ( int j = 0; j < normalCount; ++j )
		{
			int i = ( iteration & 1 ) == 0 ? j : normalCount - 1 - j;
			double impulse = r3SolveNormalImpulse( &rows[i].velocity, rows[i].impulse, 0.0, c );
			changed = changed || impulse != 0.0;
			rows[i].impulse += impulse;
			r3ApplyNormalImpulse( &rows[i].velocity, impulse );
		}
		if ( !changed )
		{
			break;
		}
	}

	for ( int i = 0; i < bodyCount; ++i )
	{
		r3GroupMomentum* body = bodies + i;
		body->delta = r3Sub3d( r3SpatialMomentum( body->body.sim->momentum ),
							   r3SpatialMomentum( body->incoming ) );
		body->body.sim->momentum = body->incoming;
		body->body.state->linearVelocity = r3SolverVelocityFromMomentum( body->incoming, c );
	}

	// The sum of on-shell energies is convex along the compression
	// impulses. Find the rebound that restores the incoming energy while
	// applying only scaled, equal-and-opposite normal impulses.
	bool success = r3GroupEnergyChange( bodies, bodyCount, 1.0, c ) < 0.0;
	if ( success )
	{
		double lo = 1.0;
		double hi = 2.0;
		for ( int i = 0; i < 12 && r3GroupEnergyChange( bodies, bodyCount, hi, c ) < 0.0; ++i )
		{
			hi *= 2.0;
		}
		success = r3GroupEnergyChange( bodies, bodyCount, hi, c ) >= 0.0;
		for ( int i = 0; success && i < 55; ++i )
		{
			double scale = 0.5 * ( lo + hi );
			if ( r3GroupEnergyChange( bodies, bodyCount, scale, c ) < 0.0 )
			{
				lo = scale;
			}
			else
			{
				hi = scale;
			}
		}
		for ( int i = 0; success && i < bodyCount; ++i )
		{
			outgoing[i] = r3GroupRestitutionMomentum( bodies + i, 0.5 * ( lo + hi ) );
		}
		for ( int i = 0; success && i < normalCount; ++i )
		{
			const r3ImpactNormal* normal = normals + i;
			double va = r3MomentumAxisProjection( outgoing[normal->indexA], normal->normal, c );
			double vb = r3MomentumAxisProjection( outgoing[normal->indexB], normal->normal, c );
			success = vb - va >= -1.0e-9 * c;
		}
	}
	r3StackFree( &world->stack, rows );
	r3StackFree( &world->stack, bodies );
	return success;
}
