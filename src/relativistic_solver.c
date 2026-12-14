// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_solver.h"

#include "body.h"
#include "joint.h"
#include "physics_world.h"
#include "relativistic_constraint.h"
#include "relativistic_geometry.h"
#include "shape.h"
#include "solver.h"
#include "solver_set.h"

#include <stdlib.h>

static bool r3SphereCenterMatchesMassCenter( float center, float massCenter )
{
	// Computing mass from one shape still multiplies its center by the mass
	// and divides by the total mass using a rounded reciprocal.
	return fabs( (double)massCenter - center ) <= 2.0 * FLT_EPSILON * fabs( (double)center );
}

static bool r3IsRelativisticImpactShape( const r3Body* body, const r3Shape* shape )
{
	return r3IsConvex( shape->type ) && shape->sensorIndex == R3_NULL_INDEX &&
		   body->type == r3_dynamicBody && body->setIndex >= r3_awakeSet && body->mass > 0.0f;
}

static bool r3HasImpactConstraints( const r3World* world, const r3Body* body )
{
	return ( body->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 ||
		   r3BodyHasMechanicalJoint( world, body );
}

static bool r3IsRelativisticSphereBody( const r3World* world, const r3Body* body, const r3BodySim* sim,
										const r3Shape* shape )
{
	return shape->type == r3_sphereShape && shape->sphere.radius > 0.0f && body->shapeCount == 1 &&
		   r3IsRelativisticImpactShape( body, shape ) && !r3HasImpactConstraints( world, body ) &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.x, sim->localCenter.x ) &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.y, sim->localCenter.y ) &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.z, sim->localCenter.z );
}

static r3Vec3d r3BodyCenterDifference( const r3BodySim* a, const r3BodySim* b )
{
	return (r3Vec3d){ (double)b->center.x - (double)a->center.x,
					  (double)b->center.y - (double)a->center.y,
					  (double)b->center.z - (double)a->center.z };
}

static bool r3SpherePairUsesPersistentContact( const r3World* world, const r3Shape* a,
											   const r3BodySim* simA, const r3Shape* b,
											   const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( !r3IsRelativisticSphereBody( world, bodyA, simA, a ) ||
		 !r3IsRelativisticSphereBody( world, bodyB, simB, b ) )
	{
		return false;
	}
	r3Vec3d offset = r3BodyCenterDifference( simA, simB );
	double slop = 0.25 * R3_LINEAR_SLOP;
	double bound = a->sphere.radius + b->sphere.radius + slop;
	if ( r3Dot3d( offset, offset ) > bound * bound )
	{
		return false;
	}

	double c = world->speedOfLight;
	r3Vec3d va = r3VelocityFromMomentum( simA->momentum, c );
	r3Vec3d vb = r3VelocityFromMomentum( simB->momentum, c );
	double invA =
		world->contractShapes ? r3BodyMomentumMass( bodyA, simA, c ) * c / simA->momentum.w : 1.0;
	double invB =
		world->contractShapes ? r3BodyMomentumMass( bodyB, simB, c ) * c / simB->momentum.w : 1.0;
	r3RelativisticSphere sa = r3MakeRelativisticSphere( a->sphere.radius, va, invA );
	r3RelativisticSphere sb = r3MakeRelativisticSphere( b->sphere.radius, vb, invB );
	r3RelativisticSphereContact contact = r3ComputeRelativisticSphereContact( sa, sb, offset );
	if ( r3Dot3d( contact.normal, contact.normal ) == 0.0 )
	{
		return contact.type == r3_sphereOverlapping;
	}
	r3Vec3d support = r3Add3d( r3RelativisticSphereSupport( sa, contact.normal ),
							   r3RelativisticSphereSupport( sb, contact.normal ) );
	double gap = r3Dot3d( contact.normal, r3Sub3d( offset, support ) );
	double speed = r3Dot3d( r3Sub3d( vb, va ), contact.normal );
	return gap < -slop || ( gap <= slop && fabs( speed ) <= world->restitutionThreshold );
}

double r3GetRelativisticImpactRestitution( r3World* world, const r3Shape* a, const r3BodySim* simA,
										   const r3Shape* b, const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( world->relativityMode != r3_relativitySpecial ||
		 !r3IsRelativisticImpactShape( bodyA, a ) || !r3IsRelativisticImpactShape( bodyB, b ) )
	{
		return r3_impactUnsupported;
	}
	if ( r3HasImpactConstraints( world, bodyA ) || r3HasImpactConstraints( world, bodyB ) )
	{
		return world->enableContinuous ? r3_impactContactHandoff : r3_impactUnsupported;
	}
	bool spherePair = r3IsRelativisticSphereBody( world, bodyA, simA, a ) &&
					  r3IsRelativisticSphereBody( world, bodyB, simB, b );
	if ( !world->enableContinuous && !spherePair )
	{
		return r3_impactUnsupported;
	}

	if ( a->id > b->id )
	{
		const r3Shape* swap = a;
		a = b;
		b = swap;
	}
	r3SurfaceMaterial ma = a->material;
	r3SurfaceMaterial mb = b->material;
	if ( ma.rollingResistance != 0.0f || mb.rollingResistance != 0.0f ||
		 r3LengthSquared( ma.tangentVelocity ) != 0.0f || r3LengthSquared( mb.tangentVelocity ) != 0.0f )
	{
		return world->enableContinuous ? r3_impactContactHandoff : r3_impactUnsupported;
	}
	if ( world->frictionCallback( ma.friction, ma.userMaterialId, mb.friction, mb.userMaterialId ) != 0.0f )
	{
		return world->enableContinuous ? r3_impactContactHandoff : r3_impactUnsupported;
	}
	double restitution = world->restitutionCallback( ma.restitution, ma.userMaterialId,
													 mb.restitution, mb.userMaterialId );
	return restitution >= 0.0 && restitution <= 1.0 ? restitution : r3_impactUnsupported;
}

bool r3PairUsesPersistentContact( const r3World* world, const r3Shape* a, const r3BodySim* simA,
								  const r3Shape* b, const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( r3IsRelativisticSphereBody( world, bodyA, simA, a ) &&
		 r3IsRelativisticSphereBody( world, bodyB, simB, b ) )
	{
		return r3SpherePairUsesPersistentContact( world, a, simA, b, simB );
	}
	r3LabConvex convexA = r3MakeLabConvex( world, bodyA, simA, a, simA->transform.q );
	r3LabConvex convexB = r3MakeLabConvex( world, bodyB, simB, b, simB->transform.q );
	return !r3LabConvexPairSeparated( &convexA, &convexB, r3BodyCenterDifference( simA, simB ) );
}

static bool r3FilterRelativisticImpactPair( r3World* world, const r3Shape* a, const r3Shape* b )
{
	if ( world->customFilterFcn == NULL ||
		 ( ( a->flags | b->flags ) & r3_enableCustomFiltering ) == 0 )
	{
		return true;
	}

	if ( a->id > b->id )
	{
		const r3Shape* swap = a;
		a = b;
		b = swap;
	}
	r3ShapeId idA = { a->id + 1, world->worldId, a->generation };
	r3ShapeId idB = { b->id + 1, world->worldId, b->generation };
	return world->customFilterFcn( idA, idB, world->customFilterContext );
}

static bool r3PreSolveRelativisticImpact( const r3World* world, const r3Shape* a, const r3Shape* b,
										 r3Pos base, r3Vec3d offset, r3Vec3d normal )
{
	if ( world->preSolveFcn == NULL || ( ( a->flags | b->flags ) & r3_enablePreSolveEvents ) == 0 )
	{
		return true;
	}

	r3ShapeId idA = { a->id + 1, world->worldId, a->generation };
	r3ShapeId idB = { b->id + 1, world->worldId, b->generation };
	r3Pos point = { base.x + offset.x, base.y + offset.y, base.z + offset.z };
	return world->preSolveFcn( idA, idB, point, r3Vec3From3d( normal ), world->preSolveContext );
}

static r3RelativisticSphere r3MakeImpactSphere( const r3World* world, const r3Shape* shape,
												double inverseGamma, r3Vec3d velocity )
{
	return r3MakeRelativisticSphere( shape->sphere.radius, velocity,
									 world->contractShapes ? inverseGamma : 1.0 );
}

static void r3UpdateImpactMotion( const r3World* world, const r3Body* body, const r3BodySim* sim,
								  r3ImpactDrift* drift )
{
	double restMomentum =
		r3BodyMomentumMass( body, sim, world->speedOfLight ) * world->speedOfLight;
	double inverseGamma = restMomentum / sim->momentum.w;
	r3Vec3d velocity = r3VelocityFromMomentum( sim->momentum, world->speedOfLight );
	drift->inverseGamma = inverseGamma;
	drift->restMomentum = restMomentum;
	drift->motion.velocity = velocity;
	if ( drift->analyticSphere )
	{
		drift->motion.sphere = r3MakeImpactSphere( world, drift->shape, inverseGamma, velocity );
	}
}

static r3Vec3d r3SpherePositionRoundoff( r3Pos center, r3Vec3d displacement )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	const double positionEpsilon = DBL_EPSILON;
#else
	const double positionEpsilon = FLT_EPSILON;
#endif
	// The world center and the accumulated float substep displacement have
	// separate storage precision. Bound their rounding errors componentwise.
	return (r3Vec3d){
		0.5 * ( positionEpsilon * fabs( center.x ) + FLT_EPSILON * fabs( displacement.x ) ),
		0.5 * ( positionEpsilon * fabs( center.y ) + FLT_EPSILON * fabs( displacement.y ) ),
		0.5 * ( positionEpsilon * fabs( center.z ) + FLT_EPSILON * fabs( displacement.z ) ),
	};
}

static bool r3IsSphereImpactCandidate( r3RelativisticSphereSweep sweep, bool continuous,
									   const r3ImpactDrift* a, const r3ImpactDrift* b )
{
	if ( !sweep.hit || sweep.grazing )
	{
		return false;
	}
	if ( !continuous || sweep.time > 0.0 || sweep.initialScaleSquared >= 1.0 - 16.0 * FLT_EPSILON )
	{
		return true;
	}

	// A swept event represents entry through the current contracted surface. The
	// outgoing surface can instantly expand over the other body. Only admit
	// an existing overlap when it is within the precision of the stored positions.
	r3Vec3d n = sweep.normal;
	r3Vec3d absoluteNormal = { fabs( n.x ), fabs( n.y ), fabs( n.z ) };
	double roundoff =
		r3Dot3d( absoluteNormal, r3Add3d( a->positionRoundoff, b->positionRoundoff ) );
	r3Vec3d supportA = r3RelativisticSphereSupport( a->motion.sphere, n );
	r3Vec3d supportB = r3RelativisticSphereSupport( b->motion.sphere, n );
	double width = r3Dot3d( n, r3Add3d( supportA, supportB ) );
	// The Perram–Wertheim scale shrinks both support distances by the same factor.
	double penetration =
		( 1.0 - sweep.initialScaleSquared ) * width / ( 1.0 + sqrt( sweep.initialScaleSquared ) );
	return width > 0.0 && penetration <= roundoff;
}

static bool r3SphereKickCausedOverlap( const r3World* world, const r3ImpactDrift* a,
									   const r3ImpactDrift* b, r3Vec3d separation )
{
	if ( !world->contractShapes || a->hadSphereImpact || b->hadSphereImpact )
	{
		return false;
	}

	double c = world->speedOfLight;
	r3RelativisticSphere previousA =
		r3MakeImpactSphere( world, a->shape, a->restFrame.restMomentum / a->restFrame.momentum.w,
							r3VelocityFromMomentum( a->restFrame.momentum, c ) );
	r3RelativisticSphere previousB =
		r3MakeImpactSphere( world, b->shape, b->restFrame.restMomentum / b->restFrame.momentum.w,
							r3VelocityFromMomentum( b->restFrame.momentum, c ) );
	return r3ComputeRelativisticSphereContact( previousA, previousB, separation ).type ==
		   r3_sphereSeparated;
}

static r3Contraction r3ContractionBeforeKick( const r3ImpactDrift* drift )
{
	r3Vec3d momentum = r3SpatialMomentum( drift->restFrame.momentum );
	double length = r3Length3d( momentum );
	return length > 0.0
			   ? (r3Contraction){ r3Scale3d( 1.0 / length, momentum ),
								  drift->restFrame.restMomentum / drift->restFrame.momentum.w }
			   : (r3Contraction){ .inverseGamma = 1.0 };
}

static bool r3ImpactMomentumChanged( const r3BodySim* sim, const r3ImpactDrift* drift )
{
	r3Vec3d change = r3Sub3d( r3SpatialMomentum( sim->momentum ),
							  r3SpatialMomentum( drift->restFrame.momentum ) );
	return r3Dot3d( change, change ) > 0.0;
}

typedef struct r3ConvexImpact
{
	r3LabConvexCast cast;
	const r3Shape* shapeA;
	const r3Shape* shapeB;
	double restitution;
} r3ConvexImpact;

static r3ConvexImpact r3FindConvexImpact( r3World* world, const r3BodySim* simA,
										  const r3BodySim* simB, r3Quat rotationA, r3Quat rotationB,
										  r3Vec3d position, r3Vec3d velocity, double horizon,
										  const r3Contraction* beforeKick, r3Vec3d displacementA,
										  r3Vec3d velocityA )
{
	// Contraction can only shrink the distance from each center of mass.
	// Reject paths outside the sum of the bodies' rest-space bounding radii.
	double speedSquared = r3Dot3d( velocity, velocity );
	if ( speedSquared == 0.0 )
	{
		return (r3ConvexImpact){ 0 };
	}
	double nearestTime =
		fmin( horizon, fmax( 0.0, -r3Dot3d( position, velocity ) / speedSquared ) );
	r3Vec3d nearest = r3Add3d( position, r3Scale3d( nearestTime, velocity ) );
	double nearestSquared = r3Dot3d( nearest, nearest );

	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	r3ConvexImpact best = { 0 };
	for ( int idA = bodyA->headShapeId; idA != R3_NULL_INDEX; )
	{
		const r3Shape* shapeA = world->shapes.data + idA;
		idA = shapeA->nextShapeId;
		if ( !r3IsRelativisticImpactShape( bodyA, shapeA ) )
		{
			continue;
		}
		r3LabConvex a = r3MakeLabConvex( world, bodyA, simA, shapeA, rotationA );
		double radiusA =
			r3Length3d( r3ToVec3d( r3ComputeShapeExtent( shapeA, simA->localCenter ).maxExtent ) );
		for ( int idB = bodyB->headShapeId; idB != R3_NULL_INDEX; )
		{
			const r3Shape* shapeB = world->shapes.data + idB;
			idB = shapeB->nextShapeId;
			if ( !r3IsRelativisticImpactShape( bodyB, shapeB ) ||
				 !r3ShouldShapesCollide( shapeA->filter, shapeB->filter ) )
			{
				continue;
			}
			double radiusB = r3Length3d(
				r3ToVec3d( r3ComputeShapeExtent( shapeB, simB->localCenter ).maxExtent ) );
			double bound = ( 1.0 + 4.0 * FLT_EPSILON ) * ( radiusA + radiusB );
			if ( nearestSquared > bound * bound )
			{
				continue;
			}
			r3LabConvex b = r3MakeLabConvex( world, bodyB, simB, shapeB, rotationB );
			const r3Contraction* previousB = beforeKick != NULL ? beforeKick + 1 : NULL;
			r3LabConvexCast cast = r3SweepLabConvexPairAfterKick( &a, &b, position, velocity,
																  horizon, beforeKick, previousB );
			if ( !cast.hit || ( best.cast.hit && cast.time >= horizon ) )
			{
				continue;
			}
			double restitution =
				r3GetRelativisticImpactRestitution( world, shapeA, simA, shapeB, simB );
			r3Vec3d eventOffset = r3Add3d( r3Add3d( displacementA, r3Scale3d( cast.time, velocityA ) ), cast.point );
			if ( restitution != r3_impactUnsupported && r3FilterRelativisticImpactPair( world, shapeA, shapeB ) &&
				 r3PreSolveRelativisticImpact( world, shapeA, shapeB, simA->center, eventOffset, cast.normal ) )
			{
				best = (r3ConvexImpact){ cast, shapeA, shapeB, restitution };
				horizon = cast.time;
			}
		}
	}
	return best;
}

static const r3Shape* r3FirstImpactShape( const r3World* world, const r3Body* body )
{
	for ( int id = body->headShapeId; id != R3_NULL_INDEX; )
	{
		const r3Shape* shape = world->shapes.data + id;
		if ( r3IsRelativisticImpactShape( body, shape ) )
		{
			return shape;
		}
		id = shape->nextShapeId;
	}
	return NULL;
}

typedef struct r3ImpactSleeper
{
	r3BodySim sim;
	r3BodyState state;
	r3ImpactDrift drift;
	r3EnergyStepWork budget;
	uint64_t queryStamp;
	bool active;
} r3ImpactSleeper;

// CCD owns these records until the prepared solver batches are finished.
typedef struct r3SleepingImpacts
{
	int awakeCount;
	int count;
	int activeCount;
	int* active;
	r3ImpactSleeper* bodies;
	int* bodyIndices;
	uint64_t queryStamp;
} r3SleepingImpacts;

static r3ImpactSleeper* r3GetImpactSleeper( r3StepContext* context, int index )
{
	r3SleepingImpacts* sleeping = context->sleepingImpacts;
	return sleeping != NULL && index >= sleeping->awakeCount
			   ? sleeping->bodies + index - sleeping->awakeCount
			   : NULL;
}

r3BodySim* r3ImpactSim( r3StepContext* context, int index )
{
	r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, index );
	return sleeper != NULL ? &sleeper->sim : context->sims + index;
}

r3BodyState* r3ImpactState( r3StepContext* context, int index )
{
	r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, index );
	return sleeper != NULL ? &sleeper->state : context->states + index;
}

static r3ImpactDrift* r3GetImpactDrift( r3StepContext* context, int index )
{
	r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, index );
	return sleeper != NULL ? &sleeper->drift : context->impactDrifts + index;
}

static r3EnergyStepWork* r3ImpactBudget( r3StepContext* context, int index )
{
	r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, index );
	return sleeper != NULL ? &sleeper->budget : context->energyBudgets + index;
}

static int r3ImpactActiveCount( r3StepContext* context, int awakeCount )
{
	return awakeCount +
		   ( context->sleepingImpacts != NULL ? context->sleepingImpacts->activeCount : 0 );
}

static int r3ImpactActiveIndex( r3StepContext* context, int awakeCount, int i )
{
	return i < awakeCount ? i : context->sleepingImpacts->active[i - awakeCount];
}

static r3AABB r3ImpactDriftBounds( const r3BodySim* sim, const r3ImpactDrift* drift,
								   double horizon );

void r3PrepareSleepingImpacts( r3StepContext* context, int awakeCount )
{
	r3World* world = context->world;
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return;
	}
	int capacity = 0;
	for ( int i = r3_firstSleepingSet; i < world->solverSets.count; ++i )
	{
		capacity += world->solverSets.data[i].bodySims.count;
	}
	if ( capacity == 0 )
	{
		return;
	}
	r3SleepingImpacts* sleeping =
		r3StackAlloc( &world->stack, sizeof( r3SleepingImpacts ), "sleeping CCD" );
	*sleeping = (r3SleepingImpacts){ .awakeCount = awakeCount };
	sleeping->bodies =
		r3StackAlloc( &world->stack, capacity * sizeof( r3ImpactSleeper ), "sleeping CCD bodies" );
	sleeping->active =
		r3StackAlloc( &world->stack, capacity * sizeof( int ), "activated CCD bodies" );
	sleeping->bodyIndices = r3StackAlloc( &world->stack, world->bodies.count * sizeof( int ),
										  "sleeping proxy body indices" );
	for ( int id = 0; id < world->bodies.count; ++id )
	{
		sleeping->bodyIndices[id] = R3_NULL_INDEX;
	}
	// The drift reads sleeping proxies from the existing dynamic tree.
	if ( world->userTreeTask != NULL )
	{
		world->finishTaskFcn( world->userTreeTask, world->userTaskContext );
		world->userTreeTask = NULL;
		--world->activeTaskCount;
		r3ValidateNoMoved( &world->broadPhase );
	}
	context->sleepingImpacts = sleeping;

	for ( int id = 0; id < world->bodies.count; ++id )
	{
		r3Body* body = world->bodies.data + id;
		if ( body->setIndex < r3_firstSleepingSet )
		{
			continue;
		}
		const r3BodySim* sim = r3GetBodySim( world, body );
		const r3Shape* shape = r3FirstImpactShape( world, body );
		bool sphere = shape != NULL && r3IsRelativisticSphereBody( world, body, sim, shape );
		if ( shape == NULL || ( !world->enableContinuous && !sphere ) )
		{
			continue;
		}
		r3ImpactSleeper* sleeper = sleeping->bodies + sleeping->count;
		*sleeper = (r3ImpactSleeper){ .sim = *sim, .state = r3_identityBodyState };
		sleeper->state.flags = body->flags;
		sleeper->drift = (r3ImpactDrift){
			.shape = shape,
			.analyticSphere = sphere,
			.integrated = true,
			.hasMechanicalJoint = r3BodyHasMechanicalJoint( world, body ),
			.constrained = r3HasImpactConstraints( world, body ),
			.restFrame = { sim->momentum, r3BodyMomentumMass( body, sim, world->speedOfLight ) *
											  world->speedOfLight },
			.positionRoundoff = r3SpherePositionRoundoff( sim->center, (r3Vec3d){ 0 } ),
			.radius = r3Length3d( r3ToVec3d( sim->maxExtent ) ) * ( 1.0 + 4.0 * FLT_EPSILON ) +
					  R3_LINEAR_SLOP };
		r3UpdateImpactMotion( world, body, sim, &sleeper->drift );
		sleeping->bodyIndices[id] = sleeping->count;
		++sleeping->count;
	}
}

void r3FinishSleepingImpacts( r3StepContext* context )
{
	r3SleepingImpacts* sleeping = context->sleepingImpacts;
	if ( sleeping == NULL )
	{
		return;
	}
	r3World* world = context->world;
	for ( int i = 0; i < sleeping->activeCount; ++i )
	{
		r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, sleeping->active[i] );
		r3Body* body = world->bodies.data + sleeper->sim.bodyId;
		r3WakeBody( world, body );
		r3BodySim* sim = r3GetBodySim( world, body );
		r3BodyState* state = world->solverSets.data[r3_awakeSet].bodyStates.data + body->localIndex;
		*sim = sleeper->sim;
		state->linearVelocity = sleeper->state.linearVelocity;
		state->angularVelocity = sleeper->state.angularVelocity;
		sim->center = r3OffsetPos( sim->center, sleeper->state.deltaPosition );
		if ( r3LengthSquared( sleeper->state.deltaRotation.v ) > 0.0f )
		{
			sim->transform.q =
				r3NormalizeQuat( r3MulQuat( sleeper->state.deltaRotation, sim->transform.q ) );
			sim->invInertiaWorld = r3RotateInertia( sim->transform.q, sim->invInertiaLocal );
		}
		sim->transform.p = r3OffsetPos(
			sim->center, r3Neg( r3RotateVector( sim->transform.q, sim->localCenter ) ) );
		sim->center0 = sim->center;
		sim->rotation0 = sim->transform.q;
		sim->force = r3Vec3_zero;
		sim->torque = r3Vec3_zero;
		body->flags =
			( body->flags & ~r3_isSpeedCapped ) | ( sleeper->state.flags & r3_isSpeedCapped );
		sim->flags |= r3_hadTimeOfImpact;
		for ( int id = body->headShapeId; id != R3_NULL_INDEX; )
		{
			r3Shape* shape = world->shapes.data + id;
			shape->aabb = r3ComputeFatShapeAABB( shape, sim->transform, R3_SPECULATIVE_DISTANCE );
			id = shape->nextShapeId;
		}
		r3RefreshBodyQueryBounds( world, body, sim );
		body->bodyMoveIndex = world->bodyMoveEvents.count;
		r3BodyMoveEvent event = { .userData = body->userData,
								  .transform = sim->transform,
								  .bodyId = { body->id + 1, world->worldId, body->generation } };
		r3Array_Push( world->bodyMoveEvents, event );
		r3AccumulateEnergyStepWork( world, &sleeper->budget );
	}
	r3StackFree( &world->stack, sleeping->bodyIndices );
	r3StackFree( &world->stack, sleeping->active );
	r3StackFree( &world->stack, sleeping->bodies );
	r3StackFree( &world->stack, sleeping );
	context->sleepingImpacts = NULL;
}

static void r3AdvanceImpactBodies( r3StepContext* context, double time )
{
	int awakeCount = context->world->solverSets.data[r3_awakeSet].bodySims.count;
	for ( int k = 0; k < r3ImpactActiveCount( context, awakeCount ); ++k )
	{
		int i = r3ImpactActiveIndex( context, awakeCount, k );
		r3ImpactDrift* drift = r3GetImpactDrift( context, i );
		if ( drift->integrated )
		{
			if ( !drift->blockedForContact )
			{
				drift->displacement =
					r3Add3d( drift->displacement, r3Scale3d( time, drift->motion.velocity ) );
			}
			r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, i );
			drift->elapsedProperTime += time * drift->inverseGamma;
			if ( sleeper != NULL && sleeper->active )
			{
				sleeper->sim.properTime += time * ( drift->inverseGamma - 1.0 );
			}
		}
	}
}

static void r3AdvanceImpactSpin( r3StepContext* context, int index )
{
	r3ImpactDrift* drift = r3GetImpactDrift( context, index );
	r3BodyState* state = r3ImpactState( context, index );
	double elapsed = drift->elapsedProperTime - drift->spinDriftTime;
	if ( elapsed > 0.0 )
	{
		state->angularVelocity = r3ApplyAngularMotionLocks( state->flags, state->angularVelocity );
		float speed = r3Length( state->angularVelocity );
		float limit = R3_MAX_ROTATION * context->inv_dt;
		if ( speed * drift->inverseGamma > limit && ( state->flags & r3_allowFastRotation ) == 0 )
		{
			double scale = limit / ( speed * drift->inverseGamma );
			r3Vec3 capped = r3MulSV( (float)scale, state->angularVelocity );
			if ( context->energyBudgets != NULL )
			{
				r3BodySim* sim = r3ImpactSim( context, index );
				r3Body* body = context->world->bodies.data + sim->bodyId;
				r3Quat pose = r3MulQuat( state->deltaRotation, sim->transform.q );
				double c = context->world->speedOfLight;
				double before = r3MeasureBodySpin( body, sim, pose, state->angularVelocity, c );
				double after = r3MeasureBodySpin( body, sim, pose, capped, c );
				r3ImpactBudget( context, index )->speedCapLossCorrection -=
					r3EnergyChangeFromSpin( sim->momentum, drift->restMomentum, before, after, c );
			}
			state->angularVelocity = capped;
			state->flags |= r3_isSpeedCapped;
		}
		r3DriftRestSpin( r3ImpactSim( context, index ), state, state->angularVelocity,
						 (float)elapsed );
		drift->spinDriftTime = drift->elapsedProperTime;
	}
}

static void r3ActivateImpactSleeper( r3StepContext* context, int index )
{
	r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, index );
	if ( sleeper != NULL && !sleeper->active )
	{
		r3SleepingImpacts* sleeping = context->sleepingImpacts;
		sleeper->active = true;
		sleeping->active[sleeping->activeCount++] = index;
	}
}

static void r3SetImpactMomentum( r3StepContext* context, int index, r3Vec4d outgoing, double heat )
{
	r3World* world = context->world;
	r3BodySim* sim = r3ImpactSim( context, index );
	r3BodyState* state = r3ImpactState( context, index );
	r3Body* body = world->bodies.data + sim->bodyId;
	if ( heat != 0.0 )
	{
		sim->internalEnergy += heat;
		r3RefreshBodyEffectiveMass( world, body, sim );
	}
	double mass = r3BodyMomentumMass( body, sim, world->speedOfLight );
	if ( heat != 0.0 )
	{
		// Use the accumulated heat as the source of truth for the new mass shell.
		outgoing =
			r3MomentumFromSpatial( r3SpatialMomentum( outgoing ), mass, world->speedOfLight );
	}
	sim->momentum = r3ClampMomentum( outgoing, mass, world->speedOfLight, world->maxGamma,
									 world->maxLinearSpeed );
	if ( context->energyBudgets != NULL )
	{
		r3EnergyStepWork* budget = r3ImpactBudget( context, index );
		budget->legacy.heatAdded += heat;
		double c = world->speedOfLight;
		double cap = r3EnergyChangeAtFixedMass( sim->momentum, outgoing, c );
		budget->legacy.speedCapLoss += cap;
		if ( cap != 0.0 )
		{
			r3Quat pose = r3MulQuat( state->deltaRotation, sim->transform.q );
			double spin = r3MeasureBodySpin( body, sim, pose, state->angularVelocity, c );
			r3Vec4d beforeCap = r3MomentumWithSpin( outgoing, mass * c, spin, c );
			r3Vec4d afterCap = r3MomentumWithSpin( sim->momentum, mass * c, spin, c );
			budget->speedCapLossCorrection +=
				r3EnergyChangeAtFixedMass( afterCap, beforeCap, c ) - cap;
		}
	}
	if ( sim->momentum.w != outgoing.w )
	{
		state->flags |= r3_isSpeedCapped;
	}
	state->flags |= r3_hadTimeOfImpact;
	state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
	r3ActivateImpactSleeper( context, index );
	r3ImpactDrift* drift = r3GetImpactDrift( context, index );
	drift->hadSphereImpact = true;
	r3UpdateImpactMotion( world, body, sim, drift );
}

static void r3ReportRelativisticHit( r3StepContext* context, int index,
									 const r3ConvexImpact* impact, double approachSpeed,
									 uint64_t materialB, double impactTime )
{
	r3World* world = context->world;
	const r3Shape* a = impact->shapeA;
	const r3Shape* b = impact->shapeB;
	if ( approachSpeed <= world->hitEventThreshold ||
		 ( ( a->flags | b->flags ) & r3_enableHitEvents ) == 0 )
	{
		return;
	}

	r3Vec3d point = r3Add3d( r3GetImpactDrift( context, index )->displacement, impact->cast.point );
	r3Pos center = r3ImpactSim( context, index )->center;
	r3Vec3 normal = r3Vec3From3d( impact->cast.normal );
	uint64_t materialA = a->material.userMaterialId;
	if ( a->id > b->id )
	{
		R3_SWAP( a, b );
		R3_SWAP( materialA, materialB );
		normal = r3Neg( normal );
	}
	r3ContactHitEvent event = {
		.shapeIdA = { a->id + 1, world->worldId, a->generation },
		.shapeIdB = { b->id + 1, world->worldId, b->generation },
		.contactId = r3_nullContactId,
		.point = { center.x + point.x, center.y + point.y, center.z + point.z },
		.normal = normal,
		.approachSpeed = (float)approachSpeed,
		.userMaterialIdA = materialA,
		.userMaterialIdB = materialB,
		.impactTime = impactTime,
		.hasImpactTime = true,
	};
	r3Array_Push( world->contactHitEvents, event );
}

static double r3MixWallRestitution( const r3World* world, const r3SurfaceMaterial* a,
									const r3SurfaceMaterial* b )
{
	double restitution = world->restitutionCallback( a->restitution, a->userMaterialId,
													 b->restitution, b->userMaterialId );
	return restitution >= 0.0 && restitution <= 1.0 ? restitution : -1.0;
}

static double r3GetStaticWallRestitution( const r3World* world, const r3SurfaceMaterial* moving,
										  const r3SurfaceMaterial* target, bool movingFirst )
{
	if ( target == NULL || moving->rollingResistance != 0.0f || target->rollingResistance != 0.0f ||
		 r3LengthSquared( moving->tangentVelocity ) != 0.0f || r3LengthSquared( target->tangentVelocity ) != 0.0f )
	{
		return -1.0;
	}

	const r3SurfaceMaterial* a = movingFirst ? moving : target;
	const r3SurfaceMaterial* b = movingFirst ? target : moving;
	double restitution = r3MixWallRestitution( world, a, b );
	if ( world->frictionCallback( a->friction, a->userMaterialId, b->friction,
								  b->userMaterialId ) != 0.0f )
	{
		return -1.0;
	}
	return restitution;
}

static bool r3IsKinematicWallPair( const r3World* world, const r3Shape* moving,
								   const r3Shape* wall )
{
	const r3Body* mover = world->bodies.data + moving->bodyId;
	const r3Body* target = world->bodies.data + wall->bodyId;
	return target->type == r3_kinematicBody && r3IsRelativisticImpactShape( mover, moving ) &&
		   r3IsConvex( wall->type ) && wall->sensorIndex == R3_NULL_INDEX;
}

bool r3KinematicWallSupportsSweep( const r3World* world, const r3Shape* moving,
								   const r3Shape* wall )
{
	if ( !r3IsKinematicWallPair( world, moving, wall ) )
	{
		return false;
	}
	const r3Shape* a = moving->id < wall->id ? moving : wall;
	const r3Shape* b = a == moving ? wall : moving;
	return r3MixWallRestitution( world, &a->material, &b->material ) >= 0.0;
}

bool r3ContactUsesSweptWall( r3World* world, const r3Contact* contact, int triangleIndex )
{
	if ( !world->enableContinuous )
	{
		return false;
	}
	const r3Shape* a = world->shapes.data + contact->shapeIdA;
	const r3Shape* b = world->shapes.data + contact->shapeIdB;
	const r3Body* bodyA = world->bodies.data + a->bodyId;
	const r3Body* bodyB = world->bodies.data + b->bodyId;
	if ( bodyA->type == r3_dynamicBody && bodyB->type == r3_dynamicBody )
	{
		return false;
	}
	const r3Body* moving = bodyA->type == r3_dynamicBody ? bodyA : bodyB;
	const r3Shape* mover = bodyA->type == r3_dynamicBody ? a : b;
	const r3Shape* wall = mover == a ? b : a;
	if ( !r3IsRelativisticImpactShape( moving, mover ) ||
		 r3BodyHasMechanicalJoint( world, moving ) )
	{
		return false;
	}
	if ( ( moving->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 &&
		 contact->manifoldCount > 0 )
	{
		r3Vec3d allowed =
			r3ApplyLinearMotionLocks( moving->flags, r3ToVec3d( contact->manifolds[0].normal ) );
		if ( r3Dot3d( allowed, allowed ) == 0.0 )
		{
			return false;
		}
	}

	if ( ( mover == a ? bodyB : bodyA )->type == r3_kinematicBody )
	{
		return r3KinematicWallSupportsSweep( world, mover, wall );
	}
	if ( world->preSolveFcn != NULL && ( ( a->flags | b->flags ) & r3_enablePreSolveEvents ) != 0 )
	{
		return false;
	}
	const r3SurfaceMaterial* material =
		r3GetShapeSurfaceMaterial( wall, contact->childIndex, triangleIndex );
	return r3GetStaticWallRestitution( world, &mover->material, material, mover->id < wall->id ) >=
		   0.0;
}

static bool r3ReflectLabWallMomentum( const r3World* world, double restitution, r3Vec3d normal,
									  double wallNormalSpeed, double mass, r3Vec4d incoming,
									  r3Vec4d* outgoing, double* heat )
{
	if ( restitution < 0.0 )
	{
		return false;
	}

	// Reflect the component along the spacelike normal to the moving plane.
	// In the wall frame the change is purely spatial. Restitution scales
	// that component, with the released wall-frame energy heating the body.
	double c = world->speedOfLight;
	double beta = wallNormalSpeed / c;
	double normSquared = ( 1.0 - beta ) * ( 1.0 + beta );
	r3Vec3d momentum = r3SpatialMomentum( incoming );
	double projection = r3Dot3d( momentum, normal ) - beta * incoming.w;
	if ( projection >= 0.0 || normSquared <= 0.0 )
	{
		return false;
	}

	double push = -( 1.0 + restitution ) * projection / normSquared;
	double growth =
		( 1.0 - restitution ) * ( 1.0 + restitution ) * projection * projection / normSquared;
	double restMomentum = mass * c;
	double nextRestMomentum = hypot( restMomentum, sqrt( growth ) );
	double dh = c * growth / ( nextRestMomentum + restMomentum );
	double w = incoming.w + push * beta;
	if ( !world->enableEnergyAccounting && growth > 0.0 )
	{
		// Discard the lost wall-frame kinetic energy while preserving the
		// cold mass shell. Boost that energy loss back with the wall normal.
		double gamma = 1.0 / sqrt( normSquared );
		double transverse = r3Length3d( r3Cross3d( momentum, normal ) );
		double outgoingWallW =
			hypot( hypot( restMomentum, transverse ), restitution * projection * gamma );
		double incomingWallW = hypot( outgoingWallW, sqrt( growth ) );
		double loss = gamma * growth / ( incomingWallW + outgoingWallW );
		push -= beta * loss;
		w -= loss;
		dh = 0.0;
	}
	momentum = r3Add3d( momentum, r3Scale3d( push, normal ) );
	*outgoing = (r3Vec4d){ momentum.x, momentum.y, momentum.z, w };
	*heat = dh;
	return true;
}

static bool r3ReflectConstrainedLabWallMomentum(
	const r3World* world, uint32_t flags, double restitution, r3Vec3d normal, r3Vec3d wallVelocity,
	double mass, r3Vec4d incoming, r3Vec4d* outgoing, double* heat, r3Vec3d* reflectNormalOut,
	double* wallNormalSpeedOut, double* allowedLengthOut, bool* blockedByLock )
{
	r3Vec3d allowed = r3ApplyLinearMotionLocks( flags, normal );
	double allowedLength = r3Length3d( allowed );
	if ( allowedLength == 0.0 )
	{
		if ( blockedByLock != NULL )
		{
			*blockedByLock = r3Dot3d( wallVelocity, normal ) > 0.0;
		}
		return false;
	}

	r3Vec3d reflectNormal = r3Scale3d( 1.0 / allowedLength, allowed );
	double wallNormalSpeed = r3Dot3d( wallVelocity, normal ) / allowedLength;
	if ( blockedByLock != NULL )
	{
		*blockedByLock = false;
		if ( ( flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
		{
			// An oblique guide can require more speed along its free axis
			// than the world allows, even for a subluminal wall.
			double c = world->speedOfLight;
			double properLimit = r3ProperSpeedLimit( c, world->maxGamma, world->maxLinearSpeed );
			double speedLimit = properLimit / hypot( 1.0, properLimit / c );
			*blockedByLock = wallNormalSpeed > speedLimit;
			if ( *blockedByLock )
			{
				return false;
			}
		}
	}
	if ( reflectNormalOut != NULL )
	{
		*reflectNormalOut = reflectNormal;
	}
	if ( wallNormalSpeedOut != NULL )
	{
		*wallNormalSpeedOut = wallNormalSpeed;
	}
	if ( allowedLengthOut != NULL )
	{
		*allowedLengthOut = allowedLength;
	}
	return r3ReflectLabWallMomentum( world, restitution, reflectNormal, wallNormalSpeed, mass,
									 incoming, outgoing, heat );
}

typedef struct r3KinematicImpact
{
	r3ConvexImpact contact;
	r3Vec4d outgoing;
	r3Vec3d wallNormal;
	double wallNormalSpeed;
	double wallAllowedLength;
	double heat;
	double approachSpeed;
	r3Vec3 wallAnchor;
	r3Vec3 conveyor;
	double friction;
	double rollingLength;
	bool blockedByLock;
} r3KinematicImpact;

static r3KinematicImpact r3CastKinematicImpact( r3World* world, const r3BodySim* movingSim,
												const r3BodySim* targetSim, r3Quat movingRotation,
												r3Quat targetRotation, r3Vec3d start,
												r3Vec3d velocity, r3Vec3d wallDisplacement, double horizon,
												const r3Contraction* beforeKick )
{
	r3Body* moving = world->bodies.data + movingSim->bodyId;
	r3Body* target = world->bodies.data + targetSim->bodyId;
	r3KinematicImpact best = { 0 };
	if ( !r3ShouldBodiesCollide( world, moving, target ) )
	{
		return best;
	}
	r3Vec3d wallVelocity = r3VelocityFromMomentum( targetSim->momentum, world->speedOfLight );
	for ( int idA = moving->headShapeId; idA != R3_NULL_INDEX; )
	{
		const r3Shape* a = world->shapes.data + idA;
		idA = a->nextShapeId;
		if ( !r3IsRelativisticImpactShape( moving, a ) )
		{
			continue;
		}
		r3LabConvex aLab = r3MakeLabConvex( world, moving, movingSim, a, movingRotation );
		for ( int idB = target->headShapeId; idB != R3_NULL_INDEX; )
		{
			const r3Shape* b = world->shapes.data + idB;
			idB = b->nextShapeId;
			if ( !r3ShouldShapesCollide( a->filter, b->filter ) ||
				 !r3IsKinematicWallPair( world, a, b ) )
			{
				continue;
			}
			r3LabConvex bLab = r3MakeLabConvex( world, target, targetSim, b, targetRotation );
			r3LabConvexCast hit = r3SweepLabConvexPairAfterKick( &bLab, &aLab, start, velocity,
																 horizon, NULL, beforeKick );
			if ( !hit.hit || ( best.contact.cast.hit && hit.time >= horizon ) )
			{
				continue;
			}
			const r3SurfaceMaterial* first = a->id < b->id ? &a->material : &b->material;
			const r3SurfaceMaterial* second = a->id < b->id ? &b->material : &a->material;
			double restitution = r3MixWallRestitution( world, first, second );
			if ( restitution < 0.0 )
			{
				continue;
			}
			r3Vec4d reflected = { 0 };
			double reflectedHeat = 0.0;
			r3Vec3d wallNormal = { 0 };
			double wallNormalSpeed = 0.0;
			double wallAllowedLength = 1.0;
			bool blockedByLock = false;
			double mass = r3BodyMomentumMass( moving, movingSim, world->speedOfLight );
			bool reflectedOk = r3ReflectConstrainedLabWallMomentum(
				world, moving->flags, restitution, hit.normal, wallVelocity, mass,
				movingSim->momentum, &reflected, &reflectedHeat, &wallNormal, &wallNormalSpeed,
				&wallAllowedLength, &blockedByLock );
			if ( ( !reflectedOk && !blockedByLock ) ||
				 !r3FilterRelativisticImpactPair( world, a, b ) )
			{
				continue;
			}
			r3Vec3d wallTravel = r3Add3d( wallDisplacement, r3Scale3d( hit.time, wallVelocity ) );
			if ( !r3PreSolveRelativisticImpact( world, b, a, targetSim->center, r3Add3d( wallTravel, hit.point ), hit.normal ) )
			{
				continue;
			}

			r3Vec3d center = r3Add3d( start, r3Scale3d( hit.time, velocity ) );
			double approachSpeed = -r3Dot3d( velocity, hit.normal );
			r3Vec3 wallAnchor = r3Vec3From3d( hit.point );
			hit.normal = r3Scale3d( -1.0, hit.normal );
			hit.point = r3Sub3d( hit.point, center );
			best = (r3KinematicImpact){
				.contact = { hit, a, b, restitution },
				.outgoing = reflected,
				.wallNormal = wallNormal,
				.wallNormalSpeed = wallNormalSpeed,
				.wallAllowedLength = wallAllowedLength,
				.heat = reflectedHeat,
				.approachSpeed = approachSpeed,
				.wallAnchor = wallAnchor,
				.conveyor = r3Sub( r3RotateVector( targetRotation, b->material.tangentVelocity ),
								   r3RotateVector( movingRotation, a->material.tangentVelocity ) ),
				.friction = world->frictionCallback( first->friction, first->userMaterialId,
													 second->friction, second->userMaterialId ),
				.rollingLength = r3ContactRollingLength( a, b, &a->material, &b->material ),
				.blockedByLock = blockedByLock,
			};
			horizon = hit.time;
		}
	}
	return best;
}

static r3KinematicImpact r3FindKinematicWallImpact( r3StepContext* context, int movingIndex,
													const r3BodySim* targetSim, const r3BodyState* targetState, r3Vec3d wallDisplacement,
													r3Vec3d wallVelocity, double elapsed,
													double horizon )
{
	r3World* world = context->world;
	r3BodySim* movingSim = r3ImpactSim( context, movingIndex );
	const r3ImpactDrift* drift = r3GetImpactDrift( context, movingIndex );
	r3Contraction previous;
	const r3Contraction* beforeKick = NULL;
	if ( world->contractShapes && elapsed == 0.0 && !drift->hadSphereImpact &&
		 r3ImpactMomentumChanged( movingSim, drift ) )
	{
		previous = r3ContractionBeforeKick( drift );
		beforeKick = &previous;
	}
	r3Quat movingRotation = r3NormalizeQuat(
		r3MulQuat( r3ImpactState( context, movingIndex )->deltaRotation, movingSim->transform.q ) );
	r3Vec3d start = r3Add3d( r3BodyCenterDifference( targetSim, movingSim ),
							 r3Sub3d( drift->displacement, wallDisplacement ) );
	r3Vec3d velocity = r3Sub3d( drift->motion.velocity, wallVelocity );
	r3Quat targetRotation = targetSim->transform.q;
	if ( targetState != NULL )
	{
		targetRotation = r3NormalizeQuat( r3MulQuat( targetState->deltaRotation, targetRotation ) );
	}

	return r3CastKinematicImpact( world, movingSim, targetSim, movingRotation, targetRotation,
								  start, velocity, wallDisplacement, horizon, beforeKick );
}

static r3ConvexImpact r3EvaluateDriftPair( r3StepContext* context, int i, int j, double horizon,
										   bool atSubstepStart )
{
	r3World* world = context->world;
	const r3ImpactDrift* a = r3GetImpactDrift( context, i );
	const r3ImpactDrift* b = r3GetImpactDrift( context, j );
	if ( a->shape == NULL || b->shape == NULL || ( a->blockedForContact && b->blockedForContact ) )
	{
		return (r3ConvexImpact){ 0 };
	}
	r3RelativisticSphereMotion motionA = a->motion;
	if ( a->blockedForContact )
	{
		motionA.velocity = (r3Vec3d){ 0 };
	}
	r3BodySim* simA = r3ImpactSim( context, i );
	r3BodySim* simB = r3ImpactSim( context, j );
	if ( !r3ShouldBodiesCollide( world, world->bodies.data + simA->bodyId, world->bodies.data + simB->bodyId ) )
	{
		return (r3ConvexImpact){ 0 };
	}
	r3RelativisticSphereMotion motionB = b->motion;
	motionB.center = r3Add3d( r3BodyCenterDifference( simA, simB ),
							  r3Sub3d( b->displacement, a->displacement ) );
	if ( b->blockedForContact )
	{
		motionB.velocity = (r3Vec3d){ 0 };
	}
	r3Vec3d relativeVelocity = r3Sub3d( motionB.velocity, motionA.velocity );
	r3ConvexImpact candidate;
	if ( a->analyticSphere && b->analyticSphere )
	{
		if ( !r3ShouldShapesCollide( a->shape->filter, b->shape->filter ) )
		{
			return (r3ConvexImpact){ 0 };
		}
		r3RelativisticSphereSweep sweep =
			r3ComputeRelativisticSphereSweep( motionA, motionB, horizon );
		if ( !sweep.hit || sweep.grazing )
		{
			return (r3ConvexImpact){ 0 };
		}
		if ( !r3IsSphereImpactCandidate( sweep, world->enableContinuous, a, b ) &&
			 !( atSubstepStart && r3SphereKickCausedOverlap( world, a, b, motionB.center ) ) )
		{
			return (r3ConvexImpact){ 0 };
		}
		double restitution =
			r3GetRelativisticImpactRestitution( world, a->shape, simA, b->shape, simB );
		if ( restitution == r3_impactUnsupported || !r3FilterRelativisticImpactPair( world, a->shape, b->shape ) )
		{
			return (r3ConvexImpact){ 0 };
		}
		r3Vec3d pointA = r3RelativisticSphereSupport( motionA.sphere, sweep.normal );
		r3Vec3d pointB =
			r3RelativisticSphereSupport( motionB.sphere, r3Scale3d( -1.0, sweep.normal ) );
		pointB =
			r3Add3d( pointB, r3Add3d( motionB.center, r3Scale3d( sweep.time, relativeVelocity ) ) );
		r3Vec3d point = r3Scale3d( 0.5, r3Add3d( pointA, pointB ) );
		r3Vec3d eventOffset = r3Add3d( r3Add3d( a->displacement, r3Scale3d( sweep.time, motionA.velocity ) ), point );
		if ( !r3PreSolveRelativisticImpact( world, a->shape, b->shape, simA->center, eventOffset, sweep.normal ) )
		{
			return (r3ConvexImpact){ 0 };
		}
		candidate = (r3ConvexImpact){
			{ sweep.normal, point, sweep.time, true }, a->shape, b->shape, restitution };
	}
	else
	{
		if ( !world->enableContinuous )
		{
			return (r3ConvexImpact){ 0 };
		}
		r3Quat rotationA = r3NormalizeQuat(
			r3MulQuat( r3ImpactState( context, i )->deltaRotation, simA->transform.q ) );
		r3Quat rotationB = r3NormalizeQuat(
			r3MulQuat( r3ImpactState( context, j )->deltaRotation, simB->transform.q ) );
		r3Contraction beforeKick[2];
		const r3Contraction* previous = NULL;
		if ( world->contractShapes && atSubstepStart && !a->hadSphereImpact &&
			 !b->hadSphereImpact && !a->blockedForContact && !b->blockedForContact &&
			 ( r3ImpactMomentumChanged( simA, a ) || r3ImpactMomentumChanged( simB, b ) ) )
		{
			beforeKick[0] = r3ContractionBeforeKick( a );
			beforeKick[1] = r3ContractionBeforeKick( b );
			previous = beforeKick;
		}
		candidate = r3FindConvexImpact( world, simA, simB, rotationA, rotationB, motionB.center,
										relativeVelocity, horizon, previous, a->displacement, motionA.velocity );
		if ( !candidate.cast.hit )
		{
			return (r3ConvexImpact){ 0 };
		}
	}
	return candidate;
}

typedef struct r3ImpactPairQuery
{
	int first;
	int count;
	int* candidates;
} r3ImpactPairQuery;

static bool r3GatherImpactPairs( int proxyId, uint64_t userData, void* data )
{
	R3_UNUSED( proxyId );
	r3ImpactPairQuery* query = data;
	int index = (int)userData;
	if ( index > query->first )
	{
		query->candidates[query->count++] = index;
	}
	return true;
}

typedef struct r3DormantImpactQuery
{
	r3StepContext* context;
	r3ImpactPairQuery* pairs;
} r3DormantImpactQuery;

static bool r3GatherDormantImpacts( int proxyId, uint64_t userData, void* data )
{
	R3_UNUSED( proxyId );
	r3DormantImpactQuery* query = data;
	r3StepContext* context = query->context;
	r3SleepingImpacts* sleeping = context->sleepingImpacts;
	const r3Shape* shape = context->world->shapes.data + userData;
	int index = sleeping->bodyIndices[shape->bodyId];
	if ( index != R3_NULL_INDEX )
	{
		r3ImpactSleeper* sleeper = sleeping->bodies + index;
		if ( !sleeper->active && sleeper->queryStamp != sleeping->queryStamp )
		{
			sleeper->queryStamp = sleeping->queryStamp;
			query->pairs->candidates[query->pairs->count++] = sleeping->awakeCount + index;
		}
	}
	return true;
}

static void r3QueryDormantImpacts( r3StepContext* context, r3AABB bounds, r3ImpactPairQuery* pairs )
{
	++context->sleepingImpacts->queryStamp;
	r3DormantImpactQuery query = { context, pairs };
	const r3DynamicTree* tree = context->world->broadPhase.trees + r3_dynamicBody;
	// Collision groups can match shapes whose category bits are zero.
	r3DynamicTree_Query( tree, bounds, 0, true, r3GatherDormantImpacts, &query );
}

static int r3CompareImpactIndices( const void* a, const void* b )
{
	int indexA = *(const int*)a;
	int indexB = *(const int*)b;
	return ( indexA > indexB ) - ( indexA < indexB );
}

typedef struct r3ImpactBroadPhase
{
	r3DynamicTree tree;
	int* proxies;
	int* candidates;
	int* groupSlots;
} r3ImpactBroadPhase;

static void r3UpdateImpactProxy( r3StepContext* context, r3ImpactBroadPhase* broadPhase, int index,
								 double horizon )
{
	r3AABB bounds = r3ImpactDriftBounds( r3ImpactSim( context, index ),
										 r3GetImpactDrift( context, index ), horizon );
	int proxy = broadPhase->proxies[index];
	if ( proxy == R3_NULL_INDEX )
	{
		broadPhase->proxies[index] = r3DynamicTree_CreateProxy(
			&broadPhase->tree, bounds, R3_DEFAULT_CATEGORY_BITS, (uint64_t)index );
	}
	else
	{
		r3DynamicTree_MoveProxy( &broadPhase->tree, proxy, bounds );
	}
}

static int r3QueryImpactBounds( r3StepContext* context, r3ImpactBroadPhase* broadPhase,
								r3AABB bounds, int first )
{
	r3ImpactPairQuery query = { first, 0, broadPhase->candidates };
	r3DynamicTree_Query( &broadPhase->tree, bounds, R3_DEFAULT_MASK_BITS, false,
						 r3GatherImpactPairs, &query );
	if ( context->sleepingImpacts != NULL )
	{
		r3QueryDormantImpacts( context, bounds, &query );
	}
	if ( query.count > 1 )
	{
		qsort( broadPhase->candidates, query.count, sizeof( int ), r3CompareImpactIndices );
	}
	return query.count;
}

static int r3QueryImpactPairs( r3StepContext* context, r3ImpactBroadPhase* broadPhase, int index,
							   int first, double horizon )
{
	r3AABB bounds = r3ImpactDriftBounds( r3ImpactSim( context, index ),
										 r3GetImpactDrift( context, index ), horizon );
	return r3QueryImpactBounds( context, broadPhase, bounds, first );
}

typedef struct r3GroupedHit
{
	r3ConvexImpact impact;
	int bodyA;
	double approachSpeed;
} r3GroupedHit;

static bool r3TryElasticImpactGroup( r3StepContext* context, r3ImpactBroadPhase* broadPhase,
									 int count, int firstA, int firstB, const r3ConvexImpact* first,
									 double approachSpeed, double remaining, bool atSubstepStart,
									 double impactTime )
{
	if ( count < 3 || first->restitution != 1.0 )
	{
		return false;
	}

	r3World* world = context->world;
	double time = first->cast.time;
	// Compare times in terms of the distance the surfaces close. A fixed
	// interval in seconds can combine separated impacts at high speed.
	double distanceTolerance = 1.0e-4 * R3_LINEAR_SLOP;
	double horizon = fmin( remaining, time + distanceTolerance / approachSpeed );
	int capacity = r3MaxInt( 64, 4 * count );
	int* slots = broadPhase->groupSlots;
	int* indices = r3StackAlloc( &world->stack, count * sizeof( int ), "impact group indices" );
	r3ImpactNormal* normals =
		r3StackAlloc( &world->stack, capacity * sizeof( r3ImpactNormal ), "impact group normals" );
	r3GroupedHit* events =
		r3StackAlloc( &world->stack, capacity * sizeof( r3GroupedHit ), "impact group events" );
	r3Vec4d* outgoing =
		r3StackAlloc( &world->stack, count * sizeof( r3Vec4d ), "impact group outgoing" );
	indices[0] = firstA;
	indices[1] = firstB;
	slots[firstA] = 0;
	slots[firstB] = 1;
	normals[0] = (r3ImpactNormal){ 0, 1, first->cast.normal };
	events[0] = (r3GroupedHit){ *first, firstA, approachSpeed };
	int bodyCount = 2;
	int normalCount = 1;
	bool supported = true;

	for ( int k = 0; supported && k < bodyCount; ++k )
	{
		int index = indices[k];
		int candidateCount =
			r3QueryImpactPairs( context, broadPhase, index, R3_NULL_INDEX, horizon );
		for ( int p = 0; p < candidateCount; ++p )
		{
			int other = broadPhase->candidates[p];
			if ( other == index || ( slots[other] != R3_NULL_INDEX && slots[other] < k ) ||
				 ( k == 0 && other == firstB ) ||
				 r3GetImpactDrift( context, other )->shape == NULL ||
				 r3GetImpactDrift( context, other )->blockedForContact )
			{
				continue;
			}
			int a = r3MinInt( index, other );
			int b = r3MaxInt( index, other );
			r3ConvexImpact impact = r3EvaluateDriftPair( context, a, b, horizon, atSubstepStart );
			if ( !impact.cast.hit )
			{
				continue;
			}
			r3Vec3d velocity = r3Sub3d( r3GetImpactDrift( context, a )->motion.velocity,
										r3GetImpactDrift( context, b )->motion.velocity );
			double closing = r3Dot3d( velocity, impact.cast.normal );
			if ( closing <= 0.0 ||
				 fabs( impact.cast.time - time ) * fmax( approachSpeed, closing ) >
					 distanceTolerance )
			{
				continue;
			}
			if ( impact.restitution != 1.0 || normalCount == capacity )
			{
				supported = false;
				break;
			}
			if ( slots[other] == R3_NULL_INDEX )
			{
				slots[other] = bodyCount;
				indices[bodyCount++] = other;
			}
			normals[normalCount] = (r3ImpactNormal){ slots[a], slots[b], impact.cast.normal };
			events[normalCount++] = (r3GroupedHit){ impact, a, closing };
		}
	}

	bool solved =
		supported && normalCount > 1 &&
		r3SolveElasticImpactGroup( context, normals, normalCount, indices, bodyCount, outgoing );
	if ( solved )
	{
		r3AdvanceImpactBodies( context, time );
		for ( int i = 0; i < normalCount; ++i )
		{
			const r3GroupedHit* hit = events + i;
			r3ReportRelativisticHit( context, hit->bodyA, &hit->impact, hit->approachSpeed,
									 hit->impact.shapeB->material.userMaterialId, impactTime );
		}
		for ( int i = 0; i < bodyCount; ++i )
		{
			r3SetImpactMomentum( context, indices[i], outgoing[i], 0.0 );
			r3UpdateImpactProxy( context, broadPhase, indices[i], remaining - time );
		}
	}

	for ( int i = 0; i < bodyCount; ++i )
	{
		slots[indices[i]] = R3_NULL_INDEX;
	}
	r3StackFree( &world->stack, outgoing );
	r3StackFree( &world->stack, events );
	r3StackFree( &world->stack, normals );
	r3StackFree( &world->stack, indices );

	return solved;
}

static r3AABB r3ImpactDriftBounds( const r3BodySim* sim, const r3ImpactDrift* drift,
								   double horizon )
{
	r3Vec3d start = drift->displacement;
	r3Vec3d end = drift->blockedForContact
					  ? start
					  : r3Add3d( start, r3Scale3d( horizon, drift->motion.velocity ) );
	double r = drift->radius;
	// Round the local bounds outward before offsetting by the world center.
	r3AABB bounds = { { nextafterf( (float)( fmin( start.x, end.x ) - r ), -INFINITY ),
						nextafterf( (float)( fmin( start.y, end.y ) - r ), -INFINITY ),
						nextafterf( (float)( fmin( start.z, end.z ) - r ), -INFINITY ) },
					  { nextafterf( (float)( fmax( start.x, end.x ) + r ), INFINITY ),
						nextafterf( (float)( fmax( start.y, end.y ) + r ), INFINITY ),
						nextafterf( (float)( fmax( start.z, end.z ) + r ), INFINITY ) } };
	return r3OffsetAABB( bounds, sim->center );
}

typedef struct r3ConstrainedWallHit
{
	const r3Shape* moving;
	const r3Shape* wall;
	double time;
} r3ConstrainedWallHit;

static void r3HoldImpactComponent( r3StepContext* context, r3ImpactBroadPhase* broadPhase,
								   int first, int* queue, double remaining )
{
	r3World* world = context->world;
	r3ActivateImpactSleeper( context, first );
	r3ImpactDrift* firstDrift = r3GetImpactDrift( context, first );
	if ( firstDrift->constrained && !firstDrift->blockedForContact )
	{
		r3AdvanceImpactSpin( context, first );
	}
	firstDrift->blockedForContact = true;
	queue[0] = first;
	int count = 1;
	for ( int k = 0; k < count; ++k )
	{
		int index = queue[k];
		const r3Body* body = world->bodies.data + r3ImpactSim( context, index )->bodyId;
		r3ImpactState( context, index )->flags |= r3_hadTimeOfImpact;
		r3ImpactDrift* drift = r3GetImpactDrift( context, index );
		if ( drift->shape != NULL )
		{
			r3UpdateImpactProxy( context, broadPhase, index, remaining );
		}
		// Dormant joint partners have no active drift yet. Wake the island
		// through its struck body when the temporary CCD records are committed.
		if ( body->setIndex != r3_awakeSet )
		{
			continue;
		}
		for ( int key = body->headJointKey; key != R3_NULL_INDEX; )
		{
			const r3Joint* joint = world->joints.data + ( key >> 1 );
			int edge = key & 1;
			key = joint->edges[edge].nextKey;
			if ( joint->type == r3_filterJoint || joint->setIndex != r3_awakeSet )
			{
				continue;
			}
			const r3Body* other = world->bodies.data + joint->edges[edge ^ 1].bodyId;
			if ( other->type != r3_dynamicBody || other->setIndex != r3_awakeSet )
			{
				continue;
			}
			int otherIndex = other->localIndex;
			r3ImpactDrift* otherDrift = r3GetImpactDrift( context, otherIndex );
			if ( otherDrift->integrated && !otherDrift->blockedForContact )
			{
				r3AdvanceImpactSpin( context, otherIndex );
				otherDrift->blockedForContact = true;
				queue[count++] = otherIndex;
			}
		}
	}
}

void r3IntegrateRelativisticImpactDrift( r3StepContext* context, int subStepIndex )
{
	r3World* world = context->world;
	int awakeCount = world->solverSets.data[r3_awakeSet].bodySims.count;
	r3SleepingImpacts* sleeping = context->sleepingImpacts;
	int count = awakeCount + ( sleeping != NULL ? sleeping->count : 0 );

	for ( int i = 0; i < awakeCount; ++i )
	{
		r3BodySim* sim = r3ImpactSim( context, i );
		r3BodyState* state = r3ImpactState( context, i );
		const r3Body* body = world->bodies.data + sim->bodyId;
		const r3Shape* shape = r3FirstImpactShape( world, body );
		r3ImpactDrift* drift = r3GetImpactDrift( context, i );
		if ( body->type == r3_dynamicBody && body->mass > 0.0f )
		{
			// Forces and persistent constraint impulses act before this drift.
			// Their net boost vanishes for a body in translational equilibrium.
			r3SyncRelativisticSolverVelocity( world, body, sim, state );
			double c = world->speedOfLight;
			double mass = r3BodyMomentumMass( body, sim, c );
			r3TransportRestFrame( state, drift->restFrame.momentum, drift->restFrame.restMomentum,
								  sim->momentum, mass * c );
		}
		drift->analyticSphere = shape != NULL && r3IsRelativisticSphereBody( world, body, sim, shape );
		drift->shape = world->enableContinuous || drift->analyticSphere ? shape : NULL;
		drift->hasMechanicalJoint =
			body->type == r3_dynamicBody && r3BodyHasMechanicalJoint( world, body );
		drift->constrained = body->type == r3_dynamicBody && r3HasImpactConstraints( world, body );
		drift->integrated = drift->shape != NULL ||
							( world->enableContinuous && drift->constrained && body->mass > 0.0f );
		drift->hadSphereImpact = false;
		drift->elapsedProperTime = 0.0;
		drift->spinDriftTime = 0.0;
		drift->splitSpinDrift = false;
		if ( drift->integrated )
		{
			drift->displacement = r3ToVec3d( state->deltaPosition );
			drift->positionRoundoff = r3SpherePositionRoundoff( sim->center, drift->displacement );
			drift->radius =
				r3Length3d( r3ToVec3d( sim->maxExtent ) ) * ( 1.0 + 4.0 * FLT_EPSILON ) +
				R3_LINEAR_SLOP;
			r3UpdateImpactMotion( world, body, sim, drift );
		}
	}

	if ( sleeping != NULL )
	{
		for ( int k = 0; k < sleeping->activeCount; ++k )
		{
			r3ImpactSleeper* sleeper = r3GetImpactSleeper( context, sleeping->active[k] );
			r3BodySim* sim = &sleeper->sim;
			const r3Body* body = world->bodies.data + sim->bodyId;
			double c = world->speedOfLight;
			double mass = r3BodyMomentumMass( body, sim, c );
			sleeper->drift.restFrame = (r3RestFrameSample){ sim->momentum, mass * c };
			sleeper->drift.hadSphereImpact = false;
			sleeper->drift.elapsedProperTime = 0.0;
			sleeper->drift.spinDriftTime = 0.0;
			sleeper->drift.splitSpinDrift = false;
			r3KickRelativisticBody( world, body, sim, &sleeper->state, context->h,
									context->energyBudgets != NULL ? &sleeper->budget : NULL );
			r3TransportRestFrame( &sleeper->state, sleeper->drift.restFrame.momentum,
								  sleeper->drift.restFrame.restMomentum, sim->momentum, mass * c );
			sleeper->state.linearVelocity =
				r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
			r3UpdateImpactMotion( world, body, sim, &sleeper->drift );
		}
	}

	const double substepTime = (double)context->dt / context->subStepCount;
	double remaining = substepTime;
	bool atSubstepStart = true;
	// Resolve isolated events and connected elastic ties in time order.
	// The event limit bounds the cost of dense collision cascades.
	const int maxImpacts = r3MaxInt( 64, 4 * count );
	int* candidates = r3StackAlloc( &world->stack, count * sizeof( int ), "drift pair candidates" );
	int* proxyIds = r3StackAlloc( &world->stack, count * sizeof( int ), "drift proxies" );
	int* groupSlots = r3StackAlloc( &world->stack, count * sizeof( int ), "impact group slots" );
	for ( int i = 0; i < count; ++i )
	{
		proxyIds[i] = R3_NULL_INDEX;
		groupSlots[i] = R3_NULL_INDEX;
	}
	r3ImpactBroadPhase broadPhase = {
		r3DynamicTree_Create( r3MaxInt( 16, r3ImpactActiveCount( context, awakeCount ) ) ),
		proxyIds, candidates, groupSlots };
	for ( int k = 0; k < r3ImpactActiveCount( context, awakeCount ); ++k )
	{
		int i = r3ImpactActiveIndex( context, awakeCount, k );
		if ( r3GetImpactDrift( context, i )->shape != NULL )
		{
			r3UpdateImpactProxy( context, &broadPhase, i, remaining );
		}
	}

	r3ConstrainedWallHit* wallSkips = NULL;
	if ( world->enableContinuous && world->broadPhase.trees[r3_kinematicBody].proxyCount > 0 )
	{
		for ( int i = 0; i < count; ++i )
		{
			const r3ImpactDrift* drift = r3GetImpactDrift( context, i );
			if ( drift->shape != NULL && !drift->reportedConstrainedWall &&
				 ( world->bodies.data[r3ImpactSim( context, i )->bodyId].flags &
				   ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
			{
				wallSkips = r3StackAlloc( &world->stack, count * sizeof( r3ConstrainedWallHit ),
										  "constrained kinematic hits" );
				break;
			}
		}
	}

	for ( int event = 0; event < maxImpacts; ++event )
	{
		int hitA = R3_NULL_INDEX;
		int hitB = R3_NULL_INDEX;
		double earliest = world->enableContinuous ? remaining : 0.0;
		r3Vec4d outgoingA = { 0 }, outgoingB = { 0 };
		double heatA = 0.0, heatB = 0.0;
		r3ConvexImpact impact = { 0 };
		r3KinematicImpact wallImpact = { 0 };
		double approachSpeed = 0.0;
		bool reflectStatic = false;
		uint64_t staticMaterialId = 0;
		if ( wallSkips != NULL )
		{
			memset( wallSkips, 0, count * sizeof( r3ConstrainedWallHit ) );
		}

		// Query lab-static geometry along the current segment. Non-elastic
		// or unsupported wall contacts stop the drift for constraint handoff.
		if ( world->enableContinuous )
		{
			for ( int k = 0; k < r3ImpactActiveCount( context, awakeCount ); ++k )
			{
				int i = r3ImpactActiveIndex( context, awakeCount, k );
				const r3ImpactDrift* drift = r3GetImpactDrift( context, i );
				if ( drift->shape == NULL || drift->blockedForContact ||
					 r3Dot3d( drift->motion.velocity, drift->motion.velocity ) == 0.0 )
				{
					continue;
				}
				r3BodySim* sim = r3ImpactSim( context, i );
				const r3Body* body = world->bodies.data + sim->bodyId;
				r3Quat rotation = r3NormalizeQuat(
					r3MulQuat( r3ImpactState( context, i )->deltaRotation, sim->transform.q ) );
				bool generic = !drift->analyticSphere;
				if ( !generic )
				{
					rotation = sim->transform.q;
				}
				for ( int index = body->headShapeId; index != R3_NULL_INDEX; )
				{
					const r3Shape* shape = world->shapes.data + index;
					index = shape->nextShapeId;
					if ( !r3IsRelativisticImpactShape( body, shape ) )
					{
						continue;
					}
					r3StaticFlight flight = { .rotation = rotation,
											  .start = drift->displacement,
											  .velocity = drift->motion.velocity,
											  .horizon = earliest };
					r3Contraction previous;
					if ( world->contractShapes && atSubstepStart && !drift->hadSphereImpact &&
						 r3ImpactMomentumChanged( sim, drift ) )
					{
						previous = r3ContractionBeforeKick( drift );
						flight.beforeKick = &previous;
					}
					r3StaticImpact hit =
						r3SweepImpactAgainstStatics( world, sim, shape->id, flight );
					if ( hit.shape == NULL || ( hitA != R3_NULL_INDEX && hit.time >= earliest ) )
					{
						continue;
					}
					earliest = hit.time;
					hitA = i;
					r3Vec3d normal = r3ToVec3d( hit.normal );
					double length = r3Length3d( normal );
					reflectStatic = false;
					if ( length > 0.0 && !drift->hasMechanicalJoint )
					{
						normal = r3Scale3d( 1.0 / length, normal );
						const r3SurfaceMaterial* target = NULL;
						if ( r3IsConvex( hit.shape->type ) || hit.triangleIndex != R3_NULL_INDEX ||
							 hit.childIndex != R3_NULL_INDEX )
						{
							target = r3GetShapeSurfaceMaterial( hit.shape, hit.childIndex,
																hit.triangleIndex );
						}
						double mass = r3BodyMomentumMass( body, sim, world->speedOfLight );
						double restitution = r3GetStaticWallRestitution(
							world, &shape->material, target, shape->id < hit.shape->id );
						reflectStatic = r3ReflectConstrainedLabWallMomentum(
							world, body->flags, restitution, normal, (r3Vec3d){ 0 }, mass,
							sim->momentum, &outgoingA, &heatA, NULL, NULL, NULL, NULL );
						if ( reflectStatic )
						{
							staticMaterialId = target->userMaterialId;
						}
					}
					if ( reflectStatic )
					{
						r3Vec3d displacement = r3Add3d(
							drift->displacement, r3Scale3d( earliest, drift->motion.velocity ) );
						r3Vec3d point = r3Sub3d( r3ToVec3d( hit.point ), displacement );
						impact =
							(r3ConvexImpact){ { r3Scale3d( -1.0, normal ), point, earliest, true },
											  shape,
											  hit.shape,
											  1.0 };
						approachSpeed = -r3Dot3d( drift->motion.velocity, normal );
					}
				}
			}
		}

		if ( world->enableContinuous && world->broadPhase.trees[r3_kinematicBody].proxyCount > 0 )
		{
			double elapsed = substepTime - remaining;
			for ( int wallId = 0; wallId < world->bodies.count; ++wallId )
			{
				r3Body* wallBody = world->bodies.data + wallId;
				if ( wallBody->id == R3_NULL_INDEX || wallBody->type != r3_kinematicBody || wallBody->setIndex < r3_awakeSet ||
					 wallBody->shapeCount == 0 )
				{
					continue;
				}
				const r3BodySim* wall = r3GetBodySim( world, wallBody );
				const r3BodyState* wallState = r3GetBodyState( world, wallBody );
				r3Vec3d wallVelocity = { 0 };
				r3Vec3d wallDisplacement = { 0 };
				if ( wallState != NULL )
				{
					wallVelocity = r3VelocityFromMomentum( wall->momentum, world->speedOfLight );
					wallDisplacement = r3Add3d( r3ToVec3d( wallState->deltaPosition ), r3Scale3d( elapsed, wallVelocity ) );
				}
				r3ImpactDrift wallDrift = {
					.displacement = wallDisplacement,
					.motion.velocity = wallVelocity,
					.radius =
						r3Length3d( r3ToVec3d( wall->maxExtent ) ) * ( 1.0 + 4.0 * FLT_EPSILON ) +
						R3_LINEAR_SLOP,
				};
				r3AABB bounds = r3ImpactDriftBounds( wall, &wallDrift, earliest );
				int candidateCount =
					r3QueryImpactBounds( context, &broadPhase, bounds, R3_NULL_INDEX );
				for ( int k = 0; k < candidateCount; ++k )
				{
					int i = candidates[k];
					const r3ImpactDrift* drift = r3GetImpactDrift( context, i );
					if ( drift->shape == NULL || drift->blockedForContact )
					{
						continue;
					}
					r3KinematicImpact candidate = r3FindKinematicWallImpact(
						context, i, wall, wallState, wallDisplacement, wallVelocity, elapsed, earliest );
					if ( candidate.blockedByLock )
					{
						if ( !drift->reportedConstrainedWall && candidate.contact.cast.hit )
						{
							R3_ASSERT( wallSkips != NULL );
							r3ConstrainedWallHit* skip = wallSkips + i;
							if ( skip->wall == NULL || candidate.contact.cast.time < skip->time )
							{
								*skip = (r3ConstrainedWallHit){
									candidate.contact.shapeA,
									candidate.contact.shapeB,
									candidate.contact.cast.time,
								};
							}
						}
						continue;
					}
					if ( candidate.contact.cast.hit &&
						 ( hitA == R3_NULL_INDEX || candidate.contact.cast.time < earliest ) )
					{
						outgoingA = candidate.outgoing;
						heatA = candidate.heat;
						approachSpeed = candidate.approachSpeed;
						impact = candidate.contact;
						wallImpact = candidate;
						earliest = impact.cast.time;
						hitA = i;
						reflectStatic = true;
						staticMaterialId = impact.shapeB->material.userMaterialId;
					}
				}
			}
		}

		for ( int k = 0; k < r3ImpactActiveCount( context, awakeCount ); ++k )
		{
			int i = r3ImpactActiveIndex( context, awakeCount, k );
			const r3ImpactDrift* a = r3GetImpactDrift( context, i );
			if ( a->shape == NULL )
			{
				continue;
			}
			int candidateCount = r3QueryImpactPairs( context, &broadPhase, i, i, earliest );
			for ( int k = 0; k < candidateCount; ++k )
			{
				int j = candidates[k];
				const r3ImpactDrift* b = r3GetImpactDrift( context, j );

				r3ConvexImpact candidate =
					r3EvaluateDriftPair( context, i, j, earliest, atSubstepStart );
				if ( !candidate.cast.hit ||
					 ( hitA != R3_NULL_INDEX && candidate.cast.time >= earliest ) )
				{
					continue;
				}
				r3Vec3d velocityA = a->blockedForContact ? (r3Vec3d){ 0 } : a->motion.velocity;
				r3Vec3d velocityB = b->blockedForContact ? (r3Vec3d){ 0 } : b->motion.velocity;
				r3Vec3d relativeVelocity = r3Sub3d( velocityB, velocityA );
				r3BodySim* simA = r3ImpactSim( context, i );
				r3BodySim* simB = r3ImpactSim( context, j );
				r3LabConvexCast cast = candidate.cast;
				double closingSpeed = -r3Dot3d( relativeVelocity, cast.normal );
				// A clipped sphere's response depends on the wall constraint. Keep
				// its shape solid and defer the coupled impulse to the next step.
				if ( a->blockedForContact || b->blockedForContact )
				{
					if ( closingSpeed > 0.0 )
					{
						earliest = cast.time;
						hitA = a->blockedForContact ? j : i;
						hitB = R3_NULL_INDEX;
						reflectStatic = false;
					}
					continue;
				}
				if ( candidate.restitution == r3_impactContactHandoff )
				{
					if ( closingSpeed > 0.0 )
					{
						earliest = cast.time;
						hitA = i;
						hitB = j;
						impact = candidate;
					}
					continue;
				}

				double massA = r3BodyMomentumMass( world->bodies.data + simA->bodyId, simA,
												   world->speedOfLight );
				double massB = r3BodyMomentumMass( world->bodies.data + simB->bodyId, simB,
												   world->speedOfLight );
				r3Vec4d pA = simA->momentum, pB = simB->momentum;
				double heat[2] = { 0.0, 0.0 };
				if ( r3ResolveRelativisticSphereImpact( &pA, massA, &pB, massB, world->speedOfLight,
														cast.normal, candidate.restitution,
														world->enableEnergyAccounting ? heat : NULL ) )
				{
					earliest = cast.time;
					hitA = i;
					hitB = j;
					outgoingA = pA;
					outgoingB = pB;
					heatA = heat[0];
					heatB = heat[1];
					impact = candidate;
					approachSpeed = closingSpeed;
				}
			}
		}

		if ( wallSkips != NULL )
		{
			// Only report hits reached on the current trajectory, before any
			// earlier impact changes that trajectory.
			for ( int i = 0; i < count; ++i )
			{
				const r3ConstrainedWallHit* skip = wallSkips + i;
				if ( skip->wall != NULL && skip->time <= earliest )
				{
					r3RelativityFallbackEntry* entry = world->relativityFallbackReport.entries +
													   r3_fallbackContinuousConstrainedKinematic;
					r3ReportShapeFallback( entry, world->worldId, skip->moving, skip->wall, true );
					r3GetImpactDrift( context, i )->reportedConstrainedWall = true;
				}
			}
		}

		if ( hitA == R3_NULL_INDEX )
		{
			break;
		}

		double impactTime = fmin( (double)context->dt, subStepIndex * substepTime +
														   ( substepTime - remaining ) + earliest );
		bool grouped =
			hitB != R3_NULL_INDEX &&
			r3TryElasticImpactGroup( context, &broadPhase, count, hitA, hitB, &impact,
									 approachSpeed, remaining, atSubstepStart, impactTime );
		remaining -= earliest;
		atSubstepStart = atSubstepStart && earliest == 0.0;
		if ( grouped )
		{
			continue;
		}
		r3AdvanceImpactBodies( context, earliest );
		if ( hitB != R3_NULL_INDEX && impact.restitution == r3_impactContactHandoff )
		{
			// Hold contact poses and their dynamic joint partners at the same
			// drift time. The next step's manifold solve supplies impulses.
			r3HoldImpactComponent( context, &broadPhase, hitA, candidates, remaining );
			r3HoldImpactComponent( context, &broadPhase, hitB, candidates, remaining );
		}
		else if ( hitB == R3_NULL_INDEX && !reflectStatic )
		{
			r3HoldImpactComponent( context, &broadPhase, hitA, candidates, remaining );
		}
		else
		{
			uint64_t materialB = reflectStatic && hitB == R3_NULL_INDEX
									 ? staticMaterialId
									 : impact.shapeB->material.userMaterialId;
			r3ReportRelativisticHit( context, hitA, &impact, approachSpeed, materialB, impactTime );
			bool kinematic = hitB == R3_NULL_INDEX && wallImpact.contact.cast.hit;
			bool wallMaterial =
				kinematic && ( wallImpact.friction > 0.0 || wallImpact.rollingLength > 0.0 );
			r3BodySim* simA = r3ImpactSim( context, hitA );
			r3Vec3d incoming = r3SpatialMomentum( simA->momentum );
			if ( wallMaterial )
			{
				r3GetImpactDrift( context, hitA )->splitSpinDrift = true;
				r3AdvanceImpactSpin( context, hitA );
				r3BodyState* state = r3ImpactState( context, hitA );
				r3Body* body = world->bodies.data + simA->bodyId;
				double c = world->speedOfLight;
				double mass = r3BodyMomentumMass( body, simA, c );
				r3Quat pose = r3MulQuat( state->deltaRotation, simA->transform.q );
				double spin = r3MeasureBodySpin( body, simA, pose, state->angularVelocity, c );
				if ( spin > 0.0 )
				{
					// The material response uses the same effective energy as the
					// audit. Reflect the spin-inclusive four-momentum, then recover
					// the translational shell with spin and heat stored separately.
					r3Vec4d before = r3MomentumWithSpin( simA->momentum, mass * c, spin, c );
					r3Vec4d after;
					double internalGrowth;
					if ( r3ReflectLabWallMomentum( world, impact.restitution, wallImpact.wallNormal,
												   wallImpact.wallNormalSpeed,
												   mass + ( spin / c ) / c, before, &after,
												   &internalGrowth ) )
					{
						heatA =
							internalGrowth > 0.0
								? r3HeatAtFixedSpinMomentum( mass * c * c, spin, internalGrowth )
								: 0.0;
						double newMass = mass + ( heatA / c ) / c;
						state->angularVelocity =
							r3MulSV( (float)( mass / newMass ), state->angularVelocity );
						outgoingA = r3MomentumFromSpatial( r3SpatialMomentum( after ), newMass, c );
					}
				}
			}
			r3Vec3d normalDelta = r3Sub3d( r3SpatialMomentum( outgoingA ), incoming );
			if ( kinematic && context->energyBudgets != NULL )
			{
				r3ImpactBudget( context, hitA )->legacy.externalWork +=
					r3Dot3d( normalDelta, wallImpact.wallNormal ) * wallImpact.wallNormalSpeed;
			}

			r3SetImpactMomentum( context, hitA, outgoingA, heatA );
			if ( wallMaterial )
			{
				r3BodySim* sim = r3ImpactSim( context, hitA );
				r3Body* body = world->bodies.data + sim->bodyId;
				r3Body* wallBody = world->bodies.data + impact.shapeB->bodyId;
				r3MomentumBody wall = wallBody->setIndex == r3_awakeSet
									  ? r3MakeMomentumBody( context, wallBody->id )
									  : (r3MomentumBody){ .body = wallBody };
				r3MomentumAxis normal = {
					.a = wall,
					.b = { .body = body, .sim = sim, .state = r3ImpactState( context, hitA ) },
					.normal = r3Scale3d( -1.0, impact.cast.normal ),
				};
				double normalImpulse =
					r3Dot3d( wallImpact.wallNormal, normalDelta ) / wallImpact.wallAllowedLength;
				r3SolveSweptWallMaterial(
					world, &normal, normalImpulse, wallImpact.wallAnchor,
					r3Vec3From3d( impact.cast.point ), wallImpact.conveyor, wallImpact.friction,
					wallImpact.rollingLength,
					context->energyBudgets != NULL ? r3ImpactBudget( context, hitA ) : NULL );
				r3UpdateImpactMotion( world, body, sim, r3GetImpactDrift( context, hitA ) );
			}
			r3UpdateImpactProxy( context, &broadPhase, hitA, remaining );
			if ( hitB != R3_NULL_INDEX )
			{
				r3SetImpactMomentum( context, hitB, outgoingB, heatB );
				r3UpdateImpactProxy( context, &broadPhase, hitB, remaining );
			}
		}
	}
	r3DynamicTree_Destroy( &broadPhase.tree );
	if ( wallSkips != NULL )
	{
		r3StackFree( &world->stack, wallSkips );
	}
	r3StackFree( &world->stack, groupSlots );
	r3StackFree( &world->stack, proxyIds );
	r3StackFree( &world->stack, candidates );
	r3AdvanceImpactBodies( context, remaining );

	for ( int k = 0; k < r3ImpactActiveCount( context, awakeCount ); ++k )
	{
		int i = r3ImpactActiveIndex( context, awakeCount, k );
		if ( r3GetImpactDrift( context, i )->integrated )
		{
			r3BodyState* state = r3ImpactState( context, i );
			if ( !( r3GetImpactDrift( context, i )->blockedForContact &&
					r3GetImpactDrift( context, i )->constrained ) &&
				 ( i >= awakeCount || r3GetImpactDrift( context, i )->splitSpinDrift ) )
			{
				r3AdvanceImpactSpin( context, i );
			}
			state->deltaPosition = r3Vec3From3d( r3GetImpactDrift( context, i )->displacement );
		}
	}
}
