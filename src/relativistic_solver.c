// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_solver.h"

#include "body.h"
#include "physics_world.h"
#include "relativistic_geometry.h"
#include "shape.h"
#include "solver.h"
#include "solver_set.h"

static bool r3SphereCenterMatchesMassCenter( float center, float massCenter )
{
	// Computing mass from one shape still multiplies its center by the mass
	// and divides by the total mass using a rounded reciprocal.
	return fabs( (double)massCenter - center ) <= 2.0 * FLT_EPSILON * fabs( (double)center );
}

static bool r3IsRelativisticImpactShape( const r3Body* body, const r3Shape* shape )
{
	return r3IsConvex( shape->type ) && shape->sensorIndex == R3_NULL_INDEX &&
		   body->type == r3_dynamicBody && body->setIndex >= r3_awakeSet && body->mass > 0.0f &&
		   body->jointCount == 0 &&
		   ( body->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) == 0;
}

static bool r3IsRelativisticSphereBody( const r3Body* body, const r3BodySim* sim,
										const r3Shape* shape )
{
	return shape->type == r3_sphereShape && shape->sphere.radius > 0.0f && body->shapeCount == 1 &&
		   r3IsRelativisticImpactShape( body, shape ) &&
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

double r3GetRelativisticImpactRestitution( r3World* world, const r3Shape* a, const r3BodySim* simA,
										   const r3Shape* b, const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( world->relativityMode != r3_relativitySpecial ||
		 !r3IsRelativisticImpactShape( bodyA, a ) || !r3IsRelativisticImpactShape( bodyB, b ) ||
		 ( world->preSolveFcn != NULL &&
		   ( ( a->flags | b->flags ) & r3_enablePreSolveEvents ) != 0 ) )
	{
		return -1.0;
	}
	bool spherePair = r3IsRelativisticSphereBody( bodyA, simA, a ) &&
					  r3IsRelativisticSphereBody( bodyB, simB, b );
	if ( !world->enableContinuous && !spherePair )
	{
		return -1.0;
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
		 world->frictionCallback( ma.friction, ma.userMaterialId, mb.friction,
								  mb.userMaterialId ) != 0.0f )
	{
		return -1.0;
	}
	double restitution = world->restitutionCallback( ma.restitution, ma.userMaterialId,
													 mb.restitution, mb.userMaterialId );
	if ( restitution == 1.0 ||
		 ( world->enableEnergyAccounting && restitution >= 0.0 && restitution < 1.0 ) )
	{
		if ( !spherePair )
		{
			// Keep persistent convex contacts in the constraint solver. The
			// serial impact path owns pairs separated at the start of the step.
			const r3Shape* shapeA = a->bodyId == bodyA->id ? a : b;
			const r3Shape* shapeB = shapeA == a ? b : a;
			r3LabConvex convexA = r3MakeLabConvex( world, bodyA, simA, shapeA, simA->transform.q );
			r3LabConvex convexB = r3MakeLabConvex( world, bodyB, simB, shapeB, simB->transform.q );
			if ( r3OverlapLabConvexPair( &convexA, &convexB,
										 r3BodyCenterDifference( simA, simB ) ) )
			{
				return -1.0;
			}
		}
		return restitution;
	}
	return -1.0;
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
		r3MakeImpactSphere( world, a->shape, a->restMomentum / a->beforeKick.w,
							r3VelocityFromMomentum( a->beforeKick, c ) );
	r3RelativisticSphere previousB =
		r3MakeImpactSphere( world, b->shape, b->restMomentum / b->beforeKick.w,
							r3VelocityFromMomentum( b->beforeKick, c ) );
	return r3ComputeRelativisticSphereContact( previousA, previousB, separation ).type ==
		   r3_sphereSeparated;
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
										  r3Vec3d position, r3Vec3d velocity, double horizon )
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
			r3LabConvexCast cast = r3SweepLabConvexPair( &a, &b, position, velocity, horizon );
			if ( !cast.hit || ( best.cast.hit && cast.time >= horizon ) )
			{
				continue;
			}
			double restitution =
				r3GetRelativisticImpactRestitution( world, shapeA, simA, shapeB, simB );
			if ( restitution >= 0.0 && r3FilterRelativisticImpactPair( world, shapeA, shapeB ) )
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

void r3WakeRelativisticImpactTargets( r3World* world, float timeStep )
{
	// Solver sets cannot change during the drift. Wake dormant targets on the
	// incoming constant-velocity sweep before the solver gathers the awake set.
	int awakeCount = world->solverSets.data[r3_awakeSet].bodySims.count;
	for ( int i = 0; i < awakeCount; ++i )
	{
		const r3BodySim* sim = world->solverSets.data[r3_awakeSet].bodySims.data + i;
		const r3Body* body = world->bodies.data + sim->bodyId;
		const r3Shape* shape = r3FirstImpactShape( world, body );
		if ( shape == NULL || r3Length3d( r3SpatialMomentum( sim->momentum ) ) == 0.0 )
		{
			continue;
		}

		r3ImpactDrift a = { .shape = shape,
							.analyticSphere = r3IsRelativisticSphereBody( body, sim, shape ) };
		r3UpdateImpactMotion( world, body, sim, &a );
		r3Pos start = sim->center;
		a.positionRoundoff = r3SpherePositionRoundoff( start, a.displacement );
		for ( int j = 0; j < world->bodies.count; ++j )
		{
			r3Body* target = world->bodies.data + j;
			if ( target->setIndex < r3_firstSleepingSet )
			{
				continue;
			}

			const r3Shape* targetShape = r3FirstImpactShape( world, target );
			if ( targetShape == NULL )
			{
				continue;
			}
			sim = world->solverSets.data[r3_awakeSet].bodySims.data + i;
			r3BodySim* targetSim = r3GetBodySim( world, target );
			bool analyticSphere = r3IsRelativisticSphereBody( target, targetSim, targetShape );
			if ( !a.analyticSphere || !analyticSphere )
			{
				if ( world->enableContinuous &&
					 r3FindConvexImpact( world, sim, targetSim, sim->transform.q,
										 targetSim->transform.q,
										 r3BodyCenterDifference( sim, targetSim ),
										 r3Scale3d( -1.0, a.motion.velocity ), timeStep )
						 .cast.hit )
				{
					r3WakeBody( world, target );
				}
				continue;
			}
			if ( !r3ShouldShapesCollide( shape->filter, targetShape->filter ) )
			{
				continue;
			}

			r3ImpactDrift b = { .shape = targetShape, .analyticSphere = true };
			r3UpdateImpactMotion( world, target, targetSim, &b );
			b.positionRoundoff = r3SpherePositionRoundoff( targetSim->center, b.displacement );
			b.motion.center = (r3Vec3d){ (double)targetSim->center.x - (double)start.x,
										 (double)targetSim->center.y - (double)start.y,
										 (double)targetSim->center.z - (double)start.z };
			double horizon = world->enableContinuous ? timeStep : 0.0;
			r3RelativisticSphereSweep sweep =
				r3ComputeRelativisticSphereSweep( a.motion, b.motion, horizon );
			if ( r3IsSphereImpactCandidate( sweep, world->enableContinuous, &a, &b ) &&
				 r3Dot3d( a.motion.velocity, sweep.normal ) > 0.0 &&
				 r3GetRelativisticImpactRestitution(
					 world, shape, world->solverSets.data[r3_awakeSet].bodySims.data + i,
					 targetShape, targetSim ) >= 0.0 &&
				 r3FilterRelativisticImpactPair( world, shape, targetShape ) )
			{
				r3WakeBody( world, target );
			}
		}
	}
}

static void r3AdvanceImpactBodies( r3StepContext* context, int count, double time )
{
	for ( int i = 0; i < count; ++i )
	{
		r3ImpactDrift* drift = context->impactDrifts + i;
		if ( drift->shape != NULL )
		{
			if ( !drift->staticBlocked )
			{
				drift->displacement =
					r3Add3d( drift->displacement, r3Scale3d( time, drift->motion.velocity ) );
			}
			context->sims[i].properTime += time * drift->inverseGamma;
		}
	}
}

static void r3SetImpactMomentum( r3StepContext* context, int index, r3Vec4d outgoing, double heat )
{
	r3World* world = context->world;
	r3BodySim* sim = context->sims + index;
	r3BodyState* state = context->states + index;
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
		r3EnergyBudget* budget = context->energyBudgets + index;
		budget->heatAdded += heat;
		budget->speedCapLoss +=
			r3EnergyChangeAtFixedMass( sim->momentum, outgoing, world->speedOfLight );
	}
	if ( sim->momentum.w != outgoing.w )
	{
		state->flags |= r3_isSpeedCapped;
	}
	state->flags |= r3_hadTimeOfImpact;
	state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
	r3ImpactDrift* drift = context->impactDrifts + index;
	drift->hadSphereImpact = true;
	r3UpdateImpactMotion( world, body, sim, drift );
}

static void r3ReportRelativisticHit( r3StepContext* context, int index,
									 const r3ConvexImpact* impact, double approachSpeed,
									 uint64_t materialB )
{
	r3World* world = context->world;
	const r3Shape* a = impact->shapeA;
	const r3Shape* b = impact->shapeB;
	if ( approachSpeed <= world->hitEventThreshold ||
		 ( ( a->flags | b->flags ) & r3_enableHitEvents ) == 0 )
	{
		return;
	}

	r3Vec3d point = r3Add3d( context->impactDrifts[index].displacement, impact->cast.point );
	r3Pos center = context->sims[index].center;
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
	};
	r3Array_Push( world->contactHitEvents, event );
}

static bool r3ReflectLabWallMomentum( const r3World* world, const r3SurfaceMaterial* moving,
									  const r3SurfaceMaterial* target, bool movingFirst,
									  r3Vec3d normal, r3Vec4d incoming, r3Vec4d* outgoing )
{
	// With a stationary, smooth, perfectly elastic wall, reflection preserves
	// lab energy and transfers only the normal momentum to the wall.
	if ( target == NULL || moving->restitution != 1.0f || target->restitution != 1.0f ||
		 moving->friction != 0.0f || target->friction != 0.0f ||
		 moving->rollingResistance != 0.0f || target->rollingResistance != 0.0f )
	{
		return false;
	}
	const r3SurfaceMaterial* a = movingFirst ? moving : target;
	const r3SurfaceMaterial* b = movingFirst ? target : moving;
	if ( world->frictionCallback( a->friction, a->userMaterialId, b->friction,
								  b->userMaterialId ) != 0.0f ||
		 world->restitutionCallback( a->restitution, a->userMaterialId, b->restitution,
									 b->userMaterialId ) != 1.0f )
	{
		return false;
	}
	r3Vec3d momentum = r3SpatialMomentum( incoming );
	double push = -2.0 * r3Dot3d( momentum, normal );
	if ( push <= 0.0 )
	{
		return false;
	}
	momentum = r3Add3d( momentum, r3Scale3d( push, normal ) );
	*outgoing = (r3Vec4d){ momentum.x, momentum.y, momentum.z, incoming.w };
	return true;
}

void r3IntegrateRelativisticImpactDrift( r3StepContext* context )
{
	r3World* world = context->world;
	int count = world->solverSets.data[r3_awakeSet].bodySims.count;
	r3ImpactDrift* drifts = context->impactDrifts;
	for ( int i = 0; i < count; ++i )
	{
		r3BodySim* sim = context->sims + i;
		const r3Body* body = world->bodies.data + sim->bodyId;
		const r3Shape* shape = r3FirstImpactShape( world, body );
		r3ImpactDrift* drift = drifts + i;
		drift->analyticSphere = shape != NULL && r3IsRelativisticSphereBody( body, sim, shape );
		drift->shape = world->enableContinuous || drift->analyticSphere ? shape : NULL;
		drift->hadSphereImpact = false;
		if ( drift->shape != NULL )
		{
			r3SyncRelativisticSolverVelocity( world, body, sim, context->states + i );
			drift->displacement = r3ToVec3d( context->states[i].deltaPosition );
			drift->positionRoundoff = r3SpherePositionRoundoff( sim->center, drift->displacement );
			r3UpdateImpactMotion( world, body, sim, drift );
		}
	}

	double remaining = (double)context->dt / context->subStepCount;
	bool atSubstepStart = true;
	// The bounded serial event loop handles sequential isolated impacts. Simultaneous
	// multi-contact response and dense collision cascades require a constraint solver.
	const int maxImpacts = r3MaxInt( 64, 4 * count );
	for ( int event = 0; event < maxImpacts; ++event )
	{
		int hitA = R3_NULL_INDEX;
		int hitB = R3_NULL_INDEX;
		double earliest = world->enableContinuous ? remaining : 0.0;
		r3Vec4d outgoingA = { 0 }, outgoingB = { 0 };
		double heatA = 0.0, heatB = 0.0;
		r3ConvexImpact impact = { 0 };
		double approachSpeed = 0.0;
		bool reflectStatic = false;
		uint64_t staticMaterialId = 0;

		// Query lab-static geometry along the current segment. Non-elastic
		// or unsupported wall contacts stop the drift for constraint handoff.
		if ( world->enableContinuous )
		{
			for ( int i = 0; i < count; ++i )
			{
				const r3ImpactDrift* drift = drifts + i;
				if ( drift->shape == NULL || drift->staticBlocked ||
					 r3Dot3d( drift->motion.velocity, drift->motion.velocity ) == 0.0 )
				{
					continue;
				}
				r3BodySim* sim = context->sims + i;
				const r3Body* body = world->bodies.data + sim->bodyId;
				r3Quat rotation = r3NormalizeQuat(
					r3MulQuat( context->states[i].deltaRotation, sim->transform.q ) );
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
					r3Vec3d end = r3Add3d( drift->displacement,
										   r3Scale3d( earliest, drift->motion.velocity ) );
					r3StaticImpact hit = r3SweepImpactAgainstStatics(
						world, sim, shape->id, rotation, drift->displacement, end, generic );
					if ( hit.shape == NULL )
					{
						continue;
					}
					earliest *= hit.fraction;
					hitA = i;
					r3Vec3d normal = r3ToVec3d( hit.normal );
					double length = r3Length3d( normal );
					reflectStatic = false;
					if ( generic && length > 0.0 )
					{
						normal = r3Scale3d( 1.0 / length, normal );
						const r3SurfaceMaterial* target = NULL;
						if ( r3IsConvex( hit.shape->type ) || hit.triangleIndex != R3_NULL_INDEX )
						{
							target = r3GetShapeSurfaceMaterial( hit.shape, R3_NULL_INDEX,
																hit.triangleIndex );
						}
						reflectStatic = r3ReflectLabWallMomentum( world, &shape->material, target,
																  shape->id < hit.shape->id, normal,
																  sim->momentum, &outgoingA );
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

		for ( int i = 0; i < count; ++i )
		{
			const r3ImpactDrift* a = drifts + i;
			if ( a->shape == NULL )
			{
				continue;
			}
			r3RelativisticSphereMotion motionA = a->motion;
			if ( a->staticBlocked )
			{
				motionA.velocity = (r3Vec3d){ 0 };
			}

			for ( int j = i + 1; j < count; ++j )
			{
				const r3ImpactDrift* b = drifts + j;
				if ( b->shape == NULL || ( a->staticBlocked && b->staticBlocked ) )
				{
					continue;
				}

				r3BodySim* simA = context->sims + i;
				r3BodySim* simB = context->sims + j;
				r3RelativisticSphereMotion motionB = b->motion;
				motionB.center = r3Add3d( r3BodyCenterDifference( simA, simB ),
										  r3Sub3d( b->displacement, a->displacement ) );
				if ( b->staticBlocked )
				{
					motionB.velocity = (r3Vec3d){ 0 };
				}
				r3Vec3d relativeVelocity = r3Sub3d( motionB.velocity, motionA.velocity );
				r3ConvexImpact candidate;
				if ( a->analyticSphere && b->analyticSphere )
				{
					if ( !r3ShouldShapesCollide( a->shape->filter, b->shape->filter ) )
					{
						continue;
					}
					r3RelativisticSphereSweep sweep =
						r3ComputeRelativisticSphereSweep( motionA, motionB, earliest );
					if ( !sweep.hit || sweep.grazing ||
						 ( hitA != R3_NULL_INDEX && sweep.time >= earliest ) )
					{
						continue;
					}
					if ( !r3IsSphereImpactCandidate( sweep, world->enableContinuous, a, b ) &&
						 !( atSubstepStart &&
							r3SphereKickCausedOverlap( world, a, b, motionB.center ) ) )
					{
						continue;
					}
					double restitution =
						r3GetRelativisticImpactRestitution( world, a->shape, simA, b->shape, simB );
					if ( restitution < 0.0 ||
						 !r3FilterRelativisticImpactPair( world, a->shape, b->shape ) )
					{
						continue;
					}
					r3Vec3d pointA = r3RelativisticSphereSupport( motionA.sphere, sweep.normal );
					r3Vec3d pointB = r3RelativisticSphereSupport( motionB.sphere,
																  r3Scale3d( -1.0, sweep.normal ) );
					pointB =
						r3Add3d( pointB, r3Add3d( motionB.center,
												  r3Scale3d( sweep.time, relativeVelocity ) ) );
					r3Vec3d point = r3Scale3d( 0.5, r3Add3d( pointA, pointB ) );
					candidate = (r3ConvexImpact){ { sweep.normal, point, sweep.time, true },
												  a->shape,
												  b->shape,
												  restitution };
				}
				else
				{
					if ( !world->enableContinuous )
					{
						continue;
					}
					r3Quat rotationA = r3NormalizeQuat(
						r3MulQuat( context->states[i].deltaRotation, simA->transform.q ) );
					r3Quat rotationB = r3NormalizeQuat(
						r3MulQuat( context->states[j].deltaRotation, simB->transform.q ) );
					candidate = r3FindConvexImpact( world, simA, simB, rotationA, rotationB,
													motionB.center, relativeVelocity, earliest );
					if ( !candidate.cast.hit ||
						 ( hitA != R3_NULL_INDEX && candidate.cast.time >= earliest ) )
					{
						continue;
					}
				}
				r3LabConvexCast cast = candidate.cast;
				double closingSpeed = -r3Dot3d( relativeVelocity, cast.normal );
				// A clipped sphere's response depends on the wall constraint. Keep
				// its shape solid and defer the coupled impulse to the next step.
				if ( a->staticBlocked || b->staticBlocked )
				{
					if ( closingSpeed > 0.0 )
					{
						earliest = cast.time;
						hitA = a->staticBlocked ? j : i;
						hitB = R3_NULL_INDEX;
						reflectStatic = false;
					}
					continue;
				}

				double massA = r3BodyMomentumMass( world->bodies.data + simA->bodyId, simA,
												   world->speedOfLight );
				double massB = r3BodyMomentumMass( world->bodies.data + simB->bodyId, simB,
												   world->speedOfLight );
				r3Vec4d pA = simA->momentum, pB = simB->momentum;
				double heat[2];
				if ( r3ResolveRelativisticSphereImpact( &pA, massA, &pB, massB, world->speedOfLight,
														cast.normal, candidate.restitution, heat ) )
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

		if ( hitA == R3_NULL_INDEX )
		{
			break;
		}

		r3AdvanceImpactBodies( context, count, earliest );
		remaining -= earliest;
		atSubstepStart = atSubstepStart && earliest == 0.0;
		if ( hitB == R3_NULL_INDEX && !reflectStatic )
		{
			drifts[hitA].staticBlocked = true;
			context->states[hitA].flags |= r3_hadTimeOfImpact;
		}
		else
		{
			uint64_t materialB = reflectStatic && hitB == R3_NULL_INDEX
									 ? staticMaterialId
									 : impact.shapeB->material.userMaterialId;
			r3ReportRelativisticHit( context, hitA, &impact, approachSpeed, materialB );
			r3SetImpactMomentum( context, hitA, outgoingA, heatA );
			if ( hitB != R3_NULL_INDEX )
			{
				r3SetImpactMomentum( context, hitB, outgoingB, heatB );
			}
		}
	}
	r3AdvanceImpactBodies( context, count, remaining );

	for ( int i = 0; i < count; ++i )
	{
		if ( drifts[i].shape != NULL )
		{
			r3BodyState* state = context->states + i;
			state->deltaPosition = r3Vec3From3d( drifts[i].displacement );
		}
	}
}
