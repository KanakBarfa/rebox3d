// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_solver.h"

#include "body.h"
#include "physics_world.h"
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

static bool r3SpherePairUsesPersistentContact( const r3World* world, const r3Shape* a,
											   const r3BodySim* simA, const r3Shape* b,
											   const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( !r3IsRelativisticSphereBody( bodyA, simA, a ) ||
		 !r3IsRelativisticSphereBody( bodyB, simB, b ) )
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
	return restitution == 1.0 ||
				   ( world->enableEnergyAccounting && restitution >= 0.0 && restitution < 1.0 )
			   ? restitution
			   : -1.0;
}

bool r3PairUsesPersistentContact( const r3World* world, const r3Shape* a, const r3BodySim* simA,
								  const r3Shape* b, const r3BodySim* simB )
{
	const r3Body* bodyA = world->bodies.data + simA->bodyId;
	const r3Body* bodyB = world->bodies.data + simB->bodyId;
	if ( r3IsRelativisticSphereBody( bodyA, simA, a ) &&
		 r3IsRelativisticSphereBody( bodyB, simB, b ) )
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

static r3Contraction r3ContractionBeforeKick( const r3ImpactDrift* drift )
{
	r3Vec3d momentum = r3SpatialMomentum( drift->beforeKick );
	double length = r3Length3d( momentum );
	return length > 0.0 ? (r3Contraction){ r3Scale3d( 1.0 / length, momentum ),
										   drift->restMomentum / drift->beforeKick.w }
						: (r3Contraction){ .inverseGamma = 1.0 };
}

static bool r3ImpactMomentumChanged( const r3BodySim* sim, const r3ImpactDrift* drift )
{
	r3Vec3d change =
		r3Sub3d( r3SpatialMomentum( sim->momentum ), r3SpatialMomentum( drift->beforeKick ) );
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
										  const r3Contraction* beforeKick )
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

static double r3GetWallRestitution( const r3World* world, const r3SurfaceMaterial* moving,
									const r3SurfaceMaterial* target, bool movingFirst )
{
	if ( target == NULL || moving->rollingResistance != 0.0f || target->rollingResistance != 0.0f )
	{
		return -1.0;
	}

	const r3SurfaceMaterial* a = movingFirst ? moving : target;
	const r3SurfaceMaterial* b = movingFirst ? target : moving;
	double restitution = world->restitutionCallback( a->restitution, a->userMaterialId,
													 b->restitution, b->userMaterialId );
	if ( world->frictionCallback( a->friction, a->userMaterialId, b->friction,
								  b->userMaterialId ) != 0.0f ||
		 restitution < 0.0 || restitution > 1.0 ||
		 ( !world->enableEnergyAccounting && restitution != 1.0 ) )
	{
		return -1.0;
	}

	return restitution;
}

bool r3KinematicWallSupportsSweep( const r3World* world, const r3Shape* moving,
								   const r3Shape* wall )
{
	const r3Body* mover = world->bodies.data + moving->bodyId;
	const r3Body* target = world->bodies.data + wall->bodyId;
	return target->type == r3_kinematicBody && r3IsRelativisticImpactShape( mover, moving ) &&
		   r3IsConvex( wall->type ) && wall->sensorIndex == R3_NULL_INDEX &&
		   ( world->preSolveFcn == NULL ||
			 ( ( moving->flags | wall->flags ) & r3_enablePreSolveEvents ) == 0 ) &&
		   r3GetWallRestitution( world, &moving->material, &wall->material,
								 moving->id < wall->id ) >= 0.0;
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
		 ( world->preSolveFcn != NULL &&
		   ( ( a->flags | b->flags ) & r3_enablePreSolveEvents ) != 0 ) )
	{
		return false;
	}

	if ( ( mover == a ? bodyB : bodyA )->type == r3_kinematicBody )
	{
		return r3KinematicWallSupportsSweep( world, mover, wall );
	}
	const r3SurfaceMaterial* material =
		r3GetShapeSurfaceMaterial( wall, contact->childIndex, triangleIndex );
	return r3GetWallRestitution( world, &mover->material, material, mover->id < wall->id ) >= 0.0;
}

static bool r3ReflectLabWallMomentum( const r3World* world, const r3SurfaceMaterial* moving,
									  const r3SurfaceMaterial* target, bool movingFirst,
									  r3Vec3d normal, double wallNormalSpeed, double mass,
									  r3Vec4d incoming, r3Vec4d* outgoing, double* heat )
{
	double restitution = r3GetWallRestitution( world, moving, target, movingFirst );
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
	momentum = r3Add3d( momentum, r3Scale3d( push, normal ) );
	*outgoing = (r3Vec4d){ momentum.x, momentum.y, momentum.z, incoming.w + push * beta };
	*heat = dh;
	return true;
}

typedef struct r3KinematicImpact
{
	r3ConvexImpact contact;
	r3Vec4d outgoing;
	double heat;
	double approachSpeed;
} r3KinematicImpact;

static r3KinematicImpact r3CastKinematicImpact( r3World* world, const r3BodySim* movingSim,
												const r3BodySim* targetSim, r3Quat movingRotation,
												r3Quat targetRotation, r3Vec3d start,
												r3Vec3d velocity, double horizon,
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
		if ( !r3IsRelativisticImpactShape( moving, a ) || a->material.rollingResistance != 0.0f )
		{
			continue;
		}
		r3LabConvex aLab = r3MakeLabConvex( world, moving, movingSim, a, movingRotation );
		for ( int idB = target->headShapeId; idB != R3_NULL_INDEX; )
		{
			const r3Shape* b = world->shapes.data + idB;
			idB = b->nextShapeId;
			if ( !r3ShouldShapesCollide( a->filter, b->filter ) ||
				 !r3KinematicWallSupportsSweep( world, a, b ) )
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
			r3Vec4d reflected;
			double reflectedHeat;
			double mass = r3BodyMomentumMass( moving, movingSim, world->speedOfLight );
			if ( !r3ReflectLabWallMomentum( world, &a->material, &b->material, a->id < b->id,
											hit.normal, r3Dot3d( wallVelocity, hit.normal ), mass,
											movingSim->momentum, &reflected, &reflectedHeat ) ||
				 !r3FilterRelativisticImpactPair( world, a, b ) )
			{
				continue;
			}

			r3Vec3d center = r3Add3d( start, r3Scale3d( hit.time, velocity ) );
			double approachSpeed = -r3Dot3d( velocity, hit.normal );
			hit.normal = r3Scale3d( -1.0, hit.normal );
			hit.point = r3Sub3d( hit.point, center );
			best =
				(r3KinematicImpact){ { hit, a, b, 1.0 }, reflected, reflectedHeat, approachSpeed };
			horizon = hit.time;
		}
	}
	return best;
}

typedef struct r3ImpactWakePrediction
{
	r3Vec4d momentum;
	double heat;
	double horizon;
	r3Vec3d displacement;
	int bodyId;
} r3ImpactWakePrediction;

typedef struct r3WakeTarget
{
	int bodyId;
	double time;
} r3WakeTarget;

static r3ConvexImpact r3PredictDynamicImpact( r3World* world, const r3BodySim* source,
											  const r3ImpactDrift* a, const r3BodySim* targetSim,
											  const r3Body* target, r3Vec3d offset, double horizon )
{
	const r3Shape* targetShape = r3FirstImpactShape( world, target );
	if ( targetShape == NULL )
	{
		return (r3ConvexImpact){ 0 };
	}

	bool analyticSphere = r3IsRelativisticSphereBody( target, targetSim, targetShape );

	if ( !a->analyticSphere || !analyticSphere )
	{
		return world->enableContinuous
				   ? r3FindConvexImpact( world, source, targetSim, source->transform.q,
										 targetSim->transform.q, offset,
										 r3Sub3d( r3VelocityFromMomentum( targetSim->momentum,
																		  world->speedOfLight ),
												  a->motion.velocity ),
										 horizon, NULL )
				   : (r3ConvexImpact){ 0 };
	}
	if ( !r3ShouldShapesCollide( a->shape->filter, targetShape->filter ) )
	{
		return (r3ConvexImpact){ 0 };
	}

	r3ImpactDrift b = { .shape = targetShape, .analyticSphere = true };
	r3UpdateImpactMotion( world, target, targetSim, &b );
	b.positionRoundoff = r3SpherePositionRoundoff( targetSim->center, b.displacement );
	b.motion.center = offset;
	r3RelativisticSphereSweep sweep =
		r3ComputeRelativisticSphereSweep( a->motion, b.motion, horizon );
	if ( !r3IsSphereImpactCandidate( sweep, world->enableContinuous, a, &b ) ||
		 r3Dot3d( r3Sub3d( a->motion.velocity, b.motion.velocity ), sweep.normal ) <= 0.0 )
	{
		return (r3ConvexImpact){ 0 };
	}
	double restitution =
		r3GetRelativisticImpactRestitution( world, a->shape, source, targetShape, targetSim );
	if ( restitution < 0.0 || !r3FilterRelativisticImpactPair( world, a->shape, targetShape ) )
	{
		return (r3ConvexImpact){ 0 };
	}
	return (r3ConvexImpact){ { .normal = sweep.normal, .time = sweep.time, .hit = true },
							 a->shape,
							 targetShape,
							 restitution };
}

static r3StaticImpact r3PredictStaticImpact( r3World* world, const r3Body* body, r3BodySim* source,
											 r3StaticFlight flight, r3Vec4d* outgoing,
											 double* heat )
{
	r3StaticImpact best = { 0 };
	for ( int id = body->headShapeId; id != R3_NULL_INDEX; )
	{
		const r3Shape* shape = world->shapes.data + id;
		id = shape->nextShapeId;
		if ( !r3IsRelativisticImpactShape( body, shape ) )
		{
			continue;
		}
		r3StaticImpact hit = r3SweepImpactAgainstStatics( world, source, shape->id, flight );
		if ( hit.shape == NULL || ( best.shape != NULL && hit.time >= flight.horizon ) )
		{
			continue;
		}
		best = hit;
		flight.horizon = hit.time;
		const r3SurfaceMaterial* target =
			r3GetShapeSurfaceMaterial( hit.shape, hit.childIndex, hit.triangleIndex );
		r3Vec3d normal = r3ToVec3d( hit.normal );
		double length = r3Length3d( normal );
		double mass = r3BodyMomentumMass( body, source, world->speedOfLight );
		bool reflected =
			length > 0.0 &&
			r3ReflectLabWallMomentum( world, &shape->material, target, shape->id < hit.shape->id,
									  r3Scale3d( 1.0 / length, normal ), 0.0, mass,
									  source->momentum, outgoing, heat );
		if ( !reflected )
		{
			*outgoing = (r3Vec4d){ 0 };
			*heat = 0.0;
		}
	}
	return best;
}

static void r3QueueImpactWakePrediction( r3World* world, r3ImpactWakePrediction* predictions,
										 int* count, bool* queued, const r3Body* body,
										 const r3BodySim* sim, r3ImpactWakePrediction prediction )
{
	if ( queued[body->id] || prediction.horizon <= 0.0 || prediction.momentum.w == 0.0 )
	{
		return;
	}
	double c = world->speedOfLight;
	double mass = r3BodyMomentumMass( body, sim, c ) + prediction.heat / ( c * c );
	prediction.momentum =
		r3ClampMomentum( prediction.momentum, mass, c, world->maxGamma, world->maxLinearSpeed );
	prediction.bodyId = body->id;
	predictions[( *count )++] = prediction;
	queued[body->id] = true;
}

void r3WakeRelativisticImpactTargets( r3World* world, float timeStep )
{
	// Follow incoming sweeps and the predicted outgoing trajectories of
	// receivers before gathering the awake set. This estimates which
	// dormant bodies need to participate without changing their momentum.
	int awakeCount = world->solverSets.data[r3_awakeSet].bodySims.count;
	double c = world->speedOfLight;
	int capacity = world->bodies.count;
	r3ImpactWakePrediction* predictions = r3StackAlloc(
		&world->stack, capacity * sizeof( r3ImpactWakePrediction ), "impact wake predictions" );
	bool* queued = r3StackAlloc( &world->stack, capacity * sizeof( bool ), "queued wake bodies" );
	r3WakeTarget* wakeTargets =
		r3StackAlloc( &world->stack, capacity * sizeof( r3WakeTarget ), "candidate wake targets" );
	memset( queued, 0, capacity * sizeof( bool ) );
	int predictionCount = 0;
	for ( int i = 0; i < awakeCount + predictionCount; ++i )
	{
		r3BodySim source;
		double horizon = world->enableContinuous ? timeStep : 0.0;
		r3Vec3d displacement = { 0 };
		if ( i < awakeCount )
		{
			source = world->solverSets.data[r3_awakeSet].bodySims.data[i];
		}
		else
		{
			const r3ImpactWakePrediction* prediction = predictions + i - awakeCount;
			source = *r3GetBodySim( world, world->bodies.data + prediction->bodyId );
			source.internalEnergy += prediction->heat;
			source.momentum = prediction->momentum;
			horizon = prediction->horizon;
			displacement = prediction->displacement;
		}

		r3Body* body = world->bodies.data + source.bodyId;
		r3Vec3d velocity = r3VelocityFromMomentum( source.momentum, c );
		if ( r3Dot3d( velocity, velocity ) == 0.0 )
		{
			continue;
		}
		bool kinematic = body->type == r3_kinematicBody && world->enableContinuous;
		const r3Shape* shape = r3FirstImpactShape( world, body );
		if ( !kinematic && shape == NULL )
		{
			continue;
		}

		r3ImpactDrift a = { .displacement = displacement };
		double earliest = horizon;
		double timeTolerance =
			world->enableContinuous ? 1.0e-4 * R3_LINEAR_SLOP / r3Length3d( velocity ) : 0.0;
		int wakeTargetCount = 0;
		r3Vec4d outgoingSource = { 0 }, outgoingTarget = { 0 };
		double sourceHeat = 0.0, targetHeat = 0.0;
		int targetId = R3_NULL_INDEX;
		r3Vec3d targetDisplacement = { 0 };
		bool found = false;
		if ( !kinematic )
		{
			a.shape = shape;
			a.analyticSphere = r3IsRelativisticSphereBody( body, &source, shape );
			r3UpdateImpactMotion( world, body, &source, &a );
			a.positionRoundoff = r3SpherePositionRoundoff( source.center, displacement );
			if ( world->enableContinuous )
			{
				r3StaticFlight flight = {
					source.transform.q, displacement, velocity, horizon, NULL, true };
				r3StaticImpact hit = r3PredictStaticImpact( world, body, &source, flight,
															&outgoingSource, &sourceHeat );
				found = hit.shape != NULL;
				if ( found )
				{
					earliest = hit.time;
				}
			}
		}

		double elapsed = world->enableContinuous ? timeStep - horizon : 0.0;
		for ( int j = 0; j < capacity; ++j )
		{
			r3Body* target = world->bodies.data + j;
			if ( j == body->id || target->setIndex < r3_awakeSet ||
				 target->type != r3_dynamicBody || r3FirstImpactShape( world, target ) == NULL ||
				 ( target->setIndex == r3_awakeSet && ( queued[j] || !world->enableContinuous ) ) )
			{
				continue;
			}
			const r3BodySim* targetSim = r3GetBodySim( world, target );
			r3Vec3d targetVelocity = r3VelocityFromMomentum( targetSim->momentum, c );
			r3Vec3d offset =
				r3Add3d( r3BodyCenterDifference( &source, targetSim ),
						 r3Sub3d( r3Scale3d( elapsed, targetVelocity ), displacement ) );
			if ( kinematic )
			{
				// The wall keeps its trajectory after each impact.
				r3KinematicImpact hit = r3CastKinematicImpact(
					world, targetSim, &source, targetSim->transform.q, source.transform.q, offset,
					r3Sub3d( targetVelocity, velocity ), horizon, NULL );
				if ( hit.contact.cast.hit )
				{
					double time = hit.contact.cast.time;
					r3WakeBody( world, target );
					targetSim = r3GetBodySim( world, target );
					r3QueueImpactWakePrediction(
						world, predictions, &predictionCount, queued, target, targetSim,
						(r3ImpactWakePrediction){ hit.outgoing, hit.heat, horizon - time,
												  r3Scale3d( elapsed + time, targetVelocity ),
												  j } );
				}
				continue;
			}

			double heat[2];
			r3Vec4d outA, outB;
			double searchHorizon = fmin( horizon, earliest + timeTolerance );
			r3ConvexImpact hit = r3PredictDynamicImpact( world, &source, &a, targetSim, target,
														 offset, searchHorizon );
			if ( !hit.cast.hit )
			{
				continue;
			}
			double time = hit.cast.time;
			wakeTargets[wakeTargetCount++] = (r3WakeTarget){ j, time };
			if ( found && time >= earliest )
			{
				continue;
			}
			outA = source.momentum;
			outB = targetSim->momentum;
			if ( !r3ResolveRelativisticSphereImpact( &outA, r3BodyMomentumMass( body, &source, c ),
													 &outB,
													 r3BodyMomentumMass( target, targetSim, c ), c,
													 hit.cast.normal, hit.restitution, heat ) )
			{
				continue;
			}
			found = true;
			earliest = time;
			targetId = j;
			outgoingSource = outA;
			outgoingTarget = outB;
			sourceHeat = heat[0];
			targetHeat = heat[1];
			targetDisplacement = r3Scale3d( elapsed + time, targetVelocity );
		}

		int simultaneous = 0;
		for ( int j = 0; j < wakeTargetCount; ++j )
		{
			if ( wakeTargets[j].time <= earliest + timeTolerance )
			{
				r3WakeBody( world, world->bodies.data + wakeTargets[j].bodyId );
				++simultaneous;
			}
		}

		// A tied group gets its coupled response in the actual solver.
		if ( targetId != R3_NULL_INDEX && simultaneous == 1 )
		{
			r3Body* target = world->bodies.data + targetId;
			const r3BodySim* targetSim = r3GetBodySim( world, target );
			r3QueueImpactWakePrediction(
				world, predictions, &predictionCount, queued, target, targetSim,
				(r3ImpactWakePrediction){ outgoingTarget, targetHeat, horizon - earliest,
										  targetDisplacement, targetId } );
		}
		if ( found && !kinematic && simultaneous <= ( targetId == R3_NULL_INDEX ? 0 : 1 ) )
		{
			r3Vec3d start = r3Add3d( displacement, r3Scale3d( earliest, velocity ) );
			r3QueueImpactWakePrediction(
				world, predictions, &predictionCount, queued, body, &source,
				(r3ImpactWakePrediction){ outgoingSource, sourceHeat, horizon - earliest, start,
										  body->id } );
		}
	}
	r3StackFree( &world->stack, wakeTargets );
	r3StackFree( &world->stack, queued );
	r3StackFree( &world->stack, predictions );
}

static r3ConvexImpact r3FindKinematicWallImpact( r3StepContext* context, int movingIndex, int count,
												 double elapsed, double horizon, r3Vec4d* outgoing,
												 double* heat, double* approachSpeed )
{
	r3World* world = context->world;
	r3BodySim* movingSim = context->sims + movingIndex;
	const r3ImpactDrift* drift = context->impactDrifts + movingIndex;
	r3Contraction previous;
	const r3Contraction* beforeKick = NULL;
	if ( world->contractShapes && elapsed == 0.0 && !drift->hadSphereImpact &&
		 r3ImpactMomentumChanged( movingSim, drift ) )
	{
		previous = r3ContractionBeforeKick( drift );
		beforeKick = &previous;
	}
	r3Quat movingRotation = r3NormalizeQuat(
		r3MulQuat( context->states[movingIndex].deltaRotation, movingSim->transform.q ) );
	r3ConvexImpact best = { 0 };
	for ( int j = 0; j < count; ++j )
	{
		r3BodySim* targetSim = context->sims + j;
		r3Body* target = world->bodies.data + targetSim->bodyId;
		if ( target->type != r3_kinematicBody )
		{
			continue;
		}

		r3Vec3d wallVelocity = r3VelocityFromMomentum( targetSim->momentum, world->speedOfLight );
		r3Vec3d wallDisplacement = r3Add3d( r3ToVec3d( context->states[j].deltaPosition ),
											r3Scale3d( elapsed, wallVelocity ) );
		r3Vec3d start = r3Add3d( r3BodyCenterDifference( targetSim, movingSim ),
								 r3Sub3d( drift->displacement, wallDisplacement ) );
		r3Vec3d velocity = r3Sub3d( drift->motion.velocity, wallVelocity );
		r3Quat targetRotation = r3NormalizeQuat(
			r3MulQuat( context->states[j].deltaRotation, targetSim->transform.q ) );

		r3KinematicImpact candidate =
			r3CastKinematicImpact( world, movingSim, targetSim, movingRotation, targetRotation,
								   start, velocity, horizon, beforeKick );
		if ( candidate.contact.cast.hit &&
			 ( !best.cast.hit || candidate.contact.cast.time < horizon ) )
		{
			best = candidate.contact;
			horizon = best.cast.time;
			*outgoing = candidate.outgoing;
			*heat = candidate.heat;
			*approachSpeed = candidate.approachSpeed;
		}
	}
	return best;
}

static r3ConvexImpact r3EvaluateDriftPair( r3StepContext* context, int i, int j, double horizon,
										   bool atSubstepStart )
{
	r3World* world = context->world;
	const r3ImpactDrift* a = context->impactDrifts + i;
	const r3ImpactDrift* b = context->impactDrifts + j;
	if ( a->shape == NULL || b->shape == NULL || ( a->staticBlocked && b->staticBlocked ) )
	{
		return (r3ConvexImpact){ 0 };
	}
	r3RelativisticSphereMotion motionA = a->motion;
	if ( a->staticBlocked )
	{
		motionA.velocity = (r3Vec3d){ 0 };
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
		if ( restitution < 0.0 || !r3FilterRelativisticImpactPair( world, a->shape, b->shape ) )
		{
			return (r3ConvexImpact){ 0 };
		}
		r3Vec3d pointA = r3RelativisticSphereSupport( motionA.sphere, sweep.normal );
		r3Vec3d pointB =
			r3RelativisticSphereSupport( motionB.sphere, r3Scale3d( -1.0, sweep.normal ) );
		pointB =
			r3Add3d( pointB, r3Add3d( motionB.center, r3Scale3d( sweep.time, relativeVelocity ) ) );
		r3Vec3d point = r3Scale3d( 0.5, r3Add3d( pointA, pointB ) );
		candidate = (r3ConvexImpact){
			{ sweep.normal, point, sweep.time, true }, a->shape, b->shape, restitution };
	}
	else
	{
		if ( !world->enableContinuous )
		{
			return (r3ConvexImpact){ 0 };
		}
		r3Quat rotationA =
			r3NormalizeQuat( r3MulQuat( context->states[i].deltaRotation, simA->transform.q ) );
		r3Quat rotationB =
			r3NormalizeQuat( r3MulQuat( context->states[j].deltaRotation, simB->transform.q ) );
		r3Contraction beforeKick[2];
		const r3Contraction* previous = NULL;
		if ( world->contractShapes && atSubstepStart && !a->hadSphereImpact &&
			 !b->hadSphereImpact && !a->staticBlocked && !b->staticBlocked &&
			 ( r3ImpactMomentumChanged( simA, a ) || r3ImpactMomentumChanged( simB, b ) ) )
		{
			beforeKick[0] = r3ContractionBeforeKick( a );
			beforeKick[1] = r3ContractionBeforeKick( b );
			previous = beforeKick;
		}
		candidate = r3FindConvexImpact( world, simA, simB, rotationA, rotationB, motionB.center,
										relativeVelocity, horizon, previous );
		if ( !candidate.cast.hit )
		{
			return (r3ConvexImpact){ 0 };
		}
	}
	return candidate;
}

typedef struct r3GroupedHit
{
	r3ConvexImpact impact;
	int bodyA;
	double approachSpeed;
} r3GroupedHit;

static bool r3TryElasticImpactGroup( r3StepContext* context, int count, int firstA, int firstB,
									 const r3ConvexImpact* first, double approachSpeed,
									 double remaining, bool atSubstepStart )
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
	int* slots = r3StackAlloc( &world->stack, count * sizeof( int ), "impact group slots" );
	int* indices = r3StackAlloc( &world->stack, count * sizeof( int ), "impact group indices" );
	r3ImpactNormal* normals =
		r3StackAlloc( &world->stack, capacity * sizeof( r3ImpactNormal ), "impact group normals" );
	r3GroupedHit* events =
		r3StackAlloc( &world->stack, capacity * sizeof( r3GroupedHit ), "impact group events" );
	r3Vec4d* outgoing =
		r3StackAlloc( &world->stack, count * sizeof( r3Vec4d ), "impact group outgoing" );
	for ( int i = 0; i < count; ++i )
	{
		slots[i] = R3_NULL_INDEX;
	}
	indices[0] = firstA;
	indices[1] = firstB;
	slots[firstA] = 0;
	slots[firstB] = 1;
	normals[0] = (r3ImpactNormal){ 0, 1, first->cast.normal };
	events[0] = (r3GroupedHit){ *first, firstA, approachSpeed };
	int bodyCount = 2;
	int normalCount = 1;
	bool supported = true;
	const r3ImpactDrift* drifts = context->impactDrifts;

	for ( int k = 0; supported && k < bodyCount; ++k )
	{
		int index = indices[k];
		for ( int other = 0; other < count; ++other )
		{
			if ( other == index || ( slots[other] != R3_NULL_INDEX && slots[other] < k ) ||
				 ( k == 0 && other == firstB ) || drifts[other].shape == NULL ||
				 drifts[other].staticBlocked )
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
			r3Vec3d velocity = r3Sub3d( drifts[a].motion.velocity, drifts[b].motion.velocity );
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
		r3AdvanceImpactBodies( context, count, time );
		for ( int i = 0; i < normalCount; ++i )
		{
			const r3GroupedHit* hit = events + i;
			r3ReportRelativisticHit( context, hit->bodyA, &hit->impact, hit->approachSpeed,
									 hit->impact.shapeB->material.userMaterialId );
		}
		for ( int i = 0; i < bodyCount; ++i )
		{
			r3SetImpactMomentum( context, indices[i], outgoing[i], 0.0 );
		}
	}

	r3StackFree( &world->stack, outgoing );
	r3StackFree( &world->stack, events );
	r3StackFree( &world->stack, normals );
	r3StackFree( &world->stack, indices );
	r3StackFree( &world->stack, slots );
	return solved;
}

static r3AABB r3ImpactDriftBounds( const r3BodySim* sim, const r3ImpactDrift* drift,
								   double horizon )
{
	r3Vec3d start = drift->displacement;
	r3Vec3d end = drift->staticBlocked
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

static int r3CompareImpactIndices( const void* a, const void* b )
{
	int indexA = *(const int*)a;
	int indexB = *(const int*)b;
	return ( indexA > indexB ) - ( indexA < indexB );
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
			drift->radius =
				r3Length3d( r3ToVec3d( sim->maxExtent ) ) * ( 1.0 + 4.0 * FLT_EPSILON ) +
				R3_LINEAR_SLOP;
			r3UpdateImpactMotion( world, body, sim, drift );
		}
	}

	const double substepTime = (double)context->dt / context->subStepCount;
	double remaining = substepTime;
	bool atSubstepStart = true;
	// Resolve isolated events and connected elastic ties in time order.
	// The event limit bounds the cost of dense collision cascades.
	const int maxImpacts = r3MaxInt( 64, 4 * count );
	int* candidates = r3StackAlloc( &world->stack, count * sizeof( int ), "drift pair candidates" );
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
					if ( length > 0.0 )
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
						reflectStatic = r3ReflectLabWallMomentum(
							world, &shape->material, target, shape->id < hit.shape->id, normal, 0.0,
							mass, sim->momentum, &outgoingA, &heatA );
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
			for ( int i = 0; i < count; ++i )
			{
				if ( drifts[i].shape == NULL || drifts[i].staticBlocked )
				{
					continue;
				}
				r3Vec4d reflected;
				double heat, closingSpeed;
				r3ConvexImpact candidate =
					r3FindKinematicWallImpact( context, i, count, substepTime - remaining, earliest,
											   &reflected, &heat, &closingSpeed );
				if ( candidate.cast.hit &&
					 ( hitA == R3_NULL_INDEX || candidate.cast.time < earliest ) )
				{
					outgoingA = reflected;
					heatA = heat;
					approachSpeed = closingSpeed;
					impact = candidate;
					earliest = candidate.cast.time;
					hitA = i;
					reflectStatic = true;
					staticMaterialId = candidate.shapeB->material.userMaterialId;
				}
			}
		}

		double horizon = earliest;
		r3DynamicTree tree = r3DynamicTree_Create( r3MaxInt( 16, count ) );
		for ( int i = 0; i < count; ++i )
		{
			if ( drifts[i].shape != NULL )
			{
				r3AABB bounds = r3ImpactDriftBounds( context->sims + i, drifts + i, horizon );
				r3DynamicTree_CreateProxy( &tree, bounds, R3_DEFAULT_CATEGORY_BITS, (uint64_t)i );
			}
		}
		for ( int i = 0; i < count; ++i )
		{
			const r3ImpactDrift* a = drifts + i;
			if ( a->shape == NULL )
			{
				continue;
			}
			r3ImpactPairQuery query = { i, 0, candidates };
			r3AABB bounds = r3ImpactDriftBounds( context->sims + i, a, horizon );
			r3DynamicTree_Query( &tree, bounds, R3_DEFAULT_MASK_BITS, false, r3GatherImpactPairs,
								 &query );
			// Preserve the pair ordering used to select equal-time events.
			if ( query.count > 1 )
			{
				qsort( candidates, query.count, sizeof( int ), r3CompareImpactIndices );
			}
			for ( int k = 0; k < query.count; ++k )
			{
				int j = candidates[k];
				const r3ImpactDrift* b = drifts + j;

				r3ConvexImpact candidate =
					r3EvaluateDriftPair( context, i, j, earliest, atSubstepStart );
				if ( !candidate.cast.hit ||
					 ( hitA != R3_NULL_INDEX && candidate.cast.time >= earliest ) )
				{
					continue;
				}
				r3Vec3d velocityA = a->staticBlocked ? (r3Vec3d){ 0 } : a->motion.velocity;
				r3Vec3d velocityB = b->staticBlocked ? (r3Vec3d){ 0 } : b->motion.velocity;
				r3Vec3d relativeVelocity = r3Sub3d( velocityB, velocityA );
				r3BodySim* simA = context->sims + i;
				r3BodySim* simB = context->sims + j;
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

		r3DynamicTree_Destroy( &tree );

		if ( hitA == R3_NULL_INDEX )
		{
			break;
		}

		bool grouped = hitB != R3_NULL_INDEX &&
					   r3TryElasticImpactGroup( context, count, hitA, hitB, &impact, approachSpeed,
												remaining, atSubstepStart );
		remaining -= earliest;
		atSubstepStart = atSubstepStart && earliest == 0.0;
		if ( grouped )
		{
			continue;
		}
		r3AdvanceImpactBodies( context, count, earliest );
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
			if ( hitB == R3_NULL_INDEX && context->energyBudgets != NULL )
			{
				r3Body* wall = world->bodies.data + impact.shapeB->bodyId;
				if ( wall->type == r3_kinematicBody )
				{
					const r3BodySim* wallSim = r3GetBodySim( world, wall );
					r3Vec3d velocity =
						r3VelocityFromMomentum( wallSim->momentum, world->speedOfLight );
					r3Vec3d impulse = r3Sub3d( r3SpatialMomentum( outgoingA ),
											   r3SpatialMomentum( context->sims[hitA].momentum ) );
					context->energyBudgets[hitA].externalWork += r3Dot3d( impulse, velocity );
				}
			}
			r3SetImpactMomentum( context, hitA, outgoingA, heatA );
			if ( hitB != R3_NULL_INDEX )
			{
				r3SetImpactMomentum( context, hitB, outgoingB, heatB );
			}
		}
	}
	r3StackFree( &world->stack, candidates );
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
