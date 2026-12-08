// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_solver.h"

#include "body.h"
#include "physics_world.h"
#include "shape.h"
#include "solver.h"
#include "solver_set.h"

static bool r3SphereCenterMatchesMassCenter( float center, float massCenter )
{
	// Computing mass from one shape still multiplies its center by the mass
	// and divides by the total mass using a rounded reciprocal.
	return fabs( (double)massCenter - center ) <= 2.0 * FLT_EPSILON * fabs( (double)center );
}

static bool r3IsRelativisticSphereBody( const r3Body* body, const r3BodySim* sim,
										const r3Shape* shape )
{
	return shape->type == r3_sphereShape && shape->sphere.radius > 0.0f &&
		   shape->sensorIndex == R3_NULL_INDEX && body->type == r3_dynamicBody &&
		   body->setIndex >= r3_awakeSet && body->shapeCount == 1 && body->mass > 0.0f &&
		   body->jointCount == 0 &&
		   ( body->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) == 0 &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.x, sim->localCenter.x ) &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.y, sim->localCenter.y ) &&
		   r3SphereCenterMatchesMassCenter( shape->sphere.center.z, sim->localCenter.z );
}

double r3GetRelativisticSphereRestitution( r3World* world, const r3Shape* a, const r3BodySim* simA,
										   const r3Shape* b, const r3BodySim* simB )
{
	if ( world->relativityMode != r3_relativitySpecial ||
		 !r3IsRelativisticSphereBody( world->bodies.data + simA->bodyId, simA, a ) ||
		 !r3IsRelativisticSphereBody( world->bodies.data + simB->bodyId, simB, b ) ||
		 ( world->preSolveFcn != NULL &&
		   ( ( a->flags | b->flags ) & r3_enablePreSolveEvents ) != 0 ) )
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
		return restitution;
	}
	return -1.0;
}

static bool r3FilterRelativisticSpherePair( r3World* world, const r3Shape* a, const r3Shape* b )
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

static r3Vec3d r3SphereCenterDifference( const r3BodySim* a, const r3BodySim* b )
{
	return (r3Vec3d){ (double)b->center.x - (double)a->center.x,
					  (double)b->center.y - (double)a->center.y,
					  (double)b->center.z - (double)a->center.z };
}

static r3RelativisticSphere r3MakeImpactSphere( const r3World* world, const r3Shape* shape,
												double inverseGamma, r3Vec3d velocity )
{
	return r3MakeRelativisticSphere( shape->sphere.radius, velocity,
									 world->contractShapes ? inverseGamma : 1.0 );
}

static void r3UpdateSphereMotion( const r3World* world, const r3Body* body, const r3BodySim* sim,
								  r3SphereDrift* drift )
{
	double restMomentum =
		r3BodyMomentumMass( body, sim, world->speedOfLight ) * world->speedOfLight;
	double inverseGamma = restMomentum / sim->momentum.w;
	r3Vec3d velocity = r3VelocityFromMomentum( sim->momentum, world->speedOfLight );
	drift->inverseGamma = inverseGamma;
	drift->restMomentum = restMomentum;
	drift->motion.velocity = velocity;
	drift->motion.sphere = r3MakeImpactSphere( world, drift->shape, inverseGamma, velocity );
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
									   const r3SphereDrift* a, const r3SphereDrift* b )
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

static bool r3SphereKickCausedOverlap( const r3World* world, const r3SphereDrift* a,
									   const r3SphereDrift* b, r3Vec3d separation )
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

void r3WakeRelativisticSphereTargets( r3World* world, float timeStep )
{
	// Solver sets cannot change during the drift. Wake dormant targets on the
	// incoming constant-velocity sweep before the solver gathers the awake set.
	int awakeCount = world->solverSets.data[r3_awakeSet].bodySims.count;
	for ( int i = 0; i < awakeCount; ++i )
	{
		const r3BodySim* sim = world->solverSets.data[r3_awakeSet].bodySims.data + i;
		const r3Body* body = world->bodies.data + sim->bodyId;
		if ( body->shapeCount != 1 )
		{
			continue;
		}
		const r3Shape* shape = world->shapes.data + body->headShapeId;
		if ( !r3IsRelativisticSphereBody( body, sim, shape ) ||
			 r3Length3d( r3SpatialMomentum( sim->momentum ) ) == 0.0 )
		{
			continue;
		}

		r3SphereDrift a = { .shape = shape };
		r3UpdateSphereMotion( world, body, sim, &a );
		r3Pos start = sim->center;
		a.positionRoundoff = r3SpherePositionRoundoff( start, a.displacement );
		for ( int j = 0; j < world->bodies.count; ++j )
		{
			r3Body* target = world->bodies.data + j;
			if ( target->setIndex < r3_firstSleepingSet || target->shapeCount != 1 )
			{
				continue;
			}

			const r3Shape* targetShape = world->shapes.data + target->headShapeId;
			r3BodySim* targetSim = r3GetBodySim( world, target );
			if ( !r3IsRelativisticSphereBody( target, targetSim, targetShape ) ||
				 !r3ShouldShapesCollide( shape->filter, targetShape->filter ) )
			{
				continue;
			}

			r3SphereDrift b = { .shape = targetShape };
			r3UpdateSphereMotion( world, target, targetSim, &b );
			b.positionRoundoff = r3SpherePositionRoundoff( targetSim->center, b.displacement );
			b.motion.center = (r3Vec3d){ (double)targetSim->center.x - (double)start.x,
										 (double)targetSim->center.y - (double)start.y,
										 (double)targetSim->center.z - (double)start.z };
			double horizon = world->enableContinuous ? timeStep : 0.0;
			r3RelativisticSphereSweep sweep =
				r3ComputeRelativisticSphereSweep( a.motion, b.motion, horizon );
			if ( r3IsSphereImpactCandidate( sweep, world->enableContinuous, &a, &b ) &&
				 r3Dot3d( a.motion.velocity, sweep.normal ) > 0.0 &&
				 r3GetRelativisticSphereRestitution(
					 world, shape, world->solverSets.data[r3_awakeSet].bodySims.data + i,
					 targetShape, targetSim ) >= 0.0 &&
				 r3FilterRelativisticSpherePair( world, shape, targetShape ) )
			{
				r3WakeBody( world, target );
			}
		}
	}
}

static void r3AdvanceSpheres( r3StepContext* context, int count, double time )
{
	for ( int i = 0; i < count; ++i )
	{
		r3SphereDrift* drift = context->sphereDrifts + i;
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

static void r3SetSphereImpactMomentum( r3StepContext* context, int index, r3Vec4d outgoing,
									   double heat )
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
	r3SphereDrift* drift = context->sphereDrifts + index;
	drift->hadSphereImpact = true;
	r3UpdateSphereMotion( world, body, sim, drift );
}

void r3IntegrateRelativisticSphereDrift( r3StepContext* context )
{
	r3World* world = context->world;
	int count = world->solverSets.data[r3_awakeSet].bodySims.count;
	r3SphereDrift* drifts = context->sphereDrifts;
	for ( int i = 0; i < count; ++i )
	{
		r3BodySim* sim = context->sims + i;
		const r3Body* body = world->bodies.data + sim->bodyId;
		drifts[i].shape = NULL;
		drifts[i].hadSphereImpact = false;
		if ( body->shapeCount == 1 )
		{
			const r3Shape* shape = world->shapes.data + body->headShapeId;
			if ( r3IsRelativisticSphereBody( body, sim, shape ) )
			{
				r3SyncRelativisticSolverVelocity( world, body, sim, context->states + i );
				drifts[i].shape = shape;
				drifts[i].displacement = r3ToVec3d( context->states[i].deltaPosition );
				drifts[i].positionRoundoff =
					r3SpherePositionRoundoff( sim->center, drifts[i].displacement );
				r3UpdateSphereMotion( world, body, sim, drifts + i );
			}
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

		// Query the classical static geometry along the current segment. A static
		// TOI truncates that body's drift, preserving the classical velocity rule.
		if ( world->enableContinuous )
		{
			for ( int i = 0; i < count; ++i )
			{
				const r3SphereDrift* drift = drifts + i;
				if ( drift->shape == NULL || drift->staticBlocked ||
					 r3Dot3d( drift->motion.velocity, drift->motion.velocity ) == 0.0 )
				{
					continue;
				}
				r3Vec3d end =
					r3Add3d( drift->displacement, r3Scale3d( earliest, drift->motion.velocity ) );
				float fraction = r3SweepSphereAgainstStatics(
					world, context->sims + i, drift->shape->id, drift->displacement, end );
				if ( fraction < 1.0f )
				{
					earliest *= fraction;
					hitA = i;
				}
			}
		}

		for ( int i = 0; i < count; ++i )
		{
			const r3SphereDrift* a = drifts + i;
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
				const r3SphereDrift* b = drifts + j;
				if ( b->shape == NULL || ( a->staticBlocked && b->staticBlocked ) ||
					 !r3ShouldShapesCollide( a->shape->filter, b->shape->filter ) )
				{
					continue;
				}

				r3BodySim* simA = context->sims + i;
				r3BodySim* simB = context->sims + j;
				r3RelativisticSphereMotion motionB = b->motion;
				motionB.center = r3Add3d( r3SphereCenterDifference( simA, simB ),
										  r3Sub3d( b->displacement, a->displacement ) );
				if ( b->staticBlocked )
				{
					motionB.velocity = (r3Vec3d){ 0 };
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
					r3GetRelativisticSphereRestitution( world, a->shape, simA, b->shape, simB );
				if ( restitution < 0.0 )
				{
					continue;
				}

				// A clipped sphere's response depends on the wall constraint. Keep
				// its shape solid and defer the coupled impulse to the next step.
				if ( a->staticBlocked || b->staticBlocked )
				{
					r3Vec3d relativeVelocity = r3Sub3d( motionB.velocity, motionA.velocity );
					if ( r3Dot3d( relativeVelocity, sweep.normal ) < 0.0 &&
						 r3FilterRelativisticSpherePair( world, a->shape, b->shape ) )
					{
						earliest = sweep.time;
						hitA = a->staticBlocked ? j : i;
						hitB = R3_NULL_INDEX;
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
														sweep.normal, restitution, heat ) &&
					 r3FilterRelativisticSpherePair( world, a->shape, b->shape ) )
				{
					earliest = sweep.time;
					hitA = i;
					hitB = j;
					outgoingA = pA;
					outgoingB = pB;
					heatA = heat[0];
					heatB = heat[1];
				}
			}
		}

		if ( hitA == R3_NULL_INDEX )
		{
			break;
		}

		r3AdvanceSpheres( context, count, earliest );
		remaining -= earliest;
		atSubstepStart = atSubstepStart && earliest == 0.0;
		if ( hitB == R3_NULL_INDEX )
		{
			drifts[hitA].staticBlocked = true;
			context->states[hitA].flags |= r3_hadTimeOfImpact;
		}
		else
		{
			r3SetSphereImpactMomentum( context, hitA, outgoingA, heatA );
			r3SetSphereImpactMomentum( context, hitB, outgoingB, heatB );
		}
	}
	r3AdvanceSpheres( context, count, remaining );

	for ( int i = 0; i < count; ++i )
	{
		if ( drifts[i].shape != NULL )
		{
			r3BodyState* state = context->states + i;
			state->deltaPosition = r3Vec3From3d( drifts[i].displacement );
		}
	}
}
