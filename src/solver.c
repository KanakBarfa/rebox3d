// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "solver.h"

#include "aabb.h"
#include "arena_allocator.h"
#include "bitset.h"
#include "body.h"
#include "compound.h"
#include "contact.h"
#include "contact_solver.h"
#include "core.h"
#include "ctz.h"
#include "island.h"
#include "joint.h"
#include "parallel_for.h"
#include "physics_world.h"
#include "platform.h"
#include "relativistic_constraint.h"
#include "relativistic_geometry.h"
#include "relativistic_solver.h"
#include "sensor.h"
#include "shape.h"
#include "solver_set.h"

#include <limits.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

// these are useful for solver testing
#define ITERATIONS 1
#define RELAX_ITERATIONS 1

#if ( defined( __GNUC__ ) || defined( __clang__ ) ) && ( defined( __i386__ ) || defined( __x86_64__ ) )
static void r3Pause( void )
{
	__asm__ __volatile__( "pause\n" );
}
#elif ( defined( __arm__ ) && defined( __ARM_ARCH ) && __ARM_ARCH >= 7 ) || defined( __aarch64__ )
static void r3Pause( void )
{
	__asm__ __volatile__( "yield" ::: "memory" );
}
#elif defined( _MSC_VER ) && ( defined( _M_IX86 ) || defined( _M_X64 ) )
static void r3Pause( void )
{
	_mm_pause();
}
#elif defined( _MSC_VER ) && ( defined( _M_ARM ) || defined( _M_ARM64 ) )
static void r3Pause( void )
{
	__yield();
}
#else
static void r3Pause( void )
{
}
#endif

typedef struct r3WorkerContext
{
	r3StepContext* context;
	int workerIndex;
	void* userTask;
} r3WorkerContext;

// The existing constraints work on a float velocity view. Import their edits without
// re-deriving the unmodified components of the canonical state from rounded values.
void r3SyncRelativisticSolverVelocity( const r3World* world, const r3Body* body, r3BodySim* sim,
									   r3BodyState* state )
{
	double c = world->speedOfLight;
	r3Vec3 old = r3SolverVelocityFromMomentum( sim->momentum, c );
	r3Vec3 edited = state->linearVelocity;

	edited.x = ( state->flags & r3_lockLinearX ) ? 0.0f : edited.x;
	edited.y = ( state->flags & r3_lockLinearY ) ? 0.0f : edited.y;
	edited.z = ( state->flags & r3_lockLinearZ ) ? 0.0f : edited.z;

	if ( edited.x != old.x || edited.y != old.y || edited.z != old.z )
	{
		r3Vec3d velocity = r3VelocityFromMomentum( sim->momentum, c );
		velocity.x = edited.x != old.x ? (double)edited.x : velocity.x;
		velocity.y = edited.y != old.y ? (double)edited.y : velocity.y;
		velocity.z = edited.z != old.z ? (double)edited.z : velocity.z;
		sim->momentum =
			r3MomentumFromVelocity( velocity, r3BodyMomentumMass( body, sim, world->speedOfLight ),
									c, world->maxGamma, world->maxLinearSpeed );
	}

	state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, c );
}

// Solve I * (omega2 - omega1) + h * cross(omega2, I * omega2) = 0.
static r3Vec3 r3SolveGyroscopicStep( r3Matrix3 inertia, r3Vec3 omega1, float h )
{
	r3Vec3 omega2 = omega1;

	// Symmetric inertia tensor: 6 unique entries (column-major)
	float i00 = inertia.cx.x;
	float i01 = inertia.cy.x;
	float i02 = inertia.cz.x;
	float i11 = inertia.cy.y;
	float i12 = inertia.cz.y;
	float i22 = inertia.cz.z;

	for ( int gyroIteration = 0; gyroIteration < R3_GYROSCOPIC_ITERATIONS; ++gyroIteration )
	{
		float w1 = omega2.x;
		float w2 = omega2.y;
		float w3 = omega2.z;

		// Iw = I * omega2 (shared between residual and Jacobian)
		float Iw1 = i00 * w1 + i01 * w2 + i02 * w3;
		float Iw2 = i01 * w1 + i11 * w2 + i12 * w3;
		float Iw3 = i02 * w1 + i12 * w2 + i22 * w3;

		// Residual: b = I * (omega2 - omega1) + h * cross(omega2, I * omega2)
		r3Vec3 dw = r3Sub( omega2, omega1 );
		r3Vec3 b = {
			i00 * dw.x + i01 * dw.y + i02 * dw.z + h * ( w2 * Iw3 - w3 * Iw2 ),
			i01 * dw.x + i11 * dw.y + i12 * dw.z + h * ( w3 * Iw1 - w1 * Iw3 ),
			i02 * dw.x + i12 * dw.y + i22 * dw.z + h * ( w1 * Iw2 - w2 * Iw1 ),
		};

		// Jacobian J = I + h * (skew(omega2) * I - skew(I * omega2))
		// Jacobian derived by Erin Catto, Ph.D. Do not attempt to do this without a Ph.D.
		// Doubled inertia terms above fold into Iw, e.g. row 2 col 1: i00*w3 - i02*w1 - Iw3.
		r3Matrix3 J = {
			{ i00 + h * ( w2 * i02 - w3 * i01 ), i01 + h * ( w3 * i00 - w1 * i02 - Iw3 ),
			  i02 + h * ( w1 * i01 - w2 * i00 + Iw2 ) },
			{ i01 + h * ( w2 * i12 - w3 * i11 + Iw3 ), i11 + h * ( w3 * i01 - w1 * i12 ),
			  i12 + h * ( w1 * i11 - w2 * i01 - Iw1 ) },
			{ i02 + h * ( w2 * i22 - w3 * i12 - Iw2 ), i12 + h * ( w3 * i02 - w1 * i22 + Iw1 ),
			  i22 + h * ( w1 * i12 - w2 * i02 ) },
		};

		omega2 = r3Sub( omega2, r3Solve3( J, b ) );
	}
	return omega2;
}

// A geodesic between the momentum samples gives Fermi–Walker transport.
// Its rotation in the canonical boost axes is the holonomy of the
// velocity-space triangle from rest to the old and new four-velocities.
void r3TransportRestFrame( r3BodyState* state, r3Vec4d before, double beforeMassC, r3Vec4d after,
						   double afterMassC )
{
	if ( ( state->flags & r3_fixedRotation ) == r3_fixedRotation ||
		 ( before.x == after.x && before.y == after.y && before.z == after.z ) )
	{
		return;
	}

	// Half-rapidity vectors in the unit ball.
	double scaleA = 1.0 / ( before.w + beforeMassC );
	double scaleB = 1.0 / ( after.w + afterMassC );
	r3Vec3d oldMomentum = r3SpatialMomentum( before );
	r3Vec3d newMomentum = r3SpatialMomentum( after );
	r3Vec3d a = r3Scale3d( scaleA, oldMomentum );
	r3Vec3d b = r3Scale3d( scaleB, newMomentum );
	r3Vec3d delta = r3Scale3d( scaleB, r3Sub3d( newMomentum, oldMomentum ) );
	r3Vec3d axis = r3Cross3d( delta, a );

	if ( axis.x == 0.0 && axis.y == 0.0 && axis.z == 0.0 )
	{
		return;
	}

	// 1 - dot(a,b), evaluated without cancellation at high gamma.
	r3Vec3d d = r3Sub3d( b, a );
	double scalar = beforeMassC * scaleA + afterMassC * scaleB + 0.5 * r3Dot3d( d, d );
	double axisLength = hypot( hypot( axis.x, axis.y ), axis.z );
	double invNorm = 1.0 / hypot( scalar, axisLength );
	r3Quat transport = { r3Vec3From3d( r3Scale3d( invNorm, axis ) ), (float)( scalar * invNorm ) };
	if ( ( state->flags & r3_fixedRotation ) != 0 )
	{
		double angle = 2.0 * atan2( axisLength, scalar );
		r3Vec3 rotation =
			r3ApplyAngularMotionLocks( state->flags, r3Vec3From3d( r3Scale3d( angle / axisLength, axis ) ) );
		transport = r3QuatFromExponentialMap( rotation );
	}

	state->deltaRotation = r3NormalizeQuat( r3MulQuat( transport, state->deltaRotation ) );
	state->angularVelocity =
		r3ApplyAngularMotionLocks( state->flags, r3RotateVector( transport, state->angularVelocity ) );
}

// Intrinsic spin is expressed in the canonical boost axes per unit proper time.
void r3DriftRestSpin( const r3BodySim* sim, r3BodyState* state, r3Vec3 spin, float properStep )
{
	r3Vec3 rotation = r3MulSV( properStep, spin );
	if ( r3LengthSquared( rotation ) == 0.0f )
	{
		return;
	}

	bool gyro =
		( sim->flags & r3_enableGyroscopicTorque ) != 0 && ( state->flags & r3_fixedRotation ) == 0;
	if ( gyro )
	{
		r3Quat pose = r3NormalizeQuat( r3MulQuat( state->deltaRotation, sim->transform.q ) );
		r3Vec3 localSpin = r3InvRotateVector( pose, spin );
		r3Vec3 midpoint = r3SolveGyroscopicStep( sim->inertia, localSpin, 0.5f * properStep );
		// The Cayley rotation pairs with Euler's implicit midpoint equation
		// and keeps the spatial angular momentum fixed during free drift.
		r3Vec3 halfStep = r3MulSV( 0.5f * properStep, r3RotateVector( pose, midpoint ) );
		r3Quat increment = r3NormalizeQuat( (r3Quat){ halfStep, 1.0f } );
		state->deltaRotation = r3NormalizeQuat( r3MulQuat( increment, state->deltaRotation ) );
		r3Vec3 endSpin = r3Sub( r3MulSV( 2.0f, midpoint ), localSpin );
		state->angularVelocity = r3RotateVector( r3MulQuat( increment, pose ), endSpin );
	}
	else
	{
		state->deltaRotation = r3NormalizeQuat(
			r3MulQuat( r3QuatFromExponentialMap( rotation ), state->deltaRotation ) );
	}
}

// Integrate lab momentum under applied forces, damping, and the speed cap.
void r3KickRelativisticBody( const r3World* world, const r3Body* body, r3BodySim* sim,
							 r3BodyState* state, float h, r3EnergyStepWork* budget )
{
	double speedOfLight = world->speedOfLight;
	double m = r3BodyMomentumMass( body, sim, speedOfLight );
	r3Vec3d force = r3ToVec3d( sim->force );
	if ( world->gravityModel == r3_gravityModelUniformForce )
	{
		force = r3Add3d( force,
						 r3Scale3d( m * (double)sim->gravityScale, r3ToVec3d( world->gravity ) ) );
	}

	force = r3ApplyLinearMotionLocks( state->flags, force );
	r3Vec4d beforeKick = sim->momentum;
	r3Vec3d p = r3Add3d( r3SpatialMomentum( sim->momentum ), r3Scale3d( (double)h, force ) );
	r3Vec3d kickedMomentum = p;
	double dampingFactor = 1.0 / ( 1.0 + (double)h * (double)sim->linearDamping );
	p = r3Scale3d( dampingFactor, p );
	r3Vec4d momentum = r3MomentumFromSpatial( p, m, speedOfLight );
	sim->momentum =
		r3ClampMomentum( momentum, m, speedOfLight, world->maxGamma, world->maxLinearSpeed );
	if ( budget != NULL )
	{
		r3Vec4d kicked = r3MomentumFromSpatial( kickedMomentum, m, speedOfLight );
		double c = speedOfLight;
		double work = r3EnergyChangeAtFixedMass( beforeKick, kicked, c );
		double damping = r3EnergyChangeAtFixedMass( momentum, kicked, c );
		double cap = r3EnergyChangeAtFixedMass( sim->momentum, momentum, c );
		budget->legacy.externalWork += work;
		budget->legacy.dampingLoss += damping;
		budget->legacy.speedCapLoss += cap;

		r3Quat pose = r3MulQuat( state->deltaRotation, sim->transform.q );
		double spin = r3MeasureBodySpin( body, sim, pose, state->angularVelocity, c );
		if ( spin != 0.0 )
		{
			r3Vec4d before = r3MomentumWithSpin( beforeKick, m * c, spin, c );
			r3Vec4d afterKick = r3MomentumWithSpin( kicked, m * c, spin, c );
			r3Vec4d afterDamping = r3MomentumWithSpin( momentum, m * c, spin, c );
			r3Vec4d afterCap = r3MomentumWithSpin( sim->momentum, m * c, spin, c );
			budget->externalWorkCorrection +=
				r3EnergyChangeAtFixedMass( before, afterKick, c ) - work;
			budget->dampingLossCorrection +=
				r3EnergyChangeAtFixedMass( afterDamping, afterKick, c ) - damping;
			budget->speedCapLossCorrection +=
				r3EnergyChangeAtFixedMass( afterCap, afterDamping, c ) - cap;
		}
	}
	if ( sim->momentum.x != p.x || sim->momentum.y != p.y || sim->momentum.z != p.z )
	{
		state->flags |= r3_isSpeedCapped;
	}
}

static r3RestFrameSample* r3GetSolverRestFrame( r3StepContext* context, int index )
{
	return context->impactDrifts != NULL ? &context->impactDrifts[index].restFrame
										 : &context->singleBodyFrame;
}

// Relaxation changes momentum after drift. Transport that change before
// beginning the next kick, or before publishing the final body pose.
static void r3TransportAfterRelaxation( r3StepContext* context, int index, const r3Body* body,
										r3BodySim* sim, r3BodyState* state )
{
	double c = context->world->speedOfLight;
	double massC = r3BodyMomentumMass( body, sim, c ) * c;
	r3RestFrameSample* frame = r3GetSolverRestFrame( context, index );
	if ( frame->restMomentum > 0.0 )
	{
		r3TransportRestFrame( state, frame->momentum, frame->restMomentum, sim->momentum, massC );
	}
	*frame = (r3RestFrameSample){ sim->momentum, massC };
}

static void r3IntegrateVelocitiesTask( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( integrate_velocity, "IntVel", r3_colorDeepPink, true );

	R3_VALIDATE( block.startIndex + block.count <= context->world->solverSets.data[r3_awakeSet].bodyStates.count );

	r3BodyState* states = context->states;
	r3BodySim* sims = context->sims;

	r3Vec3 gravity = context->world->gravity;
	float h = context->h;
	const r3World* world = context->world;
	bool isSpecialRelativity = world->relativityMode == r3_relativitySpecial;
	double speedOfLight = world->speedOfLight;
	bool isGravityOff = world->gravityModel == r3_gravityModelOff;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		r3BodySim* sim = sims + i;
		r3BodyState* state = states + i;

		r3Vec3 v = state->linearVelocity;
		r3Vec3 w = state->angularVelocity;

		// Damping math
		// Differential equation: dv/dt + c * v = 0
		// Solution: v(t) = v0 * exp(-c * t)
		// Time step: v(t + dt) = v0 * exp(-c * (t + dt)) = v0 * exp(-c * t) * exp(-c * dt) = v(t) * exp(-c * dt)
		// v2 = exp(-c * dt) * v1
		// Pade approximation:
		// v2 = v1 * 1 / (1 + c * dt)
		float linearDamping = 1.0f / ( 1.0f + h * sim->linearDamping );
		float angularDamping = 1.0f / ( 1.0f + h * sim->angularDamping );

		if ( isSpecialRelativity )
		{
			const r3Body* body = world->bodies.data + sim->bodyId;
			r3SyncRelativisticSolverVelocity( world, body, sim, state );

			if ( body->type == r3_dynamicBody && body->mass > 0.0f )
			{
				r3TransportAfterRelaxation( context, i, body, sim, state );
				r3KickRelativisticBody( world, body, sim, state, h,
										context->energyBudgets != NULL ? context->energyBudgets + i
																	   : NULL );
			}
			else if ( body->type == r3_kinematicBody && sim->linearDamping != 0.0f )
			{
				double damping = 1.0 / ( 1.0 + (double)h * sim->linearDamping );
				r3Vec3d p = r3Scale3d( damping, r3SpatialMomentum( sim->momentum ) );
				double mass = r3BodyMomentumMass( body, sim, speedOfLight );
				sim->momentum = r3MomentumFromSpatial( p, mass, speedOfLight );
			}

			state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, speedOfLight );
			if ( body->type == r3_dynamicBody )
			{
				double mass = r3BodyMomentumMass( body, sim, speedOfLight );
				float properStep =
					(float)( h / r3GammaFromMomentum( sim->momentum, mass, speedOfLight ) );
				r3Vec3 beforeSpin = r3ApplyAngularMotionLocks( state->flags, state->angularVelocity );
				w = beforeSpin;
				r3Quat pose = r3MulQuat( state->deltaRotation, sim->transform.q );
				r3Vec3 torque = r3ApplyAngularMotionLocks( state->flags, sim->torque );
				if ( torque.x != 0.0f || torque.y != 0.0f || torque.z != 0.0f )
				{
					r3Matrix3 invInertia = r3RotateInertia( pose, sim->invInertiaLocal );
					w = r3MulAdd( w, properStep, r3MulMV( invInertia, torque ) );
					w = r3ApplyAngularMotionLocks( state->flags, w );
				}
				r3Vec3 damped = r3MulSV( 1.0f / ( 1.0f + properStep * sim->angularDamping ), w );
				if ( context->energyBudgets != NULL && body->mass > 0.0f &&
					 ( sim->angularDamping != 0.0f || r3LengthSquared( torque ) != 0.0f ) )
				{
					double c = speedOfLight;
					double before = r3MeasureBodySpin( body, sim, pose, beforeSpin, c );
					double kicked = r3MeasureBodySpin( body, sim, pose, w, c );
					double after = r3MeasureBodySpin( body, sim, pose, damped, c );
					r3EnergyStepWork* budget = context->energyBudgets + i;
					budget->externalWorkCorrection +=
						r3EnergyChangeFromSpin( sim->momentum, mass * c, before, kicked, c );
					budget->dampingLossCorrection +=
						r3EnergyChangeFromSpin( sim->momentum, mass * c, after, kicked, c );
				}
				state->angularVelocity = damped;
			}
			else
			{
				state->angularVelocity = r3MulSV( angularDamping, r3ApplyAngularMotionLocks( state->flags, w ) );
			}
			continue;
		}
		else
		{
			// Gravity scale will be zero for kinematic bodies
			float gravityScale = ( sim->invMass > 0.0f && !isGravityOff ) ? sim->gravityScale : 0.0f;

			r3Vec3 linearVelocityDelta = r3Blend2( h * sim->invMass, sim->force, h * gravityScale, gravity );
			v = r3MulAdd( linearVelocityDelta, linearDamping, v );
		}

		r3Vec3 angularVelocityDelta = r3MulSV( h, r3MulMV( sim->invInertiaWorld, sim->torque ) );
		w = r3MulAdd( angularVelocityDelta, angularDamping, w );

		if ( sim->flags & r3_enableGyroscopicTorque )
		{
			r3Quat q = r3MulQuat( state->deltaRotation, sim->transform.q );
			r3Vec3 localSpin = r3InvRotateVector( q, w );
			w = r3RotateVector( q, r3SolveGyroscopicStep( sim->inertia, localSpin, h ) );
		}

		state->linearVelocity = v;
		state->angularVelocity = w;
	}

	r3TracyCZoneEnd( integrate_velocity );
}

static void r3IntegratePositionsTask( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( integrate_positions, "IntPos", r3_colorDarkSeaGreen, true );

	R3_VALIDATE( block.startIndex + block.count <= context->world->solverSets.data[r3_awakeSet].bodyStates.count );

	r3BodyState* states = context->states;
	r3BodySim* sims = context->sims;
	float h = context->h;
	float maxLinearSpeed = context->maxLinearVelocity;
	float maxAngularSpeed = R3_MAX_ROTATION * context->inv_dt;
	float maxLinearSpeedSquared = maxLinearSpeed * maxLinearSpeed;
	float maxAngularSpeedSquared = maxAngularSpeed * maxAngularSpeed;

	const r3World* world = context->world;
	bool isSpecialRelativity = world->relativityMode == r3_relativitySpecial;
	double properTimeStep = (double)context->dt / context->subStepCount;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		r3BodyState* state = states + i;
		r3BodySim* sim = sims + i;

		r3Vec3 v = state->linearVelocity;
		r3Vec3 w = state->angularVelocity;

		// Motion locks - these can be viewed as a constraint that come last
		w = r3ApplyAngularMotionLocks( state->flags, w );
		double spinTime = h;
		bool useRestSpin = false;

		if ( isSpecialRelativity )
		{
			const r3Body* body = world->bodies.data + sim->bodyId;
			useRestSpin = body->type == r3_dynamicBody;
			if ( context->impactDrifts == NULL || !context->impactDrifts[i].integrated )
			{
				r3SyncRelativisticSolverVelocity( world, body, sim, state );
				double c = world->speedOfLight;
				double mass = r3BodyMomentumMass( body, sim, c );
				if ( context->impactDrifts == NULL && useRestSpin && body->mass > 0.0f )
				{
					r3TransportRestFrame( state, context->singleBodyFrame.momentum,
										  context->singleBodyFrame.restMomentum, sim->momentum,
										  mass * c );
					w = r3ApplyAngularMotionLocks( state->flags, state->angularVelocity );
				}
				double gamma = r3GammaFromMomentum( sim->momentum, mass, c );
				double elapsed = properTimeStep / gamma;
				sim->properTime += elapsed;
				if ( useRestSpin )
				{
					spinTime = elapsed;
				}

				r3Vec3d velocity = r3VelocityFromMomentum( sim->momentum, world->speedOfLight );
				state->deltaPosition =
					r3Add( state->deltaPosition, r3Vec3From3d( r3Scale3d( (double)h, velocity ) ) );
			}
			else
			{
				double elapsed = context->impactDrifts[i].elapsedProperTime;
				sim->properTime += elapsed;
				if ( useRestSpin )
				{
					const r3ImpactDrift* drift = context->impactDrifts + i;
					spinTime = drift->blockedForContact && drift->constrained
								   ? 0.0
								   : elapsed - drift->spinDriftTime;
				}
			}
			if ( useRestSpin && body->mass > 0.0f )
			{
				double c = world->speedOfLight;
				*r3GetSolverRestFrame( context, i ) =
					(r3RestFrameSample){ sim->momentum, r3BodyMomentumMass( body, sim, c ) * c };
			}
		}
		else
		{
			v.x = ( state->flags & r3_lockLinearX ) ? 0.0f : v.x;
			v.y = ( state->flags & r3_lockLinearY ) ? 0.0f : v.y;
			v.z = ( state->flags & r3_lockLinearZ ) ? 0.0f : v.z;
			if ( r3Dot( v, v ) > maxLinearSpeedSquared )
			{
				float ratio = maxLinearSpeed / r3Length( v );
				v = r3MulSV( ratio, v );
				state->flags |= r3_isSpeedCapped;
			}

			state->linearVelocity = v;
			state->deltaPosition = r3MulAdd( state->deltaPosition, h, v );
		}

		// The existing cap limits the intrinsic angular displacement per lab step.
		float spinRateScale = useRestSpin ? (float)( spinTime / properTimeStep ) : 1.0f;
		if ( r3Dot( w, w ) * spinRateScale * spinRateScale > maxAngularSpeedSquared &&
			 ( state->flags & r3_allowFastRotation ) == 0 )
		{
			float ratio = maxAngularSpeed / ( spinRateScale * r3Length( w ) );
			w = r3MulSV( ratio, w );
			state->flags |= r3_isSpeedCapped;
		}

		state->angularVelocity = w;
		if ( useRestSpin )
		{
			r3DriftRestSpin( sim, state, w, (float)spinTime );
		}
		else
		{
			state->deltaRotation = r3IntegrateRotation( state->deltaRotation, r3MulSV( h, w ) );
		}
	}

	r3TracyCZoneEnd( integrate_positions );
}

static void r3PrepareJointsTask( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( prepare_joints, "PrepJoints", r3_colorOldLace, true );

	r3JointPrepareSpan* spans = context->jointPrepareSpans;

	int index = block.startIndex;
	int endIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= index )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( index < endIndex )
	{
		int colorStart = spans[colorIndex].start;
		int colorEndIndex = r3MinInt( spans[colorIndex + 1].start, endIndex );
		r3JointSim* joints = spans[colorIndex].joints;

		// Loop over color
		for ( ; index < colorEndIndex; ++index )
		{
			R3_ASSERT( 0 <= index - colorStart && index - colorStart < spans[colorIndex].count );
			r3JointSim* joint = joints + ( index - colorStart );
			r3PrepareJoint( joint, context );
		}

		// Advance to next color
		colorIndex += 1;
	}

	r3TracyCZoneEnd( prepare_joints );
}

static void r3WarmStartJointsTask( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( warm_joints, "WarmJoints", r3_colorGold, true );

	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3JointSim* joints = color->jointSims.data;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		r3JointSim* joint = joints + i;
		r3WarmStartJoint( joint, context );
	}

	r3TracyCZoneEnd( warm_joints );
}

static void r3SolveJointsTask( r3SolverBlock block, r3StepContext* context, bool useBias, int workerIndex )
{
	r3TracyCZoneNC( solve_joints, "SolveJoints", r3_colorLemonChiffon, true );

	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3JointSim* joints = color->jointSims.data;

	R3_ASSERT( 0 <= block.startIndex && block.startIndex + block.count <= color->jointSims.count );

	r3BitSet* jointStateBitSet = &context->world->taskContexts.data[workerIndex].jointStateBitSet;

	for ( int i = block.startIndex; i < block.startIndex + block.count; ++i )
	{
		r3JointSim* joint = joints + i;
		r3SolveGraphJoint( joint, context, useBias );

		if ( r3JointSolverAuthorized( joint, context->world->relativityMode ) && useBias &&
			 ( joint->forceThreshold < FLT_MAX || joint->torqueThreshold < FLT_MAX ) &&
			 r3GetBit( jointStateBitSet, joint->jointId ) == false )
		{
			float force, torque;
			r3GetJointReaction( context->world, joint, context->inv_h, &force, &torque );

			// Check thresholds. A zero threshold means all awake joints get reported.
			if ( force >= joint->forceThreshold || torque >= joint->torqueThreshold )
			{
				// Flag this joint for processing.
				r3SetBit( jointStateBitSet, joint->jointId );
			}
		}
	}

	r3TracyCZoneEnd( solve_joints );
}

#define B2_MAX_CONTINUOUS_SENSOR_HITS 8

typedef struct r3ContinuousContext
{
	r3World* world;
	r3BodySim* fastBodySim;
	r3Shape* fastShape;
	r3Vec3 centroid1, centroid2;
	r3Sweep sweep;
	// World base for re-centering sweeps. Keeps TOI in float precision far from the origin.
	r3Pos base;
	float fraction;
	float solidFraction;
	const r3Shape* solidMovingShape;
	bool allowSolidResponse;
	bool ignoreSensors;
	bool useRelativisticDrift;
	float rotatingRadius;
	r3StaticFlight staticFlight;
	r3StaticImpact staticImpact;
	r3SensorHit sensorHits[B2_MAX_CONTINUOUS_SENSOR_HITS];
	float sensorFractions[B2_MAX_CONTINUOUS_SENSOR_HITS];
	int sensorCount;

	int distanceIterations;
	int pushBackIterations;
	int rootIterations;
} r3ContinuousContext;

static r3TOIOutput r3ContractedTimeOfImpact( r3ContinuousContext* context, const r3Shape* shape,
											 const r3Body* body, const r3BodySim* sim,
											 const r3Sweep* sweepA, const r3Body* movingBody,
											 bool rotateMoving,
											 int* triangleIndex, int* childIndex,
											 double* impactTime )
{
	const r3Sweep* sweepB = &context->sweep;
	r3LabConvex moving = r3MakeLabConvex( context->world, movingBody, context->fastBodySim,
										  context->fastShape, sweepB->q1 );
	r3Vec3d centerA = r3ToVec3d( sweepA->c1 );
	r3Vec3d start = r3Sub3d( r3ToVec3d( sweepB->c1 ), centerA );
	r3Vec3d translationA = r3Sub3d( r3ToVec3d( sweepA->c2 ), centerA );
	r3Vec3d translationB = r3Sub3d( r3ToVec3d( sweepB->c2 ), r3ToVec3d( sweepB->c1 ) );
	r3Vec3d relative = r3Sub3d( translationB, translationA );
	double horizon = context->fraction;
	if ( context->ignoreSensors )
	{
		centerA = (r3Vec3d){ (double)sim->center.x - context->base.x,
							 (double)sim->center.y - context->base.y,
							 (double)sim->center.z - context->base.z };
		start = r3Sub3d( context->staticFlight.start, centerA );
		relative = context->staticFlight.velocity;
		horizon = context->staticImpact.time;
	}
	r3LabConvexCast hit;
	r3LabSweepRotation rotation = { sweepB->q1, sweepB->q2, context->rotatingRadius };
	if ( r3IsConvex( shape->type ) )
	{
		r3LabConvex target = r3MakeLabConvex( context->world, body, sim, shape, sweepA->q1 );
		if ( shape->sensorIndex != R3_NULL_INDEX &&
			 r3OverlapLabConvexPair( &target, &moving, start ) )
		{
			return (r3TOIOutput){ .fraction = 0.0f };
		}
		if ( rotateMoving )
		{
			hit = r3SweepRotatingLabConvex( moving, &target, rotation, r3Scale3d( -1.0, start ),
											 r3Scale3d( -1.0, relative ), horizon );
			hit.normal = r3Scale3d( -1.0, hit.normal );
			hit.point = r3Add3d( hit.point, r3Add3d( start, r3Scale3d( hit.time, relative ) ) );
		}
		else
		{
			hit = r3SweepLabConvexPairAfterKick( &target, &moving, start, relative, horizon, NULL,
												 context->staticFlight.beforeKick );
		}
	}
	else
	{
		r3Vec3d centerOffset = r3ToVec3d( r3RotateVector( sweepA->q1, sweepA->localCenter ) );
		r3LabSurfaceCast result = r3SweepLabSurface(
			shape, sweepA->q1, &moving, r3Add3d( start, centerOffset ), relative,
			context->fastShape->localCentroid, horizon, shape->sensorIndex != R3_NULL_INDEX,
			context->staticFlight.beforeKick, rotateMoving ? &rotation : NULL );
		hit = result.cast;
		hit.point = r3Sub3d( hit.point, centerOffset );
		*triangleIndex = result.triangleIndex;
		*childIndex = result.childIndex;
	}
	if ( !hit.hit )
	{
		return (r3TOIOutput){ .fraction = FLT_MAX };
	}
	*impactTime = hit.time;
	centerA = r3Add3d( centerA, r3Scale3d( hit.time, translationA ) );
	return (r3TOIOutput){ .fraction = (float)hit.time,
						  .normal = r3Vec3From3d( hit.normal ),
						  .point = r3Vec3From3d( r3Add3d( centerA, hit.point ) ) };
}

// This is called from r3DynamicTree_Query for continuous collision
static bool r3ContinuousQueryCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	r3ContinuousContext* continuousContext = context;

	r3Shape* fastShape = continuousContext->fastShape;
	r3BodySim* fastBodySim = continuousContext->fastBodySim;

	R3_ASSERT( fastShape->sensorIndex == R3_NULL_INDEX );

	// Skip same shape
	if ( shapeId == fastShape->id )
	{
		return true;
	}

	r3World* world = continuousContext->world;
	r3Shape* shape = r3Array_Get( world->shapes, shapeId );

	// Skip same body
	if ( shape->bodyId == fastShape->bodyId )
	{
		return true;
	}

	// Skip sensors unless both shapes want sensor events
	bool isSensor = shape->sensorIndex != R3_NULL_INDEX;
	if ( isSensor &&
		 ( continuousContext->ignoreSensors || ( shape->flags & r3_enableSensorEvents ) == 0 ||
		   ( fastShape->flags & r3_enableSensorEvents ) == 0 ) )
	{
		return true;
	}

	// Skip filtered shapes
	bool canCollide = r3ShouldShapesCollide( fastShape->filter, shape->filter );
	if ( canCollide == false )
	{
		return true;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	bool nativeSolidSweep = !isSensor && continuousContext->useRelativisticDrift &&
							( body->type == r3_staticBody || r3KinematicWallSupportsSweep( world, fastShape, shape ) );
	bool rotateMoving = nativeSolidSweep && continuousContext->rotatingRadius > 0.0f;
	if ( nativeSolidSweep && !rotateMoving )
	{
		return true;
	}

	// Bullet targets may be updated by another worker in this pass.
	if ( body->flags & r3_isBullet )
	{
		return true;
	}

	r3BodySim* bodySim = r3GetBodySim( world, body );
	R3_ASSERT( body->type != r3_dynamicBody || ( fastBodySim->flags & r3_isBullet ) );

	if ( !isSensor && r3GetRelativisticImpactRestitution( world, fastShape, fastBodySim, shape,
														  bodySim ) != r3_impactUnsupported )
	{
		return true;
	}

	// Skip filtered bodies
	r3Body* fastBody = r3Array_Get( world->bodies, fastBodySim->bodyId );
	canCollide = r3ShouldBodiesCollide( world, fastBody, body );
	if ( canCollide == false )
	{
		return true;
	}

	// Custom user filtering
	if ( ( shape->flags & r3_enableCustomFiltering ) != 0 || ( fastShape->flags & r3_enableCustomFiltering ) != 0 )
	{
		r3CustomFilterFcn* customFilterFcn = world->customFilterFcn;
		if ( customFilterFcn != NULL )
		{
			r3ShapeId idA = { shape->id + 1, world->worldId, shape->generation };
			r3ShapeId idB = { fastShape->id + 1, world->worldId, fastShape->generation };
			canCollide = customFilterFcn( idA, idB, world->customFilterContext );
			if ( canCollide == false )
			{
				return true;
			}
		}
	}

	// todo does having a sweep on shapeA help with bullets?
	r3Sweep sweepA = r3MakeRelativeSweep( bodySim, continuousContext->base );

	bool useContractedSweep =
		world->relativityMode == r3_relativitySpecial && r3IsConvex( fastShape->type ) &&
		( body->type == r3_staticBody ||
		  ( ( body->type == r3_kinematicBody || isSensor ) && r3IsConvex( shape->type ) ) );
	int triangleIndex = R3_NULL_INDEX;
	int childIndex = R3_NULL_INDEX;
	double impactTime = DBL_MAX;
	r3TOIOutput output =
		useContractedSweep
			? r3ContractedTimeOfImpact( continuousContext, shape, body, bodySim, &sweepA, fastBody,
											rotateMoving, &triangleIndex, &childIndex, &impactTime )
			: r3ShapeTimeOfImpact( shape, fastShape, &sweepA, &continuousContext->sweep,
								   continuousContext->fraction );
	if ( isSensor )
	{
		if ( world->relativityMode == r3_relativitySpecial && output.fraction == 0.0f )
		{
			const r3Sensor* sensor = world->sensors.data + shape->sensorIndex;
			r3Visitor visitor = { fastShape->id, fastShape->generation };
			if ( r3SensorPreviouslyOverlapped( sensor, visitor ) )
			{
				return true;
			}
		}
		// Only accept a sensor hit that is sooner than the current solid hit.
		if ( output.fraction <= continuousContext->fraction && continuousContext->sensorCount < B2_MAX_CONTINUOUS_SENSOR_HITS )
		{
			int index = continuousContext->sensorCount;

			// The hit shape is a sensor
			r3SensorHit sensorHit = {
				.sensorId = shape->id,
				.visitorId = fastShape->id,
			};

			continuousContext->sensorHits[index] = sensorHit;
			continuousContext->sensorFractions[index] = output.fraction;
			continuousContext->sensorCount += 1;
		}
	}
	else if ( continuousContext->ignoreSensors
				  ? impactTime <= continuousContext->staticImpact.time &&
						( continuousContext->staticImpact.shape == NULL ||
						  impactTime < continuousContext->staticImpact.time )
				  : 0.0f < output.fraction && output.fraction < continuousContext->solidFraction )
	{
		bool didHit = true;

		if ( world->preSolveFcn != NULL &&
			 ( ( shape->flags | fastShape->flags ) & r3_enablePreSolveEvents ) != 0 )
		{
			r3ShapeId shapeIdA = { shape->id + 1, world->worldId, shape->generation };
			r3ShapeId shapeIdB = { fastShape->id + 1, world->worldId, fastShape->generation };
			r3Pos point = r3OffsetPos( continuousContext->base, output.point );
			didHit = world->preSolveFcn( shapeIdA, shapeIdB, point, output.normal, world->preSolveContext );
		}

		if ( didHit )
		{
			continuousContext->solidFraction = output.fraction;
			continuousContext->solidMovingShape = fastShape;
			if ( continuousContext->allowSolidResponse )
			{
				continuousContext->fraction = output.fraction;
			}
			continuousContext->staticImpact = (r3StaticImpact){
				shape, output.point, output.normal, impactTime, triangleIndex, childIndex };
			continuousContext->distanceIterations = r3MaxInt( continuousContext->distanceIterations, output.distanceIterations );
			continuousContext->pushBackIterations = r3MaxInt( continuousContext->pushBackIterations, output.pushBackIterations );
			continuousContext->rootIterations = r3MaxInt( continuousContext->rootIterations, output.rootIterations );
		}
	}

	// Continue query
	return true;
}

r3StaticImpact r3SweepImpactAgainstStatics( r3World* world, r3BodySim* sim, int shapeId,
											r3StaticFlight flight )
{
	r3DynamicTree* tree = world->broadPhase.trees + r3_staticBody;
	if ( tree->proxyCount == 0 )
	{
		return (r3StaticImpact){ 0 };
	}

	r3Vec3d end = r3Add3d( flight.start, r3Scale3d( flight.horizon, flight.velocity ) );
	r3Shape* shape = world->shapes.data + shapeId;
	r3ContinuousContext context = {
		.world = world,
		.fastBodySim = sim,
		.fastShape = shape,
		.base = sim->center,
		.fraction = 1.0f,
		.staticImpact = { .time = flight.horizon },
		.ignoreSensors = true,
		.staticFlight = flight,
		.sweep =
			{
				.c1 = r3Vec3From3d( flight.start ),
				.c2 = r3Vec3From3d( end ),
				.q1 = flight.rotation,
				.q2 = flight.rotation,
				.localCenter = sim->localCenter,
			},
	};
	r3Vec3 offset = r3RotateVector( flight.rotation, sim->localCenter );
	r3Transform xf1 = { r3Sub( context.sweep.c1, offset ), flight.rotation };
	r3Transform xf2 = { r3Sub( context.sweep.c2, offset ), flight.rotation };
	r3AABB localBounds =
		r3AABB_Union( r3ComputeShapeAABB( shape, xf1 ), r3ComputeShapeAABB( shape, xf2 ) );
	if ( world->contractShapes )
	{
		const r3Body* body = world->bodies.data + sim->bodyId;
		r3LabConvex convex = r3MakeLabConvex( world, body, sim, shape, flight.rotation );
		r3AABB startBounds = r3ComputeLabConvexAABB( &convex, r3ToPos( context.sweep.c1 ) );
		r3AABB endBounds = r3ComputeLabConvexAABB( &convex, r3ToPos( context.sweep.c2 ) );
		localBounds = r3AABB_Union( localBounds, r3AABB_Union( startBounds, endBounds ) );
	}
	r3AABB bounds = r3OffsetAABB( localBounds, context.base );
	bool groupOverride = shape->filter.groupIndex > 0;
	uint64_t mask = groupOverride ? 0 : R3_DEFAULT_MASK_BITS;
	r3DynamicTree_Query( tree, bounds, mask, groupOverride, r3ContinuousQueryCallback, &context );
	return context.staticImpact;
}

static bool r3IsShapeFast( const r3Shape* shape, r3Vec3 centroid1, r3Vec3 centroid2, float rotationChord, float safetyFactor )
{
	float radius;
	switch ( shape->type )
	{
		case r3_sphereShape:
			radius = shape->sphere.radius;
			break;

		case r3_capsuleShape:
			radius = 0.5f * r3Distance( shape->capsule.center1, shape->capsule.center2 ) + shape->capsule.radius;
			break;

		case r3_hullShape:
		{
			r3Vec3 farthestPoint = r3FarthestPointOnAABB( shape->hull->aabb, shape->localCentroid );
			radius = r3Distance( farthestPoint, shape->localCentroid );
		}
		break;

		default:
			return true;
	}

	float minExtent = r3ComputeShapeMinExtent( shape, shape->localCentroid );
	float maxMotion = r3Distance( centroid1, centroid2 ) + rotationChord * radius;
	return maxMotion > safetyFactor * minExtent;
}

static void r3SolveContinuous( r3StepContext* stepContext, int bodySimIndex,
							   r3TaskContext* taskContext, bool queryKinematics )
{
	r3TracyCZoneNC( ccd, "CCD", r3_colorDarkGoldenRod, true );

	r3World* world = stepContext->world;
	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	r3BodySim* fastBodySim = r3Array_Get( awakeSet->bodySims, bodySimIndex );
	R3_VALIDATE( fastBodySim->flags & r3_isFast );

	// Re-center the sweep on the fast body so the TOI and the swept query stay in float precision
	r3Pos base = fastBodySim->center0;

	r3Sweep sweep = r3MakeRelativeSweep( fastBodySim, base );

	r3Transform xf1;
	xf1.q = sweep.q1;
	xf1.p = r3Sub( sweep.c1, r3RotateVector( sweep.q1, sweep.localCenter ) );

	r3Transform xf2;
	xf2.q = sweep.q2;
	xf2.p = r3Sub( sweep.c2, r3RotateVector( sweep.q2, sweep.localCenter ) );

	r3DynamicTree* staticTree = world->broadPhase.trees + r3_staticBody;
	r3DynamicTree* kinematicTree = world->broadPhase.trees + r3_kinematicBody;
	r3DynamicTree* dynamicTree = world->broadPhase.trees + r3_dynamicBody;
	r3Body* fastBody = r3Array_Get( world->bodies, fastBodySim->bodyId );

	r3ContinuousContext context = { 0 };
	context.world = world;
	context.sweep = sweep;
	context.base = base;
	context.fastBodySim = fastBodySim;
	context.fraction = 1.0f;
	context.solidFraction = 1.0f;
	context.allowSolidResponse =
		r3AllowsClassicalResponse( world->relativityMode, world->relativityFallbackPolicy );
	context.useRelativisticDrift =
		stepContext->impactDrifts != NULL && stepContext->impactDrifts[bodySimIndex].shape != NULL;

	bool isBullet = ( fastBodySim->flags & r3_isBullet ) != 0;
	float safetyFactor = fastBody->safetyFactor;
	r3Contraction contraction = r3GetBodyContraction( world, fastBody, fastBodySim );
	float contractedSafetyFactor = (float)( contraction.inverseGamma * safetyFactor );
	float rotationChord = 2.0f * r3Length( r3InvMulQuat( sweep.q1, sweep.q2 ).v );

	int shapeId = fastBody->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* fastShape = r3Array_Get( world->shapes, shapeId );
		shapeId = fastShape->nextShapeId;

		context.fastShape = fastShape;
		context.centroid1 = r3TransformPoint( xf1, fastShape->localCentroid );
		context.centroid2 = r3TransformPoint( xf2, fastShape->localCentroid );

		r3AABB box1 = fastShape->aabb;
		// xf2 is relative to the base, so translate the box back to world space, rounding outward
		r3AABB box2 = r3OffsetAABB( r3ComputeShapeAABB( fastShape, xf2 ), base );

		// Store this to avoid double computation in the case there is no impact event
		fastShape->aabb = box2;

		// No continuous collision for meshes
		if ( fastShape->type == r3_meshShape || fastShape->type == r3_heightShape )
		{
			continue;
		}

		// No continuous collision for sensors
		if ( fastShape->sensorIndex != R3_NULL_INDEX )
		{
			continue;
		}

		if ( isBullet == false )
		{
			bool isShapeFast = r3IsShapeFast( fastShape, context.centroid1, context.centroid2,
											  rotationChord, contractedSafetyFactor );
			if ( isShapeFast == false )
			{
				continue;
			}
		}

		r3AABB sweptBox = r3AABB_Union( box1, box2 );
		context.rotatingRadius = 0.0f;
		if ( context.useRelativisticDrift && ( fastBodySim->flags & r3_hadTimeOfImpact ) == 0 && rotationChord > 0.0f &&
			 r3IsConvex( fastShape->type ) )
		{
			// Native SR drift sweeps hold the rotation fixed. When a shape's
			// features travel under rotation, test the contracted angular path.
			r3ShapeExtent extent = r3ComputeShapeExtent( fastShape, sweep.localCenter );
			float radius = r3Length( extent.maxExtent );
			float rotatingRadius = fastShape->type == r3_sphereShape
									   ? r3Distance( fastShape->sphere.center, sweep.localCenter )
									   : radius;
			if ( rotationChord * rotatingRadius > R3_LINEAR_SLOP )
			{
				context.rotatingRadius = radius;
				r3AABB centers = { r3Min( sweep.c1, sweep.c2 ), r3Max( sweep.c1, sweep.c2 ) };
				sweptBox = r3AABB_Union( sweptBox, r3OffsetAABB( r3AABB_Inflate( centers, radius ), base ) );
			}
		}
		if ( contraction.inverseGamma != 1.0 && r3IsConvex( fastShape->type ) )
		{
			r3LabConvex convex =
				r3MakeLabConvex( world, fastBody, fastBodySim, fastShape, sweep.q1 );
			r3AABB startBounds = r3ComputeLabConvexAABB( &convex, r3OffsetPos( base, sweep.c1 ) );
			r3AABB endBounds = r3ComputeLabConvexAABB( &convex, r3OffsetPos( base, sweep.c2 ) );
			sweptBox = r3AABB_Union( sweptBox, r3AABB_Union( startBounds, endBounds ) );
		}
		bool groupOverride = fastShape->filter.groupIndex > 0;
		uint64_t mask = groupOverride ? 0 : R3_DEFAULT_MASK_BITS;
		r3DynamicTree_Query( staticTree, sweptBox, mask, groupOverride, r3ContinuousQueryCallback,
							 &context );

		if ( queryKinematics )
		{
			r3DynamicTree_Query( kinematicTree, sweptBox, mask, groupOverride,
								 r3ContinuousQueryCallback, &context );
		}
		if ( isBullet )
		{
			r3DynamicTree_Query( dynamicTree, sweptBox, mask, groupOverride,
								 r3ContinuousQueryCallback, &context );
		}
	}

	if ( world->relativityMode == r3_relativitySpecial && context.solidMovingShape != NULL )
	{
		r3ReportShapeFallback( &taskContext->continuousFallback, world->worldId,
							   context.solidMovingShape, context.staticImpact.shape,
							   !context.allowSolidResponse );
	}

	const float speculativeScalar = R3_SPECULATIVE_DISTANCE;

	if ( context.allowSolidResponse && context.fraction < 1.0f )
	{
		// Handle time of impact event. The sweep is relative to the base, so re-add the base
		// to return the advanced pose to world space.
		r3Quat q = r3NLerp( sweep.q1, sweep.q2, context.fraction );
		r3Vec3 c = r3Lerp( sweep.c1, sweep.c2, context.fraction );
		r3Vec3 origin = r3Sub( c, r3RotateVector( q, sweep.localCenter ) );

		// Advance body
		r3WorldTransform transform = { r3OffsetPos( base, origin ), q };
		r3Pos center = r3OffsetPos( base, c );
		fastBodySim->transform = transform;
		fastBodySim->center = center;
		fastBodySim->rotation0 = q;
		fastBodySim->center0 = center;
		fastBodySim->flags |= r3_hadTimeOfImpact;

		// Timeloss means there is a lost gravity contribution. Other forces and torques are ignored for now.
		r3BodyState* fastBodyState = r3Array_Get( awakeSet->bodyStates, bodySimIndex );
		r3Vec3 v = fastBodyState->linearVelocity;
		float timeLoss = ( 1.0f - context.fraction ) * stepContext->dt;
		r3Vec3 dv = r3MulSV( -timeLoss * fastBodySim->gravityScale, world->gravity );
		dv.x = ( fastBodyState->flags & r3_lockLinearX ) ? 0.0f : dv.x;
		dv.y = ( fastBodyState->flags & r3_lockLinearY ) ? 0.0f : dv.y;
		dv.z = ( fastBodyState->flags & r3_lockLinearZ ) ? 0.0f : dv.z;
		if ( world->relativityMode == r3_relativityOff ||
			 world->gravityModel == r3_gravityModelUniformForce )
		{
			fastBodyState->linearVelocity = r3Add( v, dv );
		}
		if ( world->relativityMode == r3_relativitySpecial )
		{
			r3SyncRelativisticSolverVelocity( world, fastBody, fastBodySim, fastBodyState );
		}

		// The move event was written before CCD, so correct it with the impact pose
		r3BodyMoveEvent* event = r3Array_Get( world->bodyMoveEvents, bodySimIndex );
		event->transform = fastBodySim->transform;

		// Prepare AABBs for broad-phase.
		// Even though a body is fast, it may not move much. So the AABB may not need enlargement.

		shapeId = fastBody->headShapeId;
		while ( shapeId != R3_NULL_INDEX )
		{
			r3Shape* shape = r3Array_Get( world->shapes, shapeId );

			// Must recompute aabb at the interpolated transform
			r3AABB aabb = r3ComputeFatShapeAABB( shape, transform, speculativeScalar );
			shape->aabb = aabb;
			aabb = r3ExpandShapeQueryBounds( world, fastBody, fastBodySim, shape, aabb );

			r3AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
			if ( r3AABB_Contains( *shapeFatAABB, aabb ) == false )
			{
				*shapeFatAABB = r3AABB_Inflate( aabb, shape->aabbMargin );

				// Regular bodies mark the hierarchy as moved using atomic operations.
				// Bullets are handled separately at a later stage.
				if ( isBullet == false )
				{
					r3BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, *shapeFatAABB );
				}
				else
				{
					fastBodySim->flags |= r3_enlargeBulletBounds;
				}
			}

			shapeId = shape->nextShapeId;
		}
	}
	else
	{
		// No time of impact event

		// Advance body
		fastBodySim->rotation0 = fastBodySim->transform.q;
		fastBodySim->center0 = fastBodySim->center;

		// Prepare AABBs for broad-phase
		shapeId = fastBody->headShapeId;
		while ( shapeId != R3_NULL_INDEX )
		{
			r3Shape* shape = r3Array_Get( world->shapes, shapeId );

			// shape->aabb is still valid from above

			r3AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
			r3AABB bounds =
				r3ExpandShapeQueryBounds( world, fastBody, fastBodySim, shape, shape->aabb );
			if ( r3AABB_Contains( *shapeFatAABB, bounds ) == false )
			{
				*shapeFatAABB = r3AABB_Inflate( bounds, shape->aabbMargin );

				if ( isBullet == false )
				{
					r3BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, *shapeFatAABB );
				}
				else
				{
					fastBodySim->flags |= r3_enlargeBulletBounds;
				}
			}

			shapeId = shape->nextShapeId;
		}
	}

	// Push sensor hits on the the task context for serial processing.
	for ( int i = 0; i < context.sensorCount; ++i )
	{
		// Skip any sensor hits that occurred after a solid hit
		if ( context.sensorFractions[i] < context.fraction )
		{
			r3Array_Push( taskContext->sensorHits, context.sensorHits[i] );
		}
	}

	taskContext->distanceIterations = r3MaxInt( taskContext->distanceIterations, context.distanceIterations );
	taskContext->pushBackIterations = r3MaxInt( taskContext->pushBackIterations, context.pushBackIterations );
	taskContext->rootIterations = r3MaxInt( taskContext->rootIterations, context.rootIterations );

	r3TracyCZoneEnd( ccd );
}

static bool r3NeedsKinematicCcdPass( const r3World* world )
{
	return world->relativityMode == r3_relativitySpecial && world->enableContinuous &&
		   world->broadPhase.trees[r3_kinematicBody].proxyCount > 0;
}

// Implements r3ParallelForCallback
static void r3FinalizeBodiesTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( finalize_bodies, "Finalize", r3_colorMediumSeaGreen, true );

	r3StepContext* stepContext = (r3StepContext*)context;
	r3World* world = stepContext->world;
	bool deferKinematicCcd = r3NeedsKinematicCcdPass( world );
	r3Body* bodies = world->bodies.data;
	r3BodySim* sims = stepContext->sims;
	r3BodyState* states = stepContext->states;

	R3_ASSERT( endIndex <= world->bodyMoveEvents.count );

	bool enableSleep = world->enableSleep;
	bool enableContinuous = world->enableContinuous;
	float timeStep = stepContext->dt;
	float invTimeStep = stepContext->inv_dt;
	uint16_t worldId = world->worldId;

	// The body move event array has should already have the correct size
	r3BodyMoveEvent* moveEvents = world->bodyMoveEvents.data;

	r3TaskContext* taskContext = world->taskContexts.data + workerIndex;
	r3BitSet* awakeIslandBitSet = &taskContext->awakeIslandBitSet;

	const float speculativeScalar = R3_SPECULATIVE_DISTANCE;

	for ( int simIndex = startIndex; simIndex < endIndex; ++simIndex )
	{
		r3BodyState* state = states + simIndex;
		r3BodySim* sim = sims + simIndex;

		if ( world->relativityMode == r3_relativitySpecial )
		{
			const r3Body* body = bodies + sim->bodyId;
			r3SyncRelativisticSolverVelocity( world, body, sim, state );
			if ( body->type == r3_dynamicBody && body->mass > 0.0f )
			{
				r3TransportAfterRelaxation( stepContext, simIndex, body, sim, state );
			}
		}

		r3Vec3 v = state->linearVelocity;
		r3Vec3 w = state->angularVelocity;
		r3Vec3 localOmega = r3InvRotateVector( sim->transform.q, w );
		r3Vec3 localDeltaRotation = r3InvRotateVector( sim->transform.q, state->deltaRotation.v );

		if ( r3IsValidVec3( v ) == false || r3IsValidVec3( w ) == false )
		{
			const char* name = r3FindNameWithDefault( &world->names, bodies[sim->bodyId].nameId, "NULL" );
			r3Log( "unstable: %s", name );
		}

		R3_ASSERT( r3IsValidVec3( v ) );
		R3_ASSERT( r3IsValidVec3( w ) );

		sim->center = r3OffsetPos( sim->center, state->deltaPosition );
		sim->transform.q = r3NormalizeQuat( r3MulQuat( state->deltaRotation, sim->transform.q ) );

		// Use the velocity of the farthest point on the body to account for rotation.
		r3Vec3 velocityArc = r3ModifiedCross( r3Abs( localOmega ), sim->maxExtent );
		float maxVelocity = r3Length( v ) + r3Length( velocityArc );

		// Sleep needs to observe position correction as well as true velocity.
		// q = [sin(theta/2) * v, cos(theta/2)]
		// for small angles abs(theta) ~= 2 * length(sin(theta/2) * v)
		r3Vec3 rotationArc = r3ModifiedCross( r3Abs( localDeltaRotation ), sim->maxExtent );
		float maxDeltaPosition = r3Length( state->deltaPosition ) + 2.0f * r3Length( rotationArc );

		// Position correction is not as important for sleep as true velocity.
		float positionSleepFactor = 0.5f;
		float sleepVelocity = r3MaxFloat( maxVelocity, positionSleepFactor * invTimeStep * maxDeltaPosition );

		// reset state deltas
		state->deltaPosition = r3Vec3_zero;
		state->deltaRotation = r3Quat_identity;

		sim->transform.p = r3OffsetPos( sim->center, r3Neg( r3RotateVector( sim->transform.q, sim->localCenter ) ) );

		// cache miss here, however I need the shape list below
		r3Body* body = bodies + sim->bodyId;
		body->bodyMoveIndex = simIndex;
		body->sleepVelocity = sleepVelocity;

		moveEvents[simIndex].userData = body->userData;
		moveEvents[simIndex].transform = sim->transform;
		moveEvents[simIndex].bodyId = (r3BodyId){ sim->bodyId + 1, worldId, body->generation };
		moveEvents[simIndex].fellAsleep = false;

		// reset applied force and torque
		sim->force = r3Vec3_zero;
		sim->torque = r3Vec3_zero;

		// If you hit this then it means you deferred mass computation but never called r3Body_ApplyMassFromShapes
		// or r3Body_SetMassData.
		R3_ASSERT( ( body->flags & r3_dirtyMass ) == 0 );

		// Clear the transient flags (fast, speed capped, had TOI). These flags are conditionally set
		// as part of the code below.
		body->flags &= ~r3_bodyTransientFlags;
		sim->flags &= ~( r3_isFast | r3_bodyTransientFlags );
		sim->flags |= state->flags & r3_hadTimeOfImpact;

		// The body state flag knows about speed capping (used for debug draw).
		body->flags |= ( state->flags & r3_isSpeedCapped );
		state->flags &= ~r3_bodyTransientFlags;

		if ( enableSleep == false || ( body->flags & r3_enableSleep ) == 0 || sleepVelocity > body->sleepThreshold )
		{
			// Body is not sleepy
			body->sleepTime = 0.0f;

			float safetyFactor = body->safetyFactor;
			float maxMotion = r3MaxFloat( maxDeltaPosition, maxVelocity * timeStep );
			r3Contraction contraction = r3GetBodyContraction( world, body, sim );
			float fastDistance = safetyFactor * sim->minExtent;
			fastDistance = (float)( contraction.inverseGamma * fastDistance );
			if ( body->type == r3_dynamicBody && enableContinuous && maxMotion > fastDistance )
			{
				// This flag is used for debug draw and contact recycling.
				sim->flags |= r3_isFast;

				// Store in fast array for the continuous collision stage
				// This is deterministic because the order of TOI sweeps doesn't matter
				if ( ( sim->flags & r3_isBullet ) || deferKinematicCcd )
				{
					int deferredIndex = r3AtomicFetchAddInt( &stepContext->deferredCcdBodyCount, 1 );
					stepContext->deferredCcdBodies[deferredIndex] = simIndex;
				}
				else
				{
					r3SolveContinuous( stepContext, simIndex, taskContext, false );
				}
			}
			else if ( body->type != r3_kinematicBody || !deferKinematicCcd )
			{
				// Do not discard a kinematic target's start pose before the deferred sweep.
				sim->center0 = sim->center;
				sim->rotation0 = sim->transform.q;
			}
		}
		else
		{
			if ( body->type != r3_kinematicBody || !deferKinematicCcd )
			{
				sim->center0 = sim->center;
				sim->rotation0 = sim->transform.q;
			}
			body->sleepTime += timeStep;
		}

		// Update world space inverse inertia tensor.
		r3Matrix3 rotationMatrix = r3MakeMatrixFromQuat( sim->transform.q );
		sim->invInertiaWorld = r3MulMM( r3MulMM( rotationMatrix, sim->invInertiaLocal ), r3Transpose( rotationMatrix ) );

		// Any single body in an island can keep it awake
		r3Island* island = r3Array_Get( world->islands, body->islandId );
		if ( body->sleepTime < R3_TIME_TO_SLEEP )
		{
			// keep island awake
			int islandIndex = island->localIndex;
			r3SetBit( awakeIslandBitSet, islandIndex );
		}
		else if ( island->constraintRemoveCount > 0 )
		{
			// Body wants to sleep but its island needs splitting first. Track the sleepiest candidate.
			// Break sleep time ties using the island id to ensure determinism. The cross worker reduction
			// breaks ties the same way.
			if ( body->sleepTime > taskContext->splitSleepTime ||
				 ( body->sleepTime == taskContext->splitSleepTime && body->islandId > taskContext->splitIslandId ) )
			{
				// pick the sleepiest candidate
				taskContext->splitIslandId = body->islandId;
				taskContext->splitSleepTime = body->sleepTime;
			}
		}

		// Update shapes AABBs
		// Fast bodies update their AABB in immediate or deferred CCD.
		if ( ( sim->flags & r3_isFast ) == 0 )
		{
			r3WorldTransform transform = sim->transform;
			int shapeId = body->headShapeId;
			while ( shapeId != R3_NULL_INDEX )
			{
				r3Shape* shape = r3Array_Get( world->shapes, shapeId );

				r3AABB aabb = r3ComputeFatShapeAABB( shape, transform, speculativeScalar );
				shape->aabb = aabb;
				aabb = r3ExpandShapeQueryBounds( world, body, sim, shape, aabb );

				r3AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
				if ( r3AABB_Contains( *shapeFatAABB, aabb ) == false )
				{
					*shapeFatAABB = r3AABB_Inflate( aabb, shape->aabbMargin );

					// Mark the hierarchy as moved using atomic operations.
					r3BroadPhase_MarkProxyMoved( &world->broadPhase, shape->proxyKey, *shapeFatAABB );
				}

				shapeId = shape->nextShapeId;
			}
		}
	}

	r3TracyCZoneEnd( finalize_bodies );
}

typedef struct r3BlockDim
{
	// number of items per block (except last block)
	int size;

	// total number of blocks
	int count;
} r3BlockDim;

// A block is a range of tasks, a start index and count as a sub-array. Each worker receives at
// most M blocks of work. The workers may receive less blocks if there is not sufficient work.
// Each block of work has a minimum number of elements (block size). This in turn may limit the
// number of blocks. If there are many elements then the block size is increased so there are
// still at most M blocks of work per worker. M is a tunable number that has two goals:
// 1. keep M small to reduce overhead
// 2. keep M large enough for other workers to be able to steal work
// The block size is a power of two to make math efficient.
static inline r3BlockDim r3ComputeBlockCount( int itemCount, int minSize, int maxBlockCount )
{
	r3BlockDim dim = { 0 };
	if ( itemCount == 0 )
	{
		return dim;
	}

	if ( itemCount <= minSize * maxBlockCount )
	{
		dim.size = minSize;
	}
	else
	{
		dim.size = ( itemCount + maxBlockCount - 1 ) / maxBlockCount;
	}

	dim.count = ( itemCount + dim.size - 1 ) / dim.size;

	R3_ASSERT( dim.count >= 1 );
	R3_ASSERT( dim.size * dim.count >= itemCount );

	return dim;
}

// Initialize solver blocks for a contiguous range of items. Computes block size internally
// from the same parameters used by r3ComputeBlockCount. The atomic claim counter is zeroed
// so workers can CAS (0, 1) on the first stage that owns these blocks.
static void r3InitBlocks( r3SyncBlock* blocks, r3BlockDim dim, int itemCount, uint8_t blockType, uint8_t colorIndex )
{
	if ( dim.count == 0 )
	{
		return;
	}

	R3_ASSERT( itemCount >= dim.count );

	// Compute the number of elements per block
	int blockSize = dim.size;

	// Simulation too big
	R3_ASSERT( blockSize <= UINT16_MAX );

	for ( int i = 0; i < dim.count; ++i )
	{
		blocks[i].block.startIndex = i * blockSize;
		blocks[i].block.count = (uint16_t)blockSize;
		blocks[i].block.blockType = blockType;
		blocks[i].block.colorIndex = colorIndex;
		r3AtomicStoreInt( &blocks[i].syncIndex, 0 );
	}

	// The last block may not be full
	blocks[dim.count - 1].block.count = (uint16_t)( itemCount - ( dim.count - 1 ) * blockSize );

	R3_VALIDATE( blocks[dim.count - 1].block.count <= blockSize );
	R3_VALIDATE( ( dim.count - 1 ) * dim.size + blocks[dim.count - 1].block.count == itemCount );
}

static inline r3SolverStage* r3InitStage( r3SolverStage* stage, r3SolverStageType type, r3SyncBlock* blocks, int blockCount,
										  uint8_t colorIndex )
{
	stage->type = type;
	stage->blocks = blocks;
	stage->blockCount = blockCount;
	stage->colorIndex = colorIndex;
	r3AtomicStoreInt( &stage->completionCount, 0 );
	return stage + 1;
}

// Initialize one stage per color for each iteration. Used for warm start, solve, relax, and restitution.
// All iterations of a given color share the same r3SyncBlock array so the per-block syncIndex
// grows monotonically across stages within that color.
static r3SolverStage* r3InitColorStages( r3SolverStage* stage, r3SolverStageType type, int iterations, int activeColorCount,
										 r3SyncBlock** colorBlocks, int* colorBlockCounts, int* activeColorIndices )
{
	for ( int j = 0; j < iterations; ++j )
	{
		for ( int i = 0; i < activeColorCount; ++i )
		{
			stage = r3InitStage( stage, type, colorBlocks[i], colorBlockCounts[i], (uint8_t)activeColorIndices[i] );
		}
	}
	return stage;
}

static void r3ExecuteBlock( r3SolverStage* stage, r3StepContext* context, r3SolverBlock block, int workerIndex )
{
	r3SolverStageType stageType = stage->type;
	r3SolverBlockType blockType = (r3SolverBlockType)block.blockType;

	switch ( stageType )
	{
		case r3_stagePrepareJoints:
			r3PrepareJointsTask( block, context );
			break;

		case r3_stagePrepareWideContacts:
			r3PrepareContacts_Convex( block, context );
			break;

		case r3_stagePrepareContacts:
			r3PrepareContacts_MeshWide( block, context );
			break;

		case r3_stageIntegrateVelocities:
			r3IntegrateVelocitiesTask( block, context );
			break;

		case r3_stageWarmStart:
			if ( blockType == r3_graphJointBlock )
			{
				r3WarmStartJointsTask( block, context );
			}
			else if ( blockType == r3_graphWideContactBlock )
			{
				r3WarmStartContacts_Convex( block, context );
			}
			else
			{
				r3WarmStartContacts_MeshWide( block, context );
			}
			break;

		case r3_stageSolve:
			if ( blockType == r3_graphJointBlock )
			{
				bool useBias = true;
				r3SolveJointsTask( block, context, useBias, workerIndex );
			}
			else if ( blockType == r3_graphWideContactBlock )
			{
				r3PushContacts_Convex( block, context );
			}
			else
			{
				r3PushContacts_MeshWide( block, context );
			}
			break;

		case r3_stageSolveSrContacts:
			r3SolveRelativisticNormalRanges( context, block.startIndex, block.count );
			break;

		case r3_stageIntegratePositions:
			r3IntegratePositionsTask( block, context );
			break;

		case r3_stageRelax:
			if ( blockType == r3_graphJointBlock )
			{
				bool useBias = false;
				r3SolveJointsTask( block, context, useBias, workerIndex );
			}
			else if ( blockType == r3_graphWideContactBlock )
			{
				r3SolveContacts_Convex( block, context );
			}
			else
			{
				r3SolveContacts_MeshWide( block, context );
			}
			break;

		case r3_stageRestitution:
			if ( blockType == r3_graphWideContactBlock )
			{
				r3ApplyRestitution_Convex( block, context );
			}
			else if ( blockType == r3_graphContactBlock )
			{
				r3ApplyRestitution_MeshWide( block, context );
			}
			break;

		case r3_stageStoreWideImpulses:
			r3StoreImpulses_Convex( block, context, workerIndex );
			break;

		case r3_stageStoreImpulses:
			r3StoreImpulses_MeshWide( block, context, workerIndex );
			break;
	}
}

// This staggers the worker start indices so they avoid touching the same solver blocks
static inline int GetWorkerStartIndex( int workerIndex, int blockCount, int workerCount )
{
	if ( blockCount <= workerCount )
	{
		return workerIndex < blockCount ? workerIndex : R3_NULL_INDEX;
	}

	int blocksPerWorker = blockCount / workerCount;
	int remainder = blockCount - blocksPerWorker * workerCount;
	return blocksPerWorker * workerIndex + r3MinInt( remainder, workerIndex );
}

// Execute a stage, which is an array of solver blocks, each controlled with an atomic sync index.
// Each worker starts at its home index and sweeps the ring, CAS-claiming any unclaimed blocks.
static void r3ExecuteStage( r3SolverStage* stage, r3StepContext* context, int previousSyncIndex, int syncIndex, int workerIndex )
{
	int completedCount = 0;
	r3SyncBlock* blocks = stage->blocks;
	int blockCount = stage->blockCount;

	int startIndex = GetWorkerStartIndex( workerIndex, blockCount, context->workerCount );
	if ( startIndex == R3_NULL_INDEX )
	{
		return;
	}

	R3_ASSERT( 0 <= startIndex && startIndex < blockCount );

	int blockIndex = startIndex;
	for ( int i = 0; i < blockCount; ++i )
	{
		if ( r3AtomicCompareExchangeInt( &blocks[blockIndex].syncIndex, previousSyncIndex, syncIndex ) )
		{
			R3_ASSERT( completedCount < blockCount );

			// Pass the descriptor by value -- the wrapping r3SyncBlock holds the atomic
			// syncIndex but we only copy .block, so the struct copy never aliases the CAS target.
			r3ExecuteBlock( stage, context, blocks[blockIndex].block, workerIndex );
			completedCount += 1;
		}

		blockIndex += 1;
		if ( blockIndex >= blockCount )
		{
			blockIndex = 0;
		}
	}

	(void)r3AtomicFetchAddInt( &stage->completionCount, completedCount );
}

// Execute a stage on worker 0 (main thread).
static void r3ExecuteMainStage( r3SolverStage* stage, r3StepContext* context, uint32_t syncBits )
{
	int blockCount = stage->blockCount;
	if ( blockCount == 0 )
	{
		return;
	}

	const int workerIndex = 0;

	if ( blockCount == 1 )
	{
		r3ExecuteBlock( stage, context, stage->blocks[0].block, workerIndex );
	}
	else
	{
		r3AtomicStoreU32( &context->atomicSyncBits, syncBits );

		int syncIndex = ( syncBits >> 16 ) & 0xFFFF;
		R3_ASSERT( syncIndex > 0 );
		int previousSyncIndex = syncIndex - 1;

		r3ExecuteStage( stage, context, previousSyncIndex, syncIndex, workerIndex );

		// Spin waiting for thieves to finish
		while ( r3AtomicLoadInt( &stage->completionCount ) != blockCount )
		{
			r3Pause();
		}

		r3AtomicStoreInt( &stage->completionCount, 0 );
	}
}

// Parallel solver task
static void r3RunSolverTask( r3WorkerContext* workerContext )
{
	int workerIndex = workerContext->workerIndex;
	r3StepContext* context = workerContext->context;
	int activeColorCount = context->activeColorCount;
	r3SolverStage* stages = context->stages;
	r3Profile* profile = &context->world->profile;

	if ( workerIndex == 0 )
	{
		// The orchestrator slot is a race. The calling thread of r3World_Step also enters here
		// as worker 0, so progress is guaranteed even if the user's task system schedules tasks
		// out of order, has fewer threads than workerCount, or runs the task synchronously
		// inside enqueueTaskFcn. Whoever wins the CAS becomes the orchestrator; the loser
		// returns and lets the spinner-only path handle workers >0.
		if ( r3AtomicCompareExchangeInt( &context->mainClaimed, 0, 1 ) == false )
		{
			return;
		}

		// Main thread synchronizes the workers and does work itself.
		//
		// This needs to be a task for the main thread because the user's task system may execute
		// the tasks serially and this is the first task. This single task is able to fully
		// complete all work even if all other workers are blocked.

		// Stages are re-used by loops so that I don't need more stages for large substep counts.
		// The sync indices grow monotonically for the body/graph/constraint groupings because they share solver blocks.
		// The stage index and sync indices are combined in to sync bits for atomic synchronization.
		// The workers need to compute the previous sync index for a given stage so that CAS works correctly. This
		// setup makes this easy to do.

		/*
		r3_stagePrepareJoints,
		r3_stagePrepareContacts,
		r3_stageIntegrateVelocities,
		r3_stageWarmStart,
		r3_stageSolve,
		r3_stageIntegratePositions,
		r3_stageRelax,
		r3_stageStoreImpulses
		*/

		uint64_t ticks = r3GetTicks();

		int bodySyncIndex = 1;
		int stageIndex = 0;

		// Prepare joint constraints
		uint32_t jointSyncIndex = 1;
		uint32_t syncBits = ( jointSyncIndex << 16 ) | stageIndex;
		R3_ASSERT( stages[stageIndex].type == r3_stagePrepareJoints );
		r3ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;
		jointSyncIndex += 1;

		// Prepare convex contact constraints
		uint32_t convexSyncIndex = 1;
		syncBits = ( convexSyncIndex << 16 ) | stageIndex;
		R3_ASSERT( stages[stageIndex].type == r3_stagePrepareWideContacts );
		r3ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;
		convexSyncIndex += 1;

		// Prepare mesh contact constraints
		uint32_t meshSyncIndex = 1;
		syncBits = ( meshSyncIndex << 16 ) | stageIndex;
		R3_ASSERT( stages[stageIndex].type == r3_stagePrepareContacts );
		r3ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;
		meshSyncIndex += 1;

		// Single-threaded overflow work. These constraints don't fit in the graph coloring.
		r3PrepareJoints_Overflow( context );
		r3PrepareContacts_Overflow( context );

		profile->prepareConstraints += r3GetMillisecondsAndReset( &ticks );

		int graphSyncIndex = 1;
		int subStepCount = context->subStepCount;
		for ( int subStepIndex = 0; subStepIndex < subStepCount; ++subStepIndex )
		{
			// stageIndex restarted each iteration
			// syncBits still increases monotonically because the upper bits increase each iteration
			int iterationStageIndex = stageIndex;

			// Integrate velocities
			syncBits = ( bodySyncIndex << 16 ) | iterationStageIndex;
			R3_ASSERT( stages[iterationStageIndex].type == r3_stageIntegrateVelocities );
			r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
			iterationStageIndex += 1;
			bodySyncIndex += 1;

			profile->integrateVelocities += r3GetMillisecondsAndReset( &ticks );

			// Warm start constraints
			r3WarmStartJoints_Overflow( context );
			r3WarmStartContacts_Overflow( context );

			for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
			{
				syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
				R3_ASSERT( stages[iterationStageIndex].type == r3_stageWarmStart );
				r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
				iterationStageIndex += 1;
			}
			graphSyncIndex += 1;

			profile->warmStart += r3GetMillisecondsAndReset( &ticks );

			// Solve constraints
			bool useBias = true;
			for ( int j = 0; j < ITERATIONS; ++j )
			{
				// Overflow constraints have lower priority. Typically these are dynamic-vs-dynamic.
				r3SolveJoints_Overflow( context, useBias );
				r3PushContacts_Overflow( context );

				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					R3_ASSERT( stages[iterationStageIndex].type == r3_stageSolve );
					r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			if ( context->srNormalRangeCount > 0 )
			{
				context->firstSrSubstep = subStepIndex == 0;
				syncBits = ( (uint32_t)( subStepIndex + 1 ) << 16 ) | iterationStageIndex;
				R3_ASSERT( stages[iterationStageIndex].type == r3_stageSolveSrContacts );
				r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
				iterationStageIndex += 1;
			}
			else if ( context->relativisticNormalCount > 0 )
			{
				r3SolveRelativisticNormals( context, subStepIndex == 0 );
			}
			profile->solveImpulses += r3GetMillisecondsAndReset( &ticks );

			// Integrate positions
			if ( context->impactDrifts != NULL )
			{
				r3IntegrateRelativisticImpactDrift( context, subStepIndex );
			}
			R3_ASSERT( stages[iterationStageIndex].type == r3_stageIntegratePositions );
			syncBits = ( bodySyncIndex << 16 ) | iterationStageIndex;
			r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
			iterationStageIndex += 1;
			bodySyncIndex += 1;

			profile->integratePositions += r3GetMillisecondsAndReset( &ticks );

			// Relax constraints
			useBias = false;
			for ( int j = 0; j < RELAX_ITERATIONS; ++j )
			{
				r3SolveJoints_Overflow( context, useBias );
				r3SolveContacts_Overflow( context );

				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					R3_ASSERT( stages[iterationStageIndex].type == r3_stageRelax );
					r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			r3RelaxRelativisticContactJoints( context );
			profile->relaxImpulses += r3GetMillisecondsAndReset( &ticks );
		}

		// Advance the stage according to the sub-stepping tasks just completed
		// integrate velocities / warm start / solve / integrate positions / relax
		stageIndex += 1 + activeColorCount + ITERATIONS * activeColorCount +
					  ( context->srNormalRangeCount > 0 ) + 1 + RELAX_ITERATIONS * activeColorCount;

		int restitutionIterations = context->world->restitutionIterations;
		if ( restitutionIterations > 0 && r3AtomicLoadInt( &context->anyRestitution ) != 0 )
		{
			for ( int j = 0; j < restitutionIterations; ++j )
			{
				r3ApplyRestitution_Overflow( context );

				int iterationStageIndex = stageIndex;
				for ( int colorIndex = 0; colorIndex < activeColorCount; ++colorIndex )
				{
					syncBits = ( graphSyncIndex << 16 ) | iterationStageIndex;
					R3_ASSERT( stages[iterationStageIndex].type == r3_stageRestitution );
					r3ExecuteMainStage( stages + iterationStageIndex, context, syncBits );
					iterationStageIndex += 1;
				}
				graphSyncIndex += 1;
			}

			profile->restitution += r3GetMillisecondsAndReset( &ticks );
		}

		stageIndex += activeColorCount;

		// Store impulses
		r3StoreImpulses_Overflow( context );

		syncBits = ( convexSyncIndex << 16 ) | stageIndex;
		R3_ASSERT( stages[stageIndex].type == r3_stageStoreWideImpulses );
		r3ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;

		syncBits = ( meshSyncIndex << 16 ) | stageIndex;
		R3_ASSERT( stages[stageIndex].type == r3_stageStoreImpulses );
		r3ExecuteMainStage( stages + stageIndex, context, syncBits );
		stageIndex += 1;

		profile->storeImpulses += r3GetMillisecondsAndReset( &ticks );

		// Signal workers to finish
		r3AtomicStoreU32( &context->atomicSyncBits, UINT_MAX );

		R3_ASSERT( stageIndex == context->stageCount );
		return;
	}

	// Worker spins and waits for work
	uint32_t lastSyncBits = 0;
	// uint64_t maxSpinTime = 10;
	while ( true )
	{
		// Spin until main thread bumps changes the sync bits. This can waste significant time overall, but it is necessary for
		// parallel simulation with graph coloring.
		// todo improve this spinner
		uint32_t syncBits;
		int spinCount = 0;
		while ( ( syncBits = r3AtomicLoadU32( &context->atomicSyncBits ) ) == lastSyncBits )
		{
			if ( spinCount > 5 )
			{
				r3Yield();
				spinCount = 0;
			}
			else
			{
				// Using the cycle counter helps to account for variation in mm_pause timing across different
				// CPUs. However, this is X64 only.
				// uint64_t prev = __rdtsc();
				// do
				//{
				//	r3Pause();
				//}
				// while ((__rdtsc() - prev) < maxSpinTime);
				// maxSpinTime += 10;
				r3Pause();
				r3Pause();
				spinCount += 1;
			}
		}

		if ( syncBits == UINT_MAX )
		{
			// sentinel hit
			break;
		}

		int stageIndex = syncBits & 0xFFFF;
		R3_ASSERT( stageIndex < context->stageCount );

		int syncIndex = ( syncBits >> 16 ) & 0xFFFF;
		R3_ASSERT( syncIndex > 0 );

		int previousSyncIndex = syncIndex - 1;

		r3SolverStage* stage = stages + stageIndex;
		r3ExecuteStage( stage, context, previousSyncIndex, syncIndex, workerIndex );

		lastSyncBits = syncBits;
	}
}

static void r3SolverTask( void* taskContext )
{
	r3WorkerContext* worker = taskContext;
	float previousScale = r3SetLengthUnitsOverride( worker->context->world->replayLengthScale );
	r3RunSolverTask( worker );
	r3SetLengthUnitsOverride( previousScale );
}

typedef struct r3DeferredCcdTask
{
	r3StepContext* step;
	bool bullets;
} r3DeferredCcdTask;

static void r3DeferredCcdBodyTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( ccd_body_task, "Deferred CCD Body Task", r3_colorLightSkyBlue, true );
	r3DeferredCcdTask* task = context;
	r3StepContext* stepContext = task->step;
	r3TaskContext* taskContext = r3Array_Get( stepContext->world->taskContexts, workerIndex );

	for ( int i = startIndex; i < endIndex; ++i )
	{
		int simIndex = stepContext->deferredCcdBodies[i];
		bool bullet = ( stepContext->sims[simIndex].flags & r3_isBullet ) != 0;
		if ( bullet == task->bullets )
		{
			r3SolveContinuous( stepContext, simIndex, taskContext, true );
		}
	}

	r3TracyCZoneEnd( ccd_body_task );
}

static void r3PrepareJointFallbacks( r3World* world )
{
	bool allow =
		r3AllowsClassicalResponse( world->relativityMode, world->relativityFallbackPolicy );
	for ( int color = 0; color < R3_GRAPH_COLOR_COUNT; ++color )
	{
		r3Array( r3JointSim )* joints = &world->constraintGraph.colors[color].jointSims;
		for ( int i = 0; i < joints->count; ++i )
		{
			r3JointSim* joint = joints->data + i;
			uint32_t reasons = r3MomentumJointFallbackReasons( world, joint );
			joint->solverPath = reasons == 0
									? r3_jointSolverMomentum
									: ( allow ? r3_jointSolverClassical : r3_jointSolverSkipped );
			joint->resetImpulses |= joint->solverPath == r3_jointSolverSkipped;
			for ( ; reasons != 0; reasons &= reasons - 1 )
			{
				r3RelativityFallbackEntry* entry =
					world->relativityFallbackReport.entries + r3CTZ32( reasons );
				const r3Joint* base = world->joints.data + joint->jointId;
				if ( entry->jointId.index1 == 0 || base->jointId + 1 < entry->jointId.index1 )
				{
					entry->jointId =
						(r3JointId){ base->jointId + 1, world->worldId, base->generation };
				}
				entry->skippedCount += !allow;
				entry->classicalCount += allow;
			}
		}
	}
}

// Solve with graph coloring
void r3Solve( r3World* world, r3StepContext* stepContext )
{
	int simdShift = world->simdWidth == 8 ? 3 : 2;

	// Only count steps that advance the simulation
	world->stepIndex += 1;

	if ( world->relativityMode == r3_relativitySpecial )
	{
		// Contacts have already woken any bodies needed by this step's solver.
		for ( int i = 0; i < world->solverSets.count; ++i )
		{
			if ( i == r3_awakeSet || i == r3_disabledSet )
			{
				continue;
			}

			r3SolverSet* set = world->solverSets.data + i;
			for ( int j = 0; j < set->bodySims.count; ++j )
			{
				set->bodySims.data[j].properTime += (double)stepContext->dt;
			}
		}
	}

	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	int awakeBodyCount = awakeSet->bodySims.count;
	if ( awakeBodyCount == 0 )
	{
		return;
	}

	r3PrepareSleepingImpacts( stepContext, awakeBodyCount );

	// Solve constraints using graph coloring
	{
		r3TracyCZoneNC( solver_setup, "Solver Setup", r3_colorDarkOrange, true );
		uint64_t setupTicks = r3GetTicks();

		// Prepare buffers for continuous collision (fast bodies)
		r3AtomicStoreInt( &stepContext->deferredCcdBodyCount, 0 );
		stepContext->deferredCcdBodies = r3StackAlloc( &world->stack, awakeBodyCount * sizeof( int ), "deferred CCD bodies" );
		if ( world->relativityMode == r3_relativitySpecial && world->enableEnergyAccounting )
		{
			size_t size = awakeBodyCount * sizeof( r3EnergyStepWork );
			stepContext->energyBudgets =
				r3StackAlloc( &world->stack, size, "relativistic energy budgets" );
			memset( stepContext->energyBudgets, 0, size );
		}
		bool hasStaticTargets =
			world->enableContinuous && world->broadPhase.trees[r3_staticBody].proxyCount > 0;
		if ( world->relativityMode == r3_relativitySpecial &&
			 ( awakeBodyCount > 1 || hasStaticTargets || stepContext->sleepingImpacts != NULL ) )
		{
			size_t size = awakeBodyCount * sizeof( r3ImpactDrift );
			stepContext->impactDrifts =
				r3StackAlloc( &world->stack, size, "relativistic impact drift" );
			memset( stepContext->impactDrifts, 0, size );
		}

		r3ConstraintGraph* graph = &world->constraintGraph;
		r3GraphColor* colors = graph->colors;

		stepContext->sims = awakeSet->bodySims.data;
		stepContext->states = awakeSet->bodyStates.data;
		if ( world->relativityMode == r3_relativitySpecial )
		{
			r3PrepareJointFallbacks( world );
			r3PrepareRelativisticNormals( stepContext );
		}

		// count contacts, joints, and colors
		int activeColorCount = 0;
		for ( int i = 0; i < R3_GRAPH_COLOR_COUNT - 1; ++i )
		{
			int perColorContactCount = colors[i].convexContacts.count + colors[i].contacts.count;
			int perColorJointCount = colors[i].jointSims.count;
			int occupancyCount = perColorContactCount + perColorJointCount;
			activeColorCount += occupancyCount > 0 ? 1 : 0;
		}

		// prepare for move events
		r3Array_Resize( world->bodyMoveEvents, awakeBodyCount );

		int workerCount = world->workerCount;

		// Target 4 blocks per worker to allow work stealing
		const int maxBlockCount = 4 * workerCount;

		// Body blocks are for parallel iteration over bodies directly (integration, update transforms)
		int minBodiesPerBlock = 32;
		r3BlockDim bodyDim = r3ComputeBlockCount( awakeBodyCount, minBodiesPerBlock, maxBlockCount );

		const int minContactsPerBlock = 4;
		const int minJointsPerBlock = 4;

		// Configure blocks for tasks parallel-for each active graph color
		// The blocks are a mix of convex contact, mesh contact, and joint blocks
		int activeColorIndices[R3_GRAPH_COLOR_COUNT];
		int colorWideContactCounts[R3_GRAPH_COLOR_COUNT];
		int colorMeshContactCounts[R3_GRAPH_COLOR_COUNT];
		int colorMeshGroupCounts[R3_GRAPH_COLOR_COUNT];
		int colorJointCounts[R3_GRAPH_COLOR_COUNT];
		r3BlockDim graphWideContactDims[R3_GRAPH_COLOR_COUNT];
		r3BlockDim graphMeshContactDims[R3_GRAPH_COLOR_COUNT];
		r3BlockDim graphJointDims[R3_GRAPH_COLOR_COUNT];
		int graphBlockCount = 0;

		// c is the active color index
		int wideContactCount = 0;
		int meshContactCount = 0;
		int meshGroupCount = 0;
		int jointCount = 0;
		int c = 0;
		for ( int i = 0; i < R3_GRAPH_COLOR_COUNT - 1; ++i )
		{
			r3GraphColor* color = colors + i;
			int colorConvexContactCount = color->convexContacts.count;
			int colorMeshContactCount = color->contacts.count;
			int colorJointCount = color->jointSims.count;

			if ( colorConvexContactCount + colorMeshContactCount + colorJointCount == 0 )
			{
				continue;
			}

			activeColorIndices[c] = i;

			// Ceiling for wide constraint count
			int colorWideConstraintCount = colorConvexContactCount > 0 ? ( ( colorConvexContactCount - 1 ) >> simdShift ) + 1 : 0;
			wideContactCount += colorWideConstraintCount;
			colorWideContactCounts[c] = colorWideConstraintCount;

			colorMeshContactCounts[c] = colorMeshContactCount;
			meshContactCount += colorMeshContactCount;

			int colorMeshGroupCount = colorMeshContactCount > 0 ? ( ( colorMeshContactCount - 1 ) >> simdShift ) + 1 : 0;
			colorMeshGroupCounts[c] = colorMeshGroupCount;
			meshGroupCount += colorMeshGroupCount;

			colorJointCounts[c] = colorJointCount;
			jointCount += colorJointCount;

			// Solver block dimensions
			graphWideContactDims[c] = r3ComputeBlockCount( colorWideConstraintCount, minContactsPerBlock, maxBlockCount );
			graphMeshContactDims[c] = r3ComputeBlockCount( colorMeshGroupCount, minContactsPerBlock, maxBlockCount );
			graphJointDims[c] = r3ComputeBlockCount( colorJointCount, minJointsPerBlock, maxBlockCount );
			graphBlockCount += graphWideContactDims[c].count + graphMeshContactDims[c].count + graphJointDims[c].count;

			c += 1;
		}
		activeColorCount = c;

		// Prepare and store run as one flat parallel-for over the entire wide constraint range,
		// partitioned into uniformly sized blocks. Color info is consulted inside the task via
		// a small span array, so blocks do not need to honor color boundaries here.
		r3BlockDim convexPrepareDim = r3ComputeBlockCount( wideContactCount, minContactsPerBlock, maxBlockCount );
		r3BlockDim meshPrepareDim = r3ComputeBlockCount( meshGroupCount, minContactsPerBlock, maxBlockCount );
		r3BlockDim jointPrepareDim = r3ComputeBlockCount( jointCount, minJointsPerBlock, maxBlockCount );

		int wideContactByteCount = r3GetWideContactConstraintByteCount( world->simdWidth );
		void* wideConstraints = r3StackAlloc( &world->stack, wideContactCount * wideContactByteCount, "wide contacts" );

		int* meshLaneOrder = r3StackAlloc( &world->stack, meshContactCount * sizeof( int ), "mesh lane order" );
		int* meshManifoldStarts = r3StackAlloc( &world->stack, ( meshGroupCount + 1 ) * sizeof( int ), "mesh manifold starts" );

		// Sort mesh contacts by manifold count so that contacts with more manifolds are solved
		// together keeping the SIMD lanes fuller and less ragged.
		int meshSlotCount = 0;
		{
			int maxManifoldCount = 0;
			for ( int i = 0; i < activeColorCount; ++i )
			{
				r3GraphColor* color = colors + activeColorIndices[i];
				const r3ContactSpec* specs = color->contacts.data;
				int colorContactCount = colorMeshContactCounts[i];
				for ( int j = 0; j < colorContactCount; ++j )
				{
					maxManifoldCount = r3MaxInt( maxManifoldCount, specs[j].manifoldCount );
				}
			}

			int* bucketStarts = r3StackAlloc( &world->stack, ( maxManifoldCount + 1 ) * sizeof( int ), "mesh buckets" );

			int orderBase = 0;
			int groupBase = 0;
			for ( int i = 0; i < activeColorCount; ++i )
			{
				r3GraphColor* color = colors + activeColorIndices[i];
				int colorContactCount = colorMeshContactCounts[i];
				if ( colorContactCount == 0 )
				{
					continue;
				}

				const r3ContactSpec* specs = color->contacts.data;
				int* order = meshLaneOrder + orderBase;

				for ( int k = 0; k <= maxManifoldCount; ++k )
				{
					bucketStarts[k] = 0;
				}

				for ( int j = 0; j < colorContactCount; ++j )
				{
					bucketStarts[specs[j].manifoldCount] += 1;
				}

				int start = 0;
				for ( int k = maxManifoldCount; k >= 0; --k )
				{
					int count = bucketStarts[k];
					bucketStarts[k] = start;
					start += count;
				}

				for ( int j = 0; j < colorContactCount; ++j )
				{
					order[bucketStarts[specs[j].manifoldCount]++] = j;
				}

				int colorMeshGroupCount = colorMeshGroupCounts[i];
				for ( int g = 0; g < colorMeshGroupCount; ++g )
				{
					int slotCount = specs[order[g << simdShift]].manifoldCount;
					meshManifoldStarts[groupBase + g] = meshSlotCount;
					meshSlotCount += slotCount;
				}

				orderBase += colorContactCount;
				groupBase += colorMeshGroupCount;
			}

			R3_ASSERT( orderBase == meshContactCount );
			R3_ASSERT( groupBase == meshGroupCount );
			meshManifoldStarts[meshGroupCount] = meshSlotCount;

			r3StackFree( &world->stack, bucketStarts );
		}

		int wideMeshConstraintByteCount = r3GetWideMeshConstraintByteCount( world->simdWidth );
		int wideMeshManifoldByteCount = r3GetWideMeshManifoldByteCount( world->simdWidth );
		void* wideMeshConstraints =
			r3StackAlloc( &world->stack, meshGroupCount * wideMeshConstraintByteCount + meshSlotCount * wideMeshManifoldByteCount,
						  "wide mesh constraints" );

		r3GraphColor* overflow = colors + R3_OVERFLOW_INDEX;
		int overflowCount = overflow->contacts.count;
		int overflowManifoldCount = 0;
		for ( int i = 0; i < overflowCount; ++i )
		{
			overflow->contacts.data[i].manifoldStart = overflowManifoldCount;
			overflowManifoldCount += overflow->contacts.data[i].manifoldCount;
		}

		overflow->contactConstraints =
			r3StackAlloc( &world->stack, overflowCount * sizeof( r3ContactConstraint ), "overflow contacts" );
		overflow->manifoldConstraints =
			r3StackAlloc( &world->stack, overflowManifoldCount * sizeof( r3ManifoldConstraint ), "overflow manifolds" );

		// Build the span table for the flat prepare/store parallel-for while I slice the
		// wide constraint buffer across colors. One entry per active color plus a sentinel
		// at wideContactCount.
		r3WidePrepareSpan widePrepareSpans[R3_GRAPH_COLOR_COUNT + 1];
		r3MeshPrepareSpan meshPrepareSpans[R3_GRAPH_COLOR_COUNT + 1];
		r3JointPrepareSpan jointPrepareSpans[R3_GRAPH_COLOR_COUNT + 1];

		// Distribute transient constraints to each graph color and prepare spans
		{
			int wideBase = 0;
			int contactBase = 0;
			int meshGroupBase = 0;
			int jointBase = 0;
			for ( int i = 0; i < activeColorCount; ++i )
			{
				int j = activeColorIndices[i];
				r3GraphColor* color = colors + j;

				int colorConvexContactCount = color->convexContacts.count;
				widePrepareSpans[i].start = wideBase;
				widePrepareSpans[i].count = colorConvexContactCount;
				widePrepareSpans[i].contacts = color->convexContacts.data;

				if ( colorConvexContactCount == 0 )
				{
					color->wideConstraints = NULL;
					color->wideConstraintCount = 0;
				}
				else
				{
					color->wideConstraints = ( (uint8_t*)wideConstraints + wideBase * wideContactByteCount );

					int colorContactCountW = ( ( colorConvexContactCount - 1 ) >> simdShift ) + 1;
					color->wideConstraintCount = colorContactCountW;
					wideBase += colorContactCountW;
				}

				int colorContactCount = color->contacts.count;
				meshPrepareSpans[i].start = meshGroupBase;
				meshPrepareSpans[i].count = colorContactCount;
				meshPrepareSpans[i].contacts = color->contacts.data;
				meshPrepareSpans[i].order = meshLaneOrder + contactBase;

				if ( colorContactCount == 0 )
				{
					color->wideMeshConstraints = NULL;
					color->wideMeshManifoldStarts = NULL;
					color->wideMeshConstraintCount = 0;
				}
				else
				{
					int colorMeshGroupCount = colorMeshGroupCounts[i];
					color->wideMeshConstraints = (uint8_t*)wideMeshConstraints + meshGroupBase * wideMeshConstraintByteCount +
												 meshManifoldStarts[meshGroupBase] * wideMeshManifoldByteCount;
					color->wideMeshManifoldStarts = meshManifoldStarts + meshGroupBase;
					color->wideMeshConstraintCount = colorMeshGroupCount;
					meshGroupBase += colorMeshGroupCount;
					contactBase += colorContactCount;
				}

				jointPrepareSpans[i].start = jointBase;
				jointPrepareSpans[i].count = color->jointSims.count;
				jointPrepareSpans[i].joints = color->jointSims.data;
				jointBase += color->jointSims.count;
			}

			// Sentinels
			widePrepareSpans[activeColorCount].start = wideContactCount;
			widePrepareSpans[activeColorCount].count = 0;
			widePrepareSpans[activeColorCount].contacts = NULL;
			R3_ASSERT( wideBase == wideContactCount );

			meshPrepareSpans[activeColorCount].start = meshGroupCount;
			meshPrepareSpans[activeColorCount].count = 0;
			meshPrepareSpans[activeColorCount].contacts = NULL;
			meshPrepareSpans[activeColorCount].order = NULL;
			R3_ASSERT( contactBase == meshContactCount );
			R3_ASSERT( meshGroupBase == meshGroupCount );

			jointPrepareSpans[activeColorCount].start = jointCount;
			jointPrepareSpans[activeColorCount].count = 0;
			jointPrepareSpans[activeColorCount].joints = NULL;
			R3_ASSERT( jointBase == jointCount );
		}

		//// Special span for overflow to allow for function re-use
		r3ContactPrepareSpan overflowSpans[2] = { 0 };
		overflowSpans[0].start = 0;
		overflowSpans[0].count = overflow->contacts.count;
		overflowSpans[0].contacts = overflow->contacts.data;
		overflowSpans[1].start = overflow->contacts.count;
		overflowSpans[1].count = 0;
		overflowSpans[1].contacts = NULL;

		r3BlockDim srNormalDim =
			r3ComputeBlockCount( stepContext->srNormalRangeCount, 1, maxBlockCount );
		int stageCount = 0;

		// r3_stagePrepareJoints
		stageCount += 1;
		// r3_stagePrepareWideContacts
		stageCount += 1;
		// r3_stagePrepareContacts
		stageCount += 1;
		// r3_stageIntegrateVelocities
		stageCount += 1;
		// r3_stageWarmStart
		stageCount += activeColorCount;
		// r3_stageSolve
		stageCount += ITERATIONS * activeColorCount;
		// r3_stageSolveSrContacts
		stageCount += srNormalDim.count > 0;
		// r3_stageIntegratePositions
		stageCount += 1;
		// r3_stageRelax
		stageCount += RELAX_ITERATIONS * activeColorCount;
		// r3_stageRestitution
		stageCount += activeColorCount;
		// r3_stageStoreWideImpulses
		stageCount += 1;
		// r3_stageStoreImpulses
		stageCount += 1;

		r3SolverStage* stages = r3StackAlloc( &world->stack, stageCount * sizeof( r3SolverStage ), "stages" );
		r3SyncBlock* bodyBlocks = r3StackAlloc( &world->stack, bodyDim.count * sizeof( r3SyncBlock ), "body blocks" );
		r3SyncBlock* convexBlocks =
			r3StackAlloc( &world->stack, convexPrepareDim.count * sizeof( r3SyncBlock ), "convex blocks" );
		r3SyncBlock* meshBlocks = r3StackAlloc( &world->stack, meshPrepareDim.count * sizeof( r3SyncBlock ), "mesh blocks" );
		r3SyncBlock* jointBlocks = r3StackAlloc( &world->stack, jointPrepareDim.count * sizeof( r3SyncBlock ), "joint blocks" );
		r3SyncBlock* graphBlocks = r3StackAlloc( &world->stack, graphBlockCount * sizeof( r3SyncBlock ), "graph blocks" );

		r3SyncBlock* srNormalBlocks =
			srNormalDim.count > 0
				? r3StackAlloc( &world->stack, srNormalDim.count * sizeof( r3SyncBlock ),
								"SR contact blocks" )
				: NULL;

		// Split an awake island. This modifies:
		// - stack allocator
		// - world island array and solver set
		// - island indices on bodies, contacts, and joints
		// I'm squeezing this task in here because it may be expensive and this is a safe place to put it.
		// Note: cannot split islands in parallel with FinalizeBodies
		void* splitIslandTask = NULL;
		if ( world->splitIslandId != R3_NULL_INDEX )
		{
			if ( world->taskCount < R3_MAX_TASKS )
			{
				splitIslandTask = world->enqueueTaskFcn( &r3SplitIslandTask, world, world->userTaskContext, "split" );
				world->taskCount += 1;
				world->activeTaskCount += splitIslandTask == NULL ? 0 : 1;
			}
			else
			{
				r3SplitIslandTask( world );
			}
		}

		// Prepare body blocks
		r3InitBlocks( bodyBlocks, bodyDim, awakeBodyCount, r3_bodyBlock, UINT8_MAX );
		r3InitBlocks( srNormalBlocks, srNormalDim, stepContext->srNormalRangeCount,
					  r3_srContactBlock, UINT8_MAX );

		// Prepare blocks as a single flat parallel-for over the whole constraint range.
		// The task walks spans to decode flat slot indices back to per-color arrays.
		r3InitBlocks( convexBlocks, convexPrepareDim, wideContactCount, r3_wideContactBlock, UINT8_MAX );
		r3InitBlocks( meshBlocks, meshPrepareDim, meshGroupCount, r3_contactBlock, UINT8_MAX );
		r3InitBlocks( jointBlocks, jointPrepareDim, jointCount, r3_jointBlock, UINT8_MAX );

		// Prepare graph work blocks. Each color gets joint blocks followed by contact blocks.
		r3SyncBlock* graphColorBlocks[R3_GRAPH_COLOR_COUNT] = { 0 };
		r3SyncBlock* baseGraphBlock = graphBlocks;
		int graphBlockCounts[R3_GRAPH_COLOR_COUNT] = { 0 };
		for ( int i = 0; i < activeColorCount; ++i )
		{
			graphColorBlocks[i] = baseGraphBlock;

			uint8_t colorIndex = (uint8_t)activeColorIndices[i];
			r3InitBlocks( baseGraphBlock, graphJointDims[i], colorJointCounts[i], r3_graphJointBlock, colorIndex );
			baseGraphBlock += graphJointDims[i].count;

			r3InitBlocks( baseGraphBlock, graphWideContactDims[i], colorWideContactCounts[i], r3_graphWideContactBlock,
						  colorIndex );
			baseGraphBlock += graphWideContactDims[i].count;

			r3InitBlocks( baseGraphBlock, graphMeshContactDims[i], colorMeshGroupCounts[i], r3_graphContactBlock, colorIndex );
			baseGraphBlock += graphMeshContactDims[i].count;

			graphBlockCounts[i] = graphJointDims[i].count + graphWideContactDims[i].count + graphMeshContactDims[i].count;
		}

		R3_ASSERT( (ptrdiff_t)( baseGraphBlock - graphBlocks ) == graphBlockCount );

		r3SolverStage* stage = stages;
		stage = r3InitStage( stage, r3_stagePrepareJoints, jointBlocks, jointPrepareDim.count, UINT8_MAX );
		stage = r3InitStage( stage, r3_stagePrepareWideContacts, convexBlocks, convexPrepareDim.count, UINT8_MAX );
		stage = r3InitStage( stage, r3_stagePrepareContacts, meshBlocks, meshPrepareDim.count, UINT8_MAX );
		stage = r3InitStage( stage, r3_stageIntegrateVelocities, bodyBlocks, bodyDim.count, UINT8_MAX );
		stage = r3InitColorStages( stage, r3_stageWarmStart, 1, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		stage = r3InitColorStages( stage, r3_stageSolve, ITERATIONS, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		if ( srNormalDim.count > 0 )
		{
			stage = r3InitStage( stage, r3_stageSolveSrContacts, srNormalBlocks, srNormalDim.count,
								 UINT8_MAX );
		}
		stage = r3InitStage( stage, r3_stageIntegratePositions, bodyBlocks, bodyDim.count, UINT8_MAX );
		stage = r3InitColorStages( stage, r3_stageRelax, RELAX_ITERATIONS, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		stage = r3InitColorStages( stage, r3_stageRestitution, 1, activeColorCount, graphColorBlocks, graphBlockCounts,
								   activeColorIndices );
		stage = r3InitStage( stage, r3_stageStoreWideImpulses, convexBlocks, convexPrepareDim.count, UINT8_MAX );
		stage = r3InitStage( stage, r3_stageStoreImpulses, meshBlocks, meshPrepareDim.count, UINT8_MAX );

		R3_ASSERT( (int)( stage - stages ) == stageCount );

		R3_ASSERT( workerCount <= R3_MAX_WORKERS );
		r3WorkerContext workerContext[R3_MAX_WORKERS];

		stepContext->graph = graph;
		stepContext->activeColorCount = activeColorCount;
		stepContext->workerCount = workerCount;
		stepContext->stageCount = stageCount;
		stepContext->stages = stages;
		stepContext->wideConstraints = wideConstraints;
		stepContext->widePrepareSpans = widePrepareSpans;
		stepContext->wideContactCount = wideContactCount;
		stepContext->overflowSpans = overflowSpans;
		stepContext->wideMeshConstraints = wideMeshConstraints;
		stepContext->wideMeshManifoldStarts = meshManifoldStarts;
		stepContext->meshPrepareSpans = meshPrepareSpans;
		stepContext->jointPrepareSpans = jointPrepareSpans;
		r3AtomicStoreU32( &stepContext->atomicSyncBits, 0 );
		r3AtomicStoreInt( &stepContext->mainClaimed, 0 );

		world->profile.solverSetup = r3GetMillisecondsAndReset( &setupTicks );
		r3TracyCZoneEnd( solver_setup );

		r3TracyCZoneNC( solve_constraints, "Solve Constraints", r3_colorIndigo, true );
		uint64_t constraintTicks = r3GetTicks();

		int jointIdCapacity = r3GetIdCapacity( &world->jointIdPool );
		int contactIdCapacity = r3GetIdCapacity( &world->contactIdPool );
		for ( int i = 0; i < workerCount; ++i )
		{
			r3TaskContext* taskContext = r3Array_Get( world->taskContexts, i );
			r3SetBitCountAndClear( &taskContext->jointStateBitSet, jointIdCapacity );
			r3SetBitCountAndClear( &taskContext->hitEventBitSet, contactIdCapacity );
			taskContext->hasHitEvents = false;

			workerContext[i].context = stepContext;
			workerContext[i].workerIndex = i;

			if ( world->taskCount < R3_MAX_TASKS )
			{
				char buffer[16];
				snprintf( buffer, sizeof( buffer ), "solve[%d]", i );
				workerContext[i].userTask =
					world->enqueueTaskFcn( &r3SolverTask, workerContext + i, world->userTaskContext, buffer );
				world->taskCount += 1;
				world->activeTaskCount += workerContext[i].userTask == NULL ? 0 : 1;
			}
			else
			{
				workerContext[i].userTask = NULL;
				r3SolverTask( workerContext + i );
			}
		}

		// The calling thread of r3World_Step also enters r3SolverTask as worker 0 and races for the
		// orchestrator slot via the CAS inside. This guarantees progress even when the user's task
		// system can't run the queued worker 0 promptly: it might schedule out of order, have fewer
		// threads than workerCount, or invert priority by parking the calling thread in finishTaskFcn.
		// Whoever wins the CAS becomes the orchestrator; the loser returns and lets the spinner-only
		// path handle workers >0.
		r3WorkerContext callerContext = { stepContext, 0, NULL };
		r3SolverTask( &callerContext );

		// Finish constraint solve
		for ( int i = 0; i < workerCount; ++i )
		{
			if ( workerContext[i].userTask != NULL )
			{
				world->finishTaskFcn( workerContext[i].userTask, world->userTaskContext );
				world->activeTaskCount -= 1;
			}
		}

		// Finish island split
		if ( splitIslandTask != NULL )
		{
			world->finishTaskFcn( splitIslandTask, world->userTaskContext );
			world->activeTaskCount -= 1;
		}
		world->splitIslandId = R3_NULL_INDEX;

		world->profile.constraints = r3GetMillisecondsAndReset( &constraintTicks );
		r3TracyCZoneEnd( solve_constraints );

		r3TracyCZoneNC( update_transforms, "Update Transforms", r3_colorMediumSeaGreen, true );
		uint64_t transformTicks = r3GetTicks();

		// Prepare the island bit set used in body finalization.
		int awakeIslandCount = awakeSet->islandSims.count;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			r3TaskContext* taskContext = world->taskContexts.data + i;
			r3Array_Clear( taskContext->sensorHits );
			r3SetBitCountAndClear( &taskContext->awakeIslandBitSet, awakeIslandCount );
			taskContext->splitIslandId = R3_NULL_INDEX;
			taskContext->splitSleepTime = 0.0f;
		}

		// Finish the user tree task that was queued earlier in the time step. This must be complete before touching the
		// broad-phase.
		if ( world->userTreeTask != NULL )
		{
			world->finishTaskFcn( world->userTreeTask, world->userTaskContext );
			world->userTreeTask = NULL;
			world->activeTaskCount -= 1;
		}

		r3ValidateNoMoved( &world->broadPhase );

		// Finalize bodies. Must happen after the constraint solver and after island splitting.
		r3ParallelFor( world, &r3FinalizeBodiesTask, awakeBodyCount, 8, stepContext, "ccd" );

		if ( stepContext->energyBudgets != NULL )
		{
			for ( int i = 0; i < awakeBodyCount; ++i )
			{
				r3AccumulateEnergyStepWork( world, stepContext->energyBudgets + i );
			}
		}

		// Free in reverse order
		if ( srNormalBlocks != NULL )
		{
			r3StackFree( &world->stack, srNormalBlocks );
		}
		r3StackFree( &world->stack, graphBlocks );
		r3StackFree( &world->stack, jointBlocks );
		r3StackFree( &world->stack, meshBlocks );
		r3StackFree( &world->stack, convexBlocks );
		r3StackFree( &world->stack, bodyBlocks );
		r3StackFree( &world->stack, stages );
		r3StackFree( &world->stack, overflow->manifoldConstraints );
		r3StackFree( &world->stack, overflow->contactConstraints );
		r3StackFree( &world->stack, wideMeshConstraints );
		r3StackFree( &world->stack, meshManifoldStarts );
		r3StackFree( &world->stack, meshLaneOrder );
		r3StackFree( &world->stack, wideConstraints );
		r3FinishRelativisticNormals( stepContext );

		world->profile.transforms = r3GetMilliseconds( transformTicks );
		r3TracyCZoneEnd( update_transforms );
	}

	// Report joint events
	{
		r3TracyCZoneNC( joint_events, "Joint Events", r3_colorPeru, true );
		uint64_t jointEventTicks = r3GetTicks();

		// Gather bits for all joints that have force/torque events
		r3BitSet* jointStateBitSet = &world->taskContexts.data[0].jointStateBitSet;
		for ( int i = 1; i < world->workerCount; ++i )
		{
			r3InPlaceUnion( jointStateBitSet, &world->taskContexts.data[i].jointStateBitSet );
		}

		{
			uint32_t wordCount = jointStateBitSet->blockCount;
			uint64_t* bits = jointStateBitSet->bits;

			r3Joint* jointArray = world->joints.data;
			uint16_t worldIndex0 = world->worldId;

			for ( uint32_t k = 0; k < wordCount; ++k )
			{
				uint64_t word = bits[k];
				while ( word != 0 )
				{
					uint32_t ctz = r3CTZ64( word );
					int jointId = (int)( 64 * k + ctz );

					R3_ASSERT( jointId < world->joints.capacity );

					r3Joint* joint = jointArray + jointId;

					R3_ASSERT( joint->setIndex == r3_awakeSet );

					r3JointEvent event = {
						.jointId =
							{
								.index1 = jointId + 1,
								.world0 = worldIndex0,
								.generation = joint->generation,
							},
						.userData = joint->userData,
					};

					r3Array_Push( world->jointEvents, event );

					// Clear the smallest set bit
					word = word & ( word - 1 );
				}
			}
		}

		world->profile.jointEvents = r3GetMilliseconds( jointEventTicks );
		r3TracyCZoneEnd( joint_events );
	}

	// Report hit events
	{
		r3TracyCZoneNC( hit_events, "Hit Events", r3_colorRosyBrown, true );
		uint64_t hitTicks = r3GetTicks();

		// Fast path: if no worker flagged any hit-event candidates during b2StoreImpulsesTask, skip entirely.
		bool anyHitEvents = false;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			if ( world->taskContexts.data[i].hasHitEvents )
			{
				anyHitEvents = true;
				break;
			}
		}

		if ( anyHitEvents )
		{
			// Union per-worker bits into worker 0's bit set.
			r3BitSet* hitEventBitSet = &world->taskContexts.data[0].hitEventBitSet;
			for ( int i = 1; i < world->workerCount; ++i )
			{
				if ( world->taskContexts.data[i].hasHitEvents )
				{
					r3InPlaceUnion( hitEventBitSet, &world->taskContexts.data[i].hitEventBitSet );
				}
			}

			float threshold = world->hitEventThreshold;
			r3Contact* contactArray = world->contacts.data;
			uint16_t worldId = world->worldId;

			uint32_t wordCount = hitEventBitSet->blockCount;
			uint64_t* bits = hitEventBitSet->bits;
			for ( uint32_t k = 0; k < wordCount; ++k )
			{
				uint64_t word = bits[k];
				while ( word != 0 )
				{
					uint32_t ctz = r3CTZ64( word );
					int contactId = (int)( 64 * k + ctz );

					r3Contact* contact = contactArray + contactId;
					R3_ASSERT( contact->setIndex == r3_awakeSet && contact->colorIndex != R3_NULL_INDEX );

					r3Shape* shapeA = r3Array_Get( world->shapes, contact->shapeIdA );
					r3Shape* shapeB = r3Array_Get( world->shapes, contact->shapeIdB );
					r3Body* bodyA = r3Array_Get( world->bodies, shapeA->bodyId );
					r3Body* bodyB = r3Array_Get( world->bodies, shapeB->bodyId );
					r3BodySim* simA = r3GetBodySim( world, bodyA );
					r3BodySim* simB = r3GetBodySim( world, bodyB );
					r3Pos midCenter = r3LerpPosition( simA->center, simB->center, 0.5f );

					r3ContactHitEvent event = { 0 };
					event.approachSpeed = threshold;

					bool found = false;
					int triangleIndex = 0;
					int manifoldCount = contact->manifoldCount;
					for ( int i = 0; i < manifoldCount; ++i )
					{
						r3Manifold* manifold = contact->manifolds + i;
						int pointCount = manifold->pointCount;
						for ( int p = 0; p < pointCount; ++p )
						{
							r3ManifoldPoint* mp = manifold->points + p;
							float approachSpeed = -mp->normalVelocity;

							// Need to check total impulse because the point may be speculative and not colliding
							if ( approachSpeed > event.approachSpeed && mp->totalNormalImpulse > 0.0f )
							{
								event.approachSpeed = approachSpeed;
								event.point = r3OffsetPos( midCenter, r3Lerp( mp->anchorA, mp->anchorB, 0.5f ) );
								event.normal = manifold->normal;
								triangleIndex = mp->triangleIndex;
								found = true;
							}
						}
					}

					if ( found == true )
					{
						event.shapeIdA = (r3ShapeId){ shapeA->id + 1, worldId, shapeA->generation };
						event.shapeIdB = (r3ShapeId){ shapeB->id + 1, worldId, shapeB->generation };

						event.contactId = (r3ContactId){
							.index1 = contact->contactId + 1,
							.world0 = worldId,
							.padding = 0,
							.generation = contact->generation,
						};

						// shapeB is never a compound today (asserted in r3CreateContact), so the
						// childIndex argument is irrelevant for it. shapeA carries the compound.
						event.userMaterialIdA = r3GetShapeUserMaterialId( shapeA, contact->childIndex, triangleIndex );
						event.userMaterialIdB = r3GetShapeUserMaterialId( shapeB, 0, triangleIndex );

						r3Array_Push( world->contactHitEvents, event );
					}

					// Clear the smallest set bit
					word = word & ( word - 1 );
				}
			}
		}

		world->profile.hitEvents = r3GetMilliseconds( hitTicks );
		r3TracyCZoneEnd( hit_events );
	}

	{
		r3TracyCZoneNC( refit_bvh, "Refit BVH", r3_colorFireBrick, true );
		uint64_t refitTicks = r3GetTicks();

		r3DynamicTree_Refit( world->broadPhase.trees + r3_kinematicBody );
		r3DynamicTree_Refit( world->broadPhase.trees + r3_dynamicBody );

		r3ValidateBroadPhase( &world->broadPhase );

		world->profile.refit = r3GetMilliseconds( refitTicks );
		r3TracyCZoneEnd( refit_bvh );
	}

	bool deferKinematicCcd = r3NeedsKinematicCcdPass( world );
	int deferredCcdBodyCount = r3AtomicLoadInt( &stepContext->deferredCcdBodyCount );
	if ( deferredCcdBodyCount > 0 )
	{
		r3TracyCZoneNC( bullets, "Bullets", r3_colorDarkGoldenRod, true );
		uint64_t bulletTicks = r3GetTicks();

		int minRange = 8;
		if ( deferKinematicCcd )
		{
			// Non-bullets read static and finalized kinematic targets. Finish their writes
			// before bullets read them as dynamic targets.
			r3DeferredCcdTask task = { stepContext, false };
			r3ParallelFor( world, &r3DeferredCcdBodyTask, deferredCcdBodyCount, minRange, &task, "kinematic CCD" );
			r3DynamicTree_Refit( world->broadPhase.trees + r3_dynamicBody );
		}
		r3DeferredCcdTask task = { stepContext, true };
		r3ParallelFor( world, &r3DeferredCcdBodyTask, deferredCcdBodyCount, minRange, &task, "bullets" );

		// Serially enlarge broad-phase proxies for bullet shapes
		r3BroadPhase* broadPhase = &world->broadPhase;
		r3DynamicTree* dynamicTree = broadPhase->trees + r3_dynamicBody;

		// Fast array access is important here
		r3Body* bodyArray = world->bodies.data;
		r3BodySim* bodySimArray = awakeSet->bodySims.data;
		r3Shape* shapeArray = world->shapes.data;

		int* deferredCcdIndices = stepContext->deferredCcdBodies;

		// This loop has non-deterministic order but it shouldn't affect the result
		for ( int i = 0; i < deferredCcdBodyCount; ++i )
		{
			r3BodySim* bulletBodySim = bodySimArray + deferredCcdIndices[i];
			if ( ( bulletBodySim->flags & r3_enlargeBulletBounds ) == 0 )
			{
				continue;
			}

			// Clear flag
			bulletBodySim->flags &= ~r3_enlargeBulletBounds;

			int bodyId = bulletBodySim->bodyId;
			R3_ASSERT( 0 <= bodyId && bodyId < world->bodies.count );
			r3Body* bulletBody = bodyArray + bodyId;

			int shapeId = bulletBody->headShapeId;
			while ( shapeId != R3_NULL_INDEX )
			{
				r3Shape* shape = shapeArray + shapeId;

				int proxyKey = shape->proxyKey;
				int proxyId = R3_PROXY_ID( proxyKey );
				R3_VALIDATE( R3_PROXY_TYPE( proxyKey ) == r3_dynamicBody );

				r3AABB treeAABB = r3DynamicTree_GetAABB( dynamicTree, proxyId );
				r3AABB shapeFatAABB = world->fatAABBs.data[shapeId];

				if ( r3AABB_Contains( treeAABB, shapeFatAABB ) == false )
				{
					r3DynamicTree_EnlargeProxy( dynamicTree, proxyId, shapeFatAABB );
				}

				shapeId = shape->nextShapeId;
			}
		}

		world->profile.bullets = r3GetMilliseconds( bulletTicks );
		r3TracyCZoneEnd( bullets );
	}
	if ( deferKinematicCcd )
	{
		for ( int i = 0; i < awakeBodyCount; ++i )
		{
			r3BodySim* sim = awakeSet->bodySims.data + i;
			if ( world->bodies.data[sim->bodyId].type == r3_kinematicBody )
			{
				sim->center0 = sim->center;
				sim->rotation0 = sim->transform.q;
			}
		}
	}

	if ( stepContext->impactDrifts != NULL )
	{
		r3StackFree( &world->stack, stepContext->impactDrifts );
	}
	if ( stepContext->energyBudgets != NULL )
	{
		r3StackFree( &world->stack, stepContext->energyBudgets );
	}
	r3StackFree( &world->stack, stepContext->deferredCcdBodies );
	stepContext->deferredCcdBodies = NULL;
	r3AtomicStoreInt( &stepContext->deferredCcdBodyCount, 0 );

	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3RelativityFallbackEntry* entry =
			world->relativityFallbackReport.entries + r3_fallbackContinuousPoseClamp;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			const r3RelativityFallbackEntry* local =
				&world->taskContexts.data[i].continuousFallback;
			entry->classicalCount += local->classicalCount;
			entry->skippedCount += local->skippedCount;
			if ( local->shapeIdA.index1 != 0 &&
				 r3FallbackPairPrecedes( local->shapeIdA, local->shapeIdB, entry ) )
			{
				entry->shapeIdA = local->shapeIdA;
				entry->shapeIdB = local->shapeIdB;
			}
		}
	}

	// Report sensor hits. This may include bullets sensor hits.
	{
		r3TracyCZoneNC( sensor_hits, "Sensor Hits", r3_colorPowderBlue, true );
		uint64_t sensorHitTicks = r3GetTicks();

		int workerCount = world->workerCount;
		R3_ASSERT( workerCount == world->taskContexts.count );

		for ( int i = 0; i < workerCount; ++i )
		{
			r3TaskContext* taskContext = world->taskContexts.data + i;
			int hitCount = taskContext->sensorHits.count;
			r3SensorHit* hits = taskContext->sensorHits.data;

			for ( int j = 0; j < hitCount; ++j )
			{
				r3SensorHit hit = hits[j];
				r3Shape* sensorShape = r3Array_Get( world->shapes, hit.sensorId );
				r3Shape* visitor = r3Array_Get( world->shapes, hit.visitorId );

				r3Sensor* sensor = r3Array_Get( world->sensors, sensorShape->sensorIndex );
				r3Visitor shapeRef = {
					.shapeId = hit.visitorId,
					.generation = visitor->generation,
				};
				r3Array_Push( sensor->hits, shapeRef );
			}
		}

		world->profile.sensorHits = r3GetMilliseconds( sensorHitTicks );
		r3TracyCZoneEnd( sensor_hits );
	}

	// Island sleeping
	// This must be done last because putting islands to sleep invalidates the enlarged body bits.
	// todo_erin figure out how to do this in parallel with tree refit
	if ( world->enableSleep == true )
	{
		r3TracyCZoneNC( sleep_islands, "Island Sleep", r3_colorLightSlateGray, true );
		uint64_t sleepTicks = r3GetTicks();

		// Collect split island candidate for the next time step. No need to split if sleeping is disabled.
		R3_ASSERT( world->splitIslandId == R3_NULL_INDEX );
		float splitSleepTimer = 0.0f;
		for ( int i = 0; i < world->workerCount; ++i )
		{
			r3TaskContext* taskContext = world->taskContexts.data + i;
			if ( taskContext->splitIslandId != R3_NULL_INDEX && taskContext->splitSleepTime >= splitSleepTimer )
			{
				R3_ASSERT( taskContext->splitSleepTime > 0.0f );

				// Tie breaking for determinism. Largest island id wins. Needed due to work stealing.
				if ( taskContext->splitSleepTime == splitSleepTimer && taskContext->splitIslandId < world->splitIslandId )
				{
					continue;
				}

				world->splitIslandId = taskContext->splitIslandId;
				splitSleepTimer = taskContext->splitSleepTime;
			}
		}

		r3BitSet* awakeIslandBitSet = &world->taskContexts.data[0].awakeIslandBitSet;
		for ( int i = 1; i < world->workerCount; ++i )
		{
			r3InPlaceUnion( awakeIslandBitSet, &world->taskContexts.data[i].awakeIslandBitSet );
		}

		// Need to process in reverse because this moves islands to sleeping solver sets.
		r3IslandSim* islands = awakeSet->islandSims.data;
		int count = awakeSet->islandSims.count;
		for ( int islandIndex = count - 1; islandIndex >= 0; islandIndex -= 1 )
		{
			if ( r3GetBit( awakeIslandBitSet, islandIndex ) == true )
			{
				// this island is still awake
				continue;
			}

			r3IslandSim* island = islands + islandIndex;
			int islandId = island->islandId;

			r3TrySleepIsland( world, islandId );
		}

		r3ValidateSolverSets( world );

		world->profile.sleepIslands = r3GetMilliseconds( sleepTicks );
		r3TracyCZoneEnd( sleep_islands );
	}
	r3FinishSleepingImpacts( stepContext );
}
