// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_constraint.h"

#include "body.h"
#include "joint.h"
#include "math_internal.h"
#include "physics_world.h"
#include "relativistic_geometry.h"
#include "relativistic_solver.h"
#include "solver.h"

r3MomentumBody r3MakeMomentumBody( r3StepContext* context, int bodyId )
{
	r3Body* body = context->world->bodies.data + bodyId;
	r3MomentumBody result = { .body = body };
	if ( body->type != r3_staticBody )
	{
		result.sim = context->sims + body->localIndex;
		result.state = context->states + body->localIndex;
	}

	return result;
}

void r3SyncMomentumBody( r3World* world, r3MomentumBody* side )
{
	if ( side->body->type == r3_dynamicBody )
	{
		r3SyncRelativisticSolverVelocity( world, side->body, side->sim, side->state );
		side->restMomentum =
			r3BodyMomentumMass( side->body, side->sim, world->speedOfLight ) * world->speedOfLight;
	}
}

static r3Vec3d r3LockContactSpin( uint32_t flags, r3Vec3d v )
{
	v.x = ( flags & r3_lockAngularX ) ? 0.0 : v.x;
	v.y = ( flags & r3_lockAngularY ) ? 0.0 : v.y;
	v.z = ( flags & r3_lockAngularZ ) ? 0.0 : v.z;
	return v;
}

static r3AngularImpulseAxis r3MakeTorqueAxis( const r3MomentumBody* side, r3Vec3d torque )
{
	if ( side->state == NULL )
	{
		return (r3AngularImpulseAxis){ 0 };
	}

	if ( side->restMomentum == 0.0 )
	{
		// Kinematic spin is prescribed per unit lab time.
		return (r3AngularImpulseAxis){ .torque = torque, .inverseGamma = 1.0 };
	}

	uint32_t flags = side->state->flags;
	r3AngularImpulseAxis result = {
		.torque = r3LockContactSpin( flags, torque ),
		.inverseGamma = side->restMomentum / side->sim->momentum.w,
	};
	r3Quat pose = r3MulQuat( side->state->deltaRotation, side->sim->transform.q );
	r3Matrix3 inverseInertia = r3RotateInertia( pose, side->sim->invInertiaLocal );
	result.spinDelta = r3LockContactSpin(
		flags, r3ToVec3d( r3MulMV( inverseInertia, r3Vec3From3d( result.torque ) ) ) );
	return result;
}

r3AngularImpulseAxis r3MakeAngularImpulseAxis( const r3World* world, const r3MomentumBody* side,
											   r3Vec3 anchor, r3Vec3d direction )
{
	r3Vec3d arm = r3ToVec3d( anchor );
	if ( side->restMomentum > 0.0 )
	{
		r3Contraction contraction = r3GetBodyContraction( world, side->body, side->sim );
		arm = r3RemoveContraction( contraction, arm );
		direction = r3ApplyContraction( contraction, direction );
	}
	return r3MakeTorqueAxis( side, r3Cross3d( arm, direction ) );
}

static double r3AngularContactDerivative( const r3AngularImpulseAxis* angular )
{
	return angular->inverseGamma * r3Dot3d( angular->torque, angular->spinDelta );
}

static double r3AngularContactSpeed( const r3MomentumBody* side,
									 const r3AngularImpulseAxis* angular )
{
	return side->state != NULL
			   ? angular->inverseGamma *
					 r3Dot3d( angular->torque, r3ToVec3d( side->state->angularVelocity ) )
			   : 0.0;
}

r3Vec4d r3ConstraintMomentum( const r3MomentumBody* side, r3Vec3d delta )
{
	if ( side->sim == NULL )
	{
		return (r3Vec4d){ 0 };
	}

	r3Vec4d old = side->sim->momentum;
	if ( side->restMomentum == 0.0 || ( delta.x == 0.0 && delta.y == 0.0 && delta.z == 0.0 ) )
	{
		return old;
	}

	r3Vec3d p = r3Add3d( r3SpatialMomentum( old ), delta );
	return (r3Vec4d){ p.x, p.y, p.z, hypot( r3Length3d( p ), side->restMomentum ) };
}

double r3MomentumAxisProjection( r3Vec4d p, r3Vec3d normal, double c )
{
	return p.w > 0.0 ? c * r3Dot3d( r3SpatialMomentum( p ), normal ) / p.w : 0.0;
}

static double r3NormalDerivative( r3Vec4d p, double speed, double restMomentum, double c )
{
	double beta = speed / c;
	return restMomentum > 0.0 ? ( c / p.w ) * ( 1.0 - beta ) * ( 1.0 + beta ) : 0.0;
}

double r3MomentumAxisSpeed( const r3MomentumAxis* row, double impulse, double c,
							double* derivative )
{
	r3Vec3d p = r3Scale3d( impulse, row->normal );
	r3Vec4d a = r3ConstraintMomentum( &row->a, r3Scale3d( -1.0, p ) );
	r3Vec4d b = r3ConstraintMomentum( &row->b, p );
	double va = r3MomentumAxisProjection( a, row->normal, c );
	double vb = r3MomentumAxisProjection( b, row->normal, c );
	double angularDerivative =
		r3AngularContactDerivative( &row->angularA ) + r3AngularContactDerivative( &row->angularB );
	*derivative = r3NormalDerivative( a, va, row->a.restMomentum, c ) +
				  r3NormalDerivative( b, vb, row->b.restMomentum, c ) + angularDerivative;
	return vb - va + r3AngularContactSpeed( &row->b, &row->angularB ) -
		   r3AngularContactSpeed( &row->a, &row->angularA ) + impulse * angularDerivative;
}

void r3ApplyBodyAxisImpulse( const r3MomentumBody* side, const r3AngularImpulseAxis* angular,
							 r3Vec3d direction, double impulse, double c )
{
	if ( side->restMomentum > 0.0 )
	{
		side->sim->momentum = r3ConstraintMomentum( side, r3Scale3d( impulse, direction ) );
		side->state->linearVelocity = r3SolverVelocityFromMomentum( side->sim->momentum, c );
		side->state->angularVelocity =
			r3Add( side->state->angularVelocity,
				   r3Vec3From3d( r3Scale3d( impulse, angular->spinDelta ) ) );
	}
}

void r3ApplyMomentumAxisImpulse( const r3MomentumAxis* row, double impulse, double c )
{
	if ( impulse == 0.0 )
	{
		return;
	}

	r3ApplyBodyAxisImpulse( &row->a, &row->angularA, row->normal, -impulse, c );
	r3ApplyBodyAxisImpulse( &row->b, &row->angularB, row->normal, impulse, c );
}

// The endpoints are the impulses that put the body's spatial momentum on the
// speed-cap sphere. Intersect the ranges so the two sides receive opposite impulses.
static void r3RestrictBodyImpulse( const r3World* world, const r3MomentumBody* side,
								   r3Vec3d direction, double* lower, double* upper )
{
	if ( side->restMomentum == 0.0 )
	{
		return;
	}

	double limit = side->restMomentum * r3ProperSpeedLimit( world->speedOfLight, world->maxGamma,
															world->maxLinearSpeed );
	r3Vec3d p = r3SpatialMomentum( side->sim->momentum );
	double projection = r3Dot3d( p, direction );
	r3Vec3d transverse = r3Sub3d( p, r3Scale3d( projection, direction ) );
	double available = sqrt( fmax( 0.0, limit * limit - r3Dot3d( transverse, transverse ) ) );
	available = fmax( available, fabs( projection ) );
	*lower = fmax( *lower, -available - projection );
	*upper = fmin( *upper, available - projection );
}

void r3MomentumAxisLimits( const r3World* world, const r3MomentumAxis* row, double* lower,
						   double* upper )
{
	if ( r3Dot3d( row->normal, row->normal ) == 0.0 )
	{
		return;
	}
	r3RestrictBodyImpulse( world, &row->a, r3Scale3d( -1.0, row->normal ), lower, upper );
	r3RestrictBodyImpulse( world, &row->b, row->normal, lower, upper );
}

double r3SolveMomentumAxis( const r3MomentumAxis* row, double c, double target, double compliance,
							double lower, double upper )
{
	double derivative;
	if ( r3Dot3d( row->normal, row->normal ) == 0.0 )
	{
		double speed = r3MomentumAxisSpeed( row, 0.0, c, &derivative );
		double slope = derivative + compliance;
		double impulse = slope > 0.0 ? ( target - speed ) / slope : 0.0;
		return fmin( upper, fmax( lower, impulse ) );
	}

	if ( r3MomentumAxisSpeed( row, lower, c, &derivative ) + compliance * lower >= target )
	{
		return lower;
	}
	if ( r3MomentumAxisSpeed( row, upper, c, &derivative ) + compliance * upper <= target )
	{
		return upper;
	}

	double impulse = fmin( upper, fmax( lower, 0.0 ) );
	double tolerance = 1.0e-9 * ( 1.0 + fabs( target ) );
	for ( int i = 0; i < 40; ++i )
	{
		double error =
			r3MomentumAxisSpeed( row, impulse, c, &derivative ) + compliance * impulse - target;
		if ( fabs( error ) <= tolerance )
		{
			break;
		}

		if ( error > 0.0 )
		{
			upper = impulse;
		}
		else
		{
			lower = impulse;
		}

		double slope = derivative + compliance;
		double candidate = slope > 0.0 ? impulse - error / slope : impulse;
		impulse = lower < candidate && candidate < upper ? candidate : 0.5 * ( lower + upper );
	}
	return impulse;
}

bool r3UsesMomentumJoint( const r3World* world, const r3JointSim* base )
{
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return false;
	}

	const r3Body* a = world->bodies.data + base->bodyIdA;
	const r3Body* b = world->bodies.data + base->bodyIdB;
	uint32_t linearLocks = r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ;
	return ( ( a->flags | b->flags ) & linearLocks ) == 0 &&
		   ( a->type != r3_dynamicBody || a->mass > 0.0f ) &&
		   ( b->type != r3_dynamicBody || b->mass > 0.0f );
}

static r3Quat r3MomentumPose( const r3BodySim* sim, const r3BodyState* state )
{
	return state != NULL ? r3MulQuat( state->deltaRotation, sim->transform.q ) : sim->transform.q;
}

r3Vec3 r3MomentumAnchor( const r3World* world, const r3Body* body, const r3BodySim* sim,
						 const r3BodyState* state, r3Vec3 localAnchor )
{
	r3Quat pose = r3MomentumPose( sim, state );
	r3Vec3 arm = r3RotateVector( pose, r3Sub( localAnchor, sim->localCenter ) );
	r3Contraction contraction = r3GetBodyContraction( world, body, sim );
	return r3Vec3From3d( r3ApplyContraction( contraction, r3ToVec3d( arm ) ) );
}

r3MomentumJoint r3MakeMomentumJoint( const r3JointSim* base, r3StepContext* context )
{
	r3World* world = context->world;
	r3MomentumJoint joint = { 0 };
	joint.row.a = r3MakeMomentumBody( context, base->bodyIdA );
	joint.row.b = r3MakeMomentumBody( context, base->bodyIdB );
	r3MomentumBody* a = &joint.row.a;
	r3MomentumBody* b = &joint.row.b;
	r3SyncMomentumBody( world, a );
	r3SyncMomentumBody( world, b );
	const r3BodySim* simA = r3GetBodySim( world, a->body );
	const r3BodySim* simB = r3GetBodySim( world, b->body );
	joint.armA = r3MomentumAnchor( world, a->body, simA, a->state, base->localFrameA.p );
	joint.armB = r3MomentumAnchor( world, b->body, simB, b->state, base->localFrameB.p );
	joint.frameA = r3MulQuat( r3MomentumPose( simA, a->state ), base->localFrameA.q );
	joint.frameB = r3MulQuat( r3MomentumPose( simB, b->state ), base->localFrameB.q );
	r3Vec3 deltaA = a->state != NULL ? a->state->deltaPosition : r3Vec3_zero;
	r3Vec3 deltaB = b->state != NULL ? b->state->deltaPosition : r3Vec3_zero;
	r3Vec3d centerDelta = { (double)simB->center.x - simA->center.x,
							(double)simB->center.y - simA->center.y,
							(double)simB->center.z - simA->center.z };
	r3Vec3 delta = r3Sub( r3Add( joint.armB, deltaB ), r3Add( joint.armA, deltaA ) );
	joint.separation = r3Add3d( centerDelta, r3ToVec3d( delta ) );
	return joint;
}

void r3SetMomentumJointLinearAxis( r3MomentumJoint* joint, const r3World* world, r3Vec3d direction )
{
	joint->row.normal = direction;
	joint->row.angularA = r3MakeAngularImpulseAxis( world, &joint->row.a, joint->armA, direction );
	joint->row.angularB = r3MakeAngularImpulseAxis( world, &joint->row.b, joint->armB, direction );
}

void r3SetMomentumJointAngularAxis( r3MomentumJoint* joint, r3Vec3d direction )
{
	joint->row.normal = (r3Vec3d){ 0 };
	joint->row.angularA = r3MakeTorqueAxis( &joint->row.a, direction );
	joint->row.angularB = r3MakeTorqueAxis( &joint->row.b, direction );
}

double r3WarmStartMomentumJointAxis( const r3World* world, const r3MomentumAxis* row,
									 double cached )
{
	double lower = -FLT_MAX;
	double upper = FLT_MAX;
	r3MomentumAxisLimits( world, row, &lower, &upper );
	double impulse = fmin( upper, fmax( lower, cached ) );
	r3ApplyMomentumAxisImpulse( row, impulse, world->speedOfLight );
	return impulse;
}

double r3SolveMomentumJointAxis( const r3World* world, const r3MomentumAxis* row, double previous,
								 double target, r3Softness softness, double minImpulse,
								 double maxImpulse )
{
	double c = world->speedOfLight;
	double derivative;
	r3MomentumAxisSpeed( row, 0.0, c, &derivative );
	if ( derivative <= 0.0 || softness.massScale <= 0.0f )
	{
		return previous;
	}

	double lower = -FLT_MAX;
	double upper = FLT_MAX;
	r3MomentumAxisLimits( world, row, &lower, &upper );
	// If the speed cap prevents removing a cached impulse in full, relax
	// the cache as far as the shared momentum bound allows.
	lower = fmin( upper, fmax( lower, minImpulse - previous ) );
	upper = fmax( lower, fmin( upper, maxImpulse - previous ) );
	double compliance = derivative * softness.impulseScale / softness.massScale;
	double impulse =
		r3SolveMomentumAxis( row, c, target - compliance * previous, compliance, lower, upper );
	r3ApplyMomentumAxisImpulse( row, impulse, c );
	return previous + impulse;
}

r3Vec3 r3MomentumJointRotationError( const r3MomentumJoint* joint )
{
	r3Quat relative = r3MulQuat( joint->frameB, r3Conjugate( joint->frameA ) );
	return r3DeltaQuatToRotation( r3Quat_identity, relative );
}

static void r3SetMomentumJointAxis( r3MomentumJoint* joint, const r3World* world, r3Vec3d direction,
									bool angular )
{
	if ( angular )
	{
		r3SetMomentumJointAngularAxis( joint, direction );
	}
	else
	{
		r3SetMomentumJointLinearAxis( joint, world, direction );
	}
}

r3Vec3 r3WarmStartMomentumJointVector( r3MomentumJoint* joint, const r3World* world, r3Vec3 impulse,
									   bool angular, double limit )
{
	r3Vec3d requested = r3ToVec3d( impulse );
	double length = r3Length3d( requested );
	if ( length == 0.0 || limit == 0.0 )
	{
		return r3Vec3_zero;
	}

	r3Vec3d direction = r3Scale3d( 1.0 / length, requested );
	r3SetMomentumJointAxis( joint, world, direction, angular );
	double applied = r3WarmStartMomentumJointAxis( world, &joint->row, fmin( limit, length ) );
	return r3Vec3From3d( r3Scale3d( applied, direction ) );
}

typedef struct r3MomentumAndSpin
{
	r3Vec4d momentum;
	r3Vec3 spin;
} r3MomentumAndSpin;

static r3MomentumAndSpin r3SaveMomentumAndSpin( const r3MomentumBody* side )
{
	if ( side->restMomentum == 0.0 )
	{
		return (r3MomentumAndSpin){ 0 };
	}
	return (r3MomentumAndSpin){ side->sim->momentum, side->state->angularVelocity };
}

static void r3RestoreMomentumAndSpin( const r3MomentumBody* side, r3MomentumAndSpin saved,
									  double c )
{
	if ( side->restMomentum > 0.0 )
	{
		side->sim->momentum = saved.momentum;
		side->state->linearVelocity = r3SolverVelocityFromMomentum( saved.momentum, c );
		side->state->angularVelocity = saved.spin;
	}
}

r3Vec3 r3SolveMomentumJointVector( r3MomentumJoint* joint, const r3World* world, r3Vec3 previous,
								   r3Vec3d target, r3Softness softness, bool angular, double limit )
{
	const r3Vec3d axes[3] = { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };
	r3MomentumAndSpin savedA = r3SaveMomentumAndSpin( &joint->row.a );
	r3MomentumAndSpin savedB = r3SaveMomentumAndSpin( &joint->row.b );
	double values[3] = { previous.x, previous.y, previous.z };
	for ( int i = 0; i < 3; ++i )
	{
		r3SetMomentumJointAxis( joint, world, axes[i], angular );
		values[i] =
			r3SolveMomentumJointAxis( world, &joint->row, values[i], r3Dot3d( target, axes[i] ),
									  softness, -FLT_MAX, FLT_MAX );
	}

	r3Vec3d result = { values[0], values[1], values[2] };
	double length = r3Length3d( result );
	if ( length <= limit )
	{
		return r3Vec3From3d( result );
	}

	// Project the total force or torque onto its spherical limit before
	// applying the actual increment. The velocity trials are side-effect free.
	r3RestoreMomentumAndSpin( &joint->row.a, savedA, world->speedOfLight );
	r3RestoreMomentumAndSpin( &joint->row.b, savedB, world->speedOfLight );
	r3Vec3 projected = r3Vec3From3d( r3Scale3d( limit / length, result ) );
	r3Vec3 delta = r3Sub( projected, previous );
	r3Vec3 applied = r3WarmStartMomentumJointVector( joint, world, delta, angular, FLT_MAX );
	return r3Add( previous, applied );
}
