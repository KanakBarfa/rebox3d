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

r3AngularImpulseAxis r3MakeTorqueAxis( const r3MomentumBody* side, r3Vec3d torque )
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
	if ( side->sim != NULL )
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

static inline r3Vec4d r3ComputeConstraintMomentum( const r3MomentumBody* side, r3Vec3d delta )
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

	// Lab-fixed motion locks act as guide reactions through the center.
	if ( ( side->state->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
	{
		delta = r3ApplyLinearMotionLocks( side->state->flags, delta );
		if ( delta.x == 0.0 && delta.y == 0.0 && delta.z == 0.0 )
		{
			return old;
		}
	}
	r3Vec3d p = r3Add3d( r3SpatialMomentum( old ), delta );
	double p2 = r3Dot3d( p, p );
	double w2 = p2 + side->restMomentum * side->restMomentum;
	// Solver trials usually have a normal, finite squared norm. Use a single square root
	// there and retain the scaled norm for the exceptional range.
	double w = w2 >= DBL_MIN && isfinite( w2 ) ? sqrt( w2 ) : hypot( sqrt( p2 ), side->restMomentum );
	return (r3Vec4d){ p.x, p.y, p.z, w };
}

r3Vec4d r3ConstraintMomentum( const r3MomentumBody* side, r3Vec3d delta )
{
	return r3ComputeConstraintMomentum( side, delta );
}

double r3MomentumAxisProjection( r3Vec4d p, r3Vec3d normal, double c )
{
	return p.w > 0.0 ? c * r3Dot3d( r3SpatialMomentum( p ), normal ) / p.w : 0.0;
}

static double r3NormalDerivative( const r3MomentumBody* side, r3Vec4d p, r3Vec3d direction,
								  double speed, double c )
{
	if ( side->restMomentum == 0.0 || r3Dot3d( direction, direction ) == 0.0 )
	{
		return 0.0;
	}
	double beta = speed / c;
	if ( ( side->state->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) == 0 )
	{
		return ( c / p.w ) * ( 1.0 - beta ) * ( 1.0 + beta );
	}
	r3Vec3d allowed = r3ApplyLinearMotionLocks( side->state->flags, direction );
	double lengthSquared = r3Dot3d( allowed, allowed );
	return ( c / p.w ) * fmax( 0.0, lengthSquared - beta * beta );
}

double r3MomentumAxisSpeed( const r3MomentumAxis* row, double impulse, double c,
							double* derivative )
{
	r3Vec3d p = r3Scale3d( impulse, row->normal );
	r3Vec4d a = r3ComputeConstraintMomentum( &row->a, r3Scale3d( -1.0, p ) );
	r3Vec4d b = r3ComputeConstraintMomentum( &row->b, p );
	double va = r3MomentumAxisProjection( a, row->normal, c );
	double vb = r3MomentumAxisProjection( b, row->normal, c );
	double angularDerivative =
		r3AngularContactDerivative( &row->angularA ) + r3AngularContactDerivative( &row->angularB );
	*derivative = r3NormalDerivative( &row->a, a, row->normal, va, c ) +
				  r3NormalDerivative( &row->b, b, row->normal, vb, c ) + angularDerivative;
	return vb - va + r3AngularContactSpeed( &row->b, &row->angularB ) -
		   r3AngularContactSpeed( &row->a, &row->angularA ) + impulse * angularDerivative;
}

typedef struct r3NormalTrialBody
{
	double projected;
	double norm;
	double axisSquared;
} r3NormalTrialBody;

static inline r3NormalTrialBody r3MakeNormalTrialBody( const r3MomentumBody* side,
													   r3Vec3d direction, double directionSquared )
{
	if ( side->sim == NULL )
	{
		return (r3NormalTrialBody){ 0 };
	}

	r3Vec4d momentum = side->sim->momentum;
	double projected = r3Dot3d( r3SpatialMomentum( momentum ), direction );
	double axisSquared = 0.0;
	if ( side->restMomentum > 0.0 )
	{
		axisSquared = directionSquared;
		if ( ( side->state->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
		{
			r3Vec3d axis = r3ApplyLinearMotionLocks( side->state->flags, direction );
			axisSquared = r3Dot3d( axis, axis );
		}
	}
	return (r3NormalTrialBody){ projected, momentum.w, axisSquared };
}

typedef struct r3NormalTrial
{
	const r3MomentumAxis* row;
	r3NormalTrialBody a, b;
	double angularDerivative;
	double constantSpeed;
	double c;
} r3NormalTrial;

static inline double r3InitialNormalSpeed( const r3NormalTrialBody* body, double c, double* slope )
{
	if ( body->norm == 0.0 )
	{
		return 0.0;
	}
	// Keep velocity ratios finite even for a subnormal mass shell.
	double inverseNorm = body->norm >= DBL_MIN ? 1.0 / body->norm : 0.0;
	double beta = inverseNorm > 0.0 ? body->projected * inverseNorm : body->projected / body->norm;
	double gradient = body->axisSquared - beta * beta;
	if ( gradient > 0.0 )
	{
		double rate = inverseNorm > 0.0 ? c * inverseNorm : c / body->norm;
		*slope += rate * gradient;
	}
	return c * beta;
}

static inline bool r3SampleNormalTrialBody( const r3NormalTrialBody* body, double impulse, double c,
											double* speed, double* slope )
{
	if ( body->axisSquared == 0.0 )
	{
		return true;
	}

	// Expand |p + j n|² around the current mass shell. Most Newton
	// trials are small. Rebuild from spatial momentum if subtracting
	// a large correction would lose the transverse term.
	double projected = body->projected + impulse * body->axisSquared;
	double base = body->norm * body->norm;
	double squared = base + impulse * ( projected + body->projected );
	if ( base < DBL_MIN || squared < 0.5 * base || !isfinite( squared ) )
	{
		return false;
	}
	double inverseNorm = 1.0 / sqrt( squared );
	double beta = projected * inverseNorm;
	*speed += c * beta;
	double gradient = body->axisSquared - beta * beta;
	*slope += ( c * inverseNorm ) * ( gradient > 0.0 ? gradient : 0.0 );
	return true;
}

static double r3NormalTrialSpeed( const r3NormalTrial* trial, double impulse, double* derivative )
{
	double speed = trial->constantSpeed + impulse * trial->angularDerivative;
	double slope = trial->angularDerivative;
	if ( !r3SampleNormalTrialBody( &trial->a, impulse, trial->c, &speed, &slope ) ||
		 !r3SampleNormalTrialBody( &trial->b, impulse, trial->c, &speed, &slope ) )
	{
		return r3MomentumAxisSpeed( trial->row, impulse, trial->c, derivative );
	}
	*derivative = slope;
	return speed;
}

double r3SolveNormalImpulse( const r3MomentumAxis* row, double accumulated, double target,
							 double c )
{
	// Fix the axis and angular terms for this row solve. The signed
	// projections account for the opposite impulse on each endpoint.
	double directionSquared = r3Dot3d( row->normal, row->normal );
	r3NormalTrial trial = {
		.row = row,
		.a = r3MakeNormalTrialBody( &row->a, r3Scale3d( -1.0, row->normal ), directionSquared ),
		.b = r3MakeNormalTrialBody( &row->b, row->normal, directionSquared ),
		.c = c,
		.angularDerivative = r3AngularContactDerivative( &row->angularA ) +
							 r3AngularContactDerivative( &row->angularB ),
		.constantSpeed = r3AngularContactSpeed( &row->b, &row->angularB ) -
						 r3AngularContactSpeed( &row->a, &row->angularA ),
	};
	double derivative = trial.angularDerivative;
	double speedA = r3InitialNormalSpeed( &trial.a, c, &derivative );
	double speedB = r3InitialNormalSpeed( &trial.b, c, &derivative );
	double speed = ( speedA + speedB ) + trial.constantSpeed;
	double tolerance = 1.0e-10 * ( 1.0 + fabs( target ) );
	if ( fabs( speed - target ) <= tolerance || derivative <= 0.0 ||
		 ( speed > target && accumulated == 0.0 ) )
	{
		return 0.0;
	}
	trial.constantSpeed += ( trial.a.axisSquared == 0.0 ? speedA : 0.0 ) +
						   ( trial.b.axisSquared == 0.0 ? speedB : 0.0 );

	double guess = ( target - speed ) / derivative;
	double lower = -accumulated;
	double upper = 0.0;
	double impulse, error;
	if ( guess > 0.0 )
	{
		lower = 0.0;
		upper = guess;
		// Most support impulses have a good initial Newton estimate.
		// Try a second nearby estimate before expanding the bracket.
		for ( int i = 0;; ++i )
		{
			error = r3NormalTrialSpeed( &trial, upper, &derivative ) - target;
			if ( fabs( error ) <= tolerance || error >= 0.0 )
			{
				break;
			}
			if ( i == 24 )
			{
				// No reachable root along this row. Position recovery is separate.
				return 0.0;
			}
			double next = i == 0 && derivative > 0.0 ? upper - error / derivative : 0.0;
			lower = upper;
			upper = upper < next && next < 2.0 * upper ? next : 2.0 * upper;
		}
		impulse = upper;
	}
	else
	{
		impulse = guess > lower ? guess : lower;
		error = r3NormalTrialSpeed( &trial, impulse, &derivative ) - target;
		if ( error > tolerance && impulse != lower &&
			 r3NormalTrialSpeed( &trial, lower, &(double){ 0.0 } ) >= target )
		{
			return lower;
		}
		if ( impulse == lower && error >= 0.0 )
		{
			return lower;
		}
	}

	for ( int i = 0; i < 20 && fabs( error ) > tolerance; ++i )
	{
		if ( error > 0.0 )
		{
			upper = impulse;
		}
		else
		{
			lower = impulse;
		}
		double next = derivative > 0.0 ? impulse - error / derivative : lower;
		impulse = lower < next && next < upper ? next : 0.5 * ( lower + upper );
		error = r3NormalTrialSpeed( &trial, impulse, &derivative ) - target;
	}
	return impulse;
}

static void r3ApplyConstraintImpulse( const r3MomentumBody* side,
									  const r3AngularImpulseAxis* angular, r3Vec3d direction,
									  double impulse )
{
	side->sim->momentum = r3ComputeConstraintMomentum( side, r3Scale3d( impulse, direction ) );
	side->state->angularVelocity = r3Add(
		side->state->angularVelocity, r3Vec3From3d( r3Scale3d( impulse, angular->spinDelta ) ) );
}

void r3ApplyBodyAxisImpulse( const r3MomentumBody* side, const r3AngularImpulseAxis* angular,
							 r3Vec3d direction, double impulse, double c )
{
	if ( side->restMomentum > 0.0 )
	{
		r3ApplyConstraintImpulse( side, angular, direction, impulse );
		side->state->linearVelocity = r3SolverVelocityFromMomentum( side->sim->momentum, c );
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

void r3ApplyNormalImpulse( const r3MomentumAxis* row, double impulse )
{
	if ( impulse == 0.0 )
	{
		return;
	}
	if ( row->a.restMomentum > 0.0 )
	{
		r3ApplyConstraintImpulse( &row->a, &row->angularA, row->normal, -impulse );
	}
	if ( row->b.restMomentum > 0.0 )
	{
		r3ApplyConstraintImpulse( &row->b, &row->angularB, row->normal, impulse );
	}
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

	double length = 1.0;
	if ( ( side->state->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) != 0 )
	{
		direction = r3ApplyLinearMotionLocks( side->state->flags, direction );
		length = r3Length3d( direction );
		if ( length == 0.0 )
		{
			return;
		}
		direction = r3Scale3d( 1.0 / length, direction );
	}
	double limit = side->restMomentum * r3ProperSpeedLimit( world->speedOfLight, world->maxGamma,
															world->maxLinearSpeed );
	r3Vec3d p = r3SpatialMomentum( side->sim->momentum );
	double projection = r3Dot3d( p, direction );
	r3Vec3d transverse = r3Sub3d( p, r3Scale3d( projection, direction ) );
	double available = sqrt( fmax( 0.0, limit * limit - r3Dot3d( transverse, transverse ) ) );
	available = fmax( available, fabs( projection ) );
	*lower = fmax( *lower, ( -available - projection ) / length );
	*upper = fmin( *upper, ( available - projection ) / length );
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

uint32_t r3MomentumJointFallbackReasons( const r3World* world, const r3JointSim* base )
{
	switch ( base->type )
	{
		case r3_filterJoint:
			return 0;
		case r3_parallelJoint:
		case r3_distanceJoint:
		case r3_motorJoint:
		case r3_prismaticJoint:
		case r3_revoluteJoint:
		case r3_sphericalJoint:
		case r3_weldJoint:
		case r3_wheelJoint:
		case r3_moverJoint:
		case r3_pogoJoint:
			break;
		default:
			return 1u << r3_fallbackJointUnsupportedType;
	}

	const r3Body* a = world->bodies.data + base->bodyIdA;
	const r3Body* b = world->bodies.data + base->bodyIdB;
	uint32_t reasons = 0;
	if ( ( a->type == r3_dynamicBody && a->mass <= 0.0f ) ||
		 ( b->type == r3_dynamicBody && b->mass <= 0.0f ) )
	{
		reasons |= 1u << r3_fallbackJointMasslessBody;
	}
	return reasons;
}

bool r3UsesClassicalJointResponse( const r3World* world, const r3JointSim* base )
{
	return r3AllowsClassicalResponse( world->relativityMode, world->relativityFallbackPolicy ) &&
		   ( world->relativityMode == r3_relativityOff ||
			 base->solverPath == r3_jointSolverClassical );
}

bool r3UsesMomentumJoint( const r3World* world, const r3JointSim* base )
{
	return world->relativityMode == r3_relativitySpecial &&
		   r3MomentumJointFallbackReasons( world, base ) == 0;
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

static r3MomentumJoint r3BuildMomentumJoint( r3World* world, const r3JointSim* base,
											 r3MomentumBody a, r3MomentumBody b, bool stepping )
{
	r3MomentumJoint joint = { .row = { .a = a, .b = b } };
	const r3BodySim* simA = r3GetBodySim( world, a.body );
	const r3BodySim* simB = r3GetBodySim( world, b.body );
	const r3BodyState* stateA = stepping ? a.state : NULL;
	const r3BodyState* stateB = stepping ? b.state : NULL;
	joint.armA = r3MomentumAnchor( world, a.body, simA, stateA, base->localFrameA.p );
	joint.armB = r3MomentumAnchor( world, b.body, simB, stateB, base->localFrameB.p );
	joint.frameA = r3MulQuat( r3MomentumPose( simA, stateA ), base->localFrameA.q );
	joint.frameB = r3MulQuat( r3MomentumPose( simB, stateB ), base->localFrameB.q );
	r3Vec3 deltaA = stateA != NULL ? stateA->deltaPosition : r3Vec3_zero;
	r3Vec3 deltaB = stateB != NULL ? stateB->deltaPosition : r3Vec3_zero;
	r3Vec3d centerDelta = { (double)simB->center.x - simA->center.x,
							(double)simB->center.y - simA->center.y,
							(double)simB->center.z - simA->center.z };
	r3Vec3 delta = r3Sub( r3Add( joint.armB, deltaB ), r3Add( joint.armA, deltaA ) );
	joint.separation = r3Add3d( centerDelta, r3ToVec3d( delta ) );
	return joint;
}

r3MomentumJoint r3MakeMomentumJoint( const r3JointSim* base, r3StepContext* context )
{
	r3World* world = context->world;
	r3MomentumBody a = r3MakeMomentumBody( context, base->bodyIdA );
	r3MomentumBody b = r3MakeMomentumBody( context, base->bodyIdB );
	r3SyncMomentumBody( world, &a );
	r3SyncMomentumBody( world, &b );
	return r3BuildMomentumJoint( world, base, a, b, true );
}

static r3MomentumBody r3ReadMomentumBody( r3World* world, int id )
{
	r3Body* body = world->bodies.data + id;
	r3MomentumBody side = { .body = body };
	if ( body->type != r3_staticBody )
	{
		side.sim = r3GetBodySim( world, body );
		side.state = r3GetBodyState( world, body );
		if ( body->type == r3_dynamicBody )
		{
			double c = world->speedOfLight;
			side.restMomentum = r3BodyMomentumMass( body, side.sim, c ) * c;
		}
	}
	return side;
}

r3MomentumJoint r3ReadMomentumJoint( r3World* world, const r3JointSim* base )
{
	r3MomentumBody a = r3ReadMomentumBody( world, base->bodyIdA );
	r3MomentumBody b = r3ReadMomentumBody( world, base->bodyIdB );
	return r3BuildMomentumJoint( world, base, a, b, false );
}

void r3SetMomentumJointLinearAxis( r3MomentumJoint* joint, const r3World* world, r3Vec3d direction )
{
	double length = r3Length3d( direction );
	if ( length > 0.0 )
	{
		direction = r3Scale3d( 1.0 / length, direction );
	}
	joint->row.normal = direction;
	joint->row.angularA = r3MakeAngularImpulseAxis( world, &joint->row.a, joint->armA, direction );
	joint->row.angularB = r3MakeAngularImpulseAxis( world, &joint->row.b, joint->armB, direction );
}

// The projection axis itself rotates with an endpoint. Differentiate
// dot(separation, direction) to include that frame's angular contribution.
void r3SetMomentumJointMovingAxis( r3MomentumJoint* joint, const r3World* world, r3Vec3d direction )
{
	r3SetMomentumJointLinearAxis( joint, world, direction );
	r3Vec3d frameTorque = r3Cross3d( joint->separation, joint->row.normal );
	joint->row.angularA =
		r3MakeTorqueAxis( &joint->row.a, r3Add3d( joint->row.angularA.torque, frameTorque ) );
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

static r3Vec3 r3SolveMomentumJointBasis( r3MomentumJoint* joint, const r3World* world,
										 r3Vec3 previous, r3Vec3d target, r3Softness softness,
										 bool angular, double limit, const r3Vec3d* axes,
										 int axisCount )
{
	r3MomentumAndSpin savedA = r3SaveMomentumAndSpin( &joint->row.a );
	r3MomentumAndSpin savedB = r3SaveMomentumAndSpin( &joint->row.b );
	r3Vec3d incoming = r3ToVec3d( previous );
	r3Vec3d result = { 0 };
	for ( int i = 0; i < axisCount; ++i )
	{
		r3SetMomentumJointAxis( joint, world, axes[i], angular );
		double value =
			r3SolveMomentumJointAxis( world, &joint->row, r3Dot3d( incoming, axes[i] ),
									  r3Dot3d( target, axes[i] ), softness, -FLT_MAX, FLT_MAX );
		result = r3Add3d( result, r3Scale3d( value, axes[i] ) );
	}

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

r3Vec3 r3SolveMomentumJointVector( r3MomentumJoint* joint, const r3World* world, r3Vec3 previous,
								   r3Vec3d target, r3Softness softness, bool angular, double limit )
{
	const r3Vec3d axes[] = { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };
	return r3SolveMomentumJointBasis( joint, world, previous, target, softness, angular, limit,
									  axes, 3 );
}

r3Vec3 r3SolveMomentumPlaneMotor( r3MomentumJoint* joint, const r3World* world, r3Vec3 previous,
								  r3Vec3 target, r3Vec3 axisX, r3Vec3 axisZ, double limit )
{
	const r3Vec3d axes[] = { r3ToVec3d( axisX ), r3ToVec3d( axisZ ) };
	const r3Softness rigid = { .massScale = 1.0f };
	return r3SolveMomentumJointBasis( joint, world, previous, r3ToVec3d( target ), rigid, false,
									  limit, axes, 2 );
}

r3Quat r3MomentumAlignmentAxes( const r3MomentumJoint* joint, r3Vec3* axisX, r3Vec3* axisY )
{
	r3Quat relative = r3InvMulQuat( joint->frameA, joint->frameB );
	if ( relative.s < 0.0f )
	{
		relative = r3NegateQuat( relative );
	}

	*axisX = r3MulSV(
		0.5f, r3RotateVector( joint->frameA, r3Add( r3MulSV( relative.s, r3Vec3_axisX ),
													r3Cross( relative.v, r3Vec3_axisX ) ) ) );
	*axisY = r3MulSV(
		0.5f, r3RotateVector( joint->frameA, r3Add( r3MulSV( relative.s, r3Vec3_axisY ),
													r3Cross( relative.v, r3Vec3_axisY ) ) ) );
	return relative;
}

void r3SolveMomentumJointLimits( const r3StepContext* context, const r3MomentumAxis* row,
								 double lowerGap, double upperGap, float biasRate,
								 float* lowerImpulse, float* upperImpulse )
{
	const r3Softness rigid = { .massScale = 1.0f };
	double lowerSpeed = -lowerGap * ( lowerGap > 0.0 ? context->inv_h : biasRate );
	double upperSpeed = upperGap * ( upperGap > 0.0 ? context->inv_h : biasRate );
	*lowerImpulse = (float)r3SolveMomentumJointAxis( context->world, row, *lowerImpulse, lowerSpeed,
													 rigid, 0.0, FLT_MAX );
	*upperImpulse = (float)-r3SolveMomentumJointAxis( context->world, row, -*upperImpulse,
													  upperSpeed, rigid, -FLT_MAX, 0.0 );
}
