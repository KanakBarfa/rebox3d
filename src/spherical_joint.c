// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "core.h"
#include "joint.h"
#include "math_internal.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_constraint.h"
#include "solver.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"

void r3SphericalJoint_EnableConeLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointEnableConeLimit, jointId, enableLimit );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	if ( enableLimit != base->sphericalJoint.enableConeLimit )
	{
		base->sphericalJoint.swingImpulse = 0.0f;
	}
	base->sphericalJoint.enableConeLimit = enableLimit;
}

bool r3SphericalJoint_IsConeLimitEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.enableConeLimit;
}

float r3SphericalJoint_GetConeLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.coneAngle;
}

void r3SphericalJoint_SetConeLimit( r3JointId jointId, float angleRadians )
{
	R3_ASSERT( r3IsValidFloat( angleRadians ) && 0 <= angleRadians && angleRadians <= 0.5f * R3_PI );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetConeLimit, jointId, angleRadians );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.coneAngle = angleRadians;
}

float r3SphericalJoint_GetConeAngle( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3WorldTransform transformB = r3GetBodyTransform( world, base->bodyIdB );

	r3Quat quatA = r3MulQuat( transformA.q, base->localFrameA.q );
	r3Quat quatB = r3MulQuat( transformB.q, base->localFrameB.q );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the swing angle in the range [0, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	return r3GetSwingAngle( relQ );
}

void r3SphericalJoint_EnableTwistLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointEnableTwistLimit, jointId, enableLimit );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	if ( enableLimit != base->sphericalJoint.enableTwistLimit )
	{
		base->sphericalJoint.lowerTwistImpulse = 0.0f;
		base->sphericalJoint.upperTwistImpulse = 0.0f;
	}
	base->sphericalJoint.enableTwistLimit = enableLimit;
}

bool r3SphericalJoint_IsTwistLimitEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.enableTwistLimit;
}

float r3SphericalJoint_GetLowerTwistLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.lowerTwistAngle;
}

float r3SphericalJoint_GetUpperTwistLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.upperTwistAngle;
}

void r3SphericalJoint_SetTwistLimits( r3JointId jointId, float lowerLimitRadians, float upperLimitRadians )
{
	R3_ASSERT( r3IsValidFloat( lowerLimitRadians ) && r3IsValidFloat( upperLimitRadians ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetTwistLimits, jointId, lowerLimitRadians, upperLimitRadians );

	float lowerAngle = r3MinFloat( lowerLimitRadians, upperLimitRadians );
	float upperAngle = r3MaxFloat( lowerLimitRadians, upperLimitRadians );

	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.lowerTwistAngle = r3ClampFloat( lowerAngle, -0.99f * R3_PI, 0.99f * R3_PI );
	base->sphericalJoint.upperTwistAngle = r3ClampFloat( upperAngle, -0.99f * R3_PI, 0.99f * R3_PI );
}

float r3SphericalJoint_GetTwistAngle( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3WorldTransform transformB = r3GetBodyTransform( world, base->bodyIdB );

	r3Quat quatA = r3MulQuat( transformA.q, base->localFrameA.q );
	r3Quat quatB = r3MulQuat( transformB.q, base->localFrameB.q );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the twist angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	return r3GetTwistAngle( relQ );
}

void r3SphericalJoint_EnableSpring( r3JointId jointId, bool enableSpring )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointEnableSpring, jointId, enableSpring );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	if ( enableSpring != base->sphericalJoint.enableSpring )
	{
		base->sphericalJoint.springImpulse = r3Vec3_zero;
	}
	base->sphericalJoint.enableSpring = enableSpring;
}

bool r3SphericalJoint_IsSpringEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.enableSpring;
}

void r3SphericalJoint_SetTargetRotation( r3JointId jointId, r3Quat targetRotation )
{
	R3_ASSERT( r3IsValidQuat( targetRotation ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetTargetRotation, jointId, targetRotation );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.targetRotation = targetRotation;
}

r3Quat r3SphericalJoint_GetTargetRotation( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.targetRotation;
}

void r3SphericalJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetSpringHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.hertz = hertz;
}

float r3SphericalJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.hertz;
}

void r3SphericalJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetSpringDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.dampingRatio = dampingRatio;
}

float r3SphericalJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.dampingRatio;
}

void r3SphericalJoint_EnableMotor( r3JointId jointId, bool enableMotor )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointEnableMotor, jointId, enableMotor );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	if ( enableMotor != base->sphericalJoint.enableMotor )
	{
		base->sphericalJoint.motorImpulse = r3Vec3_zero;
	}
	base->sphericalJoint.enableMotor = enableMotor;
}

bool r3SphericalJoint_IsMotorEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.enableMotor;
}

void r3SphericalJoint_SetMotorVelocity( r3JointId jointId, r3Vec3 motorVelocity )
{
	R3_ASSERT( r3IsValidVec3( motorVelocity ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetMotorVelocity, jointId, motorVelocity );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.motorVelocity = motorVelocity;
}

r3Vec3 r3SphericalJoint_GetMotorVelocity( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.motorVelocity;
}

void r3SphericalJoint_SetMaxMotorTorque( r3JointId jointId, float maxForce )
{
	R3_ASSERT( r3IsValidFloat( maxForce ) && maxForce >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, SphericalJointSetMaxMotorTorque, jointId, maxForce );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	base->sphericalJoint.maxMotorTorque = maxForce;
}

float r3SphericalJoint_GetMaxMotorTorque( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return base->sphericalJoint.maxMotorTorque;
}

r3Vec3 r3SphericalJoint_GetMotorTorque( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_sphericalJoint );
	return r3MulSV( world->inv_h, base->sphericalJoint.motorImpulse );
}

r3Vec3 r3GetSphericalJointForce( r3World* world, r3JointSim* base )
{
	r3Vec3 force = r3MulSV( world->inv_h, base->sphericalJoint.linearImpulse );
	return force;
}

r3Vec3 r3GetSphericalJointTorque( r3World* world, r3JointSim* base )
{
	if ( r3UsesMomentumJoint( world, base ) )
	{
		const r3SphericalJoint* joint = &base->sphericalJoint;
		r3Vec3 impulse = r3Add( joint->springImpulse, joint->motorImpulse );
		impulse = r3MulAdd( impulse, joint->lowerTwistImpulse - joint->upperTwistImpulse,
							joint->twistJacobian );
		impulse = r3MulSub( impulse, joint->swingImpulse, joint->swingAxis );
		return r3MulSV( world->inv_h, impulse );
	}

	r3WorldTransform xfA = r3GetBodyTransform( world, base->bodyIdA );
	r3WorldTransform xfB = r3GetBodyTransform( world, base->bodyIdB );
	r3Quat qA = r3MulQuat( xfA.q, base->localFrameA.q );
	r3Quat qB = r3MulQuat( xfB.q, base->localFrameB.q );

	// Cone axis is the z-axis of body A.
	r3Vec3 coneAxis = r3RotateVector( qA, r3Vec3_axisZ );
	r3Vec3 twistAxis = r3RotateVector( qB, r3Vec3_axisZ );
	r3Vec3 swingAxis = r3Normalize( r3Cross( coneAxis, twistAxis ) );

	r3SphericalJoint* joint = &base->sphericalJoint;
	r3Vec3 impulse = r3Add( joint->springImpulse, joint->motorImpulse );
	impulse = r3MulAdd( impulse, joint->lowerTwistImpulse - joint->upperTwistImpulse, twistAxis );
	impulse = r3MulAdd( impulse, joint->swingImpulse, swingAxis );
	r3Vec3 torque = r3MulSV( world->inv_h, impulse );
	return torque;
}

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I r1_skew I -r2_skew ]
// K = J * invM * transpose(J)
// transpose(skew(r)) = -skew(r)
// K = diag(1/m1 + 1/m2) - r1_skew * invI1 * r1_skew - r2_skew * invI2 * r2_skew

// r_skew = R * skew(r_local) * RT
// invI = R * invI_local * RT
// r_skew * invI * r_skew = R * skew(r_local) * RT * R * invI_local * RT * R * r_skew * RT
//                        = R * ( skew(r_local) * invI_local * skew(r_local) ) * RT

void r3PrepareSphericalJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_sphericalJoint );

	r3World* world = context->world;

	r3Body* bodyA = r3Array_Get( world->bodies, base->bodyIdA  );
	r3Body* bodyB = r3Array_Get( world->bodies, base->bodyIdB  );

	R3_ASSERT( bodyA->setIndex == r3_awakeSet || bodyB->setIndex == r3_awakeSet );
	r3SolverSet* setA = r3Array_Get( world->solverSets, bodyA->setIndex  );
	r3SolverSet* setB = r3Array_Get( world->solverSets, bodyB->setIndex  );

	int localIndexA = bodyA->localIndex;
	int localIndexB = bodyB->localIndex;

	r3BodySim* bodySimA = r3Array_Get( setA->bodySims, localIndexA  );
	r3BodySim* bodySimB = r3Array_Get( setB->bodySims, localIndexB  );

	base->invMassA = bodySimA->invMass;
	base->invMassB = bodySimB->invMass;
	base->invIA = bodySimA->invInertiaWorld;
	base->invIB = bodySimB->invInertiaWorld;

	r3Matrix3 invInertiaSum = r3AddMM( base->invIA, base->invIB );
	base->fixedRotation = r3Det( invInertiaSum ) < 1000.0f * FLT_MIN;

	r3SphericalJoint* joint = &base->sphericalJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	if ( !r3UsesMomentumJoint( world, base ) )
	{
		// Cone axis is the z-axis of body A.
		r3Vec3 coneAxis = r3RotateVector( joint->frameA.q, r3Vec3_axisZ );

		// Twist axis is the z-axis of body B.
		r3Vec3 twistAxis = r3RotateVector( joint->frameB.q, r3Vec3_axisZ );

		if ( joint->enableConeLimit )
		{
			// Swing axis may be zero
			r3Vec3 swingAxis = r3Normalize( r3Cross( coneAxis, twistAxis ) );
			float k = r3Dot( swingAxis, r3MulMV( invInertiaSum, swingAxis ) );
			joint->swingMass = k > 0.0f ? 1.0f / k : 0.0f;
			joint->swingAxis = swingAxis;
		}

		if ( joint->enableTwistLimit )
		{
			r3Quat relQ = r3InvMulQuat( joint->frameA.q, joint->frameB.q );
			float tanThetaOver2 = sqrtf( ( relQ.v.x * relQ.v.x + relQ.v.y * relQ.v.y ) /
										 ( relQ.v.z * relQ.v.z + relQ.s * relQ.s ) );

			// todo verify this Jacobian using a finite difference, unit test?
			r3Vec3 swingAxis = r3Normalize( r3Cross( coneAxis, twistAxis ) );
			r3Vec3 perpAxis = r3Cross( swingAxis, coneAxis );
			r3Vec3 twistJacobian = r3MulAdd( coneAxis, tanThetaOver2, perpAxis );
			float k = r3Dot( twistJacobian, r3MulMV( invInertiaSum, twistJacobian ) );
			joint->twistMass = k > 0.0f ? 1.0f / k : 0.0f;
			joint->twistJacobian = twistJacobian;
		}

		if ( base->fixedRotation == false )
		{
			joint->rotationMass = r3InvertMatrix( invInertiaSum );
		}
		else
		{
			joint->rotationMass = r3Mat3_zero;
		}
	}

	joint->springSoftness = r3MakeSoft( joint->hertz, joint->dampingRatio, context->h );

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->linearImpulse = r3Vec3_zero;
		joint->motorImpulse = r3Vec3_zero;
		joint->springImpulse = r3Vec3_zero;
		joint->swingImpulse = 0.0f;
		joint->lowerTwistImpulse = 0.0f;
		joint->upperTwistImpulse = 0.0f;
	}
}

static r3Vec3 r3SphericalLabSpin( const r3MomentumBody* side )
{
	if ( side->state == NULL )
	{
		return r3Vec3_zero;
	}
	float clockRate =
		side->restMomentum > 0.0 ? (float)( side->restMomentum / side->sim->momentum.w ) : 1.0f;
	return r3MulSV( clockRate, side->state->angularVelocity );
}

static r3Quat r3RelativisticSphericalAxes( r3SphericalJoint* spherical,
										   const r3MomentumJoint* joint )
{
	r3Quat relative = r3InvMulQuat( joint->frameA, joint->frameB );
	if ( relative.s < 0.0f )
	{
		relative = r3NegateQuat( relative );
	}

	spherical->twistJacobian = r3Vec3_zero;
	float z = relative.v.z;
	float w = relative.s;
	float lengthSquared = z * z + w * w;
	if ( spherical->enableTwistLimit && lengthSquared > FLT_EPSILON )
	{
		// Differentiate 2 atan2(z, w) in the lab-aligned orientation axes.
		r3Vec3 axis = { ( z * relative.v.x + w * relative.v.y ) / lengthSquared,
						( z * relative.v.y - w * relative.v.x ) / lengthSquared, 1.0f };
		spherical->twistJacobian = r3RotateVector( joint->frameA, axis );
	}
	else
	{
		spherical->lowerTwistImpulse = 0.0f;
		spherical->upperTwistImpulse = 0.0f;
	}

	spherical->swingAxis = r3Vec3_zero;
	if ( spherical->enableConeLimit )
	{
		r3Vec3 a = r3RotateVector( joint->frameA, r3Vec3_axisZ );
		r3Vec3 b = r3RotateVector( joint->frameB, r3Vec3_axisZ );
		r3Vec3 cross = r3Cross( a, b );
		if ( r3LengthSquared( cross ) > FLT_EPSILON * FLT_EPSILON )
		{
			spherical->swingAxis = r3Normalize( cross );
		}
		else if ( r3Dot( a, b ) < 0.0f )
		{
			spherical->swingAxis = r3ArbitraryPerp( a );
		}
		else
		{
			// At zero swing the axis is undefined. The transverse angular
			// velocity gives the direction of motion for the speculative limit.
			r3Vec3 speed =
				r3Sub( r3SphericalLabSpin( &joint->row.b ), r3SphericalLabSpin( &joint->row.a ) );
			spherical->swingAxis = r3Normalize( r3MulSub( speed, r3Dot( speed, a ), a ) );
			spherical->swingImpulse = 0.0f;
		}
	}
	else
	{
		spherical->swingImpulse = 0.0f;
	}
	return relative;
}

static void r3WarmStartRelativisticSpherical( r3JointSim* base, r3StepContext* context )
{
	r3SphericalJoint* spherical = &base->sphericalJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3RelativisticSphericalAxes( spherical, &joint );
	const r3World* world = context->world;
	double maxMotor = spherical->enableMotor ? (double)spherical->maxMotorTorque * context->h : 0.0;
	double maxSpring = spherical->enableSpring ? FLT_MAX : 0.0;
	spherical->linearImpulse =
		r3WarmStartMomentumJointVector( &joint, world, spherical->linearImpulse, false, FLT_MAX );
	spherical->springImpulse =
		r3WarmStartMomentumJointVector( &joint, world, spherical->springImpulse, true, maxSpring );
	spherical->motorImpulse =
		r3WarmStartMomentumJointVector( &joint, world, spherical->motorImpulse, true, maxMotor );
	r3Vec3 limit = r3MulSV( -spherical->swingImpulse, spherical->swingAxis );
	limit = r3MulAdd( limit, spherical->lowerTwistImpulse - spherical->upperTwistImpulse,
					  spherical->twistJacobian );
	r3WarmStartMomentumJointVector( &joint, world, limit, true, FLT_MAX );
}

static void r3SolveRelativisticSpherical( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3SphericalJoint* spherical = &base->sphericalJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	r3Softness position = useBias ? base->constraintSoftness : rigid;
	r3Vec3d linearTarget = r3Scale3d( -position.biasRate, joint.separation );
	spherical->linearImpulse = r3SolveMomentumJointVector( &joint, world, spherical->linearImpulse,
														   linearTarget, position, false, FLT_MAX );

	if ( spherical->enableSpring )
	{
		r3Quat relative = r3InvMulQuat( joint.frameA, joint.frameB );
		r3Vec3 change = r3DeltaQuatToRotation( relative, spherical->targetRotation );
		r3Vec3d target = r3Scale3d( spherical->springSoftness.biasRate,
									r3ToVec3d( r3RotateVector( joint.frameA, change ) ) );
		spherical->springImpulse =
			r3SolveMomentumJointVector( &joint, world, spherical->springImpulse, target,
										spherical->springSoftness, true, FLT_MAX );
	}
	if ( spherical->enableMotor )
	{
		double limit = (double)spherical->maxMotorTorque * context->h;
		spherical->motorImpulse =
			r3SolveMomentumJointVector( &joint, world, spherical->motorImpulse,
										r3ToVec3d( spherical->motorVelocity ), rigid, true, limit );
	}

	r3Quat relative = r3RelativisticSphericalAxes( spherical, &joint );
	if ( r3LengthSquared( spherical->twistJacobian ) > 0.0f )
	{
		double twist = r3GetTwistAngle( relative );
		double lowerGap = twist - spherical->lowerTwistAngle;
		double upperGap = spherical->upperTwistAngle - twist;
		double lowerSpeed = -lowerGap * ( lowerGap > 0.0 ? context->inv_h : position.biasRate );
		double upperSpeed = upperGap * ( upperGap > 0.0 ? context->inv_h : position.biasRate );
		r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( spherical->twistJacobian ) );
		spherical->lowerTwistImpulse = (float)r3SolveMomentumJointAxis(
			world, &joint.row, spherical->lowerTwistImpulse, lowerSpeed, rigid, 0.0, FLT_MAX );
		spherical->upperTwistImpulse = (float)-r3SolveMomentumJointAxis(
			world, &joint.row, -spherical->upperTwistImpulse, upperSpeed, rigid, -FLT_MAX, 0.0 );
	}
	if ( r3LengthSquared( spherical->swingAxis ) > 0.0f )
	{
		double gap = spherical->coneAngle - r3GetSwingAngle( relative );
		double speed = gap * ( gap > 0.0 ? context->inv_h : position.biasRate );
		r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( spherical->swingAxis ) );
		spherical->swingImpulse = (float)-r3SolveMomentumJointAxis(
			world, &joint.row, -spherical->swingImpulse, speed, rigid, -FLT_MAX, 0.0 );
	}
}

void r3WarmStartSphericalJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticSpherical( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_sphericalJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3SphericalJoint* joint = &base->sphericalJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Vec3 angularImpulse = r3Add( joint->springImpulse, joint->motorImpulse );
	angularImpulse = r3MulSub( angularImpulse, joint->swingImpulse, joint->swingAxis );
	angularImpulse = r3MulAdd( angularImpulse, joint->lowerTwistImpulse - joint->upperTwistImpulse, joint->twistJacobian );

	vA = r3MulSub( vA, mA, joint->linearImpulse );
	wA = r3Sub( wA, r3MulMV( iA, r3Add( r3Cross( rA, joint->linearImpulse ), angularImpulse ) ) );

	vB = r3MulAdd( vB, mB, joint->linearImpulse );
	wB = r3Add( wB, r3MulMV( iB, r3Add( r3Cross( rB, joint->linearImpulse ), angularImpulse ) ) );

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = vA;
		stateA->angularVelocity = wA;
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = vB;
		stateB->angularVelocity = wB;
	}
}

void r3SolveSphericalJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticSpherical( base, context, useBias );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3SphericalJoint* joint = &base->sphericalJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	bool fixedRotation = base->fixedRotation;
	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	if ( fixedRotation == false &&
		 ( joint->enableSpring || joint->enableMotor || joint->enableTwistLimit || joint->enableConeLimit ) )
	{
		r3Matrix3 invInertiaSum = r3AddMM( iA, iB );
		r3Vec3 cdot = r3Sub( wB, wA );
		r3Vec3 angularImpulse = r3Vec3_zero;

		// Solve spring
		if ( joint->enableSpring )
		{
			// Rotation constraint error
			r3Vec3 deltaRotation = r3DeltaQuatToRotation( relQ, joint->targetRotation );
			r3Vec3 c = r3Neg( r3RotateVector( quatA, deltaRotation ) );

			r3Vec3 bias = r3MulSV( joint->springSoftness.biasRate, c );
			float massScale = joint->springSoftness.massScale;
			float impulseScale = joint->springSoftness.impulseScale;

			r3Vec3 impulse = r3MulSub( r3MulSV( -massScale, r3MulMV( joint->rotationMass, r3Add( cdot, bias ) ) ),
									   impulseScale, joint->springImpulse );
			joint->springImpulse = r3Add( joint->springImpulse, impulse );

			cdot = r3Add( cdot, r3MulMV( invInertiaSum, impulse ) );
			angularImpulse = r3Add( angularImpulse, impulse );
		}

		if ( joint->enableMotor )
		{
			// todo it might be more accurate to have the motor velocity in frameA due to sub-stepping.
			r3Vec3 lambda = r3Neg( r3MulMV( joint->rotationMass, r3Sub( cdot, joint->motorVelocity ) ) );
			r3Vec3 newImpulse = r3Add( joint->motorImpulse, lambda );
			float length = r3Length( newImpulse );
			float maxImpulse = joint->maxMotorTorque * context->h;
			if ( length > maxImpulse )
			{
				newImpulse = r3MulSV( maxImpulse / length, newImpulse );
			}

			lambda = r3Sub( newImpulse, joint->motorImpulse );
			joint->motorImpulse = newImpulse;

			cdot = r3Add( cdot, r3MulMV( invInertiaSum, lambda ) );
			angularImpulse = r3Add( angularImpulse, lambda );
		}

		if ( joint->enableTwistLimit )
		{
			float twistAngle = r3GetTwistAngle( relQ );

			// todo does an updated twist axis help?

			r3Vec3 twistJacobian = joint->twistJacobian;
			r3Vec3 twistResponse = r3MulMV( invInertiaSum, twistJacobian );

			// Lower limit
			{
				float c = twistAngle - joint->lowerTwistAngle;
				float bias = 0.0f;
				float massScale = 1.0f;
				float impulseScale = 0.0f;
				if ( c > 0.0f )
				{
					// speculation
					bias = c * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * c;
					massScale = base->constraintSoftness.massScale;
					impulseScale = base->constraintSoftness.impulseScale;
				}

				float twistCdot = r3Dot( cdot, twistJacobian );
				float oldImpulse = joint->lowerTwistImpulse;
				float deltaImpulse =
					r3MaxFloat( -massScale * joint->twistMass * ( twistCdot + bias ) - impulseScale * oldImpulse, -oldImpulse );
				joint->lowerTwistImpulse = oldImpulse + deltaImpulse;

				cdot = r3MulAdd( cdot, deltaImpulse, twistResponse );
				angularImpulse = r3MulAdd( angularImpulse, deltaImpulse, twistJacobian );
			}

			// Upper limit
			{
				float c = joint->upperTwistAngle - twistAngle;
				float bias = 0.0f;
				float massScale = 1.0f;
				float impulseScale = 0.0f;
				if ( c > 0.0f )
				{
					// speculation
					bias = c * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * c;
					massScale = base->constraintSoftness.massScale;
					impulseScale = base->constraintSoftness.impulseScale;
				}

				// sign flipped on Cdot
				float twistCdot = -r3Dot( cdot, twistJacobian );
				float oldImpulse = joint->upperTwistImpulse;
				float deltaImpulse =
					r3MaxFloat( -massScale * joint->twistMass * ( twistCdot + bias ) - impulseScale * oldImpulse, -oldImpulse );
				joint->upperTwistImpulse = oldImpulse + deltaImpulse;

				// sign flipped on applied impulse
				cdot = r3MulSub( cdot, deltaImpulse, twistResponse );
				angularImpulse = r3MulSub( angularImpulse, deltaImpulse, twistJacobian );
			}
		}

		if ( joint->enableConeLimit )
		{
			float swingAngle = r3GetSwingAngle( relQ );

			// todo does an updated swing axis help?
			// r3Vec3 axisA = r3RotateVector( quatA, r3Vec3_axisZ );
			// r3Vec3 axisB = r3RotateVector( quatB, r3Vec3_axisZ );
			// r3Vec3 swingAxis = r3Normalize( r3Cross( axisA, axisB ) );
			// joint->swingAxis = swingAxis;

			r3Vec3 swingAxis = joint->swingAxis;

			float c = joint->coneAngle - swingAngle;
			float bias = 0.0f;
			float massScale = 1.0f;
			float impulseScale = 0.0f;
			if ( c > 0.0f )
			{
				// speculation
				bias = c * context->inv_h;
			}
			else if ( useBias )
			{
				bias = base->constraintSoftness.biasRate * c;
				massScale = base->constraintSoftness.massScale;
				impulseScale = base->constraintSoftness.impulseScale;
			}

			// sign flipped on Cdot
			float swingCdot = -r3Dot( cdot, swingAxis );
			float oldImpulse = joint->swingImpulse;
			float deltaImpulse =
				r3MaxFloat( -massScale * joint->swingMass * ( swingCdot + bias ) - impulseScale * oldImpulse, -oldImpulse );
			joint->swingImpulse = oldImpulse + deltaImpulse;

			// sign flipped on applied impulse
			angularImpulse = r3MulSub( angularImpulse, deltaImpulse, swingAxis );
		}

		wA = r3Sub( wA, r3MulMV( iA, angularImpulse ) );
		wB = r3Add( wB, r3MulMV( iB, angularImpulse ) );
	}

	// Solve point-to-point constraint
	{
		r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
		r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

		r3Vec3 cdot = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, rA ) );

		r3Vec3 bias = r3Vec3_zero;
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias )
		{
			r3Vec3 dcA = stateA->deltaPosition;
			r3Vec3 dcB = stateB->deltaPosition;

			r3Vec3 separation = r3Add( r3Sub( dcB, dcA ), r3Sub( rB, rA ) );
			separation = r3Add( separation, joint->deltaCenter );

			bias = r3MulSV( base->constraintSoftness.biasRate, separation );
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		r3Vec3 b = r3SolvePointConstraint( mA, mB, base->invIA, base->invIB, rA, rB, r3Add( cdot, bias ) );

		r3Vec3 impulse = r3MulSub( r3MulSV( -massScale, b ), impulseScale, joint->linearImpulse );
		joint->linearImpulse = r3Add( joint->linearImpulse, impulse );

		vA = r3MulSub( vA, mA, impulse );
		wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, impulse ) ) );
		vB = r3MulAdd( vB, mB, impulse );
		wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, impulse ) ) );
	}

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = vA;
		stateA->angularVelocity = wA;
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = vB;
		stateB->angularVelocity = wB;
	}
}

void r3DrawSphericalJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	r3WorldTransform frameA = r3MulWorldTransforms( transformA, base->localFrameA );

	float length1 = 0.1f * scale;
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( length1, r3RotateVector( frameA.q, r3Vec3_axisX ) ) ), r3_colorRed,
						  draw->context );
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( length1, r3RotateVector( frameA.q, r3Vec3_axisY ) ) ), r3_colorGreen,
						  draw->context );
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( length1, r3RotateVector( frameA.q, r3Vec3_axisZ ) ) ), r3_colorBlue,
						  draw->context );

	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );

	float length2 = 0.2f * scale;
	draw->DrawSegmentFcn( frameB.p, r3OffsetPos( frameB.p, r3MulSV( length2, r3RotateVector( frameB.q, r3Vec3_axisZ ) ) ), r3_colorOrange,
						  draw->context );

	r3SphericalJoint* joint = &base->sphericalJoint;
	enum { kSliceCount = 16 };

	// Twist limit
	if ( joint->enableTwistLimit )
	{
		r3Quat quatA = frameA.q;
		r3Quat quatB = frameB.q;

		if ( r3DotQuat( quatA, quatB ) < 0.0f )
		{
			// this keeps the twist angle in the range [-pi, pi]
			quatB = r3NegateQuat( quatB );
		}

		r3Quat relQ = r3InvMulQuat( quatA, quatB );

		const float wedgeRadius = 0.1f * scale;
		for ( int index = 0; index < kSliceCount; ++index )
		{
			float t1 = (float)( index + 0 ) / kSliceCount;
			float alpha1 = ( 1.0f - t1 ) * joint->lowerTwistAngle + t1 * joint->upperTwistAngle;
			float t2 = (float)( index + 1 ) / kSliceCount;
			float alpha2 = ( 1.0f - t2 ) * joint->lowerTwistAngle + t2 * joint->upperTwistAngle;

			r3Vec3 vertex1 = { wedgeRadius * r3Cos( alpha1 ), wedgeRadius * r3Sin( alpha1 ), 0.0f };
			r3Vec3 vertex2 = { wedgeRadius * r3Cos( alpha2 ), wedgeRadius * r3Sin( alpha2 ), 0.0f };

			if ( index == 0 )
			{
				draw->DrawSegmentFcn( frameA.p, r3TransformWorldPoint( frameA, vertex1 ), r3_colorCyan, draw->context );
			}

			if ( index == kSliceCount - 1 )
			{
				draw->DrawSegmentFcn( r3TransformWorldPoint( frameA, vertex2 ), frameA.p, r3_colorCyan, draw->context );
			}
			draw->DrawSegmentFcn( r3TransformWorldPoint( frameA, vertex1 ), r3TransformWorldPoint( frameA, vertex2 ), r3_colorCyan,
								  draw->context );
		}

		float twistAngle = r3GetTwistAngle( relQ );
		r3Vec3 p2 = { wedgeRadius * r3Cos( twistAngle ), wedgeRadius * r3Sin( twistAngle ), 0.0f };
		draw->DrawSegmentFcn( frameA.p, r3TransformWorldPoint( frameA, p2 ), r3_colorYellow, draw->context );
	}

	// Swing limit
	if ( joint->enableConeLimit )
	{
		const float radius = 0.1f * scale;
		float coneRadius = radius * r3Sin( joint->coneAngle );
		float coneHeight = radius * r3Cos( joint->coneAngle );

		for ( int index = 0; index < kSliceCount; ++index )
		{
			float phi1 = 2.0f * ( index + 0 ) / kSliceCount * R3_PI;
			float phi2 = 2.0f * ( index + 1 ) / kSliceCount * R3_PI;

			r3Vec3 vertex1 = { coneRadius * r3Cos( phi1 ), coneRadius * r3Sin( phi1 ), coneHeight };
			r3Vec3 vertex2 = { coneRadius * r3Cos( phi2 ), coneRadius * r3Sin( phi2 ), coneHeight };

			draw->DrawSegmentFcn( frameA.p, r3TransformWorldPoint( frameA, vertex1 ), r3_colorCyan, draw->context );
			draw->DrawSegmentFcn( r3TransformWorldPoint( frameA, vertex1 ), r3TransformWorldPoint( frameA, vertex2 ), r3_colorCyan,
								  draw->context );
		}
	}
}
