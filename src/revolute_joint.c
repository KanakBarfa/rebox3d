// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "joint.h"
#include "math_internal.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_constraint.h"
#include "solver.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"

// Point-to-point linear constraint
// C = pB - pA
// Cdot = vB - vA
//      = vB + cross(wB, rB) - vA - cross(wA, rA)
// Cdot = J * v
// J = [-E -skew(rA) E skew(rB) ]
//
// K = J * invM * JT
//   = [(1/mA + 1/mB) * E - skew(rA) * invIA * skew(rA) - skew(rB) * invIB * skew(rB)]

// Perpendicularity constraint
// frameA = qA * localFrameA
// frameB = qB * localFrameB
// qRel = conj(frameA) * frameB
// C = [qRel.x; qRel.y]
// qRelDot = 0.5 * conj(frameA) * (wB - wA) * frameB
// Cdot = [qRelDot.x, qRelDot.y]
// Pulling out wB and wA
// sr = qRel.s
// vr = qRel.v
// Jx = 0.5 * rotate(frameA, sr * ex + cross(vr, ex))
// Jy = 0.5 * rotate(frameA, sr * ey + cross(vr, ey))

// Motor constraint
// Cdot = wB - wA
// J = [0 0 -E 0 0 E]
// K = invIA + invIB

void r3RevoluteJoint_EnableLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointEnableLimit, jointId, enableLimit );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	if ( enableLimit != base->revoluteJoint.enableLimit )
	{
		base->revoluteJoint.lowerImpulse = 0.0f;
		base->revoluteJoint.upperImpulse = 0.0f;
	}
	base->revoluteJoint.enableLimit = enableLimit;
}

bool r3RevoluteJoint_IsLimitEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.enableLimit;
}

float r3RevoluteJoint_GetLowerLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.lowerAngle;
}

float r3RevoluteJoint_GetUpperLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.upperAngle;
}

void r3RevoluteJoint_SetLimits( r3JointId jointId, float lowerLimitRadians, float upperLimitRadians )
{
	R3_ASSERT( r3IsValidFloat( lowerLimitRadians ) && r3IsValidFloat( upperLimitRadians ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetLimits, jointId, lowerLimitRadians, upperLimitRadians );

	float lowerAngle = r3MinFloat( lowerLimitRadians, upperLimitRadians );
	float upperAngle = r3MaxFloat( lowerLimitRadians, upperLimitRadians );

	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.lowerAngle = r3ClampFloat( lowerAngle, -0.99f * R3_PI, 0.99f * R3_PI );
	base->revoluteJoint.upperAngle = r3ClampFloat( upperAngle, -0.99f * R3_PI, 0.99f * R3_PI );
}

float r3RevoluteJoint_GetAngle( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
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

void r3RevoluteJoint_EnableSpring( r3JointId jointId, bool enableSpring )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointEnableSpring, jointId, enableSpring );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	if ( enableSpring != base->revoluteJoint.enableSpring )
	{
		base->revoluteJoint.springImpulse = 0.0f;
	}
	base->revoluteJoint.enableSpring = enableSpring;
}

bool r3RevoluteJoint_IsSpringEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.enableSpring;
}

void r3RevoluteJoint_SetTargetAngle( r3JointId jointId, float targetRadians )
{
	R3_ASSERT( r3IsValidFloat( targetRadians ) && -R3_PI <= targetRadians && targetRadians <= R3_PI );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetTargetAngle, jointId, targetRadians );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.targetAngle = targetRadians;
}

float r3RevoluteJoint_GetTargetAngle( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.targetAngle;
}

void r3RevoluteJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetSpringHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.hertz = hertz;
}

float r3RevoluteJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.hertz;
}

void r3RevoluteJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetSpringDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.dampingRatio = dampingRatio;
}

float r3RevoluteJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.dampingRatio;
}

void r3RevoluteJoint_EnableMotor( r3JointId jointId, bool enableMotor )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointEnableMotor, jointId, enableMotor );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	if ( enableMotor != base->revoluteJoint.enableMotor )
	{
		base->revoluteJoint.motorImpulse = 0.0f;
	}
	base->revoluteJoint.enableMotor = enableMotor;
}

bool r3RevoluteJoint_IsMotorEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.enableMotor;
}

void r3RevoluteJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed )
{
	R3_ASSERT( r3IsValidFloat( motorSpeed ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetMotorSpeed, jointId, motorSpeed );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.motorSpeed = motorSpeed;
}

float r3RevoluteJoint_GetMotorSpeed( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.motorSpeed;
}

void r3RevoluteJoint_SetMaxMotorTorque( r3JointId jointId, float maxForce )
{
	R3_ASSERT( r3IsValidFloat( maxForce ) && maxForce >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, RevoluteJointSetMaxMotorTorque, jointId, maxForce );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	base->revoluteJoint.maxMotorTorque = maxForce;
}

float r3RevoluteJoint_GetMaxMotorTorque( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return base->revoluteJoint.maxMotorTorque;
}

float r3RevoluteJoint_GetMotorTorque( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_revoluteJoint );
	return world->inv_h * base->revoluteJoint.motorImpulse;
}

r3Vec3 r3GetRevoluteJointForce( r3World* world, r3JointSim* base )
{
	r3Vec3 force = r3MulSV( world->inv_h, base->revoluteJoint.linearImpulse );
	return force;
}

r3Vec3 r3GetRevoluteJointTorque( r3World* world, r3JointSim* base )
{
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3RevoluteJoint* joint = &base->revoluteJoint;
	r3Vec3 axis = r3RotateVector( base->localFrameA.q, r3Vec3_axisZ );
	axis = r3RotateVector( transformA.q, axis );

	r3Quat relQ = r3InvMulQuat( joint->frameA.q, joint->frameB.q );

	// These are needed for warm starting
	joint->perpAxisX = r3MulSV(
		0.5f, r3RotateVector( joint->frameA.q, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
	joint->perpAxisY = r3MulSV(
		0.5f, r3RotateVector( joint->frameA.q, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );

	float axialImpulse = joint->springImpulse + joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse;
	r3Vec3 angularImpulse =
		r3Add( r3MulSV( joint->perpImpulse.x, joint->perpAxisX ), r3MulSV( joint->perpImpulse.y, joint->perpAxisY ) );
	angularImpulse = r3MulAdd( angularImpulse, axialImpulse, joint->rotationAxisZ );

	// todo add pivot torque
	r3Vec3 impulse = r3MulAdd( angularImpulse,
							   joint->springImpulse + joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse, axis );
	r3Vec3 torque = r3MulSV( world->inv_h, impulse );
	return torque;
}

void r3PrepareRevoluteJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_revoluteJoint );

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

	r3RevoluteJoint* joint = &base->revoluteJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	// Avoid round-off here as much as possible.
	// r3Vec3 pf = (xf.p - c) + rot(xf.q, f.p)
	// pf = xf.p - (xf.p + rot(xf.q, lc)) + rot(xf.q, f.p)
	// pf = rot(xf.q, f.p - lc)
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	{
		// Rotation axis is the z-axis of body A.
		r3Vec3 rotationAxisZ = r3RotateVector( joint->frameA.q, r3Vec3_axisZ );
		float k = r3Dot( rotationAxisZ, r3MulMV( invInertiaSum, rotationAxisZ ) );
		joint->axialMass = k > 0.0f ? 1.0f / k : 0.0f;
		joint->rotationAxisZ = rotationAxisZ;
	}

	r3Quat relQ = r3InvMulQuat( joint->frameA.q, joint->frameB.q );

	{
		// These are needed for warm starting
		joint->perpAxisX = r3MulSV(
			0.5f, r3RotateVector( joint->frameA.q, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
		joint->perpAxisY = r3MulSV(
			0.5f, r3RotateVector( joint->frameA.q, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );
	}

	joint->springSoftness = r3MakeSoft( joint->hertz, joint->dampingRatio, context->h );

	if ( context->enableWarmStarting == false )
	{
		joint->linearImpulse = r3Vec3_zero;
		joint->perpImpulse = (r3Vec2){ 0.0f, 0.0f };
		joint->motorImpulse = 0.0f;
		joint->springImpulse = 0.0f;
		joint->lowerImpulse = 0.0f;
		joint->upperImpulse = 0.0f;
	}
}

static r3Quat r3RelativisticHingeAxes( r3RevoluteJoint* hinge, const r3MomentumJoint* joint )
{
	r3Quat relative = r3InvMulQuat( joint->frameA, joint->frameB );
	if ( relative.s < 0.0f )
	{
		relative = r3NegateQuat( relative );
	}

	hinge->rotationAxisZ = r3RotateVector( joint->frameA, r3Vec3_axisZ );
	hinge->perpAxisX = r3MulSV(
		0.5f, r3RotateVector( joint->frameA, r3Add( r3MulSV( relative.s, r3Vec3_axisX ),
													r3Cross( relative.v, r3Vec3_axisX ) ) ) );
	hinge->perpAxisY = r3MulSV(
		0.5f, r3RotateVector( joint->frameA, r3Add( r3MulSV( relative.s, r3Vec3_axisY ),
													r3Cross( relative.v, r3Vec3_axisY ) ) ) );
	return relative;
}

static void r3WarmStartRelativisticRevolute( r3JointSim* base, r3StepContext* context )
{
	r3RevoluteJoint* hinge = &base->revoluteJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3RelativisticHingeAxes( hinge, &joint );
	const r3World* world = context->world;
	hinge->linearImpulse =
		r3WarmStartMomentumJointVector( &joint, world, hinge->linearImpulse, false, FLT_MAX );

	float motorLimit = hinge->enableMotor ? hinge->maxMotorTorque * context->h : 0.0f;
	hinge->motorImpulse = r3ClampFloat( hinge->motorImpulse, -motorLimit, motorLimit );
	if ( !hinge->enableSpring )
	{
		hinge->springImpulse = 0.0f;
	}
	if ( !hinge->enableLimit )
	{
		hinge->lowerImpulse = 0.0f;
		hinge->upperImpulse = 0.0f;
	}

	r3Vec3 impulse = r3MulSV( hinge->perpImpulse.x, hinge->perpAxisX );
	impulse = r3MulAdd( impulse, hinge->perpImpulse.y, hinge->perpAxisY );
	float axial =
		hinge->springImpulse + hinge->motorImpulse + hinge->lowerImpulse - hinge->upperImpulse;
	impulse = r3MulAdd( impulse, axial, hinge->rotationAxisZ );
	r3WarmStartMomentumJointVector( &joint, world, impulse, true, FLT_MAX );
}

static void r3SolveRelativisticRevolute( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3RevoluteJoint* hinge = &base->revoluteJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3Quat relative = r3RelativisticHingeAxes( hinge, &joint );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	r3Softness position = useBias ? base->constraintSoftness : rigid;

	r3Vec3d linearTarget = r3Scale3d( -position.biasRate, joint.separation );
	hinge->linearImpulse = r3SolveMomentumJointVector( &joint, world, hinge->linearImpulse,
													   linearTarget, position, false, FLT_MAX );

	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( hinge->perpAxisX ) );
	hinge->perpImpulse.x = (float)r3SolveMomentumJointAxis( world, &joint.row, hinge->perpImpulse.x,
															-position.biasRate * relative.v.x,
															position, -FLT_MAX, FLT_MAX );
	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( hinge->perpAxisY ) );
	hinge->perpImpulse.y = (float)r3SolveMomentumJointAxis( world, &joint.row, hinge->perpImpulse.y,
															-position.biasRate * relative.v.y,
															position, -FLT_MAX, FLT_MAX );

	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( hinge->rotationAxisZ ) );
	double angle = r3GetTwistAngle( relative );
	if ( hinge->enableSpring )
	{
		double target = -hinge->springSoftness.biasRate * ( angle - hinge->targetAngle );
		hinge->springImpulse =
			(float)r3SolveMomentumJointAxis( world, &joint.row, hinge->springImpulse, target,
											 hinge->springSoftness, -FLT_MAX, FLT_MAX );
	}
	if ( hinge->enableMotor )
	{
		double limit = (double)hinge->maxMotorTorque * context->h;
		hinge->motorImpulse = (float)r3SolveMomentumJointAxis(
			world, &joint.row, hinge->motorImpulse, hinge->motorSpeed, rigid, -limit, limit );
	}
	if ( hinge->enableLimit )
	{
		double lowerGap = angle - hinge->lowerAngle;
		double upperGap = hinge->upperAngle - angle;
		double lowerTarget = -lowerGap * ( lowerGap > 0.0 ? context->inv_h : position.biasRate );
		double upperTarget = upperGap * ( upperGap > 0.0 ? context->inv_h : position.biasRate );
		hinge->lowerImpulse = (float)r3SolveMomentumJointAxis(
			world, &joint.row, hinge->lowerImpulse, lowerTarget, rigid, 0.0, FLT_MAX );
		hinge->upperImpulse = (float)-r3SolveMomentumJointAxis(
			world, &joint.row, -hinge->upperImpulse, upperTarget, rigid, -FLT_MAX, 0.0 );
	}
}

void r3WarmStartRevoluteJoint( r3JointSim* base, r3StepContext* context )
{
	if ( r3UsesMomentumJoint( context->world, base ) )
	{
		r3WarmStartRelativisticRevolute( base, context );
		return;
	}

	R3_ASSERT( base->type == r3_revoluteJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3RevoluteJoint* joint = &base->revoluteJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	float axialImpulse = joint->springImpulse + joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse;
	r3Vec3 angularImpulse =
		r3Add( r3MulSV( joint->perpImpulse.x, joint->perpAxisX ), r3MulSV( joint->perpImpulse.y, joint->perpAxisY ) );
	angularImpulse = r3MulAdd( angularImpulse, axialImpulse, joint->rotationAxisZ );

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

void r3SolveRevoluteJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( r3UsesMomentumJoint( context->world, base ) )
	{
		r3SolveRelativisticRevolute( base, context, useBias );
		return;
	}

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3RevoluteJoint* joint = &base->revoluteJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	bool fixedRotation = base->fixedRotation;
	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the rotation angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	if ( fixedRotation == false && ( joint->enableSpring || joint->enableMotor || joint->enableLimit ) )
	{
		r3Vec3 axis = joint->rotationAxisZ;
		r3Vec3 gA = r3MulMV( iA, axis );
		r3Vec3 gB = r3MulMV( iB, axis );
		float k = r3Dot( axis, r3Add( gA, gB ) );
		float axialCdot = r3Dot( r3Sub( wB, wA ), axis );
		float axialImpulse = 0.0f;

		// Solve spring
		if ( joint->enableSpring )
		{
			// Get the substep relative rotation
			float targetAngle = joint->targetAngle;
			float angle = r3GetTwistAngle( relQ );
			float c = angle - targetAngle;

			float bias = joint->springSoftness.biasRate * c;
			float massScale = joint->springSoftness.massScale;
			float impulseScale = joint->springSoftness.impulseScale;

			float deltaImpulse = -massScale * joint->axialMass * ( axialCdot + bias ) - impulseScale * joint->springImpulse;
			joint->springImpulse += deltaImpulse;

			axialCdot += k * deltaImpulse;
			axialImpulse += deltaImpulse;
		}

		if ( joint->enableMotor )
		{
			float cdot = axialCdot - joint->motorSpeed;
			float oldImpulse = joint->motorImpulse;
			float maxImpulse = joint->maxMotorTorque * context->h;
			float deltaImpulse = r3ClampFloat( -joint->axialMass * cdot, -maxImpulse - oldImpulse, maxImpulse - oldImpulse );
			joint->motorImpulse = oldImpulse + deltaImpulse;

			axialCdot += k * deltaImpulse;
			axialImpulse += deltaImpulse;
		}

		if ( joint->enableLimit )
		{
			float angle = r3GetTwistAngle( relQ );

			// todo does an updated twist axis help?

			// Lower limit
			{
				float c = angle - joint->lowerAngle;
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

				float oldImpulse = joint->lowerImpulse;
				float deltaImpulse =
					r3MaxFloat( -massScale * joint->axialMass * ( axialCdot + bias ) - impulseScale * oldImpulse, -oldImpulse );
				joint->lowerImpulse = oldImpulse + deltaImpulse;

				axialCdot += k * deltaImpulse;
				axialImpulse += deltaImpulse;
			}

			// Upper limit
			{
				float c = joint->upperAngle - angle;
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
				float cdot = -axialCdot;
				float oldImpulse = joint->upperImpulse;
				float deltaImpulse =
					r3MaxFloat( -massScale * joint->axialMass * ( cdot + bias ) - impulseScale * oldImpulse, -oldImpulse );
				joint->upperImpulse = oldImpulse + deltaImpulse;

				// sign flipped on applied impulse
				axialImpulse -= deltaImpulse;
			}
		}

		wA = r3MulSub( wA, axialImpulse, gA );
		wB = r3MulAdd( wB, axialImpulse, gB );
	}

	// Collinearity constraint
	if ( fixedRotation == false )
	{
		r3Vec2 bias = { 0.0f, 0.0f };
		float massScale = 1.0f;
		float impulseScale = 0.0f;

		if ( useBias )
		{
			r3Vec2 c = { relQ.v.x, relQ.v.y };
			bias = r3MulSV2( base->constraintSoftness.biasRate, c );
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		// Collinearity constraint as 2-by-2
		r3Vec3 perpAxisX =
			r3MulSV( 0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
		r3Vec3 perpAxisY =
			r3MulSV( 0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );
		joint->perpAxisX = perpAxisX;
		joint->perpAxisY = perpAxisY;

		r3Matrix3 invInertiaSum = r3AddMM( iA, iB );
		float kxx = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisX ) );
		float kyy = r3Dot( perpAxisY, r3MulMV( invInertiaSum, perpAxisY ) );
		float kxy = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisY ) );

		r3Matrix2 k = { { kxx, kxy }, { kxy, kyy } };

		r3Vec3 wRel = r3Sub( wB, wA );
		r3Vec2 cdot = { r3Dot( wRel, perpAxisX ), r3Dot( wRel, perpAxisY ) };
		r3Vec2 oldImpulse = joint->perpImpulse;
		r3Vec2 sol = r3Solve2( k, r3Add2( cdot, bias ) );
		r3Vec2 deltaImpulse = r3Sub2( r3MulSV2( -massScale, sol ), r3MulSV2( impulseScale, oldImpulse ) );
		joint->perpImpulse = r3Add2( joint->perpImpulse, deltaImpulse );

		r3Vec3 angularImpulse = r3Add( r3MulSV( deltaImpulse.x, perpAxisX ), r3MulSV( deltaImpulse.y, perpAxisY ) );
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

			r3Vec3 separation = r3Add( r3Add( r3Sub( dcB, dcA ), r3Sub( rB, rA ) ), joint->deltaCenter );

			bias = r3MulSV( base->constraintSoftness.biasRate, separation );
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		r3Vec3 b = r3SolvePointConstraint( mA, mB, base->invIA, base->invIB, rA, rB, r3Add( cdot, bias ) );

		r3Vec3 impulse = r3Sub( r3MulSV( -massScale, b ), r3MulSV( impulseScale, joint->linearImpulse ) );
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

void r3DrawRevoluteJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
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

	r3RevoluteJoint* joint = &base->revoluteJoint;
	enum { kSliceCount = 16 };

	// Twist limit
	if ( joint->enableLimit )
	{
		r3Quat quatA = frameA.q;
		r3Quat quatB = frameB.q;

		if ( r3DotQuat( quatA, quatB ) < 0.0f )
		{
			// this keeps the twist angle in the range [-pi, pi]
			quatB = r3NegateQuat( quatB );
		}

		r3Quat relQ = r3InvMulQuat( quatA, quatB );

		const float wedgeRadius = 0.2f * scale;
		for ( int index = 0; index < kSliceCount; ++index )
		{
			float t1 = (float)( index + 0 ) / kSliceCount;
			float alpha1 = ( 1.0f - t1 ) * joint->lowerAngle + t1 * joint->upperAngle;
			float t2 = (float)( index + 1 ) / kSliceCount;
			float alpha2 = ( 1.0f - t2 ) * joint->lowerAngle + t2 * joint->upperAngle;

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
}
