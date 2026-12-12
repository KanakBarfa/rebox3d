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

// Linear constraint (point-to-line)
// joint axis is along joint frame A local z-axis
// perpX and perpY are world vectors fixed in A
//
// d = pB - pA = xB + rB - xA - rA
// Cx = dot(perpX, d)
// Cy = dot(perpY, d)

// CdotX = dot(d, cross(wA, perpX)) + dot(perpX, vB + cross(wB, rB) - vA - cross(wA, rA))
//      = -dot(perpX, vA) - dot(cross(d + rA, perpX), wA) + dot(perpX, vB) + dot(cross(rB, perpX), vB)
// Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]
// similar for perpY
//
// Simplification dropping dot(d, cross(wA, perpX)) (todo needs testing)
// CdotXs = dot(perpX, vB + cross(wB, rB) - vA - cross(wA, rA))
// Jxs = [-perpX, -cross(rA, perpX), perpX, cross(rB, perpX)]

// Motor/limit/spring linear constraint
// axis is the world joint axis fixed in A

// C = dot(axis, d)
// Cdot = dot(d, cross(wA, axis)) + dot(axis, vB + cross(wB, rB) - vA - cross(wA, rA))
// Cdot = -dot(axis, vA) - dot(cross(d + rA, axis), wA) + dot(axis, vB) + dot(cross(rB, axis), vB)
// J = [-axis -cross(d + rA, axis) axis cross(rB, axis)]
//
// Simplified (todo needs testing)
// Cdot = -dot(axis, vA) - dot(cross(rA, axis), wA) + dot(axis, vB) + dot(cross(rB, axis), vB)
// J = [-axis -cross(rA, axis) axis cross(rB, axis)]

// Predictive limit is applied even when the limit is not active.
// Prevents a constraint speed that can lead to a constraint error in one time step.
// Want C2 = C1 + h * Cdot >= 0
// Or:
// Cdot + C1/h >= 0
// I do not apply a negative constraint error because that is handled in position correction.
// So:
// Cdot + max(C1, 0)/h >= 0

void r3PrismaticJoint_EnableLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointEnableLimit, jointId, enableLimit );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	if ( enableLimit != base->prismaticJoint.enableLimit )
	{
		base->prismaticJoint.lowerImpulse = 0.0f;
		base->prismaticJoint.upperImpulse = 0.0f;
	}
	base->prismaticJoint.enableLimit = enableLimit;
}

bool r3PrismaticJoint_IsLimitEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.enableLimit;
}

float r3PrismaticJoint_GetLowerLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.lowerTranslation;
}

float r3PrismaticJoint_GetUpperLimit( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.upperTranslation;
}

void r3PrismaticJoint_SetLimits( r3JointId jointId, float lower, float upper )
{
	R3_ASSERT( r3IsValidFloat( lower ) && r3IsValidFloat( upper ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetLimits, jointId, lower, upper );
	float lowerAngle = r3MinFloat( lower, upper );
	float upperAngle = r3MaxFloat( lower, upper );

	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.lowerTranslation = lowerAngle;
	base->prismaticJoint.upperTranslation = upperAngle;
}

float r3PrismaticJoint_GetTranslation( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );

	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		r3Vec3d axis = r3ToVec3d( r3RotateVector( joint.frameA, r3Vec3_axisX ) );
		return (float)r3Dot3d( joint.separation, axis );
	}
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3WorldTransform transformB = r3GetBodyTransform( world, base->bodyIdB );

	r3Vec3 jointAxis = r3RotateVector( base->localFrameA.q, r3Vec3_axisX );
	jointAxis = r3RotateVector( transformA.q, jointAxis );

	r3Vec3 anchorA = r3RotateVector( transformA.q, base->localFrameA.p );
	r3Vec3 anchorB = r3RotateVector( transformB.q, base->localFrameB.p );
	r3Vec3 d = r3Add( r3SubPos( transformB.p, transformA.p ), r3Sub( anchorB, anchorA ) );
	float translation = r3Dot( d, jointAxis );
	return translation;
}

void r3PrismaticJoint_EnableSpring( r3JointId jointId, bool enableSpring )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointEnableSpring, jointId, enableSpring );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	if ( enableSpring != base->prismaticJoint.enableSpring )
	{
		base->prismaticJoint.springImpulse = 0.0f;
	}
	base->prismaticJoint.enableSpring = enableSpring;
}

bool r3PrismaticJoint_IsSpringEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.enableSpring;
}

void r3PrismaticJoint_SetTargetTranslation( r3JointId jointId, float targetTranslation )
{
	R3_ASSERT( r3IsValidFloat( targetTranslation ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetTargetTranslation, jointId, targetTranslation );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.targetTranslation = targetTranslation;
}

float r3PrismaticJoint_GetTargetTranslation( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.targetTranslation;
}

void r3PrismaticJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetSpringHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.hertz = hertz;
}

float r3PrismaticJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.hertz;
}

void r3PrismaticJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetSpringDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.dampingRatio = dampingRatio;
}

float r3PrismaticJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.dampingRatio;
}

void r3PrismaticJoint_EnableMotor( r3JointId jointId, bool enableMotor )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointEnableMotor, jointId, enableMotor );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	if ( enableMotor != base->prismaticJoint.enableMotor )
	{
		base->prismaticJoint.motorImpulse = 0.0f;
	}
	base->prismaticJoint.enableMotor = enableMotor;
}

bool r3PrismaticJoint_IsMotorEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.enableMotor;
}

void r3PrismaticJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed )
{
	R3_ASSERT( r3IsValidFloat( motorSpeed ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetMotorSpeed, jointId, motorSpeed );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.motorSpeed = motorSpeed;
}

float r3PrismaticJoint_GetMotorSpeed( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.motorSpeed;
}

void r3PrismaticJoint_SetMaxMotorForce( r3JointId jointId, float maxForce )
{
	R3_ASSERT( r3IsValidFloat( maxForce ) && maxForce >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PrismaticJointSetMaxMotorForce, jointId, maxForce );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	base->prismaticJoint.maxMotorForce = maxForce;
}

float r3PrismaticJoint_GetMaxMotorForce( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return base->prismaticJoint.maxMotorForce;
}

float r3PrismaticJoint_GetMotorForce( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );
	return world->inv_h * base->prismaticJoint.motorImpulse;
}

float r3PrismaticJoint_GetSpeed( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_prismaticJoint );

	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		r3Vec3d axis = r3ToVec3d( r3RotateVector( joint.frameA, r3Vec3_axisX ) );
		r3SetMomentumJointMovingAxis( &joint, world, axis );
		double derivative;
		return (float)r3MomentumAxisSpeed( &joint.row, 0.0, world->speedOfLight, &derivative );
	}

	r3Body* bodyA = r3Array_Get( world->bodies, base->bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, base->bodyIdB );
	r3BodySim* bodySimA = r3GetBodySim( world, bodyA );
	r3BodySim* bodySimB = r3GetBodySim( world, bodyB );
	r3BodyState* stateA = r3GetBodyState( world, bodyA );
	r3BodyState* stateB = r3GetBodyState( world, bodyB );

	r3Quat qA = bodySimA->transform.q;
	r3Quat qB = bodySimB->transform.q;

	r3Vec3 axisA = r3RotateVector( qA, r3RotateVector( base->localFrameA.q, r3Vec3_axisX ) );
	r3Vec3 rA = r3RotateVector( qA, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	r3Vec3 rB = r3RotateVector( qB, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	// Difference the centers in double so the speed stays exact far from the origin.
	r3Vec3 d = r3Add( r3SubPos( bodySimB->center, bodySimA->center ), r3Sub( rB, rA ) );

	r3Vec3 vA = stateA ? stateA->linearVelocity : r3Vec3_zero;
	r3Vec3 vB = stateB ? stateB->linearVelocity : r3Vec3_zero;
	r3Vec3 wA = stateA ? stateA->angularVelocity : r3Vec3_zero;
	r3Vec3 wB = stateB ? stateB->angularVelocity : r3Vec3_zero;

	r3Vec3 vRel = r3Sub( r3Add( vB, r3Cross( wB, rB ) ), r3Add( vA, r3Cross( wA, rA ) ) );

	// The axis moves with body A, so account for its rotation.
	float speed = r3Dot( d, r3Cross( wA, axisA ) ) + r3Dot( axisA, vRel );
	return speed;
}

r3Vec3 r3GetPrismaticJointForce( r3World* world, r3JointSim* base )
{

	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		const r3PrismaticJoint* slider = &base->prismaticJoint;
		float axial = slider->motorImpulse + slider->lowerImpulse - slider->upperImpulse +
					  slider->springImpulse;
		r3Vec3 impulse = { axial, slider->perpImpulse.x, slider->perpImpulse.y };
		return r3MulSV( world->inv_h, r3RotateVector( joint.frameA, impulse ) );
	}
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3PrismaticJoint* joint = &base->prismaticJoint;

	// impulse in joint space
	r3Vec3 impulse = {
		joint->perpImpulse.x,
		joint->perpImpulse.y,
		joint->motorImpulse + joint->lowerImpulse + joint->upperImpulse + joint->springImpulse,
	};

	// convert impulse to force
	r3Vec3 force = r3MulSV( world->inv_h, impulse );

	// convert to body space
	force = r3RotateVector( base->localFrameA.q, force );

	// convert to world space
	force = r3RotateVector( transformA.q, force );
	return force;
}

r3Vec3 r3GetPrismaticJointTorque( r3World* world, r3JointSim* base )
{

	if ( r3UsesMomentumJoint( world, base ) )
	{
		return r3MulSV( world->inv_h, base->prismaticJoint.angularImpulse );
	}
	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3PrismaticJoint* joint = &base->prismaticJoint;

	r3Vec3 torque = r3MulSV( world->inv_h, joint->angularImpulse );
	torque = r3RotateVector( base->localFrameA.q, torque );
	torque = r3RotateVector( transformA.q, torque );
	return torque;
}

void r3PreparePrismaticJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_prismaticJoint );

	r3World* world = context->world;

	r3Body* bodyA = r3Array_Get( world->bodies, base->bodyIdA  );
	r3Body* bodyB = r3Array_Get( world->bodies, base->bodyIdB  );

	R3_ASSERT( bodyA->setIndex == r3_awakeSet || bodyB->setIndex == r3_awakeSet );
	r3SolverSet* setA = r3Array_Get( world->solverSets, bodyA->setIndex );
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

	r3PrismaticJoint* joint = &base->prismaticJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );
	joint->rotationMass = r3InvertMatrix( invInertiaSum );

	// Initial joint axes in world space
	r3Matrix3 matrixA = r3MakeMatrixFromQuat( joint->frameA.q );
	joint->jointAxis = matrixA.cx;
	joint->perpAxisY = matrixA.cy;
	joint->perpAxisZ = matrixA.cz;

	joint->springSoftness = r3MakeSoft( joint->hertz, joint->dampingRatio, context->h );

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->perpImpulse = (r3Vec2){ 0.0f, 0.0f };
		joint->angularImpulse = (r3Vec3){ 0.0f, 0.0f, 0.0f };
		joint->motorImpulse = 0.0f;
		joint->springImpulse = 0.0f;
		joint->lowerImpulse = 0.0f;
		joint->upperImpulse = 0.0f;
	}
}

static void r3WarmStartRelativisticPrismatic( r3JointSim* base, r3StepContext* context )
{
	r3PrismaticJoint* slider = &base->prismaticJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	slider->angularImpulse =
		r3WarmStartMomentumJointVector( &joint, world, slider->angularImpulse, true, FLT_MAX );

	double motorLimit = slider->enableMotor ? (double)slider->maxMotorForce * context->h : 0.0;
	slider->motorImpulse = (float)fmin( motorLimit, fmax( -motorLimit, slider->motorImpulse ) );
	if ( !slider->enableSpring )
	{
		slider->springImpulse = 0.0f;
	}
	if ( !slider->enableLimit )
	{
		slider->lowerImpulse = 0.0f;
		slider->upperImpulse = 0.0f;
	}

	float axial =
		slider->springImpulse + slider->motorImpulse + slider->lowerImpulse - slider->upperImpulse;
	r3Vec3 cached = r3RotateVector(
		joint.frameA, (r3Vec3){ axial, slider->perpImpulse.x, slider->perpImpulse.y } );
	double length = r3Length3d( r3ToVec3d( cached ) );
	if ( length > 0.0 )
	{
		r3SetMomentumJointMovingAxis( &joint, world,
									  r3Scale3d( 1.0 / length, r3ToVec3d( cached ) ) );
		float ratio = (float)( r3WarmStartMomentumJointAxis( world, &joint.row, length ) / length );
		slider->perpImpulse = r3MulSV2( ratio, slider->perpImpulse );
		slider->springImpulse *= ratio;
		slider->motorImpulse *= ratio;
		slider->lowerImpulse *= ratio;
		slider->upperImpulse *= ratio;
	}
}

static void r3SolveRelativisticPrismatic( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3PrismaticJoint* slider = &base->prismaticJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	r3Softness position = useBias ? base->constraintSoftness : rigid;
	r3Vec3d angularTarget =
		r3Scale3d( -position.biasRate, r3ToVec3d( r3MomentumJointRotationError( &joint ) ) );
	slider->angularImpulse = r3SolveMomentumJointVector( &joint, world, slider->angularImpulse,
														 angularTarget, position, true, FLT_MAX );

	r3Vec3d axisY = r3ToVec3d( r3RotateVector( joint.frameA, r3Vec3_axisY ) );
	r3SetMomentumJointMovingAxis( &joint, world, axisY );
	slider->perpImpulse.x = (float)r3SolveMomentumJointAxis(
		world, &joint.row, slider->perpImpulse.x,
		-position.biasRate * r3Dot3d( joint.separation, axisY ), position, -FLT_MAX, FLT_MAX );
	r3Vec3d axisZ = r3ToVec3d( r3RotateVector( joint.frameA, r3Vec3_axisZ ) );
	r3SetMomentumJointMovingAxis( &joint, world, axisZ );
	slider->perpImpulse.y = (float)r3SolveMomentumJointAxis(
		world, &joint.row, slider->perpImpulse.y,
		-position.biasRate * r3Dot3d( joint.separation, axisZ ), position, -FLT_MAX, FLT_MAX );

	r3Vec3d axisX = r3ToVec3d( r3RotateVector( joint.frameA, r3Vec3_axisX ) );
	r3SetMomentumJointMovingAxis( &joint, world, axisX );
	double translation = r3Dot3d( joint.separation, axisX );
	if ( slider->enableSpring )
	{
		double target =
			-slider->springSoftness.biasRate * ( translation - slider->targetTranslation );
		slider->springImpulse =
			(float)r3SolveMomentumJointAxis( world, &joint.row, slider->springImpulse, target,
											 slider->springSoftness, -FLT_MAX, FLT_MAX );
	}
	if ( slider->enableMotor )
	{
		double limit = (double)slider->maxMotorForce * context->h;
		slider->motorImpulse = (float)r3SolveMomentumJointAxis(
			world, &joint.row, slider->motorImpulse, slider->motorSpeed, rigid, -limit, limit );
	}
	if ( slider->enableLimit )
	{
		r3SolveMomentumJointLimits( context, &joint.row, translation - slider->lowerTranslation,
									slider->upperTranslation - translation, position.biasRate,
									&slider->lowerImpulse, &slider->upperImpulse );
	}
}

void r3WarmStartPrismaticJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticPrismatic( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_prismaticJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3PrismaticJoint* joint = &base->prismaticJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	// todo make this code and the wheel joint more similar

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );
	r3Vec3 d = r3Add( r3Add( r3Sub( stateB->deltaPosition, stateA->deltaPosition ), joint->deltaCenter ), r3Sub( rB, rA ) );
	r3Vec3 jointAxis = r3RotateVector( stateA->deltaRotation, joint->jointAxis );
	r3Vec3 sAx = r3Cross( r3Add( rA, d ), jointAxis );
	r3Vec3 sBx = r3Cross( rB, jointAxis );

	r3Vec3 perpY = r3RotateVector( stateA->deltaRotation, joint->perpAxisY );
	r3Vec3 perpZ = r3RotateVector( stateA->deltaRotation, joint->perpAxisZ );
	r3Vec3 sAy = r3Cross( r3Add( rA, d ), perpY );
	r3Vec3 sBy = r3Cross( rB, perpY );
	r3Vec3 sAz = r3Cross( r3Add( rA, d ), perpZ );
	r3Vec3 sBz = r3Cross( rB, perpZ );

	float axialImpulse = joint->springImpulse + joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse;
	r3Vec2 perpImpulse = joint->perpImpulse;

	r3Vec3 P = r3Blend3( axialImpulse, jointAxis, perpImpulse.x, perpY, perpImpulse.y, perpZ );
	r3Vec3 LA = r3Add( r3Blend3( axialImpulse, sAx, perpImpulse.x, sAy, perpImpulse.y, sAz ), joint->angularImpulse );
	r3Vec3 LB = r3Add( r3Blend3( axialImpulse, sBx, perpImpulse.x, sBy, perpImpulse.y, sBz ), joint->angularImpulse );

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;
	vA = r3MulSub( vA, mA, P );
	wA = r3Sub( wA, r3MulMV( iA, LA ) );
	vB = r3MulAdd( vB, mB, P );
	wB = r3Add( wB, r3MulMV( iB, LB ) );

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

void r3SolvePrismaticJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticPrismatic( base, context, useBias );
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

	r3PrismaticJoint* joint = &base->prismaticJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	bool fixedRotation = base->fixedRotation;
	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Vec3 dcA = stateA->deltaPosition;
	r3Vec3 dcB = stateB->deltaPosition;
	r3Vec3 d = r3Add( r3Add( r3Sub( dcB, dcA ), joint->deltaCenter ), r3Sub( rB, rA ) );

	r3Vec3 jointAxis = r3RotateVector( stateA->deltaRotation, joint->jointAxis );
	r3Vec3 sAx = r3Cross( r3Add( rA, d ), jointAxis );
	r3Vec3 sBx = r3Cross( rB, jointAxis );
	float jointTranslation = r3Dot( d, jointAxis );
	float targetTranslation = joint->targetTranslation;

	// The axial effective mass must be fresh to avoid divergence when the joint is stressed
	float ka = mA + mB + r3Dot( sAx, r3MulMV( iA, sAx ) ) + r3Dot( sBx, r3MulMV( iB, sBx ) );
	float axialMass = ka > 0.0f ? 1.0f / ka : 0.0f;

	// Solve spring
	if ( joint->enableSpring && fixedRotation == false )
	{
		// Get the substep relative rotation
		float c = jointTranslation - targetTranslation;

		float bias = joint->springSoftness.biasRate * c;
		float massScale = joint->springSoftness.massScale;
		float impulseScale = joint->springSoftness.impulseScale;

		r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
		float cdot = r3Dot( vRel, jointAxis );
		float deltaImpulse = -massScale * axialMass * ( cdot + bias ) - impulseScale * joint->springImpulse;
		joint->springImpulse += deltaImpulse;

		r3Vec3 P = r3MulSV( deltaImpulse, jointAxis );
		r3Vec3 LA = r3MulSV( deltaImpulse, sAx );
		r3Vec3 LB = r3MulSV( deltaImpulse, sBx );

		vA = r3MulSub( vA, mA, P );
		wA = r3Sub( wA, r3MulMV( iA, LA ) );
		vB = r3MulAdd( vB, mB, P );
		wB = r3Add( wB, r3MulMV( iB, LB ) );
	}

	if ( joint->enableMotor && fixedRotation == false )
	{
		r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
		float cdot = r3Dot( vRel, jointAxis ) - joint->motorSpeed;

		float deltaImpulse = -axialMass * cdot;
		float newImpulse = joint->motorImpulse + deltaImpulse;
		float maxImpulse = joint->maxMotorForce * context->h;
		newImpulse = r3ClampFloat( newImpulse, -maxImpulse, maxImpulse );
		deltaImpulse = newImpulse - joint->motorImpulse;
		joint->motorImpulse = newImpulse;

		r3Vec3 P = r3MulSV( deltaImpulse, jointAxis );
		r3Vec3 LA = r3MulSV( deltaImpulse, sAx );
		r3Vec3 LB = r3MulSV( deltaImpulse, sBx );

		vA = r3MulSub( vA, mA, P );
		wA = r3Sub( wA, r3MulMV( iA, LA ) );
		vB = r3MulAdd( vB, mB, P );
		wB = r3Add( wB, r3MulMV( iB, LB ) );
	}

	if ( joint->enableLimit && fixedRotation == false )
	{
		float speculativeDistance = 0.25f * ( joint->upperTranslation - joint->lowerTranslation );

		// Lower limit
		{
			float C = jointTranslation - joint->lowerTranslation;

			if ( C < speculativeDistance )
			{
				float bias = 0.0f;
				float massScale = 1.0f;
				float impulseScale = 0.0f;
				if ( C > 0.0f )
				{
					// speculation
					bias = C * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * C;
					massScale = base->constraintSoftness.massScale;
					impulseScale = base->constraintSoftness.impulseScale;
				}

				r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
				float cdot = r3Dot( vRel, jointAxis );
				float oldImpulse = joint->lowerImpulse;
				float deltaImpulse = -massScale * axialMass * ( cdot + bias ) - impulseScale * oldImpulse;
				joint->lowerImpulse = r3MaxFloat( oldImpulse + deltaImpulse, 0.0f );
				deltaImpulse = joint->lowerImpulse - oldImpulse;

				r3Vec3 P = r3MulSV( deltaImpulse, jointAxis );
				r3Vec3 LA = r3MulSV( deltaImpulse, sAx );
				r3Vec3 LB = r3MulSV( deltaImpulse, sBx );

				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, LA ) );
				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, LB ) );
			}
			else
			{
				joint->lowerImpulse = 0.0f;
			}
		}

		// Upper limit
		{
			float C = joint->upperTranslation - jointTranslation;

			if ( C < speculativeDistance )
			{
				float bias = 0.0f;
				float massScale = 1.0f;
				float impulseScale = 0.0f;
				if ( C > 0.0f )
				{
					// speculation
					bias = C * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * C;
					massScale = base->constraintSoftness.massScale;
					impulseScale = base->constraintSoftness.impulseScale;
				}

				// sign flipped on Cdot
				r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
				float cdot = -r3Dot( vRel, jointAxis );
				float oldImpulse = joint->upperImpulse;
				float deltaImpulse = -massScale * axialMass * ( cdot + bias ) - impulseScale * oldImpulse;
				joint->upperImpulse = r3MaxFloat( oldImpulse + deltaImpulse, 0.0f );

				// sign flipped on applied impulse
				float negDeltaImpulse = oldImpulse - joint->upperImpulse;
				r3Vec3 P = r3MulSV( negDeltaImpulse, jointAxis );
				r3Vec3 LA = r3MulSV( negDeltaImpulse, sAx );
				r3Vec3 LB = r3MulSV( negDeltaImpulse, sBx );

				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, LA ) );
				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, LB ) );
			}
			else
			{
				joint->upperImpulse = 0.0f;
			}
		}
	}

	// Rotation constraint
	if ( fixedRotation == false )
	{
		r3Vec3 bias = { 0.0f, 0.0f, 0.0f };
		float massScale = 1.0f;
		float impulseScale = 0.0f;

		if ( useBias )
		{
			r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
			r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );

			r3Quat relQ = r3InvMulQuat( quatA, quatB );
			r3Quat targetQuat = r3Quat_identity;
			r3Vec3 deltaRotation = r3DeltaQuatToRotation( relQ, targetQuat );
			r3Vec3 c = r3Neg( r3RotateVector( quatA, deltaRotation ) );

			bias = r3MulSV( base->constraintSoftness.biasRate, c );
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		r3Vec3 cdot = r3Sub( wB, wA );
		r3Vec3 impulse = r3Sub(
			r3MulSV( -massScale, r3MulMV( joint->rotationMass, r3Add( cdot, bias ) ) ),
			r3MulSV( impulseScale, joint->angularImpulse ) );
		joint->angularImpulse = r3Add( joint->angularImpulse, impulse );

		wA = r3Sub( wA, r3MulMV( iA, impulse ) );
		wB = r3Add( wB, r3MulMV( iB, impulse ) );
	}

	// Solve point-to-line constraint
	{
		r3Vec3 perpY = r3RotateVector( stateA->deltaRotation, joint->perpAxisY );
		r3Vec3 perpZ = r3RotateVector( stateA->deltaRotation, joint->perpAxisZ );

		r3Vec2 bias = { 0.0f, 0.0f };
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias )
		{
			r3Vec2 c = { r3Dot( perpY, d ), r3Dot( perpZ, d ) };
			bias = r3MulSV2( base->constraintSoftness.biasRate, c );
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
		r3Vec2 cdot = { r3Dot( perpY, vRel ), r3Dot( perpZ, vRel ) };

		// K = [(1/mA + 1/mB) * eye(2) - skew(rA) * invIA * skew(rA) - skew(rB) * invIB * skew(rB)]
		// Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]
		r3Vec3 sAy = r3Cross( r3Add( rA, d ), perpY );
		r3Vec3 sBy = r3Cross( rB, perpY );
		r3Vec3 sAz = r3Cross( r3Add( rA, d ), perpZ );
		r3Vec3 sBz = r3Cross( rB, perpZ );

		float kyy = mA + mB + r3Dot( sAy, r3MulMV( iA, sAy ) ) + r3Dot( sBy, r3MulMV( iB, sBy ) );
		float kyz = r3Dot( sAy, r3MulMV( iA, sAz ) ) + r3Dot( sBy, r3MulMV( iB, sBz ) );
		float kzz = mA + mB + r3Dot( sAz, r3MulMV( iA, sAz ) ) + r3Dot( sBz, r3MulMV( iB, sBz ) );

		r3Matrix2 K = { { kyy, kyz }, { kyz, kzz } };

		r3Vec2 oldImpulse = joint->perpImpulse;
		r3Vec2 sol = r3Solve2( K, r3Add2( cdot, bias ) );
		r3Vec2 deltaImpulse = r3Sub2( r3MulSV2( -massScale, sol ), r3MulSV2( impulseScale, oldImpulse ) );
		joint->perpImpulse = r3Add2( oldImpulse, deltaImpulse );

		r3Vec3 P = r3Blend2( deltaImpulse.x, perpY, deltaImpulse.y, perpZ );

		vA = r3MulSub( vA, mA, P );
		wA = r3Sub( wA, r3MulMV( iA, r3Blend2( deltaImpulse.x, sAy, deltaImpulse.y, sAz ) ) );
		vB = r3MulAdd( vB, mB, P );
		wB = r3Add( wB, r3MulMV( iB, r3Blend2( deltaImpulse.x, sBy, deltaImpulse.y, sBz ) ) );
	}

	R3_ASSERT( r3IsValidVec3( vA ) );
	R3_ASSERT( r3IsValidVec3( wA ) );
	R3_ASSERT( r3IsValidVec3( vB ) );
	R3_ASSERT( r3IsValidVec3( wB ) );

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

void r3DrawPrismaticJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	r3WorldTransform frameA = r3MulWorldTransforms( transformA, base->localFrameA );
	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );

	r3Matrix3 R = r3MakeMatrixFromQuat( frameA.q );
	r3Vec3 axis = R.cx;
	r3Vec3 perpY = R.cy;
	r3Vec3 perpZ = R.cz;

	float s = 0.2f * scale;
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( s, perpY ) ), r3_colorGreen, draw->context );
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( s, perpZ ) ), r3_colorBlue, draw->context );

	r3PrismaticJoint* joint = &base->prismaticJoint;
	if ( joint->enableLimit )
	{
		r3Pos p1 = r3OffsetPos( frameA.p, r3MulSV( joint->lowerTranslation, axis ) );
		r3Pos p2 = r3OffsetPos( frameA.p, r3MulSV( joint->upperTranslation, axis ) );
		draw->DrawSegmentFcn( p1, p2, r3_colorOrange, draw->context );
		draw->DrawPointFcn( p1, 10.0f, r3_colorGreen, draw->context );
		draw->DrawPointFcn( p2, 10.0f, r3_colorRed, draw->context );
	}
	else
	{
		r3Pos p1 = r3OffsetPos( frameA.p, r3MulSV( -0.5f * scale, axis ) );
		r3Pos p2 = r3OffsetPos( frameA.p, r3MulSV( 0.5f * scale, axis ) );
		draw->DrawSegmentFcn( p1, p2, r3_colorOrange, draw->context );
	}

	draw->DrawPointFcn( frameB.p, 8.0f, r3_colorViolet, draw->context );
}
