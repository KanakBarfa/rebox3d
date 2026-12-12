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

void r3MotorJoint_SetLinearVelocity( r3JointId jointId, r3Vec3 velocity )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetLinearVelocity, jointId, velocity );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.linearVelocity = velocity;
}

r3Vec3 r3MotorJoint_GetLinearVelocity( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.linearVelocity;
}

void r3MotorJoint_SetAngularVelocity( r3JointId jointId, r3Vec3 velocity )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetAngularVelocity, jointId, velocity );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.angularVelocity = velocity;
}

r3Vec3 r3MotorJoint_GetAngularVelocity( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.angularVelocity;
}

void r3MotorJoint_SetMaxVelocityTorque( r3JointId jointId, float maxTorque )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetMaxVelocityTorque, jointId, maxTorque );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.maxVelocityTorque = maxTorque;
}

float r3MotorJoint_GetMaxVelocityTorque( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.maxVelocityTorque;
}

void r3MotorJoint_SetMaxVelocityForce( r3JointId jointId, float maxForce )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetMaxVelocityForce, jointId, maxForce );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.maxVelocityForce = maxForce;
}

float r3MotorJoint_GetMaxVelocityForce( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.maxVelocityForce;
}

void r3MotorJoint_SetLinearHertz( r3JointId jointId, float hertz )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetLinearHertz, jointId, hertz );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.linearHertz = hertz;
}

float r3MotorJoint_GetLinearHertz( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.linearHertz;
}

void r3MotorJoint_SetLinearDampingRatio( r3JointId jointId, float damping )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetLinearDampingRatio, jointId, damping );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.linearDampingRatio = damping;
}

float r3MotorJoint_GetLinearDampingRatio( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.linearDampingRatio;
}

void r3MotorJoint_SetAngularHertz( r3JointId jointId, float hertz )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetAngularHertz, jointId, hertz );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.angularHertz = hertz;
}

float r3MotorJoint_GetAngularHertz( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.angularHertz;
}

void r3MotorJoint_SetAngularDampingRatio( r3JointId jointId, float damping )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetAngularDampingRatio, jointId, damping );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.angularDampingRatio = damping;
}

float r3MotorJoint_GetAngularDampingRatio( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.angularDampingRatio;
}

void r3MotorJoint_SetMaxSpringForce( r3JointId jointId, float maxForce )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetMaxSpringForce, jointId, maxForce );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.maxSpringForce = r3MaxFloat( 0.0f, maxForce );
}

float r3MotorJoint_GetMaxSpringForce( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.maxSpringForce;
}

void r3MotorJoint_SetMaxSpringTorque( r3JointId jointId, float maxTorque )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MotorJointSetMaxSpringTorque, jointId, maxTorque );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	joint->motorJoint.maxSpringTorque = r3MaxFloat( 0.0f, maxTorque );
}

float r3MotorJoint_GetMaxSpringTorque( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_motorJoint );
	return joint->motorJoint.maxSpringTorque;
}

r3Vec3 r3GetMotorJointForce( r3World* world, r3JointSim* base )
{
	r3Vec3 force = r3MulSV( world->inv_h, r3Add( base->motorJoint.linearVelocityImpulse, base->motorJoint.linearSpringImpulse ) );
	return force;
}

r3Vec3 r3GetMotorJointTorque( r3World* world, r3JointSim* base )
{
	return r3MulSV( world->inv_h, r3Add( base->motorJoint.angularVelocityImpulse, base->motorJoint.angularSpringImpulse ) );
}

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I -r1_skew I r2_skew ]
// Identity used:
// w k % (rx i + ry j) = w * (-ry i + rx j)

// Angle constraint
// C = angle2 - angle1 - referenceAngle
// Cdot = w2 - w1
// J = [0 0 -1 0 0 1]
// K = invI1 + invI2

void r3PrepareMotorJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_motorJoint );

	// chase body id to the solver set where the body lives
	int idA = base->bodyIdA;
	int idB = base->bodyIdB;

	r3World* world = context->world;

	r3Body* bodyA = r3Array_Get( world->bodies, idA  );
	r3Body* bodyB = r3Array_Get( world->bodies, idB  );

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

	r3MotorJoint* joint = &base->motorJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	// Compute the initial center delta. Incremental position updates are relative to this.
	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	joint->linearSpring = r3MakeSoft( joint->linearHertz, joint->linearDampingRatio, context->h );
	joint->angularSpring = r3MakeSoft( joint->angularHertz, joint->angularDampingRatio, context->h );

	joint->angularMass = r3InvertMatrix( invInertiaSum );

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->linearVelocityImpulse = r3Vec3_zero;
		joint->angularVelocityImpulse = r3Vec3_zero;
		joint->linearSpringImpulse = r3Vec3_zero;
		joint->angularSpringImpulse = r3Vec3_zero;
	}
}

static void r3WarmStartRelativisticMotor( r3JointSim* base, r3StepContext* context )
{
	r3MotorJoint* motor = &base->motorJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	double h = context->h;
	double angularSpringLimit = motor->angularHertz > 0.0f ? h * motor->maxSpringTorque : 0.0;
	double linearSpringLimit = motor->linearHertz > 0.0f ? h * motor->maxSpringForce : 0.0;
	motor->angularSpringImpulse = r3WarmStartMomentumJointVector(
		&joint, world, motor->angularSpringImpulse, true, angularSpringLimit );
	motor->angularVelocityImpulse = r3WarmStartMomentumJointVector(
		&joint, world, motor->angularVelocityImpulse, true, h * motor->maxVelocityTorque );
	motor->linearSpringImpulse = r3WarmStartMomentumJointVector(
		&joint, world, motor->linearSpringImpulse, false, linearSpringLimit );
	motor->linearVelocityImpulse = r3WarmStartMomentumJointVector(
		&joint, world, motor->linearVelocityImpulse, false, h * motor->maxVelocityForce );
}

static void r3SolveRelativisticMotor( r3JointSim* base, r3StepContext* context )
{
	r3MotorJoint* motor = &base->motorJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	double h = context->h;
	if ( motor->maxSpringTorque > 0.0f && motor->angularHertz > 0.0f )
	{
		r3Vec3d target = r3Scale3d( -motor->angularSpring.biasRate,
									r3ToVec3d( r3MomentumJointRotationError( &joint ) ) );
		motor->angularSpringImpulse =
			r3SolveMomentumJointVector( &joint, world, motor->angularSpringImpulse, target,
										motor->angularSpring, true, h * motor->maxSpringTorque );
	}
	if ( motor->maxVelocityTorque > 0.0f )
	{
		motor->angularVelocityImpulse = r3SolveMomentumJointVector(
			&joint, world, motor->angularVelocityImpulse, r3ToVec3d( motor->angularVelocity ),
			rigid, true, h * motor->maxVelocityTorque );
	}
	if ( motor->maxSpringForce > 0.0f && motor->linearHertz > 0.0f )
	{
		r3Vec3d target = r3Scale3d( -motor->linearSpring.biasRate, joint.separation );
		motor->linearSpringImpulse =
			r3SolveMomentumJointVector( &joint, world, motor->linearSpringImpulse, target,
										motor->linearSpring, false, h * motor->maxSpringForce );
	}
	if ( motor->maxVelocityForce > 0.0f )
	{
		motor->linearVelocityImpulse = r3SolveMomentumJointVector(
			&joint, world, motor->linearVelocityImpulse, r3ToVec3d( motor->linearVelocity ), rigid,
			false, h * motor->maxVelocityForce );
	}
}

void r3WarmStartMotorJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticMotor( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_motorJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	r3MotorJoint* joint = &base->motorJoint;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Vec3 linearImpulse = r3Add( joint->linearVelocityImpulse, joint->linearSpringImpulse );
	r3Vec3 angularImpulse = r3Add( joint->angularVelocityImpulse, joint->angularSpringImpulse );

	stateA->linearVelocity = r3MulSub( stateA->linearVelocity, mA, linearImpulse );
	stateA->angularVelocity = r3Sub( stateA->angularVelocity, r3MulMV( iA, r3Add( r3Cross( rA, linearImpulse ), angularImpulse ) ) );
	stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, mB, linearImpulse );
	stateB->angularVelocity = r3Add( stateB->angularVelocity, r3MulMV( iB, r3Add( r3Cross( rB, linearImpulse ), angularImpulse ) ) );
}

void r3SolveMotorJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticMotor( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_motorJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3MotorJoint* joint = &base->motorJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the rotation angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	// angular spring
	if ( joint->maxSpringTorque > 0.0f && joint->angularHertz > 0.0f )
	{
		r3Quat targetQuat = r3Quat_identity;
		r3Vec3 deltaRotation = r3DeltaQuatToRotation( relQ, targetQuat );
		r3Vec3 c = r3Neg( r3RotateVector( quatA, deltaRotation ) );

		r3Vec3 bias = r3MulSV( joint->angularSpring.biasRate, c );
		float massScale = joint->angularSpring.massScale;
		float impulseScale = joint->angularSpring.impulseScale;

		r3Vec3 cdot = r3Sub( wB, wA );

		float maxImpulse = context->h * joint->maxSpringTorque;
		r3Vec3 oldImpulse = joint->angularSpringImpulse;
		r3Vec3 impulse = r3MulSub( r3MulSV( -massScale, r3MulMV( joint->angularMass, r3Add( cdot, bias ) ) ), impulseScale, oldImpulse );
		joint->angularSpringImpulse = r3Add( oldImpulse, impulse );
		if ( r3LengthSquared( joint->angularSpringImpulse ) > maxImpulse * maxImpulse )
		{
			joint->angularSpringImpulse = r3MulSV( maxImpulse, r3Normalize( joint->angularSpringImpulse ) );
		}
		impulse = r3Sub( joint->angularSpringImpulse, oldImpulse );

		wA = r3Sub( wA, r3MulMV( iA, impulse ) );
		wB = r3Add( wB, r3MulMV( iB, impulse ) );
	}

	// angular velocity
	if ( joint->maxVelocityTorque > 0.0 )
	{
		r3Vec3 cdot = r3Sub( r3Sub( wB, wA ), joint->angularVelocity );
		r3Vec3 impulse = r3Neg( r3MulMV( joint->angularMass, cdot ) );

		float maxImpulse = context->h * joint->maxVelocityTorque;
		r3Vec3 oldImpulse = joint->angularVelocityImpulse;
		joint->angularVelocityImpulse = r3Add( oldImpulse, impulse );
		if ( r3LengthSquared( joint->angularVelocityImpulse ) > maxImpulse * maxImpulse )
		{
			joint->angularVelocityImpulse = r3MulSV( maxImpulse, r3Normalize( joint->angularVelocityImpulse ) );
		}
		impulse = r3Sub( joint->angularVelocityImpulse, oldImpulse );

		wA = r3Sub( wA, r3MulMV( iA, impulse ) );
		wB = r3Add( wB, r3MulMV( iB, impulse ) );
	}

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	// linear spring
	if ( joint->maxSpringForce > 0.0f && joint->linearHertz > 0.0f )
	{
		r3Vec3 dcA = stateA->deltaPosition;
		r3Vec3 dcB = stateB->deltaPosition;
		r3Vec3 c = r3Add( r3Add( r3Sub( dcB, dcA ), r3Sub( rB, rA ) ), joint->deltaCenter );

		r3Vec3 bias = r3MulSV( joint->linearSpring.biasRate, c );
		float massScale = joint->linearSpring.massScale;
		float impulseScale = joint->linearSpring.impulseScale;

		r3Vec3 cdot = r3Sub( r3Add( vB, r3Cross( wB, rB ) ), r3Add( vA, r3Cross( wA, rA ) ) );

		r3Vec3 b = r3SolvePointConstraint( mA, mB, base->invIA, base->invIB, rA, rB, r3Add( cdot, bias ) );

		r3Vec3 oldImpulse = joint->linearSpringImpulse;
		r3Vec3 impulse = r3MulSub( r3MulSV( -massScale, b ), impulseScale, oldImpulse );
		float maxImpulse = context->h * joint->maxSpringForce;
		joint->linearSpringImpulse = r3Add( joint->linearSpringImpulse, impulse );

		if ( r3LengthSquared( joint->linearSpringImpulse ) > maxImpulse * maxImpulse )
		{
			joint->linearSpringImpulse = r3MulSV( maxImpulse, r3Normalize( joint->linearSpringImpulse ) );
		}

		impulse = r3Sub( joint->linearSpringImpulse, oldImpulse );

		vA = r3MulSub( vA, mA, impulse );
		wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, impulse ) ) );
		vB = r3MulAdd( vB, mB, impulse );
		wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, impulse ) ) );
	}

	// linear velocity
	if ( joint->maxVelocityForce > 0.0f )
	{
		r3Vec3 cdot = r3Sub( r3Add( vB, r3Cross( wB, rB ) ), r3Add( vA, r3Cross( wA, rA ) ) );
		cdot = r3Sub( cdot, joint->linearVelocity );

		r3Vec3 b = r3SolvePointConstraint( mA, mB, base->invIA, base->invIB, rA, rB, cdot );
		r3Vec3 impulse = r3Neg( b );

		r3Vec3 oldImpulse = joint->linearVelocityImpulse;
		float maxImpulse = context->h * joint->maxVelocityForce;
		joint->linearVelocityImpulse = r3Add( joint->linearVelocityImpulse, impulse );

		if ( r3LengthSquared( joint->linearVelocityImpulse ) > maxImpulse * maxImpulse )
		{
			joint->linearVelocityImpulse = r3MulSV( maxImpulse, r3Normalize( joint->linearVelocityImpulse ) );
		}

		impulse = r3Sub( joint->linearVelocityImpulse, oldImpulse );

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
