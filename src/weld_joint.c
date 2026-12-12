// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_constraint.h"
#include "solver.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"

void r3WeldJoint_SetLinearHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WeldJointSetLinearHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	base->weldJoint.linearHertz = hertz;
}

float r3WeldJoint_GetLinearHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	return base->weldJoint.linearHertz;
}

void r3WeldJoint_SetLinearDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WeldJointSetLinearDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	base->weldJoint.linearDampingRatio = dampingRatio;
}

float r3WeldJoint_GetLinearDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	return base->weldJoint.linearDampingRatio;
}

void r3WeldJoint_SetAngularHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WeldJointSetAngularHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	base->weldJoint.angularHertz = hertz;
}

float r3WeldJoint_GetAngularHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	return base->weldJoint.angularHertz;
}

void r3WeldJoint_SetAngularDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WeldJointSetAngularDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	base->weldJoint.angularDampingRatio = dampingRatio;
}

float r3WeldJoint_GetAngularDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_weldJoint );
	return base->weldJoint.angularDampingRatio;
}

r3Vec3 r3GetWeldJointForce( r3World* world, r3JointSim* base )
{
	r3Vec3 force = r3MulSV( world->inv_h, base->weldJoint.linearImpulse );
	return force;
}

r3Vec3 r3GetWeldJointTorque( r3World* world, r3JointSim* base )
{
	return r3MulSV( world->inv_h, base->weldJoint.angularImpulse );
}

void r3PrepareWeldJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_weldJoint );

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

	r3WeldJoint* joint = &base->weldJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );
	joint->angularMass = r3InvertMatrix( invInertiaSum );

	if ( joint->linearHertz == 0.0f )
	{
		joint->linearSpring = base->constraintSoftness;
	}
	else
	{
		joint->linearSpring = r3MakeSoft( joint->linearHertz, joint->linearDampingRatio, context->h );
	}

	if ( joint->angularHertz == 0.0f )
	{
		joint->angularSpring = base->constraintSoftness;
	}
	else
	{
		joint->angularSpring = r3MakeSoft( joint->angularHertz, joint->angularDampingRatio, context->h );
	}

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->linearImpulse = r3Vec3_zero;
		joint->angularImpulse = r3Vec3_zero;
	}
}

static void r3WarmStartRelativisticWeld( r3JointSim* base, r3StepContext* context )
{
	r3WeldJoint* weld = &base->weldJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	weld->angularImpulse =
		r3WarmStartMomentumJointVector( &joint, world, weld->angularImpulse, true, FLT_MAX );
	weld->linearImpulse =
		r3WarmStartMomentumJointVector( &joint, world, weld->linearImpulse, false, FLT_MAX );
}

static void r3SolveRelativisticWeld( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3WeldJoint* weld = &base->weldJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	r3Softness angular = useBias || weld->angularHertz > 0.0f ? weld->angularSpring : rigid;
	r3Softness linear = useBias || weld->linearHertz > 0.0f ? weld->linearSpring : rigid;
	r3Vec3d angularTarget =
		r3Scale3d( -angular.biasRate, r3ToVec3d( r3MomentumJointRotationError( &joint ) ) );
	r3Vec3d linearTarget = r3Scale3d( -linear.biasRate, joint.separation );
	weld->angularImpulse = r3SolveMomentumJointVector( &joint, world, weld->angularImpulse,
													   angularTarget, angular, true, FLT_MAX );
	weld->linearImpulse = r3SolveMomentumJointVector( &joint, world, weld->linearImpulse,
													  linearTarget, linear, false, FLT_MAX );
}

void r3WarmStartWeldJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticWeld( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_weldJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3WeldJoint* joint = &base->weldJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	vA = r3MulSub( vA, mA, joint->linearImpulse );
	wA = r3Sub( wA, r3MulMV( iA, r3Add( r3Cross( rA, joint->linearImpulse ), joint->angularImpulse ) ) );

	vB = r3MulAdd( vB, mB, joint->linearImpulse );
	wB = r3Add( wB, r3MulMV( iB, r3Add( r3Cross( rB, joint->linearImpulse ), joint->angularImpulse ) ) );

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

void r3SolveWeldJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticWeld( base, context, useBias );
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

	r3WeldJoint* joint = &base->weldJoint;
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

	// angular constraint
	if ( fixedRotation == false )
	{
		r3Vec3 bias = r3Vec3_zero;
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias || joint->angularHertz > 0.0f )
		{
			r3Quat targetQuat = r3Quat_identity;
			r3Vec3 deltaRotation = r3DeltaQuatToRotation( relQ, targetQuat );
			r3Vec3 c = r3Neg( r3RotateVector( quatA, deltaRotation ) );

			bias = r3MulSV( joint->angularSpring.biasRate, c );
			massScale = joint->angularSpring.massScale;
			impulseScale = joint->angularSpring.impulseScale;
		}

		r3Vec3 cdot = r3Sub( wB, wA );
		r3Vec3 impulse = r3MulSub( r3MulSV( -massScale, r3MulMV( joint->angularMass, r3Add( cdot, bias ) ) ), impulseScale, joint->angularImpulse );
		joint->angularImpulse = r3Add( joint->angularImpulse, impulse );

		wA = r3Sub( wA, r3MulMV( iA, impulse ) );
		wB = r3Add( wB, r3MulMV( iB, impulse ) );
	}

	// linear constraint
	{
		r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
		r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

		r3Vec3 cdot = r3Sub( r3Add( vB, r3Cross( wB, rB ) ), r3Add( vA, r3Cross( wA, rA ) ) );

		r3Vec3 bias = r3Vec3_zero;
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias || joint->linearHertz > 0.0f )
		{
			r3Vec3 dcA = stateA->deltaPosition;
			r3Vec3 dcB = stateB->deltaPosition;

			r3Vec3 separation = r3Add( r3Add( r3Sub( dcB, dcA ), r3Sub( rB, rA ) ), joint->deltaCenter );

			bias = r3MulSV( joint->linearSpring.biasRate, separation );
			massScale = joint->linearSpring.massScale;
			impulseScale = joint->linearSpring.impulseScale;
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

void r3DrawWeldJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	r3WorldTransform frameA = r3MulWorldTransforms( transformA, base->localFrameA );
	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );

	r3Vec3 extents = { 0.1f * scale, 0.05f * scale, 0.025f * scale };
	draw->DrawBoxFcn( extents, frameA, r3_colorDarkOrange, draw->context );
	draw->DrawBoxFcn( extents, frameB, r3_colorDarkCyan, draw->context );
}
