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

void r3ParallelJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, ParallelJointSetSpringHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	base->parallelJoint.hertz = hertz;
}

float r3ParallelJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	return base->parallelJoint.hertz;
}

void r3ParallelJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, ParallelJointSetSpringDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	base->parallelJoint.dampingRatio = dampingRatio;
}

float r3ParallelJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	return base->parallelJoint.dampingRatio;
}

void r3ParallelJoint_SetMaxTorque( r3JointId jointId, float maxForce )
{
	R3_ASSERT( r3IsValidFloat( maxForce ) && maxForce >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, ParallelJointSetMaxTorque, jointId, maxForce );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	base->parallelJoint.maxTorque = maxForce;
}

float r3ParallelJoint_GetMaxTorque( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_parallelJoint );
	return base->parallelJoint.maxTorque;
}

r3Vec3 r3GetParallelJointTorque( r3World* world, r3JointSim* base )
{
	r3ParallelJoint* joint = &base->parallelJoint;

	if ( r3UsesMomentumJoint( world, base ) )
	{
		return r3MulSV( world->inv_h, r3Blend2( joint->perpImpulse.x, joint->perpAxisX,
												joint->perpImpulse.y, joint->perpAxisY ) );
	}

	r3Quat relQ = r3InvMulQuat( joint->quatA, joint->quatB );
	joint->perpAxisX = r3MulSV( 0.5f, r3RotateVector( joint->quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
	joint->perpAxisY = r3MulSV( 0.5f, r3RotateVector( joint->quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );

	r3Vec3 angularImpulse = r3Blend2( joint->perpImpulse.x, joint->perpAxisX, joint->perpImpulse.y, joint->perpAxisY );
	r3Vec3 torque = r3MulSV( world->inv_h, angularImpulse );
	return torque;
}

void r3PrepareParallelJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_parallelJoint );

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

	r3ParallelJoint* joint = &base->parallelJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->quatA = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->quatB = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );

	r3Quat relQ = r3InvMulQuat( joint->quatA, joint->quatB );

	{
		// These are needed for warm starting
		joint->perpAxisX = r3MulSV( 0.5f, r3RotateVector( joint->quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
		joint->perpAxisY = r3MulSV( 0.5f, r3RotateVector( joint->quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );
	}

	joint->softness = r3MakeSoft( joint->hertz, joint->dampingRatio, context->h );

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->perpImpulse = (r3Vec2){ 0.0f, 0.0f };
	}
}

static r3Vec3 r3ParallelAngularImpulse( const r3ParallelJoint* parallel, r3Vec2 impulse )
{
	return r3Blend2( impulse.x, parallel->perpAxisX, impulse.y, parallel->perpAxisY );
}

static r3Vec2 r3ClampParallelImpulse( const r3ParallelJoint* parallel, r3Vec2 impulse,
									  double limit )
{
	double length = r3Length3d( r3ToVec3d( r3ParallelAngularImpulse( parallel, impulse ) ) );
	return length > limit ? r3MulSV2( (float)( limit / length ), impulse ) : impulse;
}

static void r3WarmStartRelativisticParallel( r3JointSim* base, r3StepContext* context )
{
	r3ParallelJoint* parallel = &base->parallelJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3MomentumAlignmentAxes( &joint, &parallel->perpAxisX, &parallel->perpAxisY );
	double limit = (double)parallel->maxTorque * context->h;
	parallel->perpImpulse = r3ClampParallelImpulse( parallel, parallel->perpImpulse, limit );
	r3Vec3 impulse = r3ParallelAngularImpulse( parallel, parallel->perpImpulse );
	r3WarmStartMomentumJointVector( &joint, context->world, impulse, true, limit );
}

static void r3SolveRelativisticParallel( r3JointSim* base, r3StepContext* context )
{
	r3ParallelJoint* parallel = &base->parallelJoint;
	if ( parallel->maxTorque <= 0.0f )
	{
		return;
	}

	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	r3Quat relative = r3MomentumAlignmentAxes( &joint, &parallel->perpAxisX, &parallel->perpAxisY );
	r3Softness softness = parallel->softness;
	r3Vec2 impulse = parallel->perpImpulse;
	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( parallel->perpAxisX ) );
	impulse.x = (float)r3SolveMomentumJointAxis( world, &joint.row, impulse.x,
												 -softness.biasRate * relative.v.x, softness,
												 -FLT_MAX, FLT_MAX );
	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( parallel->perpAxisY ) );
	impulse.y = (float)r3SolveMomentumJointAxis( world, &joint.row, impulse.y,
												 -softness.biasRate * relative.v.y, softness,
												 -FLT_MAX, FLT_MAX );

	double limit = (double)parallel->maxTorque * context->h;
	parallel->perpImpulse = r3ClampParallelImpulse( parallel, impulse, limit );
	r3Vec3 correction =
		r3ParallelAngularImpulse( parallel, r3Sub2( parallel->perpImpulse, impulse ) );
	r3WarmStartMomentumJointVector( &joint, world, correction, true, FLT_MAX );
}

void r3WarmStartParallelJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticParallel( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_parallelJoint );

	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3ParallelJoint* joint = &base->parallelJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Vec3 angularImpulse = r3Blend2( joint->perpImpulse.x, joint->perpAxisX, joint->perpImpulse.y, joint->perpAxisY );

	wA = r3Sub( wA, r3MulMV( iA, angularImpulse ) );
	wB = r3Add( wB, r3MulMV( iB, angularImpulse ) );

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->angularVelocity = wA;
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->angularVelocity = wB;
	}
}

void r3SolveParallelJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticParallel( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3ParallelJoint* joint = &base->parallelJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	bool fixedRotation = base->fixedRotation;
	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->quatA );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->quatB );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the rotation angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );

	if ( fixedRotation == false && joint->maxTorque > 0.0f )
	{
		r3Vec2 c = { relQ.v.x, relQ.v.y };
		r3Vec2 bias = { joint->softness.biasRate * c.x, joint->softness.biasRate * c.y };
		float massScale = joint->softness.massScale;
		float impulseScale = joint->softness.impulseScale;

		// Collinearity constraint as 2-by-2
		r3Vec3 perpAxisX = r3MulSV( 0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
		r3Vec3 perpAxisY = r3MulSV( 0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );
		joint->perpAxisX = perpAxisX;
		joint->perpAxisY = perpAxisY;

		r3Matrix3 invInertiaSum = r3AddMM( iA, iB );
		float kxx = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisX ) );
		float kyy = r3Dot( perpAxisY, r3MulMV( invInertiaSum, perpAxisY ) );
		float kxy = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisY ) );

		r3Matrix2 k = { { kxx, kxy }, { kxy, kyy } };

		r3Vec3 wRel = r3Sub( wB, wA );
		r3Vec2 cdot = { r3Dot( wRel, perpAxisX ), r3Dot( wRel, perpAxisY ) };

		float maxImpulse = context->h * joint->maxTorque;
		r3Vec2 oldImpulse = joint->perpImpulse;
		r3Vec2 cdotPlusBias = { cdot.x + bias.x, cdot.y + bias.y };
		r3Vec2 sol = r3Solve2( k, cdotPlusBias );
		r3Vec2 deltaImpulse = {
			-massScale * sol.x - impulseScale * oldImpulse.x,
			-massScale * sol.y - impulseScale * oldImpulse.y,
		};
		joint->perpImpulse = (r3Vec2){ oldImpulse.x + deltaImpulse.x, oldImpulse.y + deltaImpulse.y };
		if ( r3LengthSquared2( joint->perpImpulse ) > maxImpulse * maxImpulse )
		{
			float s = maxImpulse / r3Length2( joint->perpImpulse );
			joint->perpImpulse = (r3Vec2){ s * joint->perpImpulse.x, s * joint->perpImpulse.y };
		}

		deltaImpulse = r3Sub2( joint->perpImpulse, oldImpulse );

		r3Vec3 angularImpulse = r3Blend2( deltaImpulse.x, perpAxisX, deltaImpulse.y, perpAxisY );
		wA = r3Sub( wA, r3MulMV( iA, angularImpulse ) );
		wB = r3Add( wB, r3MulMV( iB, angularImpulse ) );
	}

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->angularVelocity = wA;
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->angularVelocity = wB;
	}
}

void r3DrawParallelJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	float length = 0.1f * scale;

	r3WorldTransform frameA = r3MulWorldTransforms( transformA, base->localFrameA );
	draw->DrawSegmentFcn( frameA.p, r3OffsetPos( frameA.p, r3MulSV( length, r3RotateVector( frameA.q, r3Vec3_axisZ ) ) ), r3_colorGreen, draw->context );

	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );
	draw->DrawSegmentFcn( frameB.p, r3OffsetPos( frameB.p, r3MulSV( length, r3RotateVector( frameB.q, r3Vec3_axisZ ) ) ), r3_colorBlue, draw->context );
}
