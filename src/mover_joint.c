// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "core.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_constraint.h"
#include "solver.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"

#include <stdio.h>

void r3MoverJoint_SetLinearVelocity( r3JointId jointId, r3Vec3 velocity )
{
	R3_ASSERT( r3IsValidVec3( velocity ) );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MoverJointSetLinearVelocity, jointId, velocity );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_moverJoint );
	joint->moverJoint.linearVelocity = velocity;
}

r3Vec3 r3MoverJoint_GetLinearVelocity( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_moverJoint );
	return joint->moverJoint.linearVelocity;
}

void r3MoverJoint_SetMaxVelocityForce( r3JointId jointId, float maxForce )
{
	R3_ASSERT( r3IsValidFloat( maxForce ) && maxForce >= 0.0f );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, MoverJointSetMaxVelocityForce, jointId, maxForce );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_moverJoint );
	joint->moverJoint.maxForce = maxForce;
}

float r3MoverJoint_GetMaxVelocityForce( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_moverJoint );
	return joint->moverJoint.maxForce;
}

r3Vec3 r3GetMoverJointForce( r3World* world, r3JointSim* base )
{
	r3MoverJoint* joint = &base->moverJoint;
	r3Vec3 P = r3Blend2( joint->impulse.x, joint->axisX, joint->impulse.y, joint->axisZ );
	return r3MulSV( world->inv_h, P );
}

void r3PrepareMoverJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_moverJoint );

	int idA = base->bodyIdA;
	int idB = base->bodyIdB;

	r3World* world = context->world;

	r3Body* bodyA = r3Array_Get( world->bodies, idA );
	r3Body* bodyB = r3Array_Get( world->bodies, idB );

	R3_ASSERT( bodyA->setIndex == r3_awakeSet || bodyB->setIndex == r3_awakeSet );

	r3SolverSet* setA = r3Array_Get( world->solverSets, bodyA->setIndex );
	r3SolverSet* setB = r3Array_Get( world->solverSets, bodyB->setIndex );

	int localIndexA = bodyA->localIndex;
	int localIndexB = bodyB->localIndex;

	r3BodySim* bodySimA = r3Array_Get( setA->bodySims, localIndexA );
	r3BodySim* bodySimB = r3Array_Get( setB->bodySims, localIndexB );

	float mA = bodySimA->invMass;
	float mB = bodySimB->invMass;

	base->invMassA = mA;
	base->invMassB = mB;
	base->invIA = r3Mat3_zero;
	base->invIB = r3Mat3_zero;

	r3MoverJoint* joint = &base->moverJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	r3Quat quatB = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( quatB );
	joint->axisX = matrixB.cx;
	joint->axisZ = matrixB.cz;

	float k = mA + mB;
	joint->linearMass = k > 0.0f ? 1.0f / k : 0.0f;

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->impulse = (r3Vec2){ 0 };
	}
}

static void r3SolveRelativisticMover( r3JointSim* base, r3StepContext* context, bool warmStart )
{
	r3MoverJoint* mover = &base->moverJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	// The mover acts through both centers so that it never drives spin.
	joint.armA = r3Vec3_zero;
	joint.armB = r3Vec3_zero;
	mover->axisX = r3RotateVector( joint.frameB, r3Vec3_axisX );
	mover->axisZ = r3RotateVector( joint.frameB, r3Vec3_axisZ );
	r3Vec3 impulse = r3Blend2( mover->impulse.x, mover->axisX, mover->impulse.y, mover->axisZ );
	double limit = (double)mover->maxForce * context->h;
	if ( warmStart )
	{
		impulse = r3WarmStartMomentumJointVector( &joint, context->world, impulse, false, limit );
	}
	else
	{
		impulse = r3SolveMomentumPlaneMotor( &joint, context->world, impulse, mover->linearVelocity,
											 mover->axisX, mover->axisZ, limit );
	}
	mover->impulse = (r3Vec2){ r3Dot( impulse, mover->axisX ), r3Dot( impulse, mover->axisZ ) };
}

void r3WarmStartMoverJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticMover( base, context, true );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_moverJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;

	r3MoverJoint* joint = &base->moverJoint;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3BodyState* stateA =
		joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB =
		joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 P = r3Blend2( joint->impulse.x, joint->axisX, joint->impulse.y, joint->axisZ );
	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = r3MulSub( stateA->linearVelocity, mA, P );
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, mB, P );
	}
}

void r3SolveMoverJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticMover( base, context, false );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_moverJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3MoverJoint* joint = &base->moverJoint;
	r3BodyState* stateA =
		joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB =
		joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 vB = stateB->linearVelocity;

	float maxForce = joint->maxForce;
	r3Vec3 vr = r3Sub( r3Sub( vB, vA ), joint->linearVelocity );
	r3Vec2 cdot = { r3Dot( vr, joint->axisX ), r3Dot( vr, joint->axisZ ) };
	r3Vec2 deltaImpulse = r3MulSV2( -joint->linearMass, cdot );
	r3Vec2 newImpulse = {
		joint->impulse.x + deltaImpulse.x,
		joint->impulse.y + deltaImpulse.y,
	};

	float maxImpulse = context->h * maxForce;

	float lengthSquared = r3Dot2( newImpulse, newImpulse );
	if ( lengthSquared > maxImpulse * maxImpulse )
	{
		float scale = maxImpulse / sqrtf( lengthSquared );
		newImpulse.x *= scale;
		newImpulse.y *= scale;
	}

	deltaImpulse = r3Sub2( newImpulse, joint->impulse );
	joint->impulse = newImpulse;

	r3Vec3 P = r3Blend2( deltaImpulse.x, joint->axisX, deltaImpulse.y, joint->axisZ );
	vA = r3MulSub( vA, mA, P );
	vB = r3MulAdd( vB, mB, P );

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = vA;
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = vB;
	}
}

static r3HexColor r3LerpColor( r3HexColor a, r3HexColor b, float t )
{
	uint32_t result = 0;
	for ( int shift = 0; shift < 24; shift += 8 )
	{
		float ca = (float)( ( (uint32_t)a >> shift ) & 0xFF );
		float cb = (float)( ( (uint32_t)b >> shift ) & 0xFF );
		uint32_t c = (uint32_t)( r3LerpFloat( ca, cb, t ) + 0.5f );
		result |= c << shift;
	}
	return (r3HexColor)result;
}

static void r3DrawArrow( r3DebugDraw* draw, r3Pos a, r3Pos b, r3Vec3 planeNormal, float size,
						 r3HexColor color )
{
	draw->DrawSegmentFcn( a, b, color, draw->context );

	r3Vec3 shaft = r3SubPos( b, a );
	float shaftLen = r3Length( shaft );
	if ( shaftLen < 1e-6f )
	{
		return;
	}

	r3Vec3 dir = { shaft.x / shaftLen, shaft.y / shaftLen, shaft.z / shaftLen };
	float headLen = size;

	r3Vec3 perp = r3Normalize( r3Cross( planeNormal, dir ) );
	r3Vec3 backFromTip = r3MulSV( -headLen, dir );
	r3Vec3 sideStep = r3MulSV( headLen * 0.5f, perp );
	r3Pos tip1 = r3OffsetPos( b, r3Add( backFromTip, sideStep ) );
	r3Pos tip2 = r3OffsetPos( b, r3Sub( backFromTip, sideStep ) );
	draw->DrawSegmentFcn( b, tip1, color, draw->context );
	draw->DrawSegmentFcn( b, tip2, color, draw->context );
}

void r3DrawMoverJoint( r3DebugDraw* draw, r3World* world, r3JointSim* base,
					   r3WorldTransform transformA, r3WorldTransform transformB )
{
	R3_ASSERT( base->type == r3_moverJoint );
	R3_UNUSED( transformA );

	r3MoverJoint* joint = &base->moverJoint;

	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( frameB.q );
	r3Vec3 axisX = matrixB.cx;
	r3Vec3 axisZ = matrixB.cz;

	r3Body* bodyA = r3Array_Get( world->bodies, base->bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, base->bodyIdB );
	r3BodyState* stateA = r3GetBodyState( world, bodyA );
	r3BodyState* stateB = r3GetBodyState( world, bodyB );
	r3Vec3 vA = stateA != NULL ? stateA->linearVelocity : r3Vec3_zero;
	r3Vec3 vB = stateB != NULL ? stateB->linearVelocity : r3Vec3_zero;

	r3Vec3 velocityError = r3Sub( r3Sub( vB, vA ), joint->linearVelocity );
	r3Vec2 planarVelocityError = { r3Dot( velocityError, axisX ), r3Dot( velocityError, axisZ ) };
	r3Vec2 targetVelocity = { r3Dot( joint->linearVelocity, axisX ),
							  r3Dot( joint->linearVelocity, axisZ ) };

	// Colorize ring by ratio of velocity error magnitude to target speed.
	r3HexColor color = r3_colorWhite;
	float targetSpeed = r3Length2( targetVelocity );
	if ( targetSpeed > 0.0f )
	{
		float t = r3ClampFloat( r3Length2( planarVelocityError ) / targetSpeed, 0.0f, 1.0f );
		color = r3LerpColor( r3_colorWhite, r3_colorBlue, t );
	}

	float radius = draw->jointScale;
	r3Vec3 rx = r3MulSV( radius, axisX );
	r3Vec3 rz = r3MulSV( radius, axisZ );
	const int segmentCount = 32;
	r3CosSin cs = r3ComputeCosSin( 2.0f * R3_PI / segmentCount );
	float x1 = 1.0f, y1 = 0.0f;
	r3Pos p1 = r3OffsetPos( frameB.p, rx );
	for ( int i = 0; i < segmentCount; ++i )
	{
		float x2 = cs.cosine * x1 - cs.sine * y1;
		float y2 = cs.sine * x1 + cs.cosine * y1;
		r3Pos p2 = r3OffsetPos( frameB.p, r3Blend2( x2, rx, y2, rz ) );
		draw->DrawSegmentFcn( p1, p2, color, draw->context );
		x1 = x2;
		y1 = y2;
		p1 = p2;
	}

	if ( joint->maxForce > 0.0f )
	{
		r3Vec3 force = r3Blend2( joint->impulse.x, rx, joint->impulse.y, rz );
		r3Vec3 dir = r3Normalize( force );
		r3Pos origin = r3OffsetPos( frameB.p, r3MulSV( -radius, dir ) );
		float scale = world->inv_h / joint->maxForce;
		r3Pos tip = r3OffsetPos( origin, r3MulSV( scale, force ) );
		r3DrawArrow( draw, origin, tip, matrixB.cy, 0.1f * draw->jointScale, r3_colorWhite );
	}
}
