// SPDX-FileCopyrightText: 2026 Erin Catto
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

#include <stdio.h>

void r3PogoJoint_SetRestLength( r3JointId jointId, float length )
{
	R3_ASSERT( r3IsValidFloat( length ) && length >= 0.0f );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	if ( joint->pogoJoint.restLength == length )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetRestLength, jointId, length );
	joint->pogoJoint.restLength = length;
}

float r3PogoJoint_GetRestLength( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.restLength;
}

void r3PogoJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	if ( joint->pogoJoint.hertz == hertz )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetSpringHertz, jointId, hertz );
	joint->pogoJoint.hertz = hertz;
}

float r3PogoJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.hertz;
}

void r3PogoJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	if ( joint->pogoJoint.dampingRatio == dampingRatio )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetSpringDampingRatio, jointId, dampingRatio );
	joint->pogoJoint.dampingRatio = dampingRatio;
}

float r3PogoJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.dampingRatio;
}

void r3PogoJoint_SetMaxTensionForce( r3JointId jointId, float force )
{
	R3_ASSERT( r3IsValidFloat( force ) && force >= 0.0f );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	if ( joint->pogoJoint.maxTensionForce == force )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetMaxTensionForce, jointId, force );
	joint->pogoJoint.maxTensionForce = force;
}

float r3PogoJoint_GetMaxTensionForce(r3JointId jointId)
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.maxTensionForce;
}

void r3PogoJoint_SetMaxCompressionForce(r3JointId jointId, float force)
{
	R3_ASSERT( r3IsValidFloat( force ) && force >= 0.0f );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	if ( joint->pogoJoint.maxCompressionForce == force )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetMaxCompressionForce, jointId, force );
	joint->pogoJoint.maxCompressionForce = force;
}

float r3PogoJoint_GetMaxCompressionForce(r3JointId jointId)
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.maxCompressionForce;
}

void r3PogoJoint_SetNormal( r3JointId jointId, r3Vec3 normal )
{
	R3_ASSERT( r3IsValidVec3( normal ) && r3IsNormalized( normal ) );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	r3Vec3 current = joint->pogoJoint.normal;
	if ( current.x == normal.x && current.y == normal.y && current.z == normal.z )
	{
		return;
	}

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, PogoJointSetNormal, jointId, normal );
	joint->pogoJoint.normal = normal;
}

r3Vec3 r3PogoJoint_GetNormal( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.normal;
}

float r3PogoJoint_GetCurrentLength( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_pogoJoint );

	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		r3Vec3d axis = r3ToVec3d( r3RotateVector( joint.frameB, r3Vec3_axisY ) );
		return (float)r3Dot3d( axis, joint.separation );
	}

	r3WorldTransform worldTransformA = r3GetBodyTransform( world, base->bodyIdA );
	r3Transform transformA = r3ToRelativeTransform( worldTransformA, worldTransformA.p );
	r3Transform transformB =
		r3ToRelativeTransform( r3GetBodyTransform( world, base->bodyIdB ), worldTransformA.p );

	r3Vec3 axis = r3RotateVector( r3MulQuat( transformB.q, base->localFrameB.q ), r3Vec3_axisY );
	r3Vec3 pA = r3TransformPoint( transformA, base->localFrameA.p );
	r3Vec3 pB = r3TransformPoint( transformB, base->localFrameB.p );
	return r3Dot( r3Sub( pB, pA ), axis );
}

float r3PogoJoint_GetImpulse( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.impulse;
}

float r3PogoJoint_GetCurrentSpeed( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_pogoJoint );
	return joint->pogoJoint.velocity;
}

r3Vec3 r3GetPogoJointForce( r3World* world, r3JointSim* base )
{
	return r3MulSV( world->inv_h * base->pogoJoint.impulse, base->pogoJoint.normal );
}

void r3PreparePogoJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_pogoJoint );

	r3World* world = context->world;

	// chase body id to the solver set where the body lives
	int idA = base->bodyIdA;
	int idB = base->bodyIdB;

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
	r3Matrix3 iA = bodySimA->invInertiaWorld;
	r3Matrix3 iB = bodySimB->invInertiaWorld;

	base->invMassA = mA;
	base->invMassB = mB;
	base->invIA = iA;
	base->invIB = iB;

	r3PogoJoint* joint = &base->pogoJoint;
	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q,
									  r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q,
									  r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	// Compute the initial center delta. Incremental position updates are relative to this.
	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	r3Vec3 rnA = r3Cross( joint->frameA.p, joint->normal );
	r3Vec3 rnB = r3Cross( joint->frameB.p, joint->normal );
	float k = mA + mB + r3Dot( rnA, r3MulMV( iA, rnA ) ) + r3Dot( rnB, r3MulMV( iB, rnB ) );
	joint->linearMass = k > 0.0f ? 1.0f / k : 0.0f;

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->velocity = 0.0f;
		joint->impulse = 0.0f;
	}
}

static void r3SolveRelativisticPogo( r3JointSim* base, r3StepContext* context, bool useBias,
									 bool warmStart )
{
	r3PogoJoint* pogo = &base->pogoJoint;
	if ( pogo->hertz == 0.0f )
	{
		pogo->impulse = 0.0f;
		pogo->velocity = 0.0f;
		return;
	}

	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	const r3World* world = context->world;
	r3SetMomentumJointLinearAxis( &joint, world, r3ToVec3d( pogo->normal ) );
	double lower = -(double)pogo->maxTensionForce * context->h;
	double upper = (double)pogo->maxCompressionForce * context->h;
	if ( warmStart )
	{
		double cached = fmin( upper, fmax( lower, pogo->impulse ) );
		pogo->impulse = (float)r3WarmStartMomentumJointAxis( world, &joint.row, cached );
		return;
	}

	float speed = 0.0f;
	if ( useBias )
	{
		// Preserve the pogo's separate spring recovery speed. Applying the
		// correction along the support normal avoids jumps on uneven ground.
		r3Vec3d axis = r3ToVec3d( r3RotateVector( joint.frameB, r3Vec3_axisY ) );
		float displacement = (float)( r3Dot3d( axis, joint.separation ) - pogo->restLength );
		pogo->velocity = r3SpringDamper( pogo->hertz, pogo->dampingRatio, displacement,
										 pogo->velocity, context->h );
		speed = pogo->velocity;
	}

	const r3Softness rigid = { .massScale = 1.0f };
	pogo->impulse = (float)r3SolveMomentumJointAxis( world, &joint.row, pogo->impulse, speed, rigid,
													 lower, upper );
}

void r3WarmStartPogoJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticPogo( base, context, false, true );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_pogoJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	r3PogoJoint* joint = &base->pogoJoint;

	if ( joint->hertz == 0.0f )
	{
		joint->impulse = 0.0f;
		return;
	}

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3BodyState* stateA =
		joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB =
		joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Vec3 linearImpulse = r3MulSV( joint->impulse, joint->normal );

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = r3MulSub( stateA->linearVelocity, mA, linearImpulse );
		stateA->angularVelocity =
			r3Sub( stateA->angularVelocity, r3MulMV( iA, r3Cross( rA, linearImpulse ) ) );
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, mB, linearImpulse );
		stateB->angularVelocity =
			r3Add( stateB->angularVelocity, r3MulMV( iB, r3Cross( rB, linearImpulse ) ) );
	}
}

void r3SolvePogoJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticPogo( base, context, useBias, false );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_pogoJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3PogoJoint* joint = &base->pogoJoint;
	if ( joint->hertz == 0.0f )
	{
		joint->impulse = 0.0f;
		joint->velocity = 0.0f;
		return;
	}

	r3BodyState* stateA =
		joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB =
		joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	float bias = 0.0f;
	if ( useBias )
	{
		// This is a custom pogo position correction designed to avoid feeding velocity into
		// the mover body. Otherwise the mover can make huge jumps going up stairs. This still
		// works with continuous collision.

		r3Vec3 dcA = stateA->deltaPosition;
		r3Vec3 dcB = stateB->deltaPosition;
		r3Vec3 d = r3Add( r3Add( r3Sub( dcB, dcA ), r3Sub( rB, rA ) ), joint->deltaCenter );

		// The pogo axis is usually fixed as the world y-axis. Different than the ground normal.
		r3Vec3 pogoAxis = r3RotateVector( joint->frameB.q, r3Vec3_axisY );
		float c = r3Dot( pogoAxis, d ) - joint->restLength;

		// This could be divided by dot(joint->normal, pogoAxis) to account for the constraint
		// direction, but I'd rather diminish the pogo recovery rate than risk making it huge.
		joint->velocity =
			r3SpringDamper( joint->hertz, joint->dampingRatio, c, joint->velocity, context->h );
		bias = -joint->velocity;
	}

	r3Vec3 vr = r3Sub( r3Add( vB, r3Cross( wB, rB ) ), r3Add( vA, r3Cross( wA, rA ) ) );
	float cdot = r3Dot( joint->normal, vr );

	float maxTensionImpulse = context->h * joint->maxTensionForce;
	float maxCompressionImpulse = context->h * joint->maxCompressionForce;
	float oldImpulse = joint->impulse;
	float impulse = -joint->linearMass * ( cdot + bias );
	joint->impulse =
		r3ClampFloat( joint->impulse + impulse, -maxTensionImpulse, maxCompressionImpulse );
	impulse = joint->impulse - oldImpulse;

	r3Vec3 P = r3MulSV( impulse, joint->normal );
	vA = r3MulSub( vA, mA, P );
	wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
	vB = r3MulAdd( vB, mB, P );
	wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );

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

void r3DrawPogoJoint( r3DebugDraw* draw, r3World* world, r3JointSim* base,
					  r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	R3_ASSERT( base->type == r3_pogoJoint );

	r3PogoJoint* joint = &base->pogoJoint;

	r3Pos pA = r3TransformWorldPoint( transformA, base->localFrameA.p );
	r3Pos pB = r3TransformWorldPoint( transformB, base->localFrameB.p );
	r3Vec3 axis = r3RotateVector( r3MulQuat( transformB.q, base->localFrameB.q ), r3Vec3_axisY );
	r3Vec3 perp1 = r3Perp( axis );
	r3Vec3 perp2 = r3Cross( axis, perp1 );

	float length = r3Dot( r3SubPos( pB, pA ), axis );
	r3Pos foot = r3OffsetPos( pB, r3MulSV( -length, axis ) );

	float force = world->inv_h * joint->impulse;

	// Tolerance for reaching max force.
	float saturation = 0.99f;

	r3HexColor color;
	if ( joint->hertz == 0.0f )
	{
		color = r3_colorGray;
	}
	else if ( force > 0.0f && force >= saturation * joint->maxCompressionForce )
	{
		color = r3_colorRed;
	}
	else if ( force < 0.0f && -force >= saturation * joint->maxTensionForce )
	{
		color = r3_colorRed;
	}
	else if ( force > 0.0f )
	{
		color = r3_colorLimeGreen;
	}
	else if ( force < 0.0f )
	{
		color = r3_colorDeepSkyBlue;
	}
	else
	{
		color = r3_colorLightGray;
	}

	// Spring
	int segmentCount = 12;
	float width = 0.1f * scale;
	r3Pos p1 = pB;
	for ( int i = 1; i <= segmentCount; ++i )
	{
		float side = i == segmentCount ? 0.0f : ( i & 1 ) ? width : -width;
		float t = (float)i / (float)segmentCount;
		r3Pos p2 = r3OffsetPos( pB, r3MulAdd( r3MulSV( -t * length, axis ), side, perp2 ) );
		draw->DrawSegmentFcn( p1, p2, color, draw->context );
		p1 = p2;
	}

	// Ground plane
	r3Pos rest = r3OffsetPos( pB, r3MulSV( -joint->restLength, axis ) );
	float tick = 1.5f * width;
	draw->DrawSegmentFcn( r3OffsetPos( rest, r3MulSV( -tick, perp1 ) ),
						  r3OffsetPos( rest, r3MulSV( tick, perp1 ) ), r3_colorWhite,
						  draw->context );
	draw->DrawSegmentFcn( r3OffsetPos( rest, r3MulSV( -tick, perp2 ) ),
						  r3OffsetPos( rest, r3MulSV( tick, perp2 ) ), r3_colorWhite,
						  draw->context );

	if ( r3Length( r3SubPos( pA, foot ) ) > R3_LINEAR_SLOP )
	{
		draw->DrawSegmentFcn( foot, pA, r3_colorDimGray, draw->context );
	}

	draw->DrawPointFcn( pA, 6.0f, color, draw->context );
	draw->DrawSegmentFcn( pA, r3OffsetPos( pA, r3MulSV( 0.5f * scale, joint->normal ) ),
						  r3_colorOrange, draw->context );

	if ( draw->drawJointExtras )
	{
		char buffer[96];
		snprintf( buffer, 96, "length = %.3f, rest = %.3f, f = %.1f, v = %.3f", length,
				  joint->restLength, force, joint->velocity );
		draw->DrawStringFcn( pB, buffer, color, draw->context );
	}
}
