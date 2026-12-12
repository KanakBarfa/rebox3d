// SPDX-FileCopyrightText: 2025 Erin Catto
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

void r3DistanceJoint_SetLength( r3JointId jointId, float length )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetLength, jointId, length );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;

	joint->length = r3ClampFloat( length, R3_LINEAR_SLOP, R3_HUGE );
	joint->impulse = 0.0f;
	joint->lowerImpulse = 0.0f;
	joint->upperImpulse = 0.0f;
}

float r3DistanceJoint_GetLength( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	return joint->length;
}

void r3DistanceJoint_EnableLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointEnableLimit, jointId, enableLimit );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	joint->enableLimit = enableLimit;
}

bool r3DistanceJoint_IsLimitEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return joint->distanceJoint.enableLimit;
}

void r3DistanceJoint_SetLengthRange( r3JointId jointId, float minLength, float maxLength )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetLengthRange, jointId, minLength, maxLength );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;

	minLength = r3ClampFloat( minLength, R3_LINEAR_SLOP, R3_HUGE );
	maxLength = r3ClampFloat( maxLength, R3_LINEAR_SLOP, R3_HUGE );
	joint->minLength = r3MinFloat( minLength, maxLength );
	joint->maxLength = r3MaxFloat( minLength, maxLength );
	joint->impulse = 0.0f;
	joint->lowerImpulse = 0.0f;
	joint->upperImpulse = 0.0f;
}

float r3DistanceJoint_GetMinLength( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	return joint->minLength;
}

float r3DistanceJoint_GetMaxLength( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	return joint->maxLength;
}

static r3Vec3 r3GetDistanceDisplacement( r3World* world, const r3JointSim* base )
{
	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3Body* a = world->bodies.data + base->bodyIdA;
		r3Body* b = world->bodies.data + base->bodyIdB;
		const r3BodySim* simA = r3GetBodySim( world, a );
		const r3BodySim* simB = r3GetBodySim( world, b );
		r3Vec3 rA = r3MomentumAnchor( world, a, simA, NULL, base->localFrameA.p );
		r3Vec3 rB = r3MomentumAnchor( world, b, simB, NULL, base->localFrameB.p );
		return r3Add( r3SubPos( simB->center, simA->center ), r3Sub( rB, rA ) );
	}

	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3WorldTransform transformB = r3GetBodyTransform( world, base->bodyIdB );

	r3Pos pA = r3TransformWorldPoint( transformA, base->localFrameA.p );
	r3Pos pB = r3TransformWorldPoint( transformB, base->localFrameB.p );
	return r3SubPos( pB, pA );
}

float r3DistanceJoint_GetCurrentLength( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );

	r3World* world = r3GetUnlockedWorld( jointId.world0 );
	if ( world == NULL )
	{
		return 0.0f;
	}

	return r3Length( r3GetDistanceDisplacement( world, base ) );
}

void r3DistanceJoint_EnableSpring( r3JointId jointId, bool enableSpring )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointEnableSpring, jointId, enableSpring );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	base->distanceJoint.enableSpring = enableSpring;
}

bool r3DistanceJoint_IsSpringEnabled( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return base->distanceJoint.enableSpring;
}


void r3DistanceJoint_SetSpringForceRange( r3JointId jointId, float lowerForce, float upperForce )
{
	R3_ASSERT( lowerForce <= upperForce );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetSpringForceRange, jointId, lowerForce, upperForce );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	base->distanceJoint.lowerSpringForce = lowerForce;
	base->distanceJoint.upperSpringForce = upperForce;
}

void r3DistanceJoint_GetSpringForceRange( r3JointId jointId, float* lowerForce, float* upperForce )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	*lowerForce = base->distanceJoint.lowerSpringForce;
	*upperForce = base->distanceJoint.upperSpringForce;
}

void r3DistanceJoint_SetSpringHertz( r3JointId jointId, float hertz )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetSpringHertz, jointId, hertz );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	base->distanceJoint.hertz = hertz;
}

void r3DistanceJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetSpringDampingRatio, jointId, dampingRatio );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	base->distanceJoint.dampingRatio = dampingRatio;
}

float r3DistanceJoint_GetSpringHertz( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	return joint->hertz;
}

float r3DistanceJoint_GetSpringDampingRatio( r3JointId jointId )
{
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	r3DistanceJoint* joint = &base->distanceJoint;
	return joint->dampingRatio;
}

void r3DistanceJoint_EnableMotor( r3JointId jointId, bool enableMotor )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointEnableMotor, jointId, enableMotor );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	if ( enableMotor != joint->distanceJoint.enableMotor )
	{
		joint->distanceJoint.enableMotor = enableMotor;
		joint->distanceJoint.motorImpulse = 0.0f;
	}
}

bool r3DistanceJoint_IsMotorEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return joint->distanceJoint.enableMotor;
}

void r3DistanceJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetMotorSpeed, jointId, motorSpeed );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	joint->distanceJoint.motorSpeed = motorSpeed;
}

float r3DistanceJoint_GetMotorSpeed( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return joint->distanceJoint.motorSpeed;
}

float r3DistanceJoint_GetMotorForce( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return world->inv_h * base->distanceJoint.motorImpulse;
}

void r3DistanceJoint_SetMaxMotorForce( r3JointId jointId, float force )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, DistanceJointSetMaxMotorForce, jointId, force );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	joint->distanceJoint.maxMotorForce = force;
}

float r3DistanceJoint_GetMaxMotorForce( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_distanceJoint );
	return joint->distanceJoint.maxMotorForce;
}

r3Vec3 r3GetDistanceJointForce( r3World* world, r3JointSim* base )
{
	r3DistanceJoint* joint = &base->distanceJoint;

	r3Vec3 axis = r3Normalize( r3GetDistanceDisplacement( world, base ) );
	float force = ( joint->impulse + joint->lowerImpulse - joint->upperImpulse + joint->motorImpulse ) * world->inv_h;
	return r3MulSV( force, axis );
}

// 1-D constrained system
// m (v2 - v1) = lambda
// v2 + (beta/h) * x1 + gamma * lambda = 0, gamma has units of inverse mass.
// x2 = x1 + h * v2

// 1-D mass-damper-spring system
// m (v2 - v1) + h * d * v2 + h * k *

// C = norm(p2 - p1) - L
// u = (p2 - p1) / norm(p2 - p1)
// Cdot = dot(u, v2 + cross(w2, r2) - v1 - cross(w1, r1))
// J = [-u -cross(r1, u) u cross(r2, u)]
// K = J * invM * JT
//   = invMass1 + invI1 * cross(r1, u)^2 + invMass2 + invI2 * cross(r2, u)^2

void r3PrepareDistanceJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_distanceJoint );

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

	float mA = bodySimA->invMass;
	r3Matrix3 iA = bodySimA->invInertiaWorld;
	float mB = bodySimB->invMass;
	r3Matrix3 iB = bodySimB->invInertiaWorld;

	base->invMassA = mA;
	base->invMassB = mB;
	base->invIA = iA;
	base->invIB = iB;

	r3DistanceJoint* joint = &base->distanceJoint;

	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// initial anchors in world space
	joint->anchorA = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->anchorB = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );
	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	r3Vec3 rA = joint->anchorA;
	r3Vec3 rB = joint->anchorB;
	r3Vec3 separation = r3Add( r3Sub( rB, rA ), joint->deltaCenter );
	r3Vec3 axis = r3Normalize( separation );

	// compute effective mass
	r3Vec3 crA = r3Cross( rA, axis );
	r3Vec3 crB = r3Cross( rB, axis );
	float k = mA + mB + r3Dot( crA, r3MulMV( iA, crA ) ) + r3Dot( crB, r3MulMV( iB, crB ) );
	joint->axialMass = k > 0.0f ? 1.0f / k : 0.0f;

	joint->distanceSoftness = r3MakeSoft( joint->hertz, joint->dampingRatio, context->h );

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->impulse = 0.0f;
		joint->lowerImpulse = 0.0f;
		joint->upperImpulse = 0.0f;
		joint->motorImpulse = 0.0f;
	}
}

static double r3MakeRelativisticDistanceAxis( const r3JointSim* base, r3StepContext* context,
											  r3MomentumAxis* row )
{
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	double length = r3Length3d( joint.separation );
	if ( length > 0.0 )
	{
		r3SetMomentumJointLinearAxis( &joint, context->world,
									  r3Scale3d( 1.0 / length, joint.separation ) );
	}
	*row = joint.row;
	return length;
}

static bool r3DistanceUsesSpring( const r3DistanceJoint* joint )
{
	return joint->enableSpring && ( !joint->enableLimit || joint->minLength < joint->maxLength );
}

static void r3WarmStartRelativisticDistance( r3JointSim* base, r3StepContext* context )
{
	r3DistanceJoint* joint = &base->distanceJoint;
	bool soft = r3DistanceUsesSpring( joint );
	if ( soft && joint->hertz == 0.0f )
	{
		joint->impulse = 0.0f;
	}
	if ( !soft || !joint->enableLimit )
	{
		joint->lowerImpulse = 0.0f;
		joint->upperImpulse = 0.0f;
	}
	if ( !soft || !joint->enableMotor )
	{
		joint->motorImpulse = 0.0f;
	}

	double cached =
		joint->impulse + joint->lowerImpulse - joint->upperImpulse + joint->motorImpulse;
	if ( cached == 0.0 )
	{
		return;
	}

	r3MomentumAxis row = { 0 };
	double length = r3MakeRelativisticDistanceAxis( base, context, &row );
	double impulse =
		length > 0.0 ? r3WarmStartMomentumJointAxis( context->world, &row, cached ) : 0.0;
	float scale = (float)( impulse / cached );
	joint->impulse *= scale;
	joint->lowerImpulse *= scale;
	joint->upperImpulse *= scale;
	joint->motorImpulse *= scale;
}

static void r3SolveRelativisticDistanceRow( const r3World* world, const r3MomentumAxis* row,
											float* accumulated, double sense, double target,
											r3Softness softness, double minImpulse,
											double maxImpulse )
{
	double next = r3SolveMomentumJointAxis( world, row, sense * *accumulated, target, softness,
											minImpulse, maxImpulse );
	*accumulated = (float)( sense * next );
}

static void r3SolveRelativisticDistance( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3DistanceJoint* joint = &base->distanceJoint;
	r3MomentumAxis row = { 0 };
	double length = r3MakeRelativisticDistanceAxis( base, context, &row );
	if ( length == 0.0 )
	{
		return;
	}

	const r3Softness rigid = { .massScale = 1.0f };
	const r3Softness position = useBias ? base->constraintSoftness : rigid;
	const r3World* world = context->world;
	if ( !r3DistanceUsesSpring( joint ) )
	{
		double target = -position.biasRate * ( length - joint->length );
		r3SolveRelativisticDistanceRow( world, &row, &joint->impulse, 1.0, target, position,
										-FLT_MAX, FLT_MAX );
		return;
	}

	if ( joint->hertz > 0.0f )
	{
		double target = -joint->distanceSoftness.biasRate * ( length - joint->length );
		r3SolveRelativisticDistanceRow( world, &row, &joint->impulse, 1.0, target,
										joint->distanceSoftness,
										(double)joint->lowerSpringForce * context->h,
										(double)joint->upperSpringForce * context->h );
	}

	if ( joint->enableMotor )
	{
		double limit = (double)joint->maxMotorForce * context->h;
		r3SolveRelativisticDistanceRow( world, &row, &joint->motorImpulse, 1.0, joint->motorSpeed,
										rigid, -limit, limit );
	}

	if ( joint->enableLimit )
	{
		double lowerGap = length - joint->minLength;
		double upperGap = joint->maxLength - length;
		double lowerTarget = -lowerGap * ( lowerGap > 0.0 ? context->inv_h : position.biasRate );
		double upperTarget = upperGap * ( upperGap > 0.0 ? context->inv_h : position.biasRate );
		r3SolveRelativisticDistanceRow( world, &row, &joint->lowerImpulse, 1.0, lowerTarget, rigid,
										0.0, FLT_MAX );
		r3SolveRelativisticDistanceRow( world, &row, &joint->upperImpulse, -1.0, upperTarget, rigid,
										-FLT_MAX, 0.0 );
	}
}

void r3WarmStartDistanceJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_distanceJoint );
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticDistance( base, context );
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

	r3DistanceJoint* joint = &base->distanceJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->anchorA );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->anchorB );

	r3Vec3 ds = r3Add( r3Sub( stateB->deltaPosition, stateA->deltaPosition ), r3Sub( rB, rA ) );
	r3Vec3 separation = r3Add( joint->deltaCenter, ds );
	r3Vec3 axis = r3Normalize( separation );

	float axialImpulse = joint->impulse + joint->lowerImpulse - joint->upperImpulse + joint->motorImpulse;
	r3Vec3 P = r3MulSV( axialImpulse, axis );

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = r3MulSub( stateA->linearVelocity, mA, P );
		stateA->angularVelocity = r3Sub( stateA->angularVelocity, r3MulMV( iA, r3Cross( rA, P ) ) );
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, mB, P );
		stateB->angularVelocity = r3Add( stateB->angularVelocity, r3MulMV( iB, r3Cross( rB, P ) ) );
	}
}

void r3SolveDistanceJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	R3_ASSERT( base->type == r3_distanceJoint );
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticDistance( base, context, useBias );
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

	r3DistanceJoint* joint = &base->distanceJoint;
	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	// current anchors
	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->anchorA );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->anchorB );

	// current separation
	r3Vec3 ds = r3Add( r3Sub( stateB->deltaPosition, stateA->deltaPosition ), r3Sub( rB, rA ) );
	r3Vec3 separation = r3Add( joint->deltaCenter, ds );

	float length = r3Length( separation );
	r3Vec3 axis = r3Normalize( separation );

	// joint is soft if
	// - spring is enabled
	// - and (joint limit is disabled or limits are not equal)
	if ( joint->enableSpring && ( joint->minLength < joint->maxLength || joint->enableLimit == false ) )
	{
		// spring
		if ( joint->hertz > 0.0f )
		{
			// Cdot = dot(u, v + cross(w, r))
			r3Vec3 vr = r3Add( r3Sub( vB, vA ), r3Sub( r3Cross( wB, rB ), r3Cross( wA, rA ) ) );
			float Cdot = r3Dot( axis, vr );
			float C = length - joint->length;
			float bias = joint->distanceSoftness.biasRate * C;

			float m = joint->distanceSoftness.massScale * joint->axialMass;
			float oldImpulse = joint->impulse;
			float impulse = -m * ( Cdot + bias ) - joint->distanceSoftness.impulseScale * oldImpulse;
			float h = context->h;
			joint->impulse = r3ClampFloat( joint->impulse + impulse, joint->lowerSpringForce * h, joint->upperSpringForce * h );
			impulse = joint->impulse - oldImpulse;

			r3Vec3 P = r3MulSV( impulse, axis );
			vA = r3MulSub( vA, mA, P );
			wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
			vB = r3MulAdd( vB, mB, P );
			wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
		}

		if ( joint->enableLimit )
		{
			// lower limit
			{
				r3Vec3 vr = r3Add( r3Sub( vB, vA ), r3Sub( r3Cross( wB, rB ), r3Cross( wA, rA ) ) );
				float Cdot = r3Dot( axis, vr );

				float C = length - joint->minLength;

				float bias = 0.0f;
				float massCoeff = 1.0f;
				float impulseCoeff = 0.0f;
				if ( C > 0.0f )
				{
					// speculative
					bias = C * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * C;
					massCoeff = base->constraintSoftness.massScale;
					impulseCoeff = base->constraintSoftness.impulseScale;
				}

				float impulse = -massCoeff * joint->axialMass * ( Cdot + bias ) - impulseCoeff * joint->lowerImpulse;
				float newImpulse = r3MaxFloat( 0.0f, joint->lowerImpulse + impulse );
				impulse = newImpulse - joint->lowerImpulse;
				joint->lowerImpulse = newImpulse;

				r3Vec3 P = r3MulSV( impulse, axis );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}

			// upper
			{
				r3Vec3 vr = r3Add( r3Sub( vA, vB ), r3Sub( r3Cross( wA, rA ), r3Cross( wB, rB ) ) );
				float Cdot = r3Dot( axis, vr );

				float C = joint->maxLength - length;

				float bias = 0.0f;
				float massScale = 1.0f;
				float impulseScale = 0.0f;
				if ( C > 0.0f )
				{
					// speculative
					bias = C * context->inv_h;
				}
				else if ( useBias )
				{
					bias = base->constraintSoftness.biasRate * C;
					massScale = base->constraintSoftness.massScale;
					impulseScale = base->constraintSoftness.impulseScale;
				}

				float impulse = -massScale * joint->axialMass * ( Cdot + bias ) - impulseScale * joint->upperImpulse;
				float newImpulse = r3MaxFloat( 0.0f, joint->upperImpulse + impulse );
				impulse = newImpulse - joint->upperImpulse;
				joint->upperImpulse = newImpulse;

				r3Vec3 P = r3MulSV( -impulse, axis );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}
		}

		if ( joint->enableMotor )
		{
			r3Vec3 vr = r3Add( r3Sub( vB, vA ), r3Sub( r3Cross( wB, rB ), r3Cross( wA, rA ) ) );
			float Cdot = r3Dot( axis, vr );
			float impulse = joint->axialMass * ( joint->motorSpeed - Cdot );
			float oldImpulse = joint->motorImpulse;
			float maxImpulse = context->h * joint->maxMotorForce;
			joint->motorImpulse = r3ClampFloat( joint->motorImpulse + impulse, -maxImpulse, maxImpulse );
			impulse = joint->motorImpulse - oldImpulse;

			r3Vec3 P = r3MulSV( impulse, axis );
			vA = r3MulSub( vA, mA, P );
			wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
			vB = r3MulAdd( vB, mB, P );
			wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
		}
	}
	else
	{
		// rigid constraint
		r3Vec3 vr = r3Add( r3Sub( vB, vA ), r3Sub( r3Cross( wB, rB ), r3Cross( wA, rA ) ) );
		float Cdot = r3Dot( axis, vr );

		float C = length - joint->length;

		float bias = 0.0f;
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias )
		{
			bias = base->constraintSoftness.biasRate * C;
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		float impulse = -massScale * joint->axialMass * ( Cdot + bias ) - impulseScale * joint->impulse;
		joint->impulse += impulse;

		r3Vec3 P = r3MulSV( impulse, axis );
		vA = r3MulSub( vA, mA, P );
		wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
		vB = r3MulAdd( vB, mB, P );
		wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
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

void r3DrawDistanceJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB )
{
	R3_ASSERT( base->type == r3_distanceJoint );

	r3DistanceJoint* joint = &base->distanceJoint;

	r3Pos pA = r3TransformWorldPoint( transformA, base->localFrameA.p );
	r3Pos pB = r3TransformWorldPoint( transformB, base->localFrameB.p );

	r3Vec3 axis = r3Normalize( r3SubPos( pB, pA ) );

	if ( joint->minLength < joint->maxLength && joint->enableLimit )
	{
		r3Pos pMin = r3OffsetPos( pA, r3MulSV( joint->minLength, axis ) );
		r3Pos pMax = r3OffsetPos( pA, r3MulSV( joint->maxLength, axis ) );

		if ( joint->minLength > R3_LINEAR_SLOP )
		{
			draw->DrawPointFcn( pMin, 6.0f, r3_colorLightGreen, draw->context );
		}

		if ( joint->maxLength < R3_HUGE )
		{
			draw->DrawPointFcn(pMax, 6.0f, r3_colorRed, draw->context);
		}

		if ( joint->minLength > R3_LINEAR_SLOP && joint->maxLength < R3_HUGE )
		{
			draw->DrawSegmentFcn( pMin, pMax, r3_colorGray, draw->context );
		}
	}

	draw->DrawSegmentFcn( pA, pB, r3_colorWhite, draw->context );
	draw->DrawPointFcn( pA, 4.0f, r3_colorWhite, draw->context );
	draw->DrawPointFcn( pB, 4.0f, r3_colorWhite, draw->context );

	if ( joint->hertz > 0.0f && joint->enableSpring )
	{
		r3Pos pRest = r3OffsetPos( pA, r3MulSV( joint->length, axis ) );
		draw->DrawPointFcn( pRest, 4.0f, r3_colorBlue, draw->context );
	}
}
