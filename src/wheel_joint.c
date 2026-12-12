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

void r3WheelJoint_EnableSuspension( r3JointId jointId, bool enableSpring )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointEnableSuspension, jointId, enableSpring );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );

	if ( enableSpring != joint->wheelJoint.enableSuspensionSpring )
	{
		joint->wheelJoint.enableSuspensionSpring = enableSpring;
		joint->wheelJoint.suspensionSpringImpulse = 0.0f;
	}
}

bool r3WheelJoint_IsSuspensionEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.enableSuspensionSpring;
}

void r3WheelJoint_SetSuspensionHertz( r3JointId jointId, float hertz )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSuspensionHertz, jointId, hertz );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.suspensionHertz = hertz;
}

float r3WheelJoint_GetSuspensionHertz( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.suspensionHertz;
}

void r3WheelJoint_SetSuspensionDampingRatio( r3JointId jointId, float dampingRatio )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSuspensionDampingRatio, jointId, dampingRatio );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.suspensionDampingRatio = dampingRatio;
}

float r3WheelJoint_GetSuspensionDampingRatio( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.suspensionDampingRatio;
}

void r3WheelJoint_EnableSuspensionLimit( r3JointId jointId, bool enableLimit )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointEnableSuspensionLimit, jointId, enableLimit );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	if ( joint->wheelJoint.enableSuspensionLimit != enableLimit )
	{
		joint->wheelJoint.lowerSuspensionImpulse = 0.0f;
		joint->wheelJoint.upperSuspensionImpulse = 0.0f;
		joint->wheelJoint.enableSuspensionLimit = enableLimit;
	}
}

bool r3WheelJoint_IsSuspensionLimitEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.enableSuspensionLimit;
}

float r3WheelJoint_GetLowerSuspensionLimit( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.lowerSuspensionLimit;
}

float r3WheelJoint_GetUpperSuspensionLimit( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.upperSuspensionLimit;
}

void r3WheelJoint_SetSuspensionLimits( r3JointId jointId, float lower, float upper )
{
	R3_ASSERT( lower <= upper );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSuspensionLimits, jointId, lower, upper );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	if ( lower != joint->wheelJoint.lowerSuspensionLimit || upper != joint->wheelJoint.upperSuspensionLimit )
	{
		joint->wheelJoint.lowerSuspensionLimit = lower;
		joint->wheelJoint.upperSuspensionLimit = upper;
		joint->wheelJoint.lowerSuspensionImpulse = 0.0f;
		joint->wheelJoint.upperSuspensionImpulse = 0.0f;
	}
}

void r3WheelJoint_EnableSpinMotor( r3JointId jointId, bool enableMotor )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointEnableSpinMotor, jointId, enableMotor );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	if ( joint->wheelJoint.enableSpinMotor != enableMotor )
	{
		joint->wheelJoint.spinImpulse = 0.0f;
		joint->wheelJoint.enableSpinMotor = enableMotor;
	}
}

bool r3WheelJoint_IsSpinMotorEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.enableSpinMotor;
}

void r3WheelJoint_SetSpinMotorSpeed( r3JointId jointId, float motorSpeed )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSpinMotorSpeed, jointId, motorSpeed );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.spinSpeed = motorSpeed;
}

float r3WheelJoint_GetSpinMotorSpeed( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.spinSpeed;
}

void r3WheelJoint_SetMaxSpinTorque( r3JointId jointId, float torque )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetMaxSpinTorque, jointId, torque );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.maxSpinTorque = torque;
}

float r3WheelJoint_GetMaxSpinTorque( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.maxSpinTorque;
}

void r3WheelJoint_EnableSteering( r3JointId jointId, bool flag )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointEnableSteering, jointId, flag );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	if ( joint->wheelJoint.enableSteering != flag )
	{
		joint->wheelJoint.angularImpulse = (r3Vec2){ 0.0f, 0.0f };
		joint->wheelJoint.enableSteering = flag;
	}
}

bool r3WheelJoint_IsSteeringEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.enableSteering;
}

void r3WheelJoint_SetSteeringHertz( r3JointId jointId, float hertz )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSteeringHertz, jointId, hertz );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.steeringHertz = hertz;
}

float r3WheelJoint_GetSteeringHertz( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.steeringHertz;
}

void r3WheelJoint_SetSteeringDampingRatio( r3JointId jointId, float dampingRatio )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSteeringDampingRatio, jointId, dampingRatio );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.steeringDampingRatio = dampingRatio;
}

float r3WheelJoint_GetSteeringDampingRatio( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.steeringDampingRatio;
}

void r3WheelJoint_SetMaxSteeringTorque( r3JointId jointId, float maxTorque )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetMaxSteeringTorque, jointId, maxTorque );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.maxSteeringTorque = maxTorque;
}

float r3WheelJoint_GetMaxSteeringTorque( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.maxSteeringTorque;
}

void r3WheelJoint_EnableSteeringLimit( r3JointId jointId, bool flag )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointEnableSteeringLimit, jointId, flag );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	if ( joint->wheelJoint.enableSteeringLimit != flag )
	{
		joint->wheelJoint.lowerSteeringImpulse = 0.0f;
		joint->wheelJoint.upperSteeringImpulse = 0.0f;
		joint->wheelJoint.enableSteeringLimit = flag;
	}
}

bool r3WheelJoint_IsSteeringLimitEnabled( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.enableSteeringLimit;
}

float r3WheelJoint_GetLowerSteeringLimit( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.lowerSteeringLimit;
}

float r3WheelJoint_GetUpperSteeringLimit( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.upperSteeringLimit;
}

void r3WheelJoint_SetSteeringLimits( r3JointId jointId, float lowerRadians, float upperRadians )
{
	R3_ASSERT( lowerRadians <= upperRadians );
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetSteeringLimits, jointId, lowerRadians, upperRadians );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.lowerSteeringLimit = lowerRadians;
	joint->wheelJoint.upperSteeringLimit = upperRadians;
}

void r3WheelJoint_SetTargetSteeringAngle( r3JointId jointId, float radians )
{
	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, WheelJointSetTargetSteeringAngle, jointId, radians );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	joint->wheelJoint.targetSteeringAngle = radians;
}

float r3WheelJoint_GetTargetSteeringAngle( r3JointId jointId )
{
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return joint->wheelJoint.targetSteeringAngle;
}

typedef struct r3WheelAxes
{
	r3Matrix3 frameA;
	r3Vec3 spin, steering, alignX, alignY;
	double errorX, errorY, steeringAngle;
} r3WheelAxes;

static r3WheelAxes r3GetRelativisticWheelAxes( const r3MomentumJoint* joint, bool steering )
{
	r3WheelAxes axes = { .frameA = r3MakeMatrixFromQuat( joint->frameA ) };
	axes.spin = r3RotateVector( joint->frameB, r3Vec3_axisZ );
	if ( steering )
	{
		r3Vec3 axle = axes.frameA.cx;
		axes.alignX = r3Cross( axes.spin, axle );
		axes.errorX = r3Dot( axes.spin, axle );
		if ( r3LengthSquared( axes.alignX ) <= FLT_EPSILON * FLT_EPSILON )
		{
			axes.alignX = axes.frameA.cy;
		}
		float cosine = r3Dot( axes.spin, axes.frameA.cz );
		float sine = -r3Dot( axes.spin, axes.frameA.cy );
		float lengthSquared = cosine * cosine + sine * sine;
		if ( lengthSquared > FLT_EPSILON )
		{
			r3Vec3 gradient = r3Blend2( -cosine, axes.frameA.cy, -sine, axes.frameA.cz );
			axes.steering = r3MulSV( 1.0f / lengthSquared, r3Cross( axes.spin, gradient ) );
			axes.steeringAngle = r3Atan2( sine, cosine );
		}
	}
	else
	{
		r3Quat relative = r3MomentumAlignmentAxes( joint, &axes.alignX, &axes.alignY );
		axes.errorX = relative.v.x;
		axes.errorY = relative.v.y;
	}
	return axes;
}

static r3Vec3 r3RelativisticWheelAngularImpulse( const r3WheelJoint* wheel,
												 const r3WheelAxes* axes )
{
	r3Vec3 impulse = r3Blend3( wheel->angularImpulse.x, axes->alignX, wheel->angularImpulse.y,
							   axes->alignY, wheel->spinImpulse, axes->spin );
	float steering =
		wheel->steeringSpringImpulse + wheel->lowerSteeringImpulse - wheel->upperSteeringImpulse;
	return r3MulAdd( impulse, steering, axes->steering );
}

static void r3WarmStartRelativisticWheel( r3JointSim* base, r3StepContext* context )
{
	r3WheelJoint* wheel = &base->wheelJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3WheelAxes axes = r3GetRelativisticWheelAxes( &joint, wheel->enableSteering );
	const r3World* world = context->world;
	float spinLimit = wheel->enableSpinMotor ? wheel->maxSpinTorque * context->h : 0.0f;
	wheel->spinImpulse = r3ClampFloat( wheel->spinImpulse, -spinLimit, spinLimit );
	if ( !wheel->enableSteering )
	{
		wheel->steeringSpringImpulse = 0.0f;
		wheel->lowerSteeringImpulse = 0.0f;
		wheel->upperSteeringImpulse = 0.0f;
	}
	else
	{
		float steeringLimit = wheel->maxSteeringTorque * context->h;
		wheel->steeringSpringImpulse =
			r3ClampFloat( wheel->steeringSpringImpulse, -steeringLimit, steeringLimit );
		wheel->angularImpulse.y = 0.0f;
		if ( !wheel->enableSteeringLimit )
		{
			wheel->lowerSteeringImpulse = 0.0f;
			wheel->upperSteeringImpulse = 0.0f;
		}
	}
	r3Vec3 angular = r3RelativisticWheelAngularImpulse( wheel, &axes );
	r3WarmStartMomentumJointVector( &joint, world, angular, true, FLT_MAX );

	if ( !wheel->enableSuspensionSpring )
	{
		wheel->suspensionSpringImpulse = 0.0f;
	}
	if ( !wheel->enableSuspensionLimit )
	{
		wheel->lowerSuspensionImpulse = 0.0f;
		wheel->upperSuspensionImpulse = 0.0f;
	}
	float axial = wheel->suspensionSpringImpulse + wheel->lowerSuspensionImpulse -
				  wheel->upperSuspensionImpulse;
	r3Vec3 cached =
		r3MulMV( axes.frameA, (r3Vec3){ axial, wheel->linearImpulse.x, wheel->linearImpulse.y } );
	double length = r3Length3d( r3ToVec3d( cached ) );
	if ( length > 0.0 )
	{
		r3SetMomentumJointMovingAxis( &joint, world,
									  r3Scale3d( 1.0 / length, r3ToVec3d( cached ) ) );
		float scale = (float)( r3WarmStartMomentumJointAxis( world, &joint.row, length ) / length );
		wheel->suspensionSpringImpulse *= scale;
		wheel->lowerSuspensionImpulse *= scale;
		wheel->upperSuspensionImpulse *= scale;
		wheel->linearImpulse = r3MulSV2( scale, wheel->linearImpulse );
	}
}

static void r3SolveRelativisticWheel( r3JointSim* base, r3StepContext* context, bool useBias )
{
	r3WheelJoint* wheel = &base->wheelJoint;
	r3MomentumJoint joint = r3MakeMomentumJoint( base, context );
	r3WheelAxes axes = r3GetRelativisticWheelAxes( &joint, wheel->enableSteering );
	const r3World* world = context->world;
	const r3Softness rigid = { .massScale = 1.0f };
	r3Softness position = useBias ? base->constraintSoftness : rigid;
	r3Vec3d axisY = r3ToVec3d( axes.frameA.cy );
	r3SetMomentumJointMovingAxis( &joint, world, axisY );
	wheel->linearImpulse.x = (float)r3SolveMomentumJointAxis(
		world, &joint.row, wheel->linearImpulse.x,
		-position.biasRate * r3Dot3d( joint.separation, axisY ), position, -FLT_MAX, FLT_MAX );
	r3Vec3d axisZ = r3ToVec3d( axes.frameA.cz );
	r3SetMomentumJointMovingAxis( &joint, world, axisZ );
	wheel->linearImpulse.y = (float)r3SolveMomentumJointAxis(
		world, &joint.row, wheel->linearImpulse.y,
		-position.biasRate * r3Dot3d( joint.separation, axisZ ), position, -FLT_MAX, FLT_MAX );

	r3Vec3d suspension = r3ToVec3d( axes.frameA.cx );
	r3SetMomentumJointMovingAxis( &joint, world, suspension );
	double translation = r3Dot3d( suspension, joint.separation );
	if ( wheel->enableSuspensionSpring )
	{
		double target = -wheel->suspensionSoftness.biasRate * translation;
		wheel->suspensionSpringImpulse =
			(float)r3SolveMomentumJointAxis( world, &joint.row, wheel->suspensionSpringImpulse,
											 target, wheel->suspensionSoftness, -FLT_MAX, FLT_MAX );
	}
	if ( wheel->enableSuspensionLimit )
	{
		r3SolveMomentumJointLimits( context, &joint.row, translation - wheel->lowerSuspensionLimit,
									wheel->upperSuspensionLimit - translation, position.biasRate,
									&wheel->lowerSuspensionImpulse,
									&wheel->upperSuspensionImpulse );
	}

	r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( axes.alignX ) );
	wheel->angularImpulse.x = (float)r3SolveMomentumJointAxis(
		world, &joint.row, wheel->angularImpulse.x, -position.biasRate * axes.errorX, position,
		-FLT_MAX, FLT_MAX );
	if ( !wheel->enableSteering )
	{
		r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( axes.alignY ) );
		wheel->angularImpulse.y = (float)r3SolveMomentumJointAxis(
			world, &joint.row, wheel->angularImpulse.y, -position.biasRate * axes.errorY, position,
			-FLT_MAX, FLT_MAX );
	}
	if ( wheel->enableSpinMotor )
	{
		double limit = (double)wheel->maxSpinTorque * context->h;
		r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( axes.spin ) );
		wheel->spinImpulse = (float)r3SolveMomentumJointAxis(
			world, &joint.row, wheel->spinImpulse, wheel->spinSpeed, rigid, -limit, limit );
	}
	if ( wheel->enableSteering )
	{
		double limit = (double)wheel->maxSteeringTorque * context->h;
		double target =
			-wheel->steeringSoftness.biasRate * ( axes.steeringAngle - wheel->targetSteeringAngle );
		r3SetMomentumJointAngularAxis( &joint, r3ToVec3d( axes.steering ) );
		wheel->steeringSpringImpulse =
			(float)r3SolveMomentumJointAxis( world, &joint.row, wheel->steeringSpringImpulse,
											 target, wheel->steeringSoftness, -limit, limit );
		if ( wheel->enableSteeringLimit )
		{
			r3SolveMomentumJointLimits(
				context, &joint.row, axes.steeringAngle - wheel->lowerSteeringLimit,
				wheel->upperSteeringLimit - axes.steeringAngle, position.biasRate,
				&wheel->lowerSteeringImpulse, &wheel->upperSteeringImpulse );
		}
	}
}

float r3WheelJoint_GetSpinSpeed( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_wheelJoint );

	if ( r3UsesMomentumJoint( world, base ) )
	{
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		r3SetMomentumJointAngularAxis( &joint,
									   r3ToVec3d( r3RotateVector( joint.frameB, r3Vec3_axisZ ) ) );
		double derivative;
		return (float)r3MomentumAxisSpeed( &joint.row, 0.0, world->speedOfLight, &derivative );
	}

	int idA = base->bodyIdA;
	int idB = base->bodyIdB;

	r3Body* bodyA = r3Array_Get( world->bodies, idA  );
	r3Body* bodyB = r3Array_Get( world->bodies, idB  );

	r3SolverSet* setB = r3Array_Get( world->solverSets, bodyB->setIndex  );
	int localIndexB = bodyB->localIndex;
	r3BodySim* bodySimB = r3Array_Get( setB->bodySims, localIndexB  );

	r3Quat quatB = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	r3Vec3 spinAxis = r3RotateVector( quatB, r3Vec3_axisZ );

	r3Vec3 wA = r3Vec3_zero;
	r3BodyState* stateA = r3GetBodyState( world, bodyA );
	if ( stateA != NULL )
	{
		wA = stateA->angularVelocity;
	}

	r3Vec3 wB = r3Vec3_zero;
	r3BodyState* stateB = r3GetBodyState( world, bodyB );
	if ( stateB != NULL )
	{
		wB = stateB->angularVelocity;
	}

	float speed = r3Dot( r3Sub( wB, wA ), spinAxis );
	return speed;
}

float r3WheelJoint_GetSpinTorque( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return world->inv_h * joint->wheelJoint.spinImpulse;
}

float r3WheelJoint_GetSteeringAngle( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* base = r3GetJointSimCheckType( jointId, r3_wheelJoint );

	int idA = base->bodyIdA;
	int idB = base->bodyIdB;

	r3Body* bodyA = r3Array_Get( world->bodies, idA  );
	r3Body* bodyB = r3Array_Get( world->bodies, idB  );

	r3SolverSet* setA = r3Array_Get( world->solverSets, bodyA->setIndex  );
	r3SolverSet* setB = r3Array_Get( world->solverSets, bodyB->setIndex  );

	int localIndexA = bodyA->localIndex;
	int localIndexB = bodyB->localIndex;

	r3BodySim* bodySimA = r3Array_Get( setA->bodySims, localIndexA  );
	r3BodySim* bodySimB = r3Array_Get( setB->bodySims, localIndexB  );

	r3Quat quatA = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	r3Quat quatB = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( quatA );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( quatB );

	// Twist around x-axis
	float cs = r3Dot( matrixB.cz, matrixA.cz );
	float ss = -r3Dot( matrixB.cz, matrixA.cy );

	return r3Atan2( ss, cs );
}

float r3WheelJoint_GetSteeringTorque( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3JointSim* joint = r3GetJointSimCheckType( jointId, r3_wheelJoint );
	return world->inv_h * joint->wheelJoint.steeringSpringImpulse;
}

r3Vec3 r3GetWheelJointForce( r3World* world, r3JointSim* base )
{
	if ( r3UsesMomentumJoint( world, base ) )
	{
		const r3WheelJoint* wheel = &base->wheelJoint;
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		float axial = wheel->suspensionSpringImpulse + wheel->lowerSuspensionImpulse -
					  wheel->upperSuspensionImpulse;
		r3Vec3 impulse = { axial, wheel->linearImpulse.x, wheel->linearImpulse.y };
		return r3MulSV( world->inv_h, r3RotateVector( joint.frameA, impulse ) );
	}

	r3WorldTransform transformA = r3GetBodyTransform( world, base->bodyIdA );
	r3WheelJoint* joint = &base->wheelJoint;

	// impulse in joint space
	r3Vec3 impulse = {
		joint->linearImpulse.x,
		joint->linearImpulse.y,
		joint->lowerSuspensionLimit + joint->upperSuspensionImpulse + joint->suspensionSpringImpulse,
	};

	// convert impulse to force
	r3Vec3 force = r3MulSV( world->inv_h, impulse );

	// convert to body space
	force = r3RotateVector( base->localFrameA.q, force );

	// convert to world space
	force = r3RotateVector( transformA.q, force );
	return force;
}

r3Vec3 r3GetWheelJointTorque( r3World* world, r3JointSim* base )
{
	if ( r3UsesMomentumJoint( world, base ) )
	{
		const r3WheelJoint* wheel = &base->wheelJoint;
		r3MomentumJoint joint = r3ReadMomentumJoint( world, base );
		r3WheelAxes axes = r3GetRelativisticWheelAxes( &joint, wheel->enableSteering );
		return r3MulSV( world->inv_h, r3RelativisticWheelAngularImpulse( wheel, &axes ) );
	}

	R3_ASSERT( base->type == r3_wheelJoint );

	// chase body id to the solver set where the body lives
	int idA = base->bodyIdA;
	// int idB = base->bodyIdB;

	r3Body* bodyA = r3Array_Get( world->bodies, idA  );
	// r3Body* bodyB = r3Array_Get( world->bodies, idB  );

	r3SolverSet* setA = r3Array_Get( world->solverSets, bodyA->setIndex  );
	// r3SolverSet* setB = r3Array_Get( world->solverSets, bodyB->setIndex  );

	int localIndexA = bodyA->localIndex;
	// int localIndexB = bodyB->localIndex;

	r3BodySim* bodySimA = r3Array_Get( setA->bodySims, localIndexA  );
	// r3BodySim* bodySimB = r3Array_Get( setB->bodySims, localIndexB  );

	r3Quat qA = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( qA );

	return r3MulSV( world->inv_h * base->wheelJoint.spinImpulse, matrixA.cz );
}

// See constraints.pdf

void r3PrepareWheelJoint( r3JointSim* base, r3StepContext* context )
{
	R3_ASSERT( base->type == r3_wheelJoint );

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

	r3WheelJoint* joint = &base->wheelJoint;

	joint->indexA = bodyA->setIndex == r3_awakeSet ? localIndexA : R3_NULL_INDEX;
	joint->indexB = bodyB->setIndex == r3_awakeSet ? localIndexB : R3_NULL_INDEX;

	// Compute joint anchor frames with world space rotation, relative to center of mass
	joint->frameA.q = r3MulQuat( bodySimA->transform.q, base->localFrameA.q );
	joint->frameA.p = r3RotateVector( bodySimA->transform.q, r3Sub( base->localFrameA.p, bodySimA->localCenter ) );
	joint->frameB.q = r3MulQuat( bodySimB->transform.q, base->localFrameB.q );
	joint->frameB.p = r3RotateVector( bodySimB->transform.q, r3Sub( base->localFrameB.p, bodySimB->localCenter ) );

	// Compute the initial center delta. Incremental position updates are relative to this.
	joint->deltaCenter = r3SubPos( bodySimB->center, bodySimA->center );

	r3Vec3 rA = joint->frameA.p;
	r3Vec3 rB = joint->frameB.p;

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( joint->frameA.q );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( joint->frameB.q );

	// todo use fresh effective masses in the sub-step to avoid divergence like I saw for the prismatic joint

	{
		r3Vec3 suspensionAxis = matrixA.cx;
		r3Vec3 rAn = r3Cross( rA, suspensionAxis );
		r3Vec3 rBn = r3Cross( rB, suspensionAxis );

		float k = base->invMassA + base->invMassB + r3Dot( rAn, r3MulMV( base->invIA, rAn ) ) +
				  r3Dot( rBn, r3MulMV( base->invIB, rBn ) );
		joint->suspensionMass = k > 0.0f ? 1.0f / k : 0.0f;
	}

	joint->suspensionSoftness = r3MakeSoft( joint->suspensionHertz, joint->suspensionDampingRatio, context->h );
	joint->steeringSoftness = r3MakeSoft( joint->steeringHertz, joint->steeringDampingRatio, context->h );

	{
		// Rotation axis is the z-axis of body A.
		r3Vec3 spinAxis = matrixB.cz;
		float k = r3Dot( spinAxis, r3MulMV( invInertiaSum, spinAxis ) );
		joint->spinMass = k > 0.0f ? 1.0f / k : 0.0f;
	}

	{
		// Twist constraint around x-axis
		float cs = r3Dot( matrixB.cz, matrixA.cz );
		float ss = -r3Dot( matrixB.cz, matrixA.cy );
		float den = cs * cs + ss * ss;
		den = den > 0.0f ? 1.0f / den : 0.0f;
		r3Vec3 steeringAxis =
			r3MulSV( den, r3Cross( matrixB.cz, r3Sub( r3MulSV( -cs, matrixA.cy ), r3MulSV( ss, matrixA.cz ) ) ) );

		float k = r3Dot( steeringAxis, r3MulMV( invInertiaSum, steeringAxis ) );
		joint->steeringMass = k > 0.0f ? 1.0f / k : 0.0f;
	}

	if ( !context->enableWarmStarting || base->resetImpulses )
	{
		joint->linearImpulse = (r3Vec2){ 0.0f, 0.0f };
		joint->angularImpulse = (r3Vec2){ 0.0f, 0.0f };
		joint->spinImpulse = 0.0f;
		joint->suspensionSpringImpulse = 0.0f;
		joint->lowerSuspensionImpulse = 0.0f;
		joint->upperSuspensionImpulse = 0.0f;
		joint->steeringSpringImpulse = 0.0f;
		joint->lowerSteeringImpulse = 0.0f;
		joint->upperSteeringImpulse = 0.0f;
	}
}

void r3WarmStartWheelJoint( r3JointSim* base, r3StepContext* context )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3WarmStartRelativisticWheel( base, context );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_wheelJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3WheelJoint* joint = &base->wheelJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Vec3 d = r3Add( r3Add( r3Sub( stateB->deltaPosition, stateA->deltaPosition ), joint->deltaCenter ), r3Sub( rB, rA ) );

	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );
	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the rotation angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( quatA );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( quatB );

	r3Vec3 sAx = r3Cross( r3Add( d, rA ), matrixA.cx );
	r3Vec3 sBx = r3Cross( rB, matrixA.cx );
	r3Vec3 sAy = r3Cross( r3Add( d, rA ), matrixA.cy );
	r3Vec3 sBy = r3Cross( rB, matrixA.cy );
	r3Vec3 sAz = r3Cross( r3Add( d, rA ), matrixA.cz );
	r3Vec3 sBz = r3Cross( rB, matrixA.cz );

	float suspensionImpulse = joint->suspensionSpringImpulse + joint->lowerSuspensionImpulse - joint->upperSuspensionImpulse;

	float linearImpulseY = joint->linearImpulse.x;
	float linearImpulseZ = joint->linearImpulse.y;
	float angularImpulseX = joint->angularImpulse.x;
	float angularImpulseY = joint->angularImpulse.y;

	r3Vec3 linearImpulse = r3Blend3( suspensionImpulse, matrixA.cx, linearImpulseY, matrixA.cy, linearImpulseZ, matrixA.cz );
	r3Vec3 angularImpulseA = r3Blend3( suspensionImpulse, sAx, linearImpulseY, sAy, linearImpulseZ, sAz );
	r3Vec3 angularImpulseB = r3Blend3( suspensionImpulse, sBx, linearImpulseY, sBy, linearImpulseZ, sBz );
	r3Vec3 angularImpulse = r3MulSV( joint->spinImpulse, matrixA.cz );

	r3Vec3 spinAxis = matrixB.cz;

	if ( joint->enableSteering )
	{
		// Twist constraint around x-axis
		float cs = r3Dot( matrixB.cz, matrixA.cz );
		float ss = -r3Dot( matrixB.cz, matrixA.cy );
		float den = cs * cs + ss * ss;
		den = den > 0.0f ? 1.0f / den : 0.0f;
		r3Vec3 steeringAxis =
			r3MulSV( den, r3Cross( matrixB.cz, r3Sub( r3MulSV( -cs, matrixA.cy ), r3MulSV( ss, matrixA.cz ) ) ) );

		r3Vec3 perpAxis = r3Cross( spinAxis, matrixA.cx );
		float steeringImpulse = joint->steeringSpringImpulse + joint->lowerSteeringImpulse - joint->upperSteeringImpulse;
		angularImpulse = r3Blend3( angularImpulseX, perpAxis, joint->spinImpulse, spinAxis, steeringImpulse, steeringAxis );
	}
	else
	{
		r3Quat relQ = r3InvMulQuat( quatA, quatB );
		r3Vec3 perpAxisX = r3MulSV(
			0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
		r3Vec3 perpAxisY = r3MulSV(
			0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );
		angularImpulse = r3Add(
			angularImpulse,
			r3Blend3( angularImpulseX, perpAxisX, angularImpulseY, perpAxisY, joint->spinImpulse, spinAxis ) );
	}

	if ( stateA->flags & r3_dynamicFlag )
	{
		stateA->linearVelocity = r3MulSub( stateA->linearVelocity, mA, linearImpulse );
		stateA->angularVelocity = r3Sub( stateA->angularVelocity, r3MulMV( iA, r3Add( angularImpulseA, angularImpulse ) ) );
	}

	if ( stateB->flags & r3_dynamicFlag )
	{
		stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, mB, linearImpulse );
		stateB->angularVelocity = r3Add( stateB->angularVelocity, r3MulMV( iB, r3Add( angularImpulseB, angularImpulse ) ) );
	}
}

void r3SolveWheelJoint( r3JointSim* base, r3StepContext* context, bool useBias )
{
	if ( base->solverPath == r3_jointSolverMomentum )
	{
		r3SolveRelativisticWheel( base, context, useBias );
		return;
	}
	if ( !r3UsesClassicalJointResponse( context->world, base ) )
	{
		return;
	}

	R3_ASSERT( base->type == r3_wheelJoint );

	float mA = base->invMassA;
	float mB = base->invMassB;
	r3Matrix3 iA = base->invIA;
	r3Matrix3 iB = base->invIB;

	// dummy state for static bodies
	r3BodyState dummyState = r3_identityBodyState;

	r3WheelJoint* joint = &base->wheelJoint;

	r3BodyState* stateA = joint->indexA == R3_NULL_INDEX ? &dummyState : context->states + joint->indexA;
	r3BodyState* stateB = joint->indexB == R3_NULL_INDEX ? &dummyState : context->states + joint->indexB;

	r3Vec3 vA = stateA->linearVelocity;
	r3Vec3 wA = stateA->angularVelocity;
	r3Vec3 vB = stateB->linearVelocity;
	r3Vec3 wB = stateB->angularVelocity;

	bool fixedRotation = base->fixedRotation;

	// current anchors
	r3Vec3 rA = r3RotateVector( stateA->deltaRotation, joint->frameA.p );
	r3Vec3 rB = r3RotateVector( stateB->deltaRotation, joint->frameB.p );

	r3Quat quatA = r3MulQuat( stateA->deltaRotation, joint->frameA.q );
	r3Quat quatB = r3MulQuat( stateB->deltaRotation, joint->frameB.q );

	if ( r3DotQuat( quatA, quatB ) < 0.0f )
	{
		// this keeps the rotation angle in the range [-pi, pi]
		quatB = r3NegateQuat( quatB );
	}

	r3Quat relQ = r3InvMulQuat( quatA, quatB );
	r3Matrix3 matrixA = r3MakeMatrixFromQuat( quatA );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( quatB );

	// r3Vec3 spinAxis = r3RotateVector( quatB, r3Vec3_axisZ );

	r3Vec3 d = r3Add( r3Add( r3Sub( stateB->deltaPosition, stateA->deltaPosition ), joint->deltaCenter ), r3Sub( rB, rA ) );
	r3Vec3 sAx = r3Cross( r3Add( d, rA ), matrixA.cx );
	r3Vec3 sBx = r3Cross( rB, matrixA.cx );
	r3Vec3 sAy = r3Cross( r3Add( d, rA ), matrixA.cy );
	r3Vec3 sBy = r3Cross( rB, matrixA.cy );
	r3Vec3 sAz = r3Cross( r3Add( d, rA ), matrixA.cz );
	r3Vec3 sBz = r3Cross( rB, matrixA.cz );

	float translation = r3Dot( matrixA.cx, d );

	// Steering param ib = cz_b, ia = cz_a, ja = -cy_a
	float cs = r3Dot( matrixB.cz, matrixA.cz );
	float ss = -r3Dot( matrixB.cz, matrixA.cy );
	float den = cs * cs + ss * ss;
	den = den > 0.0f ? 1.0f / den : 0.0f;
	r3Vec3 steeringAxis =
		r3MulSV( den, r3Cross( matrixB.cz, r3Sub( r3MulSV( -cs, matrixA.cy ), r3MulSV( ss, matrixA.cz ) ) ) );

	// motor constraint
	if ( joint->enableSpinMotor && fixedRotation == false )
	{
		r3Vec3 spinAxis = matrixB.cz;
		float cdot = r3Dot( r3Sub( wB, wA ), spinAxis ) - joint->spinSpeed;
		float impulse = -joint->spinMass * cdot;
		float oldImpulse = joint->spinImpulse;
		float maxImpulse = context->h * joint->maxSpinTorque;
		joint->spinImpulse = r3ClampFloat( joint->spinImpulse + impulse, -maxImpulse, maxImpulse );
		impulse = joint->spinImpulse - oldImpulse;

		wA = r3Sub( wA, r3MulMV( iA, r3MulSV( impulse, spinAxis ) ) );
		wB = r3Add( wB, r3MulMV( iB, r3MulSV( impulse, spinAxis ) ) );
	}

	// suspension
	if ( joint->enableSuspensionSpring )
	{
		// This is a real spring and should be applied even during relax
		float c = translation;
		float bias = joint->suspensionSoftness.biasRate * c;
		float massScale = joint->suspensionSoftness.massScale;
		float impulseScale = joint->suspensionSoftness.impulseScale;

		float cdot = r3Dot( matrixA.cx, r3Sub( vB, vA ) ) + r3Dot( sBx, wB ) - r3Dot( sAx, wA );
		float impulse = -massScale * joint->suspensionMass * ( cdot + bias ) - impulseScale * joint->suspensionSpringImpulse;
		joint->suspensionSpringImpulse += impulse;

		r3Vec3 linearImpulse = r3MulSV( impulse, matrixA.cx );
		r3Vec3 angularImpulseA = r3MulSV( impulse, sAx );
		r3Vec3 angularImpulseB = r3MulSV( impulse, sBx );

		vA = r3MulSub( vA, mA, linearImpulse );
		wA = r3Sub( wA, r3MulMV( iA, angularImpulseA ) );
		vB = r3MulAdd( vB, mB, linearImpulse );
		wB = r3Add( wB, r3MulMV( iB, angularImpulseB ) );
	}

	// steering
	if ( joint->enableSteering && fixedRotation == false )
	{
		float steeringAngle = r3Atan2( ss, cs );

		{
			// This is a real spring and should be applied even during relax
			float c = steeringAngle - joint->targetSteeringAngle;
			float bias = joint->steeringSoftness.biasRate * c;
			float massScale = joint->steeringSoftness.massScale;
			float impulseScale = joint->steeringSoftness.impulseScale;

			float cdot = r3Dot( steeringAxis, r3Sub( wB, wA ) );
			float oldImpulse = joint->steeringSpringImpulse;
			float impulse = -massScale * joint->steeringMass * ( cdot + bias ) - impulseScale * oldImpulse;
			float maxImpulse = context->h * joint->maxSteeringTorque;
			joint->steeringSpringImpulse = r3ClampFloat( oldImpulse + impulse, -maxImpulse, maxImpulse );
			impulse = joint->steeringSpringImpulse - oldImpulse;

			wA = r3Sub( wA, r3MulMV( iA, r3MulSV( impulse, steeringAxis ) ) );
			wB = r3Add( wB, r3MulMV( iB, r3MulSV( impulse, steeringAxis ) ) );
		}

		if ( joint->enableSteeringLimit )
		{
			// Lower limit
			{
				float c = steeringAngle - joint->lowerSteeringLimit;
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

				float cdot = r3Dot( steeringAxis, r3Sub( wB, wA ) );
				float oldImpulse = joint->lowerSteeringImpulse;
				float impulse = -massScale * joint->steeringMass * ( cdot + bias ) - impulseScale * oldImpulse;
				joint->lowerSteeringImpulse = r3MaxFloat( oldImpulse + impulse, 0.0f );
				impulse = joint->lowerSteeringImpulse - oldImpulse;

				wA = r3Sub( wA, r3MulMV( iA, r3MulSV( impulse, steeringAxis ) ) );
				wB = r3Add( wB, r3MulMV( iB, r3MulSV( impulse, steeringAxis ) ) );
			}

			// Upper limit
			// Note: signs are flipped to keep c positive when the constraint is satisfied.
			// This also keeps the impulse positive when the limit is active.
			{
				// sign flipped
				float c = joint->upperSteeringLimit - steeringAngle;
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

				// sign flipped on cdot
				float cdot = r3Dot( steeringAxis, r3Sub( wA, wB ) );
				float oldImpulse = joint->upperSteeringImpulse;
				float impulse = -massScale * joint->steeringMass * ( cdot + bias ) - impulseScale * oldImpulse;
				joint->upperSteeringImpulse = r3MaxFloat( oldImpulse + impulse, 0.0f );
				impulse = joint->upperSteeringImpulse - oldImpulse;

				// sign flipped on applied impulse
				wA = r3Add( wA, r3MulMV( iA, r3MulSV( impulse, steeringAxis ) ) );
				wB = r3Sub( wB, r3MulMV( iB, r3MulSV( impulse, steeringAxis ) ) );
			}
		}
	}

	if ( joint->enableSuspensionLimit )
	{
		// Lower limit
		{
			float c = translation - joint->lowerSuspensionLimit;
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

			float cdot = r3Dot( matrixA.cx, r3Sub( vB, vA ) ) + r3Dot( sBx, wB ) - r3Dot( sAx, wA );
			float impulse = -massScale * joint->suspensionMass * ( cdot + bias ) - impulseScale * joint->lowerSuspensionImpulse;
			float oldImpulse = joint->lowerSuspensionImpulse;
			joint->lowerSuspensionImpulse = r3MaxFloat( oldImpulse + impulse, 0.0f );
			impulse = joint->lowerSuspensionImpulse - oldImpulse;

			r3Vec3 linearImpulse = r3MulSV( impulse, matrixA.cx );
			r3Vec3 angularImpulseA = r3MulSV( impulse, sAx );
			r3Vec3 angularImpulseB = r3MulSV( impulse, sBx );

			vA = r3MulSub( vA, mA, linearImpulse );
			wA = r3Sub( wA, r3MulMV( iA, angularImpulseA ) );
			vB = r3MulAdd( vB, mB, linearImpulse );
			wB = r3Add( wB, r3MulMV( iB, angularImpulseB ) );
		}

		// Upper limit
		// Note: signs are flipped to keep c positive when the constraint is satisfied.
		// This also keeps the impulse positive when the limit is active.
		{
			// sign flipped
			float c = joint->upperSuspensionLimit - translation;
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

			// sign flipped on cdot
			float cdot = r3Dot( matrixA.cx, r3Sub( vA, vB ) ) + r3Dot( sAx, wA ) - r3Dot( sBx, wB );
			float impulse = -massScale * joint->suspensionMass * ( cdot + bias ) - impulseScale * joint->upperSuspensionImpulse;
			float oldImpulse = joint->upperSuspensionImpulse;
			joint->upperSuspensionImpulse = r3MaxFloat( oldImpulse + impulse, 0.0f );
			impulse = joint->upperSuspensionImpulse - oldImpulse;

			r3Vec3 linearImpulse = r3MulSV( impulse, matrixA.cx );
			r3Vec3 angularImpulseA = r3MulSV( impulse, sAx );
			r3Vec3 angularImpulseB = r3MulSV( impulse, sBx );

			// sign flipped on applied impulse
			vA = r3MulAdd( vA, mA, linearImpulse );
			wA = r3Add( wA, r3MulMV( iA, angularImpulseA ) );
			vB = r3MulSub( vB, mB, linearImpulse );
			wB = r3Sub( wB, r3MulMV( iB, angularImpulseB ) );
		}
	}

	// Collinearity constraint
	if ( fixedRotation == false )
	{
		if ( joint->enableSteering == true )
		{
			float bias = 0.0f;
			float massScale = 1.0f;
			float impulseScale = 0.0f;
			if ( useBias )
			{
				float c = r3Dot( matrixA.cx, matrixB.cz );

				bias = base->constraintSoftness.biasRate * c;
				massScale = base->constraintSoftness.massScale;
				impulseScale = base->constraintSoftness.impulseScale;
			}

			r3Vec3 u = r3Cross( matrixB.cz, matrixA.cx );
			float cdot = r3Dot( r3Sub( wB, wA ), u );

			r3Matrix3 invInertiaSum = r3AddMM( iA, iB );
			float k = r3Dot( u, r3MulMV( invInertiaSum, u ) );
			float perpMass = k > 0.0f ? 1.0f / k : 0.0f;

			float deltaImpulse = -massScale * perpMass * ( cdot + bias ) - impulseScale * joint->angularImpulse.x;
			joint->angularImpulse.x += deltaImpulse;

			wA = r3MulSub( wA, deltaImpulse, r3MulMV( iA, u ) );
			wB = r3MulAdd( wB, deltaImpulse, r3MulMV( iB, u ) );
		}
		else
		{
			r3Vec2 bias = { 0.0f, 0.0f };
			float massScale = 1.0f;
			float impulseScale = 0.0f;

			if ( useBias )
			{
				r3Vec2 c = { relQ.v.x, relQ.v.y };
				bias = (r3Vec2){ base->constraintSoftness.biasRate * c.x, base->constraintSoftness.biasRate * c.y };
				massScale = base->constraintSoftness.massScale;
				impulseScale = base->constraintSoftness.impulseScale;
			}

			// Collinearity constraint as 2-by-2
			r3Vec3 perpAxisX = r3MulSV(
				0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisX ), r3Cross( relQ.v, r3Vec3_axisX ) ) ) );
			r3Vec3 perpAxisY = r3MulSV(
				0.5f, r3RotateVector( quatA, r3Add( r3MulSV( relQ.s, r3Vec3_axisY ), r3Cross( relQ.v, r3Vec3_axisY ) ) ) );

			r3Matrix3 invInertiaSum = r3AddMM( iA, iB );
			float kxx = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisX ) );
			float kyy = r3Dot( perpAxisY, r3MulMV( invInertiaSum, perpAxisY ) );
			float kxy = r3Dot( perpAxisX, r3MulMV( invInertiaSum, perpAxisY ) );

			r3Matrix2 k = { { kxx, kxy }, { kxy, kyy } };

			r3Vec3 wRel = r3Sub( wB, wA );
			r3Vec2 cdot = { r3Dot( wRel, perpAxisX ), r3Dot( wRel, perpAxisY ) };
			r3Vec2 oldImpulse = joint->angularImpulse;
			r3Vec2 cdotPlusBias = { cdot.x + bias.x, cdot.y + bias.y };
			r3Vec2 sol = r3Solve2( k, cdotPlusBias );
			r3Vec2 deltaImpulse = {
				-massScale * sol.x - impulseScale * oldImpulse.x,
				-massScale * sol.y - impulseScale * oldImpulse.y,
			};
			joint->angularImpulse = (r3Vec2){ oldImpulse.x + deltaImpulse.x, oldImpulse.y + deltaImpulse.y };

			r3Vec3 angularImpulse = r3Blend2( deltaImpulse.x, perpAxisX, deltaImpulse.y, perpAxisY );
			wA = r3Sub( wA, r3MulMV( iA, angularImpulse ) );
			wB = r3Add( wB, r3MulMV( iB, angularImpulse ) );
		}
	}

	// Solve point-to-line constraint
	{
		r3Vec3 perpY = matrixA.cy;
		r3Vec3 perpZ = matrixA.cz;

		r3Vec2 bias = { 0.0f, 0.0f };
		float massScale = 1.0f;
		float impulseScale = 0.0f;
		if ( useBias )
		{
			r3Vec2 c = { r3Dot( perpY, d ), r3Dot( perpZ, d ) };
			bias = (r3Vec2){ base->constraintSoftness.biasRate * c.x, base->constraintSoftness.biasRate * c.y };
			massScale = base->constraintSoftness.massScale;
			impulseScale = base->constraintSoftness.impulseScale;
		}

		r3Vec3 vRel = r3Sub( r3Sub( r3Add( vB, r3Cross( wB, rB ) ), vA ), r3Cross( wA, r3Add( rA, d ) ) );
		r3Vec2 cdot = { r3Dot( perpY, vRel ), r3Dot( perpZ, vRel ) };

		//// K = [(1/m1 + 1/m2) * eye(2) - skew(r1) * invI1 * skew(r1) - skew(r2) * invI2 * skew(r2)]
		///// Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]

		float kyy = mA + mB + r3Dot( sAy, r3MulMV( iA, sAy ) ) + r3Dot( sBy, r3MulMV( iB, sBy ) );
		float kyz = r3Dot( sAy, r3MulMV( iA, sAz ) ) + r3Dot( sBy, r3MulMV( iB, sBz ) );
		float kzz = mA + mB + r3Dot( sAz, r3MulMV( iA, sAz ) ) + r3Dot( sBz, r3MulMV( iB, sBz ) );

		r3Matrix2 k = { { kyy, kyz }, { kyz, kzz } };

		r3Vec2 oldImpulse = joint->linearImpulse;
		r3Vec2 cdotPlusBias = { cdot.x + bias.x, cdot.y + bias.y };
		r3Vec2 sol = r3Solve2( k, cdotPlusBias );
		r3Vec2 deltaImpulse = {
			-massScale * sol.x - impulseScale * oldImpulse.x,
			-massScale * sol.y - impulseScale * oldImpulse.y,
		};
		joint->linearImpulse = (r3Vec2){ oldImpulse.x + deltaImpulse.x, oldImpulse.y + deltaImpulse.y };

		r3Vec3 linearImpulse = r3Blend2( deltaImpulse.x, perpY, deltaImpulse.y, perpZ );

		vA = r3MulSub( vA, mA, linearImpulse );
		wA = r3Sub( wA, r3MulMV( iA, r3Blend2( deltaImpulse.x, sAy, deltaImpulse.y, sAz ) ) );
		vB = r3MulAdd( vB, mB, linearImpulse );
		wB = r3Add( wB, r3MulMV( iB, r3Blend2( deltaImpulse.x, sBy, deltaImpulse.y, sBz ) ) );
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

#if 0
void r3WheelJoint_Dump()
{
	int32 indexA = joint->bodyA->joint->islandIndex;
	int32 indexB = joint->bodyB->joint->islandIndex;

	r3Dump("  r3WheelJointDef jd;\n");
	r3Dump("  jd.bodyA = sims[%d];\n", indexA);
	r3Dump("  jd.bodyB = sims[%d];\n", indexB);
	r3Dump("  jd.collideConnected = bool(%d);\n", joint->collideConnected);
	r3Dump("  jd.localAnchorA.Set(%.9g, %.9g);\n", joint->localAnchorA.x, joint->localAnchorA.y);
	r3Dump("  jd.localAnchorB.Set(%.9g, %.9g);\n", joint->localAnchorB.x, joint->localAnchorB.y);
	r3Dump("  jd.referenceAngle = %.9g;\n", joint->referenceAngle);
	r3Dump("  jd.enableLimit = bool(%d);\n", joint->enableLimit);
	r3Dump("  jd.lowerAngle = %.9g;\n", joint->lowerAngle);
	r3Dump("  jd.upperAngle = %.9g;\n", joint->upperAngle);
	r3Dump("  jd.enableMotor = bool(%d);\n", joint->enableMotor);
	r3Dump("  jd.motorSpeed = %.9g;\n", joint->motorSpeed);
	r3Dump("  jd.maxMotorTorque = %.9g;\n", joint->maxMotorTorque);
	r3Dump("  joints[%d] = joint->world->CreateJoint(&jd);\n", joint->index);
}
#endif

void r3DrawWheelJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale )
{
	R3_ASSERT( base->type == r3_wheelJoint );

	r3WheelJoint* joint = &base->wheelJoint;

	r3WorldTransform frameA = r3MulWorldTransforms( transformA, base->localFrameA );
	r3WorldTransform frameB = r3MulWorldTransforms( transformB, base->localFrameB );

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( frameA.q );
	r3Matrix3 matrixB = r3MakeMatrixFromQuat( frameB.q );

	draw->DrawSegmentFcn( frameA.p, frameB.p, r3_colorBlue, draw->context );

	if ( joint->enableSuspensionLimit )
	{
		r3Pos lower = r3OffsetPos( frameA.p, r3MulSV( joint->lowerSuspensionLimit, matrixA.cx ) );
		r3Pos upper = r3OffsetPos( frameA.p, r3MulSV( joint->upperSuspensionLimit, matrixA.cx ) );
		r3Vec3 perp = matrixA.cy;
		draw->DrawSegmentFcn( lower, upper, r3_colorGray, draw->context );
		draw->DrawSegmentFcn( r3OffsetPos( lower, r3MulSV( -0.1f * scale, perp ) ), r3OffsetPos( lower, r3MulSV( 0.1f * scale, perp ) ),
							  r3_colorGreen, draw->context );
		draw->DrawSegmentFcn( r3OffsetPos( upper, r3MulSV( -0.1f * scale, perp ) ), r3OffsetPos( upper, r3MulSV( 0.1f * scale, perp ) ),
							  r3_colorRed, draw->context );
	}
	else
	{
		draw->DrawSegmentFcn( r3OffsetPos( frameA.p, r3MulSV( -1.0f * scale, matrixA.cx ) ),
							  r3OffsetPos( frameA.p, r3MulSV( 1.0f * scale, matrixA.cx ) ), r3_colorGray, draw->context );
	}

	if ( joint->enableSteering && joint->enableSteeringLimit )
	{
		// r3Quat quatA = frameA.q;
		// r3Quat quatB = frameB.q;

		// if ( r3DotQuat( quatA, quatB ) < 0.0f )
		//{
		//	// this keeps the twist angle in the range [-pi, pi]
		//	quatB = -quatB;
		// }

		// r3Quat relQ = r3InvMulQuat( quatA, quatB );

		r3WorldTransform frame = {
			.p = frameB.p,
			.q = frameA.q,
		};

		const float radius = 0.5f * scale;
		const int sliceCount = 16;
		float lower = joint->lowerSteeringLimit;
		float upper = joint->upperSteeringLimit;

		r3CosSin cs = r3ComputeCosSin( lower );
		r3CosSin delta = r3ComputeCosSin( ( upper - lower ) / sliceCount );
		r3Pos vertex1 = r3TransformWorldPoint( frame, (r3Vec3){ 0.0f, -radius * cs.sine, radius * cs.cosine } );

		for ( int index = 0; index < sliceCount; ++index )
		{
			float cosine = delta.cosine * cs.cosine - delta.sine * cs.sine;
			float sine = delta.sine * cs.cosine + delta.cosine * cs.sine;
			cs.cosine = cosine;
			cs.sine = sine;

			r3Pos vertex2 = r3TransformWorldPoint( frame, (r3Vec3){ 0.0f, -radius * cs.sine, radius * cs.cosine } );

			if ( index == 0 )
			{
				draw->DrawSegmentFcn( frame.p, vertex1, r3_colorCyan, draw->context );
			}

			if ( index == sliceCount - 1 )
			{
				draw->DrawSegmentFcn( vertex2, frame.p, r3_colorCyan, draw->context );
			}
			draw->DrawSegmentFcn( vertex1, vertex2, r3_colorCyan, draw->context );

			vertex1 = vertex2;
		}
	}

	draw->DrawSegmentFcn( r3OffsetPos( frameB.p, r3MulSV( -0.5f * scale, matrixB.cz ) ),
						  r3OffsetPos( frameB.p, r3MulSV( 0.5f * scale, matrixB.cz ) ), r3_colorMagenta, draw->context );

	draw->DrawPointFcn( frameA.p, 5.0f, r3_colorGray, draw->context );
	draw->DrawPointFcn( frameB.p, 5.0f, r3_colorDimGray, draw->context );
}
