// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativity.h"

typedef struct r3Body r3Body;
typedef struct r3BodySim r3BodySim;
typedef struct r3BodyState r3BodyState;
typedef struct r3StepContext r3StepContext;
typedef struct r3World r3World;
typedef struct r3JointSim r3JointSim;
typedef struct r3Softness r3Softness;

typedef struct r3MomentumBody
{
	r3Body* body;
	r3BodySim* sim;
	r3BodyState* state;
	double restMomentum;
} r3MomentumBody;

typedef struct r3AngularImpulseAxis
{
	// Rest-frame angular impulse per unit lab momentum impulse.
	r3Vec3d torque;
	r3Vec3d spinDelta;
	double inverseGamma;
} r3AngularImpulseAxis;

typedef struct r3MomentumAxis
{
	r3MomentumBody a, b;
	r3Vec3d normal;
	r3AngularImpulseAxis angularA, angularB;
} r3MomentumAxis;

r3MomentumBody r3MakeMomentumBody( r3StepContext* context, int bodyId );
void r3SyncMomentumBody( r3World* world, r3MomentumBody* side );
r3AngularImpulseAxis r3MakeTorqueAxis( const r3MomentumBody* side, r3Vec3d torque );
r3AngularImpulseAxis r3MakeAngularImpulseAxis( const r3World* world, const r3MomentumBody* side,
											   r3Vec3 anchor, r3Vec3d direction );
r3Vec4d r3ConstraintMomentum( const r3MomentumBody* side, r3Vec3d delta );
double r3MomentumAxisProjection( r3Vec4d momentum, r3Vec3d direction, double c );
double r3MomentumAxisSpeed( const r3MomentumAxis* row, double impulse, double c,
							double* derivative );
double r3SolveNormalImpulse( const r3MomentumAxis* row, double accumulated, double target,
							 double c );
void r3ApplyBodyAxisImpulse( const r3MomentumBody* side, const r3AngularImpulseAxis* angular,
							 r3Vec3d direction, double impulse, double c );
void r3ApplyMomentumAxisImpulse( const r3MomentumAxis* row, double impulse, double c );
// The normal-only sweeps read canonical momentum and can publish cached velocities once.
void r3ApplyNormalImpulse( const r3MomentumAxis* row, double impulse );
void r3MomentumAxisLimits( const r3World* world, const r3MomentumAxis* row, double* lower,
						   double* upper );
double r3SolveMomentumAxis( const r3MomentumAxis* row, double c, double target, double compliance,
							double lower, double upper );

typedef struct r3MomentumJoint
{
	r3MomentumAxis row;
	r3Vec3 armA, armB;
	r3Vec3d separation;
	r3Quat frameA, frameB;
} r3MomentumJoint;

uint32_t r3MomentumJointFallbackReasons( const r3World* world, const r3JointSim* base );
bool r3UsesClassicalJointResponse( const r3World* world, const r3JointSim* base );
bool r3UsesMomentumJoint( const r3World* world, const r3JointSim* base );
r3Vec3 r3MomentumAnchor( const r3World* world, const r3Body* body, const r3BodySim* sim,
						 const r3BodyState* state, r3Vec3 localAnchor );
r3MomentumJoint r3ReadMomentumJoint( r3World* world, const r3JointSim* base );
r3MomentumJoint r3MakeMomentumJoint( const r3JointSim* base, r3StepContext* context );
void r3SetMomentumJointLinearAxis( r3MomentumJoint* joint, const r3World* world,
								   r3Vec3d direction );
void r3SetMomentumJointMovingAxis( r3MomentumJoint* joint, const r3World* world,
								   r3Vec3d direction );
void r3SetMomentumJointAngularAxis( r3MomentumJoint* joint, r3Vec3d direction );
double r3WarmStartMomentumJointAxis( const r3World* world, const r3MomentumAxis* row,
									 double cached );
double r3SolveMomentumJointAxis( const r3World* world, const r3MomentumAxis* row, double previous,
								 double target, r3Softness softness, double minImpulse,
								 double maxImpulse );
r3Vec3 r3MomentumJointRotationError( const r3MomentumJoint* joint );
r3Vec3 r3WarmStartMomentumJointVector( r3MomentumJoint* joint, const r3World* world, r3Vec3 impulse,
									   bool angular, double limit );
r3Vec3 r3SolveMomentumJointVector( r3MomentumJoint* joint, const r3World* world, r3Vec3 previous,
								   r3Vec3d target, r3Softness softness, bool angular,
								   double limit );

r3Quat r3MomentumAlignmentAxes( const r3MomentumJoint* joint, r3Vec3* axisX, r3Vec3* axisY );

r3Vec3 r3SolveMomentumPlaneMotor( r3MomentumJoint* joint, const r3World* world, r3Vec3 previous,
								  r3Vec3 target, r3Vec3 axisX, r3Vec3 axisZ, double limit );

void r3SolveMomentumJointLimits( const r3StepContext* context, const r3MomentumAxis* row,
								 double lowerGap, double upperGap, float biasRate,
								 float* lowerImpulse, float* upperImpulse );
