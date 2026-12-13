// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativistic_sphere.h"

typedef struct r3World r3World;
typedef struct r3Shape r3Shape;
typedef struct r3Body r3Body;
typedef struct r3BodySim r3BodySim;
typedef struct r3BodyState r3BodyState;
typedef struct r3StepContext r3StepContext;

enum
{
	r3_impactUnsupported = -1,
	r3_impactContactHandoff = -2,
};

typedef struct r3ImpactDrift
{
	const r3Shape* shape;
	r3RelativisticSphereMotion motion;
	r3Vec3d displacement;
	r3Vec3d positionRoundoff;
	r3RestFrameSample restFrame;
	double inverseGamma;
	double elapsedProperTime;
	double spinDriftTime;
	double restMomentum;
	double radius;
	bool hadSphereImpact;
	bool splitSpinDrift;
	bool integrated;
	bool hasMechanicalJoint;
	bool constrained;
	bool reportedConstrainedWall;
	bool analyticSphere;
	bool blockedForContact;
} r3ImpactDrift;

// A nonnegative result supplies swept restitution. Handoff protects the approach pose
// for persistent contact. Unsupported pairs are eligible for the legacy CCD policy.
double r3GetRelativisticImpactRestitution( r3World* world, const r3Shape* a, const r3BodySim* simA,
										   const r3Shape* b, const r3BodySim* simB );
bool r3PairUsesPersistentContact( const r3World* world, const r3Shape* a, const r3BodySim* simA,
								  const r3Shape* b, const r3BodySim* simB );
bool r3KinematicWallSupportsSweep( const r3World* world, const r3Shape* moving,
								   const r3Shape* wall );
struct r3Contact;
bool r3ContactUsesSweptWall( r3World* world, const struct r3Contact* contact, int triangleIndex );
void r3PrepareSleepingImpacts( r3StepContext* context, int awakeCount );
void r3FinishSleepingImpacts( r3StepContext* context );
r3BodySim* r3ImpactSim( r3StepContext* context, int index );
r3BodyState* r3ImpactState( r3StepContext* context, int index );
void r3IntegrateRelativisticImpactDrift( r3StepContext* context, int subStepIndex );
void r3PrepareRelativisticNormals( r3StepContext* context );
void r3SolveRelativisticNormals( r3StepContext* context, bool firstSubstep );
void r3SolveRelativisticNormalRanges( r3StepContext* context, int start, int count );
void r3RelaxRelativisticContactJoints( r3StepContext* context );
void r3FinishRelativisticNormals( r3StepContext* context );

typedef struct r3ImpactNormal
{
	int indexA;
	int indexB;
	r3Vec3d normal;
} r3ImpactNormal;

bool r3SolveElasticImpactGroup( r3StepContext* context, const r3ImpactNormal* normals,
								int normalCount, const int* indices, int bodyCount,
								r3Vec4d* outgoing );
typedef struct r3StaticImpact
{
	const r3Shape* shape;
	r3Vec3 point;
	r3Vec3 normal;
	double time;
	int triangleIndex;
	int childIndex;
} r3StaticImpact;

typedef struct r3StaticFlight
{
	r3Quat rotation;
	r3Vec3d start;
	r3Vec3d velocity;
	double horizon;
	const struct r3Contraction* beforeKick;
} r3StaticFlight;

r3StaticImpact r3SweepImpactAgainstStatics( r3World* world, r3BodySim* sim, int shapeId,
											r3StaticFlight flight );
struct r3EnergyStepWork;
struct r3MomentumAxis;
void r3SolveSweptWallMaterial( r3World* world, struct r3MomentumAxis* normal, double impulse,
							   r3Vec3 wallAnchor, r3Vec3 bodyAnchor, r3Vec3 conveyor,
							   double friction, double rollingLength,
							   struct r3EnergyStepWork* budget );
void r3DriftRestSpin( const r3BodySim* sim, r3BodyState* state, r3Vec3 spin, float properStep );
void r3KickRelativisticBody( const r3World* world, const r3Body* body, r3BodySim* sim,
							 r3BodyState* state, float h, struct r3EnergyStepWork* budget );
void r3SyncRelativisticSolverVelocity( const r3World* world, const r3Body* body, r3BodySim* sim,
									   r3BodyState* state );
void r3TransportRestFrame( r3BodyState* state, r3Vec4d before, double beforeMassC, r3Vec4d after,
						   double afterMassC );
