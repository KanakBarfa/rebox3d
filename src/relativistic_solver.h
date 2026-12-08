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

typedef struct r3SphereDrift
{
	const r3Shape* shape;
	r3RelativisticSphereMotion motion;
	r3Vec3d displacement;
	r3Vec3d positionRoundoff;
	r3Vec4d beforeKick;
	double inverseGamma;
	double restMomentum;
	bool hadSphereImpact;
	bool staticBlocked;
} r3SphereDrift;

// A negative result denotes a pair handled by the classical solver.
double r3GetRelativisticSphereRestitution( r3World* world, const r3Shape* a, const r3BodySim* simA,
										   const r3Shape* b, const r3BodySim* simB );
void r3WakeRelativisticSphereTargets( r3World* world, float timeStep );
void r3IntegrateRelativisticSphereDrift( r3StepContext* context );
float r3SweepSphereAgainstStatics( r3World* world, r3BodySim* sim, int shapeId, r3Vec3d start,
								   r3Vec3d end );
void r3SyncRelativisticSolverVelocity( const r3World* world, const r3Body* body, r3BodySim* sim,
									   r3BodyState* state );
