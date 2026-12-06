// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "math_internal.h"
#include "solver.h"

typedef struct r3ManifoldConstraintPoint
{
	r3Vec3 rA, rB;
	float baseSeparation;
	float relativeVelocity;
	float normalImpulse;
	float totalNormalImpulse;
	float restitutionImpulse;
	float normalMass;
	float leverArm;
} r3ManifoldConstraintPoint;

typedef struct r3ManifoldConstraint
{
	r3ManifoldConstraintPoint points[R3_MAX_MANIFOLD_POINTS];
	int pointCount;
	r3Vec3 normal;
	r3Vec3 tangent1;
	r3Vec3 tangent2;
	// Friction centers
	r3Vec3 centerA, centerB;
	float twistMass;
	float twistImpulse;
	r3Matrix2 tangentMass;
	r3Vec2 frictionImpulse;
	r3Vec3 rollingImpulse;
	float tangentVelocity1;
	float tangentVelocity2;
} r3ManifoldConstraint;

typedef struct r3ContactConstraint
{
	r3ManifoldConstraint* constraints;
	struct r3Contact* contact;
	int indexA;
	int indexB;
	float invMassA, invMassB;
	r3Matrix3 invIA, invIB;
	r3Softness softness;
	r3Matrix3 rollingMass;
	float friction;
	float restitution;
	float rollingResistance;
	int manifoldCount;
} r3ContactConstraint;

int r3GetWideContactConstraintByteCount( int simdWidth );

// Overflow contacts don't fit into the constraint graph coloring
void r3PrepareContacts_Overflow( r3StepContext* context );
void r3WarmStartContacts_Overflow( r3StepContext* context );
void r3PushContacts_Overflow( r3StepContext* context );
void r3SolveContacts_Overflow( r3StepContext* context );
void r3ApplyRestitution_Overflow( r3StepContext* context );
void r3StoreImpulses_Overflow( r3StepContext* context );

void r3PrepareContacts_Mesh( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_Mesh( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_Mesh( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_Mesh( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_Mesh( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_Mesh( r3SolverBlock block, r3StepContext* context, int workerIndex );

void r3PrepareContacts_Convex( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_Convex( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_Convex( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_Convex( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_Convex( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_Convex( r3SolverBlock block, r3StepContext* context, int workerIndex );

void r3PrepareContacts_ConvexW4( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_ConvexW4( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_ConvexW4( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_ConvexW4( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_ConvexW4( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_ConvexW4( r3SolverBlock block, r3StepContext* context, int workerIndex );
int r3GetWideContactConstraintByteCountW4( void );

void r3PrepareContacts_ConvexW8( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_ConvexW8( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_ConvexW8( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_ConvexW8( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_ConvexW8( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_ConvexW8( r3SolverBlock block, r3StepContext* context, int workerIndex );
int r3GetWideContactConstraintByteCountW8( void );

void r3PrepareContacts_MeshWide( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_MeshWide( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_MeshWide( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_MeshWide( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_MeshWide( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_MeshWide( r3SolverBlock block, r3StepContext* context, int workerIndex );
int r3GetWideMeshConstraintByteCount( int simdWidth );
int r3GetWideMeshManifoldByteCount( int simdWidth );

void r3PrepareContacts_MeshWideW4( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_MeshWideW4( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_MeshWideW4( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_MeshWideW4( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_MeshWideW4( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_MeshWideW4( r3SolverBlock block, r3StepContext* context, int workerIndex );
int r3GetWideMeshConstraintByteCountW4( void );
int r3GetWideMeshManifoldByteCountW4( void );

void r3PrepareContacts_MeshWideW8( r3SolverBlock block, r3StepContext* context );
void r3WarmStartContacts_MeshWideW8( r3SolverBlock block, r3StepContext* context );
void r3PushContacts_MeshWideW8( r3SolverBlock block, r3StepContext* context );
void r3SolveContacts_MeshWideW8( r3SolverBlock block, r3StepContext* context );
void r3ApplyRestitution_MeshWideW8( r3SolverBlock block, r3StepContext* context );
void r3StoreImpulses_MeshWideW8( r3SolverBlock block, r3StepContext* context, int workerIndex );
int r3GetWideMeshConstraintByteCountW8( void );
int r3GetWideMeshManifoldByteCountW8( void );
