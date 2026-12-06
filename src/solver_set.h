// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"
#include "contact.h"

typedef struct r3Body r3Body;
typedef struct r3BodySim r3BodySim;
typedef struct r3BodyState r3BodyState;
typedef struct r3IslandSim r3IslandSim;
typedef struct r3Joint r3Joint;
typedef struct r3JointSim r3JointSim;
typedef struct r3World r3World;

r3DeclareArray( r3BodySim );
r3DeclareArray( r3BodyState );
r3DeclareArray( r3JointSim );
r3DeclareArray( r3IslandSim );

// This holds solver set data. The following sets are used:
// - static set for all static bodies and joints between static bodies
// - active set for all active bodies with body states (no
// contacts or joints)
// - disabled set for disabled bodies and their joints
// - all further sets are sleeping island sets along with their contacts and joints
// The purpose of solver sets is to achieve high memory locality.
// https://www.youtube.com/watch?v=nZNd5FjSquk
typedef struct r3SolverSet
{
	// Body array. Empty for unused set.
	r3Array( r3BodySim ) bodySims;

	// Body state only exists for active set
	r3Array( r3BodyState ) bodyStates;

	// This holds sleeping/disabled joints. Empty for static/active set.
	r3Array( r3JointSim ) jointSims;

	// This holds all contacts for sleeping sets.
	// This holds non-touching contacts for the awake set.
	// This should be empty for the static and disabled sets.
	r3Array( int ) contactIndices;

	// The awake set has an array of islands. Sleeping sets normally have a single islands. However, joints
	// created between sleeping sets causes the sets to merge, leaving them with multiple islands. These sleeping
	// islands will be naturally merged with the set is woken.
	// The static and disabled sets have no islands.
	// Islands live in the solver sets to limit the number of islands that need to be considered for sleeping.
	r3Array( r3IslandSim ) islandSims;

	// Aligns with r3World::solverSetIdPool. Used to create a stable id for body/contact/joint/islands.
	int setIndex;
} r3SolverSet;

void r3DestroySolverSet( r3World* world, int setIndex );

void r3WakeSolverSet( r3World* world, int setIndex );
void r3TrySleepIsland( r3World* world, int islandId );

// Merge set 2 into set 1 then destroy set 2.
// Warning: any pointers into these sets will be orphaned.
void r3MergeSolverSets( r3World* world, int setIndex1, int setIndex2 );

void r3TransferBody( r3World* world, r3SolverSet* targetSet, r3SolverSet* sourceSet, r3Body* body );
void r3TransferJoint( r3World* world, r3SolverSet* targetSet, r3SolverSet* sourceSet, r3Joint* joint );
