// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"

#include <stdint.h>

typedef struct r3Contact r3Contact;
typedef struct r3Joint r3Joint;
typedef struct r3World r3World;

// Cached contact data stored in the island for fast contiguous iteration.
// Avoids touching r3Contact during union-find in r3SplitIsland.
typedef struct r3ContactLink
{
	int contactId;
	int bodyIdA;
	int bodyIdB;
} r3ContactLink;

r3DeclareArray( r3ContactLink );

// Cached joint data stored in the island for fast contiguous iteration.
typedef struct r3JointLink
{
	int jointId;
	int bodyIdA;
	int bodyIdB;
} r3JointLink;

r3DeclareArray( r3JointLink );

// Deterministic solver
//
// Collide all awake contacts
// Use bit array to emit start/stop touching events in defined order, per thread. Try using contact index, assuming contacts are
// created in a deterministic order. bit-wise OR together bit arrays and issue changes:
// - start touching: merge islands - temporary linked list - mark root island dirty - wake all - largest island is root
// - stop touching: increment constraintRemoveCount

// Persistent island for awake bodies, joints, and contacts.
// Contacts are touching.
// Contacts and joints may connect to static bodies, but static bodies are not in the island.
// https://en.wikipedia.org/wiki/Component_(graph_theory)
// https://en.wikipedia.org/wiki/Dynamic_connectivity
typedef struct r3Island
{
	// index of solver set stored in r3World
	// may be R3_NULL_INDEX
	int setIndex;

	// island index within set
	// may be R3_NULL_INDEX
	int localIndex;

	int islandId;

	// Keeps track of how many contacts have been removed from this island.
	// This is used to determine if an island is a candidate for splitting.
	int constraintRemoveCount;

	// I tried using a stack array for this but the data pointer goes out of
	// sync when the world island array grows.
	r3Array( int ) bodies;

	// Contacts and joints that belong to this island. May connect to static
	// bodies not in the island.
	// Each link has the two body ids so that r3SplitIsland's union-find pass
	// never needs to touch r3Contact/r3Joint.
	r3Array( r3ContactLink ) contacts;
	r3Array( r3JointLink ) joints;

} r3Island;

// This is used to move islands across solver sets
typedef struct r3IslandSim
{
	int islandId;
} r3IslandSim;

r3Island* r3CreateIsland( r3World* world, int setIndex );
void r3DestroyIsland( r3World* world, int islandId );

// Link contacts into the island graph when it starts having contact points
void r3LinkContact( r3World* world, r3Contact* contact );

// Unlink contact from the island graph when it stops having contact points
void r3UnlinkContact( r3World* world, r3Contact* contact );

// Link a joint into the island graph when it is created
void r3LinkJoint( r3World* world, r3Joint* joint );

// Unlink a joint from the island graph when it is destroyed
void r3UnlinkJoint( r3World* world, r3Joint* joint );

void r3SplitIsland( r3World* world, int baseId );
void r3SplitIslandTask( void* context );

void r3ValidateIsland( r3World* world, int islandId );
