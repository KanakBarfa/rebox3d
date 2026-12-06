// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "dynamic_tree.h"
#include "table.h"

#include "rebox3d/collision.h"
#include "rebox3d/types.h"

typedef struct r3Shape r3Shape;
typedef struct r3Stack r3Stack;
typedef struct r3World r3World;

// Store the proxy type in the lower 2 bits of the proxy key. This leaves 30 bits for the id.
#define R3_PROXY_TYPE( KEY ) ( (r3BodyType)( ( KEY ) & 3 ) )
#define R3_PROXY_ID( KEY ) ( ( KEY ) >> 2 )
#define R3_PROXY_KEY( ID, TYPE ) ( ( ( ID ) << 2 ) | ( TYPE ) )

/// The broad-phase is used for computing pairs and performing volume queries and ray casts.
/// This broad-phase does not persist pairs. Instead, this reports potentially new pairs.
/// It is up to the client to consume the new pairs and to track subsequent overlap.
typedef struct r3BroadPhase
{
	// One tree for each body type.
	r3DynamicTree trees[r3_bodyTypeCount];

	// The moved siblings gathered from the dynamic body tree.
	int* movedSiblings;

	// Tracks shape pairs that have a r3Contact
	// todo pairSet can grow quite large on the first time step and remain large
	r3HashSet pairSet;
} r3BroadPhase;

void r3CreateBroadPhase( r3BroadPhase* bp, const r3Capacity* capacity );
void r3DestroyBroadPhase( r3BroadPhase* bp );

int r3BroadPhase_CreateProxy( r3BroadPhase* bp, r3BodyType proxyType, r3AABB aabb, uint64_t categoryBits, int shapeIndex,
							  bool forcePairCreation );
void r3BroadPhase_DestroyProxy( r3BroadPhase* bp, int proxyKey );

void r3BroadPhase_MoveProxy( r3BroadPhase* bp, int proxyKey, r3AABB aabb );

int r3BroadPhase_GetShapeIndex( r3BroadPhase* bp, int proxyKey );

void r3UpdateBroadPhasePairs( r3World* world );
bool r3BroadPhase_TestOverlap( const r3BroadPhase* bp, int proxyKeyA, int proxyKeyB );

void r3ValidateBroadPhase( const r3BroadPhase* bp );
void r3ValidateNoMoved( const r3BroadPhase* bp );

static inline void r3BroadPhase_MarkProxyMovedSerial( r3BroadPhase* bp, int proxyKey )
{
	r3BodyType proxyType = R3_PROXY_TYPE( proxyKey );
	int proxyId = R3_PROXY_ID( proxyKey );
	r3DynamicTree_MarkProxyMovedSerial( bp->trees + proxyType, proxyId );
}

static inline void r3BroadPhase_MarkProxyMoved( r3BroadPhase* bp, int proxyKey, r3AABB aabb )
{
	r3BodyType proxyType = R3_PROXY_TYPE( proxyKey );
	int proxyId = R3_PROXY_ID( proxyKey );
	r3DynamicTree_MarkProxyMoved( bp->trees + proxyType, proxyId, aabb );
}
