// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "arena_allocator.h"
#include "container.h"

#include "rebox3d/collision.h"
#include "rebox3d/types.h"

#define R3_FORCE_GHOST_COLLISIONS 0

typedef struct r3Shape r3Shape;
typedef struct r3World r3World;

typedef union r3ContactCache
{
	r3SATCache satCache;
	r3SimplexCache simplexCache;
} r3ContactCache;

typedef struct r3TriangleCache
{
	int triangleIndex;
	r3ContactCache cache;
} r3TriangleCache;

r3DeclareArray( r3TriangleCache );

enum r3ContactFlags
{
	// Set when the solid shapes are touching.
	r3_contactTouchingFlag = 0x00000001,

	// Contact has a hit event
	r3_contactHitEventFlag = 0x00000002,

	// This contact wants contact events
	r3_contactEnableContactEvents = 0x00000004,

	// This is contact is between a dynamic and static body
	r3_contactStaticFlag = 0x00000008,

	r3_contactRecycleFlag = 0x00000010,

	// Set when the shapes are touching
	r3_simTouchingFlag = 0x00010000,

	// This contact no longer has overlapping AABBs
	r3_simDisjoint = 0x00020000,

	// This contact started touching
	r3_simStartedTouching = 0x00040000,

	// This contact stopped touching
	r3_simStoppedTouching = 0x00080000,

	// This contact has a hit event
	r3_simEnableHitEvent = 0x00100000,

	// This contact wants pre-solve events
	r3_simEnablePreSolveEvents = 0x00200000,

	// This is a mesh contact
	r3_simMeshContact = 0x00400000,

	// Relative transform is cached for contact recycling
	r3_relativeTransformValid = 0x00800000,

	// Enable speculative contact points
	r3_enableSpeculativePoints = 0x01000000,

	// This step's normal constraint runs on canonical lab momentum.
	r3_simRelativisticNormal = 0x02000000,
	// In SR, classical preparation requires explicit compatibility authorization.
	r3_simClassicalResponse = 0x04000000,
};

// A contact edge is used to connect bodies and contacts together
// in a contact graph where each body is a node and each contact
// is an edge. A contact edge belongs to a doubly linked list
// maintained in each attached body. Each contact has two contact
// edges, one for each attached body.
typedef struct r3ContactEdge
{
	int bodyId;
	int prevKey;
	int nextKey;
} r3ContactEdge;

typedef struct r3MeshContact
{
	r3Array( r3TriangleCache ) triangleCache;
	r3AABB queryBounds;
} r3MeshContact;

typedef struct r3ConvexContact
{
	r3ContactCache cache;
} r3ConvexContact;

// Represents the persistent interaction between two shapes
typedef struct r3Contact
{
	// index of simulation set stored in r3World
	// R3_NULL_INDEX when slot is free
	int setIndex;

	// index into the constraint graph color array
	// R3_NULL_INDEX for non-touching or sleeping contacts
	// R3_NULL_INDEX when slot is free
	int colorIndex;

	// contact index within set or graph color
	// R3_NULL_INDEX when slot is free
	int localIndex;

	r3ContactEdge edges[2];
	int shapeIdA;
	int shapeIdB;
	int childIndex;

	// A contact only belongs to an island if touching, otherwise R3_NULL_INDEX.
	int islandId;

	// Index into the island's contacts array for O(1) swap-removal.
	// R3_NULL_INDEX when not in an island.
	int islandIndex;

	// Back index into r3World::contacts
	int contactId;

	// Encoded body sim indices to avoid a cache miss accessing the body in the narrow phase.
	int encodedBodySimA;
	int encodedBodySimB;

	// r3ContactFlags
	uint32_t flags;

	// todo embed single manifold with ability to allocate overfloat, use union.
	r3Manifold* manifolds;
	int manifoldCount;

	// Cache for contact recycling.
	r3Quat cachedRotationA;
	r3Quat cachedRotationB;
	r3Transform cachedRelativePose;

	// Mixed friction and restitution
	float friction;

	// Usage determined by r3_simMeshContact in simFlags
	union
	{
		r3ConvexContact convexContact;
		r3MeshContact meshContact;
	};

	float restitution;
	float rollingResistance;
	r3Vec3 tangentVelocity;

	// This is monotonically advanced when a contact is allocated in this slot
	// Used to check for invalid r3ContactId
	uint32_t generation;
} r3Contact;

static inline bool r3UsesClassicalContact( const r3Contact* contact, r3RelativityMode mode,
										   r3RelativityFallbackPolicy policy )
{
	return mode == r3_relativityOff || ( policy == r3_relativityFallbackCompatibility &&
										 ( contact->flags & r3_simClassicalResponse ) != 0 );
}

typedef struct r3ContactSpec
{
	int contactId;

	// Start of the global manifold constraint array
	int manifoldStart;
	uint16_t manifoldCount;
} r3ContactSpec;

r3DeclareArray( r3ContactSpec );

void r3InitializeContactRegisters( void );

void r3CreateContact( r3World* world, r3Shape* shapeA, r3Shape* shapeB, int childIndex );
void r3DestroyContact( r3World* world, r3Contact* contact, bool wakeBodies );

bool r3UpdateContact( r3World* world, int workerIndex, r3Contact* contact, r3Shape* shapeA, r3Vec3 localCenterA, r3WorldTransform xfA,
					  r3Shape* shapeB, r3Vec3 localCenterB, r3WorldTransform xfB, bool isFast, r3Arena arena );

bool r3ComputeMeshManifolds( r3World* world, int workerIndex, r3Contact* contact, const r3Shape* shapeA,
							 const uint16_t* materialMap, r3WorldTransform xfA, const r3Shape* shapeB, r3WorldTransform xfB,
							 bool isFast, r3Arena arena );
