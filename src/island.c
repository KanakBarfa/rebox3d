// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "island.h"

#include "body.h"
#include "contact.h"
#include "core.h"
#include "id_pool.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include <stddef.h>

r3Island* r3CreateIsland( r3World* world, int setIndex )
{
	R3_ASSERT( setIndex == r3_awakeSet || setIndex >= r3_firstSleepingSet );

	int islandId = r3AllocId( &world->islandIdPool );

	if ( islandId == world->islands.count )
	{
		r3Island emptyIsland = { 0 };
		r3Array_Push( world->islands, emptyIsland );
	}
	else
	{
		R3_ASSERT( world->islands.data[islandId].setIndex == R3_NULL_INDEX );
	}

	r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );

	r3Island* island = r3Array_Get( world->islands, islandId );
	island->setIndex = setIndex;
	island->localIndex = set->islandSims.count;
	island->islandId = islandId;
	r3Array_Create( island->bodies );
	r3Array_Create( island->contacts );
	r3Array_Create( island->joints );
	island->constraintRemoveCount = 0;

	r3IslandSim* islandSim = r3Array_Emplace( set->islandSims );
	islandSim->islandId = islandId;

	return island;
}

void r3DestroyIsland( r3World* world, int islandId )
{
	if ( world->splitIslandId == islandId )
	{
		world->splitIslandId = R3_NULL_INDEX;
	}

	// assume island is empty
	r3Island* island = r3Array_Get( world->islands, islandId );
	r3SolverSet* set = r3Array_Get( world->solverSets, island->setIndex );
	{
		int localIndex = island->localIndex;
		int lastIndex = set->islandSims.count - 1;
		R3_ASSERT( 0 <= localIndex && localIndex <= lastIndex );
		int moveIslandId = set->islandSims.data[lastIndex].islandId;
		set->islandSims.data[localIndex] = set->islandSims.data[lastIndex];
		world->islands.data[moveIslandId].localIndex = localIndex;
		set->islandSims.count -= 1;
	}

	// Free island and id (preserve island generation)
	r3Array_Destroy( island->bodies );
	r3Array_Destroy( island->contacts );
	r3Array_Destroy( island->joints );
	island->constraintRemoveCount = 0;
	island->localIndex = R3_NULL_INDEX;
	island->islandId = R3_NULL_INDEX;
	island->setIndex = R3_NULL_INDEX;

	r3FreeId( &world->islandIdPool, islandId );
}

static int r3MergeIslands( r3World* world, int islandIdA, int islandIdB )
{
	if ( islandIdA == islandIdB )
	{
		return islandIdA;
	}

	if ( islandIdA == R3_NULL_INDEX )
	{
		R3_ASSERT( islandIdB != R3_NULL_INDEX );
		return islandIdB;
	}

	if ( islandIdB == R3_NULL_INDEX )
	{
		R3_ASSERT( islandIdA != R3_NULL_INDEX );
		return islandIdA;
	}

	r3Island* smallIsland;
	r3Island* bigIsland;
	{
		r3Island* islandA = r3Array_Get( world->islands, islandIdA );
		r3Island* islandB = r3Array_Get( world->islands, islandIdB );

		// Keep the biggest island to reduce cache misses
		if ( islandA->bodies.count >= islandB->bodies.count )
		{
			bigIsland = islandA;
			smallIsland = islandB;
		}
		else
		{
			bigIsland = islandB;
			smallIsland = islandA;
		}
	}

	int bigIslandId = bigIsland->islandId;
	r3Array_Reserve( bigIsland->bodies, bigIsland->bodies.count + smallIsland->bodies.count );

	// Move bodies from smaller island to larger island
	for ( int i = 0; i < smallIsland->bodies.count; ++i )
	{
		int bodyId = smallIsland->bodies.data[i];
		r3Body* body = r3Array_Get( world->bodies, bodyId );
		R3_VALIDATE( body->islandId == smallIsland->islandId );
		body->islandId = bigIslandId;
		body->islandIndex = bigIsland->bodies.count;
		r3Array_Push( bigIsland->bodies, bodyId );
	}

	// Migrate contacts from smaller island to larger island
	if ( smallIsland->contacts.count > 0 )
	{
		r3Array_Reserve( bigIsland->contacts, bigIsland->contacts.count + smallIsland->contacts.count );

		for ( int i = 0; i < smallIsland->contacts.count; ++i )
		{
			r3ContactLink* link = smallIsland->contacts.data + i;
			r3Contact* contact = r3Array_Get( world->contacts, link->contactId );
			contact->islandId = bigIslandId;
			contact->islandIndex = bigIsland->contacts.count;
			r3Array_Push( bigIsland->contacts, *link );
		}
	}

	// Migrate joints from smaller island to larger island
	if ( smallIsland->joints.count > 0 )
	{
		r3Array_Reserve( bigIsland->joints, bigIsland->joints.count + smallIsland->joints.count );

		for ( int i = 0; i < smallIsland->joints.count; ++i )
		{
			r3JointLink* link = smallIsland->joints.data + i;
			r3Joint* joint = r3Array_Get( world->joints, link->jointId );
			joint->islandId = bigIslandId;
			joint->islandIndex = bigIsland->joints.count;
			r3Array_Push( bigIsland->joints, *link );
		}
	}

	// Track removed constraints
	bigIsland->constraintRemoveCount += smallIsland->constraintRemoveCount;

	r3DestroyIsland( world, smallIsland->islandId );

	r3ValidateIsland( world, bigIslandId );

	return bigIslandId;
}

static void r3AddContactToIsland( r3World* world, int islandId, r3Contact* contact )
{
	R3_ASSERT( contact->islandId == R3_NULL_INDEX );
	R3_ASSERT( contact->islandIndex == R3_NULL_INDEX );

	r3Island* island = r3Array_Get( world->islands, islandId );

	contact->islandId = islandId;
	contact->islandIndex = island->contacts.count;

	r3ContactLink link;
	link.contactId = contact->contactId;
	link.bodyIdA = contact->edges[0].bodyId;
	link.bodyIdB = contact->edges[1].bodyId;
	r3Array_Push( island->contacts, link );

	r3ValidateIsland( world, islandId );
}

// Link a contact into an island.
void r3LinkContact( r3World* world, r3Contact* contact )
{
	R3_ASSERT( ( contact->flags & r3_contactTouchingFlag ) != 0 );

	int bodyIdA = contact->edges[0].bodyId;
	int bodyIdB = contact->edges[1].bodyId;

	r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );

	R3_ASSERT( bodyA->setIndex != r3_disabledSet && bodyB->setIndex != r3_disabledSet );
	R3_ASSERT( bodyA->setIndex != r3_staticSet || bodyB->setIndex != r3_staticSet );

	// Wake bodyB if bodyA is awake and bodyB is sleeping
	if ( bodyA->setIndex == r3_awakeSet && bodyB->setIndex >= r3_firstSleepingSet )
	{
		r3WakeSolverSet( world, bodyB->setIndex );
	}

	// Wake bodyA if bodyB is awake and bodyA is sleeping
	if ( bodyB->setIndex == r3_awakeSet && bodyA->setIndex >= r3_firstSleepingSet )
	{
		r3WakeSolverSet( world, bodyA->setIndex );
	}

	int islandIdA = bodyA->islandId;
	int islandIdB = bodyB->islandId;

	// Static bodies have null island indices.
	R3_ASSERT( bodyA->setIndex != r3_staticSet || islandIdA == R3_NULL_INDEX );
	R3_ASSERT( bodyB->setIndex != r3_staticSet || islandIdB == R3_NULL_INDEX );
	R3_ASSERT( islandIdA != R3_NULL_INDEX || islandIdB != R3_NULL_INDEX );

	// Merge islands. This will destroy one of the islands.
	int finalIslandId = r3MergeIslands( world, islandIdA, islandIdB );

	// Add contact to the island that survived
	r3AddContactToIsland( world, finalIslandId, contact );
}

// This is called when a contact no longer has contact points or when a contact is destroyed.
void r3UnlinkContact( r3World* world, r3Contact* contact )
{
	R3_ASSERT( contact->islandId != R3_NULL_INDEX );

	// remove from island
	int islandId = contact->islandId;
	r3Island* island = r3Array_Get( world->islands, islandId );

	int removeIndex = contact->islandIndex;
	R3_ASSERT( 0 <= removeIndex && removeIndex < island->contacts.count );
	R3_ASSERT( island->contacts.data[removeIndex].contactId == contact->contactId );

	int movedIndex = r3Array_RemoveSwap( island->contacts, removeIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fix islandIndex on the contact that was swapped into removeIndex
		r3ContactLink* movedLink = island->contacts.data + removeIndex;
		r3Contact* movedContact = r3Array_Get( world->contacts, movedLink->contactId );
		R3_ASSERT( movedContact->islandIndex == movedIndex );
		movedContact->islandIndex = removeIndex;
	}

	contact->islandId = R3_NULL_INDEX;
	contact->islandIndex = R3_NULL_INDEX;
	island->constraintRemoveCount += 1;

	r3ValidateIsland( world, islandId );
}

static void r3AddJointToIsland( r3World* world, int islandId, r3Joint* joint )
{
	R3_ASSERT( joint->islandId == R3_NULL_INDEX );
	R3_ASSERT( joint->islandIndex == R3_NULL_INDEX );

	r3Island* island = r3Array_Get( world->islands, islandId );

	joint->islandId = islandId;
	joint->islandIndex = island->joints.count;

	r3JointLink link;
	link.jointId = joint->jointId;
	link.bodyIdA = joint->edges[0].bodyId;
	link.bodyIdB = joint->edges[1].bodyId;
	r3Array_Push( island->joints, link );

	r3ValidateIsland( world, islandId );
}

void r3LinkJoint( r3World* world, r3Joint* joint )
{
	r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
	r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );

	R3_ASSERT( bodyA->type == r3_dynamicBody || bodyB->type == r3_dynamicBody );

	if ( bodyA->setIndex == r3_awakeSet && bodyB->setIndex >= r3_firstSleepingSet )
	{
		r3WakeSolverSet( world, bodyB->setIndex );
	}
	else if ( bodyB->setIndex == r3_awakeSet && bodyA->setIndex >= r3_firstSleepingSet )
	{
		r3WakeSolverSet( world, bodyA->setIndex );
	}

	int islandIdA = bodyA->islandId;
	int islandIdB = bodyB->islandId;

	R3_ASSERT( islandIdA != R3_NULL_INDEX || islandIdB != R3_NULL_INDEX );

	// Merge islands. This will destroy one of the islands.
	int finalIslandId = r3MergeIslands( world, islandIdA, islandIdB );

	// Add joint the island that survived
	r3AddJointToIsland( world, finalIslandId, joint );
}

void r3UnlinkJoint( r3World* world, r3Joint* joint )
{
	if ( joint->islandId == R3_NULL_INDEX )
	{
		return;
	}

	// remove from island
	int islandId = joint->islandId;
	r3Island* island = r3Array_Get( world->islands, islandId );

	int removeIndex = joint->islandIndex;
	R3_ASSERT( 0 <= removeIndex && removeIndex < island->joints.count );
	R3_ASSERT( island->joints.data[removeIndex].jointId == joint->jointId );

	int movedIndex = r3Array_RemoveSwap( island->joints, removeIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fix islandIndex on the joint that was swapped into removeIndex
		r3JointLink* movedLink = island->joints.data + removeIndex;
		r3Joint* movedJoint = r3Array_Get( world->joints, movedLink->jointId );
		R3_ASSERT( movedJoint->islandIndex == movedIndex );
		movedJoint->islandIndex = removeIndex;
	}

	joint->islandId = R3_NULL_INDEX;
	joint->islandIndex = R3_NULL_INDEX;
	island->constraintRemoveCount += 1;

	r3ValidateIsland( world, islandId );
}

// Find parent of a node. Use path halving to speed up further queries.
static inline int r3IslandFindParent( int* parents, int node )
{
	// Walk the chain of parents to find the node that is its own parent (the root)
	while ( parents[node] != node )
	{
		int grandParent = parents[parents[node]];
		parents[node] = grandParent;
		node = grandParent;
	}

	return node;
}

// Connect the components containing node1 and node2.
// Uses rank to keep tree balanced. Tracks per-component contact and joint counts.
static inline void r3IslandUnion( int* parents, int* ranks, int node1, int node2, int* contactCounts, int* jointCounts )
{
	int root1 = r3IslandFindParent( parents, node1 );
	int root2 = r3IslandFindParent( parents, node2 );
	if ( root1 != root2 )
	{
		if ( ranks[root1] < ranks[root2] )
		{
			parents[root1] = root2;
			contactCounts[root2] += contactCounts[root1];
			jointCounts[root2] += jointCounts[root1];
		}
		else if ( ranks[root1] > ranks[root2] )
		{
			parents[root2] = root1;
			contactCounts[root1] += contactCounts[root2];
			jointCounts[root1] += jointCounts[root2];
		}
		else
		{
			parents[root2] = root1;
			ranks[root1] += 1;
			contactCounts[root1] += contactCounts[root2];
			jointCounts[root1] += jointCounts[root2];
		}
	}
}

// This uses union-find.
// https://en.wikipedia.org/wiki/Disjoint-set_data_structure
void r3SplitIsland( r3World* world, int baseId )
{
	r3Island* baseIsland = r3Array_Get( world->islands, baseId );
	R3_ASSERT( baseIsland->constraintRemoveCount > 0 );
	R3_ASSERT( baseIsland->setIndex == r3_awakeSet );

	r3ValidateIsland( world, baseId );

	// Cache base island fields before r3CreateIsland, which may reallocate
	// world->islands and invalidate the baseIsland pointer.
	int baseBodyCount = baseIsland->bodies.count;
	int* baseBodyIds = baseIsland->bodies.data;
	int baseBodyCapacity = baseIsland->bodies.capacity;

	int baseContactCount = baseIsland->contacts.count;
	r3ContactLink* baseContacts = baseIsland->contacts.data;
	int baseContactCapacity = baseIsland->contacts.capacity;

	int baseJointCount = baseIsland->joints.count;
	r3JointLink* baseJoints = baseIsland->joints.data;
	int baseJointCapacity = baseIsland->joints.capacity;

	r3Stack* alloc = &world->stack;

	// No lock is needed because I ensure the allocator is not used while this task is active.
	// Allocate contactCounts and jointCounts before ranks so ranks can be freed first (LIFO arena).
	int* parents = r3StackAlloc( alloc, baseBodyCount * sizeof( int ), "parents" );
	int* contactCounts = r3StackAlloc( alloc, baseBodyCount * sizeof( int ), "contact counts" );
	int* jointCounts = r3StackAlloc( alloc, baseBodyCount * sizeof( int ), "joint counts" );
	int* ranks = r3StackAlloc( alloc, baseBodyCount * sizeof( int ), "ranks" );
	for ( int i = 0; i < baseBodyCount; ++i )
	{
		parents[i] = i;
		ranks[i] = 0;
		contactCounts[i] = 0;
		jointCounts[i] = 0;
	}

	r3Body* bodies = world->bodies.data;

	// Union over contacts, tracking per-component contact counts
	for ( int i = 0; i < baseContactCount; ++i )
	{
		int bodyIdA = baseContacts[i].bodyIdA;
		int bodyIdB = baseContacts[i].bodyIdB;
		R3_VALIDATE( 0 <= bodyIdA && bodyIdA < world->bodies.count );
		R3_VALIDATE( 0 <= bodyIdB && bodyIdB < world->bodies.count );
		r3Body* bodyA = bodies + bodyIdA;
		r3Body* bodyB = bodies + bodyIdB;
		int islandIndexA = bodyA->islandIndex;
		int islandIndexB = bodyB->islandIndex;

		// Only connect non-static bodies
		if ( islandIndexA != R3_NULL_INDEX && islandIndexB != R3_NULL_INDEX )
		{
			R3_VALIDATE( 0 <= islandIndexA && islandIndexA < baseBodyCount );
			R3_VALIDATE( 0 <= islandIndexB && islandIndexB < baseBodyCount );
			r3IslandUnion( parents, ranks, islandIndexA, islandIndexB, contactCounts, jointCounts );
			int root = r3IslandFindParent( parents, islandIndexA );
			contactCounts[root] += 1;
		}
		else
		{
			int islandIndex = islandIndexA != R3_NULL_INDEX ? islandIndexA : islandIndexB;
			int root = r3IslandFindParent( parents, islandIndex );
			contactCounts[root] += 1;
		}
	}

	// Union over joints, tracking per-component joint counts
	for ( int i = 0; i < baseJointCount; ++i )
	{
		int bodyIdA = baseJoints[i].bodyIdA;
		int bodyIdB = baseJoints[i].bodyIdB;
		R3_VALIDATE( 0 <= bodyIdA && bodyIdA < world->bodies.count );
		R3_VALIDATE( 0 <= bodyIdB && bodyIdB < world->bodies.count );
		r3Body* bodyA = bodies + bodyIdA;
		r3Body* bodyB = bodies + bodyIdB;
		int islandIndexA = bodyA->islandIndex;
		int islandIndexB = bodyB->islandIndex;

		// Only connect non-static bodies
		if ( islandIndexA != R3_NULL_INDEX && islandIndexB != R3_NULL_INDEX )
		{
			R3_VALIDATE( 0 <= islandIndexA && islandIndexA < baseBodyCount );
			R3_VALIDATE( 0 <= islandIndexB && islandIndexB < baseBodyCount );
			r3IslandUnion( parents, ranks, islandIndexA, islandIndexB, contactCounts, jointCounts );
			int root = r3IslandFindParent( parents, islandIndexA );
			jointCounts[root] += 1;
		}
		else
		{
			int islandIndex = islandIndexA != R3_NULL_INDEX ? islandIndexA : islandIndexB;
			int root = r3IslandFindParent( parents, islandIndex );
			jointCounts[root] += 1;
		}
	}

	// Done with ranks
	r3StackFree( alloc, ranks );
	ranks = NULL;

	// Flatten all parent indices and count connected components.
	int componentCount = 0;
	for ( int i = 0; i < baseBodyCount; ++i )
	{
		parents[i] = r3IslandFindParent( parents, i );
		if ( parents[i] == i )
		{
			componentCount += 1;
		}
	}

	// Island is still fully connected, no split needed.
	if ( componentCount == 1 )
	{
		baseIsland->constraintRemoveCount = 0;
		r3StackFree( alloc, jointCounts );
		r3StackFree( alloc, contactCounts );
		r3StackFree( alloc, parents );
		return;
	}

	// Detach body/contact/joint arrays from base island so r3DestroyIsland won't free them
	baseIsland->bodies.data = NULL;
	baseIsland->bodies.count = 0;
	baseIsland->bodies.capacity = 0;

	baseIsland->contacts.data = NULL;
	baseIsland->contacts.count = 0;
	baseIsland->contacts.capacity = 0;

	baseIsland->joints.data = NULL;
	baseIsland->joints.count = 0;
	baseIsland->joints.capacity = 0;

	// Null so code below doesn't accidentally use this.
	baseIsland = NULL;

	// Map from body index to new island index. Only set for root bodies.
	int* rootMap = r3StackAlloc( alloc, baseBodyCount * sizeof( int ), "root map" );
	for ( int i = 0; i < baseBodyCount; ++i )
	{
		rootMap[i] = R3_NULL_INDEX;
	}

	int* componentBodyCounts = r3StackAlloc( alloc, componentCount * sizeof( int ), "component body counts" );
	int* componentContactCounts = r3StackAlloc( alloc, componentCount * sizeof( int ), "component contact counts" );
	int* componentJointCounts = r3StackAlloc( alloc, componentCount * sizeof( int ), "component joint counts" );
	int islandCount = 0;

	// Find the root body for each body and create islands as needed.
	// Extract per-component counts from the root nodes' accumulated counts.
	for ( int i = 0; i < baseBodyCount; ++i )
	{
		int rootIndex = parents[i];
		if ( rootMap[rootIndex] == R3_NULL_INDEX )
		{
			rootMap[rootIndex] = islandCount;
			componentBodyCounts[islandCount] = 0;
			componentContactCounts[islandCount] = contactCounts[rootIndex];
			componentJointCounts[islandCount] = jointCounts[rootIndex];
			islandCount += 1;
		}

		componentBodyCounts[rootMap[rootIndex]] += 1;
	}

	R3_ASSERT( islandCount == componentCount );

	// Map from new island index to island id
	int* islandIds = r3StackAlloc( alloc, islandCount * sizeof( int ), "island ids" );

	// Create new islands and reserve body/contact/joint arrays
	for ( int i = 0; i < islandCount; ++i )
	{
		// WARNING: this invalidates baseIsland pointer
		r3Island* newIsland = r3CreateIsland( world, r3_awakeSet );
		islandIds[i] = newIsland->islandId;

		// Reserve arrays to avoid wasteful growth and memcpy.
		r3Array_Reserve( newIsland->bodies, componentBodyCounts[i] );
		r3Array_Reserve( newIsland->contacts, componentContactCounts[i] );
		r3Array_Reserve( newIsland->joints, componentJointCounts[i] );
	}

	// Assign bodies to new islands
	for ( int i = 0; i < baseBodyCount; ++i )
	{
		int bodyId = baseBodyIds[i];
		int root = r3IslandFindParent( parents, i );
		int newIslandId = islandIds[rootMap[root]];

		r3Body* body = r3Array_Get( world->bodies, bodyId );
		r3Island* newIsland = r3Array_Get( world->islands, newIslandId );

		body->islandId = newIslandId;
		body->islandIndex = newIsland->bodies.count;

		// Ensure the array has the correct capacity
		R3_VALIDATE( newIsland->bodies.count < newIsland->bodies.capacity );
		r3Array_Push( newIsland->bodies, bodyId );
	}

	// Assign contacts to the island of their bodies
	for ( int i = 0; i < baseContactCount; ++i )
	{
		r3ContactLink* link = baseContacts + i;
		r3Contact* contact = r3Array_Get( world->contacts, link->contactId );

		// Static bodies don't have an island id.
		r3Body* bodyA = r3Array_Get( world->bodies, link->bodyIdA );
		r3Body* bodyB = r3Array_Get( world->bodies, link->bodyIdB );
		int targetIslandId = bodyA->islandId != R3_NULL_INDEX ? bodyA->islandId : bodyB->islandId;

		r3Island* targetIsland = r3Array_Get( world->islands, targetIslandId );
		contact->islandId = targetIslandId;
		contact->islandIndex = targetIsland->contacts.count;

		// Ensure the array has the correct capacity
		R3_VALIDATE( targetIsland->contacts.count < targetIsland->contacts.capacity );
		r3Array_Push( targetIsland->contacts, *link );
	}

	// Assign joints to the island of their bodies
	for ( int i = 0; i < baseJointCount; ++i )
	{
		r3JointLink* link = baseJoints + i;
		r3Joint* joint = r3Array_Get( world->joints, link->jointId );

		// Static bodies don't have an island id.
		r3Body* bodyA = r3Array_Get( world->bodies, link->bodyIdA );
		r3Body* bodyB = r3Array_Get( world->bodies, link->bodyIdB );
		int targetIslandId = bodyA->islandId != R3_NULL_INDEX ? bodyA->islandId : bodyB->islandId;

		r3Island* targetIsland = r3Array_Get( world->islands, targetIslandId );
		joint->islandId = targetIslandId;
		joint->islandIndex = targetIsland->joints.count;

		// Ensure the array has the correct capacity
		R3_VALIDATE( targetIsland->joints.count < targetIsland->joints.capacity );
		r3Array_Push( targetIsland->joints, *link );
	}

	// Destroy the base island
	r3DestroyIsland( world, baseId );

	// Free the detached arrays manually
	r3Free( baseBodyIds, baseBodyCapacity * sizeof( int ) );
	r3Free( baseContacts, baseContactCapacity * sizeof( r3ContactLink ) );
	r3Free( baseJoints, baseJointCapacity * sizeof( r3JointLink ) );

	// Free arena items in LIFO order
	r3StackFree( alloc, islandIds );
	r3StackFree( alloc, componentJointCounts );
	r3StackFree( alloc, componentContactCounts );
	r3StackFree( alloc, componentBodyCounts );
	r3StackFree( alloc, rootMap );
	r3StackFree( alloc, jointCounts );
	r3StackFree( alloc, contactCounts );
	r3StackFree( alloc, parents );
}

// Split an island because some contacts and/or joints have been removed.
// This is called during the constraint solve while islands are not being touched. This uses union find and
// touches a lot of memory, so it can be slow.
// Note: contacts/joints connected to static bodies must belong to an island but don't affect island connectivity
// Note: static bodies are never in an island
// Note: this task interacts with some allocators without locks under the assumption that no other tasks
// are interacting with these data structures.
void r3SplitIslandTask( void* context )
{
	r3TracyCZoneNC( split, "Split Island", r3_colorOlive, true );

	uint64_t ticks = r3GetTicks();
	r3World* world = context;
	float previousScale = r3SetLengthUnitsOverride( world->replayLengthScale );

	R3_ASSERT( world->splitIslandId != R3_NULL_INDEX );

	r3SplitIsland( world, world->splitIslandId );

	world->splitIslandId = R3_NULL_INDEX;
	world->profile.splitIslands += r3GetMilliseconds( ticks );
	r3SetLengthUnitsOverride( previousScale );
	r3TracyCZoneEnd( split );
}

#if R3_ENABLE_VALIDATION
void r3ValidateIsland( r3World* world, int islandId )
{
	if ( islandId == R3_NULL_INDEX )
	{
		return;
	}

	r3Island* island = r3Array_Get( world->islands, islandId );
	R3_ASSERT( island->islandId == islandId );
	R3_ASSERT( island->setIndex != R3_NULL_INDEX );

	{
		R3_ASSERT( island->bodies.count > 0 );
		R3_ASSERT( island->bodies.count <= r3GetIdCount( &world->bodyIdPool ) );

		for ( int i = 0; i < island->bodies.count; ++i )
		{
			r3Body* body = r3Array_Get( world->bodies, island->bodies.data[i] );
			R3_ASSERT( body->islandId == islandId );
			R3_ASSERT( body->islandIndex == i );
			R3_ASSERT( body->setIndex == island->setIndex );
		}
	}

	if ( island->contacts.count > 0 )
	{
		R3_ASSERT( island->contacts.count <= r3GetIdCount( &world->contactIdPool ) );

		for ( int i = 0; i < island->contacts.count; ++i )
		{
			r3ContactLink* link = island->contacts.data + i;
			r3Contact* contact = r3Array_Get( world->contacts, link->contactId );
			R3_ASSERT( contact->setIndex == island->setIndex );
			R3_ASSERT( contact->islandId == islandId );
			R3_ASSERT( contact->islandIndex == i );
		}
	}

	if ( island->joints.count > 0 )
	{
		R3_ASSERT( island->joints.count <= r3GetIdCount( &world->jointIdPool ) );

		for ( int i = 0; i < island->joints.count; ++i )
		{
			r3JointLink* link = island->joints.data + i;
			r3Joint* joint = r3Array_Get( world->joints, link->jointId );
			R3_ASSERT( joint->setIndex == island->setIndex );
			R3_ASSERT( joint->islandId == islandId );
			R3_ASSERT( joint->islandIndex == i );
		}
	}
}

#else

void r3ValidateIsland( r3World* world, int islandId )
{
	R3_UNUSED( world );
	R3_UNUSED( islandId );
}
#endif
