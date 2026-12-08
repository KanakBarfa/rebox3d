// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "solver_set.h"

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"

#include <string.h>

void r3DestroySolverSet( r3World* world, int setIndex )
{
	r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );

	r3Array_Destroy( set->bodySims );
	r3Array_Destroy( set->bodyStates );
	r3Array_Destroy( set->contactIndices );
	r3Array_Destroy( set->jointSims );
	r3Array_Destroy( set->islandSims );

	r3FreeId( &world->solverSetIdPool, setIndex );
	*set = (r3SolverSet){ 0 };
	set->setIndex = R3_NULL_INDEX;
}

// Wake a solver set. Does not merge islands.
// Contacts can be in several places:
// 1. non-touching contacts in the disabled set
// 2. non-touching contacts already in the awake set
// 3. touching contacts in the sleeping set
// This handles contact types 1 and 3. Type 2 doesn't need any action.
void r3WakeSolverSet( r3World* world, int setIndex )
{
	R3_ASSERT( setIndex >= r3_firstSleepingSet );
	r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );
	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	r3SolverSet* disabledSet = r3Array_Get( world->solverSets, r3_disabledSet );

	r3Body* bodies = world->bodies.data;

	int bodyCount = set->bodySims.count;
	for ( int i = 0; i < bodyCount; ++i )
	{
		r3BodySim* simSrc = set->bodySims.data + i;

		r3Body* body = bodies + simSrc->bodyId;
		R3_ASSERT( body->setIndex == setIndex );
		body->setIndex = r3_awakeSet;
		body->localIndex = awakeSet->bodySims.count;

		// Reset sleep timer
		body->sleepTime = 0.0f;

		r3BodySim* simDst = r3Array_Emplace( awakeSet->bodySims );
		memcpy( simDst, simSrc, sizeof( r3BodySim ) );

		r3BodyState* state = r3Array_Emplace( awakeSet->bodyStates );
		*state = r3_identityBodyState;
		state->flags = body->flags;

		// Move non-touching contacts from disabled set to awake set.
		int encodedBodySimIndex = body->localIndex;
		int contactKey = body->headContactKey;
		while ( contactKey != R3_NULL_INDEX )
		{
			int edgeIndex = contactKey & 1;
			int contactId = contactKey >> 1;

			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			contactKey = contact->edges[edgeIndex].nextKey;

			if ( contact->setIndex != r3_disabledSet )
			{
				R3_ASSERT( contact->setIndex == r3_awakeSet || contact->setIndex == setIndex );

				// If this contact is awake but not touching I need to fixup the body sim index here.
				if ( contact->setIndex == r3_awakeSet )
				{
					R3_ASSERT( contact->colorIndex == R3_NULL_INDEX );
					if ( edgeIndex == 0 )
					{
						contact->encodedBodySimA = encodedBodySimIndex;
					}
					else
					{
						contact->encodedBodySimB = encodedBodySimIndex;
					}
				}

				continue;
			}

			int localIndex = contact->localIndex;

			R3_ASSERT( 0 <= localIndex && localIndex < disabledSet->contactIndices.count );
			R3_ASSERT( disabledSet->contactIndices.data[localIndex] == contactId );

			R3_ASSERT( ( contact->flags & r3_contactTouchingFlag ) == 0 && contact->manifoldCount == 0 );

			contact->setIndex = r3_awakeSet;
			contact->localIndex = awakeSet->contactIndices.count;
			r3Array_Push( awakeSet->contactIndices, contactId );

			if ( edgeIndex == 0 )
			{
				contact->encodedBodySimA = encodedBodySimIndex;
			}
			else
			{
				contact->encodedBodySimB = encodedBodySimIndex;
			}

			int movedLocalIndex = r3Array_RemoveSwap( disabledSet->contactIndices, localIndex );
			if ( movedLocalIndex != R3_NULL_INDEX )
			{
				// fix moved element
				int movedContactIndex = disabledSet->contactIndices.data[localIndex];
				r3Contact* movedContact = r3Array_Get( world->contacts, movedContactIndex );
				R3_ASSERT( movedContact->localIndex == movedLocalIndex );
				movedContact->localIndex = localIndex;
			}
		}
	}

	// Transfer touching contacts from sleeping set to constraint graph.
	{
		int contactCount = set->contactIndices.count;
		for ( int i = 0; i < contactCount; ++i )
		{
			int contactIndex = set->contactIndices.data[i];
			r3Contact* contact = r3Array_Get( world->contacts, contactIndex );
			R3_ASSERT( contact->flags & r3_contactTouchingFlag );
			R3_ASSERT( contact->flags & r3_simTouchingFlag );
			R3_ASSERT( contact->setIndex == setIndex );
			r3AddContactToGraph( world, contact );
			contact->setIndex = r3_awakeSet;
		}
	}

	// transfer joints from sleeping set to awake set
	{
		int jointCount = set->jointSims.count;
		for ( int i = 0; i < jointCount; ++i )
		{
			r3JointSim* jointSim = set->jointSims.data + i;
			r3Joint* joint = r3Array_Get( world->joints, jointSim->jointId );
			R3_ASSERT( joint->setIndex == setIndex );
			r3AddJointToGraph( world, jointSim, joint );
			joint->setIndex = r3_awakeSet;
		}
	}

	// transfer island from sleeping set to awake set
	// Usually a sleeping set has only one island, but it is possible
	// that joints are created between sleeping islands and they
	// are moved to the same sleeping set.
	{
		int islandCount = set->islandSims.count;
		for ( int i = 0; i < islandCount; ++i )
		{
			r3IslandSim* islandSrc = set->islandSims.data + i;
			r3Island* island = r3Array_Get( world->islands, islandSrc->islandId );
			island->setIndex = r3_awakeSet;
			island->localIndex = awakeSet->islandSims.count;
			r3IslandSim* islandDst = r3Array_Emplace( awakeSet->islandSims );
			memcpy( islandDst, islandSrc, sizeof( r3IslandSim ) );
		}
	}

	// destroy the sleeping set
	r3DestroySolverSet( world, setIndex );
}

void r3TrySleepIsland( r3World* world, int islandId )
{
	r3Island* island = r3Array_Get( world->islands, islandId );
	R3_ASSERT( island->setIndex == r3_awakeSet );

	// Cannot put an island to sleep while it has a pending split and more than one body.
	if ( island->constraintRemoveCount > 0 && island->bodies.count > 1 )
	{
		return;
	}

	// island is sleeping
	// - create new sleeping solver set
	// - move island to sleeping solver set
	// - identify non-touching contacts that should move to sleeping solver set or disabled set
	// - remove old island
	// - fix island
	int sleepSetId = r3AllocId( &world->solverSetIdPool );
	if ( sleepSetId == world->solverSets.count )
	{
		r3SolverSet set = { 0 };
		set.setIndex = R3_NULL_INDEX;
		r3Array_Push( world->solverSets, set );
	}

	r3SolverSet* sleepSet = r3Array_Get( world->solverSets, sleepSetId );
	*sleepSet = (r3SolverSet){ 0 };

	// grab awake set after creating the sleep set because the solver set array may have been resized
	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	r3SolverSet* disabledSet = r3Array_Get( world->solverSets, r3_disabledSet );
	R3_ASSERT( 0 <= island->localIndex && island->localIndex < awakeSet->islandSims.count );

	sleepSet->setIndex = sleepSetId;
	r3Array_Reserve( sleepSet->bodySims, island->bodies.count );
	r3Array_Reserve( sleepSet->contactIndices, island->contacts.count );
	r3Array_Reserve( sleepSet->jointSims, island->joints.count );

	// move awake bodies to sleeping set
	// this shuffles around bodies in the awake set
	{
		for ( int i = 0; i < island->bodies.count; ++i )
		{
			int bodyId = island->bodies.data[i];
			r3Body* body = r3Array_Get( world->bodies, bodyId );
			R3_ASSERT( body->setIndex == r3_awakeSet );
			R3_ASSERT( body->islandId == islandId );
			R3_ASSERT( body->islandIndex == i );

			// Update the body move event to indicate this body fell asleep
			// It could happen the body is forced asleep before it ever moves.
			if ( body->bodyMoveIndex != R3_NULL_INDEX )
			{
				r3BodyMoveEvent* moveEvent = r3Array_Get( world->bodyMoveEvents, body->bodyMoveIndex );
				R3_ASSERT( moveEvent->bodyId.index1 - 1 == bodyId );
				R3_ASSERT( moveEvent->bodyId.generation == body->generation );
				moveEvent->fellAsleep = true;
				body->bodyMoveIndex = R3_NULL_INDEX;
			}

			int awakeBodyIndex = body->localIndex;
			r3BodySim* awakeSim = r3Array_Get( awakeSet->bodySims, awakeBodyIndex );

			// move body sim to sleep set
			int sleepBodyIndex = sleepSet->bodySims.count;
			r3BodySim* sleepBodySim = r3Array_Emplace( sleepSet->bodySims );
			memcpy( sleepBodySim, awakeSim, sizeof( r3BodySim ) );
			if ( world->relativityMode == r3_relativitySpecial )
			{
				sleepBodySim->momentum =
					(r3Vec4d){ 0.0, 0.0, 0.0,
							   r3BodyMomentumMass( body, sleepBodySim, world->speedOfLight ) *
								   world->speedOfLight };
			}

			int movedIndex = r3Array_RemoveSwap( awakeSet->bodySims, awakeBodyIndex );
			if ( movedIndex != R3_NULL_INDEX )
			{
				// fix local index on moved element
				r3BodySim* movedSim = awakeSet->bodySims.data + awakeBodyIndex;
				int movedId = movedSim->bodyId;
				r3Body* movedBody = r3Array_Get( world->bodies, movedId );
				R3_ASSERT( movedBody->localIndex == movedIndex );
				movedBody->localIndex = awakeBodyIndex;

				if ( movedBody->islandId != islandId )
				{
					r3RefreshBodyContactIndices( world, movedBody );
				}
			}

			// destroy state, no need to clone
			r3Array_RemoveSwap( awakeSet->bodyStates, awakeBodyIndex );

			body->setIndex = sleepSetId;
			body->localIndex = sleepBodyIndex;

			// Move non-touching contacts to the disabled set.
			// Non-touching contacts may exist between sleeping islands and there is no clear ownership.
			int contactKey = body->headContactKey;
			while ( contactKey != R3_NULL_INDEX )
			{
				int contactId = contactKey >> 1;
				int edgeIndex = contactKey & 1;

				r3Contact* contact = r3Array_Get( world->contacts, contactId );

				R3_ASSERT( contact->setIndex == r3_awakeSet );

				contactKey = contact->edges[edgeIndex].nextKey;

				if ( contact->colorIndex != R3_NULL_INDEX )
				{
					// contact is touching and will be moved separately
					R3_ASSERT( ( contact->flags & r3_contactTouchingFlag ) != 0 );
					continue;
				}

				if ( edgeIndex == 0 )
				{
					contact->encodedBodySimA = R3_NULL_INDEX;
				}
				else
				{
					contact->encodedBodySimB = R3_NULL_INDEX;
				}

				// the other body may still be awake, it still may go to sleep and then it will be responsible
				// for moving this contact to the disabled set.
				int otherEdgeIndex = edgeIndex ^ 1;
				int otherBodyId = contact->edges[otherEdgeIndex].bodyId;
				r3Body* otherBody = r3Array_Get( world->bodies, otherBodyId );
				if ( otherBody->setIndex == r3_awakeSet )
				{
					continue;
				}

				int localIndex = contact->localIndex;
				R3_ASSERT( awakeSet->contactIndices.data[localIndex] == contactId );

				R3_ASSERT( contact->manifoldCount == 0 );
				R3_ASSERT( ( contact->flags & r3_contactTouchingFlag ) == 0 );

				// Move the non-touching contact to the disabled set.
				contact->setIndex = r3_disabledSet;

				// This is mandatory for validation to work correctly
				contact->localIndex = disabledSet->contactIndices.count;
				r3Array_Push( disabledSet->contactIndices, contact->contactId );

				int movedLocalIndex = r3Array_RemoveSwap( awakeSet->contactIndices, localIndex );
				if ( movedLocalIndex != R3_NULL_INDEX )
				{
					// fix moved element
					int movedContactIndex = awakeSet->contactIndices.data[localIndex];
					r3Contact* movedContact = r3Array_Get( world->contacts, movedContactIndex );
					R3_ASSERT( movedContact->localIndex == movedLocalIndex );
					movedContact->localIndex = localIndex;
				}
			}
		}
	}

	// move touching contacts to sleeping set
	// this shuffles contacts in the awake set
	{
		for ( int i = 0; i < island->contacts.count; ++i )
		{
			int contactId = island->contacts.data[i].contactId;
			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			R3_ASSERT( contact->setIndex == r3_awakeSet );
			R3_ASSERT( contact->islandId == islandId );
			R3_ASSERT( contact->islandIndex == i );
			int colorIndex = contact->colorIndex;
			R3_ASSERT( 0 <= colorIndex && colorIndex < R3_GRAPH_COLOR_COUNT );

			r3GraphColor* color = world->constraintGraph.colors + colorIndex;

			// Remove bodies from graph coloring associated with this constraint
			if ( colorIndex != R3_OVERFLOW_INDEX )
			{
				// might clear a bit for a static body, but this has no effect
				r3ClearBit( &color->bodySet, contact->edges[0].bodyId );
				r3ClearBit( &color->bodySet, contact->edges[1].bodyId );
			}

			int sleepContactIndex = sleepSet->contactIndices.count;
			r3Array_Push( sleepSet->contactIndices, contactId );

			int localIndex = contact->localIndex;
			if ( ( contact->flags & r3_simMeshContact ) || colorIndex == R3_OVERFLOW_INDEX )
			{
				int movedLocalIndex = r3Array_RemoveSwap( color->contacts, localIndex );
				if ( movedLocalIndex != R3_NULL_INDEX )
				{
					// fix moved element
					int movedContactId = color->contacts.data[localIndex].contactId;
					r3Contact* movedContact = r3Array_Get( world->contacts, movedContactId );
					R3_ASSERT( movedContact->localIndex == movedLocalIndex );
					movedContact->localIndex = localIndex;
				}
			}
			else
			{
				int movedLocalIndex = r3Array_RemoveSwap( color->convexContacts, localIndex );
				if ( movedLocalIndex != R3_NULL_INDEX )
				{
					// fix moved element
					int movedContactId = color->convexContacts.data[localIndex];
					r3Contact* movedContact = r3Array_Get( world->contacts, movedContactId );
					R3_ASSERT( movedContact->localIndex == movedLocalIndex );
					movedContact->localIndex = localIndex;
				}
			}

			contact->setIndex = sleepSetId;
			contact->colorIndex = R3_NULL_INDEX;
			contact->localIndex = sleepContactIndex;
			contact->encodedBodySimA = r3SleepBodySimIndex( contact->encodedBodySimA );
			contact->encodedBodySimB = r3SleepBodySimIndex( contact->encodedBodySimB );
		}
	}

	// move joints
	// this shuffles joints in the awake set
	{
		for ( int i = 0; i < island->joints.count; ++i )
		{
			int jointId = island->joints.data[i].jointId;
			r3Joint* joint = r3Array_Get( world->joints, jointId );
			R3_ASSERT( joint->setIndex == r3_awakeSet );
			R3_ASSERT( joint->islandId == islandId );
			R3_ASSERT( joint->islandIndex == i );
			int colorIndex = joint->colorIndex;
			int localIndex = joint->localIndex;

			R3_ASSERT( 0 <= colorIndex && colorIndex < R3_GRAPH_COLOR_COUNT );

			r3GraphColor* color = world->constraintGraph.colors + colorIndex;

			r3JointSim* awakeJointSim = r3Array_Get( color->jointSims, localIndex );

			if ( colorIndex != R3_OVERFLOW_INDEX )
			{
				// might clear a bit for a static body, but this has no effect
				r3ClearBit( &color->bodySet, joint->edges[0].bodyId );
				r3ClearBit( &color->bodySet, joint->edges[1].bodyId );
			}

			int sleepJointIndex = sleepSet->jointSims.count;
			r3JointSim* sleepJointSim = r3Array_Emplace( sleepSet->jointSims );
			memcpy( sleepJointSim, awakeJointSim, sizeof( r3JointSim ) );

			int movedIndex = r3Array_RemoveSwap( color->jointSims, localIndex );
			if ( movedIndex != R3_NULL_INDEX )
			{
				// fix moved element
				r3JointSim* movedJointSim = color->jointSims.data + localIndex;
				int movedId = movedJointSim->jointId;
				r3Joint* movedJoint = r3Array_Get( world->joints, movedId );
				R3_ASSERT( movedJoint->localIndex == movedIndex );
				movedJoint->localIndex = localIndex;
			}

			joint->setIndex = sleepSetId;
			joint->colorIndex = R3_NULL_INDEX;
			joint->localIndex = sleepJointIndex;
		}
	}

	// move island struct
	{
		R3_ASSERT( island->setIndex == r3_awakeSet );

		int islandIndex = island->localIndex;
		r3IslandSim* sleepIsland = r3Array_Emplace( sleepSet->islandSims );
		sleepIsland->islandId = islandId;

		int movedIslandIndex = r3Array_RemoveSwap( awakeSet->islandSims, islandIndex );
		if ( movedIslandIndex != R3_NULL_INDEX )
		{
			// fix index on moved element
			r3IslandSim* movedIslandSim = awakeSet->islandSims.data + islandIndex;
			int movedIslandId = movedIslandSim->islandId;
			r3Island* movedIsland = r3Array_Get( world->islands, movedIslandId );
			R3_ASSERT( movedIsland->localIndex == movedIslandIndex );
			movedIsland->localIndex = islandIndex;
		}

		island->setIndex = sleepSetId;
		island->localIndex = 0;
	}

	if ( world->splitIslandId == islandId )
	{
		world->splitIslandId = R3_NULL_INDEX;
	}

	r3ValidateSolverSets( world );
}

// This is called when joints are created between sets. I want to allow the sets
// to continue sleeping if both are asleep. Otherwise one set is waked.
// Islands will get merge when the set is woke.
void r3MergeSolverSets( r3World* world, int setId1, int setId2 )
{
	R3_ASSERT( setId1 >= r3_firstSleepingSet );
	R3_ASSERT( setId2 >= r3_firstSleepingSet );
	r3SolverSet* set1 = r3Array_Get( world->solverSets, setId1 );
	r3SolverSet* set2 = r3Array_Get( world->solverSets, setId2 );

	// Move the fewest number of bodies
	if ( set1->bodySims.count < set2->bodySims.count )
	{
		r3SolverSet* tempSet = set1;
		set1 = set2;
		set2 = tempSet;

		int tempId = setId1;
		setId1 = setId2;
		setId2 = tempId;
	}

	// transfer bodies
	{
		r3Body* bodies = world->bodies.data;
		int bodyCount = set2->bodySims.count;
		for ( int i = 0; i < bodyCount; ++i )
		{
			r3BodySim* simSrc = set2->bodySims.data + i;

			r3Body* body = bodies + simSrc->bodyId;
			R3_ASSERT( body->setIndex == setId2 );
			body->setIndex = setId1;
			body->localIndex = set1->bodySims.count;

			r3BodySim* simDst = r3Array_Emplace( set1->bodySims );
			memcpy( simDst, simSrc, sizeof( r3BodySim ) );
		}
	}

	// transfer contacts
	{
		int contactCount = set2->contactIndices.count;
		for ( int i = 0; i < contactCount; ++i )
		{
			int contactIndex = set2->contactIndices.data[i];
			r3Contact* contact = r3Array_Get( world->contacts, contactIndex );
			R3_ASSERT( contact->setIndex == setId2 );
			contact->setIndex = setId1;
			contact->localIndex = set1->contactIndices.count;
			r3Array_Push( set1->contactIndices, contactIndex );
		}
	}

	// transfer joints
	{
		int jointCount = set2->jointSims.count;
		for ( int i = 0; i < jointCount; ++i )
		{
			r3JointSim* jointSrc = set2->jointSims.data + i;

			r3Joint* joint = r3Array_Get( world->joints, jointSrc->jointId );
			R3_ASSERT( joint->setIndex == setId2 );
			joint->setIndex = setId1;
			joint->localIndex = set1->jointSims.count;

			r3JointSim* jointDst = r3Array_Emplace( set1->jointSims );
			memcpy( jointDst, jointSrc, sizeof( r3JointSim ) );
		}
	}

	// transfer islands
	{
		int islandCount = set2->islandSims.count;
		for ( int i = 0; i < islandCount; ++i )
		{
			r3IslandSim* islandSrc = set2->islandSims.data + i;
			int islandId = islandSrc->islandId;

			r3Island* island = r3Array_Get( world->islands, islandId );
			island->setIndex = setId1;
			island->localIndex = set1->islandSims.count;

			r3IslandSim* islandDst = r3Array_Emplace( set1->islandSims );
			memcpy( islandDst, islandSrc, sizeof( r3IslandSim ) );
		}
	}

	// destroy the merged set
	// Warning: need to be careful not to destroy things that got transferred, like triangle caches.
	r3DestroySolverSet( world, setId2 );

	r3ValidateSolverSets( world );
}

void r3TransferBody( r3World* world, r3SolverSet* targetSet, r3SolverSet* sourceSet, r3Body* body )
{
	R3_ASSERT( body->headContactKey == R3_NULL_INDEX );

	if ( targetSet == sourceSet )
	{
		return;
	}

	int sourceIndex = body->localIndex;
	r3BodySim* sourceSim = r3Array_Get( sourceSet->bodySims, sourceIndex );

	int targetIndex = targetSet->bodySims.count;
	r3BodySim* targetSim = r3Array_Emplace( targetSet->bodySims );
	memcpy( targetSim, sourceSim, sizeof( r3BodySim ) );
	if ( world->relativityMode == r3_relativitySpecial && targetSet->setIndex != r3_awakeSet )
	{
		targetSim->momentum = (r3Vec4d){
			0.0, 0.0, 0.0,
			r3BodyMomentumMass( body, targetSim, world->speedOfLight ) * world->speedOfLight };
	}

	// Clear transient body flags
	body->flags &= ~r3_bodyTransientFlags;
	targetSim->flags &= ~(r3_isFast | r3_bodyTransientFlags);

	// Remove body sim from solver set that owns it
	int movedIndex = r3Array_RemoveSwap( sourceSet->bodySims, sourceIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fix moved body index
		r3BodySim* movedSim = sourceSet->bodySims.data + sourceIndex;
		int movedId = movedSim->bodyId;
		r3Body* movedBody = r3Array_Get( world->bodies, movedId );
		R3_ASSERT( movedBody->localIndex == movedIndex );
		movedBody->localIndex = sourceIndex;
		r3RefreshBodyContactIndices( world, movedBody );
	}

	if ( sourceSet->setIndex == r3_awakeSet )
	{
		r3Array_RemoveSwap( sourceSet->bodyStates, sourceIndex );
	}
	else if ( targetSet->setIndex == r3_awakeSet )
	{
		r3BodyState* state = r3Array_Emplace( targetSet->bodyStates );
		*state = r3_identityBodyState;
		state->flags = body->flags;
	}

	body->setIndex = targetSet->setIndex;
	body->localIndex = targetIndex;
}

void r3TransferJoint( r3World* world, r3SolverSet* targetSet, r3SolverSet* sourceSet, r3Joint* joint )
{
	if ( targetSet == sourceSet )
	{
		return;
	}

	int localIndex = joint->localIndex;
	int colorIndex = joint->colorIndex;

	// Retrieve source.
	r3JointSim* sourceSim;
	if ( sourceSet->setIndex == r3_awakeSet )
	{
		R3_ASSERT( 0 <= colorIndex && colorIndex < R3_GRAPH_COLOR_COUNT );
		r3GraphColor* color = world->constraintGraph.colors + colorIndex;

		sourceSim = r3Array_Get( color->jointSims, localIndex );
	}
	else
	{
		R3_ASSERT( colorIndex == R3_NULL_INDEX );
		sourceSim = r3Array_Get( sourceSet->jointSims, localIndex );
	}

	// Create target and copy. Fix joint.
	if ( targetSet->setIndex == r3_awakeSet )
	{
		r3AddJointToGraph( world, sourceSim, joint );
		joint->setIndex = r3_awakeSet;
	}
	else
	{
		joint->setIndex = targetSet->setIndex;
		joint->localIndex = targetSet->jointSims.count;
		joint->colorIndex = R3_NULL_INDEX;

		r3JointSim* targetSim = r3Array_Emplace( targetSet->jointSims );
		memcpy( targetSim, sourceSim, sizeof( r3JointSim ) );
	}

	// Destroy source.
	if ( sourceSet->setIndex == r3_awakeSet )
	{
		r3RemoveJointFromGraph( world, joint->edges[0].bodyId, joint->edges[1].bodyId, colorIndex, localIndex );
	}
	else
	{
		int movedIndex = r3Array_RemoveSwap( sourceSet->jointSims, localIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			// fix swapped element
			r3JointSim* movedJointSim = sourceSet->jointSims.data + localIndex;
			int movedId = movedJointSim->jointId;
			r3Joint* movedJoint = r3Array_Get( world->joints, movedId );
			movedJoint->localIndex = localIndex;
		}
	}
}
