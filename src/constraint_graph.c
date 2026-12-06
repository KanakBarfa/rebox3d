// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "constraint_graph.h"

#include "bitset.h"
#include "body.h"
#include "contact.h"
#include "joint.h"
#include "physics_world.h"

#include <string.h>

// Solver using graph coloring. Islands are only used for sleep.
// High-Performance Physical Simulations on Next-Generation Architecture with Many Cores
// http://web.eecs.umich.edu/~msmelyan/papers/physsim_onmanycore_itj.pdf

// Kinematic bodies have to be treated like dynamic bodies in graph coloring. Unlike static bodies, we cannot use a dummy solver
// body for kinematic bodies. We cannot access a kinematic body from multiple threads efficiently because the SIMD solver body
// scatter would write to the same kinematic body from multiple threads. Even if these writes don't modify the body, they will
// cause horrible cache stalls. To make this feasible I would need a way to block these writes.

// This is used for debugging by making all constraints be assigned to overflow.
#define R3_FORCE_OVERFLOW 0

static const r3HexColor r3_graphColors[R3_GRAPH_COLOR_COUNT] = {
	r3_colorRed,	   r3_colorOrange,		r3_colorYellow,			r3_colorLimeGreen,		 r3_colorSpringGreen,
	r3_colorAqua,	   r3_colorDodgerBlue,	r3_colorBlueViolet,		r3_colorMagenta,		 r3_colorDeepPink,
	r3_colorCrimson,   r3_colorCoral,		r3_colorGold,			r3_colorGreenYellow,	 r3_colorMediumSeaGreen,
	r3_colorTurquoise, r3_colorDeepSkyBlue, r3_colorCornflowerBlue, r3_colorMediumSlateBlue, r3_colorMediumOrchid,
	r3_colorHotPink,   r3_colorTomato,		r3_colorKhaki,			r3_colorSilver,
};

r3HexColor r3GetGraphColor( int index )
{
	R3_ASSERT( 0 <= index && index < R3_GRAPH_COLOR_COUNT );
	return r3_graphColors[index];
}

void r3CreateGraph( r3ConstraintGraph* graph, int bodyCapacity )
{
	_Static_assert( R3_GRAPH_COLOR_COUNT >= 2, "must have at least two constraint graph colors" );
	_Static_assert( R3_OVERFLOW_INDEX == R3_GRAPH_COLOR_COUNT - 1, "bad over flow index" );

	*graph = (r3ConstraintGraph){ 0 };

	bodyCapacity = r3MaxInt( bodyCapacity, 8 );

	// Initialize graph color bit set.
	// No bitset for overflow color.
	for ( int i = 0; i < R3_OVERFLOW_INDEX; ++i )
	{
		r3GraphColor* color = graph->colors + i;
		color->bodySet = r3CreateBitSet( bodyCapacity );
		r3SetBitCountAndClear( &color->bodySet, bodyCapacity );
	}
}

void r3DestroyGraph( r3ConstraintGraph* graph )
{
	for ( int i = 0; i < R3_GRAPH_COLOR_COUNT; ++i )
	{
		r3GraphColor* color = graph->colors + i;

		// The bit set should never be used on the overflow color
		R3_ASSERT( i != R3_OVERFLOW_INDEX || color->bodySet.bits == NULL );

		r3DestroyBitSet( &color->bodySet );

		r3Array_Destroy( color->convexContacts );
		r3Array_Destroy( color->contacts );
		r3Array_Destroy( color->jointSims );
	}
}

// Contacts are always created as non-touching. They get cloned into the constraint
// graph once they are found to be touching.
void r3AddContactToGraph( r3World* world, r3Contact* contact )
{
	R3_ASSERT( contact->manifoldCount > 0 );
	R3_ASSERT( contact->flags & r3_contactTouchingFlag );

	r3ConstraintGraph* graph = &world->constraintGraph;
	int colorIndex = R3_OVERFLOW_INDEX;

	int bodyIdA = contact->edges[0].bodyId;
	int bodyIdB = contact->edges[1].bodyId;
	r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );

	r3BodyType typeA = bodyA->type;
	r3BodyType typeB = bodyB->type;
	R3_ASSERT( typeA == r3_dynamicBody || typeB == r3_dynamicBody );

#if R3_FORCE_OVERFLOW == 0
	if ( typeA == r3_dynamicBody && typeB == r3_dynamicBody )
	{
		// Dynamic constraint colors cannot encroach on colors reserved for static constraints
		for ( int i = 0; i < R3_DYNAMIC_COLOR_COUNT; ++i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdA ) || r3GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdA );
			r3SetBitGrow( &color->bodySet, bodyIdB );
			colorIndex = i;
			break;
		}
	}
	else if ( typeA == r3_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = R3_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdA ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdA );
			colorIndex = i;
			break;
		}
	}
	else if ( typeB == r3_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = R3_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdB );
			colorIndex = i;
			break;
		}
	}
#endif

	bool isScalar = ( contact->flags & r3_simMeshContact ) || colorIndex == R3_OVERFLOW_INDEX;

	r3GraphColor* color = graph->colors + colorIndex;
	contact->colorIndex = colorIndex;
	contact->localIndex = isScalar ? color->contacts.count : color->convexContacts.count;
	contact->encodedBodySimA = r3EncodeBodySimIndex( bodyA );
	contact->encodedBodySimB = r3EncodeBodySimIndex( bodyB );

	if ( isScalar )
	{
		R3_ASSERT( contact->manifoldCount < UINT16_MAX );
		r3ContactSpec spec = {
			.contactId = contact->contactId,
			.manifoldStart = 0,
			.manifoldCount = (uint16_t)contact->manifoldCount,
		};
		r3Array_Push( color->contacts, spec );
	}
	else
	{
		r3Array_Push( color->convexContacts, contact->contactId );
	}
}

void r3RemoveContactFromGraph( r3World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex, bool meshContact )
{
	r3ConstraintGraph* graph = &world->constraintGraph;

	R3_ASSERT( 0 <= colorIndex && colorIndex < R3_GRAPH_COLOR_COUNT );
	r3GraphColor* color = graph->colors + colorIndex;

	if ( colorIndex != R3_OVERFLOW_INDEX )
	{
		// This might clear a bit for a static body, but this has no effect
		r3ClearBit( &color->bodySet, bodyIdA );
		r3ClearBit( &color->bodySet, bodyIdB );
	}

	if ( meshContact || colorIndex == R3_OVERFLOW_INDEX )
	{
		int movedIndex = r3Array_RemoveSwap( color->contacts, localIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			// Fix index on swapped contact
			int movedContactId = color->contacts.data[localIndex].contactId;
			r3Contact* movedContact = r3Array_Get( world->contacts, movedContactId );
			R3_ASSERT( movedContact->setIndex == r3_awakeSet );
			R3_ASSERT( movedContact->colorIndex == colorIndex );
			R3_ASSERT( movedContact->localIndex == movedIndex );
			movedContact->localIndex = localIndex;
		}
	}
	else
	{
		int movedIndex = r3Array_RemoveSwap( color->convexContacts, localIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			// Fix index on swapped contact
			int movedContactId = color->convexContacts.data[localIndex];
			r3Contact* movedContact = r3Array_Get( world->contacts, movedContactId );
			R3_ASSERT( movedContact->setIndex == r3_awakeSet );
			R3_ASSERT( movedContact->colorIndex == colorIndex );
			R3_ASSERT( movedContact->localIndex == movedIndex );
			R3_ASSERT( ( movedContact->flags & r3_simMeshContact ) == 0 );
			movedContact->localIndex = localIndex;
		}
	}
}

static int r3AssignJointColor( r3ConstraintGraph* graph, int bodyIdA, int bodyIdB, r3BodyType typeA, r3BodyType typeB )
{
	R3_ASSERT( typeA == r3_dynamicBody || typeB == r3_dynamicBody );
	R3_UNUSED( graph );
	R3_UNUSED( bodyIdA );
	R3_UNUSED( bodyIdB );
	R3_UNUSED( typeA );
	R3_UNUSED( typeB );

#if R3_FORCE_OVERFLOW == 0
	if ( typeA == r3_dynamicBody && typeB == r3_dynamicBody )
	{
		// Dynamic constraint colors cannot encroach on colors reserved for static constraints
		for ( int i = 0; i < R3_DYNAMIC_COLOR_COUNT; ++i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdA ) || r3GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdA );
			r3SetBitGrow( &color->bodySet, bodyIdB );
			return i;
		}
	}
	else if ( typeA == r3_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = R3_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdA ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdA );
			return i;
		}
	}
	else if ( typeB == r3_dynamicBody )
	{
		// Static constraint colors build from the end to get higher priority than dyn-dyn constraints
		for ( int i = R3_OVERFLOW_INDEX - 1; i >= 1; --i )
		{
			r3GraphColor* color = graph->colors + i;
			if ( r3GetBit( &color->bodySet, bodyIdB ) )
			{
				continue;
			}

			r3SetBitGrow( &color->bodySet, bodyIdB );
			return i;
		}
	}
#endif

	return R3_OVERFLOW_INDEX;
}

r3JointSim* r3CreateJointInGraph( r3World* world, r3Joint* joint )
{
	r3ConstraintGraph* graph = &world->constraintGraph;

	int bodyIdA = joint->edges[0].bodyId;
	int bodyIdB = joint->edges[1].bodyId;
	r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );

	int colorIndex = r3AssignJointColor( graph, bodyIdA, bodyIdB, bodyA->type, bodyB->type );

	r3JointSim* jointSim = r3Array_Emplace( graph->colors[colorIndex].jointSims );
	memset( jointSim, 0, sizeof( r3JointSim ) );

	joint->colorIndex = colorIndex;
	joint->localIndex = graph->colors[colorIndex].jointSims.count - 1;
	return jointSim;
}

void r3AddJointToGraph( r3World* world, r3JointSim* jointSim, r3Joint* joint )
{
	r3JointSim* jointDst = r3CreateJointInGraph( world, joint );
	memcpy( jointDst, jointSim, sizeof( r3JointSim ) );
}

void r3RemoveJointFromGraph( r3World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex )
{
	r3ConstraintGraph* graph = &world->constraintGraph;

	R3_ASSERT( 0 <= colorIndex && colorIndex < R3_GRAPH_COLOR_COUNT );
	r3GraphColor* color = graph->colors + colorIndex;

	if ( colorIndex != R3_OVERFLOW_INDEX )
	{
		// May clear static bodies, no effect
		r3ClearBit( &color->bodySet, bodyIdA );
		r3ClearBit( &color->bodySet, bodyIdB );
	}

	int movedIndex = r3Array_RemoveSwap( color->jointSims, localIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fix moved joint
		r3JointSim* movedJointSim = color->jointSims.data + localIndex;
		int movedId = movedJointSim->jointId;
		r3Joint* movedJoint = r3Array_Get( world->joints, movedId );
		R3_ASSERT( movedJoint->setIndex == r3_awakeSet );
		R3_ASSERT( movedJoint->colorIndex == colorIndex );
		R3_ASSERT( movedJoint->localIndex == movedIndex );
		movedJoint->localIndex = localIndex;
	}
}
