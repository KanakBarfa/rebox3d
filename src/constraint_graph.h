// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "bitset.h"
#include "contact.h"
#include "container.h"
#include "solver.h"
#include "solver_set.h"
#include "rebox3d/constants.h"

typedef struct r3Body r3Body;
typedef struct r3Contact r3Contact;
typedef struct r3JointSim r3JointSim;
typedef struct r3Joint r3Joint;
typedef struct r3StepContext r3StepContext;
typedef struct r3World r3World;

// This holds constraints that cannot fit the graph color limit. This happens when a single dynamic body
// is touching many other bodies.
#define R3_OVERFLOW_INDEX ( R3_GRAPH_COLOR_COUNT - 1 )

// This keeps constraints involving two dynamic bodies at a lower solver priority than constraints
// involving a dynamic and static bodies. This reduces tunneling due to push through.
#define R3_DYNAMIC_COLOR_COUNT ( R3_GRAPH_COLOR_COUNT - 4 )

// todo optimize mesh contact constraints
// They can be lumped with convex contacts and I can use the bitset event to re-link if the manifold count increases
// Could also create a group for two wide manifolds and use bitset event
// This could create ping-pong jitter so may need to pin to high water mark or introduce hysteresis somehow
//
// Dirk has the idea to do graph coloring based on manifolds. This suggests mesh contact will have manifolds
// in multiple graph colors. So each manifold with have a color and local index.
// Some concerns about this:
// - manifolds don't have a strong identity, would this affect stability/jitter?
// - this creates a lot of static graph colors and can overflow

typedef struct r3GraphColor
{
	// This bitset is indexed by bodyId so this is over-sized to encompass static bodies
	// however I never traverse these bits or use the bit count for anything
	// This bitset is unused on the overflow color.
	r3BitSet bodySet;

	// cache friendly arrays
	r3Array( r3JointSim ) jointSims;

	r3Array( int ) convexContacts;
	r3Array( r3ContactSpec ) contacts;

	// These are used for convex contacts
	void* wideConstraints;
	int wideConstraintCount;

	void* wideMeshConstraints;
	int* wideMeshManifoldStarts;
	int wideMeshConstraintCount;

	// These are used for mesh and overflow contacts
	struct r3ManifoldConstraint* manifoldConstraints;
	struct r3ContactConstraint* contactConstraints;
} r3GraphColor;

typedef struct r3ConstraintGraph
{
	// including overflow at the end
	r3GraphColor colors[R3_GRAPH_COLOR_COUNT];
} r3ConstraintGraph;

void r3CreateGraph( r3ConstraintGraph* graph, int bodyCapacity );
void r3DestroyGraph( r3ConstraintGraph* graph );

void r3AddContactToGraph( r3World* world, r3Contact* contact );
void r3RemoveContactFromGraph( r3World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex, bool meshContact );

r3JointSim* r3CreateJointInGraph( r3World* world, r3Joint* joint );
void r3AddJointToGraph( r3World* world, r3JointSim* jointSim, r3Joint* joint );
void r3RemoveJointFromGraph( r3World* world, int bodyIdA, int bodyIdB, int colorIndex, int localIndex );
