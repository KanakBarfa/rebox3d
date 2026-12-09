// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

#define R3_TREE_STACK_SIZE 512

#if defined( RBOX3D_DOUBLE_PRECISION )
r3TreeStats r3DynamicTree_RayCastWorld( const r3DynamicTree* tree, const r3RayCastInput* input,
										r3Pos origin, uint64_t maskBits,
										r3TreeRayCastCallbackFcn* callback, void* context );
// The swept box is relative to the separate world origin.
r3TreeStats r3DynamicTree_BoxCastWorld( const r3DynamicTree* tree, const r3BoxCastInput* input,
										r3Pos origin, uint64_t maskBits,
										r3TreeBoxCastCallbackFcn* callback, void* context );
#endif

// Used to mark a node as being moved such that pairs need to be generated and the tree
// may need to be rebuilt. This mark comes from a few sources:
// - updating the transform and AABB in the solver from movement
// - a joint disabling collision
// - creating a proxy
// - setting the transform on a body

#define R3_MOVED_NODE ( 1u << 30 )
#define R3_LEAF_NODE ( 1u << 31 )
#define R3_NODE_INDEX_MASK ( 0xFFFFFFFFu & ~( R3_MOVED_NODE | R3_LEAF_NODE ) )

// Used to indicate empty nodes. It also passes as a leaf so that internal node
// processing will naturally skip it.
#define R3_EMPTY_NODE ( R3_NODE_INDEX_MASK | R3_LEAF_NODE )

#define R3_ROOT_NODE 0

R3_FORCE_INLINE bool r3IsLeaf( const r3TreeNode* node )
{
	return ( node->flagIndex & R3_LEAF_NODE ) == R3_LEAF_NODE;
}

R3_FORCE_INLINE bool r3IsNodeMoved( const r3TreeNode* node )
{
	return ( node->flagIndex & R3_MOVED_NODE ) == R3_MOVED_NODE;
}

R3_FORCE_INLINE bool r3IsEmptyNode( const r3TreeNode* node )
{
	return node->flagIndex == R3_EMPTY_NODE;
}

R3_FORCE_INLINE int r3GetLeftChild( const r3TreeNode* node )
{
	return (int)( node->flagIndex & R3_NODE_INDEX_MASK );
}

R3_FORCE_INLINE int r3GetProxyId( const r3TreeNode* node )
{
	return (int)( node->flagIndex & R3_NODE_INDEX_MASK );
}

R3_FORCE_INLINE int r3GetRootPair( const r3TreeNode* nodes )
{
	const r3TreeNode* root = nodes + R3_ROOT_NODE;
	return r3IsLeaf( root ) ? R3_ROOT_NODE : r3GetLeftChild( root );
}

R3_FORCE_INLINE r3TreeNode r3MakeEmptyNode( void )
{
	return R3_LITERAL( r3TreeNode ){
		.aabb =
			{
				.lowerBound = { INFINITY, INFINITY, INFINITY },
				.upperBound = { -INFINITY, -INFINITY, -INFINITY },
			},
		.flagIndex = R3_EMPTY_NODE,
		.height = 0,
	};
}

typedef struct r3TreeView
{
	const r3TreeNode* nodes;
	const r3TreeProxy* proxies;
} r3TreeView;

static inline r3TreeView r3MakeTreeView( const r3DynamicTree* tree )
{
	r3TreeView view = {
		.nodes = tree->nodes,
		.proxies = tree->proxies,
	};
	return view;
}

r3TreeStats r3TreeView_Query( const r3TreeView* view, r3AABB aabb, uint64_t maskBits, bool requireAllBits,
							  r3TreeQueryCallbackFcn* callback, void* context );
r3TreeStats r3TreeView_QueryClosest( const r3TreeView* view, r3Vec3 point, uint64_t maskBits, bool requireAllBits,
									 r3TreeQueryClosestCallbackFcn* callback, void* context, float* minDistanceSqr );
r3TreeStats r3TreeView_RayCast( const r3TreeView* view, const r3RayCastInput* input, uint64_t maskBits, bool requireAllBits,
								r3TreeRayCastCallbackFcn* callback, void* context );
r3TreeStats r3TreeView_BoxCast( const r3TreeView* view, const r3BoxCastInput* input, uint64_t maskBits, bool requireAllBits,
								r3TreeBoxCastCallbackFcn* callback, void* context );

static inline bool r3HasTreeMoved( const r3DynamicTree* tree )
{
	return r3IsNodeMoved( tree->nodes + R3_ROOT_NODE );
}

static inline bool r3NeedsRebuild( const r3DynamicTree* tree )
{
	return r3IsNodeMoved( tree->nodes + R3_ROOT_NODE ) || tree->dfsOrdered == false;
}

int r3CreateTreeProxyInternal( r3DynamicTree* tree, r3AABB aabb, uint64_t categoryBits, uint64_t userData, bool markMoved );
void r3DynamicTree_MoveProxyInternal( r3DynamicTree* tree, int proxyId, r3AABB aabb, bool markMoved );

void r3DynamicTree_MarkProxyMovedSerial( r3DynamicTree* tree, int proxyId );
void r3DynamicTree_MarkProxyMoved( r3DynamicTree* tree, int proxyId, r3AABB aabb );
void r3DynamicTree_ClearMoved( r3DynamicTree* tree );
int r3DynamicTree_GatherMovedProxies( const r3DynamicTree* tree, int* proxyIds );
void r3DynamicTree_Refit( r3DynamicTree* tree );
