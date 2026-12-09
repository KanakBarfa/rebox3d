// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "dynamic_tree.h"

#include "aabb.h"
#include "algorithm.h"
#include "core.h"
#include "platform.h"
#include "simd.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <float.h>
#include <stdio.h>
#include <string.h>

_Static_assert( R3_ROOT_NODE == 0, "bad root" );
_Static_assert( sizeof( r3TreeNode ) == 32, "expected size" );
_Static_assert( sizeof( r3TreeProxy ) == 24, "expected size" );

// The free sibling pair list is chained through the parent index of their first node. A pair comes from the
// free list when there is one and from the bump pointer otherwise. A rebuild empties the free list, so
// allocations can just bump.
static int r3AllocateSiblingPair( r3DynamicTree* tree )
{
	// Allocate from free list.
	if ( tree->pairFreeList != R3_NULL_INDEX )
	{
		int pair = tree->pairFreeList;
		tree->pairFreeList = tree->parents[pair];
		return pair;
	}

	// Extend the bump allocator if needed.
	if ( tree->nodeEnd + 2 > tree->nodeCapacity )
	{
		int oldCapacity = tree->nodeCapacity;
		int newCapacity = oldCapacity + ( oldCapacity >> 1 );
		newCapacity += newCapacity & 1;
		tree->nodes = R3_GROW_ZERO( tree->nodes, oldCapacity, newCapacity );
		tree->parents = R3_GROW_ZERO( tree->parents, oldCapacity, newCapacity );
		tree->nodeCapacity = newCapacity;

		// The spare has to match, the rebuild allocates it again.
		r3Free( tree->swapNodes, oldCapacity * sizeof( r3TreeNode ) );
		tree->swapNodes = NULL;
	}

	int pair = tree->nodeEnd;
	tree->nodeEnd += 2;
	return pair;
}

static void r3FreePair( r3DynamicTree* tree, int pair )
{
	R3_ASSERT( ( pair & 1 ) == 0 && 2 <= pair && pair < tree->nodeEnd );
	tree->nodes[pair] = r3MakeEmptyNode();
	tree->nodes[pair + 1] = r3MakeEmptyNode();
	tree->parents[pair] = tree->pairFreeList;
	tree->parents[pair + 1] = R3_NULL_INDEX;
	tree->pairFreeList = pair;
}

r3DynamicTree r3DynamicTree_Create( int proxyCapacity )
{
	int capacity = r3MaxInt( proxyCapacity, 16 );

	// Intentionally _not_ initialized with brace initialization, which can leave
	// uninitialized gaps.
	r3DynamicTree tree;

	// memset needed for deterministic serialization
	memset( &tree, 0, sizeof( r3DynamicTree ) );

	tree.version = R3_DYNAMIC_TREE_VERSION;

	// A tree of n proxies has 2n - 1 nodes plus the empty node beside the root
	tree.nodeCapacity = 2 * capacity;
	tree.nodes = (r3TreeNode*)r3AllocZero( tree.nodeCapacity * sizeof( r3TreeNode ) );
	tree.parents = (int32_t*)r3AllocZero( tree.nodeCapacity * sizeof( int32_t ) );
	tree.pairFreeList = R3_NULL_INDEX;

	// The root and the empty node always exist
	tree.nodes[R3_ROOT_NODE] = r3MakeEmptyNode();
	tree.nodes[R3_ROOT_NODE + 1] = r3MakeEmptyNode();
	tree.parents[R3_ROOT_NODE] = R3_NULL_INDEX;
	tree.parents[R3_ROOT_NODE + 1] = R3_NULL_INDEX;

	// This is the bump index.
	tree.nodeEnd = 2;
	tree.dfsOrdered = true;

	tree.proxyCapacity = capacity;
	tree.proxyCount = 0;
	tree.proxies = (r3TreeProxy*)r3AllocZero( tree.proxyCapacity * sizeof( r3TreeProxy ) );

	// Build a linked list for the free list.
	for ( int i = 0; i < tree.proxyCapacity - 1; ++i )
	{
		tree.proxies[i].node = R3_NULL_INDEX;
		tree.proxies[i].next = i + 1;
	}

	tree.proxies[tree.proxyCapacity - 1].node = R3_NULL_INDEX;
	tree.proxies[tree.proxyCapacity - 1].next = R3_NULL_INDEX;
	tree.proxyFreeList = 0;

	tree.swapNodes = NULL;
	tree.leafIndices = NULL;
	tree.leafNodes = NULL;
	tree.leafBoxes = NULL;
	tree.leafCenters = NULL;
	tree.binIndices = NULL;
	tree.rebuildCapacity = 0;

	return tree;
}

void r3DynamicTree_Destroy( r3DynamicTree* tree )
{
	r3Free( tree->nodes, tree->nodeCapacity * sizeof( r3TreeNode ) );
	r3Free( tree->parents, tree->nodeCapacity * sizeof( int32_t ) );
	r3Free( tree->proxies, tree->proxyCapacity * sizeof( r3TreeProxy ) );
	r3Free( tree->swapNodes, tree->nodeCapacity * sizeof( r3TreeNode ) );
	r3Free( tree->leafIndices, tree->rebuildCapacity * sizeof( int32_t ) );
	r3Free( tree->leafNodes, tree->rebuildCapacity * sizeof( r3TreeNode ) );
	r3Free( tree->leafBoxes, tree->rebuildCapacity * sizeof( r3AABB ) );
	r3Free( tree->leafCenters, tree->rebuildCapacity * sizeof( r3Vec3 ) );
	r3Free( tree->binIndices, tree->rebuildCapacity * sizeof( int32_t ) );

	memset( tree, 0, sizeof( r3DynamicTree ) );
}

// Allocate a proxy from the pool. Grow the pool if necessary.
static int r3AllocateProxy( r3DynamicTree* tree )
{
	// Expand the pool as needed.
	if ( tree->proxyFreeList == R3_NULL_INDEX )
	{
		R3_ASSERT( tree->proxyCount == tree->proxyCapacity );

		// The free list is empty. Rebuild a bigger pool.
		// A restored pool can have capacity 1, so guarantee strict growth.
		int oldCapacity = tree->proxyCapacity;
		tree->proxyCapacity += r3MaxInt( oldCapacity >> 1, 1 );
		tree->proxies = R3_GROW_ZERO( tree->proxies, oldCapacity, tree->proxyCapacity );

		// Build a linked list for the free list.
		for ( int i = oldCapacity; i < tree->proxyCapacity - 1; ++i )
		{
			tree->proxies[i].node = R3_NULL_INDEX;
			tree->proxies[i].next = i + 1;
		}

		tree->proxies[tree->proxyCapacity - 1].node = R3_NULL_INDEX;
		tree->proxies[tree->proxyCapacity - 1].next = R3_NULL_INDEX;
		tree->proxyFreeList = oldCapacity;
	}

	// Peel a proxy off the free list.
	int proxyIndex = tree->proxyFreeList;
	tree->proxyFreeList = tree->proxies[proxyIndex].next;
	memset( tree->proxies + proxyIndex, 0, sizeof( r3TreeProxy ) );
	tree->proxies[proxyIndex].node = R3_NULL_INDEX;
	tree->proxies[proxyIndex].next = R3_NULL_INDEX;
	++tree->proxyCount;
	return proxyIndex;
}

// Return a proxy to the pool.
static void r3FreeProxy( r3DynamicTree* tree, int proxyId )
{
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );
	R3_ASSERT( 0 < tree->proxyCount );
	tree->proxies[proxyId].node = R3_NULL_INDEX;
	tree->proxies[proxyId].next = tree->proxyFreeList;
	tree->proxyFreeList = proxyId;
	--tree->proxyCount;
}

static inline int r3GetNodeHeight( const r3TreeNode* node )
{
	return r3IsLeaf( node ) ? 0 : node->height;
}

// The internal node above a children pair
static inline r3TreeNode r3MakeInternalNode( const r3TreeNode* nodes, int pair )
{
	const r3TreeNode* c1 = nodes + pair;
	const r3TreeNode* c2 = nodes + pair + 1;

	r3TreeNode node = { 0 };
	r3StoreAABBV( &node.aabb, r3UnionPairV( nodes + pair ), true );
	node.flagIndex = (uint32_t)pair | ( ( c1->flagIndex | c2->flagIndex ) & R3_MOVED_NODE );
	node.height = 1 + r3MaxInt( r3GetNodeHeight( c1 ), r3GetNodeHeight( c2 ) );
	return node;
}

static inline r3TreeNode r3MakeLeafNode( r3AABB aabb, int proxyId, uint64_t userData, bool moved )
{
	r3TreeNode node = { 0 };
	node.aabb = aabb;
	node.flagIndex = (uint32_t)proxyId | R3_LEAF_NODE | ( moved ? R3_MOVED_NODE : 0 );
	node.shapeIndex = (int32_t)(uint32_t)userData;
	return node;
}

// A node landed at a new index, so tell what hangs below it
static inline void r3LinkChildren( r3DynamicTree* tree, int nodeIndex )
{
	const r3TreeNode* node = tree->nodes + nodeIndex;
	if ( r3IsLeaf( node ) )
	{
		tree->proxies[r3GetProxyId( node )].node = nodeIndex;
	}
	else
	{
		int pair = r3GetLeftChild( node );
		tree->parents[pair] = nodeIndex;
		tree->parents[pair + 1] = nodeIndex;
	}
}

// The sweep refit visits indices from high to low, so it needs every child above its parent
static inline bool r3IsNodeOrdered( const r3TreeNode* nodes, int nodeIndex )
{
	const r3TreeNode* node = nodes + nodeIndex;
	return r3IsLeaf( node ) || nodeIndex < r3GetLeftChild( node );
}

// Greedy algorithm for sibling selection using the SAH
// We have three nodes A-(B,C) and want to add a leaf D, there are three choices.
// 1: make a new parent for A and D : E-(A-(B,C), D)
// 2: associate D with B
//   a: B is a leaf : A-(E-(B,D), C)
//   b: B is an internal node: A-(B{D},C)
// 3: associate D with C
//   a: C is a leaf : A-(B, E-(C,D))
//   b: C is an internal node: A-(B, C{D})
// All of these have a clear cost except when B or C is an internal node. Hence we need to be greedy.

// The cost for cases 1, 2a, and 3a can be computed using the sibling cost formula.
// cost of sibling H = area(union(H, D)) + increased area of ancestors

// Suppose B (or C) is an internal node, then the lowest cost would be one of two cases:
// case1: D becomes a sibling of B
// case2: D becomes a descendant of B along with a new internal node of area(D).
static int r3FindBestSibling( const r3DynamicTree* tree, r3AABB boxD )
{
	r3Vec3 centerD = r3AABB_Center( boxD );
	float areaD = r3Perimeter( boxD );

	const r3TreeNode* nodes = tree->nodes;
	int nodeIndex = R3_ROOT_NODE;

	if ( r3IsLeaf( nodes + nodeIndex ) )
	{
		return nodeIndex;
	}

	r3AABB rootBox = nodes[nodeIndex].aabb;

	// Area of current node
	float areaBase = r3Perimeter( rootBox );

	// Area of inflated node
	float directCost = r3Perimeter( r3AABB_Union( rootBox, boxD ) );
	float inheritedCost = 0.0f;

	int bestSibling = nodeIndex;
	float bestCost = directCost;

	// Descend the tree, following a single greedy path.
	for ( ;; )
	{
		int child1 = r3GetLeftChild( nodes + nodeIndex );
		int child2 = child1 + 1;

		// Cost of creating a new parent for this node and the new leaf
		float cost = directCost + inheritedCost;

		// Sometimes there are multiple identical costs within tolerance.
		// This breaks the ties using the centroid distance.
		if ( cost < bestCost )
		{
			bestSibling = nodeIndex;
			bestCost = cost;
		}

		// Inheritance cost seen by children
		inheritedCost += directCost - areaBase;

		bool leaf1 = r3IsLeaf( nodes + child1 );
		bool leaf2 = r3IsLeaf( nodes + child2 );

		// Cost of descending into child 1
		float lowerCost1 = FLT_MAX;
		r3AABB box1 = nodes[child1].aabb;
		float directCost1 = r3Perimeter( r3AABB_Union( box1, boxD ) );
		float area1 = 0.0f;
		if ( leaf1 )
		{
			// Child 1 is a leaf
			// Cost of creating new node and increasing area of node P
			float cost1 = directCost1 + inheritedCost;
			if ( cost1 < bestCost )
			{
				bestSibling = child1;
				bestCost = cost1;
			}
		}
		else
		{
			// Child 1 is an internal node
			area1 = r3Perimeter( box1 );

			// Lower bound cost of inserting under child 1. The minimum accounts for two possibilities:
			// 1. Child1 could be the sibling with cost1 = inheritedCost + directCost1
			// 2. A descendant of child1 could be the sibling with the lower bound cost of
			//       cost1 = inheritedCost + (directCost1 - area1) + areaD
			// This minimum here leads to the minimum of these two costs.
			lowerCost1 = inheritedCost + directCost1 + r3MinFloat( areaD - area1, 0.0f );
		}

		// Cost of descending into child 2
		float lowerCost2 = FLT_MAX;
		r3AABB box2 = nodes[child2].aabb;
		float directCost2 = r3Perimeter( r3AABB_Union( box2, boxD ) );
		float area2 = 0.0f;
		if ( leaf2 )
		{
			float cost2 = directCost2 + inheritedCost;
			if ( cost2 < bestCost )
			{
				bestSibling = child2;
				bestCost = cost2;
			}
		}
		else
		{
			area2 = r3Perimeter( box2 );
			lowerCost2 = inheritedCost + directCost2 + r3MinFloat( areaD - area2, 0.0f );
		}

		if ( leaf1 && leaf2 )
		{
			break;
		}

		// Can the cost possibly be decreased?
		if ( bestCost <= lowerCost1 && bestCost <= lowerCost2 )
		{
			break;
		}

		if ( lowerCost1 == lowerCost2 && leaf1 == false )
		{
			R3_ASSERT( lowerCost1 < FLT_MAX );
			R3_ASSERT( lowerCost2 < FLT_MAX );

			// No clear choice based on lower bound surface area. This can happen when both
			// children fully contain D. Fall back to node distance.
			r3Vec3 d1 = r3Sub( r3AABB_Center( box1 ), centerD );
			r3Vec3 d2 = r3Sub( r3AABB_Center( box2 ), centerD );
			lowerCost1 = r3LengthSquared( d1 );
			lowerCost2 = r3LengthSquared( d2 );
		}

		// Descend
		if ( lowerCost1 < lowerCost2 && leaf1 == false )
		{
			nodeIndex = child1;
			areaBase = area1;
			directCost = directCost1;
		}
		else
		{
			nodeIndex = child2;
			areaBase = area2;
			directCost = directCost2;
		}
	}

	return bestSibling;
}

// Swap a child of A with a grandchild under the other child.
// Example swapping B with G:
// (A (B (D E) C (F G)) -> (A (G) C (F B (D E))
static void r3SwapNodes( r3DynamicTree* tree, int iDown, int iUp )
{
	r3TreeNode* nodes = tree->nodes;
	R3_SWAP( nodes[iDown], nodes[iUp] );
	r3LinkChildren( tree, iDown );
	r3LinkChildren( tree, iUp );

	if ( r3IsNodeOrdered( nodes, iDown ) == false || r3IsNodeOrdered( nodes, iUp ) == false )
	{
		tree->dfsOrdered = false;
	}

	// The sibling of the node that went down holds a different subtree now
	int iC = iDown ^ 1;
	nodes[iC] = r3MakeInternalNode( nodes, r3GetLeftChild( nodes + iC ) );
}

// Perform a left or right rotation if node A is imbalanced.
// Tree: (A (B (D E) C (F G))
static void r3RotateNodes( r3DynamicTree* tree, int iA )
{
	r3TreeNode* nodes = tree->nodes;
	const r3TreeNode* A = nodes + iA;
	R3_ASSERT( r3IsLeaf( A ) == false );

	int iB = r3GetLeftChild( A );
	int iC = iB + 1;
	const r3TreeNode* B = nodes + iB;
	const r3TreeNode* C = nodes + iC;

	bool leafB = r3IsLeaf( B );
	bool leafC = r3IsLeaf( C );
	if ( leafB && leafC )
	{
		return;
	}

	int bestDown = R3_NULL_INDEX;
	int bestUp = R3_NULL_INDEX;
	float bestDelta = 0.0f;

	if ( leafC == false )
	{
		// Swap B with F or G
		int iF = r3GetLeftChild( C );
		int iG = iF + 1;
		float areaC = r3Perimeter( C->aabb );

		// B <-> F then C (B G)
		float deltaBF = r3Perimeter( r3UnionV( B->aabb, nodes[iG].aabb ) ) - areaC;
		if ( deltaBF < bestDelta )
		{
			bestDown = iB;
			bestUp = iF;
			bestDelta = deltaBF;
		}

		// B <-> G then C (F B)
		float deltaBG = r3Perimeter( r3UnionV( B->aabb, nodes[iF].aabb ) ) - areaC;
		if ( deltaBG < bestDelta )
		{
			bestDown = iB;
			bestUp = iG;
			bestDelta = deltaBG;
		}
	}

	if ( leafB == false )
	{
		// Swap C with D or E
		int iD = r3GetLeftChild( B );
		int iE = iD + 1;
		float areaB = r3Perimeter( B->aabb );

		// C <-> D then B (C E)
		float deltaCD = r3Perimeter( r3UnionV( C->aabb, nodes[iE].aabb ) ) - areaB;
		if ( deltaCD < bestDelta )
		{
			bestDown = iC;
			bestUp = iD;
			bestDelta = deltaCD;
		}

		// C <-> E then B (D C)
		float deltaCE = r3Perimeter( r3UnionV( C->aabb, nodes[iD].aabb ) ) - areaB;
		if ( deltaCE < bestDelta )
		{
			bestDown = iC;
			bestUp = iE;
			bestDelta = deltaCE;
		}
	}

	if ( bestDown != R3_NULL_INDEX )
	{
		r3SwapNodes( tree, bestDown, bestUp );
	}
}

static void r3InsertLeaf( r3DynamicTree* tree, r3AABB aabb, int proxyId, bool moved, bool shouldRotate )
{
	r3TreeProxy* proxy = tree->proxies + proxyId;
	r3TreeNode leaf = r3MakeLeafNode( aabb, proxyId, proxy->userData, moved );

	if ( r3IsEmptyNode( tree->nodes + R3_ROOT_NODE ) )
	{
		tree->nodes[R3_ROOT_NODE] = leaf;
		proxy->node = R3_ROOT_NODE;
		return;
	}

	int sibling = r3FindBestSibling( tree, aabb );

	// The sibling's position becomes the new parent. The sibling moves down into a new pair
	// beside the leaf, which puts it below its own children when it is internal.
	int pair = r3AllocateSiblingPair( tree );
	r3TreeNode* nodes = tree->nodes;
	int32_t* parents = tree->parents;

	nodes[pair] = nodes[sibling];
	nodes[pair + 1] = leaf;
	parents[pair] = sibling;
	parents[pair + 1] = sibling;
	r3LinkChildren( tree, pair );
	proxy->node = pair + 1;

	nodes[sibling] = r3MakeInternalNode( nodes, pair );

	if ( r3IsNodeOrdered( nodes, sibling ) == false || r3IsNodeOrdered( nodes, pair ) == false )
	{
		tree->dfsOrdered = false;
	}

	// Walk back up the tree refitting ancestors, the root included.
	int index = sibling;
	while ( index != R3_NULL_INDEX )
	{
		if ( shouldRotate )
		{
			r3RotateNodes( tree, index );
		}

		nodes[index] = r3MakeInternalNode( nodes, r3GetLeftChild( nodes + index ) );
		index = parents[index];
	}
}

static void r3RemoveLeaf( r3DynamicTree* tree, int proxyId )
{
	r3TreeNode* nodes = tree->nodes;
	int32_t* parents = tree->parents;

	int leaf = tree->proxies[proxyId].node;
	R3_ASSERT( 0 <= leaf && leaf < tree->nodeEnd );
	R3_ASSERT( r3IsLeaf( nodes + leaf ) && r3GetProxyId( nodes + leaf ) == proxyId );

	if ( leaf == R3_ROOT_NODE )
	{
		nodes[R3_ROOT_NODE] = r3MakeEmptyNode();
		return;
	}

	// The sibling takes the parent's position and the pair is freed. This keeps the order,
	// the sibling only moves down.
	int parent = parents[leaf];
	nodes[parent] = nodes[leaf ^ 1];
	r3LinkChildren( tree, parent );
	r3FreePair( tree, leaf & ~1 );

	// Update ancestors.
	int index = parents[parent];
	while ( index != R3_NULL_INDEX )
	{
		nodes[index] = r3MakeInternalNode( nodes, r3GetLeftChild( nodes + index ) );
		index = parents[index];
	}
}

// Create a proxy in the tree as a leaf node. We return the index of the node instead of a pointer so that we can grow
// the node pool.
int r3CreateTreeProxyInternal( r3DynamicTree* tree, r3AABB aabb, uint64_t categoryBits, uint64_t userData, bool markMoved )
{
	R3_VALIDATE( r3IsValidAABB( aabb ) );

	int proxyId = r3AllocateProxy( tree );

	r3TreeProxy* proxy = tree->proxies + proxyId;
	proxy->categoryBits = categoryBits;
	proxy->userData = userData;

	bool shouldRotate = true;
	r3InsertLeaf( tree, aabb, proxyId, markMoved, shouldRotate );

	return proxyId;
}

int r3DynamicTree_CreateProxy( r3DynamicTree* tree, r3AABB aabb, uint64_t categoryBits, uint64_t userData )
{
	return r3CreateTreeProxyInternal( tree, aabb, categoryBits, userData, false );
}

void r3DynamicTree_DestroyProxy( r3DynamicTree* tree, int proxyId )
{
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );

	r3RemoveLeaf( tree, proxyId );
	r3FreeProxy( tree, proxyId );
}

int r3DynamicTree_GetProxyCount( const r3DynamicTree* tree )
{
	return tree->proxyCount;
}

void r3DynamicTree_MoveProxyInternal( r3DynamicTree* tree, int proxyId, r3AABB aabb, bool markMoved )
{
	R3_VALIDATE( r3IsValidAABB( aabb ) );
	R3_VALIDATE( aabb.upperBound.x - aabb.lowerBound.x < R3_HUGE );
	R3_VALIDATE( aabb.upperBound.y - aabb.lowerBound.y < R3_HUGE );
	R3_VALIDATE( aabb.upperBound.z - aabb.lowerBound.z < R3_HUGE );
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );

	r3RemoveLeaf( tree, proxyId );

	bool shouldRotate = false;
	r3InsertLeaf( tree, aabb, proxyId, markMoved, shouldRotate );
}

void r3DynamicTree_MoveProxy( r3DynamicTree* tree, int proxyId, r3AABB aabb )
{
	r3DynamicTree_MoveProxyInternal( tree, proxyId, aabb, false );
}

void r3DynamicTree_EnlargeProxy( r3DynamicTree* tree, int proxyId, r3AABB aabb )
{
	R3_VALIDATE( r3IsValidAABB( aabb ) );
	R3_VALIDATE( aabb.upperBound.x - aabb.lowerBound.x < R3_HUGE );
	R3_VALIDATE( aabb.upperBound.y - aabb.lowerBound.y < R3_HUGE );
	R3_VALIDATE( aabb.upperBound.z - aabb.lowerBound.z < R3_HUGE );
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );

	r3TreeNode* nodes = tree->nodes;
	const int32_t* parents = tree->parents;

	int index = tree->proxies[proxyId].node;
	r3TreeNode* node = nodes + index;
	R3_ASSERT( r3IsLeaf( node ) );

	// Caller must ensure this
	R3_VALIDATE( r3AABB_Contains( node->aabb, aabb ) == false );

	node->aabb = aabb;
	node->flagIndex |= R3_MOVED_NODE;

	index = parents[index];
	while ( index != R3_NULL_INDEX )
	{
		node = nodes + index;
		bool changed = r3EnlargeAABB( &node->aabb, aabb );

		// This is marked to ensure the root is marked in this loop or the one below.
		node->flagIndex |= R3_MOVED_NODE;

		index = parents[index];

		if ( changed == false )
		{
			break;
		}
	}

	// Mark all the way up to the root.
	while ( index != R3_NULL_INDEX )
	{
		node = nodes + index;
		if ( node->flagIndex & R3_MOVED_NODE )
		{
			// Early out because this ancestor was previously ascended and marked as moved.
			break;
		}

		node->flagIndex |= R3_MOVED_NODE;
		index = parents[index];
	}
}

void r3DynamicTree_SetCategoryBits( r3DynamicTree* tree, int proxyId, uint64_t categoryBits )
{
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );
	tree->proxies[proxyId].categoryBits = categoryBits;
}

uint64_t r3DynamicTree_GetCategoryBits( r3DynamicTree* tree, int proxyId )
{
	R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );
	return tree->proxies[proxyId].categoryBits;
}

int r3DynamicTree_GetHeight( const r3DynamicTree* tree )
{
	return r3GetNodeHeight( tree->nodes + R3_ROOT_NODE );
}

// The area ratio is the thing that SAH seeks to minimize. SAH
// cannot do anything about leaf boxes or the root box. It seeks
// to minimize the area of all non-root internal nodes. Divide this
// by the root area to make the metric non-dimensional.
// So this becomes a meaningful measure of tree quality.
float r3DynamicTree_GetAreaRatio( const r3DynamicTree* tree )
{
	if ( tree->proxyCount == 0 )
	{
		return 0.0f;
	}

	const r3TreeNode* nodes = tree->nodes;
	float rootArea = r3Perimeter( nodes[R3_ROOT_NODE].aabb );
	if ( rootArea <= 0.0f )
	{
		return 0.0f;
	}

	// Free nodes and the empty node are leaf tagged.
	float internalArea = 0.0f;
	int nodeEnd = tree->nodeEnd;
	for ( int i = 2; i < nodeEnd; ++i )
	{
		if ( r3IsLeaf( nodes + i ) == false )
		{
			internalArea += r3Perimeter( nodes[i].aabb );
		}
	}

	return internalArea / rootArea;
}

r3AABB r3DynamicTree_GetRootBounds( const r3DynamicTree* tree )
{
	if ( tree->proxyCount == 0 )
	{
		return R3_LITERAL( r3AABB ){ r3Vec3_zero, r3Vec3_zero };
	}

	return tree->nodes[R3_ROOT_NODE].aabb;
}

#if R3_ENABLE_VALIDATION

static int r3ValidateSubtree( const r3DynamicTree* tree, int nodeIndex, int* leafCount )
{
	R3_ASSERT( 0 <= nodeIndex && nodeIndex < tree->nodeEnd );
	const r3TreeNode* node = tree->nodes + nodeIndex;
	R3_ASSERT( r3IsEmptyNode( node ) == false );
	R3_ASSERT( r3IsValidAABB( node->aabb ) );

	if ( r3IsLeaf( node ) )
	{
		int proxyId = r3GetProxyId( node );
		R3_ASSERT( 0 <= proxyId && proxyId < tree->proxyCapacity );
		R3_ASSERT( tree->proxies[proxyId].node == nodeIndex );
		R3_ASSERT( (int32_t)(uint32_t)tree->proxies[proxyId].userData == node->shapeIndex );
		*leafCount += 1;
		return 0;
	}

	int pair = r3GetLeftChild( node );
	R3_ASSERT( ( pair & 1 ) == 0 && 2 <= pair && pair < tree->nodeEnd );
	R3_ASSERT( tree->parents[pair] == nodeIndex );
	R3_ASSERT( tree->parents[pair + 1] == nodeIndex );
	R3_ASSERT( tree->dfsOrdered == false || nodeIndex < pair );

	const r3TreeNode* c1 = tree->nodes + pair;
	const r3TreeNode* c2 = tree->nodes + pair + 1;
	R3_ASSERT( r3AABB_Contains( node->aabb, c1->aabb ) );
	R3_ASSERT( r3AABB_Contains( node->aabb, c2->aabb ) );
	R3_ASSERT( r3IsNodeMoved( node ) == ( r3IsNodeMoved( c1 ) || r3IsNodeMoved( c2 ) ) );

	// A bad tree can stack overflow, but that is validation on its own.
	int height1 = r3ValidateSubtree( tree, pair, leafCount );
	int height2 = r3ValidateSubtree( tree, pair + 1, leafCount );
	int height = 1 + r3MaxInt( height1, height2 );
	R3_ASSERT( node->height == height );
	return height;
}

#endif

void r3DynamicTree_Validate( const r3DynamicTree* tree )
{
#if R3_ENABLE_VALIDATION
	R3_ASSERT( 2 <= tree->nodeEnd && tree->nodeEnd <= tree->nodeCapacity );
	R3_ASSERT( ( tree->nodeEnd & 1 ) == 0 );
	R3_ASSERT( tree->parents[R3_ROOT_NODE] == R3_NULL_INDEX );
	R3_ASSERT( r3IsEmptyNode( tree->nodes + R3_ROOT_NODE + 1 ) );

	int freePairCount = 0;
	int pair = tree->pairFreeList;
	while ( pair != R3_NULL_INDEX )
	{
		R3_ASSERT( ( pair & 1 ) == 0 && 2 <= pair && pair < tree->nodeEnd );
		R3_ASSERT( r3IsEmptyNode( tree->nodes + pair ) );
		R3_ASSERT( r3IsEmptyNode( tree->nodes + pair + 1 ) );
		pair = tree->parents[pair];
		++freePairCount;
		R3_ASSERT( 2 * freePairCount < tree->nodeEnd );
	}

	// Validate proxy free list.
	int freeProxyCount = 0;
	int freeIndex = tree->proxyFreeList;
	while ( freeIndex != R3_NULL_INDEX )
	{
		R3_ASSERT( 0 <= freeIndex && freeIndex < tree->proxyCapacity );
		R3_ASSERT( tree->proxies[freeIndex].node == R3_NULL_INDEX );
		freeIndex = tree->proxies[freeIndex].next;
		++freeProxyCount;
	}
	R3_ASSERT( tree->proxyCount + freeProxyCount == tree->proxyCapacity );

	R3_ASSERT( tree->nodeEnd == 2 * r3MaxInt( tree->proxyCount, 1 ) + 2 * freePairCount );

	if ( tree->proxyCount == 0 )
	{
		R3_ASSERT( r3IsEmptyNode( tree->nodes + R3_ROOT_NODE ) );
		return;
	}

	int leafCount = 0;
	r3ValidateSubtree( tree, R3_ROOT_NODE, &leafCount );
	R3_ASSERT( leafCount == tree->proxyCount );

#else
	R3_UNUSED( tree );
#endif
}

void r3DynamicTree_ValidateNoMoved( const r3DynamicTree* tree )
{
#if R3_ENABLE_VALIDATION == 1
	const r3TreeNode* nodes = tree->nodes;
	int nodeEnd = tree->nodeEnd;
	for ( int i = 0; i < nodeEnd; ++i )
	{
		R3_ASSERT( r3IsNodeMoved( nodes + i ) == false );
	}
#else
	R3_UNUSED( tree );
#endif
}

int r3DynamicTree_GetByteCount( const r3DynamicTree* tree )
{
	size_t size = sizeof( r3DynamicTree );
	size += tree->nodeCapacity * sizeof( r3TreeNode );
	size += tree->nodeCapacity * sizeof( int32_t );
	size += tree->proxyCapacity * sizeof( r3TreeProxy );
	size += tree->swapNodes == NULL ? 0 : tree->nodeCapacity * sizeof( r3TreeNode );

	// leafIndices
	size += tree->rebuildCapacity * sizeof( int32_t );
	// leafNodes
	size += tree->rebuildCapacity * sizeof( r3TreeNode );
	// leafBoxes
	size += tree->rebuildCapacity * sizeof( r3AABB );
	// leafCenters
	size += tree->rebuildCapacity * sizeof( r3Vec3 );
	// binIndices
	size += tree->rebuildCapacity * sizeof( int32_t );

	return (int)size;
}

R3_FORCE_INLINE bool r3TestCategory( uint64_t categoryBits, uint64_t maskBits, bool requireAllBits )
{
	return requireAllBits ? ( categoryBits & maskBits ) == maskBits : ( categoryBits & maskBits ) != 0;
}

R3_FORCE_INLINE r3TreeStats r3QueryTreeView( const r3TreeView* view, r3AABB aabb, uint64_t maskBits, bool requireAllBits,
											 r3TreeQueryCallbackFcn* callback, void* context, bool hasProxies )
{
	r3TreeStats result = { 0 };

	if ( r3IsEmptyNode( view->nodes + R3_ROOT_NODE ) )
	{
		return result;
	}

	const r3TreeNode* nodes = view->nodes;

	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = r3GetRootPair( nodes );

	r3AABBV boxv = r3LoadAABBV( &aabb );

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		result.nodeVisits += 1;

		for ( int i = 0; i < 2; ++i )
		{
			const r3TreeNode* node = nodes + pair + i;
			if ( r3OverlapNode( boxv, node ) == false )
			{
				continue;
			}

			if ( r3IsLeaf( node ) )
			{
				int proxyId = r3GetProxyId( node );
				uint64_t userData = (uint64_t)(uint32_t)node->shapeIndex;
				if ( hasProxies )
				{
					const r3TreeProxy* proxy = view->proxies + proxyId;
					if ( r3TestCategory( proxy->categoryBits, maskBits, requireAllBits ) == false )
					{
						continue;
					}
					userData = proxy->userData;
				}

				bool proceed = callback( proxyId, userData, context );
				result.leafVisits += 1;

				if ( proceed == false )
				{
					return result;
				}
			}
			else
			{
				if ( stackCount < R3_TREE_STACK_SIZE - 1 )
				{
					stack[stackCount++] = r3GetLeftChild( node );
				}
				else
				{
					R3_ASSERT( stackCount < R3_TREE_STACK_SIZE - 1 );
				}
			}
		}
	}

	return result;
}

R3_FORCE_INLINE float r3DistanceToNodeSqr( r3Vec3 point, const r3TreeNode* node )
{
	r3Vec3 r = r3Sub( point, r3Clamp( point, node->aabb.lowerBound, node->aabb.upperBound ) );
	return r3Dot( r, r );
}

struct r3QueryClosestItem
{
	int nodeIndex;
	float distanceToNodeSqr;
};

R3_FORCE_INLINE r3TreeStats r3QueryClosestTreeView( const r3TreeView* view, r3Vec3 point, uint64_t maskBits, bool requireAllBits,
													r3TreeQueryClosestCallbackFcn* callback, void* context, float* minDistanceSqr,
													bool hasProxies )
{
	r3TreeStats result = { 0 };

	if ( r3IsEmptyNode( view->nodes + R3_ROOT_NODE ) )
	{
		return result;
	}

	const r3TreeNode* nodes = view->nodes;

	float minSqr = *minDistanceSqr;
	struct r3QueryClosestItem stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;

	int rootPair = r3GetRootPair( nodes );
	struct r3QueryClosestItem seed1 = {
		.nodeIndex = rootPair,
		.distanceToNodeSqr = r3DistanceToNodeSqr( point, nodes + rootPair ),
	};

	if ( rootPair == R3_ROOT_NODE )
	{
		stack[stackCount++] = seed1;
	}
	else
	{
		struct r3QueryClosestItem seed2 = {
			.nodeIndex = rootPair + 1,
			.distanceToNodeSqr = r3DistanceToNodeSqr( point, nodes + rootPair + 1 ),
		};

		// Ensure we iterate the closest child first as we pop off the stack
		if ( seed2.distanceToNodeSqr < seed1.distanceToNodeSqr )
		{
			stack[stackCount++] = seed1;
			stack[stackCount++] = seed2;
		}
		else
		{
			stack[stackCount++] = seed2;
			stack[stackCount++] = seed1;
		}
	}

	while ( stackCount > 0 )
	{
		struct r3QueryClosestItem item = stack[--stackCount];
		const r3TreeNode* node = nodes + item.nodeIndex;
		result.nodeVisits += 1;

		if ( item.distanceToNodeSqr >= minSqr )
		{
			continue;
		}

		if ( r3IsLeaf( node ) )
		{
			int proxyId = r3GetProxyId( node );
			uint64_t userData = (uint64_t)(uint32_t)node->shapeIndex;
			if ( hasProxies )
			{
				const r3TreeProxy* proxy = view->proxies + proxyId;
				if ( r3TestCategory( proxy->categoryBits, maskBits, requireAllBits ) == false )
				{
					continue;
				}
				userData = proxy->userData;
			}

			// callback to user code with minimum distance squared so far and proxy id
			float dd = callback( minSqr, proxyId, userData, context );

			if ( dd < minSqr )
			{
				minSqr = dd;
			}

			result.leafVisits += 1;
			continue;
		}

		if ( stackCount + 2 > R3_TREE_STACK_SIZE )
		{
			R3_ASSERT( stackCount + 2 <= R3_TREE_STACK_SIZE );
			continue;
		}

		int pair = r3GetLeftChild( node );

		// Store the distance to node in the stack instead of recomputing after pop
		struct r3QueryClosestItem item1 = {
			.nodeIndex = pair,
			.distanceToNodeSqr = r3DistanceToNodeSqr( point, nodes + pair ),
		};

		struct r3QueryClosestItem item2 = {
			.nodeIndex = pair + 1,
			.distanceToNodeSqr = r3DistanceToNodeSqr( point, nodes + pair + 1 ),
		};

		// Ensure we iterate the closest child first as we pop off the stack
		if ( item2.distanceToNodeSqr < item1.distanceToNodeSqr )
		{
			stack[stackCount++] = item1;
			stack[stackCount++] = item2;
		}
		else
		{
			stack[stackCount++] = item2;
			stack[stackCount++] = item1;
		}
	}

	*minDistanceSqr = minSqr;

	return result;
}

#if defined( RBOX3D_DOUBLE_PRECISION )
static bool r3TestWorldSweepBounds( r3AABB bounds, r3Pos origin, r3AABB localBox,
									r3Vec3 translation, float maxFraction )
{
	const double lo[] = { bounds.lowerBound.x, bounds.lowerBound.y, bounds.lowerBound.z };
	const double hi[] = { bounds.upperBound.x, bounds.upperBound.y, bounds.upperBound.z };
	const double p[] = { origin.x, origin.y, origin.z };
	const double d[] = { translation.x, translation.y, translation.z };
	const double boxLo[] = { localBox.lowerBound.x, localBox.lowerBound.y, localBox.lowerBound.z };
	const double boxHi[] = { localBox.upperBound.x, localBox.upperBound.y, localBox.upperBound.z };
	double entry = 0.0;
	double exit = maxFraction;
	for ( int i = 0; i < 3; ++i )
	{
		double lower = ( lo[i] - p[i] ) - boxHi[i];
		double upper = ( hi[i] - p[i] ) - boxLo[i];
		if ( d[i] == 0.0 )
		{
			if ( lower > 0.0 || upper < 0.0 )
			{
				return false;
			}
			continue;
		}

		double a = lower / d[i];
		double b = upper / d[i];
		entry = fmax( entry, fmin( a, b ) );
		exit = fmin( exit, fmax( a, b ) );
		if ( entry > exit )
		{
			return false;
		}
	}
	return true;
}
#endif

// A lot of optimization work went into this. The children of a popped pair are both tested
// before either is followed, then the survivors are ordered so the closer one narrows first.
R3_FORCE_INLINE r3TreeStats r3RayCastTreeView( const r3TreeView* view, const r3RayCastInput* input,
											   uint64_t maskBits, bool requireAllBits,
											   r3TreeRayCastCallbackFcn* callback, void* context,
											   bool hasProxies, const r3Pos* worldOrigin )
{
	r3TreeStats result = { 0 };

	if ( r3IsEmptyNode( view->nodes + R3_ROOT_NODE ) )
	{
		return result;
	}

	r3Vec3 p1 = input->origin;
	r3Vec3 d = input->translation;

	r3V32 pv1 = r3LoadV( &p1.x );
	r3V32 dv = r3LoadV( &d.x );

	float maxFraction = input->maxFraction;

	r3Vec3 p2 = r3MulAdd( p1, maxFraction, d );

	// Build a bounding box for the segment.
	r3AABB segmentAABB = { r3Min( p1, p2 ), r3Max( p1, p2 ) };
	r3AABBV boxv = r3LoadAABBV( &segmentAABB );

	const r3TreeNode* nodes = view->nodes;

	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = r3GetRootPair( nodes );

	r3RayCastInput subInput = *input;

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		result.nodeVisits += 1;

		const r3TreeNode* hit[2];
		bool isLeaf[2];
		int hitCount = 0;
		for ( int i = 0; i < 2; ++i )
		{
			const r3TreeNode* node = nodes + pair + i;

#if defined( RBOX3D_DOUBLE_PRECISION )
			if ( worldOrigin != NULL )
			{
				if ( r3IsEmptyNode( node ) ||
					 !r3TestWorldSweepBounds( node->aabb, *worldOrigin, (r3AABB){ 0 }, d,
											  maxFraction ) )
				{
					continue;
				}
			}
			else
#else
			R3_UNUSED( worldOrigin );
#endif
			{
				if ( r3OverlapNode( boxv, node ) == false )
				{
					continue;
				}

				r3AABB nodeAABB = node->aabb;
				r3V32 lower = r3LoadV( &nodeAABB.lowerBound.x );
				r3V32 upper = r3LoadV( &nodeAABB.upperBound.x );
				if ( r3TestBoundsRayOverlap( lower, upper, pv1, dv ) == false )
				{
					continue;
				}
			}

			isLeaf[hitCount] = r3IsLeaf( node );
			hit[hitCount] = node;
			hitCount += 1;
		}

		if ( hitCount == 2 && isLeaf[0] == false && isLeaf[1] == false )
		{
			r3Vec3 center1 = r3AABB_Center( hit[0]->aabb );
			r3Vec3 center2 = r3AABB_Center( hit[1]->aabb );
			float d1 = r3DistanceSquared( center1, p1 );
			float d2 = r3DistanceSquared( center2, p1 );

			// Want to push the closest one last. Both have the same isLeaf, so they don't swap.
			if ( d1 < d2 )
			{
				R3_SWAP( hit[0], hit[1] );
			}
		}

		for ( int i = 0; i < hitCount; ++i )
		{
			if ( isLeaf[i] )
			{
				int proxyId = r3GetProxyId( hit[i] );
				uint64_t userData = (uint64_t)(uint32_t)hit[i]->shapeIndex;
				if ( hasProxies )
				{
					const r3TreeProxy* proxy = view->proxies + proxyId;
					if ( r3TestCategory( proxy->categoryBits, maskBits, requireAllBits ) == false )
					{
						continue;
					}
					userData = proxy->userData;
				}

				subInput.maxFraction = maxFraction;

				float value = callback( &subInput, proxyId, userData, context );
				result.leafVisits += 1;

				// The user may return -1 to indicate this shape should be skipped

				if ( value == 0.0f )
				{
					// The client has terminated the ray cast.
					return result;
				}

				if ( 0.0f < value && value <= maxFraction )
				{
					// Update segment bounding box.
					maxFraction = value;
					p2 = r3MulAdd( p1, maxFraction, d );
					segmentAABB.lowerBound = r3Min( p1, p2 );
					segmentAABB.upperBound = r3Max( p1, p2 );
					boxv = r3LoadAABBV( &segmentAABB );
				}
			}
			else
			{
				if ( stackCount < R3_TREE_STACK_SIZE - 1 )
				{
					stack[stackCount++] = r3GetLeftChild( hit[i] );
				}
				else
				{
					R3_ASSERT( stackCount < R3_TREE_STACK_SIZE - 1 );
				}
			}
		}
	}

	return result;
}

// Follows structure of ray cast with small tweaks to handle a swept box.
R3_FORCE_INLINE r3TreeStats r3BoxCastTreeView( const r3TreeView* view, const r3BoxCastInput* input,
											   uint64_t maskBits, bool requireAllBits,
											   r3TreeBoxCastCallbackFcn* callback, void* context,
											   bool hasProxies, const r3Pos* worldOrigin )
{
	r3TreeStats result = { 0 };

	if ( r3IsEmptyNode( view->nodes + R3_ROOT_NODE ) )
	{
		return result;
	}

	// The caller folds the shape radius and the world origin into the box
	r3AABB originAABB = input->box;

	r3Vec3 p1 = r3AABB_Center( originAABB );
	r3Vec3 sortOrigin = worldOrigin != NULL ? r3ToVec3( r3OffsetPos( *worldOrigin, p1 ) ) : p1;
	r3Vec3 extension = r3AABB_Extents( originAABB );

	r3Vec3 d = input->translation;

	r3V32 pv1 = r3LoadV( &p1.x );
	r3V32 dv = r3LoadV( &d.x );
	r3V32 ev = r3LoadV( &extension.x );

	float maxFraction = input->maxFraction;

	// Build total box for the cast
	r3Vec3 t = r3MulSV( maxFraction, input->translation );
	r3AABB totalAABB = {
		r3Min( originAABB.lowerBound, r3Add( originAABB.lowerBound, t ) ),
		r3Max( originAABB.upperBound, r3Add( originAABB.upperBound, t ) ),
	};
	r3AABBV boxv = r3LoadAABBV( &totalAABB );

	const r3TreeNode* nodes = view->nodes;

	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = r3GetRootPair( nodes );

	r3BoxCastInput subInput = *input;

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		result.nodeVisits += 1;

		const r3TreeNode* hit[2];
		bool isLeaf[2];
		int hitCount = 0;
		for ( int i = 0; i < 2; ++i )
		{
			const r3TreeNode* node = nodes + pair + i;

#if defined( RBOX3D_DOUBLE_PRECISION )
			if ( worldOrigin != NULL )
			{
				if ( r3IsEmptyNode( node ) ||
					 !r3TestWorldSweepBounds( node->aabb, *worldOrigin, originAABB, d,
											  maxFraction ) )
				{
					continue;
				}
			}
			else
#endif
			{
				if ( r3OverlapNode( boxv, node ) == false )
				{
					continue;
				}

				// Add the swept box's extension to the node.
				r3AABB nodeAABB = node->aabb;
				r3V32 lower = r3SubV( r3LoadV( &nodeAABB.lowerBound.x ), ev );
				r3V32 upper = r3AddV( r3LoadV( &nodeAABB.upperBound.x ), ev );
				if ( r3TestBoundsRayOverlap( lower, upper, pv1, dv ) == false )
				{
					continue;
				}
			}

			isLeaf[hitCount] = r3IsLeaf( node );
			hit[hitCount] = node;
			hitCount += 1;
		}

		if ( hitCount == 2 && isLeaf[0] == false && isLeaf[1] == false )
		{
			r3Vec3 center1 = r3AABB_Center( hit[0]->aabb );
			r3Vec3 center2 = r3AABB_Center( hit[1]->aabb );
			float d1 = r3DistanceSquared( center1, sortOrigin );
			float d2 = r3DistanceSquared( center2, sortOrigin );

			// Want to push the closest one last. Both have the same isLeaf, so they don't swap.
			if ( d1 < d2 )
			{
				R3_SWAP( hit[0], hit[1] );
			}
		}

		for ( int i = 0; i < hitCount; ++i )
		{
			if ( isLeaf[i] )
			{
				int proxyId = r3GetProxyId( hit[i] );
				uint64_t userData = (uint64_t)(uint32_t)hit[i]->shapeIndex;
				if ( hasProxies )
				{
					const r3TreeProxy* proxy = view->proxies + proxyId;
					if ( r3TestCategory( proxy->categoryBits, maskBits, requireAllBits ) == false )
					{
						continue;
					}
					userData = proxy->userData;
				}

				subInput.maxFraction = maxFraction;

				float value = callback( &subInput, proxyId, userData, context );
				result.leafVisits += 1;

				if ( value == 0.0f )
				{
					// The client has terminated the cast.
					return result;
				}

				if ( 0.0f < value && value < maxFraction )
				{
					maxFraction = value;
					t = r3MulSV( maxFraction, input->translation );
					totalAABB.lowerBound = r3Min( originAABB.lowerBound, r3Add( originAABB.lowerBound, t ) );
					totalAABB.upperBound = r3Max( originAABB.upperBound, r3Add( originAABB.upperBound, t ) );
					boxv = r3LoadAABBV( &totalAABB );
				}
			}
			else
			{
				if ( stackCount < R3_TREE_STACK_SIZE - 1 )
				{
					stack[stackCount++] = r3GetLeftChild( hit[i] );
				}
				else
				{
					R3_ASSERT( stackCount < R3_TREE_STACK_SIZE - 1 );
				}
			}
		}
	}

	return result;
}

r3TreeStats r3DynamicTree_Query( const r3DynamicTree* tree, r3AABB aabb, uint64_t maskBits, bool requireAllBits,
								 r3TreeQueryCallbackFcn* callback, void* context )
{
	if ( tree->proxyCount == 0 )
	{
		return R3_LITERAL( r3TreeStats ){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3QueryTreeView( &view, aabb, maskBits, requireAllBits, callback, context, true );
}

r3TreeStats r3DynamicTree_QueryClosest( const r3DynamicTree* tree, r3Vec3 point, uint64_t maskBits, bool requireAllBits,
										r3TreeQueryClosestCallbackFcn* callback, void* context, float* minDistanceSqr )
{
	if ( tree->proxyCount == 0 )
	{
		return R3_LITERAL( r3TreeStats ){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3QueryClosestTreeView( &view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, true );
}

r3TreeStats r3DynamicTree_RayCast( const r3DynamicTree* tree, const r3RayCastInput* input, uint64_t maskBits, bool requireAllBits,
								   r3TreeRayCastCallbackFcn* callback, void* context )
{
	if ( tree->proxyCount == 0 )
	{
		return R3_LITERAL( r3TreeStats ){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3RayCastTreeView( &view, input, maskBits, requireAllBits, callback, context, true,
							  NULL );
}

#if defined( RBOX3D_DOUBLE_PRECISION )
r3TreeStats r3DynamicTree_RayCastWorld( const r3DynamicTree* tree, const r3RayCastInput* input,
										r3Pos origin, uint64_t maskBits,
										r3TreeRayCastCallbackFcn* callback, void* context )
{
	if ( tree->proxyCount == 0 )
	{
		return (r3TreeStats){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3RayCastTreeView( &view, input, maskBits, false, callback, context, true, &origin );
}
#endif

r3TreeStats r3DynamicTree_BoxCast( const r3DynamicTree* tree, const r3BoxCastInput* input, uint64_t maskBits, bool requireAllBits,
								   r3TreeBoxCastCallbackFcn* callback, void* context )
{
	if ( tree->proxyCount == 0 )
	{
		return R3_LITERAL( r3TreeStats ){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3BoxCastTreeView( &view, input, maskBits, requireAllBits, callback, context, true,
							  NULL );
}

#if defined( RBOX3D_DOUBLE_PRECISION )
r3TreeStats r3DynamicTree_BoxCastWorld( const r3DynamicTree* tree, const r3BoxCastInput* input,
										r3Pos origin, uint64_t maskBits,
										r3TreeBoxCastCallbackFcn* callback, void* context )
{
	if ( tree->proxyCount == 0 )
	{
		return (r3TreeStats){ 0 };
	}

	r3TreeView view = r3MakeTreeView( tree );
	return r3BoxCastTreeView( &view, input, maskBits, false, callback, context, true, &origin );
}
#endif

r3TreeStats r3TreeView_Query( const r3TreeView* view, r3AABB aabb, uint64_t maskBits, bool requireAllBits,
							  r3TreeQueryCallbackFcn* callback, void* context )
{
	if ( view->proxies == NULL )
	{
		return r3QueryTreeView( view, aabb, maskBits, requireAllBits, callback, context, false );
	}

	return r3QueryTreeView( view, aabb, maskBits, requireAllBits, callback, context, true );
}

r3TreeStats r3TreeView_QueryClosest( const r3TreeView* view, r3Vec3 point, uint64_t maskBits, bool requireAllBits,
									 r3TreeQueryClosestCallbackFcn* callback, void* context, float* minDistanceSqr )
{
	if ( view->proxies == NULL )
	{
		return r3QueryClosestTreeView( view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, false );
	}

	return r3QueryClosestTreeView( view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, true );
}

r3TreeStats r3TreeView_RayCast( const r3TreeView* view, const r3RayCastInput* input, uint64_t maskBits, bool requireAllBits,
								r3TreeRayCastCallbackFcn* callback, void* context )
{
	if ( view->proxies == NULL )
	{
		return r3RayCastTreeView( view, input, maskBits, requireAllBits, callback, context, false,
								  NULL );
	}

	return r3RayCastTreeView( view, input, maskBits, requireAllBits, callback, context, true,
							  NULL );
}

r3TreeStats r3TreeView_BoxCast( const r3TreeView* view, const r3BoxCastInput* input, uint64_t maskBits, bool requireAllBits,
								r3TreeBoxCastCallbackFcn* callback, void* context )
{
	if ( view->proxies == NULL )
	{
		return r3BoxCastTreeView( view, input, maskBits, requireAllBits, callback, context, false,
								  NULL );
	}

	return r3BoxCastTreeView( view, input, maskBits, requireAllBits, callback, context, true,
							  NULL );
}

// Median split == 0, Surface area heuristic == 1
#define R3_TREE_HEURISTIC 0

#if R3_TREE_HEURISTIC == 0

// Median split heuristic
static int r3PartitionMid( int* indices, r3Vec3* centers, int count )
{
	// Handle trivial case
	if ( count <= 2 )
	{
		return count / 2;
	}

	r3Vec3 lowerBound = centers[0];
	r3Vec3 upperBound = centers[0];

	for ( int i = 1; i < count; ++i )
	{
		lowerBound = r3Min( lowerBound, centers[i] );
		upperBound = r3Max( upperBound, centers[i] );
	}

	r3Vec3 d = r3Sub( upperBound, lowerBound );
	r3Vec3 c = r3MulSV( 0.5f, r3Add( lowerBound, upperBound ) );

	// Partition longest axis using the Hoare partition scheme
	// https://en.wikipedia.org/wiki/Quicksort
	// https://nicholasvadivelu.com/2021/01/11/array-partition/
	int i1 = 0, i2 = count;
	if ( d.x >= d.y && d.x >= d.z )
	{
		float pivot = c.x;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && centers[i1].x < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && centers[i2 - 1].x >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap indices
				{
					int temp = indices[i1];
					indices[i1] = indices[i2 - 1];
					indices[i2 - 1] = temp;
				}

				// Swap centers
				{
					r3Vec3 temp = centers[i1];
					centers[i1] = centers[i2 - 1];
					centers[i2 - 1] = temp;
				}

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	else if ( d.y >= d.z )
	{
		float pivot = c.y;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && centers[i1].y < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && centers[i2 - 1].y >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap indices
				{
					int temp = indices[i1];
					indices[i1] = indices[i2 - 1];
					indices[i2 - 1] = temp;
				}

				// Swap centers
				{
					r3Vec3 temp = centers[i1];
					centers[i1] = centers[i2 - 1];
					centers[i2 - 1] = temp;
				}

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	else
	{
		float pivot = c.z;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && centers[i1].z < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && centers[i2 - 1].z >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap indices
				{
					int temp = indices[i1];
					indices[i1] = indices[i2 - 1];
					indices[i2 - 1] = temp;
				}

				// Swap centers
				{
					r3Vec3 temp = centers[i1];
					centers[i1] = centers[i2 - 1];
					centers[i2 - 1] = temp;
				}

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	R3_ASSERT( i1 == i2 );

	if ( i1 > 0 && i1 < count )
	{
		return i1;
	}

	return count / 2;
}

#else

#define R3_BIN_COUNT 8

typedef struct r3TreeBin
{
	r3AABB aabb;
	int count;
} r3TreeBin;

typedef struct r3TreePlane
{
	r3AABB leftAABB;
	r3AABB rightAABB;
	int leftCount;
	int rightCount;
} r3TreePlane;

// "On Fast Construction of SAH-based Bounding Volume Hierarchies" by Ingo Wald
// Returns the left child count
static int r3PartitionSAH( int* indices, int* binIndices, r3AABB* boxes, int count )
{
	R3_ASSERT( count > 0 );

	r3TreeBin bins[R3_BIN_COUNT];
	r3TreePlane planes[R3_BIN_COUNT - 1];

	r3Vec3 center = r3AABB_Center( boxes[0] );
	r3AABB centroidAABB;
	centroidAABB.lowerBound = center;
	centroidAABB.upperBound = center;

	for ( int i = 1; i < count; ++i )
	{
		center = r3AABB_Center( boxes[i] );
		centroidAABB.lowerBound = r3Min( centroidAABB.lowerBound, center );
		centroidAABB.upperBound = r3Max( centroidAABB.upperBound, center );
	}

	r3Vec3 d = r3Sub( centroidAABB.upperBound, centroidAABB.lowerBound );

	// Find longest axis
	int axisIndex;
	float invD;
	if ( d.x > d.y )
	{
		axisIndex = 0;
		invD = d.x;
	}
	else
	{
		axisIndex = 1;
		invD = d.y;
	}

	invD = invD > 0.0f ? 1.0f / invD : 0.0f;

	// Initialize bin bounds and count
	for ( int i = 0; i < R3_BIN_COUNT; ++i )
	{
		bins[i].aabb.lowerBound = (r3Vec3){ FLT_MAX, FLT_MAX };
		bins[i].aabb.upperBound = (r3Vec3){ -FLT_MAX, -FLT_MAX };
		bins[i].count = 0;
	}

	// Assign boxes to bins and compute bin boxes
	// TODO_ERIN optimize
	float binCount = R3_BIN_COUNT;
	float lowerBoundArray[2] = { centroidAABB.lowerBound.x, centroidAABB.lowerBound.y };
	float minC = lowerBoundArray[axisIndex];
	for ( int i = 0; i < count; ++i )
	{
		r3Vec3 c = r3AABB_Center( boxes[i] );
		float cArray[2] = { c.x, c.y };
		int binIndex = (int)( binCount * ( cArray[axisIndex] - minC ) * invD );
		binIndex = r3ClampInt( binIndex, 0, R3_BIN_COUNT - 1 );
		binIndices[i] = binIndex;
		bins[binIndex].count += 1;
		bins[binIndex].aabb = r3AABB_Union( bins[binIndex].aabb, boxes[i] );
	}

	int planeCount = R3_BIN_COUNT - 1;

	// Prepare all the left planes, candidates for left child
	planes[0].leftCount = bins[0].count;
	planes[0].leftAABB = bins[0].aabb;
	for ( int i = 1; i < planeCount; ++i )
	{
		planes[i].leftCount = planes[i - 1].leftCount + bins[i].count;
		planes[i].leftAABB = r3AABB_Union( planes[i - 1].leftAABB, bins[i].aabb );
	}

	// Prepare all the right planes, candidates for right child
	planes[planeCount - 1].rightCount = bins[planeCount].count;
	planes[planeCount - 1].rightAABB = bins[planeCount].aabb;
	for ( int i = planeCount - 2; i >= 0; --i )
	{
		planes[i].rightCount = planes[i + 1].rightCount + bins[i + 1].count;
		planes[i].rightAABB = r3AABB_Union( planes[i + 1].rightAABB, bins[i + 1].aabb );
	}

	// Find best split to minimize SAH
	float minCost = FLT_MAX;
	int bestPlane = 0;
	for ( int i = 0; i < planeCount; ++i )
	{
		float leftArea = r3Perimeter( planes[i].leftAABB );
		float rightArea = r3Perimeter( planes[i].rightAABB );
		int leftCount = planes[i].leftCount;
		int rightCount = planes[i].rightCount;

		float cost = leftCount * leftArea + rightCount * rightArea;
		if ( cost < minCost )
		{
			bestPlane = i;
			minCost = cost;
		}
	}

	// Partition node indices and boxes using the Hoare partition scheme
	// https://en.wikipedia.org/wiki/Quicksort
	// https://nicholasvadivelu.com/2021/01/11/array-partition/
	int i1 = 0, i2 = count;
	while ( i1 < i2 )
	{
		while ( i1 < i2 && binIndices[i1] < bestPlane )
		{
			i1 += 1;
		};

		while ( i1 < i2 && binIndices[i2 - 1] >= bestPlane )
		{
			i2 -= 1;
		};

		if ( i1 < i2 )
		{
			// Swap indices
			{
				int temp = indices[i1];
				indices[i1] = indices[i2 - 1];
				indices[i2 - 1] = temp;
			}

			// Swap boxes
			{
				r3AABB temp = boxes[i1];
				boxes[i1] = boxes[i2 - 1];
				boxes[i2 - 1] = temp;
			}

			i1 += 1;
			i2 -= 1;
		}
	}
	R3_ASSERT( i1 == i2 );

	if ( i1 > 0 && i1 < count )
	{
		return i1;
	}
	else
	{
		return count / 2;
	}
}

#endif

// Temporary data used to track the rebuild of a tree node.
typedef struct r3RebuildItem
{
	// Where this node is written and the pair its children go in.
	int nodeIndex;
	int pair;
	int childCount;

	// Leaf indices
	int startIndex;
	int splitIndex;
	int endIndex;
} r3RebuildItem;

typedef struct r3CopyItem
{
	int oldPair;
	int newIndex;
} r3CopyItem;

// Bump allocate a pair of sibling nodes. Returns index to the first one.
static inline int r3BumpPair( r3DynamicTree* tree, int parent )
{
	int pair = tree->nodeEnd;
	R3_ASSERT( pair + 2 <= tree->nodeCapacity );
	tree->nodeEnd += 2;
	tree->parents[pair] = parent;
	tree->parents[pair + 1] = parent;
	return pair;
}

static inline void r3SetLeftChild( r3TreeNode* node, int pair )
{
	node->flagIndex = ( node->flagIndex & ~R3_NODE_INDEX_MASK ) | (uint32_t)pair;
}

// Copy a retained subtree from the old array into the rebuilt DFS array using
// a bump allocator.
static void r3CopySubtree( r3DynamicTree* tree, r3TreeNode node, int newIndex )
{
	const r3TreeNode* oldNodes = tree->nodes;
	r3TreeNode* newNodes = tree->swapNodes;
	r3TreeProxy* proxies = tree->proxies;

	if ( r3IsLeaf( &node ) )
	{
		newNodes[newIndex] = node;
		proxies[r3GetProxyId( &node )].node = newIndex;
		return;
	}

	r3CopyItem stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;

	int oldPair = r3GetLeftChild( &node );
	int newPair = r3BumpPair( tree, newIndex );
	r3SetLeftChild( &node, newPair );

	// Copy the subtree root. This can be a left or right sibling (even or odd).
	newNodes[newIndex] = node;

	for ( ;; )
	{
		r3TreeNode* pair = newNodes + newPair;

		// Copy the siblings.
		pair[0] = oldNodes[oldPair];
		pair[1] = oldNodes[oldPair + 1];

		if ( r3IsLeaf( pair + 1 ) )
		{
			// Hook up proxy on right sibling.
			int proxyId = r3GetProxyId( pair + 1 );
			proxies[proxyId].node = newPair + 1;
		}
		else
		{
			// Push the left child of the right sibling.
			if ( stackCount < R3_TREE_STACK_SIZE )
			{
				int leftChild = r3GetLeftChild( pair + 1 );
				stack[stackCount++] = R3_LITERAL( r3CopyItem ){ leftChild, newPair + 1 };
			}
			else
			{
				// todo fail gracefully if the stack runs out in release
				R3_ASSERT( stackCount < R3_TREE_STACK_SIZE );
			}
		}

		if ( r3IsLeaf( pair ) == false )
		{
			// Descend into left subtree.
			int leftIndex = newPair;
			oldPair = r3GetLeftChild( pair );
			newPair = r3BumpPair( tree, leftIndex );
			r3SetLeftChild( newNodes + leftIndex, newPair );
			continue;
		}

		// Hook up proxy on left sibling.
		proxies[r3GetProxyId( pair )].node = newPair;

		if ( stackCount == 0 )
		{
			break;
		}

		// Descend a right subtree that was previously pushed.
		r3CopyItem item = stack[--stackCount];
		oldPair = item.oldPair;
		newPair = r3BumpPair( tree, item.newIndex );
		r3SetLeftChild( newNodes + item.newIndex, newPair );
	}
}

static void r3PlaceLeaf( r3DynamicTree* tree, r3TreeNode leaf, int newIndex )
{
	if ( r3IsLeaf( &leaf ) )
	{
		tree->swapNodes[newIndex] = leaf;
		tree->proxies[r3GetProxyId( &leaf )].node = newIndex;
	}
	else
	{
		r3CopySubtree( tree, leaf, newIndex );
	}
}

static void r3BuildTree( r3DynamicTree* tree, int leafCount )
{
	r3TreeNode* nodes = tree->swapNodes;
	const r3TreeNode* leaves = tree->leafNodes;
	int* leafIndices = tree->leafIndices;

#if R3_TREE_HEURISTIC == 0
	r3Vec3* leafCenters = tree->leafCenters;
#else
	r3AABB* leafBoxes = tree->leafBoxes;
	int* binIndices = tree->binIndices;
#endif

	// Bump allocation into the swap nodes.
	tree->nodeEnd = 2;
	nodes[R3_ROOT_NODE + 1] = r3MakeEmptyNode();
	tree->parents[R3_ROOT_NODE] = R3_NULL_INDEX;
	tree->parents[R3_ROOT_NODE + 1] = R3_NULL_INDEX;

	if ( leafCount == 1 )
	{
		r3PlaceLeaf( tree, leaves[leafIndices[0]], R3_ROOT_NODE );
		return;
	}

	r3RebuildItem stack[R3_TREE_STACK_SIZE];
	int top = 0;

	stack[0].nodeIndex = R3_ROOT_NODE;
	stack[0].pair = r3BumpPair( tree, R3_ROOT_NODE );
	stack[0].childCount = -1;
	stack[0].startIndex = 0;
	stack[0].endIndex = leafCount;
#if R3_TREE_HEURISTIC == 0
	stack[0].splitIndex = r3PartitionMid( leafIndices, leafCenters, leafCount );
#else
	stack[0].splitIndex = r3PartitionSAH( leafIndices, binIndices, leafBoxes, leafCount );
#endif

	while ( true )
	{
		r3RebuildItem* item = stack + top;
		item->childCount += 1;

		if ( item->childCount == 2 )
		{
			// Both children written, so the parent node can be finalized.
			nodes[item->nodeIndex] = r3MakeInternalNode( nodes, item->pair );
			if ( top == 0 )
			{
				break;
			}

			top -= 1;
			continue;
		}

		int slot = item->childCount;
		int startIndex = slot == 0 ? item->startIndex : item->splitIndex;
		int endIndex = slot == 0 ? item->splitIndex : item->endIndex;
		int count = endIndex - startIndex;
		R3_ASSERT( count > 0 );

		int nodeIndex = item->pair + slot;
		if ( count == 1 )
		{
			r3PlaceLeaf( tree, leaves[leafIndices[startIndex]], nodeIndex );
			continue;
		}

		// todo fail gracefully if the stack runs out in release
		R3_ASSERT( top < R3_TREE_STACK_SIZE - 1 );

		top += 1;
		r3RebuildItem* newItem = stack + top;
		newItem->nodeIndex = nodeIndex;
		newItem->pair = r3BumpPair( tree, nodeIndex );
		newItem->childCount = -1;
		newItem->startIndex = startIndex;
		newItem->endIndex = endIndex;
		newItem->splitIndex = startIndex;
#if R3_TREE_HEURISTIC == 0
		newItem->splitIndex += r3PartitionMid( leafIndices + startIndex, leafCenters + startIndex, count );
#else
		newItem->splitIndex += r3PartitionSAH( leafIndices + startIndex, binIndices + startIndex, leafBoxes + startIndex, count );
#endif
	}
}

// Rebuild the stale parts of the tree. The entire tree is put into DFS order. This makes
// refitting much faster. This is done async with threading, so the cost is hidden.
// Not safe to access tree during this operation.
int r3DynamicTree_Rebuild( r3DynamicTree* tree, bool fullBuild )
{
	int proxyCount = tree->proxyCount;
	if ( proxyCount == 0 )
	{
		return 0;
	}

	// An unordered tree is rebuilt even when nothing moved, the sweep refit needs the order
	const r3TreeNode* nodes = tree->nodes;
	const r3TreeNode* root = nodes + R3_ROOT_NODE;
	if ( fullBuild == false && r3IsNodeMoved( root ) == false && tree->dfsOrdered )
	{
		return 0;
	}

	if ( tree->swapNodes == NULL )
	{
		tree->swapNodes = r3AllocZero( tree->nodeCapacity * sizeof( r3TreeNode ) );
	}

	if ( proxyCount > tree->rebuildCapacity )
	{
		int oldCapacity = tree->rebuildCapacity;
		int newCapacity = proxyCount + proxyCount / 2;

		r3Free( tree->leafIndices, oldCapacity * sizeof( int32_t ) );
		tree->leafIndices = (int32_t*)r3Alloc( newCapacity * sizeof( int32_t ) );

		r3Free( tree->leafNodes, oldCapacity * sizeof( r3TreeNode ) );
		tree->leafNodes = (r3TreeNode*)r3Alloc( newCapacity * sizeof( r3TreeNode ) );

#if R3_TREE_HEURISTIC == 0
		r3Free( tree->leafCenters, oldCapacity * sizeof( r3Vec3 ) );
		tree->leafCenters = (r3Vec3*)r3Alloc( newCapacity * sizeof( r3Vec3 ) );
#else
		r3Free( tree->leafBoxes, oldCapacity * sizeof( r3AABB ) );
		tree->leafBoxes = (r3AABB*)r3Alloc( newCapacity * sizeof( r3AABB ) );
		r3Free( tree->binIndices, oldCapacity * sizeof( int32_t ) );
		tree->binIndices = (int32_t*)r3Alloc( newCapacity * sizeof( int32_t ) );
#endif
		tree->rebuildCapacity = newCapacity;
	}

	int* leafIndices = tree->leafIndices;
	r3TreeNode* leaves = tree->leafNodes;
#if R3_TREE_HEURISTIC == 0
	r3Vec3* leafCenters = tree->leafCenters;
#else
	r3AABB* leafBoxes = tree->leafBoxes;
#endif

	// Gather build leaves. A marked internal node is descended and abandoned in the old array.
	// Everything else is a build leaf, kept subtrees included. A leaf root, or an unmarked root
	// on an unordered array, is the one build leaf.
	int leafCount = 0;
	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	if ( r3IsLeaf( root ) == false && ( fullBuild || r3IsNodeMoved( root ) ) )
	{
		stack[stackCount++] = r3GetLeftChild( root );
	}
	else
	{
		r3TreeNode node = *root;
		if ( fullBuild == false )
		{
			node.flagIndex &= ~R3_MOVED_NODE;
		}
		leafIndices[0] = 0;
		leaves[0] = node;
#if R3_TREE_HEURISTIC == 0
		leafCenters[0] = r3AABB_Center( node.aabb );
#else
		leafBoxes[0] = node.aabb;
#endif
		leafCount = 1;
	}

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		for ( int i = 0; i < 2; ++i )
		{
			r3TreeNode node = nodes[pair + i];
			if ( r3IsLeaf( &node ) == false && ( fullBuild || r3IsNodeMoved( &node ) ) )
			{
				// todo fail gracefully if the stack runs out in release
				R3_ASSERT( stackCount < R3_TREE_STACK_SIZE );
				stack[stackCount++] = r3GetLeftChild( &node );
				continue;
			}

			if ( fullBuild == false )
			{
				node.flagIndex &= ~R3_MOVED_NODE;
			}
			leafIndices[leafCount] = leafCount;
			leaves[leafCount] = node;
#if R3_TREE_HEURISTIC == 0
			leafCenters[leafCount] = r3AABB_Center( node.aabb );
#else
			leafBoxes[leafCount] = node.aabb;
#endif
			leafCount += 1;
		}
	}

	R3_ASSERT( 0 < leafCount && leafCount <= proxyCount );

	r3BuildTree( tree, leafCount );

	// The spare is now the tree and the old array is the spare. The build is dense, so the
	// stale tail of the old array sits above the end and is never read.
	R3_SWAP( tree->nodes, tree->swapNodes );
	tree->pairFreeList = R3_NULL_INDEX;
	tree->dfsOrdered = true;

	r3DynamicTree_Validate( tree );
	if ( fullBuild == false )
	{
		r3DynamicTree_ValidateNoMoved( tree );
	}

	return leafCount;
}

// Set the moved flag on the ancestors of the proxy. Serial use case.
void r3DynamicTree_MarkProxyMovedSerial( r3DynamicTree* tree, int proxyId )
{
	R3_VALIDATE( 0 <= proxyId && proxyId < tree->proxyCapacity );

	r3TreeNode* nodes = tree->nodes;
	const int32_t* parents = tree->parents;

	int index = tree->proxies[proxyId].node;
	R3_VALIDATE( 0 <= index && index < tree->nodeEnd );
	R3_VALIDATE( r3IsLeaf( nodes + index ) );

	while ( index != R3_NULL_INDEX )
	{
		nodes[index].flagIndex |= R3_MOVED_NODE;
		index = parents[index];
	}
}

// Update a proxy AABB and flag the ancestors as moved. Thread-safe using atomics.
void r3DynamicTree_MarkProxyMoved( r3DynamicTree* tree, int proxyId, r3AABB aabb )
{
	R3_VALIDATE( 0 <= proxyId && proxyId < tree->proxyCapacity );

	r3TreeNode* nodes = tree->nodes;
	const int32_t* parents = tree->parents;

	int index = tree->proxies[proxyId].node;
	R3_VALIDATE( 0 <= index && index < tree->nodeEnd );

	r3TreeNode* node = nodes + index;
	R3_VALIDATE( r3IsLeaf( node ) );
	R3_VALIDATE( r3AABB_Contains( node->aabb, aabb ) == false );

	// This is not raced since it is the leaf.
	node->aabb = aabb;
	node->flagIndex |= R3_MOVED_NODE;

	index = parents[index];
	while ( index != R3_NULL_INDEX )
	{
		node = nodes + index;

		// Read first to avoid the FetchOr if possible.
		if ( r3AtomicLoadU32Raw( &node->flagIndex ) & R3_MOVED_NODE )
		{
			break;
		}

		uint32_t previousFlags = r3AtomicFetchOrU32( &node->flagIndex, R3_MOVED_NODE );
		if ( previousFlags & R3_MOVED_NODE )
		{
			// Ancestor already visited.
			break;
		}

		index = parents[index];
	}
}

// Clear the moved flags from the entire tree.
void r3DynamicTree_ClearMoved( r3DynamicTree* tree )
{
	r3TreeNode* nodes = tree->nodes;

	r3TreeNode* root = nodes + R3_ROOT_NODE;
	if ( r3IsNodeMoved( root ) == false )
	{
		return;
	}

	root->flagIndex &= ~R3_MOVED_NODE;
	if ( r3IsLeaf( root ) )
	{
		return;
	}

	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = r3GetLeftChild( root );

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		for ( int i = 0; i < 2; ++i )
		{
			r3TreeNode* node = nodes + pair + i;
			if ( node->flagIndex & R3_MOVED_NODE )
			{
				node->flagIndex &= ~R3_MOVED_NODE;
				if ( r3IsLeaf( node ) == false )
				{
					if ( stackCount < R3_TREE_STACK_SIZE )
					{
						stack[stackCount++] = r3GetLeftChild( node );
					}
					else
					{
						// Bad stuff will happen if the moved flags don't get cleared.
						R3_ASSERT( stackCount < R3_TREE_STACK_SIZE );
					}
				}
			}
		}
	}
}

int r3DynamicTree_GatherMovedProxies( const r3DynamicTree* tree, int* proxyIds )
{
	const r3TreeNode* nodes = tree->nodes;
	const r3TreeNode* root = nodes + R3_ROOT_NODE;
	if ( r3IsNodeMoved( root ) == false )
	{
		return 0;
	}

	if ( r3IsLeaf( root ) )
	{
		proxyIds[0] = r3GetProxyId( root );
		return 1;
	}

	int count = 0;
	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = r3GetLeftChild( root );

	while ( stackCount > 0 )
	{
		int pair = stack[--stackCount];
		for ( int i = 0; i < 2; ++i )
		{
			const r3TreeNode* node = nodes + pair + i;
			if ( r3IsNodeMoved( node ) == false )
			{
				continue;
			}

			if ( r3IsLeaf( node ) )
			{
				proxyIds[count++] = r3GetProxyId( node );
			}
			else
			{
				if ( stackCount < R3_TREE_STACK_SIZE )
				{
					stack[stackCount++] = r3GetLeftChild( node );
				}
				else
				{
					R3_ASSERT( stackCount < R3_TREE_STACK_SIZE );
				}
			}
		}
	}

	return count;
}

// Slow refit for unit tests.
static void r3RefitSubtree( r3TreeNode* nodes, int rootIndex )
{
	r3TreeNode* root = nodes + rootIndex;
	if ( r3IsLeaf( root ) || r3IsNodeMoved( root ) == false )
	{
		return;
	}

	// Negative entries indicate deferred unions. A parent is pushed before its children so the
	// LIFO order guarantees both children are finished when the union runs.
	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	// ~0 == -1
	stack[stackCount++] = ~rootIndex;
	stack[stackCount++] = r3GetLeftChild( root );
	stack[stackCount++] = r3GetLeftChild( root ) + 1;

	while ( stackCount > 0 )
	{
		int item = stack[--stackCount];
		if ( item < 0 )
		{
			r3TreeNode* node = nodes + ~item;
			int pair = r3GetLeftChild( node );
			node->aabb = r3UnionV( nodes[pair].aabb, nodes[pair + 1].aabb );
			continue;
		}

		r3TreeNode* node = nodes + item;
		if ( r3IsLeaf( node ) || r3IsNodeMoved( node ) == false )
		{
			continue;
		}

		if ( stackCount + 3 <= R3_TREE_STACK_SIZE )
		{
			int pair = r3GetLeftChild( node );
			stack[stackCount++] = ~item;
			stack[stackCount++] = pair;
			stack[stackCount++] = pair + 1;
		}
		else
		{
			R3_ASSERT( stackCount + 3 <= R3_TREE_STACK_SIZE );
		}
	}
}

void r3DynamicTree_Refit( r3DynamicTree* tree )
{
	if ( r3HasTreeMoved( tree ) == false )
	{
		return;
	}

	r3TreeNode* nodes = tree->nodes;

	if ( tree->dfsOrdered == false )
	{
		// This only happens in unit tests.
		r3RefitSubtree( nodes, R3_ROOT_NODE );
		return;
	}

	for ( int pair = tree->nodeEnd - 2; pair >= 0; pair -= 2 )
	{
		r3TreeNode* node = nodes + pair;
		uint32_t flags1 = node[0].flagIndex;
		uint32_t flags2 = node[1].flagIndex;

		// Did either move?
		if ( ( ( flags1 | flags2 ) & R3_MOVED_NODE ) == 0 )
		{
			continue;
		}

		// Is the node internal and moved?
		bool refit1 = ( flags1 & ( R3_LEAF_NODE | R3_MOVED_NODE ) ) == R3_MOVED_NODE;
		bool refit2 = ( flags2 & ( R3_LEAF_NODE | R3_MOVED_NODE ) ) == R3_MOVED_NODE;

		// If the node needs a refit then get the child index. Otherwise use a valid dummy index.
		// The store function won't actually modify the node at the dummy index. This
		// avoids an unpredictable branch. SIMD FTW.
		int children1 = refit1 ? (int)( flags1 & R3_NODE_INDEX_MASK ) : pair;
		int children2 = refit2 ? (int)( flags2 & R3_NODE_INDEX_MASK ) : pair;

		// Conditionally store the union.
		r3StoreAABBV( &node[0].aabb, r3UnionPairV( nodes + children1 ), refit1 );
		r3StoreAABBV( &node[1].aabb, r3UnionPairV( nodes + children2 ), refit2 );
	}
}

static FILE* r3OpenTreeFile( const char* fileName, const char* mode )
{
	FILE* file = NULL;

#if defined( _MSC_VER )
	errno_t e = fopen_s( &file, fileName, mode );
	if ( e != 0 )
	{
		return NULL;
	}
#else
	file = fopen( fileName, mode );
	if ( file == NULL )
	{
		return NULL;
	}
#endif

	return file;
}

void r3DynamicTree_Save( const r3DynamicTree* tree, const char* fileName )
{
	if ( tree->nodes == NULL || tree->parents == NULL || tree->proxies == NULL )
	{
		return;
	}

	FILE* file = r3OpenTreeFile( fileName, "wb" );
	if ( file == NULL )
	{
		return;
	}

	// Copy to allow setting some fields to zero
	r3DynamicTree temp = *tree;

	// Zero pointers and temp data
	temp.nodes = NULL;
	temp.parents = NULL;
	temp.proxies = NULL;
	temp.swapNodes = NULL;
	temp.leafIndices = NULL;
	temp.leafNodes = NULL;
	temp.leafBoxes = NULL;
	temp.leafCenters = NULL;
	temp.binIndices = NULL;
	temp.rebuildCapacity = 0;

	temp.nodeCapacity = tree->nodeEnd;

	fwrite( &temp, sizeof( r3DynamicTree ), 1, file );

	if ( tree->nodeEnd > 0 )
	{
		fwrite( tree->nodes, sizeof( r3TreeNode ), tree->nodeEnd, file );
		fwrite( tree->parents, sizeof( int32_t ), tree->nodeEnd, file );
	}

	if ( tree->proxyCapacity > 0 )
	{
		fwrite( tree->proxies, sizeof( r3TreeProxy ), tree->proxyCapacity, file );
	}

	fclose( file );
}

r3DynamicTree r3DynamicTree_Load( const char* fileName, float scale )
{
	r3DynamicTree tree = { 0 };

	FILE* file = r3OpenTreeFile( fileName, "rb" );
	if ( file == NULL )
	{
		return tree;
	}

	int readCount = (int)fread( &tree, sizeof( r3DynamicTree ), 1, file );
	if ( readCount != 1 )
	{
		fclose( file );
		memset( &tree, 0, sizeof( r3DynamicTree ) );
		return tree;
	}

	if ( tree.version != R3_DYNAMIC_TREE_VERSION )
	{
		fclose( file );
		memset( &tree, 0, sizeof( r3DynamicTree ) );
		return tree;
	}

	tree.nodes = NULL;
	tree.parents = NULL;
	tree.proxies = NULL;
	tree.swapNodes = NULL;
	tree.leafIndices = NULL;
	tree.leafNodes = NULL;
	tree.leafBoxes = NULL;
	tree.leafCenters = NULL;
	tree.binIndices = NULL;
	tree.rebuildCapacity = 0;

	bool ok = tree.nodeCapacity >= 2 && tree.proxyCapacity >= 1 && ( tree.nodeEnd & 1 ) == 0 && tree.nodeEnd >= 2 &&
			  tree.nodeEnd <= tree.nodeCapacity;

	if ( ok )
	{
		tree.nodes = (r3TreeNode*)r3Alloc( tree.nodeCapacity * sizeof( r3TreeNode ) );
		tree.parents = (int32_t*)r3Alloc( tree.nodeCapacity * sizeof( int32_t ) );
		tree.proxies = (r3TreeProxy*)r3Alloc( tree.proxyCapacity * sizeof( r3TreeProxy ) );

		ok = (int)fread( tree.nodes, sizeof( r3TreeNode ), tree.nodeCapacity, file ) == tree.nodeCapacity;
		ok = ok && (int)fread( tree.parents, sizeof( int32_t ), tree.nodeCapacity, file ) == tree.nodeCapacity;
		ok = ok && (int)fread( tree.proxies, sizeof( r3TreeProxy ), tree.proxyCapacity, file ) == tree.proxyCapacity;
	}

	if ( ok == false )
	{
		r3Free( tree.nodes, tree.nodeCapacity * sizeof( r3TreeNode ) );
		r3Free( tree.parents, tree.nodeCapacity * sizeof( int32_t ) );
		r3Free( tree.proxies, tree.proxyCapacity * sizeof( r3TreeProxy ) );
		fclose( file );
		memset( &tree, 0, sizeof( r3DynamicTree ) );
		return tree;
	}

	// An empty node has infinite bounds, so the scale has to skip it.
	for ( int i = 0; i < tree.nodeEnd; ++i )
	{
		r3TreeNode* node = tree.nodes + i;
		if ( r3IsEmptyNode( node ) )
		{
			continue;
		}

		node->aabb.lowerBound = r3MulSV( scale, node->aabb.lowerBound );
		node->aabb.upperBound = r3MulSV( scale, node->aabb.upperBound );
	}

	fclose( file );

	return tree;
}
