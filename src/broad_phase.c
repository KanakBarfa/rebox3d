// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "broad_phase.h"

#include "aabb.h"
#include "arena_allocator.h"
#include "body.h"
#include "compound.h"
#include "contact.h"
#include "core.h"
#include "dynamic_tree.h"
#include "parallel_for.h"
#include "physics_world.h"
#include "platform.h"
#include "qsort.h"
#include "shape.h"
#include "simd.h"

#include <stdbool.h>
#include <string.h>

void r3CreateBroadPhase( r3BroadPhase* bp, const r3Capacity* capacity )
{
	_Static_assert( r3_bodyTypeCount == 3, "must be three body types" );

	bp->pairSet = r3CreateSet( r3MaxInt( 32, 2 * capacity->contactCount ) );

	int staticCapacity = r3MaxInt( 16, capacity->staticShapeCount );
	bp->trees[r3_staticBody] = r3DynamicTree_Create( staticCapacity );

	int kinematicCapacity = 16;
	bp->trees[r3_kinematicBody] = r3DynamicTree_Create( kinematicCapacity );

	int dynamicCapacity = r3MaxInt( 16, capacity->dynamicShapeCount );
	bp->trees[r3_dynamicBody] = r3DynamicTree_Create( dynamicCapacity );

	bp->movedSiblings = NULL;
}

void r3DestroyBroadPhase( r3BroadPhase* bp )
{
	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3DynamicTree_Destroy( bp->trees + i );
	}

	r3DestroySet( &bp->pairSet );

	memset( bp, 0, sizeof( r3BroadPhase ) );
}

int r3BroadPhase_CreateProxy( r3BroadPhase* bp, r3BodyType proxyType, r3AABB aabb, uint64_t categoryBits, int shapeIndex,
							  bool forcePairCreation )
{
	R3_ASSERT( 0 <= proxyType && proxyType < r3_bodyTypeCount );

	bool mark = ( proxyType != r3_staticBody || forcePairCreation );

	int proxyId = r3CreateTreeProxyInternal( bp->trees + proxyType, aabb, categoryBits, shapeIndex, mark );
	int proxyKey = R3_PROXY_KEY( proxyId, proxyType );
	return proxyKey;
}

void r3BroadPhase_DestroyProxy( r3BroadPhase* bp, int proxyKey )
{
	r3BodyType proxyType = R3_PROXY_TYPE( proxyKey );
	int proxyId = R3_PROXY_ID( proxyKey );

	R3_ASSERT( 0 <= proxyType && proxyType < r3_bodyTypeCount );
	r3DynamicTree_DestroyProxy( bp->trees + proxyType, proxyId );
}

void r3BroadPhase_MoveProxy( r3BroadPhase* bp, int proxyKey, r3AABB aabb )
{
	r3BodyType proxyType = R3_PROXY_TYPE( proxyKey );
	int proxyId = R3_PROXY_ID( proxyKey );

	bool mark = true;
	r3DynamicTree_MoveProxyInternal( bp->trees + proxyType, proxyId, aabb, mark );
}

// Gather the sibling pairs with a moved node. This is done serially, it is cache friendly.
static int r3GatherMovedSiblings( const r3DynamicTree* tree, int* pairIndices )
{
	const r3TreeNode* nodes = tree->nodes;
	int nodeEnd = tree->nodeEnd;

	int count = 0;

	// Skip the root.
	for ( int pair = 2; pair < nodeEnd; pair += 2 )
	{
		// Push when either sibling moved.
		if ( ( nodes[pair].flagIndex | nodes[pair + 1].flagIndex ) & R3_MOVED_NODE )
		{
			pairIndices[count++] = pair;
		}
	}

	return count;
}

#define R3_CANDIDATE_BATCH 32

typedef struct r3CandidatePair
{
	int shapeIdA;
	int shapeIdB;
} r3CandidatePair;

typedef struct r3PairContext
{
	r3World* world;
	r3Array( uint64_t ) * pairKeys;
	r3CandidatePair batch[R3_CANDIDATE_BATCH];
	int batchCount;

	// Compound shapes are static only, so only the static cross pass can meet one. Elsewhere
	// this stays false and the batch never reads a shape type.
	bool checkCompounds;
} r3PairContext;

typedef struct r3NodePair
{
	r3TreeNode a;
	r3TreeNode b;
} r3NodePair;

typedef struct r3IndexPair
{
	int a, b;
} r3IndexPair;

static inline void r3PrefetchHash( r3HashSet* set, uint32_t hash )
{
	uint32_t capacity = set->capacity;
	uint32_t index = hash & ( capacity - 1 );
	r3Prefetch( set->items + index );
}

// The shape pair gauntlet. Everything here is a property of the pair, not of a compound child,
// so a compound runs it once for the whole pair.
static bool r3ShouldCreatePair( r3World* world, int shapeIdA, int shapeIdB )
{
	r3Shape* shapeA = r3Array_Get( world->shapes, shapeIdA );
	r3Shape* shapeB = r3Array_Get( world->shapes, shapeIdB );

	int bodyIdA = shapeA->bodyId;
	int bodyIdB = shapeB->bodyId;

	// Are the shapes on the same body?
	if ( bodyIdA == bodyIdB )
	{
		return false;
	}

	// Sensors are handled elsewhere
	if ( shapeA->sensorIndex != R3_NULL_INDEX || shapeB->sensorIndex != R3_NULL_INDEX )
	{
		return false;
	}

	if ( r3ShouldShapesCollide( shapeA->filter, shapeB->filter ) == false )
	{
		return false;
	}

	// Does a joint override collision?
	r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );
	if ( r3ShouldBodiesCollide( world, bodyA, bodyB ) == false )
	{
		return false;
	}

	// Custom user filter
	if ( ( shapeA->flags & r3_enableCustomFiltering ) || ( shapeB->flags & r3_enableCustomFiltering ) )
	{
		r3CustomFilterFcn* customFilterFcn = world->customFilterFcn;
		if ( customFilterFcn != NULL )
		{
			r3ShapeId idA = { shapeIdA + 1, world->worldId, shapeA->generation };
			r3ShapeId idB = { shapeIdB + 1, world->worldId, shapeB->generation };
			if ( customFilterFcn( idA, idB, world->customFilterContext ) == false )
			{
				return false;
			}
		}
	}

	return true;
}

typedef struct r3CompoundPairContext
{
	r3PairContext* pairContext;
	r3HashSet* pairSet;
	int compoundShapeId;
	int otherShapeId;
} r3CompoundPairContext;

static bool r3CompoundChildCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	r3CompoundPairContext* compoundContext = context;
	int childIndex = (int)userData;

	uint64_t key = r3ShapePairKey( compoundContext->compoundShapeId, compoundContext->otherShapeId, childIndex );
	if ( r3ContainsKey( compoundContext->pairSet, key ) == false )
	{
		r3Array_Push( *compoundContext->pairContext->pairKeys, key );
	}

	return true;
}

// One of the two shapes is a compound, so the pair becomes one pair per overlapping child. The
// child boxes live in the compound frame, so the other shape's box has to be demoted and pulled
// into that frame first.
static void r3EmitCompoundPairs( r3PairContext* context, int compoundShapeId, int otherShapeId )
{
	r3World* world = context->world;

	r3Shape* compoundShape = r3Array_Get( world->shapes, compoundShapeId );
	r3Shape* otherShape = r3Array_Get( world->shapes, otherShapeId );

	int otherProxyKey = otherShape->proxyKey;
	R3_ASSERT( otherProxyKey != R3_NULL_INDEX );
	r3AABB otherAABB =
		r3DynamicTree_GetAABB( world->broadPhase.trees + R3_PROXY_TYPE( otherProxyKey ), R3_PROXY_ID( otherProxyKey ) );

	// Query bounds are float world space, so the demoted transform is the matching float frame
	r3Transform compoundTransform = r3ToRelativeTransform( r3GetBodyTransform( world, compoundShape->bodyId ), r3Pos_zero );
	r3AABB localAABB = r3AABB_Transform( r3InvertTransform( compoundTransform ), otherAABB );

	r3CompoundPairContext compoundContext = {
		.pairContext = context,
		.pairSet = &world->broadPhase.pairSet,
		.compoundShapeId = compoundShapeId,
		.otherShapeId = otherShapeId,
	};

	int startCount = context->pairKeys->count;

	r3TreeView view = r3GetCompoundTreeView( compoundShape->compound );
	r3TreeView_Query( &view, localAABB, R3_DEFAULT_MASK_BITS, false, r3CompoundChildCallback, &compoundContext );

	if ( context->pairKeys->count > startCount && r3ShouldCreatePair( world, compoundShapeId, otherShapeId ) == false )
	{
		r3Array_Resize( *context->pairKeys, startCount );
	}
}

static void r3FlushCandidatePairs( r3PairContext* context )
{
	r3World* world = context->world;
	r3BroadPhase* bp = &world->broadPhase;

	int count1 = context->batchCount;
	context->batchCount = 0;

	r3CandidatePair plain[R3_CANDIDATE_BATCH];
	int plainCount = 0;

	if ( context->checkCompounds )
	{
		// A compound expands into one pair per child, so its key is not known yet and it cannot
		// ride the batched cull below.
		const r3Shape* shapes = world->shapes.data;
		for ( int i = 0; i < count1; ++i )
		{
			r3CandidatePair candidate = context->batch[i];
			bool compoundA = shapes[candidate.shapeIdA].type == r3_compoundShape;
			bool compoundB = shapes[candidate.shapeIdB].type == r3_compoundShape;

			if ( compoundA )
			{
				// Compound versus compound is not supported
				R3_ASSERT( compoundB == false );
				r3EmitCompoundPairs( context, candidate.shapeIdA, candidate.shapeIdB );
			}
			else if ( compoundB )
			{
				r3EmitCompoundPairs( context, candidate.shapeIdB, candidate.shapeIdA );
			}
			else
			{
				plain[plainCount] = candidate;
				plainCount += 1;
			}
		}
	}
	else
	{
		memcpy( plain, context->batch, count1 * sizeof( r3CandidatePair ) );
		plainCount = count1;
	}

	// Prefetch hash set entries. Less than 1% gain in Box2D but the 3D shape is fatter.
	uint64_t keys[R3_CANDIDATE_BATCH];
	uint32_t hashes[R3_CANDIDATE_BATCH];
	for ( int i = 0; i < plainCount; ++i )
	{
		keys[i] = r3ShapePairKey( plain[i].shapeIdA, plain[i].shapeIdB, 0 );
		hashes[i] = r3KeyHash( keys[i] );
		r3PrefetchHash( &bp->pairSet, hashes[i] );
	}

	// Cull existing pairs.
	r3CandidatePair candidates[R3_CANDIDATE_BATCH];
	int count2 = 0;
	for ( int i = 0; i < plainCount; ++i )
	{
		if ( r3ContainsHashedKey( &bp->pairSet, keys[i], hashes[i] ) == false )
		{
			candidates[count2] = plain[i];
			keys[count2] = keys[i];
			count2 += 1;
		}
	}

	// Prefetch shapes.
	const r3Shape* shapes = world->shapes.data;
	for ( int i = 0; i < count2; ++i )
	{
		r3Prefetch( shapes + candidates[i].shapeIdA );
		r3Prefetch( shapes + candidates[i].shapeIdB );
	}

	// Filter candidates.
	for ( int i = 0; i < count2; ++i )
	{
		if ( r3ShouldCreatePair( world, candidates[i].shapeIdA, candidates[i].shapeIdB ) )
		{
			// The pair passed the gauntlet. A new contact will be created.
			r3Array_Push( *context->pairKeys, keys[i] );
		}
	}
}

R3_FORCE_INLINE void r3AddCandidatePair( int shapeIdA, int shapeIdB, r3PairContext* context )
{
	// Follow shape index order.
	r3CandidatePair* candidate = context->batch + context->batchCount;
	candidate->shapeIdA = r3MinInt( shapeIdA, shapeIdB );
	candidate->shapeIdB = r3MaxInt( shapeIdA, shapeIdB );
	context->batchCount += 1;
	if ( context->batchCount == R3_CANDIDATE_BATCH )
	{
		r3FlushCandidatePairs( context );
	}
}

// Did either move and if so do they overlap?
R3_FORCE_INLINE bool r3TestPair( const r3TreeNode* a, const r3TreeNode* b )
{
	if ( ( ( a->flagIndex | b->flagIndex ) & R3_MOVED_NODE ) == 0 )
	{
		return false;
	}

	return r3OverlapV( &a->aabb, &b->aabb );
}

static void r3CollideProxyAndSubtree( const r3TreeNode* proxy, const r3TreeNode* nodes, int pair, r3PairContext* context )
{
	uint32_t proxyMark = proxy->flagIndex & R3_MOVED_NODE;
	r3AABBV boxv = r3LoadAABBV( &proxy->aabb );
	int shapeId = proxy->shapeIndex;

	int stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;
	stack[stackCount++] = pair;

	while ( stackCount > 0 )
	{
		pair = stack[--stackCount];
		for ( int i = 0; i < 2; ++i )
		{
			const r3TreeNode* node = nodes + pair + i;
			if ( ( ( node->flagIndex | proxyMark ) & R3_MOVED_NODE ) == 0 )
			{
				continue;
			}

			if ( r3OverlapNode( boxv, node ) == false )
			{
				continue;
			}

			if ( r3IsLeaf( node ) )
			{
				r3AddCandidatePair( shapeId, node->shapeIndex, context );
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
}

// Helper for r3CollideCrossPairs to avoid code duplication.
R3_FORCE_INLINE void r3VisitPair( const r3TreeNode* arrayA, const r3TreeNode* arrayB, const r3TreeNode* nodeA,
								  const r3TreeNode* nodeB, r3IndexPair* stack, int* stackCount, r3PairContext* context )
{
	if ( r3TestPair( nodeA, nodeB ) == false )
	{
		return;
	}

	bool leafA = r3IsLeaf( nodeA );
	bool leafB = r3IsLeaf( nodeB );
	if ( leafA && leafB )
	{
		r3AddCandidatePair( nodeA->shapeIndex, nodeB->shapeIndex, context );
	}
	else if ( leafA )
	{
		r3CollideProxyAndSubtree( nodeA, arrayB, r3GetLeftChild( nodeB ), context );
	}
	else if ( leafB )
	{
		r3CollideProxyAndSubtree( nodeB, arrayA, r3GetLeftChild( nodeA ), context );
	}
	else
	{
		if ( *stackCount < R3_TREE_STACK_SIZE )
		{
			stack[*stackCount] = R3_LITERAL( r3IndexPair ){ .a = r3GetLeftChild( nodeA ), .b = r3GetLeftChild( nodeB ) };
			*stackCount += 1;
		}
		else
		{
			R3_ASSERT( *stackCount < R3_TREE_STACK_SIZE );
		}
	}
}

// This collides two sub-trees against each other. They can live in the same dynamic tree.
// This can only generate pairs cross sub-tree, but not within a sub-tree. This fact means
// this does not generate duplicate pairs.
// For example consider the full binary tree A (B (D  E) C (F G))
// Colliding children of A (B and C) can give pairs (D,F) (D,G) (E,F) and (E,G).
// Then colliding children of B can give the pair (D,E) and for C (F,G).
// So no duplicates even when used for self-collision.
// Whenever a proxy is moved, the flag is propagated up the hierarchy to the root. So
// self collision gathers all those moved internal nodes and collides their subtrees together.
// See Real-time collision detection section 6.3.2. This is faster than querying every moved
// proxy against the whole tree. Scaling is linear instead of linear * log.
// Many other physics engines do this (Bepu, Rapier, etc). So nothing new here.
static void r3CollideCrossPairs( const r3TreeNode* arrayA, const r3TreeNode* arrayB, const r3TreeNode* subtreeA,
								 const r3TreeNode* subtreeB, r3PairContext* context )
{
	r3IndexPair stack[R3_TREE_STACK_SIZE];
	int stackCount = 0;

	// Seed the stack.
	r3VisitPair( arrayA, arrayB, subtreeA, subtreeB, stack, &stackCount, context );

	while ( stackCount > 0 )
	{
		r3IndexPair pair = stack[--stackCount];
		for ( int i = 0; i < 2; ++i )
		{
			for ( int j = 0; j < 2; ++j )
			{
				r3VisitPair( arrayA, arrayB, arrayA + pair.a + i, arrayB + pair.b + j, stack, &stackCount, context );
			}
		}
	}
}

// This takes moved internal nodes and collides their sub-trees against each other.
static void r3SelfPairsTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( self_pairs, "Self", r3_colorCoral, true );

	r3World* world = context;
	r3BroadPhase* bp = &world->broadPhase;
	const r3DynamicTree* tree = bp->trees + r3_dynamicBody;
	const r3TreeNode* nodes = tree->nodes;
	const int* siblingIndices = bp->movedSiblings;

	r3PairContext pairContext = {
		.world = world,
		.pairKeys = &world->taskContexts.data[workerIndex].pairKeys,
	};

	for ( int i = startIndex; i < endIndex; ++i )
	{
		int nodeIndex = siblingIndices[i];
		r3CollideCrossPairs( nodes, nodes, nodes + nodeIndex, nodes + nodeIndex + 1, &pairContext );
	}

	r3FlushCandidatePairs( &pairContext );

	r3TracyCZoneEnd( self_pairs );
}

#define R3_CROSS_SEED_COUNT 64
_Static_assert( ( R3_CROSS_SEED_COUNT & ( R3_CROSS_SEED_COUNT - 1 ) ) == 0, "must be power of 2" );

// This does a serial cross-tree breadth first search until the queue is full. Then it returns
// the queue pairs as seeds for a parallel search.
static int r3GatherCrossSeeds( const r3DynamicTree* treeA, const r3DynamicTree* treeB, r3NodePair* seeds )
{
	const r3TreeNode* nodesA = treeA->nodes;
	const r3TreeNode* nodesB = treeB->nodes;

	// Breadth-first search from the two roots as one pair. An empty tree has a sentinel root that
	// survives nothing.
	r3NodePair queue[2 * R3_CROSS_SEED_COUNT];
	int mask = 2 * R3_CROSS_SEED_COUNT - 1;
	int head = 0;
	int tail = 0;

	const r3TreeNode* rootA = nodesA + R3_ROOT_NODE;
	const r3TreeNode* rootB = nodesB + R3_ROOT_NODE;
	if ( r3TestPair( rootA, rootB ) )
	{
		queue[tail & mask] = R3_LITERAL( r3NodePair ){ .a = *rootA, .b = *rootB };
		tail += 1;
	}

	int seedCount = 0;
	while ( head < tail && seedCount + ( tail - head ) + 3 < R3_CROSS_SEED_COUNT )
	{
		r3NodePair pair = queue[head & mask];
		head += 1;

		if ( r3IsLeaf( &pair.a ) || r3IsLeaf( &pair.b ) )
		{
			seeds[seedCount++] = pair;
			continue;
		}

		const r3TreeNode* a = nodesA + r3GetLeftChild( &pair.a );
		const r3TreeNode* b = nodesB + r3GetLeftChild( &pair.b );

		// Nodes have two children each, so four combinations.
		for ( int i = 0; i < 2; ++i )
		{
			for ( int j = 0; j < 2; ++j )
			{
				if ( r3TestPair( a + i, b + j ) )
				{
					queue[tail & mask] = R3_LITERAL( r3NodePair ){ a[i], b[j] };
					tail += 1;
				}
			}
		}
	}

	while ( head < tail )
	{
		seeds[seedCount] = queue[head & mask];
		seedCount += 1;
		head += 1;
	}

	return seedCount;
}

typedef struct r3CrossContext
{
	r3World* world;
	const r3NodePair* seeds;
	int staticSeedCount;
	bool checkCompounds;
} r3CrossContext;

static void r3CrossPairsTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( cross_pairs, "Cross", r3_colorCoral, true );

	r3CrossContext* crossContext = context;
	r3World* world = crossContext->world;
	r3BroadPhase* bp = &world->broadPhase;
	const r3TreeNode* staticNodes = bp->trees[r3_staticBody].nodes;
	const r3TreeNode* kinematicNodes = bp->trees[r3_kinematicBody].nodes;
	const r3TreeNode* dynamicNodes = bp->trees[r3_dynamicBody].nodes;

	r3PairContext pairContext = {
		.world = world,
		.pairKeys = &world->taskContexts.data[workerIndex].pairKeys,
	};

	// Static seeds come first, so the two passes are contiguous sub-ranges. The batch is drained
	// between them because only the static pass can meet a compound.
	int staticEnd = r3MinInt( endIndex, crossContext->staticSeedCount );

	pairContext.checkCompounds = crossContext->checkCompounds;
	for ( int i = startIndex; i < staticEnd; ++i )
	{
		r3NodePair seed = crossContext->seeds[i];
		r3CollideCrossPairs( dynamicNodes, staticNodes, &seed.a, &seed.b, &pairContext );
	}
	r3FlushCandidatePairs( &pairContext );

	pairContext.checkCompounds = false;
	for ( int i = r3MaxInt( startIndex, crossContext->staticSeedCount ); i < endIndex; ++i )
	{
		r3NodePair seed = crossContext->seeds[i];
		r3CollideCrossPairs( dynamicNodes, kinematicNodes, &seed.a, &seed.b, &pairContext );
	}
	r3FlushCandidatePairs( &pairContext );

	r3TracyCZoneEnd( cross_pairs );
}

static void r3UpdateTreesTask( void* context )
{
	r3TracyCZoneNC( tree_task, "Rebuild Trees", r3_colorFireBrick, true );

	r3World* world = (r3World*)context;
	float previousScale = r3SetLengthUnitsOverride( world->replayLengthScale );
	r3DynamicTree_Rebuild( world->broadPhase.trees + r3_dynamicBody, false );
	r3DynamicTree_Rebuild( world->broadPhase.trees + r3_kinematicBody, false );
	r3SetLengthUnitsOverride( previousScale );

	r3TracyCZoneEnd( tree_task );
}

// Task that can be done in parallel with the narrow-phase
// - rebuild the collision tree for dynamic and kinematic bodies to keep their query performance good
static void r3EnqueueTreeUpdate( r3World* world )
{
	if ( world->taskCount < R3_MAX_TASKS )
	{
		world->userTreeTask = world->enqueueTaskFcn( &r3UpdateTreesTask, world, world->userTaskContext, "rebuild tree" );
		world->taskCount += 1;
		world->activeTaskCount += world->userTreeTask == NULL ? 0 : 1;
	}
	else
	{
		world->userTreeTask = NULL;
		r3UpdateTreesTask( world );
	}
}

void r3UpdateBroadPhasePairs( r3World* world )
{
	r3BroadPhase* bp = &world->broadPhase;

	bool needUpdate = r3HasTreeMoved( bp->trees + r3_staticBody );
	needUpdate = needUpdate || r3NeedsRebuild( bp->trees + r3_kinematicBody );
	needUpdate = needUpdate || r3NeedsRebuild( bp->trees + r3_dynamicBody );

	if ( needUpdate == false )
	{
		return;
	}

	r3TracyCZoneNC( update_pairs, "Find Pairs", r3_colorMediumSlateBlue, true );

	r3Stack* alloc = &world->stack;

	for ( int i = 0; i < world->workerCount; ++i )
	{
		r3Array_Clear( world->taskContexts.data[i].pairKeys );
	}

	// Generate pairs by querying the dynamic body tree against itself and against
	// the kinematic and static trees.
	{
		// Get the sibling pairs of the dynamic body tree that have moved.
		const r3DynamicTree* dynamicTree = bp->trees + r3_dynamicBody;
		int pairCapacity = r3MaxInt( dynamicTree->nodeEnd / 2, 1 );
		bp->movedSiblings = r3StackAlloc( alloc, pairCapacity * sizeof( int ), "moved pairs" );
		int dynamicMoveCount = r3GatherMovedSiblings( dynamicTree, bp->movedSiblings );

		// Get seeds for colliding against the static and kinematic trees.
		r3NodePair crossSeeds[2 * R3_CROSS_SEED_COUNT];
		int staticSeedCount = r3GatherCrossSeeds( dynamicTree, bp->trees + r3_staticBody, crossSeeds );
		R3_ASSERT( staticSeedCount <= R3_CROSS_SEED_COUNT );
		int kinematicSeedCount = r3GatherCrossSeeds( dynamicTree, bp->trees + r3_kinematicBody, crossSeeds + staticSeedCount );
		R3_ASSERT( kinematicSeedCount <= R3_CROSS_SEED_COUNT );
		int crossMoveCount = staticSeedCount + kinematicSeedCount;

		// Collide the dynamic body tree against the static and kinematic trees.
		r3CrossContext crossContext = {
			.world = world,
			.seeds = crossSeeds,
			.staticSeedCount = staticSeedCount,
			.checkCompounds = world->compoundShapeCount > 0,
		};
		r3ParallelFor( world, &r3CrossPairsTask, crossMoveCount, 1, &crossContext, "cross pairs" );

		// Collide the dynamic body tree against itself.
		r3ParallelFor( world, &r3SelfPairsTask, dynamicMoveCount, 64, world, "self pairs" );
	}

	r3DynamicTree_ClearMoved( bp->trees + r3_staticBody );

	r3TracyCZoneEnd( update_pairs );

	r3TracyCZoneNC( create_contacts, "Create Contacts", r3_colorCoral, true );

	// Update stale trees.
	r3EnqueueTreeUpdate( world );

	// Pairs arrive in deterministic order but scrambled relative to body and shape order.
	// Sorting them here improves solver performance and makes contact order independent of
	// tree structure.
	int pairCount = 0;
	for ( int i = 0; i < world->workerCount; ++i )
	{
		pairCount += world->taskContexts.data[i].pairKeys.count;
	}

	uint64_t* pairKeys = r3StackAlloc( alloc, r3MaxInt( pairCount, 1 ) * sizeof( uint64_t ), "pair keys" );
	int keyCount = 0;
	for ( int i = 0; i < world->workerCount; ++i )
	{
		const r3Array( uint64_t )* workerKeys = &world->taskContexts.data[i].pairKeys;
		if ( workerKeys->count > 0 )
		{
			memcpy( pairKeys + keyCount, workerKeys->data, workerKeys->count * sizeof( uint64_t ) );
			keyCount += workerKeys->count;
		}
	}

	R3_ASSERT( keyCount == pairCount );

	{
#define LESS( i, j ) ( pairKeys[(int)( i )] < pairKeys[(int)( j )] )
#define SWAP( i, j )                                                                                                             \
	do                                                                                                                           \
	{                                                                                                                            \
		uint64_t tmp_ = pairKeys[(int)( i )];                                                                                    \
		pairKeys[(int)( i )] = pairKeys[(int)( j )];                                                                             \
		pairKeys[(int)( j )] = tmp_;                                                                                             \
	}                                                                                                                            \
	while ( 0 )

		QSORT( pairCount, LESS, SWAP );

#undef LESS
#undef SWAP
	}

	for ( int i = 0; i < keyCount; ++i )
	{
		uint64_t key = pairKeys[i];

		// The traversal is cross subtree and the seeds are disjoint, so a duplicate key means a
		// real bug. Trap it in a validation build, and skip rather than double add to the pair
		// set, which a later destroy would then remove once.
		bool duplicate = i > 0 && key == pairKeys[i - 1];
		R3_VALIDATE( duplicate == false );
		if ( duplicate )
		{
			continue;
		}

		int shapeIdA = (int)( ( key >> ( 64 - R3_SHAPE_POWER ) ) & R3_SHAPE_MASK );
		int shapeIdB = (int)( ( key >> ( 64 - 2 * R3_SHAPE_POWER ) ) & R3_SHAPE_MASK );
		int childIndex = (int)( key & R3_CHILD_MASK );

		r3Shape* shapeA = r3Array_Get( world->shapes, shapeIdA );
		r3Shape* shapeB = r3Array_Get( world->shapes, shapeIdB );

		r3CreateContact( world, shapeA, shapeB, childIndex );
	}

	r3StackFree( alloc, pairKeys );

	r3StackFree( alloc, bp->movedSiblings );
	bp->movedSiblings = NULL;

	r3ValidateSolverSets( world );

	r3TracyCZoneEnd( create_contacts );
}

bool r3BroadPhase_TestOverlap( const r3BroadPhase* bp, int proxyKeyA, int proxyKeyB )
{
	int typeIndexA = R3_PROXY_TYPE( proxyKeyA );
	int proxyIdA = R3_PROXY_ID( proxyKeyA );
	int typeIndexB = R3_PROXY_TYPE( proxyKeyB );
	int proxyIdB = R3_PROXY_ID( proxyKeyB );

	r3AABB aabbA = r3DynamicTree_GetAABB( bp->trees + typeIndexA, proxyIdA );
	r3AABB aabbB = r3DynamicTree_GetAABB( bp->trees + typeIndexB, proxyIdB );
	return r3AABB_Overlaps( aabbA, aabbB );
}

int r3BroadPhase_GetShapeIndex( r3BroadPhase* bp, int proxyKey )
{
	int typeIndex = R3_PROXY_TYPE( proxyKey );
	int proxyId = R3_PROXY_ID( proxyKey );

	return (int)r3DynamicTree_GetUserData( bp->trees + typeIndex, proxyId );
}

void r3ValidateBroadPhase( const r3BroadPhase* bp )
{
	r3DynamicTree_Validate( bp->trees + r3_dynamicBody );
	r3DynamicTree_Validate( bp->trees + r3_kinematicBody );

	// todo validate every shape AABB is contained in tree AABB
}

void r3ValidateNoMoved( const r3BroadPhase* bp )
{
#if R3_ENABLE_VALIDATION == 1
	for ( int j = 0; j < r3_bodyTypeCount; ++j )
	{
		const r3DynamicTree* tree = bp->trees + j;
		r3DynamicTree_ValidateNoMoved( tree );
	}
#else
	R3_UNUSED( bp );
#endif
}
