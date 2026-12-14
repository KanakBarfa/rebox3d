// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "world_snapshot.h"

#include "bitset.h"
#include "body.h"
#include "broad_phase.h"
#include "compound.h"
#include "constraint_graph.h"
#include "contact.h"
#include "container.h"
#include "core.h"
#include "id_pool.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "sensor.h"
#include "shape.h"
#include "solver_set.h"
#include "table.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"
#include "rebox3d/types.h"

#include <string.h>

// Snapshot image magic 'BNS3' and version
#define R3_SNAP_MAGIC 0x33534E42u
#define R3_SNAP_VERSION_CLASSICAL 11u // world config without relativity fields
#define R3_SNAP_VERSION_SR 12u
#define R3_SNAP_VERSION 13u // queues end events for the next step

#define R3_SNAP_FLAG_VALIDATION 0x1u
#define R3_SNAP_FLAG_DOUBLE_PRECISION 0x2u

// Layout hash over all POD-copied structs + key constants.
// Changing a struct size updates this, catching ABI drift early.
static uint32_t r3ComputeLayoutHash( void )
{
	uint32_t h = 2166136261u;
#define MIX( x )                                                                                                                 \
	h ^= (uint32_t)( x );                                                                                                        \
	h *= 16777619u;
	MIX( sizeof( r3Body ) )
	MIX( sizeof( r3BodySim ) )
	MIX( sizeof( r3BodyState ) )
	MIX( sizeof( r3Shape ) )
	MIX( sizeof( r3Contact ) )
	MIX( sizeof( r3Manifold ) )
	MIX( sizeof( r3Joint ) )
	MIX( sizeof( r3JointSim ) )
	MIX( sizeof( r3Island ) )
	MIX( sizeof( r3IslandSim ) )
	MIX( sizeof( r3ContactLink ) )
	MIX( sizeof( r3JointLink ) )
	MIX( sizeof( r3Sensor ) )
	MIX( sizeof( r3Visitor ) )
	MIX( sizeof( r3SolverSet ) )
	MIX( sizeof( r3GraphColor ) )
	MIX( sizeof( r3DynamicTree ) )
	MIX( sizeof( r3TreeNode ) )
	MIX( sizeof( r3TreeProxy ) )
	MIX( sizeof( r3HullData ) )
	MIX( sizeof( r3HullVertex ) )
	MIX( sizeof( r3HullHalfEdge ) )
	MIX( sizeof( r3HullFace ) )
	MIX( sizeof( r3Plane ) )
	MIX( sizeof( r3MeshData ) )
	MIX( sizeof( r3MeshNode ) )
	MIX( sizeof( r3MeshTriangle ) )
	MIX( sizeof( r3HeightFieldData ) )
	MIX( sizeof( r3CompoundData ) )
	MIX( sizeof( r3CompoundCapsule ) )
	MIX( sizeof( r3CompoundSphere ) )
	MIX( R3_HULL_VERSION & 0xFFFFFFFFu )
	MIX( R3_HULL_VERSION >> 32 )
	MIX( R3_MESH_VERSION & 0xFFFFFFFFu )
	MIX( R3_MESH_VERSION >> 32 )
	MIX( R3_HEIGHT_FIELD_VERSION & 0xFFFFFFFFu )
	MIX( R3_HEIGHT_FIELD_VERSION >> 32 )
	MIX( R3_COMPOUND_VERSION & 0xFFFFFFFFu )
	MIX( R3_COMPOUND_VERSION >> 32 )
	MIX( sizeof( r3SetItem ) )
	MIX( sizeof( r3IdPool ) )
	MIX( sizeof( r3SurfaceMaterial ) )
	MIX( sizeof( r3ContactSpec ) )
	MIX( sizeof( r3TriangleCache ) )
	MIX( R3_GRAPH_COLOR_COUNT )
	MIX( r3_bodyTypeCount )
	MIX( sizeof( void* ) )
#undef MIX
	return h;
}

typedef struct r3SnapHeader
{
	uint32_t magic;
	uint32_t version;
	uint32_t layoutHash;
	uint32_t flags;
} r3SnapHeader;

// Bounds-checked read cursor
typedef struct r3SnapReader
{
	const uint8_t* data;
	int cursor;
	int size;
	bool ok;
} r3SnapReader;

static void r3SnapRCheck( r3SnapReader* r, int need )
{
	if ( need < 0 || (int64_t)r->cursor + (int64_t)need > (int64_t)r->size )
	{
		r->ok = false;
	}
}

static void r3SnapR_Bytes( r3SnapReader* r, void* dst, int n )
{
	r3SnapRCheck( r, n );
	if ( !r->ok )
	{
		return;
	}
	memcpy( dst, r->data + r->cursor, n );
	r->cursor += n;
}

static int r3SnapR_I32( r3SnapReader* r )
{
	int32_t v = 0;
	r3SnapR_Bytes( r, &v, 4 );
	return (int)v;
}

static uint32_t r3SnapR_U32( r3SnapReader* r )
{
	uint32_t v = 0;
	r3SnapR_Bytes( r, &v, 4 );
	return v;
}

static void r3SnapW_I32( r3RecBuffer* buf, int v )
{
	int32_t w = (int32_t)v;
	r3RecBufAppend( buf, &w, 4 );
}

static void r3SnapW_U32( r3RecBuffer* buf, uint32_t v )
{
	r3RecBufAppend( buf, &v, 4 );
}

static void r3SnapW_Bytes( r3RecBuffer* buf, const void* src, int n )
{
	r3RecBufAppend( buf, src, n );
}

// Bounds check before allocating from image
static bool r3SnapCheckCount( const r3SnapReader* r, int count, int memSize, int minStreamBytes )
{
	if ( count < 0 || memSize < 0 || minStreamBytes < 0 )
	{
		return false;
	}
	if ( memSize > 0 && count > 0x7FFFFFFF / memSize )
	{
		return false;
	}
	int64_t remaining = (int64_t)r->size - (int64_t)r->cursor;
	return (int64_t)count * (int64_t)minStreamBytes <= remaining;
}

// POD array: count + raw bytes
#define r3SerPodArray( buf, arr )                                                                                                \
	do                                                                                                                           \
	{                                                                                                                            \
		r3SnapW_I32( buf, ( arr ).count );                                                                                       \
		if ( ( arr ).count > 0 )                                                                                                 \
		{                                                                                                                        \
			r3SnapW_Bytes( buf, ( arr ).data, ( arr ).count * (int)sizeof( *( arr ).data ) );                                    \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( 0 )

#define r3DesPodArray( r, arr )                                                                                                  \
	do                                                                                                                           \
	{                                                                                                                            \
		int cnt = r3SnapR_I32( r );                                                                                              \
		int elemSize = (int)sizeof( *( arr ).data );                                                                             \
		if ( ( r )->ok && r3SnapCheckCount( r, cnt, elemSize, elemSize ) == false )                                              \
		{                                                                                                                        \
			( r )->ok = false;                                                                                                   \
		}                                                                                                                        \
		if ( ( r )->ok && cnt > 0 )                                                                                              \
		{                                                                                                                        \
			r3Array_Resize( arr, cnt );                                                                                          \
			r3SnapR_Bytes( r, ( arr ).data, cnt * elemSize );                                                                    \
		}                                                                                                                        \
		else if ( ( r )->ok )                                                                                                    \
		{                                                                                                                        \
			( arr ).count = 0;                                                                                                   \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( 0 )

// Id pool: nextIndex + freeArray
static void r3SerIdPool( r3RecBuffer* buf, const r3IdPool* pool )
{
	r3SnapW_I32( buf, pool->nextIndex );
	r3SerPodArray( buf, pool->freeArray );
}

static void r3DesIdPool( r3SnapReader* r, r3IdPool* pool )
{
	pool->nextIndex = r3SnapR_I32( r );
	r3DesPodArray( r, pool->freeArray );
}

// BitSet: blockCount + raw words
static void r3SerBitSet( r3RecBuffer* buf, const r3BitSet* bs )
{
	r3SnapW_U32( buf, bs->blockCount );
	if ( bs->blockCount > 0 )
	{
		r3SnapW_Bytes( buf, bs->bits, (int)( bs->blockCount * sizeof( uint64_t ) ) );
	}
}

static void r3DesBitSet( r3SnapReader* r, r3BitSet* bs )
{
	uint32_t blockCount = r3SnapR_U32( r );
	if ( r->ok && r3SnapCheckCount( r, (int)blockCount, (int)sizeof( uint64_t ), (int)sizeof( uint64_t ) ) == false )
	{
		r->ok = false;
	}
	r3DestroyBitSet( bs );
	if ( !r->ok )
	{
		return;
	}
	uint32_t blockCapacity = blockCount > 0 ? blockCount : 1;
	bs->bits = (uint64_t*)r3Alloc( blockCapacity * sizeof( uint64_t ) );
	memset( bs->bits, 0, blockCapacity * sizeof( uint64_t ) );
	bs->blockCapacity = blockCapacity;
	bs->blockCount = blockCount;
	if ( blockCount > 0 )
	{
		r3SnapR_Bytes( r, bs->bits, (int)( blockCount * sizeof( uint64_t ) ) );
	}
}

// HashSet: capacity + count + raw items (probe order depends on layout)
static void r3SerHashSet( r3RecBuffer* buf, const r3HashSet* hs )
{
	r3SnapW_U32( buf, hs->capacity );
	r3SnapW_U32( buf, hs->count );
	if ( hs->capacity > 0 )
	{
		r3SnapW_Bytes( buf, hs->items, (int)( hs->capacity * sizeof( r3SetItem ) ) );
	}
}

static void r3DesHashSet( r3SnapReader* r, r3HashSet* hs )
{
	uint32_t cap = r3SnapR_U32( r );
	uint32_t cnt = r3SnapR_U32( r );
	bool valid = r3SnapCheckCount( r, (int)cap, (int)sizeof( r3SetItem ), (int)sizeof( r3SetItem ) ) &&
				 ( cap & ( cap - 1 ) ) == 0 && cnt <= cap;
	if ( r->ok && valid == false && ( cap != 0 || cnt != 0 ) )
	{
		r->ok = false;
	}
	r3DestroySet( hs );
	if ( !r->ok )
	{
		return;
	}
	if ( cap > 0 )
	{
		hs->items = (r3SetItem*)r3Alloc( cap * sizeof( r3SetItem ) );
		hs->capacity = cap;
		hs->count = cnt;
		r3SnapR_Bytes( r, hs->items, (int)( cap * sizeof( r3SetItem ) ) );
	}
	else
	{
		hs->items = NULL;
		hs->capacity = 0;
		hs->count = 0;
	}
}

// DynamicTree: version, scalars, then nodes and parents to nodeEnd and proxies at capacity.
// The empty node and the free pairs are sentinels below the end and travel as they are. Only the
// stale tail above the end, the spare array and the rebuild scratch are skipped.
static void r3SerTree( r3RecBuffer* buf, const r3DynamicTree* tree )
{
	r3SnapW_Bytes( buf, &tree->version, sizeof( uint64_t ) );
	r3SnapW_I32( buf, tree->nodeEnd );
	r3SnapW_I32( buf, tree->pairFreeList );
	r3SnapW_I32( buf, tree->proxyCount );
	r3SnapW_I32( buf, tree->proxyCapacity );
	r3SnapW_I32( buf, tree->proxyFreeList );
	r3SnapW_I32( buf, tree->dfsOrdered ? 1 : 0 );
	if ( tree->nodeEnd > 0 )
	{
		r3SnapW_Bytes( buf, tree->nodes, tree->nodeEnd * (int)sizeof( r3TreeNode ) );
		r3SnapW_Bytes( buf, tree->parents, tree->nodeEnd * (int)sizeof( int32_t ) );
	}
	if ( tree->proxyCapacity > 0 )
	{
		r3SnapW_Bytes( buf, tree->proxies, tree->proxyCapacity * (int)sizeof( r3TreeProxy ) );
	}
}

static void r3DesTree( r3SnapReader* r, r3DynamicTree* tree )
{
	uint64_t version = 0;
	r3SnapR_Bytes( r, &version, sizeof( uint64_t ) );
	int nodeEnd = r3SnapR_I32( r );
	int pairFreeList = r3SnapR_I32( r );
	int proxyCount = r3SnapR_I32( r );
	int proxyCapacity = r3SnapR_I32( r );
	int proxyFreeList = r3SnapR_I32( r );
	bool dfsOrdered = r3SnapR_I32( r ) != 0;

	if ( r->ok && r3SnapCheckCount( r, nodeEnd, (int)sizeof( r3TreeNode ), (int)sizeof( r3TreeNode ) ) == false )
	{
		r->ok = false;
	}

	if ( r->ok && r3SnapCheckCount( r, proxyCapacity, (int)sizeof( r3TreeProxy ), (int)sizeof( r3TreeProxy ) ) == false )
	{
		r->ok = false;
	}

	if ( r->ok && ( nodeEnd < 2 || ( nodeEnd & 1 ) != 0 || proxyCapacity < 1 ) )
	{
		r->ok = false;
	}

	// Free existing allocation including the spare array and any rebuild scratch
	r3Free( tree->nodes, tree->nodeCapacity * (int)sizeof( r3TreeNode ) );
	r3Free( tree->parents, tree->nodeCapacity * (int)sizeof( int32_t ) );
	r3Free( tree->proxies, tree->proxyCapacity * (int)sizeof( r3TreeProxy ) );
	r3Free( tree->swapNodes, tree->nodeCapacity * (int)sizeof( r3TreeNode ) );
	r3Free( tree->leafIndices, tree->rebuildCapacity * (int)sizeof( int ) );
	r3Free( tree->leafNodes, tree->rebuildCapacity * (int)sizeof( r3TreeNode ) );
	r3Free( tree->leafBoxes, tree->rebuildCapacity * (int)sizeof( r3AABB ) );
	r3Free( tree->leafCenters, tree->rebuildCapacity * (int)sizeof( r3Vec3 ) );
	r3Free( tree->binIndices, tree->rebuildCapacity * (int)sizeof( int ) );
	tree->nodes = NULL;
	tree->parents = NULL;
	tree->proxies = NULL;
	tree->swapNodes = NULL;
	tree->leafIndices = NULL;
	tree->leafNodes = NULL;
	tree->leafBoxes = NULL;
	tree->leafCenters = NULL;
	tree->binIndices = NULL;
	tree->nodeEnd = 0;
	tree->nodeCapacity = 0;
	tree->proxyCapacity = 0;
	tree->rebuildCapacity = 0;

	if ( !r->ok )
	{
		return;
	}

	tree->version = version;
	tree->nodeEnd = nodeEnd;
	tree->nodeCapacity = nodeEnd;
	tree->pairFreeList = pairFreeList;
	tree->proxyCount = proxyCount;
	tree->proxyCapacity = proxyCapacity;
	tree->proxyFreeList = proxyFreeList;
	tree->dfsOrdered = dfsOrdered;

	tree->nodes = (r3TreeNode*)r3Alloc( nodeEnd * (int)sizeof( r3TreeNode ) );
	tree->parents = (int32_t*)r3Alloc( nodeEnd * (int)sizeof( int32_t ) );
	r3SnapR_Bytes( r, tree->nodes, nodeEnd * (int)sizeof( r3TreeNode ) );
	r3SnapR_Bytes( r, tree->parents, nodeEnd * (int)sizeof( int32_t ) );

	tree->proxies = (r3TreeProxy*)r3Alloc( proxyCapacity * (int)sizeof( r3TreeProxy ) );
	r3SnapR_Bytes( r, tree->proxies, proxyCapacity * (int)sizeof( r3TreeProxy ) );
}

// Solver set: setIndex + 4 arrays (note: contactIndices is int array, not contactSims)
static void r3SerSolverSet( r3RecBuffer* buf, const r3SolverSet* set )
{
	r3SnapW_I32( buf, set->setIndex );
	r3SerPodArray( buf, set->bodySims );
	r3SerPodArray( buf, set->bodyStates );
	r3SerPodArray( buf, set->jointSims );
	r3SerPodArray( buf, set->contactIndices );
	r3SerPodArray( buf, set->islandSims );
}

static void r3DesSolverSet( r3SnapReader* r, r3SolverSet* set )
{
	set->setIndex = r3SnapR_I32( r );
	r3DesPodArray( r, set->bodySims );
	r3DesPodArray( r, set->bodyStates );
	r3DesPodArray( r, set->jointSims );
	r3DesPodArray( r, set->contactIndices );
	r3DesPodArray( r, set->islandSims );
}

static void r3SerNames( r3RecBuffer* buf, const r3NameCache* cache )
{
	r3SnapW_I32( buf, cache->entries.count );
	int count = cache->entries.count;
	for ( int i = 0; i < count; ++i )
	{
		const r3NameEntry* entry = cache->entries.data + i;
		r3SnapW_U32( buf, entry->hash );
		r3SnapW_I32( buf, entry->length );
		r3RecBufAppend( buf, entry->name, entry->length );
	}
}

static void r3DesNames( r3SnapReader* r, r3NameCache* cache )
{
	int count = r3SnapR_I32( r );

	if ( r->ok && r3SnapCheckCount( r, count, (int)sizeof( r3NameEntry ), 8 ) == false )
	{
		r->ok = false;
	}

	if ( r->ok == false )
	{
		return;
	}

	r3Array_Reserve( cache->entries, count );
	for ( int i = 0; i < count; ++i )
	{
		uint32_t hash = r3SnapR_U32( r );
		int length = r3SnapR_I32( r );
		if ( r->ok == false || length < 0 || length > r->size - r->cursor )
		{
			r->ok = false;
			return;
		}
		char* name = r3Alloc( length + 1 );
		r3SnapR_Bytes( r, name, length );
		name[length] = 0;
		r3LoadName( cache, hash, name, length );
	}
}

// Graph color: bodySet (non-overflow only) + jointSims + convexContacts + contacts
static void r3SerGraphColor( r3RecBuffer* buf, const r3GraphColor* color, bool isOverflow )
{
	if ( !isOverflow )
	{
		r3SerBitSet( buf, &color->bodySet );
	}
	r3SerPodArray( buf, color->jointSims );
	r3SerPodArray( buf, color->convexContacts );
	r3SerPodArray( buf, color->contacts );
	// wideConstraints / manifoldConstraints / contactConstraints are transient, not serialized
}

static void r3DesGraphColor( r3SnapReader* r, r3GraphColor* color, bool isOverflow )
{
	if ( !isOverflow )
	{
		r3DesBitSet( r, &color->bodySet );
	}
	r3DesPodArray( r, color->jointSims );
	r3DesPodArray( r, color->convexContacts );
	r3DesPodArray( r, color->contacts );
	// Transient pointers left at NULL/0 from shell
}

// World simulation scalars (never host/callback/worker state)
static void r3SerWorldConfig( r3RecBuffer* buf, const r3World* world )
{
	r3SnapW_Bytes( buf, &world->gravity, sizeof( r3Vec3 ) );
	r3SnapW_Bytes( buf, &world->hitEventThreshold, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->restitutionThreshold, sizeof( float ) );
	r3SnapW_I32( buf, world->restitutionIterations );
	r3SnapW_Bytes( buf, &world->maxLinearSpeed, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->isotropicInertiaTolerance, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->contactSpeed, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->contactHertz, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->contactDampingRatio, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->contactRecycleDistance, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->stepIndex, sizeof( uint64_t ) );
	r3SnapW_I32( buf, world->splitIslandId );
	r3SnapW_Bytes( buf, &world->inv_h, sizeof( float ) );
	r3SnapW_Bytes( buf, &world->inv_dt, sizeof( float ) );
	r3SnapW_I32( buf, world->endEventArrayIndex );
	r3SnapW_I32( buf, world->compoundShapeCount );
	r3SnapW_Bytes( buf, &world->maxCapacity, sizeof( r3Capacity ) );
	uint8_t flags = 0;
	flags |= world->enableSleep ? 0x01u : 0u;
	flags |= world->enableWarmStarting ? 0x02u : 0u;
	flags |= world->enableContinuous ? 0x04u : 0u;
	flags |= world->enableSpeculative ? 0x08u : 0u;
	flags |= world->enableRestitutionPropagation ? 0x10u : 0u;
	r3RecBufAppend( buf, &flags, 1 );

	r3SnapW_I32( buf, world->relativityMode );
	r3SnapW_I32( buf, world->relativityFallbackPolicy );
	r3SnapW_I32( buf, world->gravityModel );
	r3SnapW_Bytes( buf, &world->speedOfLight, sizeof( double ) );
	r3SnapW_Bytes( buf, &world->maxGamma, sizeof( double ) );
	uint8_t relativityFlags = 0;
	relativityFlags |= world->contractShapes ? 0x01u : 0u;
	relativityFlags |= world->enableEnergyAccounting ? 0x02u : 0u;
	relativityFlags |= world->automaticLinearSpeedLimit ? 0x04u : 0u;
	r3RecBufAppend( buf, &relativityFlags, 1 );
}

static void r3DesWorldConfig( r3SnapReader* r, r3World* world, uint32_t version )
{
	r3SnapR_Bytes( r, &world->gravity, sizeof( r3Vec3 ) );
	r3SnapR_Bytes( r, &world->hitEventThreshold, sizeof( float ) );
	r3SnapR_Bytes( r, &world->restitutionThreshold, sizeof( float ) );
	world->restitutionIterations = r3SnapR_I32( r );
	r3SnapR_Bytes( r, &world->maxLinearSpeed, sizeof( float ) );
	r3SnapR_Bytes( r, &world->isotropicInertiaTolerance, sizeof( float ) );
	r3SnapR_Bytes( r, &world->contactSpeed, sizeof( float ) );
	r3SnapR_Bytes( r, &world->contactHertz, sizeof( float ) );
	r3SnapR_Bytes( r, &world->contactDampingRatio, sizeof( float ) );
	r3SnapR_Bytes( r, &world->contactRecycleDistance, sizeof( float ) );
	r3SnapR_Bytes( r, &world->stepIndex, sizeof( uint64_t ) );
	world->splitIslandId = r3SnapR_I32( r );
	r3SnapR_Bytes( r, &world->inv_h, sizeof( float ) );
	r3SnapR_Bytes( r, &world->inv_dt, sizeof( float ) );
	world->endEventArrayIndex = r3SnapR_I32( r );
	if ( world->endEventArrayIndex != 0 && world->endEventArrayIndex != 1 )
	{
		r->ok = false;
		return;
	}
	world->compoundShapeCount = r3SnapR_I32( r );
	r3SnapR_Bytes( r, &world->maxCapacity, sizeof( r3Capacity ) );
	uint8_t flags = 0;
	r3SnapR_Bytes( r, &flags, 1 );
	world->enableSleep = ( flags & 0x01u ) != 0;
	world->enableWarmStarting = ( flags & 0x02u ) != 0;
	world->enableContinuous = ( flags & 0x04u ) != 0;
	world->enableSpeculative = ( flags & 0x08u ) != 0;
	world->enableRestitutionPropagation = ( flags & 0x10u ) != 0;

	// These diagnostics describe a step executed in the current timeline.
	world->relativityFallbackReport = (r3RelativityFallbackReport){ 0 };
	world->energyBudget = (r3EnergyBudget){ 0 };
	world->energyAudit = (r3EnergyAuditV1){ 0 };

	if ( version == R3_SNAP_VERSION_CLASSICAL )
	{
		r3WorldDef def = r3DefaultWorldDef();
		world->relativityMode = r3_relativityOff;
		world->relativityFallbackPolicy = r3_relativityFallbackCompatibility;
		world->gravityModel = r3_gravityModelClassical;
		world->speedOfLight = def.speedOfLight;
		world->maxGamma = def.maxGamma;
		world->contractShapes = def.contractShapes;
		world->enableEnergyAccounting = def.enableEnergyAccounting;
		world->automaticLinearSpeedLimit = true;
		return;
	}

	int mode = r3SnapR_I32( r );
	int policy = r3SnapR_I32( r );
	int gravityModel = r3SnapR_I32( r );
	double speedOfLight = 0.0;
	double maxGamma = 0.0;
	uint8_t relativityFlags = 0;
	r3SnapR_Bytes( r, &speedOfLight, sizeof( double ) );
	r3SnapR_Bytes( r, &maxGamma, sizeof( double ) );
	r3SnapR_Bytes( r, &relativityFlags, 1 );

	if ( ( mode != r3_relativityOff && mode != r3_relativitySpecial ) ||
		 ( policy != r3_relativityFallbackCompatibility && policy != r3_relativityFallbackStrict ) ||
		 ( gravityModel != r3_gravityModelClassical && gravityModel != r3_gravityModelUniformForce &&
		   gravityModel != r3_gravityModelOff ) ||
		 ( mode == r3_relativitySpecial && gravityModel == r3_gravityModelClassical ) ||
		 !( speedOfLight > 0.0 && maxGamma >= 1.0 ) || ( relativityFlags & ~0x07u ) != 0 )
	{
		r->ok = false;
		return;
	}

	world->relativityMode = (r3RelativityMode)mode;
	world->relativityFallbackPolicy = (r3RelativityFallbackPolicy)policy;
	world->gravityModel = (r3GravityModel)gravityModel;
	world->speedOfLight = speedOfLight;
	world->maxGamma = maxGamma;
	world->contractShapes = ( relativityFlags & 0x01u ) != 0;
	world->enableEnergyAccounting = ( relativityFlags & 0x02u ) != 0;
	world->automaticLinearSpeedLimit = ( relativityFlags & 0x04u ) != 0;
}

// Shapes carry pointer fields: materials, userData, userShape, and the geometry union.
// Serialize the POD scalars with pointers nulled, then the owned materials array, then geometry.
// A single material lives inline in the struct image.
// Hull/mesh/heightField/compound are interned into the recording registry; sphere/capsule inline.
static void r3SerShapes( r3RecBuffer* buf, r3World* world, r3Recording* rec )
{
	int count = world->shapes.count;
	r3SnapW_I32( buf, count );

	for ( int i = 0; i < count; ++i )
	{
		r3Shape shape = world->shapes.data[i];
		bool isLive = ( shape.id == i );

		// Null out pointer fields before writing the raw struct
		shape.materials = NULL;
		shape.userData = NULL;
		shape.userShape = NULL;
		// Zero the geometry union so free-slot images have deterministic bytes
		if ( !isLive )
		{
			memset( &shape.capsule, 0, sizeof( shape.capsule ) );
		}
		r3SnapW_Bytes( buf, &shape, sizeof( r3Shape ) );

		if ( !isLive )
		{
			// Free slot: no materials or geometry
			r3SnapW_I32( buf, 0 );	// materialCount
			r3SnapW_I32( buf, -1 ); // geometry kind sentinel
			continue;
		}

		// Owned material array. Only multi material meshes and compounds have one. A single material
		// already rode along inline in the struct image, so write a zero length for it.
		const r3Shape* src = world->shapes.data + i;
		if ( src->materials != NULL )
		{
			r3SnapW_I32( buf, src->materialCount );
			r3SnapW_Bytes( buf, src->materials, src->materialCount * (int)sizeof( r3SurfaceMaterial ) );
		}
		else
		{
			r3SnapW_I32( buf, 0 );
		}

		// Geometry
		switch ( src->type )
		{
			case r3_sphereShape:
				r3SnapW_I32( buf, (int)r3_sphereShape );
				r3SnapW_Bytes( buf, &src->sphere, sizeof( r3Sphere ) );
				break;
			case r3_capsuleShape:
				r3SnapW_I32( buf, (int)r3_capsuleShape );
				r3SnapW_Bytes( buf, &src->capsule, sizeof( r3Capsule ) );
				break;
			case r3_hullShape:
			{
				r3SnapW_I32( buf, (int)r3_hullShape );
				uint32_t gid = r3RecInternHull( rec, src->hull );
				r3SnapW_U32( buf, gid );
				break;
			}
			case r3_meshShape:
			{
				r3SnapW_I32( buf, (int)r3_meshShape );
				uint32_t gid = r3RecInternMesh( rec, src->mesh.data );
				r3SnapW_U32( buf, gid );
				r3SnapW_Bytes( buf, &src->mesh.scale, sizeof( r3Vec3 ) );
				break;
			}
			case r3_heightShape:
			{
				r3SnapW_I32( buf, (int)r3_heightShape );
				uint32_t gid = r3RecInternHeightField( rec, src->heightField );
				r3SnapW_U32( buf, gid );
				break;
			}
			case r3_compoundShape:
			{
				r3SnapW_I32( buf, (int)r3_compoundShape );
				uint32_t gid = r3RecInternCompound( rec, src->compound );
				r3SnapW_U32( buf, gid );
				break;
			}
			default:
				// A live shape must have a known geometry type. Fail loudly rather than emit a shape
				// with no geometry that would silently lose its collision on restore.
				R3_ASSERT( false );
				r3SnapW_I32( buf, -1 );
				break;
		}
	}
}

static void r3DesShapes( r3SnapReader* r, r3World* world, r3RecReader* rdr )
{
	int count = r3SnapR_I32( r );
	if ( r->ok && r3SnapCheckCount( r, count, (int)sizeof( r3Shape ), (int)sizeof( r3Shape ) ) == false )
	{
		r->ok = false;
	}
	if ( !r->ok )
	{
		return;
	}

	// Save renderer handles before the array is wiped. A keyframe restore is a deterministic replay
	// state, so a live shape that still occupies the same slot with the same generation is the same
	// shape with the same geometry. Carrying its handle over avoids tearing down and rebuilding every
	// GPU mesh on each seek, which the host (a 3D renderer) would otherwise pay for. Handles that are
	// not reclaimed below belong to shapes that are gone or were replaced, and get released so the host
	// pool does not leak across seeks.
	int oldShapeCount = world->shapes.count;
	void** savedUserShape = NULL;
	uint16_t* savedGeneration = NULL;
	if ( oldShapeCount > 0 )
	{
		savedUserShape = (void**)r3Alloc( (size_t)oldShapeCount * sizeof( void* ) );
		savedGeneration = (uint16_t*)r3Alloc( (size_t)oldShapeCount * sizeof( uint16_t ) );
		for ( int i = 0; i < oldShapeCount; ++i )
		{
			r3Shape* old = world->shapes.data + i;
			bool oldLive = ( old->id == i );
			savedUserShape[i] = oldLive ? old->userShape : NULL;
			savedGeneration[i] = old->generation;
		}
	}

	r3Array_Resize( world->shapes, count );
	memset( world->shapes.data, 0, (size_t)count * sizeof( r3Shape ) );

	for ( int i = 0; i < count && r->ok; ++i )
	{
		r3Shape* dst = world->shapes.data + i;
		r3SnapR_Bytes( r, dst, sizeof( r3Shape ) );
		// Pointer fields were written as NULL; set them cleanly
		dst->materials = NULL;
		dst->userData = NULL;
		dst->userShape = NULL;
		memset( &dst->capsule, 0, sizeof( dst->capsule ) );

		bool isLive = ( dst->id == i );

		// Carry the renderer handle over when the same shape still occupies this slot. Consumed
		// handles are nulled so the teardown sweep only releases the ones that vanished.
		if ( isLive && i < oldShapeCount && savedUserShape != NULL && savedUserShape[i] != NULL &&
			 savedGeneration[i] == dst->generation )
		{
			dst->userShape = savedUserShape[i];
			savedUserShape[i] = NULL;
		}

		// Serializer writes: matCount, matData, geoKind, geoData
		int matCount = r3SnapR_I32( r );

		if ( !r->ok )
		{
			break;
		}

		if ( !isLive )
		{
			// Free slot: matCount=0, geoKind=-1
			(void)matCount;
			r3SnapR_I32( r ); // consume the geoKind sentinel
			continue;
		}

		// Owned material array (written before geoKind in serializer). A zero length means the single
		// material is already inline in the restored struct image, so leave materialCount as restored.
		if ( matCount > 0 )
		{
			if ( r3SnapCheckCount( r, matCount, (int)sizeof( r3SurfaceMaterial ), (int)sizeof( r3SurfaceMaterial ) ) == false )
			{
				r->ok = false;
				break;
			}
			dst->materialCount = matCount;
			dst->materials = (r3SurfaceMaterial*)r3Alloc( (size_t)matCount * sizeof( r3SurfaceMaterial ) );
			r3SnapR_Bytes( r, dst->materials, matCount * (int)sizeof( r3SurfaceMaterial ) );
		}
		else
		{
			dst->materials = NULL;
		}

		int geoKind = r3SnapR_I32( r );

		// Geometry
		switch ( (r3ShapeType)geoKind )
		{
			case r3_sphereShape:
				r3SnapR_Bytes( r, &dst->sphere, sizeof( r3Sphere ) );
				break;
			case r3_capsuleShape:
				r3SnapR_Bytes( r, &dst->capsule, sizeof( r3Capsule ) );
				break;
			case r3_hullShape:
			{
				uint32_t gid = r3SnapR_U32( r );
				if ( !r->ok )
				{
					break;
				}
				r3RegistrySlot* slot = r3RecGetSlot( rdr, gid, r3_geometryHull );
				if ( slot == NULL )
				{
					r->ok = false;
					break;
				}
				// Hull is cloned into the world DB; pass raw bytes directly
				dst->hull = r3AddHullToDatabase( world, (const r3HullData*)slot->bytes );
				break;
			}
			case r3_meshShape:
			{
				uint32_t gid = r3SnapR_U32( r );
				r3Vec3 scale;
				r3SnapR_Bytes( r, &scale, sizeof( r3Vec3 ) );
				if ( !r->ok )
				{
					break;
				}
				r3RegistrySlot* slot = r3RecGetSlot( rdr, gid, r3_geometryMesh );
				if ( slot == NULL )
				{
					r->ok = false;
					break;
				}
				// Mesh is a self-contained blob used by reference; point straight at the pristine bytes.
				dst->mesh.data = (const r3MeshData*)slot->bytes;
				dst->mesh.scale = scale;
				break;
			}
			case r3_heightShape:
			{
				uint32_t gid = r3SnapR_U32( r );
				if ( !r->ok )
				{
					break;
				}
				r3RegistrySlot* slot = r3RecGetSlot( rdr, gid, r3_geometryHeightField );
				if ( slot == NULL )
				{
					r->ok = false;
					break;
				}
				// Self-contained blob used by reference; point straight at the pristine bytes.
				dst->heightField = (const r3HeightFieldData*)slot->bytes;
				break;
			}
			case r3_compoundShape:
			{
				uint32_t gid = r3SnapR_U32( r );
				if ( !r->ok )
				{
					break;
				}
				r3RegistrySlot* slot = r3RecGetSlot( rdr, gid, r3_geometryCompound );
				if ( slot == NULL )
				{
					r->ok = false;
					break;
				}
				dst->compound = (const r3CompoundData*)slot->bytes;
				break;
			}
			default:
				// Unknown geometry kind means a corrupt or unsupported snapshot. Fail the load instead
				// of leaving a shape with no geometry.
				r->ok = false;
				break;
		}
	}

	// Release handles for shapes that are gone or were replaced this restore, so the host pool and any
	// GPU resources they pinned do not leak across seeks.
	if ( savedUserShape != NULL )
	{
		for ( int i = 0; i < oldShapeCount; ++i )
		{
			if ( savedUserShape[i] != NULL && world->destroyDebugShape != NULL )
			{
				world->destroyDebugShape( savedUserShape[i], world->userDebugShapeContext );
			}
		}
		r3Free( savedUserShape, (size_t)oldShapeCount * sizeof( void* ) );
		r3Free( savedGeneration, (size_t)oldShapeCount * sizeof( uint16_t ) );
	}
}

// Contact serialization. r3Contact is not fully POD:
// - manifolds: heap array of r3Manifold, allocated via r3AllocateManifolds
// - meshContact.triangleCache: heap r3Array, active when r3_simMeshContact flag is set
// Serialize: raw struct (with nulled manifolds/triangleCache), then manifolds, then triangleCache.
static void r3SerContacts( r3RecBuffer* buf, r3World* world )
{
	int count = world->contacts.count;
	r3SnapW_I32( buf, count );

	for ( int i = 0; i < count; ++i )
	{
		const r3Contact* c = world->contacts.data + i;
		bool isLive = ( c->contactId == i );

		// Write raw struct with pointer fields zeroed
		r3Contact copy = *c;
		copy.manifolds = NULL;
		if ( copy.flags & r3_simMeshContact )
		{
			copy.meshContact.triangleCache.data = NULL;
			copy.meshContact.triangleCache.count = 0;
			copy.meshContact.triangleCache.capacity = 0;
		}
		r3SnapW_Bytes( buf, &copy, sizeof( r3Contact ) );

		if ( !isLive )
		{
			// Free slot: no heap data
			r3SnapW_I32( buf, 0 ); // manifoldCount
			// No triangleCache
			continue;
		}

		// Manifolds
		r3SnapW_I32( buf, c->manifoldCount );
		if ( c->manifoldCount > 0 && c->manifolds != NULL )
		{
			r3SnapW_Bytes( buf, c->manifolds, c->manifoldCount * (int)sizeof( r3Manifold ) );
		}

		// Mesh triangleCache
		if ( c->flags & r3_simMeshContact )
		{
			r3SnapW_I32( buf, c->meshContact.triangleCache.count );
			if ( c->meshContact.triangleCache.count > 0 )
			{
				r3SnapW_Bytes( buf, c->meshContact.triangleCache.data,
							   c->meshContact.triangleCache.count * (int)sizeof( r3TriangleCache ) );
			}
		}
	}
}

static void r3DesContacts( r3SnapReader* r, r3World* world )
{
	int count = r3SnapR_I32( r );
	if ( r->ok && r3SnapCheckCount( r, count, (int)sizeof( r3Contact ), (int)sizeof( r3Contact ) ) == false )
	{
		r->ok = false;
	}
	if ( !r->ok )
	{
		return;
	}

	r3Array_Resize( world->contacts, count );
	memset( world->contacts.data, 0, (size_t)count * sizeof( r3Contact ) );

	for ( int i = 0; i < count && r->ok; ++i )
	{
		r3Contact* dst = world->contacts.data + i;
		r3SnapR_Bytes( r, dst, sizeof( r3Contact ) );
		dst->manifolds = NULL;
		if ( dst->flags & r3_simMeshContact )
		{
			dst->meshContact.triangleCache.data = NULL;
			dst->meshContact.triangleCache.count = 0;
			dst->meshContact.triangleCache.capacity = 0;
		}

		bool isLive = ( dst->contactId == i );

		int manifoldCount = r3SnapR_I32( r );

		if ( !r->ok )
		{
			break;
		}

		if ( isLive && manifoldCount > 0 )
		{
			if ( r3SnapCheckCount( r, manifoldCount, (int)sizeof( r3Manifold ), (int)sizeof( r3Manifold ) ) == false )
			{
				r->ok = false;
				break;
			}
			dst->manifolds = r3AllocateManifolds( world, manifoldCount );
			dst->manifoldCount = manifoldCount;
			r3SnapR_Bytes( r, dst->manifolds, manifoldCount * (int)sizeof( r3Manifold ) );
		}
		else
		{
			dst->manifolds = NULL;
			dst->manifoldCount = 0;
		}

		// Mesh triangleCache
		if ( isLive && ( dst->flags & r3_simMeshContact ) )
		{
			int cacheCount = r3SnapR_I32( r );
			if ( !r->ok )
			{
				break;
			}
			if ( cacheCount > 0 )
			{
				if ( r3SnapCheckCount( r, cacheCount, (int)sizeof( r3TriangleCache ), (int)sizeof( r3TriangleCache ) ) == false )
				{
					r->ok = false;
					break;
				}
				r3Array_Resize( dst->meshContact.triangleCache, cacheCount );
				r3SnapR_Bytes( r, dst->meshContact.triangleCache.data, cacheCount * (int)sizeof( r3TriangleCache ) );
			}
		}
	}
}

// Free per-object heap that r3DeserializeIntoShell will overwrite,
// so restoring over a populated world doesn't leak.
static void r3FreeLiveSimElements( r3World* world )
{
	// Shape heap: materials and hull DB references
	for ( int i = 0; i < world->shapes.count; ++i )
	{
		r3Shape* s = world->shapes.data + i;
		if ( s->id != i )
		{
			continue;
		}
		// A single material lives inline (materials == NULL). Multi material meshes and compounds own
		// the array, so free it exactly as r3DestroyShapeAllocations does.
		if ( s->materials != NULL )
		{
			r3Free( s->materials, (size_t)s->materialCount * sizeof( r3SurfaceMaterial ) );
			s->materials = NULL;
			s->materialCount = 0;
		}
		// Hull is ref-counted in the world DB; release before overwrite so re-adding is ref-neutral.
		if ( s->type == r3_hullShape && s->hull != NULL )
		{
			r3RemoveHullFromDatabase( world, s->hull );
			s->hull = NULL;
		}
		// name / userData / userShape are host-owned; do not free
	}

	// Contact heap: manifolds + mesh triangleCache
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		r3Contact* c = world->contacts.data + i;
		if ( c->contactId == i )
		{
			if ( c->manifolds != NULL )
			{
				r3FreeManifolds( world, c->manifolds, c->manifoldCount );
				c->manifolds = NULL;
				c->manifoldCount = 0;
			}
			if ( c->flags & r3_simMeshContact )
			{
				r3Array_Destroy( c->meshContact.triangleCache );
			}
		}
	}

	// Sensor heap: inner arrays
	for ( int i = 0; i < world->sensors.count; ++i )
	{
		r3Sensor* sensor = world->sensors.data + i;
		r3Array_Destroy( sensor->hits );
		r3Array_Destroy( sensor->overlaps1 );
		r3Array_Destroy( sensor->overlaps2 );
	}

	// Island heap: inner arrays
	for ( int i = 0; i < world->islands.count; ++i )
	{
		r3Island* island = world->islands.data + i;
		r3Array_Destroy( island->bodies );
		r3Array_Destroy( island->contacts );
		r3Array_Destroy( island->joints );
	}
}

int r3SerializeWorld( r3World* world, r3RecBuffer* buf, r3Recording* rec )
{
	int startSize = buf->size;

	// Snapshot header
	r3SnapHeader hdr;
	hdr.magic = R3_SNAP_MAGIC;
	hdr.version = R3_SNAP_VERSION;
	hdr.layoutHash = r3ComputeLayoutHash();
	hdr.flags = R3_ENABLE_VALIDATION ? R3_SNAP_FLAG_VALIDATION : 0u;
#if defined( RBOX3D_DOUBLE_PRECISION )
	hdr.flags |= R3_SNAP_FLAG_DOUBLE_PRECISION;
#endif
	r3SnapW_Bytes( buf, &hdr, (int)sizeof( hdr ) );

	// World scalars
	r3SerWorldConfig( buf, world );

	// 6 id pools (ReBox3d has no chainIdPool)
	r3SerIdPool( buf, &world->bodyIdPool );
	r3SerIdPool( buf, &world->shapeIdPool );
	r3SerIdPool( buf, &world->contactIdPool );
	r3SerIdPool( buf, &world->jointIdPool );
	r3SerIdPool( buf, &world->islandIdPool );
	r3SerIdPool( buf, &world->solverSetIdPool );

	// Solver sets
	int setCount = world->solverSets.count;
	r3SnapW_I32( buf, setCount );
	for ( int i = 0; i < setCount; ++i )
	{
		r3SerSolverSet( buf, world->solverSets.data + i );
	}

	// Sparse body array (userData is host wiring, zero it on the copy)
	{
		int bodyCount = world->bodies.count;
		r3SnapW_I32( buf, bodyCount );
		for ( int i = 0; i < bodyCount; ++i )
		{
			r3Body elem = world->bodies.data[i];
			elem.userData = NULL;
			elem.bodyMoveIndex = R3_NULL_INDEX;
			r3SnapW_Bytes( buf, &elem, sizeof( r3Body ) );
		}
	}

	// Shape sparse array with geometry interning
	r3SerShapes( buf, world, rec );

	r3SerPodArray( buf, world->fatAABBs );

	// Contact sparse array with manifold and mesh triangleCache
	r3SerContacts( buf, world );

	// Joint sparse array (userData scrubbed)
	{
		int jointCount = world->joints.count;
		r3SnapW_I32( buf, jointCount );
		for ( int i = 0; i < jointCount; ++i )
		{
			r3Joint elem = world->joints.data[i];
			elem.userData = NULL;
			r3SnapW_Bytes( buf, &elem, sizeof( r3Joint ) );
		}
	}

	// Sensors: shapeId + 3 inner arrays each
	{
		int sensorCount = world->sensors.count;
		r3SnapW_I32( buf, sensorCount );
		for ( int i = 0; i < sensorCount; ++i )
		{
			r3Sensor* s = world->sensors.data + i;
			r3SnapW_I32( buf, s->shapeId );
			r3SerPodArray( buf, s->hits );
			r3SerPodArray( buf, s->overlaps1 );
			r3SerPodArray( buf, s->overlaps2 );
		}
	}

	// Islands: 4 scalars + 3 inner arrays each
	{
		int islandCount = world->islands.count;
		r3SnapW_I32( buf, islandCount );
		for ( int i = 0; i < islandCount; ++i )
		{
			r3Island* island = world->islands.data + i;
			r3SnapW_I32( buf, island->setIndex );
			r3SnapW_I32( buf, island->localIndex );
			r3SnapW_I32( buf, island->islandId );
			r3SnapW_I32( buf, island->constraintRemoveCount );
			r3SerPodArray( buf, island->bodies );
			r3SerPodArray( buf, island->contacts );
			r3SerPodArray( buf, island->joints );
		}
	}

	// Broad phase
	r3BroadPhase* bp = &world->broadPhase;
	for ( int t = 0; t < r3_bodyTypeCount; ++t )
	{
		r3SerTree( buf, &bp->trees[t] );
	}
	r3SerHashSet( buf, &bp->pairSet );

	// Constraint graph
	r3ConstraintGraph* graph = &world->constraintGraph;
	for ( int c = 0; c < R3_GRAPH_COLOR_COUNT; ++c )
	{
		r3SerGraphColor( buf, &graph->colors[c], c == R3_OVERFLOW_INDEX );
	}

	r3SerNames( buf, &world->names );
	// Only the producer buffers hold pending simulation output. Events from
	// a completed step belong to the timeline that executed that step.
	r3SerPodArray( buf, world->sensorEndEvents[world->endEventArrayIndex] );
	r3SerPodArray( buf, world->contactEndEvents[world->endEventArrayIndex] );

	return buf->size - startSize;
}

bool r3DeserializeIntoShell( const uint8_t* data, int size, r3World* world, r3RecReader* rdr )
{
	if ( data == NULL || size < (int)sizeof( r3SnapHeader ) )
	{
		return false;
	}

	// Validate header
	r3SnapHeader hdr;
	memcpy( &hdr, data, sizeof( hdr ) );
	if ( hdr.magic != R3_SNAP_MAGIC ||
		 ( hdr.version != R3_SNAP_VERSION && hdr.version != R3_SNAP_VERSION_SR && hdr.version != R3_SNAP_VERSION_CLASSICAL ) )
	{
		printf( "r3DeserializeIntoShell: bad magic/version\n" );
		return false;
	}
	bool imageDouble = ( hdr.flags & R3_SNAP_FLAG_DOUBLE_PRECISION ) != 0;
#if defined( RBOX3D_DOUBLE_PRECISION )
	bool buildDouble = true;
#else
	bool buildDouble = false;
#endif
	if ( imageDouble != buildDouble )
	{
		printf( "r3DeserializeIntoShell: precision mismatch\n" );
		return false;
	}
	if ( hdr.layoutHash != r3ComputeLayoutHash() )
	{
		printf( "r3DeserializeIntoShell: layout hash mismatch\n" );
		return false;
	}

	r3SnapReader readerStorage;
	r3SnapReader* r = &readerStorage;
	r->data = data;
	r->cursor = (int)sizeof( r3SnapHeader );
	r->size = size;
	r->ok = true;

	// 1. World scalars
	r3DesWorldConfig( r, world, hdr.version );
	if ( !r->ok )
	{
		return false;
	}

	// Free existing per-object heap before overwriting
	r3FreeLiveSimElements( world );

	// 2. 6 id pools; destroy the pre-created sets' pool state first
	r3DesIdPool( r, &world->bodyIdPool );
	r3DesIdPool( r, &world->shapeIdPool );
	r3DesIdPool( r, &world->contactIdPool );
	r3DesIdPool( r, &world->jointIdPool );
	r3DesIdPool( r, &world->islandIdPool );
	r3DesIdPool( r, &world->solverSetIdPool );

	// 3. Solver sets: destroy inner arrays of existing sets first
	for ( int i = 0; i < world->solverSets.count; ++i )
	{
		r3SolverSet* set = world->solverSets.data + i;
		r3Array_Destroy( set->bodySims );
		r3Array_Destroy( set->bodyStates );
		r3Array_Destroy( set->jointSims );
		r3Array_Destroy( set->contactIndices );
		r3Array_Destroy( set->islandSims );
	}

	int setCount = r3SnapR_I32( r );
	if ( r->ok && r3SnapCheckCount( r, setCount, (int)sizeof( r3SolverSet ), 6 * (int)sizeof( int ) ) == false )
	{
		r->ok = false;
	}
	if ( r->ok )
	{
		r3Array_Resize( world->solverSets, setCount );
		memset( world->solverSets.data, 0, (size_t)setCount * sizeof( r3SolverSet ) );
		for ( int i = 0; i < setCount; ++i )
		{
			r3DesSolverSet( r, world->solverSets.data + i );
		}
	}

	if ( !r->ok )
	{
		return false;
	}

	// 4. Body sparse array
	{
		int bodyCount = r3SnapR_I32( r );
		if ( r->ok && r3SnapCheckCount( r, bodyCount, (int)sizeof( r3Body ), (int)sizeof( r3Body ) ) == false )
		{
			r->ok = false;
		}
		if ( r->ok )
		{
			r3Array_Resize( world->bodies, bodyCount );
			for ( int i = 0; i < bodyCount; ++i )
			{
				r3SnapR_Bytes( r, world->bodies.data + i, sizeof( r3Body ) );
				world->bodies.data[i].userData = NULL;
				world->bodies.data[i].bodyMoveIndex = R3_NULL_INDEX;
			}
		}
	}

	if ( !r->ok )
	{
		return false;
	}

	// 5. Shape sparse array
	r3DesShapes( r, world, rdr );

	if ( !r->ok )
	{
		return false;
	}

	r3DesPodArray( r, world->fatAABBs );

	if ( !r->ok )
	{
		return false;
	}

	// 6. Contact sparse array
	r3DesContacts( r, world );

	if ( !r->ok )
	{
		return false;
	}

	// 7. Joint sparse array
	{
		int jointCount = r3SnapR_I32( r );
		if ( r->ok && r3SnapCheckCount( r, jointCount, (int)sizeof( r3Joint ), (int)sizeof( r3Joint ) ) == false )
		{
			r->ok = false;
		}
		if ( r->ok )
		{
			r3Array_Resize( world->joints, jointCount );
			for ( int i = 0; i < jointCount; ++i )
			{
				r3SnapR_Bytes( r, world->joints.data + i, sizeof( r3Joint ) );
				world->joints.data[i].userData = NULL;
			}
		}
	}

	// 8. Sensors
	{
		r3Array_Destroy( world->sensors );
		r3Array_Create( world->sensors );

		int sensorCount = r3SnapR_I32( r );
		if ( r->ok && r3SnapCheckCount( r, sensorCount, (int)sizeof( r3Sensor ), 4 * (int)sizeof( int ) ) == false )
		{
			r->ok = false;
		}
		if ( r->ok && sensorCount > 0 )
		{
			r3Array_Resize( world->sensors, sensorCount );
			memset( world->sensors.data, 0, (size_t)sensorCount * sizeof( r3Sensor ) );
		}

		for ( int i = 0; i < sensorCount && r->ok; ++i )
		{
			r3Sensor* s = world->sensors.data + i;
			s->shapeId = r3SnapR_I32( r );
			r3Array_Create( s->hits );
			r3Array_Create( s->overlaps1 );
			r3Array_Create( s->overlaps2 );
			r3DesPodArray( r, s->hits );
			r3DesPodArray( r, s->overlaps1 );
			r3DesPodArray( r, s->overlaps2 );
		}
	}

	// 9. Islands
	{
		r3Array_Destroy( world->islands );
		r3Array_Create( world->islands );

		int islandCount = r3SnapR_I32( r );
		if ( r->ok && r3SnapCheckCount( r, islandCount, (int)sizeof( r3Island ), 7 * (int)sizeof( int ) ) == false )
		{
			r->ok = false;
		}
		if ( r->ok && islandCount > 0 )
		{
			r3Array_Resize( world->islands, islandCount );
			memset( world->islands.data, 0, (size_t)islandCount * sizeof( r3Island ) );
		}

		for ( int i = 0; i < islandCount && r->ok; ++i )
		{
			r3Island* island = world->islands.data + i;
			island->setIndex = r3SnapR_I32( r );
			island->localIndex = r3SnapR_I32( r );
			island->islandId = r3SnapR_I32( r );
			island->constraintRemoveCount = r3SnapR_I32( r );
			r3Array_Create( island->bodies );
			r3Array_Create( island->contacts );
			r3Array_Create( island->joints );
			r3DesPodArray( r, island->bodies );
			r3DesPodArray( r, island->contacts );
			r3DesPodArray( r, island->joints );
		}
	}

	// 10. Broad phase
	{
		r3BroadPhase* bp = &world->broadPhase;

		for ( int t = 0; t < r3_bodyTypeCount; ++t )
		{
			r3DesTree( r, &bp->trees[t] );
		}
		r3DesHashSet( r, &bp->pairSet );
		// The gathered moved siblings are per step scratch and stay at the shell's NULL
	}

	// 11. Constraint graph
	{
		r3ConstraintGraph* graph = &world->constraintGraph;
		for ( int c = 0; c < R3_GRAPH_COLOR_COUNT; ++c )
		{
			r3DesGraphColor( r, &graph->colors[c], c == R3_OVERFLOW_INDEX );
		}
	}

	r3DesNames( r, &world->names );

	r3Array_Clear( world->bodyMoveEvents );
	r3Array_Clear( world->sensorBeginEvents );
	r3Array_Clear( world->contactBeginEvents );
	r3Array_Clear( world->contactHitEvents );
	r3Array_Clear( world->jointEvents );
	for ( int i = 0; i < 2; ++i )
	{
		r3Array_Clear( world->sensorEndEvents[i] );
		r3Array_Clear( world->contactEndEvents[i] );
	}
	if ( r->ok && hdr.version == R3_SNAP_VERSION )
	{
		int index = world->endEventArrayIndex;
		r3DesPodArray( r, world->sensorEndEvents[index] );
		r3DesPodArray( r, world->contactEndEvents[index] );
		if ( !r->ok )
		{
			return false;
		}
		for ( int i = 0; i < world->sensorEndEvents[index].count; ++i )
		{
			r3SensorEndTouchEvent* event = world->sensorEndEvents[index].data + i;
			event->sensorShapeId.world0 = world->worldId;
			event->visitorShapeId.world0 = world->worldId;
		}
		for ( int i = 0; i < world->contactEndEvents[index].count; ++i )
		{
			r3ContactEndTouchEvent* event = world->contactEndEvents[index].data + i;
			event->shapeIdA.world0 = world->worldId;
			event->shapeIdB.world0 = world->worldId;
			event->contactId.world0 = world->worldId;
		}
	}

	return r->ok;
}
