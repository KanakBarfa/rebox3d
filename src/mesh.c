// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "container.h"
#include "math_internal.h"
#include "shape.h"
#include "simd.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

#include <stdint.h>

r3DeclareArray( r3VertexNode );
r3DeclareArray( r3MeshNode );
r3DeclareArray( r3MeshTriangle );
r3DeclareArray( r3Vec3 );
r3DeclareArray( r3Primitive );
r3DeclareArrayNative( uint8_t );

#define R3_BIN_COUNT 8
#define R3_DESIRED_TRIANGLES_PER_LEAF 4
#define R3_LEAF_NODE 3
#define R3_MAXIMUM_TRIANGLES_PER_LEAF 8
#define R3_MESH_STACK_SIZE 256

static bool r3IsLeaf( const r3MeshNode* node )
{
	return node->data.asLeaf.type == R3_LEAF_NODE;
}

static r3MeshNode* r3GetMeshNodesWrite( r3MeshData* mesh )
{
	if ( mesh->nodeOffset == 0 )
	{
		return NULL;
	}

	return (r3MeshNode*)( (intptr_t)mesh + mesh->nodeOffset );
}

static r3MeshNode* r3GetLeftChildWrite( r3MeshNode* node )
{
	// The left child follows its parent.
	R3_ASSERT( !r3IsLeaf( node ) );
	return node + 1;
}

static const r3MeshNode* r3GetLeftChild( const r3MeshNode* node )
{
	// The left child follows its parent.
	R3_ASSERT( !r3IsLeaf( node ) );
	return node + 1;
}

static r3MeshNode* r3GetRightChildWrite( r3MeshNode* node )
{
	// We store the offset of the right child relative to its parent
	R3_ASSERT( !r3IsLeaf( node ) );
	return node + node->data.asNode.childOffset;
}

static const r3MeshNode* r3GetRightChild( const r3MeshNode* node )
{
	// We store the offset of the right child relative to its parent
	R3_ASSERT( !r3IsLeaf( node ) );
	return node + node->data.asNode.childOffset;
}

static const r3MeshNode* r3GetRoot( const r3MeshData* mesh )
{
	// The first node is the root
	return r3GetMeshNodes( mesh );
}

static r3MeshNode* r3GetRootWrite( r3MeshData* mesh )
{
	// The first node is the root
	return r3GetMeshNodesWrite( mesh );
}

static r3MeshTriangle* r3GetMeshTrianglesWrite( r3MeshData* mesh )
{
	if ( mesh->triangleOffset == 0 )
	{
		return NULL;
	}

	return (r3MeshTriangle*)( (intptr_t)mesh + mesh->triangleOffset );
}

static r3Vec3* r3GetMeshVerticesWrite( r3MeshData* mesh )
{
	if ( mesh->vertexOffset == 0 )
	{
		return NULL;
	}

	return (r3Vec3*)( (intptr_t)mesh + mesh->vertexOffset );
}

// static r3Vec3 r3GetVertex( r3MeshData& mesh, int vertexIndex )
//{
//	R3_ASSERT( 0 <= vertexIndex && vertexIndex < mesh.vertexCount );
//	r3Vec3* vertices = r3GetMeshVertices( &mesh );
//	return vertices[vertexIndex];
// }

static uint8_t* r3GetMeshMaterialIndicesWrite( r3MeshData* mesh )
{
	if ( mesh->materialOffset == 0 )
	{
		return NULL;
	}

	return (uint8_t*)( (intptr_t)mesh + mesh->materialOffset );
}

static uint8_t* r3GetMeshFlagsWrite( r3MeshData* mesh )
{
	if ( mesh->flagsOffset == 0 )
	{
		return NULL;
	}

	return (uint8_t*)( (intptr_t)mesh + mesh->flagsOffset );
}

static int r3GetNodeHeight( const r3MeshNode* node )
{
	if ( r3IsLeaf( node ) )
	{
		return 0;
	}

	const r3MeshNode* leftChild = r3GetLeftChild( node );
	int leftHeight = r3GetNodeHeight( leftChild );
	const r3MeshNode* rightChild = r3GetRightChild( node );
	int rightHeight = r3GetNodeHeight( rightChild );

	return 1 + r3MaxInt( leftHeight, rightHeight );
}

int r3GetHeight( const r3MeshData* mesh )
{
	const r3MeshNode* root = r3GetRoot( mesh );
	if ( root == NULL )
	{
		return 0;
	}

	return r3GetNodeHeight( root );
}

#if R3_ENABLE_VALIDATION == 1
static bool r3IsDegenerate( r3Vec3 v1, r3Vec3 v2, r3Vec3 v3, float minArea )
{
	r3Vec3 normal = r3Cross( r3Sub( v2, v1 ), r3Sub( v3, v1 ) );
	float lengthSq = r3LengthSquared( normal );
	return lengthSq < minArea * minArea;
}

static bool r3IsNonDegenerate( const r3MeshData* mesh, float minArea )
{
	const r3MeshTriangle* triangles = r3GetMeshTriangles( mesh );
	const r3Vec3* vertices = r3GetMeshVertices( mesh );

	// Check triangles
	for ( int index = 0; index < mesh->triangleCount; ++index )
	{
		// Index range
		r3MeshTriangle triangle = triangles[index];
		if ( triangle.index1 >= mesh->vertexCount )
		{
			return false;
		}

		if ( triangle.index2 >= mesh->vertexCount )
		{
			return false;
		}

		if ( triangle.index3 >= mesh->vertexCount )
		{
			return false;
		}

		// Degenerate topology
		if ( triangle.index1 == triangle.index2 )
		{
			return false;
		}
		if ( triangle.index1 == triangle.index3 )
		{
			return false;
		}
		if ( triangle.index2 == triangle.index3 )
		{
			return false;
		}

		// Degenerate geometry
		r3Vec3 vertex1 = vertices[triangle.index1];
		r3Vec3 vertex2 = vertices[triangle.index2];
		r3Vec3 vertex3 = vertices[triangle.index3];
		if ( r3IsDegenerate( vertex1, vertex2, vertex3, minArea ) )
		{
			return false;
		}
	}

	return true;
}

static inline r3AABB r3GetNodeAABB( const r3MeshNode* node )
{
	return (r3AABB){
		node->lowerBound,
		node->upperBound,
	};
}

static bool r3IsConsistent( const r3MeshData* mesh )
{
	const r3MeshTriangle* triangles = r3GetMeshTriangles( mesh );
	const r3Vec3* vertices = r3GetMeshVertices( mesh );

	// Check nodes
	int count = 0;
	const r3MeshNode* stack[64];
	stack[count++] = r3GetRoot( mesh );

	while ( count > 0 )
	{
		const r3MeshNode* node = stack[--count];
		r3AABB nodeBounds = r3GetNodeAABB( node );

		if ( r3IsLeaf( node ) == false )
		{
			const r3MeshNode* child1 = r3GetLeftChild( node );
			r3AABB bounds1 = r3GetNodeAABB( child1 );
			const r3MeshNode* child2 = r3GetRightChild( node );
			r3AABB bounds2 = r3GetNodeAABB( child2 );

			if ( r3AABB_Contains( nodeBounds, bounds1 ) == false )
			{
				return false;
			}

			if ( r3AABB_Contains( nodeBounds, bounds2 ) == false )
			{
				return false;
			}

			stack[count++] = child2;
			stack[count++] = child1;
		}
		else
		{
			r3AABB triangleBounds = R3_BOUNDS3_EMPTY;
			for ( uint32_t index = 0; index < node->data.asLeaf.triangleCount; ++index )
			{
				int triangleIndex = node->triangleOffset + index;
				R3_ASSERT( 0 <= triangleIndex && triangleIndex < mesh->triangleCount );

				r3MeshTriangle triangle = triangles[triangleIndex];

				r3AABB vertexBounds = R3_BOUNDS3_EMPTY;
				vertexBounds = r3AABB_AddPoint( vertexBounds, vertices[triangle.index1] );
				vertexBounds = r3AABB_AddPoint( vertexBounds, vertices[triangle.index2] );
				vertexBounds = r3AABB_AddPoint( vertexBounds, vertices[triangle.index3] );

				triangleBounds = r3AABB_Union( triangleBounds, vertexBounds );
			}

			if ( !r3AABB_Contains( nodeBounds, triangleBounds ) )
			{
				return false;
			}
		}
	}

	return true;
}

bool r3IsValidMesh( const r3MeshData* meshData )
{
	if ( meshData == NULL )
	{
		return false;
	}

	if ( meshData->version != R3_MESH_VERSION )
	{
		return false;
	}

	if ( meshData->byteCount < (int)sizeof( r3MeshData ) )
	{
		return false;
	}

	return r3IsConsistent( meshData );
}

#else

bool r3IsValidMesh( const r3MeshData* meshData )
{
	if ( meshData == NULL )
	{
		return false;
	}

	if ( meshData->version != R3_MESH_VERSION )
	{
		return false;
	}

	if ( meshData->byteCount < (int)sizeof( r3MeshData ) )
	{
		return false;
	}

	return true;
}

#endif

static inline r3Vec3 r3GetStridedVertex( const r3Vec3* vertices, int index, size_t stride )
{
	return *(const r3Vec3*)( (const uint8_t*)vertices + index * stride );
}

// Node for a vertex linked list
typedef struct r3VertexNode
{
	int32_t vertexIndex;
	int nextNodeIndex;
} r3VertexNode;

#define NAME r3VertexMap
#define KEY_TY uint64_t
#define VAL_TY int
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

typedef struct r3SpatialHash
{
	r3Array( r3VertexNode ) nodes;
	const r3Vec3* vertices;
	int vertexCount;
	size_t stride;
	r3VertexMap vertexMap;
	float cellSize;
	float tolerance;
} r3SpatialHash;

static void r3CreateSpatialHash( r3SpatialHash* h, const r3Vec3* vertices, int vertexCount, size_t stride, float tolerance )
{
	h->vertices = vertices;
	h->vertexCount = vertexCount;
	h->stride = stride;
	h->tolerance = tolerance;
	h->cellSize = 2.0f * tolerance;
	r3Array_CreateN( h->nodes, vertexCount );

	r3VertexMap_init( &h->vertexMap );
	r3VertexMap_reserve( &h->vertexMap, vertexCount );

	R3_ASSERT( h->cellSize > 0.0f );
}

static void r3DestroySpatialHash( r3SpatialHash* h )
{
	r3VertexMap_cleanup( &h->vertexMap );
	r3Array_Destroy( h->nodes );
}

// Welding works by bucketing nearby vertices into identical keys in a hash table.
// Bucketing is done manually with an array.
static int32_t r3SpatialHash_FindDuplicate( r3SpatialHash* h, int32_t currentIndex )
{
	R3_ASSERT( currentIndex < h->vertexCount );
	size_t stride = h->stride;
	r3Vec3 vertex = r3GetStridedVertex( h->vertices, currentIndex, stride );
	float cellSize = h->cellSize;
	float tolerance = h->tolerance;

	// Get the grid coordinates for the current vertex
	int32_t baseX = (int32_t)( floorf( vertex.x / cellSize ) );
	int32_t baseY = (int32_t)( floorf( vertex.y / cellSize ) );
	int32_t baseZ = (int32_t)( floorf( vertex.z / cellSize ) );

	// Check the current cell and all 26 neighboring cells (3x3x3 - 1)
	for ( int dx = -1; dx <= 1; ++dx )
	{
		for ( int dy = -1; dy <= 1; ++dy )
		{
			for ( int dz = -1; dz <= 1; ++dz )
			{
				int32_t x = baseX + dx;
				int32_t y = baseY + dy;
				int32_t z = baseZ + dz;

				// Compute hash for this neighboring cell (this is the key in the map)
				uint64_t key = 0;
				key ^= (uint64_t)( x ) + 0x9e3779b9 + ( key << 6 ) + ( key >> 2 );
				key ^= (uint64_t)( y ) + 0x9e3779b9 + ( key << 6 ) + ( key >> 2 );
				key ^= (uint64_t)( z ) + 0x9e3779b9 + ( key << 6 ) + ( key >> 2 );

				r3VertexMap_itr it = r3VertexMap_get( &h->vertexMap, key );
				if ( r3VertexMap_is_end( it ) == false )
				{
					// Check all vertices in this key
					int nodeIndex = it.data->val;

					while ( nodeIndex != R3_NULL_INDEX )
					{
						r3VertexNode node = h->nodes.data[nodeIndex];

						int32_t existingIndex = node.vertexIndex;
						R3_ASSERT( existingIndex < currentIndex );
						R3_ASSERT( existingIndex < h->vertexCount );

						r3Vec3 other = r3GetStridedVertex( h->vertices, existingIndex, stride );

						// IsEqual inlined: check if vertices are within tolerance
						if ( fabsf( vertex.x - other.x ) <= tolerance && fabsf( vertex.y - other.y ) <= tolerance &&
							 fabsf( vertex.z - other.z ) <= tolerance )
						{
							// Found duplicate
							return existingIndex;
						}

						nodeIndex = node.nextNodeIndex;
					}
				}
			}
		}
	}

	// No duplicate found, add to hash table
	uint64_t currentKey = 0;
	currentKey ^= (uint64_t)( baseX ) + 0x9e3779b9 + ( currentKey << 6 ) + ( currentKey >> 2 );
	currentKey ^= (uint64_t)( baseY ) + 0x9e3779b9 + ( currentKey << 6 ) + ( currentKey >> 2 );
	currentKey ^= (uint64_t)( baseZ ) + 0x9e3779b9 + ( currentKey << 6 ) + ( currentKey >> 2 );

	r3VertexMap_itr it = r3VertexMap_get( &h->vertexMap, currentKey );
	if ( r3VertexMap_is_end( it ) == false )
	{
		int nodeIndex = it.data->val;

		r3VertexNode node = {
			.vertexIndex = currentIndex,
			.nextNodeIndex = nodeIndex,
		};

		it.data->val = h->nodes.count;
		r3Array_Push( h->nodes, node );
	}
	else
	{
		r3VertexNode node = {
			.vertexIndex = currentIndex,
			.nextNodeIndex = R3_NULL_INDEX,
		};

		r3VertexMap_insert( &h->vertexMap, currentKey, h->nodes.count );
		r3Array_Push( h->nodes, node );
	}

	// Not welded
	return R3_NULL_INDEX;
}

typedef struct r3WeldData
{
	const r3Vec3* srcVertices;
	const int32_t* srcIndices;

	r3Vec3* dstVertices;
	int32_t* dstIndices;

	int vertexCount;
	int indexCount;
	size_t stride;
} r3WeldData;

static int r3WeldVertices( r3WeldData* data, float tolerance )
{
	int vertexCount = data->vertexCount;
	int uniqueCount = 0;
	size_t stride = data->stride;

	// Create spatial hash and find duplicates
	r3SpatialHash spatialHash;
	r3CreateSpatialHash( &spatialHash, data->srcVertices, vertexCount, stride, tolerance );
	r3Array( int ) vertexMapping = { 0 };
	r3Array_Resize( vertexMapping, vertexCount );

	for ( int i = 0; i < vertexCount; ++i )
	{
		int32_t duplicateIndex = r3SpatialHash_FindDuplicate( &spatialHash, i );

		if ( duplicateIndex == R3_NULL_INDEX )
		{
			// New unique vertex
			vertexMapping.data[i] = uniqueCount;
			data->dstVertices[uniqueCount] = r3GetStridedVertex( data->srcVertices, i, stride );
			uniqueCount += 1;
		}
		else
		{
			// Found duplicate, map to existing vertex
			vertexMapping.data[i] = vertexMapping.data[duplicateIndex];
		}
	}

	// Update indices to reference the new vertex array
	int indexCount = data->indexCount;
	for ( int i = 0; i < indexCount; ++i )
	{
		int srcIndex = data->srcIndices[i];
		R3_ASSERT( 0 <= srcIndex && srcIndex < vertexCount );
		data->dstIndices[i] = vertexMapping.data[srcIndex];
	}

	r3DestroySpatialHash( &spatialHash );
	r3Array_Destroy( vertexMapping );

	return uniqueCount;
}

static inline void r3StoreLeaf( r3MeshNode* node, const r3AABB* aabb, int triangleCount, int triangleOffset )
{
	node->data.asLeaf.type = R3_LEAF_NODE;
	node->data.asLeaf.triangleCount = triangleCount;
	node->triangleOffset = triangleOffset;
	node->lowerBound = aabb->lowerBound;
	node->upperBound = aabb->upperBound;
}

typedef struct r3Primitive
{
	r3AABB aabb;
	r3Vec3 center;
	int triangleIndex;
} r3Primitive;

typedef struct r3Bucket
{
	int count;
	r3AABB bounds;
} r3Bucket;

typedef struct r3Split
{
	r3AABB leftBounds;
	r3AABB rightBounds;
	int axis;
	int index;
} r3Split;

static r3Split r3SplitBinnedSah( int count, r3Primitive* primitives )
{
	r3Split split;
	split.axis = -1;
	split.index = -1;

	// Compute bounds of primitive centroids and choose split axis
	r3AABB bounds = { primitives[0].center, primitives[0].center };
	for ( int i = 1; i < count; ++i )
	{
		bounds = r3AABB_AddPoint( bounds, primitives[i].center );
	}

	// Compute costs for splitting after each bucket and keep track of best split
	// This is a small O(n^2) loop. This can be further optimized, but it is already
	// very fast and is kept for simplicity right now.
	int bestBucket = -1;
	float bestCost = FLT_MAX;

	for ( int axis = 0; axis < 3; ++axis )
	{
		r3Vec3 extent = r3AABB_Extents( bounds );
		if ( r3GetByIndex( extent, axis ) < R3_LINEAR_SLOP )
		{
			continue;
		}

		// Initialize buckets
		r3Bucket buckets[R3_BIN_COUNT];
		for ( int i = 0; i < R3_BIN_COUNT; ++i )
		{
			buckets[i].count = 0;
			buckets[i].bounds = R3_BOUNDS3_EMPTY;
		}

		// Fill buckets
		float factor = R3_BIN_COUNT * ( 1.0f - FLT_EPSILON ) /
					   ( r3GetByIndex( bounds.upperBound, axis ) - r3GetByIndex( bounds.lowerBound, axis ) );
		for ( int i = 0; i < count; ++i )
		{
			r3Vec3 center = primitives[i].center;
			int index = (int)( factor * ( r3GetByIndex( center, axis ) - r3GetByIndex( bounds.lowerBound, axis ) ) );
			R3_ASSERT( 0 <= index && index < R3_BIN_COUNT );

			buckets[index].count++;
			buckets[index].bounds = r3AABB_Union( buckets[index].bounds, primitives[i].aabb );
		}

		// Evaluate splits
		for ( int i = 0; i < R3_BIN_COUNT - 1; ++i )
		{
			int leftCount = 0;
			r3AABB leftBounds = R3_BOUNDS3_EMPTY;
			for ( int k = 0; k <= i; ++k )
			{
				leftCount += buckets[k].count;
				leftBounds = r3AABB_Union( leftBounds, buckets[k].bounds );
			}

			int rightCount = 0;
			r3AABB rightBounds = R3_BOUNDS3_EMPTY;
			for ( int k = i + 1; k < R3_BIN_COUNT; ++k )
			{
				rightCount += buckets[k].count;
				rightBounds = r3AABB_Union( rightBounds, buckets[k].bounds );
			}

			R3_ASSERT( leftCount + rightCount == count );
			if ( leftCount > 0 && rightCount > 0 )
			{
				float cost = leftCount * r3AABB_Area( leftBounds ) + rightCount * r3AABB_Area( rightBounds );

				if ( cost < bestCost )
				{
					bestBucket = i;
					bestCost = cost;

					split.axis = axis;
					split.index = leftCount;
					split.leftBounds = leftBounds;
					split.rightBounds = rightBounds;
				}
			}
		}
	}

	// Partition
	if ( bestBucket >= 0 )
	{
		int axis = split.axis;
		float factor = R3_BIN_COUNT * ( 1.0f - FLT_EPSILON ) /
					   ( r3GetByIndex( bounds.upperBound, axis ) - r3GetByIndex( bounds.lowerBound, axis ) );

		int splitIndex = 0;
		for ( int i = 0; i < count; ++i )
		{
			r3Vec3 center = primitives[i].center;
			int index = (int)( factor * ( r3GetByIndex( center, axis ) - r3GetByIndex( bounds.lowerBound, axis ) ) );

			if ( index <= bestBucket )
			{
				r3Primitive temp = primitives[i];
				primitives[i] = primitives[splitIndex];
				primitives[splitIndex] = temp;
				splitIndex++;
			}
		}
		R3_ASSERT( splitIndex == split.index );
	}

	return split;
}

static r3Split r3SplitHalf( int count, r3Primitive* primitives )
{
	// Split in the middle
	int splitIndex = count / 2;

	r3AABB leftBounds = R3_BOUNDS3_EMPTY;
	for ( int i = 0; i < splitIndex; ++i )
	{
		leftBounds = r3AABB_Union( leftBounds, primitives[i].aabb );
	}

	r3AABB rightBounds = R3_BOUNDS3_EMPTY;
	for ( int i = splitIndex; i < count; ++i )
	{

		rightBounds = r3AABB_Union( rightBounds, primitives[i].aabb );
	}

	r3AABB bounds = r3AABB_Union( leftBounds, rightBounds );
	int axis = r3MajorAxis( r3AABB_Extents( bounds ) );

	r3Split split;
	split.axis = axis;
	split.index = splitIndex;
	split.leftBounds = leftBounds;
	split.rightBounds = rightBounds;

	return split;
}

static r3Split r3SplitMedian( int count, r3Primitive* primitives )
{
	R3_ASSERT( count > 2 );

	r3Vec3 lowerBound = primitives[0].center;
	r3Vec3 upperBound = primitives[0].center;

	for ( int i = 1; i < count; ++i )
	{
		lowerBound = r3Min( lowerBound, primitives[i].center );
		upperBound = r3Max( upperBound, primitives[i].center );
	}

	r3Vec3 d = r3Sub( upperBound, lowerBound );
	r3Vec3 c = r3MulSV( 0.5f, r3Add( lowerBound, upperBound ) );

	r3Split split = { 0 };
	split.index = -1;

	// Partition longest axis using the Hoare partition scheme
	// https://en.wikipedia.org/wiki/Quicksort
	// https://nicholasvadivelu.com/2021/01/11/array-partition/
	int i1 = 0, i2 = count;
	if ( d.x >= d.y && d.x >= d.z )
	{
		split.axis = 0;

		float pivot = c.x;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && primitives[i1].center.x < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && primitives[i2 - 1].center.x >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap primitives
				r3Primitive temp = primitives[i1];
				primitives[i1] = primitives[i2 - 1];
				primitives[i2 - 1] = temp;

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	else if ( d.y >= d.z )
	{
		split.axis = 1;

		float pivot = c.y;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && primitives[i1].center.y < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && primitives[i2 - 1].center.y >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap primitives
				r3Primitive temp = primitives[i1];
				primitives[i1] = primitives[i2 - 1];
				primitives[i2 - 1] = temp;

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	else
	{
		split.axis = 2;

		float pivot = c.z;

		while ( i1 < i2 )
		{
			while ( i1 < i2 && primitives[i1].center.z < pivot )
			{
				i1 += 1;
			};

			while ( i1 < i2 && primitives[i2 - 1].center.z >= pivot )
			{
				i2 -= 1;
			};

			if ( i1 < i2 )
			{
				// Swap primitives
				r3Primitive temp = primitives[i1];
				primitives[i1] = primitives[i2 - 1];
				primitives[i2 - 1] = temp;

				i1 += 1;
				i2 -= 1;
			}
		}
	}
	R3_ASSERT( i1 == i2 );
	R3_ASSERT( 0 <= i1 && i1 < count );

	if ( i1 == 0 || i1 == count - 1 )
	{
		// failed to split
		i1 = count / 2;
	}

	r3AABB leftBounds = R3_BOUNDS3_EMPTY;
	for ( int i = 0; i < i1; ++i )
	{
		leftBounds = r3AABB_Union( leftBounds, primitives[i].aabb );
	}

	r3AABB rightBounds = R3_BOUNDS3_EMPTY;
	for ( int i = i1; i < count; ++i )
	{
		rightBounds = r3AABB_Union( rightBounds, primitives[i].aabb );
	}

	split.index = i1;
	split.leftBounds = leftBounds;
	split.rightBounds = rightBounds;
	return split;
}

#if R3_ENABLE_VALIDATION == 1

static bool r3ValidateSplit( int count, r3Primitive* primitives, const r3Split* split )
{
	if ( split->axis < 0 )
	{
		return false;
	}

	for ( int i = 0; i < split->index; ++i )
	{
		if ( !r3AABB_Contains( split->leftBounds, primitives[i].aabb ) )
		{
			return false;
		}
	}

	for ( int i = split->index; i < count; ++i )
	{
		if ( !r3AABB_Contains( split->rightBounds, primitives[i].aabb ) )
		{
			return false;
		}
	}

	return true;
}

#endif

static int r3BuildRecursive( r3Array( r3MeshNode ) * nodes, int count, r3Primitive* primitives, r3Primitive* base,
							 bool useMedianSplit, int* height )
{
	if ( count > R3_DESIRED_TRIANGLES_PER_LEAF )
	{
		// Try to split the input set using the SAH
		r3Split split;
		if ( useMedianSplit )
		{
			split = r3SplitMedian( count, primitives );
		}
		else
		{
			split = r3SplitBinnedSah( count, primitives );
		}

		if ( split.axis < 0 )
		{
			if ( count > R3_MAXIMUM_TRIANGLES_PER_LEAF )
			{
				// Re-split. This is a less optimal split and can create more false positives!
				split = r3SplitHalf( count, primitives );
			}
			else
			{
				r3AABB bounds = R3_BOUNDS3_EMPTY;
				for ( int i = 0; i < count; ++i )
				{
					bounds = r3AABB_Union( bounds, primitives[i].aabb );
				}

				// We have only a few triangles left. Create a leaf.
				int index = r3Array_AddIndex( *nodes );
				r3StoreLeaf( &nodes->data[index], &bounds, count, (int)( primitives - base ) );

				return index;
			}
		}
		R3_VALIDATE( r3ValidateSplit( count, primitives, &split ) );

		// Allocate node and recurse
		int index = r3Array_AddIndex( *nodes );
		int heightLeft = 0, heightRight = 0;
		int leftIndex = r3BuildRecursive( nodes, split.index, primitives, base, useMedianSplit, &heightLeft );
		int rightIndex =
			r3BuildRecursive( nodes, count - split.index, primitives + split.index, base, useMedianSplit, &heightRight );

		*height = r3MaxInt( heightLeft, heightRight ) + 1;

		R3_UNUSED( leftIndex );
		R3_ASSERT( leftIndex - index == 1 && rightIndex - index > 1 );

		r3AABB aabb = r3AABB_Union( split.leftBounds, split.rightBounds );
		r3MeshNode* node = r3Array_Get( *nodes, index );
		node->data.asNode.axis = split.axis;
		node->data.asNode.childOffset = rightIndex - index;
		node->lowerBound = aabb.lowerBound;
		node->upperBound = aabb.upperBound;

		// Zero so mesh->hash is deterministic
		node->triangleOffset = 0;

		return index;
	}

	r3AABB aabb = R3_BOUNDS3_EMPTY;
	for ( int i = 0; i < count; ++i )
	{
		aabb = r3AABB_Union( aabb, primitives[i].aabb );
	}

	int index = r3Array_AddIndex( *nodes );
	r3StoreLeaf( &nodes->data[index], &aabb, count, (int)( primitives - base ) );

	*height = 1;

	return index;
}

static bool r3SortMeshTriangles( r3MeshData* mesh )
{
	r3MeshTriangle* triangles = r3GetMeshTrianglesWrite( mesh );
	uint8_t* materialIndices = r3GetMeshMaterialIndicesWrite( mesh );

	// Sort triangles in depth-first-order
	int offset = 0;
	r3Array( r3MeshTriangle ) tempTriangles;
	r3Array_CreateN( tempTriangles, mesh->triangleCount );

	r3Array( uint8_t ) tempMaterialIndices;
	r3Array_CreateN( tempMaterialIndices, mesh->triangleCount );

	int count = 0;
	r3MeshNode* stack[R3_MESH_STACK_SIZE];
	stack[count++] = r3GetRootWrite( mesh );

	while ( count > 0 )
	{
		r3MeshNode* node = stack[--count];

		if ( r3IsLeaf( node ) == false )
		{
			if ( count >= R3_MESH_STACK_SIZE - 2 )
			{
				return false;
			}

			stack[count++] = r3GetRightChildWrite( node );
			stack[count++] = r3GetLeftChildWrite( node );
		}
		else
		{
			int triangleCount = node->data.asLeaf.triangleCount;
			int triangleOffset = node->triangleOffset;

			for ( int triangle = 0; triangle < triangleCount; ++triangle )
			{
				int index = triangleOffset + triangle;
				r3Array_Push( tempTriangles, triangles[index] );
				r3Array_Push( tempMaterialIndices, materialIndices[index] );
			}

			node->triangleOffset = offset;
			offset += triangleCount;
		}
	}

	R3_ASSERT( offset == tempTriangles.count );
	R3_ASSERT( tempTriangles.count == mesh->triangleCount );
	R3_ASSERT( tempMaterialIndices.count == mesh->triangleCount );

	// Copy sorted triangle array back to tree
	memcpy( triangles, tempTriangles.data, mesh->triangleCount * sizeof( r3MeshTriangle ) );
	memcpy( materialIndices, tempMaterialIndices.data, mesh->triangleCount * sizeof( uint8_t ) );

	r3Array_Destroy( tempTriangles );
	r3Array_Destroy( tempMaterialIndices );

	return true;
}

typedef struct
{
	int vertex1;
	int vertex2;
	int triangle1;
	int triangle2;
	uint16_t triangleCount;

	// The index of an edge within the parent triangle: 0, 1, or 2. 0xFF is unset
	uint8_t triangleEdgeIndex1;
	uint8_t triangleEdgeIndex2;
} r3MeshEdge;

#define NAME r3EdgeMap
#define KEY_TY uint64_t
#define VAL_TY int
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

#if 0
// todo this is for testing other hash tables
struct r3TestHash
{
	size_t operator()( uint64_t key ) const
	{
		key ^= key >> 23;
		key *= 0x2127599bf4325c37ull;
		key ^= key >> 47;
		return (size_t)key;
	}
};
#endif

// Results for MeshCreationBenchmark
// eastl::hash_map : 4.9703 ms and 5.1445ms with FastHash function
// std::unordered_map : 4.8755 ms and 4.4780ms with FastHash function
// verstable : 3.3968 ms with default FastHash
// no edge identification : 1.7396 ms
static void r3IdentifyEdges( r3MeshData* mesh )
{
	r3MeshTriangle* triangles = r3GetMeshTrianglesWrite( mesh );
	const r3Vec3* vertices = r3GetMeshVertices( mesh );
	uint8_t* flags = r3GetMeshFlagsWrite( mesh );

	int triangleCount = mesh->triangleCount;
	int edgeCount = 3 * triangleCount;
	r3MeshEdge* edges = R3_ALLOC( r3MeshEdge, edgeCount );
	r3Vec3* normals = R3_ALLOC( r3Vec3, triangleCount );

	for ( int i = 0; i < triangleCount; ++i )
	{
		r3MeshTriangle* triangle = triangles + i;
		int i1 = triangle->index1;
		int i2 = triangle->index2;
		int i3 = triangle->index3;

		edges[3 * i + 0].vertex1 = r3MinInt( i1, i2 );
		edges[3 * i + 0].vertex2 = r3MaxInt( i1, i2 );
		edges[3 * i + 0].triangle1 = i;
		edges[3 * i + 0].triangle2 = R3_NULL_INDEX;
		edges[3 * i + 0].triangleEdgeIndex1 = 0;
		edges[3 * i + 0].triangleEdgeIndex2 = 0xFF;
		edges[3 * i + 0].triangleCount = 1;

		edges[3 * i + 1].vertex1 = r3MinInt( i2, i3 );
		edges[3 * i + 1].vertex2 = r3MaxInt( i2, i3 );
		edges[3 * i + 1].triangle1 = i;
		edges[3 * i + 1].triangle2 = R3_NULL_INDEX;
		edges[3 * i + 1].triangleEdgeIndex1 = 1;
		edges[3 * i + 1].triangleEdgeIndex2 = 0xFF;
		edges[3 * i + 1].triangleCount = 1;

		edges[3 * i + 2].vertex1 = r3MinInt( i3, i1 );
		edges[3 * i + 2].vertex2 = r3MaxInt( i3, i1 );
		edges[3 * i + 2].triangle1 = i;
		edges[3 * i + 2].triangle2 = R3_NULL_INDEX;
		edges[3 * i + 2].triangleEdgeIndex1 = 2;
		edges[3 * i + 2].triangleEdgeIndex2 = 0xFF;
		edges[3 * i + 2].triangleCount = 1;

		r3Vec3 v1 = vertices[i1];
		r3Vec3 v2 = vertices[i2];
		r3Vec3 v3 = vertices[i3];

		r3Vec3 e1 = r3Sub( v2, v1 );
		r3Vec3 e2 = r3Sub( v3, v1 );
		r3Vec3 n = r3Cross( e1, e2 );

		normals[i] = r3Normalize( n );
	}

	r3EdgeMap map;
	r3EdgeMap_init( &map );
	r3EdgeMap_reserve( &map, edgeCount );

	uint64_t key = (uint64_t)edges[0].vertex1 << 32 | (uint64_t)edges[0].vertex2;
	r3EdgeMap_insert( &map, key, 0 );

	// Find unique edges and assign adjacency
	for ( int i = 1; i < edgeCount; ++i )
	{
		r3MeshEdge* edge = edges + i;
		key = (uint64_t)edge->vertex1 << 32 | (uint64_t)edge->vertex2;
		r3EdgeMap_itr itr = r3EdgeMap_get( &map, key );

		if ( r3EdgeMap_is_end( itr ) )
		{
			r3EdgeMap_insert( &map, key, i );
		}
		else
		{
			int otherIndex = itr.data->val;
			R3_ASSERT( otherIndex < i );

			r3MeshEdge* base = edges + otherIndex;
			if ( base->triangleCount == 1 )
			{
				base->triangle2 = edge->triangle1;
				base->triangleEdgeIndex2 = edge->triangleEdgeIndex1;
			}

			base->triangleCount += 1;
		}
	}

	r3EdgeMap_cleanup( &map );

	for ( int i = 0; i < edgeCount; ++i )
	{
		r3MeshEdge* edge = edges + i;
		if ( edge->triangleCount != 2 )
		{
			continue;
		}

		R3_ASSERT( edge->triangleEdgeIndex1 < 3 );
		R3_ASSERT( edge->triangleEdgeIndex2 < 3 );

		r3MeshTriangle* triangle1 = triangles + edge->triangle1;
		r3MeshTriangle* triangle2 = triangles + edge->triangle2;
		uint8_t* flag1 = flags + edge->triangle1;
		uint8_t* flag2 = flags + edge->triangle2;

		int j1 = triangle2->index1;
		int j2 = triangle2->index2;
		int j3 = triangle2->index3;

		int opposite = R3_NULL_INDEX;

		switch ( edge->triangleEdgeIndex2 )
		{
			case 0:
				opposite = j3;
				break;

			case 1:
				opposite = j1;
				break;

			case 2:
				opposite = j2;
				break;

			default:
				R3_ASSERT( false );
		}

		int i1 = triangle1->index1;
		int i2 = triangle1->index2;
		int i3 = triangle1->index3;

		r3Vec3 v1 = vertices[i1];
		r3Vec3 v2 = vertices[i2];
		r3Vec3 v3 = vertices[i3];
		r3Vec3 p = vertices[opposite];

		float cos5Deg = 0.9962f;
		float signedVolume = r3SignedVolume( v1, v2, v3, p );
		r3Vec3 n1 = normals[edge->triangle1];
		r3Vec3 n2 = normals[edge->triangle2];
		float cosAngle = r3Dot( n1, n2 );
		if ( signedVolume > 0.0f || cosAngle > cos5Deg )
		{
			int edgeFlags[3] = { r3_concaveEdge1, r3_concaveEdge2, r3_concaveEdge3 };
			*flag1 |= edgeFlags[edge->triangleEdgeIndex1];
			*flag2 |= edgeFlags[edge->triangleEdgeIndex2];
		}

		if ( signedVolume < 0.0f || cosAngle > cos5Deg )
		{
			int edgeFlags[3] = { r3_inverseConcaveEdge1, r3_inverseConcaveEdge2, r3_inverseConcaveEdge3 };
			*flag1 |= edgeFlags[edge->triangleEdgeIndex1];
			*flag2 |= edgeFlags[edge->triangleEdgeIndex2];
		}
	}

	R3_FREE( normals, r3Vec3, triangleCount );
	R3_FREE( edges, r3MeshEdge, edgeCount );
}

r3MeshData* r3CreateGridMesh( int xCount, int zCount, float cellWidth, int materialCount, bool identifyEdges )
{
	R3_ASSERT( 0 <= materialCount && materialCount <= UINT8_MAX );

	// Create vertices
	int vertexCount = ( xCount + 1 ) * ( zCount + 1 );

	r3Array( r3Vec3 ) vertices = { 0 };
	r3Array_Resize( vertices, vertexCount );
	int index = 0;

	float xWidth = cellWidth * xCount;
	float zWidth = cellWidth * zCount;

	float x = -0.5f * xWidth;
	for ( int ix = 0; ix <= xCount; ++ix )
	{
		float z = -0.5f * zWidth;
		for ( int iz = 0; iz <= zCount; ++iz )
		{
			vertices.data[index] = (r3Vec3){ x, 0.0f, z };
			z += cellWidth;
			index += 1;
		}
		x += cellWidth;
	}
	R3_ASSERT( index == vertexCount );

	// Triangles
	int triangleCount = 2 * xCount * zCount;

	r3Array( int ) indices = { 0 };
	r3Array_Resize( indices, 3 * triangleCount );

	r3Array( uint8_t ) materialIndices = { 0 };
	r3Array_Resize( materialIndices, triangleCount );

	int materialIndex = 0;
	index = 0;
	for ( int ix = 0; ix < xCount; ++ix )
	{
		for ( int iz = 0; iz < zCount; ++iz )
		{
			int index1 = iz + ( zCount + 1 ) * ix;
			int index2 = index1 + 1;
			int index3 = index2 + ( zCount + 1 );
			int index4 = index3 - 1;

			R3_ASSERT( index1 < vertexCount );
			R3_ASSERT( index2 < vertexCount );
			R3_ASSERT( index3 < vertexCount );
			R3_ASSERT( index4 < vertexCount );

			indices.data[index + 0] = index1;
			indices.data[index + 1] = index2;
			indices.data[index + 2] = index3;

			indices.data[index + 3] = index3;
			indices.data[index + 4] = index4;
			indices.data[index + 5] = index1;

			if ( materialCount > 0 )
			{
				materialIndices.data[2 * materialIndex + 0] = (uint8_t)( materialIndex % materialCount );
				materialIndices.data[2 * materialIndex + 1] = (uint8_t)( materialIndex % materialCount );
			}

			materialIndex += 1;
			index += 6;
		}
	}
	R3_ASSERT( index == 3 * triangleCount );

	r3MeshDef def = { 0 };
	def.vertexCount = vertices.count;
	def.vertices = vertices.data;
	def.triangleCount = indices.count / 3;
	def.indices = indices.data;
	def.materialIndices = materialCount > 0 ? materialIndices.data : NULL;
	def.useMedianSplit = true;
	def.identifyEdges = identifyEdges;

	r3MeshData* meshData = r3CreateMesh( &def, NULL, 0 );

	r3Array_Destroy( indices );
	r3Array_Destroy( vertices );
	r3Array_Destroy( materialIndices );

	return meshData;
}

r3MeshData* r3CreateWaveMesh( int xCount, int zCount, float cellWidth, float amplitude, float rowFrequency,
							  float columnFrequency )
{
	// Create vertices
	int vertexCount = ( xCount + 1 ) * ( zCount + 1 );

	r3Array( r3Vec3 ) vertices = { 0 };
	r3Array_Resize( vertices, vertexCount );
	int index = 0;

	float xWidth = cellWidth * xCount;
	float zWidth = cellWidth * zCount;

	float omegaZ = 2.0f * R3_PI * rowFrequency * cellWidth;
	float omegaX = 2.0f * R3_PI * columnFrequency * cellWidth;

	float x = -0.5f * xWidth;
	r3CosSin cs = { 0 };
	for ( int ix = 0; ix <= xCount; ++ix )
	{
		cs = r3ComputeCosSin( omegaX * ix );
		float rowHeight = cs.sine;

		float z = -0.5f * zWidth;
		for ( int iz = 0; iz <= zCount; ++iz )
		{
			cs = r3ComputeCosSin( omegaZ * iz );
			float columnHeight = cs.sine;

			float y = amplitude * rowHeight * columnHeight;
			vertices.data[index] = (r3Vec3){ x, y, z };
			z += cellWidth;
			index += 1;
		}
		x += cellWidth;
	}
	R3_ASSERT( index == vertexCount );

	// Triangles
	int triangleCount = 2 * xCount * zCount;

	r3Array( int ) indices = { 0 };
	r3Array_Resize( indices, 3 * triangleCount );

	index = 0;
	for ( int ix = 0; ix < xCount; ++ix )
	{
		for ( int iz = 0; iz < zCount; ++iz )
		{
			int index1 = iz + ( zCount + 1 ) * ix;
			int index2 = index1 + 1;
			int index3 = index2 + ( zCount + 1 );
			int index4 = index3 - 1;

			R3_ASSERT( index1 < vertexCount );
			R3_ASSERT( index2 < vertexCount );
			R3_ASSERT( index3 < vertexCount );
			R3_ASSERT( index4 < vertexCount );

			indices.data[index + 0] = index1;
			indices.data[index + 1] = index2;
			indices.data[index + 2] = index3;

			indices.data[index + 3] = index3;
			indices.data[index + 4] = index4;
			indices.data[index + 5] = index1;

			index += 6;
		}
	}
	R3_ASSERT( index == 3 * triangleCount );

	r3MeshDef def = { 0 };
	def.vertexCount = vertices.count;
	def.vertices = vertices.data;
	def.triangleCount = indices.count / 3;
	def.indices = indices.data;
	def.useMedianSplit = true;
	def.identifyEdges = true;

	r3MeshData* meshData = r3CreateMesh( &def, NULL, 0 );

	r3Array_Destroy( indices );
	r3Array_Destroy( vertices );

	return meshData;
}

r3MeshData* r3CreateTorusMesh( int radialResolution, int tubularResolution, float radius, float thickness )
{
	// Create vertices
	r3Array( r3Vec3 ) vertices = { 0 };

	for ( int radialIndex = 0; radialIndex < radialResolution; radialIndex++ )
	{
		for ( int tubularIndex = 0; tubularIndex < tubularResolution; tubularIndex++ )
		{
			float u = (float)tubularIndex / tubularResolution * R3_TWO_PI;
			float v = (float)radialIndex / radialResolution * R3_TWO_PI;

			float x = ( radius + thickness * r3Cos( v ) ) * r3Cos( u );
			float y = ( radius + thickness * r3Cos( v ) ) * r3Sin( u );
			float z = thickness * r3Sin( v );

			r3Vec3 vertex = { x, y, z };
			r3Array_Push( vertices, vertex );
		}
	}

	// Triangles
	r3Array( int ) indices = { 0 };
	for ( int radialIndex1 = 0; radialIndex1 < radialResolution; radialIndex1++ )
	{
		int radialIndex2 = ( radialIndex1 + 1 ) % radialResolution;
		for ( int tubularIndex1 = 0; tubularIndex1 < tubularResolution; tubularIndex1++ )
		{
			int tubularIndex2 = ( tubularIndex1 + 1 ) % tubularResolution;
			int index1 = radialIndex1 * tubularResolution + tubularIndex1;
			int index2 = radialIndex1 * tubularResolution + tubularIndex2;
			int index3 = radialIndex2 * tubularResolution + tubularIndex2;
			int index4 = radialIndex2 * tubularResolution + tubularIndex1;

			r3Array_Push( indices, index1 );
			r3Array_Push( indices, index2 );
			r3Array_Push( indices, index3 );

			r3Array_Push( indices, index3 );
			r3Array_Push( indices, index4 );
			r3Array_Push( indices, index1 );
		}
	}

	r3MeshDef def = { 0 };
	def.vertexCount = vertices.count;
	def.vertices = vertices.data;
	def.triangleCount = indices.count / 3;
	def.indices = indices.data;
	def.useMedianSplit = false;
	def.identifyEdges = true;

	r3MeshData* meshData = r3CreateMesh( &def, NULL, 0 );

	r3Array_Destroy( vertices );
	r3Array_Destroy( indices );
	return meshData;
}

r3MeshData* r3CreateBoxMesh( r3Vec3 center, r3Vec3 extent, bool identifyEdges )
{
	float x = extent.x;
	float y = extent.y;
	float z = extent.z;
	r3Vec3 vertices[] = {
		{ x, y, z }, { -x, y, z }, { -x, -y, z }, { x, -y, z }, { x, y, -z }, { -x, y, -z }, { -x, -y, -z }, { x, -y, -z },
	};

	for ( int i = 0; i < 8; ++i )
	{
		vertices[i] = r3Add( vertices[i], center );
	}

	int indices[] = {
		0, 1, 3, 1, 2, 3, // front
		0, 4, 1, 1, 4, 5, // top
		0, 3, 7, 4, 0, 7, // right
		4, 7, 5, 6, 5, 7, // back
		1, 5, 2, 6, 2, 5, // left
		3, 2, 7, 6, 7, 2, // bottom
	};

	r3MeshDef def = { 0 };
	def.vertexCount = 8;
	def.vertices = vertices;
	def.triangleCount = 12;
	def.indices = indices;
	def.useMedianSplit = false;
	def.identifyEdges = identifyEdges;

	return r3CreateMesh( &def, NULL, 0 );
}

r3MeshData* r3CreateHollowBoxMesh( r3Vec3 center, r3Vec3 extent )
{
	float x = extent.x;
	float y = extent.y;
	float z = extent.z;
	r3Vec3 vertices[] = {
		{ x, y, z }, { -x, y, z }, { -x, -y, z }, { x, -y, z }, { x, y, -z }, { -x, y, -z }, { -x, -y, -z }, { x, -y, -z },
	};

	for ( int i = 0; i < 8; ++i )
	{
		vertices[i] = r3Add( vertices[i], center );
	}

	int indices[] = {
		3, 1, 0, 3, 2, 1, // front
		1, 4, 0, 5, 4, 1, // top
		7, 3, 0, 7, 0, 4, // right
		5, 7, 4, 7, 5, 6, // back
		2, 5, 1, 5, 2, 6, // left
		7, 2, 3, 2, 7, 6, // bottom
	};

	r3MeshDef def = { 0 };
	def.vertexCount = 8;
	def.vertices = vertices;
	def.triangleCount = 12;
	def.indices = indices;
	def.useMedianSplit = false;
	def.identifyEdges = true;

	return r3CreateMesh( &def, NULL, 0 );
}

r3MeshData* r3CreatePlatformMesh( r3Vec3 center, float height, float topWidth, float bottomWidth )
{
	float hb = 0.5f * bottomWidth;
	float ht = 0.5f * topWidth;
	float hy = 0.5f * height;
	r3Vec3 vertices[] = {
		{ ht, hy, ht },	 { -ht, hy, ht },  { -hb, -hy, hb },  { hb, -hy, hb },
		{ ht, hy, -ht }, { -ht, hy, -ht }, { -hb, -hy, -hb }, { hb, -hy, -hb },
	};

	for ( int i = 0; i < 8; ++i )
	{
		vertices[i] = r3Add( vertices[i], center );
	}

	int indices[] = {
		0, 1, 3, 1, 2, 3, // front
		0, 4, 1, 1, 4, 5, // top
		0, 3, 7, 4, 0, 7, // right
		4, 7, 5, 6, 5, 7, // back
		1, 5, 2, 6, 2, 5, // left
		3, 2, 7, 6, 7, 2, // bottom
	};

	r3MeshDef def = { 0 };
	def.vertexCount = 8;
	def.vertices = vertices;
	def.triangleCount = 12;
	def.indices = indices;
	def.useMedianSplit = true;
	def.identifyEdges = true;

	return r3CreateMesh( &def, NULL, 0 );
}

static void r3CopyVerticesWithStride( r3Vec3* dst, const r3Vec3* src, int count, size_t stride )
{
	if ( stride == sizeof( r3Vec3 ) )
	{
		memcpy( dst, src, count * sizeof( r3Vec3 ) );
		return;
	}

	for ( int i = 0; i < count; ++i )
	{
		dst[i] = *(const r3Vec3*)( (const uint8_t*)src + i * stride );
	}
}

// Stride larger than this likely indicates stride is uninitialized memory.
#define R3_MAX_STRIDE 4096

// todo this should fail if the mesh has a height greater than R3_MESH_STACK_SIZE
r3MeshData* r3CreateMesh( const r3MeshDef* def, int* degenerateTriangleIndices, int degenerateCapacity )
{
	if ( def->stride != 0 && ( def->stride < sizeof( r3Vec3 ) || R3_MAX_STRIDE < def->stride ) )
	{
		return NULL;
	}

	if ( ( def->stride & 3 ) != 0 )
	{
		return NULL;
	}

	if ( def->vertexCount < 3 || def->vertices == NULL || def->triangleCount <= 0 || def->indices == NULL )
	{
		return NULL;
	}

	int triangleCount = def->triangleCount;
	if ( triangleCount == 0 )
	{
		return NULL;
	}

	int vertexCount = def->vertexCount;
	size_t stride = def->stride == 0 ? sizeof( r3Vec3 ) : def->stride;

	r3AABB meshBounds = R3_BOUNDS3_EMPTY;

	// Clone indices and vertices to support welding
	r3Array( int ) indices;
	r3Array_CreateN( indices, 3 * triangleCount );

	r3Array( r3Vec3 ) vertices;
	r3Array_CreateN( vertices, vertexCount );

	if ( def->weldVertices && def->weldTolerance > 0.0f )
	{
		r3Array_Resize( vertices, vertexCount );
		r3Array_Resize( indices, 3 * triangleCount );

		r3WeldData data = {
			.srcVertices = def->vertices,
			.srcIndices = def->indices,
			.dstVertices = vertices.data,
			.dstIndices = indices.data,
			.vertexCount = vertexCount,
			.indexCount = 3 * triangleCount,
			.stride = stride,
		};

		vertices.count = r3WeldVertices( &data, def->weldTolerance );
		vertexCount = vertices.count;
		R3_ASSERT( vertexCount <= def->vertexCount );
	}
	else
	{
		vertices.count = vertexCount;
		r3CopyVerticesWithStride( vertices.data, def->vertices, vertexCount, stride );
		r3Array_Append( indices, def->indices, 3 * triangleCount );
	}

	r3Array( r3Primitive ) primitives;
	r3Array_CreateN( primitives, triangleCount );
	int degenerateCount = 0;
	float minArea = 0.01f * R3_LINEAR_SLOP * R3_LINEAR_SLOP;
	float surfaceArea = 0.0f;
	int materialCount = 1;
	bool clockWise = def->clockWiseWinding;

	for ( int index = 0; index < triangleCount; ++index )
	{
		int index1 = indices.data[3 * index + 0];
		int index2 = indices.data[3 * index + 1];
		int index3 = indices.data[3 * index + 2];

		R3_ASSERT( 0 <= index1 && index1 < vertexCount );
		R3_ASSERT( 0 <= index2 && index2 < vertexCount );
		R3_ASSERT( 0 <= index3 && index3 < vertexCount );

		r3Vec3 vertex1 = vertices.data[index1];
		r3Vec3 vertex2 = vertices.data[index2];
		r3Vec3 vertex3 = vertices.data[index3];

		r3Vec3 normal = r3Cross( r3Sub( vertex2, vertex1 ), r3Sub( vertex3, vertex1 ) );
		float area = 0.5f * r3Length( normal );

		if ( area < minArea )
		{
			// r3Log( "degenerate: %d %d %d\n", index1, index2, index3 );

			if ( index1 != index2 && index1 != index3 && index2 != index3 )
			{
				if ( degenerateTriangleIndices != NULL && degenerateCount < degenerateCapacity )
				{
					degenerateTriangleIndices[degenerateCount] = index;
				}

				degenerateCount += 1;
			}

			continue;
		}

		surfaceArea += area;

		r3AABB box = {
			.lowerBound = r3Min( vertex1, r3Min( vertex2, vertex3 ) ),
			.upperBound = r3Max( vertex1, r3Max( vertex2, vertex3 ) ),
		};

		r3Vec3 center = r3AABB_Center( box );

		r3Primitive primitive = {
			.aabb = box,
			.center = center,
			.triangleIndex = index,
		};
		r3Array_Push( primitives, primitive );

		if ( def->materialIndices != NULL )
		{
			materialCount = r3MaxInt( materialCount, def->materialIndices[index] + 1 );
		}

		meshBounds = r3AABB_Union( meshBounds, box );
	}

	// Update triangle count due to degenerates being skipped
	triangleCount = primitives.count;

	if ( r3IsSaneAABB( meshBounds ) == false )
	{
		r3Array_Destroy( primitives );
		r3Array_Destroy( indices );
		r3Array_Destroy( vertices );
		return NULL;
	}

	// Build the tree (this reorders the builder triangles)
	r3Array( r3MeshNode ) tempNodes;
	r3Array_CreateN( tempNodes, 2 * triangleCount - 1 );

	int treeHeight = 0;
	r3BuildRecursive( &tempNodes, triangleCount, primitives.data, primitives.data, def->useMedianSplit, &treeHeight );

	// Allocate the mesh
	size_t byteCount = r3AlignUp8( sizeof( r3MeshData ) );
	int nodeOffset = (int)byteCount;
	byteCount += r3AlignUp8( tempNodes.count * sizeof( r3MeshNode ) );
	int vertexOffset = (int)byteCount;
	byteCount += r3AlignUp8( vertexCount * sizeof( r3Vec3 ) );
	int triangleOffset = (int)byteCount;
	byteCount += r3AlignUp8( triangleCount * sizeof( r3MeshTriangle ) );
	int materialIndicesOffset = (int)byteCount;
	byteCount += r3AlignUp8( triangleCount * sizeof( uint8_t ) );
	int flagsOffset = (int)byteCount;
	byteCount += r3AlignUp8( triangleCount * sizeof( uint8_t ) );

	r3MeshData* mesh = r3Alloc( byteCount );

	// zero initialize for determinism
	memset( mesh, 0, byteCount );

	mesh->version = R3_MESH_VERSION;
	mesh->byteCount = (int)byteCount;
	mesh->bounds = meshBounds;
	mesh->surfaceArea = surfaceArea;
	mesh->nodeCount = tempNodes.count;
	mesh->treeHeight = treeHeight;
	mesh->vertexCount = vertexCount;
	mesh->triangleCount = triangleCount;
	mesh->degenerateCount = degenerateCount;
	mesh->nodeOffset = nodeOffset;
	mesh->vertexOffset = vertexOffset;
	mesh->triangleOffset = triangleOffset;
	mesh->materialOffset = materialIndicesOffset;
	mesh->materialCount = materialCount;
	mesh->flagsOffset = flagsOffset;

	r3MeshNode* nodes = r3GetMeshNodesWrite( mesh );
	r3MeshTriangle* triangles = r3GetMeshTrianglesWrite( mesh );
	r3Vec3* meshVertices = r3GetMeshVerticesWrite( mesh );
	uint8_t* materialIndices = r3GetMeshMaterialIndicesWrite( mesh );
	uint8_t* flags = r3GetMeshFlagsWrite( mesh );

	memcpy( nodes, tempNodes.data, tempNodes.count * sizeof( r3MeshNode ) );
	memcpy( meshVertices, vertices.data, vertexCount * sizeof( r3Vec3 ) );

	for ( int index = 0; index < triangleCount; ++index )
	{
		r3Primitive primitive = primitives.data[index];

		int i1 = 3 * primitive.triangleIndex + 0;
		int i2 = 3 * primitive.triangleIndex + 1;
		int i3 = 3 * primitive.triangleIndex + 2;
		if ( clockWise )
		{
			R3_SWAP( i2, i3 );
		}

		triangles[index].index1 = indices.data[i1];
		triangles[index].index2 = indices.data[i2];
		triangles[index].index3 = indices.data[i3];
		flags[index] = 0;

		// Copy material indices if they exist. Otherwise the material indices are all zeroes.
		if ( def->materialIndices != NULL )
		{
			uint8_t materialIndex = def->materialIndices[primitive.triangleIndex];
			materialIndices[index] = materialIndex;
		}
	}

	// Sort triangle in DFS order. Casts and volume queries will return sorted arrays.
	// This also sorts material indices, but not the materials.
	// This can fail if the BVH height is too large.
	bool success = r3SortMeshTriangles( mesh );
	if ( success == false )
	{
		r3Array_Destroy( tempNodes );
		r3Array_Destroy( primitives );
		r3Array_Destroy( indices );
		r3Array_Destroy( vertices );
		r3Free( mesh, byteCount );
		return NULL;
	}

	if ( def->identifyEdges )
	{
		r3IdentifyEdges( mesh );
	}

	R3_VALIDATE( r3IsNonDegenerate( mesh, minArea ) );
	R3_VALIDATE( r3IsConsistent( mesh ) );

	r3Array_Destroy( tempNodes );
	r3Array_Destroy( primitives );
	r3Array_Destroy( indices );
	r3Array_Destroy( vertices );

	mesh->hash = 0;
	mesh->hash = r3Hash64NonZero( (uint8_t*)mesh, mesh->byteCount );

	return mesh;
}

void r3DestroyMesh( r3MeshData* mesh )
{
	r3Free( mesh, mesh->byteCount );
}

bool r3OverlapMesh( const r3Mesh* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	R3_ASSERT( proxy->count > 0 );
	r3SimplexCache cache = { 0 };

	r3Vec3 buffer[R3_MAX_SHAPE_CAST_POINTS];
	r3ShapeProxy localProxy = r3MakeLocalProxy( proxy, shapeTransform, buffer );
	r3AABB aabb = r3ComputeProxyAABB( &localProxy );

	r3Vec3 meshScale = shape->scale;

	// Scale may have reflection so min/max may become invalid when unscaled
	r3V32 scale = r3LoadV( &meshScale.x );
	r3V32 invScale = r3DivV( r3_oneV, scale );
	r3V32 temp1 = r3MulV( invScale, r3LoadV( &aabb.lowerBound.x ) );
	r3V32 temp2 = r3MulV( invScale, r3LoadV( &aabb.upperBound.x ) );
	r3V32 invScaledBoundsMin = r3MinV( temp1, temp2 );
	r3V32 invScaledBoundsMax = r3MaxV( temp1, temp2 );
	r3V32 invScaledBoundsCenter = r3MulV( r3_halfV, r3AddV( invScaledBoundsMin, invScaledBoundsMax ) );
	r3V32 invScaledBoundsExtent = r3SubV( invScaledBoundsMax, invScaledBoundsCenter );

	r3DistanceInput input;
	input.proxyB = localProxy;
	input.transform = r3Transform_identity;
	input.useRadii = true;

	int count = 0;
	const r3MeshNode* stack[R3_MESH_STACK_SIZE];
	const r3MeshNode* node = r3GetRoot( shape->data );
	const r3MeshTriangle* triangles = r3GetMeshTriangles( shape->data );
	const r3Vec3* vertices = r3GetMeshVertices( shape->data );

	while ( true )
	{
		// Test node overlap in unscaled space
		r3V32 nodeMin = r3LoadV( &node->lowerBound.x );
		r3V32 nodeMax = r3LoadV( &node->upperBound.x );
		if ( r3TestBoundsOverlap( nodeMin, nodeMax, invScaledBoundsMin, invScaledBoundsMax ) )
		{
			if ( r3IsLeaf( node ) )
			{
				int triangleCount = node->data.asLeaf.triangleCount;
				int triangleOffset = node->triangleOffset;

				for ( int index = 0; index < triangleCount; ++index )
				{
					int triangleIndex = triangleOffset + index;
					r3MeshTriangle triangle = triangles[triangleIndex];

					r3Vec3 vertex1 = vertices[triangle.index1];
					r3Vec3 vertex2 = vertices[triangle.index2];
					r3Vec3 vertex3 = vertices[triangle.index3];
					r3V32 v1 = r3LoadV( &vertex1.x );
					r3V32 v2 = r3LoadV( &vertex2.x );
					r3V32 v3 = r3LoadV( &vertex3.x );

					// Bounding box overlap test in unscaled space
					if ( r3TestBoundsTriangleOverlap( invScaledBoundsCenter, invScaledBoundsExtent, v1, v2, v3 ) )
					{
						// Shape-triangle overlap test in scaled space. Winding order doesn't matter.
						r3Vec3 triangleVertices[] = { r3Mul( meshScale, vertex1 ), r3Mul( meshScale, vertex2 ),
													  r3Mul( meshScale, vertex3 ) };
						input.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

						// reset the cache
						cache.count = 0;

						// get distance between triangle and query shape
						r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

						float tolerance = 0.1f * R3_LINEAR_SLOP;
						if ( output.distance < tolerance )
						{
							// overlap detected
							return true;
						}
					}
				}
			}
			else
			{
				// Recurse
				R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
				stack[count++] = r3GetRightChild( node );
				node = r3GetLeftChild( node );

				continue;
			}
		}

		if ( count == 0 )
		{
			break;
		}
		node = stack[--count];
	}

	return false;
}

r3AABB r3ComputeMeshAABB( const r3MeshData* shape, r3Transform transform, r3Vec3 scale )
{
	r3Vec3 scaledLower = r3Mul( scale, shape->bounds.lowerBound );
	r3Vec3 scaledUpper = r3Mul( scale, shape->bounds.upperBound );
	r3AABB bounds = { r3Min( scaledLower, scaledUpper ), r3Max( scaledLower, scaledUpper ) };
	return r3AABB_Transform( transform, bounds );
}

r3CastOutput r3RayCastMesh( const r3Mesh* mesh, const r3RayCastInput* input )
{
	const r3MeshData* data = mesh->data;
	r3Vec3 meshScale = mesh->scale;

	r3CastOutput bestOutput = { 0 };
	bestOutput.fraction = input->maxFraction;
	bestOutput.triangleIndex = R3_NULL_INDEX;

	r3V32 lambda = r3SplatV( input->maxFraction );

	r3V32 rayStart = r3LoadV( &input->origin.x );
	r3V32 rayDelta = r3LoadV( &input->translation.x );

	r3V32 scale = r3LoadV( &meshScale.x );
	r3V32 invScale = r3DivV( r3_oneV, scale );
	bool ccw = meshScale.x * meshScale.y * meshScale.z > 0.0f;

	// Use the inverse scaled ray for traversal of the BVH
	r3V32 invScaledRayStart = r3MulV( invScale, rayStart );
	r3V32 invScaledRayDelta = r3MulV( invScale, rayDelta );
	r3V32 invScaledRayEnd = r3AddV( invScaledRayStart, r3MulV( lambda, invScaledRayDelta ) );
	r3V32 invScaledRayMin = r3MinV( invScaledRayStart, invScaledRayEnd );
	r3V32 invScaledRayMax = r3MaxV( invScaledRayStart, invScaledRayEnd );

	int count = 0;
	const r3MeshNode* stack[R3_MESH_STACK_SIZE];
	const r3MeshNode* node = r3GetRoot( data );
	const r3MeshTriangle* triangles = r3GetMeshTriangles( data );
	const r3Vec3* vertices = r3GetMeshVertices( data );
	const uint8_t* materialIndices = r3GetMeshMaterialIndices( data );

	while ( true )
	{
		// Test node/ray overlap using SAT
		r3V32 nodeMin = r3LoadV( &node->lowerBound.x );
		r3V32 nodeMax = r3LoadV( &node->upperBound.x );
		if ( r3TestBoundsOverlap( nodeMin, nodeMax, invScaledRayMin, invScaledRayMax ) &&
			 r3TestBoundsRayOverlap( nodeMin, nodeMax, invScaledRayStart, invScaledRayDelta ) )
		{
			// SAT: The node and ray overlap - process leaf node or recurse
			if ( r3IsLeaf( node ) )
			{
				int triangleCount = node->data.asLeaf.triangleCount;
				int triangleOffset = node->triangleOffset;

				for ( int index = 0; index < triangleCount; ++index )
				{
					int triangleIndex = triangleOffset + index;
					r3MeshTriangle triangle = triangles[triangleIndex];

					// Collide ray with triangle in scaled space
					r3Vec3 vertex1 = r3Mul( meshScale, vertices[triangle.index1] );
					r3Vec3 vertex2, vertex3;

					// The CPU should predict this branch
					if ( ccw )
					{
						vertex2 = r3Mul( meshScale, vertices[triangle.index2] );
						vertex3 = r3Mul( meshScale, vertices[triangle.index3] );
					}
					else
					{
						vertex2 = r3Mul( meshScale, vertices[triangle.index3] );
						vertex3 = r3Mul( meshScale, vertices[triangle.index2] );
					}

					// Collide ray with triangle in scaled space
					r3V32 v1 = r3LoadV( &vertex1.x );
					r3V32 v2 = r3LoadV( &vertex2.x );
					r3V32 v3 = r3LoadV( &vertex3.x );

					float alpha = r3IntersectRayTriangle( rayStart, rayDelta, v1, v2, v3 );
					R3_ASSERT( 0 <= alpha && alpha <= 1.0f );

					if ( alpha < bestOutput.fraction )
					{
						r3Vec3 edge1 = r3Sub( vertex2, vertex1 );
						r3Vec3 edge2 = r3Sub( vertex3, vertex1 );
						bestOutput.normal = r3Normalize( r3Cross( edge1, edge2 ) );
						bestOutput.point = r3Add( input->origin, r3MulSV( alpha, input->translation ) );
						bestOutput.fraction = alpha;
						bestOutput.triangleIndex = triangleIndex;
						bestOutput.materialIndex = materialIndices[triangleIndex];
						bestOutput.hit = true;

						// Update ray bounds in unscaled space
						lambda = r3SplatV( alpha );
						invScaledRayEnd = r3AddV( invScaledRayStart, r3MulV( lambda, invScaledRayDelta ) );
						invScaledRayMin = r3MinV( invScaledRayStart, invScaledRayEnd );
						invScaledRayMax = r3MaxV( invScaledRayStart, invScaledRayEnd );
					}
				}
			}
			else
			{
				// Determine traversal order (front -> back) and recurse
				int axis = node->data.asNode.axis;
				if ( r3GetV( invScaledRayDelta, axis ) > 0.0f )
				{
					R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
					stack[count++] = r3GetRightChild( node );
					node = r3GetLeftChild( node );
				}
				else
				{
					R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
					stack[count++] = r3GetLeftChild( node );
					node = r3GetRightChild( node );
				}

				continue;
			}
		}

		if ( count == 0 )
		{
			break;
		}
		node = stack[--count];
	}

	return bestOutput;
}

r3CastOutput r3ShapeCastMesh( const r3Mesh* mesh, const r3ShapeCastInput* input )
{
	const r3MeshData* data = mesh->data;
	r3Vec3 meshScale = mesh->scale;

	r3CastOutput bestOutput = { 0 };
	bestOutput.fraction = input->maxFraction;
	bestOutput.triangleIndex = R3_NULL_INDEX;

	r3V32 lambda = r3SplatV( input->maxFraction );

	r3AABB shapeBounds = r3MakeAABB( input->proxy.points, input->proxy.count, input->proxy.radius );
	r3Vec3 center = r3AABB_Center( shapeBounds );
	r3Vec3 extents = r3AABB_Extents( shapeBounds );
	r3V32 shapeExtent = r3LoadV( &extents.x );

	r3V32 rayStart = r3LoadV( &center.x );
	r3V32 rayDelta = r3LoadV( &input->translation.x );
	r3V32 rayEnd = r3AddV( rayStart, r3MulV( lambda, rayDelta ) );
	r3V32 rayMin = r3MinV( rayStart, rayEnd );
	r3V32 rayMax = r3MaxV( rayStart, rayEnd );

	r3V32 scale = r3LoadV( &meshScale.x );
	r3V32 invScale = r3DivV( r3_oneV, scale );
	r3V32 absInvScale = r3AbsV( invScale );
	bool ccw = meshScale.x * meshScale.y * meshScale.z > 0.0f;

	// Use the inverse scaled shape cast for traversal of the BVH
	r3V32 invScaledRayStart = r3MulV( invScale, rayStart );
	r3V32 invScaledRayDelta = r3MulV( invScale, rayDelta );
	r3V32 invScaledRayEnd = r3AddV( invScaledRayStart, r3MulV( lambda, invScaledRayDelta ) );
	r3V32 invScaledRayMin = r3MinV( invScaledRayStart, invScaledRayEnd );
	r3V32 invScaledRayMax = r3MaxV( invScaledRayStart, invScaledRayEnd );
	r3V32 invScaledShapeExtent = r3MulV( absInvScale, shapeExtent );

	int count = 0;
	const r3MeshNode* stack[R3_MESH_STACK_SIZE];
	const r3MeshNode* node = r3GetRoot( data );
	const r3MeshTriangle* triangles = r3GetMeshTriangles( data );
	const r3Vec3* vertices = r3GetMeshVertices( data );
	const uint8_t* materialIndices = r3GetMeshMaterialIndices( data );

	while ( true )
	{
		// Test node/ray overlap using SAT in unscaled space
		r3V32 nodeMin = r3SubV( r3LoadV( &node->lowerBound.x ), invScaledShapeExtent );
		r3V32 nodeMax = r3AddV( r3LoadV( &node->upperBound.x ), invScaledShapeExtent );

		if ( r3TestBoundsOverlap( nodeMin, nodeMax, invScaledRayMin, invScaledRayMax ) &&
			 r3TestBoundsRayOverlap( nodeMin, nodeMax, invScaledRayStart, invScaledRayDelta ) )
		{
			// SAT: The node and ray overlap - process leaf node or recurse
			if ( r3IsLeaf( node ) )
			{
				int triangleCount = node->data.asLeaf.triangleCount;
				int triangleOffset = node->triangleOffset;

				for ( int index = 0; index < triangleCount; ++index )
				{
					int triangleIndex = triangleOffset + index;
					r3MeshTriangle triangle = triangles[triangleIndex];

					// Collide shape with triangle in scaled space
					r3Vec3 vertex1 = r3Mul( meshScale, vertices[triangle.index1] );
					r3Vec3 vertex2, vertex3;

					// The CPU should predict this branch
					if ( ccw )
					{
						vertex2 = r3Mul( meshScale, vertices[triangle.index2] );
						vertex3 = r3Mul( meshScale, vertices[triangle.index3] );
					}
					else
					{
						vertex2 = r3Mul( meshScale, vertices[triangle.index3] );
						vertex3 = r3Mul( meshScale, vertices[triangle.index2] );
					}

					r3V32 v1 = r3LoadV( &vertex1.x );
					r3V32 v2 = r3LoadV( &vertex2.x );
					r3V32 v3 = r3LoadV( &vertex3.x );

					r3V32 triangleMin = r3SubV( r3MinV( v1, r3MinV( v2, v3 ) ), shapeExtent );
					r3V32 triangleMax = r3AddV( r3MaxV( v1, r3MaxV( v2, v3 ) ), shapeExtent );

					// Test extended triangle vs ray bounds overlap in scaled space. Skip edge tests.
					bool overlap = r3TestBoundsOverlap( triangleMin, triangleMax, rayMin, rayMax );
					if (overlap == false)
					{
						continue;
					}

					// This test is in scaled space. vertices and center are scaled.
					float signedVolume = r3SignedVolume( vertex1, vertex2, vertex3, center );
					if ( signedVolume < 0.0f )
					{
						// Backside
						continue;
					}

					// Collide shape with triangle in scaled space.
					r3Vec3 origin = vertex1;
					r3Vec3 triangleVertices[] = { r3Vec3_zero, r3Sub( vertex2, origin ), r3Sub( vertex3, origin ) };
					r3Transform shiftedOrigin = { r3Neg( origin ), r3Quat_identity };

					r3ShapeCastPairInput pairInput;
					pairInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };
					pairInput.proxyB = input->proxy;
					pairInput.transform = shiftedOrigin;
					pairInput.maxFraction = bestOutput.fraction;
					pairInput.translationB = input->translation;
					pairInput.canEncroach = input->canEncroach;

					r3CastOutput pairOutput = r3ShapeCast( &pairInput );

					if ( pairOutput.hit )
					{
						pairOutput.point = r3Add( pairOutput.point, origin );

						bestOutput = pairOutput;
						bestOutput.triangleIndex = triangleIndex;
						bestOutput.materialIndex = materialIndices[triangleIndex];

						// Update ray bounds in scaled space
						lambda = r3SplatV( pairOutput.fraction );
						rayEnd = r3AddV( rayStart, r3MulV( lambda, rayDelta ) );
						rayMin = r3MinV( rayStart, rayEnd );
						rayMax = r3MaxV( rayStart, rayEnd );

						// Ray bounds in unscaled space
						invScaledRayEnd = r3AddV( invScaledRayStart, r3MulV( lambda, invScaledRayDelta ) );
						invScaledRayMin = r3MinV( invScaledRayStart, invScaledRayEnd );
						invScaledRayMax = r3MaxV( invScaledRayStart, invScaledRayEnd );
					}
				}
			}
			else
			{
				// Determine traversal order (front -> back) and recurse
				int axis = node->data.asNode.axis;
				if ( r3GetV( invScaledRayDelta, axis ) > 0.0f )
				{
					R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
					stack[count++] = r3GetRightChild( node );
					node = r3GetLeftChild( node );
				}
				else
				{
					R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
					stack[count++] = r3GetLeftChild( node );
					node = r3GetRightChild( node );
				}

				continue;
			}
		}

		if ( count == 0 )
		{
			break;
		}
		node = stack[--count];
	}

	return bestOutput;
}

int r3CollideMoverAndMesh( r3PlaneResult* planes, int capacity, const r3Mesh* shape, const r3Capsule* mover )
{
	if ( capacity == 0 )
	{
		return 0;
	}

	r3DistanceInput distanceInput = { 0 };
	distanceInput.proxyB = (r3ShapeProxy){ &mover->center1, 2, 0.0f };
	distanceInput.transform = r3Transform_identity;
	distanceInput.useRadii = false;

	r3SimplexCache cache = { 0 };
	float radius = mover->radius;
	r3Vec3 center = r3Lerp( mover->center1, mover->center2, 0.5f );
	r3V32 center1 = r3LoadV( &mover->center1.x );
	r3V32 center2 = r3LoadV( &mover->center2.x );
	r3V32 r = r3SplatV( radius );
	r3V32 boundsMin = r3SubV( r3MinV( center1, center2 ), r );
	r3V32 boundsMax = r3AddV( r3MaxV( center1, center2 ), r );

	// Scale may have reflection so min/max may become invalid when unscaled
	r3Vec3 meshScale = shape->scale;
	bool ccw = meshScale.x * meshScale.y * meshScale.z > 0.0f;
	r3V32 scale = r3LoadV( &meshScale.x );
	r3V32 invScale = r3DivV( r3_oneV, scale );
	r3V32 temp1 = r3MulV( invScale, boundsMin );
	r3V32 temp2 = r3MulV( invScale, boundsMax );
	r3V32 invScaledBoundsMin = r3MinV( temp1, temp2 );
	r3V32 invScaledBoundsMax = r3MaxV( temp1, temp2 );
	r3V32 invScaledBoundsCenter = r3MulV( r3_halfV, r3AddV( invScaledBoundsMin, invScaledBoundsMax ) );
	r3V32 invScaledBoundsExtent = r3SubV( invScaledBoundsMax, invScaledBoundsCenter );

	int count = 0;
	const r3MeshNode* stack[R3_MESH_STACK_SIZE];
	const r3MeshNode* node = r3GetRoot( shape->data );
	const r3MeshTriangle* triangles = r3GetMeshTriangles( shape->data );
	const r3Vec3* vertices = r3GetMeshVertices( shape->data );
	const uint8_t* materialIndices = r3GetMeshMaterialIndices( shape->data );

	int planeCount = 0;
	while ( planeCount < capacity )
	{
		// Test node overlap in unscaled space
		r3V32 nodeMin = r3LoadV( &node->lowerBound.x );
		r3V32 nodeMax = r3LoadV( &node->upperBound.x );
		if ( r3TestBoundsOverlap( nodeMin, nodeMax, invScaledBoundsMin, invScaledBoundsMax ) )
		{
			if ( r3IsLeaf( node ) )
			{
				int triangleCount = node->data.asLeaf.triangleCount;
				int triangleOffset = node->triangleOffset;

				for ( int index = 0; index < triangleCount; ++index )
				{
					int triangleIndex = triangleOffset + index;
					r3MeshTriangle triangle = triangles[triangleIndex];

					r3Vec3 vertex1 = vertices[triangle.index1];
					r3Vec3 vertex2 = vertices[triangle.index2];
					r3Vec3 vertex3 = vertices[triangle.index3];

					if ( ccw == false )
					{
						R3_SWAP( vertex2, vertex3 );
					}

					r3V32 v1 = r3LoadV( &vertex1.x );
					r3V32 v2 = r3LoadV( &vertex2.x );
					r3V32 v3 = r3LoadV( &vertex3.x );

					// Test triangle bounds overlap in unscaled space
					if ( r3TestBoundsTriangleOverlap( invScaledBoundsCenter, invScaledBoundsExtent, v1, v2, v3 ) )
					{
						// Compute shape distance in scaled space.
						r3Vec3 triangleVertices[] = { r3Mul( meshScale, vertex1 ), r3Mul( meshScale, vertex2 ),
													  r3Mul( meshScale, vertex3 ) };

						// Vertices and center are in scaled space.
						float signedVolume =
							r3SignedVolume( triangleVertices[0], triangleVertices[1], triangleVertices[2], center );
						if ( signedVolume < 0.0f )
						{
							// Backside
							continue;
						}

						distanceInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

						// reset the cache
						cache.count = 0;

						// get distance between triangle and query shape
						r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );

						if ( distanceOutput.distance == 0.0f )
						{
							// deep overlap
						}
						else if ( distanceOutput.distance <= mover->radius )
						{
							r3Plane plane = { distanceOutput.normal, mover->radius - distanceOutput.distance };
							planes[planeCount] =
								(r3PlaneResult){ plane, distanceOutput.pointA, triangleIndex, 0, materialIndices[triangleIndex] };
							planeCount += 1;

							if ( planeCount == capacity )
							{
								return planeCount;
							}
						}
					}
				}
			}
			else
			{
				// Recurse
				R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
				stack[count++] = r3GetRightChild( node );
				node = r3GetLeftChild( node );

				continue;
			}
		}

		if ( count == 0 )
		{
			break;
		}
		node = stack[--count];
	}

	return planeCount;
}

void r3QueryMesh( const r3Mesh* mesh, r3AABB bounds, r3MeshQueryFcn* fcn, void* context )
{
	r3Vec3 meshScale = mesh->scale;
	bool ccw = meshScale.x * meshScale.y * meshScale.z > 0.0f;

	// Scale may have reflection so min/max may become invalid when unscaled
	r3V32 scale = r3LoadV( &meshScale.x );
	r3V32 invScale = r3DivV( r3_oneV, scale );
	r3V32 temp1 = r3MulV( invScale, r3LoadV( &bounds.lowerBound.x ) );
	r3V32 temp2 = r3MulV( invScale, r3LoadV( &bounds.upperBound.x ) );
	r3V32 invScaledBoundsMin = r3MinV( temp1, temp2 );
	r3V32 invScaledBoundsMax = r3MaxV( temp1, temp2 );
	r3V32 invScaledBoundsCenter = r3MulV( r3_halfV, r3AddV( invScaledBoundsMin, invScaledBoundsMax ) );
	r3V32 invScaledBoundsExtent = r3SubV( invScaledBoundsMax, invScaledBoundsCenter );

	const r3MeshData* data = mesh->data;

	int count = 0;
	const r3MeshNode* stack[R3_MESH_STACK_SIZE];
	const r3MeshNode* node = r3GetRoot( data );
	const r3MeshTriangle* triangles = r3GetMeshTriangles( data );
	const r3Vec3* vertices = r3GetMeshVertices( data );

	// Test node overlap in unscaled space
	if ( r3TestBoundsOverlap( r3LoadV( &node->lowerBound.x ), r3LoadV( &node->upperBound.x ), invScaledBoundsMin,
							  invScaledBoundsMax ) == false )
	{
		return;
	}

	while ( true )
	{
		if ( r3IsLeaf( node ) )
		{
			int triangleCount = node->data.asLeaf.triangleCount;
			int triangleOffset = node->triangleOffset;

			for ( int index = 0; index < triangleCount; ++index )
			{
				int triangleIndex = triangleOffset + index;
				r3MeshTriangle triangle = triangles[triangleIndex];

				r3Vec3 vertex1 = vertices[triangle.index1];
				r3Vec3 vertex2 = vertices[triangle.index2];
				r3Vec3 vertex3 = vertices[triangle.index3];
				r3V32 v1 = r3LoadV( &vertex1.x );
				r3V32 v2 = r3LoadV( &vertex2.x );
				r3V32 v3 = r3LoadV( &vertex3.x );

				// Perform triangle overlap test in unscaled space.
				// todo it is possible that some margins are getting scaled
				if ( r3TestBoundsTriangleOverlap( invScaledBoundsCenter, invScaledBoundsExtent, v1, v2, v3 ) )
				{
					r3Vec3 a = r3Mul( meshScale, vertex1 );
					r3Vec3 b, c;
					if ( ccw )
					{
						b = r3Mul( meshScale, vertex2 );
						c = r3Mul( meshScale, vertex3 );
					}
					else
					{
						b = r3Mul( meshScale, vertex3 );
						c = r3Mul( meshScale, vertex2 );
					}

					bool result = fcn( a, b, c, triangleIndex, context );
					if ( result == false )
					{
						return;
					}
				}
			}
		}
		else
		{
			const r3MeshNode* leftChild = r3GetLeftChild( node );
			const r3MeshNode* rightChild = r3GetRightChild( node );

			bool overlapLeft = r3TestBoundsOverlap( r3LoadV( &leftChild->lowerBound.x ), r3LoadV( &leftChild->upperBound.x ),
													invScaledBoundsMin, invScaledBoundsMax );
			bool overlapRight = r3TestBoundsOverlap( r3LoadV( &rightChild->lowerBound.x ),
													 r3LoadV( &rightChild->upperBound.x ), invScaledBoundsMin, invScaledBoundsMax );

			if ( overlapLeft )
			{
				if ( overlapRight )
				{
					R3_ASSERT( count <= R3_MESH_STACK_SIZE - 1 );
					stack[count++] = rightChild;
				}

				node = leftChild;
				continue;
			}

			if ( overlapRight )
			{
				node = rightChild;
				continue;
			}
		}

		if ( count == 0 )
		{
			break;
		}
		node = stack[--count];
	}
}
