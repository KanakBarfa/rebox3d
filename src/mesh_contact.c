// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "contact.h"
#include "ctz.h"
#include "manifold.h"
#include "physics_world.h"
#include "qsort.h"
#include "relativistic_geometry.h"
#include "shape.h"
#include "simd.h"

#include "rebox3d/types.h"

#include <stdio.h>

#define R3_MAX_POINTS_PER_TRIANGLE 32

#if R3_ENABLE_VALIDATION
static bool r3IsSorted( const int* array, int count )
{
	for ( int i = 0; i < count - 1; ++i )
	{
		if ( array[i] >= array[i + 1] )
		{
			return false;
		}
	}

	return true;
}
#endif

typedef struct r3TriangleQueryContext
{
	int* indices;
	int capacity;
	int count;
} r3TriangleQueryContext;

static bool r3CollectTriangleIndicesCallback( r3Vec3 a, r3Vec3 b, r3Vec3 c, int triangleIndex, void* context )
{
	R3_UNUSED( a, b, c );
	r3TriangleQueryContext* triangleContext = (r3TriangleQueryContext*)context;
	if ( triangleContext->count == triangleContext->capacity )
	{
		return false;
	}
	triangleContext->indices[triangleContext->count] = triangleIndex;
	triangleContext->count += 1;
	return triangleContext->count < triangleContext->capacity;
}

static int r3QueryMeshTriangles( int* indices, int capacity, const r3Mesh* mesh, r3AABB bounds )
{
	r3TriangleQueryContext context = {
		.indices = indices,
		.capacity = capacity,
		.count = 0,
	};

	r3QueryMesh( mesh, bounds, r3CollectTriangleIndicesCallback, &context );
	return context.count;
}

static int r3QueryHeightFieldTriangles( int* indices, int capacity, const r3HeightFieldData* heightField, r3AABB bounds )
{
	r3TriangleQueryContext context = {
		.indices = indices,
		.capacity = capacity,
		.count = 0,
	};

	r3QueryHeightField( heightField, bounds, r3CollectTriangleIndicesCallback, &context );
	return context.count;
}

static void r3RefreshCache( r3Contact* contact, const r3Shape* shapeA, r3WorldTransform xfA, const r3AABB* bounds, r3Arena arena )
{
	R3_ASSERT( shapeA->type == r3_meshShape || shapeA->type == r3_heightShape );

	r3MeshContact* meshContact = &contact->meshContact;

	// If the dynamic body didn't move out of the cached query bounds we are done!
	if ( r3AABB_Contains( meshContact->queryBounds, *bounds ) )
	{
		if ( shapeA->type == r3_meshShape )
		{
			for ( int i = 0; i < contact->meshContact.triangleCache.count; ++i )
			{
				R3_ASSERT( 0 <= contact->meshContact.triangleCache.data[i].triangleIndex &&
						   contact->meshContact.triangleCache.data[i].triangleIndex < shapeA->mesh.data->triangleCount );
			}
		}

		return;
	}

	// Enlarge to the query bounds to absorb small movement
	float radius = R3_MAX_AABB_MARGIN + R3_SPECULATIVE_DISTANCE;
	r3Vec3 extension = { radius, radius, radius };
	meshContact->queryBounds.lowerBound = r3Sub( bounds->lowerBound, extension );
	meshContact->queryBounds.upperBound = r3Add( bounds->upperBound, extension );

	// Query triangles
	int triangleCapacity = R3_MAX_MESH_CONTACT_TRIANGLES;
	int* triangleIndices = r3Bump( &arena, R3_MAX_MESH_CONTACT_TRIANGLES * sizeof( int ) );

	// Bounds are in world space. Convert to the local mesh frame. The broadphase bounds are float,
	// so the demoted mesh transform is the matching float world frame (exact in float mode).
	r3Transform meshTransform = r3ToRelativeTransform( xfA, r3Pos_zero );
	r3AABB localBounds = r3AABB_Transform( r3InvertTransform( meshTransform ), meshContact->queryBounds );
	int triangleCount;
	if ( shapeA->type == r3_meshShape )
	{
		triangleCount = r3QueryMeshTriangles( triangleIndices, triangleCapacity, &shapeA->mesh, localBounds );
	}
	else
	{
		R3_ASSERT( shapeA->type == r3_heightShape );
		triangleCount = r3QueryHeightFieldTriangles( triangleIndices, triangleCapacity, shapeA->heightField, localBounds );
	}

	if ( triangleCount == triangleCapacity )
	{
		static bool s_once = false;
		if ( s_once == false )
		{
			r3Log( "WARNING: complex mesh detected, triangle buffer capacity of %d reached", triangleCapacity );
			s_once = true;
		}
	}

	// Triangle indices must be sorted to match caches.
	R3_VALIDATE( r3IsSorted( triangleIndices, triangleCount ) );

	// Create new contact cache and match with old one
	r3ContactCache* contactCache = r3Bump( &arena, triangleCount * sizeof( r3ContactCache ) );

	int index2 = 0;
	for ( int index1 = 0; index1 < triangleCount; ++index1 )
	{
		contactCache[index1] = (r3ContactCache){ 0 };

		while ( index2 < contact->meshContact.triangleCache.count &&
				contact->meshContact.triangleCache.data[index2].triangleIndex < triangleIndices[index1] )
		{
			index2 += 1;
		}

		if ( index2 < contact->meshContact.triangleCache.count &&
			 contact->meshContact.triangleCache.data[index2].triangleIndex == triangleIndices[index1] )
		{
			contactCache[index1] = contact->meshContact.triangleCache.data[index2].cache;
		}
	}

	// Save new cache
	r3Array_Resize( contact->meshContact.triangleCache, triangleCount );
	for ( int i = 0; i < triangleCount; ++i )
	{
		contact->meshContact.triangleCache.data[i] = (r3TriangleCache){ triangleIndices[i], contactCache[i] };

		if ( shapeA->type == r3_meshShape )
		{
			R3_ASSERT( 0 <= contact->meshContact.triangleCache.data[i].triangleIndex &&
					   contact->meshContact.triangleCache.data[i].triangleIndex < shapeA->mesh.data->triangleCount );
		}
	}
}

typedef struct r3TentativeTriangle
{
	float squaredDistance;
	int index;
} r3TentativeTriangle;

#define R3_MAX_EDGE_COUNT 64

typedef struct r3FoundEdges
{
	uint64_t keys[R3_MAX_EDGE_COUNT];
	int count;
} r3FoundEdges;

static inline bool r3AddEdge( r3FoundEdges* edges, int vertex1, int vertex2 )
{
	uint64_t i1 = (uint64_t)r3MinInt( vertex1, vertex2 );
	uint64_t i2 = (uint64_t)r3MaxInt( vertex1, vertex2 );
	uint64_t key = i1 << 32 | i2;

	int count = edges->count;
	for ( int i = 0; i < count; ++i )
	{
		if ( edges->keys[i] == key )
		{
			return false;
		}
	}

	if ( count == R3_MAX_EDGE_COUNT )
	{
		// This will lead to a potential ghost collision
		return true;
	}

	edges->keys[count] = key;
	edges->count += 1;

	return true;
}

static inline bool r3FindEdge( r3FoundEdges* edges, int vertex1, int vertex2 )
{
	uint64_t i1 = (uint64_t)r3MinInt( vertex1, vertex2 );
	uint64_t i2 = (uint64_t)r3MaxInt( vertex1, vertex2 );
	uint64_t key = i1 << 32 | i2;

	int count = edges->count;
	for ( int i = 0; i < count; ++i )
	{
		if ( edges->keys[i] == key )
		{
			return true;
		}
	}

	return false;
}

#if 0
// Two triangles share an edge iff they share at least two vertex indices.
static inline bool r3TrianglesShareEdge( int a1, int a2, int a3, int b1, int b2, int b3 )
{
	int matches = 0;
	matches += ( a1 == b1 || a1 == b2 || a1 == b3 );
	matches += ( a2 == b1 || a2 == b2 || a2 == b3 );
	matches += ( a3 == b1 || a3 == b2 || a3 == b3 );
	return matches >= 2;
}
#endif

#define R3_MAX_VERTEX_COUNT 64

typedef struct r3FoundVertices
{
	int keys[R3_MAX_VERTEX_COUNT];
	int count;
} r3FoundVertices;

static inline bool r3AddVertex( r3FoundVertices* vertices, int vertex )
{
	int key = vertex;

	int count = vertices->count;
	for ( int i = 0; i < count; ++i )
	{
		if ( vertices->keys[i] == key )
		{
			return false;
		}
	}

	if ( count == R3_MAX_VERTEX_COUNT )
	{
		// This will lead to a potential ghost collision
		return true;
	}

	vertices->keys[count] = key;
	vertices->count += 1;

	return true;
}

#if R3_MAX_MANIFOLD_POINTS == 4

// Returns true if (score, separation) should replace (bestScore, bestSeparation).
static inline bool r3IsBetterCullCandidate( float score, float separation, float bestScore, float bestSeparation, float scoreTol,
											float separationTol )
{
	if ( score > bestScore + scoreTol )
	{
		return true;
	}
	if ( score < bestScore - scoreTol )
	{
		return false;
	}

	// Break the tie using separation
	return separation < bestSeparation - separationTol;
}

static int r3CullPoints( r3Point2D* points, int count )
{
	if ( count <= 1 )
	{
		return count;
	}

	float tol = 0.25f * R3_LINEAR_SLOP;
	float tolSqr = tol * tol;
	float separationTol = R3_LINEAR_SLOP;

	r3Point2D finalPoints[4];
	int count1 = count;

	// Step 1: the two points with the largest distance, ties broken by deepest combined separation
	float bestScore = 0.0f;
	float bestSeparation = FLT_MAX;
	int bestIndex1 = R3_NULL_INDEX;
	int bestIndex2 = R3_NULL_INDEX;

	for ( int i = 0; i < count1; ++i )
	{
		r3Vec2 p1 = points[i].p;
		for ( int j = i + 1; j < count1; ++j )
		{
			float score = r3DistanceSquared2( p1, points[j].p );
			// Separation sum heuristic
			float separation = points[i].separation + points[j].separation;

			if ( r3IsBetterCullCandidate( score, separation, bestScore, bestSeparation, tolSqr, separationTol ) )
			{
				bestIndex1 = i;
				bestIndex2 = j;
				bestScore = score;
				bestSeparation = separation;
			}
		}
	}

	if ( bestScore < tolSqr )
	{
		// Choose deepest point
		int deepestIndex = 0;
		for ( int i = 1; i < count1; ++i )
		{
			if ( points[i].separation < points[deepestIndex].separation )
			{
				deepestIndex = i;
			}
		}

		if ( deepestIndex != 0 )
		{
			points[0] = points[deepestIndex];
		}
		return 1;
	}

	finalPoints[0] = points[bestIndex1];
	finalPoints[1] = points[bestIndex2];

	// Cull
	points[bestIndex2] = points[count1 - 1];
	points[bestIndex1] = points[count1 - 2];
	count1 -= 2;

	if ( count1 == 0 )
	{
		points[0] = finalPoints[0];
		points[1] = finalPoints[1];
		return 2;
	}

	// First anchor point
	r3Vec2 a = finalPoints[0].p;

	// Second anchor point
	r3Vec2 b = finalPoints[1].p;
	r3Vec2 ba = r3Sub2( b, a );
	// float length = r3Length2( ba );
	// float areaTol = tol * length;

	// Step 2: find the point with the maximum triangular area, ties broken by deepest separation
	bestScore = 0.0f;
	bestSeparation = FLT_MAX;
	int bestIndex = R3_NULL_INDEX;
	float bestSignedArea = 0.0f;
	for ( int i = 0; i < count1; ++i )
	{
		r3Vec2 p = points[i].p;
		float signedArea = r3Cross2( ba, r3Sub2( p, a ) );
		float score = r3AbsFloat( signedArea );

		if ( r3IsBetterCullCandidate( score, points[i].separation, bestScore, bestSeparation, tolSqr, separationTol ) )
		{
			bestSignedArea = signedArea;
			bestScore = score;
			bestSeparation = points[i].separation;
			bestIndex = i;
		}
	}

	if ( bestIndex == R3_NULL_INDEX )
	{
		// All points collinear
		points[0] = finalPoints[0];
		points[1] = finalPoints[1];
		return 2;
	}

	// Store best point
	finalPoints[2] = points[bestIndex];

	if ( count1 == 1 )
	{
		points[0] = finalPoints[0];
		points[1] = finalPoints[1];
		points[2] = finalPoints[2];
		return 3;
	}

	// Cull
	points[bestIndex] = points[count1 - 1];
	count1 -= 1;

	// Step 4: get the point that adds the most area outside the current triangle

	// Third anchor
	r3Vec2 c = finalPoints[2].p;

	// Ensure CCW ordering
	if ( bestSignedArea < 0.0f )
	{
		R3_SWAP( b, c );
		ba = r3Sub2( b, a );
	}

	r3Vec2 cb = r3Sub2( c, b );
	r3Vec2 ac = r3Sub2( a, c );

	bestScore = 0.0f;
	bestSeparation = FLT_MAX;
	bestIndex = R3_NULL_INDEX;
	for ( int i = 0; i < count1; ++i )
	{
		r3Vec2 p = points[i].p;
		float u1 = r3Cross2( r3Sub2( p, a ), ba );
		float u2 = r3Cross2( r3Sub2( p, b ), cb );
		float u3 = r3Cross2( r3Sub2( p, c ), ac );
		float score = r3MaxFloat( u1, r3MaxFloat( u2, u3 ) );

		// Use the area tolerance for collinear points and hysteresis
		if ( r3IsBetterCullCandidate( score, points[i].separation, bestScore, bestSeparation, tolSqr, separationTol ) )
		{
			bestScore = score;
			bestSeparation = points[i].separation;
			bestIndex = i;
		}
	}

	if ( bestIndex == R3_NULL_INDEX )
	{
		// No additional area
		points[0] = finalPoints[0];
		points[1] = finalPoints[1];
		points[2] = finalPoints[2];
		return 3;
	}

	// Store best point
	finalPoints[3] = points[bestIndex];

	// Full quad
	points[0] = finalPoints[0];
	points[1] = finalPoints[1];
	points[2] = finalPoints[2];
	points[3] = finalPoints[3];
	return 4;
}

#endif

static int r3ReduceCluster( r3LocalManifoldPoint* points, int count1, r3Vec3 normal, r3Arena arena )
{
	int targetCount = 1;
	if ( count1 <= targetCount )
	{
		return count1;
	}

	r3Point2D* pts = r3Bump( &arena, count1 * sizeof( r3Point2D ) );
	r3Vec3 u = r3Perp( normal );
	r3Vec3 v = r3Cross( normal, u );
	r3Vec3 origin = points[0].point;

	for ( int i = 0; i < count1; ++i )
	{
		r3Vec3 d = r3Sub( points[i].point, origin );
		pts[i].p = (r3Vec2){ r3Dot( d, u ), r3Dot( d, v ) };
		pts[i].separation = points[i].separation;
		pts[i].originalIndex = i;
	}

#if R3_MAX_MANIFOLD_POINTS == 4
	r3Point2D* hull = pts;
	int count2 = r3CullPoints( pts, count1 );
#else
	r3Point2D* hull = r3Bump( &arena, 2 * count1 * sizeof( r3Point2D ) );
	int hullCount = r3Hull2D( pts, count1, hull );
	int count2 = r3SimplifyHull2D( hull, hullCount, R3_MAX_MANIFOLD_POINTS );
#endif
	R3_ASSERT( count2 <= R3_MAX_MANIFOLD_POINTS );

	r3LocalManifoldPoint finalPoints[R3_MAX_MANIFOLD_POINTS];
	for ( int i = 0; i < count2; ++i )
	{
		int index = hull[i].originalIndex;
		R3_ASSERT( 0 <= index && index < count1 );
		finalPoints[i] = points[index];
	}

	memcpy( points, finalPoints, count2 * sizeof( r3LocalManifoldPoint ) );
	return count2;
}

typedef struct r3Cluster
{
	r3Vec3 manifoldNormal;
	r3Vec3 triangleNormal;
	r3LocalManifoldPoint* points;
	int pointCapacity;
	int pointCount;
} r3Cluster;

bool r3ComputeMeshManifolds( r3World* world, int workerIndex, r3Contact* contact, const r3Shape* shapeA,
							 const uint16_t* materialMap, r3WorldTransform xfA, const r3Shape* shapeB, r3WorldTransform xfB,
							 bool isFast, r3Arena arena )
{
	R3_ASSERT( shapeA->type == r3_meshShape || shapeA->type == r3_heightShape );
	R3_UNUSED( workerIndex );
	R3_UNUSED( isFast );
	R3_UNUSED( materialMap );

	r3TaskContext* context = r3Array_Get( world->taskContexts, workerIndex );

	r3AABB shapeBounds = shapeB->aabb;
	r3LabConvex localConvex = { 0 };
	bool contracted = false;
	if ( world->relativityMode == r3_relativitySpecial && world->contractShapes )
	{
		r3Body* bodyB = world->bodies.data + shapeB->bodyId;
		const r3BodySim* simB = r3GetBodySim( world, bodyB );
		r3LabConvex convex = r3MakeLabConvex( world, bodyB, simB, shapeB, xfB.q );
		contracted = convex.contraction.inverseGamma != 1.0;
		if ( contracted )
		{
			r3AABB labBounds = r3AABB_Inflate( r3ComputeLabConvexAABB( &convex, simB->center ),
											   R3_SPECULATIVE_DISTANCE );
			shapeBounds = r3AABB_Union( shapeBounds, labBounds );
			localConvex = r3LabConvexInShapeFrame( convex );
			contact->flags &= ~r3_relativeTransformValid;
		}
	}
	r3RefreshCache( contact, shapeA, xfA, &shapeBounds, arena );

	// Collide with triangles and build manifolds
	r3MeshContact* meshContact = &contact->meshContact;
	int triangleCount = meshContact->triangleCache.count;

	r3LocalManifold** acceptedManifolds = r3Bump( &arena, triangleCount * sizeof( r3LocalManifold* ) );
	int acceptedManifoldCount = 0;
	r3LocalManifold** tentativeManifolds = r3Bump( &arena, triangleCount * sizeof( r3LocalManifold* ) );
	int tentativeManifoldCount = 0;
	r3TentativeTriangle* tentativeTriangles = r3Bump( &arena, triangleCount * sizeof( r3TentativeTriangle ) );
	int tentativeTriangleCount = 0;

	r3FoundEdges foundEdges;
	r3FoundVertices foundVertices;
	foundEdges.count = 0;
	foundVertices.count = 0;

	// This transform converts from mesh frame into the shapeB frame
	r3Transform transformAtoB = r3InvMulWorldTransforms( xfB, xfA );
	r3Matrix3 relativeMatrix = r3MakeMatrixFromQuat( transformAtoB.q );
	float linearSlop = R3_LINEAR_SLOP;

	// This should push apart shapes after a time of impact event.
	// In the past I've called this `polygon skin`, but PhysX and Unreal
	// call it `rest offset` which seems appropriate in this case.
	// It leads to a small visual gap but seems to improve the quality of mesh
	// collision, especially for hull versus mesh.
	float restOffset = R3_MESH_REST_OFFSET;
	bool enableSpeculative = contact->flags & r3_enableSpeculativePoints;

	// Make room for clip points
	int pointBufferCapacity = R3_MAX_POINTS_PER_TRIANGLE * triangleCount;

	r3LocalManifoldPoint* pointBuffer = r3Bump( &arena, pointBufferCapacity * sizeof( r3LocalManifoldPoint ) );
	int totalPointCount = 0;

	r3LocalManifold* manifoldBuffer = r3Bump( &arena, triangleCount * sizeof( r3LocalManifold ) );
	int manifoldCount = 0;

	r3TriangleCache* triangleCaches = meshContact->triangleCache.data;

	const r3HullData* hullB = shapeB->type == r3_hullShape ? shapeB->hull : NULL;
	float hullSpeculativeDistance = enableSpeculative ? R3_SPECULATIVE_DISTANCE : 0.0f;
	r3Vec3 hullMargin = { hullSpeculativeDistance, hullSpeculativeDistance, hullSpeculativeDistance };

	int* survivorIndices = r3Bump( &arena, triangleCount * sizeof( int ) );
	r3Vec3* survivorVertices = r3Bump( &arena, 3 * triangleCount * sizeof( r3Vec3 ) );
	int survivorCount = 0;

	const r3MeshTriangle* meshTriangles = NULL;
	const r3Vec3* meshVertices = NULL;
	r3Vec3 meshScale = r3Vec3_one;
	bool meshFlipped = false;
	if ( shapeA->type == r3_meshShape )
	{
		meshTriangles = r3GetMeshTriangles( shapeA->mesh.data );
		meshVertices = r3GetMeshVertices( shapeA->mesh.data );
		meshScale = shapeA->mesh.scale;
		meshFlipped = meshScale.x * meshScale.y * meshScale.z < 0.0f;
	}

	r3FloatW4 cxx = r3SplatW4( relativeMatrix.cx.x );
	r3FloatW4 cxy = r3SplatW4( relativeMatrix.cx.y );
	r3FloatW4 cxz = r3SplatW4( relativeMatrix.cx.z );
	r3FloatW4 cyx = r3SplatW4( relativeMatrix.cy.x );
	r3FloatW4 cyy = r3SplatW4( relativeMatrix.cy.y );
	r3FloatW4 cyz = r3SplatW4( relativeMatrix.cy.z );
	r3FloatW4 czx = r3SplatW4( relativeMatrix.cz.x );
	r3FloatW4 czy = r3SplatW4( relativeMatrix.cz.y );
	r3FloatW4 czz = r3SplatW4( relativeMatrix.cz.z );
	r3FloatW4 px = r3SplatW4( transformAtoB.p.x );
	r3FloatW4 py = r3SplatW4( transformAtoB.p.y );
	r3FloatW4 pz = r3SplatW4( transformAtoB.p.z );

	r3FloatW4 marginW = r3SplatW4( hullMargin.x );
	r3AABB hullBounds = hullB != NULL ? hullB->aabb : (r3AABB){ 0 };
	if ( contracted && hullB != NULL )
	{
		r3Vec3d center = localConvex.localCenter;
		hullBounds =
			r3ComputeLabConvexAABB( &localConvex, (r3Pos){ center.x, center.y, center.z } );
	}
	r3FloatW4 hullLowerX = r3SplatW4( hullBounds.lowerBound.x );
	r3FloatW4 hullLowerY = r3SplatW4( hullBounds.lowerBound.y );
	r3FloatW4 hullLowerZ = r3SplatW4( hullBounds.lowerBound.z );
	r3FloatW4 hullUpperX = r3SplatW4( hullBounds.upperBound.x );
	r3FloatW4 hullUpperY = r3SplatW4( hullBounds.upperBound.y );
	r3FloatW4 hullUpperZ = r3SplatW4( hullBounds.upperBound.z );

	for ( int baseIndex = 0; baseIndex < triangleCount; baseIndex += 4 )
	{
		int laneCount = r3MinInt( 4, triangleCount - baseIndex );

		r3Vec3 lanes[3][4];
		for ( int lane = 0; lane < 4; ++lane )
		{
			int index = baseIndex + r3MinInt( lane, laneCount - 1 );
			int triangleIndex = triangleCaches[index].triangleIndex;

			if ( meshVertices != NULL )
			{
				r3MeshTriangle meshTriangle = meshTriangles[triangleIndex];
				lanes[0][lane] = r3Mul( meshScale, meshVertices[meshTriangle.index1] );
				lanes[1][lane] = r3Mul( meshScale, meshVertices[meshFlipped ? meshTriangle.index3 : meshTriangle.index2] );
				lanes[2][lane] = r3Mul( meshScale, meshVertices[meshFlipped ? meshTriangle.index2 : meshTriangle.index3] );
			}
			else
			{
				R3_ASSERT( shapeA->type == r3_heightShape );
				r3Triangle triangle = r3GetHeightFieldTriangle( shapeA->heightField, triangleIndex );
				lanes[0][lane] = triangle.vertices[0];
				lanes[1][lane] = triangle.vertices[1];
				lanes[2][lane] = triangle.vertices[2];
			}
		}

		// Transform triangle into the shape frame
		r3FloatW4 vx[3], vy[3], vz[3];
		for ( int k = 0; k < 3; ++k )
		{
			r3FloatW4 ax = r3SetW4( lanes[k][0].x, lanes[k][1].x, lanes[k][2].x, lanes[k][3].x );
			r3FloatW4 ay = r3SetW4( lanes[k][0].y, lanes[k][1].y, lanes[k][2].y, lanes[k][3].y );
			r3FloatW4 az = r3SetW4( lanes[k][0].z, lanes[k][1].z, lanes[k][2].z, lanes[k][3].z );

			vx[k] = r3AddW4( r3AddW4( r3AddW4( r3MulW4( cxx, ax ), r3MulW4( cyx, ay ) ), r3MulW4( czx, az ) ), px );
			vy[k] = r3AddW4( r3AddW4( r3AddW4( r3MulW4( cxy, ax ), r3MulW4( cyy, ay ) ), r3MulW4( czy, az ) ), py );
			vz[k] = r3AddW4( r3AddW4( r3AddW4( r3MulW4( cxz, ax ), r3MulW4( cyz, ay ) ), r3MulW4( czz, az ) ), pz );
		}

		uint32_t keepMask = ( 1u << laneCount ) - 1u;
		if ( hullB != NULL )
		{
			r3FloatW4 lowerX = r3SubW4( r3MinW4( vx[0], r3MinW4( vx[1], vx[2] ) ), marginW );
			r3FloatW4 lowerY = r3SubW4( r3MinW4( vy[0], r3MinW4( vy[1], vy[2] ) ), marginW );
			r3FloatW4 lowerZ = r3SubW4( r3MinW4( vz[0], r3MinW4( vz[1], vz[2] ) ), marginW );
			r3FloatW4 upperX = r3AddW4( r3MaxW4( vx[0], r3MaxW4( vx[1], vx[2] ) ), marginW );
			r3FloatW4 upperY = r3AddW4( r3MaxW4( vy[0], r3MaxW4( vy[1], vy[2] ) ), marginW );
			r3FloatW4 upperZ = r3AddW4( r3MaxW4( vz[0], r3MaxW4( vz[1], vz[2] ) ), marginW );

			r3FloatW4 separated = r3OrW4( r3LessThanW4( upperX, hullLowerX ), r3GreaterThanW4( lowerX, hullUpperX ) );
			separated = r3OrW4( separated, r3OrW4( r3LessThanW4( upperY, hullLowerY ), r3GreaterThanW4( lowerY, hullUpperY ) ) );
			separated = r3OrW4( separated, r3OrW4( r3LessThanW4( upperZ, hullLowerZ ), r3GreaterThanW4( lowerZ, hullUpperZ ) ) );

			uint32_t cullMask = keepMask & (uint32_t)r3MoveMaskW4( separated );
			keepMask &= ~cullMask;

			while ( cullMask != 0 )
			{
				uint32_t lane = r3CTZ32( cullMask );
				cullMask &= cullMask - 1u;
				triangleCaches[baseIndex + (int)lane].cache.satCache = (r3SATCache){ 0 };
			}
		}

		if ( keepMask == 0 )
		{
			continue;
		}

		float x[3][4], y[3][4], z[3][4];
		for ( int k = 0; k < 3; ++k )
		{
			r3StoreW4( x[k], vx[k] );
			r3StoreW4( y[k], vy[k] );
			r3StoreW4( z[k], vz[k] );
		}

		while ( keepMask != 0 )
		{
			uint32_t lane = r3CTZ32( keepMask );
			keepMask &= keepMask - 1u;

			r3Vec3* survivor = survivorVertices + 3 * survivorCount;
			survivor[0] = (r3Vec3){ x[0][lane], y[0][lane], z[0][lane] };
			survivor[1] = (r3Vec3){ x[1][lane], y[1][lane], z[1][lane] };
			survivor[2] = (r3Vec3){ x[2][lane], y[2][lane], z[2][lane] };
			survivorIndices[survivorCount] = baseIndex + (int)lane;
			survivorCount += 1;
		}
	}

	for ( int survivorIndex = 0; survivorIndex < survivorCount && totalPointCount + 3 < pointBufferCapacity; ++survivorIndex )
	{
		int index = survivorIndices[survivorIndex];
		int triangleIndex = triangleCaches[index].triangleIndex;
		const r3Vec3* vertices = survivorVertices + 3 * survivorIndex;

		r3Triangle triangle;
		if ( shapeA->type == r3_meshShape )
		{
			triangle = r3GetMeshTriangle( &shapeA->mesh, triangleIndex );
		}
		else
		{
			R3_ASSERT( shapeA->type == r3_heightShape );
			triangle = r3GetHeightFieldTriangle( shapeA->heightField, triangleIndex );
		}

		r3ContactCache* cache = &triangleCaches[index].cache;
		int pointCapacity = pointBufferCapacity - totalPointCount;
		r3LocalManifold* manifold = manifoldBuffer + manifoldCount;
		manifold->points = pointBuffer + totalPointCount;
		manifold->pointCount = 0;
		manifold->triangleFlags = triangle.flags;
		manifold->feature = r3_featureNone;

		if ( contracted )
		{
			r3CollideLabTriangle( manifold, vertices, &localConvex, shapeB->localCentroid,
								  R3_SPECULATIVE_DISTANCE );
		}
		else
			switch ( shapeB->type )
			{
				case r3_capsuleShape:
					r3CollideTriangleAndCapsule( manifold, pointCapacity, vertices,
												 &shapeB->capsule, &cache->simplexCache );
					break;

				case r3_hullShape:
					// Cached edge contact is dangerous at high speed because the hull can rotate
					// around the edge and tunnel through the triangle.
					if ( isFast && cache->satCache.type == r3_edgePairAxis )
					{
						cache->satCache = (r3SATCache){ 0 };
					}

					r3CollideTriangleAndHull( manifold, pointCapacity, vertices[0], vertices[1],
											  vertices[2], triangle.flags, hullB, &cache->satCache,
											  enableSpeculative );
					context->satCallCount += 1;
					context->satCacheHitCount += cache->satCache.hit;
					break;

				case r3_sphereShape:
					r3CollideTriangleAndSphere( manifold, pointCapacity, vertices,
												&shapeB->sphere );
					break;

				default:
					R3_ASSERT( false );
					return false;
			}

		int manifoldPointCount = manifold->pointCount;

		if ( manifoldPointCount > 0 )
		{
			R3_ASSERT( manifold->feature != r3_featureNone );

			manifoldCount += 1;
			totalPointCount += manifoldPointCount;
			manifold->triangleIndex = triangleIndex;
			manifold->triangleNormal = r3MakeNormalFromPoints( vertices[0], vertices[1], vertices[2] );
			manifold->i1 = triangle.i1;
			manifold->i2 = triangle.i2;
			manifold->i3 = triangle.i3;

			if ( manifold->feature == r3_featureTriangleFace || R3_FORCE_GHOST_COLLISIONS )
			{
				(void)r3AddEdge( &foundEdges, triangle.i1, triangle.i2 );
				(void)r3AddEdge( &foundEdges, triangle.i2, triangle.i3 );
				(void)r3AddEdge( &foundEdges, triangle.i3, triangle.i1 );
				(void)r3AddVertex( &foundVertices, triangle.i1 );
				(void)r3AddVertex( &foundVertices, triangle.i2 );
				(void)r3AddVertex( &foundVertices, triangle.i3 );

				acceptedManifolds[acceptedManifoldCount++] = manifold;
			}
			else if ( manifold->feature == r3_featureHullFace )
			{
				float cosNormalAngle = r3Dot( manifold->triangleNormal, manifold->normal );
				if ( cosNormalAngle > 0.5f )
				{
					(void)r3AddEdge( &foundEdges, triangle.i1, triangle.i2 );
					(void)r3AddEdge( &foundEdges, triangle.i2, triangle.i3 );
					(void)r3AddEdge( &foundEdges, triangle.i3, triangle.i1 );
					(void)r3AddVertex( &foundVertices, triangle.i1 );
					(void)r3AddVertex( &foundVertices, triangle.i2 );
					(void)r3AddVertex( &foundVertices, triangle.i3 );

					acceptedManifolds[acceptedManifoldCount++] = manifold;
				}
				else
				{
					float minSeparation = manifold->points[0].separation;
					for ( int i = 1; i < manifoldPointCount; ++i )
					{
						minSeparation = r3MinFloat( minSeparation, manifold->points[i].separation );
					}

					if ( minSeparation < -2.0f * linearSlop )
					{
						// Deep overlap
						(void)r3AddEdge( &foundEdges, triangle.i1, triangle.i2 );
						(void)r3AddEdge( &foundEdges, triangle.i2, triangle.i3 );
						(void)r3AddEdge( &foundEdges, triangle.i3, triangle.i1 );
						(void)r3AddVertex( &foundVertices, triangle.i1 );
						(void)r3AddVertex( &foundVertices, triangle.i2 );
						(void)r3AddVertex( &foundVertices, triangle.i3 );
						acceptedManifolds[acceptedManifoldCount++] = manifold;
					}
					else
					{
						r3TentativeTriangle tentativeTriangle = { .squaredDistance = manifold->squaredDistance,
																  .index = tentativeManifoldCount };
						tentativeTriangles[tentativeTriangleCount++] = tentativeTriangle;
						tentativeManifolds[tentativeManifoldCount++] = manifold;
					}
				}
			}
			else
			{
				r3TentativeTriangle tentativeTriangle = { .squaredDistance = manifold->squaredDistance,
														  .index = tentativeManifoldCount };
				tentativeTriangles[tentativeTriangleCount++] = tentativeTriangle;
				tentativeManifolds[tentativeManifoldCount++] = manifold;
			}
		}
	}

	R3_ASSERT( acceptedManifoldCount <= triangleCount );
	R3_ASSERT( tentativeManifoldCount <= triangleCount );
	R3_ASSERT( tentativeTriangleCount <= triangleCount );

	if ( shapeB->type == r3_sphereShape )
	{
		// Sort triangles so the closest triangles are processed first
		{
#define LESS( i, j ) tentativeTriangles[(int)i].squaredDistance < tentativeTriangles[(int)j].squaredDistance
#define SWAP( i, j )                                                                                                             \
	do                                                                                                                           \
	{                                                                                                                            \
		r3TentativeTriangle tmp = tentativeTriangles[(int)i];                                                                    \
		tentativeTriangles[(int)i] = tentativeTriangles[(int)j];                                                                 \
		tentativeTriangles[(int)j] = tmp;                                                                                        \
	}                                                                                                                            \
	while ( 0 )
			QSORT( tentativeTriangleCount, LESS, SWAP );
#undef LESS
#undef SWAP
		}

		// Add tentative manifolds in sorted order. Avoid adding manifolds that generate ghost collisions.
		for ( int i = 0; i < tentativeTriangleCount; ++i )
		{
			r3LocalManifold* m = tentativeManifolds[tentativeTriangles[i].index];

			bool addedEdge1 = r3AddEdge( &foundEdges, m->i1, m->i2 );
			bool addedEdge2 = r3AddEdge( &foundEdges, m->i2, m->i3 );
			bool addedEdge3 = r3AddEdge( &foundEdges, m->i3, m->i1 );
			bool addedVertex1 = r3AddVertex( &foundVertices, m->i1 );
			bool addedVertex2 = r3AddVertex( &foundVertices, m->i2 );
			bool addedVertex3 = r3AddVertex( &foundVertices, m->i3 );

			r3TriangleFeature feature = m->feature;
			bool shouldCollide = false;
			switch ( feature )
			{
				case r3_featureNone:
				case r3_featureTriangleFace:
					R3_ASSERT( false );
					break;

				case r3_featureEdge1:
					shouldCollide = addedEdge1;
					break;

				case r3_featureEdge2:
					shouldCollide = addedEdge2;
					break;

				case r3_featureEdge3:
					shouldCollide = addedEdge3;
					break;

				case r3_featureVertex1:
					shouldCollide = addedVertex1;
					break;

				case r3_featureVertex2:
					shouldCollide = addedVertex2;
					break;

				case r3_featureVertex3:
					shouldCollide = addedVertex3;
					break;

				default:
					R3_ASSERT( false );
					break;
			}

			if ( shouldCollide == true )
			{
				acceptedManifolds[acceptedManifoldCount++] = m;
			}
		}
	}
	else
	{
		// Problem: hull can tunnel if time of impact is at concave edge
		// Example: flat box sliding down a ramp to a flat bottom
		// Solution: only ignore flat edges
		for ( int i = 0; i < tentativeManifoldCount; ++i )
		{
			r3LocalManifold* m = tentativeManifolds[i];
			int triangleFlags = m->triangleFlags;

			if ( ( triangleFlags & r3_allFlatEdges ) == r3_allFlatEdges )
			{
				continue;
			}

			if ( ( triangleFlags & r3_flatEdge1 ) == r3_flatEdge1 )
			{
				if ( r3FindEdge( &foundEdges, m->i1, m->i2 ) )
				{
					continue;
				}
			}

			if ( ( triangleFlags & r3_flatEdge2 ) == r3_flatEdge2 )
			{
				if ( r3FindEdge( &foundEdges, m->i2, m->i3 ) )
				{
					continue;
				}
			}

			if ( ( triangleFlags & r3_flatEdge3 ) == r3_flatEdge3 )
			{
				if ( r3FindEdge( &foundEdges, m->i3, m->i1 ) )
				{
					continue;
				}
			}

			acceptedManifolds[acceptedManifoldCount++] = m;
		}
	}

	R3_ASSERT( acceptedManifoldCount <= triangleCount );

	if ( acceptedManifoldCount == 0 )
	{
		if ( contact->manifoldCount > 0 )
		{
			r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
			contact->manifolds = NULL;
			contact->manifoldCount = 0;
		}
		return false;
	}

	r3Cluster* clusters = r3Bump( &arena, acceptedManifoldCount * sizeof( r3Cluster ) );
	int* clusterMemberships = r3Bump( &arena, acceptedManifoldCount * sizeof( int ) );

	// Cluster tolerance is tighter than the warm starting manifold matching tolerance. These
	// serve different purposes.
	const float clusterThreshold = 0.996f;
	int clusterCount = 0;
	int clusterPointCount = 0;
	for ( int i = 0; i < acceptedManifoldCount; ++i )
	{
		clusterMemberships[i] = R3_NULL_INDEX;

		const r3LocalManifold* manifold = acceptedManifolds[i];
		clusterPointCount += manifold->pointCount;

		// Cluster based on the triangle normal and contact normal.
		// The first cluster found is accepted because the tolerance is tight.
		// todo consider requiring the triangles to be connect by an edge.
		// todo consider looking for the best cluster instead of the first one within tolerance
		// This bool is here to allow quick testing with and without clustering.
		bool allowClustering = true;
		r3Vec3 manifoldNormal = manifold->normal;
		r3Vec3 triangleNormal = manifold->triangleNormal;
		int clusterIndex = R3_NULL_INDEX;
		for ( int j = 0; j < clusterCount && allowClustering; ++j )
		{
			float cosManifoldAngle = r3Dot( clusters[j].manifoldNormal, manifoldNormal );
			float cosTriangleAngle = r3Dot( clusters[j].triangleNormal, triangleNormal );
			if ( cosManifoldAngle <= clusterThreshold || cosTriangleAngle <= clusterThreshold )
			{
				continue;
			}

#if 0
			// todo there could be later triangles that create the connection
			// then failure to cluster breaks greedy impulse warm starting
			bool edgeConnected = false;

			for ( int k = 0; k < i; ++k )
			{
				if ( clusterMemberships[k] != j )
				{
					continue;
				}

				const r3LocalManifold* other = acceptedManifolds[k];
				if ( r3TrianglesShareEdge( manifold->i1, manifold->i2, manifold->i3, other->i1, other->i2, other->i3 ) )
				{
					edgeConnected = true;
					break;
				}
			}

			if ( edgeConnected )
			{
				clusterIndex = j;
				break;
			}
#else

			// Found a cluster
			clusterIndex = j;
			break;
#endif
		}

		if ( clusterIndex != R3_NULL_INDEX )
		{
			clusterMemberships[i] = clusterIndex;
			clusters[clusterIndex].pointCapacity += manifold->pointCount;
		}
		else
		{
			clusters[clusterCount].manifoldNormal = manifoldNormal;
			clusters[clusterCount].triangleNormal = triangleNormal;
			clusters[clusterCount].pointCapacity = manifold->pointCount;
			clusterMemberships[i] = clusterCount;
			clusterCount += 1;
		}
	}

	if ( clusterPointCount == 0 )
	{
		return false;
	}

	// Setup clusters
	r3LocalManifoldPoint* clusterPoints = r3Bump( &arena, clusterPointCount * sizeof( r3LocalManifoldPoint ) );
	int pointOffset = 0;

	for ( int i = 0; i < clusterCount; ++i )
	{
		r3Cluster* cluster = clusters + i;
		cluster->points = clusterPoints + pointOffset;
		cluster->pointCount = 0;
		pointOffset += cluster->pointCapacity;
	}

	// Populate clusters
	for ( int i = 0; i < acceptedManifoldCount; ++i )
	{
		int clusterIndex = clusterMemberships[i];
		if ( clusterIndex == R3_NULL_INDEX )
		{
			continue;
		}

		R3_ASSERT( 0 <= clusterIndex && clusterIndex < clusterCount );

		r3LocalManifold* am = acceptedManifolds[i];
		r3Cluster* cm = clusters + clusterIndex;
		for ( int j = 0; j < am->pointCount; ++j )
		{
			R3_ASSERT( cm->pointCount < cm->pointCapacity );
			r3LocalManifoldPoint* ap = am->points + j;
			r3LocalManifoldPoint* cp = cm->points + cm->pointCount;

			cp->triangleIndex = am->triangleIndex;
			cp->point = ap->point;
			cp->separation = ap->separation;
			cp->pair = ap->pair;
			cm->pointCount += 1;
		}
	}

	// Simplify clusters
	for ( int i = 0; i < clusterCount; ++i )
	{
		r3Cluster* cm = clusters + i;
		R3_ASSERT( cm->pointCount == cm->pointCapacity );
		int reducedCount = r3ReduceCluster( cm->points, cm->pointCount, cm->triangleNormal, arena );
		cm->pointCount = reducedCount;
	}

	// Make a temporary copy of previous manifolds
	int oldManifoldCount = contact->manifoldCount;
	r3Manifold* oldManifolds = NULL;
	if ( oldManifoldCount > 0 )
	{
		oldManifolds = r3Bump( &arena, oldManifoldCount * sizeof( r3Manifold ) );
		memcpy( oldManifolds, contact->manifolds, oldManifoldCount * sizeof( r3Manifold ) );
	}

	// Resize manifolds if needed
	if ( oldManifoldCount != clusterCount )
	{
		r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
		contact->manifolds = r3AllocateManifolds( world, clusterCount );
		contact->manifoldCount = (uint16_t)clusterCount;
	}
	else
	{
		// Mem zero manifolds
		memset( contact->manifolds, 0, contact->manifoldCount * sizeof( r3Manifold ) );
	}

	bool* consumed = NULL;
	if ( oldManifoldCount > 0 )
	{
		consumed = r3Bump( &arena, oldManifoldCount * sizeof( bool ) );
		memset( consumed, 0, oldManifoldCount * sizeof( bool ) );
	}

	r3Matrix3 matrixB = r3MakeMatrixFromQuat( xfB.q );
	r3Vec3 offsetA = r3SubPos( xfB.p, xfA.p );

	const float normalMatchTolerance = 0.995f;
	for ( int i = 0; i < clusterCount; ++i )
	{
		r3Cluster* cm = clusters + i;
		int pointCount = cm->pointCount;
		R3_ASSERT( 0 < pointCount && pointCount <= R3_MAX_MANIFOLD_POINTS );

		r3Manifold* manifold = contact->manifolds + i;
		manifold->pointCount = pointCount;
		manifold->normal = r3MulMV( matrixB, cm->manifoldNormal );

		r3Vec3 clusterNormal = r3MulMV( matrixB, cm->manifoldNormal );
		float bestDot = normalMatchTolerance;
		int bestIndex = R3_NULL_INDEX;

		for ( int j = 0; j < oldManifoldCount; ++j )
		{
			if ( consumed[j] == true )
			{
				continue;
			}

			float dot = r3Dot( oldManifolds[j].normal, clusterNormal );
			if ( dot > bestDot )
			{
				bestIndex = j;
				bestDot = dot;
			}
		}

		r3Manifold* matchedManifold = NULL;
		if ( bestIndex != R3_NULL_INDEX )
		{
			matchedManifold = oldManifolds + bestIndex;
			manifold->frictionImpulse = matchedManifold->frictionImpulse;
			manifold->rollingImpulse = matchedManifold->rollingImpulse;
			manifold->twistImpulse = matchedManifold->twistImpulse;
			consumed[bestIndex] = true;
		}

		for ( int j = 0; j < pointCount; ++j )
		{
			const r3LocalManifoldPoint* source = cm->points + j;
			r3ManifoldPoint* target = manifold->points + j;

			// Contact points are computed in frame B
			target->anchorB = r3MulMV( matrixB, source->point );
			target->anchorA = r3Add( target->anchorB, offsetA );
			target->separation = source->separation - restOffset;
			target->featureId = r3MakeFeatureId( source->pair );
			target->triangleIndex = source->triangleIndex;

			// Preserve normal impulse if possible
			if ( matchedManifold != NULL )
			{
				int oldPointCount = matchedManifold->pointCount;
				for ( int k = 0; k < oldPointCount; ++k )
				{
					r3ManifoldPoint* oldPt = matchedManifold->points + k;

					if ( target->featureId == oldPt->featureId && target->triangleIndex == oldPt->triangleIndex )
					{
						target->normalImpulse = oldPt->normalImpulse;
						target->persisted = true;

						// claimed
						oldPt->triangleIndex = R3_NULL_INDEX;
						break;
					}
				}
			}
		}
	}

	const r3SurfaceMaterial* materialsA = r3GetShapeMaterials( shapeA );
	const r3SurfaceMaterial* materialB = r3GetShapeMaterials( shapeB );
	r3Vec3 tangentVelocityA = r3Vec3_zero;

	// Update friction and restitution if the mesh has per triangle material
	if ( shapeA->materialCount > 0 )
	{
		float friction = 0.0f;
		float restitution = 0.0f;
		float sampleCount = 0.0f;

		const uint8_t* materialIndices;
		if ( shapeA->type == r3_meshShape )
		{
			materialIndices = r3GetMeshMaterialIndices( shapeA->mesh.data );
		}
		else
		{
			materialIndices = r3GetHeightFieldMaterialIndices( shapeA->heightField );
		}

		for ( int i = 0; i < clusterCount; ++i )
		{
			r3Manifold* manifold = contact->manifolds + i;
			int pointCount = manifold->pointCount;
			for ( int j = 0; j < pointCount; ++j )
			{
				int triangleIndex = manifold->points[j].triangleIndex;
				int materialIndex;
				if ( shapeA->type == r3_meshShape )
				{
					materialIndex = materialIndices[triangleIndex];

					if ( materialMap != NULL )
					{
						materialIndex = materialMap[materialIndex];
					}
				}
				else
				{
					materialIndex = materialIndices[triangleIndex >> 1];
				}

				materialIndex = r3ClampInt( materialIndex, 0, shapeA->materialCount - 1 );
				r3SurfaceMaterial material = materialsA[materialIndex];
				friction += world->frictionCallback( material.friction, material.userMaterialId, materialB->friction,
													 materialB->userMaterialId );
				restitution += world->restitutionCallback( material.restitution, material.userMaterialId, materialB->restitution,
														   materialB->userMaterialId );

				tangentVelocityA = r3Add( tangentVelocityA, material.tangentVelocity );

				sampleCount += 1.0f;
			}
		}

		if ( sampleCount > 0.0f )
		{
			float invCount = 1.0f / sampleCount;
			contact->friction = invCount * friction;
			contact->restitution = invCount * restitution;
			tangentVelocityA = r3MulSV( invCount, tangentVelocityA );
		}

		R3_ASSERT( r3IsValidFloat( contact->friction ) && contact->friction >= 0.0f );
		R3_ASSERT( r3IsValidFloat( contact->restitution ) && contact->restitution >= 0.0f );
	}
	else
	{
		// Keep these updated in case the values on the shapes are modified
		contact->friction = world->frictionCallback( materialsA[0].friction, materialsA[0].userMaterialId, materialB->friction,
													 materialB->userMaterialId );
		contact->restitution = world->restitutionCallback( materialsA[0].restitution, materialsA[0].userMaterialId,
														   materialB->restitution, materialB->userMaterialId );
		tangentVelocityA = materialsA[0].tangentVelocity;
	}

	tangentVelocityA = r3RotateVector( xfA.q, tangentVelocityA );

	float radiusB = 0.0f;
	if ( shapeB->type == r3_sphereShape )
	{
		radiusB = shapeB->sphere.radius;
	}
	else if ( shapeB->type == r3_capsuleShape )
	{
		radiusB = shapeB->capsule.radius;
	}
	else if ( shapeB->type == r3_hullShape )
	{
		radiusB = shapeB->hull->innerRadius;
	}

	contact->rollingResistance = materialB->rollingResistance * radiusB;

	r3Vec3 tangentVelocityB = r3RotateVector( xfB.q, materialB->tangentVelocity );
	contact->tangentVelocity = r3Sub( tangentVelocityA, tangentVelocityB );
	return true;
}
