// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "hull.h"

#include "algorithm.h"
#include "math_internal.h"
#include "relativistic_geometry.h"
#include "shape.h"
#include "simd.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <float.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define R3_AXIS_X 0
#define R3_AXIS_Y 1
#define R3_AXIS_Z 2

#define R3_MARK_VISIBLE 0
#define R3_MARK_DELETE 1

// Final hull is index-encoded with uint8_t, so vertex/edge/face counts are capped at 256.
#define R3_HULL_MAX_COUNT ( UINT8_MAX + 1 )

typedef struct r3QHListNode
{
	struct r3QHListNode* prev;
	struct r3QHListNode* next;
} r3QHListNode;

typedef struct r3QHFace r3QHFace;

typedef struct r3QHVertex
{
	// Intrusive list link. Must be first so (r3QHVertex*)nodePtr is valid.
	r3QHListNode link;

	r3QHFace* conflictFace;
	r3Vec3 position;

	// Index in the finalized hull, stamped during emit. R3_NULL_INDEX until then.
	int finalIndex;
	bool reachable;
} r3QHVertex;

typedef struct r3QHHalfEdge
{
	// Edge ring (CCW) around the owning face. Not an external list.
	struct r3QHHalfEdge* prev;
	struct r3QHHalfEdge* next;

	r3QHVertex* origin;
	r3QHFace* face;
	struct r3QHHalfEdge* twin;

	// Index in the finalized hull, stamped during emit. R3_NULL_INDEX until then.
	int finalIndex;
} r3QHHalfEdge;

struct r3QHFace
{
	// Intrusive list link. Must be first so (r3QHFace*)nodePtr is valid.
	r3QHListNode link;

	r3QHHalfEdge* edge;

	int mark;
	float area;
	r3Plane plane;
	r3Vec3 centroid;
	float maxConflictDistance;

	// Sentinel head for this face's conflict list of r3QHVertex.
	r3QHVertex conflictListHead;

	// Cached farthest conflict vertex (above r3HullBuilder::minOutside).
	// NULL when no conflict above threshold; maxConflictDistance is then minOutside.
	r3QHVertex* maxConflict;

	// Index in the finalized hull, stamped during emit. R3_NULL_INDEX until then.
	int finalIndex;
	bool flipped;
};

// One frame of the iterative horizon DFS. Replaces a recursive call to r3HullBuilder_BuildHorizon.
typedef struct r3HorizonFrame
{
	r3QHFace* face;
	r3QHHalfEdge* startEdge; // ring termination sentinel
	r3QHHalfEdge* edge;		 // next edge to process
	bool started;			 // false until the first edge of this ring has been processed
} r3HorizonFrame;

// All working memory for one hull build, carved from a single r3Alloc block.
typedef struct r3HullBuilder
{
	float tolerance;
	float minRadius;
	float minOutside;

	r3Vec3 interiorPoint;

	// List sentinels. Only the link is meaningful; other fields are unused.
	r3QHVertex orphanedList;
	r3QHVertex vertexList;
	r3QHFace faceList;

	// Bump-allocated pools with pointer-based free lists for faces and edges.
	r3QHVertex* vertexBase;
	int vertexCapacity;
	int vertexCount;

	r3QHHalfEdge* edgeBase;
	int edgeCapacity;
	int edgeCount;

	// LIFO free list. Built with edge->next.
	r3QHHalfEdge* edgeFreeHead;

	r3QHFace* faceBase;
	int faceCapacity;
	int faceCount;

	// LIFO free list. Built with face->link.next.
	r3QHFace* faceFreeHead;

	// Reusable scratch buffers.
	r3QHHalfEdge** horizon;
	int horizonCapacity;
	int horizonCount;

	r3QHFace** cone;
	int coneCapacity;
	int coneCount;

	r3QHFace** mergedFaces;
	int mergedFacesCapacity;
	int mergedFacesCount;

	// DFS stack used by the iterative r3HullBuilder_BuildHorizon. Depth bounded by live faces.
	r3HorizonFrame* horizonStack;
	int horizonStackCapacity;

	// Final counts of the constructed hull (vertexList / faceList / half-edges around faces).
	int finalVertexCount;
	int finalHalfEdgeCount;
	int finalFaceCount;
} r3HullBuilder;

static inline void r3QHList_Init( r3QHListNode* head )
{
	head->prev = head;
	head->next = head;
}

#define R3_LIST_EMPTY( A ) ( ( A )->next == ( A ) )

static inline bool r3QHList_Contains( const r3QHListNode* node )
{
	return node->prev != NULL && node->next != NULL;
}

// Insert node before `where`.
static inline void r3QHList_Insert( r3QHListNode* node, r3QHListNode* where )
{
	R3_ASSERT( !r3QHList_Contains( node ) && r3QHList_Contains( where ) );

	node->prev = where->prev;
	node->next = where;

	node->prev->next = node;
	node->next->prev = node;
}

static inline void r3QHList_Remove( r3QHListNode* node )
{
	R3_ASSERT( r3QHList_Contains( node ) );

	node->prev->next = node->next;
	node->next->prev = node->prev;

	node->prev = NULL;
	node->next = NULL;
}

static inline void r3QHList_PushBack( r3QHListNode* head, r3QHListNode* node )
{
	r3QHList_Insert( node, head->prev );
}

static r3QHVertex* r3HullBuilder_NewVertex( r3HullBuilder* b, r3Vec3 position )
{
	R3_ASSERT( b->vertexCount < b->vertexCapacity );
	r3QHVertex* vertex = b->vertexBase + b->vertexCount++;

	vertex->link.prev = NULL;
	vertex->link.next = NULL;
	vertex->conflictFace = NULL;
	vertex->position = position;
	vertex->finalIndex = R3_NULL_INDEX;
	vertex->reachable = false;

	return vertex;
}

static r3QHHalfEdge* r3HullBuilder_NewEdge( r3HullBuilder* b )
{
	r3QHHalfEdge* edge;
	if ( b->edgeFreeHead != NULL )
	{
		edge = b->edgeFreeHead;
		b->edgeFreeHead = edge->next;
	}
	else
	{
		R3_ASSERT( b->edgeCount < b->edgeCapacity );
		edge = b->edgeBase + b->edgeCount++;
	}
	// All other fields (prev/next/origin/face/twin) are written by NewFace immediately after.
	edge->finalIndex = R3_NULL_INDEX;
	return edge;
}

static void r3HullBuilder_RetireEdge( r3HullBuilder* b, r3QHHalfEdge* edge )
{
	edge->next = b->edgeFreeHead;
	b->edgeFreeHead = edge;
}

static r3QHFace* r3HullBuilder_NewFace( r3HullBuilder* b, r3QHVertex* v1, r3QHVertex* v2, r3QHVertex* v3 )
{
	r3QHFace* face;
	if ( b->faceFreeHead != NULL )
	{
		face = b->faceFreeHead;
		// link.next was used as free-list pointer; recover next head before we clobber.
		b->faceFreeHead = (r3QHFace*)face->link.next;
	}
	else
	{
		R3_ASSERT( b->faceCount < b->faceCapacity );
		face = b->faceBase + b->faceCount++;
	}

	// link.prev: NULL on retired faces (cleared by Remove); NULL here so PushBack's
	// !r3QHList_Contains assert holds for fresh bump slots too.
	// link.next: was the free-list pointer on reused slots, now stale; PushBack overwrites.
	face->link.prev = NULL;
	face->link.next = NULL;
	face->maxConflict = NULL;
	face->maxConflictDistance = 0.0f;
	face->finalIndex = R3_NULL_INDEX;

	r3QHHalfEdge* edge1 = r3HullBuilder_NewEdge( b );
	r3QHHalfEdge* edge2 = r3HullBuilder_NewEdge( b );
	r3QHHalfEdge* edge3 = r3HullBuilder_NewEdge( b );

	r3Vec3 p1 = v1->position;
	r3Vec3 p2 = v2->position;
	r3Vec3 p3 = v3->position;

	r3Plane plane;
	plane.normal = r3Cross( r3Sub( p2, p1 ), r3Sub( p3, p1 ) );
	float length;
	plane.normal = r3GetLengthAndNormalize( &length, plane.normal );
	plane.offset = r3Dot( plane.normal, p1 );

	float area = 0.5f * length;

	face->edge = edge1;
	face->mark = R3_MARK_VISIBLE;
	face->area = area;
	face->centroid = r3MulSV( 1.0f / 3.0f, r3Add( v1->position, r3Add( v2->position, v3->position ) ) );
	face->plane = plane;
	face->flipped = r3PlaneSeparation( plane, b->interiorPoint ) > 0.0f;
	r3QHList_Init( &face->conflictListHead.link );

	edge1->prev = edge3;
	edge1->next = edge2;
	edge1->origin = v1;
	edge1->face = face;
	edge1->twin = NULL;

	edge2->prev = edge1;
	edge2->next = edge3;
	edge2->origin = v2;
	edge2->face = face;
	edge2->twin = NULL;

	edge3->prev = edge2;
	edge3->next = edge1;
	edge3->origin = v3;
	edge3->face = face;
	edge3->twin = NULL;

	return face;
}

// Remove face and add to free list.
static void r3HullBuilder_RetireFace( r3HullBuilder* b, r3QHFace* face )
{
	// Sometimes a cone face gets merged and never added to the list.
	if ( r3QHList_Contains( &face->link ) )
	{
		r3QHList_Remove( &face->link );
	}

	face->edge = NULL;
	// link.prev is already NULL after Remove (or was never set).
	R3_VALIDATE( face->link.prev == NULL );
	face->link.next = (r3QHListNode*)b->faceFreeHead;
	b->faceFreeHead = face;
}

static r3AABB r3BuildBounds( int vertexCount, const r3Vec3* vertices )
{
	r3AABB bounds = R3_BOUNDS3_EMPTY;
	for ( int i = 0; i < vertexCount; ++i )
	{
		bounds.lowerBound = r3Min( bounds.lowerBound, vertices[i] );
		bounds.upperBound = r3Max( bounds.upperBound, vertices[i] );
	}
	return bounds;
}

static void r3FindFarthestPointsAlongCardinalAxes( int* index1Out, int* index2Out, float tolerance, int vertexCount,
												   const r3Vec3* vertexBase )
{
	*index1Out = R3_NULL_INDEX;
	*index2Out = R3_NULL_INDEX;

	r3Vec3 v0 = vertexBase[0];
	r3Vec3 minPt[3] = { v0, v0, v0 };
	r3Vec3 maxPt[3] = { v0, v0, v0 };

	int minIndex[3] = { 0, 0, 0 };
	int maxIndex[3] = { 0, 0, 0 };

	for ( int i = 1; i < vertexCount; ++i )
	{
		r3Vec3 v = vertexBase[i];

		if ( v.x < minPt[R3_AXIS_X].x )
		{
			minPt[R3_AXIS_X] = v;
			minIndex[R3_AXIS_X] = i;
		}
		else if ( v.x > maxPt[R3_AXIS_X].x )
		{
			maxPt[R3_AXIS_X] = v;
			maxIndex[R3_AXIS_X] = i;
		}

		if ( v.y < minPt[R3_AXIS_Y].y )
		{
			minPt[R3_AXIS_Y] = v;
			minIndex[R3_AXIS_Y] = i;
		}
		else if ( v.y > maxPt[R3_AXIS_Y].y )
		{
			maxPt[R3_AXIS_Y] = v;
			maxIndex[R3_AXIS_Y] = i;
		}

		if ( v.z < minPt[R3_AXIS_Z].z )
		{
			minPt[R3_AXIS_Z] = v;
			minIndex[R3_AXIS_Z] = i;
		}
		else if ( v.z > maxPt[R3_AXIS_Z].z )
		{
			maxPt[R3_AXIS_Z] = v;
			maxIndex[R3_AXIS_Z] = i;
		}
	}

	r3Vec3 distance;
	distance.x = maxPt[R3_AXIS_X].x - minPt[R3_AXIS_X].x;
	distance.y = maxPt[R3_AXIS_Y].y - minPt[R3_AXIS_Y].y;
	distance.z = maxPt[R3_AXIS_Z].z - minPt[R3_AXIS_Z].z;

	float distanceArray[3] = { distance.x, distance.y, distance.z };
	int maxElement = r3MaxElementIndex( distance );

	if ( distanceArray[maxElement] > 2.0f * tolerance )
	{
		*index1Out = minIndex[maxElement];
		*index2Out = maxIndex[maxElement];
	}
}

static int r3FindFarthestPointFromLine( int index1, int index2, float tolerance, int vertexCount, const r3Vec3* vertexBase )
{
	r3Vec3 a = vertexBase[index1];
	r3Vec3 b = vertexBase[index2];

	// |ap x ab|^2 / |ab|^2 is the squared perpendicular distance from p to the line.
	// Compares against (2 * tolerance)^2
	r3Vec3 ab = r3Sub( b, a );
	float abLengthSqr = r3Dot( ab, ab );
	R3_ASSERT( abLengthSqr > 0.0f );

	float invAbLengthSqr = 1.0f / abLengthSqr;
	float maxDistanceSqr = 4.0f * tolerance * tolerance;
	int maxIndex = R3_NULL_INDEX;

	for ( int i = 0; i < vertexCount; ++i )
	{
		if ( i == index1 || i == index2 )
		{
			continue;
		}

		r3Vec3 ap = r3Sub( vertexBase[i], a );
		r3Vec3 cross = r3Cross( ap, ab );
		float distanceSqr = r3Dot( cross, cross ) * invAbLengthSqr;
		if ( distanceSqr > maxDistanceSqr )
		{
			maxDistanceSqr = distanceSqr;
			maxIndex = i;
		}
	}

	return maxIndex;
}

static int r3FindFarthestPointFromPlane( int index1, int index2, int index3, float tolerance, int vertexCount,
										 const r3Vec3* vertexBase )
{
	r3Vec3 a = vertexBase[index1];
	r3Vec3 b = vertexBase[index2];
	r3Vec3 c = vertexBase[index3];

	r3Plane plane = r3MakePlaneFromPoints( a, b, c );

	float maxDistance = 2.0f * tolerance;
	int maxIndex = R3_NULL_INDEX;

	for ( int i = 0; i < vertexCount; ++i )
	{
		if ( i == index1 || i == index2 || i == index3 )
		{
			continue;
		}

		float distance = r3AbsFloat( r3PlaneSeparation( plane, vertexBase[i] ) );
		if ( distance > maxDistance )
		{
			maxDistance = distance;
			maxIndex = i;
		}
	}

	return maxIndex;
}

static bool r3IsEdgeConvex( const r3QHHalfEdge* edge, float tolerance )
{
	float distance = r3PlaneSeparation( edge->face->plane, edge->twin->face->centroid );
	return distance < -tolerance;
}

static bool r3IsEdgeConcave( const r3QHHalfEdge* edge, float tolerance )
{
	float distance = r3PlaneSeparation( edge->face->plane, edge->twin->face->centroid );
	return distance > tolerance;
}

static int r3VertexCountOfFace( const r3QHFace* face )
{
	int count = 0;
	const r3QHHalfEdge* edge = face->edge;
	do
	{
		count++;
		edge = edge->next;
	}
	while ( edge != face->edge );

	return count;
}

static void r3LinkFace( r3QHFace* face, int index, r3QHHalfEdge* twin )
{
	R3_ASSERT( face != twin->face );

	r3QHHalfEdge* edge = face->edge;
	while ( index-- > 0 )
	{
		R3_ASSERT( edge->face == face );
		edge = edge->next;
	}

	R3_ASSERT( edge != twin );
	edge->twin = twin;
	twin->twin = edge;
}

static void r3LinkFaces( r3QHFace* face1, int index1, r3QHFace* face2, int index2 )
{
	R3_ASSERT( face1 != face2 );

	r3QHHalfEdge* edge1 = face1->edge;
	while ( index1-- > 0 )
	{
		edge1 = edge1->next;
	}

	r3QHHalfEdge* edge2 = face2->edge;
	while ( index2-- > 0 )
	{
		edge2 = edge2->next;
	}

	R3_ASSERT( edge1 != edge2 );
	edge1->twin = edge2;
	edge2->twin = edge1;
}

static void r3NewellPlane( r3QHFace* face )
{
	int count = 0;
	r3Vec3 centroid = r3Vec3_zero;
	r3Vec3 normal = r3Vec3_zero;

	r3QHHalfEdge* edge = face->edge;
	R3_ASSERT( edge->face == face );

	// Use the first vertex as the origin to reduce round-off
	r3Vec3 origin = edge->origin->position;

	do
	{
		r3QHHalfEdge* twin = edge->twin;
		R3_ASSERT( twin->twin == edge );

		r3Vec3 v1 = r3Sub( edge->origin->position, origin );
		r3Vec3 v2 = r3Sub( twin->origin->position, origin );

		count++;
		centroid = r3Add( centroid, v1 );
		normal.x += ( v1.y - v2.y ) * ( v1.z + v2.z );
		normal.y += ( v1.z - v2.z ) * ( v1.x + v2.x );
		normal.z += ( v1.x - v2.x ) * ( v1.y + v2.y );

		edge = edge->next;
	}
	while ( edge != face->edge );

	R3_ASSERT( count > 0 );
	centroid = r3MulSV( 1.0f / (float)count, centroid );
	centroid = r3Add( centroid, origin );

	float length = r3Length( normal );
	R3_VALIDATE( length > 0.0f );
	normal = r3MulSV( 1.0f / length, normal );

	face->centroid = centroid;
	face->plane = r3MakePlaneFromNormalAndPoint( normal, centroid );
	face->area = 0.5f * length;
}

#if R3_DEBUG
static bool r3CheckConsistency( const r3QHFace* face )
{
	if ( face->mark == R3_MARK_DELETE )
	{
		return false;
	}

	if ( r3VertexCountOfFace( face ) < 3 )
	{
		return false;
	}

	const r3QHHalfEdge* edge = face->edge;

	do
	{
		const r3QHHalfEdge* twin = edge->twin;

		if ( twin == NULL )
		{
			return false;
		}
		if ( twin->face == NULL )
		{
			return false;
		}
		if ( twin->face == face )
		{
			return false;
		}
		if ( twin->face->mark == R3_MARK_DELETE )
		{
			return false;
		}
		if ( twin->twin != edge )
		{
			return false;
		}
		if ( edge->next->origin != twin->origin )
		{
			return false;
		}
		if ( edge->origin != twin->next->origin )
		{
			return false;
		}
		if ( edge->face != face )
		{
			return false;
		}

		edge = edge->next;
	}
	while ( edge != face->edge );

	return true;
}
#endif

static void r3HullBuilder_ComputeTolerance( r3HullBuilder* b, int pointCount, const r3Vec3* points )
{
	r3AABB bounds = r3BuildBounds( pointCount, points );
	r3Vec3 maxAbs = r3Max( r3Abs( bounds.lowerBound ), r3Abs( bounds.upperBound ) );

	float maxSum = maxAbs.x + maxAbs.y + maxAbs.z;
	float maxCoord = r3MaxFloat( maxAbs.x, r3MaxFloat( maxAbs.y, maxAbs.z ) );
	float maxDistance = r3MinFloat( R3_SQRT3 * maxCoord, maxSum );

	float tolerance = ( 3.0f * maxDistance * 1.01f + maxCoord ) * FLT_EPSILON;

	b->tolerance = tolerance;
	b->minRadius = 4.0f * b->tolerance;
	b->minOutside = 2.0f * b->minRadius;
	R3_ASSERT( b->minRadius < b->minOutside + 3.0f * FLT_EPSILON );
}

static bool r3HullBuilder_BuildInitialHull( r3HullBuilder* b, int pointCount, const r3Vec3* points )
{
	int index1, index2;
	r3FindFarthestPointsAlongCardinalAxes( &index1, &index2, b->tolerance, pointCount, points );
	if ( index1 < 0 || index2 < 0 )
	{
		return false;
	}

	int index3 = r3FindFarthestPointFromLine( index1, index2, b->tolerance, pointCount, points );
	if ( index3 < 0 )
	{
		return false;
	}

	int index4 = r3FindFarthestPointFromPlane( index1, index2, index3, b->tolerance, pointCount, points );
	if ( index4 < 0 )
	{
		return false;
	}

	r3Vec3 v1 = r3Sub( points[index1], points[index4] );
	r3Vec3 v2 = r3Sub( points[index2], points[index4] );
	r3Vec3 v3 = r3Sub( points[index3], points[index4] );

	if ( r3ScalarTripleProduct( v1, v2, v3 ) < 0.0f )
	{
		int temp = index2;
		index2 = index3;
		index3 = temp;
	}

	b->interiorPoint = r3Vec3_zero;
	b->interiorPoint = r3Add( b->interiorPoint, points[index1] );
	b->interiorPoint = r3Add( b->interiorPoint, points[index2] );
	b->interiorPoint = r3Add( b->interiorPoint, points[index3] );
	b->interiorPoint = r3Add( b->interiorPoint, points[index4] );
	b->interiorPoint = r3MulSV( 0.25f, b->interiorPoint );

	r3QHVertex* vertex1 = r3HullBuilder_NewVertex( b, points[index1] );
	r3QHList_PushBack( &b->vertexList.link, &vertex1->link );
	r3QHVertex* vertex2 = r3HullBuilder_NewVertex( b, points[index2] );
	r3QHList_PushBack( &b->vertexList.link, &vertex2->link );
	r3QHVertex* vertex3 = r3HullBuilder_NewVertex( b, points[index3] );
	r3QHList_PushBack( &b->vertexList.link, &vertex3->link );
	r3QHVertex* vertex4 = r3HullBuilder_NewVertex( b, points[index4] );
	r3QHList_PushBack( &b->vertexList.link, &vertex4->link );

	r3QHFace* face1 = r3HullBuilder_NewFace( b, vertex1, vertex2, vertex3 );
	r3QHList_PushBack( &b->faceList.link, &face1->link );
	r3QHFace* face2 = r3HullBuilder_NewFace( b, vertex4, vertex2, vertex1 );
	r3QHList_PushBack( &b->faceList.link, &face2->link );
	r3QHFace* face3 = r3HullBuilder_NewFace( b, vertex4, vertex3, vertex2 );
	r3QHList_PushBack( &b->faceList.link, &face3->link );
	r3QHFace* face4 = r3HullBuilder_NewFace( b, vertex4, vertex1, vertex3 );
	r3QHList_PushBack( &b->faceList.link, &face4->link );

	r3LinkFaces( face1, 0, face2, 1 );
	r3LinkFaces( face1, 1, face3, 1 );
	r3LinkFaces( face1, 2, face4, 1 );

	r3LinkFaces( face2, 0, face3, 2 );
	r3LinkFaces( face3, 0, face4, 2 );
	r3LinkFaces( face4, 0, face2, 2 );

#if R3_DEBUG
	R3_ASSERT( r3CheckConsistency( face1 ) );
	R3_ASSERT( r3CheckConsistency( face2 ) );
	R3_ASSERT( r3CheckConsistency( face3 ) );
	R3_ASSERT( r3CheckConsistency( face4 ) );
#endif

	for ( int index = 0; index < pointCount; ++index )
	{
		if ( index == index1 || index == index2 || index == index3 || index == index4 )
		{
			continue;
		}

		r3Vec3 point = points[index];

		float maxDistance = b->minOutside;
		r3QHFace* maxFace = NULL;

		for ( r3QHListNode* node = b->faceList.link.next; node != &b->faceList.link; node = node->next )
		{
			r3QHFace* face = (r3QHFace*)node;
			float distance = r3PlaneSeparation( face->plane, point );
			if ( distance > maxDistance )
			{
				maxDistance = distance;
				maxFace = face;
			}
		}

		if ( maxFace != NULL )
		{
			r3QHVertex* vertex = r3HullBuilder_NewVertex( b, point );
			vertex->conflictFace = maxFace;
			r3QHList_PushBack( &maxFace->conflictListHead.link, &vertex->link );
			if ( maxDistance > maxFace->maxConflictDistance )
			{
				maxFace->maxConflictDistance = maxDistance;
				maxFace->maxConflict = vertex;
			}
		}
	}

	return true;
}

// Recompute the farthest-conflict cache after a face's plane changes.
// Walks the existing conflict list once; cost is bounded by that list, not the global pool.
static void r3HullBuilder_RecacheConflicts( r3QHFace* face, float minOutside )
{
	r3QHVertex* maxVertex = NULL;
	float maxDistance = minOutside;

	for ( r3QHListNode* node = face->conflictListHead.link.next; node != &face->conflictListHead.link; node = node->next )
	{
		r3QHVertex* vertex = (r3QHVertex*)node;
		float distance = r3PlaneSeparation( face->plane, vertex->position );
		if ( distance > maxDistance )
		{
			maxDistance = distance;
			maxVertex = vertex;
		}
	}

	face->maxConflict = maxVertex;
	face->maxConflictDistance = maxDistance;
}

static r3QHVertex* r3HullBuilder_NextConflictVertex( const r3HullBuilder* b )
{
	r3QHVertex* maxVertex = NULL;
	float maxDistance = b->minOutside;

	for ( const r3QHListNode* faceNode = b->faceList.link.next; faceNode != &b->faceList.link; faceNode = faceNode->next )
	{
		const r3QHFace* face = (const r3QHFace*)faceNode;
		if ( face->maxConflict != NULL && face->maxConflictDistance > maxDistance )
		{
			maxDistance = face->maxConflictDistance;
			maxVertex = face->maxConflict;
		}
	}

	return maxVertex;
}

// Move every conflict vertex of `face` onto the orphaned list and clear their conflictFace.
static void r3HullBuilder_DrainConflictList( r3HullBuilder* b, r3QHFace* face )
{
	r3QHListNode* node = face->conflictListHead.link.next;
	while ( node != &face->conflictListHead.link )
	{
		r3QHVertex* orphan = (r3QHVertex*)node;
		node = node->next;

		orphan->conflictFace = NULL;
		r3QHList_Remove( &orphan->link );
		r3QHList_PushBack( &b->orphanedList.link, &orphan->link );
	}
	R3_ASSERT( R3_LIST_EMPTY( &face->conflictListHead.link ) );
}

// Mark a face for deletion, drain its conflict list, and populate a fresh DFS frame for it.
// `entryEdge` is the half-edge in `face` whose twin lies in the just-deleted parent face, or
// NULL for the seed. The frame skips `entryEdge` on recursive entries (it would be ignored
// anyway since the parent's mark is now DELETE, but skipping saves one iteration).
static void r3HullBuilder_EnterHorizonFace( r3HullBuilder* b, r3QHFace* face, r3QHHalfEdge* entryEdge, r3HorizonFrame* frameOut )
{
	face->mark = R3_MARK_DELETE;
	r3HullBuilder_DrainConflictList( b, face );

	frameOut->face = face;
	frameOut->started = false;
	if ( entryEdge != NULL )
	{
		frameOut->startEdge = entryEdge;
		frameOut->edge = entryEdge->next;
	}
	else
	{
		frameOut->startEdge = face->edge;
		frameOut->edge = face->edge;
	}
}

static void r3HullBuilder_BuildHorizon( r3HullBuilder* b, r3QHVertex* apex, r3QHFace* seed )
{
	r3HorizonFrame* stack = b->horizonStack;
	int top = 0;

	R3_ASSERT( top < b->horizonStackCapacity );
	r3HullBuilder_EnterHorizonFace( b, seed, NULL, &stack[top++] );

	while ( top > 0 )
	{
		r3HorizonFrame* f = &stack[top - 1];

		if ( f->started && f->edge == f->startEdge )
		{
			top--;
			continue;
		}
		f->started = true;

		r3QHHalfEdge* edge = f->edge;
		r3QHHalfEdge* twin = edge->twin;
		f->edge = edge->next;

		if ( twin->face->mark != R3_MARK_VISIBLE )
		{
			continue;
		}

		float distance = r3PlaneSeparation( twin->face->plane, apex->position );
		if ( distance > b->minRadius )
		{
			R3_ASSERT( top < b->horizonStackCapacity );
			r3HullBuilder_EnterHorizonFace( b, twin->face, twin, &stack[top++] );
		}
		else
		{
			R3_ASSERT( b->horizonCount < b->horizonCapacity );
			b->horizon[b->horizonCount++] = edge;
		}
	}
}

static void r3HullBuilder_BuildCone( r3HullBuilder* b, r3QHVertex* apex )
{
	for ( int i = 0; i < b->horizonCount; ++i )
	{
		r3QHHalfEdge* edge = b->horizon[i];
		R3_ASSERT( edge->twin->twin == edge );

		r3QHFace* face = r3HullBuilder_NewFace( b, apex, edge->origin, edge->twin->origin );
		R3_ASSERT( b->coneCount < b->coneCapacity );
		b->cone[b->coneCount++] = face;

		r3LinkFace( face, 1, edge->twin );
	}

	r3QHFace* face1 = b->cone[b->coneCount - 1];
	for ( int i = 0; i < b->coneCount; ++i )
	{
		r3QHFace* face2 = b->cone[i];
		r3LinkFaces( face1, 2, face2, 0 );
		face1 = face2;
	}
}

// Retire half-edges in the half-open ring range [begin, end) by pushing each onto edgeFreeHead.
// The caller has already detached these edges from the live face ring (rewire happens before
// destroy), so they are unreachable from the live hull.
static void r3HullBuilder_DestroyEdges( r3HullBuilder* b, r3QHHalfEdge* begin, r3QHHalfEdge* end )
{
	r3QHHalfEdge* edge = begin;
	while ( edge != end )
	{
		r3QHHalfEdge* next = edge->next;
		r3HullBuilder_RetireEdge( b, edge );
		edge = next;
	}
}

static void r3HullBuilder_ConnectEdges( r3HullBuilder* b, r3QHHalfEdge* prev, r3QHHalfEdge* next )
{
	R3_ASSERT( prev != next );
	R3_ASSERT( prev->face == next->face );

	// If both shared neighbors are the same face, prev and next together would orphan that face.
	if ( prev->twin->face == next->twin->face )
	{
		// next is redundant.
		if ( next->face->edge == next )
		{
			next->face->edge = prev;
		}

		r3QHHalfEdge* twin;
		if ( r3VertexCountOfFace( prev->twin->face ) == 3 )
		{
			// Capture all 3 half-edges of the dead triangle before the rewire overwrites prev->twin.
			r3QHHalfEdge* deadEdge0 = prev->twin;		// prev->twin (will be rewired below)
			r3QHHalfEdge* deadEdge1 = next->twin;		// next->twin
			r3QHHalfEdge* deadEdge2 = next->twin->prev; // third edge of the dead triangle

			twin = deadEdge2->twin;
			R3_ASSERT( twin->face->mark != R3_MARK_DELETE );

			r3QHFace* opposingFace = prev->twin->face;
			opposingFace->mark = R3_MARK_DELETE;
			R3_ASSERT( b->mergedFacesCount < b->mergedFacesCapacity );
			b->mergedFaces[b->mergedFacesCount++] = opposingFace;

			prev->next = next->next;
			prev->next->prev = prev;

			prev->twin = twin;
			twin->twin = prev;

			// Drop the redundant vertex (slot abandoned in the bump allocator).
			r3QHList_Remove( &next->origin->link );

			// Retire the 3 half-edges of the dead triangle now that the rewire is complete.
			r3HullBuilder_RetireEdge( b, deadEdge0 );
			r3HullBuilder_RetireEdge( b, deadEdge1 );
			r3HullBuilder_RetireEdge( b, deadEdge2 );
		}
		else
		{
			twin = next->twin;

			if ( twin->face->edge == prev->twin )
			{
				twin->face->edge = twin;
			}

			twin->next = prev->twin->next;
			twin->next->prev = twin;
			// prev->twin slot is retired to the edge free list.
			r3HullBuilder_RetireEdge( b, prev->twin );

			prev->next = next->next;
			prev->next->prev = prev;

			prev->twin = twin;
			twin->twin = prev;

			// Drop the redundant vertex (slot abandoned in the bump allocator).
			r3QHList_Remove( &next->origin->link );
		}

		// Twin->face changed shape; recompute its plane and refresh its cached max conflict.
		r3NewellPlane( twin->face );
		r3HullBuilder_RecacheConflicts( twin->face, b->minOutside );
	}
	else
	{
		prev->next = next;
		next->prev = prev;
	}
}

static void r3HullBuilder_AbsorbFaces( r3HullBuilder* b, r3QHFace* face )
{
	for ( int i = 0; i < b->mergedFacesCount; ++i )
	{
		R3_ASSERT( b->mergedFaces[i]->mark == R3_MARK_DELETE );
		r3QHListNode* head = &b->mergedFaces[i]->conflictListHead.link;

		r3QHListNode* node = head->next;
		while ( node != head )
		{
			r3QHVertex* vertex = (r3QHVertex*)node;
			node = node->next;

			r3QHList_Remove( &vertex->link );

			float distance = r3PlaneSeparation( face->plane, vertex->position );
			if ( distance > b->minOutside )
			{
				r3QHList_PushBack( &face->conflictListHead.link, &vertex->link );
				vertex->conflictFace = face;
				if ( distance > face->maxConflictDistance )
				{
					face->maxConflictDistance = distance;
					face->maxConflict = vertex;
				}
			}
			else
			{
				r3QHList_PushBack( &b->orphanedList.link, &vertex->link );
				vertex->conflictFace = NULL;
			}
		}

		R3_ASSERT( R3_LIST_EMPTY( head ) );

		// Conflict list is now drained. Retire this face to the free list.
		r3HullBuilder_RetireFace( b, b->mergedFaces[i] );
	}
}

static void r3HullBuilder_ConnectFaces( r3HullBuilder* b, r3QHHalfEdge* edge )
{
	r3QHFace* face = edge->face;

	r3QHHalfEdge* twin = edge->twin;

	r3QHHalfEdge* edgePrev = edge->prev;
	r3QHHalfEdge* edgeNext = edge->next;
	r3QHHalfEdge* twinPrev = twin->prev;
	r3QHHalfEdge* twinNext = twin->next;

	while ( edgePrev->twin->face == twin->face )
	{
		R3_ASSERT( edgePrev->twin == twinNext );
		R3_ASSERT( twinNext->twin == edgePrev );

		edgePrev = edgePrev->prev;
		twinNext = twinNext->next;
	}
	R3_ASSERT( edgePrev->face != twinNext->face );

	while ( edgeNext->twin->face == twin->face )
	{
		R3_ASSERT( edgeNext->twin == twinPrev );
		R3_ASSERT( twinPrev->twin == edgeNext );

		edgeNext = edgeNext->next;
		twinPrev = twinPrev->prev;
	}
	R3_ASSERT( edgeNext->face != twinPrev->face );

	face->edge = edgePrev;

	// Discard opposing face. mergedFaces is single-buffered: ConnectFaces does not nest.
	b->mergedFacesCount = 0;
	R3_ASSERT( b->mergedFacesCount < b->mergedFacesCapacity );
	b->mergedFaces[b->mergedFacesCount++] = twin->face;
	twin->face->mark = R3_MARK_DELETE;
	twin->face->edge = NULL;

	for ( r3QHHalfEdge* absorbed = twinNext; absorbed != twinPrev->next; absorbed = absorbed->next )
	{
		absorbed->face = face;
	}

	r3HullBuilder_DestroyEdges( b, edgePrev->next, edgeNext );
	r3HullBuilder_DestroyEdges( b, twinPrev->next, twinNext );

	r3HullBuilder_ConnectEdges( b, edgePrev, twinNext );
	r3HullBuilder_ConnectEdges( b, twinPrev, edgeNext );

	r3NewellPlane( face );
	// Existing conflicts now have stale distances under the new plane; AbsorbFaces will then
	// add more incrementally and update the cache as it goes.
	r3HullBuilder_RecacheConflicts( face, b->minOutside );
#if R3_DEBUG
	R3_ASSERT( r3CheckConsistency( face ) );
#endif

	r3HullBuilder_AbsorbFaces( b, face );
}

static bool r3HullBuilder_MergeConcave( r3HullBuilder* b, r3QHFace* face )
{
	r3QHHalfEdge* edge = face->edge;

	do
	{
		r3QHHalfEdge* twin = edge->twin;

		if ( r3IsEdgeConcave( edge, b->minRadius ) || r3IsEdgeConcave( twin, b->minRadius ) )
		{
			r3HullBuilder_ConnectFaces( b, edge );
			return true;
		}

		edge = edge->next;
	}
	while ( edge != face->edge );

	return false;
}

static bool r3HullBuilder_MergeCoplanar( r3HullBuilder* b, r3QHFace* face )
{
	r3QHHalfEdge* edge = face->edge;

	do
	{
		r3QHHalfEdge* twin = edge->twin;

		if ( !r3IsEdgeConvex( edge, b->minRadius ) || !r3IsEdgeConvex( twin, b->minRadius ) )
		{
			r3HullBuilder_ConnectFaces( b, edge );
			return true;
		}

		edge = edge->next;
	}
	while ( edge != face->edge );

	return false;
}

static void r3HullBuilder_MergeFaces( r3HullBuilder* b )
{
	for ( int i = 0; i < b->coneCount; ++i )
	{
		r3QHFace* face = b->cone[i];
		if ( face->mark == R3_MARK_VISIBLE && face->flipped )
		{
			face->flipped = false;

			float bestArea = 0;
			r3QHHalfEdge* bestEdge = NULL;

			r3QHHalfEdge* edge = face->edge;
			do
			{
				r3QHHalfEdge* twin = edge->twin;
				float area = twin->face->area;
				if ( area > bestArea )
				{
					bestArea = area;
					bestEdge = edge;
				}

				edge = edge->next;
			}
			while ( edge != face->edge );

			R3_ASSERT( bestEdge != NULL );
			r3HullBuilder_ConnectFaces( b, bestEdge );
		}
	}

	for ( int i = 0; i < b->coneCount; ++i )
	{
		r3QHFace* face = b->cone[i];
		if ( face->mark == R3_MARK_VISIBLE )
		{
			while ( r3HullBuilder_MergeConcave( b, face ) )
			{
			}
		}
	}

	for ( int i = 0; i < b->coneCount; ++i )
	{
		r3QHFace* face = b->cone[i];
		if ( face->mark == R3_MARK_VISIBLE )
		{
			while ( r3HullBuilder_MergeCoplanar( b, face ) )
			{
			}
		}
	}
}

static void r3HullBuilder_ResolveVertices( r3HullBuilder* b )
{
	r3QHListNode* node = b->orphanedList.link.next;
	while ( node != &b->orphanedList.link )
	{
		r3QHVertex* vertex = (r3QHVertex*)node;
		node = node->next;
		r3QHList_Remove( &vertex->link );

		float maxDistance = b->minOutside;
		r3QHFace* maxFace = NULL;

		for ( int i = 0; i < b->coneCount; ++i )
		{
			if ( b->cone[i]->mark == R3_MARK_VISIBLE )
			{
				float distance = r3PlaneSeparation( b->cone[i]->plane, vertex->position );
				if ( distance > maxDistance )
				{
					maxDistance = distance;
					maxFace = b->cone[i];
				}
			}
		}

		if ( maxFace != NULL )
		{
			R3_ASSERT( maxFace->mark == R3_MARK_VISIBLE );
			r3QHList_PushBack( &maxFace->conflictListHead.link, &vertex->link );
			vertex->conflictFace = maxFace;
			if ( maxDistance > maxFace->maxConflictDistance )
			{
				maxFace->maxConflictDistance = maxDistance;
				maxFace->maxConflict = vertex;
			}
		}
		// Otherwise: vertex is interior to the hull. Its slot in the bump pool is abandoned.
	}

	R3_ASSERT( R3_LIST_EMPTY( &b->orphanedList.link ) );
}

static void r3HullBuilder_ResolveFaces( r3HullBuilder* b )
{
	// Splice deleted faces out of the face list. Faces already retired by AbsorbFaces are no
	// longer on faceList, so guard with r3QHList_Contains before removing.
	r3QHListNode* node = b->faceList.link.next;
	while ( node != &b->faceList.link )
	{
		r3QHFace* face = (r3QHFace*)node;
		node = node->next;

		if ( face->mark == R3_MARK_DELETE && r3QHList_Contains( &face->link ) )
		{
			R3_ASSERT( R3_LIST_EMPTY( &face->conflictListHead.link ) );

			// Each half-edge is owned by exactly one face, so ring walks over the
			// dead region retire every interior edge exactly once. Merge deleted
			// faces are already off the face list.
			r3QHHalfEdge* start = face->edge;
			r3QHHalfEdge* edge = start;
			do
			{
				r3QHHalfEdge* next = edge->next;
				r3HullBuilder_RetireEdge( b, edge );
				edge = next;
			}
			while ( edge != start );

			r3HullBuilder_RetireFace( b, face );
		}
	}

	for ( int i = 0; i < b->coneCount; ++i )
	{
		r3QHFace* face = b->cone[i];
		if ( face->mark == R3_MARK_DELETE )
		{
			continue;
		}
		r3QHList_PushBack( &b->faceList.link, &face->link );
	}
}

static void r3HullBuilder_AddVertexToHull( r3HullBuilder* b, r3QHVertex* vertex )
{
	r3QHFace* face = vertex->conflictFace;
	vertex->conflictFace = NULL;
	r3QHList_Remove( &vertex->link );
	r3QHList_PushBack( &b->vertexList.link, &vertex->link );

	b->horizonCount = 0;
	r3HullBuilder_BuildHorizon( b, vertex, face );
	R3_ASSERT( b->horizonCount >= 3 );

	b->coneCount = 0;
	r3HullBuilder_BuildCone( b, vertex );
	R3_ASSERT( b->coneCount >= 3 );

	r3HullBuilder_MergeFaces( b );
	r3HullBuilder_ResolveVertices( b );
	r3HullBuilder_ResolveFaces( b );
}

static void r3HullBuilder_CleanHull( r3HullBuilder* b, r3Vec3 origin )
{
	int faceCount = 0;
	int halfEdgeCount = 0;

	for ( r3QHListNode* faceNode = b->faceList.link.next; faceNode != &b->faceList.link; faceNode = faceNode->next )
	{
		r3QHFace* face = (r3QHFace*)faceNode;
		r3QHHalfEdge* edge = face->edge;

		do
		{
			edge->origin->reachable = true;
			edge = edge->next;
			halfEdgeCount++;
		}
		while ( edge != face->edge );

		face->plane.offset += r3Dot( face->plane.normal, origin );
		face->centroid = r3Add( face->centroid, origin );
		faceCount++;
	}

	int vertexCount = 0;
	r3QHListNode* node = b->vertexList.link.next;
	while ( node != &b->vertexList.link )
	{
		r3QHVertex* vertex = (r3QHVertex*)node;
		node = node->next;

		if ( !vertex->reachable )
		{
			r3QHList_Remove( &vertex->link );
		}
		else
		{
			vertex->position = r3Add( vertex->position, origin );
			vertexCount++;
		}
	}

	b->interiorPoint = r3Add( b->interiorPoint, origin );

	b->finalVertexCount = vertexCount;
	b->finalHalfEdgeCount = halfEdgeCount;
	b->finalFaceCount = faceCount;
}

#if R3_DEBUG
static bool r3HullBuilder_IsConsistent( const r3HullBuilder* b )
{
	int v = b->finalVertexCount;
	int e = b->finalHalfEdgeCount / 2;
	int f = b->finalFaceCount;

	if ( v - e + f != 2 )
	{
		return false;
	}

	for ( const r3QHListNode* faceNode = b->faceList.link.next; faceNode != &b->faceList.link; faceNode = faceNode->next )
	{
		const r3QHFace* face = (const r3QHFace*)faceNode;
		if ( face->edge->face != face )
		{
			return false;
		}

		if ( !r3CheckConsistency( face ) )
		{
			return false;
		}

		if ( r3PlaneSeparation( face->plane, b->interiorPoint ) > 0 )
		{
			return false;
		}

		if ( face->mark != R3_MARK_VISIBLE )
		{
			return false;
		}

		const r3QHHalfEdge* edge = face->edge;

		do
		{
			if ( edge->next->origin != edge->twin->origin )
			{
				return false;
			}
			if ( edge->prev->next != edge )
			{
				return false;
			}
			if ( edge->next->prev != edge )
			{
				return false;
			}
			if ( edge->twin->twin != edge )
			{
				return false;
			}
			if ( edge->face != face )
			{
				return false;
			}
			if ( r3DistanceSquared( edge->origin->position, edge->twin->origin->position ) < 1000.0f * FLT_MIN )
			{
				return false;
			}

			edge = edge->next;
		}
		while ( edge != face->edge );
	}

	return true;
}
#endif

static bool r3HullBuilder_HasHull( const r3HullBuilder* b )
{
	int v = b->finalVertexCount;
	int e = b->finalHalfEdgeCount / 2;
	int f = b->finalFaceCount;
	return v - e + f == 2 && f >= 4;
}

// Build the entire hull. Returns true iff the result satisfies Euler's identity.
static bool r3HullBuilder_Construct( r3HullBuilder* b, const r3Vec3* points, int pointCount, int maxVertexCount, r3Vec3 origin,
									 r3Vec3* shiftedPoints )
{
	if ( pointCount < 4 )
	{
		return false;
	}

	for ( int i = 0; i < pointCount; ++i )
	{
		shiftedPoints[i] = r3Sub( points[i], origin );
	}

	r3HullBuilder_ComputeTolerance( b, pointCount, shiftedPoints );
	bool haveInitialHull = r3HullBuilder_BuildInitialHull( b, pointCount, shiftedPoints );
	if ( haveInitialHull == false )
	{
		return false;
	}

	int budget = r3ClampInt( maxVertexCount - 4, 0, R3_HULL_MAX_COUNT - 4 );

	r3QHVertex* vertex = r3HullBuilder_NextConflictVertex( b );
	while ( vertex && budget > 0 )
	{
		r3HullBuilder_AddVertexToHull( b, vertex );
		vertex = r3HullBuilder_NextConflictVertex( b );
		budget -= 1;
	}

	r3HullBuilder_CleanHull( b, origin );

#if R3_DEBUG
	R3_ASSERT( r3HullBuilder_IsConsistent( b ) );
#endif

	return r3HullBuilder_HasHull( b );
}

typedef struct r3HullWorkSizes
{
	// Input point count
	int N;
	// Output point limit
	int M;
	int vertexCapacity;
	int edgeCapacity;
	int faceCapacity;
	int horizonCapacity;
	int coneCapacity;
	int mergedFacesCapacity;
	int horizonStackCapacity;
	size_t totalBytes;

	size_t offsetVertex;
	size_t offsetEdge;
	size_t offsetFace;
	size_t offsetHorizon;
	size_t offsetCone;
	size_t offsetMergedFaces;
	size_t offsetHorizonStack;
	size_t offsetShiftedPoints;
} r3HullWorkSizes;

static r3HullWorkSizes r3ComputeHullWorkSizes( int pointCount, int clampedMaxCount )
{
	r3HullWorkSizes s;
	s.N = pointCount;
	s.M = clampedMaxCount;

	// Vertices: 4 initial hull vertices + at most one per remaining input point. No free list.
	s.vertexCapacity = pointCount + 4;

	// Edges and faces use free-list recycling; capacity is proportional to live hull size.
	// edgeCapacity: peak is ~twice live edges plus cone edges. Minimum 48.
	s.edgeCapacity = r3MaxInt( 48, 24 * s.M - 48 );

	// faceCapacity: peak intermediate state live faces (<=2*M-4) plus full cone (<=3*M-6). Minimum 16.
	s.faceCapacity = r3MaxInt( 16, 5 * s.M - 10 );

	// Horizon/cone bounded by current half-edge count. Merged faces by face count.
	s.horizonCapacity = r3MaxInt( 6, 3 * s.M - 6 );
	s.coneCapacity = s.horizonCapacity;
	s.mergedFacesCapacity = r3MaxInt( 4, 2 * s.M - 4 );

	// Horizon DFS depth is bounded by the number of live faces (Euler: <=2*M-4).
	s.horizonStackCapacity = r3MaxInt( 4, 2 * s.M - 4 );

	size_t offset = 0;

	s.offsetVertex = offset;
	offset = r3AlignUp8( offset + (size_t)s.vertexCapacity * sizeof( r3QHVertex ) );

	s.offsetEdge = offset;
	offset = r3AlignUp8( offset + (size_t)s.edgeCapacity * sizeof( r3QHHalfEdge ) );

	s.offsetFace = offset;
	offset = r3AlignUp8( offset + (size_t)s.faceCapacity * sizeof( r3QHFace ) );

	s.offsetHorizon = offset;
	offset = r3AlignUp8( offset + (size_t)s.horizonCapacity * sizeof( r3QHHalfEdge* ) );

	s.offsetCone = offset;
	offset = r3AlignUp8( offset + (size_t)s.coneCapacity * sizeof( r3QHFace* ) );

	s.offsetMergedFaces = offset;
	offset = r3AlignUp8( offset + (size_t)s.mergedFacesCapacity * sizeof( r3QHFace* ) );

	s.offsetHorizonStack = offset;
	offset = r3AlignUp8( offset + (size_t)s.horizonStackCapacity * sizeof( r3HorizonFrame ) );

	s.offsetShiftedPoints = offset;
	offset += (size_t)pointCount * sizeof( r3Vec3 );

	s.totalBytes = offset;
	return s;
}

static void r3HullBuilder_Init( r3HullBuilder* b, char* mem, const r3HullWorkSizes* s )
{
	memset( b, 0, sizeof( *b ) );
	r3QHList_Init( &b->orphanedList.link );
	r3QHList_Init( &b->vertexList.link );
	r3QHList_Init( &b->faceList.link );

	b->vertexBase = (r3QHVertex*)( mem + s->offsetVertex );
	b->vertexCapacity = s->vertexCapacity;

	b->edgeBase = (r3QHHalfEdge*)( mem + s->offsetEdge );
	b->edgeCapacity = s->edgeCapacity;

	b->faceBase = (r3QHFace*)( mem + s->offsetFace );
	b->faceCapacity = s->faceCapacity;

	b->horizon = (r3QHHalfEdge**)( mem + s->offsetHorizon );
	b->horizonCapacity = s->horizonCapacity;

	b->cone = (r3QHFace**)( mem + s->offsetCone );
	b->coneCapacity = s->coneCapacity;

	b->mergedFaces = (r3QHFace**)( mem + s->offsetMergedFaces );
	b->mergedFacesCapacity = s->mergedFacesCapacity;

	b->horizonStack = (r3HorizonFrame*)( mem + s->offsetHorizonStack );
	b->horizonStackCapacity = s->horizonStackCapacity;
}

static r3Vec3* r3GetHullPointsWrite( r3HullData* hull )
{
	if ( hull->pointOffset == 0 )
	{
		return NULL;
	}
	return (r3Vec3*)( (intptr_t)hull + hull->pointOffset );
}

static r3Plane* r3GetHullPlanesWrite( r3HullData* hull )
{
	if ( hull->planeOffset == 0 )
	{
		return NULL;
	}
	return (r3Plane*)( (intptr_t)hull + hull->planeOffset );
}

static r3HullVertex* r3GetHullVerticesWrite( r3HullData* hull )
{
	if ( hull->vertexOffset == 0 )
	{
		return NULL;
	}
	return (r3HullVertex*)( (intptr_t)hull + hull->vertexOffset );
}

static r3HullHalfEdge* r3GetHullEdgesWrite( r3HullData* hull )
{
	if ( hull->edgeOffset == 0 )
	{
		return NULL;
	}
	return (r3HullHalfEdge*)( (intptr_t)hull + hull->edgeOffset );
}

static float* r3GetHullSoaVerticesWrite( r3HullData* hull )
{
	if ( hull->soaVertexOffset == 0 )
	{
		return NULL;
	}
	return (float*)( (intptr_t)hull + hull->soaVertexOffset );
}

static float* r3GetHullSoaNormalsWrite( r3HullData* hull )
{
	if ( hull->soaNormalOffset == 0 )
	{
		return NULL;
	}
	return (float*)( (intptr_t)hull + hull->soaNormalOffset );
}

static void r3UpdateHullEdgeCosines( r3HullData* hull )
{
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );
	float* cosines = (float*)( (intptr_t)hull + hull->edgeCosineOffset );
	int count = hull->edgeCount / 2;

	for ( int i = 0; i < count; ++i )
	{
		cosines[i] = r3Dot( planes[edges[2 * i].face].normal, planes[edges[2 * i + 1].face].normal );
	}
}

int r3FindHullSupportVertex( const r3HullData* hull, r3Vec3 direction )
{
	int bestIndex = R3_NULL_INDEX;
	float bestDot = -FLT_MAX;

	int vertexCount = hull->vertexCount;
	const float* vx = r3GetHullSoaVertices( hull );

	int soaVertexCount = r3GetHullSoaStride( vertexCount );
	const float* vy = vx + soaVertexCount;
	const float* vz = vy + soaVertexCount;

	r3FloatW4 dx = r3SplatW4( direction.x );
	r3FloatW4 dy = r3SplatW4( direction.y );
	r3FloatW4 dz = r3SplatW4( direction.z );
	r3FloatW4 four = r3SplatW4( 4.0f );
	r3FloatW4 index = r3SetW4( 0.0f, 1.0f, 2.0f, 3.0f );
	r3FloatW4 bestDotW = r3SplatW4( -FLT_MAX );
	r3FloatW4 bestIndexW = r3SplatW4( -1.0f );

	// Keep this at 4 wide to avoid regressing 4 wide platforms.
	int loopCount = ( vertexCount + 3 ) & ~3;
	for ( int i = 0; i < loopCount; i += 4 )
	{
		r3FloatW4 dot = r3AddW4( r3AddW4( r3MulW4( dx, r3LoadW4( vx + i ) ), r3MulW4( dy, r3LoadW4( vy + i ) ) ),
								 r3MulW4( dz, r3LoadW4( vz + i ) ) );
		r3FloatW4 mask = r3GreaterThanW4( dot, bestDotW );
		bestDotW = r3BlendW4( bestDotW, dot, mask );
		bestIndexW = r3BlendW4( bestIndexW, index, mask );
		index = r3AddW4( index, four );
	}

	_Alignas( 16 ) float dots[4];
	_Alignas( 16 ) float indices[4];
	r3StoreW4( dots, bestDotW );
	r3StoreW4( indices, bestIndexW );

	for ( int lane = 0; lane < 4; ++lane )
	{
		int laneIndex = (int)indices[lane];
		if ( laneIndex >= 0 && ( dots[lane] > bestDot || ( dots[lane] == bestDot && laneIndex < bestIndex ) ) )
		{
			bestIndex = laneIndex;
			bestDot = dots[lane];
		}
	}

	R3_ASSERT( 0 <= bestIndex && bestIndex < vertexCount );
	return bestIndex;
}

int r3FindHullSupportFace( const r3HullData* hull, r3Vec3 direction )
{
	int bestIndex = R3_NULL_INDEX;
	float bestDot = -FLT_MAX;

	int faceCount = hull->faceCount;
	const r3Plane* planes = r3GetHullPlanes( hull );

	for ( int index = 0; index < faceCount; ++index )
	{
		float dot = r3Dot( planes[index].normal, direction );
		if ( dot > bestDot )
		{
			bestDot = dot;
			bestIndex = index;
		}
	}
	R3_ASSERT( bestIndex >= 0 );

	return bestIndex;
}

#if R3_ENABLE_VALIDATION

bool r3IsValidHull( const r3HullData* hull )
{
	if ( hull->version != R3_HULL_VERSION )
	{
		return false;
	}

	int v = hull->vertexCount;
	int e = hull->edgeCount / 2;
	int f = hull->faceCount;

	if ( v - e + f != 2 )
	{
		return false;
	}

	const r3HullVertex* vertices = r3GetHullVertices( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	for ( int index = 0; index < hull->vertexCount; ++index )
	{
		const r3HullVertex* vertex = vertices + index;
		const r3HullHalfEdge* edge = edges + vertex->edge;

		if ( edge->origin != index )
		{
			return false;
		}
	}

	for ( int index = 0; index < hull->edgeCount; index += 2 )
	{
		const r3HullHalfEdge* edge = edges + index + 0;
		const r3HullHalfEdge* twin = edges + index + 1;

		if ( edge->twin != index + 1 )
		{
			return false;
		}

		if ( twin->twin != index + 0 )
		{
			return false;
		}
	}

	const r3HullFace* faces = r3GetHullFaces( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );
	for ( int faceIndex = 0; faceIndex < hull->faceCount; ++faceIndex )
	{
		const r3HullFace* face = faces + faceIndex;

		int baseEdgeIndex = face->edge;
		const r3HullHalfEdge* edge = edges + baseEdgeIndex;

		r3Plane plane = planes[faceIndex];
		if ( r3PlaneSeparation( plane, hull->center ) >= 0.0f )
		{
			return false;
		}

		int edgeIndex = baseEdgeIndex;
		do
		{
			edge = edges + edgeIndex;
			const r3HullHalfEdge* next = edges + edge->next;
			const r3HullHalfEdge* twin = edges + edge->twin;

			if ( edge->face != faceIndex )
			{
				return false;
			}

			if ( twin->twin != edgeIndex )
			{
				return false;
			}

			if ( next->origin != twin->origin )
			{
				return false;
			}

			edgeIndex = edge->next;
		}
		while ( edgeIndex != baseEdgeIndex );
	}

	if ( hull->volume <= 0.0f )
	{
		return false;
	}

	if ( hull->surfaceArea <= 0.0f )
	{
		return false;
	}

	if ( hull->innerRadius <= 0.0f )
	{
		return false;
	}

	return true;
}

#else

bool r3IsValidHull( const r3HullData* hull )
{
	R3_UNUSED( hull );
	return true;
}

#endif

r3HullData* r3CreateCylinder( float height, float radius, float yOffset, int sides )
{
	R3_ASSERT( height > 0.0f );
	R3_ASSERT( radius > 0.0f );
	R3_ASSERT( 3 <= sides && sides <= 32 );

	int pointCount = 2 * sides;
	r3Vec3* points = (r3Vec3*)r3Alloc( pointCount * sizeof( r3Vec3 ) );
	R3_ASSERT( points != NULL );

	float alpha = 0.0f;
	float deltaAlpha = 2.0f * R3_PI / sides;

	for ( int index = 0; index < sides; ++index )
	{
		float sinAlpha = r3Sin( alpha );
		float cosAlpha = r3Cos( alpha );

		points[2 * index + 0] = (r3Vec3){ radius * cosAlpha, yOffset, radius * sinAlpha };
		points[2 * index + 1] = (r3Vec3){ radius * cosAlpha, yOffset + height, radius * sinAlpha };

		alpha += deltaAlpha;
	}

	r3HullData* hull = r3CreateHull( points, pointCount, pointCount );
	R3_ASSERT( hull->vertexCount == pointCount );
	R3_ASSERT( hull->edgeCount == 6 * sides );
	R3_ASSERT( hull->faceCount == sides + 2 );

	r3Free( points, pointCount * sizeof( r3Vec3 ) );

	return hull;
}

r3HullData* r3CreateCone( float height, float radius1, float radius2, int slices )
{
	R3_ASSERT( height > 0.0f );
	R3_ASSERT( radius1 > 0.0f );
	R3_ASSERT( radius2 > 0.0f );
	R3_ASSERT( 4 <= slices && slices <= 32 );

	int pointCount = 2 * slices;
	r3Vec3* points = (r3Vec3*)r3Alloc( pointCount * sizeof( r3Vec3 ) );
	R3_ASSERT( points != NULL );

	float alpha = 0.0f;
	float deltaAlpha = 2.0f * R3_PI / slices;

	for ( int index = 0; index < slices; ++index )
	{
		float sinAlpha = r3Sin( alpha );
		float cosAlpha = r3Cos( alpha );

		points[2 * index + 0] = (r3Vec3){ radius1 * cosAlpha, 0.0f, radius1 * sinAlpha };
		points[2 * index + 1] = (r3Vec3){ radius2 * cosAlpha, height, radius2 * sinAlpha };

		alpha += deltaAlpha;
	}

	r3HullData* hull = r3CreateHull( points, pointCount, pointCount );
	R3_ASSERT( hull->vertexCount == pointCount );
	R3_ASSERT( hull->edgeCount == 6 * slices );
	R3_ASSERT( hull->faceCount == slices + 2 );

	r3Free( points, pointCount * sizeof( r3Vec3 ) );

	return hull;
}

r3HullData* r3CreateRock( float radius )
{
	int pointCount = 10;

	// Golden ratio
	const float phi = ( 1.0f + sqrtf( 5.0f ) ) / 2.0f;

	// Fibonacci lattice
	r3Vec3 points[10];

	// Azimuthal angle
	float theta = 2.0f * R3_PI / phi;

	r3CosSin cs = { 1.0f, 0.0 };
	r3CosSin deltaCS = r3ComputeCosSin( theta );

	for ( int i = 0; i < pointCount; ++i )
	{
		// Z coordinate
		float z = 1.0f - ( 2.0f * i + 1.0f ) / pointCount;
		// Radius in xy-plane
		float radius_XY = sqrtf( 1.0f - z * z );

		points[i].x = radius * radius_XY * cs.cosine;
		points[i].y = radius * radius_XY * cs.sine;
		points[i].z = radius * z;

		r3CosSin cs0 = cs;
		cs.cosine = deltaCS.cosine * cs0.cosine - deltaCS.sine * cs0.sine;
		cs.sine = deltaCS.sine * cs0.cosine + deltaCS.cosine * cs0.sine;
	}

	return r3CreateHull( points, pointCount, pointCount );
}

// PEEL's BasicRandom. This is just for testing.
static uint32_t r3NextComplexHullRandom( uint32_t* state )
{
	*state = *state * 2147001325u + 715136305u;
	return *state;
}

static float r3ComplexHullRandomFloat( uint32_t* state )
{
	return (float)( r3NextComplexHullRandom( state ) & 0xffff ) / 65535.0f - 0.5f;
}

static r3Vec3 r3ComplexHullRandomDirection( uint32_t* state )
{
	r3Vec3 point;
	float lengthSquared;
	do
	{
		point.x = r3ComplexHullRandomFloat( state );
		point.y = r3ComplexHullRandomFloat( state );
		point.z = r3ComplexHullRandomFloat( state );
		lengthSquared = r3Dot( point, point );
	}
	while ( lengthSquared > 0.25f );

	return r3Normalize( point );
}

r3HullData* r3CreateComplexHull( float radius )
{
	enum
	{
		pointCount = 32
	};

	r3Vec3 points[pointCount];
	uint32_t state = 42;
	for ( int i = 0; i < pointCount; ++i )
	{
		points[i] = r3MulSV( radius, r3ComplexHullRandomDirection( &state ) );
	}

	return r3CreateHull( points, pointCount, pointCount );
}

static void r3UpdateHullBounds( r3HullData* hull )
{
	const r3Vec3* points = r3GetHullPoints( hull );
	int vertexCount = hull->vertexCount;

	R3_ASSERT( vertexCount > 0 );
	r3AABB bounds;
	bounds.lowerBound = points[0];
	bounds.upperBound = points[0];

	for ( int i = 1; i < vertexCount; ++i )
	{
		r3Vec3 p = points[i];
		bounds.lowerBound = r3Min( bounds.lowerBound, p );
		bounds.upperBound = r3Max( bounds.upperBound, p );
	}

	hull->aabb = bounds;
}

void r3MakeContractedHull( r3HullData* target, const r3HullData* source,
						   const r3Contraction* contraction, r3Vec3 localCenter )
{
	memcpy( target, source, source->byteCount );
	r3Vec3d center = r3ToVec3d( localCenter );
	r3Vec3* points = r3GetHullPointsWrite( target );
	int pointStride = r3GetHullSoaStride( target->vertexCount );
	float* pointX = r3GetHullSoaVerticesWrite( target );
	float* pointY = pointX + pointStride;
	float* pointZ = pointY + pointStride;
	for ( int i = 0; i < target->vertexCount; ++i )
	{
		r3Vec3d offset = r3Sub3d( r3ToVec3d( points[i] ), center );
		points[i] = r3Vec3From3d( r3Add3d( center, r3ApplyContraction( *contraction, offset ) ) );
	}
	for ( int i = 0; i < pointStride; ++i )
	{
		r3Vec3 point = points[i < target->vertexCount ? i : 0];
		pointX[i] = point.x;
		pointY[i] = point.y;
		pointZ[i] = point.z;
	}

	r3Contraction inverse = { contraction->axis, 1.0 / contraction->inverseGamma };
	r3Plane* planes = r3GetHullPlanesWrite( target );
	int normalStride = r3GetHullSoaStride( target->faceCount );
	float* normalX = r3GetHullSoaNormalsWrite( target );
	float* normalY = normalX + normalStride;
	float* normalZ = normalY + normalStride;
	for ( int i = 0; i < target->faceCount; ++i )
	{
		r3Vec3d restNormal = r3ToVec3d( planes[i].normal );
		r3Vec3d normal = r3ApplyContraction( inverse, restNormal );
		double length = r3Length3d( normal );
		double offset = planes[i].offset + r3Dot3d( r3Sub3d( normal, restNormal ), center );
		planes[i] = (r3Plane){ r3Vec3From3d( r3Scale3d( 1.0 / length, normal ) ),
							   (float)( offset / length ) };
	}
	for ( int i = 0; i < normalStride; ++i )
	{
		r3Vec3 normal = i < target->faceCount ? planes[i].normal : r3Vec3_zero;
		normalX[i] = normal.x;
		normalY[i] = normal.y;
		normalZ[i] = normal.z;
	}

	target->innerRadius = (float)( contraction->inverseGamma * source->innerRadius );
	r3UpdateHullEdgeCosines( target );
	r3UpdateHullBounds( target );
}

// M. Kallay - "Computing the Moment of Inertia of a Solid Defined by a Triangle Mesh"
static bool r3UpdateHullBulkProperties( r3HullData* hull )
{
	const r3Vec3* points = r3GetHullPoints( hull );
	const r3HullFace* faces = r3GetHullFaces( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );

	float area = 0.0f;
	float volume = 0.0f;
	r3Vec3 center = r3Vec3_zero;

	// Use the first vertex to reduce round-off errors.
	r3Vec3 origin = points[0];

	float xx = 0.0f;
	float xy = 0.0f;
	float yy = 0.0f;
	float xz = 0.0f;
	float zz = 0.0f;
	float yz = 0.0f;

	int faceCount = hull->faceCount;

	for ( int faceIndex = 0; faceIndex < faceCount; ++faceIndex )
	{
		const r3HullFace* face = faces + faceIndex;
		const r3HullHalfEdge* edge1 = edges + face->edge;
		const r3HullHalfEdge* edge2 = edges + edge1->next;
		const r3HullHalfEdge* edge3 = edges + edge2->next;

		R3_ASSERT( edge1 != edge3 );
		R3_ASSERT( edge1->origin < hull->vertexCount );

		r3Vec3 v1 = r3Sub( points[edge1->origin], origin );

		do
		{
			R3_ASSERT( edge2->origin < hull->vertexCount );
			R3_ASSERT( edge3->origin < hull->vertexCount );

			r3Vec3 v2 = r3Sub( points[edge2->origin], origin );
			r3Vec3 v3 = r3Sub( points[edge3->origin], origin );

			area += r3Length( r3Cross( r3Sub( v2, v1 ), r3Sub( v3, v1 ) ) );

			float det = r3ScalarTripleProduct( v1, v2, v3 );

			volume += det;

			r3Vec3 v4 = r3Add( v1, r3Add( v2, v3 ) );
			center = r3Add( center, r3MulSV( det, v4 ) );

			xx += det * ( v1.x * v1.x + v2.x * v2.x + v3.x * v3.x + v4.x * v4.x );
			yy += det * ( v1.y * v1.y + v2.y * v2.y + v3.y * v3.y + v4.y * v4.y );
			zz += det * ( v1.z * v1.z + v2.z * v2.z + v3.z * v3.z + v4.z * v4.z );
			xy += det * ( v1.x * v1.y + v2.x * v2.y + v3.x * v3.y + v4.x * v4.y );
			xz += det * ( v1.x * v1.z + v2.x * v2.z + v3.x * v3.z + v4.x * v4.z );
			yz += det * ( v1.y * v1.z + v2.y * v2.z + v3.y * v3.z + v4.y * v4.z );

			edge2 = edge3;
			edge3 = edges + edge3->next;
		}
		while ( edge1 != edge3 );
	}

	R3_VALIDATE( volume > 0.0f );

	r3Vec3 localCenter = volume > 0.0f ? r3MulSV( 0.25f / volume, center ) : r3Vec3_zero;
	center = r3Add( localCenter, origin );

	float radius = FLT_MAX;
	for ( int faceIndex = 0; faceIndex < faceCount; ++faceIndex )
	{
		r3Plane plane = planes[faceIndex];
		float distance = r3PlaneSeparation( plane, center );
		R3_VALIDATE( distance < 0.0f );

		radius = r3MinFloat( radius, -distance );
	}

	R3_VALIDATE( 0.0f < radius && radius < FLT_MAX );

	r3Matrix3 inertia;
	inertia.cx.x = yy + zz;
	inertia.cy.x = -xy;
	inertia.cz.x = -xz;
	inertia.cx.y = -xy;
	inertia.cy.y = xx + zz;
	inertia.cz.y = -yz;
	inertia.cx.z = -xz;
	inertia.cy.z = -yz;
	inertia.cz.z = xx + yy;

	float mass = volume / 6.0f;

	r3Matrix3 centralInertia = r3MulSM( 1.0f / 120.0f, inertia );
	centralInertia = r3SubMM( centralInertia, r3Steiner( mass, localCenter ) );

	hull->center = center;
	hull->centralInertia = centralInertia;
	hull->volume = mass;
	hull->surfaceArea = 0.5f * area;
	hull->innerRadius = radius;

	if ( mass <= 0.0f )
	{
		return false;
	}

	if ( volume <= 0.0f )
	{
		return false;
	}

	if ( area <= 0.0f )
	{
		return false;
	}

	if ( radius <= 0.0f )
	{
		return false;
	}

	return true;
}

r3HullData* r3CreateHull( const r3Vec3* points, int pointCount, int maxVertexCount )
{
	if ( pointCount < 4 )
	{
		return NULL;
	}

	r3Vec3 origin = points[0];
	int clampedMaxCount = r3ClampInt( maxVertexCount, 4, R3_MAX_HULL_VERTICES );

	// Single allocation for all working memory.
	r3HullWorkSizes sizes = r3ComputeHullWorkSizes( pointCount, clampedMaxCount );
	char* work = r3Alloc( sizes.totalBytes );

	r3HullBuilder builder;
	r3HullBuilder_Init( &builder, work, &sizes );

	r3Vec3* shiftedPoints = (r3Vec3*)( work + sizes.offsetShiftedPoints );

	bool ok = r3HullBuilder_Construct( &builder, points, pointCount, clampedMaxCount, origin, shiftedPoints );
	if ( ok == false )
	{
		r3Free( work, sizes.totalBytes );
		return NULL;
	}

	if ( builder.finalVertexCount > R3_MAX_HULL_VERTICES )
	{
		r3Log( "hull final vertex count of %d exceeds limit of %d", builder.finalVertexCount, R3_MAX_HULL_VERTICES );
		r3Free( work, sizes.totalBytes );
		return NULL;
	}

	if ( builder.finalFaceCount > R3_MAX_HULL_FACES )
	{
		r3Log( "hull final face count of %d exceeds limit of %d", builder.finalFaceCount, R3_MAX_HULL_FACES );
		r3Free( work, sizes.totalBytes );
		return NULL;
	}

	int maxHalfEdgeCount = 2 * R3_MAX_HULL_EDGES;
	if ( builder.finalHalfEdgeCount > maxHalfEdgeCount )
	{
		r3Log( "hull final half edge count of %d exceeds limit of %d", builder.finalHalfEdgeCount, maxHalfEdgeCount );
		r3Free( work, sizes.totalBytes );
		return NULL;
	}

	// Walk lists into temp arrays bounded by R3_HULL_MAX_COUNT, stamping finalIndex on each node so
	// the resolution pass below is O(E + F) instead of O(E^2 + F^2).
	const r3QHVertex* tempVertices[R3_HULL_MAX_COUNT];
	int vertexCount = 0;
	for ( r3QHListNode* node = builder.vertexList.link.next; node != &builder.vertexList.link; node = node->next )
	{
		R3_ASSERT( vertexCount < R3_HULL_MAX_COUNT );

		r3QHVertex* vertex = (r3QHVertex*)node;
		vertex->finalIndex = vertexCount;
		tempVertices[vertexCount++] = vertex;
	}

	// Collect edges in twin-paired order (i, i+1) by stamping each pair as we discover it.
	const r3QHFace* tempFaces[R3_HULL_MAX_COUNT];
	const r3QHHalfEdge* tempEdges[R3_HULL_MAX_COUNT];
	int faceCount = 0;
	int edgeCount = 0;

	for ( r3QHListNode* faceNode = builder.faceList.link.next; faceNode != &builder.faceList.link; faceNode = faceNode->next )
	{
		R3_ASSERT( faceCount < R3_HULL_MAX_COUNT );

		r3QHFace* face = (r3QHFace*)faceNode;
		face->finalIndex = faceCount;
		tempFaces[faceCount++] = face;

		r3QHHalfEdge* edge = face->edge;
		do
		{
			if ( edge->finalIndex < 0 )
			{
				R3_ASSERT( edgeCount + 1 < R3_HULL_MAX_COUNT );

				edge->finalIndex = edgeCount;
				tempEdges[edgeCount++] = edge;
				edge->twin->finalIndex = edgeCount;
				tempEdges[edgeCount++] = edge->twin;
			}
			edge = edge->next;
		}
		while ( edge != face->edge );
	}

	int soaVertexCount = r3GetHullSoaStride( vertexCount );
	int soaNormalCount = r3GetHullSoaStride( faceCount );

	// Allocate the hull. Arrays hang off the end.
	size_t byteCount = r3AlignUp8( sizeof( r3HullData ) );
	int vertexOffset = (int)byteCount;
	byteCount += r3AlignUp8( vertexCount * (int)sizeof( r3HullVertex ) );
	int pointOffset = (int)byteCount;
	byteCount += r3AlignUp8( vertexCount * (int)sizeof( r3Vec3 ) );
	int edgeOffset = (int)byteCount;
	byteCount += r3AlignUp8( edgeCount * (int)sizeof( r3HullHalfEdge ) );
	int planeOffset = (int)byteCount;
	byteCount += r3AlignUp8( faceCount * (int)sizeof( r3Plane ) );
	int faceOffset = (int)byteCount;
	byteCount += r3AlignUp8( faceCount * (int)sizeof( r3HullFace ) );
	int soaVertexOffset = (int)byteCount;
	byteCount += r3AlignUp8( 3 * soaVertexCount * (int)sizeof( float ) );
	int soaNormalOffset = (int)byteCount;
	byteCount += r3AlignUp8( 3 * soaNormalCount * (int)sizeof( float ) );
	int edgeCosineOffset = (int)byteCount;
	byteCount += r3AlignUp8( ( edgeCount / 2 ) * (int)sizeof( float ) );

	r3HullData* hull = r3Alloc( byteCount );
	memset( hull, 0, byteCount );

	hull->version = R3_HULL_VERSION;
	hull->vertexOffset = vertexOffset;
	hull->pointOffset = pointOffset;
	hull->edgeOffset = edgeOffset;
	hull->planeOffset = planeOffset;
	hull->faceOffset = faceOffset;
	hull->soaVertexOffset = soaVertexOffset;
	hull->soaNormalOffset = soaNormalOffset;
	hull->edgeCosineOffset = edgeCosineOffset;

	hull->vertexCount = vertexCount;
	hull->edgeCount = edgeCount;
	hull->faceCount = faceCount;

	hull->byteCount = (int)byteCount;

	r3HullVertex* vertices = r3GetHullVerticesWrite( hull );
	r3HullHalfEdge* edges = r3GetHullEdgesWrite( hull );
	r3HullFace* faces = (r3HullFace*)( (intptr_t)hull + hull->faceOffset );
	r3Vec3* finalPoints = r3GetHullPointsWrite( hull );
	r3Plane* planes = r3GetHullPlanesWrite( hull );
	float* soaVertices = r3GetHullSoaVerticesWrite( hull );
	float* soaNormals = r3GetHullSoaNormalsWrite( hull );

	float* vx = soaVertices;
	float* vy = vx + soaVertexCount;
	float* vz = vy + soaVertexCount;

	for ( int index = 0; index < vertexCount; ++index )
	{
		vertices[index].edge = 0;
		r3Vec3 p = tempVertices[index]->position;
		finalPoints[index] = p;

		vx[index] = p.x;
		vy[index] = p.y;
		vz[index] = p.z;
	}

	for ( int index = vertexCount; index < soaVertexCount; ++index )
	{
		vx[index] = vx[0];
		vy[index] = vy[0];
		vz[index] = vz[0];
	}

	for ( int index = 0; index < edgeCount; ++index )
	{
		const r3QHHalfEdge* edge = tempEdges[index];
		R3_ASSERT( 0 <= edge->next->finalIndex && edge->next->finalIndex <= UINT8_MAX );
		R3_ASSERT( 0 <= edge->twin->finalIndex && edge->twin->finalIndex <= UINT8_MAX );
		R3_ASSERT( 0 <= edge->face->finalIndex && edge->face->finalIndex <= UINT8_MAX );
		R3_ASSERT( 0 <= edge->origin->finalIndex && edge->origin->finalIndex <= UINT8_MAX );

		edges[index].next = (uint8_t)edge->next->finalIndex;
		edges[index].twin = (uint8_t)edge->twin->finalIndex;
		edges[index].face = (uint8_t)edge->face->finalIndex;
		edges[index].origin = (uint8_t)edge->origin->finalIndex;

		vertices[edge->origin->finalIndex].edge = (uint8_t)index;
	}

	float* nx = soaNormals;
	float* ny = nx + soaNormalCount;
	float* nz = ny + soaNormalCount;

	for ( int index = 0; index < faceCount; ++index )
	{
		const r3QHFace* face = tempFaces[index];
		R3_ASSERT( 0 <= face->edge->finalIndex && face->edge->finalIndex <= UINT8_MAX );

		faces[index].edge = (uint8_t)face->edge->finalIndex;
		planes[index] = face->plane;

		r3Vec3 n = face->plane.normal;
		nx[index] = n.x;
		ny[index] = n.y;
		nz[index] = n.z;
	}

	for ( int index = faceCount; index < soaNormalCount; ++index )
	{
		nx[index] = 0.0f;
		ny[index] = 0.0f;
		nz[index] = 0.0f;
	}

	// All builder pointers are dead from here on.
	r3Free( work, sizes.totalBytes );

	r3UpdateHullEdgeCosines( hull );

	r3UpdateHullBounds( hull );
	bool success = r3UpdateHullBulkProperties( hull );
	if ( success == false )
	{
		r3DestroyHull( hull );
		return NULL;
	}

	if ( r3IsValidHull( hull ) == false )
	{
		r3DestroyHull( hull );
		return NULL;
	}

	hull->hash = 0;
	hull->hash = r3Hash64NonZero( (uint8_t*)hull, hull->byteCount );

	return hull;
}

r3HullData* r3CloneHull( const r3HullData* hull )
{
	if ( hull == NULL || r3IsValidHull( hull ) == false )
	{
		return NULL;
	}

	r3HullData* clone = r3Alloc( hull->byteCount );
	memcpy( clone, hull, hull->byteCount );

	return clone;
}

uint64_t r3HashHullData( const r3HullData* hull )
{
	return hull->hash;
}

bool r3CompareHullData( const r3HullData* hull1, const r3HullData* hull2 )
{
	if ( hull1 == hull2 )
	{
		return true;
	}

	if ( hull1->byteCount != hull2->byteCount )
	{
		return false;
	}

	return memcmp( hull1, hull2, hull1->byteCount ) == 0;
}

// Hull identity covers every byte, so the structs carry explicit padding. These lock
// the layout, re-audit padding if a size changes.
_Static_assert( sizeof( r3HullData ) == 152, "unexpected hull data size" );
_Static_assert( sizeof( r3BoxHull ) == 696, "unexpected box hull size" );

// Implement r3HullMap.
#define NAME r3HullMap
#define KEY_TY const r3HullData*
#define VAL_TY int
#define HASH_FN r3HashHullData
#define CMPR_FN r3CompareHullData
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#define IMPLEMENTATION_MODE
#include "verstable.h"

size_t r3HullMapByteCount( r3HullMap* map )
{
	// The map owns a combined bucket and metadata allocation, valid only when buckets exist
	size_t byteCount = sizeof( r3HullMap );
	if ( r3HullMap_bucket_count( map ) > 0 )
	{
		byteCount += r3HullMap_total_alloc_size( map );
	}
	return byteCount;
}

r3HullData* r3CloneAndTransformHull( const r3HullData* original, r3Transform transform, r3Vec3 scale )
{
	if ( original == NULL || r3IsValidHull( original ) == false )
	{
		return NULL;
	}

	r3HullData* hull = r3Alloc( original->byteCount );
	memcpy( hull, original, original->byteCount );

	r3Vec3 safeScale = r3SafeScale( scale );

	r3HullHalfEdge* edges = r3GetHullEdgesWrite( hull );
	const r3HullFace* faces = r3GetHullFaces( hull );
	int faceCount = hull->faceCount;
	int vertexCount = hull->vertexCount;

	if ( safeScale.x * safeScale.y * safeScale.z < 0.0f )
	{
		// Reflected: reverse edge winding for each face.
		for ( int i = 0; i < faceCount; ++i )
		{
			const r3HullFace* face = faces + i;

			int startEdgeIndex = face->edge;
			int currentEdgeIndex = startEdgeIndex;
			int prevEdgeIndex = R3_NULL_INDEX;

			do
			{
				r3HullHalfEdge* edge = edges + currentEdgeIndex;

				if ( edge->next == startEdgeIndex )
				{
					prevEdgeIndex = currentEdgeIndex;
					break;
				}

				currentEdgeIndex = edge->next;
			}
			while ( currentEdgeIndex != startEdgeIndex );

			R3_ASSERT( prevEdgeIndex != R3_NULL_INDEX );

			currentEdgeIndex = startEdgeIndex;

			do
			{
				r3HullHalfEdge* edge = edges + currentEdgeIndex;
				uint8_t nextIndex = edge->next;
				edge->next = (uint8_t)prevEdgeIndex;

				if ( currentEdgeIndex < edge->twin )
				{
					r3HullHalfEdge* twin = edges + edge->twin;
					R3_SWAP( edge->origin, twin->origin );
				}

				prevEdgeIndex = currentEdgeIndex;
				currentEdgeIndex = nextIndex;
			}
			while ( currentEdgeIndex != startEdgeIndex );
		}

		r3HullVertex* vertices = r3GetHullVerticesWrite( hull );

		for ( int i = 0; i < vertexCount; ++i )
		{
			r3HullVertex* vertex = vertices + i;
			const r3HullHalfEdge* edge = edges + vertex->edge;
			vertex->edge = edge->twin;
		}
	}

	r3Matrix3 matrix = r3MakeMatrixFromQuat( transform.q );
	r3Vec3* points = r3GetHullPointsWrite( hull );

	int soaVertexCount = r3GetHullSoaStride( vertexCount );
	float* vx = r3GetHullSoaVerticesWrite( hull );
	float* vy = vx + soaVertexCount;
	float* vz = vy + soaVertexCount;

	for ( int i = 0; i < vertexCount; ++i )
	{
		r3Vec3 p = r3Add( r3MulMV( matrix, r3Mul( safeScale, points[i] ) ), transform.p );
		points[i] = p;
		vx[i] = p.x;
		vy[i] = p.y;
		vz[i] = p.z;
	}

	for ( int i = vertexCount; i < soaVertexCount; ++i )
	{
		vx[i] = vx[0];
		vy[i] = vy[0];
		vz[i] = vz[0];
	}

	r3Plane* planes = r3GetHullPlanesWrite( hull );
	int soaNormalCount = r3GetHullSoaStride( faceCount );
	float* nx = r3GetHullSoaNormalsWrite( hull );
	float* ny = nx + soaNormalCount;
	float* nz = ny + soaNormalCount;

	for ( int i = 0; i < faceCount; ++i )
	{
		int count = 0;
		r3Vec3 centroid = r3Vec3_zero;
		r3Vec3 normal = r3Vec3_zero;

		const r3HullFace* face = faces + i;
		uint8_t startEdgeIndex = face->edge;
		uint8_t currentEdgeIndex = startEdgeIndex;

		const r3HullHalfEdge* startEdge = edges + currentEdgeIndex;
		R3_ASSERT( startEdge->face == i );
		R3_ASSERT( startEdge->origin < vertexCount );

		r3Vec3 origin = points[startEdge->origin];

		do
		{
			r3HullHalfEdge* edge = edges + currentEdgeIndex;
			r3HullHalfEdge* twin = edges + edge->twin;
			R3_ASSERT( twin->twin == currentEdgeIndex );

			r3Vec3 v1 = r3Sub( points[edge->origin], origin );
			r3Vec3 v2 = r3Sub( points[twin->origin], origin );

			count++;
			centroid = r3Add( centroid, v1 );
			normal.x += ( v1.y - v2.y ) * ( v1.z + v2.z );
			normal.y += ( v1.z - v2.z ) * ( v1.x + v2.x );
			normal.z += ( v1.x - v2.x ) * ( v1.y + v2.y );

			currentEdgeIndex = edge->next;
		}
		while ( currentEdgeIndex != startEdgeIndex );

		R3_ASSERT( count > 0 );
		centroid = r3MulSV( 1.0f / (float)count, centroid );
		centroid = r3Add( centroid, origin );

		float area = r3Length( normal );
		R3_ASSERT( area > 0.0f );
		normal = r3MulSV( 1.0f / area, normal );

		planes[i] = r3MakePlaneFromNormalAndPoint( normal, centroid );

		nx[i] = normal.x;
		ny[i] = normal.y;
		nz[i] = normal.z;
	}

	for ( int i = faceCount; i < soaNormalCount; ++i )
	{
		nx[i] = 0.0f;
		ny[i] = 0.0f;
		nz[i] = 0.0f;
	}

	r3UpdateHullEdgeCosines( hull );

	r3UpdateHullBounds( hull );
	bool success = r3UpdateHullBulkProperties( hull );
	if ( success == false )
	{
		r3Free( hull, original->byteCount );
		return NULL;
	}

	// Must ensure the hash is 0 so it doesn't contribute to itself.
	hull->hash = 0;
	hull->hash = r3Hash64NonZero( (uint8_t*)hull, hull->byteCount );

	R3_VALIDATE( r3IsValidHull( hull ) );

	return hull;
}

void r3DestroyHull( r3HullData* hull )
{
	r3Free( hull, hull->byteCount );
}

r3MassData r3ComputeHullMass( const r3HullData* shape, float density )
{
	r3MassData out;
	out.mass = density * shape->volume;
	out.center = shape->center;

	// Inertia about the center of mass
	out.inertia = r3MulSM( density, shape->centralInertia );
	return out;
}

r3AABB r3ComputeHullAABB( const r3HullData* shape, r3Transform transform )
{
	return r3AABB_Transform( transform, shape->aabb );
}

r3AABB r3ComputeSweptHullAABB( const r3HullData* shape, r3Transform xf1, r3Transform xf2 )
{
	r3AABB aabb1 = r3AABB_Transform( xf1, shape->aabb );
	r3AABB aabb2 = r3AABB_Transform( xf2, shape->aabb );
	return r3AABB_Union( aabb1, aabb2 );
}

bool r3OverlapHull( const r3HullData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	const r3Vec3* points = r3GetHullPoints( shape );

	r3DistanceInput input;
	input.proxyA = (r3ShapeProxy){ points, shape->vertexCount, 0.0f };
	input.proxyB = *proxy;
	input.transform = r3InvMulTransforms( shapeTransform, r3Transform_identity );
	input.useRadii = true;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
	return output.distance < R3_OVERLAP_SLOP;
}

r3CastOutput r3RayCastHull( const r3HullData* shape, const r3RayCastInput* input )
{
	R3_ASSERT( r3IsValidRay( input ) );
	r3CastOutput output = { 0 };

	float lower = 0.0f;
	float upper = input->maxFraction;
	int bestFace = R3_NULL_INDEX;

	const r3Plane* planes = r3GetHullPlanes( shape );

	for ( int faceIndex = 0; faceIndex < shape->faceCount; ++faceIndex )
	{
		r3Plane plane = planes[faceIndex];

		float distance = plane.offset - r3Dot( plane.normal, input->origin );
		float denominator = r3Dot( plane.normal, input->translation );

		if ( denominator == 0.0f )
		{
			if ( distance < 0.0f )
			{
				return output;
			}
		}
		else
		{
			float fraction = distance / denominator;

			if ( denominator < 0.0f )
			{
				if ( fraction > lower )
				{
					bestFace = faceIndex;
					lower = fraction;
				}
			}
			else
			{
				if ( fraction < upper )
				{
					upper = fraction;
				}
			}

			if ( upper < lower )
			{
				return output;
			}
		}
	}

	if ( bestFace >= 0 )
	{
		output.point = r3Add( input->origin, r3MulSV( lower, input->translation ) );
		output.normal = planes[bestFace].normal;
		output.fraction = lower;
		output.hit = true;
	}
	else
	{
		output.point = input->origin;
		output.hit = true;
	}

	return output;
}

r3CastOutput r3ShapeCastHull( const r3HullData* shape, const r3ShapeCastInput* input )
{
	const r3Vec3* points = r3GetHullPoints( shape );

	r3ShapeCastPairInput pairInput;
	pairInput.proxyA = (r3ShapeProxy){ points, shape->vertexCount, 0.0f };
	pairInput.proxyB = input->proxy;
	pairInput.transform = r3Transform_identity;
	pairInput.translationB = input->translation;
	pairInput.maxFraction = input->maxFraction;
	pairInput.canEncroach = input->canEncroach;

	r3CastOutput output = r3ShapeCast( &pairInput );
	return output;
}

int r3CollideMoverAndHull( r3PlaneResult* result, const r3HullData* shape, const r3Capsule* mover )
{
	const r3Vec3* points = r3GetHullPoints( shape );
	r3DistanceInput distanceInput;
	distanceInput.proxyA = (r3ShapeProxy){ points, shape->vertexCount, 0.0f };
	distanceInput.proxyB = (r3ShapeProxy){ &mover->center1, 2, mover->radius };
	distanceInput.transform = r3Transform_identity;
	distanceInput.useRadii = false;

	float totalRadius = mover->radius;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );

	if ( distanceOutput.distance == 0.0f )
	{
		// I could handle deep overlap on hulls, but there is no reasonable solution for
		// deep overlap on meshes. So if someone converted a hull to a mesh there would be
		// different behavior. So I think there is not a good reason to handle deep overlap
		// on hulls.
		return 0;
	}

	if ( distanceOutput.distance <= totalRadius )
	{
		r3Plane plane = { distanceOutput.normal, totalRadius - distanceOutput.distance };
		*result = (r3PlaneResult){ plane, distanceOutput.pointA, 0, 0, 0 };
		return 1;
	}

	return 0;
}

r3ShapeExtent r3ComputeHullExtent( const r3HullData* hull, r3Vec3 origin )
{
	const r3Vec3* points = r3GetHullPoints( hull );

	r3ShapeExtent extent;
	extent.minExtent = hull->innerRadius;
	extent.maxExtent = r3Vec3_zero;
	for ( int index = 0; index < hull->vertexCount; ++index )
	{
		r3Vec3 point = points[index];
		extent.maxExtent = r3Max( extent.maxExtent, r3Abs( r3Sub( point, origin ) ) );
	}

	return extent;
}

float r3ComputeHullProjectedArea( const r3HullData* hull, r3Vec3 direction )
{
	float area = 0.0f;

	int faceCount = hull->faceCount;
	const r3HullFace* hullFaces = r3GetHullFaces( hull );
	const r3HullHalfEdge* hullEdges = r3GetHullEdges( hull );
	const r3Vec3* hullPoints = r3GetHullPoints( hull );

	for ( int i = 0; i < faceCount; ++i )
	{
		const r3HullFace* face = hullFaces + i;

		int baseEdge = face->edge;
		const r3HullHalfEdge* edge = hullEdges + baseEdge;
		r3Vec3 p1 = hullPoints[edge->origin];

		int edgeIndex = edge->next;
		edge = hullEdges + edgeIndex;
		r3Vec3 p2 = hullPoints[edge->origin];

		edgeIndex = edge->next;

		do
		{
			edge = hullEdges + edgeIndex;
			r3Vec3 p3 = hullPoints[edge->origin];

			r3Vec3 e1 = r3Sub( p2, p1 );
			r3Vec3 e2 = r3Sub( p3, p1 );
			r3Vec3 n = r3Cross( e1, e2 );
			float a = r3Dot( n, direction );
			area += r3MaxFloat( a, 0.0f );

			p2 = p3;
			edgeIndex = edge->next;
		}
		while ( edgeIndex != baseEdge );
	}

	return 0.5f * area;
}

// Constant template box (vertex/edge/face/topology). r3MakeTransformedBoxHull copies and
// fills in the runtime-dependent fields (boxPoints, boxPlanes, aabb, mass properties, hash).
static const r3BoxHull s_boxHull = {
	.base =
		{
			.version = R3_HULL_VERSION,
			.byteCount = sizeof( r3BoxHull ),
			.hash = 0,
			.vertexCount = 8,
			.edgeCount = 24,
			.faceCount = 6,
			.vertexOffset = offsetof( r3BoxHull, boxVertices ),
			.pointOffset = offsetof( r3BoxHull, boxPoints ),
			.edgeOffset = offsetof( r3BoxHull, boxEdges ),
			.planeOffset = offsetof( r3BoxHull, boxPlanes ),
			.faceOffset = offsetof( r3BoxHull, boxFaces ),
			.soaVertexOffset = offsetof( r3BoxHull, vx ),
			.soaNormalOffset = offsetof( r3BoxHull, nx ),
			.edgeCosineOffset = offsetof( r3BoxHull, edgeCosines ),
		},
	.boxVertices =
		{
			[0] = { .edge = 8 },
			[1] = { .edge = 1 },
			[2] = { .edge = 0 },
			[3] = { .edge = 9 },
			[4] = { .edge = 13 },
			[5] = { .edge = 3 },
			[6] = { .edge = 5 },
			[7] = { .edge = 11 },
		},
	.boxEdges =
		{
			[0] = { 2, 1, 2, 0 },	 [1] = { 17, 0, 1, 5 },	  [2] = { 4, 3, 1, 0 },	   [3] = { 20, 2, 5, 3 },
			[4] = { 6, 5, 5, 0 },	 [5] = { 23, 4, 6, 4 },	  [6] = { 0, 7, 6, 0 },	   [7] = { 18, 6, 2, 2 },
			[8] = { 10, 9, 0, 1 },	 [9] = { 21, 8, 3, 5 },	  [10] = { 12, 11, 3, 1 }, [11] = { 16, 10, 7, 2 },
			[12] = { 14, 13, 7, 1 }, [13] = { 19, 12, 4, 4 }, [14] = { 8, 15, 4, 1 },  [15] = { 22, 14, 0, 3 },
			[16] = { 7, 17, 3, 2 },	 [17] = { 9, 16, 2, 5 },  [18] = { 11, 19, 6, 2 }, [19] = { 5, 18, 7, 4 },
			[20] = { 15, 21, 1, 3 }, [21] = { 1, 20, 0, 5 },  [22] = { 3, 23, 4, 3 },  [23] = { 13, 22, 5, 4 },
		},
	.boxFaces =
		{
			[0] = { .edge = 0 },
			[1] = { .edge = 8 },
			[2] = { .edge = 16 },
			[3] = { .edge = 20 },
			[4] = { .edge = 19 },
			[5] = { .edge = 21 },
		},
};

r3BoxHull r3MakeTransformedBoxHull( float hx, float hy, float hz, r3Transform transform )
{
	R3_ASSERT( r3IsValidTransform( transform ) );

	r3BoxHull boxHull = s_boxHull;

	float minH = 0.2f * R3_LINEAR_SLOP;
	r3Vec3 h = r3Max( (r3Vec3){ minH, minH, minH }, (r3Vec3){ hx, hy, hz } );

	boxHull.base.aabb = r3AABB_Transform( transform, (r3AABB){ r3Neg( h ), h } );
	boxHull.base.surfaceArea = 8.0f * ( h.x * h.y + h.x * h.z + h.y * h.z );
	boxHull.base.volume = 8.0f * h.x * h.y * h.z;
	boxHull.base.innerRadius = r3MinFloat( h.x, r3MinFloat( h.y, h.z ) );
	boxHull.base.center = transform.p;

	r3Matrix3 boxInertia = r3BoxInertia( boxHull.base.volume, r3Neg( h ), h );
	boxHull.base.centralInertia = r3RotateInertia( transform.q, boxInertia );

	r3Vec3 lower = r3Neg( h );
	r3Vec3 upper = h;

	boxHull.boxPlanes[0] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Neg( r3Vec3_axisX ), lower ) );
	boxHull.boxPlanes[1] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Vec3_axisX, upper ) );
	boxHull.boxPlanes[2] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Neg( r3Vec3_axisY ), lower ) );
	boxHull.boxPlanes[3] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Vec3_axisY, upper ) );
	boxHull.boxPlanes[4] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Neg( r3Vec3_axisZ ), lower ) );
	boxHull.boxPlanes[5] = r3TransformPlane( transform, r3MakePlaneFromNormalAndPoint( r3Vec3_axisZ, upper ) );

	boxHull.boxPoints[0] = r3TransformPoint( transform, (r3Vec3){ h.x, h.y, h.z } );
	boxHull.boxPoints[1] = r3TransformPoint( transform, (r3Vec3){ -h.x, h.y, h.z } );
	boxHull.boxPoints[2] = r3TransformPoint( transform, (r3Vec3){ -h.x, -h.y, h.z } );
	boxHull.boxPoints[3] = r3TransformPoint( transform, (r3Vec3){ h.x, -h.y, h.z } );
	boxHull.boxPoints[4] = r3TransformPoint( transform, (r3Vec3){ h.x, h.y, -h.z } );
	boxHull.boxPoints[5] = r3TransformPoint( transform, (r3Vec3){ -h.x, h.y, -h.z } );
	boxHull.boxPoints[6] = r3TransformPoint( transform, (r3Vec3){ -h.x, -h.y, -h.z } );
	boxHull.boxPoints[7] = r3TransformPoint( transform, (r3Vec3){ h.x, -h.y, -h.z } );

	// SOA
	boxHull.vx[0] = boxHull.boxPoints[0].x;
	boxHull.vx[1] = boxHull.boxPoints[1].x;
	boxHull.vx[2] = boxHull.boxPoints[2].x;
	boxHull.vx[3] = boxHull.boxPoints[3].x;
	boxHull.vx[4] = boxHull.boxPoints[4].x;
	boxHull.vx[5] = boxHull.boxPoints[5].x;
	boxHull.vx[6] = boxHull.boxPoints[6].x;
	boxHull.vx[7] = boxHull.boxPoints[7].x;

	boxHull.vy[0] = boxHull.boxPoints[0].y;
	boxHull.vy[1] = boxHull.boxPoints[1].y;
	boxHull.vy[2] = boxHull.boxPoints[2].y;
	boxHull.vy[3] = boxHull.boxPoints[3].y;
	boxHull.vy[4] = boxHull.boxPoints[4].y;
	boxHull.vy[5] = boxHull.boxPoints[5].y;
	boxHull.vy[6] = boxHull.boxPoints[6].y;
	boxHull.vy[7] = boxHull.boxPoints[7].y;

	boxHull.vz[0] = boxHull.boxPoints[0].z;
	boxHull.vz[1] = boxHull.boxPoints[1].z;
	boxHull.vz[2] = boxHull.boxPoints[2].z;
	boxHull.vz[3] = boxHull.boxPoints[3].z;
	boxHull.vz[4] = boxHull.boxPoints[4].z;
	boxHull.vz[5] = boxHull.boxPoints[5].z;
	boxHull.vz[6] = boxHull.boxPoints[6].z;
	boxHull.vz[7] = boxHull.boxPoints[7].z;

	boxHull.nx[0] = boxHull.boxPlanes[0].normal.x;
	boxHull.nx[1] = boxHull.boxPlanes[1].normal.x;
	boxHull.nx[2] = boxHull.boxPlanes[2].normal.x;
	boxHull.nx[3] = boxHull.boxPlanes[3].normal.x;
	boxHull.nx[4] = boxHull.boxPlanes[4].normal.x;
	boxHull.nx[5] = boxHull.boxPlanes[5].normal.x;
	boxHull.nx[6] = 0.0f;
	boxHull.nx[7] = 0.0f;

	boxHull.ny[0] = boxHull.boxPlanes[0].normal.y;
	boxHull.ny[1] = boxHull.boxPlanes[1].normal.y;
	boxHull.ny[2] = boxHull.boxPlanes[2].normal.y;
	boxHull.ny[3] = boxHull.boxPlanes[3].normal.y;
	boxHull.ny[4] = boxHull.boxPlanes[4].normal.y;
	boxHull.ny[5] = boxHull.boxPlanes[5].normal.y;
	boxHull.ny[6] = 0.0f;
	boxHull.ny[7] = 0.0f;

	boxHull.nz[0] = boxHull.boxPlanes[0].normal.z;
	boxHull.nz[1] = boxHull.boxPlanes[1].normal.z;
	boxHull.nz[2] = boxHull.boxPlanes[2].normal.z;
	boxHull.nz[3] = boxHull.boxPlanes[3].normal.z;
	boxHull.nz[4] = boxHull.boxPlanes[4].normal.z;
	boxHull.nz[5] = boxHull.boxPlanes[5].normal.z;
	boxHull.nz[6] = 0.0f;
	boxHull.nz[7] = 0.0f;

	// Must ensure the hash is 0 so it doesn't contribute to itself.
	boxHull.base.hash = 0;
	boxHull.base.hash = r3Hash64NonZero( (uint8_t*)&boxHull.base, boxHull.base.byteCount );

	return boxHull;
}

r3BoxHull r3MakeCubeHull( float halfWidth )
{
	return r3MakeBoxHull( halfWidth, halfWidth, halfWidth );
}

r3BoxHull r3MakeOffsetBoxHull( float hx, float hy, float hz, r3Vec3 offset )
{
	r3Transform transform = { .p = offset, .q = r3Quat_identity };
	return r3MakeTransformedBoxHull( hx, hy, hz, transform );
}

r3BoxHull r3MakeBoxHull( float hx, float hy, float hz )
{
	return r3MakeTransformedBoxHull( hx, hy, hz, r3Transform_identity );
}

void r3ScaleBox( r3Vec3* halfWidths, r3Transform* transform, r3Vec3 postScale, float minHalfWidth )
{
	R3_ASSERT( r3IsValidFloat( minHalfWidth ) && minHalfWidth > 0.0f );

	r3Quat q = transform->q;

	if ( postScale.x < 0.0f || postScale.y < 0.0f || postScale.z < 0.0f )
	{
		// todo this might be unnecessary if rotation is identity
		// todo compare with polar decomposition (much more expensive)
		r3Matrix3 m = r3MakeMatrixFromQuat( q );
		m.cx.x *= postScale.x;
		m.cy.x *= postScale.x;
		m.cz.x *= postScale.x;
		m.cx.y *= postScale.y;
		m.cy.y *= postScale.y;
		m.cz.y *= postScale.y;
		m.cx.z *= postScale.z;
		m.cy.z *= postScale.z;
		m.cz.z *= postScale.z;
		m.cx = r3Normalize( m.cx );
		m.cy = r3Normalize( m.cy );
		m.cz = r3Normalize( m.cz );
		m.cx = postScale.x < 0.0f ? r3Neg( m.cx ) : m.cx;
		m.cy = postScale.y < 0.0f ? r3Neg( m.cy ) : m.cy;
		m.cz = postScale.z < 0.0f ? r3Neg( m.cz ) : m.cz;
		q = r3MakeQuatFromMatrix( &m );
	}

	r3Vec3 absScale = r3Abs( postScale );

	r3Vec3 h = *halfWidths;
	r3Vec3 p1 = r3Mul( absScale, r3RotateVector( q, r3Neg( h ) ) );
	r3Vec3 p2 = r3Mul( absScale, r3RotateVector( q, h ) );

	r3Vec3 localP1 = r3InvRotateVector( q, p1 );
	r3Vec3 localP2 = r3InvRotateVector( q, p2 );

	r3Vec3 lower = r3Min( localP1, localP2 );
	r3Vec3 upper = r3Max( localP1, localP2 );

	r3Vec3 scaledHalfWidth = r3MulSV( 0.5f, r3Sub( upper, lower ) );

	r3Vec3 mLimit = { minHalfWidth, minHalfWidth, minHalfWidth };
	*halfWidths = r3Max( scaledHalfWidth, mLimit );
	transform->p = r3Mul( postScale, transform->p );
	transform->q = q;
}

// todo use new hull scaling technique
r3BoxHull r3MakeScaledBoxHull( r3Vec3 halfWidths, r3Transform transform, r3Vec3 postScale )
{
	R3_ASSERT( r3IsValidTransform( transform ) );

	r3Vec3 h = halfWidths;
	r3Transform xf = transform;
	r3ScaleBox( &h, &xf, postScale, 4.0f * R3_LINEAR_SLOP );
	return r3MakeTransformedBoxHull( h.x, h.y, h.z, xf );
}

// 2D hull (Andrew's monotone chain)

// cross(b - a, c - a)
static inline float r3Cross2D( r3Vec2 a, r3Vec2 b, r3Vec2 c )
{
	return ( b.x - a.x ) * ( c.y - a.y ) - ( b.y - a.y ) * ( c.x - a.x );
}

// Iteratively remove the vertices contributing the least area.
int r3SimplifyHull2D( r3Point2D* hull, int count1, int target )
{
	R3_ASSERT( target >= 3 );

	if ( count1 <= 3 )
	{
		return count1;
	}

	float linearSlop = R3_LINEAR_SLOP;
	float areaTol = 0.25f * linearSlop * linearSlop;
	int count2 = count1;

	for ( ;; )
	{
		float minArea = FLT_MAX;
		int minIndex = 0;

		for ( int i = 0; i < count2; i++ )
		{
			int prev = ( i + count2 - 1 ) % count2;
			int next = ( i + 1 ) % count2;
			float area = r3Cross2D( hull[prev].p, hull[i].p, hull[next].p );
			R3_VALIDATE( area >= -FLT_EPSILON );

			if ( area + areaTol < minArea )
			{
				minArea = area;
				minIndex = i;
			}
		}

		if ( count2 <= 3 || ( minArea > areaTol && count2 <= target ) )
		{
			break;
		}

		count2 -= 1;
		if ( minIndex < count2 )
		{
			memmove( hull + minIndex, hull + ( minIndex + 1 ), ( count2 - minIndex ) * sizeof( r3Point2D ) );
		}
	}

	return count2;
}

// Sort comparator: by x, then by y. Insertion since n is typically 20 or less.
static void r3Sort2D( r3Point2D* pts, int count )
{
	for ( int i = 1; i < count; ++i )
	{
		r3Point2D base = pts[i];
		int j = i - 1;
		while ( j >= 0 && ( pts[j].p.x > base.p.x || ( pts[j].p.x == base.p.x && pts[j].p.y > base.p.y ) ) )
		{
			pts[j + 1] = pts[j];
			j -= 1;
		}
		pts[j + 1] = base;
	}
}

// Welds points that have been sorted O(n) time
static int r3Weld2D( r3Point2D* pts, int count1 )
{
	if ( count1 <= 1 )
	{
		return count1;
	}

	float linearSlop = 0.25f * R3_LINEAR_SLOP;
	float tolSqr = linearSlop * linearSlop;

	int count2 = 1;
	int baseIndex = 0;
	for ( int i = 1; i < count1; i++ )
	{
		float distanceSqr = r3DistanceSquared2( pts[i].p, pts[baseIndex].p );
		if ( distanceSqr < tolSqr )
		{
			if ( pts[i].originalIndex < pts[baseIndex].originalIndex )
			{
				pts[baseIndex] = pts[i];
			}
		}
		else
		{
			pts[count2] = pts[i];
			baseIndex = count2;
			count2 += 1;
		}
	}

	return count2;
}

// Andrew's monotone chain convex hull algorithm
// hull must have space for 2 * count1 points
int r3Hull2D( r3Point2D* pts, int count, r3Point2D* hull )
{
	int count1 = count;

	if ( count1 <= 0 )
	{
		return 0;
	}

	if ( count1 == 1 )
	{
		hull[0] = pts[0];
		return 1;
	}

	r3Sort2D( pts, count1 );
	count1 = r3Weld2D( pts, count1 );

	if ( count1 == 1 )
	{
		hull[0] = pts[0];
		return 1;
	}

	if ( count1 == 2 )
	{
		hull[0] = pts[0];
		hull[1] = pts[1];
		return 2;
	}

	int count2 = 0;

	for ( int i = 0; i < count1; i++ )
	{
		while ( count2 >= 2 )
		{
			float area = r3Cross2D( hull[count2 - 2].p, hull[count2 - 1].p, pts[i].p );
			if ( area > 0.0f )
			{
				break;
			}

			count2 -= 1;
		}

		R3_VALIDATE( count2 < 2 * count1 );
		hull[count2] = pts[i];
		count2 += 1;
	}

	int lowerCount = count2 + 1;

	for ( int i = count1 - 2; i >= 0; i-- )
	{
		while ( count2 >= lowerCount )
		{
			float area = r3Cross2D( hull[count2 - 2].p, hull[count2 - 1].p, pts[i].p );
			if ( area > 0.0f )
			{
				break;
			}

			count2 -= 1;
		}

		R3_VALIDATE( count2 < 2 * count1 );
		hull[count2] = pts[i];
		count2 += 1;
	}

	R3_VALIDATE( hull[0].originalIndex == hull[count2 - 1].originalIndex );
	return count2 - 1;
}
