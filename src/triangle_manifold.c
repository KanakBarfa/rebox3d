// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "algorithm.h"
#include "contact.h"
#include "core.h"
#include "manifold.h"
#include "shape.h"

#include "rebox3d/base.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

#include <stdbool.h>
#include <stddef.h>

typedef struct r3TriangleData
{
	r3Vec3 v1, v2, v3;
	r3Vec3 e1, e2, e3;
	r3Plane plane;
	int flags;
} r3TriangleData;

// Indexed by the 3-bit vertex mask
static const r3TriangleFeature s_triangleFeatures[8] = {
	r3_featureNone,			// 000  (unreachable)
	r3_featureVertex1,		// 001
	r3_featureVertex2,		// 010
	r3_featureEdge1,		// 011  v1,v2
	r3_featureVertex3,		// 100
	r3_featureEdge3,		// 101  v1,v3
	r3_featureEdge2,		// 110  v2,v3
	r3_featureTriangleFace, // 111
};

static r3TriangleFeature r3GetTriangleFeature( const r3SimplexCache* cache )
{
	int count = cache->count;
	R3_ASSERT( 0 < count && count < 4 );

	// Bit i set means triangle vertex i participates in the simplex.
	int mask = 0;
	for ( int i = 0; i < count; ++i )
	{
		R3_ASSERT( cache->indexA[i] < 3 );
		mask |= 1 << cache->indexA[i];
	}

	return s_triangleFeatures[mask];
}

void r3CollideTriangleAndSphere( r3LocalManifold* manifold, int capacity, const r3Vec3* triangleA, const r3Sphere* sphereB )
{
	manifold->pointCount = 0;

	if ( capacity == 0 )
	{
		return;
	}

	r3Vec3 center = sphereB->center;
	r3Vec3 v1 = triangleA[0], v2 = triangleA[1], v3 = triangleA[2];
	r3Plane plane = r3MakePlaneFromPoints( v1, v2, v3 );

	float offset = r3PlaneSeparation( plane, center );
	if ( offset < 0.0f )
	{
		// Cull back side collision
		return;
	}

	float radius = sphereB->radius;

	// Closest point on triangle to sphere center
	r3TrianglePoint closest = r3ClosestPointOnTriangle( v1, v2, v3, center );

	// Test separating axis
	float squaredDistance = r3DistanceSquared( closest.point, center );
	float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	float maxDistance = radius + speculativeDistance;
	if ( squaredDistance > maxDistance * maxDistance )
	{
		return;
	}

	float distance = sqrtf( squaredDistance );

	// Normal points from triangle to sphere
	r3Vec3 normal;
	if ( distance * distance > 1000.0f * FLT_MIN )
	{
		normal = r3MulSV( 1.0f / distance, r3Sub( center, closest.point ) );
	}
	else
	{
		normal = r3Normalize( r3Cross( r3Sub( v2, v1 ), r3Sub( v3, v1 ) ) );
	}

	// contact point mid-way
	// p = 0.5 * (c + q) - 0.5 * r * n
	r3Vec3 contactPoint = r3MulSV( 0.5f, r3Add( r3Sub( center, r3MulSV( radius, normal ) ), closest.point ) );

	manifold->normal = normal;
	manifold->pointCount = 1;
	manifold->feature = closest.feature;
	manifold->squaredDistance = squaredDistance;

	r3LocalManifoldPoint* mp = manifold->points + 0;
	mp->point = contactPoint;
	mp->separation = distance - radius;
	mp->pair = r3FeaturePair_single;
}

static bool r3ClipSegmentToTriangleFace( r3ClipVertex segment[2], const r3Vec3* points, r3Plane plane )
{
	r3Vec3 vertex1 = points[2];
	for ( int i = 0; i < 3; ++i )
	{
		r3Vec3 vertex2 = points[i];
		r3Vec3 tangent = r3Normalize( r3Sub( vertex2, vertex1 ) );
		r3Vec3 binormal = r3Cross( tangent, plane.normal );

		r3Plane clipPlane = r3MakePlaneFromNormalAndPoint( binormal, vertex1 );

		int vertexCount = 0;
		r3ClipVertex p1 = segment[0];
		r3ClipVertex p2 = segment[1];

		float distance1 = r3PlaneSeparation( clipPlane, p1.position );
		float distance2 = r3PlaneSeparation( clipPlane, p2.position );

		// If the points are behind the plane
		if ( distance1 <= 0.0f )
		{
			segment[vertexCount++] = p1;
		}
		if ( distance2 <= 0.0f )
		{
			segment[vertexCount++] = p2;
		}

		// If the points are on different sides of the plane
		if ( ( distance1 > 0.0f ) != ( distance2 > 0.0f ) )
		{
			// Find intersection point of edge and plane
			float t = distance1 / ( distance1 - distance2 );
			segment[vertexCount].position = r3Lerp( p1.position, p2.position, t );
			segment[vertexCount].pair = distance1 > 0.0f ? p1.pair : p2.pair;
			vertexCount++;
		}

		if ( vertexCount != 2 )
		{
			return false;
		}

		vertex1 = vertex2;
	}

	return true;
}

static r3SeparatingAxis r3QueryTriangleFaceAndCapsule( r3Plane plane, const r3Capsule* capsule )
{
	float separation1 = r3PlaneSeparation( plane, capsule->center1 );
	float separation2 = r3PlaneSeparation( plane, capsule->center2 );

	if ( separation1 < separation2 )
	{
		return (r3SeparatingAxis){
			.normal = plane.normal,
			.separation = separation1,
			.indexA = 0,
			.indexB = 0,
		};
	}

	return (r3SeparatingAxis){
		.normal = plane.normal,
		.separation = separation2,
		.indexA = 0,
		.indexB = 1,
	};
}

static r3SeparatingAxis r3QueryTriangleAndCapsuleEdges( const r3Vec3* vertices, r3Plane plane, const r3Capsule* capsule )
{
	// Work in the local space of the capsule
	r3Vec3 p1 = capsule->center1;
	r3Vec3 p2 = capsule->center2;
	r3Vec3 capsuleEdge = r3Sub( p2, p1 );

	// Find axis of minimum penetration
	r3Vec3 maxNormal = r3Vec3_zero;
	float maxSeparation = -FLT_MAX;
	int maxIndex1 = R3_NULL_INDEX;
	int maxIndex2 = R3_NULL_INDEX;
	float squaredTolerance = 0.005f * 0.005f;

	int edgeIndex = 2;
	float a = r3Dot( capsuleEdge, plane.normal );
	r3Vec3 v1 = vertices[2];
	for ( int index = 0; index < 3; ++index )
	{
		r3Vec3 v2 = vertices[index];
		r3Vec3 triangleEdge = r3Sub( v2, v1 );
		r3Vec3 sideNormal = r3Normalize( r3Cross( triangleEdge, plane.normal ) );

		// Pretend the triangle edge embeds a zero area face with a side normal. This
		// provides a way to find an edge-edge normal that points outward from
		// the triangle.
		float b = r3Dot( capsuleEdge, sideNormal );

		// Is the capsule edge parallel to the triangle edge? If so, face contact can handle it.
		if ( a * a + b * b < squaredTolerance * r3LengthSquared( capsuleEdge ) )
		{
			v1 = v2;
			edgeIndex = index;
			continue;
		}

		// Similar to hull vs hull (r3QueryEdgeDirections)
		r3Vec3 axis;
		if ( a * b <= 0.0f )
		{
			float t = b / ( b - a );
			axis = r3Lerp( sideNormal, plane.normal, t );
		}
		else
		{
			float t = b / ( a + b );
			axis = r3Lerp( sideNormal, r3Neg( plane.normal ), t );
		}

		R3_VALIDATE( r3LengthSquared( axis ) > 1000.0f * FLT_MIN );
		axis = r3Normalize( axis );
		float separation = r3Dot( axis, r3Sub( p1, v1 ) );

		if ( separation > maxSeparation )
		{
			// Note: We don't exit early if we find a separating axis here since we want to
			// find the best one for caching and account for the convex radius later.
			maxNormal = axis;
			maxSeparation = separation;
			maxIndex1 = edgeIndex;
			maxIndex2 = 0;
		}

		v1 = v2;
		edgeIndex = index;
	}

	// Save result
	return (r3SeparatingAxis){
		.normal = maxNormal,
		.separation = maxSeparation,
		.indexA = maxIndex1,
		.indexB = maxIndex2,
	};
}

static void r3BuildTriangleAndCapsuleFaceContact( r3LocalManifold* manifold, const r3Vec3* triangle, r3Plane plane,
												  const r3Capsule* capsule )
{
	R3_ASSERT( manifold->pointCount == 0 );

	r3ClipVertex segment[2];
	segment[0].position = capsule->center1;
	segment[0].separation = 0.0f;
	segment[0].pair = r3MakeFeaturePair( r3_featureShapeA, 0, r3_featureShapeA, 0 );
	segment[1].position = capsule->center2;
	segment[1].separation = 0.0f;
	segment[1].pair = r3MakeFeaturePair( r3_featureShapeA, 1, r3_featureShapeA, 1 );

	bool havePoints = r3ClipSegmentToTriangleFace( segment, triangle, plane );
	if ( havePoints == false )
	{
		return;
	}

	float radius = capsule->radius;
	float distance1 = r3PlaneSeparation( plane, segment[0].position );
	float distance2 = r3PlaneSeparation( plane, segment[1].position );

	float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	if ( distance1 > speculativeDistance + radius && distance2 > speculativeDistance + radius )
	{
		return;
	}

	// Average points. Half-way between capsule bottom and triangle plane.
	r3Vec3 point1 = r3MulSub( segment[0].position, 0.5f * ( distance1 + capsule->radius ), plane.normal );
	r3Vec3 point2 = r3MulSub( segment[1].position, 0.5f * ( distance2 + capsule->radius ), plane.normal );

	manifold->normal = plane.normal;
	manifold->feature = r3_featureTriangleFace;
	manifold->pointCount = 2;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point1;
	pt->separation = distance1 - capsule->radius;
	pt->pair = segment[0].pair;

	pt = manifold->points + 1;
	pt->point = point2;
	pt->separation = distance2 - capsule->radius;
	pt->pair = segment[1].pair;
}

static void r3BuildTriangleAndCapsuleEdgeContact( r3LocalManifold* manifold, const r3Vec3* triangle, r3Plane plane,
												  const r3Capsule* capsule, r3SeparatingAxis query )
{
	R3_ASSERT( 0 <= query.indexA && query.indexA < 3 );

	r3Vec3 p1 = capsule->center1;
	r3Vec3 p2 = capsule->center2;
	r3Vec3 capsuleEdge = r3Sub( p2, p1 );

	const r3Vec3* vs = triangle;

	r3Vec3 v1 = vs[query.indexA];
	r3Vec3 v2 = vs[( query.indexA + 1 ) % 3];
	r3Vec3 triangleEdge = r3Sub( v2, v1 );

	r3Vec3 sideNormal = r3Normalize( r3Cross( triangleEdge, plane.normal ) );

	// Pretend the triangle edge embeds a zero area face with a side normal. This
	// provides a way to find an edge-edge normal that points outward from
	// the triangle.
	float a = r3Dot( capsuleEdge, plane.normal );
	float b = r3Dot( capsuleEdge, sideNormal );

	// Is the capsule edge parallel to the triangle edge? If so, face contact can handle it.
	float squaredTolerance = 0.005f * 0.005f;
	if ( a * a + b * b < squaredTolerance * r3LengthSquared( capsuleEdge ) )
	{
		return;
	}

	// Similar to hull vs hull (r3QueryEdgeDirections)
	r3Vec3 normal = query.normal;
	r3SegmentDistanceResult result = r3LineDistance( v1, triangleEdge, p1, capsuleEdge );

	if ( result.fraction1 < 0.0f || 1.0f < result.fraction1 || result.fraction2 < 0.0f || 1.0f < result.fraction2 )
	{
		// closest point beyond end points
		return;
	}

	r3Vec3 point = r3Lerp( result.point1, r3MulSub( result.point2, capsule->radius, normal ), 0.5f );
	float separation = r3Dot( normal, r3Sub( p1, v1 ) );

	manifold->normal = normal;
	manifold->pointCount = 1;

	r3TriangleFeature edgesFeatures[] = { r3_featureEdge1, r3_featureEdge2, r3_featureEdge3 };
	manifold->feature = edgesFeatures[query.indexA];

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = separation - capsule->radius;
	pt->pair = r3MakeFeaturePair( r3_featureShapeA, query.indexA, r3_featureShapeB, query.indexB );
}

void r3CollideTriangleAndCapsule( r3LocalManifold* manifold, int capacity, const r3Vec3* triangleA, const r3Capsule* capsuleB,
								  r3SimplexCache* cache )
{
	manifold->pointCount = 0;

	if ( capacity < 2 )
	{
		return;
	}

	r3Vec3 v1 = triangleA[0], v2 = triangleA[1], v3 = triangleA[2];
	r3Plane plane = r3MakePlaneFromPoints( v1, v2, v3 );
	r3Vec3 capsuleCenter = r3Lerp( capsuleB->center1, capsuleB->center2, 0.5f );

	float offset = r3PlaneSeparation( plane, capsuleCenter );
	if ( offset < 0.0f )
	{
		// Cull back side collision
		return;
	}

	r3DistanceInput distanceInput;
	distanceInput.proxyA = (r3ShapeProxy){ triangleA, 3, 0.0f };
	distanceInput.proxyB = (r3ShapeProxy){ &capsuleB->center1, 2, 0.0f };
	distanceInput.transform = r3Transform_identity;
	distanceInput.useRadii = false;

	r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, cache, NULL, 0 );
	float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	float radius = capsuleB->radius;
	if ( distanceOutput.distance > radius + speculativeDistance )
	{
		// Shapes are separated, persist the cache
		return;
	}

	if ( distanceOutput.distance > 100.0f * FLT_EPSILON )
	{
		// Shallow penetration
		r3Vec3 delta = r3Normalize( r3Sub( distanceOutput.pointB, distanceOutput.pointA ) );

		// Try to create two contact points if closest points difference is nearly parallel to face normal
		const float kTolerance = 0.2f;
		float cosAngle = r3AbsFloat( r3Dot( plane.normal, delta ) );
		if ( cosAngle > kTolerance )
		{
			// Clip capsule segment against side planes of reference face
			r3ClipVertex segment[2];
			segment[0].position = capsuleB->center1;
			segment[0].separation = 0.0f;
			segment[0].pair = r3MakeFeaturePair( r3_featureShapeA, 0, r3_featureShapeA, 0 );
			segment[1].position = capsuleB->center2;
			segment[1].separation = 0.0f;
			segment[1].pair = r3MakeFeaturePair( r3_featureShapeA, 1, r3_featureShapeA, 1 );

			bool havePoints = r3ClipSegmentToTriangleFace( segment, triangleA, plane );

			if ( havePoints == true )
			{
				float distance1 = r3PlaneSeparation( plane, segment[0].position );
				float distance2 = r3PlaneSeparation( plane, segment[1].position );

				r3Vec3 normal = plane.normal;
				r3Vec3 point1 = r3MulSub( segment[0].position, 0.5f * ( radius + distance1 ), normal );
				r3Vec3 point2 = r3MulSub( segment[1].position, 0.5f * ( radius + distance2 ), normal );

				// Normal points from triangle to capsule
				manifold->normal = normal;
				manifold->feature = r3_featureTriangleFace;
				manifold->pointCount = 2;

				r3LocalManifoldPoint* mp = manifold->points + 0;
				mp->point = point1;
				mp->separation = distance1 - radius;
				mp->pair = segment[0].pair;

				mp = manifold->points + 1;
				mp->point = point2;
				mp->separation = distance2 - radius;
				mp->pair = segment[1].pair;

				return;
			}
		}

		// Create contact from closest points.
		r3Vec3 point = r3Lerp( distanceOutput.pointA, r3MulSub( distanceOutput.pointB, radius, delta ), 0.5f );

		// Normal points from triangle to capsule.
		manifold->normal = delta;
		manifold->pointCount = 1;
		manifold->feature = r3GetTriangleFeature( cache );

		r3LocalManifoldPoint* mp = manifold->points + 0;
		mp->point = point;
		mp->separation = distanceOutput.distance - radius;
		mp->pair = r3FeaturePair_single;

		return;
	}

	// Deep penetration

	r3SeparatingAxis faceQuery = r3QueryTriangleFaceAndCapsule( plane, capsuleB );
	if ( faceQuery.separation > radius )
	{
		// Shapes are separated. Should be impossible for a reasonable capsule radius.
		return;
	}

	r3SeparatingAxis edgeQuery = r3QueryTriangleAndCapsuleEdges( triangleA, plane, capsuleB );
	if ( edgeQuery.separation > radius )
	{
		// Shapes are separated. Should be impossible for a reasonable capsule radius.
		return;
	}

	// Create face contact
	float faceSeparation = faceQuery.separation - radius;
	r3BuildTriangleAndCapsuleFaceContact( manifold, triangleA, plane, capsuleB );
	R3_VALIDATE( manifold->pointCount == 0 || manifold->pointCount == 2 );
	if ( manifold->pointCount == 2 )
	{
		// This becomes the clipped separation.
		faceSeparation = r3MinFloat( manifold->points[0].separation, manifold->points[1].separation );
	}

	if ( edgeQuery.indexA == R3_NULL_INDEX )
	{
		// No valid edge contact.
		return;
	}

	// Face contact can be empty if it does not realize the axis of minimum penetration.
	// Create edge contact if face contact fails or edge contact is significantly better!
	float linearSlop = R3_LINEAR_SLOP;
	float edgeSeparation = edgeQuery.separation - radius;
	if ( manifold->pointCount == 0 || edgeSeparation > faceSeparation + linearSlop )
	{
		// Edge contact
		r3BuildTriangleAndCapsuleEdgeContact( manifold, triangleA, plane, capsuleB, edgeQuery );
	}
}

static inline int r3GetTriangleSupport( r3Vec3* points, r3Vec3 direction )
{
	int index = 0;
	float distance = r3Dot( points[0], direction );

	float d = r3Dot( points[1], direction );
	if ( d > distance )
	{
		distance = d;
		index = 1;
	}

	d = r3Dot( points[2], direction );
	if ( d > distance )
	{
		return 2;
	}

	return index;
}

static r3SeparatingAxis r3QueryTriangleFace( const r3TriangleData* triangle, const r3HullData* hull )
{
	const r3Vec3* hullPoints = r3GetHullPoints( hull );
	r3Plane plane = triangle->plane;
	r3Vec3 normal = r3Neg( plane.normal );
	int vertexIndex = r3FindHullSupportVertex( hull, normal );
	r3Vec3 support = hullPoints[vertexIndex];
	float separation = r3PlaneSeparation( plane, support );

	return (r3SeparatingAxis){
		.normal = plane.normal,
		.separation = separation,
		.indexA = 0,
		.indexB = vertexIndex,
		.type = r3_faceAxisA,
	};
}

static r3SeparatingAxis r3QueryHullFace( const r3TriangleData* triangle, const r3HullData* hull )
{
	const r3Plane* hullPlanes = r3GetHullPlanes( hull );
	int faceCount = hull->faceCount;

	r3Vec3 trianglePoints[] = { triangle->v1, triangle->v2, triangle->v3 };

	r3Vec3 maxNormal = r3Vec3_zero;
	float maxFaceSeparation = -INFINITY;
	int maxFaceIndex = R3_NULL_INDEX;
	int maxVertexIndex = R3_NULL_INDEX;

	for ( int faceIndex = 0; faceIndex < faceCount; ++faceIndex )
	{
		r3Plane plane = hullPlanes[faceIndex];

		int vertexIndex = r3GetTriangleSupport( trianglePoints, r3Neg( plane.normal ) );
		r3Vec3 support = trianglePoints[vertexIndex];
		float separation = r3PlaneSeparation( plane, support );
		if ( separation > maxFaceSeparation )
		{
			maxNormal = plane.normal;
			maxFaceSeparation = separation;
			maxFaceIndex = faceIndex;
			maxVertexIndex = vertexIndex;
		}
	}

	// Normal points from triangle to hull
	return (r3SeparatingAxis){
		.normal = r3Neg( maxNormal ),
		.separation = maxFaceSeparation,
		.indexA = maxVertexIndex,
		.indexB = maxFaceIndex,
		.type = r3_faceAxisB,
	};
}

// A: hull, B: triangle
static r3SeparatingAxis r3QueryTriangleAndHullEdges( const r3TriangleData* triangle, const r3HullData* hull )
{
	r3SeparatingAxis result = {
		.normal = r3Vec3_zero,
		.separation = -INFINITY,
		.indexA = R3_NULL_INDEX,
		.indexB = R3_NULL_INDEX,
		.type = r3_edgePairAxis,
	};

	r3Vec3 trianglePoints[] = { triangle->v1, triangle->v2, triangle->v3 };
	r3Vec3 triangleEdges[] = { triangle->e1, triangle->e2, triangle->e3 };
	// int edgeFlags[] = { r3_concaveEdge1, r3_concaveEdge1, r3_concaveEdge3 };

#if R3_FORCE_GHOST_COLLISIONS
	int triangleFlags = 0xFF;
#else
	int triangleFlags = triangle->flags;
#endif
	(void)triangleFlags;

	r3Vec3 triNormal = triangle->plane.normal;

	const r3HullHalfEdge* hullEdges = r3GetHullEdges( hull );
	const r3Vec3* hullPoints = r3GetHullPoints( hull );
	const r3Plane* hullPlanes = r3GetHullPlanes( hull );
	int edgeCount = hull->edgeCount;
	float squaredTolerance = 0.005f * 0.005f;

	for ( int i = 0; i < edgeCount; i += 2 )
	{
		const r3HullHalfEdge* edge = hullEdges + i;
		const r3HullHalfEdge* twin = hullEdges + i + 1;
		R3_ASSERT( edge->twin == i + 1 && twin->twin == i );

		r3Vec3 hullPoint = hullPoints[edge->origin];
		r3Vec3 hullEdge = r3Sub( hullPoints[twin->origin], hullPoint );

		r3Vec3 hullNormal1 = hullPlanes[edge->face].normal;
		r3Vec3 hullNormal2 = hullPlanes[twin->face].normal;

		for ( int j = 0; j < 3; ++j )
		{
			r3Vec3 triEdge = triangleEdges[j];

			float cab = r3Dot( hullNormal1, triEdge );
			float dab = r3Dot( hullNormal2, triEdge );
			float bcd = r3Dot( triNormal, hullEdge );
			if ( cab * dab >= 0.0f || cab * bcd <= 0.0f )
			{
				continue;
			}

			// Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
			if ( r3MaxFloat( cab * cab, dab * dab ) < squaredTolerance * r3LengthSquared( triEdge ) )
			{
				continue;
			}

			// Similar to hull vs hull (r3QueryEdgeDirections)
			// dot(hullNormal1 + t * (hullNormal2 - hullNormal1), triEdge) = 0
			// Normal points out of hull by construction.
			float t = cab / ( cab - dab );
			r3Vec3 axis = r3Lerp( hullNormal1, hullNormal2, t );
			R3_VALIDATE( r3LengthSquared( axis ) > 1000.0f * FLT_MIN );
			axis = r3Normalize( axis );
			float separation = r3Dot( axis, r3Sub( trianglePoints[j], hullPoint ) );

			// if ( separation > result.separation && ( edgeFlags[j] & triangleFlags ) == 0 )
			if ( separation > result.separation )
			{
				// Note: We don't exit early if we find a separating axis here since we want to
				// find the best one for caching.
				// Flip normal to point from triangle to hull.
				result.normal = r3Neg( axis );
				result.separation = separation;
				result.indexA = j;
				result.indexB = i;
			}
		}
	}

	return result;
}

static float r3CollideHullFace( r3LocalManifold* manifold, int pointCapacity, const r3TriangleData* triangle,
								const r3HullData* hull, r3SeparatingAxis query, r3SATCache* cache, bool enableSpeculative )
{
	R3_VALIDATE( query.type == r3_faceAxisB );
	R3_VALIDATE( 0 <= query.indexA && query.indexA < 3 );
	R3_VALIDATE( 0 <= query.indexB && query.indexB < hull->faceCount );

	manifold->pointCount = 0;

	const r3HullFace* hullFaces = r3GetHullFaces( hull );
	const r3HullHalfEdge* hullEdges = r3GetHullEdges( hull );
	const r3Plane* hullPlanes = r3GetHullPlanes( hull );
	const r3Vec3* hullPoints = r3GetHullPoints( hull );

	// Reference hull face
	r3Plane refPlane = hullPlanes[query.indexB];

	// Build clip polygon from triangle face (the incident face)
	r3ClipVertex buffer1[R3_MAX_CLIP_POINTS], buffer2[R3_MAX_CLIP_POINTS];

	r3Vec3 v1 = triangle->v1;
	r3Vec3 v2 = triangle->v2;
	r3Vec3 v3 = triangle->v3;
	buffer1[0].position = v1;
	buffer1[0].separation = r3PlaneSeparation( refPlane, v1 );
	buffer1[0].pair = r3MakeFeaturePair( r3_featureShapeB, 2, r3_featureShapeB, 0 );
	buffer1[1].position = v2;
	buffer1[1].separation = r3PlaneSeparation( refPlane, v2 );
	buffer1[1].pair = r3MakeFeaturePair( r3_featureShapeB, 0, r3_featureShapeB, 1 );
	buffer1[2].position = v3;
	buffer1[2].separation = r3PlaneSeparation( refPlane, v3 );
	buffer1[2].pair = r3MakeFeaturePair( r3_featureShapeB, 1, r3_featureShapeB, 2 );
	int pointCount = 3;

	// Clip triangle face against side planes of reference face
	r3ClipVertex* input = buffer1;
	r3ClipVertex* output = buffer2;

	const r3HullFace* face = hullFaces + query.indexB;
	int edgeIndex = face->edge;

	do
	{
		const r3HullHalfEdge* edge = hullEdges + edgeIndex;
		int nextEdgeIndex = edge->next;
		const r3HullHalfEdge* next = hullEdges + nextEdgeIndex;
		r3Vec3 vertex1 = hullPoints[edge->origin];
		r3Vec3 vertex2 = hullPoints[next->origin];
		r3Vec3 tangent = r3Normalize( r3Sub( vertex2, vertex1 ) );
		r3Vec3 binormal = r3Cross( tangent, refPlane.normal );

		r3Plane clipPlane = r3MakePlaneFromNormalAndPoint( binormal, vertex1 );

		pointCount = r3ClipPolygon( output, input, pointCount, clipPlane, edgeIndex, refPlane );
		R3_ASSERT( pointCount <= R3_MAX_CLIP_POINTS );

		if ( pointCount < 3 )
		{
			// Using a stale cache
			*cache = (r3SATCache){ 0 };
			return query.separation;
		}

		// Swap buffers, output becomes input for the next clipping plane
		R3_SWAP( output, input );
		edgeIndex = nextEdgeIndex;
	}
	while ( edgeIndex != face->edge );

	pointCount = r3MinInt( pointCount, pointCapacity );
	float minSeparation = FLT_MAX;
	int finalPointCount = 0;

	for ( int i = 0; i < pointCount; ++i )
	{
		r3ClipVertex* clipPoint = input + i;
		minSeparation = r3MinFloat( minSeparation, clipPoint->separation );

		if ( enableSpeculative == false && clipPoint->separation > 0.0f )
		{
			continue;
		}

		// Move point onto hull face improved culling
		r3Vec3 point = r3MulSub( clipPoint->position, clipPoint->separation, refPlane.normal );

		r3LocalManifoldPoint* pt = manifold->points + finalPointCount;
		pt->point = point;
		pt->separation = clipPoint->separation;
		pt->pair = r3FlipPair( clipPoint->pair );

		finalPointCount += 1;
	}

	float speculativeDistance = enableSpeculative ? R3_SPECULATIVE_DISTANCE : 0.0f;
	if ( minSeparation > speculativeDistance )
	{
		// This can occur with a stale SAT cache
		manifold->pointCount = 0;
		*cache = (r3SATCache){ 0 };
		return minSeparation;
	}

	manifold->pointCount = finalPointCount;
	manifold->normal = r3Neg( refPlane.normal );
	manifold->feature = r3_featureHullFace;

	// Save cache
	cache->separation = minSeparation;
	cache->type = r3_faceAxisB;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;
	return minSeparation;
}

static float r3CollideTriangleFace( r3LocalManifold* manifold, int pointCapacity, const r3TriangleData* triangle,
									const r3HullData* hull, r3SeparatingAxis query, r3SATCache* cache, bool enableSpeculative )
{
	R3_VALIDATE( query.type == r3_faceAxisA );
	R3_VALIDATE( query.indexA == 0 );
	R3_VALIDATE( 0 <= query.indexB && query.indexB < hull->vertexCount );
	R3_VALIDATE( manifold->pointCount == 0 );

	const r3HullFace* hullFaces = r3GetHullFaces( hull );
	const r3HullHalfEdge* hullEdges = r3GetHullEdges( hull );
	const r3Vec3* hullPoints = r3GetHullPoints( hull );

	// Find incident face
	r3Plane refPlane = triangle->plane;

	int incFace = r3FindIncidentFace( hull, refPlane.normal, query.indexB );

	// Build clip polygon from incident face
	r3ClipVertex buffer1[2 * R3_MAX_CLIP_POINTS], buffer2[2 * R3_MAX_CLIP_POINTS];
	int pointCount = 0;
	const r3HullFace* face = hullFaces + incFace;
	int hullEdgeIndex = face->edge;

	do
	{
		const r3HullHalfEdge* edge = hullEdges + hullEdgeIndex;

		int nextEdgeIndex = edge->next;
		const r3HullHalfEdge* next = hullEdges + nextEdgeIndex;

		r3Vec3 hullPoint = hullPoints[next->origin];
		buffer1[pointCount].position = hullPoint;
		buffer1[pointCount].separation = r3PlaneSeparation( refPlane, hullPoint );
		buffer1[pointCount].pair = r3MakeFeaturePair( r3_featureShapeB, hullEdgeIndex, r3_featureShapeB, nextEdgeIndex );

		pointCount += 1;
		hullEdgeIndex = nextEdgeIndex;
	}
	while ( hullEdgeIndex != face->edge && pointCount < 2 * R3_MAX_CLIP_POINTS );

	R3_ASSERT( pointCount >= 3 );

	// Clip incident face against side planes of reference face (triangle)
	r3ClipVertex* input = buffer1;
	r3ClipVertex* output = buffer2;

	r3Vec3 trianglePoints[] = { triangle->v1, triangle->v2, triangle->v3 };
	r3Vec3 triangleEdges[] = { triangle->e1, triangle->e2, triangle->e3 };

	for ( int i = 0; i < 3 && pointCount > 0; ++i )
	{
		r3Vec3 sideNormal = r3Cross( triangleEdges[i], refPlane.normal );
		sideNormal = r3Normalize( sideNormal );

		r3Plane clipPlane = r3MakePlaneFromNormalAndPoint( sideNormal, trianglePoints[i] );

		pointCount = r3ClipPolygon( output, input, pointCount, clipPlane, i, refPlane );
		R3_ASSERT( pointCount <= 2 * R3_MAX_CLIP_POINTS );

		R3_SWAP( output, input );
	}

	if ( pointCount == 0 )
	{
		// Triangle face clipped away. Invalidate cache.
		*cache = (r3SATCache){ 0 };
		return FLT_MAX;
	}

	pointCount = r3MinInt( pointCount, pointCapacity );

	float minSeparation = FLT_MAX;

	int finalPointCount = 0;
	for ( int i = 0; i < pointCount; ++i )
	{
		r3ClipVertex* clipPoint = input + i;
		minSeparation = r3MinFloat( minSeparation, clipPoint->separation );

		if ( enableSpeculative == false && clipPoint->separation > 0.0f )
		{
			continue;
		}

		// Move point onto triangle surface for improved culling
		// r3Vec3 point = r3MulSub( clipPoint->position, clipPoint->separation, refPlane.normal );
		r3Vec3 point = clipPoint->position;

		r3LocalManifoldPoint* pt = manifold->points + finalPointCount;
		pt->point = point;
		pt->separation = clipPoint->separation;
		pt->pair = clipPoint->pair;

		finalPointCount += 1;
	}

	float speculativeDistance = enableSpeculative ? R3_SPECULATIVE_DISTANCE : 0.0f;
	if ( minSeparation >= speculativeDistance )
	{
		// This can happens if the objects move a part while re-using a cached axis
		*cache = (r3SATCache){ 0 };
		return minSeparation;
	}

	manifold->pointCount = finalPointCount;
	manifold->normal = refPlane.normal;
	manifold->feature = r3_featureTriangleFace;

	// Save cache
	cache->separation = minSeparation;
	cache->type = r3_faceAxisA;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;
	return minSeparation;
}

static void r3CollideTriangleAndHullEdges( r3LocalManifold* manifold, int capacity, r3Vec3 trianglePoint, r3Vec3 triangleEdge,
										   const r3HullData* hull, r3SeparatingAxis query, r3SATCache* cache )
{
	R3_VALIDATE( query.type == r3_edgePairAxis );
	R3_VALIDATE( 0 <= query.indexA && query.indexA < 3 );
	R3_VALIDATE( 0 <= query.indexB && query.indexB < hull->edgeCount );
	R3_VALIDATE( query.separation <= 2.0f * R3_SPECULATIVE_DISTANCE );

	r3Vec3 pA = trianglePoint;
	r3Vec3 eA = triangleEdge;

	const r3HullHalfEdge* edgesB = r3GetHullEdges( hull );
	const r3Vec3* pointsB = r3GetHullPoints( hull );
	const r3HullHalfEdge* edgeB = edgesB + query.indexB;
	const r3HullHalfEdge* twinB = edgesB + edgeB->twin;
	r3Vec3 pB = pointsB[edgeB->origin];
	r3Vec3 qB = pointsB[twinB->origin];
	r3Vec3 eB = r3Sub( qB, pB );

	// Get the closest points between the infinite edge lines
	r3SegmentDistanceResult result = r3LineDistance( pA, eA, pB, eB );

	// Is one of the closest points outside of the associated edge segment?
	if ( capacity == 0 || result.fraction1 < 0.0f || 1.0f < result.fraction1 || result.fraction2 < 0.0f ||
		 1.0f < result.fraction2 )
	{
		// Invalid edge pair, no points generated
		R3_ASSERT( manifold->pointCount == 0 );
		*cache = (r3SATCache){ 0 };
		return;
	}

	float separation = r3Dot( query.normal, r3Sub( pB, pA ) );
	r3Vec3 point = r3MulSV( 0.5f, r3Add( result.point1, result.point2 ) );

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = separation;
	pt->pair = r3MakeFeaturePair( r3_featureShapeA, query.indexA, r3_featureShapeB, query.indexB );

	// Save cache
	cache->separation = separation;
	cache->type = r3_edgePairAxis;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;

	manifold->normal = query.normal;
	manifold->pointCount = 1;

	r3TriangleFeature edgesFeatures[] = { r3_featureEdge1, r3_featureEdge2, r3_featureEdge3 };
	manifold->feature = edgesFeatures[query.indexA];
}

r3AtomicInt r3_triangleConvexCalls;
r3AtomicInt r3_triangleCacheHits;

// Triangle is in the local space of the hull for efficiency.
void r3CollideTriangleAndHull( r3LocalManifold* manifold, int capacity, r3Vec3 v1, r3Vec3 v2, r3Vec3 v3, int triangleFlags,
							   const r3HullData* hullB, r3SATCache* cache, bool enableSpeculative )
{
	manifold->pointCount = 0;
	manifold->feature = r3_featureNone;

	if ( capacity < 4 )
	{
		return;
	}

	r3Plane trianglePlane = r3MakePlaneFromPoints( v1, v2, v3 );
	float linearSlop = R3_LINEAR_SLOP;

	float offset = r3PlaneSeparation( trianglePlane, hullB->center );
	if ( cache->type == r3_backsideAxis )
	{
		// Use hysteresis to avoid jitter on wavy meshes
		if ( r3AbsFloat( cache->separation - offset ) < linearSlop )
		{
			return;
		}

		cache->type = r3_invalidAxis;
	}

	if ( offset < -linearSlop )
	{
		// Cull back side collision. Cache offset to add hysteresis.
		cache->type = r3_backsideAxis;
		cache->separation = offset;
		return;
	}

	r3Vec3 trianglePoints[] = { v1, v2, v3 };
	r3Vec3 triangleEdges[] = { r3Sub( v2, v1 ), r3Sub( v3, v2 ), r3Sub( v1, v3 ) };

	r3TriangleData triangle = {
		.v1 = v1,
		.v2 = v2,
		.v3 = v3,
		.e1 = triangleEdges[0],
		.e2 = triangleEdges[1],
		.e3 = triangleEdges[2],
		.plane = trianglePlane,
		.flags = triangleFlags,
	};

	const r3HullHalfEdge* edges = r3GetHullEdges( hullB );
	const r3Plane* hullPlanes = r3GetHullPlanes( hullB );
	const r3Vec3* hullPoints = r3GetHullPoints( hullB );

	float speculativeDistance = enableSpeculative ? R3_SPECULATIVE_DISTANCE : 0.0f;
	cache->hit = 1;

	// Attempt to use the cache to speed up collision
	switch ( cache->type )
	{
		case r3_faceAxisA:
		{
			R3_ASSERT( cache->indexA == 0 );

			int vertexIndex = r3FindHullSupportVertex( hullB, r3Neg( trianglePlane.normal ) );
			r3Vec3 support = hullPoints[vertexIndex];
			float separation = r3PlaneSeparation( trianglePlane, support );
			if ( separation > speculativeDistance )
			{
				// Cache hit, shapes are separated
				return;
			}

			r3SeparatingAxis faceQuery;
			faceQuery.normal = trianglePlane.normal;
			faceQuery.separation = separation;
			faceQuery.indexA = cache->indexA;
			faceQuery.indexB = vertexIndex;
			faceQuery.type = r3_faceAxisA;

			// Read cache but don't modify it
			r3SATCache localCache = *cache;
			float clippedSeparation =
				r3CollideTriangleFace( manifold, capacity, &triangle, hullB, faceQuery, &localCache, enableSpeculative );

			if ( manifold->pointCount > 0 && r3AbsFloat( cache->separation - clippedSeparation ) < linearSlop )
			{
				// Cache hit, contact points generated
				return;
			}

			// Invalidate cache and fall through
			manifold->pointCount = 0;
			*cache = (r3SATCache){ 0 };
		}
		break;

		case r3_faceAxisB:
		{
			R3_ASSERT( cache->indexB < hullB->faceCount );

			r3Plane plane = hullPlanes[cache->indexB];

			// Get triangle support point
			int vertexIndex = 0;
			float distance = -r3Dot( v1, plane.normal );
			for ( int i = 1; i < 3; ++i )
			{
				float d = -r3Dot( trianglePoints[i], plane.normal );
				if ( d > distance )
				{
					distance = d;
					vertexIndex = i;
				}
			}

			r3Vec3 support = trianglePoints[vertexIndex];

			// Separation of triangle support point with hull plane
			float separation = r3PlaneSeparation( plane, support );
			if ( separation > speculativeDistance )
			{
				// Cache hit, shapes are separated
				return;
			}

			// Deep overlap may lead to an invalid cache
			// todo confirm
			bool isDeep = separation < -2.0f * linearSlop;

			// Don't persist deep cache or allow separation to change too much
			if ( isDeep == false )
			{
				//  Try to rebuild contact from last features
				r3SeparatingAxis faceQuery;
				faceQuery.normal = r3Neg( plane.normal );
				faceQuery.separation = separation;
				faceQuery.indexA = vertexIndex;
				faceQuery.indexB = cache->indexB;
				faceQuery.type = r3_faceAxisB;

				// Read cache but don't modify it
				r3SATCache localCache = *cache;
				float clippedSeparation =
					r3CollideHullFace( manifold, capacity, &triangle, hullB, faceQuery, &localCache, enableSpeculative );

				// Cache reuse is only successful if it creates contact points and the clipped separation didn't change much.
				if ( manifold->pointCount > 0 && r3AbsFloat( cache->separation - clippedSeparation ) < linearSlop )
				{
					// Cache hit, contact points generated
					return;
				}
			}

			// Invalidate cache and fall through
			manifold->pointCount = 0;
			*cache = (r3SATCache){ 0 };
		}
		break;

		case r3_edgePairAxis:
		{
			R3_ASSERT( cache->indexA < 3 );
			int indexA = cache->indexA;

			r3Vec3 triPoint = trianglePoints[indexA];
			r3Vec3 triEdge = triangleEdges[indexA];

			R3_ASSERT( cache->indexB < hullB->edgeCount - 1 );
			int indexB = cache->indexB;

			const r3HullHalfEdge* edge2 = edges + indexB;
			const r3HullHalfEdge* twin2 = edges + indexB + 1;
			R3_ASSERT( edge2->twin == indexB + 1 && twin2->twin == indexB );

			r3Vec3 hullPoint = hullPoints[edge2->origin];
			r3Vec3 hullEdge = r3Sub( hullPoints[twin2->origin], hullPoint );
			r3Vec3 hullNormal1 = hullPlanes[edge2->face].normal;
			r3Vec3 hullNormal2 = hullPlanes[twin2->face].normal;

			// Confirm the edge pair is still a Minkowski face.
			// See "Collision Detection of Convex Polyhedra Based on Duality Transformation"
			// Simplified for triangle versus hull.
			float cab = r3Dot( hullNormal1, triEdge );
			float dab = r3Dot( hullNormal2, triEdge );
			float bcd = r3Dot( trianglePlane.normal, hullEdge );

			if ( cab * dab < 0.0f && cab * bcd > 0.0f )
			{
				float squaredTolerance = 0.005f * 0.005f;

				// Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
				if ( r3MaxFloat( cab * cab, dab * dab ) >= squaredTolerance * r3LengthSquared( triEdge ) )
				{
					// Similar to hull vs hull (r3QueryEdgeDirections)
					// dot(hullNormal1 + t * (hullNormal2 - hullNormal1), triEdge) = 0
					// Normal points out of hull by construction.
					float t = cab / ( cab - dab );
					r3Vec3 axis = r3Lerp( hullNormal1, hullNormal2, t );
					R3_VALIDATE( r3LengthSquared( axis ) > 1000.0f * FLT_MIN );
					axis = r3Normalize( axis );
					float separation = r3Dot( axis, r3Sub( triPoint, hullPoint ) );
					if ( separation > speculativeDistance )
					{
						// Cache hit, shapes are separated
						return;
					}

					if ( r3AbsFloat( cache->separation - separation ) < linearSlop )
					{
						// Try to rebuild contact from last features
						// Flip normal to point from triangle to hull
						r3SeparatingAxis edgeQuery;
						edgeQuery.normal = r3Neg( axis );
						edgeQuery.indexA = indexA;
						edgeQuery.indexB = indexB;
						edgeQuery.separation = separation;
						edgeQuery.type = r3_edgePairAxis;

						// Read cache but don't modify it
						r3SATCache localCache = *cache;
						r3CollideTriangleAndHullEdges( manifold, capacity, triPoint, triEdge, hullB, edgeQuery, &localCache );

						if ( manifold->pointCount > 0 )
						{
							// Cache hit, contact point generated
							return;
						}
					}
				}
			}

			// Invalidate cache and fall through
			*cache = (r3SATCache){ 0 };
		}
		break;

			// This case is for testing
		case r3_manualFaceAxisA:
		{
			r3SeparatingAxis query = r3QueryTriangleFace( &triangle, hullB );
			r3CollideTriangleFace( manifold, capacity, &triangle, hullB, query, cache, enableSpeculative );
			return;
		}

			// This case is for testing
		case r3_manualFaceAxisB:
		{
			r3SeparatingAxis query = r3QueryHullFace( &triangle, hullB );
			r3CollideHullFace( manifold, capacity, &triangle, hullB, query, cache, enableSpeculative );
			return;
		}

			// This case is for testing
		case r3_manualEdgePairAxis:
		{
			r3SeparatingAxis query = r3QueryTriangleAndHullEdges( &triangle, hullB );
			if ( query.indexA != R3_NULL_INDEX )
			{
				r3Vec3 trianglePoint = trianglePoints[query.indexA];
				r3Vec3 triangleEdge = triangleEdges[query.indexA];
				r3CollideTriangleAndHullEdges( manifold, capacity, trianglePoint, triangleEdge, hullB, query, cache );
			}
			return;
		}

		default:
			R3_ASSERT( cache->type == r3_invalidAxis );
			break;
	}

	// Cache miss
	cache->hit = 0;

	// Find axis of minimum penetration
	r3SeparatingAxis faceQueryA = r3QueryTriangleFace( &triangle, hullB );
	if ( faceQueryA.separation > speculativeDistance )
	{
		// Separating axis found
		cache->separation = faceQueryA.separation;
		cache->type = r3_faceAxisA;
		cache->indexA = (uint8_t)faceQueryA.indexA;
		cache->indexB = (uint8_t)faceQueryA.indexB;
		return;
	}

	r3SeparatingAxis faceQueryB = r3QueryHullFace( &triangle, hullB );
	if ( faceQueryB.separation > speculativeDistance )
	{
		// Separating axis found
		cache->separation = faceQueryB.separation;
		cache->type = r3_faceAxisB;
		cache->indexA = (uint8_t)faceQueryB.indexA;
		cache->indexB = (uint8_t)faceQueryB.indexB;
		return;
	}

	r3SeparatingAxis edgeQuery = r3QueryTriangleAndHullEdges( &triangle, hullB );
	if ( edgeQuery.separation > speculativeDistance )
	{
		// Separating axis found
		cache->separation = edgeQuery.separation;
		cache->type = r3_edgePairAxis;
		cache->indexA = (uint8_t)edgeQuery.indexA;
		cache->indexB = (uint8_t)edgeQuery.indexB;
		return;
	}

	float clipSeparation;

	// Don't admit a hull face significantly opposed to the triangle face.
	// Need a tolerance to avoid ghost collisions.
	bool pushingDown = r3Dot( faceQueryB.normal, trianglePlane.normal ) < -0.25f;
	if ( faceQueryB.separation >= faceQueryA.separation && pushingDown == false )
	{
		clipSeparation = r3CollideHullFace( manifold, capacity, &triangle, hullB, faceQueryB, cache, enableSpeculative );
	}
	else
	{
		clipSeparation = r3CollideTriangleFace( manifold, capacity, &triangle, hullB, faceQueryA, cache, enableSpeculative );
	}

	// Does an edge axis exist?
	if ( edgeQuery.indexA != R3_NULL_INDEX )
	{
		// When axes are aligned the edge separation can be garbage.
		// If a face axis has positive separation there may be no points.
		float maxFaceSeparation = r3MaxFloat( faceQueryA.separation, faceQueryB.separation );

		if ( ( manifold->pointCount == 0 && edgeQuery.separation > maxFaceSeparation ) ||
			 ( manifold->pointCount == 1 && edgeQuery.separation > clipSeparation + linearSlop ) )
		{
			R3_ASSERT( 0 <= edgeQuery.indexA && edgeQuery.indexA < 3 );
			r3Vec3 trianglePoint = trianglePoints[edgeQuery.indexA];
			r3Vec3 triangleEdge = triangleEdges[edgeQuery.indexA];
			manifold->pointCount = 0;
			r3CollideTriangleAndHullEdges( manifold, capacity, trianglePoint, triangleEdge, hullB, edgeQuery, cache );
		}
	}

	// Using the speculative distance means that sometimes there are no valid contact points from SAT.
	// In this fall back to GJK. This is important to prevent tunneling in rare cases.
	if ( manifold->pointCount == 0 )
	{
		r3Vec3 triangleB[] = { v1, v2, v3 };
		r3DistanceInput input = { 0 };
		input.proxyA = (r3ShapeProxy){
			.points = triangleB,
			.count = 3,
			.radius = 0.0f,
		};
		input.proxyB = (r3ShapeProxy){ .points = hullPoints, .count = hullB->vertexCount, .radius = 0.0f };
		input.transform = r3Transform_identity;
		input.useRadii = false;

		r3SimplexCache simplexCache = { 0 };
		r3DistanceOutput output = r3ShapeDistance( &input, &simplexCache, NULL, 0 );

		if ( output.distance > 0.0f )
		{
			R3_ASSERT( 0 < simplexCache.count && simplexCache.count <= 3 );

			manifold->pointCount = 1;
			manifold->feature = r3GetTriangleFeature( &simplexCache );
			manifold->normal = output.normal;
			manifold->points[0].point = output.pointB;
			manifold->points[0].separation = output.distance;

			// This feature pair not accurate but maybe it doesn't matter
			manifold->points[0].pair = r3FeaturePair_single;
		}

		// No way to cache this scenario
		*cache = (r3SATCache){ 0 };
	}
}
