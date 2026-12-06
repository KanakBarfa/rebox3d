// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "manifold.h"

#include "algorithm.h"
#include "shape.h"
#include "simd.h"

#include "rebox3d/base.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

#include <float.h>
#include <stdbool.h>
#include <stddef.h>

static int r3ClipSegment( r3ClipVertex segment[2], r3Plane plane )
{
	int vertexCount = 0;
	r3ClipVertex vertex1 = segment[0];
	r3ClipVertex vertex2 = segment[1];

	float distance1 = r3PlaneSeparation( plane, vertex1.position );
	float distance2 = r3PlaneSeparation( plane, vertex2.position );

	// If the points are behind the plane
	if ( distance1 <= 0.0f )
	{
		segment[vertexCount++] = vertex1;
	}
	if ( distance2 <= 0.0f )
	{
		segment[vertexCount++] = vertex2;
	}

	// If the points are on different sides of the plane
	if ( distance1 * distance2 < 0.0f )
	{
		// Find intersection point of edge and plane
		float t = distance1 / ( distance1 - distance2 );
		segment[vertexCount].position = r3Add( r3MulSV( 1.0f - t, vertex1.position ), r3MulSV( t, vertex2.position ) );
		segment[vertexCount].pair = distance1 > 0.0f ? vertex1.pair : vertex2.pair;
		vertexCount++;
	}

	return vertexCount;
}

static int r3ClipSegmentToHullFace( r3ClipVertex segment[2], const r3HullData* hull, int refFace )
{
	const r3HullFace* faces = r3GetHullFaces( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Vec3* points = r3GetHullPoints( hull );

	r3Plane refPlane = planes[refFace];

	const r3HullFace* face = faces + refFace;

	int edgeIndex = face->edge;

	do
	{
		const r3HullHalfEdge* edge = edges + edgeIndex;
		int nextEdgeIndex = edge->next;
		const r3HullHalfEdge* next = edges + nextEdgeIndex;

		r3Vec3 vertex1 = points[edge->origin];
		r3Vec3 vertex2 = points[next->origin];
		r3Vec3 tangent = r3Normalize( r3Sub( vertex2, vertex1 ) );
		r3Vec3 binormal = r3Cross( tangent, refPlane.normal );

		int pointCount = r3ClipSegment( segment, r3MakePlaneFromNormalAndPoint( binormal, vertex1 ) );
		if ( pointCount < 2 )
		{
			return 0;
		}

		edgeIndex = nextEdgeIndex;
	}
	while ( edgeIndex != face->edge );

	return 2;
}

static r3SeparatingAxis r3QueryFaceDirectionHullAndCapsule( const r3HullData* hull, const r3Capsule* capsule,
															r3Transform capsuleTransform )
{
	int maxFaceIndex = -1;
	int maxVertexIndex = -1;
	float maxFaceSeparation = -FLT_MAX;
	const r3Plane* planes = r3GetHullPlanes( hull );

	r3Vec3 capsulePoints[2] = {
		r3TransformPoint( capsuleTransform, capsule->center1 ),
		r3TransformPoint( capsuleTransform, capsule->center2 ),
	};

	for ( int faceIndex = 0; faceIndex < hull->faceCount; ++faceIndex )
	{
		r3Plane plane = planes[faceIndex];

		int vertexIndex = r3GetPointSupport( capsulePoints, 2, r3Neg( plane.normal ) );
		r3Vec3 support = capsulePoints[vertexIndex];
		float separation = r3PlaneSeparation( plane, support );
		if ( separation > maxFaceSeparation )
		{
			maxVertexIndex = vertexIndex;
			maxFaceIndex = faceIndex;
			maxFaceSeparation = separation;
		}
	}

	return (r3SeparatingAxis){
		.normal = planes[maxFaceIndex].normal,
		.separation = maxFaceSeparation,
		.indexA = (uint8_t)maxFaceIndex,
		.indexB = (uint8_t)maxVertexIndex,
	};
}

static r3SeparatingAxis r3QueryEdgeDirectionHullAndCapsule( const r3HullData* hull, const r3Capsule* capsule,
															r3Transform capsuleTransform )
{
	// Find axis of minimum penetration
	r3Vec3 maxNormal = r3Vec3_zero;
	float maxSeparation = -FLT_MAX;
	int maxIndexA = R3_NULL_INDEX;
	int maxIndexB = R3_NULL_INDEX;

	// We perform all computations in local space of the hull
	r3Vec3 pA = r3TransformPoint( capsuleTransform, capsule->center1 );
	r3Vec3 qA = r3TransformPoint( capsuleTransform, capsule->center2 );
	r3Vec3 eA = r3Sub( qA, pA );

	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Vec3* points = r3GetHullPoints( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );
	float squaredTolerance = R3_PARALLEL_EDGE_TOL * R3_PARALLEL_EDGE_TOL;

	for ( int index = 0; index < hull->edgeCount; index += 2 )
	{
		const r3HullHalfEdge* edge = edges + index;
		const r3HullHalfEdge* twin = edges + index + 1;
		R3_ASSERT( edge->twin == index + 1 && twin->twin == index );

		r3Vec3 qB = points[twin->origin];
		r3Vec3 uB = planes[edge->face].normal;
		r3Vec3 vB = planes[twin->face].normal;

		// An isolated edge (e.g. like in a capsule) defines a circle through the
		// origin on the Gauss map. So testing for overlap between this circle and
		// the arc AB simplifies to a plane test.
		float cba = r3Dot( uB, eA );
		float dba = r3Dot( vB, eA );

		if ( cba * dba < 0.0f )
		{
			// Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
			if ( r3MaxFloat( cba * cba, dba * dba ) < squaredTolerance * r3LengthSquared( eA ) )
			{
				continue;
			}

			// The intersection of the arcs on the Gauss map is the edge pair axis. Cast the
			// arc of hull B (from uB to vB) against the plane containing the arc of hull A:
			// dot(uB + t * (vB - uB), eA) == 0
			// then
			// t = cba / (cba - dba)
			//
			// The signs of cba and dba differ (Minkowski test), so the division is safe.
			//
			// The axis generated points from B to A by construction since it lands between
			// two face normals on B. This removes the need to orient the separation axis
			// using the hull centers.
			//
			// The axis is perpendicular to both edges so I can use qA and qB as arbitrary
			// points on edgeA and edgeB to measure the separation.

			float t = cba / ( cba - dba );
			r3Vec3 axis = r3Lerp( uB, vB, t );
			R3_VALIDATE( r3LengthSquared( axis ) > 1000.0f * FLT_MIN );
			axis = r3Normalize( axis );
			float separation = r3Dot( axis, r3Sub( qA, qB ) );

			if ( separation > maxSeparation )
			{
				// Note: We don't exit early if we find a separating axis here since we want to
				// find the best one for caching and account for the convex radius later.
				maxNormal = axis;
				maxSeparation = separation;
				maxIndexA = 0;
				maxIndexB = index;
			}
		}
	}

	// Save result
	return (r3SeparatingAxis){
		.normal = maxNormal,
		.separation = maxSeparation,
		.indexA = maxIndexA,
		.indexB = maxIndexB,
	};
}

void r3CollideSpheres( r3LocalManifold* manifold, int capacity, const r3Sphere* sphereA, const r3Sphere* sphereB,
					   r3Transform transformBtoA )
{
	if ( capacity == 0 )
	{
		return;
	}

	// Work in shapeB coordinates
	r3Vec3 center1 = sphereA->center;
	r3Vec3 center2 = r3TransformPoint( transformBtoA, sphereB->center );

	float totalRadius = sphereA->radius + sphereB->radius;
	float maxDistance = totalRadius + R3_SPECULATIVE_DISTANCE;
	r3Vec3 offset = r3Sub( center2, center1 );
	float distanceSq = r3LengthSquared( offset );

	if ( distanceSq > maxDistance * maxDistance )
	{
		// We found a separating axis
		return;
	}

	r3Vec3 normal = { 0.0f, 1.0f, 0.0f };
	float distance = sqrtf( distanceSq );
	if ( distance * distance > 1000.0f * FLT_MIN )
	{
		normal = r3MulSV( 1.0f / distance, offset );
	}

	// Contact at the midpoint
	// 0.5 * ( ((c1 + rA*n) + c2) - rB*n )
	r3Vec3 point =
		r3MulSV( 0.5f, r3MulSub( r3Add( r3MulAdd( center1, sphereA->radius, normal ), center2 ), sphereB->radius, normal ) );

	// Manifold in frame B
	manifold->normal = normal;
	manifold->pointCount = 1;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = distance - totalRadius;
	pt->pair = r3FeaturePair_single;
}

void r3CollideCapsuleAndSphere( r3LocalManifold* manifold, int capacity, const r3Capsule* capsuleA, const r3Sphere* sphereB,
								r3Transform transformBtoA )
{
	manifold->pointCount = 0;

	if ( capacity < 1 )
	{
		return;
	}

	// Work in shape B coordinates
	r3Vec3 center = r3TransformPoint( transformBtoA, sphereB->center );
	r3Vec3 center1 = capsuleA->center1;
	r3Vec3 center2 = capsuleA->center2;

	float totalRadius = sphereB->radius + capsuleA->radius;
	float maxDistance = totalRadius + R3_SPECULATIVE_DISTANCE;

	r3Vec3 closestPoint = r3PointToSegmentDistance( center1, center2, center );
	r3Vec3 offset = r3Sub( center, closestPoint );
	float distanceSq = r3LengthSquared( offset );

	if ( distanceSq > maxDistance * maxDistance )
	{
		// We found a separating axis
		return;
	}

	r3Vec3 normal = { 0.0f, 1.0f, 0.0f };
	float distance = sqrtf( distanceSq );
	if ( distance * distance > 1000.0f * FLT_MIN )
	{
		normal = r3MulSV( 1.0f / distance, offset );
	}

	// Contact at the midpoint
	// 0.5 * (((center - sB*n) + closestPoint) + cA*n)
	r3Vec3 point =
		r3MulSV( 0.5f, r3MulAdd( r3Add( r3MulSub( center, sphereB->radius, normal ), closestPoint ), capsuleA->radius, normal ) );

	// Manifold in frame B
	manifold->normal = normal;
	manifold->pointCount = 1;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = distance - totalRadius;
	pt->pair = r3FeaturePair_single;
}

void r3CollideHullAndSphere( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3Sphere* sphereB,
							 r3Transform transformBtoA, r3SimplexCache* cache )
{
	manifold->pointCount = 0;

	if ( capacity == 0 )
	{
		return;
	}

	r3Vec3 center = r3TransformPoint( transformBtoA, sphereB->center );

	const float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	// Work in shapeA coordinates

	r3DistanceInput distanceInput;
	distanceInput.proxyA = (r3ShapeProxy){ r3GetHullPoints( hullA ), hullA->vertexCount, 0.0f };
	distanceInput.proxyB = (r3ShapeProxy){ &center, 1, 0.0f };
	distanceInput.transform = r3Transform_identity;
	distanceInput.useRadii = false;

	float radiusA = 0.0f;
	float radiusB = sphereB->radius;
	float radius = radiusA + radiusB;

	r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, cache, NULL, 0 );

	if ( distanceOutput.distance > radius + speculativeDistance )
	{
		// We found a separating axis
		*cache = (r3SimplexCache){ 0 };
		return;
	}

	if ( distanceOutput.distance > 100.0f * FLT_EPSILON )
	{
		// Shallow penetration
		r3Vec3 normal = r3Normalize( r3Sub( distanceOutput.pointB, distanceOutput.pointA ) );

		// cA is the projection of the sphere center onto to the hull (pointA if radiusA == 0).
		r3Vec3 cA = r3MulAdd( center, radiusA - r3Dot( r3Sub( center, distanceOutput.pointA ), normal ), normal );

		// cB is the deepest point on the sphere with respect to the reference f
		r3Vec3 cB = r3MulSub( center, radiusB, normal );

		r3Vec3 point = r3Lerp( cA, cB, 0.5f );

		// Manifold in frame A
		manifold->normal = normal;
		manifold->pointCount = 1;

		r3LocalManifoldPoint* pt = manifold->points + 0;
		pt->point = point;
		pt->separation = distanceOutput.distance - radius;
		pt->pair = r3FeaturePair_single;
	}
	else
	{
		// Deep penetration
		int bestIndex = -1;
		float bestDistance = -FLT_MAX;
		const r3Plane* planes = r3GetHullPlanes( hullA );

		for ( int index = 0; index < hullA->faceCount; ++index )
		{
			r3Plane plane = planes[index];

			float distance = r3PlaneSeparation( plane, center );
			if ( distance > bestDistance )
			{
				bestIndex = index;
				bestDistance = distance;
			}
		}
		R3_ASSERT( bestIndex >= 0 );

		r3Vec3 normal = planes[bestIndex].normal;

		// cA is the projection of the sphere center onto to the hull
		r3Vec3 cA = r3MulAdd( center, radiusA - r3Dot( r3Sub( center, distanceOutput.pointA ), normal ), normal );

		// cB is the deepest point on the sphere with respect to the reference f
		r3Vec3 cB = r3MulSub( center, radiusB, normal );

		r3Vec3 point = r3Lerp( cA, cB, 0.5f );

		// Manifold in frame A
		manifold->normal = normal;
		manifold->pointCount = 1;

		r3LocalManifoldPoint* pt = manifold->points + 0;
		pt->point = point;
		pt->separation = bestDistance - radius;
		pt->pair = r3FeaturePair_single;
	}
}

void r3CollideCapsules( r3LocalManifold* manifold, int capacity, const r3Capsule* capsuleA, const r3Capsule* capsuleB,
						r3Transform transformBtoA )
{
	manifold->pointCount = 0;

	if ( capacity < 2 )
	{
		return;
	}

	// Work in shapeA coordinates
	r3Vec3 centerA1 = capsuleA->center1;
	r3Vec3 centerA2 = capsuleA->center2;
	r3Vec3 centerB1 = r3TransformPoint( transformBtoA, capsuleB->center1 );
	r3Vec3 centerB2 = r3TransformPoint( transformBtoA, capsuleB->center2 );

	float radius = capsuleA->radius + capsuleB->radius;
	float maxDistance = radius + R3_SPECULATIVE_DISTANCE;

	r3SegmentDistanceResult result = r3SegmentDistance( centerA1, centerA2, centerB1, centerB2 );
	r3Vec3 offset = r3Sub( result.point2, result.point1 );
	float distanceSquared = r3LengthSquared( offset );
	float linearSlop = R3_LINEAR_SLOP;
	float minDistance = 0.01f * linearSlop;

	if ( distanceSquared > maxDistance * maxDistance || distanceSquared < minDistance * minDistance )
	{
		// We found a separating axis
		return;
	}

	float lengthA;
	r3Vec3 segmentA = r3Sub( centerA2, centerA1 );
	r3Vec3 edgeA = r3GetLengthAndNormalize( &lengthA, segmentA );
	if ( lengthA < R3_MIN_CAPSULE_LENGTH )
	{
		return;
	}

	float lengthB;
	r3Vec3 segmentB = r3Sub( centerB2, centerB1 );
	r3Vec3 edgeB = r3GetLengthAndNormalize( &lengthB, segmentB );
	if ( lengthB < R3_MIN_CAPSULE_LENGTH )
	{
		return;
	}

	// Parallel edges: |eA x eB| = sin(alpha)
	const float alphaTol = 0.05f;
	const float alphaTolSqr = alphaTol * alphaTol;
	r3Vec3 axis = r3Cross( edgeA, edgeB );

	// Try to create two contact points if the capsules are nearly parallel
	if ( r3LengthSquared( axis ) < alphaTolSqr )
	{
		// Clip segment B against side planes of segment A

		// Sides planes of A
		r3Plane planesA[2];
		planesA[0].normal = r3Neg( edgeA );
		planesA[0].offset = -r3Dot( edgeA, capsuleA->center1 );
		planesA[1].normal = edgeA;
		planesA[1].offset = r3Dot( edgeA, capsuleA->center2 );

		// Clip points for B
		r3ClipVertex verticesB[2];
		verticesB[0].position = centerB1;
		verticesB[0].separation = 0.0f;
		verticesB[0].pair = r3MakeFeaturePair( r3_featureShapeA, 0, r3_featureShapeA, 0 );
		verticesB[1].position = centerB2;
		verticesB[1].separation = 0.0f;
		verticesB[1].pair = r3MakeFeaturePair( r3_featureShapeA, 1, r3_featureShapeA, 1 );

		int pointCount = r3ClipSegment( verticesB, planesA[0] );
		if ( pointCount == 2 )
		{
			pointCount = r3ClipSegment( verticesB, planesA[1] );
		}

		if ( pointCount == 2 )
		{
			// Closest points on A to the clipped points on B.
			r3Vec3 closestPoint1 = r3PointToSegmentDistance( centerA1, centerA2, verticesB[0].position );
			r3Vec3 closestPoint2 = r3PointToSegmentDistance( centerA1, centerA2, verticesB[1].position );

			float distance1 = r3Distance( closestPoint1, verticesB[0].position );
			float distance2 = r3Distance( closestPoint2, verticesB[1].position );
			if ( distance1 <= radius && distance2 <= radius )
			{
				if ( distance1 < minDistance || distance2 < minDistance )
				{
					// Avoid divide by zero
					return;
				}

				r3Vec3 normal1 = r3MulSV( 1.0f / distance1, r3Sub( verticesB[0].position, closestPoint1 ) );
				r3Vec3 normal2 = r3MulSV( 1.0f / distance2, r3Sub( verticesB[1].position, closestPoint2 ) );
				r3Vec3 normal = r3Normalize( r3Add( normal1, normal2 ) );
				float radiusA = capsuleA->radius;
				float radiusB = capsuleB->radius;

				// Contact is at the midpoint: 0.5 * (((vB.pos + rA*nK) + cP) - rB*n)
				r3Vec3 point1 =
					r3MulSV( 0.5f, r3MulSub( r3Add( r3MulAdd( verticesB[0].position, radiusA, normal1 ), closestPoint1 ), radiusB,
											 normal ) );
				r3Vec3 point2 =
					r3MulSV( 0.5f, r3MulSub( r3Add( r3MulAdd( verticesB[1].position, radiusA, normal2 ), closestPoint2 ), radiusB,
											 normal ) );

				// Manifold in frame A
				manifold->normal = normal;
				manifold->pointCount = 2;

				r3LocalManifoldPoint* pt1 = manifold->points + 0;
				pt1->point = point1;
				pt1->separation = distance1 - radius;
				pt1->pair = verticesB[0].pair;

				r3LocalManifoldPoint* pt2 = manifold->points + 1;
				pt2->point = point2;
				pt2->separation = distance2 - radius;
				pt2->pair = verticesB[1].pair;

				return;
			}
		}
	}

	float distance;
	r3Vec3 normal = r3GetLengthAndNormalize( &distance, offset );
	// Contact at the midpoint 0.5 * (((p1 + rA*n) + p2) - rB*n)
	r3Vec3 point = r3MulSV(
		0.5f, r3MulSub( r3Add( r3MulAdd( result.point1, capsuleA->radius, normal ), result.point2 ), capsuleB->radius, normal ) );

	// Manifold in frame A
	manifold->normal = normal;
	manifold->pointCount = 1;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = distance - radius;
	pt->pair = r3FeaturePair_single;
}

static bool r3BuildHullFaceAndCapsuleContact( r3LocalManifold* manifold, const r3HullData* hullA, const r3Capsule* capsuleB,
											  r3Transform transformBtoA, r3SeparatingAxis query )
{
	// Work in shapeA coordinates
	const r3Plane* planes = r3GetHullPlanes( hullA );

	// Clip the capsule edge against the side planes of the reference face
	int refFace = query.indexA;
	r3Plane refPlane = planes[refFace];

	r3ClipVertex segmentB[2];
	segmentB[0].position = r3TransformPoint( transformBtoA, capsuleB->center1 );
	segmentB[0].separation = 0.0f;
	segmentB[0].pair = r3MakeFeaturePair( r3_featureShapeA, 0, r3_featureShapeA, 0 );
	segmentB[1].position = r3TransformPoint( transformBtoA, capsuleB->center2 );
	segmentB[1].separation = 0.0f;
	segmentB[1].pair = r3MakeFeaturePair( r3_featureShapeA, 1, r3_featureShapeA, 1 );

	int pointCount = r3ClipSegmentToHullFace( segmentB, hullA, refFace );
	if ( pointCount < 2 )
	{
		return false;
	}

	float distance1 = r3PlaneSeparation( refPlane, segmentB[0].position );
	float distance2 = r3PlaneSeparation( refPlane, segmentB[1].position );
	const float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	if ( distance1 <= speculativeDistance || distance2 <= speculativeDistance )
	{
		r3Vec3 normal = refPlane.normal;
		r3Vec3 point1 = r3MulSub( segmentB[0].position, 0.5f * ( distance1 + capsuleB->radius ), normal );
		r3Vec3 point2 = r3MulSub( segmentB[1].position, 0.5f * ( distance2 + capsuleB->radius ), normal );

		// Manifold in frame A
		manifold->normal = normal;
		manifold->pointCount = 2;

		r3LocalManifoldPoint* pt1 = manifold->points + 0;
		pt1->point = point1;
		pt1->separation = distance1 - capsuleB->radius;
		pt1->pair = segmentB[0].pair;

		r3LocalManifoldPoint* pt2 = manifold->points + 1;
		pt2->point = point2;
		pt2->separation = distance2 - capsuleB->radius;
		pt2->pair = segmentB[1].pair;

		return true;
	}

	return false;
}

static bool r3BuildHullAndCapsuleEdgeContact( r3LocalManifold* manifold, int capacity, const r3HullData* hullA,
											  const r3Capsule* capsuleB, r3Transform transformBtoA, r3SeparatingAxis query )
{
	if ( capacity < 1 )
	{
		return false;
	}

	// Work in shapeA coordinates

	r3Vec3 pc = r3TransformPoint( transformBtoA, capsuleB->center1 );
	r3Vec3 qc = r3TransformPoint( transformBtoA, capsuleB->center2 );
	r3Vec3 ec = r3Sub( qc, pc );

	const r3HullHalfEdge* edges = r3GetHullEdges( hullA );
	const r3Vec3* points = r3GetHullPoints( hullA );

	const r3HullHalfEdge* edge2 = edges + query.indexB;
	const r3HullHalfEdge* twin2 = edges + edge2->twin;
	r3Vec3 ph = points[edge2->origin];
	r3Vec3 qh = points[twin2->origin];
	r3Vec3 eh = r3Sub( qh, ph );

	r3Vec3 normal = query.normal;

	r3SegmentDistanceResult result = r3LineDistance( ph, eh, pc, ec );

	if ( r3IsWithinSegments( &result ) == false )
	{
		// closest point beyond end points
		return false;
	}

	r3Vec3 point = r3MulSV( 0.5f, r3Add( r3MulSub( result.point1, capsuleB->radius, normal ), result.point2 ) );
	float separation = r3Dot( normal, r3Sub( result.point2, result.point1 ) );
	R3_VALIDATE( r3AbsFloat( separation - query.separation ) < R3_LINEAR_SLOP );

	// Manifold in frame A
	manifold->normal = normal;
	manifold->pointCount = 1;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = separation - capsuleB->radius;
	pt->pair = r3MakeFeaturePair( r3_featureShapeA, query.indexA, r3_featureShapeB, query.indexB );
	return true;
}

void r3CollideHullAndCapsule( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3Capsule* capsuleB,
							  r3Transform transformBtoA, r3SimplexCache* cache )
{
	manifold->pointCount = 0;

	if ( capacity < 2 )
	{
		return;
	}

	// Work in shapeA coordinates
	r3DistanceInput distanceInput;
	distanceInput.proxyA = (r3ShapeProxy){ r3GetHullPoints( hullA ), hullA->vertexCount, 0.0f };
	distanceInput.proxyB = (r3ShapeProxy){ &capsuleB->center1, 2, 0.0f };
	distanceInput.transform = transformBtoA;
	distanceInput.useRadii = false;

	r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, cache, NULL, 0 );
	const float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	if ( distanceOutput.distance > capsuleB->radius + speculativeDistance )
	{
		// We found a separating axis
		*cache = (r3SimplexCache){ 0 };
		return;
	}

	if ( distanceOutput.distance > 100.0f * FLT_EPSILON )
	{
		const r3Plane* planes = r3GetHullPlanes( hullA );

		// Shallow penetration
		r3Vec3 delta = distanceOutput.normal;
		int refFace = r3FindHullSupportFace( hullA, delta );
		r3Plane refPlane = planes[refFace];

		// Try to create two contact points if closest
		// points difference is nearly parallel to face normal
		const float kTolerance = 0.998f;
		if ( r3AbsFloat( r3Dot( refPlane.normal, delta ) ) > kTolerance )
		{
			// Clip capsule segment against side planes of reference face
			r3ClipVertex verticesB[2];
			verticesB[0].position = r3TransformPoint( transformBtoA, capsuleB->center1 );
			verticesB[0].separation = 0.0f;
			verticesB[0].pair = r3MakeFeaturePair( r3_featureShapeA, 0, r3_featureShapeA, 0 );
			verticesB[1].position = r3TransformPoint( transformBtoA, capsuleB->center2 );
			verticesB[1].separation = 0.0f;
			verticesB[1].pair = r3MakeFeaturePair( r3_featureShapeA, 1, r3_featureShapeA, 1 );

			int pointCount = r3ClipSegmentToHullFace( verticesB, hullA, refFace );

			if ( pointCount == 2 )
			{
				float distance1 = r3PlaneSeparation( refPlane, verticesB[0].position );
				float distance2 = r3PlaneSeparation( refPlane, verticesB[1].position );
				if ( distance1 <= capsuleB->radius + speculativeDistance || distance2 <= capsuleB->radius + speculativeDistance )
				{
					r3Vec3 normal = refPlane.normal;
					r3Vec3 point1 = r3MulSub( verticesB[0].position, 0.5f * ( capsuleB->radius + distance1 ), normal );
					r3Vec3 point2 = r3MulSub( verticesB[1].position, 0.5f * ( capsuleB->radius + distance2 ), normal );

					// Manifold in frame A
					manifold->normal = normal;
					manifold->pointCount = 2;

					r3LocalManifoldPoint* pt1 = manifold->points + 0;
					pt1->point = point1;
					pt1->separation = distance1 - capsuleB->radius;
					pt1->pair = verticesB[0].pair;

					r3LocalManifoldPoint* pt2 = manifold->points + 1;
					pt2->point = point2;
					pt2->separation = distance2 - capsuleB->radius;
					pt2->pair = verticesB[1].pair;

					return;
				}
			}
		}

		// Create contact from closest points
		r3Vec3 point =
			r3MulSV( 0.5f, r3Add( r3MulSub( distanceOutput.pointA, capsuleB->radius, delta ), distanceOutput.pointB ) );

		// Manifold in frame A
		manifold->normal = delta;
		manifold->pointCount = 1;

		r3LocalManifoldPoint* pt = manifold->points + 0;
		pt->point = point;
		pt->separation = distanceOutput.distance - capsuleB->radius;
		pt->pair = r3FeaturePair_single;
		return;
	}

	// Deep penetration

	r3SeparatingAxis faceQuery = r3QueryFaceDirectionHullAndCapsule( hullA, capsuleB, transformBtoA );
	if ( faceQuery.separation > capsuleB->radius )
	{
		// We found a separating axis
		return;
	}

	r3SeparatingAxis edgeQuery = r3QueryEdgeDirectionHullAndCapsule( hullA, capsuleB, transformBtoA );
	if ( edgeQuery.separation > capsuleB->radius )
	{
		// We found a separating axis
		return;
	}

	// Create face contact
	float faceSeparation = faceQuery.separation - capsuleB->radius;
	r3BuildHullFaceAndCapsuleContact( manifold, hullA, capsuleB, transformBtoA, faceQuery );
	R3_VALIDATE( manifold->pointCount == 0 || manifold->pointCount == 2 );
	if ( manifold->pointCount == 2 )
	{
		// This becomes the clipped separation.
		faceSeparation = r3MinFloat( manifold->points[0].separation, manifold->points[1].separation );
	}

	// Is there a valid edge-edge axis?
	if ( edgeQuery.indexA == R3_NULL_INDEX )
	{
		return;
	}

	// Face contact can be empty if it does not realize the axis of minimum penetration.
	// Create edge contact if face contact fails or edge contact is significantly better!
	float linearSlop = R3_LINEAR_SLOP;
	float edgeSeparation = edgeQuery.separation - capsuleB->radius;
	if ( manifold->pointCount == 0 || edgeSeparation > faceSeparation + linearSlop )
	{
		// Edge contact
		r3BuildHullAndCapsuleEdgeContact( manifold, capacity, hullA, capsuleB, transformBtoA, edgeQuery );
	}
}

_Static_assert( R3_MAX_MANIFOLD_POINTS >= 4, "must be 4 or more" );

#if R3_MAX_MANIFOLD_POINTS == 4

// Reduce the manifold points to a maximum of 4 points.
// Note: this modifies the input point array to improve performance
static void r3ReduceManifoldPoints( r3LocalManifold* manifold, int capacity, r3LocalManifoldPoint* points, int count )
{
	if ( capacity < 4 )
	{
		return;
	}

	if ( count <= 4 )
	{
		for ( int i = 0; i < count; ++i )
		{
			manifold->points[i] = points[i];
		}

		manifold->pointCount = count;
		return;
	}

	r3Vec3 normal = manifold->normal;
	// float linearSlop = R3_LINEAR_SLOP;
	float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	float tolSqr = speculativeDistance * speculativeDistance;

	// This bias is very important for contact point consistency across time steps.
	// It creates a pecking order to avoid flickering between candidates with similar scores.
	float bias = 0.95f;

	// Step 1: find extreme point that is touching
	int bestIndex = R3_NULL_INDEX;
	float bestScore = -FLT_MAX;

	// Arbitrary tangent direction
	// r3Vec3 perp1 = r3Perp( normal );
	// r3Vec3 perp2 = r3Cross( perp1, normal );
	// r3Vec3 searchDirection = -0.4535961214255773f * perp1 + 0.8912073600614354f * perp2;
	r3Vec3 searchDirection = r3ArbitraryPerp( normal );
	for ( int index = 0; index < count; ++index )
	{
		r3LocalManifoldPoint* pt = points + index;

		if ( pt->separation > speculativeDistance )
		{
			continue;
		}

		// The deeper the better
		float score = -pt->separation + r3Dot( searchDirection, pt->point );
		if ( bias * score > bestScore )
		{
			bestIndex = index;
			bestScore = score;
		}
	}

	R3_VALIDATE( 0 <= bestIndex && bestIndex < count );
	if ( bestIndex == R3_NULL_INDEX )
	{
		manifold->pointCount = 0;
		return;
	}

	manifold->points[0] = points[bestIndex];
	manifold->pointCount = 1;

	// Remove best point from array
	points[bestIndex] = points[count - 1];
	count -= 1;

	r3Vec3 a = manifold->points[0].point;

	// Step 2: Find farthest point in 2D
	bestScore = 0.0f;
	bestIndex = R3_NULL_INDEX;

	for ( int index = 0; index < count; ++index )
	{
		r3Vec3 p = points[index].point;
		r3Vec3 d = r3Sub( p, a );
		r3Vec3 v = r3MulSub( d, r3Dot( d, normal ), normal );
		float distanceSquared = r3LengthSquared( v );
		float separation = r3MaxFloat( 0.0f, -points[index].separation );
		float score = distanceSquared + 4.0f * separation * separation;
		if ( bias * score > bestScore )
		{
			bestScore = score;
			bestIndex = index;
		}
	}

	if ( bestScore < tolSqr )
	{
		return;
	}

	R3_ASSERT( 0 <= bestIndex && bestIndex < count );
	manifold->points[1] = points[bestIndex];
	manifold->pointCount = 2;

	// Remove best point from array
	points[bestIndex] = points[count - 1];
	count -= 1;

	r3Vec3 b = manifold->points[1].point;

	// Step 3: Find the point with the maximum triangular area
	bestScore = tolSqr;
	bestIndex = R3_NULL_INDEX;
	float bestSignedArea = 0.0f;
	r3Vec3 ba = r3Sub( b, a );
	for ( int index = 0; index < count; ++index )
	{
		r3Vec3 p = points[index].point;
		float signedArea = r3Dot( normal, r3Cross( ba, r3Sub( p, a ) ) );
		float score = r3AbsFloat( signedArea );
		if ( bias * score >= bestScore )
		{
			bestScore = score;
			bestIndex = index;
			bestSignedArea = signedArea;
		}
	}

	if ( bestIndex == R3_NULL_INDEX )
	{
		return;
	}

	R3_ASSERT( bestIndex != R3_NULL_INDEX );

	manifold->points[2] = points[bestIndex];
	manifold->pointCount = 3;
	points[bestIndex] = points[count - 1];
	count -= 1;

	r3Vec3 c = manifold->points[2].point;

	// Step 4: get the point that adds the most area outside the current triangle
	bestScore = tolSqr;
	bestIndex = R3_NULL_INDEX;
	float sign = bestSignedArea < 0.0f ? -1.0f : 1.0f;
	for ( int index = 0; index < count; ++index )
	{
		r3Vec3 p = points[index].point;
		float u1 = sign * r3Dot( normal, r3Cross( r3Sub( p, a ), ba ) );
		float u2 = sign * r3Dot( normal, r3Cross( r3Sub( p, b ), r3Sub( c, b ) ) );
		float u3 = sign * r3Dot( normal, r3Cross( r3Sub( p, c ), r3Sub( a, c ) ) );
		float score = r3MaxFloat( u1, r3MaxFloat( u2, u3 ) );

		if ( bias * score > bestScore )
		{
			bestScore = score;
			bestIndex = index;
		}
	}

	if ( bestIndex != R3_NULL_INDEX )
	{
		manifold->points[manifold->pointCount] = points[bestIndex];
		manifold->pointCount += 1;
	}
}

#else

static void r3ReduceManifoldPoints( r3LocalManifold* manifold, int capacity, r3LocalManifoldPoint* points, int count )
{
	if ( capacity < 4 )
	{
		return;
	}

	R3_ASSERT( count <= R3_MAX_CLIP_POINTS );

	int target = r3MinInt( capacity, R3_MAX_MANIFOLD_POINTS );

	if ( count <= target )
	{
		for ( int i = 0; i < count; ++i )
		{
			manifold->points[i] = points[i];
		}

		manifold->pointCount = count;
		return;
	}

	r3Vec3 normal = manifold->normal;
	r3Vec3 u = r3Perp( normal );
	r3Vec3 v = r3Cross( normal, u );
	r3Vec3 origin = points[0].point;

	r3Point2D pts[R3_MAX_CLIP_POINTS];
	for ( int i = 0; i < count; ++i )
	{
		r3Vec3 d = r3Sub( points[i].point, origin );
		pts[i].p = (r3Vec2){ r3Dot( d, u ), r3Dot( d, v ) };
		pts[i].separation = points[i].separation;
		pts[i].originalIndex = i;
	}

	r3Point2D hull[2 * R3_MAX_CLIP_POINTS];
	int hullCount = r3Hull2D( pts, count, hull );
	int finalCount = r3SimplifyHull2D( hull, hullCount, target );
	R3_ASSERT( 0 < finalCount && finalCount <= target );

	for ( int i = 0; i < finalCount; ++i )
	{
		int index = hull[i].originalIndex;
		R3_ASSERT( 0 <= index && index < count );
		manifold->points[i] = points[index];
	}

	manifold->pointCount = finalCount;
}

#endif

static int r3BuildPolygon( r3ClipVertex* out, r3Transform transform, const r3HullData* hull, int incFace, r3Plane refPlane )
{
	const r3HullFace* faces = r3GetHullFaces( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Vec3* points = r3GetHullPoints( hull );

	const r3HullFace* face = faces + incFace;
	int edgeIndex = face->edge;
	R3_ASSERT( edges[edgeIndex].face == incFace );

	int outCount = 0;

	r3Matrix3 matrix = r3MakeMatrixFromQuat( transform.q );

	do
	{
		const r3HullHalfEdge* edge = edges + edgeIndex;

		int nextEdgeIndex = edge->next;
		const r3HullHalfEdge* next = edges + nextEdgeIndex;

		r3ClipVertex vertex;
		vertex.position = r3Add( r3MulMV( matrix, points[next->origin] ), transform.p );
		vertex.separation = r3PlaneSeparation( refPlane, vertex.position );
		vertex.pair = r3MakeFeaturePair( r3_featureShapeB, edgeIndex, r3_featureShapeB, nextEdgeIndex );

		out[outCount] = vertex;
		outCount += 1;

		edgeIndex = nextEdgeIndex;
	}
	while ( edgeIndex != face->edge && outCount < R3_MAX_CLIP_POINTS );

	R3_VALIDATE( r3ValidatePolygon( out, outCount ) );

	return outCount;
}

static bool r3BuildFaceAContact( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
								 r3Transform transformBtoA, r3SeparatingAxis query, r3SATCache* cache )
{
	R3_ASSERT( capacity > 0 );
	R3_VALIDATE( query.type == r3_faceAxisA );
	R3_VALIDATE( 0 <= query.indexA && query.indexA < hullA->faceCount );
	R3_VALIDATE( 0 <= query.indexB && query.indexB < hullB->vertexCount );

	const r3HullFace* facesA = r3GetHullFaces( hullA );
	const r3HullHalfEdge* edgesA = r3GetHullEdges( hullA );
	const r3Plane* planesA = r3GetHullPlanes( hullA );
	const r3Vec3* pointsA = r3GetHullPoints( hullA );

	// Reference face
	int refFace = query.indexA;
	r3Plane refPlane = planesA[refFace];

	// Find incident face
	r3Vec3 refNormalInB = r3InvRotateVector( transformBtoA.q, refPlane.normal );
	int incFace = r3FindIncidentFace( hullB, refNormalInB, query.indexB );

	// Build clip polygon from incident face in frame A
	r3ClipVertex buffer1[R3_MAX_CLIP_POINTS], buffer2[R3_MAX_CLIP_POINTS];
	int pointCount = r3BuildPolygon( buffer1, transformBtoA, hullB, incFace, refPlane );

	// Clip incident face against side planes of reference face
	r3ClipVertex* input = buffer1;
	r3ClipVertex* output = buffer2;

	const r3HullFace* face = facesA + refFace;
	int edgeIndex = face->edge;

	do
	{
		const r3HullHalfEdge* edge = edgesA + edgeIndex;
		int nextEdgeIndex = edge->next;
		const r3HullHalfEdge* next = edgesA + nextEdgeIndex;
		r3Vec3 vertex1 = pointsA[edge->origin];
		r3Vec3 vertex2 = pointsA[next->origin];
		r3Vec3 tangent = r3Normalize( r3Sub( vertex2, vertex1 ) );
		r3Vec3 binormal = r3Cross( tangent, refPlane.normal );

		r3Plane clipPlane = r3MakePlaneFromNormalAndPoint( binormal, vertex1 );

		pointCount = r3ClipPolygon( output, input, pointCount, clipPlane, edgeIndex, refPlane );
		R3_ASSERT( pointCount <= R3_MAX_CLIP_POINTS );

		R3_SWAP( output, input );

		if ( pointCount < 3 )
		{
			*cache = (r3SATCache){ 0 };
			return false;
		}

		edgeIndex = nextEdgeIndex;
	}
	while ( edgeIndex != face->edge );

	pointCount = r3MinInt( pointCount, R3_MAX_CLIP_POINTS );

	r3LocalManifoldPoint points[R3_MAX_CLIP_POINTS];
	float minSeparation = FLT_MAX;

	manifold->normal = refPlane.normal;

	for ( int i = 0; i < pointCount; ++i )
	{
		r3ClipVertex* clipPoint = input + i;
		r3LocalManifoldPoint* pt = points + i;
		*pt = (r3LocalManifoldPoint){ 0 };

		// Using the half-way point keeps the points in the same position when swapping reference face from A to B.
		r3Vec3 point = r3MulSub( clipPoint->position, 0.5f * clipPoint->separation, refPlane.normal );

		// Old way of pushing onto the reference face.
		// r3Vec3 point = clipPoint->position - clipPoint->separation * refPlane.normal;

		pt->point = point;
		pt->separation = clipPoint->separation;
		pt->pair = clipPoint->pair;

		minSeparation = r3MinFloat( minSeparation, clipPoint->separation );
	}

	if ( minSeparation >= R3_SPECULATIVE_DISTANCE )
	{
		*cache = (r3SATCache){ 0 };
		return false;
	}

	r3ReduceManifoldPoints( manifold, capacity, points, pointCount );

	// Save cache
	cache->separation = minSeparation;
	cache->type = (uint8_t)r3_faceAxisA;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;

	return true;
}

static bool r3BuildFaceBContact( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
								 r3Transform transformBtoA, r3SeparatingAxis query, r3SATCache* cache )
{
	R3_VALIDATE( query.type == r3_faceAxisB );

	r3Transform transformAtoB = r3InvertTransform( transformBtoA );
	r3SeparatingAxis flippedQuery = {
		.normal = r3Neg( query.normal ),
		.separation = query.separation,
		.indexA = query.indexB,
		.indexB = query.indexA,
		.type = r3_faceAxisA,
	};

	bool touching = r3BuildFaceAContact( manifold, capacity, hullB, hullA, transformAtoB, flippedQuery, cache );
	if ( touching == false )
	{
		*cache = (r3SATCache){ 0 };
		return false;
	}

	// Results are in frame B, need to transform them into frame A
	r3Matrix3 matrix = r3MakeMatrixFromQuat( transformBtoA.q );

	// Transform and flip normal so it points from A to B, even though the B has the reference face.
	manifold->normal = r3Neg( r3MulMV( matrix, manifold->normal ) );

	// Transform points from frame B to frame A.
	// Also flip the pairs to ensure correct matches.
	for ( int i = 0; i < manifold->pointCount; ++i )
	{
		r3LocalManifoldPoint* pt = manifold->points + i;
		pt->point = r3Add( r3MulMV( matrix, pt->point ), transformBtoA.p );
		pt->pair = r3FlipPair( pt->pair );
	}

	cache->type = (uint8_t)r3_faceAxisB;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;

	return true;
}

static bool r3BuildEdgeContact( r3LocalManifold* manifold, const r3HullData* hullA, const r3HullData* hullB,
								r3Transform transformBtoA, r3SeparatingAxis query, r3SATCache* cache )
{
	R3_VALIDATE( query.type == r3_edgePairAxis );
	R3_VALIDATE( 0 <= query.indexA && query.indexA < hullA->edgeCount );
	R3_VALIDATE( 0 <= query.indexB && query.indexB < hullB->edgeCount );

	// Work in shapeA coordinates
	const r3HullHalfEdge* edgesA = r3GetHullEdges( hullA );
	const r3Vec3* pointsA = r3GetHullPoints( hullA );

	const r3HullHalfEdge* edgesB = r3GetHullEdges( hullB );
	const r3Vec3* pointsB = r3GetHullPoints( hullB );

	// R3_VALIDATE( query.separation <= 2.0f * R3_SPECULATIVE_DISTANCE );

	const r3HullHalfEdge* edgeA = edgesA + query.indexA;
	const r3HullHalfEdge* twinA = edgesA + edgeA->twin;
	r3Vec3 pA = pointsA[edgeA->origin];
	r3Vec3 qA = pointsA[twinA->origin];
	r3Vec3 eA = r3Sub( qA, pA );

	const r3HullHalfEdge* edgeB = edgesB + query.indexB;
	const r3HullHalfEdge* twinB = edgesB + edgeB->twin;
	r3Vec3 pB = r3TransformPoint( transformBtoA, pointsB[edgeB->origin] );
	r3Vec3 qB = r3TransformPoint( transformBtoA, pointsB[twinB->origin] );
	r3Vec3 eB = r3Sub( qB, pB );

	r3Vec3 normal = query.normal;
	r3SegmentDistanceResult result = r3LineDistance( pA, eA, pB, eB );

	if ( r3IsWithinSegments( &result ) == false )
	{
		*cache = (r3SATCache){ 0 };
		return false;
	}

	// This can slide off the end from caching
	float separation = r3Dot( normal, r3Sub( result.point2, result.point1 ) );
	r3Vec3 point = r3MulSV( 0.5f, r3Add( result.point1, result.point2 ) );

	// Result in frame A
	manifold->normal = normal;
	manifold->pointCount = 1;

	r3LocalManifoldPoint* pt = manifold->points + 0;
	pt->point = point;
	pt->separation = separation;
	pt->pair = r3MakeFeaturePair( r3_featureShapeA, query.indexA, r3_featureShapeB, query.indexB );

	// Save cache
	cache->separation = separation;
	cache->type = (uint8_t)r3_edgePairAxis;
	cache->indexA = (uint8_t)query.indexA;
	cache->indexB = (uint8_t)query.indexB;

	return true;
}

r3AxisQuery r3ComputeSeparatingAxisAtWidth( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn,
											int simdWidth )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return r3ComputeSeparatingAxisW8( hullA, hullB, xfB, earlyReturn );
	}
#else
	R3_UNUSED( simdWidth );
#endif

	return r3ComputeSeparatingAxisW4( hullA, hullB, xfB, earlyReturn );
}

r3AxisQuery r3ComputeSeparatingAxis( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn )
{
	return r3ComputeSeparatingAxisAtWidth( hullA, hullB, xfB, earlyReturn, r3GetSIMDWidth() );
}

void r3CollideHullsAtWidth( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
							r3Transform transformBtoA, r3SATCache* cache, int simdWidth )
{
	manifold->pointCount = 0;

	if ( capacity < 4 )
	{
		return;
	}

	// Work in shapeA coordinates
	float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	float linearSlop = R3_LINEAR_SLOP;
	const r3HullHalfEdge* edgesA = r3GetHullEdges( hullA );
	const r3Plane* planesA = r3GetHullPlanes( hullA );
	const r3Vec3* pointsA = r3GetHullPoints( hullA );

	const r3HullHalfEdge* edgesB = r3GetHullEdges( hullB );
	const r3Plane* planesB = r3GetHullPlanes( hullB );
	const r3Vec3* pointsB = r3GetHullPoints( hullB );

	cache->hit = 0;

	// Attempt to use the cache to speed up collision
	switch ( cache->type )
	{
		case r3_invalidAxis:
			break;

		case r3_faceAxisA:
		{
			R3_ASSERT( cache->indexA < hullA->faceCount );

			// Check for separation using cached face
			r3Plane plane = planesA[cache->indexA];
			r3Vec3 searchDirectionInB = r3Neg( r3InvRotateVector( transformBtoA.q, plane.normal ) );

			int vertexIndex = r3FindHullSupportVertex( hullB, searchDirectionInB );
			r3Vec3 support = r3TransformPoint( transformBtoA, pointsB[vertexIndex] );
			float separation = r3PlaneSeparation( plane, support );

			if ( separation >= speculativeDistance )
			{
				// Cache hit, shapes are separated
				cache->hit = 1;
				return;
			}

			// Attempt face contact using cached feature
			r3SeparatingAxis faceQuery;
			faceQuery.normal = plane.normal;
			faceQuery.separation = 0.0f;
			faceQuery.indexA = cache->indexA;
			faceQuery.indexB = vertexIndex;
			faceQuery.type = r3_faceAxisA;

			r3SATCache localCache = { 0 };
			bool touching = r3BuildFaceAContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, &localCache );
			if ( touching == true && r3AbsFloat( cache->separation - localCache.separation ) < linearSlop )
			{
				// Cache hit, contact points generated
				cache->hit = 1;
				return;
			}
		}
		break;

		case r3_faceAxisB:
		{
			R3_ASSERT( cache->indexB < hullB->faceCount );

			// Check for separation using cached face
			r3Plane plane = planesB[cache->indexB];
			r3Vec3 searchDirectionInA = r3Neg( r3RotateVector( transformBtoA.q, plane.normal ) );

			// todo use r3GetSupportWide
			int vertexIndex = r3FindHullSupportVertex( hullA, searchDirectionInA );
			r3Vec3 support = r3InvTransformPoint( transformBtoA, pointsA[vertexIndex] );
			float separation = r3PlaneSeparation( plane, support );

			if ( separation >= speculativeDistance )
			{
				// Cache hit, shapes are separated
				cache->hit = 1;
				return;
			}

			// Attempt face contact using cached feature
			r3SeparatingAxis faceQuery;
			faceQuery.normal = r3Neg( plane.normal );
			faceQuery.separation = 0.0f;
			faceQuery.indexA = vertexIndex;
			faceQuery.indexB = cache->indexB;
			faceQuery.type = r3_faceAxisB;

			r3SATCache localCache = { 0 };
			bool touching = r3BuildFaceBContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, &localCache );
			if ( touching == true && r3AbsFloat( cache->separation - localCache.separation ) < linearSlop )
			{
				// Cache hit, contact points generated
				cache->hit = 1;
				return;
			}
		}
		break;

		case r3_edgePairAxis:
		{
			int indexA = cache->indexA;
			const r3HullHalfEdge* edge1 = edgesA + indexA;
			const r3HullHalfEdge* twin1 = edgesA + indexA + 1;
			R3_ASSERT( edge1->twin == indexA + 1 && twin1->twin == indexA );

			r3Vec3 pA = pointsA[edge1->origin];
			r3Vec3 qA = pointsA[twin1->origin];
			r3Vec3 eA = r3Sub( qA, pA );

			r3Vec3 uA = planesA[edge1->face].normal;
			r3Vec3 vA = planesA[twin1->face].normal;

			int indexB = cache->indexB;
			const r3HullHalfEdge* edge2 = edgesB + indexB;
			const r3HullHalfEdge* twin2 = edgesB + indexB + 1;
			R3_ASSERT( edge2->twin == indexB + 1 && twin2->twin == indexB );

			r3Vec3 pB = r3TransformPoint( transformBtoA, pointsB[edge2->origin] );
			r3Vec3 qB = r3TransformPoint( transformBtoA, pointsB[twin2->origin] );
			r3Vec3 eB = r3Sub( qB, pB );

			r3Vec3 uB = r3RotateVector( transformBtoA.q, planesB[edge2->face].normal );
			r3Vec3 vB = r3RotateVector( transformBtoA.q, planesB[twin2->face].normal );

			// flipping the signs of u2 and v2
			// cross(v2, u2) == cross(-v2, -u2)
			// so we still use -e2
			// but we can also use e1 = cross(u1, v1) and e2 = cross(u2, v2)
			float cba = r3Dot( uB, eA );
			float dba = r3Dot( vB, eA );
			float adc = -r3Dot( uA, eB );
			float bdc = -r3Dot( vA, eB );

			if ( cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f )
			{
				// Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
				float squaredTolerance = R3_PARALLEL_EDGE_TOL * R3_PARALLEL_EDGE_TOL;
				if ( r3MaxFloat( cba * cba, dba * dba ) >= squaredTolerance * r3LengthSquared( eA ) )
				{
					// Transform reference center of the first hull into local space of the second hull
					float t = cba / ( cba - dba );
					r3Vec3 axis = r3Lerp( uB, vB, t );
					R3_VALIDATE( r3LengthSquared( axis ) > 1000.0f * FLT_MIN );
					axis = r3Normalize( axis );
					float separation = r3Dot( axis, r3Sub( qA, qB ) );

					if ( separation > speculativeDistance )
					{
						// Cache hit, shapes are separated
						cache->hit = 1;
						return;
					}

					// Try to rebuild contact from last features
					r3SeparatingAxis edgeQuery = { 0 };
					edgeQuery.normal = r3Neg( axis );
					edgeQuery.separation = 0.0f;
					edgeQuery.indexA = cache->indexA;
					edgeQuery.indexB = cache->indexB;
					edgeQuery.type = r3_edgePairAxis;

					r3SATCache localCache = { 0 };
					bool touching = r3BuildEdgeContact( manifold, hullA, hullB, transformBtoA, edgeQuery, &localCache );

					// This separation tolerance may have a big impact on performance in some benchmarks.
					if ( touching && r3AbsFloat( cache->separation - localCache.separation ) < linearSlop )
					{
						// Cache hit, contact point generated
						cache->hit = 1;
						return;
					}
				}
			}
		}
		break;

			// This case is for testing
		case r3_manualFaceAxisA:
		{
			r3AxisQuery axisQuery = r3ComputeSeparatingAxisAtWidth( hullA, hullB, transformBtoA, false, simdWidth );
			r3SeparatingAxis faceQuery = axisQuery.faceA;
			r3BuildFaceAContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, cache );
			return;
		}

			// This case is for testing
		case r3_manualFaceAxisB:
		{
			r3AxisQuery axisQuery = r3ComputeSeparatingAxisAtWidth( hullA, hullB, transformBtoA, false, simdWidth );
			r3SeparatingAxis faceQuery = axisQuery.faceB;
			r3BuildFaceBContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, cache );
			return;
		}

			// This case is for testing
		case r3_manualEdgePairAxis:
		{
			r3AxisQuery axisQuery = r3ComputeSeparatingAxisAtWidth( hullA, hullB, transformBtoA, false, simdWidth );
			r3SeparatingAxis edgeQuery = axisQuery.edge;
			if ( edgeQuery.indexA != R3_NULL_INDEX )
			{
				r3BuildEdgeContact( manifold, hullA, hullB, transformBtoA, edgeQuery, cache );
			}
			return;
		}

		default:
			R3_ASSERT( false );
			break;
	}

	manifold->pointCount = 0;
	*cache = (r3SATCache){ 0 };

	r3AxisQuery axisQuery = r3ComputeSeparatingAxisAtWidth( hullA, hullB, transformBtoA, true, simdWidth );

	if ( axisQuery.separatedFeature != r3_invalidAxis )
	{
		// We found a separating axis
		cache->type = axisQuery.separatedFeature;

		if ( axisQuery.separatedFeature == r3_faceAxisA )
		{
			R3_VALIDATE( axisQuery.faceA.separation > speculativeDistance );
			cache->separation = axisQuery.faceA.separation;
			cache->indexA = (uint8_t)axisQuery.faceA.indexA;
			cache->indexB = (uint8_t)axisQuery.faceA.indexB;
		}
		else if ( axisQuery.separatedFeature == r3_faceAxisB )
		{
			R3_VALIDATE( axisQuery.faceB.separation > speculativeDistance );
			cache->separation = axisQuery.faceB.separation;
			cache->indexA = (uint8_t)axisQuery.faceB.indexA;
			cache->indexB = (uint8_t)axisQuery.faceB.indexB;
		}
		else
		{
			R3_ASSERT( axisQuery.separatedFeature == r3_edgePairAxis );
			R3_VALIDATE( axisQuery.edge.separation > speculativeDistance );
			cache->separation = axisQuery.edge.separation;
			cache->indexA = (uint8_t)axisQuery.edge.indexA;
			cache->indexB = (uint8_t)axisQuery.edge.indexB;
		}
		return;
	}

	R3_VALIDATE( axisQuery.faceA.separation <= speculativeDistance || axisQuery.faceB.separation <= speculativeDistance ||
				 axisQuery.edge.separation <= speculativeDistance );

	if ( axisQuery.faceA.separation > axisQuery.faceB.separation )
	{
		r3SeparatingAxis faceQuery = axisQuery.faceA;
		R3_VALIDATE( 0 <= faceQuery.indexA && faceQuery.indexA < hullA->faceCount );
		R3_VALIDATE( 0 <= faceQuery.indexB && faceQuery.indexB < hullB->vertexCount );

		// Face contact A
		r3BuildFaceAContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, cache );

		R3_VALIDATE( cache->indexA < hullA->faceCount );
		R3_VALIDATE( cache->indexB < hullB->vertexCount );
	}
	else
	{
		r3SeparatingAxis faceQuery = axisQuery.faceB;
		R3_VALIDATE( 0 <= faceQuery.indexA && faceQuery.indexA < hullA->vertexCount );
		R3_VALIDATE( 0 <= faceQuery.indexB && faceQuery.indexB < hullB->faceCount );

		// Face contact B
		r3BuildFaceBContact( manifold, capacity, hullA, hullB, transformBtoA, faceQuery, cache );

		R3_VALIDATE( cache->indexA < hullA->vertexCount );
		R3_VALIDATE( cache->indexB < hullB->faceCount );
	}

	r3SeparatingAxis edgeQuery = axisQuery.edge;

	if ( edgeQuery.indexA == R3_NULL_INDEX )
	{
		// There are no valid edge pairs (all edges parallel)
		return;
	}

	float faceSeparation = r3MaxFloat( axisQuery.faceA.separation, axisQuery.faceB.separation );
	float clipSeparation = cache->separation;
	float edgeTol = linearSlop;

	// Face contact can be empty if it is not the axis of maximum separation. It can also
	// be empty in narrow cases in the speculative region. If that case was important then
	// a GJK fallback would be used. So far it doesn't seem important.
	// Create edge contact if face contact fails or edge contact is significantly better.
	if ( ( manifold->pointCount == 0 && edgeQuery.separation > faceSeparation ) ||
		 edgeQuery.separation > clipSeparation + edgeTol )
	{
		R3_ASSERT( 0 <= edgeQuery.indexA && edgeQuery.indexA < hullA->edgeCount );
		R3_ASSERT( 0 <= edgeQuery.indexB && edgeQuery.indexB < hullB->edgeCount );

		// Edge contact
		r3LocalManifold edgeManifold = { 0 };
		r3LocalManifoldPoint edgePoint = { 0 };
		edgeManifold.points = &edgePoint;

		r3SATCache edgeCache = { 0 };
		r3BuildEdgeContact( &edgeManifold, hullA, hullB, transformBtoA, edgeQuery, &edgeCache );

		// It is possible with speculation to have vertex-vertex collision that is missed by SAT,
		// so edge contact yields no points. In that case perhaps the face contact has some points.
		if ( edgeManifold.pointCount == 1 )
		{
			// Copy edge manifold out, being careful to preserve manifold point buffer.
			r3LocalManifoldPoint* points = manifold->points;
			*manifold = edgeManifold;
			manifold->points = points;
			manifold->points[0] = edgePoint;
			*cache = edgeCache;
		}
	}
}

void r3CollideHulls( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
					 r3Transform transformBtoA, r3SATCache* cache )
{
	r3CollideHullsAtWidth( manifold, capacity, hullA, hullB, transformBtoA, cache, r3GetSIMDWidth() );
}
