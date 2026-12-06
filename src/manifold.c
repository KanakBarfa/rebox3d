// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "manifold.h"

#include "algorithm.h"
#include "shape.h"

#include "rebox3d/math_functions.h"

// This was extended to make the wedge shape get the correct incident face.
// Instead of looking directly for the most anti-parallel face, we first find the closest vertex (passed in).
// Then we look for all edges coming out of that vertex and look for the edge that is
// most perpendicular to the reference normal.
// Then from that edge, we select the adjacent face that is most anti-parallel to the reference normal.
int r3FindIncidentFace( const r3HullData* hull, r3Vec3 refNormal, int vertexIndex )
{
	R3_ASSERT( 0 <= vertexIndex && vertexIndex < hull->vertexCount );

	const r3HullVertex* vertices = r3GetHullVertices( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );
	const r3Plane* planes = r3GetHullPlanes( hull );
	const r3Vec3* points = r3GetHullPoints( hull );

	int minEdgeIndex = -1;
	float minEdgeProjection = FLT_MAX;

	const r3HullVertex* vertex = vertices + vertexIndex;
	R3_ASSERT( vertex );

	int edgeIndex = vertex->edge;
	const r3HullHalfEdge* edge = edges + edgeIndex;
	r3Vec3 edgeOrigin = points[edge->origin];
	R3_ASSERT( edge->origin == vertexIndex );

	do
	{
		const r3HullHalfEdge* twin = edges + edge->twin;
		r3Vec3 twinOrigin = points[twin->origin];

		r3Vec3 axis = r3Normalize( r3Sub( twinOrigin, edgeOrigin ) );
		float edgeProjection = r3AbsFloat( r3Dot( axis, refNormal ) );
		if ( edgeProjection < minEdgeProjection )
		{
			minEdgeIndex = edgeIndex;
			minEdgeProjection = edgeProjection;
		}

		edgeIndex = twin->next;
		edge = edges + edgeIndex;
		R3_ASSERT( edge->origin == vertexIndex );
	}
	while ( edge != edges + vertex->edge );
	R3_ASSERT( minEdgeIndex >= 0 );

	const r3HullHalfEdge* minEdge = edges + minEdgeIndex;
	int minFaceIndex1 = minEdge->face;
	r3Plane minPlane1 = planes[minFaceIndex1];

	const r3HullHalfEdge* minTwin = edges + minEdge->twin;
	int minFaceIndex2 = minTwin->face;
	r3Plane minPlane2 = planes[minFaceIndex2];

	return r3Dot( minPlane1.normal, refNormal ) < r3Dot( minPlane2.normal, refNormal ) ? minFaceIndex1 : minFaceIndex2;
}

r3FeaturePair r3MakeFeaturePair( r3FeatureOwner owner1, int index1, r3FeatureOwner owner2, int index2 )
{
	R3_ASSERT( 0 <= index1 && index1 <= UINT8_MAX );
	R3_ASSERT( 0 <= index2 && index2 <= UINT8_MAX );

	r3FeaturePair pair;
	pair.index1 = (uint8_t)index1;
	pair.owner1 = (uint8_t)owner1;
	pair.index2 = (uint8_t)index2;
	pair.owner2 = (uint8_t)owner2;
	return pair;
}

// This logic seems wrong but it is designed so that choosing
// face A or B as the reference face does not change the resulting
// feature pair. This way the contact impulses are persisted even
// if there is reference face flip-flop. This is verified in the
// HullAndHull sample using the r3SATCache with a manual feature
// specified such as r3_manualFaceAxisA.
r3FeaturePair r3FlipPair( r3FeaturePair pair )
{
	R3_ASSERT( pair.owner1 == 0 || pair.owner1 == 1 );
	R3_ASSERT( pair.owner2 == 0 || pair.owner2 == 1 );
	R3_SWAP( pair.owner1, pair.owner2 );
	pair.owner1 = 1 - pair.owner1;
	pair.owner2 = 1 - pair.owner2;
	R3_SWAP( pair.index1, pair.index2 );
	return pair;
}

#if R3_ENABLE_VALIDATION
bool r3ValidatePolygon( r3ClipVertex* polygon, int count )
{
	// Empty polygons are valid (we can clip away all points when re-constructing manifolds from cache)
	if ( count == 0 )
	{
		return true;
	}

	// Validate that incoming and outgoing edges match
	r3ClipVertex vertex1 = polygon[count - 1];
	for ( int i = 0; i < count; ++i )
	{
		r3ClipVertex vertex2 = polygon[i];

		if ( vertex1.pair.owner2 != vertex2.pair.owner1 )
		{
			return false;
		}

		if ( vertex1.pair.index2 != vertex2.pair.index1 )
		{
			return false;
		}

		vertex1 = vertex2;
	}

	return true;
}
#endif

int r3ClipPolygon( r3ClipVertex* out, r3ClipVertex* polygon, int count, r3Plane clipPlane, int edge, r3Plane refPlane )
{
	R3_ASSERT( count >= 3 );

	r3ClipVertex vertex1 = polygon[count - 1];
	float distance1 = r3PlaneSeparation( clipPlane, vertex1.position );
	int outCount = 0;

	for ( int index = 0; index < count; ++index )
	{
		r3ClipVertex vertex2 = polygon[index];
		float distance2 = r3PlaneSeparation( clipPlane, vertex2.position );

		// Clip edge against plane (Sutherland-Hodgman clipping)
		if ( distance1 <= 0.0f && distance2 <= 0.0f )
		{
			// Both vertices are behind the plane - keep vertex2
			out[outCount] = vertex2;
			outCount += 1;
		}
		else if ( distance1 <= 0.0f && distance2 > 0.0f )
		{
			// Vertex1 is behind of the plane, vertex2 is in front -> intersection point
			float fraction = distance1 / ( distance1 - distance2 );
			r3Vec3 position = r3MulAdd( vertex1.position, fraction, r3Sub( vertex2.position, vertex1.position ) );

			// Keep intersection point and adjust outgoing edge
			r3ClipVertex vertex;
			vertex.position = position;
			vertex.separation = r3PlaneSeparation( refPlane, position );
			vertex.pair = vertex2.pair;
			vertex.pair.owner2 = r3_featureShapeA;
			vertex.pair.index2 = (uint8_t)edge;
			out[outCount] = vertex;
			outCount += 1;
		}
		else if ( distance2 <= 0.0f && distance1 > 0.0f )
		{
			// Vertex1 is in front, vertex2 is behind of the plane, -> intersection point
			float fraction = distance1 / ( distance1 - distance2 );
			r3Vec3 position = r3MulAdd( vertex1.position, fraction, r3Sub( vertex2.position, vertex1.position ) );

			// Keep intersection point and adjust incoming edge
			r3ClipVertex vertex;
			vertex.position = position;
			vertex.separation = r3PlaneSeparation( refPlane, position );
			vertex.pair = vertex1.pair;
			vertex.pair.owner1 = r3_featureShapeA;
			vertex.pair.index1 = (uint8_t)edge;
			out[outCount] = vertex;
			outCount += 1;

			// And also keep vertex2
			out[outCount] = vertex2;
			outCount += 1;
		}

		// Keep vertex2 as starting vertex for next edge
		vertex1 = vertex2;
		distance1 = distance2;
	}

	R3_VALIDATE( r3ValidatePolygon( out, outCount ) );

	return outCount;
}
