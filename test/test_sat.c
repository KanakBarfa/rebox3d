// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "manifold.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <float.h>
#include <math.h>

static const float kRoot2 = 1.41421356f;
static const r3Vec3 kAxisY = { 0.0f, 1.0f, 0.0f };
static const r3Vec3 kAxisZ = { 0.0f, 0.0f, 1.0f };

// r3ComputeCosSin is a coarse rational approximation, so the fixtures build their rotations from
// libm to keep the analytic edge and face positions exact.
static r3Quat ExactQuat( r3Vec3 axis, float radians )
{
	float half = 0.5f * radians;
	float s = sinf( half );
	return (r3Quat){ { s * axis.x, s * axis.y, s * axis.z }, cosf( half ) };
}

static r3Transform ExactRotation( r3Vec3 axis, float radians )
{
	return (r3Transform){ r3Vec3_zero, ExactQuat( axis, radians ) };
}

// Directed separation along a unit axis n pointing from A to B. Positive means B clears A along n.
// This is the projection gap min over B minus max over A, which is exactly what a valid separating
// axis measures, so the winning face or edge axis must reproduce it.
static float SepAlong( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, r3Vec3 n )
{
	const r3Vec3* pointsA = r3GetHullPoints( hullA );
	float maxA = -FLT_MAX;
	for ( int i = 0; i < hullA->vertexCount; ++i )
	{
		maxA = r3MaxFloat( maxA, r3Dot( n, pointsA[i] ) );
	}

	const r3Vec3* pointsB = r3GetHullPoints( hullB );
	float minB = FLT_MAX;
	for ( int i = 0; i < hullB->vertexCount; ++i )
	{
		minB = r3MinFloat( minB, r3Dot( n, r3TransformPoint( xfB, pointsB[i] ) ) );
	}

	return minB - maxA;
}

static void TryAxis( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, r3Vec3 n, float* best,
					 r3Vec3* bestNormal )
{
	float s = SepAlong( hullA, hullB, xfB, n );
	if ( s > *best )
	{
		*best = s;
		*bestNormal = n;
	}
}

// Brute force SAT. The maximum separation over every face normal and every edge cross product is
// the true answer the SIMD query has to match. Each undirected axis is tried both ways so the
// winner comes out oriented from A to B with no sign bookkeeping.
static float OracleSeparation( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, r3Vec3* outNormal )
{
	float best = -FLT_MAX;
	r3Vec3 bestNormal = { 0.0f, 0.0f, 0.0f };

	const r3Plane* planesA = r3GetHullPlanes( hullA );
	for ( int i = 0; i < hullA->faceCount; ++i )
	{
		TryAxis( hullA, hullB, xfB, planesA[i].normal, &best, &bestNormal );
		TryAxis( hullA, hullB, xfB, r3Neg( planesA[i].normal ), &best, &bestNormal );
	}

	const r3Plane* planesB = r3GetHullPlanes( hullB );
	for ( int i = 0; i < hullB->faceCount; ++i )
	{
		r3Vec3 n = r3RotateVector( xfB.q, planesB[i].normal );
		TryAxis( hullA, hullB, xfB, n, &best, &bestNormal );
		TryAxis( hullA, hullB, xfB, r3Neg( n ), &best, &bestNormal );
	}

	const r3HullHalfEdge* edgesA = r3GetHullEdges( hullA );
	const r3Vec3* pointsA = r3GetHullPoints( hullA );
	const r3HullHalfEdge* edgesB = r3GetHullEdges( hullB );
	const r3Vec3* pointsB = r3GetHullPoints( hullB );

	// Half edges are stored as adjacent twin pairs, so the even index and its successor bound one edge.
	for ( int i = 0; i < hullA->edgeCount; i += 2 )
	{
		r3Vec3 dirA = r3Sub( pointsA[edgesA[i + 1].origin], pointsA[edgesA[i].origin] );
		for ( int j = 0; j < hullB->edgeCount; j += 2 )
		{
			r3Vec3 dirB = r3RotateVector( xfB.q, r3Sub( pointsB[edgesB[j + 1].origin], pointsB[edgesB[j].origin] ) );
			r3Vec3 cross = r3Cross( dirA, dirB );

			// Near parallel edges give no useful axis and cannot be the true maximum.
			if ( r3Dot( cross, cross ) < 1e-10f )
			{
				continue;
			}

			cross = r3Normalize( cross );
			TryAxis( hullA, hullB, xfB, cross, &best, &bestNormal );
			TryAxis( hullA, hullB, xfB, r3Neg( cross ), &best, &bestNormal );
		}
	}

	*outNormal = bestNormal;
	return best;
}

// Two axis aligned cubes pushed apart along x. A's plus x face is the separating axis, the gap is
// large enough to trip the speculative early out, and the reference vertex on B is its minus x side.
static int FaceAxisASeparatedTest( void )
{
	r3BoxHull hullA = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3BoxHull hullB = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	r3Transform xfB = { { 1.2f, 0.0f, 0.0f }, r3Quat_identity };
	r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
	r3SeparatingAxis q = r3GetBestAxis( &aq );

	ENSURE( q.type == r3_faceAxisA );
	ENSURE_SMALL( q.separation - 0.2f, 1e-5f );
	ENSURE_SMALL( q.normal.x - 1.0f, 1e-6f );
	ENSURE_SMALL( q.normal.y, 1e-6f );
	ENSURE_SMALL( q.normal.z, 1e-6f );

	const r3Plane* planesA = r3GetHullPlanes( &hullA.base );
	ENSURE_SMALL( planesA[q.indexA].normal.x - 1.0f, 1e-6f );

	const r3Vec3* pointsB = r3GetHullPoints( &hullB.base );
	ENSURE_SMALL( pointsB[q.indexB].x + 0.5f, 1e-6f );

	ENSURE_SMALL( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation, 1e-5f );
	return 0;
}

// A yawed 45 degrees about z so all of its faces sit oblique to x. Only B still has a face square to
// the gap, so the reference has to be B's minus x face. This is the case that ties when both hulls
// are aligned, and the tie is what a face A bias would hide.
static int FaceAxisBSeparatedTest( void )
{
	r3BoxHull hullA = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, ExactRotation( kAxisZ, 0.25f * R3_PI ) );
	r3BoxHull hullB = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	float aExtent = 0.5f * kRoot2;
	float gap = 0.2f;
	float d = aExtent + 0.5f + gap;
	r3Transform xfB = { { d, 0.0f, 0.0f }, r3Quat_identity };

	r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
	r3SeparatingAxis q = r3GetBestAxis( &aq );

	ENSURE( q.type == r3_faceAxisB );
	ENSURE_SMALL( q.separation - gap, 1e-5f );
	ENSURE_SMALL( q.normal.x - 1.0f, 1e-5f );
	ENSURE_SMALL( q.normal.y, 1e-5f );
	ENSURE_SMALL( q.normal.z, 1e-5f );

	const r3Plane* planesB = r3GetHullPlanes( &hullB.base );
	ENSURE_SMALL( planesB[q.indexB].normal.x + 1.0f, 1e-5f );

	const r3Vec3* pointsA = r3GetHullPoints( &hullA.base );
	ENSURE_SMALL( pointsA[q.indexA].x - aExtent, 1e-4f );

	ENSURE_SMALL( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation, 1e-4f );
	return 0;
}

// Well beyond the speculative distance the face phase must report the axis and separation without
// running the edge phase. A sign slip in the early out would read as deep overlap.
static int FaceFarSeparatedTest( void )
{
	r3BoxHull hullA = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3BoxHull hullB = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	r3Transform xfB = { { 3.0f, 0.0f, 0.0f }, r3Quat_identity };
	r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
	r3SeparatingAxis q = r3GetBestAxis( &aq );

	ENSURE( q.type == r3_faceAxisA );
	ENSURE_SMALL( q.separation - 2.0f, 1e-5f );
	ENSURE_SMALL( q.normal.x - 1.0f, 1e-6f );

	r3Vec3 oracleNormal;
	float oracleSep = OracleSeparation( &hullA.base, &hullB.base, xfB, &oracleNormal );
	ENSURE_SMALL( q.separation - oracleSep, 1e-5f );
	return 0;
}

// The support bias is derived from each hull's AABB, not from an origin assumed to sit inside it. A
// box built far from its own local origin is the case the old diagonal bias got wrong. A is yawed
// and pushed out to x = 5, so the face B query has to run getSupport over vertices clustered near
// x = 5 and still pick the right one.
static int OffsetFaceAxisBTest( void )
{
	float cx = 5.0f;
	r3Transform placeA = { { cx, 0.0f, 0.0f }, ExactQuat( kAxisZ, 0.25f * R3_PI ) };
	r3BoxHull hullA = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, placeA );
	r3BoxHull hullB = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	float aExtent = cx + 0.5f * kRoot2;
	float gap = 0.2f;
	float d = aExtent + 0.5f + gap;
	r3Transform xfB = { { d, 0.0f, 0.0f }, r3Quat_identity };

	r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
	r3SeparatingAxis q = r3GetBestAxis( &aq );

	ENSURE( q.type == r3_faceAxisB );
	ENSURE_SMALL( q.separation - gap, 1e-4f );
	ENSURE_SMALL( q.normal.x - 1.0f, 1e-5f );
	ENSURE_SMALL( q.normal.y, 1e-5f );
	ENSURE_SMALL( q.normal.z, 1e-5f );

	const r3Plane* planesB = r3GetHullPlanes( &hullB.base );
	ENSURE_SMALL( planesB[q.indexB].normal.x + 1.0f, 1e-5f );

	const r3Vec3* pointsA = r3GetHullPoints( &hullA.base );
	ENSURE_SMALL( pointsA[q.indexA].x - aExtent, 1e-4f );

	r3Vec3 oracleNormal;
	float oracleSep = OracleSeparation( &hullA.base, &hullB.base, xfB, &oracleNormal );
	ENSURE_SMALL( q.separation - oracleSep, 1e-4f );
	ENSURE_SMALL( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation, 1e-4f );
	return 0;
}

// Cube A yawed 45 about y presents an edge along y at x = h*root2. Cube B rolled 45 about z presents
// an edge along z at x = -h*root2. Sliding B along x makes those edges the closest features, so the
// axis is x and the separation is d - root2. The sweep straddles contact into overlap while staying
// under the speculative distance, so no face axis can short circuit the edge phase. The overlap rows
// pin the maximum separation, which is where a premature edge early out shows up.
static int EdgePairSweepTest( void )
{
	r3BoxHull hullA = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, ExactRotation( kAxisY, 0.25f * R3_PI ) );
	r3BoxHull hullB = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, ExactRotation( kAxisZ, 0.25f * R3_PI ) );

	float distances[] = { 1.43f, 1.42f, kRoot2, 1.40f, 1.38f, 1.35f, 1.30f };

	for ( int i = 0; i < ARRAY_COUNT( distances ); ++i )
	{
		float d = distances[i];
		float expected = d - kRoot2;

		r3Transform xfB = { { d, 0.0f, 0.0f }, r3Quat_identity };
		r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
		r3SeparatingAxis q = r3GetBestAxis( &aq );

		ENSURE( q.type == r3_edgePairAxis );
		ENSURE_SMALL( q.separation - expected, 1e-4f );
		ENSURE_SMALL( q.normal.x - 1.0f, 1e-4f );
		ENSURE_SMALL( q.normal.y, 1e-4f );
		ENSURE_SMALL( q.normal.z, 1e-4f );

		// Half edge indices are the even twin of each pair.
		ENSURE( ( q.indexA & 1 ) == 0 );
		ENSURE( ( q.indexB & 1 ) == 0 );

		r3Vec3 oracleNormal;
		float oracleSep = OracleSeparation( &hullA.base, &hullB.base, xfB, &oracleNormal );
		ENSURE_SMALL( q.separation - oracleSep, 1e-4f );
		ENSURE_SMALL( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation, 1e-4f );
	}

	return 0;
}

static uint32_t g_seed = 987654321u;

static float NextFloat( float lower, float upper )
{
	g_seed = 1664525u * g_seed + 1013904223u;
	float t = (float)( g_seed >> 8 ) / (float)( 1 << 24 );
	return lower + t * ( upper - lower );
}

static r3Vec3 NextDirection( void )
{
	r3Vec3 v = { NextFloat( -1.0f, 1.0f ), NextFloat( -1.0f, 1.0f ), NextFloat( -1.0f, 1.0f ) };
	return r3Normalize( v );
}

// A wide net over randomly oriented box pairs, from clearly separated to deep overlap. The brute
// force oracle is the source of truth. Whatever axis the query returns it must be a unit vector that
// reproduces its own separation, it must not exceed the true maximum, and it must not fall short of
// it. The short fall bound is what a suboptimal edge pick trips. Thin boxes are mixed in because a
// crossed pair of long edges stays the axis of minimum penetration even deep in overlap, which is
// the hardest case for the edge phase.
static int SeparatingAxisOracleTest( void )
{
	g_seed = 987654321u;

	int separated = 0;
	int penetrating = 0;
	int edgeWins = 0;
	float worstBandShortfall = 0.0f;
	float worstExcess = 0.0f;

	for ( int i = 0; i < 4000; ++i )
	{
		r3Vec3 halfA, halfB;
		float reach;

		if ( i & 1 )
		{
			// Thin crossed beams driven into deep overlap.
			halfA = (r3Vec3){ NextFloat( 1.0f, 1.6f ), NextFloat( 0.08f, 0.15f ), NextFloat( 0.08f, 0.15f ) };
			halfB = (r3Vec3){ NextFloat( 1.0f, 1.6f ), NextFloat( 0.08f, 0.15f ), NextFloat( 0.08f, 0.15f ) };
			reach = NextFloat( 0.0f, 0.4f );
		}
		else
		{
			// Chunky boxes across the whole separated to overlapping range.
			halfA = (r3Vec3){ NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ) };
			halfB = (r3Vec3){ NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ) };
			reach = NextFloat( 0.0f, 1.7f );
		}

		// Rotate A in place so it stays centered on the origin, which keeps the support bias valid.
		r3BoxHull hullA =
			r3MakeTransformedBoxHull( halfA.x, halfA.y, halfA.z, ExactRotation( NextDirection(), NextFloat( 0.0f, R3_PI ) ) );
		r3BoxHull hullB = r3MakeBoxHull( halfB.x, halfB.y, halfB.z );

		r3Transform xfB = { r3MulSV( reach, NextDirection() ), ExactQuat( NextDirection(), NextFloat( 0.0f, R3_PI ) ) };

		r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
		r3SeparatingAxis q = r3GetBestAxis( &aq );

		r3Vec3 oracleNormal;
		float oracleSep = OracleSeparation( &hullA.base, &hullB.base, xfB, &oracleNormal );

		ENSURE_SMALL( r3Length( q.normal ) - 1.0f, 1e-3f );
		ENSURE_SMALL( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation, 2e-3f );

		worstExcess = r3MaxFloat( worstExcess, q.separation - oracleSep );

		// Never overstate the true maximum. This holds on every path since the reported axis is real.
		ENSURE( q.separation <= oracleSep + 2e-3f );

		// The scan stops at the first axis that clears the speculative band, so a widely separated pair
		// reports some separating axis rather than the deepest one. That is all the collide path needs,
		// since past the band it drops the pair either way. Inside the band nothing stops the scan, so
		// the result there is the exhaustive maximum, and that is what a manifold gets built from.
		if ( q.separation <= R3_SPECULATIVE_DISTANCE )
		{
			worstBandShortfall = r3MaxFloat( worstBandShortfall, oracleSep - q.separation );

			// A suboptimal axis pick lands a discrete step below the true maximum. The bound sits well
			// under that step yet clear of the edge normalization noise floor near 6e-4.
			ENSURE( q.separation >= oracleSep - 4e-3f );
		}

		if ( oracleSep > 0.0f )
		{
			separated += 1;
		}
		else
		{
			penetrating += 1;
		}

		if ( q.type == r3_edgePairAxis )
		{
			edgeWins += 1;
		}
	}

	printf( "    oracle: separated=%d penetrating=%d edgeWins=%d worstBandShortfall=%.2e worstExcess=%.2e\n", separated,
			penetrating, edgeWins, worstBandShortfall, worstExcess );

	// The sweep has to cover both regimes and actually drive the edge path.
	ENSURE( separated > 100 );
	ENSURE( penetrating > 100 );
	ENSURE( edgeWins > 20 );
	return 0;
}

// The oracle over hulls whose vertices sit far from their own local origin, which the AABB based
// bias must handle. Half the pairs offset A in its own frame, half offset B, and B is placed so the
// two centers land near each other across the separated to overlapping range. Any bias that assumed
// the origin was inside the hull would pick the wrong support and blow the separation.
static int OffsetHullOracleTest( void )
{
	g_seed = 24681012u;

	int separated = 0;
	int penetrating = 0;
	int edgeWins = 0;
	float worstBandShortfall = 0.0f;
	float worstExcess = 0.0f;
	float worstConsistency = 0.0f;

	for ( int i = 0; i < 3000; ++i )
	{
		r3Vec3 halfA = { NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ) };
		r3Vec3 halfB = { NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ), NextFloat( 0.3f, 0.8f ) };

		r3Vec3 offset = r3MulSV( NextFloat( 2.0f, 6.0f ), NextDirection() );
		float reach = NextFloat( 0.0f, 1.7f );
		r3Vec3 dir = NextDirection();

		r3BoxHull hullA;
		r3BoxHull hullB;
		r3Transform xfB;

		if ( i & 1 )
		{
			// A carries the offset in its own frame. B is centered and dropped near A's center.
			r3Transform placeA = { offset, ExactQuat( NextDirection(), NextFloat( 0.0f, R3_PI ) ) };
			hullA = r3MakeTransformedBoxHull( halfA.x, halfA.y, halfA.z, placeA );
			hullB = r3MakeBoxHull( halfB.x, halfB.y, halfB.z );
			xfB = (r3Transform){ r3MulAdd( offset, reach, dir ), ExactQuat( NextDirection(), NextFloat( 0.0f, R3_PI ) ) };
		}
		else
		{
			// B carries the offset in its own frame. Place it so its world center lands near the origin.
			r3Quat qB = ExactQuat( NextDirection(), NextFloat( 0.0f, R3_PI ) );
			hullA = r3MakeBoxHull( halfA.x, halfA.y, halfA.z );
			hullB = r3MakeOffsetBoxHull( halfB.x, halfB.y, halfB.z, offset );
			xfB = (r3Transform){ r3Sub( r3MulSV( reach, dir ), r3RotateVector( qB, offset ) ), qB };
		}

		r3AxisQuery aq = r3ComputeSeparatingAxis( &hullA.base, &hullB.base, xfB, true );
		r3SeparatingAxis q = r3GetBestAxis( &aq );

		r3Vec3 oracleNormal;
		float oracleSep = OracleSeparation( &hullA.base, &hullB.base, xfB, &oracleNormal );

		float consistency = r3AbsFloat( SepAlong( &hullA.base, &hullB.base, xfB, q.normal ) - q.separation );
		worstConsistency = r3MaxFloat( worstConsistency, consistency );
		worstExcess = r3MaxFloat( worstExcess, q.separation - oracleSep );

		// Consistency is the sharp bias check: a wrong support pick on an offset hull would throw the
		// returned normal off its own separation by a vertex spacing, not a noise floor. It holds on
		// every path, early out or not, so it stays unconditional. The oracle bounds are looser since
		// differencing coordinates out at radius six costs a few more digits.
		ENSURE_SMALL( r3Length( q.normal ) - 1.0f, 1e-3f );
		ENSURE( consistency < 1e-3f );
		ENSURE( q.separation <= oracleSep + 3e-3f );

		// Only the in band result feeds a manifold, and only there does the scan run to completion.
		if ( q.separation <= R3_SPECULATIVE_DISTANCE )
		{
			worstBandShortfall = r3MaxFloat( worstBandShortfall, oracleSep - q.separation );
			ENSURE( q.separation >= oracleSep - 8e-3f );
		}

		if ( oracleSep > 0.0f )
		{
			separated += 1;
		}
		else
		{
			penetrating += 1;
		}

		if ( q.type == r3_edgePairAxis )
		{
			edgeWins += 1;
		}
	}

	printf(
		"    offset: separated=%d penetrating=%d edgeWins=%d worstBandShortfall=%.2e worstExcess=%.2e worstConsistency=%.2e\n",
		separated, penetrating, edgeWins, worstBandShortfall, worstExcess, worstConsistency );

	ENSURE( separated > 100 );
	ENSURE( penetrating > 100 );
	ENSURE( edgeWins > 20 );
	return 0;
}

int SeparatingAxisTest( void )
{
	RUN_SUBTEST( FaceAxisASeparatedTest );
	RUN_SUBTEST( FaceAxisBSeparatedTest );
	RUN_SUBTEST( FaceFarSeparatedTest );
	RUN_SUBTEST( OffsetFaceAxisBTest );
	RUN_SUBTEST( EdgePairSweepTest );
	RUN_SUBTEST( SeparatingAxisOracleTest );
	RUN_SUBTEST( OffsetHullOracleTest );

	return 0;
}
