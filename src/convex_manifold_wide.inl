// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "algorithm.h"
#include "hull.h"
#include "manifold.h"
#include "shape.h"
#include "simd.h"
#include "simd_wide.h"

_Static_assert( R3_SIMD_WIDTH <= R3_HULL_SOA_PADDING, "hull SoA padding must cover the SIMD width" );

static inline int r3RoundUpToSIMDWidth( int count )
{
	return ( count + R3_SIMD_WIDTH - 1 ) & ~( R3_SIMD_WIDTH - 1 );
}

// Transform a SoA point/normal stream (already split into X/Y/Z) by out = -(R*v (+t)).
// The inputs come straight from the hull's stored SoA arrays, so there's no transpose here.
static inline void r3NegativeTransformFromSoA( r3Matrix3 R, r3Vec3 p, const float* inX, const float* inY, const float* inZ, int n,
											   float* outX, float* outY, float* outZ, bool isPoint )
{
	// row-column
	r3Vec3W r0 = { r3SplatW( R.cx.x ), r3SplatW( R.cy.x ), r3SplatW( R.cz.x ) };
	r3Vec3W r1 = { r3SplatW( R.cx.y ), r3SplatW( R.cy.y ), r3SplatW( R.cz.y ) };
	r3Vec3W r2 = { r3SplatW( R.cx.z ), r3SplatW( R.cy.z ), r3SplatW( R.cz.z ) };

	r3Vec3W t = { r3ZeroW(), r3ZeroW(), r3ZeroW() };
	if ( isPoint )
	{
		t = r3SplatVW( p );
	}

	for ( int i = 0; i < n; i += R3_SIMD_WIDTH )
	{
		r3Vec3W v = r3LoadVW( inX + i, inY + i, inZ + i );

		// Rotate one vector per lane
		r3Vec3W out = { r3DotW( r0, v ), r3DotW( r1, v ), r3DotW( r2, v ) };

		if ( isPoint )
		{
			out = r3AddVW( out, t );
		}

		r3StoreVW( outX + i, outY + i, outZ + i, r3NegVW( out ) );
	}
}

_Static_assert( R3_MAX_HULL_VERTICES == 128, "must be 128" );

#define R3_HULL_BIT_COUNT 7

// SIMD support point calculation using a SoA vertex array padded with repeats of the first vertex
// to a multiple of 8.
//
// This minimizes (bias - dot), where the caller is expected to provide a bias that makes this always positive.
// It can be direction dependent. The bias should be just big enough to ensure the value is positive because
// an excessive bias causes a precision loss in the support calculation.
//
// The vertex index is embedded in the low R3_HULL_BIT_COUNT mantissa bits of the value. By minimizing a value that
// is always positive, the minimum carries the smallest index so that padded SoA values will never win. This is the
// purpose of using the bias instead of maximizing the dot directly.
//
// The support is then recomputed exactly as dot(normal, vertex), without the embedded index.
// todo consider using this for GJK
static inline void r3GetSupportWide( r3Vec3 normal, const float* vx, const float* vy, const float* vz, int n, float bias,
									 float* support, int* vertexIndex )
{
	const r3Vec3W normalW = r3SplatVW( normal );
	const r3FloatW biasV = r3SplatW( bias );

	// Start the minimum at a large value.
	r3FloatW minValue = r3SplatW( INFINITY );

	// Tail lanes hold vertex 0 with index bits >= vertexCount, so they never become the min value.
	for ( int i = 0; i < n; i += R3_SIMD_WIDTH )
	{
		r3Vec3W v = r3LoadVW( vx + i, vy + i, vz + i );
		r3FloatW d = r3DotW( normalW, v );

		// This is always positive.
		r3FloatW value = r3SubW( biasV, d );
		r3FloatW augmentedValue = r3EmbedIndexW( value, i, R3_HULL_BIT_COUNT );
		minValue = r3MinW( minValue, augmentedValue );
	}

	// One horizontal min, the winning lane's value and index bits ride through.
	int vi = r3MinIndexW( minValue, R3_HULL_BIT_COUNT );

	// Exact support for the chosen vertex.
	*vertexIndex = vi;

	// Dot product
	*support = normal.x * vx[vi] + normal.y * vy[vi] + normal.z * vz[vi];
}

static inline float r3GetFaceSeparation( r3Vec3 direction, float planeSeparation, const float* vx, const float* vy,
										 const float* vz, int n, r3Vec3 center, r3Vec3 extents, int* vertexIndex )
{
	float bias = r3Dot( direction, center ) + 1.0625f * r3Dot( r3Abs( direction ), extents );
	float support;
	r3GetSupportWide( direction, vx, vy, vz, n, bias, &support, vertexIndex );
	return planeSeparation - support;
}

// Wide dot(n, d) for all face normals n of the hull, padded to the SIMD width.
static inline void r3GetFaceDots( const r3HullData* hull, r3Vec3 d, float* dots )
{
	int faceStride = r3GetHullSoaStride( hull->faceCount );
	const float* nx = r3GetHullSoaNormals( hull );
	const float* ny = nx + faceStride;
	const float* nz = ny + faceStride;

	r3Vec3W dW = r3SplatVW( d );

	int wideFaceCount = r3RoundUpToSIMDWidth( hull->faceCount );
	for ( int i = 0; i < wideFaceCount; i += R3_SIMD_WIDTH )
	{
		// dot product per lane
		r3FloatW m = r3DotW( r3LoadVW( nx + i, ny + i, nz + i ), dW );
		r3StoreW( dots + i, m );
	}
}

#define R3_PARALLEL_TOL 1e-4f

// Inscribed sphere edge test. https://box2d.org/posts/2026/09/inscribed-spheres/
// The implementation here is a mix of the versions from Cairn Overturf and Dirk Gregorius:
// https://gist.github.com/cairnc/dee7a2866da0709f2d9a77b6493b57b5
// https://gist.github.com/dgregorius/e6751b5c00937cd21af63cba3c53c861
// This benchmarks faster than the version from the blog post.
static inline int r3TestEdgeCandidateSorted( float a1, float a2, float c, float bound )
{
	// We want to maximize
	//
	//   f(t) = dot(d, nlerp(n1, n2, t))
	//
	// over t in [0, 1], where
	//
	//   a1 = dot(n1, d)
	//   a2 = dot(n2, d)
	//   c  = dot(n1, n2).
	//
	// The maximum can occur either at an endpoint or at an interior
	// critical point where f'(t) = 0.

	// Since the endpoint values are a1 and a2, only the larger endpoint
	// needs to be tested against the bound.
	float hi = r3MaxFloat( a1, a2 );
	float lo = r3MinFloat( a1, a2 );
	int exterior = hi >= bound;

	// Differentiating f(t) gives
	//
	//           a2 - c*a1 - (1 - c)*(a1 + a2)*t
	//   f'(t) = --------------------------------------
	//           ((1 - t)^2 + t^2 + 2*c*t*(1 - t))^(3/2)
	//
	// The denominator is positive and the numerator is linear in t.
	// An interior maximum therefore requires
	//
	//   f'(0) >= 0  ->  a2 >= c*a1
	//   f'(1) <= 0  ->  a1 >= c*a2.
	//
	// After sorting these become
	//
	//   hi >= c*lo
	//   lo >= c*hi.
	//
	// The second is always the stricter condition since
	//
	//   (hi - c*lo) - (lo - c*hi)
	//       = (1 + c)*(hi - lo) >= 0.
	//
	// Thus both conditions reduce to u >= 0.
	float u = lo - c * hi;
	int maxIsInterior = u >= 0.0f;

	// Solving f'(t) = 0 and evaluating f(t) at tmax gives
	//
	//   f(tmax)^2 =
	//       (a1^2 + a2^2 - 2*c*a1*a2) / (1 - c^2).
	//
	// After sorting,
	//
	//   hi^2 + lo^2 - 2*c*hi*lo
	//       = hi^2*(1 - c^2) + u^2.
	//
	// Let s = 1 - c^2 and rearrange f(tmax) >= bound:
	//
	//   u^2 >= (bound^2 - hi^2)*s.
	float s = 1.0f - c * c;
	float boundTerm = ( bound - hi ) * ( bound + hi );
	float lhs = u * u;
	float rhs = boundTerm * s;
	int maxBeatsBound = lhs >= rhs;

	// The interior expression contains 1 - c^2 in its denominator.
	// When this approaches zero the arc is degenerate or ill-conditioned,
	// so conservatively keep the edge as a candidate.
	int nearlyParallel = s < R3_PARALLEL_TOL;

	int interior = maxIsInterior & ( maxBeatsBound | nearlyParallel );

	return exterior | interior;
}

// dot(n, otherCenter) - offset for all faces of the hull, padded to the SIMD width.
static inline void r3GetFacePlaneSeparations( const r3HullData* hull, r3Vec3 otherCenter, float* separations )
{
	r3GetFaceDots( hull, otherCenter, separations );

	const r3Plane* planes = r3GetHullPlanes( hull );
	int faceCount = hull->faceCount;
	for ( int i = 0; i < faceCount; ++i )
	{
		separations[i] -= planes[i].offset;
	}
}

// The number of edge pair tests needed to make the extra culling pass worthwhile.
#define R3_EDGE_PROBE_MIN_TESTS 10

// Re-test edge candidates against the plane separations of a probe point on the other hull
static inline int r3FilterEdgeCandidates( const r3HullData* hull, const float* planeSeparations, float bound, int* edgeIndices,
										  int count )
{
	const r3HullHalfEdge* halfEdges = r3GetHullEdges( hull );
	const float* cosines = r3GetHullEdgeCosines( hull );
	int keptCount = 0;

	for ( int k = 0; k < count; ++k )
	{
		int i = edgeIndices[k];
		int i1 = halfEdges[i].face;
		int i2 = halfEdges[i + 1].face;
		float c = cosines[i >> 1];
		edgeIndices[keptCount] = i;
		keptCount += r3TestEdgeCandidateSorted( planeSeparations[i1], planeSeparations[i2], c, bound );
	}

	return keptCount;
}

// Temporary abbreviations for convenience.
#define NE ( R3_MAX_HULL_EDGES + R3_SIMD_WIDTH )
#define NF ( R3_MAX_HULL_FACES + R3_SIMD_WIDTH )
#define NV ( R3_MAX_HULL_VERTICES + R3_SIMD_WIDTH )

// SIMD separating axis test based on an implementation developed by Cairn Overturf.
// See his article: https://cairnc.github.io/posts/improvements-to-the-separating-axis/
r3AxisQuery R3_WIDE( r3ComputeSeparatingAxis )( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB,
												bool earlyReturn )
{
	r3Matrix3 R = r3MakeMatrixFromQuat( xfB.q );
	r3Matrix3 invR = r3Transpose( R );

	float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	r3AxisQuery res = {
		.faceA =
			{
				.normal = r3Vec3_zero,
				.separation = -INFINITY,
				.indexA = R3_NULL_INDEX,
				.indexB = R3_NULL_INDEX,
				.type = r3_faceAxisA,
			},
		.faceB =
			{
				.normal = r3Vec3_zero,
				.separation = -INFINITY,
				.indexA = R3_NULL_INDEX,
				.indexB = R3_NULL_INDEX,
				.type = r3_faceAxisB,
			},
		.edge =
			{
				.normal = r3Vec3_zero,
				.separation = -INFINITY,
				.indexA = R3_NULL_INDEX,
				.indexB = R3_NULL_INDEX,
				.type = r3_edgePairAxis,
			},
		.separatedFeature = r3_invalidAxis,
	};

	int faceCountA = hullA->faceCount;
	const r3Plane* planesA = r3GetHullPlanes( hullA );

	int vertexStrideB = r3GetHullSoaStride( hullB->vertexCount );
	const float* vxB = r3GetHullSoaVertices( hullB );
	const float* vyB = vxB + vertexStrideB;
	const float* vzB = vyB + vertexStrideB;
	int wideVertexCountB = r3RoundUpToSIMDWidth( hullB->vertexCount );

	r3Vec3 cB = r3AABB_Center( hullB->aabb );
	r3Vec3 hB = r3AABB_Extents( hullB->aabb );

	// The hulls have a precomputed inner radius and centroid.
	// A given axis cannot achieve a separation larger than:
	// dot(axis, centerB - centerA) - innerRadiusA - innerRadiusB
	// So this is the upper bound for the separation of a candidate axis.
	// An axis can be skipped if it has an upper bound that is less than the current
	// best separation. This lets me skip many of the candidates without computing
	// support points.

	r3Vec3 deltaCenter = r3Sub( r3Add( r3MulMV( R, hullB->center ), xfB.p ), hullA->center );
	float centerDistance = r3Length( deltaCenter );
	float radius = hullA->innerRadius + hullB->innerRadius;

	// Adjust the radius to ensure the best axis isn't skipped.
	float radiusBound = radius - ( R3_LINEAR_SLOP + 0.001f * ( centerDistance + radius ) );

	// Compute dot(normalA, centerDelta) for all face normals of hullA.
	_Alignas( R3_WIDE_ALIGNMENT ) float dotA[NF];
	r3GetFaceDots( hullA, deltaCenter, dotA );

	// Find the face of hullA that most aligns with centerDelta.
	int seedIndexA = 0;
	float maxDotA = dotA[0];
	for ( int i = 1; i < faceCountA; ++i )
	{
		if ( dotA[i] > maxDotA )
		{
			maxDotA = dotA[i];
			seedIndexA = i;
		}
	}

	// Use the seed to get a lower bound on the separation for the faces of hullA.
	float floorA = -INFINITY;
	float seedSeparationA = -INFINITY;
	int seedVertexB = 0;
	if ( earlyReturn )
	{
		r3Plane plane = planesA[seedIndexA];
		r3Vec3 direction = r3Neg( r3MulMV( invR, plane.normal ) );
		float planeSeparation = r3Dot( plane.normal, xfB.p ) - plane.offset;
		seedSeparationA = r3GetFaceSeparation( direction, planeSeparation, vxB, vyB, vzB, wideVertexCountB, cB, hB, &seedVertexB );
		floorA = r3MinFloat( seedSeparationA, speculativeDistance );
	}

	// Test A's face planes against B's vertices.
	for ( int i = 0; i < faceCountA; ++i )
	{
		// The bound offset ensures the seed will be evaluated.
		if ( dotA[i] - radiusBound < r3MaxFloat( floorA, res.faceA.separation ) )
		{
			continue;
		}

		r3Plane plane = planesA[i];
		int vertexIndex = seedVertexB;
		float separation = seedSeparationA;

		// Avoid recomputing the seed face separation.
		if ( earlyReturn == false || i != seedIndexA )
		{
			r3Vec3 direction = r3Neg( r3MulMV( invR, plane.normal ) );
			float planeSeparation = r3Dot( plane.normal, xfB.p ) - plane.offset;
			separation = r3GetFaceSeparation( direction, planeSeparation, vxB, vyB, vzB, wideVertexCountB, cB, hB, &vertexIndex );
		}

		if ( separation > res.faceA.separation )
		{
			res.faceA.normal = plane.normal;
			res.faceA.separation = separation;
			res.faceA.indexA = i;
			res.faceA.indexB = vertexIndex;
			if ( separation > speculativeDistance && earlyReturn )
			{
				res.separatedFeature = r3_faceAxisA;
				return res;
			}
		}
	}

	R3_VALIDATE( res.faceA.indexA != R3_NULL_INDEX );

	int faceCountB = hullB->faceCount;
	const r3Plane* planesB = r3GetHullPlanes( hullB );

	int vertexStrideA = r3GetHullSoaStride( hullA->vertexCount );
	const float* vxA = r3GetHullSoaVertices( hullA );
	const float* vyA = vxA + vertexStrideA;
	const float* vzA = vyA + vertexStrideA;
	int wideVertexCountA = r3RoundUpToSIMDWidth( hullA->vertexCount );

	r3Vec3 cA = r3AABB_Center( hullA->aabb );
	r3Vec3 hA = r3AABB_Extents( hullA->aabb );

	// Similarly, find the face of hullB that most aligns with the vector pointing from centerB to centerA.
	_Alignas( R3_WIDE_ALIGNMENT ) float dotB[NF];
	r3GetFaceDots( hullB, r3Neg( r3MulMV( invR, deltaCenter ) ), dotB );

	int seedIndexB = 0;
	float maxDotB = dotB[0];
	for ( int i = 1; i < faceCountB; ++i )
	{
		if ( dotB[i] > maxDotB )
		{
			maxDotB = dotB[i];
			seedIndexB = i;
		}
	}

	// Get a lower bound on the separation for the faces of hullB.
	float floorB = -INFINITY;
	float seedSeparationB = -INFINITY;
	int seedVertexA = 0;
	if ( earlyReturn )
	{
		r3Plane plane = planesB[seedIndexB];
		r3Vec3 direction = r3Neg( r3MulMV( R, plane.normal ) );
		float planeSeparation = r3Dot( direction, xfB.p ) - plane.offset;
		seedSeparationB = r3GetFaceSeparation( direction, planeSeparation, vxA, vyA, vzA, wideVertexCountA, cA, hA, &seedVertexA );

		// Include the floor set by hull A faces.
		floorB = r3MaxFloat( seedSeparationB, res.faceA.separation );
		floorB = r3MinFloat( floorB, speculativeDistance );
	}

	// Test B's face planes against A's vertices.
	for ( int i = 0; i < faceCountB; ++i )
	{
		if ( dotB[i] - radiusBound < r3MaxFloat( floorB, res.faceB.separation ) )
		{
			continue;
		}

		r3Plane plane = planesB[i];
		r3Vec3 direction = r3Neg( r3MulMV( R, plane.normal ) );
		int vertexIndex = seedVertexA;
		float separation = seedSeparationB;

		// Avoid recomputing the seed face separation.
		if ( earlyReturn == false || i != seedIndexB )
		{
			float planeSeparation = r3Dot( direction, xfB.p ) - plane.offset;
			separation = r3GetFaceSeparation( direction, planeSeparation, vxA, vyA, vzA, wideVertexCountA, cA, hA, &vertexIndex );
		}

		if ( separation > res.faceB.separation )
		{
			res.faceB.normal = direction;
			res.faceB.separation = separation;
			res.faceB.indexA = vertexIndex;
			res.faceB.indexB = i;
			if ( separation > speculativeDistance && earlyReturn )
			{
				res.separatedFeature = r3_faceAxisB;
				return res;
			}
		}
	}

	// Transform B into A's space once, into SoA arrays. Extra space so tail can be set to zero.
	_Static_assert( ( R3_MAX_HULL_EDGES & ( R3_SIMD_WIDTH - 1 ) ) == 0, "must be multiple of SIMD width" );
	_Static_assert( ( R3_MAX_HULL_FACES & ( R3_HULL_SOA_PADDING - 1 ) ) == 0, "must be multiple of hull SoA padding" );
	_Static_assert( ( R3_MAX_HULL_VERTICES & ( R3_HULL_SOA_PADDING - 1 ) ) == 0, "must be multiple of hull SoA padding" );

	R3_VALIDATE( earlyReturn == false ||
				 centerDistance >= r3MaxFloat( res.faceA.separation, res.faceB.separation ) + radiusBound );

	// Gather edges of A that can feasibly create a separating axis that beats the maximum face separation.
	int halfEdgeCountA = hullA->edgeCount;
	const r3HullHalfEdge* halfEdgesA = r3GetHullEdges( hullA );
	int edgeIndicesA[NE];
	int na = 0;

	int halfEdgeCountB = hullB->edgeCount;
	const r3HullHalfEdge* halfEdgesB = r3GetHullEdges( hullB );
	int edgeIndicesB[R3_MAX_HULL_EDGES];
	int nb = 0;

	float maxFaceSeparation = r3MaxFloat( res.faceA.separation, res.faceB.separation );
	float boundSlack = radius - radiusBound;
	float thresholdA = earlyReturn ? maxFaceSeparation + hullB->innerRadius - boundSlack : -INFINITY;
	float thresholdB = earlyReturn ? maxFaceSeparation + hullA->innerRadius - boundSlack : -INFINITY;

	r3Vec3 centerBinA = r3Add( r3MulMV( R, hullB->center ), xfB.p );
	r3Vec3 centerAinB = r3MulMV( invR, r3Sub( hullA->center, xfB.p ) );

	_Alignas( R3_WIDE_ALIGNMENT ) float planeDotA[NF];
	_Alignas( R3_WIDE_ALIGNMENT ) float planeDotB[NF];
	r3GetFacePlaneSeparations( hullA, centerBinA, planeDotA );
	r3GetFacePlaneSeparations( hullB, centerAinB, planeDotB );

	const float* cosinesA = r3GetHullEdgeCosines( hullA );
	const float* cosinesB = r3GetHullEdgeCosines( hullB );

	for ( int i = 0; i < halfEdgeCountA; i += 2 )
	{
		int i1 = halfEdgesA[i].face;
		int i2 = halfEdgesA[i + 1].face;
		float c = cosinesA[i >> 1];
		edgeIndicesA[na] = i;
		na += r3TestEdgeCandidateSorted( planeDotA[i1], planeDotA[i2], c, thresholdA );
	}

	for ( int i = 0; i < halfEdgeCountB; i += 2 )
	{
		int i1 = halfEdgesB[i].face;
		int i2 = halfEdgesB[i + 1].face;
		float c = cosinesB[i >> 1];
		edgeIndicesB[nb] = i;
		nb += r3TestEdgeCandidateSorted( planeDotB[i1], planeDotB[i2], c, thresholdB );
	}

	// Apply additional culling use the support points for the best face axes.
	// The support vertices of the best faces are points on the other hull, so an edge pair axis cannot
	// have a larger separation than the plane separation of these points over the arc of the edge.
	// This can slow down boxes so skip this if there are not enough edge candidates.
	if ( earlyReturn && nb * ( ( na + 3 ) >> 2 ) >= R3_EDGE_PROBE_MIN_TESTS )
	{
		float probeBound = maxFaceSeparation - ( 0.1f * R3_LINEAR_SLOP + 0.001f * r3AbsFloat( centerDistance + radius ) );

		int vertexB = res.faceA.indexB != R3_NULL_INDEX ? res.faceA.indexB : seedVertexB;
		r3Vec3 probeB = { vxB[vertexB], vyB[vertexB], vzB[vertexB] };
		r3GetFacePlaneSeparations( hullA, r3Add( r3MulMV( R, probeB ), xfB.p ), planeDotA );
		na = r3FilterEdgeCandidates( hullA, planeDotA, probeBound, edgeIndicesA, na );

		int vertexA = res.faceB.indexA != R3_NULL_INDEX ? res.faceB.indexA : seedVertexA;
		r3Vec3 probeA = { vxA[vertexA], vyA[vertexA], vzA[vertexA] };
		r3GetFacePlaneSeparations( hullB, r3MulMV( invR, r3Sub( probeA, xfB.p ) ), planeDotB );
		nb = r3FilterEdgeCandidates( hullB, planeDotB, probeBound, edgeIndicesB, nb );
	}

	if ( na == 0 || nb == 0 )
	{
		// No edge candidates found.
		return res;
	}

	// The alignments below are not necessary, but they don't hurt.

	// B face normals in A space, negated.
	_Alignas( R3_WIDE_ALIGNMENT ) float bFNx[NF];
	_Alignas( R3_WIDE_ALIGNMENT ) float bFNy[NF];
	_Alignas( R3_WIDE_ALIGNMENT ) float bFNz[NF];

	// B vertices in A space, negated.
	_Alignas( R3_WIDE_ALIGNMENT ) float bWx[NV];
	_Alignas( R3_WIDE_ALIGNMENT ) float bWy[NV];
	_Alignas( R3_WIDE_ALIGNMENT ) float bWz[NV];

	int faceStrideB = r3GetHullSoaStride( faceCountB );
	const float* nxB = r3GetHullSoaNormals( hullB );
	const float* nyB = nxB + faceStrideB;
	const float* nzB = nyB + faceStrideB;

	int wideFaceCountB = r3RoundUpToSIMDWidth( faceCountB );
	r3NegativeTransformFromSoA( R, xfB.p, nxB, nyB, nzB, wideFaceCountB, bFNx, bFNy, bFNz, false );
	r3NegativeTransformFromSoA( R, xfB.p, vxB, vyB, vzB, wideVertexCountB, bWx, bWy, bWz, true );

	// Per A edge data, already in A's space so just gathered. n0 and n1 are the two face
	// normals, d the edge vector av1-av0, v0 the first vertex. Tol is the
	// parallel edge tolerance, scaled by the edge length.
	_Alignas( R3_WIDE_ALIGNMENT ) float aN0x[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aN0y[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aN0z[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aN1x[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aN1y[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aN1z[NE];
	// dir = av1 - av0
	_Alignas( R3_WIDE_ALIGNMENT ) float aDx[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aDy[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aDz[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aV0x[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aV0y[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aV0z[NE];
	_Alignas( R3_WIDE_ALIGNMENT ) float aTol[NE];

	float squaredTol = R3_PARALLEL_EDGE_TOL * R3_PARALLEL_EDGE_TOL;
	for ( int k = 0; k < na; ++k )
	{
		const r3HullHalfEdge* edge = halfEdgesA + edgeIndicesA[k];
		const r3HullHalfEdge* twin = edge + 1;

		r3Vec3 A = planesA[edge->face].normal;
		r3Vec3 B = planesA[twin->face].normal;
		aN0x[k] = A.x;
		aN0y[k] = A.y;
		aN0z[k] = A.z;
		aN1x[k] = B.x;
		aN1y[k] = B.y;
		aN1z[k] = B.z;

		int v0 = edge->origin;
		int v1 = twin->origin;

		aDx[k] = vxA[v1] - vxA[v0];
		aDy[k] = vyA[v1] - vyA[v0];
		aDz[k] = vzA[v1] - vzA[v0];
		aV0x[k] = vxA[v0];
		aV0y[k] = vyA[v0];
		aV0z[k] = vzA[v0];

		aTol[k] = squaredTol * ( aDx[k] * aDx[k] + aDy[k] * aDy[k] + aDz[k] * aDz[k] );
	}

	// Zero the tail lanes.
	r3FloatW zero = r3ZeroW();
	r3Vec3W zeroV = { zero, zero, zero };
	r3StoreVW( aN0x + na, aN0y + na, aN0z + na, zeroV );
	r3StoreVW( aN1x + na, aN1y + na, aN1z + na, zeroV );
	r3StoreVW( aDx + na, aDy + na, aDz + na, zeroV );
	r3StoreVW( aV0x + na, aV0y + na, aV0z + na, zeroV );

	r3StoreW( aTol + na, zero );

	float linearSlop = R3_LINEAR_SLOP;

#if defined( R3_SIMD_NONE )

	// The SIMD emulated version of this code is very slow. This is a purely scalar version
	// for platforms that don't have SIMD capability. It is much faster than SIMD emulation.
	// WARNING: this math needs to match the SIMD version for cross platform determinism.

	const float EPS = -linearSlop * linearSlop;

	for ( int j = 0; j < nb; ++j )
	{
		const r3HullHalfEdge* edge = halfEdgesB + edgeIndicesB[j];
		const r3HullHalfEdge* twin = edge + 1;
		int f0 = edge->face;
		int f1 = twin->face;
		int v0 = edge->origin;
		int v1 = twin->origin;

		r3Vec3 C = { bFNx[f0], bFNy[f0], bFNz[f0] };
		r3Vec3 D = { bFNx[f1], bFNy[f1], bFNz[f1] };
		r3Vec3 bv0 = { bWx[v0], bWy[v0], bWz[v0] };
		r3Vec3 bv1 = { bWx[v1], bWy[v1], bWz[v1] };
		r3Vec3 DC = r3Sub( bv1, bv0 );

		for ( int i = 0; i < na; ++i )
		{
			r3Vec3 d = { aDx[i], aDy[i], aDz[i] };

			// CBA = C.dir, DBA = D.dir, where dir = B_x_A
			float CBA = r3Dot( C, d );
			float DBA = r3Dot( D, d );
			if ( CBA * DBA >= EPS )
			{
				continue;
			}

			r3Vec3 n0 = { aN0x[i], aN0y[i], aN0z[i] };
			r3Vec3 n1 = { aN1x[i], aN1y[i], aN1z[i] };

			// ADC = n0.DC, BDC = n1.DC, where DC = D_x_C
			float ADC = r3Dot( n0, DC );
			float BDC = r3Dot( n1, DC );
			if ( ADC * BDC >= EPS || CBA * BDC >= EPS )
			{
				continue;
			}

			// Reject near parallel edges
			float maxCD = r3MaxFloat( CBA * CBA, DBA * DBA );
			if ( maxCD <= aTol[i] )
			{
				continue;
			}

			// t = -CBA / (DBA - CBA)
			float t = -CBA / ( DBA - CBA );

			// normal = lerp(t, C, D) = C + (D-C)*t
			r3Vec3 n = r3MulAdd( C, t, r3Sub( D, C ) );
			float len2 = r3Dot( n, n );

			float inv = 1.0f / sqrtf( len2 );
			n = r3MulSV( inv, n );

			// separation = -dot(normal, av0 + bv0)
			r3Vec3 av0 = { aV0x[i], aV0y[i], aV0z[i] };
			float separation = -r3Dot( r3Add( av0, bv0 ), n );

			if ( separation > res.edge.separation )
			{
				res.edge.normal = n;
				res.edge.separation = separation;

				// Half edge index
				res.edge.indexA = edgeIndicesA[i];
				res.edge.indexB = edgeIndicesB[j];

				if ( separation > speculativeDistance && earlyReturn )
				{
					res.separatedFeature = r3_edgePairAxis;
					return res;
				}
			}
		}
	}

#else

	// This tolerance can skip edges shorter than 1cm.
	const r3FloatW EPS = r3SplatW( -linearSlop * linearSlop );
	const r3FloatW INF = r3SplatW( INFINITY );

	for ( int j = 0; j < nb; ++j )
	{
		const r3HullHalfEdge* edge = halfEdgesB + edgeIndicesB[j];
		const r3HullHalfEdge* twin = edge + 1;
		int f0 = edge->face;
		int f1 = twin->face;
		int v0 = edge->origin;
		int v1 = twin->origin;

		r3Vec3 nC = { bFNx[f0], bFNy[f0], bFNz[f0] };
		r3Vec3 nD = { bFNx[f1], bFNy[f1], bFNz[f1] };
		r3Vec3 pB = { bWx[v0], bWy[v0], bWz[v0] };
		r3Vec3 qB = { bWx[v1], bWy[v1], bWz[v1] };

		const r3Vec3W C = r3SplatVW( nC );
		const r3Vec3W D = r3SplatVW( nD );
		const r3Vec3W DC = r3SplatVW( r3Sub( qB, pB ) );
		const r3Vec3W bv0 = r3SplatVW( pB );

		for ( int i = 0; i < na; i += R3_SIMD_WIDTH )
		{
			r3Vec3W n0 = r3LoadVW( aN0x + i, aN0y + i, aN0z + i );
			r3Vec3W n1 = r3LoadVW( aN1x + i, aN1y + i, aN1z + i );
			r3Vec3W d = r3LoadVW( aDx + i, aDy + i, aDz + i );
			r3Vec3W av0 = r3LoadVW( aV0x + i, aV0y + i, aV0z + i );

			r3FloatW tol = r3LoadW( aTol + i );

			// CBA = C.dir, DBA = D.dir, where dir = B_x_A
			r3FloatW CBA = r3DotW( C, d );
			r3FloatW DBA = r3DotW( D, d );
			// ADC = n0.DC, BDC = n1.DC, where DC = D_x_C
			r3FloatW ADC = r3DotW( n0, DC );
			r3FloatW BDC = r3DotW( n1, DC );

			// Gauss map arc crossing test, CBA*DBA<eps and ADC*BDC<eps and CBA*BDC<eps
			r3FloatW m1 = r3LessThanW( r3MulW( CBA, DBA ), EPS );
			r3FloatW m2 = r3LessThanW( r3MulW( ADC, BDC ), EPS );
			r3FloatW m3 = r3LessThanW( r3MulW( CBA, BDC ), EPS );

			// Reject near parallel edges. The arc lerp is ill conditioned when both of B's normals are nearly
			// perpendicular to edge A, a scale invariant sine threshold relative to the edge length.
			r3FloatW maxCD = r3MaxW( r3MulW( CBA, CBA ), r3MulW( DBA, DBA ) );
			r3FloatW notParallel = r3GreaterThanW( maxCD, tol );
			r3FloatW mask = r3AndW( r3AndW( m1, m2 ), r3AndW( m3, notParallel ) );

			// Most A-edges fail the Gauss test, so skip the divide, sqrt and support work when no
			// lane passed.
			if ( r3AnyTrueW( mask ) == false )
			{
				continue;
			}

			// t = -CBA / (DBA - CBA)
			r3FloatW t = r3DivW( r3NegW( CBA ), r3SubW( DBA, CBA ) );

			// normal = lerp(t, C, D) = C + (D-C)*t
			r3Vec3W n = r3MulAddSVW( C, t, r3SubVW( D, C ) );

			// normalize
			r3FloatW len2 = r3DotW( n, n );
			r3FloatW inv = r3DivW( r3SplatW( 1.0f ), r3SqrtW( len2 ) );
			n = r3MulSVW( inv, n );

			// support = dot(normal, av0 + bv0)
			r3FloatW support = r3DotW( r3AddVW( av0, bv0 ), n );

			// Lanes that fail the Gauss test can never win.
			support = r3BlendW( INF, support, mask );
			r3FloatW separation = r3NegW( support );

			// Test all supports against the running best at once. If none beats it, skip the
			// store and scalar reduction.
			r3FloatW improves = r3GreaterThanW( separation, r3SplatW( res.edge.separation ) );
			if ( r3AnyTrueW( improves ) == false )
			{
				continue;
			}

			_Alignas( R3_WIDE_ALIGNMENT ) float sA[R3_SIMD_WIDTH];
			_Alignas( R3_WIDE_ALIGNMENT ) float nxA[R3_SIMD_WIDTH];
			_Alignas( R3_WIDE_ALIGNMENT ) float nyA[R3_SIMD_WIDTH];
			_Alignas( R3_WIDE_ALIGNMENT ) float nzA[R3_SIMD_WIDTH];
			r3StoreW( sA, separation );
			r3StoreVW( nxA, nyA, nzA, n );

			// Reduce in lane order so ties keep the first edge and the early out takes the first
			// improving support below zero. Padded tail lanes carry +INF support, so they never
			// update or index edges out of range.
			for ( int lane = 0; lane < R3_SIMD_WIDTH; lane++ )
			{
				int ei = i + lane;
				float s = sA[lane];
				if ( s > res.edge.separation )
				{
					res.edge.normal = (r3Vec3){ nxA[lane], nyA[lane], nzA[lane] };
					res.edge.separation = s;

					// Half edge index
					res.edge.indexA = edgeIndicesA[ei];
					res.edge.indexB = edgeIndicesB[j];

					if ( s > speculativeDistance && earlyReturn )
					{
						res.separatedFeature = r3_edgePairAxis;
						return res;
					}
				}
			}
		}
	}
#endif

	return res;
}

#undef NE
#undef NF
#undef NV
