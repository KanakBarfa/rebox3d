// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "distance.h"

#include "math_internal.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

#define R3_MAX_SIMPLEX_VERTICES 4
#define R3_MAX_GJK_ITERATIONS 32

int r3GetProxySupport( const r3ShapeProxy* proxy, r3Vec3 axis )
{
	int count = proxy->count;
	const r3Vec3* points = proxy->points;

	R3_ASSERT( count > 0 );
	R3_ASSERT( points != NULL );

	// We move the first vertex into the origin for improved precision.
	// This is necessary since we don't have shape transforms and
	// vertices can potentially be far away from the origin (large).
	r3Vec3 origin = points[0];
	int maxIndex = 0;
	float maxProjection = 0.0f;

	for ( int index = 1; index < count; ++index )
	{
		// We subtract the first vertex since we are shifting into the origin.
		float projection = r3Dot( axis, r3Sub( points[index], origin ) );
		if ( projection > maxProjection )
		{
			maxIndex = index;
			maxProjection = projection;
		}
	}

	return maxIndex;
}

int r3GetPointSupport( const r3Vec3* points, int count, r3Vec3 axis )
{
	R3_ASSERT( count > 0 );
	R3_ASSERT( points != NULL );

	// We move the first vertex into the origin for improved precision.
	// This is necessary since we don't have shape transforms and
	// vertices can potentially be far away from the origin (large).
	r3Vec3 origin = points[0];
	int maxIndex = 0;
	float maxProjection = 0.0f;

	for ( int index = 1; index < count; ++index )
	{
		// We subtract the first vertex since we are shifting into the origin.
		float projection = r3Dot( axis, r3Sub( points[index], origin ) );
		if ( projection > maxProjection )
		{
			maxIndex = index;
			maxProjection = projection;
		}
	}

	return maxIndex;
}

static void r3BarycentricCoordsEdge( float out[3], r3Vec3 a, r3Vec3 b )
{
	r3Vec3 ab = r3Sub( b, a );

	// Last element is divisor
	float divisor = r3Dot( ab, ab );

	out[0] = r3Dot( b, ab );
	out[1] = -r3Dot( a, ab );
	out[2] = divisor;
}

static void r3BarycentricCoordsTri( float out[4], r3Vec3 a, r3Vec3 b, r3Vec3 c )
{
	r3Vec3 ab = r3Sub( b, a );
	r3Vec3 ac = r3Sub( c, a );

	r3Vec3 bXC = r3Cross( b, c );
	r3Vec3 cXA = r3Cross( c, a );
	r3Vec3 aXB = r3Cross( a, b );

	r3Vec3 abXAc = r3Cross( ab, ac );

	// Last element is divisor
	float divisor = r3Dot( abXAc, abXAc );

	out[0] = r3Dot( bXC, abXAc );
	out[1] = r3Dot( cXA, abXAc );
	out[2] = r3Dot( aXB, abXAc );
	out[3] = divisor;
}

static void r3BarycentricCoordsTet( float out[5], r3Vec3 a, r3Vec3 b, r3Vec3 c, r3Vec3 d )
{
	r3Vec3 ab = r3Sub( b, a );
	r3Vec3 ac = r3Sub( c, a );
	r3Vec3 ad = r3Sub( d, a );

	// Last element is divisor (forced to be positive)
	float divisor = r3ScalarTripleProduct( ab, ac, ad );

	float sign = divisor < 0.0f ? -1.0f : 1.0f;
	out[0] = sign * r3ScalarTripleProduct( b, c, d );
	out[1] = sign * r3ScalarTripleProduct( a, d, c );
	out[2] = sign * r3ScalarTripleProduct( a, b, d );
	out[3] = sign * r3ScalarTripleProduct( a, c, b );
	out[4] = sign * divisor;
}

static float r3GetMetric( const r3Simplex* simplex )
{
	int count = simplex->count;
	R3_ASSERT( 1 <= count && count <= 4 );

	const r3SimplexVertex* vertices = simplex->vertices;

	switch ( count )
	{
		case 1:
		{
			return 0.0f;
		}

		case 2:
		{
			r3Vec3 a = vertices[0].w;
			r3Vec3 b = vertices[1].w;
			return r3Distance( a, b );
		}

		case 3:
		{
			r3Vec3 a = vertices[0].w;
			r3Vec3 b = vertices[1].w;
			r3Vec3 c = vertices[2].w;
			return r3Length( r3Cross( r3Sub( b, a ), r3Sub( c, a ) ) ) / 2.0f;
		}

		case 4:
		{
			r3Vec3 a = vertices[0].w;
			r3Vec3 b = vertices[1].w;
			r3Vec3 c = vertices[2].w;
			r3Vec3 d = vertices[3].w;
			return r3ScalarTripleProduct( r3Sub( b, a ), r3Sub( c, a ), r3Sub( d, a ) ) / 6.0f;
		}

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}

	return 0.0f;
}

static void r3WriteCache( r3SimplexCache* cache, const r3Simplex* simplex )
{
	int count = simplex->count;
	cache->metric = r3GetMetric( simplex );
	cache->count = (uint16_t)count;
	for ( int index = 0; index < count; ++index )
	{
		cache->indexA[index] = (uint8_t)simplex->vertices[index].indexA;
		cache->indexB[index] = (uint8_t)simplex->vertices[index].indexB;
	}
}

static bool r3SolveSimplex2( r3Simplex* simplex )
{
	r3SimplexVertex* vs = simplex->vertices;
	R3_ASSERT( simplex->count == 2 );

	// Vertex regions
	//float wAB[3];

	r3Vec3 a = vs[0].w;
	r3Vec3 b = vs[1].w;
	r3Vec3 ab = r3Sub( b, a );

	// Last element is divisor
	float divisor = r3Dot( ab, ab );

	float u = r3Dot( b, ab );
	float v = -r3Dot( a, ab );
	//wAB[2] = divisor;

	// V( A )
	if ( v <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0].a = 1.0f;

		return true;
	}

	// V( B )
	if ( u <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = vs[1];
		vs[0].a = 1.0f;

		return true;
	}

	// Edge region
	if ( divisor <= 0.0f )
	{
		return false;
	}

	// VR( AB )
	float denominator = 1.0f / divisor;
	vs[0].a = denominator * u;
	vs[1].a = denominator * v;

	return true;
}

static bool r3SolveSimplex3( r3Simplex* simplex )
{
	r3SimplexVertex* vs = simplex->vertices;
	R3_ASSERT( simplex->count == 3 );

	// Get simplex (be aware of aliasing here!)
	r3SimplexVertex v1 = vs[0];
	r3SimplexVertex v2 = vs[1];
	r3SimplexVertex v3 = vs[2];

	// Vertex regions
	float wAB[3], wBC[3], wCA[3];
	r3BarycentricCoordsEdge( wAB, v1.w, v2.w );
	r3BarycentricCoordsEdge( wBC, v2.w, v3.w );
	r3BarycentricCoordsEdge( wCA, v3.w, v1.w );

	// VR( A )
	if ( wAB[1] <= 0.0f && wCA[0] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = v1;
		vs[0].a = 1.0f;

		return true;
	}

	// VR( B )
	if ( wBC[1] <= 0.0f && wAB[0] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = v2;
		vs[0].a = 1.0f;

		return true;
	}

	// VR( C )
	if ( wCA[1] <= 0.0f && wBC[0] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = v3;
		vs[0].a = 1.0f;

		return true;
	}

	// Edge regions
	float wABC[4];
	r3BarycentricCoordsTri( wABC, v1.w, v2.w, v3.w );

	// VR( AB )
	if ( wABC[2] <= 0.0f && wAB[0] > 0.0f && wAB[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = v1;
		vs[1] = v2;

		// Normalize
		float divisor = wAB[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wAB[0] / divisor;
		vs[1].a = wAB[1] / divisor;

		return true;
	}

	// VR( BC )
	if ( wABC[0] <= 0.0f && wBC[0] > 0.0f && wBC[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = v2;
		vs[1] = v3;

		// Normalize
		float divisor = wBC[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wBC[0] / divisor;
		vs[1].a = wBC[1] / divisor;

		return true;
	}

	// VR( CA )
	if ( wABC[1] <= 0.0f && wCA[0] > 0.0f && wCA[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = v3;
		vs[1] = v1;

		// Normalize
		float divisor = wCA[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wCA[0] / divisor;
		vs[1].a = wCA[1] / divisor;

		return true;
	}

	// Face region
	float divisor = wABC[3];
	if ( divisor <= 0.0f )
	{
		return false;
	}

	// VR( ABC )
	vs[0].a = wABC[0] / divisor;
	vs[1].a = wABC[1] / divisor;
	vs[2].a = wABC[2] / divisor;

	return true;
}

static bool r3SolveSimplex4( r3Simplex* simplex )
{
	r3SimplexVertex* vs = simplex->vertices;

	// Get simplex (be aware of aliasing here!)
	R3_ASSERT( simplex->count == 4 );
	r3SimplexVertex vertexA = vs[0];
	r3SimplexVertex vertexB = vs[1];
	r3SimplexVertex vertexC = vs[2];
	r3SimplexVertex vertexD = vs[3];

	// Vertex region
	float wAB[3], wAC[3], wAD[3], wBC[3], wCD[3], wDB[3];
	r3BarycentricCoordsEdge( wAB, vertexA.w, vertexB.w );
	r3BarycentricCoordsEdge( wAC, vertexA.w, vertexC.w );
	r3BarycentricCoordsEdge( wAD, vertexA.w, vertexD.w );
	r3BarycentricCoordsEdge( wBC, vertexB.w, vertexC.w );
	r3BarycentricCoordsEdge( wCD, vertexC.w, vertexD.w );
	r3BarycentricCoordsEdge( wDB, vertexD.w, vertexB.w );

	// VR( A )
	if ( wAB[1] <= 0.0f && wAC[1] <= 0.0f && wAD[1] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = vertexA;

		vs[0].a = 1.0f;

		return true;
	}

	// VR( B )
	if ( wAB[0] <= 0.0f && wDB[0] <= 0.0f && wBC[1] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = vertexB;

		vs[0].a = 1.0f;

		return true;
	}

	// VR( C )
	if ( wAC[0] <= 0.0f && wBC[0] <= 0.0f && wCD[1] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = vertexC;

		vs[0].a = 1.0f;

		return true;
	}

	// VR( D )
	if ( wAD[0] <= 0.0f && wCD[0] <= 0.0f && wDB[1] <= 0.0f )
	{
		// Reduce simplex
		simplex->count = 1;
		vs[0] = vertexD;

		vs[0].a = 1.0f;

		return true;
	}

	// Edge region
	float wACB[4], wABD[4], wADC[4], wBCD[4];
	r3BarycentricCoordsTri( wACB, vertexA.w, vertexC.w, vertexB.w );
	r3BarycentricCoordsTri( wABD, vertexA.w, vertexB.w, vertexD.w );
	r3BarycentricCoordsTri( wADC, vertexA.w, vertexD.w, vertexC.w );
	r3BarycentricCoordsTri( wBCD, vertexB.w, vertexC.w, vertexD.w );

	// VR( AB )
	if ( wABD[2] <= 0.0f && wACB[1] <= 0.0f && wAB[0] > 0.0f && wAB[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexA;
		vs[1] = vertexB;

		// Normalize
		float divisor = wAB[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wAB[0] / divisor;
		vs[1].a = wAB[1] / divisor;

		return true;
	}

	// VR( AC )
	if ( wACB[2] <= 0.0f && wADC[1] <= 0.0f && wAC[0] > 0.0f && wAC[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexA;
		vs[1] = vertexC;

		// Normalize
		float divisor = wAC[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wAC[0] / divisor;
		vs[1].a = wAC[1] / divisor;

		return true;
	}

	// VR( AD )
	if ( wADC[2] <= 0.0f && wABD[1] <= 0.0f && wAD[0] > 0.0f && wAD[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexA;
		vs[1] = vertexD;

		// Normalize
		float divisor = wAD[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wAD[0] / divisor;
		vs[1].a = wAD[1] / divisor;

		return true;
	}

	// VR( BC )
	if ( wACB[0] <= 0.0f && wBCD[2] <= 0.0f && wBC[0] > 0.0f && wBC[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexB;
		vs[1] = vertexC;

		// Normalize
		float divisor = wBC[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wBC[0] / divisor;
		vs[1].a = wBC[1] / divisor;

		return true;
	}

	// VR( CD )
	if ( wADC[0] <= 0.0f && wBCD[0] <= 0.0f && wCD[0] > 0.0f && wCD[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexC;
		vs[1] = vertexD;

		// Normalize
		float divisor = wCD[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wCD[0] / divisor;
		vs[1].a = wCD[1] / divisor;

		return true;
	}

	// VR( DB )
	if ( wABD[0] <= 0.0f && wBCD[1] <= 0.0f && wDB[0] > 0.0f && wDB[1] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 2;
		vs[0] = vertexD;
		vs[1] = vertexB;

		// Normalize
		float divisor = wDB[2];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wDB[0] / divisor;
		vs[1].a = wDB[1] / divisor;

		return true;
	}

	// Face regions
	float wABCD[5];
	r3BarycentricCoordsTet( wABCD, vertexA.w, vertexB.w, vertexC.w, vertexD.w );

	// VR( ACB )
	if ( wABCD[3] < 0.0f && wACB[0] > 0.0f && wACB[1] > 0.0f && wACB[2] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 3;
		vs[0] = vertexA;
		vs[1] = vertexC;
		vs[2] = vertexB;

		// Normalize
		float divisor = wACB[3];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wACB[0] / divisor;
		vs[1].a = wACB[1] / divisor;
		vs[2].a = wACB[2] / divisor;

		return true;
	}

	// VR( ABD )
	if ( wABCD[2] < 0.0f && wABD[0] > 0.0f && wABD[1] > 0.0f && wABD[2] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 3;
		vs[0] = vertexA;
		vs[1] = vertexB;
		vs[2] = vertexD;

		// Normalize
		float divisor = wABD[3];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wABD[0] / divisor;
		vs[1].a = wABD[1] / divisor;
		vs[2].a = wABD[2] / divisor;

		return true;
	}

	// VR( ADC )
	if ( wABCD[1] < 0.0f && wADC[0] > 0.0f && wADC[1] > 0.0f && wADC[2] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 3;
		vs[0] = vertexA;
		vs[1] = vertexD;
		vs[2] = vertexC;

		// Normalize
		float divisor = wADC[3];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wADC[0] / divisor;
		vs[1].a = wADC[1] / divisor;
		vs[2].a = wADC[2] / divisor;

		return true;
	}

	// VR( BCD )
	if ( wABCD[0] < 0.0f && wBCD[0] > 0.0f && wBCD[1] > 0.0f && wBCD[2] > 0.0f )
	{
		// Reduce simplex
		simplex->count = 3;
		vs[0] = vertexB;
		vs[1] = vertexC;
		vs[2] = vertexD;

		// Normalize
		float divisor = wBCD[3];
		if ( divisor <= 0.0f )
		{
			return false;
		}

		vs[0].a = wBCD[0] / divisor;
		vs[1].a = wBCD[1] / divisor;
		vs[2].a = wBCD[2] / divisor;

		return true;
	}

	// *** Inside tetrahedron ***
	float divisor = wABCD[4];
	if ( divisor <= 0.0f )
	{
		return false;
	}

	// VR( ABCD )
	vs[0].a = wABCD[0] / divisor;
	vs[1].a = wABCD[1] / divisor;
	vs[2].a = wABCD[2] / divisor;
	vs[3].a = wABCD[3] / divisor;

	return true;
}

static void r3ComputeWitnessPoints( const r3Simplex* simplex, r3Vec3* vertexA, r3Vec3* vertexB )
{
	const r3SimplexVertex* vs = simplex->vertices;
	int count = simplex->count;
	R3_ASSERT( 1 <= count && count <= 4 );

	switch ( count )
	{
		case 1:
			*vertexA = vs[0].wA;
			*vertexB = vs[0].wB;
			break;

		case 2:
			*vertexA = r3Blend2( vs[0].a, vs[0].wA, vs[1].a, vs[1].wA );
			*vertexB = r3Blend2( vs[0].a, vs[0].wB, vs[1].a, vs[1].wB );
			break;

		case 3:
			*vertexA = r3Blend3( vs[0].a, vs[0].wA, vs[1].a, vs[1].wA, vs[2].a, vs[2].wA );
			*vertexB = r3Blend3( vs[0].a, vs[0].wB, vs[1].a, vs[1].wB, vs[2].a, vs[2].wB );
			break;

		case 4:
		{
			// Force identical points and *zero* distance
			r3Vec3 sum = r3Add( r3Blend2( vs[0].a, vs[0].wA, vs[1].a, vs[1].wA ),
								r3Blend2( vs[2].a, vs[2].wA, vs[3].a, vs[3].wA ) );
			*vertexA = sum;
			*vertexB = sum;
		}
		break;

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}
}

typedef struct r3SupportVertex
{
	r3SupportPair points;
	r3Vec3d difference;
} r3SupportVertex;

static r3SupportVertex r3GetSupportVertex( r3SupportPairFcn* support, const void* context,
										   r3Vec3d axis )
{
	r3SupportPair pair = support( context, axis );
	return (r3SupportVertex){ pair, r3Sub3d( pair.b, pair.a ) };
}

// Find the projection in the affine span of a simplex feature. Nonnegative
// barycentric weights mean the projection lies inside the feature.
static bool r3ProjectSupportFeature( const r3SupportVertex* vertices, const int* indices, int count,
									 double* weights, r3Vec3d* closest )
{
	r3Vec3d a = vertices[indices[0]].difference;
	weights[0] = 1.0;
	*closest = a;
	if ( count == 1 )
	{
		return true;
	}

	r3Vec3d ab = r3Sub3d( vertices[indices[1]].difference, a );
	r3Vec3d ao = r3Scale3d( -1.0, a );
	if ( count == 2 )
	{
		double lengthSquared = r3Dot3d( ab, ab );
		if ( lengthSquared == 0.0 )
		{
			return false;
		}
		weights[1] = r3Dot3d( ao, ab ) / lengthSquared;
		*closest = r3Add3d( a, r3Scale3d( weights[1], ab ) );
	}
	else
	{
		r3Vec3d ac = r3Sub3d( vertices[indices[2]].difference, a );
		r3Vec3d normal = r3Cross3d( ab, ac );
		if ( count == 3 )
		{
			double lengthSquared = r3Dot3d( normal, normal );
			if ( lengthSquared == 0.0 )
			{
				return false;
			}
			weights[1] = r3Dot3d( r3Cross3d( ao, ac ), normal ) / lengthSquared;
			weights[2] = r3Dot3d( r3Cross3d( ab, ao ), normal ) / lengthSquared;
			*closest = r3Scale3d( r3Dot3d( a, normal ) / lengthSquared, normal );
		}
		else
		{
			r3Vec3d ad = r3Sub3d( vertices[indices[3]].difference, a );
			double determinant = r3Dot3d( normal, ad );
			if ( determinant == 0.0 )
			{
				return false;
			}
			weights[1] = r3Dot3d( r3Cross3d( ao, ac ), ad ) / determinant;
			weights[2] = r3Dot3d( r3Cross3d( ab, ao ), ad ) / determinant;
			weights[3] = r3Dot3d( normal, ao ) / determinant;
			*closest = (r3Vec3d){ 0 };
		}
	}

	for ( int i = 1; i < count; ++i )
	{
		weights[0] -= weights[i];
		if ( weights[i] < 0.0 )
		{
			return false;
		}
	}
	return weights[0] >= 0.0;
}

static r3Vec3d r3ReduceSupportSimplex( r3SupportVertex* vertices, int* count,
									   r3SupportPair* witness )
{
	double best = DBL_MAX;
	int bestCount = 0;
	int bestIndices[R3_MAX_SIMPLEX_VERTICES];
	double bestWeights[R3_MAX_SIMPLEX_VERTICES];
	r3Vec3d bestPoint = { 0 };

	// Check the boundary features as well as the whole simplex so coincident
	// or coplanar support points still provide a valid projection.
	for ( int mask = 1; mask < ( 1 << *count ); ++mask )
	{
		int indices[R3_MAX_SIMPLEX_VERTICES];
		int size = 0;
		for ( int i = 0; i < *count; ++i )
		{
			if ( ( mask & ( 1 << i ) ) != 0 )
			{
				indices[size++] = i;
			}
		}
		double weights[R3_MAX_SIMPLEX_VERTICES];
		r3Vec3d closest;
		if ( r3ProjectSupportFeature( vertices, indices, size, weights, &closest ) )
		{
			double distanceSquared = r3Dot3d( closest, closest );
			if ( distanceSquared < best )
			{
				best = distanceSquared;
				bestCount = size;
				bestPoint = closest;
				for ( int i = 0; i < size; ++i )
				{
					bestIndices[i] = indices[i];
					bestWeights[i] = weights[i];
				}
				if ( best == 0.0 )
				{
					break;
				}
			}
		}
	}

	R3_ASSERT( bestCount > 0 );
	*witness = (r3SupportPair){ 0 };
	for ( int i = 0; i < bestCount; ++i )
	{
		r3SupportVertex vertex = vertices[bestIndices[i]];
		vertices[i] = vertex;
		witness->a = r3Add3d( witness->a, r3Scale3d( bestWeights[i], vertex.points.a ) );
		witness->b = r3Add3d( witness->b, r3Scale3d( bestWeights[i], vertex.points.b ) );
	}
	*count = bestCount;
	return bestPoint;
}

r3SupportDistanceResult r3SupportDistance( r3SupportPairFcn* support, const void* context,
										   r3Vec3d initialAxis, double tolerance )
{
	r3SupportVertex vertices[R3_MAX_SIMPLEX_VERTICES];
	vertices[0] = r3GetSupportVertex( support, context, initialAxis );
	int count = 1;
	r3SupportDistanceResult result = { .distance = DBL_MAX };

	for ( int i = 0; i < 2 * R3_MAX_GJK_ITERATIONS; ++i )
	{
		r3SupportPair witness;
		r3Vec3d closest = r3ReduceSupportSimplex( vertices, &count, &witness );
		double distance = r3Length3d( closest );
		if ( distance >= result.distance )
		{
			break;
		}

		result = (r3SupportDistanceResult){ .witness = witness, .distance = distance };
		if ( distance <= tolerance )
		{
			break;
		}

		result.normal = r3Scale3d( 1.0 / distance, closest );
		r3SupportVertex vertex =
			r3GetSupportVertex( support, context, r3Scale3d( -1.0, result.normal ) );
		result.separation = r3Dot3d( vertex.difference, result.normal );
		// Smooth support points can share a core vertex index. Measure
		// convergence with the upper and lower distance bounds.
		if ( distance - result.separation <= tolerance + 8.0 * DBL_EPSILON * distance )
		{
			break;
		}

		R3_ASSERT( count < R3_MAX_SIMPLEX_VERTICES );
		vertices[count++] = vertex;
	}
	return result;
}

typedef struct r3SupportFace
{
	int indices[3];
	r3Vec3d normal;
	double distance;
} r3SupportFace;

static bool r3MakeSupportFace( r3SupportFace* face, const r3SupportVertex* vertices, int i, int j,
							   int k, r3Vec3d interior )
{
	r3Vec3d anchor = vertices[i].difference;
	r3Vec3d normal = r3Cross3d( r3Sub3d( vertices[j].difference, anchor ),
								r3Sub3d( vertices[k].difference, anchor ) );
	double length = r3Length3d( normal );
	if ( length == 0.0 )
	{
		return false;
	}

	if ( r3Dot3d( normal, r3Sub3d( interior, anchor ) ) > 0.0 )
	{
		int swap = j;
		j = k;
		k = swap;
		length = -length;
	}
	normal = r3Scale3d( 1.0 / length, normal );
	*face = (r3SupportFace){ { i, j, k }, normal, r3Dot3d( normal, anchor ) };
	return true;
}

typedef struct r3SupportEdge
{
	int a, b;
} r3SupportEdge;

static void r3AddSupportEdge( r3SupportEdge* edges, int* count, int a, int b )
{
	for ( int i = 0; i < *count; ++i )
	{
		if ( edges[i].a == b && edges[i].b == a )
		{
			edges[i] = edges[--*count];
			return;
		}
	}
	edges[( *count )++] = (r3SupportEdge){ a, b };
}

bool r3SupportPenetration( r3SupportPairFcn* support, const void* context, double tolerance,
						   r3SupportDistanceResult* result )
{
	enum
	{
		maxFaces = 192,
		maxVertices = maxFaces / 2 + 2
	};
	r3SupportVertex vertices[maxVertices];
	r3SupportFace faces[maxFaces];
	const r3Vec3d seedAxes[] = {
		{ 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 },
	};

	r3SupportVertex seeds[6];
	for ( int i = 0; i < 6; ++i )
	{
		seeds[i] = r3GetSupportVertex( support, context, seedAxes[i] );
	}

	// Choose a non-degenerate seed tetrahedron. It can start outside the
	// origin: expanding the nearest plane brings it inside if there is overlap.
	double maxVolume = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		r3Vec3d a = seeds[i].difference;
		for ( int j = i + 1; j < 4; ++j )
		{
			r3Vec3d ab = r3Sub3d( seeds[j].difference, a );
			for ( int k = j + 1; k < 5; ++k )
			{
				r3Vec3d n = r3Cross3d( ab, r3Sub3d( seeds[k].difference, a ) );
				for ( int l = k + 1; l < 6; ++l )
				{
					double volume = fabs( r3Dot3d( n, r3Sub3d( seeds[l].difference, a ) ) );
					if ( volume > maxVolume )
					{
						maxVolume = volume;
						vertices[0] = seeds[i];
						vertices[1] = seeds[j];
						vertices[2] = seeds[k];
						vertices[3] = seeds[l];
					}
				}
			}
		}
	}
	if ( maxVolume == 0.0 )
	{
		return false;
	}

	r3Vec3d interior = { 0 };
	for ( int i = 0; i < 4; ++i )
	{
		interior = r3Add3d( interior, r3Scale3d( 0.25, vertices[i].difference ) );
	}
	int faceCount = 4;
	int vertexCount = 4;
	for ( int i = 0; i < 4; ++i )
	{
		if ( !r3MakeSupportFace( faces + i, vertices, i, ( i + 1 ) % 4, ( i + 2 ) % 4, interior ) )
		{
			return false;
		}
	}

	for ( ;; )
	{
		int nearest = 0;
		for ( int i = 1; i < faceCount; ++i )
		{
			if ( faces[i].distance < faces[nearest].distance )
			{
				nearest = i;
			}
		}
		r3SupportFace face = faces[nearest];
		r3SupportVertex apex = r3GetSupportVertex( support, context, face.normal );
		double extent = r3Dot3d( face.normal, apex.difference );
		if ( extent < -tolerance )
		{
			return false;
		}
		if ( extent - face.distance <= tolerance || vertexCount == maxVertices )
		{
			if ( face.distance < -tolerance )
			{
				return false;
			}

			// Interpolate the witnesses on the closest face. Report the
			// true support-plane separation along the selected normal.
			double weights[3];
			r3Vec3d closest;
			if ( r3ProjectSupportFeature( vertices, face.indices, 3, weights, &closest ) )
			{
				result->witness = (r3SupportPair){ 0 };
				for ( int i = 0; i < 3; ++i )
				{
					r3SupportPair points = vertices[face.indices[i]].points;
					result->witness.a =
						r3Add3d( result->witness.a, r3Scale3d( weights[i], points.a ) );
					result->witness.b =
						r3Add3d( result->witness.b, r3Scale3d( weights[i], points.b ) );
				}
			}
			else
			{
				result->witness = apex.points;
			}
			result->normal = r3Scale3d( -1.0, face.normal );
			result->distance = 0.0;
			result->separation = -fmax( 0.0, extent );
			return true;
		}

		// Remove the faces visible from the new support point. Edges of the
		// remaining hole are exactly the directed edges without a twin.
		r3SupportEdge edges[3 * maxFaces];
		int edgeCount = 0;
		for ( int i = 0; i < faceCount; )
		{
			r3SupportFace visible = faces[i];
			if ( r3Dot3d( visible.normal, apex.difference ) - visible.distance <= 0.01 * tolerance )
			{
				++i;
				continue;
			}
			r3AddSupportEdge( edges, &edgeCount, visible.indices[0], visible.indices[1] );
			r3AddSupportEdge( edges, &edgeCount, visible.indices[1], visible.indices[2] );
			r3AddSupportEdge( edges, &edgeCount, visible.indices[2], visible.indices[0] );
			faces[i] = faces[--faceCount];
		}
		if ( edgeCount == 0 || faceCount + edgeCount > maxFaces )
		{
			return false;
		}

		vertices[vertexCount] = apex;
		for ( int i = 0; i < edgeCount; ++i )
		{
			if ( !r3MakeSupportFace( faces + faceCount, vertices, edges[i].a, edges[i].b,
									 vertexCount, interior ) )
			{
				return false;
			}
			faceCount += 1;
		}
		vertexCount += 1;
	}
}

r3DistanceOutput r3ShapeDistance( const r3DistanceInput* input, r3SimplexCache* cache, r3Simplex* simplexes, int simplexCapacity )
{
	// The query runs in frame A using the relative pose of B in A.
	r3Transform xf = input->transform;

	// Use matrices for faster math
	r3Matrix3 m = r3MakeMatrixFromQuat( xf.q );
	r3Matrix3 mt = r3Transpose( m );

	const r3ShapeProxy* proxyA = &input->proxyA;
	const r3ShapeProxy* proxyB = &input->proxyB;

	// Compute initial simplex from cache
	R3_ASSERT( cache->count <= R3_MAX_SIMPLEX_VERTICES );

	r3Simplex simplex = { 0 };
	r3SimplexVertex* vs = simplex.vertices;

	simplex.count = cache->count;
	for ( int i = 0; i < cache->count; ++i )
	{
		int index1 = cache->indexA[i];
		int index2 = cache->indexB[i];

		R3_ASSERT( 0 <= index1 && index1 < proxyA->count );
		R3_ASSERT( 0 <= index2 && index2 < proxyB->count );

		r3Vec3 vertex1 = proxyA->points[index1];
		r3Vec3 vertex2 = r3Add( r3MulMV( m, proxyB->points[index2] ), xf.p );

		vs[i].indexA = index1;
		vs[i].indexB = index2;
		vs[i].wA = vertex1;
		vs[i].wB = vertex2;
		vs[i].w = r3Sub( vertex2, vertex1 );
		vs[i].a = 0.0f;
	}

	// Compute the new simplex metric, if it is substantially
	// different than the old metric flush the simplex.
	if ( simplex.count > 0 )
	{
		float metric1 = cache->metric;
		float metric2 = r3GetMetric( &simplex );

		// todo the tetrahedron metric can be negative
		if ( 2.0f * metric1 < metric2 || metric2 < 0.5f * metric1 || metric2 < FLT_EPSILON )
		{
			// Flush the simplex
			simplex.count = 0;
		}
	}

	// If the cache is invalid or empty
	if ( simplex.count == 0 )
	{
		r3Vec3 vertex1 = proxyA->points[0];
		r3Vec3 vertex2 = r3Add( r3MulMV( m, proxyB->points[0] ), xf.p );

		simplex.count = 1;
		simplex.vertices[0].indexA = 0;
		simplex.vertices[0].indexB = 0;
		simplex.vertices[0].wA = vertex1;
		simplex.vertices[0].wB = vertex2;
		simplex.vertices[0].w = r3Sub( vertex2, vertex1 );
		simplex.vertices[0].a = 0.0f;
	}

	r3Simplex backup = { 0 };

	int simplexIndex = 0;
	if ( simplexes != NULL && simplexIndex < simplexCapacity )
	{
		simplexes[simplexIndex] = simplex;
		simplexIndex += 1;
	}

	r3DistanceOutput distanceOutput = { 0 };

	// Keep track of squared distance
	float distanceSq = FLT_MAX;

	r3Vec3 normal = r3Vec3_zero;

	// Run GJK
	int iteration = 0;
	for ( ; iteration < R3_MAX_GJK_ITERATIONS; ++iteration )
	{
		// Solve simplex
		bool solved = false;
		switch ( simplex.count )
		{
			case 1:
				simplex.vertices[0].a = 1.0f;
				solved = true;
				break;

			case 2:
				solved = r3SolveSimplex2( &simplex );
				break;

			case 3:
				solved = r3SolveSimplex3( &simplex );
				break;

			case 4:
				solved = r3SolveSimplex4( &simplex );
				break;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}

		if ( solved == false )
		{
			// No progress - reconstruct last simplex
			R3_ASSERT( backup.count != 0 );
			simplex = backup;
			break;
		}

		if ( simplexes != NULL && simplexIndex < simplexCapacity )
		{
			simplexes[simplexIndex] = simplex;
			simplexIndex += 1;
			distanceOutput.iterations = iteration;
			distanceOutput.simplexCount = simplexIndex;
		}

		if ( simplex.count == R3_MAX_SIMPLEX_VERTICES )
		{
			// Overlap
			r3Vec3 localPointA, localPointB;
			r3ComputeWitnessPoints( &simplex, &localPointA, &localPointB );
			distanceOutput.pointA = localPointA;
			distanceOutput.pointB = localPointB;
			distanceOutput.normal = r3Vec3_zero;
			distanceOutput.distance = 0.0f;
			distanceOutput.iterations = iteration;
			distanceOutput.simplexCount = simplexIndex;
			return distanceOutput;
		}

		// Assure distance progression
		float oldDistanceSq = distanceSq;

		// Compute closest point
		r3Vec3 closestPoint = { 0 };

		switch ( simplex.count )
		{
			case 1:
				closestPoint = vs[0].w;
				break;

			case 2:
				closestPoint = r3Blend2( vs[0].a, vs[0].w, vs[1].a, vs[1].w );
				break;

			case 3:
				closestPoint = r3Blend3( vs[0].a, vs[0].w, vs[1].a, vs[1].w, vs[2].a, vs[2].w );
				break;

			case 4:
				closestPoint = r3Add( r3Blend2( vs[0].a, vs[0].w, vs[1].a, vs[1].w ),
									  r3Blend2( vs[2].a, vs[2].w, vs[3].a, vs[3].w ) );
				break;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}

		distanceSq = r3Dot( closestPoint, closestPoint );

		if ( distanceSq >= oldDistanceSq )
		{
			// No progress - reconstruct last simplex
			R3_ASSERT( backup.count != 0 );
			simplex = backup;
			break;
		}

		// Build new tentative support point
		r3Vec3 searchDirection = { 0 };

		switch ( simplex.count )
		{
			case 1:
			{
				// v = -A
				searchDirection = r3Neg( vs[0].w );
			}
			break;

			case 2:
			{
				// v = (AB x AO) x AB
				r3Vec3 a = vs[0].w;
				r3Vec3 b = vs[1].w;

				r3Vec3 ab = r3Sub( b, a );

				searchDirection = r3Cross( r3Cross( ab, r3Neg( a ) ), ab );
			}
			break;

			case 3:
			{
				// v = AB x AC or v = AC x AB
				r3Vec3 a = vs[0].w;
				r3Vec3 b = vs[1].w;
				r3Vec3 c = vs[2].w;

				r3Vec3 ab = r3Sub( b, a );
				r3Vec3 ac = r3Sub( c, a );

				r3Vec3 n = r3Cross( ab, ac );

				searchDirection = r3Dot( n, a ) < 0.0f ? n : r3Neg( n );
			}
			break;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}

		if ( r3LengthSquared( searchDirection ) < 1000.0f * FLT_MIN )
		{
			// The origin is probably contained by a line segment or triangle.
			// Thus the shapes are overlapped.
			r3Vec3 localPointA, localPointB;
			r3ComputeWitnessPoints( &simplex, &localPointA, &localPointB );
			distanceOutput.pointA = localPointA;
			distanceOutput.pointB = localPointB;
			distanceOutput.normal = r3Vec3_zero;
			distanceOutput.distance = 0.0f;
			distanceOutput.iterations = iteration;
			distanceOutput.simplexCount = simplexIndex;
			R3_VALIDATE( r3Distance( localPointA, localPointB ) < FLT_EPSILON );
			return distanceOutput;
		}

		normal = r3Neg( searchDirection );

		// Get new support points
		r3Vec3 searchDirection1 = searchDirection;
		int indexA = r3GetProxySupport( &input->proxyA, r3Neg( searchDirection1 ) );
		r3Vec3 supportA = input->proxyA.points[indexA];
		r3Vec3 searchDirection2 = r3MulMV( mt, searchDirection );
		int indexB = r3GetProxySupport( &input->proxyB, searchDirection2 );
		r3Vec3 supportB = r3Add( r3MulMV( m, input->proxyB.points[indexB] ), xf.p );

		// Save current simplex and add new vertex - this can fail if we detect cycling
		backup = simplex;

		// Check for duplicate support points. This is the main termination criteria.
		bool duplicate = false;
		for ( int i = 0; i < simplex.count; ++i )
		{
			if ( vs[i].indexA == indexA && vs[i].indexB == indexB )
			{
				duplicate = true;
				break;
			}
		}

		if ( duplicate )
		{
			break;
		}

		vs[simplex.count].indexA = indexA;
		vs[simplex.count].indexB = indexB;
		vs[simplex.count].wA = supportA;
		vs[simplex.count].wB = supportB;
		vs[simplex.count].w = r3Sub( supportB, supportA );
		simplex.count += 1;
	}

	// Build witness points.
	r3Vec3 localPointA, localPointB;
	r3ComputeWitnessPoints( &simplex, &localPointA, &localPointB );

	distanceOutput.pointA = localPointA;
	distanceOutput.pointB = localPointB;
	distanceOutput.iterations = iteration;
	distanceOutput.simplexCount = simplexIndex;

	normal = r3Normalize( normal );
	if ( r3IsNormalized( normal ) == false )
	{
		// Treat as overlap
		distanceOutput.distance = 0.0f;
		distanceOutput.normal = r3Vec3_zero;
		return distanceOutput;
	}

	// Results stay in frame A
	distanceOutput.distance = r3Distance( localPointA, localPointB );
	distanceOutput.normal = normal;

	// Apply radii if requested
	if ( input->useRadii )
	{
		float rA = input->proxyA.radius;
		float rB = input->proxyB.radius;
		distanceOutput.distance = r3MaxFloat( 0.0f, distanceOutput.distance - rA - rB );

		// Keep closest points on perimeter even if overlapped, this way the points move smoothly.
		distanceOutput.pointA = r3Add( distanceOutput.pointA, r3MulSV( rA, normal ) );
		distanceOutput.pointB = r3Sub( distanceOutput.pointB, r3MulSV( rB, normal ) );
	}

	// Simplex is useful, cache it.
	r3WriteCache( cache, &simplex );

	return distanceOutput;
}

// Separation function:
// f(t) = (c2 + t * dp2 - c1 - t * dp1 ) * n

// Root finding : f(t) - target = 0
// (c2 + t * dp2 - c1 - t * dp1 ) * n - target = 0
// (c2 - c1) * n + t * (dp2 - dp1) * n - target = 0
// t = [target - (c2 - c1) * n] / [(dp2 - dp1) * n]
// t = (target - d) / [(dp2 - dp1) * n]

r3CastOutput r3ShapeCast( const r3ShapeCastPairInput* input )
{
	// Compute tolerance
	float linearSlop = R3_LINEAR_SLOP;
	float totalRadius = input->proxyA.radius + input->proxyB.radius;
	float target = r3MaxFloat( linearSlop, totalRadius - linearSlop );
	float tolerance = 0.25f * linearSlop;

	R3_ASSERT( target > tolerance );

	// Prepare input for distance query
	r3SimplexCache cache = { 0 };

	float alpha = 0.0f;

	r3DistanceInput distanceInput = { 0 };
	distanceInput.proxyA = input->proxyA;
	distanceInput.proxyB = input->proxyB;
	distanceInput.useRadii = false;

	// The whole cast runs in frame A. Advance the relative pose of B in float each iteration,
	// which keeps the math near the local origin and avoids re-relativizing world poses.
	distanceInput.transform = input->transform;

	r3Vec3 delta2 = input->translationB;
	r3DistanceOutput distanceOutput = { 0 };
	r3CastOutput output = { 0 };
	output.triangleIndex = R3_NULL_INDEX;

	int iteration = 0;
	const int maxIterations = 20;

	for ( ; iteration < maxIterations; ++iteration )
	{
		output.iterations += 1;

		distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );

		if ( distanceOutput.distance < target + tolerance )
		{
			if ( iteration == 0 )
			{
				if ( input->canEncroach && distanceOutput.distance > 2.0f * linearSlop )
				{
					target = distanceOutput.distance - linearSlop;
				}
				else if ( input->canEncroach && distanceOutput.distance > 0.0f )
				{
					// This is for box movers and can't normally be reached by capsule
					// movers or regular shape casts.

					// Near-target start without overlap: advance by first order while
					// retaining a rest separation. Sweeps that cannot consume the free
					// gap (receding, tangential, grazing) miss.
					float retained = 0.5f * linearSlop;
					float needed = distanceOutput.distance - retained;
					float approach = -r3Dot( delta2, distanceOutput.normal );
					if ( approach <= r3MaxFloat( needed, 0.0f ) )
					{
						// Moving away, no hit.
						return output;
					}

					float fraction = needed > 0.0f ? needed / approach : 0.0f;
					if ( fraction >= input->maxFraction )
					{
						// Still no hit because the max fraction is small.
						return output;
					}

					output.fraction = fraction;
					output.point = r3MulAdd( distanceOutput.pointA, input->proxyA.radius, distanceOutput.normal );
					output.normal = distanceOutput.normal;
					output.hit = true;
					return output;
				}
				else
				{
					// Initial overlap
					output.hit = true;

					// Compute a common point
					r3Vec3 c1 = r3MulAdd( distanceOutput.pointA, input->proxyA.radius, distanceOutput.normal );
					r3Vec3 c2 = r3MulAdd( distanceOutput.pointB, -input->proxyB.radius, distanceOutput.normal );
					output.point = r3Lerp( c1, c2, 0.5f );
					return output;
				}
			}
			else
			{
				// Logging for bad input data
				if ( distanceOutput.distance > 0.0f && r3IsNormalized( distanceOutput.normal ) == false )
				{
					for ( int i = 0; i < input->proxyA.count; ++i )
					{
						r3Vec3 p = input->proxyA.points[i];
						r3Log( "pointA[%d] = {%.9f, %.9f, %.9f}", i, p.x, p.y, p.z );
					}
					r3Log( "radiusA = %.9f", input->proxyA.radius );

					for ( int i = 0; i < input->proxyB.count; ++i )
					{
						r3Vec3 p = input->proxyB.points[i];
						r3Log( "pointB[%d] = {%.9f, %.9f, %.9f}", i, p.x, p.y, p.z );
					}
					r3Log( "radiusB = %.9f", input->proxyB.radius );

					{
						r3Transform xf = input->transform;
						r3Log( "transform = {{%.9f, %.9f, %.9f}, {{%.9f, %.9f, %.9f}, %.9f}", xf.p.x, xf.p.y, xf.p.z, xf.q.v.x,
							   xf.q.v.y, xf.q.v.z, xf.q.s );
					}

					{
						r3Vec3 t = input->translationB;
						r3Log( "t = {%.9f, %.9f, %.9f}", t.x, t.y, t.z );
					}

					r3Log( "maxFraction = %.9f, canEncroach = %d", input->maxFraction, input->canEncroach );

					// Numerical problem. Likely extreme input.
					return output;
				}

				// Hitting this assert implies that the algorithm brought the shapes too close.
				// R3_ASSERT( distanceOutput.distance > 0.0f && r3IsNormalized( distanceOutput.normal ) );

				output.fraction = alpha;
				output.point = r3MulAdd( distanceOutput.pointA, input->proxyA.radius, distanceOutput.normal );
				output.normal = distanceOutput.normal;
				output.hit = true;
				return output;
			}
		}

		R3_ASSERT( distanceOutput.distance > 0.0f );
		R3_ASSERT( r3IsNormalized( distanceOutput.normal ) );

		// Check if shapes are approaching each other
		float denominator = r3Dot( delta2, distanceOutput.normal );
		if ( denominator >= 0.0f )
		{
			// Miss
			return output;
		}

		// Advance sweep
		alpha += ( target - distanceOutput.distance ) / denominator;
		if ( alpha >= input->maxFraction )
		{
			// Success!
			return output;
		}

		distanceInput.transform.p = r3MulAdd( input->transform.p, alpha, delta2 );
	}

	// Failure!
	return output;
}

r3Transform r3GetSweepTransform( const r3Sweep* sweep, float time )
{
	r3Transform transform;
	transform.q = r3NLerp( sweep->q1, sweep->q2, time );
	transform.p = r3Sub( r3Lerp( sweep->c1, sweep->c2, time ), r3RotateVector( transform.q, sweep->localCenter ) );
	return transform;
}

static inline r3Transform r3GetFinalSweepTransform( const r3Sweep* sweep )
{
	r3Transform transform;
	transform.q = sweep->q2;
	transform.p = r3Sub( sweep->c2, r3RotateVector( transform.q, sweep->localCenter ) );
	return transform;
}

static int r3UniqueCount( int vertexCount, int vertices[3] )
{
	R3_ASSERT( 1 <= vertexCount && vertexCount <= 3 );

	switch ( vertexCount )
	{
		case 1:
			return 1;

		case 2:
			return vertices[0] != vertices[1] ? 2 : 1;

		case 3:
			if ( vertices[0] != vertices[1] && vertices[0] != vertices[2] && vertices[1] != vertices[2] )
			{
				// All different
				return 3;
			}

			if ( vertices[0] == vertices[1] && vertices[0] == vertices[2] && vertices[1] == vertices[2] )
			{
				// All equal
				return 1;
			}

			return 2;

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}

	return 0;
}

// This checks if the cross product of two edges switches direction.
static inline bool r3CheckFastEdges( r3Transform xfA, r3Vec3 localEdgeA, r3Transform xfB, r3Vec3 localEdgeB, r3Vec3 axis0 )
{
	// By taking the local witness axes we make sure that we
	// get the correct orientations (e.g. if one axis was flipped)!
	r3Vec3 edgeA = r3RotateVector( xfA.q, localEdgeA );
	r3Vec3 edgeB = r3RotateVector( xfB.q, localEdgeB );
	r3Vec3 axis = r3Cross( edgeA, edgeB );
	return r3Dot( axis, axis0 ) < 0.0f;
}

typedef enum r3SeparationType
{
	r3_separationUnknown = 0,
	r3_separationVertices,
	r3_separationEdges,
	r3_separationFaceA,
	r3_separationFaceB,
} r3SeparationType;

typedef struct r3SeparationFunction
{
	const r3ShapeProxy* proxyA;
	const r3ShapeProxy* proxyB;
	r3Sweep sweepA;
	r3Sweep sweepB;

	// These are associated with different bodies depending on the separation function type.
	// It could be two local vectors/points on the same body (for example, both on bodyA).
	r3Vec3 witness1;
	r3Vec3 witness2;

	r3SeparationType type;
} r3SeparationFunction;

static r3SeparationFunction r3MakeSeparationFunction( const r3SimplexCache cache, const r3ShapeProxy* proxyA,
													  const r3Sweep* sweepA, const r3ShapeProxy* proxyB, const r3Sweep* sweepB,
													  r3Vec3 worldNormal, float t1 )
{
	R3_ASSERT( 1 <= cache.count && cache.count <= 3 );
	R3_VALIDATE( r3IsNormalized( worldNormal ) );

	r3SeparationFunction fcn = { 0 };
	fcn.proxyA = proxyA;
	fcn.proxyB = proxyB;
	fcn.sweepA = *sweepA;
	fcn.sweepB = *sweepB;
	fcn.type = r3_separationUnknown;

	int indexA[3] = { cache.indexA[0], cache.indexA[1], cache.indexA[2] };
	int indexB[3] = { cache.indexB[0], cache.indexB[1], cache.indexB[2] };

	int uniqueCountA = r3UniqueCount( cache.count, indexA );
	int uniqueCountB = r3UniqueCount( cache.count, indexB );

	r3Transform xfA1 = r3GetSweepTransform( sweepA, t1 );
	r3Transform xfB1 = r3GetSweepTransform( sweepB, t1 );

	r3Quat qA = xfA1.q;
	r3Quat qB = xfB1.q;

	// Minimize round-off
	r3Vec3 deltaP = r3Sub( xfB1.p, xfA1.p );

	switch ( cache.count )
	{
		case 1:
		{
			// Witness is the world space direction
			fcn.type = r3_separationVertices;
			fcn.witness1 = worldNormal;
		}
		break;

		case 2:
		{
			if ( uniqueCountA == 2 && uniqueCountB == 2 )
			{
				// Edge/Edge
				r3Vec3 vA1 = proxyA->points[indexA[0]];
				r3Vec3 localEdgeA = r3Sub( proxyA->points[indexA[1]], vA1 );
				localEdgeA = r3Normalize( localEdgeA );
				r3Vec3 edgeA = r3RotateVector( qA, localEdgeA );

				r3Vec3 vB1 = proxyB->points[indexB[0]];
				r3Vec3 localEdgeB = r3Sub( proxyB->points[indexB[1]], vB1 );
				localEdgeB = r3Normalize( localEdgeB );
				r3Vec3 edgeB = r3RotateVector( qB, localEdgeB );

				r3Vec3 axis = r3Cross( edgeA, edgeB );
				float lengthSquared = r3LengthSquared( axis );

				// Skip near parallel edges: |e1 x e1| = sin(alpha) * |e1| * |e2|
				const float kToleranceSquared = 0.05f * 0.05f;
				if ( lengthSquared < kToleranceSquared )
				{
					// The axis is not safe to normalize so we use a world axis instead!
					fcn.type = r3_separationVertices;
					fcn.witness1 = worldNormal;
				}
				else
				{
					r3Vec3 delta = r3Add( r3Sub( r3RotateVector( qB, vB1 ), r3RotateVector( qA, vA1 ) ), deltaP );
					if ( r3Dot( delta, axis ) < 0.0f )
					{
						// Make axis point from A to B
						axis = r3Neg( axis );
						localEdgeB = r3Neg( localEdgeB );
					}

					// Check for possible sign flip in edge/edge cross product
					r3Transform xfA2 = r3GetFinalSweepTransform( sweepA );
					r3Transform xfB2 = r3GetFinalSweepTransform( sweepB );
					bool fastEdges = r3CheckFastEdges( xfA2, localEdgeA, xfB2, localEdgeB, axis );
					if ( fastEdges == true )
					{
						// Not safe to use local edges, fall back to initial world space axis instead
						fcn.type = r3_separationVertices;
						fcn.witness1 = r3Normalize( axis );
					}
					else
					{
						// Edge cross product is safe. This converges faster than a fixed axis.
						fcn.type = r3_separationEdges;
						fcn.witness1 = localEdgeA;
						fcn.witness2 = localEdgeB;
					}
				}
			}
			else
			{
				R3_VALIDATE( r3IsNormalized( worldNormal ) );

				// Vertex versus edge, use world axis witness
				fcn.type = r3_separationVertices;
				fcn.witness1 = worldNormal;
			}
		}
		break;

		case 3:
		{
			if ( uniqueCountA == 3 )
			{
				r3Vec3 vA1 = proxyA->points[indexA[0]];
				r3Vec3 vA2 = proxyA->points[indexA[1]];
				r3Vec3 vA3 = proxyA->points[indexA[2]];
				r3Vec3 localAxisA = r3Cross( r3Sub( vA2, vA1 ), r3Sub( vA3, vA1 ) );
				localAxisA = r3Normalize( localAxisA );
				r3Vec3 axisA = r3RotateVector( qA, localAxisA );

				r3Vec3 localPointA = r3MulSV( 1.0f / 3.0f, r3Add( r3Add( vA1, vA2 ), vA3 ) );
				r3Vec3 localPointB = proxyB->points[indexB[0]];
				r3Vec3 delta = r3Add( r3Sub( r3RotateVector( qB, localPointB ), r3RotateVector( qA, localPointA ) ), deltaP );

				if ( r3Dot( delta, axisA ) < 0.0f )
				{
					// Make axis point from A to B
					localAxisA = r3Neg( localAxisA );
				}

				// Witness is the local plane of faceA
				fcn.type = r3_separationFaceA;
				fcn.witness1 = localAxisA;
				fcn.witness2 = localPointA;
			}
			else if ( uniqueCountB == 3 )
			{
				r3Vec3 vB1 = proxyB->points[indexB[0]];
				r3Vec3 vB2 = proxyB->points[indexB[1]];
				r3Vec3 vB3 = proxyB->points[indexB[2]];
				r3Vec3 localAxisB = r3Cross( r3Sub( vB2, vB1 ), r3Sub( vB3, vB1 ) );
				localAxisB = r3Normalize( localAxisB );
				r3Vec3 axisB = r3RotateVector( qB, localAxisB );

				r3Vec3 localPointA = proxyA->points[indexA[0]];
				r3Vec3 localPointB = r3MulSV( 1.0f / 3.0f, r3Add( r3Add( vB1, vB2 ), vB3 ) );
				r3Vec3 delta = r3Sub( r3Sub( r3RotateVector( qA, localPointA ), r3RotateVector( qB, localPointB ) ), deltaP );

				if ( r3Dot( delta, axisB ) < 0.0f )
				{
					// Make axis point from B to A
					localAxisB = r3Neg( localAxisB );
				}

				// Witness is the local plane of faceB
				fcn.type = r3_separationFaceB;
				fcn.witness1 = localAxisB;
				fcn.witness2 = localPointB;
			}
			else
			{
				R3_ASSERT( uniqueCountA == 2 && uniqueCountB == 2 );

				if ( indexA[0] == indexA[1] )
				{
					// Make first two indices are unique
					indexA[1] = indexA[2];
					R3_ASSERT( indexA[0] != indexA[1] );
				}

				r3Vec3 vA1 = proxyA->points[indexA[0]];
				r3Vec3 vA2 = proxyA->points[indexA[1]];
				r3Vec3 localEdgeA = r3Normalize( r3Sub( vA2, vA1 ) );
				r3Vec3 edgeA = r3RotateVector( qA, localEdgeA );

				if ( indexB[0] == indexB[1] )
				{
					// Make first two indices are unique
					indexB[1] = indexB[2];
					R3_ASSERT( indexB[0] != indexB[1] );
				}

				r3Vec3 vB1 = proxyB->points[indexB[0]];
				r3Vec3 vB2 = proxyB->points[indexB[1]];
				r3Vec3 localEdgeB = r3Normalize( r3Sub( vB2, vB1 ) );
				r3Vec3 edgeB = r3RotateVector( qB, localEdgeB );

				r3Vec3 axis = r3Cross( edgeA, edgeB );
				float lengthSquared = r3LengthSquared( axis );

				// Skip near parallel edges: |e1 x e1| = sin(alpha) * |e1| * |e2|
				const float kToleranceSquared = 0.005f * 0.005f;
				if ( lengthSquared < kToleranceSquared )
				{
					// The axis is not safe to normalize so we use a world axis instead!
					fcn.type = r3_separationVertices;
					fcn.witness1 = worldNormal;
				}
				else
				{
					r3Vec3 delta = r3Add( r3Sub( r3RotateVector( qB, vB1 ), r3RotateVector( qA, vA1 ) ), deltaP );
					if ( r3Dot( delta, axis ) < 0.0f )
					{
						// Make axis point from A to B
						axis = r3Neg( axis );
						localEdgeB = r3Neg( localEdgeB );
					}

					// Check for possible sign flip in edge/edge cross product
					r3Transform xfA2 = r3GetFinalSweepTransform( sweepA );
					r3Transform xfB2 = r3GetFinalSweepTransform( sweepB );
					bool fastEdges = r3CheckFastEdges( xfA2, localEdgeA, xfB2, localEdgeB, axis );
					if ( fastEdges )
					{
						// Not safe to use local edges, fall back to initial world space axis instead
						fcn.type = r3_separationVertices;
						fcn.witness1 = r3Normalize( axis );
					}
					else
					{
						// Edge cross product is safe. This converges faster than a fixed axis.
						fcn.type = r3_separationEdges;
						fcn.witness1 = localEdgeA;
						fcn.witness2 = localEdgeB;
					}
				}
			}
		}
		break;

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}

	return fcn;
}

static float r3FindMinSeparation( r3SeparationFunction* fcn, int* indexA, int* indexB, float t )
{
	r3Transform xfA = r3GetSweepTransform( &fcn->sweepA, t );
	r3Transform xfB = r3GetSweepTransform( &fcn->sweepB, t );

	switch ( fcn->type )
	{
		case r3_separationVertices:
		{
			r3Vec3 axis = fcn->witness1;

			r3Vec3 localAxisA = r3InvRotateVector( xfA.q, axis );
			r3Vec3 localAxisB = r3InvRotateVector( xfB.q, r3Neg( axis ) );

			*indexA = r3GetPointSupport( fcn->proxyA->points, fcn->proxyA->count, localAxisA );
			*indexB = r3GetPointSupport( fcn->proxyB->points, fcn->proxyB->count, localAxisB );

			r3Vec3 deltaP = r3Sub( xfB.p, xfA.p );
			r3Vec3 localPointA = fcn->proxyA->points[*indexA];
			r3Vec3 localPointB = fcn->proxyB->points[*indexB];
			r3Vec3 delta = r3Add( r3Sub( r3RotateVector( xfB.q, localPointB ), r3RotateVector( xfA.q, localPointA ) ), deltaP );
			return r3Dot( delta, axis );
		}

		case r3_separationEdges:
		{
			r3Vec3 edgeA = r3RotateVector( xfA.q, fcn->witness1 );
			r3Vec3 edgeB = r3RotateVector( xfB.q, fcn->witness2 );
			r3Vec3 axis = r3Cross( edgeA, edgeB );
			R3_ASSERT( axis.x != 0.0f || axis.y != 0.0f || axis.z != 0.0f );
			axis = r3Normalize( axis );

			r3Vec3 axisA = r3InvRotateVector( xfA.q, axis );
			*indexA = r3GetPointSupport( fcn->proxyA->points, fcn->proxyA->count, axisA );

			r3Vec3 axisB = r3InvRotateVector( xfB.q, axis );
			*indexB = r3GetPointSupport( fcn->proxyB->points, fcn->proxyB->count, r3Neg( axisB ) );

			r3Vec3 deltaP = r3Sub( xfB.p, xfA.p );
			r3Vec3 localPointA = fcn->proxyA->points[*indexA];
			r3Vec3 localPointB = fcn->proxyB->points[*indexB];
			r3Vec3 delta = r3Add( r3Sub( r3RotateVector( xfB.q, localPointB ), r3RotateVector( xfA.q, localPointA ) ), deltaP );

			return r3Dot( delta, axis );
		}

		case r3_separationFaceA:
		{
			r3Vec3 normal = r3RotateVector( xfA.q, fcn->witness1 );
			*indexA = -1;
			r3Vec3 pointA = r3TransformPoint( xfA, fcn->witness2 );

			r3Vec3 axisB = r3InvRotateVector( xfB.q, normal );
			*indexB = r3GetPointSupport( fcn->proxyB->points, fcn->proxyB->count, r3Neg( axisB ) );
			r3Vec3 pointB = r3TransformPoint( xfB, fcn->proxyB->points[*indexB] );

			return r3Dot( r3Sub( pointB, pointA ), normal );
		}

		case r3_separationFaceB:
		{
			r3Vec3 normal = r3RotateVector( xfB.q, fcn->witness1 );

			r3Vec3 axisA = r3InvRotateVector( xfA.q, normal );
			*indexA = r3GetPointSupport( fcn->proxyA->points, fcn->proxyA->count, r3Neg( axisA ) );
			r3Vec3 pointA = r3TransformPoint( xfA, fcn->proxyA->points[*indexA] );

			*indexB = -1;
			r3Vec3 pointB = r3TransformPoint( xfB, fcn->witness2 );

			return r3Dot( r3Sub( pointA, pointB ), normal );
		}

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}

	return 0.0f;
}

static float r3EvaluateSeparation( r3SeparationFunction* fcn, int index1, int index2, float beta )
{
	r3Transform transform1 = r3GetSweepTransform( &fcn->sweepA, beta );
	r3Transform transform2 = r3GetSweepTransform( &fcn->sweepB, beta );

	switch ( fcn->type )
	{
		case r3_separationVertices:
		{
			r3Vec3 axis = fcn->witness1;

			r3Vec3 point1 = r3TransformPoint( transform1, fcn->proxyA->points[index1] );
			r3Vec3 point2 = r3TransformPoint( transform2, fcn->proxyB->points[index2] );

			return r3Dot( r3Sub( point2, point1 ), axis );
		}

		case r3_separationEdges:
		{
			r3Vec3 edge1 = r3RotateVector( transform1.q, fcn->witness1 );
			r3Vec3 edge2 = r3RotateVector( transform2.q, fcn->witness2 );
			r3Vec3 axis = r3Cross( edge1, edge2 );
			axis = r3Normalize( axis );

			r3Vec3 point1 = r3TransformPoint( transform1, fcn->proxyA->points[index1] );
			r3Vec3 point2 = r3TransformPoint( transform2, fcn->proxyB->points[index2] );

			return r3Dot( r3Sub( point2, point1 ), axis );
		}

		case r3_separationFaceA:
		{
			r3Vec3 axis = r3RotateVector( transform1.q, fcn->witness1 );

			r3Vec3 point1 = r3TransformPoint( transform1, fcn->witness2 );
			r3Vec3 point2 = r3TransformPoint( transform2, fcn->proxyB->points[index2] );

			return r3Dot( r3Sub( point2, point1 ), axis );
		}

		case r3_separationFaceB:
		{
			r3Vec3 axis = r3RotateVector( transform2.q, fcn->witness1 );

			r3Vec3 point1 = r3TransformPoint( transform1, fcn->proxyA->points[index1] );
			r3Vec3 point2 = r3TransformPoint( transform2, fcn->witness2 );

			return r3Dot( r3Sub( point1, point2 ), axis );
		}

		default:
			R3_ASSERT( !"Should never get here!" );
			break;
	}

	return 0.0f;
}

static void r3ForceFixedAxis( r3SeparationFunction* fcn, float beta )
{
	R3_ASSERT( fcn->type == r3_separationEdges );

	r3Transform transform1 = r3GetSweepTransform( &fcn->sweepA, beta );
	r3Transform transform2 = r3GetSweepTransform( &fcn->sweepB, beta );

	r3Vec3 edge1 = r3RotateVector( transform1.q, fcn->witness1 );
	r3Vec3 edge2 = r3RotateVector( transform2.q, fcn->witness2 );
	r3Vec3 axis = r3Cross( edge1, edge2 );
	axis = r3Normalize( axis );

	fcn->type = r3_separationVertices;
	fcn->witness1 = axis;
	fcn->witness2 = r3Vec3_zero;
}

// Time of Impact using root finding
r3TOIOutput r3TimeOfImpact( const r3TOIInput* input )
{
	r3TOIOutput output = { 0 };

	// Set these to invalid values so they can be validated on exit
	output.state = r3_toiStateUnknown;
	output.fraction = -1.0f;

	r3Sweep sweepA = input->sweepA;
	r3Sweep sweepB = input->sweepB;

	// Shift to origin
	r3Vec3 origin = sweepA.c1;
	sweepA.c1 = r3Vec3_zero;
	sweepA.c2 = r3Sub( sweepA.c2, origin );
	sweepB.c1 = r3Sub( sweepB.c1, origin );
	sweepB.c2 = r3Sub( sweepB.c2, origin );

	r3ShapeProxy proxyA = input->proxyA;
	r3ShapeProxy proxyB = input->proxyB;

	int maxPushBackIterations = proxyA.count + proxyB.count;
	float tMax = input->maxFraction;

	// Setup target distance and tolerance
	float linearSlop = R3_LINEAR_SLOP;
	float totalRadius = proxyA.radius + proxyB.radius;
	float target = r3MaxFloat( linearSlop, totalRadius - linearSlop );
	float tolerance = 0.25f * linearSlop;
	R3_ASSERT( target > tolerance );

	float t1 = 0.0f;
	const int maxIterations = 25;
	int distanceIterations = 0;

	// Prepare input for distance query.
	r3SimplexCache cache = { 0 };
	r3DistanceInput distanceInput = { 0 };
	distanceInput.proxyA = proxyA;
	distanceInput.proxyB = proxyB;
	distanceInput.useRadii = false;

	// The outer loop progressively attempts to compute new separating axes.
	// This loop terminates when an axis is repeated (no progress is made).
	for ( ;; )
	{
		// Get the distance between shapes. We can also use the results to get a separating axis.
		r3Transform xfA = r3GetSweepTransform( &sweepA, t1 );
		r3Transform xfB = r3GetSweepTransform( &sweepB, t1 );
		distanceInput.transform = r3InvMulTransforms( xfA, xfB );
		r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );
		output.distance = distanceOutput.distance;

		// The distance query runs in frame A, project the witness data back to the shifted world
		r3Vec3 worldNormal = r3RotateVector( xfA.q, distanceOutput.normal );
		r3Vec3 worldPointA = r3TransformPoint( xfA, distanceOutput.pointA );
		r3Vec3 worldPointB = r3TransformPoint( xfA, distanceOutput.pointB );

		output.distanceIterations += 1;
		distanceIterations += 1;

		// If the shapes are overlapped, we give up on continuous collision.
		if ( distanceOutput.distance <= 0.0f )
		{
			output.state = r3_toiStateOverlapped;
			output.fraction = 0.0f;

			// Averaged hit point
			r3Vec3 pA = r3MulAdd( worldPointA, proxyA.radius, worldNormal );
			r3Vec3 pB = r3MulAdd( worldPointB, -proxyB.radius, worldNormal );
			output.point = r3Lerp( pA, pB, 0.5f );
			output.point = r3Add( output.point, origin );
			output.normal = worldNormal;

			break;
		}

		if ( distanceOutput.distance <= target + tolerance )
		{
			// Success!
			output.state = r3_toiStateHit;

			// Averaged hit point
			r3Vec3 pA = r3MulAdd( worldPointA, proxyA.radius, worldNormal );
			r3Vec3 pB = r3MulAdd( worldPointB, -proxyB.radius, worldNormal );
			output.point = r3Lerp( pA, pB, 0.5f );
			output.point = r3Add( output.point, origin );
			output.normal = worldNormal;
			output.fraction = t1;
			break;
		}

		if ( distanceIterations == maxIterations )
		{
			// Progress too slow. This can happen when a capsule rotates around a
			// triangle vertex.
			output.state = r3_toiStateFailed;
			output.fraction = t1;

			// Averaged hit point
			r3Vec3 pA = r3MulAdd( worldPointA, input->proxyA.radius, worldNormal );
			r3Vec3 pB = r3MulAdd( worldPointB, -input->proxyB.radius, worldNormal );
			output.point = r3Lerp( pA, pB, 0.5f );
			output.point = r3Add( output.point, origin );
			output.normal = worldNormal;
			break;
		}

		// Initialize the separating axis.
		r3SeparationFunction function =
			r3MakeSeparationFunction( cache, &proxyA, &sweepA, &proxyB, &sweepB, worldNormal, t1 );

#if R3_ENABLE_VALIDATION && 0
		// todo this can give a negative value for diagonal edge contact on faces, typical GJK problem
		// to fix this I think the separation function would need to identify faces
		{
			int index1, index2;
			float minSeparation = r3FindMinSeparation( &function, &index1, &index2, t1 );
			// SAT should give a closer result than GJK
			R3_VALIDATE( minSeparation > target - tolerance && minSeparation - distanceOutput.distance < 0.1f * R3_LINEAR_SLOP );
		}
#endif

		// Compute the TOI on the separating axis. We do this by successively resolving the deepest point.
		bool done = false;
		float t2 = tMax;
		int pushBackIterations = 0;
		for ( ;; )
		{
			int indexA, indexB;
			float s2 = r3FindMinSeparation( &function, &indexA, &indexB, t2 );

			// Dump the function seen by the root finder
			// 			for ( int Step = 0; Step <= 100; ++Step )
			// 				{
			// 				float Alpha = 0.01f * Step;
			// 				float Separation = Function.Evaluate( Index1, Index2, Alpha );
			//
			// 				r3Report( "s(%4.2g) = %g\n", Alpha, Separation );
			// 				}

			// Is the final configuration separated?
			if ( s2 - target > tolerance )
			{
				// Success!
				output.state = r3_toiStateSeparated;
				output.fraction = input->maxFraction;
				done = true;
				break;
			}

			// Has the separation reached tolerance?
			if ( s2 >= target - tolerance )
			{
				// Advance the sweeps
				t1 = t2;
				break;
			}

			// Compute the initial separation of the witness points
			float s1 = r3EvaluateSeparation( &function, indexA, indexB, t1 );

			// Check for overlap. This might happen if the root finder runs out of iterations.
			if ( s1 < target - tolerance )
			{
				// Failed!
				R3_VALIDATE( false );
				output.state = r3_toiStateFailed;
				output.fraction = t1;
				done = true;
				break;
			}

			// Has the separation reached tolerance?
			if ( s1 <= target + tolerance )
			{
				// Success! t1 should hold the TOI (could be 0.0)
				output.state = r3_toiStateHit;
				output.fraction = t1;
				done = true;
				break;
			}

			// Compute 1D root of: f(x) - target = 0
			int rootIterationCount = 0;
			int maxRootIterations = 50;
			float a1 = t1;
			float a2 = t2;
			for ( ;; )
			{
				// Use a mix of false position and bisection.
				float t;
				if ( rootIterationCount & 1 )
				{
					// False position to improve convergence.
					t = a1 + ( target - s1 ) * ( a2 - a1 ) / ( s2 - s1 );
				}
				else
				{
					// Bisection to guarantee progress.
					t = 0.5f * ( a1 + a2 );
				}

				output.rootIterations += 1;
				rootIterationCount += 1;

				float s = r3EvaluateSeparation( &function, indexA, indexB, t );

				// Has the separation reached tolerance?
				if ( r3AbsFloat( s - target ) <= tolerance )
				{
					// t2 holds a tentative value for t1
					t2 = t;
					break;
				}

				// Ensure we continue to bracket the root.
				if ( s > target )
				{
					a1 = t;
					s1 = s;
				}
				else
				{
					a2 = t;
					s2 = s;
				}

				if ( rootIterationCount == maxRootIterations )
				{
					R3_VALIDATE( false );
					break;
				}
			}

			// Restart the inner loop if we have a failing edge case.
			if ( rootIterationCount == maxRootIterations - 1 && function.type == r3_separationEdges )
			{
				R3_VALIDATE( false );

				rootIterationCount = 0;
				t2 = input->maxFraction;
				r3ForceFixedAxis( &function, t1 );
				R3_ASSERT( function.type != r3_separationEdges );
			}

			output.pushBackIterations += 1;
			pushBackIterations += 1;

			if ( pushBackIterations == maxPushBackIterations )
			{
				break;
			}
		}

		if ( done )
		{
			// Averaged hit point
			r3Vec3 pA = r3MulAdd( worldPointA, input->proxyA.radius, worldNormal );
			r3Vec3 pB = r3MulAdd( worldPointB, -input->proxyB.radius, worldNormal );
			output.point = r3Lerp( pA, pB, 0.5f );
			output.point = r3Add( output.point, origin );
			output.normal = worldNormal;
			break;
		}
	}

	// It is expected that the state and fraction are set before reaching this
	R3_ASSERT( output.state != r3_toiStateUnknown );
	R3_ASSERT( output.fraction >= 0.0f );

	return output;
}
