// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "simd.h"

#include "platform.h"

#include <stdbool.h>
#include <stdint.h>

static r3AtomicInt r3_simdWidth;

#if defined( R3_SIMD_HAS_WIDTH_8 )

#if defined( _MSC_VER )
#include <intrin.h>
#endif

// This code enables runtime dispatch to AVX2.
// Inspired by https://github.com/simdjson/simdjson/blob/master/src/internal/isadetection.h

static void r3CpuId( unsigned int leaf, unsigned int subLeaf, unsigned int registers[4] )
{
#if defined( _MSC_VER )
	int info[4];
	__cpuidex( info, (int)leaf, (int)subLeaf );
	registers[0] = (unsigned int)info[0];
	registers[1] = (unsigned int)info[1];
	registers[2] = (unsigned int)info[2];
	registers[3] = (unsigned int)info[3];
#else
	// clang cpuid.h can give the rbx swap register the same register as the leaf input, clobbering rbx
	__asm__ volatile( "cpuid"
					  : "=a"( registers[0] ), "=b"( registers[1] ), "=c"( registers[2] ), "=d"( registers[3] )
					  : "a"( leaf ), "c"( subLeaf ) );
#endif
}

static uint64_t r3GetExtendedControlRegister( void )
{
#if defined( _MSC_VER ) && !defined( __clang__ )
	return _xgetbv( 0 );
#else
	uint32_t low, high;
	__asm__ volatile( "xgetbv" : "=a"( low ), "=d"( high ) : "c"( 0 ) );
	return ( (uint64_t)high << 32 ) | low;
#endif
}

static bool r3HasAVX2( void )
{
	unsigned int registers[4];
	r3CpuId( 0, 0, registers );
	if ( registers[0] < 7 )
	{
		return false;
	}

	r3CpuId( 1, 0, registers );
	unsigned int osxsaveAndAvx = ( 1u << 27 ) | ( 1u << 28 );
	if ( ( registers[2] & osxsaveAndAvx ) != osxsaveAndAvx )
	{
		return false;
	}

	if ( ( r3GetExtendedControlRegister() & 6 ) != 6 )
	{
		return false;
	}

	r3CpuId( 7, 0, registers );
	return ( registers[1] & ( 1u << 5 ) ) != 0;
}

#endif

static int r3DetectSIMDWidth( void )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	return r3HasAVX2() ? 8 : 4;
#else
	return 4;
#endif
}

int r3GetSIMDWidth( void )
{
	int width = r3AtomicLoadInt( &r3_simdWidth );
	if ( width == 0 )
	{
		width = r3DetectSIMDWidth();
		r3AtomicStoreInt( &r3_simdWidth, width );
	}

	return width;
}

bool r3IsAVX2Available( void )
{
	return r3DetectSIMDWidth() == 8;
}

void r3SetSIMDWidth( int width )
{
	R3_ASSERT( width == 0 || width == 4 || width == 8 );
	if ( width == 8 && r3DetectSIMDWidth() != 8 )
	{
		width = 4;
	}

	r3AtomicStoreInt( &r3_simdWidth, width );
}

#if defined( R3_SIMD_SSE2 )

#define R3_TRANSPOSE3( C1, C2, C3 )                                                                                              \
	{                                                                                                                            \
		r3V32 T1 = _mm_unpacklo_ps( ( C1 ), ( C2 ) );                                                                            \
		r3V32 T2 = _mm_unpackhi_ps( ( C1 ), ( C2 ) );                                                                            \
		( C1 ) = _mm_shuffle_ps( ( T1 ), ( C3 ), _MM_SHUFFLE( 0, 0, 1, 0 ) );                                                    \
		( C2 ) = _mm_shuffle_ps( ( T1 ), ( C3 ), _MM_SHUFFLE( 1, 1, 3, 2 ) );                                                    \
		( C3 ) = _mm_shuffle_ps( ( T2 ), ( C3 ), _MM_SHUFFLE( 2, 2, 1, 0 ) );                                                    \
	}

static inline r3V32 r3SplatXV( r3V32 v )
{
	return _mm_shuffle_ps( v, v, _MM_SHUFFLE( 0, 0, 0, 0 ) );
}

static inline r3V32 r3SplatYV( r3V32 v )
{
	return _mm_shuffle_ps( v, v, _MM_SHUFFLE( 1, 1, 1, 1 ) );
}

static inline r3V32 r3SplatZV( r3V32 v )
{
	return _mm_shuffle_ps( v, v, _MM_SHUFFLE( 2, 2, 2, 2 ) );
}

static inline bool r3AnyGreaterEq3V( r3V32 a, r3V32 b )
{
	r3V32 v = _mm_cmpge_ps( a, b );
	return ( _mm_movemask_ps( v ) & 0x07 ) != 0;
}

static inline r3V32 r3Dot3V( r3V32 a, r3V32 b )
{
	r3V32 m = _mm_mul_ps( a, b );
	r3V32 x = _mm_shuffle_ps( m, m, _MM_SHUFFLE( 0, 0, 0, 0 ) );
	r3V32 y = _mm_shuffle_ps( m, m, _MM_SHUFFLE( 1, 1, 1, 1 ) );
	r3V32 z = _mm_shuffle_ps( m, m, _MM_SHUFFLE( 2, 2, 2, 2 ) );

	return _mm_add_ps( _mm_add_ps( x, y ), z );
}

#else

#define R3_TRANSPOSE3( C1, C2, C3 )                                                                                              \
	{                                                                                                                            \
		float temp1 = C1.y;                                                                                                      \
		float temp2 = C1.z;                                                                                                      \
		float temp3 = C2.z;                                                                                                      \
                                                                                                                                 \
		C1.y = C2.x;                                                                                                             \
		C1.z = C3.x;                                                                                                             \
		C2.z = C3.y;                                                                                                             \
                                                                                                                                 \
		C2.x = temp1;                                                                                                            \
		C3.x = temp2;                                                                                                            \
		C3.y = temp3;                                                                                                            \
	}

static inline r3V32 r3SplatXV( r3V32 a )
{
	return R3_LITERAL( r3V32 ){ a.x, a.x, a.x };
}

static inline r3V32 r3SplatYV( r3V32 a )
{
	return R3_LITERAL( r3V32 ){ a.y, a.y, a.y };
}

static inline r3V32 r3SplatZV( r3V32 a )
{
	return R3_LITERAL( r3V32 ){ a.z, a.z, a.z };
}

static inline bool r3AnyGreaterEq3V( r3V32 a, r3V32 b )
{
	return a.x >= b.x || a.y >= b.y || a.z >= b.z;
}

static inline r3V32 r3Dot3V( r3V32 a, r3V32 b )
{
	float d = a.x * b.x + a.y * b.y + a.z * b.z;
	return R3_LITERAL( r3V32 ){ d, d, d };
}

#endif

bool r3TestBoundsTriangleOverlap( r3V32 nodeCenter, r3V32 nodeExtent, r3V32 vertex1, r3V32 vertex2, r3V32 vertex3 )
{
	r3V32 two = r3SplatV( 2.0f );

	// Setup triangle
	vertex1 = r3SubV( vertex1, nodeCenter );
	vertex2 = r3SubV( vertex2, nodeCenter );
	vertex3 = r3SubV( vertex3, nodeCenter );

	// Face separation
	r3V32 triangleMin = r3MinV( vertex1, r3MinV( vertex2, vertex3 ) );
	r3V32 triangleMax = r3MaxV( vertex1, r3MaxV( vertex2, vertex3 ) );

	r3V32 separation1 = r3SubV( triangleMin, nodeExtent );
	r3V32 separation2 = r3AddV( triangleMax, nodeExtent );

	r3V32 faceSeparation = r3MaxV( separation1, r3NegV( separation2 ) );
	if ( r3AnyGreater3V( faceSeparation, r3_zeroV ) )
	{
		return false;
	}

	// SAT: Face separation
	r3V32 edge1 = r3SubV( vertex2, vertex1 );
	r3V32 edge2 = r3SubV( vertex3, vertex2 );
	r3V32 edge3 = r3SubV( vertex1, vertex3 );

	r3V32 normal = r3CrossV( edge1, edge2 );

	r3V32 triangleSeparation = r3SubV( r3AbsV( r3Dot3V( normal, vertex1 ) ), r3Dot3V( r3AbsV( normal ), nodeExtent ) );
	if ( r3AnyGreater3V( triangleSeparation, r3_zeroV ) )
	{
		return false;
	}

	// SAT: Edge separation
	r3V32 edgeSeparation1 = r3SubV( r3SubV( r3AbsV( r3CrossV( edge1, r3AddV( vertex1, vertex3 ) ) ), r3AbsV( r3CrossV( edge1, edge3 ) ) ),
									r3MulV( two, r3ModifiedCrossV( r3AbsV( edge1 ), nodeExtent ) ) );
	if ( r3AnyGreater3V( edgeSeparation1, r3_zeroV ) )
	{
		return false;
	}

	r3V32 edgeSeparation2 = r3SubV( r3SubV( r3AbsV( r3CrossV( edge2, r3AddV( vertex1, vertex2 ) ) ), r3AbsV( r3CrossV( edge2, edge1 ) ) ),
									r3MulV( two, r3ModifiedCrossV( r3AbsV( edge2 ), nodeExtent ) ) );
	if ( r3AnyGreater3V( edgeSeparation2, r3_zeroV ) )
	{
		return false;
	}

	r3V32 edgeSeparation3 = r3SubV( r3SubV( r3AbsV( r3CrossV( edge3, r3AddV( vertex2, vertex3 ) ) ), r3AbsV( r3CrossV( edge3, edge2 ) ) ),
									r3MulV( two, r3ModifiedCrossV( r3AbsV( edge3 ), nodeExtent ) ) );
	if ( r3AnyGreater3V( edgeSeparation3, r3_zeroV ) )
	{
		return false;
	}

	return true;
}

float r3IntersectRayTriangle( r3V32 rayStart, r3V32 rayDelta, r3V32 vertex1, r3V32 vertex2, r3V32 vertex3 )
{
	// Test if ray intersects this triangle sharing same calculations for each triangle
	{
		r3V32 edge1 = r3SubV( vertex3, vertex2 );
		r3V32 edge2 = r3SubV( vertex1, vertex3 );
		r3V32 edge3 = r3SubV( vertex2, vertex1 );

		r3V32 midPoint1 = r3MulV( r3_halfV, r3AddV( vertex2, vertex3 ) );
		r3V32 midPoint2 = r3MulV( r3_halfV, r3AddV( vertex3, vertex1 ) );
		r3V32 midPoint3 = r3MulV( r3_halfV, r3AddV( vertex1, vertex2 ) );

		r3V32 normal1 = r3CrossV( edge1, r3SubV( midPoint1, rayStart ) );
		r3V32 normal2 = r3CrossV( edge2, r3SubV( midPoint2, rayStart ) );
		r3V32 normal3 = r3CrossV( edge3, r3SubV( midPoint3, rayStart ) );
		R3_TRANSPOSE3( normal1, normal2, normal3 );

		r3V32 rayDeltaX = r3SplatXV( rayDelta );
		r3V32 rayDeltaY = r3SplatYV( rayDelta );
		r3V32 rayDeltaZ = r3SplatZV( rayDelta );

		r3V32 volumes = r3AddV( r3AddV( r3MulV( normal1, rayDeltaX ), r3MulV( normal2, rayDeltaY ) ), r3MulV( normal3, rayDeltaZ ) );
		if ( r3AnyLess3V( volumes, r3_zeroV ) )
		{
			return 1.0f;
		}
	}

	// Compute intersection with triangle plane
	r3V32 edge1 = r3SubV( vertex2, vertex1 );
	r3V32 edge2 = r3SubV( vertex3, vertex1 );
	r3V32 normal = r3CrossV( edge1, edge2 );

	r3V32 denominator = r3Dot3V( normal, rayDelta );
	if ( r3AnyGreaterEq3V( denominator, r3_zeroV ) )
	{
		return 1.0f;
	}

	r3V32 lambda = r3DivV( r3Dot3V( normal, r3SubV( vertex1, rayStart ) ), denominator );
	if ( r3AnyLessEq3V( lambda, r3_zeroV ) )
	{
		return 1.0f;
	}

	lambda = r3MinV( lambda, r3_oneV );
	return r3GetXV( lambda );
}
