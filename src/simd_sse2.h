// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include "rebox3d/types.h"

#include <emmintrin.h>

// wide float holds 4 numbers
typedef __m128 r3FloatW4;

static inline r3FloatW4 r3ZeroW4( void )
{
	return _mm_setzero_ps();
}

static inline r3FloatW4 r3SplatW4( float scalar )
{
	return _mm_set1_ps( scalar );
}

static inline r3FloatW4 r3SetW4( float a, float b, float c, float d )
{
	return _mm_setr_ps( a, b, c, d );
}

static inline r3FloatW4 r3LoadW4( const float* data )
{
	return _mm_loadu_ps( data );
}

static inline void r3StoreW4( float* data, r3FloatW4 a )
{
	_mm_storeu_ps( data, a );
}

static inline r3FloatW4 r3NegW4( r3FloatW4 a )
{
	// Create a mask with the sign bit set for each element
	__m128 mask = _mm_set1_ps( -0.0f );

	// XOR the input with the mask to negate each element
	return _mm_xor_ps( a, mask );
}

static inline r3FloatW4 r3AbsW4( r3FloatW4 a )
{
	return _mm_andnot_ps( _mm_set1_ps( -0.0f ), a );
}

static inline r3FloatW4 r3AddW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_add_ps( a, b );
}

static inline r3FloatW4 r3SubW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_sub_ps( a, b );
}

static inline r3FloatW4 r3MulW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_mul_ps( a, b );
}

static inline r3FloatW4 r3DivW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_div_ps( a, b );
}

static inline r3FloatW4 r3SqrtW4( r3FloatW4 a )
{
	return _mm_sqrt_ps( a );
}

// a + b * c
static inline r3FloatW4 r3MulAddW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 c )
{
	return _mm_add_ps( a, _mm_mul_ps( b, c ) );
}

static inline r3FloatW4 r3MinW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_min_ps( a, b );
}

static inline r3FloatW4 r3MaxW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_max_ps( a, b );
}

static inline r3FloatW4 r3AndW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_and_ps( a, b );
}

static inline r3FloatW4 r3OrW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_or_ps( a, b );
}

// a & ~b
static inline r3FloatW4 r3AndNotW4( r3FloatW4 a, r3FloatW4 b )
{
	// Arguments are reversed
	return _mm_andnot_ps( b, a );
}

// This is used to optimize selection of contact softness.
static inline r3FloatW4 r3SoftMaskW4( const int* indexA, const int* indexB )
{
	__m128i zero = _mm_setzero_si128();
	__m128i a = _mm_cmpeq_epi32( _mm_loadu_si128( (const __m128i*)indexA ), zero );
	__m128i b = _mm_cmpeq_epi32( _mm_loadu_si128( (const __m128i*)indexB ), zero );
	return _mm_castsi128_ps( _mm_or_si128( a, b ) );
}

static inline r3FloatW4 r3GreaterThanW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_cmpgt_ps( a, b );
}

static inline r3FloatW4 r3LessThanW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_cmplt_ps( a, b );
}

static inline r3FloatW4 r3EqualsW4( r3FloatW4 a, r3FloatW4 b )
{
	return _mm_cmpeq_ps( a, b );
}

static inline bool r3AllZeroW4( r3FloatW4 a )
{
	// Compare each element with zero
	r3FloatW4 zero = _mm_setzero_ps();
	r3FloatW4 cmp = _mm_cmpeq_ps( a, zero );

	// Create a mask from the comparison results
	int mask = _mm_movemask_ps( cmp );

	// If all elements are zero, the mask will be 0xF (1111 in binary)
	return mask == 0xF;
}

static inline bool r3AnyTrueW4( r3FloatW4 mask )
{
	return _mm_movemask_ps( mask ) != 0;
}

static inline int r3MoveMaskW4( r3FloatW4 mask )
{
	return _mm_movemask_ps( mask );
}

// component-wise returns mask ? b : a
static inline r3FloatW4 r3BlendW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 mask )
{
	return _mm_or_ps( _mm_and_ps( mask, b ), _mm_andnot_ps( mask, a ) );
}

// Replace the low bitCount mantissa bits of each lane with baseIndex + lane. The value must be
// positive so the embedded index sorts with the value, and ties fall to the lower index.
static inline r3FloatW4 r3EmbedIndexW4( r3FloatW4 value, int baseIndex, int bitCount )
{
	int mask = ( 1 << bitCount ) - 1;
	__m128i index = _mm_add_epi32( _mm_set1_epi32( baseIndex ), _mm_setr_epi32( 0, 1, 2, 3 ) );
	__m128 clearLow = _mm_castsi128_ps( _mm_set1_epi32( ~mask ) );
	return _mm_or_ps( _mm_and_ps( value, clearLow ), _mm_castsi128_ps( index ) );
}

// Recovers the index embedded by r3EmbedIndexW4 from the lane holding the minimum.
static inline int r3MinIndexW4( r3FloatW4 a, int bitCount )
{
	a = _mm_min_ps( a, _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
	a = _mm_min_ps( a, _mm_shuffle_ps( a, a, _MM_SHUFFLE( 1, 0, 3, 2 ) ) );
	return _mm_cvtsi128_si32( _mm_castps_si128( a ) ) & ( ( 1 << bitCount ) - 1 );
}

R3_FORCE_INLINE void r3TransposeW4( r3FloatW4 r0, r3FloatW4 r1, r3FloatW4 r2, r3FloatW4 r3, r3FloatW4* c0, r3FloatW4* c1,
									r3FloatW4* c2, r3FloatW4* c3 )
{
	r3FloatW4 t0 = _mm_unpacklo_ps( r0, r2 );
	r3FloatW4 t1 = _mm_unpacklo_ps( r1, r3 );
	r3FloatW4 t2 = _mm_unpackhi_ps( r0, r2 );
	r3FloatW4 t3 = _mm_unpackhi_ps( r1, r3 );
	*c0 = _mm_unpacklo_ps( t0, t1 );
	*c1 = _mm_unpackhi_ps( t0, t1 );
	*c2 = _mm_unpacklo_ps( t2, t3 );
	*c3 = _mm_unpackhi_ps( t2, t3 );
}

// The following are SIMD definitions for operations where a wide register is
// used to store a single 3D vector, rather than SOA data for proper "wide" SIMD.
// For such uses, there's no benefit to using AVX2 8-wide registers; we're only using 3 lanes.
// For that reason, we unconditionally use SSE, even if AVX2 is available.

// wide float holds 4 numbers
typedef __m128 r3V32;

typedef union b3128
{
	r3V32 v;
	float f[4];
} b3128;

#if defined( _MSC_VER ) && !defined( __clang__ )

static const r3V32 r3_zeroV = { { 0.0f, 0.0f, 0.0f, 0.0f } };
static const r3V32 r3_halfV = { { 0.5f, 0.5f, 0.5f, 0.5f } };
static const r3V32 r3_oneV = { { 1.0f, 1.0f, 1.0f, 1.0f } };

#else

static const r3V32 r3_zeroV = { 0.0f, 0.0f, 0.0f, 0.0f };
static const r3V32 r3_halfV = { 0.5f, 0.5f, 0.5f, 0.5f };
static const r3V32 r3_oneV = { 1.0f, 1.0f, 1.0f, 1.0f };

#endif

static inline r3V32 r3AddV( r3V32 a, r3V32 b )
{
	return _mm_add_ps( a, b );
}

static inline r3V32 r3SubV( r3V32 a, r3V32 b )
{
	return _mm_sub_ps( a, b );
}

static inline r3V32 r3MulV( r3V32 a, r3V32 b )
{
	return _mm_mul_ps( a, b );
}

static inline r3V32 r3DivV( r3V32 a, r3V32 b )
{
	return _mm_div_ps( a, b );
}

static inline r3V32 r3NegV( r3V32 a )
{
	return _mm_sub_ps( _mm_setzero_ps(), a );
}

static inline r3V32 r3LoadV( const float* src )
{
	// Loads exactly 12 bytes: 8 via movsd, 4 via movss.
	// Result lane 3 is implicitly zero from the partial loads.
	__m128 xy = _mm_castpd_ps( _mm_load_sd( (const double*)( src ) ) );
	__m128 z = _mm_load_ss( src + 2 );
	return _mm_movelh_ps( xy, z ); // { src[0], src[1], src[2], 0.0f }
}

static inline r3V32 r3ZeroV( void )
{
	return _mm_setzero_ps();
}

static inline float r3GetXV( r3V32 a )
{
	return _mm_cvtss_f32( a );
}

static inline float r3GetYV( r3V32 a )
{
	return _mm_cvtss_f32( _mm_shuffle_ps( a, a, _MM_SHUFFLE( 1, 1, 1, 1 ) ) );
}

static inline float r3GetZV( r3V32 a )
{
	return _mm_cvtss_f32( _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 2, 2 ) ) );
}

static inline float r3GetV( r3V32 a, int index )
{
	b3128 b;
	b.v = a;
	return b.f[index];
}

static inline r3V32 r3SplatV( float x )
{
	return _mm_set_ps1( x );
}

static inline r3V32 r3AbsV( r3V32 a )
{
	// Abs( V ) = Max( -V, V )
	r3V32 zero = _mm_setzero_ps();
	return _mm_max_ps( _mm_sub_ps( zero, a ), a );
}

static inline r3V32 r3MinV( r3V32 a, r3V32 b )
{
	return _mm_min_ps( a, b );
}

static inline r3V32 r3MaxV( r3V32 a, r3V32 b )
{
	return _mm_max_ps( a, b );
}

static inline r3V32 r3CrossV( r3V32 a, r3V32 b )
{
	r3V32 yzX1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 0, 2, 1 ) );
	r3V32 zxY1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 1, 0, 2 ) );
	r3V32 yzX2 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 2, 1 ) );
	r3V32 zxY2 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 1, 0, 2 ) );

	return _mm_sub_ps( _mm_mul_ps( yzX1, zxY2 ), _mm_mul_ps( zxY1, yzX2 ) );
}

static inline r3V32 r3ModifiedCrossV( r3V32 a, r3V32 b )
{
	r3V32 yzX1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 0, 2, 1 ) );
	r3V32 zxY1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 1, 0, 2 ) );
	r3V32 yzX2 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 2, 1 ) );
	r3V32 zxY2 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 1, 0, 2 ) );

	return _mm_add_ps( _mm_mul_ps( yzX1, zxY2 ), _mm_mul_ps( zxY1, yzX2 ) );
}

static inline bool r3AnyLess3V( r3V32 a, r3V32 b )
{
	r3V32 v = _mm_cmplt_ps( a, b );
	return ( _mm_movemask_ps( v ) & 0x07 ) != 0;
}

static inline bool r3AnyLessEq3V( r3V32 a, r3V32 b )
{
	r3V32 v = _mm_cmple_ps( a, b );
	return ( _mm_movemask_ps( v ) & 0x07 ) != 0;
}

static inline bool r3AnyGreater3V( r3V32 a, r3V32 b )
{
	r3V32 v = _mm_cmpgt_ps( a, b );
	return ( _mm_movemask_ps( v ) & 0x07 ) != 0;
}

static inline bool r3AllLessEq3V( r3V32 a, r3V32 b )
{
	r3V32 v = _mm_cmple_ps( a, b );
	return ( _mm_movemask_ps( v ) & 0x07 ) == 0x07;
}

typedef struct r3AABBV
{
	__m128 lower;
	__m128 upper;
} r3AABBV;

R3_FORCE_INLINE r3AABBV r3LoadAABBV( const r3AABB* aabb )
{
	const float* base = &aabb->lowerBound.x;
	// Same offset as Neon to avoid UB.
	__m128 v1 = _mm_loadu_ps( base + 2 );
	r3AABBV result;
	result.lower = _mm_loadu_ps( base );
	result.upper = _mm_shuffle_ps( v1, v1, _MM_SHUFFLE( 3, 3, 2, 1 ) );
	return result;
}

R3_FORCE_INLINE bool r3OverlapAABBV( r3AABBV a, r3AABBV b )
{
	__m128 test = _mm_and_ps( _mm_cmple_ps( a.lower, b.upper ), _mm_cmple_ps( b.lower, a.upper ) );
	return ( _mm_movemask_ps( test ) & 0x7 ) == 0x7;
}

R3_FORCE_INLINE bool r3OverlapNode( r3AABBV av, const r3TreeNode* node )
{
	return r3OverlapAABBV( av, r3LoadAABBV( &node->aabb ) );
}

R3_FORCE_INLINE bool r3OverlapV( const r3AABB* a, const r3AABB* b )
{
	return r3OverlapAABBV( r3LoadAABBV( a ), r3LoadAABBV( b ) );
}

R3_FORCE_INLINE r3AABBV r3UnionAABBV( r3AABBV a, r3AABBV b )
{
	r3AABBV result;
	result.lower = _mm_min_ps( a.lower, b.lower );
	result.upper = _mm_max_ps( a.upper, b.upper );
	return result;
}

R3_FORCE_INLINE r3AABBV r3UnionPairV( const r3TreeNode* pair )
{
	return r3UnionAABBV( r3LoadAABBV( &pair[0].aabb ), r3LoadAABBV( &pair[1].aabb ) );
}

// Conditionally store an AABB. Avoids a branch.
R3_FORCE_INLINE void r3StoreAABBV( r3AABB* aabb, r3AABBV value, bool condition )
{
	__m128 lane3 = _mm_castsi128_ps( _mm_set_epi32( -1, 0, 0, 0 ) );
	__m128 uxSplat = _mm_shuffle_ps( value.upper, value.upper, _MM_SHUFFLE( 0, 0, 0, 0 ) );
	__m128 raw0 = _mm_or_ps( _mm_andnot_ps( lane3, value.lower ), _mm_and_ps( lane3, uxSplat ) );
	__m128 raw1 = _mm_shuffle_ps( raw0, value.upper, _MM_SHUFFLE( 2, 1, 3, 2 ) );

	float* base = &aabb->lowerBound.x;
	__m128 mask = _mm_castsi128_ps( _mm_set1_epi32( condition ? -1 : 0 ) );
	__m128 old0 = _mm_loadu_ps( base );
	__m128 old1 = _mm_loadu_ps( base + 2 );
	_mm_storeu_ps( base, _mm_or_ps( _mm_and_ps( mask, raw0 ), _mm_andnot_ps( mask, old0 ) ) );
	_mm_storeu_ps( base + 2, _mm_or_ps( _mm_and_ps( mask, raw1 ), _mm_andnot_ps( mask, old1 ) ) );
}
