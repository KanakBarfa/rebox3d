// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include "rebox3d/types.h"

#include <arm_neon.h>

// wide float holds 4 numbers
typedef float32x4_t r3FloatW4;

static inline r3FloatW4 r3ZeroW4( void )
{
	return vdupq_n_f32( 0.0f );
}

static inline r3FloatW4 r3SplatW4( float scalar )
{
	return vdupq_n_f32( scalar );
}

static inline r3FloatW4 r3SetW4( float a, float b, float c, float d )
{
	float32_t array[4] = { a, b, c, d };
	return vld1q_f32( array );
}

static inline r3FloatW4 r3LoadW4( const float* data )
{
	return vld1q_f32( data );
}

static inline void r3StoreW4( float* data, r3FloatW4 a )
{
	vst1q_f32( data, a );
}

static inline r3FloatW4 r3NegW4( r3FloatW4 a )
{
	return vnegq_f32( a );
}

static inline r3FloatW4 r3AbsW4( r3FloatW4 a )
{
	return vabsq_f32( a );
}

static inline r3FloatW4 r3AddW4( r3FloatW4 a, r3FloatW4 b )
{
	return vaddq_f32( a, b );
}

static inline r3FloatW4 r3SubW4( r3FloatW4 a, r3FloatW4 b )
{
	return vsubq_f32( a, b );
}

static inline r3FloatW4 r3MulW4( r3FloatW4 a, r3FloatW4 b )
{
	return vmulq_f32( a, b );
}

static inline r3FloatW4 r3DivW4( r3FloatW4 a, r3FloatW4 b )
{
	return vdivq_f32( a, b );
}

static inline r3FloatW4 r3SqrtW4( r3FloatW4 a )
{
	return vsqrtq_f32( a );
}

// Cannot use real FMA because it doesn't match the non-SIMD path
static inline r3FloatW4 r3MulAddW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 c )
{
	return vaddq_f32( a, vmulq_f32( b, c ) );
}

static inline r3FloatW4 r3MinW4( r3FloatW4 a, r3FloatW4 b )
{
	return vminq_f32( a, b );
}

static inline r3FloatW4 r3MaxW4( r3FloatW4 a, r3FloatW4 b )
{
	return vmaxq_f32( a, b );
}

static inline r3FloatW4 r3AndW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( a ), vreinterpretq_u32_f32( b ) ) );
}

static inline r3FloatW4 r3OrW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vorrq_u32( vreinterpretq_u32_f32( a ), vreinterpretq_u32_f32( b ) ) );
}

// a & ~b
static inline r3FloatW4 r3AndNotW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vbicq_u32( vreinterpretq_u32_f32( a ), vreinterpretq_u32_f32( b ) ) );
}

static inline r3FloatW4 r3SoftMaskW4( const int* indexA, const int* indexB )
{
	int32x4_t zero = vdupq_n_s32( 0 );
	uint32x4_t a = vceqq_s32( vld1q_s32( (const int32_t*)indexA ), zero );
	uint32x4_t b = vceqq_s32( vld1q_s32( (const int32_t*)indexB ), zero );
	return vreinterpretq_f32_u32( vorrq_u32( a, b ) );
}

static inline r3FloatW4 r3GreaterThanW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vcgtq_f32( a, b ) );
}

static inline r3FloatW4 r3LessThanW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vcltq_f32( a, b ) );
}

static inline r3FloatW4 r3EqualsW4( r3FloatW4 a, r3FloatW4 b )
{
	return vreinterpretq_f32_u32( vceqq_f32( a, b ) );
}

static inline bool r3AllZeroW4( r3FloatW4 a )
{
	// Create a zero vector for comparison
	r3FloatW4 zero = vdupq_n_f32( 0.0f );

	// Compare the input vector with zero
	uint32x4_t cmp_result = vceqq_f32( a, zero );

// Check if all comparison results are non-zero using vminvq
#ifdef __ARM_FEATURE_SVE
	// ARM v8.2+ has horizontal minimum instruction
	return vminvq_u32( cmp_result ) != 0;
#else
	// For older ARM architectures, we need to manually check all lanes
	return vgetq_lane_u32( cmp_result, 0 ) != 0 && vgetq_lane_u32( cmp_result, 1 ) != 0 && vgetq_lane_u32( cmp_result, 2 ) != 0 &&
		   vgetq_lane_u32( cmp_result, 3 ) != 0;
#endif
}

// _mm_movemask_ps equivalent, compatible with ARM v7.
static inline bool r3AnyTrueW4( r3FloatW4 mask )
{
	uint32x4_t m = vreinterpretq_u32_f32( mask );
	uint32x2_t p = vorr_u32( vget_low_u32( m ), vget_high_u32( m ) );
	return ( vget_lane_u32( p, 0 ) | vget_lane_u32( p, 1 ) ) != 0;
}

static inline int r3MoveMaskW4( r3FloatW4 mask )
{
	const int32_t shifts[4] = { 0, 1, 2, 3 };
	uint32x4_t bits = vshlq_u32( vshrq_n_u32( vreinterpretq_u32_f32( mask ), 31 ), vld1q_s32( shifts ) );
	uint32x2_t p = vorr_u32( vget_low_u32( bits ), vget_high_u32( bits ) );
	return (int)( vget_lane_u32( p, 0 ) | vget_lane_u32( p, 1 ) );
}

// component-wise returns mask ? b : a
static inline r3FloatW4 r3BlendW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 mask )
{
	uint32x4_t mask32 = vreinterpretq_u32_f32( mask );
	return vbslq_f32( mask32, b, a );
}

static inline r3FloatW4 r3EmbedIndexW4( r3FloatW4 value, int baseIndex, int bitCount )
{
	uint32_t mask = ( 1u << bitCount ) - 1;
	const int32_t lanes[4] = { 0, 1, 2, 3 };
	int32x4_t index = vaddq_s32( vdupq_n_s32( baseIndex ), vld1q_s32( lanes ) );
	uint32x4_t clearLow = vdupq_n_u32( ~mask );
	uint32x4_t bits = vorrq_u32( vandq_u32( vreinterpretq_u32_f32( value ), clearLow ), vreinterpretq_u32_s32( index ) );
	return vreinterpretq_f32_u32( bits );
}

static inline int r3MinIndexW4( r3FloatW4 a, int bitCount )
{
	float32x2_t m = vmin_f32( vget_low_f32( a ), vget_high_f32( a ) );
	m = vpmin_f32( m, m );
	uint32_t bits = vget_lane_u32( vreinterpret_u32_f32( m ), 0 );
	return (int)( bits & ( ( 1u << bitCount ) - 1 ) );
}

typedef struct r3AABBV
{
	float32x4_t lower;
	float32x4_t upper;
} r3AABBV;

R3_FORCE_INLINE r3AABBV r3LoadAABBV( const r3AABB* aabb )
{
	const float* base = &aabb->lowerBound.x;

	// Offset to avoid reading off the end (avoid UB).
	// [lz ux uy uz]
	float32x4_t v1 = vld1q_f32( base + 2 );
	r3AABBV result;
	// [lx ly lz -]
	result.lower = vld1q_f32( base );
	// [ux uy uz -]
	result.upper = vextq_f32( v1, v1, 1 );
	return result;
}

R3_FORCE_INLINE bool r3OverlapAABBV( r3AABBV a, r3AABBV b )
{
	static const uint32_t laneMask[4] = { 0, 0, 0, 0xFFFFFFFFu };
	uint32x4_t test = vandq_u32( vcleq_f32( a.lower, b.upper ), vcleq_f32( b.lower, a.upper ) );
	return vminvq_u32( vorrq_u32( test, vld1q_u32( laneMask ) ) ) != 0;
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
	result.lower = vminq_f32( a.lower, b.lower );
	result.upper = vmaxq_f32( a.upper, b.upper );
	return result;
}

R3_FORCE_INLINE r3AABBV r3UnionPairV( const r3TreeNode* pair )
{
	return r3UnionAABBV( r3LoadAABBV( &pair[0].aabb ), r3LoadAABBV( &pair[1].aabb ) );
}

R3_FORCE_INLINE void r3StoreAABBV( r3AABB* aabb, r3AABBV value, bool condition )
{
	float32x4_t raw0 = vsetq_lane_f32( vgetq_lane_f32( value.upper, 0 ), value.lower, 3 );
	float32x4_t rotated = vextq_f32( value.upper, value.upper, 1 );
	float32x4_t raw1 = vcombine_f32( vget_high_f32( raw0 ), vget_low_f32( rotated ) );

	float* base = &aabb->lowerBound.x;
	uint32x4_t mask = vdupq_n_u32( condition ? 0xFFFFFFFFu : 0u );
	vst1q_f32( base, vbslq_f32( mask, raw0, vld1q_f32( base ) ) );
	vst1q_f32( base + 2, vbslq_f32( mask, raw1, vld1q_f32( base + 2 ) ) );
}

R3_FORCE_INLINE void r3TransposeW4( r3FloatW4 r0, r3FloatW4 r1, r3FloatW4 r2, r3FloatW4 r3, r3FloatW4* c0, r3FloatW4* c1,
									r3FloatW4* c2, r3FloatW4* c3 )
{
	r3FloatW4 t0 = vzip1q_f32( r0, r2 );
	r3FloatW4 t1 = vzip1q_f32( r1, r3 );
	r3FloatW4 t2 = vzip2q_f32( r0, r2 );
	r3FloatW4 t3 = vzip2q_f32( r1, r3 );
	*c0 = vzip1q_f32( t0, t1 );
	*c1 = vzip2q_f32( t0, t1 );
	*c2 = vzip1q_f32( t2, t3 );
	*c3 = vzip2q_f32( t2, t3 );
}
