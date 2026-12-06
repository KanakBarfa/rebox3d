// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include "rebox3d/types.h"

#include <stdbool.h>

#if defined( R3_SIMD_ENABLED )

#if defined( R3_SIMD_NEON )
#include "simd_neon.h"
#endif

#if defined( R3_SIMD_SSE2 )
#include "simd_sse2.h"
#endif

#if defined( R3_SIMD_AVX2 )
#include "simd_avx2.h"
#endif

#else

#include "simd_scalar.h"

#endif

#if !defined( R3_SIMD_SSE2 )

// I don't expect the use case of r3V32 to benefit from Neon code.
// In particular the cross product is very complex in Neon.

#include <math.h>
#include <stdbool.h>

typedef struct r3V32
{
	float x, y, z;
} r3V32;

typedef union b3128
{
	r3V32 v;
	float f[3];
} b3128;

static const r3V32 r3_zeroV = { 0.0f, 0.0f, 0.0f };
static const r3V32 r3_halfV = { 0.5f, 0.5f, 0.5f };
static const r3V32 r3_oneV = { 1.0f, 1.0f, 1.0f };

static inline r3V32 r3AddV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x + b.x,
		a.y + b.y,
		a.z + b.z,
	};
}

static inline r3V32 r3SubV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x - b.x,
		a.y - b.y,
		a.z - b.z,
	};
}

static inline r3V32 r3MulV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x * b.x,
		a.y * b.y,
		a.z * b.z,
	};
}

static inline r3V32 r3DivV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x / b.x,
		a.y / b.y,
		a.z / b.z,
	};
}

static inline r3V32 r3NegV( r3V32 a )
{
	return R3_LITERAL( r3V32 ){
		-a.x,
		-a.y,
		-a.z,
	};
}

// Unaligned loads are much faster on recent hardware with little to no penalty
static inline r3V32 r3LoadV( const float* src )
{
	return R3_LITERAL( r3V32 ){ src[0], src[1], src[2] };
}

static inline r3V32 r3ZeroV( void )
{
	return R3_LITERAL( r3V32 ){ 0.0f, 0.0f, 0.0f };
}

static inline float r3GetXV( r3V32 a )
{
	return a.x;
}

static inline float r3GetYV( r3V32 a )
{
	return a.y;
}

static inline float r3GetZV( r3V32 a )
{
	return a.z;
}

static inline float r3GetV( r3V32 a, int index )
{
	b3128 b;
	b.v = a;
	return b.f[index];
}

static inline r3V32 r3SplatV( float x )
{
	return R3_LITERAL( r3V32 ){ x, x, x };
}

static inline r3V32 r3AbsV( r3V32 a )
{
	return R3_LITERAL( r3V32 ){
		a.x < 0.0f ? -a.x : a.x,
		a.y < 0.0f ? -a.y : a.y,
		a.z < 0.0f ? -a.z : a.z,
	};
}

static inline r3V32 r3MinV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x < b.x ? a.x : b.x,
		a.y < b.y ? a.y : b.y,
		a.z < b.z ? a.z : b.z,
	};
}

static inline r3V32 r3MaxV( r3V32 a, r3V32 b )
{
	return R3_LITERAL( r3V32 ){
		a.x > b.x ? a.x : b.x,
		a.y > b.y ? a.y : b.y,
		a.z > b.z ? a.z : b.z,
	};
}

static inline r3V32 r3CrossV( r3V32 a, r3V32 b )
{
	r3V32 c;
	c.x = a.y * b.z - a.z * b.y;
	c.y = a.z * b.x - a.x * b.z;
	c.z = a.x * b.y - a.y * b.x;
	return c;
}

static inline r3V32 r3ModifiedCrossV( r3V32 a, r3V32 b )
{
	r3V32 c;
	c.x = a.y * b.z + a.z * b.y;
	c.y = a.z * b.x + a.x * b.z;
	c.z = a.x * b.y + a.y * b.x;
	return c;
}

static inline bool r3AnyLess3V( r3V32 a, r3V32 b )
{
	return a.x < b.x || a.y < b.y || a.z < b.z;
}

static inline bool r3AnyLessEq3V( r3V32 a, r3V32 b )
{
	return a.x <= b.x || a.y <= b.y || a.z <= b.z;
}

static inline bool r3AnyGreater3V( r3V32 a, r3V32 b )
{
	return a.x > b.x || a.y > b.y || a.z > b.z;
}

static inline bool r3AllLessEq3V( r3V32 a, r3V32 b )
{
	return a.x <= b.x && a.y <= b.y && a.z <= b.z;
}

#endif

int r3GetSIMDWidth( void );
void r3SetSIMDWidth( int width );

// Wide vec3
typedef struct r3Vec3W4
{
	r3FloatW4 X, Y, Z;
} r3Vec3W4;

static inline r3Vec3W4 r3LoadVW4( const float* x, const float* y, const float* z )
{
	return (r3Vec3W4){ r3LoadW4( x ), r3LoadW4( y ), r3LoadW4( z ) };
}

static inline void r3StoreVW4( float* x, float* y, float* z, r3Vec3W4 v )
{
	r3StoreW4( x, v.X );
	r3StoreW4( y, v.Y );
	r3StoreW4( z, v.Z );
}

static inline r3Vec3W4 r3SplatVW4( r3Vec3 v )
{
	return (r3Vec3W4){ r3SplatW4( v.x ), r3SplatW4( v.y ), r3SplatW4( v.z ) };
}

static inline r3Vec3W4 r3NegVW4( r3Vec3W4 a )
{
	return (r3Vec3W4){ r3NegW4( a.X ), r3NegW4( a.Y ), r3NegW4( a.Z ) };
}

// s * a
static inline r3Vec3W4 r3MulSVW4( r3FloatW4 s, r3Vec3W4 a )
{
	return (r3Vec3W4){ r3MulW4( s, a.X ), r3MulW4( s, a.Y ), r3MulW4( s, a.Z ) };
}

// a - s * b
static inline r3Vec3W4 r3MulSubSVW4( r3Vec3W4 a, r3FloatW4 s, r3Vec3W4 b )
{
	return (r3Vec3W4){ r3SubW4( a.X, r3MulW4( s, b.X ) ), r3SubW4( a.Y, r3MulW4( s, b.Y ) ), r3SubW4( a.Z, r3MulW4( s, b.Z ) ) };
}

// a + s * b
static inline r3Vec3W4 r3MulAddSVW4( r3Vec3W4 a, r3FloatW4 s, r3Vec3W4 b )
{
	return (r3Vec3W4){ r3AddW4( a.X, r3MulW4( s, b.X ) ), r3AddW4( a.Y, r3MulW4( s, b.Y ) ), r3AddW4( a.Z, r3MulW4( s, b.Z ) ) };
}

// a - b
static inline r3Vec3W4 r3SubVW4( r3Vec3W4 a, r3Vec3W4 b )
{
	return (r3Vec3W4){
		r3SubW4( a.X, b.X ),
		r3SubW4( a.Y, b.Y ),
		r3SubW4( a.Z, b.Z ),
	};
}

// a + b
static inline r3Vec3W4 r3AddVW4( r3Vec3W4 a, r3Vec3W4 b )
{
	return (r3Vec3W4){
		r3AddW4( a.X, b.X ),
		r3AddW4( a.Y, b.Y ),
		r3AddW4( a.Z, b.Z ),
	};
}

static inline r3FloatW4 r3DotW4( r3Vec3W4 a, r3Vec3W4 b )
{
	return r3AddW4( r3AddW4( r3MulW4( a.X, b.X ), r3MulW4( a.Y, b.Y ) ), r3MulW4( a.Z, b.Z ) );
}

static inline r3Vec3W4 r3CrossW4( r3Vec3W4 a, r3Vec3W4 b )
{
	r3Vec3W4 c;
	c.X = r3SubW4( r3MulW4( a.Y, b.Z ), r3MulW4( a.Z, b.Y ) );
	c.Y = r3SubW4( r3MulW4( a.Z, b.X ), r3MulW4( a.X, b.Z ) );
	c.Z = r3SubW4( r3MulW4( a.X, b.Y ), r3MulW4( a.Y, b.X ) );
	return c;
}

#if defined( R3_SIMD_AVX2 )

// Wide vec3
typedef struct r3Vec3W8
{
	r3FloatW8 X, Y, Z;
} r3Vec3W8;

static inline r3Vec3W8 r3LoadVW8( const float* x, const float* y, const float* z )
{
	return (r3Vec3W8){ r3LoadW8( x ), r3LoadW8( y ), r3LoadW8( z ) };
}

static inline void r3StoreVW8( float* x, float* y, float* z, r3Vec3W8 v )
{
	r3StoreW8( x, v.X );
	r3StoreW8( y, v.Y );
	r3StoreW8( z, v.Z );
}

static inline r3Vec3W8 r3SplatVW8( r3Vec3 v )
{
	return (r3Vec3W8){ r3SplatW8( v.x ), r3SplatW8( v.y ), r3SplatW8( v.z ) };
}

static inline r3Vec3W8 r3NegVW8( r3Vec3W8 a )
{
	return (r3Vec3W8){ r3NegW8( a.X ), r3NegW8( a.Y ), r3NegW8( a.Z ) };
}

// s * a
static inline r3Vec3W8 r3MulSVW8( r3FloatW8 s, r3Vec3W8 a )
{
	return (r3Vec3W8){ r3MulW8( s, a.X ), r3MulW8( s, a.Y ), r3MulW8( s, a.Z ) };
}

// a - s * b
static inline r3Vec3W8 r3MulSubSVW8( r3Vec3W8 a, r3FloatW8 s, r3Vec3W8 b )
{
	return (r3Vec3W8){ r3SubW8( a.X, r3MulW8( s, b.X ) ), r3SubW8( a.Y, r3MulW8( s, b.Y ) ), r3SubW8( a.Z, r3MulW8( s, b.Z ) ) };
}

// a + s * b
static inline r3Vec3W8 r3MulAddSVW8( r3Vec3W8 a, r3FloatW8 s, r3Vec3W8 b )
{
	return (r3Vec3W8){ r3AddW8( a.X, r3MulW8( s, b.X ) ), r3AddW8( a.Y, r3MulW8( s, b.Y ) ), r3AddW8( a.Z, r3MulW8( s, b.Z ) ) };
}

// a - b
static inline r3Vec3W8 r3SubVW8( r3Vec3W8 a, r3Vec3W8 b )
{
	return (r3Vec3W8){
		r3SubW8( a.X, b.X ),
		r3SubW8( a.Y, b.Y ),
		r3SubW8( a.Z, b.Z ),
	};
}

// a + b
static inline r3Vec3W8 r3AddVW8( r3Vec3W8 a, r3Vec3W8 b )
{
	return (r3Vec3W8){
		r3AddW8( a.X, b.X ),
		r3AddW8( a.Y, b.Y ),
		r3AddW8( a.Z, b.Z ),
	};
}

static inline r3FloatW8 r3DotW8( r3Vec3W8 a, r3Vec3W8 b )
{
	return r3AddW8( r3AddW8( r3MulW8( a.X, b.X ), r3MulW8( a.Y, b.Y ) ), r3MulW8( a.Z, b.Z ) );
}

static inline r3Vec3W8 r3CrossW8( r3Vec3W8 a, r3Vec3W8 b )
{
	r3Vec3W8 c;
	c.X = r3SubW8( r3MulW8( a.Y, b.Z ), r3MulW8( a.Z, b.Y ) );
	c.Y = r3SubW8( r3MulW8( a.Z, b.X ), r3MulW8( a.X, b.Z ) );
	c.Z = r3SubW8( r3MulW8( a.X, b.Y ), r3MulW8( a.Y, b.X ) );
	return c;
}

#endif

static inline bool r3TestBoundsOverlap( r3V32 nodeMin1, r3V32 nodeMax1, r3V32 nodeMin2, r3V32 nodeMax2 )
{
	r3V32 separation = r3MaxV( r3SubV( nodeMin2, nodeMax1 ), r3SubV( nodeMin1, nodeMax2 ) );
	return r3AllLessEq3V( separation, r3_zeroV );
}

// Test a ray for edge separation with an AABB (Gino, p80).
static inline bool r3TestBoundsRayOverlap( r3V32 nodeMin, r3V32 nodeMax, r3V32 rayStart, r3V32 rayDelta )
{
	// Setup node
	r3V32 nodeCenter = r3MulV( r3_halfV, r3AddV( nodeMin, nodeMax ) );
	r3V32 nodeExtent = r3SubV( nodeMax, nodeCenter );

	// Setup ray
	rayStart = r3SubV( rayStart, nodeCenter );

	// SAT: Edge separation
	r3V32 edgeSeparation = r3SubV( r3AbsV( r3CrossV( rayDelta, rayStart ) ), r3ModifiedCrossV( r3AbsV( rayDelta ), nodeExtent ) );
	return r3AllLessEq3V( edgeSeparation, r3_zeroV );
}

bool r3TestBoundsTriangleOverlap( r3V32 nodeCenter, r3V32 nodeExtent, r3V32 vertex1, r3V32 vertex2, r3V32 vertex3 );
float r3IntersectRayTriangle( r3V32 rayStart, r3V32 rayDelta, r3V32 vertex1, r3V32 vertex2, r3V32 vertex3 );

R3_FORCE_INLINE r3AABB r3UnionV( r3AABB a, r3AABB b )
{
	r3AABB result = { 0 };
	r3StoreAABBV( &result, r3UnionAABBV( r3LoadAABBV( &a ), r3LoadAABBV( &b ) ), true );
	return result;
}
