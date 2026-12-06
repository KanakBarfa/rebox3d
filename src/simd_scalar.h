// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include "rebox3d/types.h"

#include <math.h>
#include <string.h>

// scalar math
typedef struct r3FloatW4
{
	float x, y, z, w;
} r3FloatW4;

static inline r3FloatW4 r3ZeroW4( void )
{
	return (r3FloatW4){ 0.0f, 0.0f, 0.0f, 0.0f };
}

static inline r3FloatW4 r3SplatW4( float scalar )
{
	return (r3FloatW4){ scalar, scalar, scalar, scalar };
}

static inline r3FloatW4 r3SetW4( float a, float b, float c, float d )
{
	return (r3FloatW4){ a, b, c, d };
}

static inline r3FloatW4 r3LoadW4( const float* data )
{
	return (r3FloatW4){ data[0], data[1], data[2], data[3] };
}

static inline void r3StoreW4( float* data, r3FloatW4 a )
{
	data[0] = a.x;
	data[1] = a.y;
	data[2] = a.z;
	data[3] = a.w;
}

static inline r3FloatW4 r3NegW4( r3FloatW4 a )
{
	return (r3FloatW4){ -a.x, -a.y, -a.z, -a.w };
}

static inline r3FloatW4 r3AbsW4( r3FloatW4 a )
{
	return (r3FloatW4){ a.x < 0.0f ? -a.x : a.x, a.y < 0.0f ? -a.y : a.y, a.z < 0.0f ? -a.z : a.z, a.w < 0.0f ? -a.w : a.w };
}

static inline r3FloatW4 r3AddW4( r3FloatW4 a, r3FloatW4 b )
{
	return (r3FloatW4){ a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w };
}

static inline r3FloatW4 r3SubW4( r3FloatW4 a, r3FloatW4 b )
{
	return (r3FloatW4){ a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w };
}

static inline r3FloatW4 r3MulW4( r3FloatW4 a, r3FloatW4 b )
{
	return (r3FloatW4){ a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w };
}

static inline r3FloatW4 r3DivW4( r3FloatW4 a, r3FloatW4 b )
{
	return (r3FloatW4){ a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w };
}

static inline r3FloatW4 r3SqrtW4( r3FloatW4 a )
{
	return (r3FloatW4){ sqrtf( a.x ), sqrtf( a.y ), sqrtf( a.z ), sqrtf( a.w ) };
}

static inline r3FloatW4 r3MulAddW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 c )
{
	return (r3FloatW4){ a.x + b.x * c.x, a.y + b.y * c.y, a.z + b.z * c.z, a.w + b.w * c.w };
}

static inline r3FloatW4 r3MinW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x <= b.x ? a.x : b.x;
	r.y = a.y <= b.y ? a.y : b.y;
	r.z = a.z <= b.z ? a.z : b.z;
	r.w = a.w <= b.w ? a.w : b.w;
	return r;
}

static inline r3FloatW4 r3MaxW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x >= b.x ? a.x : b.x;
	r.y = a.y >= b.y ? a.y : b.y;
	r.z = a.z >= b.z ? a.z : b.z;
	r.w = a.w >= b.w ? a.w : b.w;
	return r;
}

// Logical operations on the scalar path are 0/1 float values. Not bit-wise like SIMD.

static inline r3FloatW4 r3AndW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x != 0.0f && b.x != 0.0f ? 1.0f : 0.0f;
	r.y = a.y != 0.0f && b.y != 0.0f ? 1.0f : 0.0f;
	r.z = a.z != 0.0f && b.z != 0.0f ? 1.0f : 0.0f;
	r.w = a.w != 0.0f && b.w != 0.0f ? 1.0f : 0.0f;
	return r;
}

static inline r3FloatW4 r3OrW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x != 0.0f || b.x != 0.0f ? 1.0f : 0.0f;
	r.y = a.y != 0.0f || b.y != 0.0f ? 1.0f : 0.0f;
	r.z = a.z != 0.0f || b.z != 0.0f ? 1.0f : 0.0f;
	r.w = a.w != 0.0f || b.w != 0.0f ? 1.0f : 0.0f;
	return r;
}

// a & ~b
static inline r3FloatW4 r3AndNotW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x != 0.0f && b.x == 0.0f ? 1.0f : 0.0f;
	r.y = a.y != 0.0f && b.y == 0.0f ? 1.0f : 0.0f;
	r.z = a.z != 0.0f && b.z == 0.0f ? 1.0f : 0.0f;
	r.w = a.w != 0.0f && b.w == 0.0f ? 1.0f : 0.0f;
	return r;
}

static inline r3FloatW4 r3SoftMaskW4( const int* indexA, const int* indexB )
{
	r3FloatW4 r;
	r.x = indexA[0] == 0 || indexB[0] == 0 ? 1.0f : 0.0f;
	r.y = indexA[1] == 0 || indexB[1] == 0 ? 1.0f : 0.0f;
	r.z = indexA[2] == 0 || indexB[2] == 0 ? 1.0f : 0.0f;
	r.w = indexA[3] == 0 || indexB[3] == 0 ? 1.0f : 0.0f;
	return r;
}

static inline r3FloatW4 r3GreaterThanW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x > b.x ? 1.0f : 0.0f;
	r.y = a.y > b.y ? 1.0f : 0.0f;
	r.z = a.z > b.z ? 1.0f : 0.0f;
	r.w = a.w > b.w ? 1.0f : 0.0f;
	return r;
}

static inline r3FloatW4 r3LessThanW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x < b.x ? 1.0f : 0.0f;
	r.y = a.y < b.y ? 1.0f : 0.0f;
	r.z = a.z < b.z ? 1.0f : 0.0f;
	r.w = a.w < b.w ? 1.0f : 0.0f;
	return r;
}

static inline r3FloatW4 r3EqualsW4( r3FloatW4 a, r3FloatW4 b )
{
	r3FloatW4 r;
	r.x = a.x == b.x ? 1.0f : 0.0f;
	r.y = a.y == b.y ? 1.0f : 0.0f;
	r.z = a.z == b.z ? 1.0f : 0.0f;
	r.w = a.w == b.w ? 1.0f : 0.0f;
	return r;
}

static inline bool r3AllZeroW4( r3FloatW4 a )
{
	return a.x == 0.0f && a.y == 0.0f && a.z == 0.0f && a.w == 0.0f;
}

static inline bool r3AnyTrueW4( r3FloatW4 mask )
{
	return mask.x != 0.0f || mask.y != 0.0f || mask.z != 0.0f || mask.w != 0.0f;
}

static inline int r3MoveMaskW4( r3FloatW4 mask )
{
	return ( mask.x != 0.0f ? 1 : 0 ) | ( mask.y != 0.0f ? 2 : 0 ) | ( mask.z != 0.0f ? 4 : 0 ) | ( mask.w != 0.0f ? 8 : 0 );
}

// component-wise returns mask ? b : a
static inline r3FloatW4 r3BlendW4( r3FloatW4 a, r3FloatW4 b, r3FloatW4 mask )
{
	r3FloatW4 r;
	r.x = mask.x != 0.0f ? b.x : a.x;
	r.y = mask.y != 0.0f ? b.y : a.y;
	r.z = mask.z != 0.0f ? b.z : a.z;
	r.w = mask.w != 0.0f ? b.w : a.w;
	return r;
}

static inline r3FloatW4 r3EmbedIndexW4( r3FloatW4 value, int baseIndex, int bitCount )
{
	uint32_t mask = ( 1u << bitCount ) - 1;
	float lanes[4] = { value.x, value.y, value.z, value.w };

	for ( int i = 0; i < 4; ++i )
	{
		uint32_t bits;
		memcpy( &bits, lanes + i, sizeof( bits ) );
		bits = ( bits & ~mask ) | (uint32_t)( baseIndex + i );
		memcpy( lanes + i, &bits, sizeof( bits ) );
	}

	return (r3FloatW4){ lanes[0], lanes[1], lanes[2], lanes[3] };
}

static inline int r3MinIndexW4( r3FloatW4 a, int bitCount )
{
	float m = a.x;
	m = a.y < m ? a.y : m;
	m = a.z < m ? a.z : m;
	m = a.w < m ? a.w : m;

	uint32_t bits;
	memcpy( &bits, &m, sizeof( bits ) );
	return (int)( bits & ( ( 1u << bitCount ) - 1 ) );
}

typedef r3AABB r3AABBV;

R3_FORCE_INLINE r3AABBV r3LoadAABBV( const r3AABB* aabb )
{
	return *aabb;
}

R3_FORCE_INLINE bool r3OverlapAABBV( r3AABBV a, r3AABBV b )
{
	return a.lowerBound.x <= b.upperBound.x && a.lowerBound.y <= b.upperBound.y && a.lowerBound.z <= b.upperBound.z &&
		   b.lowerBound.x <= a.upperBound.x && b.lowerBound.y <= a.upperBound.y && b.lowerBound.z <= a.upperBound.z;
}

R3_FORCE_INLINE bool r3OverlapNode( r3AABBV av, const r3TreeNode* node )
{
	return r3OverlapAABBV( av, node->aabb );
}

R3_FORCE_INLINE bool r3OverlapV( const r3AABB* a, const r3AABB* b )
{
	return r3OverlapAABBV( *a, *b );
}

R3_FORCE_INLINE r3AABBV r3UnionAABBV( r3AABBV a, r3AABBV b )
{
	return r3AABB_Union( a, b );
}

R3_FORCE_INLINE r3AABBV r3UnionPairV( const r3TreeNode* pair )
{
	return r3AABB_Union( pair[0].aabb, pair[1].aabb );
}

R3_FORCE_INLINE void r3StoreAABBV( r3AABB* aabb, r3AABBV value, bool condition )
{
	if ( condition )
	{
		*aabb = value;
	}
}

R3_FORCE_INLINE void r3TransposeW4( r3FloatW4 r0, r3FloatW4 r1, r3FloatW4 r2, r3FloatW4 r3, r3FloatW4* c0, r3FloatW4* c1,
									r3FloatW4* c2, r3FloatW4* c3 )
{
	r3FloatW4 t0 = (r3FloatW4){ r0.x, r2.x, r0.y, r2.y };
	r3FloatW4 t1 = (r3FloatW4){ r1.x, r3.x, r1.y, r3.y };
	r3FloatW4 t2 = (r3FloatW4){ r0.z, r2.z, r0.w, r2.w };
	r3FloatW4 t3 = (r3FloatW4){ r1.z, r3.z, r1.w, r3.w };
	*c0 = (r3FloatW4){ t0.x, t1.x, t0.y, t1.y };
	*c1 = (r3FloatW4){ t0.z, t1.z, t0.w, t1.w };
	*c2 = (r3FloatW4){ t2.x, t3.x, t2.y, t3.y };
	*c3 = (r3FloatW4){ t2.z, t3.z, t2.w, t3.w };
}
