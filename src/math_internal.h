// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

struct r3Sweep;
struct r3Plane;

#define R3_TWO_PI 6.283185307f
#define R3_PI_OVER_TWO 1.570796327f
#define R3_PI_OVER_FOUR 0.785398163f
#define R3_SQRT3 1.732050808f

// todo eliminate this
static const r3AABB R3_BOUNDS3_EMPTY = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };

typedef struct r3Matrix2
{
	r3Vec2 cx, cy;
} r3Matrix2;

typedef struct r3Triangle
{
	r3Vec3 vertices[3];
	int i1, i2, i3;
	int flags;
} r3Triangle;

typedef struct r3TrianglePoint
{
	r3Vec3 point;
	r3TriangleFeature feature;
} r3TrianglePoint;

typedef struct r3ShapeExtent
{
	float minExtent;
	r3Vec3 maxExtent;
} r3ShapeExtent;

r3TrianglePoint r3ClosestPointOnTriangle( r3Vec3 a, r3Vec3 b, r3Vec3 c, r3Vec3 q );

float r3IntersectSegmentTriangle( r3Vec3 p, r3Vec3 q, r3Vec3 a, r3Vec3 b, r3Vec3 c );
float r3IntersectSegmentSphere( r3Vec3 p, r3Vec3 q, r3Vec3 c, float r );

r3MassData r3ComputeMassProperties( int triangleCount, const int* triangles, int vertexCount, const r3Vec3* vertices,
									float density );

bool r3IsValidMassData( const r3MassData* massData );

r3Matrix3 r3SphereInertia( float mass, float radius );
r3Matrix3 r3CylinderInertia( float mass, float radius, float height );
r3Matrix3 r3BoxInertia( float mass, r3Vec3 min, r3Vec3 max );

// Inertia helper (Io = Ic + Is and Ic = Io - Is)
int r3GetProxySupport( const r3ShapeProxy* proxy, r3Vec3 axis );
int r3GetPointSupport( const r3Vec3* points, int count, r3Vec3 axis );

// Align up to 8 byte alignment.
static inline size_t r3AlignUp8( size_t x )
{
	return ( x + 7u ) & ~(size_t)7u;
}

// https://en.wikipedia.org/wiki/Floor_and_ceiling_functions
static inline int r3CeilingInt( int numerator, int denominator )
{
	R3_VALIDATE( denominator > 0 );
	return ( numerator + denominator - 1 ) / denominator;
}

// Assumes denominator == 2^exponent
static inline int r3CeilingPow2( int numerator, int denominator, int exponent )
{
	R3_VALIDATE( exponent > 0 && ( denominator == 1 << exponent ) );
	return ( numerator + denominator - 1 ) >> exponent;
}

bool r3IsSweepNormalized( r3Sweep* sweep );

static inline float r3Dot2( r3Vec2 v1, r3Vec2 v2 )
{
	return v1.x * v2.x + v1.y * v2.y;
}

static inline float r3Length2( r3Vec2 v )
{
	return sqrtf( r3Dot2( v, v ) );
}

static inline float r3LengthSquared2( r3Vec2 v )
{
	return r3Dot2( v, v );
}

static inline r3Vec2 r3MinVec2( r3Vec2 v1, r3Vec2 v2 )
{
	r3Vec2 v;
	v.x = r3MinFloat( v1.x, v2.x );
	v.y = r3MinFloat( v1.y, v2.y );
	return v;
}

static inline r3Vec2 r3MaxVec2( r3Vec2 v1, r3Vec2 v2 )
{
	r3Vec2 v;
	v.x = r3MaxFloat( v1.x, v2.x );
	v.y = r3MaxFloat( v1.y, v2.y );
	return v;
}

static inline void r3Store( float* dst, r3Vec3 src )
{
	dst[0] = src.x;
	dst[1] = src.y;
	dst[2] = src.z;
}

static inline r3Vec3 r3ClampLength( r3Vec3 v, float maxLength )
{
	float lengthSq = r3LengthSquared( v );
	if ( lengthSq <= maxLength * maxLength )
	{
		return v;
	}

	float length = sqrtf( lengthSq );
	return r3MulSV( maxLength / length, v );
}

// Assume v is a unit vector
static inline r3Vec3 r3ArbitraryPerp( r3Vec3 v )
{
	// Suppose vector a has all equal components and is a unit vector: a = (s, s, s)
	// Then 3*s*s = 1, s = sqrt(1/3) = 0.57735. This means that at least one component
	// of a unit vector must be greater or equal to 0.57735.
	r3Vec3 p;
	if ( v.x < -0.5f || 0.5f < v.x )
	{
		// x is non-zero and it should not go into the x component
		// dot([ay + bz, cx, dx], [x, y, z]) = ayx + bzx + cxy + dzx
		// for the dot product to be zero need: c = -a, d = -b
		float a = 0.67f;
		float b = -0.42f;
		p = R3_LITERAL( r3Vec3 ){ a * v.y + b * v.z, -a * v.x, -b * v.x };
	}
	else if ( v.y < -0.5f || 0.5f < v.y )
	{
		// y is non-zero and it should not go into the y component
		// p = [ay, bx + cz, dy]
		// axy + bxy + cyz + dyz = 0
		// b = -a, d = -c
		float a = 0.67f;
		float c = -0.42f;
		p = R3_LITERAL( r3Vec3 ){ a * v.y, -a * v.x + c * v.z, -c * v.y };
	}
	else
	{
		// This would trip if the input is not a unit vector
		R3_VALIDATE( v.z < -0.5f || 0.5f < v.z );

		// z is non-zero and it should not go into the z component
		// p = [az, bz, cx + dy]
		// axz + byz + cxz + dyz = 0
		// c = -a, d = -b
		float a = 0.67f;
		float b = -0.42f;
		p = R3_LITERAL( r3Vec3 ){ a * v.z, b * v.z, -a * v.x - b * v.y };
	}

	R3_VALIDATE( r3LengthSquared( p ) > 0.1f );
	R3_VALIDATE( r3AbsFloat( r3Dot( p, v ) ) < 100.0f * FLT_EPSILON );

	return r3Normalize( p );
}

static inline r3Quat r3QuatFromExponentialMap( r3Vec3 v )
{
	// Exponential map (Grassia)
	float threshold = 0.018581361f;

	float angle = r3Length( v );
	if ( angle < threshold )
	{
		// Taylor expansion
		r3Quat out;
		out.v = r3MulSV( 0.5f + angle * angle / 48.0f, v );
		out.s = r3Cos( 0.5f * angle );

		return out;
	}

	return r3MakeQuatFromAxisAngle( r3MulSV( 1.0f / angle, v ), angle );
}

/// Integrate rotation from angular velocity
/// @param q1 initial rotation
/// @param deltaRotation the angular displacement vector in radians (angular velocity multiplied by the time step)
/// q2 = q1 + 0.5 * omega * q1
static inline r3Quat r3IntegrateRotation( r3Quat q1, r3Vec3 deltaRotation )
{
#if 1
	// https://fgiesen.wordpress.com/2012/08/24/quaternion-differentiation/
	r3Quat qd = { r3MulSV( 0.5f, deltaRotation ), 0.0f };
	qd = r3MulQuat( qd, q1 );
	r3Quat q2 = { r3Add( q1.v, qd.v ), qd.s + q1.s };
	q2 = r3NormalizeQuat( q2 );
	return q2;
#else
	return r3NormalizeQuat( r3MulQuat(r3QuatFromExponentialMap( deltaRotation ), q1) );
#endif
}

// Pseudo angular velocity from a quaternion target
// w = 2 * (target - q) * conj(q)
static inline r3Vec3 r3DeltaQuatToRotation( r3Quat q, r3Quat target )
{
	r3Quat s = q;
	if ( r3DotQuat( q, target ) < 0.0f )
	{
		// Correct polarity
		s = r3NegateQuat( q );
	}

	r3Quat diff = { r3Sub( target.v, s.v ), target.s - s.s };
	r3Quat product = r3MulQuat( diff, r3Conjugate( s ) );
	return r3MulSV( 2.0f, product.v );
}

static inline float r3ScalarTripleProduct( r3Vec3 a, r3Vec3 b, r3Vec3 c )
{
	r3Vec3 d;
	d.x = b.y * c.z - b.z * c.y;
	d.y = b.z * c.x - b.x * c.z;
	d.z = b.x * c.y - b.y * c.x;
	return a.x * d.x + a.y * d.y + a.z * d.z;
}

// Get a value by index. Avoid undefined behavior of code like (&v.x)[2].
static inline float r3GetByIndex( r3Vec3 v, int index )
{
	R3_VALIDATE( 0 <= index && index < 3 );
	float temp[3] = { v.x, v.y, v.z };
	return temp[index];
}

static inline int r3MajorAxis( r3Vec3 v )
{
	return v.x < v.y ? ( v.y < v.z ? 2 : 1 ) : ( v.x < v.z ? 2 : 0 );
}

static inline float r3MinElement( r3Vec3 v )
{
	return r3MinFloat( v.x, r3MinFloat( v.y, v.z ) );
}

static inline float r3MaxElement( r3Vec3 v )
{
	return r3MaxFloat( v.x, r3MaxFloat( v.y, v.z ) );
}

static inline int r3MaxElementIndex( r3Vec3 v )
{
	return v.x < v.y ? ( v.y < v.z ? 2 : 1 ) : ( v.x < v.z ? 2 : 0 );
}

static inline r3Vec2 r3Add2( r3Vec2 a, r3Vec2 b )
{
	r3Vec2 c = { a.x + b.x, a.y + b.y };
	return c;
}

static inline r3Vec2 r3Sub2( r3Vec2 a, r3Vec2 b )
{
	r3Vec2 c = { a.x - b.x, a.y - b.y };
	return c;
}

static inline r3Vec2 r3Neg2( r3Vec2 v )
{
	r3Vec2 c = { -v.x, -v.y };
	return c;
}

static inline r3Vec2 r3MulSV2( float s, r3Vec2 v )
{
	r3Vec2 c = { s * v.x, s * v.y };
	return c;
}

// a + s * b
static inline r3Vec2 r3MulAdd2( r3Vec2 a, float s, r3Vec2 b )
{
	r3Vec2 c = { a.x + s * b.x, a.y + s * b.y };
	return c;
}

// a - s * b
static inline r3Vec2 r3MulSub2( r3Vec2 a, float s, r3Vec2 b )
{
	r3Vec2 c = { a.x - s * b.x, a.y - s * b.y };
	return c;
}

static inline float r3Cross2( r3Vec2 a, r3Vec2 b )
{
	return a.x * b.y - a.y * b.x;
}

static inline float r3DistanceSquared2( r3Vec2 a, r3Vec2 b )
{
	float dx = b.x - a.x;
	float dy = b.y - a.y;
	return dx * dx + dy * dy;
}

static inline r3Vec2 r3MulMV2( r3Matrix2 m, r3Vec2 a )
{
	r3Vec2 b = { m.cx.x * a.x + m.cy.x * a.y, m.cx.y * a.x + m.cy.y * a.y };
	return b;
}

static inline r3Matrix2 r3MulMM2( r3Matrix2 m1, r3Matrix2 m2 )
{
	r3Matrix2 out;
	out.cx = r3MulMV2( m1, m2.cx );
	out.cy = r3MulMV2( m1, m2.cy );
	return out;
}

static inline float r3Det2( r3Matrix2 m )
{
	return m.cx.x * m.cy.y - m.cx.y * m.cy.x;
}

static inline r3Matrix2 r3Invert2( r3Matrix2 m )
{
	float det = r3Det2( m );
	if ( r3AbsFloat( det ) > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		return R3_LITERAL( r3Matrix2 ){
			{ invDet * m.cy.y, -invDet * m.cx.y },
			{ -invDet * m.cy.x, invDet * m.cx.x },
		};
	}

	return R3_LITERAL( r3Matrix2 ){ { 0.0f, 0.0f }, { 0.0f, 0.0f } };
}

// Assumes positive semi-definite
static inline r3Vec2 r3Solve2( r3Matrix2 m, r3Vec2 b )
{
	float det = r3Det2( m );
	if ( det > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		return R3_LITERAL( r3Vec2 ){
			invDet * m.cy.y * b.x - invDet * m.cy.x * b.y,
			-invDet * m.cx.y * b.x + invDet * m.cx.x * b.y,
		};
	}

	return R3_LITERAL( r3Vec2 ){ 0.0f, 0.0f };
}

// Convenience function: s * a + t * b + u * c
static inline r3Vec3 r3Blend3( float s, r3Vec3 a, float t, r3Vec3 b, float u, r3Vec3 c )
{
	r3Vec3 d = {
		s * a.x + t * b.x + u * c.x,
		s * a.y + t * b.y + u * c.y,
		s * a.z + t * b.z + u * c.z,
	};
	return d;
}

static inline r3Vec3 r3ModifiedCross( r3Vec3 a, r3Vec3 b )
{
	r3Vec3 c;
	c.x = a.y * b.z + a.z * b.y;
	c.y = a.z * b.x + a.x * b.z;
	c.z = a.x * b.y + a.y * b.x;
	return c;
}

static inline r3Matrix3 r3MakeDiagonalMatrix( float a, float b, float c )
{
	return (r3Matrix3){ { a, 0.0f, 0.0f }, { 0.0f, b, 0.0f }, { 0.0f, 0.0f, c } };
}

static inline r3Plane r3NormalizePlane( r3Plane plane )
{
	float invLength = 1.0f / r3Length( plane.normal );
	return (r3Plane){ r3MulSV( invLength, plane.normal ), invLength * plane.offset };
}

static inline r3Plane r3MakePlaneFromNormalAndPoint( r3Vec3 normal, r3Vec3 point )
{
	return (r3Plane){ normal, r3Dot( normal, point ) };
}

static inline r3Plane r3MakePlaneFromPoints( r3Vec3 point1, r3Vec3 point2, r3Vec3 point3 )
{
	r3Plane plane;
	plane.normal = r3Cross( r3Sub( point2, point1 ), r3Sub( point3, point1 ) );
	plane.normal = r3Normalize( plane.normal );
	plane.offset = r3Dot( plane.normal, point1 );
	return plane;
}

static inline r3Vec3 r3MakeNormalFromPoints( r3Vec3 point1, r3Vec3 point2, r3Vec3 point3 )
{
	r3Vec3 normal = r3Cross( r3Sub( point2, point1 ), r3Sub( point3, point1 ) );
	return r3Normalize( normal );
}

// normal2 = q * normal1
// offset2 = dot(normal2, p) + offset1
static inline r3Plane r3TransformPlane( r3Transform transform, r3Plane plane )
{
	r3Vec3 normal = r3RotateVector( transform.q, plane.normal );
	return R3_LITERAL( r3Plane ){ normal, plane.offset + r3Dot( normal, transform.p ) };
}

/// Signed separation of a point from a plane
static inline float r3PlaneSeparation( r3Plane plane, r3Vec3 point )
{
	return r3Dot( plane.normal, point ) - plane.offset;
}

// Negative if p is below the triangle v1-v2-v3
static inline float r3SignedVolume( r3Vec3 v1, r3Vec3 v2, r3Vec3 v3, r3Vec3 p )
{
	r3Vec3 e1 = r3Sub( v2, v1 );
	r3Vec3 e2 = r3Sub( v3, v1 );
	r3Vec3 n = r3Cross( e1, e2 );
	return r3Dot( n, r3Sub( p, v1 ) );
}

// todo eliminate this
static inline bool r3IsWithinSegments( const r3SegmentDistanceResult* result )
{
	return ( 0.0f <= result->fraction1 && result->fraction1 <= 1.0f ) &&
		   ( 0.0f <= result->fraction2 && result->fraction2 <= 1.0f );
}

static inline r3Matrix3 r3RotateInertia( r3Quat q, r3Matrix3 centralInertia )
{
	r3Matrix3 rotationMatrix = r3MakeMatrixFromQuat( q );
	r3Matrix3 inertia = r3MulMM( rotationMatrix, r3MulMM( centralInertia, r3Transpose( rotationMatrix ) ) );
	return inertia;
}

static inline r3Matrix3 r3TransformInertia( r3Transform transform, r3Matrix3 centralInertia, float mass )
{
	r3Matrix3 inertia = r3RotateInertia( transform.q, centralInertia );
	inertia = r3AddMM( inertia, r3Steiner( mass, transform.p ) );
	return inertia;
}

// Add a point to an AABB.
static inline r3AABB r3AABB_AddPoint( r3AABB a, r3Vec3 point )
{
	return (r3AABB){ r3Min( a.lowerBound, point ), r3Max( a.upperBound, point ) };
}
