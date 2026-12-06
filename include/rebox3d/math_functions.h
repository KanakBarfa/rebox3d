// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"

#include <float.h>

// for sqrtf and remainderf
#include <math.h>
#include <stdbool.h>

/**
 * @defgroup math Math
 * @brief Vector math types and functions
 * @{
 */

/// https://en.wikipedia.org/wiki/Pi
#define R3_PI 3.14159265359f

/// Convenience macro to convert from degrees to radians.
#define R3_DEG_TO_RAD 0.01745329251f

/// Convenience macro to convert from radians to degrees.
#define R3_RAD_TO_DEG 57.2957795131f

/// Minimum scale used for scaling collision meshes, etc.
#define R3_MIN_SCALE 0.01f

/// A 2D vector.
typedef struct r3Vec2
{
	float x;
	float y;
} r3Vec2;

/// A 3D vector.
typedef struct r3Vec3
{
	float x;
	float y;
	float z;
} r3Vec3;

/// Cosine and sine pair.
/// This uses a custom implementation designed for cross-platform determinism.
typedef struct r3CosSin
{
	/// cosine and sine
	float cosine;
	float sine;
} r3CosSin;

/// A quaternion.
typedef struct r3Quat
{
	r3Vec3 v;
	float s;
} r3Quat;

/// A rigid transform.
typedef struct r3Transform
{
	r3Vec3 p;
	r3Quat q;
} r3Transform;

#if defined( RBOX3D_DOUBLE_PRECISION )

/// A world position. Double precision in large world mode so coordinates stay accurate far
/// from the origin.
typedef struct r3Pos
{
	double x, y, z;
} r3Pos;

/// A world transform with double precision translation and float quaternion rotation. Rotation
/// is frame local and never needs the extra range, the same split as Jolt's DMat44.
typedef struct r3WorldTransform
{
	r3Pos p;
	r3Quat q;
} r3WorldTransform;

#else

/// In single precision mode these types are the same.
typedef r3Vec3 r3Pos;

/// In single precision mode these types are the same.
typedef r3Transform r3WorldTransform;

#endif

/// A 3x3 matrix.
typedef struct r3Matrix3
{
	r3Vec3 cx, cy, cz;
} r3Matrix3;

/// An affine transform for lab-time rendering and queries. The linear part may include a
/// Lorentz contraction while the translation is a world position.
typedef struct r3AffineTransform
{
	r3Matrix3 linear;
	r3Pos translation;
} r3AffineTransform;

/// Axis aligned bounding box.
typedef struct r3AABB
{
	r3Vec3 lowerBound;
	r3Vec3 upperBound;
} r3AABB;

/// A plane.
/// separation = dot(normal, point) - offset
typedef struct r3Plane
{
	r3Vec3 normal;
	float offset;
} r3Plane;

static const r3Vec3 r3Vec3_zero = { 0.0f, 0.0f, 0.0f };
static const r3Vec3 r3Vec3_one = { 1.0f, 1.0f, 1.0f };
static const r3Vec3 r3Vec3_axisX = { 1.0f, 0.0f, 0.0f };
static const r3Vec3 r3Vec3_axisY = { 0.0f, 1.0f, 0.0f };
static const r3Vec3 r3Vec3_axisZ = { 0.0f, 0.0f, 1.0f };
static const r3Quat r3Quat_identity = { { 0.0f, 0.0f, 0.0f }, 1.0f };
static const r3Transform r3Transform_identity = { { 0.0f, 0.0f, 0.0f }, { { 0.0f, 0.0f, 0.0f }, 1.0f } };
static const r3Matrix3 r3Mat3_zero = {
	{ 0.0f, 0.0f, 0.0f },
	{ 0.0f, 0.0f, 0.0f },
	{ 0.0f, 0.0f, 0.0f },
};
static const r3Matrix3 r3Mat3_identity = {
	{ 1.0f, 0.0f, 0.0f },
	{ 0.0f, 1.0f, 0.0f },
	{ 0.0f, 0.0f, 1.0f },
};

// Valid in both modes: 0.0f promotes to double, the identity rotation stays float
static const r3Pos r3Pos_zero = { 0.0f, 0.0f, 0.0f };
static const r3WorldTransform r3WorldTransform_identity = { { 0.0f, 0.0f, 0.0f }, { { 0.0f, 0.0f, 0.0f }, 1.0f } };
static const r3AffineTransform r3AffineTransform_identity = {
	{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } },
	{ 0.0f, 0.0f, 0.0f },
};

/// @return the minimum of two integers.
R3_INLINE int r3MinInt( int a, int b )
{
	return a < b ? a : b;
}

/// @return the maximum of two integers.
R3_INLINE int r3MaxInt( int a, int b )
{
	return a > b ? a : b;
}

/// @return an integer clamped between a lower and upper bound.
R3_INLINE int r3ClampInt( int a, int lower, int upper )
{
	return a < lower ? lower : ( upper < a ? upper : a );
}

/// @return the absolute value of a float.
R3_INLINE float r3AbsFloat( float a )
{
	return a < 0 ? -a : a;
}

/// @return the minimum of two floats.
R3_INLINE float r3MinFloat( float a, float b )
{
	return a < b ? a : b;
}

/// @return the maximum of two floats.
R3_INLINE float r3MaxFloat( float a, float b )
{
	return a > b ? a : b;
}

/// @return a float clamped between a lower and upper bound.
R3_INLINE float r3ClampFloat( float a, float lower, float upper )
{
	return a < lower ? lower : ( upper < a ? upper : a );
}

/// Interpolate a scalar.
R3_INLINE float r3LerpFloat( float a, float b, float alpha )
{
	return ( 1.0f - alpha ) * a + alpha * b;
}

/// Compute an approximate arctangent in the range [-pi, pi]
/// This is hand coded for cross-platform determinism. The atan2f
/// function in the standard library is not cross-platform deterministic.
///	Accurate to around 0.0023 degrees.
R3_API float r3Atan2( float y, float x );

/// Compute the cosine and sine of an angle in radians. Implemented
/// for cross-platform determinism.
R3_API r3CosSin r3ComputeCosSin( float radians );

/// @deprecated 
R3_INLINE float r3Sin( float radians )
{
	r3CosSin cs = r3ComputeCosSin( radians );
	return cs.sine;
}

/// @deprecated 
R3_INLINE float r3Cos( float radians )
{
	r3CosSin cs = r3ComputeCosSin( radians );
	return cs.cosine;
}

/// Convert any angle into the range [-pi, pi].
R3_INLINE float r3UnwindAngle( float radians )
{
	// Assuming this is deterministic
	return remainderf( radians, 2.0f * R3_PI );
}

/// Vector addition.
R3_INLINE r3Vec3 r3Add( r3Vec3 a, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){ a.x + b.x, a.y + b.y, a.z + b.z };
}

/// Vector subtraction.
R3_INLINE r3Vec3 r3Sub( r3Vec3 a, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){ a.x - b.x, a.y - b.y, a.z - b.z };
}

/// Vector component-wise multiplication.
R3_INLINE r3Vec3 r3Mul( r3Vec3 a, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){ a.x * b.x, a.y * b.y, a.z * b.z };
}

/// Vector negation.
R3_INLINE r3Vec3 r3Neg( r3Vec3 a )
{
	return R3_LITERAL( r3Vec3 ){ -a.x, -a.y, -a.z };
}

/// Vector dot product.
R3_INLINE float r3Dot( r3Vec3 a, r3Vec3 b )
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// Vector length.
R3_INLINE float r3Length( r3Vec3 v )
{
	return sqrtf( r3Dot( v, v ) );
}

/// Vector length squared.
R3_INLINE float r3LengthSquared( r3Vec3 a )
{
	return a.x * a.x + a.y * a.y + a.z * a.z;
}

/// Distance between two points.
R3_INLINE float r3Distance( r3Vec3 a, r3Vec3 b )
{
	r3Vec3 dv = { b.x - a.x, b.y - a.y, b.z - a.z };
	return r3Length( dv );
}

/// Squared distance between two points.
R3_INLINE float r3DistanceSquared( r3Vec3 a, r3Vec3 b )
{
	r3Vec3 dv = { b.x - a.x, b.y - a.y, b.z - a.z };
	return dv.x * dv.x + dv.y * dv.y + dv.z * dv.z;
}

/// Normalize a vector. Returns a zero vector if the input vector is very small.
R3_FORCE_INLINE r3Vec3 r3Normalize( r3Vec3 a )
{
	float lengthSquared = a.x * a.x + a.y * a.y + a.z * a.z;
	if ( lengthSquared > 1000.0f * FLT_MIN )
	{
		float s = 1.0f / sqrtf( lengthSquared );
		r3Vec3 u = { s * a.x, s * a.y, s * a.z };
		return u;
	}
	return R3_LITERAL( r3Vec3 ){ 0.0f, 0.0f, 0.0f };
}

/// Normalize a vector and return the length. Returns a zero vector
/// if the input is very small.
R3_INLINE r3Vec3 r3GetLengthAndNormalize( float* length, r3Vec3 a )
{
	float lengthSquared = a.x * a.x + a.y * a.y + a.z * a.z;
	if ( lengthSquared > 1000.0f * FLT_MIN )
	{
		*length = sqrtf( lengthSquared );
		float s = 1.0f / *length;
		r3Vec3 u = { s * a.x, s * a.y, s * a.z };
		return u;
	}

	*length = 0.0f;
	return R3_LITERAL( r3Vec3 ){ 0.0f, 0.0f, 0.0f };
}

/// Get a unit vector that is perpendicular to the supplied vector.
R3_INLINE r3Vec3 r3Perp( r3Vec3 a )
{
	// Suppose vector a has all equal components and is a unit vector: a = (s, s, s)
	// Then 3*s*s = 1, s = sqrt(1/3) = 0.57735. This means that at least one component
	// of a unit vector must be greater or equal to 0.57735.
	r3Vec3 p;
	if ( a.x < -0.5f || 0.5f < a.x )
	{
		p = R3_LITERAL( r3Vec3 ){ a.y, -a.x, 0.0f };
	}
	else
	{
		p = R3_LITERAL( r3Vec3 ){ 0.0f, a.z, -a.y };
	}

	return r3Normalize( p );
}

/// Is a vector normalized? In other words, does it have unit length?
R3_INLINE bool r3IsNormalized( r3Vec3 a )
{
	float aa = r3Dot( a, a );
	return r3AbsFloat( 1.0f - aa ) < 100.0f * FLT_EPSILON;
}

/// a + s * b
R3_INLINE r3Vec3 r3MulAdd( r3Vec3 a, float s, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){ a.x + s * b.x, a.y + s * b.y, a.z + s * b.z };
}

/// a - s * b
R3_INLINE r3Vec3 r3MulSub( r3Vec3 a, float s, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){ a.x - s * b.x, a.y - s * b.y, a.z - s * b.z };
}

/// s * a
R3_INLINE r3Vec3 r3MulSV( float s, r3Vec3 a )
{
	return R3_LITERAL( r3Vec3 ){ s * a.x, s * a.y, s * a.z };
}

/// https://en.wikipedia.org/wiki/Cross_product
R3_INLINE r3Vec3 r3Cross( r3Vec3 a, r3Vec3 b )
{
	r3Vec3 c;
	c.x = a.y * b.z - a.z * b.y;
	c.y = a.z * b.x - a.x * b.z;
	c.z = a.x * b.y - a.y * b.x;
	return c;
}

/// Linearly interpolate between two vectors.
R3_INLINE r3Vec3 r3Lerp( r3Vec3 a, r3Vec3 b, float alpha )
{
	R3_ASSERT( 0.0f <= alpha && alpha <= 1.0f );

	r3Vec3 c = {
		( 1.0f - alpha ) * a.x + alpha * b.x,
		( 1.0f - alpha ) * a.y + alpha * b.y,
		( 1.0f - alpha ) * a.z + alpha * b.z,
	};
	return c;
}

/// Blend two vectors: s * a + t * b
R3_INLINE r3Vec3 r3Blend2( float s, r3Vec3 a, float t, r3Vec3 b )
{
	r3Vec3 d = {
		s * a.x + t * b.x,
		s * a.y + t * b.y,
		s * a.z + t * b.z,
	};
	return d;
}

/// Component-wise absolute value.
R3_INLINE r3Vec3 r3Abs( r3Vec3 a )
{
	return R3_LITERAL( r3Vec3 ){
		r3AbsFloat( a.x ),
		r3AbsFloat( a.y ),
		r3AbsFloat( a.z ),
	};
}

/// Component-wise -1 or 1 (1 if zero).
R3_INLINE r3Vec3 r3Sign( r3Vec3 a )
{
	return R3_LITERAL( r3Vec3 ){
		a.x >= 0.0f ? 1.0f : -1.0f,
		a.y >= 0.0f ? 1.0f : -1.0f,
		a.z >= 0.0f ? 1.0f : -1.0f,
	};
}

/// Component-wise minimum value.
R3_INLINE r3Vec3 r3Min( r3Vec3 a, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){
		r3MinFloat( a.x, b.x ),
		r3MinFloat( a.y, b.y ),
		r3MinFloat( a.z, b.z ),
	};
}

/// Component-wise maximum value.
R3_INLINE r3Vec3 r3Max( r3Vec3 a, r3Vec3 b )
{
	return R3_LITERAL( r3Vec3 ){
		r3MaxFloat( a.x, b.x ),
		r3MaxFloat( a.y, b.y ),
		r3MaxFloat( a.z, b.z ),
	};
}

/// Component-wise clamped value.
R3_INLINE r3Vec3 r3Clamp( r3Vec3 a, r3Vec3 lower, r3Vec3 upper )
{
	r3Vec3 b;
	b.x = r3ClampFloat( a.x, lower.x, upper.x );
	b.y = r3ClampFloat( a.y, lower.y, upper.y );
	b.z = r3ClampFloat( a.z, lower.z, upper.z );
	return b;
}

/// Create a safe scaling value for scaling collision. This allows
/// negative scale, but keeps scale sufficiently far from zero.
R3_INLINE r3Vec3 r3SafeScale( r3Vec3 a )
{
	r3Vec3 absScale = r3Abs( a );
	r3Vec3 minScale = { R3_MIN_SCALE, R3_MIN_SCALE, R3_MIN_SCALE };
	r3Vec3 safeScale = r3Mul( r3Sign( a ), r3Max( absScale, minScale ) );
	return safeScale;
}

/// Does the supplied quaternion have unit length?
R3_INLINE bool r3IsNormalizedQuat( r3Quat q )
{
	float qq = q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z + q.s * q.s;
	return 1.0f - 20.0f * FLT_EPSILON < qq && qq < 1.0f + 20.0f * FLT_EPSILON;
}

/// Rotate a vector.
R3_INLINE r3Vec3 r3RotateVector( r3Quat q, r3Vec3 v )
{
	// v + 2 * cross(q.v, cross(q.v, v) + q.s * v)
	// R3_ASSERT( r3IsNormalizedQuat( q ) );
	r3Vec3 t1 = r3Cross( q.v, v );
	r3Vec3 t2 = r3MulAdd( t1, q.s, v );
	r3Vec3 t3 = r3Cross( q.v, t2 );
	return r3MulAdd( v, 2.0f, t3 );
}

/// Inverse rotate a vector.
R3_INLINE r3Vec3 r3InvRotateVector( r3Quat q, r3Vec3 v )
{
	// v + 2 * cross(q.v, cross(q.v, v) - q.s * v)
	// R3_ASSERT( r3IsNormalizedQuat( q ) );
	r3Vec3 t1 = r3Cross( q.v, v );
	r3Vec3 t2 = r3MulSub( t1, q.s, v );
	r3Vec3 t3 = r3Cross( q.v, t2 );
	return r3MulAdd( v, 2.0f, t3 );
}

/// Compute dot product of two quaternions. Useful for polarity tests.
R3_INLINE float r3DotQuat( r3Quat a, r3Quat b )
{
	return a.v.x * b.v.x + a.v.y * b.v.y + a.v.z * b.v.z + a.s * b.s;
}

/// Multiply two quaternions.
R3_INLINE r3Quat r3MulQuat( r3Quat q1, r3Quat q2 )
{
	r3Vec3 t1 = r3Cross( q1.v, q2.v );
	r3Vec3 t2 = r3MulAdd( t1, q1.s, q2.v );
	r3Vec3 t3 = r3MulAdd( t2, q2.s, q1.v );
	r3Quat q = { t3, q1.s * q2.s - r3Dot( q1.v, q2.v ) };
	return q;
}

/// Compute a relative quaternion.
/// inv(q1) * q2
R3_INLINE r3Quat r3InvMulQuat( r3Quat q1, r3Quat q2 )
{
	r3Vec3 t1 = r3Cross( q2.v, q1.v );
	r3Vec3 t2 = r3MulAdd( t1, q1.s, q2.v );
	r3Vec3 t3 = r3MulSub( t2, q2.s, q1.v );
	r3Quat q = { t3, q1.s * q2.s + r3Dot( q1.v, q2.v ) };
	return q;
}

/// Quaternion conjugate (cheap inverse).
R3_INLINE r3Quat r3Conjugate( r3Quat q )
{
	return R3_LITERAL( r3Quat ){ { -q.v.x, -q.v.y, -q.v.z }, q.s };
}

/// Component-wise quaternion negation.
R3_INLINE r3Quat r3NegateQuat( r3Quat q )
{
	return R3_LITERAL( r3Quat ){ { -q.v.x, -q.v.y, -q.v.z }, -q.s };
}

/// Normalize a quaternion.
R3_INLINE r3Quat r3NormalizeQuat( r3Quat q )
{
	float lengthSq = r3DotQuat( q, q );
	if ( lengthSq > 1000.0f * FLT_MIN )
	{
		float s = 1.0f / sqrtf( lengthSq );
		r3Quat qn = { { s * q.v.x, s * q.v.y, s * q.v.z }, s * q.s };
		return qn;
	}

	return r3Quat_identity;
}

/// Make a quaternion that is equivalent to rotating around an axis by a specified angle.
R3_INLINE r3Quat r3MakeQuatFromAxisAngle( r3Vec3 axis, float radians )
{
	R3_ASSERT( r3IsNormalized( axis ) );
	r3CosSin cs = r3ComputeCosSin( 0.5f * radians );
	r3Quat q = { { cs.sine * axis.x, cs.sine * axis.y, cs.sine * axis.z }, cs.cosine };
	return q;
}

/// Get the axis and angle from a quaternion. Assumes the quaternion is normalized.
R3_INLINE r3Vec3 r3GetAxisAngle( float* radians, r3Quat q )
{
	float length = sqrtf( q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z );
	*radians = 2.0f * r3Atan2( length, q.s );
	if ( length > 0.0f )
	{
		float invLength = 1.0f / length;
		r3Vec3 axis = { invLength * q.v.x, invLength * q.v.y, invLength * q.v.z };
		return axis;
	}

	return r3Vec3_zero;
}

/// Get the angle for a quaternion in radians
R3_INLINE float r3GetQuatAngle( r3Quat q )
{
	float length = sqrtf( q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z );
	return 2.0f * r3Atan2( length, q.s );
}

/// Extract a quaternion from a rotation matrix.
R3_API r3Quat r3MakeQuatFromMatrix( const r3Matrix3* m );

/// Find a quaternion that rotates one vector to another.
R3_API r3Quat r3ComputeQuatBetweenUnitVectors( r3Vec3 v1, r3Vec3 v2 );

/// Twist angle around the z-axis, used for twist limit and revolute angle limit
R3_INLINE float r3GetTwistAngle( r3Quat q )
{
	// Account for polarity to keep the twist angle in range.
	// This is simpler than asking the user to check polarity or unwinding.
	float twist = q.s < 0.0f ? r3Atan2( -q.v.z, -q.s ) : r3Atan2( q.v.z, q.s );
	twist *= 2.0f;
	R3_ASSERT( -R3_PI <= twist && twist <= R3_PI );
	return twist;
}

/// Swing angle used for cone limit
R3_FORCE_INLINE float r3GetSwingAngle( r3Quat q )
{
	// Polarity should not matter because all terms are squared.
	float x = sqrtf( q.v.z * q.v.z + q.s * q.s );
	float y = sqrtf( q.v.x * q.v.x + q.v.y * q.v.y );
	float swing = 2.0f * r3Atan2( y, x );
	R3_ASSERT( 0.0f <= swing && swing <= R3_PI );
	return swing;
}

/// Linearly interpolate and normalize between two quaternions
R3_INLINE r3Quat r3NLerp( r3Quat q1, r3Quat q2, float alpha )
{
	R3_VALIDATE( 0.0f <= alpha && alpha <= 1.0f );
	if ( r3DotQuat( q1, q2 ) < 0.0f )
	{
		q1 = R3_LITERAL( r3Quat ){ { -q1.v.x, -q1.v.y, -q1.v.z }, -q1.s };
	}

	r3Quat q;
	q.v = r3Lerp( q1.v, q2.v, alpha );
	q.s = ( 1.0f - alpha ) * q1.s + alpha * q2.s;

	return r3NormalizeQuat( q );
}

/// Multiply two transforms. If the result is applied to a point p local to frame B,
/// the transform would first convert p to a point local to frame A, then into a point
/// in the world frame. This is useful if frame B is a child of frame A.
R3_INLINE r3Transform r3MulTransforms( r3Transform a, r3Transform b )
{
	r3Transform out;
	out.p = r3Add( r3RotateVector( a.q, b.p ), a.p );
	out.q = r3MulQuat( a.q, b.q );
	return out;
}

/// Creates a transform that converts a local point in frame B to a local point in frame A.
/// This is useful for transforming points between the local spaces of two frames that are
/// in world space.
R3_FORCE_INLINE r3Transform r3InvMulTransforms( r3Transform a, r3Transform b )
{
	r3Transform out;
	out.p = r3InvRotateVector( a.q, r3Sub( b.p, a.p ) );
	out.q = r3InvMulQuat( a.q, b.q );
	return out;
}

/// Get the inverse of a transform.
R3_INLINE r3Transform r3InvertTransform( r3Transform t )
{
	r3Transform out;
	out.p = r3InvRotateVector( t.q, r3Neg( t.p ) );
	out.q = r3Conjugate( t.q );
	return out;
}

/// Transform a point.
R3_FORCE_INLINE r3Vec3 r3TransformPoint( r3Transform t, r3Vec3 v )
{
	r3Vec3 rv = r3RotateVector( t.q, v );
	return r3Add( rv, t.p );
}

/// Inverse transform a point.
R3_INLINE r3Vec3 r3InvTransformPoint( r3Transform t, r3Vec3 v )
{
	return r3InvRotateVector( t.q, r3Sub( v, t.p ) );
}

// World position boundary. These cross between the double precision world space at the public
// boundary and the float interior. One set of bodies serves both modes: the typedefs collapse
// the types in float mode and the explicit float casts become no-ops.

/// Convert a vector to a world position.
R3_INLINE r3Pos r3ToPos( r3Vec3 v )
{
	return R3_LITERAL( r3Pos ){ v.x, v.y, v.z };
}

/// Lossy conversion of a world position to a float vector.
R3_INLINE r3Vec3 r3ToVec3( r3Pos p )
{
	return R3_LITERAL( r3Vec3 ){ (float)p.x, (float)p.y, (float)p.z };
}

/// Narrow a world coordinate to float, rounding toward negative infinity. Use with
/// r3RoundUpFloat to build a conservative float box that always contains the double bounds,
/// where plain rounding far from the origin could clip. nextafterf is an exact IEEE operation,
/// so this is cross-platform deterministic. With large world mode off this is a plain conversion.
R3_INLINE float r3RoundDownFloat( double x )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	float f = (float)x;
	return (double)f > x ? nextafterf( f, -FLT_MAX ) : f;
#else
	return (float)x;
#endif
}

/// Narrow a world coordinate to float, rounding toward positive infinity.
R3_INLINE float r3RoundUpFloat( double x )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	float f = (float)x;
	return (double)f < x ? nextafterf( f, FLT_MAX ) : f;
#else
	return (float)x;
#endif
}

/// a - b, demoted to float. The primary precision boundary operation.
R3_INLINE r3Vec3 r3SubPos( r3Pos a, r3Pos b )
{
	return R3_LITERAL( r3Vec3 ){ (float)( a.x - b.x ), (float)( a.y - b.y ), (float)( a.z - b.z ) };
}

/// p + d
R3_INLINE r3Pos r3OffsetPos( r3Pos p, r3Vec3 d )
{
	return R3_LITERAL( r3Pos ){ p.x + d.x, p.y + d.y, p.z + d.z };
}

/// World position interpolation for sweeps and sampling.
R3_INLINE r3Pos r3LerpPosition( r3Pos a, r3Pos b, float t )
{
	return R3_LITERAL( r3Pos ){
		( 1.0f - t ) * a.x + t * b.x,
		( 1.0f - t ) * a.y + t * b.y,
		( 1.0f - t ) * a.z + t * b.z,
	};
}

/// Transform a local point to a world position. Rotation in float, translation in double.
R3_INLINE r3Pos r3TransformWorldPoint( r3WorldTransform t, r3Vec3 p )
{
	r3Vec3 r = r3RotateVector( t.q, p );
	return R3_LITERAL( r3Pos ){ t.p.x + r.x, t.p.y + r.y, t.p.z + r.z };
}

/// Transform a world position to a local point. One double subtraction, then float.
R3_INLINE r3Vec3 r3InvTransformWorldPoint( r3WorldTransform t, r3Pos p )
{
	r3Vec3 d = { (float)( p.x - t.p.x ), (float)( p.y - t.p.y ), (float)( p.z - t.p.z ) };
	return r3InvRotateVector( t.q, d );
}

/// Compose a world transform with a local transform.
R3_FORCE_INLINE r3WorldTransform r3MulWorldTransforms( r3WorldTransform A, r3Transform B )
{
	r3WorldTransform C;
	C.q = r3MulQuat( A.q, B.q );
	r3Vec3 r = r3RotateVector( A.q, B.p );
	C.p = R3_LITERAL( r3Pos ){ A.p.x + r.x, A.p.y + r.y, A.p.z + r.z };
	return C;
}

/// Relative transform of frame B in frame A. The narrow phase boundary.
R3_FORCE_INLINE r3Transform r3InvMulWorldTransforms( r3WorldTransform A, r3WorldTransform B )
{
	r3Transform C;
	C.q = r3InvMulQuat( A.q, B.q );
	r3Vec3 d = { (float)( B.p.x - A.p.x ), (float)( B.p.y - A.p.y ), (float)( B.p.z - A.p.z ) };
	C.p = r3InvRotateVector( A.q, d );
	return C;
}

/// Shift a world transform into the frame of a base position.
R3_INLINE r3Transform r3ToRelativeTransform( r3WorldTransform t, r3Pos base )
{
	r3Transform r;
	r.q = t.q;
	r.p = R3_LITERAL( r3Vec3 ){ (float)( t.p.x - base.x ), (float)( t.p.y - base.y ), (float)( t.p.z - base.z ) };
	return r;
}

/// Promote a float transform to a world transform. Lossless.
R3_INLINE r3WorldTransform r3MakeWorldTransform( r3Transform t )
{
	r3WorldTransform w;
	w.p = r3ToPos( t.p );
	w.q = t.q;
	return w;
}

/// Translate a local AABB by a world position, rounding outward so the single precision box 
/// encloses the double precision box. Far from the origin a plain conversion could clip a
/// shape out of its own box.
/// In single precision mode the the rounding is a no-op.
R3_INLINE r3AABB r3OffsetAABB( r3AABB localBox, r3Pos origin )
{
	r3AABB out;
	out.lowerBound.x = r3RoundDownFloat( origin.x + localBox.lowerBound.x );
	out.lowerBound.y = r3RoundDownFloat( origin.y + localBox.lowerBound.y );
	out.lowerBound.z = r3RoundDownFloat( origin.z + localBox.lowerBound.z );
	out.upperBound.x = r3RoundUpFloat( origin.x + localBox.upperBound.x );
	out.upperBound.y = r3RoundUpFloat( origin.y + localBox.upperBound.y );
	out.upperBound.z = r3RoundUpFloat( origin.z + localBox.upperBound.z );
	return out;
}

/// Compute the determinant of a 3-by-3 matrix.
R3_INLINE float r3Det( r3Matrix3 m )
{
	return r3Dot( m.cx, r3Cross( m.cy, m.cz ) );
}

/// Multiply a matrix times a column vector.
R3_INLINE r3Vec3 r3MulMV( r3Matrix3 m, r3Vec3 a )
{
	r3Vec3 b = {
		m.cx.x * a.x + m.cy.x * a.y + m.cz.x * a.z,
		m.cx.y * a.x + m.cy.y * a.y + m.cz.y * a.z,
		m.cx.z * a.x + m.cy.z * a.y + m.cz.z * a.z,
	};
	return b;
}

/// Negate a matrix.
R3_INLINE r3Matrix3 r3NegateMat3( r3Matrix3 a )
{
	return R3_LITERAL( r3Matrix3 ){
		{ -a.cx.x, -a.cx.y, -a.cx.z },
		{ -a.cy.x, -a.cy.y, -a.cy.z },
		{ -a.cz.x, -a.cz.y, -a.cz.z },
	};
}

/// Matrix addition.
/// @return a + b
R3_INLINE r3Matrix3 r3AddMM( r3Matrix3 a, r3Matrix3 b )
{
	return R3_LITERAL( r3Matrix3 ){
		{ a.cx.x + b.cx.x, a.cx.y + b.cx.y, a.cx.z + b.cx.z },
		{ a.cy.x + b.cy.x, a.cy.y + b.cy.y, a.cy.z + b.cy.z },
		{ a.cz.x + b.cz.x, a.cz.y + b.cz.y, a.cz.z + b.cz.z },
	};
}

/// Matrix subtraction.
/// @return a - b
R3_INLINE r3Matrix3 r3SubMM( r3Matrix3 a, r3Matrix3 b )
{
	return R3_LITERAL( r3Matrix3 ){
		{ a.cx.x - b.cx.x, a.cx.y - b.cx.y, a.cx.z - b.cx.z },
		{ a.cy.x - b.cy.x, a.cy.y - b.cy.y, a.cy.z - b.cy.z },
		{ a.cz.x - b.cz.x, a.cz.y - b.cz.y, a.cz.z - b.cz.z },
	};
}

/// Multiply a matrix by a scalar, component-wise.
R3_INLINE r3Matrix3 r3MulSM( float s, r3Matrix3 a )
{
	return R3_LITERAL( r3Matrix3 ){
		{ s * a.cx.x, s * a.cx.y, s * a.cx.z },
		{ s * a.cy.x, s * a.cy.y, s * a.cy.z },
		{ s * a.cz.x, s * a.cz.y, s * a.cz.z },
	};
}

/// Matrix multiplication.
/// @return a * b
R3_INLINE r3Matrix3 r3MulMM( r3Matrix3 a, r3Matrix3 b )
{
	r3Matrix3 out;
	out.cx = r3MulMV( a, b.cx );
	out.cy = r3MulMV( a, b.cy );
	out.cz = r3MulMV( a, b.cz );
	return out;
}

/// Matrix transpose.
R3_INLINE r3Matrix3 r3Transpose( r3Matrix3 m )
{
	r3Matrix3 out;
	out.cx = R3_LITERAL( r3Vec3 ){ m.cx.x, m.cy.x, m.cz.x };
	out.cy = R3_LITERAL( r3Vec3 ){ m.cx.y, m.cy.y, m.cz.y };
	out.cz = R3_LITERAL( r3Vec3 ){ m.cx.z, m.cy.z, m.cz.z };

	return out;
}

/// General matrix inverse.
R3_INLINE r3Matrix3 r3InvertMatrix( r3Matrix3 m )
{
	float det = r3Det( m );
	if ( r3AbsFloat( det ) > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		r3Matrix3 out;
		out.cx = r3MulSV( invDet, r3Cross( m.cy, m.cz ) );
		out.cy = r3MulSV( invDet, r3Cross( m.cz, m.cx ) );
		out.cz = r3MulSV( invDet, r3Cross( m.cx, m.cy ) );

		return r3Transpose( out );
	}

	return r3Mat3_zero;
}

/// Solve a matrix equation.
/// @return inv(m) * a
R3_FORCE_INLINE r3Vec3 r3Solve3( r3Matrix3 m, r3Vec3 a )
{
	float det = r3Det( m );
	if ( r3AbsFloat( det ) > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		r3Matrix3 s;
		s.cx = r3Cross( m.cy, m.cz );
		s.cy = r3Cross( m.cz, m.cx );
		s.cz = r3Cross( m.cx, m.cy );

		r3Vec3 b = {
			invDet * r3Dot( s.cx, a ),
			invDet * r3Dot( s.cy, a ),
			invDet * r3Dot( s.cz, a ),
		};

		return b;
	}

	return r3Vec3_zero;
}

/// Invert a matrix.
R3_INLINE r3Matrix3 r3InvertT( r3Matrix3 m )
{
	float det = r3Det( m );
	if ( r3AbsFloat( det ) > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		r3Matrix3 out;
		out.cx = r3MulSV( invDet, r3Cross( m.cy, m.cz ) );
		out.cy = r3MulSV( invDet, r3Cross( m.cz, m.cx ) );
		out.cz = r3MulSV( invDet, r3Cross( m.cx, m.cy ) );
		return out;
	}

	return r3Mat3_zero;
}

/// Get the component-wise absolute value of a matrix.
R3_INLINE r3Matrix3 r3AbsMatrix3( r3Matrix3 m )
{
	r3Matrix3 out;
	out.cx = r3Abs( m.cx );
	out.cy = r3Abs( m.cy );
	out.cz = r3Abs( m.cz );

	return out;
}

/// Make a matrix from a quaternion. This is useful if you need to
/// rotate many vectors.
/// The force inline improves the performance of r3ShapeDistance.
R3_FORCE_INLINE r3Matrix3 r3MakeMatrixFromQuat( r3Quat q )
{
	float xx = q.v.x * q.v.x;
	float yy = q.v.y * q.v.y;
	float zz = q.v.z * q.v.z;
	float xy = q.v.x * q.v.y;
	float xz = q.v.x * q.v.z;
	float xw = q.v.x * q.s;
	float yz = q.v.y * q.v.z;
	float yw = q.v.y * q.s;
	float zw = q.v.z * q.s;

	return R3_LITERAL( r3Matrix3 ){
		{ 1.0f - 2.0f * ( yy + zz ), 2.0f * ( xy + zw ), 2.0f * ( xz - yw ) },
		{ 2.0f * ( xy - zw ), 1.0f - 2.0f * ( xx + zz ), 2.0f * ( yz + xw ) },
		{ 2.0f * ( xz + yw ), 2.0f * ( yz - xw ), 1.0f - 2.0f * ( xx + yy ) },
	};
}

/// Make an affine transform from a linear map and a world translation.
R3_INLINE r3AffineTransform r3MakeAffineTransform( r3Matrix3 linear, r3Pos translation )
{
	return R3_LITERAL( r3AffineTransform ){ linear, translation };
}

/// Transform a local point by an affine transform.
R3_INLINE r3Pos r3TransformAffinePoint( r3AffineTransform transform, r3Vec3 point )
{
	return r3OffsetPos( transform.translation, r3MulMV( transform.linear, point ) );
}

/// Build the lab-time Lorentz contraction matrix C(v) = I - (1 - 1/gamma) n n^T.
/// This is applied to rest-shape points after rotation, not a Lorentz boost.
R3_INLINE r3Matrix3 r3MakeContractionMatrix( r3Vec3 velocity, double speedOfLight )
{
	r3Matrix3 matrix = r3Mat3_identity;

	double vx = (double)velocity.x;
	double vy = (double)velocity.y;
	double vz = (double)velocity.z;
	double speedSquared = vx * vx + vy * vy + vz * vz;
	if ( speedSquared <= 0.0 || speedOfLight <= 0.0 )
	{
		return matrix;
	}

	double betaSquared = speedSquared / ( speedOfLight * speedOfLight );
	if ( betaSquared >= 1.0 )
	{
		betaSquared = 1.0 - DBL_EPSILON;
	}

	double beta = sqrt( betaSquared );
	double invGamma = sqrt( ( 1.0 - beta ) * ( 1.0 + beta ) );
	double factor = betaSquared / ( 1.0 + invGamma );

	double invSpeed = 1.0 / sqrt( speedSquared );
	double nx = vx * invSpeed;
	double ny = vy * invSpeed;
	double nz = vz * invSpeed;

	matrix.cx.x -= (float)( factor * nx * nx );
	matrix.cx.y -= (float)( factor * ny * nx );
	matrix.cx.z -= (float)( factor * nz * nx );

	matrix.cy.x -= (float)( factor * nx * ny );
	matrix.cy.y -= (float)( factor * ny * ny );
	matrix.cy.z -= (float)( factor * nz * ny );

	matrix.cz.x -= (float)( factor * nx * nz );
	matrix.cz.y -= (float)( factor * ny * nz );
	matrix.cz.z -= (float)( factor * nz * nz );

	return matrix;
}

/// Get the inertia tensor of an offset point.
/// https://en.wikipedia.org/wiki/Parallel_axis_theorem
R3_API r3Matrix3 r3Steiner( float mass, r3Vec3 origin );

/// Get the AABB of a point cloud.
R3_INLINE r3AABB r3MakeAABB( const r3Vec3* points, int count, float radius )
{
	R3_ASSERT( count > 0 );
	r3AABB a = { points[0], points[0] };
	for ( int i = 1; i < count; ++i )
	{
		a.lowerBound = r3Min( a.lowerBound, points[i] );
		a.upperBound = r3Max( a.upperBound, points[i] );
	}

	r3Vec3 r = { radius, radius, radius };
	a.lowerBound = r3Sub( a.lowerBound, r );
	a.upperBound = r3Add( a.upperBound, r );

	return a;
}

/// Does a fully contain b?
R3_INLINE bool r3AABB_Contains( r3AABB a, r3AABB b )
{
	if ( a.lowerBound.x > b.lowerBound.x || b.upperBound.x > a.upperBound.x )
		return false;
	if ( a.lowerBound.y > b.lowerBound.y || b.upperBound.y > a.upperBound.y )
		return false;
	if ( a.lowerBound.z > b.lowerBound.z || b.upperBound.z > a.upperBound.z )
		return false;

	return true;
}

/// Get the surface area of an axis-aligned bounding box.
R3_INLINE float r3AABB_Area( r3AABB a )
{
	r3Vec3 delta = r3Sub( a.upperBound, a.lowerBound );
	return 2.0f * ( delta.x * delta.y + delta.y * delta.z + delta.z * delta.x );
}

/// Get the center of an axis-aligned bounding box.
R3_INLINE r3Vec3 r3AABB_Center( r3AABB a )
{
	return r3MulSV( 0.5f, r3Add( a.upperBound, a.lowerBound ) );
}

/// Get the extents (half-widths) of an axis-aligned bounding box.
R3_INLINE r3Vec3 r3AABB_Extents( r3AABB a )
{
	return r3MulSV( 0.5f, r3Sub( a.upperBound, a.lowerBound ) );
}

/// Get the union of two axis-aligned bounding boxes.
R3_INLINE r3AABB r3AABB_Union( r3AABB a, r3AABB b )
{
	r3AABB out;
	out.lowerBound = r3Min( a.lowerBound, b.lowerBound );
	out.upperBound = r3Max( a.upperBound, b.upperBound );
	return out;
}

/// Add uniform padding to an axis-aligned bounding box.
R3_INLINE r3AABB r3AABB_Inflate( r3AABB a, float extension )
{
	r3Vec3 radius = { extension, extension, extension };

	r3AABB out;
	out.lowerBound = r3Sub( a.lowerBound, radius );
	out.upperBound = r3Add( a.upperBound, radius );
	return out;
}

/// Do two axis-aligned boxes overlap?
R3_INLINE bool r3AABB_Overlaps( r3AABB a, r3AABB b )
{
	// No intersection if separated along one axis
	if ( a.upperBound.x < b.lowerBound.x || a.lowerBound.x > b.upperBound.x )
		return false;
	if ( a.upperBound.y < b.lowerBound.y || a.lowerBound.y > b.upperBound.y )
		return false;
	if ( a.upperBound.z < b.lowerBound.z || a.lowerBound.z > b.upperBound.z )
		return false;

	// Overlapping on all axis means bounds are intersecting
	return true;
}

/// Transform an axis-aligned bounding box. This can create a larger box
/// than if you recomputed the AABB of the original shape with the transform
/// applied.
R3_FORCE_INLINE r3AABB r3AABB_Transform( r3Transform transform, r3AABB a )
{
	r3Vec3 center = r3TransformPoint( transform, r3AABB_Center( a ) );
	r3Matrix3 m = r3MakeMatrixFromQuat( transform.q );
	r3Vec3 extent = r3MulMV( r3AbsMatrix3( m ), r3AABB_Extents( a ) );
	r3AABB out = { r3Sub( center, extent ), r3Add( center, extent ) };
	return out;
}

/// Get the closest point on an axis-aligned bounding box.
R3_INLINE r3Vec3 r3ClosestPointToAABB( r3Vec3 point, r3AABB a )
{
	return r3Clamp( point, a.lowerBound, a.upperBound );
}

/// One-dimensional mass-spring-damper simulation. Returns the new velocity given the position and
/// time step. You can then compute the new position using:
/// position += timeStep * newVelocity
/// This drives towards a zero position. By using implicit integration we get a stable solution that
/// doesn't require transcendental functions.
R3_INLINE float r3SpringDamper( float hertz, float dampingRatio, float position, float velocity,
								float timeStep )
{
	float omega = 2.0f * R3_PI * hertz;
	float omegaH = omega * timeStep;
	return ( velocity - omega * omegaH * position ) /
		   ( 1.0f + 2.0f * dampingRatio * omegaH + omegaH * omegaH );
}

/// The closest points between to segments or infinite lines.
typedef struct r3SegmentDistanceResult
{
	r3Vec3 point1;
	float fraction1;
	r3Vec3 point2;
	float fraction2;
} r3SegmentDistanceResult;

/// Compute the closest point on the segment a-b to the target q.
R3_API r3Vec3 r3PointToSegmentDistance( r3Vec3 a, r3Vec3 b, r3Vec3 q );

/// Compute the closest points on two infinite lines.
R3_API r3SegmentDistanceResult r3LineDistance( r3Vec3 p1, r3Vec3 d1, r3Vec3 p2, r3Vec3 d2 );

/// Compute the closest points on two line segments.
R3_API r3SegmentDistanceResult r3SegmentDistance( r3Vec3 p1, r3Vec3 q1, r3Vec3 p2, r3Vec3 q2 );

/// Is this a valid number? Not NaN or infinity.
R3_API bool r3IsValidFloat( float a );

/// Is this a valid vector? Not NaN or infinity.
R3_API bool r3IsValidVec3( r3Vec3 a );

/// Is this a valid quaternion? Not NaN or infinity. Is normalized.
R3_API bool r3IsValidQuat( r3Quat q );

/// Is this a valid transform? Not NaN or infinity. Is normalized.
R3_API bool r3IsValidTransform( r3Transform a );

/// Is this a valid matrix? Not NaN or infinity.
R3_API bool r3IsValidMatrix3( r3Matrix3 a );

/// Is this a valid bounding box? Not Nan or infinity. Upper bound greater than or equal to lower bound.
R3_API bool r3IsValidAABB( r3AABB a );

/// Is this AABB reasonably close to the origin? See R3_HUGE.
R3_API bool r3IsBoundedAABB( r3AABB a );

/// Is this AABB valid and reasonable?
R3_API bool r3IsSaneAABB( r3AABB a );

/// Is this a valid plane? Normal is a unit vector. Not Nan or infinity.
R3_API bool r3IsValidPlane( r3Plane a );

/// Is this a valid world position? Not NaN or infinity.
R3_API bool r3IsValidPosition( r3Pos p );

/// Is this a valid world transform? Not NaN or infinity. Rotation is normalized.
R3_API bool r3IsValidWorldTransform( r3WorldTransform t );

/**@}*/ // math

/**
 * @defgroup math_cpp C++ Math
 * @brief Math operator overloads for C++
 * Some of the simpler ones are expanded to improve debug performance.
 * See math_functions.h for details.
 * @{
 */

#ifdef __cplusplus

/// Vector addition.
R3_FORCE_INLINE r3Vec3& operator+=( r3Vec3& a, r3Vec3 b )
{
	a.x += b.x;
	a.y += b.y;
	a.z += b.z;
	return a;
}

/// Vector subtraction.
R3_FORCE_INLINE r3Vec3& operator-=( r3Vec3& a, r3Vec3 b )
{
	a.x -= b.x;
	a.y -= b.y;
	a.z -= b.z;
	return a;
}

/// Vector scaling.
R3_FORCE_INLINE r3Vec3& operator*=( r3Vec3& a, float s )
{
	a.x *= s;
	a.y *= s;
	a.z *= s;
	return a;
}

/// Vector negation.
R3_FORCE_INLINE r3Vec3 operator-( r3Vec3 a )
{
	return { -a.x, -a.y, -a.z };
}

/// Vector scaling.
R3_FORCE_INLINE r3Vec3 operator*( float s, r3Vec3 a )
{
	return { s * a.x, s * a.y, s * a.z };
}

/// Vector scaling.
R3_FORCE_INLINE r3Vec3 operator*( r3Vec3 a, float s )
{
	return { s * a.x, s * a.y, s * a.z };
}

/// Component-wise vector multiplication.
R3_FORCE_INLINE r3Vec3 operator*( r3Vec3 a, r3Vec3 b )
{
	return { a.x * b.x, a.y * b.y, a.z * b.z };
}

/// Vector addition.
R3_FORCE_INLINE r3Vec3 operator+( r3Vec3 a, r3Vec3 b )
{
	return { a.x + b.x, a.y + b.y, a.z + b.z };
}

/// Vector subtraction.
R3_FORCE_INLINE r3Vec3 operator-( r3Vec3 a, r3Vec3 b )
{
	return { a.x - b.x, a.y - b.y, a.z - b.z };
}

#if defined( RBOX3D_DOUBLE_PRECISION )

/// Offset a world position by a vector.
R3_FORCE_INLINE r3Pos operator+( r3Pos a, r3Vec3 b )
{
	return { a.x + b.x, a.y + b.y, a.z + b.z };
}

/// Offset a world position by a vector.
R3_FORCE_INLINE r3Pos operator-( r3Pos a, r3Vec3 b )
{
	return { a.x - b.x, a.y - b.y, a.z - b.z };
}

/// Delta between two world positions, demoted to float.
R3_FORCE_INLINE r3Vec3 operator-( r3Pos a, r3Pos b )
{
	return { (float)( a.x - b.x ), (float)( a.y - b.y ), (float)( a.z - b.z ) };
}

#endif

#endif

/**@}*/ // math_cpp
