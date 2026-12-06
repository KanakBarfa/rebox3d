// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "math_internal.h"
#include "utils.h"
#include "test_macros.h"

#include <float.h>
#include <stdio.h>

// 0.0023 degrees
#define ATAN_TOL 0.00004f

int MathTest( void )
{
	for ( float t = -10.0f; t < 10.0f; t += 0.01f )
	{
		float angle = R3_PI * t;
		r3CosSin cs = r3ComputeCosSin( angle );
		float c = cosf( angle );
		float s = sinf( angle );

		// The cosine and sine approximations are accurate to about 0.1 degrees (0.002 radians)
		// printf( "%g %g\n", r.c - c, r.s - s );
		ENSURE_SMALL( cs.cosine - c, 0.002f );
		ENSURE_SMALL( cs.sine - s, 0.002f );

		float xn = r3UnwindAngle( angle );
		float a = r3Atan2( s, c );
		ENSURE( r3IsValidFloat( a ) );

		float diff = r3AbsFloat( a - xn );

		// The two results can be off by 360 degrees (-pi and pi)
		if ( diff > R3_PI )
		{
			diff -= 2.0f * R3_PI;
		}

		// The approximate atan2 is quite accurate
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	for ( float y = -1.0f; y <= 1.0f; y += 0.01f )
	{
		for ( float x = -1.0f; x <= 1.0f; x += 0.01f )
		{
			float a1 = r3Atan2( y, x );
			float a2 = atan2f( y, x );
			float diff = r3AbsFloat( a1 - a2 );
			ENSURE( r3IsValidFloat( a1 ) );
			ENSURE_SMALL( diff, ATAN_TOL );
		}
	}

	{
		float a1 = r3Atan2( 1.0f, 0.0f );
		float a2 = atan2f( 1.0f, 0.0f );
		float diff = r3AbsFloat( a1 - a2 );
		ENSURE( r3IsValidFloat( a1 ) );
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	{
		float a1 = r3Atan2( -1.0f, 0.0f );
		float a2 = atan2f( -1.0f, 0.0f );
		float diff = r3AbsFloat( a1 - a2 );
		ENSURE( r3IsValidFloat( a1 ) );
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	{
		float a1 = r3Atan2( 0.0f, 1.0f );
		float a2 = atan2f( 0.0f, 1.0f );
		float diff = r3AbsFloat( a1 - a2 );
		ENSURE( r3IsValidFloat( a1 ) );
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	{
		float a1 = r3Atan2( 0.0f, -1.0f );
		float a2 = atan2f( 0.0f, -1.0f );
		float diff = r3AbsFloat( a1 - a2 );
		ENSURE( r3IsValidFloat( a1 ) );
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	{
		float a1 = r3Atan2( 0.0f, 0.0f );
		float a2 = atan2f( 0.0f, 0.0f );
		float diff = r3AbsFloat( a1 - a2 );
		ENSURE( r3IsValidFloat( a1 ) );
		ENSURE_SMALL( diff, ATAN_TOL );
	}

	r3Vec3 zero = { 0 };
	r3Vec3 one = { 1.0f, 1.0f, 1.0f };
	r3Vec3 two = { 2.0f, 2.0f, 2.0f };

	r3Vec3 v = r3Add( one, two );
	ENSURE( v.x == 3.0f && v.y == 3.0f );

	v = r3Sub( zero, two );
	ENSURE( v.x == -2.0f && v.y == -2.0f );

	v = r3Add( two, two );
	ENSURE( v.x != 5.0f && v.y != 5.0f );

	r3Vec3 axis = r3Normalize( (r3Vec3){ -0.75f, 0.5f, 1.0f } );
	r3Transform transform1 = { { -2.0f, 3.0f, 0.0f }, r3Quat_identity };
	r3Transform transform2 = { { 1.0f, 0.0f, 0.0f }, r3MakeQuatFromAxisAngle( axis, R3_PI ) };

	r3Transform transform = r3MulTransforms( transform2, transform1 );

	v = r3TransformPoint( transform2, r3TransformPoint( transform1, two ) );

	r3Vec3 u = r3TransformPoint( transform, two );

	ENSURE_SMALL( u.x - v.x, 10.0f * FLT_EPSILON );
	ENSURE_SMALL( u.y - v.y, 10.0f * FLT_EPSILON );

	v = r3TransformPoint( transform1, two );
	v = r3InvTransformPoint( transform1, v );

	ENSURE_SMALL( v.x - two.x, 8.0f * FLT_EPSILON );
	ENSURE_SMALL( v.y - two.y, 8.0f * FLT_EPSILON );

	r3Transform relTransform = r3InvMulTransforms( transform1, transform2 );
	v = r3InvTransformPoint( transform1, r3TransformPoint( transform2, two ) );
	u = r3TransformPoint( relTransform, two );
	ENSURE_SMALL( u.x - v.x, 10.0f * FLT_EPSILON );
	ENSURE_SMALL( u.y - v.y, 10.0f * FLT_EPSILON );

	{
		axis = (r3Vec3){ 0.0f, 0.0f, 1.0f };
		r3Quat q1 = r3MakeQuatFromAxisAngle( axis, -0.5f * R3_PI );
		r3Quat q2 = r3ComputeQuatBetweenUnitVectors( (r3Vec3){ 1.0f, 0.0f, 0.0f }, (r3Vec3){ 0.0f, -1.0f, 0.0f } );

		ENSURE_SMALL( q1.v.x - q2.v.x, FLT_EPSILON );
		ENSURE_SMALL( q1.v.y - q2.v.y, FLT_EPSILON );
		ENSURE_SMALL( q1.v.z - q2.v.z, FLT_EPSILON );
		ENSURE_SMALL( q1.s - q2.s, FLT_EPSILON );

		r3Quat q3 = r3NormalizeQuat( (r3Quat){ { 1.0f, -2.0f, 3.0f }, 4.0f } );
		r3Quat q4 = r3InvMulQuat( q3, q1 );
		r3Quat q5 = r3MulQuat( q3, q4 );
		ENSURE_SMALL( q1.v.x - q5.v.x, FLT_EPSILON );
		ENSURE_SMALL( q1.v.y - q5.v.y, FLT_EPSILON );
		ENSURE_SMALL( q1.v.z - q5.v.z, FLT_EPSILON );
		ENSURE_SMALL( q1.s - q5.s, FLT_EPSILON );

		r3Quat q6 = r3ComputeQuatBetweenUnitVectors( (r3Vec3){ 0.0f, 1.0f, 0.0f }, (r3Vec3){ 0.0f, -1.0f, 0.0f } );
		ENSURE_SMALL( q6.s, FLT_EPSILON );
		(void)q6;
	}

	v = r3Normalize( (r3Vec3){ 0.2f, -0.5f, 3.0f } );
	for ( float z = -1.0f; z <= 1.0f; z += 0.02f )
	{
		for ( float y = -1.0f; y <= 1.0f; y += 0.02f )
		{
			for ( float x = -1.0f; x <= 1.0f; x += 0.02f )
			{
				if ( x == 0.0f && y == 0.0f && z == 0.0f )
				{
					continue;
				}

				u = r3Normalize( (r3Vec3){ x, y, z } );

				r3Quat r = r3ComputeQuatBetweenUnitVectors( v, u );
				ENSURE( r3IsValidQuat( r ) );

				r3Vec3 w = r3RotateVector( r, v );

				ENSURE_SMALL( r3Dot( r.v, r3Cross( u, w ) ) - r3ScalarTripleProduct( r.v, u, w ), FLT_EPSILON );

				// The quaternion between vectors can have lots of round off error at large angles.
				ENSURE_SMALL( w.x - u.x, 0.001f );
				ENSURE_SMALL( w.y - u.y, 0.001f );
				ENSURE_SMALL( w.z - u.z, 0.001f );

				// Twist angle testing
				float twist = r.s < 0.0f ? r3Atan2( -r.v.z, -r.s ) : r3Atan2( r.v.z, r.s );
				twist *= 2.0f;
				ENSURE( -R3_PI <= twist && twist <= R3_PI );
			}
		}
	}

	{
		// More twist angle testing
		r3Quat q = { .v = { -0.0558656752f, -0.188799798f, 0.00689807534f }, .s = -0.980401039f };
		float twist = q.s < 0.0f ? r3Atan2( -q.v.z, -q.s ) : r3Atan2( q.v.z, q.s );
		twist *= 2.0f;
		ENSURE( -R3_PI <= twist && twist <= R3_PI );
	}

	{
		r3Matrix3 m = { { 3.0f, 1.0f, -1.0f }, { -1.0f, 3.0f, 1.0f }, { 1.0f, -1.0f, 3.0f } };
		r3Matrix3 invM = r3InvertMatrix( m );
		r3Matrix3 a = r3MulMM( m, invM );
		ENSURE_SMALL( a.cx.x - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( a.cx.y, FLT_EPSILON );
		ENSURE_SMALL( a.cx.z, FLT_EPSILON );
		ENSURE_SMALL( a.cy.x, FLT_EPSILON );
		ENSURE_SMALL( a.cy.y - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( a.cy.z, FLT_EPSILON );
		ENSURE_SMALL( a.cz.x, FLT_EPSILON );
		ENSURE_SMALL( a.cz.y, FLT_EPSILON );
		ENSURE_SMALL( a.cz.z - 1.0f, FLT_EPSILON );

		v = (r3Vec3){ 1.0f, -2.0f, 3.0f };
		u = r3MulMV( invM, r3MulMV( m, v ) );
		ENSURE_SMALL( v.x - u.x, FLT_EPSILON );
		ENSURE_SMALL( v.y - u.y, FLT_EPSILON );
		ENSURE_SMALL( v.z - u.z, FLT_EPSILON );

		r3Vec3 w = r3MulMV( invM, v );
		u = r3Solve3( m, v );
		ENSURE_SMALL( w.x - u.x, FLT_EPSILON );
		ENSURE_SMALL( w.y - u.y, FLT_EPSILON );
		ENSURE_SMALL( w.z - u.z, FLT_EPSILON );
	}

	{
		r3Matrix2 m = { { 3.0f, 1.0f }, { -1.0f, 3.0f } };
		r3Matrix2 invM = r3Invert2( m );
		r3Matrix2 a = r3MulMM2( m, invM );
		ENSURE_SMALL( a.cx.x - 1.0f, FLT_EPSILON );
		ENSURE_SMALL( a.cx.y, FLT_EPSILON );
		ENSURE_SMALL( a.cy.x, FLT_EPSILON );
		ENSURE_SMALL( a.cy.y - 1.0f, FLT_EPSILON );

		r3Vec2 v2 = { 1.0f, -2.0f };
		r3Vec2 u2 = r3MulMV2( invM, r3MulMV2( m, v2 ) );
		ENSURE_SMALL( v2.x - u2.x, FLT_EPSILON );
		ENSURE_SMALL( v2.y - u2.y, FLT_EPSILON );

		r3Vec2 w = r3MulMV2( invM, v2 );
		u2 = r3Solve2( m, v2 );
		ENSURE_SMALL( w.x - u2.x, FLT_EPSILON );
		ENSURE_SMALL( w.y - u2.y, FLT_EPSILON );

		w = r3MulMV2( m, u2 );
		ENSURE_SMALL( w.x - v2.x, 10.0f * FLT_EPSILON );
		ENSURE_SMALL( w.y - v2.y, 10.0f * FLT_EPSILON );
	}

	for (int i = 0; i < 100; ++i)
	{
		float a = RandomFloat();
		double b = a;
		float c = (float)b;
		ENSURE( c == a );
	}

	r3Quat q1 = r3Quat_identity;
	r3Quat q2 = r3MakeQuatFromAxisAngle(r3Vec3_axisZ, 0.5f * R3_PI );
	int n = 100;
	for ( int i = 0; i <= n; ++i )
	{
		float alpha = (float)i / (float)n;
		r3Quat q = r3NLerp( q1, q2, alpha );
		float angle = r3GetTwistAngle( q );
		ENSURE_SMALL( alpha * 0.5f * R3_PI - angle, 1.0f * R3_DEG_TO_RAD );
		//printf( "angle = [%g %g %g]\n", alpha, alpha * 0.5f * R3_PI, angle );
	}

	{
		r3Vec3 normal = { 0.504055440f, 0.621548057f, 0.599671543f };
		r3Vec3 perp = r3ArbitraryPerp( normal );
		ENSURE_SMALL( r3Dot( normal, perp ), 2.0f * FLT_EPSILON );
	}

	{
		// World position boundary helpers. The query agrees with the built type sizes.
		ENSURE( r3IsDoublePrecision() == ( sizeof( r3Pos ) > sizeof( r3Vec3 ) ) );

		// Deltas and offsets round trip exactly for representable inputs in both modes.
		r3Vec3 a = { 3.0f, -5.0f, 2.0f };
		r3Vec3 b = { 1.0f, 4.0f, -6.0f };
		r3Pos pa = r3ToPos( a );
		r3Pos pb = r3ToPos( b );

		r3Vec3 d = r3SubPos( pa, pb );
		r3Vec3 sub = r3Sub( a, b );
		ENSURE( d.x == sub.x && d.y == sub.y && d.z == sub.z );

		r3Vec3 back = r3SubPos( r3OffsetPos( pb, sub ), pa );
		ENSURE( back.x == 0.0f && back.y == 0.0f && back.z == 0.0f );

		r3Vec3 r = r3ToVec3( pa );
		ENSURE( r.x == a.x && r.y == a.y && r.z == a.z );

		ENSURE( r3IsValidPosition( pa ) );

		// World transform relative ops match the pure float transform ops. Float mode is
		// bit identical, double mode keeps the relative result in float.
		r3Vec3 axis = r3Normalize( (r3Vec3){ 0.3f, -0.7f, 0.5f } );
		r3Transform tA = { a, r3MakeQuatFromAxisAngle( axis, 0.4f ) };
		r3Transform tB = { b, r3MakeQuatFromAxisAngle( axis, -1.1f ) };
		r3WorldTransform wA = r3MakeWorldTransform( tA );
		r3WorldTransform wB = r3MakeWorldTransform( tB );
		ENSURE( r3IsValidWorldTransform( wA ) );

		r3Transform relRef = r3InvMulTransforms( tA, tB );
		r3Transform rel = r3InvMulWorldTransforms( wA, wB );
		ENSURE_SMALL( rel.p.x - relRef.p.x, 1.0e-5f );
		ENSURE_SMALL( rel.p.y - relRef.p.y, 1.0e-5f );
		ENSURE_SMALL( rel.p.z - relRef.p.z, 1.0e-5f );
		ENSURE_SMALL( rel.q.s - relRef.q.s, 1.0e-5f );

		// Local point to world and back.
		r3Vec3 local = { 0.5f, -0.25f, 1.5f };
		r3Vec3 back2 = r3InvTransformWorldPoint( wA, r3TransformWorldPoint( wA, local ) );
		ENSURE_SMALL( back2.x - local.x, 1.0e-5f );
		ENSURE_SMALL( back2.y - local.y, 1.0e-5f );
		ENSURE_SMALL( back2.z - local.z, 1.0e-5f );

		// Compose with a local transform, then strip it back off.
		r3Transform relAB = r3InvMulWorldTransforms( wA, r3MulWorldTransforms( wA, tB ) );
		ENSURE_SMALL( relAB.p.x - tB.p.x, 1.0e-5f );
		ENSURE_SMALL( relAB.p.y - tB.p.y, 1.0e-5f );
		ENSURE_SMALL( relAB.p.z - tB.p.z, 1.0e-5f );
	}

#if defined( RBOX3D_DOUBLE_PRECISION )
	{
		// Far from the origin the double layer keeps the relative result accurate where pure
		// float would quantize. Two poses one meter apart at x = 1e8.
		r3Pos base = { 1.0e8, 0.0, 0.0 };
		r3WorldTransform wA = { base, r3Quat_identity };
		r3WorldTransform wB = { r3OffsetPos( base, (r3Vec3){ 1.0f, 0.0f, 0.0f } ), r3Quat_identity };
		r3Transform rel = r3InvMulWorldTransforms( wA, wB );
		ENSURE( rel.p.x == 1.0f && rel.p.y == 0.0f && rel.p.z == 0.0f );
	}
#endif

	return 0;
}
