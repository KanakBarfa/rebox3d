// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"
#include "contact_solver.h"
#include "platform.h"
#include "simd.h"
#include "simd_wide.h"

// Wide vec2
typedef struct R3_WIDE( r3Vec2 )
{
	r3FloatW x, y;
} r3Vec2W;

// Wide quaternion
typedef struct R3_WIDE( r3Quat )
{
	r3Vec3W V;
	r3FloatW S;
} r3QuatW;

// Wide symmetric matrix2
typedef struct R3_WIDE( r3SymMatrix2 )
{
	r3FloatW cxx, cxy, cyy;
} r3SymMatrix2W;

// Wide symmetric matrix3
typedef struct R3_WIDE( r3SymMatrix3 )
{
	r3FloatW cxx, cxy, cxz, cyy, cyz, czz;
} r3SymMatrix3W;

typedef struct R3_WIDE( r3Matrix3 )
{
	r3Vec3W cx, cy, cz;
} r3Matrix3W;

// a + b
static inline r3Vec2W r3AddV2W( r3Vec2W a, r3Vec2W b )
{
	return (r3Vec2W){
		r3AddW( a.x, b.x ),
		r3AddW( a.y, b.y ),
	};
}

// m * a
static inline r3Vec2W r3MulMV2W( r3SymMatrix2W m, r3Vec2W a )
{
	r3Vec2W b = {
		r3AddW( r3MulW( m.cxx, a.x ), r3MulW( m.cxy, a.y ) ),
		r3AddW( r3MulW( m.cxy, a.x ), r3MulW( m.cyy, a.y ) ),
	};

	return b;
}

// m * a
static inline r3Vec3W r3MulMVW( r3SymMatrix3W m, r3Vec3W a )
{
	r3Vec3W b = {
		r3AddW( r3MulW( m.cxx, a.X ), r3AddW( r3MulW( m.cxy, a.Y ), r3MulW( m.cxz, a.Z ) ) ),
		r3AddW( r3MulW( m.cxy, a.X ), r3AddW( r3MulW( m.cyy, a.Y ), r3MulW( m.cyz, a.Z ) ) ),
		r3AddW( r3MulW( m.cxz, a.X ), r3AddW( r3MulW( m.cyz, a.Y ), r3MulW( m.czz, a.Z ) ) ),
	};

	return b;
}

// a - m * b
static inline r3Vec3W r3MulSubMVW( r3Vec3W a, r3SymMatrix3W m, r3Vec3W b )
{
	r3Vec3W c = {
		r3AddW( r3MulW( m.cxx, b.X ), r3AddW( r3MulW( m.cxy, b.Y ), r3MulW( m.cxz, b.Z ) ) ),
		r3AddW( r3MulW( m.cxy, b.X ), r3AddW( r3MulW( m.cyy, b.Y ), r3MulW( m.cyz, b.Z ) ) ),
		r3AddW( r3MulW( m.cxz, b.X ), r3AddW( r3MulW( m.cyz, b.Y ), r3MulW( m.czz, b.Z ) ) ),
	};

	return (r3Vec3W){ r3SubW( a.X, c.X ), r3SubW( a.Y, c.Y ), r3SubW( a.Z, c.Z ) };
}

// a + m * b
static inline r3Vec3W r3MulAddMVW( r3Vec3W a, r3SymMatrix3W m, r3Vec3W b )
{
	r3Vec3W c = {
		r3AddW( r3MulW( m.cxx, b.X ), r3AddW( r3MulW( m.cxy, b.Y ), r3MulW( m.cxz, b.Z ) ) ),
		r3AddW( r3MulW( m.cxy, b.X ), r3AddW( r3MulW( m.cyy, b.Y ), r3MulW( m.cyz, b.Z ) ) ),
		r3AddW( r3MulW( m.cxz, b.X ), r3AddW( r3MulW( m.cyz, b.Y ), r3MulW( m.czz, b.Z ) ) ),
	};

	return (r3Vec3W){ r3AddW( a.X, c.X ), r3AddW( a.Y, c.Y ), r3AddW( a.Z, c.Z ) };
}

static inline r3Vec3W r3MulM3VW( r3Matrix3W m, r3Vec3W a )
{
	r3Vec3W b = {
		r3AddW( r3MulW( m.cx.X, a.X ), r3AddW( r3MulW( m.cy.X, a.Y ), r3MulW( m.cz.X, a.Z ) ) ),
		r3AddW( r3MulW( m.cx.Y, a.X ), r3AddW( r3MulW( m.cy.Y, a.Y ), r3MulW( m.cz.Y, a.Z ) ) ),
		r3AddW( r3MulW( m.cx.Z, a.X ), r3AddW( r3MulW( m.cy.Z, a.Y ), r3MulW( m.cz.Z, a.Z ) ) ),
	};

	return b;
}

static inline r3Vec3W r3InvRotateVectorW( r3QuatW q, r3Vec3W a )
{
	r3Vec3W t = r3CrossW( q.V, a );
	t = (r3Vec3W){ r3AddW( t.X, t.X ), r3AddW( t.Y, t.Y ), r3AddW( t.Z, t.Z ) };
	r3Vec3W u = r3CrossW( q.V, t );
	return (r3Vec3W){
		r3AddW( r3SubW( a.X, r3MulW( q.S, t.X ) ), u.X ),
		r3AddW( r3SubW( a.Y, r3MulW( q.S, t.Y ) ), u.Y ),
		r3AddW( r3SubW( a.Z, r3MulW( q.S, t.Z ) ), u.Z ),
	};
}

// Soft contact constraints with sub-stepping support
// Uses fixed anchors for Jacobians for better behavior on rolling shapes (circles & capsules)
// http://mmacklin.com/smallsteps.pdf
// https://box2d.org/files/ErinCatto_SoftConstraints_GDC2011.pdf

typedef struct R3_WIDE( r3ContactConstraintPoint )
{
	r3Vec3W anchorAs, anchorBs;
	r3FloatW baseSeparations;
	r3FloatW normalImpulses;
	r3FloatW totalNormalImpulses;
	r3FloatW normalMasses;
	r3FloatW leverArms;
	r3FloatW relativeVelocities;
	r3FloatW restitutionImpulses;
} r3ContactConstraintPointWide;

typedef struct R3_WIDE( r3ContactManifold )
{
	_Alignas( R3_WIDE_ALIGNMENT ) r3Vec3W normal;

	r3Vec3W tangent1;
	r3Vec3W tangent2;

	// Friction centers
	r3Vec3W centerA, centerB;
	r3FloatW twistMass;
	r3FloatW twistImpulse;
	r3SymMatrix2W tangentMass;
	r3Vec2W frictionImpulse;
	r3Vec3W rollingImpulse;
	r3FloatW rollingMask;
	r3FloatW tangentVelocity1;
	r3FloatW tangentVelocity2;

	int pointCount;

	r3ContactConstraintPointWide points[R3_MAX_MANIFOLD_POINTS];
} r3ContactManifoldWide;

// Solves one contact per lane
typedef struct R3_WIDE( r3ContactConstraint )
{
	// These are base 1
	_Alignas( R3_WIDE_ALIGNMENT ) int indexA[R3_SIMD_WIDTH];
	int indexB[R3_SIMD_WIDTH];

	r3Contact* contacts[R3_SIMD_WIDTH];

	r3FloatW invMassA, invMassB;
	r3SymMatrix3W invIA, invIB;
	r3SymMatrix3W rollingMass;
	r3FloatW friction;
	r3FloatW rollingResistance;
	r3FloatW restitution;

	int manifoldCount;
} r3ContactConstraintWide;

typedef struct R3_WIDE( r3ConvexConstraint )
{
	r3ContactConstraintWide base;
	r3ContactManifoldWide manifold;
} r3ConvexConstraintWide;

_Static_assert( offsetof( r3ConvexConstraintWide, manifold ) == sizeof( r3ContactConstraintWide ), "wide constraint layout" );
_Static_assert( sizeof( r3ContactConstraintWide ) % R3_WIDE_ALIGNMENT == 0, "wide constraint layout" );
_Static_assert( sizeof( r3ContactManifoldWide ) % R3_WIDE_ALIGNMENT == 0, "wide constraint layout" );

int R3_WIDE( r3GetWideContactConstraintByteCount )( void )
{
	return sizeof( r3ConvexConstraintWide );
}

int R3_WIDE( r3GetWideMeshConstraintByteCount )( void )
{
	return sizeof( r3ContactConstraintWide );
}

int R3_WIDE( r3GetWideMeshManifoldByteCount )( void )
{
	return sizeof( r3ContactManifoldWide );
}

// wide version of r3BodyState
typedef struct R3_WIDE( r3BodyState )
{
	r3Vec3W v;
	r3Vec3W w;
	r3Vec3W dp;
	r3QuatW dq;
} r3BodyStateW;

#if defined( R3_SIMD_NONE )

R3_FORCE_INLINE r3BodyStateW r3GatherBodies( const r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices )
{
	r3BodyState identity = r3_identityBodyState;

	r3BodyState s1 = indices[0] == 0 ? identity : states[indices[0] - 1];
	r3BodyState s2 = indices[1] == 0 ? identity : states[indices[1] - 1];
	r3BodyState s3 = indices[2] == 0 ? identity : states[indices[2] - 1];
	r3BodyState s4 = indices[3] == 0 ? identity : states[indices[3] - 1];

	r3BodyStateW simdBody;
	simdBody.v.X = (r3FloatW){ s1.linearVelocity.x, s2.linearVelocity.x, s3.linearVelocity.x, s4.linearVelocity.x };
	simdBody.v.Y = (r3FloatW){ s1.linearVelocity.y, s2.linearVelocity.y, s3.linearVelocity.y, s4.linearVelocity.y };
	simdBody.v.Z = (r3FloatW){ s1.linearVelocity.z, s2.linearVelocity.z, s3.linearVelocity.z, s4.linearVelocity.z };
	simdBody.w.X = (r3FloatW){ s1.angularVelocity.x, s2.angularVelocity.x, s3.angularVelocity.x, s4.angularVelocity.x };
	simdBody.w.Y = (r3FloatW){ s1.angularVelocity.y, s2.angularVelocity.y, s3.angularVelocity.y, s4.angularVelocity.y };
	simdBody.w.Z = (r3FloatW){ s1.angularVelocity.z, s2.angularVelocity.z, s3.angularVelocity.z, s4.angularVelocity.z };
	simdBody.dp.X = (r3FloatW){ s1.deltaPosition.x, s2.deltaPosition.x, s3.deltaPosition.x, s4.deltaPosition.x };
	simdBody.dp.Y = (r3FloatW){ s1.deltaPosition.y, s2.deltaPosition.y, s3.deltaPosition.y, s4.deltaPosition.y };
	simdBody.dp.Z = (r3FloatW){ s1.deltaPosition.z, s2.deltaPosition.z, s3.deltaPosition.z, s4.deltaPosition.z };
	simdBody.dq.V.X = (r3FloatW){ s1.deltaRotation.v.x, s2.deltaRotation.v.x, s3.deltaRotation.v.x, s4.deltaRotation.v.x };
	simdBody.dq.V.Y = (r3FloatW){ s1.deltaRotation.v.y, s2.deltaRotation.v.y, s3.deltaRotation.v.y, s4.deltaRotation.v.y };
	simdBody.dq.V.Z = (r3FloatW){ s1.deltaRotation.v.z, s2.deltaRotation.v.z, s3.deltaRotation.v.z, s4.deltaRotation.v.z };
	simdBody.dq.S = (r3FloatW){ s1.deltaRotation.s, s2.deltaRotation.s, s3.deltaRotation.s, s4.deltaRotation.s };

	return simdBody;
}

// This writes only the velocities back to the solver bodies
R3_FORCE_INLINE void r3ScatterBodies( r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices,
									  const r3BodyStateW* R3_RESTRICT simdBody )
{
	int index1 = indices[0] - 1;
	if ( index1 != -1 && ( states[index1].flags & r3_dynamicFlag ) != 0 )
	{
		r3BodyState* state = states + index1;
		state->linearVelocity.x = simdBody->v.X.x;
		state->linearVelocity.y = simdBody->v.Y.x;
		state->linearVelocity.z = simdBody->v.Z.x;
		state->angularVelocity.x = simdBody->w.X.x;
		state->angularVelocity.y = simdBody->w.Y.x;
		state->angularVelocity.z = simdBody->w.Z.x;
	}

	int index2 = indices[1] - 1;
	if ( index2 != -1 && ( states[index2].flags & r3_dynamicFlag ) != 0 )
	{
		r3BodyState* state = states + index2;
		state->linearVelocity.x = simdBody->v.X.y;
		state->linearVelocity.y = simdBody->v.Y.y;
		state->linearVelocity.z = simdBody->v.Z.y;
		state->angularVelocity.x = simdBody->w.X.y;
		state->angularVelocity.y = simdBody->w.Y.y;
		state->angularVelocity.z = simdBody->w.Z.y;
	}

	int index3 = indices[2] - 1;
	if ( index3 != -1 && ( states[index3].flags & r3_dynamicFlag ) != 0 )
	{
		r3BodyState* state = states + index3;
		state->linearVelocity.x = simdBody->v.X.z;
		state->linearVelocity.y = simdBody->v.Y.z;
		state->linearVelocity.z = simdBody->v.Z.z;
		state->angularVelocity.x = simdBody->w.X.z;
		state->angularVelocity.y = simdBody->w.Y.z;
		state->angularVelocity.z = simdBody->w.Z.z;
	}

	int index4 = indices[3] - 1;
	if ( index4 != -1 && ( states[index4].flags & r3_dynamicFlag ) != 0 )
	{
		r3BodyState* state = states + index4;
		state->linearVelocity.x = simdBody->v.X.w;
		state->linearVelocity.y = simdBody->v.Y.w;
		state->linearVelocity.z = simdBody->v.Z.w;
		state->angularVelocity.x = simdBody->w.X.w;
		state->angularVelocity.y = simdBody->w.Y.w;
		state->angularVelocity.z = simdBody->w.Z.w;
	}
}

#else

_Static_assert( sizeof( r3BodyState ) == 64, "body state layout" );
_Static_assert( offsetof( r3BodyState, linearVelocity ) == 0 && offsetof( r3BodyState, angularVelocity ) == 16 &&
					offsetof( r3BodyState, deltaPosition ) == 32 && offsetof( r3BodyState, deltaRotation ) == 48,
				"body state layout" );

#if R3_SIMD_WIDTH == 8

R3_FORCE_INLINE r3BodyStateW r3GatherBodies( const r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices )
{
	const float* identity = (const float*)&r3_identityBodyState;

	// Indices are 0 for null
	const float* p1 = indices[0] == 0 ? identity : (const float*)( states + indices[0] - 1 );
	const float* p2 = indices[1] == 0 ? identity : (const float*)( states + indices[1] - 1 );
	const float* p3 = indices[2] == 0 ? identity : (const float*)( states + indices[2] - 1 );
	const float* p4 = indices[3] == 0 ? identity : (const float*)( states + indices[3] - 1 );
	const float* p5 = indices[4] == 0 ? identity : (const float*)( states + indices[4] - 1 );
	const float* p6 = indices[5] == 0 ? identity : (const float*)( states + indices[5] - 1 );
	const float* p7 = indices[6] == 0 ? identity : (const float*)( states + indices[6] - 1 );
	const float* p8 = indices[7] == 0 ? identity : (const float*)( states + indices[7] - 1 );

	r3BodyStateW s;
	r3FloatW pad;

	r3TransposeW( r3LoadW( p1 ), r3LoadW( p2 ), r3LoadW( p3 ), r3LoadW( p4 ), r3LoadW( p5 ), r3LoadW( p6 ), r3LoadW( p7 ),
				  r3LoadW( p8 ), &s.v.X, &s.v.Y, &s.v.Z, &pad, &s.w.X, &s.w.Y, &s.w.Z, &pad );
	r3TransposeW( r3LoadW( p1 + 8 ), r3LoadW( p2 + 8 ), r3LoadW( p3 + 8 ), r3LoadW( p4 + 8 ), r3LoadW( p5 + 8 ),
				  r3LoadW( p6 + 8 ), r3LoadW( p7 + 8 ), r3LoadW( p8 + 8 ), &s.dp.X, &s.dp.Y, &s.dp.Z, &pad, &s.dq.V.X, &s.dq.V.Y,
				  &s.dq.V.Z, &s.dq.S );

	return s;
}

R3_FORCE_INLINE void r3StoreBodyVelocity( r3BodyState* R3_RESTRICT states, int index, r3FloatW vw )
{
	// Indices are 0 for null
	if ( index == 0 )
	{
		return;
	}

	r3BodyState* state = states + index - 1;
	uint32_t flags = state->flags;
	if ( ( flags & r3_dynamicFlag ) == 0 )
	{
		return;
	}

	r3StoreW( (float*)state, vw );
}

// This writes only the velocities back to the solver bodies
R3_FORCE_INLINE void r3ScatterBodies( r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices,
									  const r3BodyStateW* R3_RESTRICT simdBody )
{
	// I don't use any dummy body in the body array because this will lead to multithreaded sharing and the
	// associated cache flushing.
	r3FloatW zero = r3ZeroW();
	r3FloatW vw1, vw2, vw3, vw4, vw5, vw6, vw7, vw8;
	r3TransposeW( simdBody->v.X, simdBody->v.Y, simdBody->v.Z, zero, simdBody->w.X, simdBody->w.Y, simdBody->w.Z, zero, &vw1,
				  &vw2, &vw3, &vw4, &vw5, &vw6, &vw7, &vw8 );

	r3StoreBodyVelocity( states, indices[0], vw1 );
	r3StoreBodyVelocity( states, indices[1], vw2 );
	r3StoreBodyVelocity( states, indices[2], vw3 );
	r3StoreBodyVelocity( states, indices[3], vw4 );
	r3StoreBodyVelocity( states, indices[4], vw5 );
	r3StoreBodyVelocity( states, indices[5], vw6 );
	r3StoreBodyVelocity( states, indices[6], vw7 );
	r3StoreBodyVelocity( states, indices[7], vw8 );
}

#else

R3_FORCE_INLINE r3BodyStateW r3GatherBodies( const r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices )
{
	const float* identity = (const float*)&r3_identityBodyState;

	// Indices are 0 for null
	const float* p1 = indices[0] == 0 ? identity : (const float*)( states + indices[0] - 1 );
	const float* p2 = indices[1] == 0 ? identity : (const float*)( states + indices[1] - 1 );
	const float* p3 = indices[2] == 0 ? identity : (const float*)( states + indices[2] - 1 );
	const float* p4 = indices[3] == 0 ? identity : (const float*)( states + indices[3] - 1 );

	r3BodyStateW s;
	r3FloatW pad;
	r3TransposeW( r3LoadW( p1 ), r3LoadW( p2 ), r3LoadW( p3 ), r3LoadW( p4 ), &s.v.X, &s.v.Y, &s.v.Z, &pad );
	r3TransposeW( r3LoadW( p1 + 4 ), r3LoadW( p2 + 4 ), r3LoadW( p3 + 4 ), r3LoadW( p4 + 4 ), &s.w.X, &s.w.Y, &s.w.Z, &pad );
	r3TransposeW( r3LoadW( p1 + 8 ), r3LoadW( p2 + 8 ), r3LoadW( p3 + 8 ), r3LoadW( p4 + 8 ), &s.dp.X, &s.dp.Y, &s.dp.Z, &pad );
	r3TransposeW( r3LoadW( p1 + 12 ), r3LoadW( p2 + 12 ), r3LoadW( p3 + 12 ), r3LoadW( p4 + 12 ), &s.dq.V.X, &s.dq.V.Y, &s.dq.V.Z,
				  &s.dq.S );
	return s;
}

R3_FORCE_INLINE void r3StoreBodyVelocity( r3BodyState* R3_RESTRICT states, int index, r3FloatW v, r3FloatW w )
{
	// Indices are 0 for null
	if ( index == 0 )
	{
		return;
	}

	r3BodyState* state = states + index - 1;
	uint32_t flags = state->flags;
	if ( ( flags & r3_dynamicFlag ) == 0 )
	{
		return;
	}

	r3StoreW( (float*)state, v );
	r3StoreW( (float*)state + 4, w );
}

// This writes only the velocities back to the solver bodies
R3_FORCE_INLINE void r3ScatterBodies( r3BodyState* R3_RESTRICT states, const int* R3_RESTRICT indices,
									  const r3BodyStateW* R3_RESTRICT simdBody )
{
	// I don't use any dummy body in the body array because this will lead to multithreaded sharing and the
	// associated cache flushing.
	r3FloatW zero = r3ZeroW();
	r3FloatW v1, v2, v3, v4;
	r3TransposeW( simdBody->v.X, simdBody->v.Y, simdBody->v.Z, zero, &v1, &v2, &v3, &v4 );
	r3FloatW w1, w2, w3, w4;
	r3TransposeW( simdBody->w.X, simdBody->w.Y, simdBody->w.Z, zero, &w1, &w2, &w3, &w4 );

	r3StoreBodyVelocity( states, indices[0], v1, w1 );
	r3StoreBodyVelocity( states, indices[1], v2, w2 );
	r3StoreBodyVelocity( states, indices[2], v3, w3 );
	r3StoreBodyVelocity( states, indices[3], v4, w4 );
}

#endif

#endif

_Static_assert( offsetof( r3ManifoldPoint, anchorA ) == 0, "manifold point layout" );
_Static_assert( offsetof( r3ManifoldPoint, anchorB ) == 12, "manifold point layout" );
_Static_assert( offsetof( r3ManifoldPoint, separation ) == 24, "manifold point layout" );
_Static_assert( offsetof( r3ManifoldPoint, normalImpulse ) == 28, "manifold point layout" );
_Static_assert( offsetof( r3Manifold, twistImpulse ) == offsetof( r3Manifold, normal ) + 12, "manifold layout" );
_Static_assert( offsetof( r3Manifold, frictionImpulse ) == offsetof( r3Manifold, normal ) + 16, "manifold layout" );
_Static_assert( offsetof( r3Manifold, rollingImpulse ) == offsetof( r3Manifold, normal ) + 28, "manifold layout" );
_Static_assert( offsetof( r3Manifold, pointCount ) == offsetof( r3Manifold, normal ) + 40, "manifold layout" );
_Static_assert( offsetof( r3Matrix3, cy ) == 12 && offsetof( r3Matrix3, cz ) == 24 && sizeof( r3Matrix3 ) == 36,
				"matrix layout" );

static const r3Contact r3_zeroContact = { 0 };
static const r3Manifold r3_zeroManifold = { 0 };
static const r3BodySim r3_zeroBodySim = { 0 };

#if R3_SIMD_WIDTH == 8
#define R3_GATHER_LANES( wide, lanes, field )                                                                                    \
	wide = r3SetW( lanes[0]->field, lanes[1]->field, lanes[2]->field, lanes[3]->field, lanes[4]->field, lanes[5]->field,         \
				   lanes[6]->field, lanes[7]->field )
#else
#define R3_GATHER_LANES( wide, lanes, field ) wide = r3SetW( lanes[0]->field, lanes[1]->field, lanes[2]->field, lanes[3]->field )
#endif

static inline r3SymMatrix3W r3GatherInvInertiaW( const r3BodySim* simLanes[R3_SIMD_WIDTH] )
{
	const float* i0 = &simLanes[0]->invInertiaWorld.cx.x;
	const float* i1 = &simLanes[1]->invInertiaWorld.cx.x;
	const float* i2 = &simLanes[2]->invInertiaWorld.cx.x;
	const float* i3 = &simLanes[3]->invInertiaWorld.cx.x;
#if R3_SIMD_WIDTH == 8
	const float* i4 = &simLanes[4]->invInertiaWorld.cx.x;
	const float* i5 = &simLanes[5]->invInertiaWorld.cx.x;
	const float* i6 = &simLanes[6]->invInertiaWorld.cx.x;
	const float* i7 = &simLanes[7]->invInertiaWorld.cx.x;
#endif

	r3SymMatrix3W m;
	r3FloatW unused;
#if R3_SIMD_WIDTH == 8
	r3TransposeW( r3LoadW( i0 ), r3LoadW( i1 ), r3LoadW( i2 ), r3LoadW( i3 ), r3LoadW( i4 ), r3LoadW( i5 ), r3LoadW( i6 ),
				  r3LoadW( i7 ), &m.cxx, &m.cxy, &m.cxz, &unused, &m.cyy, &m.cyz, &unused, &unused );
	m.czz = r3SetW( i0[8], i1[8], i2[8], i3[8], i4[8], i5[8], i6[8], i7[8] );
#else
	r3TransposeW( r3LoadW( i0 ), r3LoadW( i1 ), r3LoadW( i2 ), r3LoadW( i3 ), &m.cxx, &m.cxy, &m.cxz, &unused );
	r3TransposeW( r3LoadW( i0 + 4 ), r3LoadW( i1 + 4 ), r3LoadW( i2 + 4 ), r3LoadW( i3 + 4 ), &m.cyy, &m.cyz, &unused, &unused );
	m.czz = r3SetW( i0[8], i1[8], i2[8], i3[8] );
#endif
	return m;
}

static inline r3SymMatrix3W r3AddSymW( r3SymMatrix3W a, r3SymMatrix3W b )
{
	return (r3SymMatrix3W){
		r3AddW( a.cxx, b.cxx ), r3AddW( a.cxy, b.cxy ), r3AddW( a.cxz, b.cxz ),
		r3AddW( a.cyy, b.cyy ), r3AddW( a.cyz, b.cyz ), r3AddW( a.czz, b.czz ),
	};
}

static inline r3SymMatrix3W r3InvertSymW( r3SymMatrix3W m )
{
	r3FloatW cxx = r3SubW( r3MulW( m.cyy, m.czz ), r3MulW( m.cyz, m.cyz ) );
	r3FloatW cxy = r3SubW( r3MulW( m.cxz, m.cyz ), r3MulW( m.cxy, m.czz ) );
	r3FloatW cxz = r3SubW( r3MulW( m.cxy, m.cyz ), r3MulW( m.cxz, m.cyy ) );
	r3FloatW cyy = r3SubW( r3MulW( m.cxx, m.czz ), r3MulW( m.cxz, m.cxz ) );
	r3FloatW cyz = r3SubW( r3MulW( m.cxy, m.cxz ), r3MulW( m.cxx, m.cyz ) );
	r3FloatW czz = r3SubW( r3MulW( m.cxx, m.cyy ), r3MulW( m.cxy, m.cxy ) );

	r3FloatW det = r3AddW( r3MulW( m.cxx, cxx ), r3AddW( r3MulW( m.cxy, cxy ), r3MulW( m.cxz, cxz ) ) );
	r3FloatW valid = r3GreaterThanW( r3AbsW( det ), r3SplatW( 1000.0f * FLT_MIN ) );
	r3FloatW invDet = r3BlendW( r3ZeroW(), r3DivW( r3SplatW( 1.0f ), det ), valid );

	return (r3SymMatrix3W){
		r3MulW( invDet, cxx ), r3MulW( invDet, cxy ), r3MulW( invDet, cxz ),
		r3MulW( invDet, cyy ), r3MulW( invDet, cyz ), r3MulW( invDet, czz ),
	};
}

static inline r3Vec3W r3PerpW( r3Vec3W a )
{
	r3FloatW zero = r3ZeroW();
	r3FloatW half = r3SplatW( 0.5f );
	r3FloatW mask = r3OrW( r3LessThanW( a.X, r3NegW( half ) ), r3GreaterThanW( a.X, half ) );

	r3Vec3W p;
	p.X = r3BlendW( zero, a.Y, mask );
	p.Y = r3BlendW( a.Z, r3NegW( a.X ), mask );
	p.Z = r3BlendW( r3NegW( a.Y ), zero, mask );

	r3FloatW lengthSquared = r3DotW( p, p );
	r3FloatW valid = r3GreaterThanW( lengthSquared, r3SplatW( 1000.0f * FLT_MIN ) );
	r3FloatW s = r3BlendW( zero, r3DivW( r3SplatW( 1.0f ), r3SqrtW( lengthSquared ) ), valid );
	return r3MulSVW( s, p );
}
static inline r3FloatW r3IntsToFloatW( const int* v )
{
#if R3_SIMD_WIDTH == 8
	return r3SetW( (float)v[0], (float)v[1], (float)v[2], (float)v[3], (float)v[4], (float)v[5], (float)v[6], (float)v[7] );
#else
	return r3SetW( (float)v[0], (float)v[1], (float)v[2], (float)v[3] );
#endif
}

// Get the contiguous manifold array that trails the constraint.
static inline r3ContactManifoldWide* r3GetManifoldsW( r3ContactConstraintWide* c )
{
	return (r3ContactManifoldWide*)( c + 1 );
}

// fixedManifoldCount is 1 to indicate a convex contact with one manifold.
R3_FORCE_INLINE r3ContactConstraintWide* r3GetConstraintW( void* base, const int* manifoldStarts, int index,
														   int fixedManifoldCount )
{
	if ( fixedManifoldCount > 0 )
	{
		size_t stride = sizeof( r3ContactConstraintWide ) + fixedManifoldCount * sizeof( r3ContactManifoldWide );
		return (r3ContactConstraintWide*)( (uint8_t*)base + index * stride );
	}

	size_t offset = index * sizeof( r3ContactConstraintWide ) +
					( manifoldStarts[index] - manifoldStarts[0] ) * sizeof( r3ContactManifoldWide );
	return (r3ContactConstraintWide*)( (uint8_t*)base + offset );
}

R3_FORCE_INLINE r3ContactConstraintWide* r3NextConstraintW( r3ContactConstraintWide* c, int manifoldCount )
{
	return (r3ContactConstraintWide*)( (uint8_t*)c + sizeof( r3ContactConstraintWide ) +
									   manifoldCount * sizeof( r3ContactManifoldWide ) );
}

// Contact constraint data is stored in a heterogious stream. Constraints followed by an array of constraint manifolds.
// [c1 m11 m12 c2 m21 c3 m31 m32 m33 ... ]
R3_FORCE_INLINE bool r3PrepareConstraintW( r3ContactConstraintWide* c, r3Contact* const* contacts, int manifoldCount,
										   r3StepContext* context, r3FloatW warmStartScale )
{
	r3BodySim* sims = context->sims;
	r3BodyState* states = context->states;
#if R3_ENABLE_VALIDATION
	r3Body* bodies = context->world->bodies.data;
#endif

	r3FloatW zeroW = r3ZeroW();
	r3FloatW oneW = r3SplatW( 1.0f );
	r3FloatW twoW = r3SplatW( 2.0f );
	r3FloatW invTau = r3SplatW( 1.0f / R3_SPECULATIVE_DISTANCE );
	r3FloatW minFrictionWeight = r3SplatW( R3_MIN_FRICTION_WEIGHT );
	r3FloatW minDet = r3SplatW( 1000.0f * FLT_MIN );

	const r3Contact* contactLanes[R3_SIMD_WIDTH];
	const r3BodySim* simLanesA[R3_SIMD_WIDTH];
	const r3BodySim* simLanesB[R3_SIMD_WIDTH];
	int manifoldCounts[R3_SIMD_WIDTH];
	int hitEventLanes = 0;
	int maxManifoldCount = 0;

	for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
	{
		r3Contact* contact = contacts[lane];
		if ( contact != NULL &&
			 !r3UsesClassicalContact( contact, context->world->relativityMode,
									  context->world->relativityFallbackPolicy ) )
		{
			contact = NULL;
		}
		c->contacts[lane] = contact;

		if ( contact != NULL )
		{
			int indexA = r3DecodeAwakeIndex( contact->encodedBodySimA );
			int indexB = r3DecodeAwakeIndex( contact->encodedBodySimB );

#if R3_ENABLE_VALIDATION
			r3Body* bodyA = bodies + contact->edges[0].bodyId;
			r3Body* bodyB = bodies + contact->edges[1].bodyId;
			R3_ASSERT( contact->encodedBodySimA == r3EncodeBodySimIndex( bodyA ) );
			R3_ASSERT( contact->encodedBodySimB == r3EncodeBodySimIndex( bodyB ) );
#endif

			c->indexA[lane] = indexA + 1;
			c->indexB[lane] = indexB + 1;
			manifoldCounts[lane] = contact->manifoldCount;

			contactLanes[lane] = contact;
			simLanesA[lane] = indexA == R3_NULL_INDEX ? &r3_zeroBodySim : sims + indexA;
			simLanesB[lane] = indexB == R3_NULL_INDEX ? &r3_zeroBodySim : sims + indexB;
			hitEventLanes |= ( contact->flags & r3_simEnableHitEvent ) != 0 ? 1 << lane : 0;
			maxManifoldCount = r3MaxInt( maxManifoldCount, contact->manifoldCount );
		}
		else
		{
			c->indexA[lane] = 0;
			c->indexB[lane] = 0;
			manifoldCounts[lane] = 0;

			contactLanes[lane] = &r3_zeroContact;
			simLanesA[lane] = &r3_zeroBodySim;
			simLanesB[lane] = &r3_zeroBodySim;
		}
	}

	R3_VALIDATE( maxManifoldCount <= manifoldCount );
	R3_UNUSED( maxManifoldCount );
	c->manifoldCount = manifoldCount;

	r3FloatW mA, mB;
	R3_GATHER_LANES( mA, simLanesA, invMass );
	R3_GATHER_LANES( mB, simLanesB, invMass );
	r3SymMatrix3W iA = r3GatherInvInertiaW( simLanesA );
	r3SymMatrix3W iB = r3GatherInvInertiaW( simLanesB );
	c->invMassA = mA;
	c->invMassB = mB;
	c->invIA = iA;
	c->invIB = iB;

	r3Vec3W tangentVelocity;
	R3_GATHER_LANES( c->friction, contactLanes, friction );
	R3_GATHER_LANES( c->rollingResistance, contactLanes, rollingResistance );
	R3_GATHER_LANES( c->restitution, contactLanes, restitution );
	R3_GATHER_LANES( tangentVelocity.X, contactLanes, tangentVelocity.x );
	R3_GATHER_LANES( tangentVelocity.Y, contactLanes, tangentVelocity.y );
	R3_GATHER_LANES( tangentVelocity.Z, contactLanes, tangentVelocity.z );

	r3SymMatrix3W invIAB = r3AddSymW( iA, iB );
	if ( r3AllZeroW( c->rollingResistance ) == false )
	{
		c->rollingMass = r3InvertSymW( invIAB );
	}
	else
	{
		c->rollingMass = (r3SymMatrix3W){ zeroW, zeroW, zeroW, zeroW, zeroW, zeroW };
	}

	r3FloatW rollingResistanceMask = r3GreaterThanW( c->rollingResistance, zeroW );

	r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );
	for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
	{
		r3ContactManifoldWide* cm = manifolds + manifoldIndex;

		const r3Manifold* manifoldLanes[R3_SIMD_WIDTH];
		int activeLanes[R3_SIMD_WIDTH];
		int pointCounts[R3_SIMD_WIDTH];
		int pointCount = 0;
		for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
		{
			if ( manifoldIndex < manifoldCounts[lane] )
			{
				const r3Manifold* manifold = contactLanes[lane]->manifolds + manifoldIndex;
				manifoldLanes[lane] = manifold;
				activeLanes[lane] = 1;
				pointCounts[lane] = manifold->pointCount;
			}
			else
			{
				manifoldLanes[lane] = &r3_zeroManifold;
				activeLanes[lane] = 0;
				pointCounts[lane] = 0;
			}

			pointCount = r3MaxInt( pointCount, pointCounts[lane] );
		}

		R3_VALIDATE( 0 <= pointCount && pointCount <= R3_MAX_MANIFOLD_POINTS );
		cm->pointCount = pointCount;
		cm->rollingMask = r3AndW( rollingResistanceMask, r3GreaterThanW( r3IntsToFloatW( activeLanes ), zeroW ) );

		r3Vec3W normal, frictionImpulse, rollingImpulse;
		r3FloatW twistImpulse;
		{
			const float* m0 = &manifoldLanes[0]->normal.x;
			const float* m1 = &manifoldLanes[1]->normal.x;
			const float* m2 = &manifoldLanes[2]->normal.x;
			const float* m3 = &manifoldLanes[3]->normal.x;
#if R3_SIMD_WIDTH == 8
			const float* m4 = &manifoldLanes[4]->normal.x;
			const float* m5 = &manifoldLanes[5]->normal.x;
			const float* m6 = &manifoldLanes[6]->normal.x;
			const float* m7 = &manifoldLanes[7]->normal.x;
			r3TransposeW( r3LoadW( m0 ), r3LoadW( m1 ), r3LoadW( m2 ), r3LoadW( m3 ), r3LoadW( m4 ), r3LoadW( m5 ), r3LoadW( m6 ),
						  r3LoadW( m7 ), &normal.X, &normal.Y, &normal.Z, &twistImpulse, &frictionImpulse.X, &frictionImpulse.Y,
						  &frictionImpulse.Z, &rollingImpulse.X );
			rollingImpulse.Y = r3SetW( m0[8], m1[8], m2[8], m3[8], m4[8], m5[8], m6[8], m7[8] );
			rollingImpulse.Z = r3SetW( m0[9], m1[9], m2[9], m3[9], m4[9], m5[9], m6[9], m7[9] );
#else
			r3TransposeW( r3LoadW( m0 ), r3LoadW( m1 ), r3LoadW( m2 ), r3LoadW( m3 ), &normal.X, &normal.Y, &normal.Z,
						  &twistImpulse );
			r3TransposeW( r3LoadW( m0 + 4 ), r3LoadW( m1 + 4 ), r3LoadW( m2 + 4 ), r3LoadW( m3 + 4 ), &frictionImpulse.X,
						  &frictionImpulse.Y, &frictionImpulse.Z, &rollingImpulse.X );
			rollingImpulse.Y = r3SetW( m0[8], m1[8], m2[8], m3[8] );
			rollingImpulse.Z = r3SetW( m0[9], m1[9], m2[9], m3[9] );
#endif
		}

		r3Vec3W tangent1 = r3PerpW( normal );
		r3Vec3W tangent2 = r3CrossW( tangent1, normal );
		cm->normal = normal;
		cm->tangent1 = tangent1;
		cm->tangent2 = tangent2;
		cm->tangentVelocity1 = r3DotW( tangentVelocity, tangent1 );
		cm->tangentVelocity2 = r3DotW( tangentVelocity, tangent2 );

		cm->twistImpulse = r3MulW( warmStartScale, twistImpulse );
		cm->rollingImpulse.X = r3BlendW( zeroW, r3MulW( warmStartScale, rollingImpulse.X ), cm->rollingMask );
		cm->rollingImpulse.Y = r3BlendW( zeroW, r3MulW( warmStartScale, rollingImpulse.Y ), cm->rollingMask );
		cm->rollingImpulse.Z = r3BlendW( zeroW, r3MulW( warmStartScale, rollingImpulse.Z ), cm->rollingMask );
		cm->frictionImpulse.x = r3MulW( warmStartScale, r3DotW( frictionImpulse, tangent1 ) );
		cm->frictionImpulse.y = r3MulW( warmStartScale, r3DotW( frictionImpulse, tangent2 ) );

		r3FloatW pointCountW = r3IntsToFloatW( pointCounts );

		r3Vec3W centerA = { zeroW, zeroW, zeroW };
		r3Vec3W centerB = { zeroW, zeroW, zeroW };
		r3FloatW totalFrictionWeight = zeroW;

		for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
		{
			r3ContactConstraintPointWide* cp = cm->points + pointIndex;
			r3FloatW pointMask = r3GreaterThanW( pointCountW, r3SplatW( (float)pointIndex ) );

			const float* p0 = (const float*)( manifoldLanes[0]->points + pointIndex );
			const float* p1 = (const float*)( manifoldLanes[1]->points + pointIndex );
			const float* p2 = (const float*)( manifoldLanes[2]->points + pointIndex );
			const float* p3 = (const float*)( manifoldLanes[3]->points + pointIndex );
#if R3_SIMD_WIDTH == 8
			const float* p4 = (const float*)( manifoldLanes[4]->points + pointIndex );
			const float* p5 = (const float*)( manifoldLanes[5]->points + pointIndex );
			const float* p6 = (const float*)( manifoldLanes[6]->points + pointIndex );
			const float* p7 = (const float*)( manifoldLanes[7]->points + pointIndex );
#endif

			r3Vec3W rA, rB;
			r3FloatW separation, normalImpulse;
#if R3_SIMD_WIDTH == 8
			r3TransposeW( r3LoadW( p0 ), r3LoadW( p1 ), r3LoadW( p2 ), r3LoadW( p3 ), r3LoadW( p4 ), r3LoadW( p5 ), r3LoadW( p6 ),
						  r3LoadW( p7 ), &rA.X, &rA.Y, &rA.Z, &rB.X, &rB.Y, &rB.Z, &separation, &normalImpulse );
#else
			r3TransposeW( r3LoadW( p0 ), r3LoadW( p1 ), r3LoadW( p2 ), r3LoadW( p3 ), &rA.X, &rA.Y, &rA.Z, &rB.X );
			r3TransposeW( r3LoadW( p0 + 4 ), r3LoadW( p1 + 4 ), r3LoadW( p2 + 4 ), r3LoadW( p3 + 4 ), &rB.Y, &rB.Z, &separation,
						  &normalImpulse );
#endif

			rA.X = r3BlendW( zeroW, rA.X, pointMask );
			rA.Y = r3BlendW( zeroW, rA.Y, pointMask );
			rA.Z = r3BlendW( zeroW, rA.Z, pointMask );
			rB.X = r3BlendW( zeroW, rB.X, pointMask );
			rB.Y = r3BlendW( zeroW, rB.Y, pointMask );
			rB.Z = r3BlendW( zeroW, rB.Z, pointMask );
			separation = r3BlendW( zeroW, separation, pointMask );
			normalImpulse = r3BlendW( zeroW, normalImpulse, pointMask );

			// C0 friction center decay. Needed to prevent spinning top drift (GyroscopicPrecession sample).
			// See details in r3PrepareContacts_Mesh. This code should stay in sync.
			r3FloatW weight = r3MinW( r3MaxW( r3SubW( twoW, r3MulW( separation, invTau ) ), minFrictionWeight ), oneW );
			weight = r3BlendW( zeroW, weight, pointMask );
			centerA = r3MulAddSVW( centerA, weight, rA );
			centerB = r3MulAddSVW( centerB, weight, rB );
			totalFrictionWeight = r3AddW( totalFrictionWeight, weight );

			cp->anchorAs = rA;
			cp->anchorBs = rB;
			cp->baseSeparations = r3SubW( separation, r3DotW( r3SubVW( rB, rA ), normal ) );
			cp->normalImpulses = r3MulW( warmStartScale, normalImpulse );
			cp->totalNormalImpulses = zeroW;
			cp->relativeVelocities = zeroW;
			cp->restitutionImpulses = zeroW;

			r3Vec3W rnA = r3CrossW( rA, normal );
			r3Vec3W rnB = r3CrossW( rB, normal );
			r3FloatW kNormal = r3AddW( mA, mB );
			kNormal = r3AddW( kNormal, r3DotW( rnA, r3MulMVW( iA, rnA ) ) );
			kNormal = r3AddW( kNormal, r3DotW( rnB, r3MulMVW( iB, rnB ) ) );
			r3FloatW valid = r3AndW( r3GreaterThanW( kNormal, zeroW ), pointMask );
			cp->normalMasses = r3BlendW( zeroW, r3DivW( oneW, kNormal ), valid );
		}

		r3FloatW frictionValid = r3GreaterThanW( totalFrictionWeight, zeroW );
		r3FloatW invWeight = r3BlendW( zeroW, r3DivW( oneW, totalFrictionWeight ), frictionValid );
		centerA = r3MulSVW( invWeight, centerA );
		centerB = r3MulSVW( invWeight, centerB );
		cm->centerA = centerA;
		cm->centerB = centerB;

		for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
		{
			r3ContactConstraintPointWide* cp = cm->points + pointIndex;
			r3FloatW pointMask = r3GreaterThanW( pointCountW, r3SplatW( (float)pointIndex ) );
			r3Vec3W d = r3SubVW( cp->anchorAs, centerA );
			cp->leverArms = r3BlendW( zeroW, r3SqrtW( r3DotW( d, d ) ), pointMask );
		}

		{
			r3Vec3W rtA1 = r3CrossW( centerA, tangent1 );
			r3Vec3W rtA2 = r3CrossW( centerA, tangent2 );
			r3Vec3W rtB1 = r3CrossW( centerB, tangent1 );
			r3Vec3W rtB2 = r3CrossW( centerB, tangent2 );
			r3Vec3W iArtA1 = r3MulMVW( iA, rtA1 );
			r3Vec3W iArtA2 = r3MulMVW( iA, rtA2 );
			r3Vec3W iBrtB1 = r3MulMVW( iB, rtB1 );
			r3Vec3W iBrtB2 = r3MulMVW( iB, rtB2 );

			r3FloatW kxx = r3AddW( r3AddW( r3AddW( mA, mB ), r3DotW( rtA1, iArtA1 ) ), r3DotW( rtB1, iBrtB1 ) );
			r3FloatW kyy = r3AddW( r3AddW( r3AddW( mA, mB ), r3DotW( rtA2, iArtA2 ) ), r3DotW( rtB2, iBrtB2 ) );
			r3FloatW kxy = r3AddW( r3DotW( rtA1, iArtA2 ), r3DotW( rtB1, iBrtB2 ) );

			r3FloatW det = r3SubW( r3MulW( kxx, kyy ), r3MulW( kxy, kxy ) );
			r3FloatW valid = r3AndW( r3GreaterThanW( r3AbsW( det ), minDet ), frictionValid );
			r3FloatW invDet = r3BlendW( zeroW, r3DivW( oneW, det ), valid );
			cm->tangentMass.cxx = r3MulW( invDet, kyy );
			cm->tangentMass.cxy = r3NegW( r3MulW( invDet, kxy ) );
			cm->tangentMass.cyy = r3MulW( invDet, kxx );
		}

		{
			r3FloatW kTwist = r3DotW( normal, r3MulMVW( invIAB, normal ) );
			cm->twistMass = r3BlendW( zeroW, r3DivW( oneW, kTwist ), r3GreaterThanW( kTwist, zeroW ) );
		}
	}

	// Only sample contact point normal velocity if needed.
	bool haveRestitution = r3AnyTrueW( r3GreaterThanW( c->restitution, zeroW ) );
	if ( hitEventLanes != 0 || haveRestitution )
	{
		r3BodyStateW bA = r3GatherBodies( states, c->indexA );
		r3BodyStateW bB = r3GatherBodies( states, c->indexB );

		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			r3ContactManifoldWide* cm = manifolds + manifoldIndex;

			for ( int pointIndex = 0; pointIndex < cm->pointCount; ++pointIndex )
			{
				r3ContactConstraintPointWide* cp = cm->points + pointIndex;

				r3Vec3W vrA = r3AddVW( bA.v, r3CrossW( bA.w, cp->anchorAs ) );
				r3Vec3W vrB = r3AddVW( bB.v, r3CrossW( bB.w, cp->anchorBs ) );
				r3FloatW vn = r3DotW( cm->normal, r3SubVW( vrB, vrA ) );
				cp->relativeVelocities = vn;

				if ( hitEventLanes != 0 )
				{
					float normalVelocities[R3_SIMD_WIDTH];
					r3StoreW( normalVelocities, vn );

					for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
					{
						if ( ( hitEventLanes & ( 1 << lane ) ) == 0 || manifoldIndex >= manifoldCounts[lane] )
						{
							continue;
						}

						r3Manifold* manifold = c->contacts[lane]->manifolds + manifoldIndex;
						if ( pointIndex < manifold->pointCount )
						{
							manifold->points[pointIndex].normalVelocity = normalVelocities[lane];
						}
					}
				}
			}
		}
	}

	return haveRestitution;
}

void R3_WIDE( r3PrepareContacts_Convex )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( prepare_contact, "Prepare Contact", r3_colorYellow, true );

	r3World* world = context->world;
	r3WidePrepareSpan* spans = context->widePrepareSpans;
	void* wideBase = context->wideConstraints;
	r3FloatW warmStartScale = world->enableWarmStarting ? r3SplatW( 1.0f ) : r3ZeroW();
	bool anyRestitution = false;

	int wideIndex = block.startIndex;
	int endWideIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= wideIndex )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( wideIndex < endWideIndex )
	{
		int colorWideStart = spans[colorIndex].start;
		int colorWideEndIndex = r3MinInt( spans[colorIndex + 1].start, endWideIndex );
		int colorContactCount = spans[colorIndex].count;
		int* contactIds = spans[colorIndex].contacts;

		// Loop over color
		for ( ; wideIndex < colorWideEndIndex; ++wideIndex )
		{
			r3ContactConstraintWide* c = r3GetConstraintW( wideBase, NULL, wideIndex, 1 );
			int localWideIndex = wideIndex - colorWideStart;

			r3Contact* contacts[R3_SIMD_WIDTH];
			for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
			{
				int contactIndex = R3_SIMD_WIDTH * localWideIndex + lane;
				if ( contactIndex < colorContactCount )
				{
					contacts[lane] = r3Array_Get( world->contacts, contactIds[contactIndex] );
					R3_ASSERT( contacts[lane]->manifoldCount == 1 );
				}
				else
				{
					contacts[lane] = NULL;
				}
			}

			bool haveRestitution = r3PrepareConstraintW( c, contacts, 1, context, warmStartScale );
			anyRestitution = anyRestitution || haveRestitution;
		}

		// Advance to next color
		colorIndex += 1;
	}

	if ( anyRestitution )
	{
		r3AtomicStoreInt( &context->anyRestitution, 1 );
	}

	r3TracyCZoneEnd( prepare_contact );
}

void R3_WIDE( r3PrepareContacts_MeshWide )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( prepare_mesh_wide, "Prepare Mesh", r3_colorYellow, true );

	r3World* world = context->world;
	r3MeshPrepareSpan* spans = context->meshPrepareSpans;
	void* wideBase = context->wideMeshConstraints;
	const int* manifoldStarts = context->wideMeshManifoldStarts;
	r3FloatW warmStartScale = world->enableWarmStarting ? r3SplatW( 1.0f ) : r3ZeroW();
	bool anyRestitution = false;

	int wideIndex = block.startIndex;
	int endWideIndex = block.startIndex + block.count;

	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= wideIndex )
	{
		colorIndex += 1;
	}

	while ( wideIndex < endWideIndex )
	{
		int colorWideStart = spans[colorIndex].start;
		int colorWideEndIndex = r3MinInt( spans[colorIndex + 1].start, endWideIndex );
		int colorContactCount = spans[colorIndex].count;
		r3ContactSpec* specs = spans[colorIndex].contacts;

		// This order is used to group contacts with similar manifold counts to keep the lanes full.
		const int* order = spans[colorIndex].order;

		for ( ; wideIndex < colorWideEndIndex; ++wideIndex )
		{
			r3ContactConstraintWide* c = r3GetConstraintW( wideBase, manifoldStarts, wideIndex, 0 );
			int localWideIndex = wideIndex - colorWideStart;

			r3Contact* contacts[R3_SIMD_WIDTH];
			for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
			{
				int contactIndex = R3_SIMD_WIDTH * localWideIndex + lane;
				if ( contactIndex < colorContactCount )
				{
					r3ContactSpec* spec = specs + order[contactIndex];
					r3Contact* contact = r3Array_Get( world->contacts, spec->contactId );
					R3_ASSERT( contact->contactId == spec->contactId );
					R3_ASSERT( contact->manifoldCount == spec->manifoldCount );
					contacts[lane] = contact;
				}
				else
				{
					contacts[lane] = NULL;
				}
			}

			int manifoldCount = manifoldStarts[wideIndex + 1] - manifoldStarts[wideIndex];
			bool haveRestitution = r3PrepareConstraintW( c, contacts, manifoldCount, context, warmStartScale );
			anyRestitution = anyRestitution || haveRestitution;
		}

		colorIndex += 1;
	}

	if ( anyRestitution )
	{
		r3AtomicStoreInt( &context->anyRestitution, 1 );
	}

	r3TracyCZoneEnd( prepare_mesh_wide );
}

R3_FORCE_INLINE void r3WarmStartContactsW( r3SolverBlock block, r3StepContext* context, void* base, const int* manifoldStarts,
										   int fixedManifoldCount )
{
	r3BodyState* states = context->states;
	r3FloatW zeroW = r3ZeroW();

	r3ContactConstraintWide* c = r3GetConstraintW( base, manifoldStarts, block.startIndex, fixedManifoldCount );
	for ( int i = 0; i < block.count; ++i )
	{
		int manifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : c->manifoldCount;
		bool anyRolling = r3AllZeroW( c->rollingResistance ) == false;

		r3Vec3W linearImpulse = { zeroW, zeroW, zeroW };
		r3Vec3W angularImpulseA = { zeroW, zeroW, zeroW };
		r3Vec3W angularImpulseB = { zeroW, zeroW, zeroW };

		const r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			const r3ContactManifoldWide* cm = manifolds + manifoldIndex;

			r3FloatW totalNormalImpulse = zeroW;
			r3Vec3W momentA = { zeroW, zeroW, zeroW };
			r3Vec3W momentB = { zeroW, zeroW, zeroW };

			for ( int pointIndex = 0; pointIndex < cm->pointCount; ++pointIndex )
			{
				const r3ContactConstraintPointWide* cp = cm->points + pointIndex;
				r3FloatW normalImpulse = cp->normalImpulses;
				totalNormalImpulse = r3AddW( totalNormalImpulse, normalImpulse );
				momentA = r3MulAddSVW( momentA, normalImpulse, cp->anchorAs );
				momentB = r3MulAddSVW( momentB, normalImpulse, cp->anchorBs );
			}

			r3Vec3W normal = cm->normal;
			r3Vec3W frictionImpulse = r3MulSVW( cm->frictionImpulse.x, cm->tangent1 );
			frictionImpulse = r3MulAddSVW( frictionImpulse, cm->frictionImpulse.y, cm->tangent2 );

			r3Vec3W linear = r3MulAddSVW( frictionImpulse, totalNormalImpulse, normal );

			r3Vec3W twistImpulse = r3MulSVW( cm->twistImpulse, normal );
			r3Vec3W angularA =
				r3AddVW( r3AddVW( r3CrossW( momentA, normal ), r3CrossW( cm->centerA, frictionImpulse ) ), twistImpulse );
			r3Vec3W angularB =
				r3AddVW( r3AddVW( r3CrossW( momentB, normal ), r3CrossW( cm->centerB, frictionImpulse ) ), twistImpulse );

			if ( anyRolling )
			{
				angularA = r3AddVW( angularA, cm->rollingImpulse );
				angularB = r3AddVW( angularB, cm->rollingImpulse );
			}

			linearImpulse = r3AddVW( linearImpulse, linear );
			angularImpulseA = r3AddVW( angularImpulseA, angularA );
			angularImpulseB = r3AddVW( angularImpulseB, angularB );
		}

		r3BodyStateW bA = r3GatherBodies( states, c->indexA );
		r3BodyStateW bB = r3GatherBodies( states, c->indexB );

		bA.w = r3MulSubMVW( bA.w, c->invIA, angularImpulseA );
		bA.v = r3MulSubSVW( bA.v, c->invMassA, linearImpulse );
		bB.w = r3MulAddMVW( bB.w, c->invIB, angularImpulseB );
		bB.v = r3MulAddSVW( bB.v, c->invMassB, linearImpulse );

		r3ScatterBodies( states, c->indexA, &bA );
		r3ScatterBodies( states, c->indexB, &bB );

		c = r3NextConstraintW( c, manifoldCount );
	}
}

// Solve the non-penetration constraints with the soft bias. No friction and no restitution.
R3_FORCE_INLINE void r3PushContactsW( r3SolverBlock block, r3StepContext* context, void* base, const int* manifoldStarts,
									  int fixedManifoldCount )
{
	r3BodyState* states = context->states;
	r3FloatW inv_h = r3SplatW( context->inv_h );
	r3FloatW contactSpeed = r3SplatW( -context->world->contactSpeed );
	r3FloatW oneW = r3SplatW( 1.0f );
	r3FloatW zeroW = r3ZeroW();

	// Stiffer for static contacts to avoid bodies getting pushed through the ground. Selected per
	// lane from the null body index instead of stored per constraint.
	r3FloatW dynamicBiasRate = r3SplatW( context->contactSoftness.massScale * context->contactSoftness.biasRate );
	r3FloatW dynamicMassScale = r3SplatW( context->contactSoftness.massScale );
	r3FloatW dynamicImpulseScale = r3SplatW( context->contactSoftness.impulseScale );
	r3FloatW staticBiasRate = r3SplatW( context->staticSoftness.massScale * context->staticSoftness.biasRate );
	r3FloatW staticMassScale = r3SplatW( context->staticSoftness.massScale );
	r3FloatW staticImpulseScale = r3SplatW( context->staticSoftness.impulseScale );

	r3ContactConstraintWide* c = r3GetConstraintW( base, manifoldStarts, block.startIndex, fixedManifoldCount );
	for ( int i = 0; i < block.count; ++i )
	{
		int manifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : c->manifoldCount;
		r3BodyStateW bA = r3GatherBodies( states, c->indexA );
		r3BodyStateW bB = r3GatherBodies( states, c->indexB );

		r3FloatW softMask = r3SoftMaskW( c->indexA, c->indexB );
		r3FloatW biasRate = r3BlendW( dynamicBiasRate, staticBiasRate, softMask );
		r3FloatW massScale = r3BlendW( dynamicMassScale, staticMassScale, softMask );
		r3FloatW impulseScale = r3BlendW( dynamicImpulseScale, staticImpulseScale, softMask );

		r3Vec3W dp = r3SubVW( bB.dp, bA.dp );
		r3FloatW invMass = r3AddW( c->invMassA, c->invMassB );

		r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			r3ContactManifoldWide* cm = manifolds + manifoldIndex;

			// Convert to normals to local space to reduce transform math.
			// Read the normal rather than put on stack to avoid register spills.
			r3FloatW normalSeparation = r3DotW( cm->normal, dp );
			r3Vec3W normalA = r3InvRotateVectorW( bA.dq, cm->normal );
			r3Vec3W normalB = r3InvRotateVectorW( bB.dq, cm->normal );

			r3FloatW linearNormalVelocity = r3DotW( cm->normal, r3SubVW( bB.v, bA.v ) );
			r3FloatW manifoldImpulse = zeroW;

			for ( int pointIndex = 0; pointIndex < cm->pointCount; ++pointIndex )
			{
				r3ContactConstraintPointWide* cp = cm->points + pointIndex;

				// Fixed anchor points for applying impulses
				r3Vec3W rA = cp->anchorAs;
				r3Vec3W rB = cp->anchorBs;

				r3FloatW s = r3AddW( r3AddW( normalSeparation, r3SubW( r3DotW( normalB, rB ), r3DotW( normalA, rA ) ) ),
									 cp->baseSeparations );

				// Apply speculative bias if separation is greater than zero, otherwise apply soft constraint bias
				r3FloatW separated = r3GreaterThanW( s, zeroW );

				// Speculative bias - positive
				r3FloatW specBias = r3MulW( s, inv_h );

				// Overlap bias - negative
				r3FloatW overlapBias = r3MaxW( r3MulW( biasRate, s ), contactSpeed );
				r3FloatW velocityBias = r3BlendW( overlapBias, specBias, separated );

				r3FloatW pointMassScale = r3BlendW( massScale, oneW, separated );
				r3FloatW pointImpulseScale = r3BlendW( impulseScale, zeroW, separated );

				r3Vec3W uA = r3CrossW( rA, cm->normal );
				r3Vec3W uB = r3CrossW( rB, cm->normal );
				r3Vec3W gA = r3MulMVW( c->invIA, uA );
				r3Vec3W gB = r3MulMVW( c->invIB, uB );

				r3FloatW vn = r3AddW( linearNormalVelocity, r3SubW( r3DotW( uB, bB.w ), r3DotW( uA, bA.w ) ) );

				r3FloatW negImpulse = r3AddW( r3MulW( cp->normalMasses, r3AddW( r3MulW( pointMassScale, vn ), velocityBias ) ),
											  r3MulW( pointImpulseScale, cp->normalImpulses ) );
				r3FloatW impulse = r3MaxW( r3NegW( negImpulse ), r3NegW( cp->normalImpulses ) );
				cp->normalImpulses = r3AddW( cp->normalImpulses, impulse );

				linearNormalVelocity = r3MulAddW( linearNormalVelocity, invMass, impulse );
				manifoldImpulse = r3AddW( manifoldImpulse, impulse );
				bA.w = r3MulSubSVW( bA.w, impulse, gA );
				bB.w = r3MulAddSVW( bB.w, impulse, gB );
			}

			r3Vec3W P = r3MulSVW( manifoldImpulse, cm->normal );
			bA.v = r3MulSubSVW( bA.v, c->invMassA, P );
			bB.v = r3MulAddSVW( bB.v, c->invMassB, P );
		}

		r3ScatterBodies( states, c->indexA, &bA );
		r3ScatterBodies( states, c->indexB, &bB );

		c = r3NextConstraintW( c, manifoldCount );
	}
}

// Solve the normal constraint, friction, and rolling resistance.
R3_FORCE_INLINE void r3SolveContactsW( r3SolverBlock block, r3StepContext* context, void* base, const int* manifoldStarts,
									   int fixedManifoldCount )
{
	r3BodyState* states = context->states;
	r3FloatW inv_h = r3SplatW( context->inv_h );
	r3FloatW oneW = r3SplatW( 1.0f );
	r3FloatW zeroW = r3ZeroW();
	r3FloatW epsilonW = r3SplatW( FLT_EPSILON );

	r3ContactConstraintWide* c = r3GetConstraintW( base, manifoldStarts, block.startIndex, fixedManifoldCount );
	for ( int i = 0; i < block.count; ++i )
	{
		int manifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : c->manifoldCount;
		r3BodyStateW bA = r3GatherBodies( states, c->indexA );
		r3BodyStateW bB = r3GatherBodies( states, c->indexB );

		bool anyRolling = r3AllZeroW( c->rollingResistance ) == false;
		r3Vec3W dp = r3SubVW( bB.dp, bA.dp );
		r3FloatW invMass = r3AddW( c->invMassA, c->invMassB );

		r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			r3ContactManifoldWide* cm = manifolds + manifoldIndex;

			// Read the normal rather than put on stack to avoid register spills.
			r3FloatW normalSeparation = r3DotW( cm->normal, dp );
			r3Vec3W normalA = r3InvRotateVectorW( bA.dq, cm->normal );
			r3Vec3W normalB = r3InvRotateVectorW( bB.dq, cm->normal );

			r3Vec3W dv = r3SubVW( bB.v, bA.v );
			r3FloatW linearNormalVelocity = r3DotW( cm->normal, dv );
			r3FloatW linearTangentVelocity1 = r3SubW( r3DotW( cm->tangent1, dv ), cm->tangentVelocity1 );
			r3FloatW linearTangentVelocity2 = r3SubW( r3DotW( cm->tangent2, dv ), cm->tangentVelocity2 );
			r3FloatW manifoldImpulse = zeroW;

			r3FloatW totalNormalImpulse = zeroW;
			r3FloatW totalTwistLimit = zeroW;

			// Normal contraints
			for ( int pointIndex = 0; pointIndex < cm->pointCount; ++pointIndex )
			{
				r3ContactConstraintPointWide* cp = cm->points + pointIndex;

				// Fixed anchor points for applying impulses
				r3Vec3W rA = cp->anchorAs;
				r3Vec3W rB = cp->anchorBs;

				r3FloatW s = r3AddW( r3AddW( normalSeparation, r3SubW( r3DotW( normalB, rB ), r3DotW( normalA, rA ) ) ),
									 cp->baseSeparations );

				// Speculative bias, positive if separated and zero if overlapped
				r3FloatW velocityBias = r3MaxW( zeroW, r3MulW( s, inv_h ) );

				r3Vec3W uA = r3CrossW( rA, cm->normal );
				r3Vec3W uB = r3CrossW( rB, cm->normal );
				r3Vec3W gA = r3MulMVW( c->invIA, uA );
				r3Vec3W gB = r3MulMVW( c->invIB, uB );

				r3FloatW vn = r3AddW( linearNormalVelocity, r3SubW( r3DotW( uB, bB.w ), r3DotW( uA, bA.w ) ) );

				r3FloatW negImpulse = r3MulW( cp->normalMasses, r3AddW( vn, velocityBias ) );
				r3FloatW impulse = r3MaxW( r3NegW( negImpulse ), r3NegW( cp->normalImpulses ) );
				r3FloatW newImpulse = r3AddW( cp->normalImpulses, impulse );
				cp->normalImpulses = newImpulse;
				cp->totalNormalImpulses = r3AddW( cp->totalNormalImpulses, newImpulse );
				totalNormalImpulse = r3AddW( totalNormalImpulse, newImpulse );
				totalTwistLimit = r3AddW( totalTwistLimit, r3MulW( cp->leverArms, newImpulse ) );

				linearNormalVelocity = r3MulAddW( linearNormalVelocity, invMass, impulse );
				manifoldImpulse = r3AddW( manifoldImpulse, impulse );
				bA.w = r3MulSubSVW( bA.w, impulse, gA );
				bB.w = r3MulAddSVW( bB.w, impulse, gB );
			}

			// Rolling resistance. After normal constraints because it uses the normal impulse.
			if ( anyRolling )
			{
				// flip A/B order to negate
				r3Vec3W deltaImpulse = r3MulMVW( c->rollingMass, r3SubVW( bA.w, bB.w ) );
				r3Vec3W oldImpulse = cm->rollingImpulse;
				cm->rollingImpulse = r3AddVW( oldImpulse, deltaImpulse );

				r3FloatW maxImpulse = r3MulW( c->rollingResistance, totalNormalImpulse );
				r3FloatW lengthSquared = r3DotW( cm->rollingImpulse, cm->rollingImpulse );

				// if ( magSqr > maxLambda * maxLambda + FLT_EPSILON )
				//{
				//	c->rollingImpulse *= maxLambda / sqrtf( magSqr );
				// }

				r3FloatW mask = r3GreaterThanW( lengthSquared, r3MulAddW( epsilonW, maxImpulse, maxImpulse ) );

				// No approximate _mm_rsqrt_ps here to maintain cross-platform determinism
				r3FloatW normalize = r3DivW( maxImpulse, r3AddW( r3SqrtW( lengthSquared ), epsilonW ) );
				r3FloatW scale = r3BlendW( oneW, normalize, mask );

				// Blend the result to ensure there are no +/-0 determinism problems, since 0 * -1 == -0.
				r3Vec3W scaledImpulse = r3MulSVW( scale, cm->rollingImpulse );
				cm->rollingImpulse.X = r3BlendW( zeroW, scaledImpulse.X, cm->rollingMask );
				cm->rollingImpulse.Y = r3BlendW( zeroW, scaledImpulse.Y, cm->rollingMask );
				cm->rollingImpulse.Z = r3BlendW( zeroW, scaledImpulse.Z, cm->rollingMask );

				deltaImpulse = r3SubVW( cm->rollingImpulse, oldImpulse );

				bA.w = r3MulSubMVW( bA.w, c->invIA, deltaImpulse );
				bB.w = r3MulAddMVW( bB.w, c->invIB, deltaImpulse );
			}

			// Central twist friction. Friction goes last to improve stacking stability.
			{
				r3FloatW twistSpeed = r3DotW( cm->normal, r3SubVW( bB.w, bA.w ) );
				r3FloatW maxLambda = r3MulW( c->friction, totalTwistLimit );
				r3FloatW oldImpulse = cm->twistImpulse;
				r3FloatW impulse = r3NegW( r3MulW( cm->twistMass, twistSpeed ) );
				impulse = r3MaxW( r3SubW( r3NegW( maxLambda ), oldImpulse ), r3MinW( impulse, r3SubW( maxLambda, oldImpulse ) ) );
				cm->twistImpulse = r3AddW( oldImpulse, impulse );

				bA.w = r3MulSubSVW( bA.w, impulse, r3MulMVW( c->invIA, cm->normal ) );
				bB.w = r3MulAddSVW( bB.w, impulse, r3MulMVW( c->invIB, cm->normal ) );
			}

			// Central friction. Friction goes last to improve stacking stability.
			{
				r3Vec3W tangent1 = cm->tangent1;
				r3Vec3W tangent2 = cm->tangent2;

				// Fixed anchor points for applying impulses
				r3Vec3W rA = cm->centerA;
				r3Vec3W rB = cm->centerB;

				r3Vec3W angularRelativeVelocity = r3SubVW( r3CrossW( bB.w, rB ), r3CrossW( bA.w, rA ) );

				// Relative tangent velocity at contact
				r3Vec2W vt = {
					r3AddW( linearTangentVelocity1, r3DotW( angularRelativeVelocity, tangent1 ) ),
					r3AddW( linearTangentVelocity2, r3DotW( angularRelativeVelocity, tangent2 ) ),
				};

				// Incremental tangent impulse
				r3Vec2W deltaImpulse = r3MulMV2W( cm->tangentMass, vt );
				deltaImpulse = (r3Vec2W){ r3NegW( deltaImpulse.x ), r3NegW( deltaImpulse.y ) };
				r3Vec2W newImpulse = r3AddV2W( cm->frictionImpulse, deltaImpulse );

				r3FloatW maxImpulse = r3MulW( c->friction, totalNormalImpulse );

				// Clamp the accumulated impulse
				r3FloatW lengthSquared = r3AddW( r3MulW( newImpulse.x, newImpulse.x ), r3MulW( newImpulse.y, newImpulse.y ) );

				// Max impulse can be zero
				r3FloatW mask = r3GreaterThanW( lengthSquared, r3MulW( maxImpulse, maxImpulse ) );

				// No approximate _mm_rsqrt_ps here to maintain cross-platform determinism. Add epsilon to avoid divide by
				// zero.
				r3FloatW normalize = r3DivW( maxImpulse, r3AddW( r3SqrtW( lengthSquared ), epsilonW ) );
				r3FloatW scale = r3BlendW( oneW, normalize, mask );
				newImpulse = (r3Vec2W){
					r3MulW( scale, newImpulse.x ),
					r3MulW( scale, newImpulse.y ),
				};

				deltaImpulse = (r3Vec2W){
					r3SubW( newImpulse.x, cm->frictionImpulse.x ),
					r3SubW( newImpulse.y, cm->frictionImpulse.y ),
				};

				cm->frictionImpulse = newImpulse;

				// Apply delta impulse
				r3Vec3W P = r3AddVW( r3MulSVW( deltaImpulse.x, tangent1 ), r3MulSVW( deltaImpulse.y, tangent2 ) );
				bA.w = r3MulSubMVW( bA.w, c->invIA, r3CrossW( rA, P ) );
				bB.w = r3MulAddMVW( bB.w, c->invIB, r3CrossW( rB, P ) );

				P = r3MulAddSVW( P, manifoldImpulse, cm->normal );
				bA.v = r3MulSubSVW( bA.v, c->invMassA, P );
				bB.v = r3MulAddSVW( bB.v, c->invMassB, P );
			}
		}

		r3ScatterBodies( states, c->indexA, &bA );
		r3ScatterBodies( states, c->indexB, &bB );

		c = r3NextConstraintW( c, manifoldCount );
	}
}

R3_FORCE_INLINE void r3ApplyRestitutionW( r3SolverBlock block, r3StepContext* context, void* base, const int* manifoldStarts,
										  int fixedManifoldCount )
{
	r3BodyState* states = context->states;
	r3FloatW inv_h = r3SplatW( context->inv_h );
	r3FloatW negRestitutionThreshold = r3SplatW( -context->world->restitutionThreshold );
	r3FloatW zeroW = r3ZeroW();
	bool propagate = context->world->enableRestitutionPropagation;

	r3ContactConstraintWide* next = r3GetConstraintW( base, manifoldStarts, block.startIndex, fixedManifoldCount );
	for ( int i = 0; i < block.count; ++i )
	{
		r3ContactConstraintWide* c = next;
		int manifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : c->manifoldCount;
		next = r3NextConstraintW( c, manifoldCount );

		if ( propagate == false && r3AllZeroW( c->restitution ) )
		{
			continue;
		}

		r3BodyStateW bA = r3GatherBodies( states, c->indexA );
		r3BodyStateW bB = r3GatherBodies( states, c->indexB );

		r3FloatW restitutionMask = r3GreaterThanW( c->restitution, zeroW );
		r3Vec3W dp = r3SubVW( bB.dp, bA.dp );

		r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			r3ContactManifoldWide* cm = manifolds + manifoldIndex;

			r3FloatW normalSeparation = r3DotW( cm->normal, dp );
			r3Vec3W normalA = r3InvRotateVectorW( bA.dq, cm->normal );
			r3Vec3W normalB = r3InvRotateVectorW( bB.dq, cm->normal );

			// Read the point count rather than put on stack to avoid register spills.
			for ( int pointIndex = 0; pointIndex < cm->pointCount; ++pointIndex )
			{
				r3ContactConstraintPointWide* cp = cm->points + pointIndex;

				r3Vec3W rA = cp->anchorAs;
				r3Vec3W rB = cp->anchorBs;

				r3FloatW s = r3AddW( r3AddW( normalSeparation, r3SubW( r3DotW( normalB, rB ), r3DotW( normalA, rA ) ) ),
									 cp->baseSeparations );

				r3FloatW normalMass = propagate ? cp->normalMasses : r3BlendW( zeroW, cp->normalMasses, restitutionMask );

				r3FloatW compressionImpulse = r3SubW( cp->totalNormalImpulses, cp->restitutionImpulses );
				r3FloatW armed =
					r3AndW( r3AndW( restitutionMask, r3LessThanW( cp->relativeVelocities, negRestitutionThreshold ) ),
							r3GreaterThanW( compressionImpulse, zeroW ) );

				r3FloatW specBias = r3MaxW( zeroW, r3MulW( s, inv_h ) );
				r3FloatW velocityBias = r3BlendW( specBias, r3MulW( c->restitution, cp->relativeVelocities ), armed );

				r3Vec3W vrA = r3AddVW( bA.v, r3CrossW( bA.w, rA ) );
				r3Vec3W vrB = r3AddVW( bB.v, r3CrossW( bB.w, rB ) );
				r3FloatW vn = r3DotW( r3SubVW( vrB, vrA ), cm->normal );

				r3FloatW negImpulse = r3MulW( normalMass, r3AddW( vn, velocityBias ) );

				r3FloatW newImpulse = r3MaxW( r3SubW( cp->normalImpulses, negImpulse ), zeroW );
				r3FloatW impulse = r3SubW( newImpulse, cp->normalImpulses );

				r3FloatW approachImpulse =
					r3MinW( r3MaxW( r3NegW( r3MulW( normalMass, vn ) ), zeroW ), r3MaxW( impulse, zeroW ) );
				r3FloatW allowance =
					r3SubW( r3MulW( c->restitution, r3AddW( compressionImpulse, approachImpulse ) ), cp->restitutionImpulses );
				r3FloatW maxImpulse = r3AddW( approachImpulse, r3MaxW( allowance, zeroW ) );
				impulse = r3BlendW( impulse, r3MinW( impulse, maxImpulse ), armed );

				cp->normalImpulses = r3AddW( cp->normalImpulses, impulse );
				cp->restitutionImpulses = r3AddW( cp->restitutionImpulses, r3SubW( impulse, approachImpulse ) );
				cp->totalNormalImpulses = r3AddW( cp->totalNormalImpulses, impulse );

				r3Vec3W P = r3MulSVW( impulse, cm->normal );
				bA.w = r3MulSubMVW( bA.w, c->invIA, r3CrossW( rA, P ) );
				bA.v = r3MulSubSVW( bA.v, c->invMassA, P );
				bB.w = r3MulAddMVW( bB.w, c->invIB, r3CrossW( rB, P ) );
				bB.v = r3MulAddSVW( bB.v, c->invMassB, P );
			}
		}

		r3ScatterBodies( states, c->indexA, &bA );
		r3ScatterBodies( states, c->indexB, &bB );
	}
}

// Store impulses by contact constraint
R3_FORCE_INLINE void r3StoreImpulsesW( r3SolverBlock block, r3StepContext* context, int workerIndex, void* base,
									   const int* manifoldStarts, int fixedManifoldCount )
{
	r3World* world = context->world;
	r3TaskContext* taskContext = world->taskContexts.data + workerIndex;
	r3BitSet* hitEventBitSet = &taskContext->hitEventBitSet;
	bool hasHitEvents = taskContext->hasHitEvents;
	float negHitThreshold = -world->hitEventThreshold;

	r3ContactConstraintWide* c = r3GetConstraintW( base, manifoldStarts, block.startIndex, fixedManifoldCount );
	for ( int i = 0; i < block.count; ++i )
	{
		int manifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : c->manifoldCount;
		const r3ContactManifoldWide* manifolds = r3GetManifoldsW( c );

		// Pay the cache misses up front.
		r3Manifold* laneManifolds[R3_SIMD_WIDTH];
		for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
		{
			r3Contact* contact = c->contacts[lane];
			laneManifolds[lane] = contact != NULL ? contact->manifolds : NULL;
		}

		for ( int lane = 0; lane < R3_SIMD_WIDTH; ++lane )
		{
			r3Contact* contact = c->contacts[lane];
			if ( contact == NULL )
			{
				continue;
			}

			int laneManifoldCount = fixedManifoldCount > 0 ? fixedManifoldCount : contact->manifoldCount;
			R3_ASSERT( laneManifoldCount == contact->manifoldCount && laneManifoldCount <= manifoldCount );

			for ( int manifoldIndex = 0; manifoldIndex < laneManifoldCount; ++manifoldIndex )
			{
				const r3ContactManifoldWide* cm = manifolds + manifoldIndex;
				r3Manifold* m = laneManifolds[lane] + manifoldIndex;

				const float* frictionImpulse1 = (const float*)&cm->frictionImpulse.x;
				const float* frictionImpulse2 = (const float*)&cm->frictionImpulse.y;
				const float* tangent1X = (const float*)&cm->tangent1.X;
				const float* tangent1Y = (const float*)&cm->tangent1.Y;
				const float* tangent1Z = (const float*)&cm->tangent1.Z;
				const float* tangent2X = (const float*)&cm->tangent2.X;
				const float* tangent2Y = (const float*)&cm->tangent2.Y;
				const float* tangent2Z = (const float*)&cm->tangent2.Z;
				const float* twistImpulse = (const float*)&cm->twistImpulse;
				const float* rollingImpulseX = (const float*)&cm->rollingImpulse.X;
				const float* rollingImpulseY = (const float*)&cm->rollingImpulse.Y;
				const float* rollingImpulseZ = (const float*)&cm->rollingImpulse.Z;

				float f1 = frictionImpulse1[lane];
				float f2 = frictionImpulse2[lane];
				m->frictionImpulse = (r3Vec3){
					f1 * tangent1X[lane] + f2 * tangent2X[lane],
					f1 * tangent1Y[lane] + f2 * tangent2Y[lane],
					f1 * tangent1Z[lane] + f2 * tangent2Z[lane],
				};
				m->twistImpulse = twistImpulse[lane];
				m->rollingImpulse = (r3Vec3){
					rollingImpulseX[lane],
					rollingImpulseY[lane],
					rollingImpulseZ[lane],
				};

				int pointCount = m->pointCount;
				R3_ASSERT( pointCount <= cm->pointCount );
				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					const r3ContactConstraintPointWide* cp = cm->points + pointIndex;
					const float* normalImpulse = (const float*)&cp->normalImpulses;
					const float* totalNormalImpulse = (const float*)&cp->totalNormalImpulses;

					r3ManifoldPoint* mp = m->points + pointIndex;
					mp->normalImpulse = normalImpulse[lane];
					mp->totalNormalImpulse = totalNormalImpulse[lane];
				}
			}

			if ( ( contact->flags & r3_simEnableHitEvent ) != 0 )
			{
				bool flagged = false;
				for ( int manifoldIndex = 0; manifoldIndex < laneManifoldCount && flagged == false; ++manifoldIndex )
				{
					const r3Manifold* m = contact->manifolds + manifoldIndex;
					for ( int pointIndex = 0; pointIndex < m->pointCount; ++pointIndex )
					{
						const r3ManifoldPoint* mp = m->points + pointIndex;

						// Need to check total impulse because the point may be speculative and not colliding
						if ( mp->normalVelocity < negHitThreshold && mp->totalNormalImpulse > 0.0f )
						{
							r3SetBit( hitEventBitSet, contact->contactId );
							hasHitEvents = true;
							flagged = true;
							break;
						}
					}
				}
			}
		}

		c = r3NextConstraintW( c, manifoldCount );
	}

	taskContext->hasHitEvents = hasHitEvents;
}

// These wrappers allow the implementation be shared between convex and mesh contacts.

void R3_WIDE( r3WarmStartContacts_Convex )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( warm_start_contact, "Warm Start", r3_colorGreen, true );
	r3WarmStartContactsW( block, context, context->graph->colors[block.colorIndex].wideConstraints, NULL, 1 );
	r3TracyCZoneEnd( warm_start_contact );
}

void R3_WIDE( r3PushContacts_Convex )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( push_contact, "Push Contact", r3_colorAliceBlue, true );
	r3PushContactsW( block, context, context->graph->colors[block.colorIndex].wideConstraints, NULL, 1 );
	r3TracyCZoneEnd( push_contact );
}

void R3_WIDE( r3SolveContacts_Convex )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( solve_contact, "Solve Contact", r3_colorAliceBlue, true );
	r3SolveContactsW( block, context, context->graph->colors[block.colorIndex].wideConstraints, NULL, 1 );
	r3TracyCZoneEnd( solve_contact );
}

void R3_WIDE( r3ApplyRestitution_Convex )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( restitution, "Restitution", r3_colorDodgerBlue, true );
	r3ApplyRestitutionW( block, context, context->graph->colors[block.colorIndex].wideConstraints, NULL, 1 );
	r3TracyCZoneEnd( restitution );
}

void R3_WIDE( r3StoreImpulses_Convex )( r3SolverBlock block, r3StepContext* context, int workerIndex )
{
	r3TracyCZoneNC( store_impulses, "Store", r3_colorFireBrick, true );
	r3StoreImpulsesW( block, context, workerIndex, context->wideConstraints, NULL, 1 );
	r3TracyCZoneEnd( store_impulses );
}

void R3_WIDE( r3WarmStartContacts_MeshWide )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( warm_start_mesh_wide, "Warm Start Mesh", r3_colorGreen, true );
	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3WarmStartContactsW( block, context, color->wideMeshConstraints, color->wideMeshManifoldStarts, 0 );
	r3TracyCZoneEnd( warm_start_mesh_wide );
}

void R3_WIDE( r3PushContacts_MeshWide )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( push_mesh_wide, "Push Mesh", r3_colorAliceBlue, true );
	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3PushContactsW( block, context, color->wideMeshConstraints, color->wideMeshManifoldStarts, 0 );
	r3TracyCZoneEnd( push_mesh_wide );
}

void R3_WIDE( r3SolveContacts_MeshWide )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( solve_mesh_wide, "Solve Mesh", r3_colorAliceBlue, true );
	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3SolveContactsW( block, context, color->wideMeshConstraints, color->wideMeshManifoldStarts, 0 );
	r3TracyCZoneEnd( solve_mesh_wide );
}

void R3_WIDE( r3ApplyRestitution_MeshWide )( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( restitution_mesh_wide, "Restitution Mesh", r3_colorDodgerBlue, true );
	r3GraphColor* color = context->graph->colors + block.colorIndex;
	r3ApplyRestitutionW( block, context, color->wideMeshConstraints, color->wideMeshManifoldStarts, 0 );
	r3TracyCZoneEnd( restitution_mesh_wide );
}

void R3_WIDE( r3StoreImpulses_MeshWide )( r3SolverBlock block, r3StepContext* context, int workerIndex )
{
	r3TracyCZoneNC( store_mesh_wide, "Store Mesh", r3_colorFireBrick, true );
	r3StoreImpulsesW( block, context, workerIndex, context->wideMeshConstraints, context->wideMeshManifoldStarts, 0 );
	r3TracyCZoneEnd( store_mesh_wide );
}
