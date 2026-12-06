// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "math_internal.h"
#include "shape.h"

#include "rebox3d/base.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

r3MassData r3ComputeCapsuleMass( const r3Capsule* shape, float density )
{
	r3Vec3 c1 = shape->center1;
	r3Vec3 c2 = shape->center2;
	float r = shape->radius;

	// Cylinder
	float cylinderHeight = r3Distance( c1, c2 );
	float cylinderVolume = R3_PI * r * r * cylinderHeight;
	float cylinderMass = cylinderVolume * density;

	// Sphere
	float sphereVolume = ( 4.0f / 3.0f ) * R3_PI * r * r * r;
	float sphereMass = sphereVolume * density;

	// Local accumulated inertia
	r3Matrix3 inertia = r3AddMM( r3CylinderInertia( cylinderMass, r, cylinderHeight ), r3SphereInertia( sphereMass, r ) );

	float steiner = 0.125f * sphereMass * ( 3.0f * r + 2.0f * cylinderHeight ) * cylinderHeight;
	inertia.cx.x += steiner;
	inertia.cz.z += steiner;

	// Align capsule axis with chosen up-axis
	r3Matrix3 rotation = r3Mat3_identity;
	if ( cylinderHeight * cylinderHeight > 1000.0f * FLT_MIN )
	{
		r3Vec3 direction = r3Normalize( r3Sub( c2, c1 ) );
		r3Quat q = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisY, direction );
		rotation = r3MakeMatrixFromQuat( q );
	}

	float mass = sphereMass + cylinderMass;
	r3Vec3 center = r3MulSV( 0.5f, r3Add( c1, c2 ) );

	r3MassData out;
	out.mass = mass;
	out.center = center;

	// Rotate the central inertia into the shape frame
	out.inertia = r3MulMM( rotation, r3MulMM( inertia, r3Transpose( rotation ) ) );

	return out;
}

r3AABB r3ComputeCapsuleAABB( const r3Capsule* shape, r3Transform transform )
{
	float r = shape->radius;

	r3Vec3 center1 = r3TransformPoint( transform, shape->center1 );
	r3Vec3 center2 = r3TransformPoint( transform, shape->center2 );
	r3Vec3 extent = { r, r, r };

	r3AABB aabb;
	aabb.lowerBound = r3Sub( r3Min( center1, center2 ), extent );
	aabb.upperBound = r3Add( r3Max( center1, center2 ), extent );
	return aabb;
}

r3AABB r3ComputeSweptCapsuleAABB( const r3Capsule* shape, r3Transform xf1, r3Transform xf2 )
{
	r3Vec3 r = { shape->radius, shape->radius, shape->radius };
	r3Vec3 a = r3TransformPoint( xf1, shape->center1 );
	r3Vec3 b = r3TransformPoint( xf1, shape->center2 );
	r3Vec3 c = r3TransformPoint( xf2, shape->center1 );
	r3Vec3 d = r3TransformPoint( xf2, shape->center2 );

	r3AABB aabb = {
		.lowerBound = r3Sub( r3Min( r3Min( a, b ), r3Min( c, d ) ), r ),
		.upperBound = r3Add( r3Max( r3Max( a, b ), r3Max( c, d ) ), r ),
	};
	return aabb;
}

bool r3OverlapCapsule( const r3Capsule* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	r3DistanceInput input;
	input.proxyA = (r3ShapeProxy){ &shape->center1, 2, shape->radius };
	input.proxyB = *proxy;
	input.transform = r3InvMulTransforms( shapeTransform, r3Transform_identity );
	input.useRadii = true;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
	return output.distance < R3_OVERLAP_SLOP;
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
r3CastOutput r3RayCastCapsule( const r3Capsule* shape, const r3RayCastInput* input )
{
	R3_ASSERT( r3IsValidRay( input ) );

	r3Vec3 c1 = shape->center1;
	r3Vec3 c2 = shape->center2;
	float r = shape->radius;

	// Initialize result structure
	r3CastOutput output = { 0 };

	r3Vec3 d = r3Sub( c2, c1 );

	// Fall back to sphere if the capsule is short
	float tol = 0.01f * R3_LINEAR_SLOP;
	float lengthSquared = r3LengthSquared( d );
	if ( lengthSquared < tol * tol )
	{
		r3Vec3 sphereCenter = r3MulSV( 0.5f, r3Add( shape->center1, shape->center2 ) );
		r3Sphere sphere = { sphereCenter, shape->radius };
		return r3RayCastSphere( &sphere, input );
	}

	// Vector from first center to ray origin.
	r3Vec3 s = r3Sub( input->origin, c1 );

	// Capsule axis
	float length = sqrtf( lengthSquared );
	r3Vec3 axis = r3MulSV( 1.0f / length, d );

	// Project ray origin onto capsule axis.
	float u = r3Dot( s, axis );

	// Closest point on infinite capsule axis, relative to c1.
	r3Vec3 c = r3MulSV( u, axis );

	// Vector from closest point to ray origin
	r3Vec3 sc = r3Sub( s, c );

	// Squared distance from ray origin to capsule axis
	float sc2 = r3LengthSquared( sc );

	// Is the ray origin within the infinite cylinder along the capsule axis?
	if ( sc2 < r * r )
	{
		// Clamped barycentric coordinate of ray origin projected onto capsule axis.
		float uClamped = r3ClampFloat( u, 0.0f, length );

		// The closest point on the bounded capsule segment, relative to c1.
		r3Vec3 cp = r3MulSV( uClamped, axis );

		// Vector from ray origin to closest point on segment.
		r3Vec3 scp = r3Sub( s, cp );

		// Squared distance of ray origin from capsule segment.
		float scp2 = r3LengthSquared( scp );

		// Is the ray origin within the capsule?
		if ( scp2 < r * r )
		{
			output.hit = true;
			output.point = input->origin;
			return output;
		}

		// The ray can hit an endcap.
		r3Sphere sphere = {
			.center = r3Add( c1, cp ),
			.radius = r,
		};

		return r3RayCastSphere( &sphere, input );
	}

	// Ray axis. A zero length ray reaching here starts outside the capsule, so it misses.
	// Same zero length convention as r3RayCastSphere.
	r3Vec3 dr = input->translation;
	float rayLength;
	r3Vec3 rayAxis = r3GetLengthAndNormalize( &rayLength, dr );
	if ( rayLength == 0.0f )
	{
		return output;
	}

	// Barycentric coordinate of ray end point.
	float v = u + input->maxFraction * r3Dot( dr, axis );

	// Early out: does the projected ray fall outside the capsule?
	if ( ( u < -r && v < -r ) || ( length + r < u && length + r < v ) )
	{
		return output;
	}

	// Compute the closest point between the ray segment and the capsule segment.
	// See Real-Time Collision Detection, section 5.1.9

	// Closest point on capsule : a1 = segment unit axis, t1 = unknown fraction
	// p1 = t1 * a1

	// Closet point on ray : a2 = ray unit axis, t2 = unknown fraction
	// p2 = s + t2 * a2

	// Closest point perpendicularity conditions.
	// dot(p2 - p1, a1) = 0
	// dot(p2 - p1, a2) = 0

	// Expand
	// dot(t1 * a1 - s - t2 * a2, a1) = 0
	// dot(t1 * a1 - s - t2 * a2, a2) = 0

	// Expand
	// t1 - dot(s, a1) - t2 * dot(a1, a2) = 0
	// t1 * dot(a1, a2) - dot(s, a2) - t2 = 0

	// Group : a12 = dot(a1, a2), sa1 = dot(s, a1), sa2 = dot(s, a2)
	// t1       - a12 * t2 = sa1
	// a12 * t1 -       t2 = sa2

	// Solve
	// https://en.wikipedia.org/wiki/Cramer%27s_rule
	// I've flipped the signs of the numerator and denominator to give a positive determinant.
	// det = 1 - a12 * a12
	// t1 = (sa1 - a12 * sa2) / det
	// t2 = (a12 * sa1 - sa2) / det

	r3Vec3 a1 = axis;
	r3Vec3 a2 = rayAxis;
	float a12 = r3Dot( a1, a2 );

	// Ray distance to the near intersection with the infinite cylinder. Length units.
	float tr;

	float det = 1.0f - a12 * a12;
	if ( det < FLT_EPSILON )
	{
		// Solve the 2D problem of ray versus circle starting at the ray origin, where the circle is
		// the axial view of the infinite capsule cylinder. This works well when the ray origin is
		// not too far from the capsule axis.

		// Instead of a cross product, subtract the parallel part to get a perpendicular vector. Non-dimensional.
		r3Vec3 perp = r3MulSub( a2, a12, a1 );
		float perp2 = r3LengthSquared( perp );

		// Project to origin to infinite capsule axis vector onto the perpendicular vector. beta has length units.
		float beta = r3Dot( sc, perp );

		// Setup quadratic root finder.
		float gamma = sc2 - r * r;

		// Discriminant
		float disc = beta * beta - perp2 * gamma;

		// Casting away from the axis, or the perpendicular gap never closes to the radius.
		if ( beta >= 0.0f || disc < 0.0f )
		{
			return output;
		}

		// Quadratic near root. Expressed in an alternate form to avoid the (-beta - sqrt) cancellation as
		// the ray nears parallel.
		tr = gamma / ( -beta + sqrtf( disc ) );
	}
	else
	{
		// Ray and capsules axes are not parallel.

		// Closest points between the infinite ray and the infinite capsule axis.
		float invDet = 1.0f / det;
		float sa1 = u;
		float sa2 = r3Dot( s, a2 );

		float t1 = ( sa1 - a12 * sa2 ) * invDet;
		float t2 = ( a12 * sa1 - sa2 ) * invDet;

		// Closest points
		r3Vec3 p1 = r3MulSV( t1, a1 );
		r3Vec3 p2 = r3MulAdd( s, t2, a2 );

		// Vector from closest point on infinite capsule to infinite ray.
		r3Vec3 g = r3Sub( p2, p1 );

		float g2 = r3LengthSquared( g );
		if ( g2 > r * r )
		{
			// Early out: closest point on infinite ray is outside infinite cylinder.
			return output;
		}

		// Intersect the infinite ray with the infinite cylinder. Like ray versus sphere this is done
		// relative to the closest point to avoid round-off errors. Length units, not a fraction.
		// https://en.wikipedia.org/wiki/Line-cylinder_intersection
		float h = sqrtf( ( r * r - g2 ) * invDet );

		tr = t2 - h;
	}

	// Outside ray?
	if ( tr < 0.0f || input->maxFraction * rayLength < tr )
	{
		return output;
	}

	// The corresponding distance on the capsule axis. Length units.
	float tc = u + tr * a12;

	// Outside c1 end?
	if ( tc < 0.0f )
	{
		// Ray cast sphere 1.
		r3Sphere sphere = {
			.center = c1,
			.radius = r,
		};

		return r3RayCastSphere( &sphere, input );
	}

	// Outside c2 end?
	if (length < tc)
	{
		// Ray cast sphere 2.
		r3Sphere sphere = {
			.center = c2,
			.radius = r,
		};

		return r3RayCastSphere( &sphere, input );
	}

	// Hit point on capsule side, relative to c1.
	r3Vec3 p = r3MulAdd( s, tr, rayAxis );

	// Hit normal.
	r3Vec3 normal = r3MulSub( p, tc, axis );
	normal = r3Normalize( normal );

	output.point = r3Add( c1, p );
	output.normal = normal;
	output.fraction = r3ClampFloat( tr / rayLength, 0.0f, input->maxFraction );
	output.hit = true;
	return output;
}

r3CastOutput r3ShapeCastCapsule( const r3Capsule* capsule, const r3ShapeCastInput* input )
{
	r3ShapeCastPairInput pairInput;
	pairInput.proxyA = (r3ShapeProxy){ &capsule->center1, 2, capsule->radius };
	pairInput.proxyB = input->proxy;
	pairInput.transform = r3Transform_identity;
	pairInput.translationB = input->translation;
	pairInput.maxFraction = input->maxFraction;
	pairInput.canEncroach = input->canEncroach;

	r3CastOutput output = r3ShapeCast( &pairInput );
	return output;
}

int r3CollideMoverAndCapsule( r3PlaneResult* result, const r3Capsule* shape, const r3Capsule* mover )
{
	float totalRadius = mover->radius + shape->radius;

	r3SegmentDistanceResult approach = r3SegmentDistance( shape->center1, shape->center2, mover->center1, mover->center2 );

	// The normal points from the shape toward the mover.
	float distance;
	r3Vec3 normal = r3GetLengthAndNormalize( &distance, r3Sub( approach.point2, approach.point1 ) );

	if ( distance > totalRadius )
	{
		return 0;
	}

	float linearSlop = R3_LINEAR_SLOP;
	if ( distance < linearSlop )
	{
		// Deep overlap: the core segments intersect. Pick an arbitrary direction perpendicular
		// the to capsule axis.
		float moverLength;
		r3Vec3 moverAxis = r3GetLengthAndNormalize( &moverLength, r3Sub( mover->center2, mover->center1 ) );
		normal = moverLength > linearSlop ? r3Perp( moverAxis ) : r3Vec3_axisY;
		distance = 0.0f;
	}

	r3Plane plane = { normal, totalRadius - distance };
	*result = (r3PlaneResult){ plane, approach.point1, 0, 0, 0 };
	return 1;
}
