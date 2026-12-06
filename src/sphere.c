// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Dirk Gregorius contributed portions of this code

#include "math_internal.h"
#include "shape.h"

#include "rebox3d/base.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

r3MassData r3ComputeSphereMass( const r3Sphere* shape, float density )
{
	r3Vec3 center = shape->center;
	float radius = shape->radius;

	float volume = 4.0f / 3.0f * R3_PI * radius * radius * radius;
	float mass = volume * density;
	float ixx = 0.4f * mass * radius * radius;

	r3MassData out;
	out.mass = mass;
	out.center = center;

	// Inertia about the center of mass
	out.inertia = r3MakeDiagonalMatrix( ixx, ixx, ixx );
	return out;
}

r3AABB r3ComputeSphereAABB( const r3Sphere* shape, r3Transform transform )
{
	r3Vec3 center = r3TransformPoint( transform, shape->center );
	float radius = shape->radius;
	r3Vec3 extent = { radius, radius, radius };
	return ( r3AABB ){ r3Sub( center, extent ), r3Add( center, extent ) };
}

r3AABB r3ComputeSweptSphereAABB( const r3Sphere* shape, r3Transform xf1, r3Transform xf2 )
{
	r3Vec3 r = { shape->radius, shape->radius, shape->radius };
	r3Vec3 center1 = r3TransformPoint( xf1, shape->center );
	r3Vec3 center2 = r3TransformPoint( xf2, shape->center );
	return ( r3AABB ){ r3Sub( r3Min( center1, center2 ), r ), r3Add( r3Max( center1, center2 ), r ) };
}

bool r3OverlapSphere( const r3Sphere* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	r3DistanceInput input;
	input.proxyA = ( r3ShapeProxy ){ &shape->center, 1, shape->radius };
	input.proxyB = *proxy;
	input.transform = r3InvMulTransforms( shapeTransform, r3Transform_identity );
	input.useRadii = true;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
	return output.distance < R3_OVERLAP_SLOP;
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
r3CastOutput r3RayCastSphere(const r3Sphere* shape, const r3RayCastInput* input )
{
	R3_ASSERT( r3IsValidRay( input ) );
	r3CastOutput output = { 0 };

	r3Vec3 p = shape->center;

	// Shift ray so sphere center is the origin
	r3Vec3 s = r3Sub( input->origin, p );

	float r = shape->radius;
	float rr = r * r;

	float length;
	r3Vec3 d = r3GetLengthAndNormalize( &length, input->translation );
	if ( length == 0.0f )
	{
		// zero length ray

		if ( r3LengthSquared( s ) < rr )
		{
			// initial overlap
			output.point = input->origin;
			output.hit = true;
		}

		return output;
	}

	// Find closest point on ray to origin

	// solve: dot(s + t * d, d) = 0
	float t = -r3Dot( s, d );

	// c is the closest point on the line to the origin
	r3Vec3 c = r3MulAdd( s, t, d );

	float cc = r3Dot( c, c );

	if ( cc > rr )
	{
		// closest point is outside the sphere
		return output;
	}

	// Pythagoras
	float h = sqrtf( rr - cc );

	float fraction = t - h;

	if ( fraction < 0.0f || input->maxFraction * length < fraction )
	{
		// intersection is point outside the range of the ray segment

		if ( r3LengthSquared( s ) < rr )
		{
			// initial overlap
			output.point = input->origin;
			output.hit = true;
		}

		return output;
	}

	r3Vec3 hitPoint = r3MulAdd( s, fraction, d );

	output.fraction = fraction / length;

	if ( output.fraction > input->maxFraction )
	{
		r3Log( "sphere input fraction = %g, output fraction = %g", input->maxFraction, output.fraction );
		output.fraction = input->maxFraction;
	}

	output.normal = r3Normalize( hitPoint );
	output.point = r3MulAdd( p, shape->radius, output.normal );
	output.hit = true;

	return output;
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
// This will do interior hits.
r3CastOutput r3RayCastHollowSphere( const r3Sphere* sphere, const r3RayCastInput* input )
{
	r3Vec3 p = sphere->center;

	r3CastOutput output = { 0 };

	// Shift ray so sphere center is the origin
	r3Vec3 s = r3Sub( input->origin, p );
	r3Vec3 d = r3Normalize( input->translation );

	// Find closest point on ray to origin

	// solve: dot(s + t * d, d) = 0
	float t = -r3Dot( s, d );

	// c is the closest point on the line to the origin
	r3Vec3 c = r3MulAdd( s, t, d );

	float cc = r3Dot( c, c );
	float r = sphere->radius;
	float rr = r * r;

	if ( cc > rr )
	{
		// closest point is outside the sphere
		return output;
	}

	// Pythagoras
	float h = sqrtf( rr - cc );

	float fraction = t - h;

	if ( fraction < 0.0f )
	{
		fraction = t + h;
	}

	if ( fraction < 0.0f )
	{
		// behind the ray
		return output;
	}

	if (fraction > input->maxFraction)
	{
		return output;
	}

	r3Vec3 hitPoint = r3MulAdd( s, fraction, d );

	output.fraction = fraction;
	output.normal = r3Normalize( hitPoint );
	output.point = r3MulAdd( p, sphere->radius, output.normal );
	output.hit = true;

	return output;
}

r3CastOutput r3ShapeCastSphere( const r3Sphere* sphere, const r3ShapeCastInput* input )
{
	r3ShapeCastPairInput pairInput;
	pairInput.proxyA = ( r3ShapeProxy ){ &sphere->center, 1, sphere->radius };
	pairInput.proxyB = input->proxy;
	pairInput.transform = r3Transform_identity;
	pairInput.translationB = input->translation;
	pairInput.maxFraction = input->maxFraction;
	pairInput.canEncroach = input->canEncroach;

	r3CastOutput output = r3ShapeCast( &pairInput );
	return output;
}

int r3CollideMoverAndSphere( r3PlaneResult* result, const r3Sphere* shape, const r3Capsule* mover )
{
	float totalRadius = mover->radius + shape->radius;
	r3Vec3 closest = r3PointToSegmentDistance( mover->center1, mover->center2, shape->center );

	// The normal points from the sphere toward the mover.
	float distance;
	r3Vec3 normal = r3GetLengthAndNormalize( &distance, r3Sub( closest, shape->center ) );

	if ( distance > totalRadius )
	{
		return 0;
	}

	float linearSlop = R3_LINEAR_SLOP;
	if ( distance < linearSlop )
	{
		// Deep overlap: the mover axis passes through the sphere center, so no
		// direction is preferred. Push perpendicular to the mover axis.
		float length;
		r3Vec3 axis = r3GetLengthAndNormalize( &length, r3Sub( mover->center2, mover->center1 ) );
		normal = length > linearSlop ? r3Perp( axis ) : r3Vec3_axisY;
		distance = 0.0f;
	}

	r3Plane plane = { normal, totalRadius - distance };
	*result = (r3PlaneResult){ plane, shape->center, 0, 0, 0 };
	return 1;
}
