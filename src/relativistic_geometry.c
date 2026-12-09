// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_geometry.h"

#include "aabb.h"
#include "body.h"
#include "physics_world.h"
#include "shape.h"

static bool r3UsesContractedRays( const r3World* world, const r3Body* body, const r3Shape* shape )
{
	// Runtime compounds consist of the individual convex shapes on a body.
	return world->relativityMode == r3_relativitySpecial && body->type != r3_staticBody &&
		   ( shape->type == r3_sphereShape || shape->type == r3_capsuleShape ||
			 shape->type == r3_hullShape );
}

r3Contraction r3GetBodyContraction( const r3World* world, const r3Body* body, const r3BodySim* sim )
{
	r3Contraction contraction = { .inverseGamma = 1.0 };
	if ( world->relativityMode == r3_relativitySpecial && world->contractShapes &&
		 body->type != r3_staticBody )
	{
		r3Vec3d momentum = r3SpatialMomentum( sim->momentum );
		double magnitude = r3Length3d( momentum );
		if ( magnitude > 0.0 )
		{
			double c = world->speedOfLight;
			contraction.axis = r3Scale3d( 1.0 / magnitude, momentum );
			contraction.inverseGamma = r3BodyMomentumMass( body, sim, c ) * c / sim->momentum.w;
		}
	}
	return contraction;
}

r3Vec3d r3ApplyContraction( r3Contraction contraction, r3Vec3d vector )
{
	double axial = r3Dot3d( contraction.axis, vector );
	return r3Add3d( vector,
					r3Scale3d( ( contraction.inverseGamma - 1.0 ) * axial, contraction.axis ) );
}

static r3Vec3d r3MulMatrix3d( r3Matrix3 rotation, r3Vec3d v )
{
	return r3Add3d( r3Scale3d( v.x, r3ToVec3d( rotation.cx ) ),
					r3Add3d( r3Scale3d( v.y, r3ToVec3d( rotation.cy ) ),
							 r3Scale3d( v.z, r3ToVec3d( rotation.cz ) ) ) );
}

static bool r3ClipRestRay( r3AABB bounds, r3Vec3d origin, r3Vec3d translation, double* start,
						   double* end )
{
	const double lo[] = { bounds.lowerBound.x, bounds.lowerBound.y, bounds.lowerBound.z };
	const double hi[] = { bounds.upperBound.x, bounds.upperBound.y, bounds.upperBound.z };
	const double p[] = { origin.x, origin.y, origin.z };
	const double d[] = { translation.x, translation.y, translation.z };
	for ( int i = 0; i < 3; ++i )
	{
		// Leave enough room outside the surface for the float ray kernels to
		// distinguish an entry from a ray starting on the boundary.
		double pad = 32.0 * FLT_EPSILON * fmax( fabs( lo[i] ), fabs( hi[i] ) ) +
					 16.0 * DBL_EPSILON * fmax( fabs( p[i] ), fabs( d[i] * *end ) );
		double lower = lo[i] - pad;
		double upper = hi[i] + pad;
		if ( d[i] == 0.0 )
		{
			if ( p[i] < lower || p[i] > upper )
			{
				return false;
			}
			continue;
		}

		double a = ( lower - p[i] ) / d[i];
		double b = ( upper - p[i] ) / d[i];
		*start = fmax( *start, fmin( a, b ) );
		*end = fmin( *end, fmax( a, b ) );
		if ( *start > *end )
		{
			return false;
		}
	}
	return true;
}

static r3WorldCastOutput r3LiftRayHit( r3CastOutput output, r3Pos point )
{
	return (r3WorldCastOutput){
		.normal = output.normal,
		.point = point,
		.fraction = output.fraction,
		.iterations = output.iterations,
		.triangleIndex = output.triangleIndex,
		.childIndex = output.childIndex,
		.materialIndex = output.materialIndex,
		.hit = output.hit,
	};
}

static bool r3IsCurrentPose( r3WorldTransform pose, const r3BodySim* sim )
{
	r3WorldTransform current = sim->transform;
	return pose.p.x == current.p.x && pose.p.y == current.p.y && pose.p.z == current.p.z &&
		   pose.q.v.x == current.q.v.x && pose.q.v.y == current.q.v.y &&
		   pose.q.v.z == current.q.v.z && pose.q.s == current.q.s;
}

r3WorldCastOutput r3RayCastBodyShape( const r3World* world, const r3Body* body,
									  const r3BodySim* sim, const r3Shape* shape,
									  const r3WorldTransform* poseOverride, r3Pos rayOrigin,
									  r3Vec3 translation, float maxFraction )
{
	r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
	r3Contraction contraction = { .inverseGamma = 1.0 };
	if ( r3UsesContractedRays( world, body, shape ) )
	{
		contraction = r3GetBodyContraction( world, body, sim );
	}
	if ( contraction.inverseGamma == 1.0 )
	{
		r3RayCastInput input = { r3Vec3_zero, translation, maxFraction };
		r3CastOutput output =
			r3RayCastShape( shape, r3ToRelativeTransform( pose, rayOrigin ), &input );
		return r3LiftRayHit( output, r3OffsetPos( rayOrigin, output.point ) );
	}

	r3Matrix3 rotation = r3MakeMatrixFromQuat( pose.q );
	r3Matrix3 inverseRotation = r3Transpose( rotation );
	r3Vec3d localCenter = r3ToVec3d( sim->localCenter );
	bool useStoredCenter = poseOverride == NULL || r3IsCurrentPose( pose, sim );
	r3Pos reference = useStoredCenter ? sim->center : pose.p;
	r3Vec3d fromCenter = { (double)rayOrigin.x - reference.x, (double)rayOrigin.y - reference.y,
						   (double)rayOrigin.z - reference.z };
	if ( !useStoredCenter )
	{
		fromCenter = r3Sub3d( fromCenter, r3MulMatrix3d( rotation, localCenter ) );
	}

	// Inverting the projection expands the component along the lab velocity.
	// Apply it in double precision directly, without inverting a float matrix.
	r3Contraction inverse = { contraction.axis, 1.0 / contraction.inverseGamma };
	r3Vec3d restOrigin = r3Add3d(
		localCenter, r3MulMatrix3d( inverseRotation, r3ApplyContraction( inverse, fromCenter ) ) );
	r3Vec3d restTranslation =
		r3MulMatrix3d( inverseRotation, r3ApplyContraction( inverse, r3ToVec3d( translation ) ) );

	// At high gamma, a short lab ray can map to a very long rest-space ray.
	// Clip it in double before passing a reparameterized segment to the float kernels.
	double start = 0.0;
	double end = maxFraction;
	r3AABB bounds = r3ComputeShapeAABB( shape, r3Transform_identity );
	if ( !r3ClipRestRay( bounds, restOrigin, restTranslation, &start, &end ) )
	{
		return (r3WorldCastOutput){ 0 };
	}
	r3Vec3d clippedOrigin = {
		fma( start, restTranslation.x, restOrigin.x ),
		fma( start, restTranslation.y, restOrigin.y ),
		fma( start, restTranslation.z, restOrigin.z ),
	};
	r3RayCastInput input = { r3Vec3From3d( clippedOrigin ),
							 r3Vec3From3d( r3Scale3d( end - start, restTranslation ) ), 1.0f };
	r3CastOutput output = r3RayCastShape( shape, r3Transform_identity, &input );
	if ( output.hit )
	{
		double fraction = start + ( end - start ) * output.fraction;
		output.fraction = (float)fraction;
		// C is symmetric, so normals map through C^-1 R and must be renormalized.
		r3Vec3d normal =
			r3ApplyContraction( inverse, r3MulMatrix3d( rotation, r3ToVec3d( output.normal ) ) );
		double length = r3Length3d( normal );
		if ( length > 0.0 )
		{
			output.normal = r3Vec3From3d( r3Scale3d( 1.0 / length, normal ) );
		}
		r3Pos point = {
			fma( fraction, translation.x, rayOrigin.x ),
			fma( fraction, translation.y, rayOrigin.y ),
			fma( fraction, translation.z, rayOrigin.z ),
		};
		return r3LiftRayHit( output, point );
	}
	return (r3WorldCastOutput){ 0 };
}

static float r3RoundRayBound( double value, bool upper )
{
	float bound = (float)value;
	return ( upper ? bound < value : bound > value )
			   ? nextafterf( bound, upper ? INFINITY : -INFINITY )
			   : bound;
}

r3AABB r3ExpandShapeRayBounds( const r3World* world, const r3Body* body, const r3BodySim* sim,
							   const r3Shape* shape, r3AABB rigidBounds )
{
	if ( !r3UsesContractedRays( world, body, shape ) )
	{
		return rigidBounds;
	}
	if ( shape->type == r3_sphereShape && shape->sphere.center.x == sim->localCenter.x &&
		 shape->sphere.center.y == sim->localCenter.y &&
		 shape->sphere.center.z == sim->localCenter.z )
	{
		// A centered sphere contracts inside its rigid bounds.
		return rigidBounds;
	}

	r3Pos center = sim->center;
	r3Vec3d extent = {
		fmax( center.x - (double)rigidBounds.lowerBound.x,
			  (double)rigidBounds.upperBound.x - center.x ),
		fmax( center.y - (double)rigidBounds.lowerBound.y,
			  (double)rigidBounds.upperBound.y - center.y ),
		fmax( center.z - (double)rigidBounds.lowerBound.z,
			  (double)rigidBounds.upperBound.z - center.z ),
	};
	double radius = r3Length3d( extent );
	// For an offset x and any unit axis n, the component of x - n(n·x)
	// is in [(x_i - |x|)/2, (x_i + |x|)/2]. Finite contractions lie
	// between x and that projection. This envelope survives velocity edits.
	return (r3AABB){
		{ r3RoundRayBound( 0.5 * ( rigidBounds.lowerBound.x + (double)center.x - radius ), false ),
		  r3RoundRayBound( 0.5 * ( rigidBounds.lowerBound.y + (double)center.y - radius ), false ),
		  r3RoundRayBound( 0.5 * ( rigidBounds.lowerBound.z + (double)center.z - radius ),
						   false ) },
		{ r3RoundRayBound( 0.5 * ( rigidBounds.upperBound.x + (double)center.x + radius ), true ),
		  r3RoundRayBound( 0.5 * ( rigidBounds.upperBound.y + (double)center.y + radius ), true ),
		  r3RoundRayBound( 0.5 * ( rigidBounds.upperBound.z + (double)center.z + radius ), true ) },
	};
}

void r3RefreshBodyRayBounds( r3World* world, const r3Body* body, const r3BodySim* sim )
{
	if ( world->relativityMode != r3_relativitySpecial || body->type == r3_staticBody ||
		 body->setIndex == r3_disabledSet )
	{
		return;
	}

	for ( int shapeId = body->headShapeId; shapeId != R3_NULL_INDEX; )
	{
		r3Shape* shape = world->shapes.data + shapeId;
		r3AABB* fat = world->fatAABBs.data + shapeId;
		r3AABB bounds = r3ExpandShapeRayBounds( world, body, sim, shape, shape->aabb );
		if ( shape->proxyKey != R3_NULL_INDEX && !r3AABB_Contains( *fat, bounds ) )
		{
			*fat = r3AABB_Inflate( bounds, shape->aabbMargin );
			r3BroadPhase_MoveProxy( &world->broadPhase, shape->proxyKey, *fat );
		}
		shapeId = shape->nextShapeId;
	}
}
