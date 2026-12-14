// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_geometry.h"

#include "aabb.h"
#include "arena_allocator.h"
#include "body.h"
#include "distance.h"
#include "hull.h"
#include "manifold.h"
#include "physics_world.h"
#include "shape.h"

static bool r3UsesContractedQueries( const r3World* world, const r3Body* body,
									 const r3Shape* shape )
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

static r3WorldCastOutput r3LiftCastHit( r3CastOutput output, r3Pos point )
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

static r3Pos r3QueryCenterReference( const r3BodySim* sim, const r3WorldTransform* poseOverride,
									 r3Matrix3 rotation, r3Vec3d* centerOffset )
{
	if ( poseOverride == NULL || r3IsCurrentPose( *poseOverride, sim ) )
	{
		*centerOffset = (r3Vec3d){ 0 };
		return sim->center;
	}
	*centerOffset = r3MulMatrix3d( rotation, r3ToVec3d( sim->localCenter ) );
	return poseOverride->p;
}

static r3Vec3d r3QueryOriginFromCenter( r3Pos origin, r3Pos centerReference, r3Vec3d centerOffset )
{
	r3Vec3d offset = { (double)origin.x - centerReference.x, (double)origin.y - centerReference.y,
					   (double)origin.z - centerReference.z };
	return r3Sub3d( offset, centerOffset );
}

static r3WorldCastOutput r3CastContractedRay( const r3Shape* shape, r3Contraction contraction,
											  r3Matrix3 rotation, r3Vec3d localCenter,
											  r3Vec3d fromCenter, r3Pos rayOrigin,
											  r3Vec3 originOffset, r3Vec3 translation,
											  float maxFraction )
{
	r3Matrix3 inverseRotation = r3Transpose( rotation );
	fromCenter = r3Add3d( fromCenter, r3ToVec3d( originOffset ) );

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
			fma( fraction, translation.x, rayOrigin.x ) + originOffset.x,
			fma( fraction, translation.y, rayOrigin.y ) + originOffset.y,
			fma( fraction, translation.z, rayOrigin.z ) + originOffset.z,
		};
		return r3LiftCastHit( output, point );
	}
	return (r3WorldCastOutput){ 0 };
}

r3WorldCastOutput r3RayCastBodyShape( const r3World* world, const r3Body* body,
									  const r3BodySim* sim, const r3Shape* shape,
									  const r3WorldTransform* poseOverride, r3Pos rayOrigin,
									  r3Vec3 translation, float maxFraction )
{
	r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
	r3Contraction contraction = { .inverseGamma = 1.0 };
	if ( r3UsesContractedQueries( world, body, shape ) )
	{
		contraction = r3GetBodyContraction( world, body, sim );
	}
	if ( contraction.inverseGamma == 1.0 )
	{
		r3RayCastInput input = { r3Vec3_zero, translation, maxFraction };
		r3CastOutput output =
			r3RayCastShape( shape, r3ToRelativeTransform( pose, rayOrigin ), &input );
		return r3LiftCastHit( output, r3OffsetPos( rayOrigin, output.point ) );
	}

	r3Matrix3 rotation = r3MakeMatrixFromQuat( pose.q );
	r3Vec3d centerOffset;
	r3Pos centerReference = r3QueryCenterReference( sim, poseOverride, rotation, &centerOffset );
	r3Vec3d fromCenter = r3QueryOriginFromCenter( rayOrigin, centerReference, centerOffset );
	return r3CastContractedRay( shape, contraction, rotation, r3ToVec3d( sim->localCenter ),
								fromCenter, rayOrigin, r3Vec3_zero, translation, maxFraction );
}

typedef struct r3ConvexQuery
{
	r3LabConvex target;
	r3ShapeProxy proxy;
	r3Pos centerReference;
	r3Vec3d centerOffset;
	r3Vec3d originFromCenter;
	r3Vec3d offset;
} r3ConvexQuery;

static bool r3MakeConvexQuery( r3ConvexQuery* query, const r3World* world, const r3Body* body,
							   const r3BodySim* sim, const r3Shape* shape,
							   const r3WorldTransform* poseOverride, r3Pos origin,
							   const r3ShapeProxy* proxy )
{
	if ( !r3UsesContractedQueries( world, body, shape ) )
	{
		return false;
	}

	r3Contraction contraction = r3GetBodyContraction( world, body, sim );
	if ( contraction.inverseGamma == 1.0 )
	{
		return false;
	}

	r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
	r3Matrix3 rotation = r3MakeMatrixFromQuat( pose.q );
	r3Vec3d centerOffset;
	r3Pos centerReference = r3QueryCenterReference( sim, poseOverride, rotation, &centerOffset );
	r3Vec3d fromCenter = r3QueryOriginFromCenter( origin, centerReference, centerOffset );
	*query = (r3ConvexQuery){
		.target = { r3MakeShapeProxy( shape ), contraction, rotation,
					r3ToVec3d( sim->localCenter ) },
		.proxy = *proxy,
		.centerReference = centerReference,
		.centerOffset = centerOffset,
		.originFromCenter = fromCenter,
		.offset = fromCenter,
	};
	return true;
}

static r3Vec3d r3GetProxySupportPoint( const r3ShapeProxy* proxy, r3Vec3d direction )
{
	R3_ASSERT( proxy->count > 0 );
	r3Vec3d first = r3ToVec3d( proxy->points[0] );
	int best = 0;
	double maxProjection = 0.0;
	for ( int i = 1; i < proxy->count; ++i )
	{
		double projection = r3Dot3d( r3Sub3d( r3ToVec3d( proxy->points[i] ), first ), direction );
		if ( projection > maxProjection )
		{
			maxProjection = projection;
			best = i;
		}
	}
	return r3ToVec3d( proxy->points[best] );
}

static r3Vec3d r3LabToRestDirection( const r3LabConvex* convex, r3Vec3d direction )
{
	return r3MulMatrix3d( r3Transpose( convex->rotation ),
						  r3ApplyContraction( convex->contraction, direction ) );
}

static r3Vec3d r3RestToLabOffset( const r3LabConvex* convex, r3Vec3d offset )
{
	return r3ApplyContraction( convex->contraction, r3MulMatrix3d( convex->rotation, offset ) );
}

static r3Vec3d r3SupportLabConvex( const r3LabConvex* convex, r3Vec3d direction )
{
	// The support direction transforms by the transpose. Apply rounding in
	// rest space so its lab-space image is an ellipsoid.
	r3Vec3d restDirection = r3LabToRestDirection( convex, direction );
	r3Vec3d rest =
		r3Sub3d( r3GetProxySupportPoint( &convex->proxy, restDirection ), convex->localCenter );
	if ( convex->proxy.radius > 0.0f )
	{
		rest = r3Add3d(
			rest, r3Scale3d( convex->proxy.radius / r3Length3d( restDirection ), restDirection ) );
	}
	return r3RestToLabOffset( convex, rest );
}

r3LabConvex r3MakeLabConvex( const r3World* world, const r3Body* body, const r3BodySim* sim,
							 const r3Shape* shape, r3Quat rotation )
{
	return (r3LabConvex){ r3MakeShapeProxy( shape ), r3GetBodyContraction( world, body, sim ),
						  r3MakeMatrixFromQuat( rotation ), r3ToVec3d( sim->localCenter ) };
}

typedef struct r3LabConvexPair
{
	const r3LabConvex* a;
	const r3LabConvex* b;
	r3Vec3d position;
} r3LabConvexPair;

static r3SupportPair r3SupportLabPair( const void* context, r3Vec3d direction )
{
	const r3LabConvexPair* pair = context;
	return (r3SupportPair){ r3SupportLabConvex( pair->a, r3Scale3d( -1.0, direction ) ),
							r3Add3d( pair->position, r3SupportLabConvex( pair->b, direction ) ) };
}

static r3SupportDistanceResult r3DistanceLabPair( const r3LabConvexPair* pair, double tolerance )
{
	double length = r3Length3d( pair->position );
	r3Vec3d axis =
		length > 0.0 ? r3Scale3d( -1.0 / length, pair->position ) : (r3Vec3d){ 1.0, 0.0, 0.0 };
	return r3SupportDistance( r3SupportLabPair, pair, axis, tolerance );
}

r3LabConvex r3LabConvexInShapeFrame( r3LabConvex convex )
{
	convex.contraction.axis =
		r3MulMatrix3d( r3Transpose( convex.rotation ), convex.contraction.axis );
	double length = r3Length3d( convex.contraction.axis );
	if ( length > 0.0 )
	{
		convex.contraction.axis = r3Scale3d( 1.0 / length, convex.contraction.axis );
	}
	convex.rotation = r3Mat3_identity;
	return convex;
}

static r3TriangleFeature r3ClassifyLabTrianglePoint( const r3Vec3 vertices[3], r3Vec3d point )
{
	r3Vec3d a = r3ToVec3d( vertices[0] );
	r3Vec3d ab = r3Sub3d( r3ToVec3d( vertices[1] ), a );
	r3Vec3d ac = r3Sub3d( r3ToVec3d( vertices[2] ), a );
	r3Vec3d ap = r3Sub3d( point, a );
	r3Vec3d n = r3Cross3d( ab, ac );
	double areaSquared = r3Dot3d( n, n );
	double v = r3Dot3d( r3Cross3d( ap, ac ), n ) / areaSquared;
	double w = r3Dot3d( r3Cross3d( ab, ap ), n ) / areaSquared;
	bool uZero = 1.0 - v - w <= 1.0e-5;
	bool vZero = v <= 1.0e-5;
	bool wZero = w <= 1.0e-5;
	if ( wZero )
	{
		return vZero ? r3_featureVertex1 : ( uZero ? r3_featureVertex2 : r3_featureEdge1 );
	}
	if ( vZero )
	{
		return uZero ? r3_featureVertex3 : r3_featureEdge3;
	}
	return uZero ? r3_featureEdge2 : r3_featureTriangleFace;
}

void r3CollideLabTriangle( r3LocalManifold* manifold, const r3Vec3 vertices[3],
						   const r3LabConvex* convex, r3Vec3 localCentroid, float maxSeparation )
{
	r3Vec3 faceNormal = r3MakeNormalFromPoints( vertices[0], vertices[1], vertices[2] );
	r3Vec3d relativeCentroid = r3Sub3d( r3ToVec3d( localCentroid ), convex->localCenter );
	r3Vec3d centroid =
		r3Add3d( convex->localCenter, r3ApplyContraction( convex->contraction, relativeCentroid ) );
	if ( r3LengthSquared( faceNormal ) == 0.0f ||
		 r3Dot3d( r3ToVec3d( faceNormal ), r3Sub3d( centroid, r3ToVec3d( vertices[0] ) ) ) < 0.0 )
	{
		return;
	}

	r3LabConvex triangle = { .proxy = { vertices, 3, 0.0f },
							 .contraction = { .inverseGamma = 1.0 },
							 .rotation = r3Mat3_identity };
	r3LabConvexPair pair = { &triangle, convex, convex->localCenter };
	double tolerance = 1.0e-9 * r3GetLengthUnitsPerMeter();
	r3SupportDistanceResult distance = r3DistanceLabPair( &pair, tolerance );
	if ( distance.distance > maxSeparation )
	{
		return;
	}
	if ( distance.distance <= tolerance )
	{
		if ( !r3SupportPenetration( r3SupportLabPair, &pair, 1.0e-4 * R3_LINEAR_SLOP, &distance ) )
		{
			return;
		}
	}
	else
	{
		distance.separation = distance.distance;
	}
	r3Vec3 normal = r3Vec3From3d( distance.normal );
	if ( r3Dot( normal, faceNormal ) < 0.0f )
	{
		return;
	}
	manifold->normal = normal;
	manifold->feature = r3ClassifyLabTrianglePoint( vertices, distance.witness.a );
	manifold->squaredDistance = (float)( distance.distance * distance.distance );
	manifold->points[0] = (r3LocalManifoldPoint){
		.point =
			r3Vec3From3d( r3Scale3d( 0.5, r3Add3d( distance.witness.a, distance.witness.b ) ) ),
		.separation = (float)distance.separation,
		.pair = { 128, (uint8_t)manifold->feature, 128, 0 },
	};
	manifold->pointCount = 1;
}

bool r3OverlapLabConvexPair( const r3LabConvex* a, const r3LabConvex* b, r3Vec3d centerDifference )
{
	r3LabConvexPair pair = { a, b, centerDifference };
	return r3DistanceLabPair( &pair, 1.0e-6 * R3_OVERLAP_SLOP ).distance < R3_OVERLAP_SLOP;
}

bool r3LabConvexPairSeparated( const r3LabConvex* a, const r3LabConvex* b,
							   r3Vec3d centerDifference )
{
	r3LabConvexPair pair = { a, b, centerDifference };
	double units = r3GetLengthUnitsPerMeter();
	return r3DistanceLabPair( &pair, 1.0e-12 * units ).distance > 8.0e-8 * units;
}

static r3LabConvexCast r3ImpactFromLabOverlap( const r3LabConvex* a, const r3LabConvex* b,
											   r3Vec3d offset, r3Vec3d velocity )
{
	r3LabConvexPair pair = { a, b, offset };
	double units = r3GetLengthUnitsPerMeter();
	r3SupportDistanceResult distance = r3DistanceLabPair( &pair, 1.0e-12 * units );
	if ( distance.distance > 8.0e-8 * units ||
		 !r3SupportPenetration( r3SupportLabPair, &pair, 1.0e-4 * R3_LINEAR_SLOP, &distance ) ||
		 r3Dot3d( velocity, distance.normal ) >= 0.0 )
	{
		return (r3LabConvexCast){ 0 };
	}
	r3Vec3d point = r3Scale3d( 0.5, r3Add3d( distance.witness.a, distance.witness.b ) );
	return (r3LabConvexCast){ distance.normal, point, 0.0, true };
}

r3LabConvexCast r3SweepLabConvexPairAfterKick( const r3LabConvex* a, const r3LabConvex* b,
											   r3Vec3d offset, r3Vec3d velocity, double horizon,
											   const r3Contraction* previousA,
											   const r3Contraction* previousB )
{
	r3LabConvexCast cast = r3SweepLabConvexPair( a, b, offset, velocity, horizon );
	if ( cast.hit || ( previousA == NULL && previousB == NULL ) )
	{
		return cast;
	}

	cast = r3ImpactFromLabOverlap( a, b, offset, velocity );
	if ( cast.hit )
	{
		r3LabConvex oldA = *a;
		r3LabConvex oldB = *b;
		oldA.contraction = previousA != NULL ? *previousA : a->contraction;
		oldB.contraction = previousB != NULL ? *previousB : b->contraction;
		cast.hit = r3LabConvexPairSeparated( &oldA, &oldB, offset );
	}
	return cast;
}

static r3Contraction r3RotateContraction( r3Contraction contraction, r3Matrix3 rotation )
{
	r3Vec3d axis = r3MulMatrix3d( rotation, contraction.axis );
	double length = r3Length3d( axis );
	if ( length > 0.0 )
	{
		contraction.axis = r3Scale3d( 1.0 / length, axis );
	}
	return contraction;
}

typedef struct r3SurfaceSweep
{
	r3LabConvex convex;
	r3Vec3d center;
	r3Vec3d translation;
	r3Vec3d centroidOffset;
	r3LabSurfaceCast hit;
	double horizon;
	r3Contraction beforeKick;
	r3LabSweepRotation rotation;
	bool checkKick;
	bool sensor;
} r3SurfaceSweep;

static r3SurfaceSweep r3ReframeSurfaceSweep( const r3SurfaceSweep* sweep, r3Transform transform )
{
	r3Matrix3 inverse = r3Transpose( r3MakeMatrixFromQuat( transform.q ) );
	r3SurfaceSweep local = *sweep;
	local.center = r3MulMatrix3d( inverse, r3Sub3d( sweep->center, r3ToVec3d( transform.p ) ) );
	local.translation = r3MulMatrix3d( inverse, sweep->translation );
	local.centroidOffset = r3MulMatrix3d( inverse, sweep->centroidOffset );
	local.convex.rotation = r3MulMM( inverse, sweep->convex.rotation );
	local.convex.contraction = r3RotateContraction( sweep->convex.contraction, inverse );
	if ( sweep->rotation.radius > 0.0 )
	{
		local.rotation.start = r3InvMulQuat( transform.q, sweep->rotation.start );
		local.rotation.end = r3InvMulQuat( transform.q, sweep->rotation.end );
	}
	if ( sweep->checkKick )
	{
		local.beforeKick = r3RotateContraction( sweep->beforeKick, inverse );
	}
	local.hit = (r3LabSurfaceCast){ .triangleIndex = R3_NULL_INDEX, .childIndex = R3_NULL_INDEX };
	return local;
}

static void r3SweepLabSurfaceLocal( r3SurfaceSweep* sweep, const r3Shape* surface );

static void r3TestSurfaceConvex( r3SurfaceSweep* sweep, const r3LabConvex* target,
								 int triangleIndex )
{
	r3LabConvexCast cast;
	if ( sweep->rotation.radius > 0.0 )
	{
		cast = r3SweepRotatingLabConvex( sweep->convex, target, sweep->rotation,
										 r3Scale3d( -1.0, sweep->center ), r3Scale3d( -1.0, sweep->translation ), sweep->horizon );
		cast.normal = r3Scale3d( -1.0, cast.normal );
		cast.point = r3Add3d( cast.point, r3Add3d( sweep->center, r3Scale3d( cast.time, sweep->translation ) ) );
	}
	else if ( sweep->sensor && r3OverlapLabConvexPair( target, &sweep->convex, sweep->center ) )
	{
		cast = (r3LabConvexCast){ .hit = true };
	}
	else
	{
		cast = r3SweepLabConvexPairAfterKick( target, &sweep->convex, sweep->center,
											  sweep->translation, sweep->horizon, NULL,
											  sweep->checkKick ? &sweep->beforeKick : NULL );
	}
	if ( cast.hit && ( !sweep->hit.cast.hit || cast.time < sweep->horizon ) )
	{
		sweep->hit = (r3LabSurfaceCast){ cast, triangleIndex, R3_NULL_INDEX };
		sweep->horizon = cast.time;
	}
}

static bool r3SweepLabTriangle( r3Vec3 a, r3Vec3 b, r3Vec3 c, int triangleIndex, void* data )
{
	r3SurfaceSweep* sweep = data;
	if ( !sweep->sensor )
	{
		r3Vec3d normal = r3ToVec3d( r3Cross( r3Sub( b, a ), r3Sub( c, a ) ) );
		r3Vec3d centroid = r3Add3d( sweep->center, sweep->centroidOffset );
		if ( r3Dot3d( normal, r3Sub3d( centroid, r3ToVec3d( a ) ) ) < 0.0 ||
			 ( sweep->rotation.radius == 0.0 && r3Dot3d( normal, sweep->translation ) >= 0.0 ) )
		{
			return true;
		}
	}

	r3Vec3 points[] = { a, b, c };
	r3LabConvex triangle = { .proxy = { points, 3, 0.0f },
							 .contraction = { .inverseGamma = 1.0 },
							 .rotation = r3Mat3_identity };
	r3TestSurfaceConvex( sweep, &triangle, triangleIndex );
	return !sweep->hit.cast.hit || sweep->horizon > 0.0;
}

static bool r3SweepLabCompoundChild( const r3CompoundData* compound, int index, void* data )
{
	r3SurfaceSweep* sweep = data;
	r3ChildShape child = r3GetCompoundChild( compound, index );
	r3Shape shape = { .type = child.type };
	switch ( child.type )
	{
		case r3_sphereShape:
			shape.sphere = child.sphere;
			break;
		case r3_capsuleShape:
			shape.capsule = child.capsule;
			break;
		case r3_hullShape:
			shape.hull = child.hull;
			break;
		case r3_meshShape:
			shape.mesh = child.mesh;
			break;
		default:
			R3_ASSERT( false );
			return true;
	}

	r3SurfaceSweep local = r3ReframeSurfaceSweep( sweep, child.transform );
	r3SweepLabSurfaceLocal( &local, &shape );
	if ( local.hit.cast.hit && ( !sweep->hit.cast.hit || local.hit.cast.time < sweep->horizon ) )
	{
		r3Matrix3 rotation = r3MakeMatrixFromQuat( child.transform.q );
		local.hit.cast.normal = r3MulMatrix3d( rotation, local.hit.cast.normal );
		local.hit.cast.point = r3Add3d( r3ToVec3d( child.transform.p ),
										r3MulMatrix3d( rotation, local.hit.cast.point ) );
		local.hit.childIndex = index;
		sweep->hit = local.hit;
		sweep->horizon = local.hit.cast.time;
	}
	return !sweep->hit.cast.hit || sweep->horizon > 0.0;
}

static void r3SweepLabSurfaceLocal( r3SurfaceSweep* sweep, const r3Shape* surface )
{
	if ( r3IsConvex( surface->type ) )
	{
		r3LabConvex target = { .proxy = r3MakeShapeProxy( surface ),
							   .contraction = { .inverseGamma = 1.0 },
							   .rotation = r3Mat3_identity };
		r3TestSurfaceConvex( sweep, &target, R3_NULL_INDEX );
		return;
	}

	r3Vec3d start = sweep->center;
	r3Vec3d end = r3Add3d( start, r3Scale3d( sweep->horizon, sweep->translation ) );
	r3Pos p1 = { start.x, start.y, start.z };
	r3Pos p2 = { end.x, end.y, end.z };
	r3AABB bounds = r3AABB_Union( r3ComputeLabConvexAABB( &sweep->convex, p1 ),
								  r3ComputeLabConvexAABB( &sweep->convex, p2 ) );
	if ( sweep->rotation.radius > 0.0 )
	{
		r3Vec3 displacement = r3SubPos( p2, p1 );
		r3AABB centers = { r3Min( r3Vec3_zero, displacement ), r3Max( r3Vec3_zero, displacement ) };
		bounds = r3OffsetAABB( r3AABB_Inflate( centers, (float)sweep->rotation.radius ), p1 );
	}
	bounds = r3AABB_Inflate( bounds, R3_OVERLAP_SLOP );
	switch ( surface->type )
	{
		case r3_meshShape:
			r3QueryMesh( &surface->mesh, bounds, r3SweepLabTriangle, sweep );
			break;
		case r3_heightShape:
			r3QueryHeightField( surface->heightField, bounds, r3SweepLabTriangle, sweep );
			break;
		case r3_compoundShape:
			r3QueryCompound( surface->compound, bounds, r3SweepLabCompoundChild, sweep );
			break;
		default:
			R3_ASSERT( false );
			break;
	}
}

r3LabSurfaceCast r3SweepLabSurface( const r3Shape* surface, r3Quat rotation,
									const r3LabConvex* convex, r3Vec3d start, r3Vec3d translation,
									r3Vec3 localCentroid, double horizon, bool sensor,
									const r3Contraction* beforeKick, const r3LabSweepRotation* movingRotation )
{
	r3Vec3d centroid =
		r3RestToLabOffset( convex, r3Sub3d( r3ToVec3d( localCentroid ), convex->localCenter ) );
	r3SurfaceSweep sweep = { .convex = *convex,
							 .center = start,
							 .translation = translation,
							 .centroidOffset = centroid,
							 .horizon = horizon,
							 .sensor = sensor };
	if ( beforeKick != NULL )
	{
		sweep.beforeKick = *beforeKick;
		sweep.checkKick = true;
	}
	if ( movingRotation != NULL )
	{
		sweep.rotation = *movingRotation;
	}
	r3SurfaceSweep local = r3ReframeSurfaceSweep( &sweep, (r3Transform){ r3Vec3_zero, rotation } );
	r3SweepLabSurfaceLocal( &local, surface );
	r3Matrix3 matrix = r3MakeMatrixFromQuat( rotation );
	local.hit.cast.normal = r3MulMatrix3d( matrix, local.hit.cast.normal );
	local.hit.cast.point = r3MulMatrix3d( matrix, local.hit.cast.point );
	return local.hit;
}

bool r3OverlapLabConvexWithSurface( const r3Shape* surface, r3WorldTransform transform,
									const r3LabConvex* convex, r3Pos center )
{
	r3Vec3d start = { (double)center.x - transform.p.x, (double)center.y - transform.p.y,
					  (double)center.z - transform.p.z };
	return r3SweepLabSurface( surface, transform.q, convex, start, (r3Vec3d){ 0 }, r3Vec3_zero, 0.0,
							  true, NULL, NULL )
		.cast.hit;
}

bool r3ComputeContractedManifold( r3LocalManifold* manifold, r3World* world, const r3Shape* shapeA,
								  r3WorldTransform poseA, const r3Shape* shapeB,
								  r3WorldTransform poseB, r3Arena* arena )
{
	if ( world->relativityMode != r3_relativitySpecial || !world->contractShapes )
	{
		return false;
	}
	r3Body* bodyA = world->bodies.data + shapeA->bodyId;
	r3Body* bodyB = world->bodies.data + shapeB->bodyId;
	const r3BodySim* simA = r3GetBodySim( world, bodyA );
	const r3BodySim* simB = r3GetBodySim( world, bodyB );
	r3LabConvex a = r3MakeLabConvex( world, bodyA, simA, shapeA, poseA.q );
	r3LabConvex b = r3MakeLabConvex( world, bodyB, simB, shapeB, poseB.q );
	if ( a.contraction.inverseGamma == 1.0 && b.contraction.inverseGamma == 1.0 )
	{
		return false;
	}
	if ( shapeA->type == r3_hullShape && shapeB->type == r3_hullShape &&
		 a.contraction.inverseGamma >= 1.0e-3 && b.contraction.inverseGamma >= 1.0e-3 )
	{
		// Use the native edge and face clipping routine on the affine images.
		// The support path below retains double precision for near-flat hulls.
		const r3HullData* hulls[] = { shapeA->hull, shapeB->hull };
		const r3LabConvex* shapes[] = { &a, &b };
		for ( int i = 0; i < 2; ++i )
		{
			if ( shapes[i]->contraction.inverseGamma != 1.0 )
			{
				r3LabConvex local = r3LabConvexInShapeFrame( *shapes[i] );
				r3HullData* copy = r3Bump( arena, hulls[i]->byteCount );
				r3MakeContractedHull( copy, hulls[i], &local.contraction,
									  r3Vec3From3d( local.localCenter ) );
				hulls[i] = copy;
			}
		}
		r3SATCache cache = { 0 };
		r3CollideHullsAtWidth( manifold, R3_MAX_MANIFOLD_POINTS, hulls[0], hulls[1],
							   r3InvMulWorldTransforms( poseA, poseB ), &cache, world->simdWidth );
		return true;
	}

	r3Vec3d offsetA, offsetB;
	r3Pos refA = r3QueryCenterReference( simA, &poseA, a.rotation, &offsetA );
	r3Pos refB = r3QueryCenterReference( simB, &poseB, b.rotation, &offsetB );
	r3Vec3d relative = r3Add3d( r3QueryOriginFromCenter( refB, refA, offsetA ), offsetB );
	r3LabConvexPair pair = { &a, &b, relative };
	double tolerance = 1.0e-9 * r3GetLengthUnitsPerMeter();
	r3SupportDistanceResult distance = r3DistanceLabPair( &pair, tolerance );
	if ( distance.distance > R3_SPECULATIVE_DISTANCE )
	{
		return true;
	}
	if ( distance.distance <= tolerance )
	{
		if ( !r3SupportPenetration( r3SupportLabPair, &pair, 1.0e-4 * R3_LINEAR_SLOP, &distance ) )
		{
			return false;
		}
	}
	else
	{
		distance.separation = distance.distance;
	}

	r3Matrix3 inverseRotation = r3Transpose( a.rotation );
	r3Vec3d midpoint = r3Scale3d( 0.5, r3Add3d( distance.witness.a, distance.witness.b ) );
	r3Vec3d originOffset = r3MulMatrix3d( a.rotation, a.localCenter );
	manifold->normal = r3Vec3From3d( r3MulMatrix3d( inverseRotation, distance.normal ) );
	manifold->points[0] = (r3LocalManifoldPoint){
		.point =
			r3Vec3From3d( r3MulMatrix3d( inverseRotation, r3Add3d( midpoint, originOffset ) ) ),
		.separation = (float)distance.separation,
		.pair = { 128, 0, 128, 0 },
		.triangleIndex = R3_NULL_INDEX,
	};
	manifold->pointCount = 1;
	return true;
}

r3LabConvexCast r3SweepLabConvexPair( const r3LabConvex* a, const r3LabConvex* b,
									  r3Vec3d centerDifference, r3Vec3d relativeVelocity,
									  double horizon )
{
	double speed = r3Length3d( relativeVelocity );
	if ( speed == 0.0 )
	{
		return (r3LabConvexCast){ 0 };
	}

	double tolerance = 8.0e-8 * r3GetLengthUnitsPerMeter();
	double distanceTolerance = 1.0e-12 * r3GetLengthUnitsPerMeter();
	r3LabConvexPair pair = { a, b, centerDifference };
	double time = 0.0;
	r3Vec3d normal = { 0 };
	for ( int i = 0; i < 48; ++i )
	{
		r3SupportDistanceResult distance = r3DistanceLabPair( &pair, distanceTolerance );
		if ( distance.distance <= tolerance )
		{
			if ( distance.separation > 0.99999 * distance.distance )
			{
				normal = distance.normal;
			}
			else if ( i == 0 )
			{
				// Recover the normal just before a touching start. A support
				// plane test at the start rules out deeper penetrations.
				r3LabConvexPair before = pair;
				before.position = r3Sub3d( pair.position,
										   r3Scale3d( 8.0 * tolerance / speed, relativeVelocity ) );
				normal = r3DistanceLabPair( &before, distanceTolerance ).normal;
				if ( r3Dot3d( normal, normal ) == 0.0 )
				{
					break;
				}
				r3SupportPair points = r3SupportLabPair( &pair, r3Scale3d( -1.0, normal ) );
				if ( r3Dot3d( normal, r3Sub3d( points.b, points.a ) ) < -tolerance )
				{
					break;
				}
			}
			if ( r3Dot3d( relativeVelocity, normal ) >= 0.0 )
			{
				break;
			}
			r3Vec3d point = r3Scale3d( 0.5, r3Add3d( distance.witness.a, distance.witness.b ) );
			return (r3LabConvexCast){ normal, point, time, true };
		}

		double approach = -r3Dot3d( relativeVelocity, distance.normal );
		if ( approach <= 0.0 || distance.separation <= 0.0 )
		{
			break;
		}
		double next = time + distance.separation / approach;
		if ( next > horizon || next <= time )
		{
			break;
		}
		time = next;
		normal = distance.normal;
		pair.position = (r3Vec3d){ fma( time, relativeVelocity.x, centerDifference.x ),
								   fma( time, relativeVelocity.y, centerDifference.y ),
								   fma( time, relativeVelocity.z, centerDifference.z ) };
	}
	return (r3LabConvexCast){ 0 };
}

r3LabConvexCast r3SweepRotatingLabConvex( r3LabConvex a, const r3LabConvex* b, r3LabSweepRotation rotation,
										 r3Vec3d centerDifference, r3Vec3d relativeVelocity, double horizon )
{
	double dot = fmin( fabs( r3DotQuat( rotation.start, rotation.end ) ), 1.0 );
	// The normalized quaternion lerp turns fastest at its midpoint. A lab contraction
	// can only reduce the distance that a material point travels due to that turn.
	double angularTravel = 4.0 * sqrt( ( 1.0 - dot ) / ( 1.0 + dot ) ) * rotation.radius;
	double tolerance = 8.0e-8 * r3GetLengthUnitsPerMeter();
	double distanceTolerance = 1.0e-12 * r3GetLengthUnitsPerMeter();
	r3LabConvexPair pair = { &a, b, centerDifference };
	double time = 0.0;
	r3Vec3d normal = { 0 };
	for ( int i = 0; i < 96; ++i )
	{
		r3SupportDistanceResult distance = r3DistanceLabPair( &pair, distanceTolerance );
		if ( distance.distance <= tolerance )
		{
			// The mover query ignores initial overlap.
			if ( i == 0 )
			{
				break;
			}
			if ( distance.separation > 0.99999 * distance.distance )
			{
				normal = distance.normal;
			}
			r3Vec3d point = r3Scale3d( 0.5, r3Add3d( distance.witness.a, distance.witness.b ) );
			return (r3LabConvexCast){ normal, point, time, true };
		}

		double approach = angularTravel - r3Dot3d( relativeVelocity, distance.normal );
		if ( approach <= 0.0 || distance.separation <= 0.0 )
		{
			break;
		}
		double next = time + distance.separation / approach;
		if ( next > horizon || next <= time )
		{
			break;
		}
		time = next;
		normal = distance.normal;
		a.rotation = r3MakeMatrixFromQuat( r3NLerp( rotation.start, rotation.end, (float)time ) );
		pair.position = r3Add3d( centerDifference, r3Scale3d( time, relativeVelocity ) );
	}
	return (r3LabConvexCast){ 0 };
}

static r3SupportPair r3SupportConvexQuery( const void* context, r3Vec3d direction )
{
	const r3ConvexQuery* query = context;
	r3Vec3d a = r3SupportLabConvex( &query->target, r3Scale3d( -1.0, direction ) );
	r3Vec3d b = r3Add3d( query->offset, r3Add3d( r3GetProxySupportPoint( &query->proxy, direction ),
												 r3Scale3d( query->proxy.radius, direction ) ) );
	return (r3SupportPair){ a, b };
}

static r3SupportDistanceResult r3ConvexQueryDistance( const r3ConvexQuery* query, double tolerance )
{
	r3Vec3d offset = r3Add3d( query->offset, r3ToVec3d( query->proxy.points[0] ) );
	double length = r3Length3d( offset );
	r3Vec3d axis = length > 0.0 ? r3Scale3d( -1.0 / length, offset ) : (r3Vec3d){ 1.0, 0.0, 0.0 };
	return r3SupportDistance( r3SupportConvexQuery, query, axis, tolerance );
}

int r3CollideMoverBodyShape( r3PlaneResult* planes, int capacity, const r3World* world,
							 const r3Body* body, const r3BodySim* sim, const r3Shape* shape,
							 const r3WorldTransform* poseOverride, r3Pos origin,
							 const r3Capsule* mover )
{
	if ( capacity == 0 )
	{
		return 0;
	}
	r3ShapeProxy proxy = { &mover->center1, 2, mover->radius };
	r3ConvexQuery query;
	if ( !r3MakeConvexQuery( &query, world, body, sim, shape, poseOverride, origin, &proxy ) )
	{
		r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
		return r3CollideMover( planes, capacity, shape, r3ToRelativeTransform( pose, origin ),
							   mover );
	}

	double tolerance = 1.0e-9 * r3GetLengthUnitsPerMeter();
	r3SupportDistanceResult distance = r3ConvexQueryDistance( &query, tolerance );
	if ( distance.distance > tolerance ||
		 !r3SupportPenetration( r3SupportConvexQuery, &query, 1.0e-4 * R3_LINEAR_SLOP, &distance ) )
	{
		return 0;
	}
	*planes = (r3PlaneResult){
		.plane = { r3Vec3From3d( distance.normal ), (float)-distance.separation },
		.point = r3Vec3From3d( r3Sub3d( distance.witness.a, query.originFromCenter ) ),
		.triangleIndex = R3_NULL_INDEX,
	};
	return 1;
}

bool r3OverlapBodyShape( const r3World* world, const r3Body* body, const r3BodySim* sim,
						 const r3Shape* shape, const r3WorldTransform* poseOverride, r3Pos origin,
						 const r3ShapeProxy* proxy )
{
	r3ConvexQuery query;
	if ( !r3MakeConvexQuery( &query, world, body, sim, shape, poseOverride, origin, proxy ) )
	{
		r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
		return r3OverlapShape( shape, r3ToRelativeTransform( pose, origin ), proxy );
	}

	r3SupportDistanceResult output = r3ConvexQueryDistance( &query, 1.0e-6 * R3_OVERLAP_SLOP );
	return output.distance < R3_OVERLAP_SLOP;
}

bool r3ClosestPointOnContractedShape( const r3World* world, const r3Body* body,
									  const r3BodySim* sim, const r3Shape* shape, r3Vec3 target,
									  bool useRadius, r3Vec3* point, float* distance )
{
	r3Vec3 zero = r3Vec3_zero;
	r3ShapeProxy proxy = { &zero, 1, 0.0f };
	r3Pos origin = { target.x, target.y, target.z };
	r3ConvexQuery query;
	if ( !r3MakeConvexQuery( &query, world, body, sim, shape, NULL, origin, &proxy ) )
	{
		return false;
	}
	if ( !useRadius )
	{
		query.target.proxy.radius = 0.0f;
	}

	double tolerance = 1.0e-12 * r3GetLengthUnitsPerMeter();
	r3SupportDistanceResult output = r3ConvexQueryDistance( &query, tolerance );
	*point = (r3Vec3){ sim->center.x + output.witness.a.x, sim->center.y + output.witness.a.y,
					   sim->center.z + output.witness.a.z };
	*distance = output.distance;
	return true;
}

r3WorldCastOutput r3CastBodyShape( const r3World* world, const r3Body* body, const r3BodySim* sim,
								   const r3Shape* shape, const r3WorldTransform* poseOverride,
								   r3Pos origin, const r3ShapeCastInput* input )
{
	r3ConvexQuery query;
	if ( !r3MakeConvexQuery( &query, world, body, sim, shape, poseOverride, origin,
							 &input->proxy ) )
	{
		r3WorldTransform pose = poseOverride != NULL ? *poseOverride : sim->transform;
		r3CastOutput output =
			r3ShapeCastShape( shape, r3ToRelativeTransform( pose, origin ), input );
		return r3LiftCastHit( output, r3OffsetPos( origin, output.point ) );
	}

	query.proxy.count = r3MinInt( query.proxy.count, R3_MAX_SHAPE_CAST_POINTS );
	double lengthUnits = r3GetLengthUnitsPerMeter();
	double initialTolerance = 4.0e-7 * lengthUnits;
	double tolerance = 4.0e-9 * lengthUnits;
	double distanceTolerance = 1.0e-12 * lengthUnits;
	r3SupportDistanceResult distance = r3ConvexQueryDistance( &query, distanceTolerance );
	if ( query.proxy.count == 1 && query.proxy.radius == 0.0f &&
		 distance.distance > initialTolerance )
	{
		// With no initial overlap a point sweep can use the ray kernel to
		// resolve grazing normals, even on very thin contracted targets.
		r3WorldCastOutput ray =
			r3CastContractedRay( shape, query.target.contraction, query.target.rotation,
								 query.target.localCenter, query.originFromCenter, origin,
								 query.proxy.points[0], input->translation, input->maxFraction );
		if ( ray.hit )
		{
			ray.triangleIndex = R3_NULL_INDEX;
			return ray;
		}
	}
	bool encroaching = false;
	double targetInset = 0.0;
	if ( input->canEncroach && distance.distance <= initialTolerance &&
		 ( query.proxy.radius > 0.0f || query.target.proxy.radius > 0.0f ) )
	{
		// Give a touching rounded pair a small clearance for sliding. If the
		// inset still overlaps, retain the ordinary initial-overlap result.
		r3ConvexQuery inset = query;
		float* radius =
			inset.proxy.radius > 0.0f ? &inset.proxy.radius : &inset.target.proxy.radius;
		*radius -= r3MinFloat( R3_LINEAR_SLOP, 0.5f * *radius );
		r3SupportDistanceResult insetDistance = r3ConvexQueryDistance( &inset, distanceTolerance );
		if ( insetDistance.separation > tolerance )
		{
			encroaching = true;
			targetInset = query.target.proxy.radius - inset.target.proxy.radius;
			query = inset;
			distance = insetDistance;
		}
	}

	double fraction = 0.0;
	r3Vec3d normal = { 0 };
	r3Vec3d translation = r3ToVec3d( input->translation );
	for ( int i = 0; i < 40; ++i )
	{
		double hitTolerance = i == 0 && !encroaching ? initialTolerance : tolerance;
		if ( distance.distance <= hitTolerance )
		{
			r3Vec3d point = distance.witness.a;
			if ( i == 0 )
			{
				point = r3Scale3d( 0.5, r3Add3d( point, distance.witness.b ) );
			}
			else if ( distance.separation > 0.999999 * distance.distance )
			{
				normal = distance.normal;
			}
			if ( targetInset > 0.0 )
			{
				r3Vec3d restDirection = r3LabToRestDirection( &query.target, normal );
				r3Vec3d insetOffset =
					r3Scale3d( targetInset / r3Length3d( restDirection ), restDirection );
				point = r3Add3d( point, r3RestToLabOffset( &query.target, insetOffset ) );
			}
			r3Vec3d offset = r3Add3d( query.centerOffset, point );
			return (r3WorldCastOutput){
				.normal = r3Vec3From3d( normal ),
				.point = { query.centerReference.x + offset.x, query.centerReference.y + offset.y,
						   query.centerReference.z + offset.z },
				.fraction = (float)fraction,
				.iterations = i + 1,
				.triangleIndex = R3_NULL_INDEX,
				.hit = true,
			};
		}

		// Advance to the support plane, which bounds the earliest possible hit.
		double approach = -r3Dot3d( distance.normal, translation );
		if ( approach <= 0.0 || distance.separation <= 0.0 )
		{
			break;
		}
		double next = fraction + distance.separation / approach;
		if ( ( next - input->maxFraction ) * approach > tolerance )
		{
			break;
		}
		next = fmin( next, input->maxFraction );
		if ( next <= fraction )
		{
			break;
		}
		fraction = next;
		normal = distance.normal;
		query.offset = (r3Vec3d){
			fma( fraction, input->translation.x, query.originFromCenter.x ),
			fma( fraction, input->translation.y, query.originFromCenter.y ),
			fma( fraction, input->translation.z, query.originFromCenter.z ),
		};
		distance = r3ConvexQueryDistance( &query, distanceTolerance );
	}
	return (r3WorldCastOutput){ 0 };
}

static float r3RoundQueryBound( double value, bool upper )
{
	float bound = (float)value;
	return ( upper ? bound < value : bound > value )
			   ? nextafterf( bound, upper ? INFINITY : -INFINITY )
			   : bound;
}

r3AABB r3ComputeLabConvexAABB( const r3LabConvex* convex, r3Pos center )
{
	const r3Vec3d x = { 1.0, 0.0, 0.0 };
	const r3Vec3d y = { 0.0, 1.0, 0.0 };
	const r3Vec3d z = { 0.0, 0.0, 1.0 };
	return (r3AABB){
		{ r3RoundQueryBound( center.x + r3SupportLabConvex( convex, r3Scale3d( -1.0, x ) ).x,
							 false ),
		  r3RoundQueryBound( center.y + r3SupportLabConvex( convex, r3Scale3d( -1.0, y ) ).y,
							 false ),
		  r3RoundQueryBound( center.z + r3SupportLabConvex( convex, r3Scale3d( -1.0, z ) ).z,
							 false ) },
		{ r3RoundQueryBound( center.x + r3SupportLabConvex( convex, x ).x, true ),
		  r3RoundQueryBound( center.y + r3SupportLabConvex( convex, y ).y, true ),
		  r3RoundQueryBound( center.z + r3SupportLabConvex( convex, z ).z, true ) },
	};
}

r3AABB r3ComputeShapeQueryAABB( const r3World* world, const r3Body* body, const r3BodySim* sim, const r3Shape* shape )
{
	if ( !world->contractShapes || !r3UsesContractedQueries( world, body, shape ) )
	{
		return shape->aabb;
	}
	r3LabConvex convex = r3MakeLabConvex( world, body, sim, shape, sim->transform.q );
	return r3AABB_Inflate( r3ComputeLabConvexAABB( &convex, sim->center ), R3_SPECULATIVE_DISTANCE );
}

r3AABB r3ExpandShapeQueryBounds( const r3World* world, const r3Body* body, const r3BodySim* sim,
								 const r3Shape* shape, r3AABB rigidBounds )
{
	if ( !r3UsesContractedQueries( world, body, shape ) )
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

	// For a core point x relative to the center of mass, an arbitrary
	// transverse projection has coordinate in [(x_i - |x|)/2, (x_i + |x|)/2].
	// Finite contractions interpolate from the rigid point to that projection.
	// Bound the actual core vertices instead of the corners of the rigid AABB.
	// Rounding is added separately because contraction cannot grow its radius.
	r3ShapeProxy proxy = r3MakeShapeProxy( shape );
	r3Matrix3 rotation = r3MakeMatrixFromQuat( sim->transform.q );
	r3Vec3d localCenter = r3ToVec3d( sim->localCenter );
	r3Vec3d lo = { DBL_MAX, DBL_MAX, DBL_MAX };
	r3Vec3d hi = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
	for ( int i = 0; i < proxy.count; ++i )
	{
		r3Vec3d offset =
			r3MulMatrix3d( rotation, r3Sub3d( r3ToVec3d( proxy.points[i] ), localCenter ) );
		double length = r3Length3d( offset );
		lo.x = fmin( lo.x, 0.5 * ( offset.x - length ) );
		lo.y = fmin( lo.y, 0.5 * ( offset.y - length ) );
		lo.z = fmin( lo.z, 0.5 * ( offset.z - length ) );
		hi.x = fmax( hi.x, 0.5 * ( offset.x + length ) );
		hi.y = fmax( hi.y, 0.5 * ( offset.y + length ) );
		hi.z = fmax( hi.z, 0.5 * ( offset.z + length ) );
	}

	r3Pos center = sim->center;
	double radius = proxy.radius + R3_SPECULATIVE_DISTANCE;
	r3AABB contracted = {
		{ r3RoundQueryBound( center.x + ( lo.x - radius ), false ),
		  r3RoundQueryBound( center.y + ( lo.y - radius ), false ),
		  r3RoundQueryBound( center.z + ( lo.z - radius ), false ) },
		{ r3RoundQueryBound( center.x + ( hi.x + radius ), true ),
		  r3RoundQueryBound( center.y + ( hi.y + radius ), true ),
		  r3RoundQueryBound( center.z + ( hi.z + radius ), true ) },
	};
	return r3AABB_Union( rigidBounds, contracted );
}

void r3RefreshBodyQueryBounds( r3World* world, const r3Body* body, const r3BodySim* sim )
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
		r3AABB bounds = r3ExpandShapeQueryBounds( world, body, sim, shape, shape->aabb );
		if ( shape->proxyKey != R3_NULL_INDEX && !r3AABB_Contains( *fat, bounds ) )
		{
			*fat = r3AABB_Inflate( bounds, shape->aabbMargin );
			r3BroadPhase_MoveProxy( &world->broadPhase, shape->proxyKey, *fat );
		}
		shapeId = shape->nextShapeId;
	}
}
