// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

typedef struct QueryResult
{
	r3ShapeId shape;
	r3Pos point;
	r3Vec3 normal;
	float fraction;
	uint64_t material;
	int count;
} QueryResult;

static r3WorldId CreateQueryWorld( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 100.0;
	def.gravityModel = r3_gravityModelOff;
	return r3CreateWorld( &def );
}

static bool RecordOverlap( r3ShapeId shape, void* context )
{
	QueryResult* result = context;
	result->shape = shape;
	result->count += 1;
	return true;
}

static float RecordShapeCast( r3ShapeId shape, r3Pos point, r3Vec3 normal, float fraction,
							  uint64_t material, int triangle, int child, void* context )
{
	MAYBE_UNUSED( triangle );
	MAYBE_UNUSED( child );
	QueryResult* result = context;
	*result = (QueryResult){ shape, point, normal, fraction, material, result->count + 1 };
	return fraction;
}

static int ContractedSphereQueryTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.userMaterialId = 93;
	r3Sphere sphere = { .radius = 1.0f };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );

	// The lab target is an ellipsoid with semiaxes .6, 1, 1. Choose a
	// surface normal and derive its support point and the probe's touching center.
	r3Vec3 n = { 0.6f, 0.8f, 0.0f };
	float support = sqrtf( 0.36f * n.x * n.x + n.y * n.y );
	r3Vec3 contact = { 0.36f * n.x / support, n.y / support, 0.0f };
	r3Vec3 zero = r3Vec3_zero;
	r3ShapeProxy probe = { &zero, 1, 0.25f };
	r3Vec3 start = r3MulAdd( contact, probe.radius + 2.0f, n );
	r3Pos origin = { start.x, start.y, start.z };
	r3Vec3 translation = r3MulSV( -4.0f, n );
	r3QueryFilter filter = r3DefaultQueryFilter();
	r3WorldTransform pose = r3Body_GetTransform( body );
	r3Vec3 point = r3Shape_GetClosestPoint( shape, r3MulAdd( contact, 0.4f, n ) );
	ENSURE( r3Distance( point, contact ) < 2e-6f );

	r3BodyCastResult hit =
		r3Body_CastShape( body, origin, &probe, translation, filter, 1.0f, false, pose );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) && hit.userMaterialId == 93 );
	ENSURE_SMALL( hit.fraction - 0.5f, 2e-6f );
	ENSURE_SMALL( hit.point.x - contact.x, 4e-4f );
	ENSURE_SMALL( hit.point.y - contact.y, 4e-4f );
	ENSURE( r3Distance( hit.normal, n ) < 2e-3f );
	ENSURE(
		!r3Body_CastShape( body, origin, &probe, translation, filter, 0.49f, false, pose ).hit );
	r3BodyCastResult initial =
		r3Body_CastShape( body, r3Pos_zero, &probe, translation, filter, 1.0f, false, pose );
	ENSURE( initial.hit && initial.fraction == 0.0f && r3LengthSquared( initial.normal ) == 0.0f );

	// Encroachment permits a touching rounded probe to slide or move away.
	r3Pos touching = { 0.85, 0.0, 0.0 };
	r3Vec3 lateral = { 0.0f, 1.0f, 0.0f };
	ENSURE( r3Body_CastShape( body, touching, &probe, lateral, filter, 1.0f, false, pose ).hit );
	ENSURE( !r3Body_CastShape( body, touching, &probe, lateral, filter, 1.0f, true, pose ).hit );
	r3Vec3 inward = { -1.0f, 0.0f, 0.0f };
	r3BodyCastResult encroaching =
		r3Body_CastShape( body, touching, &probe, inward, filter, 1.0f, true, pose );
	ENSURE( encroaching.hit );
	ENSURE_SMALL( encroaching.fraction - R3_LINEAR_SLOP, 2e-6f );
	ENSURE_SMALL( encroaching.point.x - 0.6, 2e-6 );
	probe.radius = 0.0f;
	touching.x = 0.6;
	encroaching = r3Body_CastShape( body, touching, &probe, inward, filter, 1.0f, true, pose );
	ENSURE( encroaching.hit );
	ENSURE_SMALL( encroaching.fraction - 0.6 * R3_LINEAR_SLOP, 2e-6 );
	ENSURE_SMALL( encroaching.point.x - 0.6, 2e-6 );
	probe.radius = 0.25f;

	QueryResult result = { 0 };
	r3World_CastShape( world, origin, &probe, translation, filter, RecordShapeCast, &result );
	ENSURE( result.count == 1 && R3_ID_EQUALS( result.shape, shape ) && result.material == 93 );
	ENSURE( result.fraction == hit.fraction );

	// The character sweep uses the same target geometry as the shape cast.
	r3Capsule mover = { { 0, 0, -0.25f }, { 0, 0, 0.25f }, 0.25f };
	float moverFraction = r3World_CastMover( world, (r3Pos){ -3, 0, 0 }, &mover,
											 (r3Vec3){ 6, 0, 0 }, filter, NULL, NULL );
	ENSURE_SMALL( moverFraction - 2.15f / 6.0f, 2e-6f );
	r3BodyPlaneResult plane;
	ENSURE( r3Body_CollideMover( body, &plane, 1, (r3Pos){ 0.8, 0, 0 }, &mover, filter, pose ) ==
			1 );
	ENSURE_SMALL( plane.result.plane.normal.x - 1.0f, 2e-5f );
	ENSURE_SMALL( plane.result.plane.offset - 0.05f, 2e-5f );
	ENSURE( r3Body_CollideMover( body, &plane, 1, (r3Pos){ 0.9, 0, 0 }, &mover, filter, pose ) ==
			0 );
	r3WorldTransform endPose = pose;
	endPose.p.x += 1.0;
	r3BodyTOIResult moverHit = r3Body_TimeOfImpactMover(
		body, (r3Pos){ -3, 0, 0 }, &mover, (r3Vec3){ 6, 0, 0 }, filter, pose, endPose );
	ENSURE( R3_ID_EQUALS( moverHit.shapeId, shape ) );
	ENSURE_SMALL( moverHit.fraction - 0.43f, 2e-6f );
	ENSURE_SMALL( moverHit.point.x + 0.17, 2e-6 );

	// X = .9 overlaps the rigid sphere but clears the contracted sphere plus probe.
	r3Pos x = { 0.9, 0.0, 0.0 };
	ENSURE( !r3Body_OverlapShape( body, x, &probe, filter, pose ) );
	result.count = 0;
	r3World_OverlapShape( world, x, &probe, filter, RecordOverlap, &result );
	ENSURE( result.count == 0 );
	x.x = 0.8;
	ENSURE( r3Body_OverlapShape( body, x, &probe, filter, pose ) );
	r3World_OverlapShape( world, x, &probe, filter, RecordOverlap, &result );
	ENSURE( result.count == 1 && R3_ID_EQUALS( result.shape, shape ) );
	r3World_SetContractShapes( world, false );
	x.x = 0.9;
	ENSURE( r3Body_OverlapShape( body, x, &probe, filter, pose ) );
	r3World_OverlapShape( world, x, &probe, filter, RecordOverlap, &result );
	ENSURE( result.count == 2 );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedHullQueryTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity = (r3Vec3){ 56.5685425f, 56.5685425f, 0.0f };
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3BoxHull box = r3MakeBoxHull( 3.0f, 0.1f, 0.4f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shape = r3CreateHullShape( body, &shapeDef, &box.base );
	r3QueryFilter filter = r3DefaultQueryFilter();
	r3Vec3 ends[] = { { 0.0f, 0.0f, 0.25f }, { 0.0f, 0.0f, -0.25f } };
	r3ShapeProxy probe = { ends, 2, 0.1f };

	// The proxy reaches the contracted hull outside its rigid y bounds.
	QueryResult result = { 0 };
	r3World_OverlapShape( world, (r3Pos){ 1.6, -0.4, 0.66 }, &probe, filter, RecordOverlap,
						  &result );
	ENSURE( result.count == 1 && R3_ID_EQUALS( result.shape, shape ) );
	result.count = 0;
	r3World_CastShape( world, (r3Pos){ 1.6, -0.4, 3.0 }, &probe, (r3Vec3){ 0, 0, -6 }, filter,
					   RecordShapeCast, &result );
	ENSURE( result.count == 1 && R3_ID_EQUALS( result.shape, shape ) );
	ENSURE_SMALL( result.fraction - 2.25f / 6.0f, 2e-6f );
	ENSURE_SMALL( result.point.z - 0.4, 2e-6f );
	ENSURE_SMALL( result.normal.z - 1.0f, 2e-4f );

	r3WorldTransform pose = {
		.p = { 0.0, 0.0, 5.0 },
		.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 0.0f, 1.0f }, 0.5f * R3_PI ),
	};
	ENSURE( r3Body_OverlapShape( body, (r3Pos){ -0.4, 1.6, 5.66 }, &probe, filter, pose ) );
	r3BodyCastResult hit = r3Body_CastShape( body, (r3Pos){ -0.4, 1.6, 8.0 }, &probe,
											 (r3Vec3){ 0, 0, -6 }, filter, 1.0f, false, pose );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
	ENSURE_SMALL( hit.point.z - 5.4, 2e-6f );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedCapsuleAndCompoundQueryTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Capsule capsule = { { -2.0f, -1.0f, 0.0f }, { -2.0f, 1.0f, 0.0f }, 0.5f };
	r3ShapeId capsuleId = r3CreateCapsuleShape( body, &shapeDef, &capsule );
	r3Sphere sphere = { { 4.0f, 0.0f, 0.0f }, 0.5f };
	r3CreateSphereShape( body, &shapeDef, &sphere );

	r3QueryFilter filter = r3DefaultQueryFilter();
	r3Vec3 zero = r3Vec3_zero;
	r3ShapeProxy probe = { &zero, 1, 0.25f };
	r3Pos start = { -3.0, 0.5, 0.0 };
	r3Vec3 translation = { 6.0f, 0.0f, 0.0f };
	r3WorldTransform pose = r3Body_GetTransform( body );
	r3BodyCastResult hit =
		r3Body_CastShape( body, start, &probe, translation, filter, 1.0f, false, pose );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, capsuleId ) );
	ENSURE_SMALL( hit.point.x + 1.5, 2e-6f );
	ENSURE_SMALL( hit.fraction - 1.25f / 6.0f, 2e-6f );
	r3Vec3 closest;
	float coreDistance = r3Body_GetClosestPoint( body, &closest, (r3Vec3){ -2.0f, 0.5f, 0.0f } );
	ENSURE_SMALL( closest.x + 1.2f, 2e-6f );
	ENSURE_SMALL( coreDistance - 0.8f, 2e-6f );
	r3DestroyWorld( world );
	return 0;
}

static int GammaCeilingShapeCastTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .radius = 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( body, &shapeDef, &sphere );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 100.0f, 0.0f, 0.0f } );
	r3Vec3 zero = r3Vec3_zero;
	r3ShapeProxy probe = { &zero, 1, 0.0f };
	r3QueryFilter filter = r3DefaultQueryFilter();
	r3WorldTransform pose = r3Body_GetTransform( body );
	r3BodyCastResult hit =
		r3Body_CastShape( body, (r3Pos){ -1.0, 0.0, 0.0 }, &probe, (r3Vec3){ 2.0f, 0.0f, 0.0f },
						  filter, 1.0f, false, pose );
	ENSURE( hit.hit );
	ENSURE_SMALL( hit.point.x + 1e-6, 1e-8 );
	ENSURE_SMALL( hit.fraction - 0.4999995, 1e-7 );
	ENSURE_SMALL( hit.normal.x + 1.0f, 1e-6f );

	// An off-center chord of the near-degenerate ellipsoid is narrower again.
	hit = r3Body_CastShape( body, (r3Pos){ -1.0, 0.6, 0.0 }, &probe, (r3Vec3){ 2.0f, 0.0f, 0.0f },
							filter, 1.0f, false, pose );
	ENSURE( hit.hit );
	ENSURE_SMALL( hit.point.x + 8e-7, 1e-8 );
	ENSURE_SMALL( hit.fraction - 0.4999996, 1e-7 );
	ENSURE_SMALL( hit.normal.y - 7.5e-7, 2e-7 );

	// An exactly tangent point sweep still reports the surface normal, even
	// when the distance tolerance is comparable to the width near the tip.
	r3Vec3 localPoint = { 0.0f, 0.75f, 0.0f };
	probe.points = &localPoint;
	hit = r3Body_CastShape( body, (r3Pos){ -1.0, 0.25, 0.0 }, &probe, (r3Vec3){ 2.0f, 0.0f, 0.0f },
							filter, 1.0f, false, pose );
	ENSURE( hit.hit );
	ENSURE_SMALL( hit.fraction - 0.5f, 1e-7f );
	ENSURE_SMALL( hit.point.y - 1.0, 1e-7 );
	ENSURE_SMALL( hit.normal.y - 1.0f, 1e-6f );
	r3DestroyWorld( world );
	return 0;
}

#if defined( RBOX3D_DOUBLE_PRECISION )
static int LargeWorldShapeCastTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 1300000840.1877172, -1199999605.6170733, 1100000783.0992239 };
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { .radius = 0.25f };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );

	// A rounded world-float box center moves this oblique cast off the leaf.
	r3Vec3 translation = { 274.070618f, -151.679672f, -103.27916f };
	const double centerFraction = 0.82695206800799448;
	r3Pos center = bodyDef.position;
	r3Pos origin = { center.x - centerFraction * translation.x,
					 center.y - centerFraction * translation.y,
					 center.z - centerFraction * translation.z };
	r3Vec3 zero = r3Vec3_zero;
	r3ShapeProxy probe = { &zero, 1, 0.0f };
	r3QueryFilter filter = r3DefaultQueryFilter();
	r3BodyCastResult bodyHit = r3Body_CastShape( body, origin, &probe, translation, filter, 1.0f,
												 false, r3Body_GetTransform( body ) );
	ENSURE( bodyHit.hit && R3_ID_EQUALS( bodyHit.shapeId, shape ) );
	double vx = translation.x / 0.6;
	double speed = sqrt( vx * vx + (double)translation.y * translation.y +
						 (double)translation.z * translation.z );
	double expected = centerFraction - sphere.radius / speed;
	ENSURE_SMALL( bodyHit.fraction - expected, 2e-7 );

	QueryResult result = { 0 };
	r3World_CastShape( world, origin, &probe, translation, filter, RecordShapeCast, &result );
	ENSURE( result.count == 1 && R3_ID_EQUALS( result.shape, shape ) );
	ENSURE( result.fraction == bodyHit.fraction );
	r3DestroyWorld( world );
	return 0;
}
#endif

static int ContractedSensorEventTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.position.x = 0.9;
	r3BodyId sensorBody = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.enableSensorEvents = true;
	shapeDef.isSensor = true;
	r3Sphere sensorSphere = { .radius = 0.15f };
	r3ShapeId sensor = r3CreateSphereShape( sensorBody, &shapeDef, &sensorSphere );

	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId visitorBody = r3CreateBody( world, &bodyDef );
	shapeDef.isSensor = false;
	r3Sphere visitorSphere = { .radius = 1.0f };
	r3ShapeId visitor = r3CreateSphereShape( visitorBody, &shapeDef, &visitorSphere );

	r3World_SetContractShapes( world, false );
	r3World_Step( world, 0.0001f, 1 );
	r3SensorEvents events = r3World_GetSensorEvents( world );
	ENSURE( events.beginCount == 1 && events.endCount == 0 );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].sensorShapeId, sensor ) );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].visitorShapeId, visitor ) );

	r3World_SetContractShapes( world, true );
	r3World_Step( world, 0.0001f, 1 );
	events = r3World_GetSensorEvents( world );
	ENSURE( events.beginCount == 0 && events.endCount == 1 );
	ENSURE( R3_ID_EQUALS( events.endEvents[0].visitorShapeId, visitor ) );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedSensorSweepCase( int sensorType )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId sensorBody = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.isSensor = true;
	shapeDef.enableSensorEvents = true;
	r3Sphere sphere = { .radius = 0.15f };
	r3MeshData* mesh = NULL;
	r3HeightFieldData* field = NULL;
	r3ShapeId sensor;
	if ( sensorType == 1 )
	{
		r3Vec3 vertices[] = { { 0, -3, -3 }, { 0, 3, -3 }, { 0, -3, 3 }, { 0, 3, 3 } };
		int32_t indices[] = { 0, 1, 2, 3, 2, 1 };
		r3MeshDef meshDef = {
			.vertices = vertices,
			.stride = sizeof( r3Vec3 ),
			.indices = indices,
			.vertexCount = 4,
			.triangleCount = 2,
		};
		mesh = r3CreateMesh( &meshDef, NULL, 0 );
		ENSURE( mesh != NULL );
		sensor = r3CreateMeshShape( sensorBody, &shapeDef, mesh, r3Vec3_one );
	}
	else if ( sensorType == 2 )
	{
		float heights[25] = { 0 };
		uint8_t materials[16] = { 0 };
		r3HeightFieldDef fieldDef = {
			.heights = heights,
			.materialIndices = materials,
			.scale = r3Vec3_one,
			.countX = 5,
			.countZ = 5,
			.globalMaximumHeight = 1.0f,
		};
		field = r3CreateHeightField( &fieldDef );
		ENSURE( field != NULL );
		sensor = r3CreateHeightFieldShape( sensorBody, &shapeDef, field );
	}
	else
	{
		sensor = r3CreateSphereShape( sensorBody, &shapeDef, &sphere );
	}

	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -4.0;
	bodyDef.linearVelocity.x = 80.0f;
	if ( field != NULL )
	{
		bodyDef.position = (r3Pos){ 1.5, -4.0, 1.5 };
		bodyDef.linearVelocity = (r3Vec3){ 0.0f, 80.0f, 0.0f };
	}
	r3BodyId visitorBody = r3CreateBody( world, &bodyDef );
	shapeDef.isSensor = false;
	r3Capsule capsule = { { 0, -0.5f, 0 }, { 0, 0.5f, 0 }, 0.5f };
	r3ShapeId visitor = r3CreateCapsuleShape( visitorBody, &shapeDef, &capsule );
	r3World_Step( world, 0.1f, 1 );
	r3Pos end = r3Body_GetPosition( visitorBody );
	ENSURE_SMALL( ( field != NULL ? end.y : end.x ) - 4.0, 2e-5 );
	r3SensorEvents events = r3World_GetSensorEvents( world );
	ENSURE( events.beginCount == 1 );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].sensorShapeId, sensor ) );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].visitorShapeId, visitor ) );
	r3World_Step( world, 0.1f, 1 );
	ENSURE( r3World_GetSensorEvents( world ).endCount == 1 );
	r3DestroyWorld( world );
	if ( mesh != NULL )
	{
		r3DestroyMesh( mesh );
	}
	if ( field != NULL )
	{
		r3DestroyHeightField( field );
	}
	return 0;
}

static int ContractedSensorSweepTest( void )
{
	for ( int sensorType = 0; sensorType < 3; ++sensorType )
	{
		ENSURE( ContractedSensorSweepCase( sensorType ) == 0 );
	}
	return 0;
}

static int MovingSensorRelativeSweepTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.position.x = -4.0;
	bodyDef.linearVelocity.x = 40.0f;
	r3BodyId sensorBody = r3CreateBody( world, &bodyDef );
	bodyDef.position.x = 4.0;
	bodyDef.linearVelocity.x = -40.0f;
	r3BodyId visitorBody = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.enableSensorEvents = true;
	shapeDef.isSensor = true;
	r3Sphere sphere = { .radius = 0.25f };
	r3ShapeId sensor = r3CreateSphereShape( sensorBody, &shapeDef, &sphere );
	shapeDef.isSensor = false;
	r3ShapeId visitor = r3CreateSphereShape( visitorBody, &shapeDef, &sphere );

	r3World_Step( world, 0.2f, 1 );
	ENSURE( r3Body_GetPosition( sensorBody ).x > 3.0f &&
			r3Body_GetPosition( visitorBody ).x < -3.0f );
	r3SensorEvents events = r3World_GetSensorEvents( world );
	ENSURE( events.beginCount == 1 && events.endCount == 0 );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].sensorShapeId, sensor ) );
	ENSURE( R3_ID_EQUALS( events.beginEvents[0].visitorShapeId, visitor ) );
	r3World_Step( world, 0.1f, 1 );
	ENSURE( r3World_GetSensorEvents( world ).endCount == 1 );
	r3DestroyWorld( world );
	return 0;
}

static int TightContractionBoundsTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Capsule capsule = {
		.center1 = { 0.0f, -2.0f, 0.0f }, .center2 = { 0.0f, 2.0f, 0.0f }, .radius = 0.5f };
	r3ShapeId shape = r3CreateCapsuleShape( body, &shapeDef, &capsule );
	r3AABB bounds = r3World_GetBounds( world );
	// The projected capsule endpoints reach at most one unit across x.
	// The remaining extent is the radius and the broad-phase padding.
	ENSURE( bounds.upperBound.x < 1.8f && bounds.lowerBound.x > -1.8f );
	r3Body_SetLinearVelocity( body, (r3Vec3){ -70.0f, 70.0f, 0.0f } );
	r3RayResult hit = r3World_CastRayClosest(
		world, (r3Pos){ 0.99, 1.24, 2.0 }, (r3Vec3){ 0.0f, 0.0f, -4.0f }, r3DefaultQueryFilter() );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
	r3DestroyWorld( world );
	return 0;
}

static int SensorSweepFilteringAndLifecycleTest( void )
{
	for ( int mode = 0; mode < 8; ++mode )
	{
		r3WorldId world = CreateQueryWorld();
		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId sensorBody = r3CreateBody( world, &bodyDef );
		bodyDef.type = mode < 4 ? r3_kinematicBody : r3_dynamicBody;
		int scenario = mode % 4;
		bodyDef.position.x = scenario == 2 ? -4.0f : 0.0f;
		r3BodyId visitorBody = r3CreateBody( world, &bodyDef );
		r3ShapeDef def = r3DefaultShapeDef();
		def.enableSensorEvents = true;
		def.isSensor = true;
		if ( scenario >= 2 )
		{
			def.filter.groupIndex = 1;
			def.filter.maskBits = 0;
		}
		r3Sphere sphere = { .radius = 0.25f };
		r3ShapeId sensor = r3CreateSphereShape( sensorBody, &def, &sphere );
		def.isSensor = false;
		r3ShapeId visitor = r3CreateSphereShape( visitorBody, &def, &sphere );

		bool initialOverlapReported = scenario == 1 || scenario == 3;
		if ( initialOverlapReported )
		{
			r3World_Step( world, 0.001f, 1 );
			r3SensorEvents initial = r3World_GetSensorEvents( world );
			ENSURE( initial.beginCount == 1 && initial.endCount == 0 );
			ENSURE( R3_ID_EQUALS( initial.beginEvents[0].visitorShapeId, visitor ) );
		}
		r3Body_SetLinearVelocity( visitorBody, (r3Vec3){ 40.0f, 0.0f, 0.0f } );
		r3World_Step( world, 0.2f, 1 );
		r3SensorEvents events = r3World_GetSensorEvents( world );
		if ( !initialOverlapReported )
		{
			ENSURE( events.beginCount == 1 && events.endCount == 0 );
			ENSURE( R3_ID_EQUALS( events.beginEvents[0].sensorShapeId, sensor ) );
			ENSURE( R3_ID_EQUALS( events.beginEvents[0].visitorShapeId, visitor ) );
			r3World_Step( world, 0.1f, 1 );
			events = r3World_GetSensorEvents( world );
		}
		ENSURE( events.beginCount == 0 && events.endCount == 1 );
		ENSURE( R3_ID_EQUALS( events.endEvents[0].sensorShapeId, sensor ) );
		ENSURE( R3_ID_EQUALS( events.endEvents[0].visitorShapeId, visitor ) );
		r3DestroyWorld( world );
	}
	return 0;
}

static int ObliqueCapsulePublicBoundsTest( void )
{
	r3WorldId world = CreateQueryWorld();
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity = (r3Vec3){ 63.63961f, 63.63961f, 0.0f };
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Capsule capsule = { { -4.0f, 0.0f, 0.0f }, { 4.0f, 0.0f, 0.0f }, 0.2f };
	r3ShapeId shape = r3CreateCapsuleShape( body, &shapeDef, &capsule );
	r3RayResult hit = r3World_CastRayClosest( world, (r3Pos){ 2.8, -1.1, 2.0 }, (r3Vec3){ 0, 0, -4 },
											  r3DefaultQueryFilter() );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
	ENSURE( r3Shape_GetAABB( shape ).lowerBound.y < hit.point.y );
	ENSURE( r3Body_ComputeAABB( body ).lowerBound.y < hit.point.y );

	r3Body_SetLinearVelocity( body, (r3Vec3){ 63.63961f, -63.63961f, 0 } );
	hit = r3World_CastRayClosest( world, (r3Pos){ 2.8, 1.1, 2.0 }, (r3Vec3){ 0, 0, -4 }, r3DefaultQueryFilter() );
	ENSURE( hit.hit && r3Shape_GetAABB( shape ).upperBound.y > hit.point.y );
	ENSURE( r3Body_ComputeAABB( body ).upperBound.y > hit.point.y );
	r3World_SetContractShapes( world, false );
	ENSURE( r3Shape_GetAABB( shape ).upperBound.y < 0.25f );
	ENSURE( r3Body_ComputeAABB( body ).upperBound.y < 0.25f );
	r3DestroyWorld( world );
	return 0;
}

int RelativisticQueryTest( void )
{
	RUN_SUBTEST( ContractedSphereQueryTest );
	RUN_SUBTEST( TightContractionBoundsTest );
	RUN_SUBTEST( ObliqueCapsulePublicBoundsTest );
	RUN_SUBTEST( ContractedSensorEventTest );
	RUN_SUBTEST( ContractedSensorSweepTest );
	RUN_SUBTEST( MovingSensorRelativeSweepTest );
	RUN_SUBTEST( SensorSweepFilteringAndLifecycleTest );
	RUN_SUBTEST( ContractedHullQueryTest );
	RUN_SUBTEST( ContractedCapsuleAndCompoundQueryTest );
	RUN_SUBTEST( GammaCeilingShapeCastTest );
#if defined( RBOX3D_DOUBLE_PRECISION )
	RUN_SUBTEST( LargeWorldShapeCastTest );
#endif
	return 0;
}
