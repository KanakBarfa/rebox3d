// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

static r3WorldDef RayWorldDef( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 100.0;
	def.gravityModel = r3_gravityModelOff;
	return def;
}

typedef struct RayCallbackResult
{
	int count;
	r3ShapeId shapeId;
	uint64_t materialId;
	float fraction;
} RayCallbackResult;

static float RecordRayHit( r3ShapeId shape, r3Pos point, r3Vec3 normal, float fraction,
						   uint64_t material, int triangle, int child, void* context )
{
	MAYBE_UNUSED( point );
	MAYBE_UNUSED( normal );
	MAYBE_UNUSED( triangle );
	MAYBE_UNUSED( child );
	RayCallbackResult* result = context;
	result->count += 1;
	result->shapeId = shape;
	result->materialId = material;
	result->fraction = fraction;
	return fraction;
}

static int SphereRayAtSpeed( float speed, r3Pos center )
{
	r3WorldDef def = RayWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = center;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.userMaterialId = 789;
	r3Sphere sphere = { .radius = 1.0f };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );
	r3Body_SetLinearVelocity( body, (r3Vec3){ speed, 0.0f, 0.0f } );

	double beta = speed / def.speedOfLight;
	double shortRadius = beta < 1.0 ? sqrt( 1.0 - beta * beta ) : 1.0 / def.maxGamma;
	const double height = 0.6;
	double entry = -shortRadius * sqrt( 1.0 - height * height );
	r3Vec3 normal = r3Normalize( (r3Vec3){ entry / ( shortRadius * shortRadius ), height, 0.0 } );
	r3Pos origin = { center.x - 8.0, center.y + height, center.z };
	r3Vec3 translation = { 16.0f, 0.0f, 0.0f };
	float fraction = (float)( ( 8.0 + entry ) / 16.0 );
	r3QueryFilter filter = r3DefaultQueryFilter();

	r3WorldCastOutput shapeHit = r3Shape_RayCast( shape, origin, translation );
	ENSURE( shapeHit.hit );
	ENSURE_SMALL( shapeHit.fraction - fraction, 2e-7 );
	ENSURE_SMALL( (double)shapeHit.point.x - center.x - entry, 2e-7 );
	ENSURE( r3Length( r3Sub( shapeHit.normal, normal ) ) < 2e-6f );

	r3WorldTransform pose = r3Body_GetTransform( body );
	r3BodyCastResult bodyHit = r3Body_CastRay( body, origin, translation, filter, 1.0f, pose );
	ENSURE( bodyHit.hit && R3_ID_EQUALS( bodyHit.shapeId, shape ) &&
			bodyHit.userMaterialId == 789 );
	ENSURE_SMALL( (double)bodyHit.point.x - shapeHit.point.x, 2e-7 );
	ENSURE( !r3Body_CastRay( body, origin, translation, filter, 0.4f, pose ).hit );

	r3RayResult worldHit = r3World_CastRayClosest( world, origin, translation, filter );
	ENSURE( worldHit.hit && R3_ID_EQUALS( worldHit.shapeId, shape ) &&
			worldHit.userMaterialId == 789 );
	ENSURE_SMALL( (double)worldHit.point.x - shapeHit.point.x, 2e-7 );
	ENSURE( r3Length( r3Sub( worldHit.normal, normal ) ) < 2e-6f );

	RayCallbackResult callback = { 0 };
	r3World_CastRay( world, origin, translation, filter, RecordRayHit, &callback );
	ENSURE( callback.count == 1 && R3_ID_EQUALS( callback.shapeId, shape ) );
	ENSURE( callback.materialId == 789 && callback.fraction == worldHit.fraction );

	// Closest world rays ignore an initial overlap. Direct shape and body casts
	// retain the rest-space sphere routine's initial-overlap convention.
	r3WorldCastOutput inside = r3Shape_RayCast( shape, center, translation );
	ENSURE( inside.hit && inside.fraction == 0.0f );
	ENSURE( !r3World_CastRayClosest( world, center, translation, filter ).hit );

	r3World_SetContractShapes( world, false );
	worldHit = r3World_CastRayClosest( world, origin, translation, filter );
	ENSURE( worldHit.hit );
	ENSURE_SMALL( (double)worldHit.point.x - center.x + sqrt( 1.0 - height * height ), 1e-6 );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedSphereRayTest( void )
{
	ENSURE( SphereRayAtSpeed( 0.0f, r3Pos_zero ) == 0 );
	ENSURE( SphereRayAtSpeed( 80.0f, r3Pos_zero ) == 0 );
	ENSURE( SphereRayAtSpeed( 100.0f, r3Pos_zero ) == 0 );
#if defined( RBOX3D_DOUBLE_PRECISION )
	ENSURE( SphereRayAtSpeed( 100.0f, (r3Pos){ 1e9, -1e9, 1e9 } ) == 0 );
#endif
	return 0;
}

static int ContractedHullProxyTest( void )
{
	for ( int i = 0; i < 2; ++i )
	{
		r3WorldDef def = RayWorldDef();
		if ( i == 0 )
		{
			def.relativityMode = r3_relativityOff;
		}
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = i == 0 ? r3_dynamicBody : r3_kinematicBody;
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull box = r3MakeBoxHull( 3.0f, 0.1f, 0.4f );
		r3ShapeId shape = r3CreateHullShape( body, &shapeDef, &box.base );

		// The hit's lab y = -.4 lies outside the rigid box and its fat proxy.
		// Inverse contraction maps the ray to rest-space x=2, y=0.
		r3Pos origin = { 1.6, -0.4, 3.0 };
		r3Vec3 translation = { 0.0f, 0.0f, -6.0f };
		r3QueryFilter filter = r3DefaultQueryFilter();
		ENSURE( !r3World_CastRayClosest( world, origin, translation, filter ).hit );
		if ( i == 0 )
		{
			r3World_SetRelativityMode( world, r3_relativitySpecial );
		}
		float component = (float)( 80.0 / sqrt( 2.0 ) );
		r3Body_SetLinearVelocity( body, (r3Vec3){ component, component, 0.0f } );

		r3RayResult hit = r3World_CastRayClosest( world, origin, translation, filter );
		ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
		ENSURE_SMALL( hit.point.z - 0.4, 1e-6 );
		ENSURE_SMALL( hit.normal.z - 1.0, 1e-6 );

		// Refit after ordinary motion and exercise a caller-supplied pose.
		r3World_Step( world, 0.125f, 2 );
		r3Pos p = r3Body_GetPosition( body );
		r3Pos shifted = { p.x + origin.x, p.y + origin.y, p.z + origin.z };
		ENSURE( r3World_CastRayClosest( world, shifted, translation, filter ).hit );
		r3WorldTransform queryPose = {
			.p = { 0.0, 0.0, 5.0 },
			.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 0.0f, 1.0f }, 0.5f * R3_PI ),
		};
		origin = (r3Pos){ -0.4, 1.6, 8.0 };
		r3BodyCastResult movedHit =
			r3Body_CastRay( body, origin, translation, filter, 1.0f, queryPose );
		ENSURE( movedHit.hit && R3_ID_EQUALS( movedHit.shapeId, shape ) );
		ENSURE_SMALL( movedHit.point.z - 5.4, 1e-6 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int EditedMassCenterRayTest( void )
{
	r3WorldDef def = RayWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearVelocity.y = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { .radius = 1.0f };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );

	r3Pos origin = { -3.0, 3.2, 0.0 };
	r3Vec3 translation = { 6.0f, 0.0f, 0.0f };
	r3QueryFilter filter = r3DefaultQueryFilter();
	ENSURE( !r3World_CastRayClosest( world, origin, translation, filter ).hit );

	// Moving only the center of contraction moves the lab sphere center from
	// 0 to 8 + .6 (0 - 8) on y, outside the previous broad-phase envelope.
	r3MassData mass = r3Body_GetMassData( body );
	mass.center.y = 8.0f;
	r3Body_SetMassData( body, mass );
	r3RayResult hit = r3World_CastRayClosest( world, origin, translation, filter );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
	ENSURE_SMALL( hit.point.x + 1.0, 1e-6 );
	r3DestroyWorld( world );
	return 0;
}

#if defined( RBOX3D_DOUBLE_PRECISION )
static int ObliqueLargeWorldRayTest( void )
{
	r3WorldDef def = RayWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 1300000411.1629725, -1199999906.4359963, 1100000182.1621656 };
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { .radius = 0.25f };
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );

	// This ray passes through the center, but narrowing its oblique origin
	// to float displaces the broad-phase segment enough to miss the leaf.
	r3Vec3 translation = { -123.115471f, 96.2291718f, 87.3584213f };
	r3Pos center = bodyDef.position;
	r3Pos origin = {
		center.x - 0.75 * translation.x,
		center.y - 0.75 * translation.y,
		center.z - 0.75 * translation.z,
	};
	double scaledX = translation.x / 0.6;
	double expected =
		0.75 - sphere.radius / sqrt( scaledX * scaledX + (double)translation.y * translation.y +
									 (double)translation.z * translation.z );
	r3RayResult hit = r3World_CastRayClosest( world, origin, translation, r3DefaultQueryFilter() );
	ENSURE( hit.hit && R3_ID_EQUALS( hit.shapeId, shape ) );
	ENSURE_SMALL( hit.fraction - expected, 2e-7 );
	r3DestroyWorld( world );
	return 0;
}
#endif

static float ClipFirstRayHit( r3ShapeId shape, r3Pos point, r3Vec3 normal, float fraction,
							  uint64_t material, int triangle, int child, void* context )
{
	RayCallbackResult* result = context;
	float clip = result->count == 0 ? fraction : 1.0f;
	RecordRayHit( shape, point, normal, fraction, material, triangle, child, result );
	return clip;
}

static int RayClipAcrossTreesTest( void )
{
	r3WorldDef def = RayWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	const float positions[] = { 0.0f, -5.0f, 5.0f };
	for ( int i = 0; i < ARRAY_COUNT( positions ); ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = (r3BodyType)i;
		bodyDef.position.x = positions[i];
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( body, &shapeDef, &sphere );
	}
	RayCallbackResult result = { 0 };
	r3World_CastRay( world, (r3Pos){ -10.0, 0.0, 0.0 }, (r3Vec3){ 20.0f, 0.0f, 0.0f },
					 r3DefaultQueryFilter(), ClipFirstRayHit, &result );
	// Continuing after the nearer kinematic hit preserves the clip requested
	// at the static hit, so the farther dynamic shape stays outside the ray.
	ENSURE( result.count == 2 );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedRuntimeCompoundRayTest( void )
{
	r3WorldDef def = RayWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.userMaterialId = 1234;
	r3Capsule capsule = { { 4.0f, -1.0f, 0.0f }, { 4.0f, 1.0f, 0.0f }, 0.5f };
	r3ShapeId capsuleId = r3CreateCapsuleShape( body, &shapeDef, &capsule );
	shapeDef.baseMaterial.userMaterialId = 5678;
	r3Sphere sphere = { .center = { -4.0f, 0.0f, 0.0f }, .radius = 1.0f };
	r3ShapeId sphereId = r3CreateSphereShape( body, &shapeDef, &sphere );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 80.0f, 0.0f, 0.0f } );
	r3Pos center = r3Body_GetWorldCenter( body );

	// Both children contract about the shared mass center. Isolate each one
	// with a ray whose transverse component is perpendicular to the boost.
	const float centers[] = { 4.0f, -4.0f };
	const float radii[] = { 0.5f, 1.0f };
	const uint64_t materials[] = { 1234, 5678 };
	r3ShapeId shapes[] = { capsuleId, sphereId };
	for ( int i = 0; i < ARRAY_COUNT( shapes ); ++i )
	{
		r3Pos origin = { center.x + 0.6 * ( centers[i] - center.x ), 0.0, 4.0 };
		r3Vec3 translation = { 0.0f, 0.0f, -8.0f };
		r3QueryFilter filter = r3DefaultQueryFilter();
		r3RayResult worldHit = r3World_CastRayClosest( world, origin, translation, filter );
		ENSURE( worldHit.hit && R3_ID_EQUALS( worldHit.shapeId, shapes[i] ) );
		ENSURE( worldHit.userMaterialId == materials[i] );
		ENSURE_SMALL( worldHit.point.z - radii[i], 2e-6 );
		ENSURE_SMALL( worldHit.normal.z - 1.0f, 1e-6 );
	}

	r3Body_Disable( body );
	r3Pos origin = { center.x + 0.6 * ( 4.0 - center.x ), 0.0, 4.0 };
	r3Vec3 translation = { 0.0f, 0.0f, -8.0f };
	ENSURE( !r3World_CastRayClosest( world, origin, translation, r3DefaultQueryFilter() ).hit );
	r3DestroyWorld( world );
	return 0;
}

int RelativisticRayTest( void )
{
	RUN_SUBTEST( ContractedSphereRayTest );
	RUN_SUBTEST( ContractedHullProxyTest );
	RUN_SUBTEST( ContractedRuntimeCompoundRayTest );
	RUN_SUBTEST( EditedMassCenterRayTest );
	RUN_SUBTEST( RayClipAcrossTreesTest );
#if defined( RBOX3D_DOUBLE_PRECISION )
	RUN_SUBTEST( ObliqueLargeWorldRayTest );
#endif
	return 0;
}
