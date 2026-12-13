// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"

// The per-body query functions take an explicit world origin and a world body transform.
// Everything is re-centered on the origin so the float collision math stays accurate far from
// the world origin. These tests pin that framing: results come back in world space, the supplied
// transform drives the geometry (not the body's stored pose), and a large origin offset must not
// change a hit fraction or normal.
//
// CastRay and CastShape never touch the body's stored transform, so a static body at the origin
// holding local-frame shapes is enough. No step is needed for any query.

static r3WorldId CreateQueryWorld( r3BodyId* bodyId )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	*bodyId = r3CreateBody( worldId, &bodyDef );
	return worldId;
}

static r3WorldTransform IdentityAt( float x, float y, float z )
{
	return (r3WorldTransform){ .p = (r3Pos){ x, y, z }, .q = r3Quat_identity };
}

// CastRay ----------------------------------------------------------------------------------

static int CastRayHitsSphere( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Body sphere at world (5,0,0), ray straight at it along +X.
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyCastResult result =
		r3Body_CastRay( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), 1.0f, bodyTransform );

	ENSURE( result.hit );
	ENSURE( r3Shape_IsValid( result.shapeId ) );
	ENSURE_SMALL( result.fraction - 0.4f, 1e-5f );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-5f );
	ENSURE_SMALL( result.normal.y, 1e-5f );
	ENSURE_SMALL( result.normal.z, 1e-5f );

	r3Vec3 point = r3ToVec3( result.point );
	ENSURE_SMALL( point.x - 4.0f, 1e-4f );
	ENSURE_SMALL( point.y, 1e-4f );
	ENSURE_SMALL( point.z, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastRayMiss( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Ray runs parallel to the body, never reaching it.
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyCastResult result =
		r3Body_CastRay( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, (r3Vec3){ 0.0f, 10.0f, 0.0f }, r3DefaultQueryFilter(), 1.0f, bodyTransform );

	ENSURE( result.hit == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastRayClosestShape( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere nearSphere = { { 0.0f, 0.0f, 0.0f }, 1.0f };
	r3Sphere farSphere = { { 4.0f, 0.0f, 0.0f }, 1.0f };
	r3ShapeId nearId = r3CreateSphereShape( bodyId, &shapeDef, &nearSphere );
	r3CreateSphereShape( bodyId, &shapeDef, &farSphere );

	// Ray crosses both spheres; the loop must shrink maxFraction to the nearer hit.
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3BodyCastResult result =
		r3Body_CastRay( bodyId, (r3Pos){ -5.0f, 0.0f, 0.0f }, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), 1.0f, bodyTransform );

	ENSURE( result.hit );
	ENSURE( result.shapeId.index1 == nearId.index1 );
	ENSURE( result.shapeId.generation == nearId.generation );
	ENSURE_SMALL( result.fraction - 0.4f, 1e-5f );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastRayRotatedBody( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	// Local center (0,2,0) rotated +90 deg about Z lands at world (-2,0,0).
	r3Sphere sphere = { { 0.0f, 2.0f, 0.0f }, 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	r3WorldTransform bodyTransform = {
		.p = (r3Pos){ 0.0f, 0.0f, 0.0f },
		.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 0.0f, 1.0f }, 0.5f * R3_PI ),
	};
	r3BodyCastResult result =
		r3Body_CastRay( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, (r3Vec3){ -4.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), 1.0f, bodyTransform );

	ENSURE( result.hit );
	ENSURE_SMALL( result.fraction - 0.375f, 1e-5f );
	ENSURE_SMALL( result.normal.x - 1.0f, 1e-5f );

	r3Vec3 point = r3ToVec3( result.point );
	ENSURE_SMALL( point.x + 1.5f, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastRayFarFromOrigin( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Same geometry as CastRayHitsSphere shifted far from the world origin. The relative framing
	// keeps the subtraction exact, so fraction and normal must be unchanged.
	r3Pos origin = { 1.0e6f, -2.0e6f, 5.0e5f };
	r3WorldTransform bodyTransform = { .p = r3OffsetPos( origin, (r3Vec3){ 5.0f, 0.0f, 0.0f } ), .q = r3Quat_identity };
	r3BodyCastResult result =
		r3Body_CastRay( bodyId, origin, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), 1.0f, bodyTransform );

	ENSURE( result.hit );
	ENSURE_SMALL( result.fraction - 0.4f, 1e-5f );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-5f );
	ENSURE_SMALL( result.normal.y, 1e-5f );
	ENSURE_SMALL( result.normal.z, 1e-5f );

	r3DestroyWorld( worldId );
	return 0;
}

// CastShape --------------------------------------------------------------------------------

static int CastShapeHitsBox( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Sphere proxy of radius 0.5 cast along +X into a box whose front face is at world x = 4.
	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyCastResult result = r3Body_CastShape( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, &proxy, (r3Vec3){ 10.0f, 0.0f, 0.0f },
												r3DefaultQueryFilter(), 1.0f, false, bodyTransform );

	// Front face at world x = 4. The fraction carries a small shape-cast skin, the contact point
	// and normal do not.
	ENSURE( result.hit );
	ENSURE( r3Shape_IsValid( result.shapeId ) );
	ENSURE_SMALL( result.fraction - 0.35f, 1e-2f );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-4f );

	r3Vec3 hit = r3ToVec3( result.point );
	ENSURE_SMALL( hit.x - 4.0f, 1e-3f );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastShapeMiss( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyCastResult result = r3Body_CastShape( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, &proxy, (r3Vec3){ 0.0f, 10.0f, 0.0f },
												r3DefaultQueryFilter(), 1.0f, false, bodyTransform );

	ENSURE( result.hit == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastShapeRotatedBody( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	// Body sphere local center (0,2,0) rotated +90 deg about Z lands at world (-2,0,0).
	r3Sphere sphere = { { 0.0f, 2.0f, 0.0f }, 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = {
		.p = (r3Pos){ 0.0f, 0.0f, 0.0f },
		.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 0.0f, 1.0f }, 0.5f * R3_PI ),
	};
	r3BodyCastResult result = r3Body_CastShape( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, &proxy, (r3Vec3){ -4.0f, 0.0f, 0.0f },
												r3DefaultQueryFilter(), 1.0f, false, bodyTransform );

	ENSURE( result.hit );
	ENSURE_SMALL( result.fraction - 0.125f, 1e-2f );
	ENSURE_SMALL( result.normal.x - 1.0f, 1e-4f );

	r3Vec3 hit = r3ToVec3( result.point );
	ENSURE_SMALL( hit.x + 1.0f, 1e-3f );

	r3DestroyWorld( worldId );
	return 0;
}

static int CastShapeFarFromOrigin( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3Pos origin = { 1.0e6f, -2.0e6f, 5.0e5f };
	r3WorldTransform bodyTransform = { .p = r3OffsetPos( origin, (r3Vec3){ 5.0f, 0.0f, 0.0f } ), .q = r3Quat_identity };
	r3BodyCastResult result = r3Body_CastShape( bodyId, origin, &proxy, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(),
												1.0f, false, bodyTransform );

	ENSURE( result.hit );
	ENSURE_SMALL( result.fraction - 0.35f, 1e-2f );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

// OverlapShape -----------------------------------------------------------------------------

static int OverlapTrue( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Proxy sits at the box center.
	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	bool overlaps = r3Body_OverlapShape( bodyId, (r3Pos){ 5.0f, 0.0f, 0.0f }, &proxy, r3DefaultQueryFilter(), bodyTransform );

	ENSURE( overlaps );

	r3DestroyWorld( worldId );
	return 0;
}

static int OverlapFalse( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	bool overlaps = r3Body_OverlapShape( bodyId, (r3Pos){ 20.0f, 0.0f, 0.0f }, &proxy, r3DefaultQueryFilter(), bodyTransform );

	ENSURE( overlaps == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int OverlapRespectsBodyTransform( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Fixed proxy and origin: only the supplied transform decides the overlap.
	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3Pos origin = { 0.0f, 0.0f, 0.0f };

	ENSURE( r3Body_OverlapShape( bodyId, origin, &proxy, r3DefaultQueryFilter(), IdentityAt( 0.0f, 0.0f, 0.0f ) ) );
	ENSURE( r3Body_OverlapShape( bodyId, origin, &proxy, r3DefaultQueryFilter(), IdentityAt( 20.0f, 0.0f, 0.0f ) ) == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int OverlapFilter( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Vec3 point = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &point, 1, 0.5f };
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );

	// Geometry overlaps, but a zero mask rejects every category.
	r3QueryFilter filter = r3DefaultQueryFilter();
	filter.maskBits = 0;
	bool overlaps = r3Body_OverlapShape( bodyId, (r3Pos){ 0.0f, 0.0f, 0.0f }, &proxy, filter, bodyTransform );

	ENSURE( overlaps == false );

	r3DestroyWorld( worldId );
	return 0;
}

static bool CountOverlapCallback( r3ShapeId shapeId, void* context )
{
	(void)shapeId;
	*(int*)context += 1;
	return true;
}

// A baked compound keeps its tree and its child placements in the compound frame while the query
// proxy is in world space, so a compound on a turned body only answers correctly if the proxy is
// brought back into that frame first.
static int OverlapCompoundRotatedBody( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3.0f, 0.0f, 0.0f }, 0.5f }, .material = mat },
		{ .sphere = { { 3.0f, 0.0f, 0.0f }, 0.5f }, .material = mat },
	};
	r3CompoundDef compoundDef = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );

	r3Transform pose = { .p = { 10.0f, 20.0f, 30.0f }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) };

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ pose.p.x, pose.p.y, pose.p.z };
	bodyDef.rotation = pose.q;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );

	r3QueryFilter filter = r3DefaultQueryFilter();

	// Sitting on the second child, which the body pose has swung onto the +Y side
	r3Vec3 onChild = r3TransformPoint( pose, (r3Vec3){ 3.0f, 0.0f, 0.0f } );
	r3ShapeProxy hitProxy = { &onChild, 1, 0.1f };

	int hits = 0;
	r3World_OverlapShape( worldId, r3Pos_zero, &hitProxy, filter, CountOverlapCallback, &hits );
	ENSURE( hits == 1 );

	r3WorldTransform bodyTransform = { .p = bodyDef.position, .q = bodyDef.rotation };
	ENSURE( r3Body_OverlapShape( bodyId, r3Pos_zero, &hitProxy, filter, bodyTransform ) );

	// The gap between the two children stays empty
	r3Vec3 inGap = r3TransformPoint( pose, (r3Vec3){ 0.0f, 0.0f, 0.0f } );
	r3ShapeProxy gapProxy = { &inGap, 1, 0.25f };

	hits = 0;
	r3World_OverlapShape( worldId, r3Pos_zero, &gapProxy, filter, CountOverlapCallback, &hits );
	ENSURE( hits == 0 );
	ENSURE( r3Body_OverlapShape( bodyId, r3Pos_zero, &gapProxy, filter, bodyTransform ) == false );

	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );
	return 0;
}

// A box hull proxy built around a world target with a zero origin must hit the same shapes as the
// same box built at the local origin and queried with the target as origin. This is the origin
// relative equivalence the world query promises, and the pattern users reach for when they bake a
// query box with r3MakeTransformedBoxHull.
static int OverlapHullProxyEquivalence( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 10.0f, 0.0f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	r3QueryFilter filter = r3DefaultQueryFilter();

	// Overlapping target: a 10 wide query box centered on the body.
	{
		r3Vec3 offset = { 10.0f, 0.0f, 0.0f };

		r3BoxHull baked = r3MakeTransformedBoxHull( 5.0f, 5.0f, 5.0f, (r3Transform){ offset, r3Quat_identity } );
		r3ShapeProxy bakedProxy = { baked.boxPoints, baked.base.vertexCount, 0.0f };
		int bakedHits = 0;
		r3World_OverlapShape( worldId, r3Pos_zero, &bakedProxy, filter, CountOverlapCallback, &bakedHits );

		r3Pos origin = r3OffsetPos( r3Pos_zero, offset );
		r3BoxHull local = r3MakeBoxHull( 5.0f, 5.0f, 5.0f );
		r3ShapeProxy localProxy = { local.boxPoints, local.base.vertexCount, 0.0f };
		int localHits = 0;
		r3World_OverlapShape( worldId, origin, &localProxy, filter, CountOverlapCallback, &localHits );

		ENSURE( bakedHits == 1 );
		ENSURE( localHits == bakedHits );
	}

	// Clearing target: same box far from the body, both formulations agree on the miss.
	{
		r3Vec3 offset = { 100.0f, 0.0f, 0.0f };

		r3BoxHull baked = r3MakeTransformedBoxHull( 5.0f, 5.0f, 5.0f, (r3Transform){ offset, r3Quat_identity } );
		r3ShapeProxy bakedProxy = { baked.boxPoints, baked.base.vertexCount, 0.0f };
		int bakedHits = 0;
		r3World_OverlapShape( worldId, r3Pos_zero, &bakedProxy, filter, CountOverlapCallback, &bakedHits );

		r3Pos origin = r3OffsetPos( r3Pos_zero, offset );
		r3BoxHull local = r3MakeBoxHull( 5.0f, 5.0f, 5.0f );
		r3ShapeProxy localProxy = { local.boxPoints, local.base.vertexCount, 0.0f };
		int localHits = 0;
		r3World_OverlapShape( worldId, origin, &localProxy, filter, CountOverlapCallback, &localHits );

		ENSURE( bakedHits == 0 );
		ENSURE( localHits == bakedHits );
	}

	r3DestroyWorld( worldId );
	return 0;
}

// A quarter turn baked into the query hull must reach the overlap test. A long thin bar hits a body
// off the origin when aligned along X and clears it once rotated to lie along Z.
static int OverlapHullProxyRotation( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 3.0f, 0.0f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	r3QueryFilter filter = r3DefaultQueryFilter();

	// Bar long in local X, centered at the origin, reaches the body at x = 3.
	r3BoxHull aligned = r3MakeTransformedBoxHull( 4.0f, 0.3f, 0.3f, r3Transform_identity );
	r3ShapeProxy alignedProxy = { aligned.boxPoints, aligned.base.vertexCount, 0.0f };
	int alignedHits = 0;
	r3World_OverlapShape( worldId, r3Pos_zero, &alignedProxy, filter, CountOverlapCallback, &alignedHits );
	ENSURE( alignedHits == 1 );

	// Rotated a quarter turn about Y the long axis points along Z, so the bar no longer reaches x = 3.
	r3Quat q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 1.0f, 0.0f }, 0.5f * R3_PI );
	r3BoxHull turned = r3MakeTransformedBoxHull( 4.0f, 0.3f, 0.3f, (r3Transform){ r3Vec3_zero, q } );
	r3ShapeProxy turnedProxy = { turned.boxPoints, turned.base.vertexCount, 0.0f };
	int turnedHits = 0;
	r3World_OverlapShape( worldId, r3Pos_zero, &turnedProxy, filter, CountOverlapCallback, &turnedHits );
	ENSURE( turnedHits == 0 );

	r3DestroyWorld( worldId );
	return 0;
}

// CollideMover -----------------------------------------------------------------------------

static int MoverTouchesBox( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Mover core runs above the +Y face; its 0.2 radius reaches 0.1 into it.
	r3Capsule mover = { { -0.3f, 0.6f, 0.0f }, { 0.3f, 0.6f, 0.0f }, 0.2f };
	r3BodyPlaneResult planes[4];
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	int count = r3Body_CollideMover( bodyId, planes, 4, (r3Pos){ 0.0f, 0.0f, 0.0f }, &mover, r3DefaultQueryFilter(), bodyTransform );

	ENSURE( count == 1 );
	ENSURE( r3Shape_IsValid( planes[0].shapeId ) );
	ENSURE( r3IsNormalized( planes[0].result.plane.normal ) );
	ENSURE( planes[0].result.plane.normal.y > 0.99f );
	ENSURE_SMALL( planes[0].result.plane.offset - 0.1f, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverSeparated( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Capsule mover = { { -0.3f, 5.0f, 0.0f }, { 0.3f, 5.0f, 0.0f }, 0.2f };
	r3BodyPlaneResult planes[4];
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	int count = r3Body_CollideMover( bodyId, planes, 4, (r3Pos){ 0.0f, 0.0f, 0.0f }, &mover, r3DefaultQueryFilter(), bodyTransform );

	ENSURE( count == 0 );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverRotatedBody( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Rotating +90 deg about X turns the local +Y face toward world +Z. The mover sits above the
	// world +Z face, so the returned normal must come back rotated into world space.
	r3Capsule mover = { { -0.3f, 0.0f, 0.6f }, { 0.3f, 0.0f, 0.6f }, 0.2f };
	r3BodyPlaneResult planes[4];
	r3WorldTransform bodyTransform = {
		.p = (r3Pos){ 0.0f, 0.0f, 0.0f },
		.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 1.0f, 0.0f, 0.0f }, 0.5f * R3_PI ),
	};
	int count = r3Body_CollideMover( bodyId, planes, 4, (r3Pos){ 0.0f, 0.0f, 0.0f }, &mover, r3DefaultQueryFilter(), bodyTransform );

	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( planes[0].result.plane.normal ) );
	ENSURE( planes[0].result.plane.normal.z > 0.99f );
	ENSURE_SMALL( planes[0].result.plane.offset - 0.1f, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverCapacity( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	// Two spheres each touch a mover that runs between them along X at y = 0.
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere left = { { -0.4f, 0.6f, 0.0f }, 0.5f };
	r3Sphere right = { { 0.4f, 0.6f, 0.0f }, 0.5f };
	r3CreateSphereShape( bodyId, &shapeDef, &left );
	r3CreateSphereShape( bodyId, &shapeDef, &right );

	r3Capsule mover = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.2f };
	r3BodyPlaneResult planes[4];
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );

	// Capacity caps the result and prevents writing past the buffer.
	int capped = r3Body_CollideMover( bodyId, planes, 1, (r3Pos){ 0.0f, 0.0f, 0.0f }, &mover, r3DefaultQueryFilter(), bodyTransform );
	ENSURE( capped == 1 );

	int full = r3Body_CollideMover( bodyId, planes, 4, (r3Pos){ 0.0f, 0.0f, 0.0f }, &mover, r3DefaultQueryFilter(), bodyTransform );
	ENSURE( full == 2 );

	r3DestroyWorld( worldId );
	return 0;
}

// TimeOfImpactMover ------------------------------------------------------------------------

// The mover capsule is expressed in the query frame, so a core segment starting at the origin
// stands the character on the query point. Targets sit on the sweep line at y = 0.
static r3Capsule MakeStandingMover( void )
{
	return (r3Capsule){ { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.25f };
}

static int MoverTOIHitsBox( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shapeId = r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Face at x = 4.5, mover radius 0.25, so 4.25 of the 10 unit sweep is free.
	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 0.425f, 1e-2f );
	ENSURE( r3IsNormalized( result.normal ) );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-3f );

	// The result carries a shape id, so the hit shape must come back identified.
	ENSURE( r3Shape_IsValid( result.shapeId ) );
	ENSURE( result.shapeId.index1 == shapeId.index1 );
	ENSURE( result.shapeId.generation == shapeId.generation );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverTOISeparated( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Sweeping along +Y holds the X gap at 4.25 for the whole interval.
	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 0.0f, 10.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 1.0f, 1e-6f );
	ENSURE( r3Shape_IsValid( result.shapeId ) == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverTOIOverlapped( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Mover starts buried in the box, so there is no free interval to search.
	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	// Overlap should be ignored.
	ENSURE_SMALL( result.fraction - 1.0f, 1e-6f );
	ENSURE( R3_IS_NULL(result.shapeId) );

	r3DestroyWorld( worldId );
	return 0;
}

// Two shapes on the sweep line must resolve to the nearer one whatever order the shape list
// hands them to the loop. Shapes are pushed on the head of the list, so the two bodies below
// walk their shapes in opposite orders.
static int MoverTOIClosestShape( void )
{
	r3BodyId nearFirstId;
	r3WorldId worldId = CreateQueryWorld( &nearFirstId );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId nearLastId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere nearSphere = { { 5.0f, 0.0f, 0.0f }, 0.5f };
	r3Sphere farSphere = { { 9.0f, 0.0f, 0.0f }, 0.5f };

	r3ShapeId nearFirstHit = r3CreateSphereShape( nearFirstId, &shapeDef, &nearSphere );
	r3CreateSphereShape( nearFirstId, &shapeDef, &farSphere );

	r3CreateSphereShape( nearLastId, &shapeDef, &farSphere );
	r3ShapeId nearLastHit = r3CreateSphereShape( nearLastId, &shapeDef, &nearSphere );

	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3Vec3 translation = { 10.0f, 0.0f, 0.0f };

	r3BodyTOIResult nearFirst = r3Body_TimeOfImpactMover( nearFirstId, r3Pos_zero, &mover, translation, r3DefaultQueryFilter(),
														 bodyTransform, bodyTransform );
	r3BodyTOIResult nearLast = r3Body_TimeOfImpactMover( nearLastId, r3Pos_zero, &mover, translation, r3DefaultQueryFilter(),
														bodyTransform, bodyTransform );

	ENSURE_SMALL( nearFirst.fraction - 0.425f, 1e-2f );
	ENSURE( nearFirst.shapeId.index1 == nearFirstHit.index1 );

	ENSURE_SMALL( nearLast.fraction - nearFirst.fraction, 1e-4f );
	ENSURE( nearLast.shapeId.index1 == nearLastHit.index1 );

	r3DestroyWorld( worldId );
	return 0;
}

// A shape the sweep clears must not erase a hit found earlier in the list. The off path sphere
// is created first so the list hands it over last.
static int MoverTOIKeepsHitAfterMiss( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere offPath = { { 5.0f, 0.0f, 20.0f }, 0.5f };
	r3Sphere onPath = { { 5.0f, 0.0f, 0.0f }, 0.5f };
	r3CreateSphereShape( bodyId, &shapeDef, &offPath );
	r3ShapeId onPathId = r3CreateSphereShape( bodyId, &shapeDef, &onPath );

	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 0.425f, 1e-2f );
	ENSURE( result.shapeId.index1 == onPathId.index1 );

	r3DestroyWorld( worldId );
	return 0;
}

// The mover capsule points live in the query frame, so sliding both the mover and the body by
// the same offset must not move the impact.
static int MoverTOIMoverOffset( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Vec3 translation = { 10.0f, 0.0f, 0.0f };
	r3QueryFilter filter = r3DefaultQueryFilter();

	r3Capsule atOrigin = MakeStandingMover();
	r3WorldTransform transformA = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyTOIResult resultA =
		r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &atOrigin, translation, filter, transformA, transformA );

	r3Capsule offset = { { 2.0f, 0.0f, 0.0f }, { 2.0f, 1.0f, 0.0f }, 0.25f };
	r3WorldTransform transformB = IdentityAt( 7.0f, 0.0f, 0.0f );
	r3BodyTOIResult resultB = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &offset, translation, filter, transformB, transformB );

	ENSURE_SMALL( resultB.fraction - resultA.fraction, 1e-4f );
	ENSURE_SMALL( resultB.point.x - resultA.point.x - 2.0f, 1e-3f );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverTOIRotatingContractedBody( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 100.0;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.linearVelocity.x = 80.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3BoxHull bar = r3MakeBoxHull( 2.0f, 0.1f, 0.1f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shape = r3CreateHullShape( body, &shapeDef, &bar.base );
	r3WorldTransform start = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3WorldTransform end = start;
	start.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0, 0, 1 }, 0.5f * R3_PI );
	r3Capsule mover = { { 0, 0, -0.1f }, { 0, 0, 0.1f }, 0.08f };
	r3QueryFilter filter = r3DefaultQueryFilter();

	r3BodyTOIResult hit =
		r3Body_TimeOfImpactMover( body, (r3Pos){ 0.95, 0.45, 0 }, &mover, r3Vec3_zero, filter, start, end );
	ENSURE( R3_ID_EQUALS( hit.shapeId, shape ) && hit.fraction > 0.0f && hit.fraction < 1.0f );
	ENSURE_SMALL( r3Length( hit.normal ) - 1.0f, 1e-5f );
	r3Pos far = { 1.6, 0.0, 0.0 };
	r3BodyTOIResult miss = r3Body_TimeOfImpactMover( body, far, &mover, r3Vec3_zero, filter, start, end );
	ENSURE( R3_IS_NULL( miss.shapeId ) && miss.fraction == 1.0f );

	r3World_SetRelativityMode( world, r3_relativityOff );
	r3BodyTOIResult classical = r3Body_TimeOfImpactMover( body, far, &mover, r3Vec3_zero, filter, start, end );
	ENSURE( R3_ID_EQUALS( classical.shapeId, shape ) && classical.fraction > 0.0f && classical.fraction < 1.0f );
	r3DestroyWorld( world );
	return 0;
}

// A bar spinning a quarter turn about Y reaches a mover that its start pose clears.
static int MoverTOIRotatingBody( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull bar = r3MakeBoxHull( 2.0f, 0.25f, 0.25f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &bar.base );

	// Query origin puts the mover at world (0,0,2.1), just inside the swept end of the bar.
	r3Pos origin = { 0.0f, 0.0f, 2.1f };
	r3Capsule mover = MakeStandingMover();
	r3WorldTransform transform1 = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3WorldTransform transform2 = {
		.p = (r3Pos){ 0.0f, 0.0f, 0.0f },
		.q = r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 1.0f, 0.0f }, 0.5f * R3_PI ),
	};

	r3BodyTOIResult spinning =
		r3Body_TimeOfImpactMover( bodyId, origin, &mover, r3Vec3_zero, r3DefaultQueryFilter(), transform1, transform2 );

	ENSURE( 0.0f < spinning.fraction && spinning.fraction < 1.0f );

	// Holding the start pose leaves the bar along X and well clear.
	r3BodyTOIResult still =
		r3Body_TimeOfImpactMover( bodyId, origin, &mover, r3Vec3_zero, r3DefaultQueryFilter(), transform1, transform1 );

	ENSURE_SMALL( still.fraction - 1.0f, 1e-6f );
	ENSURE( R3_IS_NULL( still.shapeId ) );

	r3DestroyWorld( worldId );
	return 0;
}

// Everything is re-centered on the origin, so a huge origin must not shift the fraction and the
// hit point comes back in the origin frame.
static int MoverTOIFarFromOrigin( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Pos origin = { 1.0e6f, -2.0e6f, 5.0e5f };
	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = { .p = r3OffsetPos( origin, (r3Vec3){ 5.0f, 0.0f, 0.0f } ), .q = r3Quat_identity };
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, origin, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 0.425f, 1e-2f );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-3f );
	ENSURE_SMALL( (result.point.x - origin.x) - 4.4f, 0.5f );

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverTOIFilter( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	// Geometry is on the sweep line, but a zero mask rejects every category.
	r3Capsule mover = MakeStandingMover();
	r3QueryFilter filter = r3DefaultQueryFilter();
	filter.maskBits = 0;
	r3WorldTransform bodyTransform = IdentityAt( 5.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f }, filter,
													  bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 1.0f, 1e-6f );

	r3DestroyWorld( worldId );
	return 0;
}

// A shape the mover starts inside is skipped, but the sweep still runs against the other shapes
// on the body.
static int MoverTOIOverlapSkipsShape( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3ShapeDef shapeDef = r3DefaultShapeDef();

	r3BoxHull buried = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CreateHullShape( bodyId, &shapeDef, &buried.base );

	// Face at x = 4.5 like MoverTOIHitsBox
	r3BoxHull onPath = r3MakeOffsetBoxHull( 0.5f, 0.5f, 0.5f, (r3Vec3){ 5.0f, 0.0f, 0.0f } );
	r3ShapeId onPathId = r3CreateHullShape( bodyId, &shapeDef, &onPath.base );

	r3Capsule mover = MakeStandingMover();
	r3WorldTransform bodyTransform = IdentityAt( 0.0f, 0.0f, 0.0f );
	r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, r3Pos_zero, &mover, (r3Vec3){ 10.0f, 0.0f, 0.0f },
													  r3DefaultQueryFilter(), bodyTransform, bodyTransform );

	ENSURE_SMALL( result.fraction - 0.425f, 1e-2f );
	ENSURE( result.shapeId.index1 == onPathId.index1 );
	ENSURE_SMALL( result.normal.x + 1.0f, 1e-3f );

	r3DestroyWorld( worldId );
	return 0;
}

static float RandomFloat( uint32_t* seed, float lower, float upper )
{
	uint32_t x = *seed;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*seed = x;
	float unit = (float)( x >> 8 ) / 16777216.0f;
	return lower + ( upper - lower ) * unit;
}

static r3Vec3 RandomVector( uint32_t* seed, float lower, float upper )
{
	r3Vec3 v;
	v.x = RandomFloat( seed, lower, upper );
	v.y = RandomFloat( seed, lower, upper );
	v.z = RandomFloat( seed, lower, upper );
	return v;
}

static r3Vec3 RandomDirection( uint32_t* seed )
{
	for ( ;; )
	{
		r3Vec3 v = RandomVector( seed, -1.0f, 1.0f );
		float length = r3Length( v );
		if ( 0.1f < length && length < 1.0f )
		{
			return r3MulSV( 1.0f / length, v );
		}
	}
}

// The mover sweep follows the solver's continuous rule: any time of impact strictly inside the
// sweep counts, whatever the root finder reports. A capsule pivoting around a hull vertex can
// exhaust the iteration cap, and that must not read as a clean miss. Compare against the raw
// sweep built from the same inputs.
static int MoverTOIMatchesSweep( void )
{
	r3BodyId bodyId;
	r3WorldId worldId = CreateQueryWorld( &bodyId );

	r3BoxHull bar = r3MakeBoxHull( 2.0f, 0.25f, 0.25f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shapeId = r3CreateHullShape( bodyId, &shapeDef, &bar.base );

	uint32_t seed = 0x9E3779B9u;
	int hitCount = 0;
	for ( int i = 0; i < 2000; ++i )
	{
		r3Capsule mover;
		mover.center1 = RandomVector( &seed, -0.2f, 0.2f );
		mover.center2 = r3MulAdd( mover.center1, RandomFloat( &seed, 0.05f, 1.5f ), RandomDirection( &seed ) );
		mover.radius = RandomFloat( &seed, 0.05f, 0.5f );
		r3Vec3 capsulePoints[2] = { mover.center1, mover.center2 };

		r3Vec3 o = RandomVector( &seed, -3.5f, 3.5f );
		r3Pos origin = { o.x, o.y, o.z };
		r3Vec3 translation = r3MulSV( RandomFloat( &seed, 0.0f, 3.0f ), RandomDirection( &seed ) );

		r3WorldTransform transform1 = {
			.p = r3Pos_zero,
			.q = r3MakeQuatFromAxisAngle( RandomDirection( &seed ), RandomFloat( &seed, 0.0f, R3_PI ) ),
		};
		r3Quat spin = r3MakeQuatFromAxisAngle( RandomDirection( &seed ), RandomFloat( &seed, 0.001f, R3_PI ) );
		r3Vec3 shift = RandomVector( &seed, -1.0f, 1.0f );
		r3WorldTransform transform2 = {
			.p = (r3Pos){ shift.x, shift.y, shift.z },
			.q = r3MulQuat( spin, transform1.q ),
		};

		r3BodyTOIResult result = r3Body_TimeOfImpactMover( bodyId, origin, &mover, translation, r3DefaultQueryFilter(),
														  transform1, transform2 );

		// Same sweep the body query builds. The static body keeps its center at the body origin.
		r3Transform xf1 = r3ToRelativeTransform( transform1, origin );
		r3Transform xf2 = r3ToRelativeTransform( transform2, origin );

		r3TOIInput input = { 0 };
		input.proxyA = (r3ShapeProxy){ r3GetHullPoints( &bar.base ), bar.base.vertexCount, 0.0f };
		input.proxyB = (r3ShapeProxy){ capsulePoints, 2, mover.radius };
		input.sweepA.c1 = xf1.p;
		input.sweepA.c2 = xf2.p;
		input.sweepA.q1 = transform1.q;
		input.sweepA.q2 = transform2.q;
		input.sweepA.localCenter = r3Vec3_zero;
		input.sweepB.c1 = r3Vec3_zero;
		input.sweepB.c2 = translation;
		input.sweepB.q1 = r3Quat_identity;
		input.sweepB.q2 = r3Quat_identity;
		input.sweepB.localCenter = r3Vec3_zero;
		input.maxFraction = 1.0f;

		r3TOIOutput raw = r3TimeOfImpact( &input );

		if ( 0.0f < raw.fraction && raw.fraction < 1.0f )
		{
			ENSURE_SMALL( result.fraction - raw.fraction, 1e-6f );
			ENSURE( result.shapeId.index1 == shapeId.index1 );
			ENSURE( r3IsNormalized( result.normal ) );
			ENSURE_SMALL( r3Distance( r3SubPos( result.point, origin ), raw.point ), 1e-4f );
			hitCount += 1;
		}
		else
		{
			ENSURE_SMALL( result.fraction - 1.0f, 1e-6f );
			ENSURE( R3_IS_NULL( result.shapeId ) );
		}
	}

	ENSURE( hitCount > 0 );

	r3DestroyWorld( worldId );
	return 0;
}

int BodyQueryTest( void )
{
	RUN_SUBTEST( CastRayHitsSphere );
	RUN_SUBTEST( CastRayMiss );
	RUN_SUBTEST( CastRayClosestShape );
	RUN_SUBTEST( CastRayRotatedBody );
	RUN_SUBTEST( CastRayFarFromOrigin );

	RUN_SUBTEST( CastShapeHitsBox );
	RUN_SUBTEST( CastShapeMiss );
	RUN_SUBTEST( CastShapeRotatedBody );
	RUN_SUBTEST( CastShapeFarFromOrigin );

	RUN_SUBTEST( OverlapTrue );
	RUN_SUBTEST( OverlapFalse );
	RUN_SUBTEST( OverlapRespectsBodyTransform );
	RUN_SUBTEST( OverlapFilter );
	RUN_SUBTEST( OverlapHullProxyEquivalence );
	RUN_SUBTEST( OverlapHullProxyRotation );
	RUN_SUBTEST( OverlapCompoundRotatedBody );

	RUN_SUBTEST( MoverTouchesBox );
	RUN_SUBTEST( MoverSeparated );
	RUN_SUBTEST( MoverRotatedBody );
	RUN_SUBTEST( MoverCapacity );
	RUN_SUBTEST( MoverTOIHitsBox );
	RUN_SUBTEST( MoverTOISeparated );
	RUN_SUBTEST( MoverTOIOverlapped );
	RUN_SUBTEST( MoverTOIClosestShape );
	RUN_SUBTEST( MoverTOIKeepsHitAfterMiss );
	RUN_SUBTEST( MoverTOIMoverOffset );
	RUN_SUBTEST( MoverTOIRotatingBody );
	RUN_SUBTEST( MoverTOIRotatingContractedBody );
	RUN_SUBTEST( MoverTOIFarFromOrigin );
	RUN_SUBTEST( MoverTOIFilter );
	RUN_SUBTEST( MoverTOIOverlapSkipsShape );
	RUN_SUBTEST( MoverTOIMatchesSweep );

	return 0;
}
