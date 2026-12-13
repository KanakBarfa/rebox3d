// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "rebox3d/rebox3d.h"
#include "test_macros.h"

#include <math.h>

#define STACK_COUNT 6
#define MAX_STEPS 400

typedef struct StackResult
{
	// Final body positions relative to the base, so origin and far runs are directly comparable
	r3Vec3 relativePositions[STACK_COUNT];

	// First step on which the top body fell asleep, or -1 if it never settled
	int sleepStep;
} StackResult;

// Drop a short stack of boxes onto a ground box centered at baseX. Records each body's final
// position relative to the base and the step on which the stack settles.
static StackResult RunStack( float baseX )
{
	r3Pos base = (r3Pos){ baseX, 0.0f, 0.0f };

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.position = base;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 10.0f, 1.0f, 10.0f );
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	r3BodyId bodies[STACK_COUNT];
	for ( int i = 0; i < STACK_COUNT; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = r3OffsetPos( base, (r3Vec3){ 0.0f, 2.0f + 1.05f * i, 0.0f } );
		bodies[i] = r3CreateBody( worldId, &bodyDef );

		r3BoxHull box = r3MakeCubeHull( 0.5f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		r3CreateHullShape( bodies[i], &shapeDef, &box.base );
	}

	StackResult result = { 0 };
	result.sleepStep = -1;

	for ( int step = 0; step < MAX_STEPS; ++step )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
		if ( result.sleepStep < 0 && r3Body_IsAwake( bodies[STACK_COUNT - 1] ) == false )
		{
			result.sleepStep = step;
		}
	}

	for ( int i = 0; i < STACK_COUNT; ++i )
	{
		r3Pos p = r3Body_GetPosition( bodies[i] );
		result.relativePositions[i] = r3SubPos( p, base );
	}

	r3DestroyWorld( worldId );
	return result;
}

// A stack at the origin and a stack far from the origin should behave identically in double
// precision: same settle frame, same relative geometry.
static int LargeWorldStackTest( void )
{
	StackResult origin = RunStack( 0.0f );
	ENSURE( origin.sleepStep >= 0 );

#if defined( RBOX3D_DOUBLE_PRECISION )
	StackResult far = RunStack( 1.0e7f );
	ENSURE( far.sleepStep >= 0 );

	// Sleeps on the same frame and lands in the same relative configuration
	ENSURE( far.sleepStep == origin.sleepStep );
	for ( int i = 0; i < STACK_COUNT; ++i )
	{
		ENSURE_SMALL( far.relativePositions[i].x - origin.relativePositions[i].x, 1.0e-3f );
		ENSURE_SMALL( far.relativePositions[i].y - origin.relativePositions[i].y, 1.0e-3f );
		ENSURE_SMALL( far.relativePositions[i].z - origin.relativePositions[i].z, 1.0e-3f );
	}
#endif

	return 0;
}

// Fire a fast bullet at a thin wall. Returns the bullet's final x relative to the base. If
// continuous collision works the bullet stops at the wall instead of tunneling past it.
static float RunBullet( float baseX )
{
	r3Pos base = (r3Pos){ baseX, 0.0f, 0.0f };

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	// Thin static wall at x = base + 5, spanning y and z
	r3BodyDef wallDef = r3DefaultBodyDef();
	wallDef.type = r3_staticBody;
	wallDef.position = r3OffsetPos( base, (r3Vec3){ 5.0f, 0.0f, 0.0f } );
	r3BodyId wallId = r3CreateBody( worldId, &wallDef );
	r3BoxHull wallBox = r3MakeBoxHull( 0.05f, 5.0f, 5.0f );
	r3ShapeDef wallShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( wallId, &wallShapeDef, &wallBox.base );

	// Small fast bullet aimed at the wall, no gravity
	r3BodyDef bulletDef = r3DefaultBodyDef();
	bulletDef.type = r3_dynamicBody;
	bulletDef.isBullet = true;
	bulletDef.gravityScale = 0.0f;
	bulletDef.position = base;
	bulletDef.linearVelocity = (r3Vec3){ 200.0f, 0.0f, 0.0f };
	r3BodyId bulletId = r3CreateBody( worldId, &bulletDef );
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	r3ShapeDef bulletShapeDef = r3DefaultShapeDef();
	bulletShapeDef.density = 1.0f;
	r3CreateSphereShape( bulletId, &bulletShapeDef, &sphere );

	for ( int step = 0; step < 30; ++step )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3Vec3 relative = r3SubPos( r3Body_GetPosition( bulletId ), base );
	r3DestroyWorld( worldId );
	return relative.x;
}

// The bullet must be caught by the wall, not tunnel through it. The blocking check is that this
// still holds far from the origin where the swept query box rounds back to float with large ULP.
static int LargeWorldBulletTest( void )
{
	// Wall front face is at x = 5 - 0.05; the bullet radius is 0.1, so a caught bullet stays well
	// short of the wall center at x = 5.
	float originX = RunBullet( 0.0f );
	ENSURE( originX < 5.0f );

#if defined( RBOX3D_DOUBLE_PRECISION )
	float farX = RunBullet( 1.0e7f );
	ENSURE( farX < 5.0f );
#endif

	return 0;
}

typedef struct QueryResult
{
	bool castHit;
	float castRelX; // shape cast hit point x relative to the base
	bool overlapHit;
	float moverFraction;
	int planeCount;
	bool rayHit;
	float rayRelX; // world ray cast hit point x relative to the base
	bool shapeRayHit;
	float shapeRayRelX; // direct shape ray cast hit point x relative to the base
} QueryResult;

typedef struct CastContext
{
	r3Pos base;
	bool hit;
	float relX;
} CastContext;

static float QueryCastCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t materialId,
								int triangleIndex, int childIndex, void* context )
{
	(void)shapeId, (void)normal, (void)materialId, (void)triangleIndex, (void)childIndex;
	CastContext* ctx = context;
	ctx->hit = true;
	ctx->relX = r3SubPos( point, ctx->base ).x;
	return fraction;
}

static bool QueryOverlapCallback( r3ShapeId shapeId, void* context )
{
	(void)shapeId;
	*(bool*)context = true;
	return true;
}

static bool QueryPlaneCallback( r3ShapeId shapeId, const r3PlaneResult* planes, int count, void* context )
{
	(void)shapeId, (void)planes;
	*(int*)context += count;
	return true;
}

// Run the four origin relative spatial queries against a static box centered at the base. The query
// inputs are all relative to the base, so passing base as the origin keeps them precise far out.
static QueryResult RunQueries( float baseX )
{
	r3Pos base = (r3Pos){ baseX, 0.0f, 0.0f };

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = base;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shapeId = r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	QueryResult result = { 0 };

	// Sphere proxy swept from the left into the box, hitting the left face at relative x = -1
	r3Vec3 castPoint = { -5.0f, 0.0f, 0.0f };
	r3ShapeProxy castProxy = { &castPoint, 1, 0.25f };
	CastContext castCtx = { base, false, 0.0f };
	r3World_CastShape( worldId, base, &castProxy, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), QueryCastCallback,
					   &castCtx );
	result.castHit = castCtx.hit;
	result.castRelX = castCtx.relX;

	// Sphere proxy sitting at the box center
	r3Vec3 overlapPoint = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy overlapProxy = { &overlapPoint, 1, 0.5f };
	bool overlapHit = false;
	r3World_OverlapShape( worldId, base, &overlapProxy, r3DefaultQueryFilter(), QueryOverlapCallback, &overlapHit );
	result.overlapHit = overlapHit;

	// Capsule swept from the left into the box
	r3Capsule moverCast = { { -5.0f, -0.3f, 0.0f }, { -5.0f, 0.3f, 0.0f }, 0.25f };
	result.moverFraction =
		r3World_CastMover( worldId, base, &moverCast, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter(), NULL, NULL );

	// Capsule overlapping the left face, should report a contact plane
	r3Capsule moverCollide = { { -1.1f, -0.3f, 0.0f }, { -1.1f, 0.3f, 0.0f }, 0.3f };
	int planeCount = 0;
	r3World_CollideMover( worldId, base, &moverCollide, r3DefaultQueryFilter(), QueryPlaneCallback, &planeCount );
	result.planeCount = planeCount;

	// World ray cast from the left into the box, hitting the left face at relative x = -1
	r3Pos rayOrigin = r3OffsetPos( base, (r3Vec3){ -5.0f, 0.0f, 0.0f } );
	r3RayResult ray = r3World_CastRayClosest( worldId, rayOrigin, (r3Vec3){ 10.0f, 0.0f, 0.0f }, r3DefaultQueryFilter() );
	result.rayHit = ray.hit;
	result.rayRelX = ray.hit ? r3SubPos( ray.point, base ).x : 0.0f;

	// Direct shape ray cast against the same box
	r3WorldCastOutput shapeRay = r3Shape_RayCast( shapeId, rayOrigin, (r3Vec3){ 10.0f, 0.0f, 0.0f } );
	result.shapeRayHit = shapeRay.hit;
	result.shapeRayRelX = shapeRay.hit ? r3SubPos( shapeRay.point, base ).x : 0.0f;

	r3DestroyWorld( worldId );
	return result;
}

// The origin relative queries hit at the origin and stay precise far from it: same hit geometry and
// sweep fraction whether the box is at the origin or at 1e7.
static int LargeWorldQueryTest( void )
{
	QueryResult origin = RunQueries( 0.0f );
	ENSURE( origin.castHit );
	ENSURE( origin.overlapHit );
	ENSURE( origin.moverFraction < 1.0f );
	ENSURE( origin.planeCount > 0 );
	ENSURE_SMALL( origin.castRelX + 1.0f, 0.05f );
	ENSURE( origin.rayHit );
	ENSURE_SMALL( origin.rayRelX + 1.0f, 0.05f );
	ENSURE( origin.shapeRayHit );
	ENSURE_SMALL( origin.shapeRayRelX + 1.0f, 0.05f );

#if defined( RBOX3D_DOUBLE_PRECISION )
	QueryResult far = RunQueries( 1.0e7f );
	ENSURE( far.castHit );
	ENSURE( far.overlapHit );
	ENSURE( far.moverFraction < 1.0f );
	ENSURE( far.planeCount > 0 );
	ENSURE( far.rayHit );
	ENSURE( far.shapeRayHit );

	ENSURE_SMALL( far.castRelX - origin.castRelX, 1.0e-3f );
	ENSURE_SMALL( far.moverFraction - origin.moverFraction, 1.0e-3f );
	ENSURE( far.planeCount == origin.planeCount );
	ENSURE_SMALL( far.rayRelX - origin.rayRelX, 1.0e-3f );
	ENSURE_SMALL( far.shapeRayRelX - origin.shapeRayRelX, 1.0e-3f );
#endif

	return 0;
}

int LargeWorldTest( void )
{
	RUN_SUBTEST( LargeWorldStackTest );
	RUN_SUBTEST( LargeWorldBulletTest );
	RUN_SUBTEST( LargeWorldQueryTest );
	return 0;
}
