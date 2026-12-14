// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "body.h"
#include "physics_world.h"
#include "recording.h"
#include "simd.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const char* s_recPath = "recording_allops_test.r3rec";

// Sphere round-trip: record/step/stop, then replay and validate.
static int SphereRoundTrip( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );

	// Set a non-default gravity so the setter op appears in the stream.
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground
	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );

	r3BoxHull groundBox = r3MakeBoxHull( 50.0f, 1.0f, 50.0f );
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	// Dynamic body with a sphere shape
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 5.0f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3Sphere sphere;
	sphere.center = (r3Vec3){ 0.0f, 0.0f, 0.0f };
	sphere.radius = 0.5f;
	r3ShapeDef sphereDef = r3DefaultShapeDef();
	sphereDef.density = 1.0f;
	r3CreateSphereShape( bodyId, &sphereDef, &sphere );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	r3DestroyRecording( rec );
	return 0;
}

// Hull dedup: three bodies sharing the same hull should produce one registry entry.
static int HullDedup( void )
{
	// Build a small convex hull
	r3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	r3HullData* hull = r3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;

	for ( int i = 0; i < 3; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ (float)( i * 3 ), 5.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &shapeDef, hull );
	}

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 5; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );
	r3DestroyHull( hull );

	// Validate the replay
	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	// Confirm the registry was deduped to 1 hull entry.
	// Parse registryOffset from the header and count entries.
	const uint8_t* bytes = r3Recording_GetData( rec );
	int sz = r3Recording_GetSize( rec );
	ENSURE( sz >= 48 );

	uint64_t regOff = 0;
	memcpy( &regOff, bytes + 32, 8 ); // registryOffset at offset 32 in r3RecHeader
	ENSURE( regOff != 0 && (int)regOff + 4 <= sz );

	// entryCount is a little-endian u32 at the start of the registry block
	const uint8_t* rp = bytes + (int)regOff;
	uint32_t entryCount = (uint32_t)rp[0] | ( (uint32_t)rp[1] << 8 ) | ( (uint32_t)rp[2] << 16 ) |
						  ( (uint32_t)rp[3] << 24 );
	ENSURE( entryCount == 1 );

	r3DestroyRecording( rec );
	return 0;
}

static int ValidateReplayAtWidth( const r3Recording* rec, int width )
{
	r3SetSIMDWidth( width );
	bool valid = r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	r3SetSIMDWidth( 0 );
	return valid ? 0 : 1;
}

// A recording made at the native SIMD width must replay at width 4 and vice versa.
static int CrossWidthReplay( void )
{
	r3SetSIMDWidth( 0 );
	int nativeWidth = r3GetSIMDWidth();
	if ( nativeWidth == 4 )
	{
		printf( "  subtest skipped: CrossWidthReplay, native SIMD width is 4\n" );
		return 0;
	}

	enum
	{
		hullCount = 6
	};

	r3HullData* hulls[hullCount] = { 0 };
	hulls[0] = r3CreateRock( 0.5f );
	hulls[1] = r3CreateComplexHull( 0.5f );
	hulls[2] = r3CreateCylinder( 0.8f, 0.4f, 0.0f, 8 );
	hulls[3] = r3CreateCone( 0.8f, 0.5f, 0.2f, 7 );

	uint32_t seed = 12345u;
	for ( int hullIndex = 4; hullIndex < hullCount; ++hullIndex )
	{
		r3Vec3 points[20];
		for ( int i = 0; i < 20; ++i )
		{
			float v[3];
			for ( int k = 0; k < 3; ++k )
			{
				seed = seed * 1664525u + 1013904223u;
				v[k] =
					( (float)( seed >> 8 ) / (float)( 1 << 24 ) - 0.5f ) * ( k == 1 ? 0.6f : 1.0f );
			}
			points[i] = (r3Vec3){ v[0], v[1], v[2] };
		}
		hulls[hullIndex] = r3CreateHull( points, 20, 20 );
	}

	r3Recording* rec = r3CreateRecording( 0 );

	r3SetSIMDWidth( nativeWidth );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	r3ShapeDef dynamicShape = r3DefaultShapeDef();
	dynamicShape.density = 1.0f;

	for ( int i = 0; i < 18; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.4f * (float)( i % 3 ) - 0.4f, 1.5f + 0.9f * (float)i,
									0.3f * (float)( i % 2 ) };
		bodyDef.rotation =
			r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 1.0f, 0.0f }, 0.37f * (float)i );
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &dynamicShape, hulls[i % hullCount] );
	}

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 120; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );
	r3SetSIMDWidth( 0 );

	int narrowStatus = ValidateReplayAtWidth( rec, 4 );
	int nativeStatus = ValidateReplayAtWidth( rec, nativeWidth );

	r3DestroyRecording( rec );
	for ( int i = 0; i < hullCount; ++i )
	{
		r3DestroyHull( hulls[i] );
	}

	ENSURE( narrowStatus == 0 );
	ENSURE( nativeStatus == 0 );
	return 0;
}

// Mid-stream snapshot with only dynamic bodies floating in air (no contacts).
static int MidStreamNoContacts( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3Sphere sphere;
	sphere.center = (r3Vec3){ 0.0f, 0.0f, 0.0f };
	sphere.radius = 0.5f;
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// A few dynamic bodies well apart from each other so no contacts form
	for ( int i = 0; i < 4; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ (float)( i * 10 ), 50.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	// Start recording mid-stream, with a snapshot of the current world
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );
	r3World_StartRecording( worldId, rec );

	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	r3DestroyRecording( rec );
	return 0;
}

// Mid-stream snapshot with contacts: bodies touching ground with warm-start manifolds.
static int MidStreamContacts( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground using a box hull
	{
		r3BodyDef groundDef = r3DefaultBodyDef();
		groundDef.type = r3_staticBody;
		r3BodyId groundId = r3CreateBody( worldId, &groundDef );

		r3BoxHull groundBox = r3MakeBoxHull( 50.0f, 1.0f, 50.0f );
		r3ShapeDef groundShape = r3DefaultShapeDef();
		r3CreateHullShape( groundId, &groundShape, &groundBox.base );
	}

	r3ShapeDef dynamicShape = r3DefaultShapeDef();
	dynamicShape.density = 1.0f;

	// A few dynamic boxes dropped onto the ground
	for ( int i = 0; i < 3; ++i )
	{
		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ (float)( i * 2 ) - 2.0f, 5.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &dynamicShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// Let the scene settle: bodies hit ground, build manifolds, islands, graph colors
	for ( int i = 0; i < 60; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	// Start recording with snapshot of the settled world (contacts, islands, warm starts)
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );
	r3World_StartRecording( worldId, rec );

	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	r3DestroyRecording( rec );
	return 0;
}

// Record a scene with hull boxes settling on a ground plane, create a player, step to
// the end recording per-frame world hashes, then seek backward to several frames and
// verify each reproduces the recorded hash exactly.
static int ScrubBackward( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3World_StartRecording( worldId, rec );

	// Static ground
	{
		r3BodyDef groundDef = r3DefaultBodyDef();
		groundDef.type = r3_staticBody;
		r3BodyId groundId = r3CreateBody( worldId, &groundDef );
		r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
		r3ShapeDef groundShape = r3DefaultShapeDef();
		r3CreateHullShape( groundId, &groundShape, &groundBox.base );
	}

	// A small stack of dynamic hull boxes
	r3ShapeDef boxShape = r3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < 4; ++i )
	{
		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, 2.0f + (float)i * 1.5f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* data = r3Recording_GetData( rec );
	int sz = r3Recording_GetSize( rec );

	// Create the player
	r3RecPlayer* player = r3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );
	ENSURE( r3RecPlayer_GetFrameCount( player ) == totalFrames );

	// Forward pass: record per-frame hashes
	uint64_t* hashes = (uint64_t*)r3Alloc( (size_t)( totalFrames + 1 ) * sizeof( uint64_t ) );
	hashes[0] = 0; // frame 0 before any step

	while ( !r3RecPlayer_IsAtEnd( player ) )
	{
		r3RecPlayer_StepFrame( player );
		int f = r3RecPlayer_GetFrame( player );
		if ( f <= totalFrames )
		{
			r3WorldId wid = r3RecPlayer_GetWorldId( player );
			r3World* w = r3GetWorldFromId( wid );
			hashes[f] = r3HashWorldState( w );
		}
	}
	ENSURE( r3RecPlayer_GetFrame( player ) == totalFrames );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	// Backward seek to several interesting frames and verify hash matches
	int seekTargets[] = { totalFrames, totalFrames / 2, 5, totalFrames - 1, 0, 1 };
	int seekCount = (int)( sizeof( seekTargets ) / sizeof( seekTargets[0] ) );
	for ( int k = 0; k < seekCount; ++k )
	{
		int target = seekTargets[k];
		r3RecPlayer_SeekFrame( player, target );
		ENSURE( r3RecPlayer_GetFrame( player ) == target );
		ENSURE( !r3RecPlayer_HasDiverged( player ) );

		if ( target > 0 )
		{
			r3WorldId wid = r3RecPlayer_GetWorldId( player );
			r3World* w = r3GetWorldFromId( wid );
			uint64_t got = r3HashWorldState( w );
			ENSURE( got == hashes[target] );
		}
	}

	r3Free( hashes, (size_t)( totalFrames + 1 ) * sizeof( uint64_t ) );
	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// Record a scene that includes a mesh shape, create a player, seek backward, verify
// it works and no divergence is reported. Also checks the keyframe-by-geometry-id
// invariant: keyframeRec registry count should not grow beyond initial slot count.
static int SeekWithHull( void )
{
	r3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	r3HullData* hull = r3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );
	r3World_StartRecording( worldId, rec );

	// Static ground
	{
		r3BodyDef groundDef = r3DefaultBodyDef();
		groundDef.type = r3_staticBody;
		r3BodyId groundId = r3CreateBody( worldId, &groundDef );
		r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
		r3ShapeDef gs = r3DefaultShapeDef();
		r3CreateHullShape( groundId, &gs, &groundBox.base );
	}

	// Dynamic bodies using the custom hull
	r3ShapeDef sd = r3DefaultShapeDef();
	sd.density = 1.0f;
	for ( int i = 0; i < 3; ++i )
	{
		r3BodyDef bd = r3DefaultBodyDef();
		bd.type = r3_dynamicBody;
		bd.position = (r3Pos){ (float)( i * 4 ) - 4.0f, 5.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bd );
		r3CreateHullShape( bodyId, &sd, hull );
	}

	float timeStep = 1.0f / 60.0f;
	int totalFrames = 40;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );
	r3DestroyHull( hull );

	const uint8_t* data = r3Recording_GetData( rec );
	int sz = r3Recording_GetSize( rec );

	r3RecPlayer* player = r3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );

	// Step to end
	while ( !r3RecPlayer_IsAtEnd( player ) )
	{
		r3RecPlayer_StepFrame( player );
	}
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	int midFrame = totalFrames / 2;
	r3RecPlayer_SeekFrame( player, midFrame );
	ENSURE( r3RecPlayer_GetFrame( player ) == midFrame );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	r3RecPlayer_SeekFrame( player, 0 );
	ENSURE( r3RecPlayer_GetFrame( player ) == 0 );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// Host debug-shape callbacks just count create/destroy so the test can prove the player
// wires them into every world it builds. The returned token is opaque to the engine.
typedef struct
{
	int created;
	int destroyed;
} DebugShapeCounters;

static void* RecTestCreateDebugShape( const r3DebugShape* debugShape, void* userContext )
{
	(void)debugShape;
	DebugShapeCounters* counters = (DebugShapeCounters*)userContext;
	counters->created += 1;
	return userContext; // any non-NULL token; engine stores and hands it back to destroy
}

static void RecTestDestroyDebugShape( void* userShape, void* userContext )
{
	(void)userShape;
	DebugShapeCounters* counters = (DebugShapeCounters*)userContext;
	counters->destroyed += 1;
}

static void RecTestDrawShape( void* userShape, r3WorldTransform transform, r3HexColor color,
							  void* context )
{
	(void)userShape;
	(void)transform;
	(void)color;
	(void)context;
}

// r3World_Draw lazily fires createDebugShape for shapes entering the draw set, the same way the
// sample renderer does. Drive a draw so the player's wired callbacks actually run.
static void RecTestDrawWorld( r3WorldId worldId )
{
	r3DebugDraw draw = r3DefaultDebugDraw();
	draw.DrawShapeFcn = RecTestDrawShape;
	draw.drawShapes = true;
	float big = 1.0e6f;
	draw.drawingBounds = (r3AABB){ { -big, -big, -big }, { big, big, big } };
	r3World_Draw( worldId, &draw, R3_DEFAULT_MASK_BITS );
}

// The 3D sample renderer builds per-shape GPU meshes through createDebugShape, so the replay
// world must carry the host callbacks. Verify r3RecPlayer_SetDebugShapeCallbacks rewinds, fires
// the callbacks for every replayed shape, keeps them across a backward-seek world rebuild, and
// balances create/destroy at teardown.
static int DebugShapeCallbacks( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// Four dynamic boxes sharing one hull: ground + 4 boxes = 5 shapes total.
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef boxShape = r3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < 4; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, 1.0f + 1.1f * (float)i, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	int totalFrames = 30;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	// Round-trip through a file, mirroring the replay sample's Generate/Load path exactly.
	const char* path = "replay_test.r3rec";
	ENSURE( r3SaveRecordingToFile( rec, path ) );
	r3Recording* loaded = r3LoadRecordingFromFile( path );
	ENSURE( loaded != NULL );

	r3RecPlayer* player =
		r3CreatePlayer( r3Recording_GetData( loaded ), r3Recording_GetSize( loaded ), 1 );
	ENSURE( player != NULL );

	// Wiring the callbacks rebuilds the world and rewinds to frame 0.
	DebugShapeCounters counters = { 0, 0 };
	r3RecPlayer_SetDebugShapeCallbacks( player, RecTestCreateDebugShape, RecTestDestroyDebugShape,
										&counters );
	ENSURE( r3RecPlayer_GetFrame( player ) == 0 );

	// Replay to the end, then draw: createDebugShape fires once per shape (ground + 4 boxes = 5).
	while ( !r3RecPlayer_IsAtEnd( player ) )
	{
		r3RecPlayer_StepFrame( player );
	}
	RecTestDrawWorld( r3RecPlayer_GetWorldId( player ) );
	ENSURE( counters.created >= 5 );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	// A backward seek restores the empty seed in place, releasing the live debug shapes, then
	// forward stepping recreates them through the callbacks, so more creates fire.
	int createdBefore = counters.created;
	r3RecPlayer_SeekFrame( player, 0 );
	r3RecPlayer_SeekFrame( player, totalFrames );
	RecTestDrawWorld( r3RecPlayer_GetWorldId( player ) );
	ENSURE( counters.created > createdBefore );

	// Teardown destroys the final world; every live shape is released, so the counts balance.
	r3DestroyPlayer( player );
	ENSURE( counters.created == counters.destroyed );

	r3DestroyRecording( loaded );
	r3DestroyRecording( rec );
	remove( path );
	return 0;
}

// Exercise the viewer-facing player accessors: recording info, creation-ordinal body tracking
// (seeded from a snapshot), divergence frame, and keyframe policy. Recording starts after the
// bodies exist, so the snapshot seeds the outliner list and ordinals are stable from frame 0.
static int PlayerAccessors( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	// Static ground (creation ordinal 0)
	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// Four dynamic boxes (ordinals 1..4)
	const int dynamicCount = 4;
	r3ShapeDef boxShape = r3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < dynamicCount; ++i )
	{
		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, 2.0f + (float)i * 1.5f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &boxShape, &box.base );
	}

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// Settle, then record with a snapshot of the populated world.
	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );
	r3World_StartRecording( worldId, rec );

	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}
	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	r3RecPlayer* player =
		r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	// Info reflects the recorded tuning and a non-degenerate bounds.
	r3RecPlayerInfo info = r3RecPlayer_GetInfo( player );
	ENSURE( info.frameCount == totalFrames );
	ENSURE( info.subStepCount == subStepCount );
	ENSURE( info.timeStep > 0.0f );
	r3Vec3 extent = r3Sub( info.bounds.upperBound, info.bounds.lowerBound );
	ENSURE( extent.x > 0.0f && extent.y > 0.0f && extent.z > 0.0f );

	// Body ordinals: ground + 4 dynamic, seeded from the snapshot and present at frame 0.
	ENSURE( r3RecPlayer_GetBodyCount( player ) == 1 + dynamicCount );
	r3BodyId ground = r3RecPlayer_GetBodyId( player, 0 );
	ENSURE( r3Body_IsValid( ground ) );
	ENSURE( r3Body_GetType( ground ) == r3_staticBody );
	for ( int i = 1; i <= dynamicCount; ++i )
	{
		r3BodyId id = r3RecPlayer_GetBodyId( player, i );
		ENSURE( r3Body_IsValid( id ) );
		ENSURE( r3Body_GetType( id ) == r3_dynamicBody );
	}
	ENSURE( R3_IS_NULL( r3RecPlayer_GetBodyId( player, 1 + dynamicCount ) ) );

	// No divergence on a clean serial replay.
	r3RecPlayer_SeekFrame( player, totalFrames );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3RecPlayer_GetDivergeFrame( player ) == -1 );

	// Ordinals survive a backward seek that restores from a keyframe.
	r3BodyId before = r3RecPlayer_GetBodyId( player, 2 );
	r3RecPlayer_SeekFrame( player, totalFrames / 2 );
	r3RecPlayer_SeekFrame( player, totalFrames );
	r3BodyId after = r3RecPlayer_GetBodyId( player, 2 );
	ENSURE( R3_ID_EQUALS( before, after ) );

	// Keyframe policy: defaults present, setter takes effect and clears the ring.
	ENSURE( r3RecPlayer_GetKeyframeMinInterval( player ) == 16 );
	r3RecPlayer_SetKeyframePolicy( player, (size_t)256 * 1024 * 1024, 8 );
	ENSURE( r3RecPlayer_GetKeyframeMinInterval( player ) == 8 );
	ENSURE( r3RecPlayer_GetKeyframeInterval( player ) == 8 );
	ENSURE( r3RecPlayer_GetKeyframeBudget( player ) == (size_t)256 * 1024 * 1024 );
	ENSURE( r3RecPlayer_GetKeyframeBytes( player ) == 0 );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// A keyframe restore is a deterministic replay state, so shapes that persist must keep their
// renderer handle rather than being torn down and rebuilt every seek. Record a snapshot-seeded
// session (shapes exist at frame 0), replay with handle callbacks, scrub backward across keyframes
// repeatedly, and verify no new handles are built per restore and the create/destroy counts still
// balance at teardown.
static int KeyframeHandleReuse( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	const int dynamicCount = 5;
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef boxShape = r3DefaultShapeDef();
	boxShape.density = 1.0f;
	for ( int i = 0; i < dynamicCount; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, 1.0f + 1.1f * (float)i, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3CreateHullShape( bodyId, &boxShape, &box.base );
	}
	int shapeCount = 1 + dynamicCount;

	// Settle, then record with a snapshot of the populated world so shapes exist at frame 0.
	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );
	r3World_StartRecording( worldId, rec );

	int totalFrames = 80;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	r3RecPlayer* player =
		r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	DebugShapeCounters counters = { 0, 0 };
	r3RecPlayer_SetDebugShapeCallbacks( player, RecTestCreateDebugShape, RecTestDestroyDebugShape,
										&counters );

	// Replay to the end and draw: one handle per shape.
	r3RecPlayer_SeekFrame( player, totalFrames );
	RecTestDrawWorld( r3RecPlayer_GetWorldId( player ) );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( counters.created == shapeCount );

	// Scrub backward and forward across keyframes. Each restore keeps the persistent shapes'
	// handles, so drawing builds no new ones.
	int createdAfterFirstDraw = counters.created;
	int seekTargets[] = { 40, 70, 20, 60, 8, 75 };
	for ( int k = 0; k < (int)( sizeof( seekTargets ) / sizeof( seekTargets[0] ) ); ++k )
	{
		r3RecPlayer_SeekFrame( player, seekTargets[k] );
		RecTestDrawWorld( r3RecPlayer_GetWorldId( player ) );
	}
	ENSURE( counters.created == createdAfterFirstDraw );

	// Teardown releases exactly the live handles, so the leak-free invariant holds.
	r3DestroyPlayer( player );
	ENSURE( counters.created == counters.destroyed );

	r3DestroyRecording( rec );
	return 0;
}

static bool QueryReplayOverlapFcn( r3ShapeId shapeId, void* context )
{
	(void)shapeId;
	(void)context;
	return true;
}

static float QueryReplayCastFcn( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction,
								 uint64_t userMaterialId, int triangleIndex, int childIndex,
								 void* context )
{
	(void)shapeId;
	(void)point;
	(void)normal;
	(void)userMaterialId;
	(void)triangleIndex;
	(void)childIndex;
	(void)context;
	// Return the fraction to keep the closest hit, exercising the recorded user-return path.
	return fraction;
}

static float CompoundHitCastFcn( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction,
								 uint64_t userMaterialId, int triangleIndex, int childIndex,
								 void* context )
{
	(void)point;
	(void)normal;
	(void)fraction;
	(void)userMaterialId;
	(void)triangleIndex;
	(void)childIndex;
	if ( r3Shape_GetType( shapeId ) == r3_compoundShape )
	{
		*(bool*)context = true;
	}
	return 1.0f;
}

static bool QueryReplayPlaneFcn( r3ShapeId shapeId, const r3PlaneResult* planes, int planeCount,
								 void* context )
{
	(void)shapeId;
	(void)planes;
	(void)planeCount;
	(void)context;
	return true;
}

static bool QueryReplayMoverFilterFcn( r3ShapeId shapeId, void* context )
{
	(void)shapeId;
	(void)context;
	return true;
}

// Issue all seven world queries each frame, then replay. Every query is re-issued against the
// replay world and compared to what was recorded, so a clean (non-diverged) replay proves the
// queries reproduce. Also opens a player and confirms the per-frame query store surfaces all seven.
static bool StopOverlapQuery( r3ShapeId shape, void* context )
{
	MAYBE_UNUSED( shape );
	++*(int*)context;
	return false;
}

static bool StopMoverQuery( r3ShapeId shape, const r3PlaneResult* planes, int planeCount, void* context )
{
	MAYBE_UNUSED( planes );
	MAYBE_UNUSED( planeCount );
	return StopOverlapQuery( shape, context );
}

static int TerminatedQueryReplay( void )
{
	for ( int legacy = 0; legacy <= 1; ++legacy )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.gravity = r3Vec3_zero;
		r3WorldId world = r3CreateWorld( &def );
		r3Sphere sphere = { .radius = 1.0f };
		r3ShapeDef shape = r3DefaultShapeDef();
		for ( int i = 0; i < r3_bodyTypeCount; ++i )
		{
			r3BodyDef body = r3DefaultBodyDef();
			body.type = (r3BodyType)i;
			r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &sphere );
		}
		r3Recording* rec = r3CreateRecording( 0 );
		r3World_StartRecording( world, rec );
		// Generate the older per-tree callback stream as well as the current one.
		r3GetWorldFromId( world )->replayLegacyQueryTermination = legacy != 0;
		r3QueryFilter filter = r3DefaultQueryFilter();
		r3AABB aabb = { { -2.0f, -2.0f, -2.0f }, { 2.0f, 2.0f, 2.0f } };
		r3ShapeProxy proxy = { &r3Vec3_zero, 1, 0.5f };
		r3Capsule capsule = { { 0, 0.25f, 0 }, { 0, -0.25f, 0 }, 0.5f };
		int aabbCount = 0, shapeCount = 0, planeCount = 0;
		r3World_OverlapAABB( world, aabb, filter, StopOverlapQuery, &aabbCount );
		r3World_OverlapShape( world, (r3Pos){ 0 }, &proxy, filter, StopOverlapQuery, &shapeCount );
		r3World_CollideMover( world, (r3Pos){ 0 }, &capsule, filter, StopMoverQuery, &planeCount );
		int expected = legacy ? r3_bodyTypeCount : 1;
		ENSURE( aabbCount == expected && shapeCount == expected && planeCount == expected );
		r3World_Step( world, 1.0f / 60.0f, 1 );
		r3World_StopRecording( world );
		r3DestroyWorld( world );
		if ( legacy )
		{
			const uint16_t oldMinor = R3_REC_QUERY_TERMINATION_VERSION - 1;
			memcpy( rec->buffer.data + offsetof( r3RecHeader, versionMinor ), &oldMinor, sizeof( oldMinor ) );
		}
		ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );
		r3DestroyRecording( rec );
	}
	return 0;
}

static int QueryReplay( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	// A few dynamic spheres for the queries to find.
	for ( int i = 0; i < 4; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ (float)i - 1.5f, 3.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		r3ShapeDef sphereDef = r3DefaultShapeDef();
		sphereDef.density = 1.0f;
		r3CreateSphereShape( bodyId, &sphereDef, &sphere );
	}

	r3World_StartRecording( worldId, rec );

	r3QueryFilter filter = r3DefaultQueryFilter();

	const int totalFrames = 30;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3Pos origin = { 0.0f, 6.0f, 0.0f };
		r3Vec3 translation = { 0.0f, -8.0f, 0.0f };
		r3AABB aabb = { { -5.0f, -1.0f, -5.0f }, { 5.0f, 6.0f, 5.0f } };

		r3Vec3 proxyPts = { 0.0f, 0.0f, 0.0f };
		r3ShapeProxy proxy = { &proxyPts, 1, 0.5f };
		r3Capsule mover = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.3f };

		r3World_OverlapAABB( worldId, aabb, filter, QueryReplayOverlapFcn, NULL );
		r3World_OverlapShape( worldId, origin, &proxy, filter, QueryReplayOverlapFcn, NULL );
		r3World_CastRay( worldId, origin, translation, filter, QueryReplayCastFcn, NULL );
		r3World_CastRayClosest( worldId, origin, translation, filter );
		r3World_CastShape( worldId, origin, &proxy, translation, filter, QueryReplayCastFcn, NULL );
		r3World_CastMover( worldId, origin, &mover, translation, filter, QueryReplayMoverFilterFcn,
						   NULL );
		r3World_CollideMover( worldId, origin, &mover, filter, QueryReplayPlaneFcn, NULL );

		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	// Headless validation: re-issues every recorded query and compares the results.
	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	// Player path: seek to a mid frame and confirm the per-frame store holds all seven queries.
	r3RecPlayer* player =
		r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );

	r3RecPlayer_SeekFrame( player, 15 );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3RecPlayer_GetFrameQueryCount( player ) == 7 );

	r3RecQueryInfo first = r3RecPlayer_GetFrameQuery( player, 0 );
	ENSURE( first.type == r3_recQueryOverlapAABB );

	// The ray cast should find at least the ground, so its recorded hit list is non-empty.
	bool sawCastRay = false;
	for ( int qi = 0; qi < r3RecPlayer_GetFrameQueryCount( player ); ++qi )
	{
		r3RecQueryInfo info = r3RecPlayer_GetFrameQuery( player, qi );
		if ( info.type == r3_recQueryCastRay )
		{
			sawCastRay = true;
			ENSURE( info.hitCount > 0 );
		}
	}
	ENSURE( sawCastRay );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// Tagged queries: the caller (id, label) is hashed into a key that rides the QueryTag op, with the
// id and label interned in the trailing tag table. The same label under two entity ids is two
// distinct keys. All survive a file round-trip and resolve back through r3RecQueryInfo; untagged
// queries report key 0 / id 0 / name NULL.
static int TaggedQuery( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	r3BoxHull groundBox = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	r3ShapeDef groundShape = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShape, &groundBox.base );

	r3World_StartRecording( worldId, rec );

	// Same label, different entity ids: distinct logical queries with distinct keys.
	r3QueryFilter bullet53 = r3DefaultQueryFilter();
	bullet53.id = 53;
	bullet53.name = "bullet";

	r3QueryFilter bullet54 = r3DefaultQueryFilter();
	bullet54.id = 54;
	bullet54.name = "bullet";

	r3QueryFilter untagged = r3DefaultQueryFilter();

	uint64_t key53 = r3HashQueryTag( 53, "bullet" );
	uint64_t key54 = r3HashQueryTag( 54, "bullet" );
	ENSURE( key53 != 0 && key54 != 0 && key53 != key54 );

	const int totalFrames = 10;
	for ( int i = 0; i < totalFrames; ++i )
	{
		r3Pos origin = { 0.0f, 6.0f, 0.0f };
		r3Vec3 translation = { 0.0f, -8.0f, 0.0f };
		r3AABB aabb = { { -5.0f, -1.0f, -5.0f }, { 5.0f, 6.0f, 5.0f } };

		// Two tagged rays sharing the label "bullet" plus one untagged overlap, every frame.
		r3World_CastRay( worldId, origin, translation, bullet53, QueryReplayCastFcn, NULL );
		r3World_CastRay( worldId, origin, translation, bullet54, QueryReplayCastFcn, NULL );
		r3World_OverlapAABB( worldId, aabb, untagged, QueryReplayOverlapFcn, NULL );

		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );

	// Round-trip through a file so the interned tag table is exercised on the persisted bytes.
	const char* path = "tagged_query_test.r3rec";
	ENSURE( r3SaveRecordingToFile( rec, path ) );
	r3Recording* loaded = r3LoadRecordingFromFile( path );
	ENSURE( loaded != NULL );

	r3RecPlayer* player =
		r3CreatePlayer( r3Recording_GetData( loaded ), r3Recording_GetSize( loaded ), 1 );
	ENSURE( player != NULL );

	r3RecPlayer_SeekFrame( player, 5 );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3RecPlayer_GetFrameQueryCount( player ) == 3 );

	bool saw53 = false, saw54 = false, sawUntagged = false;
	for ( int qi = 0; qi < r3RecPlayer_GetFrameQueryCount( player ); ++qi )
	{
		r3RecQueryInfo info = r3RecPlayer_GetFrameQuery( player, qi );
		if ( info.key == key53 )
		{
			saw53 = true;
			ENSURE( info.id == 53 && info.name != NULL && strcmp( info.name, "bullet" ) == 0 );
		}
		else if ( info.key == key54 )
		{
			saw54 = true;
			ENSURE( info.id == 54 && info.name != NULL && strcmp( info.name, "bullet" ) == 0 );
		}
		else
		{
			sawUntagged = true;
			ENSURE( info.key == 0 && info.id == 0 && info.name == NULL );
		}
	}
	ENSURE( saw53 && saw54 && sawUntagged );

	r3DestroyPlayer( player );
	r3DestroyRecording( loaded );
	r3DestroyRecording( rec );
	return 0;
}

// Empty world: recording starts with no bodies and none are ever created. The empty world is still
// seed-serialized like any other, so replay validates and Restart restores in place with a stable
// world id rather than tearing down and rebuilding the world.
static int EmptyWorldRoundTrip( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* data = r3Recording_GetData( rec );
	int size = r3Recording_GetSize( rec );

	// The seed snapshot is written even with no bodies.
	r3RecHeader hdr;
	memcpy( &hdr, data, sizeof( hdr ) );
	ENSURE( hdr.snapshotSize > 0 );

	ENSURE( r3ValidateReplay( data, size, 1 ) );

	// Restart restores in place, so the replay world id survives a rewind.
	r3RecPlayer* player = r3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );

	uint32_t worldKey = r3StoreWorldId( r3RecPlayer_GetWorldId( player ) );
	while ( !r3RecPlayer_IsAtEnd( player ) )
	{
		r3RecPlayer_StepFrame( player );
	}
	r3RecPlayer_Restart( player );
	ENSURE( r3StoreWorldId( r3RecPlayer_GetWorldId( player ) ) == worldKey );
	ENSURE( r3RecPlayer_GetFrame( player ) == 0 );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// Safety factor of the named body in a replay world, or -1 if the body is not in the list
static float ReplaySafetyFactor( r3RecPlayer* player, const char* name )
{
	int count = r3RecPlayer_GetBodyCount( player );
	for ( int i = 0; i < count; ++i )
	{
		r3BodyId bodyId = r3RecPlayer_GetBodyId( player, i );
		if ( r3Body_IsValid( bodyId ) && strcmp( r3Body_GetName( bodyId ), name ) == 0 )
		{
			return r3Body_GetSafetyFactor( bodyId );
		}
	}

	return -1.0f;
}

// Exercise every recorded op in a single session, then validate replay at two worker
// counts, round-trip through a file, and drive the incremental player.
static int AllOps( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.workerCount = 1;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	r3World_StartRecording( worldId, rec );

	// Static ground with a box-hull shape
	r3BodyDef groundDef = r3DefaultBodyDef();
	groundDef.type = r3_staticBody;
	r3BodyId groundId = r3CreateBody( worldId, &groundDef );
	ENSURE( r3Body_IsValid( groundId ) );
	r3BoxHull groundBox = r3MakeBoxHull( 50.0f, 1.0f, 50.0f );
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3ShapeId groundShapeId = r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );
	ENSURE( r3Shape_IsValid( groundShapeId ) );

	// Dynamic body with a sphere shape.
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 5.0f, 0.0f };
	bodyDef.name = "testBodyWithVeryLongNameThatIsAVeryLongNameLength";
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	ENSURE( r3Body_IsValid( bodyId ) );

	r3ShapeDef sphereShapeDef = r3DefaultShapeDef();
	sphereShapeDef.density = 1.0f;
	// Over-length shape name so replay exercises the clamp in the shape def reader, like the body
	// above.
	sphereShapeDef.name = "sphereNameThatExceedsTheLimit";
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3ShapeId sphereShapeId = r3CreateSphereShape( bodyId, &sphereShapeDef, &sphere );
	ENSURE( r3Shape_IsValid( sphereShapeId ) );

	// Capsule shape on a second dynamic body
	r3BodyDef capsuleBodyDef = r3DefaultBodyDef();
	capsuleBodyDef.type = r3_dynamicBody;
	capsuleBodyDef.position = (r3Pos){ 3.0f, 5.0f, 0.0f };
	r3BodyId capsuleBodyId = r3CreateBody( worldId, &capsuleBodyDef );
	ENSURE( r3Body_IsValid( capsuleBodyId ) );

	r3ShapeDef capsuleShapeDef = r3DefaultShapeDef();
	capsuleShapeDef.density = 1.0f;
	r3Capsule capsule = { { 0.0f, -0.4f, 0.0f }, { 0.0f, 0.4f, 0.0f }, 0.25f };
	r3ShapeId capsuleShapeId = r3CreateCapsuleShape( capsuleBodyId, &capsuleShapeDef, &capsule );
	ENSURE( r3Shape_IsValid( capsuleShapeId ) );

	// Custom hull shape on a third dynamic body
	r3Vec3 hullPts[8] = {
		{ -0.5f, -0.5f, -0.5f }, { 0.5f, -0.5f, -0.5f }, { 0.5f, 0.5f, -0.5f },
		{ -0.5f, 0.5f, -0.5f },	 { -0.5f, -0.5f, 0.5f }, { 0.5f, -0.5f, 0.5f },
		{ 0.5f, 0.5f, 0.5f },	 { -0.5f, 0.5f, 0.5f },
	};
	r3HullData* customHull = r3CreateHull( hullPts, 8, 8 );
	ENSURE( customHull != NULL );

	r3BodyDef hullBodyDef = r3DefaultBodyDef();
	hullBodyDef.type = r3_dynamicBody;
	hullBodyDef.position = (r3Pos){ -3.0f, 5.0f, 0.0f };
	r3BodyId hullBodyId = r3CreateBody( worldId, &hullBodyDef );
	ENSURE( r3Body_IsValid( hullBodyId ) );

	r3ShapeDef hullShapeDef = r3DefaultShapeDef();
	hullShapeDef.density = 1.0f;
	r3ShapeId hullShapeId = r3CreateHullShape( hullBodyId, &hullShapeDef, customHull );
	ENSURE( r3Shape_IsValid( hullShapeId ) );

	// Box hull shape on a fourth dynamic body (r3MakeBoxHull path)
	r3BodyDef boxBodyDef = r3DefaultBodyDef();
	boxBodyDef.type = r3_dynamicBody;
	boxBodyDef.position = (r3Pos){ 6.0f, 5.0f, 0.0f };
	r3BodyId boxBodyId = r3CreateBody( worldId, &boxBodyDef );
	ENSURE( r3Body_IsValid( boxBodyId ) );

	r3ShapeDef boxShapeDef = r3DefaultShapeDef();
	boxShapeDef.density = 2.0f;
	r3BoxHull boxHull = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeId boxShapeId = r3CreateHullShape( boxBodyId, &boxShapeDef, &boxHull.base );
	ENSURE( r3Shape_IsValid( boxShapeId ) );

	// Transformed hull shape on a fifth dynamic body (r3CreateTransformedHullShape path)
	r3BodyDef xformBodyDef = r3DefaultBodyDef();
	xformBodyDef.type = r3_dynamicBody;
	xformBodyDef.position = (r3Pos){ 12.0f, 5.0f, 0.0f };
	r3BodyId xformBodyId = r3CreateBody( worldId, &xformBodyDef );
	ENSURE( r3Body_IsValid( xformBodyId ) );
	r3ShapeDef xformShapeDef = r3DefaultShapeDef();
	xformShapeDef.density = 1.0f;
	r3Transform xformXf = { (r3Vec3){ 0.1f, 0.2f, -0.1f },
							r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 1.0f, 0.0f }, 0.4f ) };
	r3ShapeId xformShapeId = r3CreateTransformedHullShape(
		xformBodyId, &xformShapeDef, customHull, xformXf, (r3Vec3){ 1.25f, 0.75f, 1.5f } );
	ENSURE( r3Shape_IsValid( xformShapeId ) );

	// Mesh, height field, and compound static shapes (3D-only)
	r3BodyDef meshBodyDef = r3DefaultBodyDef();
	meshBodyDef.type = r3_staticBody;
	meshBodyDef.position = (r3Pos){ 20.0f, 0.0f, 0.0f };
	r3BodyId meshBodyId = r3CreateBody( worldId, &meshBodyDef );
	r3MeshData* meshData = r3CreateGridMesh( 3, 3, 2.0f, 0, false );
	ENSURE( meshData != NULL );
	r3MeshData* swapMeshData = r3CreateGridMesh( 4, 4, 1.5f, 0, false );
	ENSURE( swapMeshData != NULL );
	r3ShapeDef meshShapeDef = r3DefaultShapeDef();
	r3ShapeId meshShapeId =
		r3CreateMeshShape( meshBodyId, &meshShapeDef, meshData, (r3Vec3){ 1.0f, 1.0f, 1.0f } );
	ENSURE( r3Shape_IsValid( meshShapeId ) );

	r3BodyDef hfBodyDef = r3DefaultBodyDef();
	hfBodyDef.type = r3_staticBody;
	hfBodyDef.position = (r3Pos){ -20.0f, 0.0f, 0.0f };
	r3BodyId hfBodyId = r3CreateBody( worldId, &hfBodyDef );
	r3HeightFieldData* hf = r3CreateGrid( 4, 4, (r3Vec3){ 2.0f, 1.0f, 2.0f }, false );
	ENSURE( hf != NULL );
	r3ShapeDef hfShapeDef = r3DefaultShapeDef();
	r3CreateHeightFieldShape( hfBodyId, &hfShapeDef, hf );

	r3BodyDef compoundBodyDef = r3DefaultBodyDef();
	compoundBodyDef.type = r3_staticBody;
	compoundBodyDef.position = (r3Pos){ 30.0f, 0.0f, 0.0f };
	r3BodyId compoundBodyId = r3CreateBody( worldId, &compoundBodyDef );
	r3CompoundSphereDef compSphere;
	compSphere.sphere = (r3Sphere){ { 0.0f, 0.0f, 0.0f }, 1.0f };
	compSphere.material = r3DefaultSurfaceMaterial();

	// Mesh child with five materials so the compound material map is recorded
	r3MeshData* compoundMeshData = r3CreateGridMesh( 1, 5, 1.0f, 5, false );
	ENSURE( compoundMeshData != NULL );
	ENSURE( compoundMeshData->materialCount == 5 );
	r3SurfaceMaterial compoundMeshMaterials[5];
	for ( int i = 0; i < 5; ++i )
	{
		compoundMeshMaterials[i] = r3DefaultSurfaceMaterial();
	}
	r3CompoundMeshDef compMesh;
	memset( &compMesh, 0, sizeof( compMesh ) );
	compMesh.meshData = compoundMeshData;
	compMesh.transform = r3Transform_identity;
	compMesh.scale = (r3Vec3){ 1.0f, 1.0f, 1.0f };
	compMesh.materials = compoundMeshMaterials;
	compMesh.materialCount = 5;

	r3CompoundDef compoundDef;
	memset( &compoundDef, 0, sizeof( compoundDef ) );
	compoundDef.spheres = &compSphere;
	compoundDef.sphereCount = 1;
	compoundDef.meshes = &compMesh;
	compoundDef.meshCount = 1;
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	r3ShapeDef compoundShapeDef = r3DefaultShapeDef();
	r3CreateBakedCompoundShape( compoundBodyId, &compoundShapeDef, compound );

	// Throwaway shape to exercise DestroyShape
	r3Sphere tmpSphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	r3ShapeId tmpShapeId = r3CreateSphereShape( capsuleBodyId, &capsuleShapeDef, &tmpSphere );
	r3DestroyShape( tmpShapeId, true );

	// Shape mutators: SetFriction, SetRestitution, SetDensity, SetSurfaceMaterial, SetMeshMaterial,
	// SetFilter, EnableSensorEvents, EnableContactEvents, EnableHitEvents, EnablePreSolveEvents,
	// ApplyWind, SetSphere, SetCapsule, SetHull, SetMesh, SetName
	r3Shape_SetFriction( boxShapeId, 0.3f );
	r3Shape_SetRestitution( capsuleShapeId, 0.5f );
	r3Shape_SetDensity( boxShapeId, 3.0f, true );
	r3SurfaceMaterial surfMat = r3DefaultSurfaceMaterial();
	surfMat.friction = 0.7f;
	surfMat.restitution = 0.1f;
	r3Shape_SetSurfaceMaterial( capsuleShapeId, surfMat );
	r3Filter shapeFilter = r3DefaultFilter();
	shapeFilter.categoryBits = 0x2;
	r3Shape_SetFilter( boxShapeId, shapeFilter, false );
	r3Shape_EnableSensorEvents( capsuleShapeId, true );
	r3Shape_EnableContactEvents( capsuleShapeId, true );
	r3Shape_EnableHitEvents( boxShapeId, true );
	r3Shape_EnablePreSolveEvents( boxShapeId, true );
	r3Shape_ApplyWind( capsuleShapeId, (r3Vec3){ 1.0f, 0.0f, 0.0f }, 0.1f, 0.0f, 10.0f, true );
	r3Sphere newSphere = { { 0.0f, 0.0f, 0.0f }, 0.45f };
	r3Shape_SetSphere( sphereShapeId, &newSphere );
	r3Capsule newCapsule = { { 0.0f, -0.3f, 0.0f }, { 0.0f, 0.3f, 0.0f }, 0.3f };
	r3Shape_SetCapsule( capsuleShapeId, &newCapsule );
	r3Shape_SetName( boxShapeId, "box" );

	// Geometry swaps intern into the registry at the record site. The repeated SetHull takes the
	// shared hull short circuit, which changes nothing and so must leave the stream alone.
	r3BoxHull swapHull = r3MakeBoxHull( 0.3f, 0.7f, 0.4f );
	r3Shape_SetHull( boxShapeId, &swapHull.base );
	r3Shape_SetHull( boxShapeId, &swapHull.base );
	r3Shape_SetMesh( meshShapeId, swapMeshData, (r3Vec3){ 1.0f, 1.0f, 1.0f } );
	r3Shape_SetMeshMaterial( meshShapeId, surfMat, 0 );

	// Body mutators: SetTransform, SetLinearVelocity/AngularVelocity (Vec3), SetName,
	// damping, gravity scale, sleep threshold, SetAwake, EnableSleep, SetBullet, SetMotionLocks,
	// SetMassData, ApplyMassFromShapes, SetType, SetTargetTransform, Disable/Enable,
	// EnableContactRecycling, EnableHitEvents, all force/impulse/torque variants
	r3Body_SetTransform( bodyId, (r3Pos){ 1.0f, 6.0f, 0.0f }, r3Quat_identity );
	r3Body_SetLinearVelocity( bodyId, (r3Vec3){ 0.5f, 0.0f, 0.0f } );
	r3Body_SetAngularVelocity( bodyId, (r3Vec3){ 0.0f, 0.25f, 0.0f } );
	r3Body_SetName( bodyId, "renamedBody" );
	r3Body_SetLinearDamping( bodyId, 0.1f );
	r3Body_SetAngularDamping( bodyId, 0.05f );
	r3Body_SetGravityScale( bodyId, 0.9f );
	r3Body_SetSleepThreshold( bodyId, 0.02f );
	r3Body_EnableSleep( bodyId, false );
	r3Body_SetBullet( bodyId, true );
	r3Body_EnableContactRecycling( bodyId, false );
	r3Body_EnableHitEvents( bodyId, true );
	r3Body_SetMotionLocks( bodyId, (r3MotionLocks){ false, false, false, false, false, true } );
	r3MassData massData;
	massData.mass = 2.0f;
	massData.center = (r3Vec3){ 0.0f, 0.0f, 0.0f };
	massData.inertia = r3Mat3_identity;
	r3Body_SetMassData( bodyId, massData );
	r3Body_ApplyMassFromShapes( bodyId );
	r3Body_SetType( capsuleBodyId, r3_kinematicBody );
	r3Body_SetType( capsuleBodyId, r3_dynamicBody );
	r3Body_SetAwake( bodyId, true );

	// Kinematic body to exercise SetTargetTransform
	r3BodyDef kinematicDef = r3DefaultBodyDef();
	kinematicDef.type = r3_kinematicBody;
	kinematicDef.position = (r3Pos){ -6.0f, 5.0f, 0.0f };
	r3BodyId kinematicId = r3CreateBody( worldId, &kinematicDef );
	r3BoxHull kinBox = r3MakeBoxHull( 0.4f, 0.4f, 0.4f );
	r3ShapeDef kinShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( kinematicId, &kinShapeDef, &kinBox.base );
	r3WorldTransform kinTarget;
	kinTarget.p = (r3Pos){ -5.0f, 5.0f, 0.0f };
	kinTarget.q = r3Quat_identity;
	r3Body_SetTargetTransform( kinematicId, kinTarget, 1.0f / 60.0f, true );

	// Body to exercise Disable/Enable
	r3BodyDef disableDef = r3DefaultBodyDef();
	disableDef.type = r3_dynamicBody;
	disableDef.position = (r3Pos){ 9.0f, 5.0f, 0.0f };
	disableDef.name = "dropBody";
	r3BodyId disableId = r3CreateBody( worldId, &disableDef );
	r3Sphere disableSphere = { { 0.0f, 0.0f, 0.0f }, 0.3f };
	r3CreateSphereShape( disableId, &sphereShapeDef, &disableSphere );
	r3Body_Disable( disableId );
	r3Body_Enable( disableId );
	r3Body_SetSafetyFactor( disableId, 0.25f );

	// A body that falls fast enough to stay on the continuous path for the whole session. The
	// non-default factor is what proves the widened body def payload round-trips, since every
	// other body records the default. Named so the replay check can find it.
	r3BodyDef fastDef = r3DefaultBodyDef();
	fastDef.type = r3_dynamicBody;
	fastDef.position = (r3Pos){ -14.0f, 30.0f, 0.0f };
	fastDef.linearVelocity = (r3Vec3){ 0.0f, -8.0f, 0.0f };
	fastDef.safetyFactor = 0.1f;
	fastDef.name = "fastBody";
	r3BodyId fastId = r3CreateBody( worldId, &fastDef );
	ENSURE( r3Body_GetSafetyFactor( fastId ) == 0.1f );
	r3BoxHull fastBox = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CreateHullShape( fastId, &sphereShapeDef, &fastBox.base );

	// Force/impulse/torque (Vec3 args in 3D)
	r3Body_ApplyForce( bodyId, (r3Vec3){ 0.0f, 50.0f, 0.0f }, (r3Pos){ 1.0f, 6.0f, 0.0f }, true );
	r3Body_ApplyForceToCenter( bodyId, (r3Vec3){ 5.0f, 0.0f, 0.0f }, true );
	r3Body_ApplyTorque( bodyId, (r3Vec3){ 0.0f, 1.0f, 0.0f }, true );
	r3Body_ApplyLinearImpulse( bodyId, (r3Vec3){ 0.1f, 0.0f, 0.0f }, (r3Pos){ 1.0f, 6.0f, 0.0f },
							   true );
	r3Body_ApplyLinearImpulseToCenter( bodyId, (r3Vec3){ 0.0f, 0.1f, 0.0f }, true );
	r3Body_ApplyAngularImpulse( bodyId, (r3Vec3){ 0.0f, 0.05f, 0.0f }, true );

	// Joint bodies: a row of dynamic bodies connected by each joint type
	r3BodyId jb[9];
	for ( int i = 0; i < 9; ++i )
	{
		r3BodyDef jbd = r3DefaultBodyDef();
		jbd.type = r3_dynamicBody;
		jbd.position = (r3Pos){ -8.0f + (float)i * 2.0f, 10.0f, 0.0f };
		jb[i] = r3CreateBody( worldId, &jbd );
		r3Sphere js = { { 0.0f, 0.0f, 0.0f }, 0.25f };
		r3ShapeDef jsd = r3DefaultShapeDef();
		jsd.density = 1.0f;
		r3CreateSphereShape( jb[i], &jsd, &js );
	}

	// Revolute joint with full setter coverage and the generic joint mutators
	r3RevoluteJointDef revDef = r3DefaultRevoluteJointDef();
	revDef.base.bodyIdA = jb[0];
	revDef.base.bodyIdB = jb[1];
	revDef.base.localFrameA.p = (r3Vec3){ 1.0f, 0.0f, 0.0f };
	revDef.base.localFrameB.p = (r3Vec3){ -1.0f, 0.0f, 0.0f };
	r3JointId revId = r3CreateRevoluteJoint( worldId, &revDef );
	ENSURE( r3Joint_IsValid( revId ) );
	r3RevoluteJoint_EnableLimit( revId, true );
	r3RevoluteJoint_SetLimits( revId, -1.0f, 1.0f );
	r3RevoluteJoint_EnableMotor( revId, true );
	r3RevoluteJoint_SetMotorSpeed( revId, 0.5f );
	r3RevoluteJoint_SetMaxMotorTorque( revId, 10.0f );
	r3RevoluteJoint_EnableSpring( revId, true );
	r3RevoluteJoint_SetSpringHertz( revId, 2.0f );
	r3RevoluteJoint_SetSpringDampingRatio( revId, 0.5f );
	r3RevoluteJoint_SetTargetAngle( revId, 0.25f );
	r3Joint_SetLocalFrameA( revId, (r3Transform){ (r3Vec3){ 1.0f, 0.0f, 0.0f }, r3Quat_identity } );
	r3Joint_SetLocalFrameB( revId,
							(r3Transform){ (r3Vec3){ -1.0f, 0.0f, 0.0f }, r3Quat_identity } );
	r3Joint_SetConstraintTuning( revId, 60.0f, 2.0f );
	r3Joint_SetForceThreshold( revId, 100.0f );
	r3Joint_SetTorqueThreshold( revId, 50.0f );
	r3Joint_SetCollideConnected( revId, false );
	r3Joint_WakeBodies( revId );

	// Distance joint
	r3DistanceJointDef distDef = r3DefaultDistanceJointDef();
	distDef.base.bodyIdA = jb[1];
	distDef.base.bodyIdB = jb[2];
	distDef.length = 2.0f;
	r3JointId distId = r3CreateDistanceJoint( worldId, &distDef );
	r3DistanceJoint_SetLength( distId, 2.2f );
	r3DistanceJoint_EnableSpring( distId, true );
	r3DistanceJoint_SetSpringHertz( distId, 3.0f );
	r3DistanceJoint_SetSpringDampingRatio( distId, 0.4f );
	r3DistanceJoint_SetSpringForceRange( distId, -50.0f, 50.0f );
	r3DistanceJoint_EnableLimit( distId, true );
	r3DistanceJoint_SetLengthRange( distId, 1.0f, 4.0f );
	r3DistanceJoint_EnableMotor( distId, true );
	r3DistanceJoint_SetMotorSpeed( distId, 0.3f );
	r3DistanceJoint_SetMaxMotorForce( distId, 5.0f );

	// Filter joint (plus a throwaway to exercise DestroyJoint)
	r3FilterJointDef filterDef = r3DefaultFilterJointDef();
	filterDef.base.bodyIdA = jb[2];
	filterDef.base.bodyIdB = jb[3];
	r3JointId filterId = r3CreateFilterJoint( worldId, &filterDef );
	ENSURE( r3Joint_IsValid( filterId ) );

	r3DistanceJointDef tmpJointDef = r3DefaultDistanceJointDef();
	tmpJointDef.base.bodyIdA = jb[0];
	tmpJointDef.base.bodyIdB = jb[8];
	tmpJointDef.length = 5.0f;
	r3JointId tmpJointId = r3CreateDistanceJoint( worldId, &tmpJointDef );
	r3DestroyJoint( tmpJointId, true );

	// Motor joint (Vec3 velocities in 3D)
	r3MotorJointDef motorDef = r3DefaultMotorJointDef();
	motorDef.base.bodyIdA = jb[3];
	motorDef.base.bodyIdB = jb[4];
	r3JointId motorId = r3CreateMotorJoint( worldId, &motorDef );
	r3MotorJoint_SetLinearVelocity( motorId, (r3Vec3){ 0.1f, 0.0f, 0.0f } );
	r3MotorJoint_SetAngularVelocity( motorId, (r3Vec3){ 0.0f, 0.2f, 0.0f } );
	r3MotorJoint_SetMaxVelocityForce( motorId, 10.0f );
	r3MotorJoint_SetMaxVelocityTorque( motorId, 10.0f );
	r3MotorJoint_SetLinearHertz( motorId, 2.0f );
	r3MotorJoint_SetLinearDampingRatio( motorId, 0.5f );
	r3MotorJoint_SetAngularHertz( motorId, 2.0f );
	r3MotorJoint_SetAngularDampingRatio( motorId, 0.5f );
	r3MotorJoint_SetMaxSpringForce( motorId, 20.0f );
	r3MotorJoint_SetMaxSpringTorque( motorId, 20.0f );

	// Prismatic joint
	r3PrismaticJointDef prisDef = r3DefaultPrismaticJointDef();
	prisDef.base.bodyIdA = jb[4];
	prisDef.base.bodyIdB = jb[5];
	r3JointId prisId = r3CreatePrismaticJoint( worldId, &prisDef );
	r3PrismaticJoint_EnableSpring( prisId, true );
	r3PrismaticJoint_SetSpringHertz( prisId, 2.0f );
	r3PrismaticJoint_SetSpringDampingRatio( prisId, 0.5f );
	r3PrismaticJoint_SetTargetTranslation( prisId, 0.1f );
	r3PrismaticJoint_EnableLimit( prisId, true );
	r3PrismaticJoint_SetLimits( prisId, -1.0f, 1.0f );
	r3PrismaticJoint_EnableMotor( prisId, true );
	r3PrismaticJoint_SetMotorSpeed( prisId, 0.2f );
	r3PrismaticJoint_SetMaxMotorForce( prisId, 8.0f );

	// Spherical joint (3D-only)
	r3SphericalJointDef sphDef = r3DefaultSphericalJointDef();
	sphDef.base.bodyIdA = jb[5];
	sphDef.base.bodyIdB = jb[6];
	r3JointId sphId = r3CreateSphericalJoint( worldId, &sphDef );
	r3SphericalJoint_EnableConeLimit( sphId, true );
	r3SphericalJoint_SetConeLimit( sphId, 0.5f );
	r3SphericalJoint_EnableTwistLimit( sphId, true );
	r3SphericalJoint_SetTwistLimits( sphId, -0.3f, 0.3f );
	r3SphericalJoint_EnableSpring( sphId, true );
	r3SphericalJoint_SetSpringHertz( sphId, 3.0f );
	r3SphericalJoint_SetSpringDampingRatio( sphId, 0.5f );
	r3SphericalJoint_SetTargetRotation( sphId, r3Quat_identity );
	r3SphericalJoint_EnableMotor( sphId, true );
	r3SphericalJoint_SetMotorVelocity( sphId, (r3Vec3){ 0.0f, 0.1f, 0.0f } );
	r3SphericalJoint_SetMaxMotorTorque( sphId, 5.0f );

	// Weld joint
	r3WeldJointDef weldDef = r3DefaultWeldJointDef();
	weldDef.base.bodyIdA = jb[6];
	weldDef.base.bodyIdB = jb[7];
	r3JointId weldId = r3CreateWeldJoint( worldId, &weldDef );
	r3WeldJoint_SetLinearHertz( weldId, 5.0f );
	r3WeldJoint_SetLinearDampingRatio( weldId, 0.6f );
	r3WeldJoint_SetAngularHertz( weldId, 5.0f );
	r3WeldJoint_SetAngularDampingRatio( weldId, 0.6f );

	// Wheel joint (ReBox3d uses Suspension/Spin/Steering naming)
	r3WheelJointDef wheelDef = r3DefaultWheelJointDef();
	wheelDef.base.bodyIdA = jb[7];
	wheelDef.base.bodyIdB = jb[8];
	r3JointId wheelId = r3CreateWheelJoint( worldId, &wheelDef );
	r3WheelJoint_EnableSuspension( wheelId, true );
	r3WheelJoint_SetSuspensionHertz( wheelId, 4.0f );
	r3WheelJoint_SetSuspensionDampingRatio( wheelId, 0.7f );
	r3WheelJoint_EnableSuspensionLimit( wheelId, true );
	r3WheelJoint_SetSuspensionLimits( wheelId, -0.5f, 0.5f );
	r3WheelJoint_EnableSpinMotor( wheelId, true );
	r3WheelJoint_SetSpinMotorSpeed( wheelId, 1.0f );
	r3WheelJoint_SetMaxSpinTorque( wheelId, 6.0f );
	r3WheelJoint_EnableSteering( wheelId, true );
	r3WheelJoint_SetSteeringHertz( wheelId, 2.0f );
	r3WheelJoint_SetSteeringDampingRatio( wheelId, 0.5f );
	r3WheelJoint_SetMaxSteeringTorque( wheelId, 3.0f );
	r3WheelJoint_EnableSteeringLimit( wheelId, true );
	r3WheelJoint_SetSteeringLimits( wheelId, -0.5f, 0.5f );
	r3WheelJoint_SetTargetSteeringAngle( wheelId, 0.1f );

	// Parallel joint (3D-only)
	r3ParallelJointDef parallelDef = r3DefaultParallelJointDef();
	parallelDef.base.bodyIdA = groundId;
	parallelDef.base.bodyIdB = bodyId;
	r3JointId parallelId = r3CreateParallelJoint( worldId, &parallelDef );
	r3ParallelJoint_SetSpringHertz( parallelId, 2.0f );
	r3ParallelJoint_SetSpringDampingRatio( parallelId, 0.5f );
	r3ParallelJoint_SetMaxTorque( parallelId, 20.0f );

	// Dynamic mover: a rotation locked capsule driven by a mover joint and held up by a pogo joint
	r3BodyDef moverBodyDef = r3DefaultBodyDef();
	moverBodyDef.type = r3_dynamicBody;
	moverBodyDef.position = (r3Pos){ -20.0f, 3.0f, 0.0f };
	moverBodyDef.motionLocks =
		(r3MotionLocks){ .angularX = true, .angularY = true, .angularZ = true };
	r3BodyId moverBodyId = r3CreateBody( worldId, &moverBodyDef );
	r3ShapeDef moverShapeDef = r3DefaultShapeDef();
	moverShapeDef.density = 1.0f;
	moverShapeDef.baseMaterial.friction = 0.0f;
	r3Capsule moverCapsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.3f };
	r3CreateCapsuleShape( moverBodyId, &moverShapeDef, &moverCapsule );

	r3MoverJointDef moverDef = r3DefaultMoverJointDef();
	moverDef.base.bodyIdA = groundId;
	moverDef.base.bodyIdB = moverBodyId;
	moverDef.base.collideConnected = true;
	moverDef.linearVelocity = (r3Vec3){ 1.0f, 0.0f, 0.5f };
	moverDef.maxForce = 0.5f;
	r3JointId moverJointId = r3CreateMoverJoint( worldId, &moverDef );

	r3PogoJointDef pogoDef = r3DefaultPogoJointDef();
	pogoDef.base.bodyIdA = groundId;
	pogoDef.base.bodyIdB = moverBodyId;
	pogoDef.base.localFrameA.p = (r3Vec3){ -20.0f, 1.0f, 0.0f };
	pogoDef.base.localFrameB.p = moverCapsule.center1;
	pogoDef.base.collideConnected = true;
	pogoDef.restLength = 1.0f;
	pogoDef.hertz = 5.0f;
	pogoDef.dampingRatio = 0.8f;
	pogoDef.maxCompressionForce = 1000.0f;
	pogoDef.maxTensionForce = 1000.0f;
	r3JointId pogoJointId = r3CreatePogoJoint( worldId, &pogoDef );
	r3PogoJoint_SetRestLength( pogoJointId, 0.9f );
	r3PogoJoint_SetSpringHertz( pogoJointId, 4.0f );
	r3PogoJoint_SetSpringDampingRatio( pogoJointId, 0.7f );
	r3PogoJoint_SetNormal( pogoJointId, r3Normalize( (r3Vec3){ 0.2f, 1.0f, 0.0f } ) );
	r3PogoJoint_SetMaxTensionForce( pogoJointId, 800.0f );
	r3PogoJoint_SetMaxCompressionForce( pogoJointId, 900.0f );

	// World config mutators
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -9.8f, 0.0f } );
	r3World_EnableSleeping( worldId, true );
	r3World_EnableContinuous( worldId, false );
	r3World_EnableWarmStarting( worldId, true );
	r3World_EnableSpeculative( worldId, true );
	r3World_SetRestitutionThreshold( worldId, 1.5f );
	r3World_SetRestitutionIterations( worldId, 3 );
	r3World_EnableRestitutionPropagation( worldId, true );
	r3World_SetHitEventThreshold( worldId, 2.0f );
	r3World_SetContactTuning( worldId, 30.0f, 10.0f, 3.0f );
	r3World_SetContactRecycleDistance( worldId, 0.05f );
	r3World_SetMaximumLinearSpeed( worldId, 100.0f );
	r3World_RebuildStaticTree( worldId );

	// The tolerance only reaches bodies whose mass is computed afterwards. A free spinning rod made
	// after the change loses its gyroscopic torque, so replay diverges if the op goes missing.
	r3World_SetIsotropicInertiaTolerance( worldId, 1.0f );
	{
		r3BodyDef rodDef = r3DefaultBodyDef();
		rodDef.type = r3_dynamicBody;
		rodDef.position = (r3Pos){ 40.0f, 10.0f, 0.0f };
		rodDef.gravityScale = 0.0f;
		rodDef.angularVelocity = (r3Vec3){ 1.0f, 5.0f, 0.5f };
		r3BodyId rodId = r3CreateBody( worldId, &rodDef );
		r3BoxHull rod = r3MakeBoxHull( 0.1f, 1.0f, 0.1f );
		r3ShapeDef rodShapeDef = r3DefaultShapeDef();
		r3CreateHullShape( rodId, &rodShapeDef, &rod.base );
	}

	r3ExplosionDef explosion = r3DefaultExplosionDef();
	explosion.position = (r3Pos){ 0.0f, 5.0f, 0.0f };
	explosion.radius = 3.0f;
	explosion.falloff = 1.0f;
	explosion.impulsePerArea = 2.0f;
	r3World_Explode( worldId, &explosion );

	// Pre-step queries
	r3QueryFilter qfilter = r3DefaultQueryFilter();
	r3AABB qaabb = { { -10.0f, -5.0f, -10.0f }, { 10.0f, 15.0f, 10.0f } };
	r3World_OverlapAABB( worldId, qaabb, qfilter, QueryReplayOverlapFcn, NULL );
	r3Pos qorigin = { 0.0f, 15.0f, 0.0f };
	r3Vec3 proxyPts = { 0.0f, 0.0f, 0.0f };
	r3ShapeProxy proxy = { &proxyPts, 1, 0.5f };
	r3World_OverlapShape( worldId, qorigin, &proxy, qfilter, QueryReplayOverlapFcn, NULL );
	r3Vec3 qTranslation = { 0.0f, -20.0f, 0.0f };
	r3World_CastRay( worldId, qorigin, qTranslation, qfilter, QueryReplayCastFcn, NULL );
	r3World_CastRayClosest( worldId, qorigin, qTranslation, qfilter );
	r3World_CastShape( worldId, qorigin, &proxy, qTranslation, qfilter, QueryReplayCastFcn, NULL );
	r3Capsule mover = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.3f };
	r3World_CastMover( worldId, qorigin, &mover, qTranslation, qfilter, QueryReplayMoverFilterFcn,
					   NULL );
	r3World_CollideMover( worldId, qorigin, &mover, qfilter, QueryReplayPlaneFcn, NULL );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	for ( int i = 0; i < 12; ++i )
	{
		// Inject mutators mid-simulation
		if ( i == 6 )
		{
			r3Body_ApplyLinearImpulseToCenter( capsuleBodyId, (r3Vec3){ 2.0f, 0.0f, 0.0f }, true );
			r3Body_SetGravityScale( bodyId, 1.0f );
			r3Body_SetSafetyFactor( fastId, 0.4f );
			r3MoverJoint_SetMaxVelocityForce( moverJointId, 60.0f );
		}

		// The dynamic mover rebuilds its pogo every step, warm started from the old one
		if ( i >= 6 )
		{
			pogoDef.impulse = r3PogoJoint_GetImpulse( pogoJointId );
			pogoDef.velocity = r3PogoJoint_GetCurrentSpeed( pogoJointId );
			pogoDef.base.localFrameA.p =
				r3Body_GetLocalPoint( groundId, r3Body_GetPosition( moverBodyId ) );
			pogoDef.base.localFrameA.p.y = 1.0f;
			r3DestroyJoint( pogoJointId, false );
			pogoJointId = r3CreatePogoJoint( worldId, &pogoDef );
			r3MoverJoint_SetLinearVelocity( moverJointId, (r3Vec3){ -0.5f, 0.0f, 1.0f } );
		}
		// Issue queries mid-loop to exercise recording across steps
		if ( i == 3 )
		{
			r3World_OverlapAABB( worldId, qaabb, qfilter, QueryReplayOverlapFcn, NULL );
			r3World_CastRay( worldId, qorigin, qTranslation, qfilter, QueryReplayCastFcn, NULL );
		}

		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	// Free geometry allocated for this subtest
	r3DestroyHull( customHull );
	r3DestroyMesh( meshData );
	r3DestroyMesh( swapMeshData );
	r3DestroyHeightField( hf );
	r3DestroyCompound( compound );
	r3DestroyMesh( compoundMeshData );

	const uint8_t* recData = r3Recording_GetData( rec );
	int recSize = r3Recording_GetSize( rec );
	ENSURE( recSize > 0 );

	// Replay headless at worker count 1 and 4, a cross-thread determinism check matching Box2D.
	ENSURE( r3ValidateReplay( recData, recSize, 1 ) );
	ENSURE( r3ValidateReplay( recData, recSize, 4 ) );

	// File round-trip
	ENSURE( r3SaveRecordingToFile( rec, s_recPath ) );
	r3Recording* loaded = r3LoadRecordingFromFile( s_recPath );
	ENSURE( loaded != NULL );
	ENSURE( r3ValidateReplay( r3Recording_GetData( loaded ), r3Recording_GetSize( loaded ), 1 ) );
	r3DestroyRecording( loaded );

	// Drive the incremental player. Exercises per-frame stepping, restart, getters, and the
	// draw path beyond what r3ValidateReplay covers.
	{
		r3RecPlayer* player = r3CreatePlayer( recData, recSize, 1 );
		ENSURE( player != NULL );

		// Capture keyframes while every geometry kind is live. The default interval is longer
		// than this recording.
		r3RecPlayer_SetKeyframePolicy( player, r3RecPlayer_GetKeyframeBudget( player ), 4 );

		r3RecPlayerInfo info = r3RecPlayer_GetInfo( player );
		r3Vec3 recExtents = r3Sub( info.bounds.upperBound, info.bounds.lowerBound );
		ENSURE( recExtents.x > 0.0f && recExtents.y > 0.0f );

		// Build a no-op r3DebugDraw to exercise the draw path headlessly
		r3DebugDraw dd = r3DefaultDebugDraw();
		dd.DrawShapeFcn = RecTestDrawShape;
		dd.drawShapes = true;
		dd.drawingBounds = (r3AABB){ { -1.0e6f, -1.0e6f, -1.0e6f }, { 1.0e6f, 1.0e6f, 1.0e6f } };

		int frames = 0;
		while ( r3RecPlayer_StepFrame( player ) )
		{
			if ( frames % 2 == 0 )
			{
				r3RecPlayer_DrawFrameQueries( player, &dd, -1, -1 );
			}
			frames += 1;
		}
		ENSURE( frames == 12 );
		ENSURE( r3RecPlayer_GetFrame( player ) == 12 );
		ENSURE( r3RecPlayer_IsAtEnd( player ) );
		ENSURE( r3RecPlayer_HasDiverged( player ) == false );
		ENSURE( r3RecPlayer_GetKeyframeBytes( player ) > 0 );

		// Seek back onto the frame 4 keyframe, then skip forward onto the frame 8 keyframe. Each
		// restore rebuilds the compound from the registry, so a ray must still reach its tree and
		// the state hashes must hold through the re-stepped frames.
		int seekTargets[] = { 6, 9 };
		for ( int k = 0; k < 2; ++k )
		{
			r3RecPlayer_SeekFrame( player, seekTargets[k] );
			ENSURE( r3RecPlayer_GetFrame( player ) == seekTargets[k] );

			bool hitCompound = false;
			r3World_CastRay( r3RecPlayer_GetWorldId( player ), (r3Pos){ 30.0f, 10.0f, 0.0f },
							 (r3Vec3){ 0.0f, -20.0f, 0.0f }, r3DefaultQueryFilter(),
							 CompoundHitCastFcn, &hitCompound );
			ENSURE( hitCompound );
		}
		while ( r3RecPlayer_StepFrame( player ) )
		{
		}
		ENSURE( r3RecPlayer_GetFrame( player ) == 12 );
		ENSURE( r3RecPlayer_HasDiverged( player ) == false );

		// The trailing DestroyWorld is an end marker; the world stays valid after end
		ENSURE( r3World_IsValid( r3RecPlayer_GetWorldId( player ) ) );

		// Restart reproduces the same run without reloading the file
		r3RecPlayer_Restart( player );
		ENSURE( r3RecPlayer_GetFrame( player ) == 0 );
		ENSURE( r3RecPlayer_IsAtEnd( player ) == false );

		int frames2 = 0;
		while ( r3RecPlayer_StepFrame( player ) )
		{
			frames2 += 1;
		}
		ENSURE( frames2 == 12 );
		ENSURE( r3RecPlayer_HasDiverged( player ) == false );

		r3DestroyPlayer( player );
	}

	// The state hash only proves the op stream stayed aligned. Read the safety factor back out of
	// the replay world so a value that is written but never restored is caught too.
	{
		r3RecPlayer* player = r3CreatePlayer( recData, recSize, 1 );
		ENSURE( player != NULL );

		// Frame 0 replays the pre-step creates, so the def value is in place
		ENSURE( r3RecPlayer_StepFrame( player ) );
		ENSURE( ReplaySafetyFactor( player, "fastBody" ) == 0.1f );
		ENSURE( ReplaySafetyFactor( player, "dropBody" ) == 0.25f );

		// The setter is injected at frame 6
		while ( r3RecPlayer_StepFrame( player ) )
		{
		}
		ENSURE( ReplaySafetyFactor( player, "fastBody" ) == 0.4f );

		r3DestroyPlayer( player );
	}

	r3DestroyRecording( rec );
	remove( s_recPath );
	return 0;
}

// A transformed hull bakes its transform and non-uniform scale into fresh hull data at create time.
// It must be recorded like any other shape create, else its shape id allocation is invisible to the
// player and every later id drifts. A plain hull created after it would then mismatch on replay.
static int TransformedHullRoundTrip( void )
{
	r3Vec3 pts[8] = {
		{ -1.0f, -1.0f, -1.0f }, { 1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, -1.0f },
		{ -1.0f, 1.0f, -1.0f },	 { -1.0f, -1.0f, 1.0f }, { 1.0f, -1.0f, 1.0f },
		{ 1.0f, 1.0f, 1.0f },	 { -1.0f, 1.0f, 1.0f },
	};
	r3HullData* hull = r3CreateHull( pts, 8, 8 );
	ENSURE( hull != NULL );

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World_StartRecording( worldId, rec );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// Baked transform with a rotation and non-uniform scale, the path Unreal uses for instanced
	// hulls.
	r3Transform xf = { (r3Vec3){ 0.25f, 0.0f, -0.5f },
					   r3MakeQuatFromAxisAngle( (r3Vec3){ 0.0f, 0.0f, 1.0f }, 0.3f ) };
	r3Vec3 scl = { 1.5f, 0.5f, 2.0f };
	for ( int i = 0; i < 3; ++i )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ (float)( i * 3 ), 5.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeId sid = r3CreateTransformedHullShape( bodyId, &shapeDef, hull, xf, scl );
		ENSURE( r3Shape_IsValid( sid ) );
	}

	// A plain hull after the transformed ones: if the transformed creates desynced the id pool,
	// this shape's recorded id would not match what replay allocates and r3ValidateReplay would
	// fail.
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, 10.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeId sid = r3CreateHullShape( bodyId, &shapeDef, hull );
		ENSURE( r3Shape_IsValid( sid ) );
	}

	// Step past the keyframe interval so replay captures a keyframe. That path re-serializes the
	// live world and interns the baked hull, which must already be in the pre-seeded registry.
	for ( int i = 0; i < 20; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );
	r3DestroyHull( hull );

	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 ) );
	ENSURE( r3ValidateReplay( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 4 ) );

	r3DestroyRecording( rec );
	return 0;
}

// Patch the reserved header bytes to nonzero and confirm r3ValidateReplay ignores them.
// Guards a future change that starts validating them or shrinks the header.
static int ReservedHeaderBytes( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_StartRecording( worldId, rec );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3BodyDef bd = r3DefaultBodyDef();
	bd.type = r3_dynamicBody;
	bd.position = (r3Pos){ 0.0f, 5.0f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bd );
	r3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3ShapeDef sd = r3DefaultShapeDef();
	sd.density = 1.0f;
	r3CreateSphereShape( bodyId, &sd, &s );

	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* recData = r3Recording_GetData( rec );
	int recSize = r3Recording_GetSize( rec );
	ENSURE( recSize >= (int)sizeof( r3RecHeader ) );

	// Patch reserved fields at their byte offsets in r3RecHeader:
	//   byte 11 : reserved  (uint8_t at offset 11)
	//   bytes 16-19 : reserved2 (uint32_t at offset 16)
	//   bytes 20-23 : reserved3 (uint32_t at offset 20)
	uint8_t* patched = (uint8_t*)r3Alloc( (size_t)recSize );
	memcpy( patched, recData, (size_t)recSize );
	patched[11] = 0xAB;
	patched[16] = 0xCD;
	patched[17] = 0xEF;
	patched[18] = 0x12;
	patched[19] = 0x34;
	patched[20] = 0x56;
	patched[21] = 0x78;
	patched[22] = 0x9A;
	patched[23] = 0xBC;
	ENSURE( r3ValidateReplay( patched, recSize, 1 ) );
	r3Free( patched, (size_t)recSize );

	r3DestroyRecording( rec );
	return 0;
}

// A corrupt compound in the geometry registry must fail the replay cleanly. A stale version or a
// wrong kind is rejected when the shape is created and a truncated entry is rejected at load.
static int CorruptCompound( void )
{
	r3CompoundSphereDef sphereDef;
	sphereDef.sphere = (r3Sphere){ { 0.0f, 0.0f, 0.0f }, 1.0f };
	sphereDef.material = r3DefaultSurfaceMaterial();
	r3CompoundDef compoundDef;
	memset( &compoundDef, 0, sizeof( compoundDef ) );
	compoundDef.spheres = &sphereDef;
	compoundDef.sphereCount = 1;
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	int compoundByteCount = compound->byteCount;

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_StartRecording( worldId, rec );

	r3BodyDef bd = r3DefaultBodyDef();
	r3BodyId groundId = r3CreateBody( worldId, &bd );
	r3ShapeDef sd = r3DefaultShapeDef();
	r3CreateBakedCompoundShape( groundId, &sd, compound );

	bd.type = r3_dynamicBody;
	bd.position = (r3Pos){ 0.0f, 3.0f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bd );
	r3Sphere s = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3CreateSphereShape( bodyId, &sd, &s );

	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );

	const uint8_t* recData = r3Recording_GetData( rec );
	int recSize = r3Recording_GetSize( rec );
	ENSURE( r3ValidateReplay( recData, recSize, 1 ) );

	// The registry entry is a kind byte and a 4 byte length, then the blob, which leads with its
	// version
	uint64_t version = R3_COMPOUND_VERSION;
	int blobOffset = -1;
	for ( int i = 5; i + (int)sizeof( version ) <= recSize; ++i )
	{
		if ( memcmp( recData + i, &version, sizeof( version ) ) == 0 )
		{
			blobOffset = i;
			break;
		}
	}
	ENSURE( blobOffset > 0 );
	ENSURE( recData[blobOffset - 5] == (uint8_t)r3_geometryCompound );
	int32_t storedByteCount;
	memcpy( &storedByteCount, recData + blobOffset - 4, sizeof( storedByteCount ) );
	ENSURE( storedByteCount == compoundByteCount );

	uint8_t* patched = (uint8_t*)r3Alloc( (size_t)recSize );

	memcpy( patched, recData, (size_t)recSize );
	patched[blobOffset] ^= 0xFF;
	ENSURE( r3ValidateReplay( patched, recSize, 1 ) == false );

	memcpy( patched, recData, (size_t)recSize );
	int32_t shortByteCount = 8;
	memcpy( patched + blobOffset - 4, &shortByteCount, sizeof( shortByteCount ) );
	ENSURE( r3CreatePlayer( patched, recSize, 1 ) == NULL );

	memcpy( patched, recData, (size_t)recSize );
	int32_t zeroByteCount = 0;
	memcpy( patched + blobOffset - 4, &zeroByteCount, sizeof( zeroByteCount ) );
	ENSURE( r3CreatePlayer( patched, recSize, 1 ) == NULL );

	memcpy( patched, recData, (size_t)recSize );
	patched[blobOffset - 5] = (uint8_t)r3_geometryMesh;
	ENSURE( r3ValidateReplay( patched, recSize, 1 ) == false );

	r3Free( patched, (size_t)recSize );
	r3DestroyRecording( rec );
	return 0;
}

// Geometry that shares a content hash but differs in bytes must dedup exactly. Mirrors the keyframe
// flow that crashed: the seed appends every slot 1:1 (even byte-identical duplicates a hash
// collision left in an already-recorded file), then capture must resolve a live blob back to an
// existing slot without growing the registry. Forces the collision by handing the same hash to
// distinct blobs.
static int GeometryHashCollision( void )
{
	enum
	{
		n = 16
	};
	const uint64_t sharedHash = 0xABCD1234ull;

	r3GeometryRegistry reg = { 0 };

	uint8_t blobA[n];
	uint8_t blobB[n];
	memset( blobA, 0xAA, (size_t)n );
	memset( blobB, 0xBB, (size_t)n );

	// Distinct blobs colliding on the hash must become two entries, not a false dedup.
	uint32_t idA = r3InternGeometry( &reg, r3_geometryHull, sharedHash, blobA, n );
	uint32_t idB = r3InternGeometry( &reg, r3_geometryHull, sharedHash, blobB, n );
	ENSURE( idA != idB );
	ENSURE( reg.entries.count == 2 );

	// Re-interning either blob must find it through the hash chain and never grow the registry,
	// including the one shadowed behind the bucket head. The old single-entry lookup missed the
	// shadowed blob and appended a duplicate, which is exactly what tripped the keyframe assert.
	uint8_t blobA2[n];
	memset( blobA2, 0xAA, (size_t)n );
	ENSURE( r3InternGeometry( &reg, r3_geometryHull, sharedHash, blobA2, n ) == idA );
	ENSURE( reg.entries.count == 2 );

	uint8_t blobB2[n];
	memset( blobB2, 0xBB, (size_t)n );
	ENSURE( r3InternGeometry( &reg, r3_geometryHull, sharedHash, blobB2, n ) == idB );
	ENSURE( reg.entries.count == 2 );

	r3FreeRegistry( &reg );

	// Seed-then-capture: appending byte-identical duplicate slots keeps id == slot index, and a
	// later exact intern still resolves to one of them without appending a new entry.
	r3GeometryRegistry seeded = { 0 };
	uint8_t slot0[n];
	uint8_t slot1[n];
	uint8_t slot2[n];
	memset( slot0, 0xAA, (size_t)n );
	memset( slot1, 0xBB, (size_t)n );
	memset( slot2, 0xAA, (size_t)n ); // duplicate of slot0
	ENSURE( r3AppendGeometry( &seeded, r3_geometryHull, sharedHash, slot0, n ) == 0 );
	ENSURE( r3AppendGeometry( &seeded, r3_geometryHull, sharedHash, slot1, n ) == 1 );
	ENSURE( r3AppendGeometry( &seeded, r3_geometryHull, sharedHash, slot2, n ) == 2 );

	uint8_t live[n];
	memset( live, 0xAA, (size_t)n );
	uint32_t resolved = r3InternGeometry( &seeded, r3_geometryHull, sharedHash, live, n );
	ENSURE( seeded.entries.count == 3 );	  // no growth
	ENSURE( resolved == 0 || resolved == 2 ); // a valid slot index for that content
	ENSURE( seeded.entries.data[resolved].byteCount == n );
	ENSURE( memcmp( seeded.entries.data[resolved].bytes, slot0, (size_t)n ) == 0 );

	r3FreeRegistry( &seeded );
	return 0;
}

// Staged stepping must reveal a mid-stream body at its creation transform. A body created and given
// an impulse in one recorded step is first placed by CreateBody, then displaced by the following
// Step. Atomic replay fuses the two, so the body is only ever seen already moved. Staged replay
// parks between them so the pre-integration pose is drawable. Verify the parked pose is the
// creation transform, that atomic replay does not show it, and that the extra park does not perturb
// the end state.
static int StagedSeekAndQueryReplay( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3Recording* rec = r3CreateRecording( 0 );
	r3World_StartRecording( world, rec );
	for ( int i = 0; i < 4; ++i )
	{
		r3BodyDef body = r3DefaultBodyDef();
		body.position.x = 10.0 * i;
		r3ShapeDef shape = r3DefaultShapeDef();
		r3Sphere sphere = { .radius = 1.0f };
		r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &sphere );
		int hits = 0;
		r3AABB aabb = { { -2.0f, -2.0f, -2.0f }, { 32.0f, 2.0f, 2.0f } };
		for ( int query = 0; query <= i; ++query )
		{
			r3World_OverlapAABB( world, aabb, r3DefaultQueryFilter(), StopOverlapQuery, &hits );
		}
		r3World_Step( world, 1.0f / 60.0f, 1 );
	}
	r3World_StopRecording( world );
	r3DestroyWorld( world );

	r3RecPlayer* player = r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );
	r3RecPlayer_SetKeyframePolicy( player, 1, 1 );
	for ( int frame = 0; frame < 4; ++frame )
	{
		r3RecPlayer_SubStepFrame( player );
		ENSURE( r3RecPlayer_IsAtPreStep( player ) && r3RecPlayer_GetFrame( player ) == frame );
		ENSURE( r3RecPlayer_GetBodyCount( player ) == frame + 1 );
		ENSURE( r3RecPlayer_GetFrameQueryCount( player ) == frame + 1 );
		r3RecPlayer_SeekFrame( player, frame );
		ENSURE( !r3RecPlayer_IsAtPreStep( player ) && r3RecPlayer_GetFrame( player ) == frame );
		ENSURE( r3RecPlayer_GetBodyCount( player ) == frame );
		ENSURE( r3RecPlayer_GetFrameQueryCount( player ) == frame );
		r3RecPlayer_SubStepFrame( player );
		ENSURE( r3RecPlayer_StepFrame( player ) );
		ENSURE( !r3RecPlayer_IsAtPreStep( player ) && r3RecPlayer_GetFrame( player ) == frame + 1 );
		ENSURE( r3RecPlayer_GetFrameQueryCount( player ) == frame + 1 );
		ENSURE( r3RecPlayer_GetKeyframeBytes( player ) == 0 );
		ENSURE( !r3RecPlayer_HasDiverged( player ) );
	}
	r3RecPlayer_SetKeyframePolicy( player, 1024 * 1024, 1 );
	r3RecPlayer_Restart( player );
	ENSURE( r3RecPlayer_StepFrame( player ) );
	size_t singleKeyframeBytes = r3RecPlayer_GetKeyframeBytes( player );
	ENSURE( singleKeyframeBytes > 0 );
	r3RecPlayer_SetKeyframePolicy( player, singleKeyframeBytes, 1 );
	r3RecPlayer_Restart( player );
	while ( r3RecPlayer_StepFrame( player ) )
	{
		ENSURE( r3RecPlayer_GetKeyframeBytes( player ) <= singleKeyframeBytes );
	}
	r3RecPlayer_SeekFrame( player, 2 );
	ENSURE( r3RecPlayer_GetBodyCount( player ) == 2 && r3RecPlayer_GetFrameQueryCount( player ) == 2 );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

static int SnapshotPendingEndEvents( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.gravity = r3Vec3_zero;
	r3WorldId source = r3CreateWorld( &def );
	r3ShapeDef shape = r3DefaultShapeDef();
	shape.enableContactEvents = true;
	shape.enableSensorEvents = true;
	r3Sphere sphere = { .radius = 1.0f };
	r3BodyDef body = r3DefaultBodyDef();
	r3CreateSphereShape( r3CreateBody( source, &body ), &shape, &sphere );
	body.position.y = 10.0;
	shape.isSensor = true;
	r3ShapeId sensor = r3CreateSphereShape( r3CreateBody( source, &body ), &shape, &sphere );
	body.type = r3_dynamicBody;
	body.position.x = 1.5;
	body.position.y = 0.0;
	shape.isSensor = false;
	r3ShapeId touching = r3CreateSphereShape( r3CreateBody( source, &body ), &shape, &sphere );
	body.position.x = 0.5;
	body.position.y = 10.0;
	r3BodyId visitor = r3CreateBody( source, &body );
	r3CreateSphereShape( visitor, &shape, &sphere );
	r3World_Step( source, 1.0f / 60.0f, 1 );
	ENSURE( r3World_GetContactEvents( source ).beginCount == 1 );
	ENSURE( r3World_GetSensorEvents( source ).beginCount == 1 );
	r3DestroyShape( touching, true );
	r3DestroyShape( sensor, true );

	r3Recording* rec = r3CreateRecording( 0 );
	r3World_StartRecording( source, rec );
	// The first replay op may sleep a body before any move events exist.
	r3Body_SetAwake( visitor, false );
	r3World_Step( source, 1.0f / 60.0f, 1 );
	r3ContactEvents sourceContacts = r3World_GetContactEvents( source );
	r3SensorEvents sourceSensors = r3World_GetSensorEvents( source );
	ENSURE( sourceContacts.endCount == 1 && sourceSensors.endCount == 1 );
	r3World_StopRecording( source );

	r3RecPlayer* player = r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );
	r3WorldId replay = r3RecPlayer_GetWorldId( player );
	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( r3World_GetBodyEvents( replay ).moveCount == 0 );
		ENSURE( r3World_GetContactEvents( replay ).endCount == 0 );
		ENSURE( r3World_GetSensorEvents( replay ).endCount == 0 );
		ENSURE( r3RecPlayer_StepFrame( player ) && !r3RecPlayer_HasDiverged( player ) );
		r3ContactEvents contacts = r3World_GetContactEvents( replay );
		r3SensorEvents sensors = r3World_GetSensorEvents( replay );
		ENSURE( contacts.endCount == 1 && sensors.endCount == 1 );
		ENSURE( contacts.endEvents[0].shapeIdA.index1 == sourceContacts.endEvents[0].shapeIdA.index1 );
		ENSURE( contacts.endEvents[0].contactId.generation == sourceContacts.endEvents[0].contactId.generation );
		ENSURE( contacts.endEvents[0].contactId.world0 == replay.index1 - 1 );
		ENSURE( sensors.endEvents[0].sensorShapeId.index1 == sensor.index1 );
		ENSURE( sensors.endEvents[0].sensorShapeId.world0 == replay.index1 - 1 );
		r3RecPlayer_SeekFrame( player, 0 );
	}
	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	r3DestroyWorld( source );
	return 0;
}

static int InterleavedReplayUnitsAndFinalFrame( void )
{
	float applicationScale = r3GetLengthUnitsPerMeter();
	const float scales[] = { 1.0f, 10.0f };
	r3Recording* recordings[2];
	for ( int i = 0; i < 2; ++i )
	{
		float scale = scales[i];
		r3SetLengthUnitsPerMeter( scale );
		r3WorldDef def = r3DefaultWorldDef();
		def.speedOfLight = 10.0 * scale;
		def.gravity.y = -10.0f * scale;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef body = r3DefaultBodyDef();
		r3ShapeDef shape = r3DefaultShapeDef();
		r3BoxHull floor = r3MakeBoxHull( 2.0f * scale, 0.5f * scale, 2.0f * scale );
		r3CreateHullShape( r3CreateBody( world, &body ), &shape, &floor.base );
		body.type = r3_dynamicBody;
		body.position.y = 0.9f * scale;
		r3BodyId ball = r3CreateBody( world, &body );
		r3Sphere sphere = { .radius = 0.5f * scale };
		r3CreateSphereShape( ball, &shape, &sphere );
		recordings[i] = r3CreateRecording( 0 );
		r3World_StartRecording( world, recordings[i] );
		for ( int frame = 0; frame < 8; ++frame )
		{
			int hits = 0;
			r3AABB bounds = { { -2 * scale, -2 * scale, -2 * scale }, { 2 * scale, 2 * scale, 2 * scale } };
			r3World_OverlapAABB( world, bounds, r3DefaultQueryFilter(), StopOverlapQuery, &hits );
			r3World_Step( world, 0.05f, 2 );
		}
		// This input is valid for validation but never belongs to a completed player frame.
		r3Body_SetLinearVelocity( ball, (r3Vec3){ scale, 0, 0 } );
		r3World_StopRecording( world );
		r3DestroyWorld( world );
	}
	r3SetLengthUnitsPerMeter( applicationScale );

	r3RecPlayer* players[2];
	for ( int i = 0; i < 2; ++i )
	{
		const void* data = r3Recording_GetData( recordings[i] );
		int size = r3Recording_GetSize( recordings[i] );
		ENSURE( r3ValidateReplay( data, size, 4 ) );
		players[i] = r3CreatePlayer( data, size, 4 );
		ENSURE( players[i] != NULL && r3RecPlayer_GetInfo( players[i] ).lengthScale == scales[i] );
		r3RecPlayer_SetKeyframePolicy( players[i], 1024 * 1024, 2 );
		ENSURE( r3GetLengthUnitsPerMeter() == applicationScale );
	}
	for ( int frame = 0; frame < 8; ++frame )
	{
		for ( int i = 0; i < 2; ++i )
		{
			ENSURE( r3RecPlayer_StepFrame( players[i] ) && !r3RecPlayer_HasDiverged( players[i] ) );
			ENSURE( r3GetLengthUnitsPerMeter() == applicationScale );
		}
	}
	for ( int i = 0; i < 2; ++i )
	{
		r3RecPlayer* player = players[i];
		r3BodyId ball = r3RecPlayer_GetBodyId( player, 1 );
		ENSURE( r3Body_GetLinearVelocity( ball ).x == 0.0f );
		ENSURE( !r3RecPlayer_StepFrame( player ) && r3RecPlayer_IsAtEnd( player ) );
		ENSURE( r3Body_GetLinearVelocity( ball ).x == 0.0f && r3RecPlayer_GetFrameQueryCount( player ) == 1 );
		r3RecPlayer_SeekFrame( player, 5 );
		r3RecPlayer_SeekFrame( player, 8 );
		ENSURE( !r3RecPlayer_HasDiverged( player ) && r3RecPlayer_GetFrameQueryCount( player ) == 1 );
		r3DestroyPlayer( player );
		r3DestroyRecording( recordings[i] );
		ENSURE( r3GetLengthUnitsPerMeter() == applicationScale );
	}
	return 0;
}

static int StagedStepCreationPose( void )
{
	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_SetGravity( worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	r3World_StartRecording( worldId, rec );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// A few empty steps so the creation lands inside the stream, not at frame 0.
	const int leadFrames = 3;
	for ( int i = 0; i < leadFrames; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	// The creation transform under test. No ground, so the body is the only create and stays
	// ballistic. Components are exact in float so the round-trip pose compares tight.
	const r3Pos spawn = { 1.0, 20.0, -2.0 };
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = spawn;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Impulse along +x so the first integrated step moves the body a visible distance off the
	// spawn.
	r3Body_ApplyLinearImpulseToCenter( bodyId, (r3Vec3){ 5.0f, 0.0f, 0.0f }, true );

	const int creationFrame = leadFrames + 1;
	r3World_Step( worldId, timeStep, subStepCount ); // advances to creationFrame

	const int totalFrames = creationFrame + 3;
	for ( int i = creationFrame; i < totalFrames; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* data = r3Recording_GetData( rec );
	int sz = r3Recording_GetSize( rec );

	// Atomic replay fuses the create and its step, so at the creation frame the body is already
	// integrated and displaced along +x. Capture that pose and the final state hash.
	r3RecPlayer* atomic = r3CreatePlayer( data, sz, 1 );
	ENSURE( atomic != NULL );
	r3Pos atomicPose = { 0.0, 0.0, 0.0 };
	while ( !r3RecPlayer_IsAtEnd( atomic ) )
	{
		r3RecPlayer_StepFrame( atomic );
		if ( r3RecPlayer_GetFrame( atomic ) == creationFrame )
		{
			r3BodyId id = r3RecPlayer_GetBodyId( atomic, 0 );
			ENSURE( r3Body_IsValid( id ) );
			atomicPose = r3Body_GetPosition( id );
		}
	}
	ENSURE( r3RecPlayer_GetFrame( atomic ) == totalFrames );
	ENSURE( !r3RecPlayer_HasDiverged( atomic ) );
	ENSURE( atomicPose.x - spawn.x > 0.01 ); // the impulse moved it before it was ever seen
	uint64_t atomicHash = r3HashWorldState( r3GetWorldFromId( r3RecPlayer_GetWorldId( atomic ) ) );
	r3DestroyPlayer( atomic );

	// Staged replay: step forward until the first pre-step park. It must sit at the creation
	// frame's pre-integration state with the new body at exactly its spawn transform.
	r3RecPlayer* staged = r3CreatePlayer( data, sz, 1 );
	ENSURE( staged != NULL );
	while ( !r3RecPlayer_IsAtEnd( staged ) )
	{
		r3RecPlayer_SubStepFrame( staged );
		if ( r3RecPlayer_IsAtPreStep( staged ) )
		{
			break;
		}
	}
	ENSURE( r3RecPlayer_IsAtPreStep( staged ) );
	ENSURE( r3RecPlayer_GetFrame( staged ) ==
			creationFrame - 1 ); // parked before the step, frame not advanced

	r3BodyId stagedId = r3RecPlayer_GetBodyId( staged, 0 );
	ENSURE( r3Body_IsValid( stagedId ) );
	r3Pos parkPose = r3Body_GetPosition( stagedId );
	ENSURE_SMALL( parkPose.x - spawn.x, 1.0e-4 );
	ENSURE_SMALL( parkPose.y - spawn.y, 1.0e-4 );
	ENSURE_SMALL( parkPose.z - spawn.z, 1.0e-4 );

	// Finishing the frame integrates the body, so it leaves the spawn pose on the next advance.
	r3RecPlayer_SubStepFrame( staged );
	ENSURE( r3RecPlayer_GetFrame( staged ) == creationFrame );
	ENSURE( !r3RecPlayer_IsAtPreStep( staged ) );

	// Run staged to the end: the same op stream, so it must land on the atomic end state bit for
	// bit.
	while ( !r3RecPlayer_IsAtEnd( staged ) )
	{
		r3RecPlayer_SubStepFrame( staged );
	}
	ENSURE( r3RecPlayer_GetFrame( staged ) == totalFrames );
	ENSURE( !r3RecPlayer_HasDiverged( staged ) );
	uint64_t stagedHash = r3HashWorldState( r3GetWorldFromId( r3RecPlayer_GetWorldId( staged ) ) );
	ENSURE( stagedHash == atomicHash );
	r3DestroyPlayer( staged );

	r3DestroyRecording( rec );
	return 0;
}

// Shape names are debug only and do not feed the determinism hash, so r3ValidateReplay cannot catch
// a broken name round-trip. Replay through the player and read the names back to prove the def
// field and the ShapeSetName op survive serialization.
static int ShapeNameReplay( void )
{
	const char* names[3] = {
		"def",
		"set",
		"abcdefghijklmnopqrstuvwxyz",
	};

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_StartRecording( worldId, rec );

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// One shape per body so read-back never depends on per-body shape ordering.
	for ( int i = 0; i < 3; ++i )
	{
		r3BodyDef bd = r3DefaultBodyDef();
		bd.type = r3_dynamicBody;
		bd.position = (r3Pos){ 3.0f * (float)i, 5.0f, 0.0f };
		r3BodyId body = r3CreateBody( worldId, &bd );

		r3ShapeDef sd = r3DefaultShapeDef();
		sd.density = 1.0f;
		if ( i != 1 )
		{
			sd.name = names[i];
		}
		r3ShapeId shape = r3CreateSphereShape( body, &sd, &sphere );
		if ( i == 1 )
		{
			r3Shape_SetName( shape, names[i] );
		}
	}

	for ( int i = 0; i < 4; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* data = r3Recording_GetData( rec );
	int sz = r3Recording_GetSize( rec );

	r3RecPlayer* player = r3CreatePlayer( data, sz, 1 );
	ENSURE( player != NULL );
	while ( r3RecPlayer_StepFrame( player ) )
	{
	}
	ENSURE( r3RecPlayer_HasDiverged( player ) == false );

	// Body ordinals follow creation order in the replayed world.
	for ( int i = 0; i < 3; ++i )
	{
		r3BodyId body = r3RecPlayer_GetBodyId( player, i );
		ENSURE( r3Body_IsValid( body ) );

		r3ShapeId shape;
		ENSURE( r3Body_GetShapes( body, &shape, 1 ) == 1 );
		const char* got = r3Shape_GetName( shape );
		ENSURE( got != NULL );

		int srcLen = (int)strlen( names[i] );
		ENSURE( (int)strlen( got ) == srcLen );
		if ( srcLen > 0 )
		{
			ENSURE( strncmp( got, names[i], (size_t)srcLen ) == 0 );
		}
	}

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

// A box sliding across a mesh floor, with the option to swap both geometries and retune a
// per-triangle material part way through. Returns the final state hash so the caller can prove the
// mutations move the simulation. Recording is optional so the same scene serves as the control.
static uint64_t RunGeometryMutatorScene( r3Recording* rec, bool mutate, const r3MeshData* meshA,
										 const r3MeshData* meshB, const r3HullData* swapHull,
										 float swapFriction )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.workerCount = 1;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	if ( rec != NULL )
	{
		r3World_StartRecording( worldId, rec );
	}

	// The mesh body is created first so its ordinal is stable for the read back after replay.
	r3SurfaceMaterial meshMaterials[2] = { r3DefaultSurfaceMaterial(), r3DefaultSurfaceMaterial() };
	meshMaterials[1].friction = 0.05f;

	r3BodyDef meshBodyDef = r3DefaultBodyDef();
	meshBodyDef.type = r3_staticBody;
	r3BodyId meshBodyId = r3CreateBody( worldId, &meshBodyDef );

	r3ShapeDef meshShapeDef = r3DefaultShapeDef();
	meshShapeDef.materials = meshMaterials;
	meshShapeDef.materialCount = 2;
	r3ShapeId meshShapeId =
		r3CreateMeshShape( meshBodyId, &meshShapeDef, meshA, (r3Vec3){ 1.0f, 1.0f, 1.0f } );

	r3BodyDef boxBodyDef = r3DefaultBodyDef();
	boxBodyDef.type = r3_dynamicBody;
	boxBodyDef.position = (r3Pos){ -2.0f, 2.0f, 0.0f };
	boxBodyDef.linearVelocity = (r3Vec3){ 4.0f, 0.0f, 0.0f };
	r3BodyId boxBodyId = r3CreateBody( worldId, &boxBodyDef );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3ShapeDef boxShapeDef = r3DefaultShapeDef();
	boxShapeDef.density = 1.0f;
	r3ShapeId boxShapeId = r3CreateHullShape( boxBodyId, &boxShapeDef, &box.base );

	float timeStep = 1.0f / 60.0f;
	for ( int i = 0; i < 10; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );
	}

	if ( mutate )
	{
		r3Shape_SetHull( boxShapeId, swapHull );
		r3Shape_SetMesh( meshShapeId, meshB, (r3Vec3){ 1.0f, 1.0f, 1.0f } );

		r3SurfaceMaterial grippy = r3DefaultSurfaceMaterial();
		grippy.friction = swapFriction;
		r3Shape_SetMeshMaterial( meshShapeId, grippy, 1 );
	}

	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );
	}

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );

	if ( rec != NULL )
	{
		r3World_StopRecording( worldId );
	}
	r3DestroyWorld( worldId );

	return hash;
}

// Swapping a shape's hull or mesh, or retuning one of its per-triangle materials, is a world
// mutation like any other and has to ride the stream. The geometry pair interns into the registry
// at the record site so replay rebuilds the same shape instead of running on the geometry it was
// created with. The control run proves the mutations move the simulation, so the state hash gate
// has teeth, and the read back covers each op on its own where dynamics alone would not.
static int GeometryMutatorReplay( void )
{
	// Two flat floors with different triangulations, both carrying two material slots so the
	// material index stays live across the swap.
	r3MeshData* meshA = r3CreateGridMesh( 8, 8, 2.0f, 2, false );
	ENSURE( meshA != NULL );
	r3MeshData* meshB = r3CreateGridMesh( 12, 12, 1.5f, 2, false );
	ENSURE( meshB != NULL );
	ENSURE( meshA->triangleCount != meshB->triangleCount );

	r3BoxHull swapHull = r3MakeBoxHull( 0.25f, 1.5f, 0.25f );
	const float swapFriction = 0.95f;

	uint64_t controlHash =
		RunGeometryMutatorScene( NULL, false, meshA, meshB, &swapHull.base, swapFriction );

	r3Recording* rec = r3CreateRecording( 0 );
	ENSURE( rec != NULL );
	uint64_t mutatedHash =
		RunGeometryMutatorScene( rec, true, meshA, meshB, &swapHull.base, swapFriction );

	// Without this the replay gate below could pass on a recording that never carried the ops.
	ENSURE( mutatedHash != controlHash );

	const uint8_t* data = r3Recording_GetData( rec );
	int size = r3Recording_GetSize( rec );
	ENSURE( size > 0 );

	ENSURE( r3ValidateReplay( data, size, 1 ) );
	ENSURE( r3ValidateReplay( data, size, 4 ) );

	r3RecPlayer* player = r3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );
	while ( r3RecPlayer_StepFrame( player ) )
	{
	}
	ENSURE( r3RecPlayer_HasDiverged( player ) == false );

	// Body ordinals follow creation order in the replayed world.
	r3BodyId replayMeshBody = r3RecPlayer_GetBodyId( player, 0 );
	r3BodyId replayBoxBody = r3RecPlayer_GetBodyId( player, 1 );
	ENSURE( r3Body_IsValid( replayMeshBody ) && r3Body_IsValid( replayBoxBody ) );

	r3ShapeId replayMeshShape;
	ENSURE( r3Body_GetShapes( replayMeshBody, &replayMeshShape, 1 ) == 1 );
	r3ShapeId replayBoxShape;
	ENSURE( r3Body_GetShapes( replayBoxBody, &replayBoxShape, 1 ) == 1 );

	const r3HullData* replayHull = r3Shape_GetHull( replayBoxShape );
	ENSURE( replayHull != NULL );
	ENSURE( replayHull->hash == swapHull.base.hash );

	r3Mesh replayMesh = r3Shape_GetMesh( replayMeshShape );
	ENSURE( replayMesh.data != NULL );
	ENSURE( replayMesh.data->hash == meshB->hash );
	ENSURE( replayMesh.data->triangleCount == meshB->triangleCount );

	r3SurfaceMaterial replayMaterial = r3Shape_GetMeshSurfaceMaterial( replayMeshShape, 1 );
	ENSURE( replayMaterial.friction == swapFriction );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	r3DestroyMesh( meshA );
	r3DestroyMesh( meshB );
	return 0;
}

static int RelativisticReplayCheckpoints( void )
{
	enum
	{
		frameCount = 24
	};
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.speedOfLight = 64.1250000001;
	worldDef.maxGamma = 4.2500000001;
	worldDef.maximumLinearSpeed = 30.0f;
	worldDef.gravityModel = r3_gravityModelOff;
	worldDef.contractShapes = false;
	worldDef.enableEnergyAccounting = true;
	worldDef.workerCount = 1;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 0.5f;
	r3Sphere sphere = { .radius = 0.5f };

	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId wall = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( wall, &shapeDef, &sphere );
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -3.0;
	bodyDef.linearVelocity.x = 20.0f;
	bodyDef.angularVelocity.z = 2.0f;
	r3BodyId mover = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( mover, &shapeDef, &sphere );
	r3Body_SetInternalEnergy( mover, 16.1250000001 );
	r3World_Step( worldId, 1.0f / 64.0f, 2 );
	ENSURE( r3Body_GetProperTime( mover ) > 0.0 );

	uint64_t hashes[frameCount + 1];
	double heat[frameCount + 1];
	double properTime[frameCount + 1];
	double spinEnergy[frameCount + 1];
	r3World* world = r3GetWorldFromId( worldId );
	r3Recording* rec = r3CreateRecording( 0 );
	r3World_StartRecording( worldId, rec );
	for ( int frame = 0; frame <= frameCount; ++frame )
	{
		if ( frame == 10 )
		{
			r3World_SetGravityModel( worldId, r3_gravityModelUniformForce );
			r3World_SetMaxGamma( worldId, 2.3300000001 );
			r3World_SetMaximumLinearSpeed( worldId, 25.0f );
			r3World_SetContractShapes( worldId, true );
			r3World_SetEnergyAccounting( worldId, false );
			r3Body_SetInternalEnergy( mover, 8.2500000001 );
			r3Body_ApplyAngularImpulse( mover, (r3Vec3){ 0.0f, 0.0f, 0.1f }, true );
		}
		if ( frame > 0 )
		{
			r3World_Step( worldId, 1.0f / 64.0f, 2 );
		}
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( worldId );
		for ( int reason = 0; reason < r3_relativityFallbackReasonCount; ++reason )
		{
			ENSURE( report.entries[reason].classicalCount == 0 && report.entries[reason].skippedCount == 0 );
		}
		hashes[frame] = r3HashWorldState( world );
		heat[frame] = r3Body_GetInternalEnergy( mover );
		properTime[frame] = r3Body_GetProperTime( mover );
		spinEnergy[frame] = r3Body_GetEnergyBreakdown( mover ).restFrameSpinEnergy;
	}
	// The recorded inelastic collision itself must heat the mover, independently of the edit.
	ENSURE( heat[9] > heat[0] );
	ENSURE( heat[10] == 8.2500000001 );
	ENSURE( spinEnergy[10] > spinEnergy[0] );
	r3World_StopRecording( worldId );
	r3DestroyWorld( worldId );

	const uint8_t* data = r3Recording_GetData( rec );
	int size = r3Recording_GetSize( rec );
	ENSURE( r3ValidateReplay( data, size, 4 ) );
	r3RecPlayer* player = r3CreatePlayer( data, size, 1 );
	ENSURE( player != NULL );
	r3RecPlayer_SetKeyframePolicy( player, 32 * 1024 * 1024, 2 );
	r3WorldId replayId = r3RecPlayer_GetWorldId( player );
	r3World* replay = r3GetWorldFromId( replayId );
	ENSURE( replay->relativityMode == r3_relativitySpecial );
	ENSURE( replay->relativityFallbackPolicy == r3_relativityFallbackStrict );
	ENSURE( replay->speedOfLight == worldDef.speedOfLight );
	ENSURE( replay->automaticLinearSpeedLimit == false );
	ENSURE( replay->gravityModel == r3_gravityModelOff );
	ENSURE( replay->contractShapes == false );
	ENSURE( r3HashWorldState( replay ) == hashes[0] );
	for ( int frame = 1; frame <= frameCount; ++frame )
	{
		ENSURE( r3RecPlayer_StepFrame( player ) );
		ENSURE( r3HashWorldState( replay ) == hashes[frame] );
	}
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3RecPlayer_GetKeyframeBytes( player ) > 0 );

	// Choose targets one step past a keyframe, on both sides of the settings change.
	const int targets[] = { 7, 21, 0, 7, frameCount };
	for ( int i = 0; i < ARRAY_COUNT( targets ); ++i )
	{
		int frame = targets[i];
		r3RecPlayer_SeekFrame( player, frame );
		ENSURE( r3RecPlayer_GetFrame( player ) == frame );
		ENSURE( !r3RecPlayer_HasDiverged( player ) );
		r3BodyId replayBody = r3RecPlayer_GetBodyId( player, 1 );
		ENSURE( r3Body_IsValid( replayBody ) );
		ENSURE( r3HashWorldState( replay ) == hashes[frame] );
		ENSURE( r3Body_GetProperTime( replayBody ) == properTime[frame] );
		ENSURE( r3Body_GetInternalEnergy( replayBody ) == heat[frame] );
		ENSURE( r3Body_GetEnergyBreakdown( replayBody ).restFrameSpinEnergy == spinEnergy[frame] );
		ENSURE( r3World_GetMaxGamma( replayId ) == ( frame < 10 ? worldDef.maxGamma : 2.3300000001 ) );
		ENSURE( r3World_GetEnergyAccounting( replayId ) == ( frame < 10 ) );
	}

	// A clock-only divergence leaves pose and velocity intact yet fails the frame-0 hash.
	r3RecPlayer_Restart( player );
	r3BodyId replayBody = r3RecPlayer_GetBodyId( player, 1 );
	r3BodySim* sim = r3GetBodySim( replay, r3GetBodyFullId( replay, replayBody ) );
	sim->properTime += 1.0;
	ENSURE( r3RecPlayer_StepFrame( player ) );
	ENSURE( r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3RecPlayer_GetDivergeFrame( player ) == 0 );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	return 0;
}

static int ReplayEnableRelativityBeforeFirstStep( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.relativityFallbackPolicy = r3_relativityFallbackCompatibility;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3Recording* rec = r3CreateRecording( 0 );
	r3World_StartRecording( worldId, rec );
	r3World_SetSpeedOfLight( worldId, 1250.1250000001 );
	r3World_SetRelativityMode( worldId, r3_relativitySpecial );
	r3World_SetGravityModel( worldId, r3_gravityModelOff );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearVelocity.x = 600.0f;
	r3BodyId body = r3CreateBody( worldId, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( body, &shapeDef, &sphere );
	r3World_Step( worldId, 1.0f / 64.0f, 1 );
	r3World_StopRecording( worldId );
	ENSURE( r3Body_GetLinearVelocity( body ).x > 400.0f );

	r3RecPlayer* player = r3CreatePlayer( r3Recording_GetData( rec ), r3Recording_GetSize( rec ), 1 );
	ENSURE( player != NULL );
	r3WorldId replay = r3RecPlayer_GetWorldId( player );
	ENSURE( r3World_GetRelativityMode( replay ) == r3_relativityOff );
	ENSURE( r3RecPlayer_StepFrame( player ) );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );
	ENSURE( r3World_GetRelativityMode( replay ) == r3_relativitySpecial );
	ENSURE( r3World_GetSpeedOfLight( replay ) == 1250.1250000001 );
	ENSURE( r3World_GetMaximumLinearSpeed( replay ) == r3World_GetMaximumLinearSpeed( worldId ) );
	r3RecPlayer_Restart( player );
	ENSURE( r3World_GetRelativityMode( replay ) == r3_relativityOff );
	ENSURE( r3RecPlayer_StepFrame( player ) );
	ENSURE( !r3RecPlayer_HasDiverged( player ) );

	r3DestroyPlayer( player );
	r3DestroyRecording( rec );
	r3DestroyWorld( worldId );
	return 0;
}

int RecordingTest( void )
{
	RUN_SUBTEST( GeometryHashCollision );
	RUN_SUBTEST( ShapeNameReplay );
	RUN_SUBTEST( SphereRoundTrip );
	RUN_SUBTEST( EmptyWorldRoundTrip );
	RUN_SUBTEST( HullDedup );
	RUN_SUBTEST( MidStreamNoContacts );
	RUN_SUBTEST( MidStreamContacts );
	RUN_SUBTEST( RelativisticReplayCheckpoints );
	RUN_SUBTEST( ReplayEnableRelativityBeforeFirstStep );
	RUN_SUBTEST( CrossWidthReplay );
	RUN_SUBTEST( StagedStepCreationPose );
	RUN_SUBTEST( StagedSeekAndQueryReplay );
	RUN_SUBTEST( SnapshotPendingEndEvents );
	RUN_SUBTEST( InterleavedReplayUnitsAndFinalFrame );
	RUN_SUBTEST( ScrubBackward );
	RUN_SUBTEST( SeekWithHull );
	RUN_SUBTEST( DebugShapeCallbacks );
	RUN_SUBTEST( PlayerAccessors );
	RUN_SUBTEST( KeyframeHandleReuse );
	RUN_SUBTEST( QueryReplay );
	RUN_SUBTEST( TerminatedQueryReplay );
	RUN_SUBTEST( TaggedQuery );
	RUN_SUBTEST( TransformedHullRoundTrip );
	RUN_SUBTEST( GeometryMutatorReplay );
	RUN_SUBTEST( AllOps );
	RUN_SUBTEST( ReservedHeaderBytes );
	RUN_SUBTEST( CorruptCompound );
	return 0;
}
