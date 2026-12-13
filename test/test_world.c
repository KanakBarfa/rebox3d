// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "benchmarks.h"
#include "body.h"
#include "dynamic_tree.h"
#include "overflow_color.h"
#include "physics_world.h"
#include "recording.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <float.h>
#include <stdio.h>
#include <string.h>

// This is a simple example of building and running a simulation
// using ReBox3d. Here we create a large ground box and a small dynamic
// box.
// There are no graphics for this example. ReBox3d is meant to be used
// with your rendering engine in your game engine.
int HelloWorld( void )
{
	// Construct a world object, which will hold and simulate the rigid bodies.
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = (r3Vec3){ 0.0f, -10.0f, 0.0f };

	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	// Define the ground body.
	r3BodyDef groundBodyDef = r3DefaultBodyDef();
	groundBodyDef.position = (r3Pos){ 0.0f, -10.0f, 0.0f };

	// Call the body factory which allocates memory for the ground body
	// from a pool and creates the ground box shape (also from a pool).
	// The body is also added to the world.
	r3BodyId groundId = r3CreateBody( worldId, &groundBodyDef );
	ENSURE( r3Body_IsValid( groundId ) );

	// Define the ground box shape. The extents are the half-widths of the box.
	r3BoxHull groundBox = r3MakeBoxHull( 50.0f, 10.0f, 50.0f );

	// Add the box shape to the ground body.
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	// Define the dynamic body. We set its position and call the body factory.
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 4.0f, 0.0f };

	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	// Define another box shape for our dynamic body.
	r3BoxHull dynamicBox = r3MakeCubeHull( 1.0f );

	// Define the dynamic body shape
	r3ShapeDef shapeDef = r3DefaultShapeDef();

	// Set the box density to be non-zero, so it will be dynamic.
	shapeDef.density = 1.0f;

	// Override the default friction.
	shapeDef.baseMaterial.friction = 0.3f;

	// Add the shape to the body.
	r3CreateHullShape( bodyId, &shapeDef, &dynamicBox.base );

	// Prepare for simulation. Typically we use a time step of 1/60 of a
	// second (60Hz) and 4 sub-steps. This provides a high quality simulation
	// in most game scenarios.
	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	r3Pos position = r3Body_GetPosition( bodyId );
	r3Quat rotation = r3Body_GetRotation( bodyId );

	// This is our little game loop.
	for ( int i = 0; i < 90; ++i )
	{
		// Instruct the world to perform a single step of simulation.
		// It is generally best to keep the time step and iterations fixed.
		r3World_Step( worldId, timeStep, subStepCount );

		// Now print the position and angle of the body.
		position = r3Body_GetPosition( bodyId );
		rotation = r3Body_GetRotation( bodyId );

		// printf("%4.2f %4.2f %4.2f\n", position.x, position.y, r3Rot_GetAngle(rotation));
	}

	// When the world destructor is called, all bodies and joints are freed. This can
	// create orphaned ids, so be careful about your world management.
	r3DestroyWorld( worldId );

	ENSURE_SMALL( position.y - 1.00f, 0.01f );
	ENSURE_SMALL( rotation.v.x, 0.01f );
	ENSURE_SMALL( rotation.v.z, 0.01f );

	return 0;
}

int EmptyWorld( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) == true );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 1;

	for ( int i = 0; i < 60; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	r3DestroyWorld( worldId );

	ENSURE( r3World_IsValid( worldId ) == false );

	return 0;
}

#define BODY_COUNT 10
int DestroyAllBodiesWorld( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) == true );

	int count = 0;
	bool creating = true;

	r3BodyId bodyIds[BODY_COUNT];
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BoxHull cube = r3MakeCubeHull( 0.5f );

	for ( int i = 0; i < 2 * BODY_COUNT + 10; ++i )
	{
		if ( creating )
		{
			if ( count < BODY_COUNT )
			{
				bodyIds[count] = r3CreateBody( worldId, &bodyDef );

				r3ShapeDef shapeDef = r3DefaultShapeDef();
				r3CreateHullShape( bodyIds[count], &shapeDef, &cube.base );
				count += 1;
			}
			else
			{
				creating = false;
			}
		}
		else if ( count > 0 )
		{
			r3DestroyBody( bodyIds[count - 1] );
			bodyIds[count - 1] = r3_nullBodyId;
			count -= 1;
		}

		r3World_Step( worldId, 1.0f / 60.0f, 3 );
	}

	r3Counters counters = r3World_GetCounters( worldId );
	ENSURE( counters.bodyCount == 0 );

	r3DestroyWorld( worldId );

	ENSURE( r3World_IsValid( worldId ) == false );

	return 0;
}

static int TestIsValid( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	r3BodyDef bodyDef = r3DefaultBodyDef();

	r3BodyId bodyId1 = r3CreateBody( worldId, &bodyDef );
	ENSURE( r3Body_IsValid( bodyId1 ) == true );

	r3BodyId bodyId2 = r3CreateBody( worldId, &bodyDef );
	ENSURE( r3Body_IsValid( bodyId2 ) == true );

	r3DestroyBody( bodyId1 );
	ENSURE( r3Body_IsValid( bodyId1 ) == false );

	r3DestroyBody( bodyId2 );
	ENSURE( r3Body_IsValid( bodyId2 ) == false );

	r3DestroyWorld( worldId );

	ENSURE( r3World_IsValid( worldId ) == false );
	ENSURE( r3Body_IsValid( bodyId2 ) == false );
	ENSURE( r3Body_IsValid( bodyId1 ) == false );

	return 0;
}

#define WORLD_COUNT ( R3_MAX_WORLDS / 2 )

int TestWorldRecycle( void )
{
	_Static_assert( WORLD_COUNT > 0, "world count" );

	int count = 100;

	r3WorldId worldIds[WORLD_COUNT];

	for ( int i = 0; i < count; ++i )
	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativityOff;
		for ( int j = 0; j < WORLD_COUNT; ++j )
		{
			worldIds[j] = r3CreateWorld( &worldDef );
			ENSURE( r3World_IsValid( worldIds[j] ) == true );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3CreateBody( worldIds[j], &bodyDef );
		}

		for ( int j = 0; j < WORLD_COUNT; ++j )
		{
			float timeStep = 1.0f / 60.0f;
			int subStepCount = 1;

			for ( int k = 0; k < 10; ++k )
			{
				r3World_Step( worldIds[j], timeStep, subStepCount );
			}
		}

		for ( int j = WORLD_COUNT - 1; j >= 0; --j )
		{
			r3DestroyWorld( worldIds[j] );
			ENSURE( r3World_IsValid( worldIds[j] ) == false );
			worldIds[j] = r3_nullWorldId;
		}
	}

	return 0;
}

static bool CustomFilter( r3ShapeId shapeIdA, r3ShapeId shapeIdB, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	ENSURE( context == NULL );
	return true;
}

static bool PreSolveStatic( r3ShapeId shapeIdA, r3ShapeId shapeIdB, r3Pos point, r3Vec3 normal, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	(void)point;
	(void)normal;
	ENSURE( context == NULL );
	return false;
}

// This test is here to ensure all API functions link correctly.
int TestWorldCoverage( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;

	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	r3World_EnableSleeping( worldId, true );
	r3World_EnableSleeping( worldId, false );
	bool flag = r3World_IsSleepingEnabled( worldId );
	ENSURE( flag == false );

	r3World_EnableContinuous( worldId, false );
	r3World_EnableContinuous( worldId, true );
	flag = r3World_IsContinuousEnabled( worldId );
	ENSURE( flag == true );

	r3World_SetRestitutionThreshold( worldId, 0.0f );
	r3World_SetRestitutionThreshold( worldId, 2.0f );
	float value = r3World_GetRestitutionThreshold( worldId );
	ENSURE( value == 2.0f );

	r3World_SetHitEventThreshold( worldId, 0.0f );
	r3World_SetHitEventThreshold( worldId, 100.0f );
	value = r3World_GetHitEventThreshold( worldId );
	ENSURE( value == 100.0f );

	r3World_SetCustomFilterCallback( worldId, CustomFilter, NULL );
	r3World_SetPreSolveCallback( worldId, PreSolveStatic, NULL );

	r3Vec3 g = { 1.0f, 2.0f };
	r3World_SetGravity( worldId, g );
	r3Vec3 v = r3World_GetGravity( worldId );
	ENSURE( v.x == g.x );
	ENSURE( v.y == g.y );

	r3ExplosionDef explosionDef = r3DefaultExplosionDef();
	r3World_Explode( worldId, &explosionDef );

	r3World_SetContactTuning( worldId, 10.0f, 2.0f, 4.0f );

	r3World_SetMaximumLinearSpeed( worldId, 10.0f );
	value = r3World_GetMaximumLinearSpeed( worldId );
	ENSURE( value == 10.0f );

	r3World_SetIsotropicInertiaTolerance( worldId, 0.5f );
	value = r3World_GetIsotropicInertiaTolerance( worldId );
	ENSURE( value == 0.5f );

	r3World_SetIsotropicInertiaTolerance( worldId, 2.0f );
	value = r3World_GetIsotropicInertiaTolerance( worldId );
	ENSURE( value == 1.0f );

	r3World_EnableWarmStarting( worldId, true );
	flag = r3World_IsWarmStartingEnabled( worldId );
	ENSURE( flag == true );

	int count = r3World_GetAwakeBodyCount( worldId );
	ENSURE( count == 0 );

	r3World_SetUserData( worldId, &value );
	void* userData = r3World_GetUserData( worldId );
	ENSURE( userData == &value );

	r3World_Step( worldId, 1.0f, 1 );

	r3DestroyWorld( worldId );

	return 0;
}

static int TestSensor( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	// Wall from x = 1 to x = 2
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 1.5f, 11.0f, 0.0f };
	r3BodyId wallId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull box = r3MakeBoxHull( 0.5f, 10.0f, 1.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.enableSensorEvents = true;
	r3CreateHullShape( wallId, &shapeDef, &box.base );

	// Bullet fired towards the wall
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.isBullet = true;
	bodyDef.gravityScale = 0.0f;
	bodyDef.position = (r3Pos){ 7.39814f, 4.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ -20.0f, 0.0f, 0.0f };
	r3BodyId bulletId = r3CreateBody( worldId, &bodyDef );
	shapeDef = r3DefaultShapeDef();
	shapeDef.isSensor = true;
	shapeDef.enableSensorEvents = true;
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	r3CreateSphereShape( bulletId, &shapeDef, &sphere );

	int beginCount = 0;
	int endCount = 0;

	while ( true )
	{
		float timeStep = 1.0f / 60.0f;
		int subStepCount = 4;
		r3World_Step( worldId, timeStep, subStepCount );

		r3Pos bulletPos = r3Body_GetPosition( bulletId );
		// printf( "Bullet pos: %g %g\n", bulletPos.x, bulletPos.y );

		r3SensorEvents events = r3World_GetSensorEvents( worldId );

		if ( events.beginCount > 0 )
		{
			beginCount += 1;
		}

		if ( events.endCount > 0 )
		{
			endCount += 1;
		}

		if ( bulletPos.x < -1.0f )
		{
			break;
		}
	}

	r3DestroyWorld( worldId );

	ENSURE( beginCount == 1 );
	ENSURE( endCount == 1 );

	return 0;
}

static int TestContactEvents( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	// Static ground
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 0.0f, -0.5f, 0.0f };
	r3BodyId groundId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull groundBox = r3MakeBoxHull( 10.0f, 0.5f, 10.0f );
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3ShapeId groundShapeId = r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	// Dynamic sphere dropped onto the ground; restitution causes it to bounce so we get end events
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 5.0f, 0.0f };
	r3BodyId sphereBodyId = r3CreateBody( worldId, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableContactEvents = true;
	shapeDef.baseMaterial.restitution = 0.6f;
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3ShapeId sphereShapeId = r3CreateSphereShape( sphereBodyId, &shapeDef, &sphere );

	int beginCount = 0;
	int endCount = 0;
	bool idsChecked = false;

	for ( int i = 0; i < 120; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );

		r3ContactEvents events = r3World_GetContactEvents( worldId );

		if ( events.beginCount > 0 && idsChecked == false )
		{
			r3ContactBeginTouchEvent be = events.beginEvents[0];
			bool aIsSphere = R3_ID_EQUALS( be.shapeIdA, sphereShapeId );
			bool bIsSphere = R3_ID_EQUALS( be.shapeIdB, sphereShapeId );
			bool aIsGround = R3_ID_EQUALS( be.shapeIdA, groundShapeId );
			bool bIsGround = R3_ID_EQUALS( be.shapeIdB, groundShapeId );
			ENSURE( ( aIsSphere && bIsGround ) || ( aIsGround && bIsSphere ) );
			ENSURE( r3Contact_IsValid( be.contactId ) );
			idsChecked = true;
		}

		beginCount += events.beginCount;
		endCount += events.endCount;
	}

	r3DestroyWorld( worldId );

	ENSURE( idsChecked );
	ENSURE( beginCount >= 1 );
	ENSURE( endCount >= 1 );

	return 0;
}

static int TestHitEvents( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.hitEventThreshold = 1.0f;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	// Static ground
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 0.0f, -0.5f, 0.0f };
	r3BodyId groundId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull groundBox = r3MakeBoxHull( 10.0f, 0.5f, 10.0f );
	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &groundShapeDef, &groundBox.base );

	// Sphere driven into the ground fast enough to clear the hit threshold
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	bodyDef.position = (r3Pos){ 0.0f, 2.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ 0.0f, -30.0f, 0.0f };
	r3BodyId sphereBodyId = r3CreateBody( worldId, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableHitEvents = true;
	shapeDef.baseMaterial.userMaterialId = 7;
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3CreateSphereShape( sphereBodyId, &shapeDef, &sphere );

	int hitCount = 0;
	float capturedSpeed = 0.0f;
	uint64_t capturedMaterialA = 0;
	uint64_t capturedMaterialB = 0;
	r3Vec3 capturedNormal = { 0.0f, 0.0f, 0.0f };

	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );

		r3ContactEvents events = r3World_GetContactEvents( worldId );
		if ( events.hitCount > 0 && hitCount == 0 )
		{
			r3ContactHitEvent hit = events.hitEvents[0];
			capturedSpeed = hit.approachSpeed;
			capturedNormal = hit.normal;
			capturedMaterialA = hit.userMaterialIdA;
			capturedMaterialB = hit.userMaterialIdB;
		}

		hitCount += events.hitCount;
	}

	r3DestroyWorld( worldId );

	ENSURE( hitCount >= 1 );
	ENSURE( capturedSpeed > 1.0f );
	// Head-on vertical impact: normal lies along Y
	ENSURE_SMALL( capturedNormal.x, 0.01f );
	ENSURE_SMALL( capturedNormal.z, 0.01f );
	// One side of the contact carries the sphere's user material
	ENSURE( capturedMaterialA == 7 || capturedMaterialB == 7 );

	return 0;
}

// Hit-event material lookup must respect the compound child that participated in the
// contact. Two children with distinct userMaterialIds at separated positions, dropped
// sphere strikes one specifically. Without the fix, both children would report
// materials[0] and the strike on hull 1 would be misattributed.
static int TestCompoundHitEvents( void )
{
	const uint64_t kHullMaterialA = 11;
	const uint64_t kHullMaterialB = 22;
	const uint64_t kSphereMaterial = 99;
	const float kHullCenterX = 3.0f;

	for ( int side = 0; side < 2; ++side )
	{
		uint64_t expectedHullMaterial = ( side == 0 ) ? kHullMaterialA : kHullMaterialB;
		float spawnX = ( side == 0 ) ? -kHullCenterX : kHullCenterX;

		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativityOff;
		worldDef.hitEventThreshold = 1.0f;
		r3WorldId worldId = r3CreateWorld( &worldDef );

		// Build a compound with two hulls at opposite x positions, distinct userMaterialIds
		r3BoxHull boxA = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
		r3BoxHull boxB = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );

		r3SurfaceMaterial matA = r3DefaultSurfaceMaterial();
		matA.userMaterialId = kHullMaterialA;

		r3SurfaceMaterial matB = r3DefaultSurfaceMaterial();
		matB.userMaterialId = kHullMaterialB;

		r3CompoundHullDef hulls[2];
		hulls[0].hull = &boxA.base;
		hulls[0].transform = (r3Transform){ { -kHullCenterX, 0.0f, 0.0f }, r3Quat_identity };
		hulls[0].material = matA;
		hulls[1].hull = &boxB.base;
		hulls[1].transform = (r3Transform){ { kHullCenterX, 0.0f, 0.0f }, r3Quat_identity };
		hulls[1].material = matB;

		r3CompoundDef compoundDef = { 0 };
		compoundDef.hulls = hulls;
		compoundDef.hullCount = 2;
		r3CompoundData* compound = r3CreateCompound( &compoundDef );
		ENSURE( compound != NULL );

		// Static body holds the compound
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_staticBody;
		r3BodyId compoundBodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeDef compoundShapeDef = r3DefaultShapeDef();
		r3CreateBakedCompoundShape( compoundBodyId, &compoundShapeDef, compound );

		// Sphere driven straight down onto the chosen child
		bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.0f;
		bodyDef.position = (r3Pos){ spawnX, 3.0f, 0.0f };
		bodyDef.linearVelocity = (r3Vec3){ 0.0f, -30.0f, 0.0f };
		r3BodyId sphereBodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeDef sphereShapeDef = r3DefaultShapeDef();
		sphereShapeDef.density = 1.0f;
		sphereShapeDef.enableHitEvents = true;
		sphereShapeDef.baseMaterial.userMaterialId = kSphereMaterial;
		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		r3CreateSphereShape( sphereBodyId, &sphereShapeDef, &sphere );

		int hitCount = 0;
		uint64_t capturedMaterialA = 0;
		uint64_t capturedMaterialB = 0;

		for ( int i = 0; i < 30; ++i )
		{
			r3World_Step( worldId, 1.0f / 60.0f, 4 );

			r3ContactEvents events = r3World_GetContactEvents( worldId );
			if ( events.hitCount > 0 && hitCount == 0 )
			{
				r3ContactHitEvent hit = events.hitEvents[0];
				capturedMaterialA = hit.userMaterialIdA;
				capturedMaterialB = hit.userMaterialIdB;
			}
			hitCount += events.hitCount;
		}

		r3DestroyWorld( worldId );
		r3DestroyCompound( compound );

		ENSURE( hitCount >= 1 );
		// Sphere material on one side
		ENSURE( capturedMaterialA == kSphereMaterial || capturedMaterialB == kSphereMaterial );
		// Struck compound child's material on the other side. The pre-fix code returned
		// materials[0] (kHullMaterialA) for both sides, so a strike on the +x child would fail.
		ENSURE( capturedMaterialA == expectedHullMaterial || capturedMaterialB == expectedHullMaterial );
	}

	return 0;
}

enum
{
	kChild0MaterialId = 101,
	kChild1MaterialId = 202,
	kProbeMaterialId = 999,
};

// No context pointer on mixing callbacks, so capture through file scope
static struct
{
	int callCount;
	bool sawChild0;
	bool sawChild1;
	float mixedFriction;
} materialCapture;

static float CaptureFrictionMix( float frictionA, uint64_t userMaterialIdA, float frictionB, uint64_t userMaterialIdB )
{
	materialCapture.callCount += 1;

	if ( userMaterialIdA == kChild0MaterialId || userMaterialIdB == kChild0MaterialId )
	{
		materialCapture.sawChild0 = true;
	}

	if ( userMaterialIdA == kChild1MaterialId || userMaterialIdB == kChild1MaterialId )
	{
		materialCapture.sawChild1 = true;
		materialCapture.mixedFriction = sqrtf( frictionA * frictionB );
	}

	return sqrtf( frictionA * frictionB );
}

// Contact material selection must use the struck compound child's material, not entry 0
// of the compound material table. Child 0 gets low friction, child 1 high friction, and a
// unit friction sphere strikes only child 1, so the mixing callback must see child 1's
// values. Covers sphere, capsule, and hull children. Issue #69.
static int TestCompoundContactMaterials( void )
{
	r3SurfaceMaterial mat0 = r3DefaultSurfaceMaterial();
	mat0.friction = 0.04f;
	mat0.userMaterialId = kChild0MaterialId;

	r3SurfaceMaterial mat1 = r3DefaultSurfaceMaterial();
	mat1.friction = 0.81f;
	mat1.userMaterialId = kChild1MaterialId;

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	// Children at x = -3 and x = +3, all with their top face or surface at y = 0.5
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3.0f, 0.0f, 0.0f }, 0.5f }, .material = mat0 },
		{ .sphere = { { 3.0f, 0.0f, 0.0f }, 0.5f }, .material = mat1 },
	};

	r3CompoundCapsuleDef capsules[2] = {
		{ .capsule = { { -3.0f, 0.0f, -0.5f }, { -3.0f, 0.0f, 0.5f }, 0.5f }, .material = mat0 },
		{ .capsule = { { 3.0f, 0.0f, -0.5f }, { 3.0f, 0.0f, 0.5f }, 0.5f }, .material = mat1 },
	};

	r3CompoundHullDef hulls[2] = {
		{ .hull = &box.base, .transform = { { -3.0f, 0.0f, 0.0f }, r3Quat_identity }, .material = mat0 },
		{ .hull = &box.base, .transform = { { 3.0f, 0.0f, 0.0f }, r3Quat_identity }, .material = mat1 },
	};

	for ( int childType = 0; childType < 3; ++childType )
	{
		r3CompoundDef compoundDef = { 0 };
		if ( childType == 0 )
		{
			compoundDef.spheres = spheres;
			compoundDef.sphereCount = 2;
		}
		else if ( childType == 1 )
		{
			compoundDef.capsules = capsules;
			compoundDef.capsuleCount = 2;
		}
		else
		{
			compoundDef.hulls = hulls;
			compoundDef.hullCount = 2;
		}

		r3CompoundData* compound = r3CreateCompound( &compoundDef );
		ENSURE( compound != NULL );

		memset( &materialCapture, 0, sizeof( materialCapture ) );

		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativityOff;
		worldDef.frictionCallback = CaptureFrictionMix;
		r3WorldId worldId = r3CreateWorld( &worldDef );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_staticBody;
		r3BodyId compoundBodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeDef compoundShapeDef = r3DefaultShapeDef();
		r3CreateBakedCompoundShape( compoundBodyId, &compoundShapeDef, compound );

		// Sphere driven straight down onto child 1
		bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.0f;
		bodyDef.position = (r3Pos){ 3.0f, 3.0f, 0.0f };
		bodyDef.linearVelocity = (r3Vec3){ 0.0f, -30.0f, 0.0f };
		r3BodyId sphereBodyId = r3CreateBody( worldId, &bodyDef );
		r3ShapeDef sphereShapeDef = r3DefaultShapeDef();
		sphereShapeDef.density = 1.0f;
		sphereShapeDef.baseMaterial.friction = 1.0f;
		sphereShapeDef.baseMaterial.userMaterialId = kProbeMaterialId;
		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		r3CreateSphereShape( sphereBodyId, &sphereShapeDef, &sphere );

		for ( int i = 0; i < 30; ++i )
		{
			r3World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		r3DestroyWorld( worldId );
		r3DestroyCompound( compound );

		ENSURE( materialCapture.callCount > 0 );
		// The pre-fix code fed material table entry 0 to the mixing callback for every child
		ENSURE( materialCapture.sawChild0 == false );
		ENSURE( materialCapture.sawChild1 == true );
		// sqrt(0.81 * 1.0)
		ENSURE_SMALL( materialCapture.mixedFriction - 0.9f, 1e-5f );
	}

	return 0;
}

static int TestSetWorkerCount( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.workerCount = 1;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );
	ENSURE( r3World_GetWorkerCount( worldId ) == 1 );

	CreateJunkyard( worldId );
	StepJunkyard( worldId, 1 );

	r3World_SetWorkerCount( worldId, 4 );
	ENSURE( r3World_GetWorkerCount( worldId ) == 4 );

	StepJunkyard( worldId, 2 );

	r3World_SetWorkerCount( worldId, 4 );
	ENSURE( r3World_GetWorkerCount( worldId ) == 4 );

	StepJunkyard( worldId, 3 );

	r3World_SetWorkerCount( worldId, 0 );
	ENSURE( r3World_GetWorkerCount( worldId ) == 1 );

	StepJunkyard( worldId, 4 );

	r3World_SetWorkerCount( worldId, -5 );
	ENSURE( r3World_GetWorkerCount( worldId ) == 1 );

	StepJunkyard( worldId, 5 );

	r3World_SetWorkerCount( worldId, R3_MAX_WORKERS + 10 );
	ENSURE( r3World_GetWorkerCount( worldId ) == R3_MAX_WORKERS );

	StepJunkyard( worldId, 2 );

	r3DestroyWorld( worldId );

	return 0;
}

// Verifies the r3*_Overflow solver path. The scene puts >R3_DYNAMIC_COLOR_COUNT
// dyn-dyn contacts on a single hub body so several land in the overflow color.
// The new Prepare/Store contactId-pairing asserts in contact_solver.c fire here
// if Store reads constraints from the wrong (base, spans) pair, so the test
// catches the bug even though world state ends up plausible (memory layout is
// stable within a build, so determinism alone is not a witness).
static int TestOverflowColorPile( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.workerCount = 1;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	OverflowColorPileData data = CreateOverflowColorPile( worldId );
	(void)data;

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;

	// One step would be enough to trip the asserts, but several steps also
	// exercise the warm-start path (Store -> manifold impulse -> Prepare).
	int stepCount = 10;
	for ( int i = 0; i < stepCount; ++i )
	{
		r3World_Step( worldId, timeStep, subStepCount );
	}

	// Confirm the scene actually populated the overflow color. Without this,
	// a future change to graph coloring could silently turn the test into a
	// no-op.
	r3Counters counters = r3World_GetCounters( worldId );
	int overflowContacts = counters.colorCounts[R3_GRAPH_COLOR_COUNT - 1];

	r3DestroyWorld( worldId );

	ENSURE( overflowContacts > 0 );
	return 0;
}

// Exposes that r3Body_EnableSleep mutates body->flags but never syncs
// bodySim->flags / bodyState->flags. When a body created with
// enableSleep=false is later flipped on, body->flags gains r3_enableSleep
// but bodySim/bodyState do not. The flag-sync assertion in
// r3ValidateSolverSets then fires on the next world step.
//
// Under Debug + RBOX3D_VALIDATE this crashes; after r3Body_EnableSleep
// calls r3SyncBodyFlags the test runs cleanly.
static int EnableSleepFlagSyncTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.enableSleep = false;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	ENSURE( r3Body_IsSleepEnabled( bodyId ) == false );

	r3Body_EnableSleep( bodyId, true );
	ENSURE( r3Body_IsSleepEnabled( bodyId ) == true );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	r3DestroyWorld( worldId );
	return 0;
}

// Exposes that r3Body_SetBullet writes only bodySim->flags without
// touching body->flags, while r3SyncBodyFlags overwrites bodySim from
// body->flags. Any subsequent r3Body_SetMotionLocks or r3Body_SetType
// silently wipes (or re-asserts) the bullet bit.
//
// Reproducer A: create with isBullet=false, SetBullet(true), then
// SetMotionLocks. r3Body_IsBullet returns false today (wiped); should be
// true after fix.
//
// Reproducer B: create with isBullet=true, SetBullet(false), then
// SetMotionLocks. r3Body_IsBullet returns true today (re-asserted); should
// be false after fix.
static int SetBulletDriftTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.isBullet = false;
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

		ENSURE( r3Body_IsBullet( bodyId ) == false );

		r3Body_SetBullet( bodyId, true );
		ENSURE( r3Body_IsBullet( bodyId ) == true );

		r3MotionLocks locks = { 0 };
		locks.linearX = true;
		r3Body_SetMotionLocks( bodyId, locks );

		ENSURE( r3Body_IsBullet( bodyId ) == true );
	}

	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.isBullet = true;
		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

		ENSURE( r3Body_IsBullet( bodyId ) == true );

		r3Body_SetBullet( bodyId, false );
		ENSURE( r3Body_IsBullet( bodyId ) == false );

		r3MotionLocks locks = { 0 };
		locks.linearX = true;
		r3Body_SetMotionLocks( bodyId, locks );

		ENSURE( r3Body_IsBullet( bodyId ) == false );
	}

	r3DestroyWorld( worldId );
	return 0;
}

// Regression: r3Body_EnableSleep used to set world->locked = true before checking
// for a no-op change, then early-return without unlocking. The next mutator call
// would then trip the assert in r3GetUnlockedWorld.
static int EnableSleepNoopUnlockTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.enableSleep = true;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	// No-op: enableSleep is already true. Must not leak the world lock.
	r3Body_EnableSleep( bodyId, true );

	// Would assert in r3GetUnlockedWorld if the lock had leaked.
	r3Body_EnableSleep( bodyId, false );
	ENSURE( r3Body_IsSleepEnabled( bodyId ) == false );

	r3DestroyWorld( worldId );
	return 0;
}

static int EnableContactRecyclingTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;

	// Default is enabled
	r3BodyId bodyA = r3CreateBody( worldId, &bodyDef );
	ENSURE( r3Body_IsContactRecyclingEnabled( bodyA ) == true );

	r3Body_EnableContactRecycling( bodyA, false );
	ENSURE( r3Body_IsContactRecyclingEnabled( bodyA ) == false );

	r3Body_EnableContactRecycling( bodyA, true );
	ENSURE( r3Body_IsContactRecyclingEnabled( bodyA ) == true );

	// Per-def opt-out at creation
	bodyDef.enableContactRecycling = false;
	r3BodyId bodyB = r3CreateBody( worldId, &bodyDef );
	ENSURE( r3Body_IsContactRecyclingEnabled( bodyB ) == false );

	// Stepping after toggling must not trip the flag-sync validator
	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	r3DestroyWorld( worldId );
	return 0;
}

// A slow sphere closes on a static round shape from just outside contact. The step is too short
// to make the sphere fast, so the pair is eligible for recycling. A routine without a speculative
// margin left the pair empty and recycling then let the sphere sink without a contact. Discussion #175.
static int RunRecycledApproach( bool capsuleTarget )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	r3BodyId targetId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	float targetRadius = 0.5f;
	if ( capsuleTarget )
	{
		r3Capsule capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, targetRadius };
		r3CreateCapsuleShape( targetId, &shapeDef, &capsule );
	}
	else
	{
		r3Sphere sphere = { r3Vec3_zero, targetRadius };
		r3CreateSphereShape( targetId, &shapeDef, &sphere );
	}

	float radius = 0.25f;
	float totalRadius = targetRadius + radius;
	float timeStep = 1.0f / 60.0f;

	// Half the speculative distance per step
	float speed = 0.5f * R3_SPECULATIVE_DISTANCE / timeStep;

	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, totalRadius + 0.25f * R3_SPECULATIVE_DISTANCE, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ 0.0f, -speed, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3Sphere sphere = { r3Vec3_zero, radius };
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	float minSeparation = FLT_MAX;
	for ( int i = 0; i < 20; ++i )
	{
		r3World_Step( worldId, timeStep, 4 );

		r3Pos p = r3Body_GetPosition( bodyId );
		minSeparation = r3MinFloat( minSeparation, (float)p.y - totalRadius );
	}

	r3DestroyWorld( worldId );

	ENSURE( minSeparation > -R3_LINEAR_SLOP );

	return 0;
}

static int RecycledSphereApproachTest( void )
{
	ENSURE( RunRecycledApproach( false ) == 0 );
	ENSURE( RunRecycledApproach( true ) == 0 );
	return 0;
}

static bool PreSolveReject( r3ShapeId shapeIdA, r3ShapeId shapeIdB, r3Pos point, r3Vec3 normal, void* context )
{
	(void)shapeIdA;
	(void)shapeIdB;
	(void)point;
	(void)normal;
	bool* reject = context;
	return *reject == false;
}

// A rejected pre-solve frees the manifold while the shapes may already touch. The next step must
// rebuild the contact and ask again instead of recycling the empty pair.
static int PreSolveRejectRecycleTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.enableSleep = false;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	bool reject = true;
	r3World_SetPreSolveCallback( worldId, PreSolveReject, &reject );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 0.0f, -0.5f, 0.0f };
	r3BodyId groundId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull groundBox = r3MakeBoxHull( 10.0f, 0.5f, 10.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &shapeDef, &groundBox.base );

	float radius = 0.25f;
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, radius, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	shapeDef.enablePreSolveEvents = true;
	r3Sphere sphere = { r3Vec3_zero, radius };
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	reject = false;

	float minSeparation = FLT_MAX;
	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );

		r3Pos p = r3Body_GetPosition( bodyId );
		minSeparation = r3MinFloat( minSeparation, (float)p.y - radius );
	}

	r3DestroyWorld( worldId );

	ENSURE( minSeparation > -R3_LINEAR_SLOP );

	return 0;
}

static int CountRecycledResting( bool enableSpeculative )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.enableSleep = false;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 0.0f, -0.5f, 0.0f };
	r3BodyId groundId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull groundBox = r3MakeBoxHull( 10.0f, 0.5f, 10.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( groundId, &shapeDef, &groundBox.base );

	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 0.5f, 0.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	shapeDef.enableSpeculativeContact = enableSpeculative;
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	int recycledCount = 0;
	for ( int i = 0; i < 60; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
		recycledCount += r3World_GetCounters( worldId ).recycledContactCount;
	}

	r3DestroyWorld( worldId );

	return recycledCount;
}

// Without speculative points an empty pair may be closer than the speculative distance, so these
// contacts must never recycle
static int SpeculativeOffRecycleTest( void )
{
	ENSURE( CountRecycledResting( true ) > 0 );
	ENSURE( CountRecycledResting( false ) == 0 );
	return 0;
}

static int CountMovedNodes( const r3DynamicTree* tree )
{
	int count = 0;
	for ( int i = 0; i < tree->nodeEnd; ++i )
	{
		const r3TreeNode* node = tree->nodes + i;
		if ( r3IsEmptyNode( node ) == false && r3IsNodeMoved( node ) )
		{
			count += 1;
		}
	}

	return count;
}

// A proxy can be enlarged in one step and destroyed before the next, emptying the move buffer.
// The trees must still be rebuilt or the enlarged nodes survive into the next step. Issue #149.
static int TestEnlargedProxyDestroyed( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World* world = r3GetWorldFromId( worldId );
	const r3DynamicTree* tree = world->broadPhase.trees + r3_dynamicBody;

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { r3Vec3_zero, 0.25f };

	// Resting bodies keep the tree deep enough that the mover has an ancestor that outlives it
	for ( int i = 0; i < 8; ++i )
	{
		bodyDef.position = (r3Pos){ 2.0f * i, 0.0f, 0.0f };
		r3BodyId restingId = r3CreateBody( worldId, &bodyDef );
		r3CreateSphereShape( restingId, &shapeDef, &sphere );
	}

	// This body outruns its AABB margin every step
	bodyDef.position = (r3Pos){ 7.0f, 1.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ 6.0f, 0.0f, 0.0f };
	r3BodyId moverId = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( moverId, &shapeDef, &sphere );

	float timeStep = 1.0f / 60.0f;
	r3World_Step( worldId, timeStep, 4 );

	ENSURE( CountMovedNodes( tree ) > 0 );

	r3DestroyBody( moverId );

	// Removing the leaf re-derives the marks along its path, so the tree is already consistent
	// here and nothing is left marked to drive a rebuild. What the destroy can still leave
	// stale is the DFS order the sweep refit needs, so the step has to rebuild regardless.
	r3DynamicTree_Validate( tree );
	ENSURE( CountMovedNodes( tree ) == 0 );

	r3World_Step( worldId, timeStep, 4 );

	ENSURE( CountMovedNodes( tree ) == 0 );
	ENSURE( tree->dfsOrdered );

	r3DestroyWorld( worldId );
	return 0;
}

// r3DestroyBody tears shapes down inline instead of going through the shape destroy path, so it
// needs its own compound census decrement. A leaked count pins the broad-phase on the slow
// per-candidate compound path for the life of the world and rides along into snapshots.
static int TestCompoundShapeCount( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3World* world = r3GetWorldFromId( worldId );
	ENSURE( world->compoundShapeCount == 0 );

	r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );

	r3CompoundHullDef hull;
	hull.hull = &box.base;
	hull.transform = (r3Transform){ r3Vec3_zero, r3Quat_identity };
	hull.material = r3DefaultSurfaceMaterial();

	r3CompoundDef compoundDef = { 0 };
	compoundDef.hulls = &hull;
	compoundDef.hullCount = 1;
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	r3ShapeDef shapeDef = r3DefaultShapeDef();

	// Shape destroyed on its own
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3ShapeId shapeId = r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );
	ENSURE( world->compoundShapeCount == 1 );
	r3DestroyShape( shapeId, true );
	ENSURE( world->compoundShapeCount == 0 );
	r3DestroyBody( bodyId );

	// Shape carried away by its body
	bodyId = r3CreateBody( worldId, &bodyDef );
	r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );
	ENSURE( world->compoundShapeCount == 1 );
	r3DestroyBody( bodyId );
	ENSURE( world->compoundShapeCount == 0 );

	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );
	return 0;
}

// Identical hull data is shared through a reference counted world database.
static int TestHullDatabase( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId bodyA = r3CreateBody( worldId, &bodyDef );
	r3BodyId bodyB = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();

	// Two shapes built from identical data share one owned copy in the world database.
	r3ShapeId shapeA = r3CreateHullShape( bodyA, &shapeDef, &box.base );
	r3ShapeId shapeB = r3CreateHullShape( bodyB, &shapeDef, &box.base );

	const r3HullData* gotA = r3Shape_GetHull( shapeA );
	const r3HullData* gotB = r3Shape_GetHull( shapeB );

	// Both shapes point at the single shared copy
	ENSURE( gotA == gotB );

	// The shared copy is owned by the world, not the caller's stack hull
	ENSURE( gotA != &box.base );

	// A box built on an independent stack frame must de-duplicate to the same shared copy.
	// This holds only if content hashing sees deterministic padding bytes.
	r3BoxHull box2 = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3BodyId bodyC = r3CreateBody( worldId, &bodyDef );
	r3ShapeId shapeC = r3CreateHullShape( bodyC, &shapeDef, &box2.base );
	ENSURE( r3Shape_GetHull( shapeC ) == gotA );
	r3DestroyShape( shapeC, true );

	// Setting a shape's hull to its own sole shared copy must not free it mid update.
	r3BoxHull box3 = r3MakeBoxHull( 0.3f, 0.3f, 0.3f );
	r3BodyId bodyD = r3CreateBody( worldId, &bodyDef );
	r3ShapeId shapeD = r3CreateHullShape( bodyD, &shapeDef, &box3.base );
	const r3HullData* gotD = r3Shape_GetHull( shapeD );
	r3Shape_SetHull( shapeD, gotD );
	ENSURE( r3Shape_GetHull( shapeD ) == gotD );
	r3DestroyShape( shapeD, true );

	// Releasing one reference keeps the other alive
	r3DestroyShape( shapeA, true );
	const r3HullData* stillB = r3Shape_GetHull( shapeB );
	ENSURE( stillB == gotB );

	r3DestroyShape( shapeB, true );

	// World destroy asserts the database drained to zero references
	r3DestroyWorld( worldId );
	return 0;
}

typedef struct ExplosionResult
{
	r3Vec3 linearVelocity;
	r3Vec3 angularVelocity;
} ExplosionResult;

// Explode just off the +x side of a centered sphere and capture the impulse it receives.
// The shape, the blast point, and the witness math all run in the body local frame, so the
// result must not depend on how far the body sits from the world origin.
static ExplosionResult RunExplosion( r3Pos base )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = base;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3Sphere sphere = { r3Vec3_zero, 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	// Blast sits 3 units along +x, so the body is pushed back along -x
	r3ExplosionDef explosionDef = r3DefaultExplosionDef();
	explosionDef.position = r3OffsetPos( base, (r3Vec3){ 3.0f, 0.0f, 0.0f } );
	explosionDef.radius = 5.0f;
	explosionDef.falloff = 0.0f;
	explosionDef.impulsePerArea = 10.0f;
	r3World_Explode( worldId, &explosionDef );

	ExplosionResult result;
	result.linearVelocity = r3Body_GetLinearVelocity( bodyId );
	result.angularVelocity = r3Body_GetAngularVelocity( bodyId );

	r3DestroyWorld( worldId );
	return result;
}

static int TestExplosion( void )
{
	ExplosionResult origin = RunExplosion( r3Pos_zero );

	// Pushed away from the blast along -x. A centered sphere has no transverse or angular component.
	ENSURE( origin.linearVelocity.x < -1.0e-4f );
	ENSURE_SMALL( origin.linearVelocity.y, 1.0e-6f );
	ENSURE_SMALL( origin.linearVelocity.z, 1.0e-6f );
	ENSURE_SMALL( r3Length( origin.angularVelocity ), 1.0e-6f );

	// The same blast far from the origin must produce the same impulse. The world position only
	// reaches float in the relative difference, so the result holds where a naive cast would not.
	ExplosionResult far = RunExplosion( (r3Pos){ 1.0e7f, 1.0e7f, 1.0e7f } );
	ENSURE_SMALL( far.linearVelocity.x - origin.linearVelocity.x, 1.0e-5f );
	ENSURE_SMALL( far.linearVelocity.y - origin.linearVelocity.y, 1.0e-5f );
	ENSURE_SMALL( far.linearVelocity.z - origin.linearVelocity.z, 1.0e-5f );

	return 0;
}

static int TestRelativisticExplosion( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.speedOfLight = 100.0;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = 1.0;
	bodyDef.linearVelocity.x = 40.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( body, &shapeDef, &sphere );

	r3ExplosionDef blast = r3DefaultExplosionDef();
	blast.radius = 3.0f;
	blast.impulsePerArea = 8.0f;
	double initialPx = r3Body_GetEnergyMomentumV1( body ).momentum[0];
	r3World_Explode( world, &blast );
	double px = r3Body_GetEnergyMomentumV1( body ).momentum[0];
	ENSURE_SMALL( px - initialPx - 8.0 * R3_PI * 0.25, 1e-6 );
	double restMomentum = (double)r3Body_GetRestMass( body ) * def.speedOfLight;
	ENSURE_SMALL( r3Body_GetLinearVelocity( body ).x - def.speedOfLight * px / hypot( restMomentum, px ), 4e-6 );

	r3World_SetMaximumLinearSpeed( world, 45.0f );
	blast.impulsePerArea = 1.0e5f;
	r3World_Explode( world, &blast );
	ENSURE_SMALL( r3Body_GetLinearVelocity( body ).x - 45.0, 4e-6 );
	px = r3Body_GetEnergyMomentumV1( body ).momentum[0];
	ENSURE_SMALL( px - restMomentum * 0.45 / sqrt( 1.0 - 0.45 * 0.45 ), 1e-6 );
	r3World_Step( world, 0.01f, 1 );
	ENSURE_SMALL( r3Body_GetEnergyMomentumV1( body ).momentum[0] - px, 1e-9 );
	r3DestroyWorld( world );
	return 0;
}

// Ensure correct move events from bodies involved in CCD.
static int TestContinuousMoveEvent( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_EnableContinuous( worldId, true );

	// Thin static wall, near face at x = 0.1
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	bodyDef.position = (r3Pos){ 0.0f, 0.0f, 0.0f };
	r3BodyId wallId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull wallBox = r3MakeBoxHull( 0.1f, 5.0f, 5.0f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( wallId, &shapeDef, &wallBox.base );

	// Fast dynamic sphere fired at the wall.
	bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	bodyDef.position = (r3Pos){ 3.0f, 0.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ -30.0f, 0.0f, 0.0f };
	r3BodyId ballId = r3CreateBody( worldId, &bodyDef );
	shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.25f };
	r3CreateSphereShape( ballId, &shapeDef, &sphere );

	float timeStep = 1.0f / 60.0f;
	int subStepCount = 4;
	bool haveMove = false;

	for ( int step = 0; step < 30; ++step )
	{
		r3World_Step( worldId, timeStep, subStepCount );

		r3WorldTransform xf = r3Body_GetTransform( ballId );

		r3BodyEvents events = r3World_GetBodyEvents( worldId );
		for ( int i = 0; i < events.moveCount; ++i )
		{
			r3BodyMoveEvent* event = events.moveEvents + i;
			if ( R3_ID_EQUALS( event->bodyId, ballId ) == false )
			{
				continue;
			}

			haveMove = true;

			// The move event must carry the same pose the body reports, CCD rewind included
			ENSURE( event->transform.p.x == xf.p.x );
			ENSURE( event->transform.p.y == xf.p.y );
			ENSURE( event->transform.p.z == xf.p.z );
			ENSURE( event->transform.q.v.x == xf.q.v.x );
			ENSURE( event->transform.q.v.y == xf.q.v.y );
			ENSURE( event->transform.q.v.z == xf.q.v.z );
			ENSURE( event->transform.q.s == xf.q.s );
		}
	}

	ENSURE( haveMove == true );

	// Tunnel check
	r3Pos finalPos = r3Body_GetPosition( ballId );
	ENSURE( 0.2f < finalPos.x && finalPos.x < 0.8f );

	r3DestroyWorld( worldId );

	return 0;
}

// The contact body sim locators are persistent state. Every contact in every set carries the
// current encoding for both of its bodies: the awake local index, a static tag, or null for a
// body that fell asleep. The scenes below drive each site that can invalidate one. The gate is
// r3ValidateSolverSets, which asserts the invariant on every mutation and every step, so a
// dropped refresh trips there rather than producing a plausible but wrong simulation. Each scene
// also runs at worker counts 1 and 4 with the state hashes compared.

static r3WorldId CreateLocatorWorld( int workerCount )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.workerCount = workerCount;
	return r3CreateWorld( &worldDef );
}

static r3BodyId CreateLocatorBody( r3WorldId worldId, r3BodyType type, r3Pos position, float hx, float hy, float hz )
{
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.position = position;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3BoxHull box = r3MakeBoxHull( hx, hy, hz );
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	return bodyId;
}

static void StepLocatorWorld( r3WorldId worldId, int stepCount )
{
	for ( int i = 0; i < stepCount; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
}

// Steps until the body sleeps or the budget runs out. Returns the steps taken.
static int StepUntilAsleep( r3WorldId worldId, r3BodyId bodyId, int maxSteps )
{
	for ( int i = 0; i < maxSteps; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
		if ( r3Body_IsAwake( bodyId ) == false )
		{
			return i + 1;
		}
	}

	return maxSteps;
}

// Sleep and wake: first touch puts contacts in the graph, sleeping nulls the locators of the
// island bodies, waking restores their awake indices. The plate beside the stack holds a
// non-touching contact across the whole cycle, and that is the contact the wake path has to fix up
// itself. A touching contact would get a fresh encoding from the graph add and hide a dropped
// refresh.
static uint64_t LocatorSleepWakeScene( int workerCount, int* failed )
{
	r3WorldId worldId = CreateLocatorWorld( workerCount );
	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 5.0f, 1.0f, 5.0f );

	r3BodyId stackId[3];
	for ( int i = 0; i < 3; ++i )
	{
		stackId[i] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 0.0f, 0.5f + i, 0.0f }, 0.5f, 0.5f, 0.5f );
	}

	// Beside the top box, close enough that the fat bounds overlap and far enough that the
	// shapes never touch. Kinematic and awake, so the contact stays in the awake set while the
	// stack sleeps. Off to the side so it does not catch the body dropped later.
	r3BodyId plateId = CreateLocatorBody( worldId, r3_kinematicBody, (r3Pos){ 1.04f, 2.5f, 0.0f }, 0.5f, 0.5f, 0.5f );
	r3Body_EnableSleep( plateId, false );

	int steps = StepUntilAsleep( worldId, stackId[0], 300 );
	if ( steps == 300 || r3Body_IsAwake( stackId[2] ) == true )
	{
		*failed = 1;
	}

	// Wake without contact so the non-touching contact keeps its stale locator if the wake
	// path forgets to refresh
	r3Body_SetAwake( stackId[0], true );
	StepLocatorWorld( worldId, 5 );

	if ( r3Body_IsAwake( stackId[2] ) == false )
	{
		*failed = 1;
	}

	steps = StepUntilAsleep( worldId, stackId[0], 300 );
	if ( steps == 300 )
	{
		*failed = 1;
	}

	// Dropping a body on the pile drives the wake path through first touch. The pile can settle
	// and sleep again, so catch the wake as it happens.
	CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 0.0f, 8.0f, 0.0f }, 0.5f, 0.5f, 0.5f );

	bool woke = false;
	for ( int i = 0; i < 180; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
		woke = woke || r3Body_IsAwake( stackId[0] );
	}

	if ( woke == false )
	{
		*failed = 1;
	}

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );
	r3DestroyWorld( worldId );
	return hash;
}

// An island falling asleep and a body leaving the awake set both swap the last awake sim into
// the hole. The pile that never sleeps supplies a moved body that still owns contacts.
static uint64_t LocatorAwakeNeighborScene( int workerCount, int* failed )
{
	r3WorldId worldId = CreateLocatorWorld( workerCount );
	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 30.0f, 1.0f, 5.0f );

	// This island sleeps
	r3BodyId sleeperId[2];
	for ( int i = 0; i < 2; ++i )
	{
		sleeperId[i] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ -10.0f, 0.5f + i, 0.0f }, 0.5f, 0.5f, 0.5f );
	}

	// Created after the sleepers so its sims sit at the end of the awake set and get swapped
	// into the holes the sleeping island leaves behind
	r3BodyId spareId = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 20.0f, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );
	r3Body_EnableSleep( spareId, false );

	r3BodyId awakeId[3];
	for ( int i = 0; i < 3; ++i )
	{
		awakeId[i] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 10.0f, 0.5f + i, 0.0f }, 0.5f, 0.5f, 0.5f );
		r3Body_EnableSleep( awakeId[i], false );
	}

	int steps = StepUntilAsleep( worldId, sleeperId[0], 300 );
	if ( steps == 300 || r3Body_IsAwake( awakeId[0] ) == false )
	{
		*failed = 1;
	}

	StepLocatorWorld( worldId, 10 );

	// Leaving the awake set swaps a body that owns contacts into the spare's slot
	r3Body_Disable( spareId );
	StepLocatorWorld( worldId, 10 );

	r3Body_Enable( spareId );
	StepLocatorWorld( worldId, 10 );

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );
	r3DestroyWorld( worldId );
	return hash;
}

// Destroying a body swaps the last sim of its set into the hole. The moved body keeps its
// contacts, so its side of each one has to follow it.
static uint64_t LocatorDestroyScene( int workerCount, int* failed )
{
	r3WorldId worldId = CreateLocatorWorld( workerCount );
	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 5.0f, 1.0f, 5.0f );

	r3BodyId stackId[4];
	for ( int i = 0; i < 4; ++i )
	{
		stackId[i] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 0.0f, 0.5f + i, 0.0f }, 0.5f, 0.5f, 0.5f );
	}

	StepLocatorWorld( worldId, 30 );

	// The last awake sim moves into this hole while its contacts live
	r3DestroyBody( stackId[0] );
	StepLocatorWorld( worldId, 30 );

	// Three static boxes, one resting box each. Destroying the first moves the last static sim.
	r3BodyId staticId[3];
	for ( int i = 0; i < 3; ++i )
	{
		float x = 10.0f + 4.0f * i;
		staticId[i] = CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ x, -1.0f, 0.0f }, 1.0f, 1.0f, 1.0f );
		CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ x, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );
	}

	StepLocatorWorld( worldId, 30 );

	r3DestroyBody( staticId[0] );
	StepLocatorWorld( worldId, 30 );

	R3_UNUSED( failed );

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );
	r3DestroyWorld( worldId );
	return hash;
}

// A kinematic body parked a hair above a pile keeps a non-touching contact to a body that falls
// asleep, which is the one case the locator cannot name and has to leave to the cold path.
static uint64_t LocatorKinematicScene( int workerCount, int* failed )
{
	r3WorldId worldId = CreateLocatorWorld( workerCount );
	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 5.0f, 1.0f, 5.0f );

	r3BodyId boxId = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 0.0f, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );

	// Close enough that the fat bounds overlap and a non-touching contact exists
	r3BodyId plateId = CreateLocatorBody( worldId, r3_kinematicBody, (r3Pos){ 0.0f, 1.52f, 0.0f }, 1.0f, 0.5f, 1.0f );

	int steps = StepUntilAsleep( worldId, boxId, 300 );
	if ( steps == 300 )
	{
		*failed = 1;
	}

	// Drive the plate down to touch and wake the sleeper
	r3Body_SetLinearVelocity( plateId, (r3Vec3){ 0.0f, -1.0f, 0.0f } );
	StepLocatorWorld( worldId, 60 );

	if ( r3Body_IsAwake( boxId ) == false )
	{
		*failed = 1;
	}

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );
	r3DestroyWorld( worldId );
	return hash;
}

// Set type and disable move a body between solver sets, which changes the encoding of every
// contact it has. A joint across two sleeping sets drives the merge path.
static uint64_t LocatorTransferScene( int workerCount, int* failed )
{
	r3WorldId worldId = CreateLocatorWorld( workerCount );
	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 20.0f, 1.0f, 5.0f );

	r3BodyId boxId = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 0.0f, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );
	StepLocatorWorld( worldId, 30 );

	r3Body_SetType( boxId, r3_staticBody );
	StepLocatorWorld( worldId, 5 );
	r3Body_SetType( boxId, r3_dynamicBody );
	StepLocatorWorld( worldId, 5 );

	r3Body_Disable( boxId );
	StepLocatorWorld( worldId, 5 );
	r3Body_Enable( boxId );
	StepLocatorWorld( worldId, 30 );

	// Two piles far enough apart to sleep in separate sets
	r3BodyId sleeperId[2];
	sleeperId[0] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ -12.0f, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );
	sleeperId[1] = CreateLocatorBody( worldId, r3_dynamicBody, (r3Pos){ 12.0f, 0.5f, 0.0f }, 0.5f, 0.5f, 0.5f );

	int steps = StepUntilAsleep( worldId, sleeperId[0], 300 );
	if ( steps == 300 || r3Body_IsAwake( sleeperId[1] ) == true )
	{
		*failed = 1;
	}

	r3SphericalJointDef jointDef = r3DefaultSphericalJointDef();
	jointDef.base.bodyIdA = sleeperId[0];
	jointDef.base.bodyIdB = sleeperId[1];
	r3CreateSphericalJoint( worldId, &jointDef );

	StepLocatorWorld( worldId, 30 );

	uint64_t hash = r3HashWorldState( r3GetWorldFromId( worldId ) );
	r3DestroyWorld( worldId );
	return hash;
}

// The fast flag lives on the body sim and gates contact recycling, but a flag sync rebuilds the
// sim flags from the body row, which never carries it. A public setter called on a body in
// flight must not drop it, or the recycle path can take a fast pair.
static int LocatorFastFlagTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	CreateLocatorBody( worldId, r3_staticBody, (r3Pos){ 0.0f, -1.0f, 0.0f }, 5.0f, 1.0f, 5.0f );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ -20.0f, 2.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ 400.0f, 0.0f, 0.0f };
	r3BodyId bulletId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.1f };
	r3CreateSphereShape( bulletId, &shapeDef, &sphere );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	r3World* world = r3GetWorldFromId( worldId );
	r3Body* body = r3GetBodyFullId( world, bulletId );
	r3BodySim* sim = r3GetBodySim( world, body );
	ENSURE( ( sim->flags & r3_isFast ) != 0 );

	// Any public setter that syncs flags. The locks have to actually change or the setter
	// returns early and never syncs.
	r3MotionLocks locks = { 0 };
	locks.angularX = true;
	r3Body_SetMotionLocks( bulletId, locks );

	sim = r3GetBodySim( world, r3GetBodyFullId( world, bulletId ) );
	ENSURE( ( sim->flags & r3_isFast ) != 0 );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	r3DestroyWorld( worldId );
	return 0;
}

static int BodySimLocatorTest( void )
{
	typedef uint64_t ( *LocatorScene )( int workerCount, int* failed );
	LocatorScene scenes[5] = {
		LocatorSleepWakeScene,
		LocatorAwakeNeighborScene,
		LocatorDestroyScene,
		LocatorKinematicScene,
		LocatorTransferScene,
	};

	for ( int i = 0; i < 5; ++i )
	{
		int failed = 0;
		uint64_t hash1 = scenes[i]( 1, &failed );
		uint64_t hash4 = scenes[i]( 4, &failed );
		ENSURE( failed == 0 );
		ENSURE( hash1 == hash4 );
	}

	return LocatorFastFlagTest();
}

int WorldTest( void )
{
	RUN_SUBTEST( HelloWorld );
	RUN_SUBTEST( EmptyWorld );
	RUN_SUBTEST( DestroyAllBodiesWorld );
	RUN_SUBTEST( TestIsValid );
	RUN_SUBTEST( TestWorldRecycle );
	RUN_SUBTEST( TestWorldCoverage );
	RUN_SUBTEST( TestExplosion );
	RUN_SUBTEST( TestRelativisticExplosion );
	RUN_SUBTEST( TestSensor );
	RUN_SUBTEST( TestContinuousMoveEvent );
	RUN_SUBTEST( TestContactEvents );
	RUN_SUBTEST( TestHitEvents );
	RUN_SUBTEST( TestCompoundHitEvents );
	RUN_SUBTEST( TestCompoundContactMaterials );
	RUN_SUBTEST( TestOverflowColorPile );
	RUN_SUBTEST( SetBulletDriftTest );
	RUN_SUBTEST( EnableSleepFlagSyncTest );
	RUN_SUBTEST( EnableSleepNoopUnlockTest );
	RUN_SUBTEST( EnableContactRecyclingTest );
	RUN_SUBTEST( RecycledSphereApproachTest );
	RUN_SUBTEST( PreSolveRejectRecycleTest );
	RUN_SUBTEST( SpeculativeOffRecycleTest );
	RUN_SUBTEST( TestSetWorkerCount );
	RUN_SUBTEST( TestHullDatabase );
	RUN_SUBTEST( TestEnlargedProxyDestroyed );
	RUN_SUBTEST( TestCompoundShapeCount );
	RUN_SUBTEST( BodySimLocatorTest );

	return 0;
}
