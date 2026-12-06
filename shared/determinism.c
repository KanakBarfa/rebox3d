// SPDX-FileCopyrightText: 2022 Erin Catto
// SPDX-License-Identifier: MIT

#include "determinism.h"

#include "human.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <assert.h>
#include <stdlib.h>

#define GRID_SIZE 15.0f

static void CreateGroup( FallingRagdollData* data, r3WorldId worldId, int rowIndex, int columnIndex )
{
	assert( rowIndex < RAGDOLL_GRID_COUNT && columnIndex < RAGDOLL_GRID_COUNT );

	int groupIndex = rowIndex * RAGDOLL_GRID_COUNT + columnIndex;

	float span = RAGDOLL_GRID_COUNT * GRID_SIZE;
	float groupDistance = 1.0f * span / RAGDOLL_GRID_COUNT;

	r3Pos position;
	position.x = -0.5f * span + groupDistance * ( columnIndex + 0.5f );
	position.y = 15.0f;
	position.z = -0.5f * span + groupDistance * ( rowIndex + 0.5f );

	float frictionTorque = 5.0f;
	float hertz = 1.0f;
	float dampingRatio = 0.7f;
	bool colorize = false;

	for ( int i = 0; i < RAGDOLL_GROUP_SIZE; ++i )
	{
		Human* human = data->groups[groupIndex].humans + i;
		CreateHuman( human, worldId, position, frictionTorque, hertz, dampingRatio, groupIndex, NULL, colorize );
		position.x += 0.75f;
	}
}

FallingRagdollData CreateFallingRagdolls( r3WorldId worldId )
{
	FallingRagdollData data = { 0 };

	int halfMeshGridRows = 4;
	float meshGridCellWidth = GRID_SIZE / ( 2.0f * halfMeshGridRows );
	data.gridMesh = r3CreateGridMesh( 2 * halfMeshGridRows, 2 * halfMeshGridRows, meshGridCellWidth, 0, true );
	data.torusMesh = r3CreateTorusMesh( 16, 16, 0.25f * GRID_SIZE, 1.0f );

	float span = GRID_SIZE * RAGDOLL_GRID_COUNT;
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3ShapeDef shapeDef = r3DefaultShapeDef();

	bodyDef.position.x = -0.5f * span + 0.5f * GRID_SIZE;
	for ( int i = 0; i < RAGDOLL_GRID_COUNT; ++i )
	{
		bodyDef.position.z = -0.5f * span + 0.5f * GRID_SIZE;
		for ( int j = 0; j < RAGDOLL_GRID_COUNT; ++j )
		{
			r3BodyId body = r3CreateBody( worldId, &bodyDef );
			r3CreateMeshShape( body, &shapeDef, data.gridMesh, r3Vec3_one );
			r3CreateMeshShape( body, &shapeDef, data.torusMesh, r3Vec3_one );

			CreateGroup( &data, worldId, i, j );

			bodyDef.position.z += GRID_SIZE;
		}

		bodyDef.position.x += GRID_SIZE;
	}

	return data;
}

bool UpdateFallingRagdolls( r3WorldId worldId, FallingRagdollData* data )
{
	if ( data->hash == 0 )
	{
		r3BodyEvents bodyEvents = r3World_GetBodyEvents( worldId );

		if ( bodyEvents.moveCount == 0 )
		{
			int awakeCount = r3World_GetAwakeBodyCount( worldId );
			assert( awakeCount == 0 );

			data->hash = R3_HASH_INIT;
			for ( int i = 0; i < RAGDOLL_GRID_COUNT; ++i )
			{
				for ( int j = 0; j < RAGDOLL_GRID_COUNT; ++j )
				{
					for ( int k = 0; k < RAGDOLL_GROUP_SIZE; ++k )
					{
						int groupIndex = i * RAGDOLL_GRID_COUNT + j;

						Human* human = data->groups[groupIndex].humans + k;

						for ( int b = 0; b < bone_count; ++b )
						{
							r3BodyId bodyId = human->bones[b].bodyId;
							r3WorldTransform xf = r3Body_GetTransform( bodyId );
							data->hash = r3Hash( data->hash, (uint8_t*)( &xf ), sizeof( r3WorldTransform ) );
						}
					}
				}
			}

			data->sleepStep = data->stepCount;
		}
	}

	data->stepCount += 1;

	return data->hash != 0;
}

void DestroyFallingRagdolls( FallingRagdollData* data )
{
	r3DestroyMesh( data->gridMesh );
	r3DestroyMesh( data->torusMesh );

	data->gridMesh = NULL;
	data->torusMesh = NULL;
}

#define WAVE_PILE_GRID 5
#define WAVE_PILE_LAYERS 4

WavePileData CreateWavePile( r3WorldId worldId )
{
	WavePileData data = { 0 };

	g_randomSeed = 52977;

	// Height fields grow from a corner, offset the body to center the patch.
	int fieldCount = 21;
	r3Vec3 fieldScale = { 1.0f, 0.6f, 1.0f };
	data.heightField = r3CreateWave( fieldCount, fieldCount, fieldScale, 0.08f, 0.06f, false );

	{
		float extent = fieldScale.x * ( fieldCount - 1 );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position.x = -0.5f * extent;
		bodyDef.position.z = -0.5f * extent;
		r3BodyId groundId = r3CreateBody( worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateHeightFieldShape( groundId, &shapeDef, data.heightField );
	}

	r3HullData* rock = r3CreateRock( 0.55f );
	r3BoxHull box = r3MakeBoxHull( 0.45f, 0.3f, 0.55f );
	r3Sphere sphere = { r3Vec3_zero, 0.5f };
	r3Capsule capsule = { { 0.0f, -0.3f, 0.0f }, { 0.0f, 0.3f, 0.0f }, 0.35f };

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;

	// Rolling resistance so the pile sleeps quickly.
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.3f;

	float spacing = 1.7f;
	int index = 0;
	for ( int layer = 0; layer < WAVE_PILE_LAYERS; ++layer )
	{
		for ( int i = 0; i < WAVE_PILE_GRID; ++i )
		{
			for ( int j = 0; j < WAVE_PILE_GRID; ++j )
			{
				r3Vec3 jitter = RandomVec3Uniform( -0.3f, 0.3f );
				bodyDef.position.x = spacing * ( i - 0.5f * ( WAVE_PILE_GRID - 1 ) ) + jitter.x;
				bodyDef.position.y = 2.5f + 1.6f * layer + 0.3f * jitter.y;
				bodyDef.position.z = spacing * ( j - 0.5f * ( WAVE_PILE_GRID - 1 ) ) + jitter.z;
				bodyDef.rotation = RandomQuat();

				r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
				data.bodies[index] = bodyId;

				switch ( index % 4 )
				{
					case 0:
						r3CreateSphereShape( bodyId, &shapeDef, &sphere );
						break;
					case 1:
						r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
						break;
					case 2:
						r3CreateHullShape( bodyId, &shapeDef, &box.base );
						break;
					default:
						r3CreateHullShape( bodyId, &shapeDef, rock );
						break;
				}

				index += 1;
			}
		}
	}

	assert( index == WAVE_PILE_BODY_COUNT );

	// The world keeps its own copy.
	r3DestroyHull( rock );

	return data;
}

bool UpdateWavePile( r3WorldId worldId, WavePileData* data )
{
	if ( data->hash == 0 )
	{
		if ( r3World_GetAwakeBodyCount( worldId ) == 0 )
		{
			data->hash = R3_HASH_INIT;
			for ( int i = 0; i < WAVE_PILE_BODY_COUNT; ++i )
			{
				r3WorldTransform xf = r3Body_GetTransform( data->bodies[i] );
				data->hash = r3Hash( data->hash, (uint8_t*)&xf, sizeof( r3WorldTransform ) );
			}

			data->sleepStep = data->stepCount;
		}
	}

	data->stepCount += 1;

	return data->hash != 0;
}

void DestroyWavePile( WavePileData* data )
{
	r3DestroyHeightField( data->heightField );
	data->heightField = NULL;
}

typedef struct QuerySpawnOverlapContext
{
	QuerySpawnData* data;
	int count;
} QuerySpawnOverlapContext;

static bool QuerySpawnOverlapCallback( r3ShapeId shapeId, void* context )
{
	QuerySpawnOverlapContext* overlap = context;
	overlap->count += 1;
	overlap->data->queryHitCount += 1;
	overlap->data->queryHash = r3Hash( overlap->data->queryHash, (uint8_t*)&shapeId.index1, sizeof( shapeId.index1 ) );
	return true;
}

static float QuerySpawnCastCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId,
									 int triangleIndex, int childIndex, void* context )
{
	(void)shapeId, (void)point, (void)normal, (void)userMaterialId, (void)triangleIndex, (void)childIndex;
	float* closest = context;
	*closest = fraction;
	return fraction;
}

static void QuerySpawnOnce( r3WorldId worldId, QuerySpawnData* data )
{
	r3QueryFilter filter = r3DefaultQueryFilter();

	// Ray result decides the spawn position, a miss seeds the cloud near the origin.
	r3Pos rayOrigin = RandomPos( (r3Vec3){ -12.0f, -12.0f, -12.0f }, (r3Vec3){ 12.0f, 12.0f, 12.0f } );
	r3Vec3 rayTranslation = r3MulSV( 30.0f, RandomUnitVector() );

	r3Pos spawnPosition;
	r3RayResult ray = r3World_CastRayClosest( worldId, rayOrigin, rayTranslation, filter );
	if ( ray.hit )
	{
		data->queryHitCount += 1;
		data->queryHash = r3Hash( data->queryHash, (uint8_t*)&ray.fraction, sizeof( ray.fraction ) );
		data->queryHash = r3Hash( data->queryHash, (uint8_t*)&ray.normal, sizeof( ray.normal ) );
		spawnPosition = r3OffsetPos( ray.point, r3MulSV( 1.2f, ray.normal ) );
	}
	else
	{
		spawnPosition = RandomPos( (r3Vec3){ -6.0f, -6.0f, -6.0f }, (r3Vec3){ 6.0f, 6.0f, 6.0f } );
	}

	data->rayOrigin = rayOrigin;
	data->rayTranslation = rayTranslation;
	data->rayDidHit = ray.hit;
	data->rayPoint = ray.hit ? ray.point : r3OffsetPos( rayOrigin, rayTranslation );
	data->rayNormal = ray.hit ? ray.normal : r3Vec3_zero;

	// Overlap count picks the shape type.
	r3Vec3 center = RandomVec3Uniform( -10.0f, 10.0f );
	float extent = RandomFloatRange( 1.0f, 4.0f );
	r3AABB aabb;
	aabb.lowerBound = (r3Vec3){ center.x - extent, center.y - extent, center.z - extent };
	aabb.upperBound = (r3Vec3){ center.x + extent, center.y + extent, center.z + extent };

	QuerySpawnOverlapContext overlap = { data, 0 };
	r3World_OverlapAABB( worldId, aabb, filter, QuerySpawnOverlapCallback, &overlap );

	data->overlapBounds = aabb;
	data->overlapCount = overlap.count;

	// Sphere cast fraction sets the spawn size.
	float fraction = 1.0f;
	r3Vec3 proxyPoint = r3Vec3_zero;
	r3ShapeProxy proxy = { &proxyPoint, 1, QUERY_SPAWN_CAST_RADIUS };
	r3World_CastShape( worldId, rayOrigin, &proxy, rayTranslation, filter, QuerySpawnCastCallback, &fraction );
	if ( fraction < 1.0f )
	{
		data->queryHitCount += 1;
		data->queryHash = r3Hash( data->queryHash, (uint8_t*)&fraction, sizeof( fraction ) );
	}

	data->castFraction = fraction;

	float size = 0.3f + 0.2f * fraction;

	// Damping guarantees everything comes to rest.
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = spawnPosition;
	bodyDef.rotation = RandomQuat();
	bodyDef.linearVelocity = RandomVec3Uniform( -0.2f, 0.2f );
	bodyDef.angularVelocity = RandomVec3Uniform( -0.5f, 0.5f );
	bodyDef.linearDamping = 1.0f;
	bodyDef.angularDamping = 1.0f;

	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.2f;

	switch ( ( data->spawnCount + overlap.count ) % 3 )
	{
		case 0:
		{
			r3Sphere sphere = { r3Vec3_zero, size };
			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
			break;
		}
		case 1:
		{
			r3Capsule capsule = { { 0.0f, -size, 0.0f }, { 0.0f, size, 0.0f }, 0.7f * size };
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
			break;
		}
		default:
		{
			r3BoxHull box = r3MakeBoxHull( size, 0.7f * size, 0.5f * size );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );
			break;
		}
	}

	data->bodies[data->spawnCount] = bodyId;
	data->spawnCount += 1;
	data->lastSpawnPosition = spawnPosition;
}

QuerySpawnData CreateQuerySpawn( r3WorldId worldId )
{
	QuerySpawnData data = { 0 };

	g_randomSeed = 71689;

	// Empty space, motion comes only from spawn velocities and overlap pushes.
	r3World_SetGravity( worldId, r3Vec3_zero );

	return data;
}

bool UpdateQuerySpawn( r3WorldId worldId, QuerySpawnData* data )
{
	if ( data->spawnCount < QUERY_SPAWN_COUNT )
	{
		QuerySpawnOnce( worldId, data );
	}
	else if ( data->hash == 0 && r3World_GetAwakeBodyCount( worldId ) == 0 )
	{
		data->hash = R3_HASH_INIT;
		for ( int i = 0; i < QUERY_SPAWN_COUNT; ++i )
		{
			r3WorldTransform xf = r3Body_GetTransform( data->bodies[i] );
			data->hash = r3Hash( data->hash, (uint8_t*)&xf, sizeof( r3WorldTransform ) );
		}

		data->sleepStep = data->stepCount;
	}

	data->stepCount += 1;

	return data->hash != 0;
}

void DestroyQuerySpawn( QuerySpawnData* data )
{
	(void)data;
}
