// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT
#pragma once

#include "rebox3d/id.h"

#include "human.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define RAGDOLL_GROUP_SIZE 2
#define RAGDOLL_GRID_COUNT 2

typedef struct RagdollGroup
{
	Human humans[RAGDOLL_GROUP_SIZE];
} RagdollGroup;

typedef struct FallingRagdollData
{
	RagdollGroup groups[RAGDOLL_GRID_COUNT * RAGDOLL_GRID_COUNT];
	r3MeshData* gridMesh;
	r3MeshData* torusMesh;
	int columnCount;
	int columnIndex;
	int stepCount;
	int sleepStep;
	uint32_t hash;
} FallingRagdollData;

FallingRagdollData CreateFallingRagdolls( r3WorldId worldId );
bool UpdateFallingRagdolls( r3WorldId worldId, FallingRagdollData* data );
void DestroyFallingRagdolls( FallingRagdollData* data );

// Convex pile dropped on a wave height field. Spheres, capsules, boxes, and rocks with
// rolling resistance so the pile sleeps quickly.
#define WAVE_PILE_BODY_COUNT 100

typedef struct WavePileData
{
	r3BodyId bodies[WAVE_PILE_BODY_COUNT];
	r3HeightFieldData* heightField;
	int stepCount;
	int sleepStep;
	uint32_t hash;
} WavePileData;

WavePileData CreateWavePile( r3WorldId worldId );
bool UpdateWavePile( r3WorldId worldId, WavePileData* data );
void DestroyWavePile( WavePileData* data );

// Query driven spawning in an empty zero gravity world. Each step casts a ray, overlaps an
// AABB, and casts a sphere, then spawns a shape whose position, type, and size depend on the
// query results. Any query divergence cascades into the final state.
#define QUERY_SPAWN_COUNT 50
#define QUERY_SPAWN_CAST_RADIUS 0.5f

typedef struct QuerySpawnData
{
	r3BodyId bodies[QUERY_SPAWN_COUNT];
	int spawnCount;
	int queryHitCount;
	uint32_t queryHash;
	int stepCount;
	int sleepStep;
	uint32_t hash;

	// Last query cycle, recorded for visualization
	r3Pos rayOrigin;
	r3Vec3 rayTranslation;
	r3Pos rayPoint;
	r3Vec3 rayNormal;
	bool rayDidHit;
	r3AABB overlapBounds;
	int overlapCount;
	float castFraction;
	r3Pos lastSpawnPosition;
} QuerySpawnData;

QuerySpawnData CreateQuerySpawn( r3WorldId worldId );
bool UpdateQuerySpawn( r3WorldId worldId, QuerySpawnData* data );
void DestroyQuerySpawn( QuerySpawnData* data );

#ifdef __cplusplus
}
#endif
