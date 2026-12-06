// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
#pragma once

#include "rebox3d/id.h"
#include "rebox3d/math_functions.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define MESH_DROP_GRID_COUNT 20

// Thin fast boxes dropped on a wave mesh. Stresses continuous collision and mesh contact
// stability, and doubles as a determinism scenario via the sleep hash.
typedef struct MeshDropData
{
	struct r3MeshData* mesh;
	r3BodyId bodies[MESH_DROP_GRID_COUNT * MESH_DROP_GRID_COUNT];
	int stepCount;
	int sleepStep;
	uint32_t hash;
} MeshDropData;

MeshDropData CreateMeshDrop( r3WorldId worldId, r3Pos origin );
bool UpdateMeshDrop( r3WorldId worldId, MeshDropData* data );
void DestroyMeshDrop( MeshDropData* data );

#ifdef __cplusplus
}
#endif
