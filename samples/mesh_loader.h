// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/math_functions.h"

#include <vector>

struct r3MeshData;

// Returns null if the mesh cannot be created.
r3MeshData* CreateMeshData( const char* path, float scale, bool zUp, bool useMedianSplit, bool identifyConvexEdges,
							bool weldVertices );

// Null tolerant.
void DestroyMeshData( r3MeshData* meshData );

struct TempMesh
{
	std::vector<r3Vec3> vertices;
	std::vector<int> indices;
	std::vector<uint8_t> materialIndices;
};

bool LoadTempMesh( const char* path, TempMesh* tempMesh, float scale, bool zUp );
