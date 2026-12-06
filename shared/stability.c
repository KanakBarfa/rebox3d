// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "stability.h"

#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <assert.h>
#include <stdlib.h>

MeshDropData CreateMeshDrop( r3WorldId worldId, r3Pos origin )
{
	MeshDropData data = { 0 };
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = origin;
		r3BodyId groundId = r3CreateBody( worldId, &bodyDef );

		int gridCount = 40;
		float cellWidth = 1.0f;
		float rowHz = 0.1f;
		float columnHz = 0.2f;
		float groundAmplitude = 0.5f;

		data.mesh = r3CreateWaveMesh( gridCount, gridCount, cellWidth, groundAmplitude, rowHz, columnHz );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.filter.categoryBits = 1;
		r3CreateMeshShape( groundId, &shapeDef, data.mesh, r3Vec3_one );
	}

	{
		r3BoxHull box = r3MakeBoxHull( 0.02f, 0.2f, 0.04f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = 0.1f;

		// Don't allow shapes to collide with each other.
		shapeDef.filter.categoryBits = 2;
		shapeDef.filter.maskBits = 1;

		g_randomSeed = 3963634789;

		int gridCount = MESH_DROP_GRID_COUNT;

		for ( int i = 0; i < gridCount; ++i )
		{
			for ( int j = 0; j < gridCount; ++j )
			{
				r3Vec3 linearVelocity = RandomVec3Uniform( -1.0f, 1.0f );
				r3Vec3 angularVelocity = RandomVec3Uniform( -5.0f, 5.0f );

				bodyDef.position =
					r3OffsetPos( origin, (r3Vec3){ 0.5f * ( i - 0.5f * gridCount ), 5.0f, 0.5f * ( j - 0.5f * gridCount ) } );
				bodyDef.linearVelocity = linearVelocity;
				bodyDef.angularVelocity = angularVelocity;
				r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
				data.bodies[i * gridCount + j] = bodyId;

				r3CreateHullShape( bodyId, &shapeDef, &box.base );
			}
		}
	}

	return data;
}

bool UpdateMeshDrop( r3WorldId worldId, MeshDropData* data )
{
	if ( data->hash == 0 )
	{
		if ( r3World_GetAwakeBodyCount( worldId ) == 0 )
		{
			data->hash = R3_HASH_INIT;
			int bodyCount = MESH_DROP_GRID_COUNT * MESH_DROP_GRID_COUNT;
			for ( int i = 0; i < bodyCount; ++i )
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

void DestroyMeshDrop( MeshDropData* data )
{
	r3DestroyMesh( data->mesh );
}
