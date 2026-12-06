// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT
#pragma once

#include "rebox3d/id.h"
#include "rebox3d/math_functions.h"

#include <stdbool.h>

// This allows benchmarks to be tested on the benchmark app and also visualized in the samples app

typedef struct r3Capacity r3Capacity;

#ifdef __cplusplus
extern "C"
{
#endif

// This is used by the sample app to draw a ground grid. Should only
// be used for box hulls.
r3ShapeId GetGroundShapeId( void );
void ResetGroundShapeId( void );

void CreateTrees25( r3WorldId worldId );
void CreateTrees50( r3WorldId worldId );
void CreateTrees100( r3WorldId worldId );
void DestroyTrees( void );
void CreateMeshDropBenchmark( r3WorldId worldId );
void DestroyMeshDropBenchmark( void );
void CreateJointGrid( r3WorldId worldId );
void CreateJunkyard( r3WorldId worldId );
void GetJunkyardCapacity( r3Capacity* capacity );
void StepJunkyard( r3WorldId worldId, int stepCount );
void CreateLargePyramid( r3WorldId worldId );
void CreateWidePyramid( r3WorldId worldId );
void CreateManyPyramids( r3WorldId worldId );
void GetRainCapacity( r3Capacity* capacity );
void CreateRain( r3WorldId worldId );
void StepRain( r3WorldId worldId, int stepCount );
void DestroyRain( void );
void GetLargeWorldCapacity( r3Capacity* capacity );
void CreateLargeWorld( r3WorldId worldId );
void StepLargeWorld( r3WorldId worldId, int stepCount );
void GetWasherCapacity( r3Capacity* capacity );
void CreateWasher( r3WorldId worldId );
void CreateConvexPile( r3WorldId worldId );
void GetConvexPileCapacity( r3Capacity* capacity );
void GetSpinnerCapacity( r3Capacity* capacity );
void CreateSpinner( r3WorldId worldId );
void DestroySpinner( void );
float GetSpinnerAngle( void );
void GetSleepCapacity( r3Capacity* capacity );
void CreateSleep( r3WorldId worldId );
void StepSleep( r3WorldId worldId, int stepCount );

#define VILLAGE_STEP_COUNT 600

typedef struct VillageCast
{
	r3Pos origin;
	r3Pos point;
	r3Vec3 normal;
	float fraction;
	bool hit;
} VillageCast;

// The sphere casts from the latest village step, for drawing
typedef struct VillageCurtain
{
	const VillageCast* casts;
	int castCount;
	r3Vec3 translation;
	float radius;
} VillageCurtain;

void GetVillageCapacity( r3Capacity* capacity );
void CreateVillage( r3WorldId worldId );
void StepVillage( r3WorldId worldId, int stepIndex );
void DestroyVillage( void );
VillageCurtain GetVillageCurtain( void );

// void CreateSmash( r3WorldId worldId );
// void CreateTumbler( r3WorldId worldId );

#ifdef __cplusplus
}
#endif
