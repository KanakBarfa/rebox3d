// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "sat_benchmark.h"

#include "utils.h"

#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include "manifold.h"
#include "simd.h"

#include <stdlib.h>

const char* GetSatHullName( SatHullType type )
{
	switch ( type )
	{
		case satHull_complex:
			return "complex";
		case satHull_rock:
			return "rock";
		case satHull_cylinder:
			return "cylinder";
		default:
			return "unknown";
	}
}

static r3HullData* CreateSatHull( SatHullType type )
{
	switch ( type )
	{
		case satHull_complex:
			return r3CreateComplexHull( 0.5f );
		case satHull_rock:
			return r3CreateRock( 0.5f );
		case satHull_cylinder:
			return r3CreateCylinder( 1.0f, 0.1f, -0.5f, 32 );
		default:
			R3_ASSERT( false );
			return NULL;
	}
}

static float GetBoundingRadius( const r3HullData* hull )
{
	r3Vec3 center = r3AABB_Center( hull->aabb );
	r3Vec3 extents = r3AABB_Extents( hull->aabb );
	return r3Length( center ) + r3Length( extents );
}

SatBenchmarkData* CreateSatBenchmark( SatHullType typeA, SatHullType typeB )
{
	SatBenchmarkData* data = calloc( 1, sizeof( SatBenchmarkData ) );
	data->hullA = CreateSatHull( typeA );
	data->hullB = CreateSatHull( typeB );
	data->innerRadiusA = data->hullA->innerRadius;
	data->innerRadiusB = data->hullB->innerRadius;

	const r3HullData* hullA = data->hullA;
	const r3HullData* hullB = data->hullB;

	r3DistanceInput input = {
		.proxyA = { r3GetHullPoints( hullA ), hullA->vertexCount, 0.0f },
		.proxyB = { r3GetHullPoints( hullB ), hullB->vertexCount, 0.0f },
		.useRadii = false,
	};

	float target = 0.5f * R3_SPECULATIVE_DISTANCE;
	float tolerance = 0.01f * target;
	float reach = GetBoundingRadius( hullA ) + GetBoundingRadius( hullB ) + 0.5f;

	data->targetDistance = target;
	data->maxPlacementError = 0.0f;

	uint32_t savedSeed = g_randomSeed;
	g_randomSeed = 1234;

	for ( int i = 0; i < SAT_PAIR_COUNT; ++i )
	{
		r3Quat q = RandomQuat();
		r3Vec3 direction = r3RotateVector( RandomQuat(), r3Vec3_axisX );
		r3Transform transform = { r3MulSV( reach, direction ), q };

		// Newton iteration, the gradient of distance with respect to the position of B is the
		// normal. Distance is 1-Lipschitz so each step lands at or above the target and never overlaps.
		r3SimplexCache cache = { 0 };
		float error = 0.0f;
		for ( int iteration = 0; iteration < 20; ++iteration )
		{
			input.transform = transform;
			r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
			error = output.distance - target;
			if ( r3AbsFloat( error ) < tolerance )
			{
				break;
			}

			transform.p = r3MulSub( transform.p, error, output.normal );
		}

		data->transforms[i] = transform;
		data->caches[i] = cache;
		data->maxPlacementError = r3MaxFloat( data->maxPlacementError, r3AbsFloat( error ) );
	}

	g_randomSeed = savedSeed;

	return data;
}

void DestroySatBenchmark( SatBenchmarkData* data )
{
	r3DestroyHull( data->hullA );
	r3DestroyHull( data->hullB );
	free( data );
}

void EnableSatInscribedSphere( SatBenchmarkData* data, bool flag )
{
	// A hugely negative radius drives the SAT upper bound so high that no candidate is skipped.
	// It must stay finite or the bound becomes NaN.
	float disabledRadius = -R3_HUGE;
	data->hullA->innerRadius = flag ? data->innerRadiusA : disabledRadius;
	data->hullB->innerRadius = flag ? data->innerRadiusB : disabledRadius;
}

SatBenchmarkResult RunSatBenchmark( const SatBenchmarkData* data, int repeatCount, bool warmStartDistance )
{
	const r3HullData* hullA = data->hullA;
	const r3HullData* hullB = data->hullB;

	r3DistanceInput input = {
		.proxyA = { r3GetHullPoints( hullA ), hullA->vertexCount, 0.0f },
		.proxyB = { r3GetHullPoints( hullB ), hullB->vertexCount, 0.0f },
		.useRadii = false,
	};

	float distanceSum = 0.0f;
	int iterationSum = 0;

	uint64_t ticks = r3GetTicks();

	for ( int repeat = 0; repeat < repeatCount; ++repeat )
	{
		for ( int i = 0; i < SAT_PAIR_COUNT; ++i )
		{
			input.transform = data->transforms[i];
			r3SimplexCache cache = warmStartDistance ? data->caches[i] : (r3SimplexCache){ 0 };
			r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
			distanceSum += output.distance;
			iterationSum += output.iterations;
		}
	}

	float distanceMs = r3GetMillisecondsAndReset( &ticks );

	float separationSum = 0.0f;
	int earlyReturnCount = 0;

	for ( int repeat = 0; repeat < repeatCount; ++repeat )
	{
		for ( int i = 0; i < SAT_PAIR_COUNT; ++i )
		{
			// Early return enabled to match the manifold path. The placement keeps it from firing.
			r3AxisQuery query = r3ComputeSeparatingAxis( hullA, hullB, data->transforms[i], true );
			r3SeparatingAxis axis = r3GetBestAxis( &query );
			separationSum += axis.separation;
			earlyReturnCount += query.separatedFeature != r3_invalidAxis ? 1 : 0;
		}
	}

	float satMs = r3GetMilliseconds( ticks );

	int queryCount = repeatCount * SAT_PAIR_COUNT;
	SatBenchmarkResult result = {
		.distanceMs = distanceMs,
		.satMs = satMs,
		.queryCount = queryCount,
		.averageDistance = distanceSum / queryCount,
		.averageSeparation = separationSum / queryCount,
		.averageIterations = (float)iterationSum / queryCount,
		.earlyReturnCount = earlyReturnCount,
	};
	return result;
}

void SetSimdWidth( int width )
{
	r3SetSIMDWidth( width );
}

int GetSimdWidth( void )
{
	return r3GetSIMDWidth();
}
