// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

#include <math.h>

static const double slenderWidth = 0.5;
static const double slenderHeight = 0.75;

static int CheckPrismWorldBalance( const r3PrismWorld* world, double energy, double momentum )
{
	double actualEnergy, actualMomentum;
	r3PrismWorld_GetEnergyMomentum( world, &actualEnergy, &actualMomentum );
	ENSURE( isfinite( actualEnergy ) && isfinite( actualMomentum ) );
	ENSURE_SMALL( ( actualEnergy - energy ) / energy, 1e-12 );
	ENSURE_SMALL( ( actualMomentum - momentum ) / energy, 1e-12 );
	return 0;
}

static int CausalPrismWorldReferenceTest( void )
{
	const double density = 3.0;
	const double beta = 0.25;
	const double length = 2.0;
	const double extent = length * sqrt( 1.0 - beta * beta );
	r3PrismBodyDef bodies[] = {
		{ .left = -extent, .properLength = length, .beta = beta, .relaxedEnergyDensity = density },
		{ .left = 0.0, .properLength = length, .beta = -beta, .relaxedEnergyDensity = density },
	};
	r3PrismWorld* world =
		r3CreatePrismWorld( bodies, ARRAY_COUNT( bodies ), slenderWidth, slenderHeight );
	ENSURE( world != NULL );
	const r3PrismImpactDef reference = {
		.length = { length, length },
		.relaxedEnergyDensity = { density, density },
		.incomingBeta = { beta, -beta },
		.width = slenderWidth,
		.height = slenderHeight,
	};
	double energy, momentum;
	r3PrismWorld_GetEnergyMomentum( world, &energy, &momentum );
	const double stationary[3] = { 0 };
	double history[3][4];
	r3ElasticState historyStates[3];
	const int historyTicks[] = { 2, 16, 32 };
	for ( int i = 1; i <= 36; ++i )
	{
		double ct = i / 8.0;
		ENSURE( r3PrismWorld_StepTo( world, ct, 16 ) == r3_prismStepComplete );
		ENSURE( CheckPrismWorldBalance( world, energy, momentum ) == 0 );
		for ( int j = 0; j < 2; ++j )
		{
			r3PrismBodyBounds bounds;
			ENSURE( r3PrismWorld_GetBounds( world, j, &bounds ) );
			for ( int h = 0; h < ARRAY_COUNT( historyTicks ); ++h )
			{
				if ( j == 0 && i == historyTicks[h] )
				{
					double x = 0.25 * bounds.left + 0.75 * bounds.right;
					const double point[3] = { x, 0.125, 0.25 };
					history[h][0] = ct;
					for ( int axis = 0; axis < 3; ++axis )
					{
						history[h][axis + 1] = point[axis];
					}
					ENSURE( r3PrismWorld_Sample( world, j, point, historyStates + h ) );
				}
			}
			for ( int k = 1; k <= 8; ++k )
			{
				double x = bounds.left + ( bounds.right - bounds.left ) * k / 9.0;
				const double point[3] = { x, 0.125, -0.25 };
				const double event[4] = { ct, x, point[1], point[2] };
				r3PrismSample exact;
				r3ElasticState material;
				ENSURE( r3PrismWorld_Sample( world, j, point, &material ) );
				ENSURE( r3SamplePrismImpact( &reference, event, stationary, &exact ) &&
						exact.side == j );
				ENSURE_SMALL( material.properMaterialDensityRatio -
								  exact.material.properMaterialDensityRatio,
							  1e-13 );
				ENSURE_SMALL( material.stressEnergy[0][1] - exact.material.stressEnergy[0][1],
							  1e-13 );
			}
		}
	}
	r3PrismBodyBounds left, right;
	ENSURE( r3PrismWorld_GetBounds( world, 0, &left ) &&
			r3PrismWorld_GetBounds( world, 1, &right ) );
	ENSURE( left.right < right.left && !left.rightInContact );
	ENSURE_SMALL( left.leftBeta + beta, 1e-14 );
	ENSURE_SMALL( right.rightBeta - beta, 1e-14 );
	const double boost[3] = { 0, 0, 0.5 };
	double gamma = 1.0 / sqrt( 1.0 - boost[2] * boost[2] );
	for ( int h = 0; h < ARRAY_COUNT( historyTicks ); ++h )
	{
		double ct = history[h][0], z = history[h][3];
		const double lab[4] = { gamma * ( ct + boost[2] * z ), history[h][1], history[h][2],
								gamma * ( z + boost[2] * ct ) };
		r3ElasticState sampled;
		ENSURE( r3PrismWorld_SampleEvent( world, 0, lab, boost, &sampled ) );
		ENSURE( !r3PrismWorld_SampleEvent( world, 1, lab, boost, &sampled ) );
		double labEnergy = gamma * gamma * historyStates[h].stressEnergy[0][0];
		ENSURE_SMALL( sampled.properMaterialDensityRatio -
						  historyStates[h].properMaterialDensityRatio,
					  1e-13 );
		ENSURE_SMALL( sampled.stressEnergy[0][0] - labEnergy, 1e-13 );
		ENSURE_SMALL( sampled.stressEnergy[0][3] - boost[2] * labEnergy, 1e-13 );
	}
	r3DestroyPrismWorld( world );
	return 0;
}

static int CausalPrismWorldAttachmentTest( void )
{
	const r3PrismBodyDef bodies[] = {
		{ .left = -2.0, .properLength = 1.0, .beta = 0.5, .relaxedEnergyDensity = 2.0 },
		{ .left = 0.0, .properLength = 1.0, .relaxedEnergyDensity = 4.0, .attachRight = true },
		{ .left = 1.0, .properLength = 1.0, .relaxedEnergyDensity = 1.0, .attachRight = true },
		{ .left = 2.0, .properLength = 1.0, .relaxedEnergyDensity = 3.0 },
	};
	r3PrismWorld* world =
		r3CreatePrismWorld( bodies, ARRAY_COUNT( bodies ), slenderWidth, slenderHeight );
	ENSURE( world != NULL );
	double energy, momentum;
	r3PrismWorld_GetEnergyMomentum( world, &energy, &momentum );
	double collision = ( 2.0 - sqrt( 0.75 ) ) / 0.5;
	const double end[3] = { 2.25, 0, 0 };
	for ( int i = 0; i < 120; ++i )
	{
		double ct = collision + i / 16.0;
		r3PrismStepResult result = r3PrismWorld_StepTo( world, ct, 1 );
		int retries = 0;
		while ( result == r3_prismStepEventLimit && retries++ < 16 )
		{
			result = r3PrismWorld_StepTo( world, ct, 1 );
		}
		ENSURE( result == r3_prismStepComplete );
		ENSURE( CheckPrismWorldBalance( world, energy, momentum ) == 0 );

		r3PrismBodyBounds first, second, third;
		ENSURE( r3PrismWorld_GetBounds( world, 1, &first ) &&
				r3PrismWorld_GetBounds( world, 2, &second ) &&
				r3PrismWorld_GetBounds( world, 3, &third ) );
		ENSURE( first.rightInContact && second.rightInContact );
		ENSURE( first.right == second.left && second.right == third.left );
		ENSURE( first.rightBeta == second.leftBeta && second.rightBeta == third.leftBeta );
		if ( ct < collision + 2.25 )
		{
			r3ElasticState material;
			ENSURE( r3PrismWorld_Sample( world, 3, end, &material ) );
			ENSURE( material.stressEnergy[0][1] == 0.0 &&
					material.properMaterialDensityRatio == 1.0 );
		}
		if ( i == 37 )
		{
			r3ElasticState material;
			ENSURE( r3PrismWorld_Sample( world, 3, end, &material ) &&
					material.stressEnergy[0][1] > 0.0 );
		}
	}
	r3DestroyPrismWorld( world );
	return 0;
}

static int CausalPrismWorldBoostTest( void )
{
	const r3PrismBodyDef bodies[] = {
		{ .left = -7.0, .properLength = 2.5, .beta = 0.3, .relaxedEnergyDensity = 3.0 },
		{ .left = 0.0, .properLength = 4.0, .beta = -0.2, .relaxedEnergyDensity = 1.5 },
	};
	const double boost = 0.4;
	const double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	r3PrismBodyDef boosted[2];
	for ( int i = 0; i < 2; ++i )
	{
		boosted[i] = bodies[i];
		double factor = 1.0 + boost * bodies[i].beta;
		boosted[i].left = bodies[i].left / ( gamma * factor );
		boosted[i].beta = ( bodies[i].beta + boost ) / factor;
	}
	r3PrismWorld* reference = r3CreatePrismWorld( bodies, 2, slenderWidth, slenderHeight );
	r3PrismWorld* lab = r3CreatePrismWorld( boosted, 2, slenderWidth, slenderHeight );
	ENSURE( reference != NULL && lab != NULL );
	double energy, momentum;
	r3PrismWorld_GetEnergyMomentum( reference, &energy, &momentum );
	const double times[] = { 4.1, 8.1, 9.4, 10.7, 11.9, 13.9, 17.3, 20.1, 23.6 };
	for ( int i = 0; i < ARRAY_COUNT( times ); ++i )
	{
		double ct = times[i];
		ENSURE( r3PrismWorld_StepTo( reference, ct, 100 ) == r3_prismStepComplete );
		ENSURE( CheckPrismWorldBalance( reference, energy, momentum ) == 0 );
		r3PrismBodyBounds bounds;
		ENSURE( r3PrismWorld_GetBounds( reference, 0, &bounds ) );
		double x = 0.25 * bounds.left + 0.75 * bounds.right;
		const double point[3] = { x, 0, 0 };
		double labCT = gamma * ( ct + boost * x );
		const double labPoint[3] = { gamma * ( x + boost * ct ), 0, 0 };
		ENSURE( r3PrismWorld_StepTo( lab, labCT, 100 ) == r3_prismStepComplete );
		ENSURE( CheckPrismWorldBalance( lab, gamma * ( energy + boost * momentum ),
										gamma * ( momentum + boost * energy ) ) == 0 );
		r3ElasticState a, b;
		ENSURE( r3PrismWorld_Sample( reference, 0, point, &a ) );
		ENSURE( r3PrismWorld_Sample( lab, 0, labPoint, &b ) );
		ENSURE_SMALL( a.properMaterialDensityRatio - b.properMaterialDensityRatio, 1e-12 );
		double labEnergyDensity = gamma * gamma *
								  ( a.stressEnergy[0][0] + 2.0 * boost * a.stressEnergy[0][1] +
									boost * boost * a.stressEnergy[1][1] );
		ENSURE_SMALL( b.stressEnergy[0][0] - labEnergyDensity, 1e-12 );
	}
	r3DestroyPrismWorld( reference );
	r3DestroyPrismWorld( lab );
	return 0;
}

static int CausalPrismWorldEngineTest( void )
{
	const double beta = 0.25;
	const double extent = sqrt( 1.0 - beta * beta );
	const r3PrismBodyDef bodies[] = {
		{ .left = -extent, .properLength = 1.0, .beta = beta, .relaxedEnergyDensity = 1.0 },
		{ .left = 0.0, .properLength = 1.0, .beta = -beta, .relaxedEnergyDensity = 1.0 },
	};
	r3WorldId id = r3CreateWorldWithPrisms( bodies, 2, slenderWidth, slenderHeight, 5.0, 1 );
	ENSURE( r3World_IsValid( id ) );
	const r3PrismWorld* world = r3World_GetPrismWorld( id );
	ENSURE( world != NULL );
	r3BodyDef rigid = r3DefaultBodyDef();
	ENSURE( R3_IS_NULL( r3CreateBody( id, &rigid ) ) );

	r3Recording* recording = r3CreateRecording( 1024 );
	r3World_StartRecording( id, recording );
	r3World_SetSpeedOfLight( id, 8.0 );
	ENSURE( r3World_GetSpeedOfLight( id ) == 5.0 );

	double energy, momentum;
	r3PrismWorld_GetEnergyMomentum( world, &energy, &momentum );
	r3World_Step( id, 1.25f, 4 );
	ENSURE( r3World_GetPrismStepResult( id ) == r3_prismStepEventLimit );
	for ( int i = 0; i < 16 && r3World_GetPrismStepResult( id ) == r3_prismStepEventLimit; ++i )
	{
		r3World_Step( id, 0.0f, 1 );
	}
	ENSURE( r3World_GetPrismStepResult( id ) == r3_prismStepComplete );
	ENSURE( r3PrismWorld_GetTime( world ) == 6.25 );
	ENSURE( CheckPrismWorldBalance( world, energy, momentum ) == 0 );
	ENSURE( r3Recording_GetSize( recording ) == 0 );
	r3DestroyRecording( recording );
	r3DestroyWorld( id );
	ENSURE( r3World_GetPrismWorld( id ) == NULL );
	return 0;
}

static int CausalPrismWorldHistoricalBoundaryTest( void )
{
	const r3PrismBodyDef defs[2] = {
		{ .left = -9.0, .properLength = 3.0, .beta = 0.4, .relaxedEnergyDensity = 1.0 },
		{ .left = -6.0, .properLength = 1.2, .beta = -0.15, .relaxedEnergyDensity = 2.0 },
	};
	r3PrismWorld* world = r3CreatePrismWorld( defs, 2, 1.0, 1.0 );
	ENSURE( world != NULL );
	const double noBoost[3] = { 0 };
	const double boost[3] = { 0.25, 0, 0 };
	double gamma = 1.0 / sqrt( 1.0 - boost[0] * boost[0] );
	const double times[] = { 0, 0.25, 0.75, 1.5, 2.25 };
	double positions[ARRAY_COUNT( times )][2];
	double densities[ARRAY_COUNT( times )][2];
	for ( int i = 0; i < ARRAY_COUNT( times ); ++i )
	{
		ENSURE( r3PrismWorld_StepTo( world, times[i], 64 ) == r3_prismStepComplete );
		r3PrismBodyBounds bounds;
		ENSURE( r3PrismWorld_GetBounds( world, 0, &bounds ) );
		positions[i][0] = bounds.left;
		positions[i][1] = bounds.right;
		for ( int side = 0; side < 2; ++side )
		{
			const double position[3] = { positions[i][side], 0, 0 };
			r3ElasticState state;
			ENSURE( r3PrismWorld_Sample( world, 0, position, &state ) );
			densities[i][side] = state.properMaterialDensityRatio;
		}
	}

	for ( int i = 0; i < ARRAY_COUNT( times ); ++i )
	{
		for ( int side = 0; side < 2; ++side )
		{
			double ct = times[i], x = positions[i][side];
			const double rest[4] = { ct, x, 0, 0 };
			const double lab[4] = { gamma * ( ct + boost[0] * x ), gamma * ( x + boost[0] * ct ), 0,
									0 };
			const double outside[4] = { ct, x + ( side == 0 ? -1e-8 : 1e-8 ), 0, 0 };
			r3ElasticState state;
			ENSURE( r3PrismWorld_SampleEvent( world, 0, rest, noBoost, &state ) );
			ENSURE_SMALL( state.properMaterialDensityRatio - densities[i][side], 1e-13 );
			ENSURE( r3PrismWorld_SampleEvent( world, 0, lab, boost, &state ) );
			ENSURE_SMALL( state.properMaterialDensityRatio - densities[i][side], 1e-13 );
			ENSURE( !r3PrismWorld_SampleEvent( world, 0, outside, noBoost, &state ) );
		}
	}
	r3DestroyPrismWorld( world );
	return 0;
}

int CausalPrismWorldTest( void )
{
	RUN_SUBTEST( CausalPrismWorldReferenceTest );
	RUN_SUBTEST( CausalPrismWorldHistoricalBoundaryTest );
	RUN_SUBTEST( CausalPrismWorldAttachmentTest );
	RUN_SUBTEST( CausalPrismWorldBoostTest );
	RUN_SUBTEST( CausalPrismWorldEngineTest );
	return 0;
}
