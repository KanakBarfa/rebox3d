// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/causal.h"

#include <math.h>
#include <stdlib.h>

static const r3ElasticGridCell relaxed = { .labelGradient = { { 1 }, { 0, 1 }, { 0, 0, 1 } } };

static int CausalGridLightConeTest( void )
{
	enum
	{
		size = 11,
		center = size / 2
	};
	r3ElasticGrid* grid = r3CreateElasticGrid( size, size, size, 0.5, 2.0 );
	ENSURE( grid != NULL );
	r3ElasticGridCell strike = relaxed;
	strike.beta[0] = 0.02;
	strike.beta[1] = -0.015;
	strike.beta[2] = 0.01;
	ENSURE( r3ElasticGrid_SetCell( grid, center, center, center, &strike ) );

	r3ElasticState initial;
	ENSURE( r3ElasticGrid_GetCell( grid, center, center, center, NULL, &initial ) );
	for ( int tick = 1; tick <= 3; ++tick )
	{
		ENSURE( r3ElasticGrid_Step( grid ) );
		ENSURE( r3ElasticGrid_GetTime( grid ) == 0.5 * tick );
		double momentum[3] = { 0 };
		double excessEnergy = 0.0;
		for ( int x = 0; x < size; ++x )
		{
			for ( int y = 0; y < size; ++y )
			{
				for ( int z = 0; z < size; ++z )
				{
					r3ElasticGridCell cell;
					r3ElasticState material;
					ENSURE( r3ElasticGrid_GetCell( grid, x, y, z, &cell, &material ) );
					excessEnergy += material.stressEnergy[0][0] - 2.0;
					bool quiet = abs( x - center ) + abs( y - center ) + abs( z - center ) > tick;
					for ( int i = 0; i < 3; ++i )
					{
						momentum[i] += material.stressEnergy[0][i + 1];
						if ( quiet )
						{
							ENSURE( cell.beta[i] == 0.0 );
							for ( int j = 0; j < 3; ++j )
							{
								ENSURE( cell.labelGradient[i][j] == relaxed.labelGradient[i][j] );
							}
						}
					}
				}
			}
		}
		ENSURE_SMALL( excessEnergy - ( initial.stressEnergy[0][0] - 2.0 ), 2e-12 );
		for ( int i = 0; i < 3; ++i )
		{
			ENSURE_SMALL( momentum[i] - initial.stressEnergy[0][i + 1], 1e-14 );
		}
	}
	r3ElasticGridCell wave;
	ENSURE( r3ElasticGrid_GetCell( grid, center + 1, center + 1, center + 1, &wave, NULL ) );
	ENSURE( fabs( wave.beta[0] ) > 0.00001 );
	r3DestroyElasticGrid( grid );
	return 0;
}

static int CausalGridConstitutiveTest( void )
{
	r3ElasticGrid* grid = r3CreateElasticGrid( 3, 3, 3, 0.5, 2.0 );
	ENSURE( grid != NULL );
	r3ElasticGridCell cell = {
		.labelGradient = { { 1.05, 0.075, -0.07 }, { 0.06, 0.91, 0.05 }, { 0.02, 0.09, 0.98 } },
		.beta = { 0.07, -0.045, 0.035 },
	};
	double gradients[3][4];
	for ( int i = 0; i < 3; ++i )
	{
		gradients[i][0] = 0.0;
		for ( int j = 0; j < 3; ++j )
		{
			gradients[i][j + 1] = cell.labelGradient[i][j];
			gradients[i][0] -= cell.labelGradient[i][j] * cell.beta[j];
		}
	}
	r3ElasticState brotas, numerical;
	ENSURE( r3EvaluateElasticState( 2.0, (const double ( * )[4])gradients, &brotas ) );
	for ( int x = 0; x < 3; ++x )
	{
		for ( int y = 0; y < 3; ++y )
		{
			for ( int z = 0; z < 3; ++z )
			{
				ENSURE( r3ElasticGrid_SetCell( grid, x, y, z, &cell ) );
			}
		}
	}
	ENSURE( r3ElasticGrid_Step( grid ) );
	ENSURE( r3ElasticGrid_GetCell( grid, 1, 1, 1, NULL, &numerical ) );
	double spatial[4] = { 1.0, cell.beta[0], cell.beta[1], cell.beta[2] };
	double gammaSquared = 1.0 / ( 1.0 - cell.beta[0] * cell.beta[0] - cell.beta[1] * cell.beta[1] -
								  cell.beta[2] * cell.beta[2] );
	double dustEnergy = 2.0 * brotas.properMaterialDensityRatio * gammaSquared;
	for ( int i = 0; i < 4; ++i )
	{
		for ( int j = 0; j < 4; ++j )
		{
			double expected =
				( brotas.stressEnergy[i][j] + 63.0 * dustEnergy * spatial[i] * spatial[j] ) / 64.0;
			ENSURE_SMALL( numerical.stressEnergy[i][j] - expected, 2e-14 );
		}
	}
	ENSURE_SMALL( numerical.properMaterialDensityRatio - brotas.properMaterialDensityRatio, 1e-14 );
	ENSURE( !r3ElasticGrid_SetCell( grid, 0, 0, 0, &relaxed ) );
	r3DestroyElasticGrid( grid );
	return 0;
}

static int CheckObliqueGridWave( int extent, bool shear, double* error )
{
	double h = 1.0 / extent;
	r3ElasticGrid* grid = r3CreateElasticGrid( extent, extent, extent, h, 1.0 );
	ENSURE( grid != NULL );
	double polarization[3] = { 1.0, 1.0, 1.0 };
	if ( shear )
	{
		polarization[1] = -1.0;
		polarization[2] = 0.0;
	}
	double speed = shear ? 0.125 / sqrt( 2.0 ) : 0.125;
	double pi = acos( -1.0 );
	double amplitude = 1e-4;
	for ( int x = 0; x < extent; ++x )
	{
		for ( int y = 0; y < extent; ++y )
		{
			for ( int z = 0; z < extent; ++z )
			{
				double value = amplitude * cos( 2.0 * pi * h * ( x + y + z ) );
				r3ElasticGridCell cell = relaxed;
				for ( int i = 0; i < 3; ++i )
				{
					cell.beta[i] = speed * sqrt( 3.0 ) * value * polarization[i];
					for ( int j = 0; j < 3; ++j )
					{
						cell.labelGradient[i][j] += value * polarization[i];
					}
				}
				ENSURE( r3ElasticGrid_SetCell( grid, x, y, z, &cell ) );
			}
		}
	}

	for ( int tick = 0; tick < extent / 4; ++tick )
	{
		ENSURE( r3ElasticGrid_Step( grid ) );
	}
	*error = 0.0;
	for ( int x = 0; x < extent; ++x )
	{
		r3ElasticGridCell cell;
		ENSURE( r3ElasticGrid_GetCell( grid, x, 0, 0, &cell, NULL ) );
		double phase = 2.0 * pi * ( h * x - speed * sqrt( 3.0 ) * r3ElasticGrid_GetTime( grid ) );
		double expected = speed * sqrt( 3.0 ) * cos( phase );
		double residual = cell.beta[0] / amplitude - expected;
		*error += residual * residual / extent;
	}
	r3DestroyElasticGrid( grid );
	*error = sqrt( *error );
	return 0;
}

static int CausalGridObliqueModesTest( void )
{
	for ( int shear = 0; shear <= 1; ++shear )
	{
		double coarse, fine;
		ENSURE( CheckObliqueGridWave( 12, shear != 0, &coarse ) == 0 );
		ENSURE( CheckObliqueGridWave( 24, shear != 0, &fine ) == 0 );
		ENSURE( fine < 0.65 * coarse );
	}
	return 0;
}

static int CheckBoostedGridWave( int extent, double boost, double* error )
{
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	double speed = 0.125;
	double waveNumber = 2.0 * acos( -1.0 ) * gamma * ( 1.0 + boost * speed );
	double phaseSpeed = ( speed + boost ) / ( 1.0 + boost * speed );
	double h = 2.0 * acos( -1.0 ) / ( waveNumber * extent );
	double amplitude = 0.0001;
	r3ElasticGrid* grid = r3CreateElasticGrid( extent, 3, 3, h, 1.0 );
	ENSURE( grid != NULL );
	for ( int x = 0; x < extent; ++x )
	{
		double wave = amplitude * cos( waveNumber * h * x );
		r3ElasticGridCell cell = relaxed;
		cell.labelGradient[0][0] = gamma * ( 1.0 + ( 1.0 + boost * speed ) * wave );
		cell.beta[0] = gamma * ( boost + ( boost + speed ) * wave ) / cell.labelGradient[0][0];
		for ( int y = 0; y < 3; ++y )
		{
			for ( int z = 0; z < 3; ++z )
			{
				ENSURE( r3ElasticGrid_SetCell( grid, x, y, z, &cell ) );
			}
		}
	}
	for ( int tick = 0; tick < extent / 2; ++tick )
	{
		ENSURE( r3ElasticGrid_Step( grid ) );
	}

	*error = 0.0;
	for ( int x = 0; x < extent; ++x )
	{
		r3ElasticGridCell cell;
		ENSURE( r3ElasticGrid_GetCell( grid, x, 0, 0, &cell, NULL ) );
		double phase = waveNumber * ( h * x - phaseSpeed * r3ElasticGrid_GetTime( grid ) );
		double expected = gamma * ( 1.0 + ( 1.0 + boost * speed ) * amplitude * cos( phase ) );
		double residual = ( cell.labelGradient[0][0] - expected ) / amplitude;
		*error += residual * residual / extent;
	}
	r3DestroyElasticGrid( grid );
	*error = sqrt( *error );
	return 0;
}

static int CausalGridBoostedWaveTest( void )
{
	const double boosts[] = { -0.08, 0.0, 0.08 };
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double coarse, fine;
		ENSURE( CheckBoostedGridWave( 12, boosts[i], &coarse ) == 0 );
		ENSURE( CheckBoostedGridWave( 24, boosts[i], &fine ) == 0 );
		ENSURE( fine < 0.65 * coarse && fine < 0.12 );
	}
	return 0;
}

static int CausalGridRejectedStepTest( void )
{
	r3ElasticGrid* grid = r3CreateElasticGrid( 3, 3, 3, 0.5, 2.0 );
	ENSURE( grid != NULL );
	for ( int x = 0; x < 3; ++x )
	{
		r3ElasticGridCell cell = relaxed;
		cell.labelGradient[0][0] = 1.125;
		cell.beta[0] = ( 1 - x ) * 0.01;
		for ( int y = 0; y < 3; ++y )
		{
			for ( int z = 0; z < 3; ++z )
			{
				ENSURE( r3ElasticGrid_SetCell( grid, x, y, z, &cell ) );
			}
		}
	}
	ENSURE( !r3ElasticGrid_Step( grid ) );
	ENSURE( r3ElasticGrid_GetTime( grid ) == 0.0 );
	r3ElasticGridCell retained;
	ENSURE( r3ElasticGrid_GetCell( grid, 2, 1, 1, &retained, NULL ) );
	ENSURE( retained.beta[0] == -0.01 && retained.labelGradient[0][0] == 1.125 );
	r3DestroyElasticGrid( grid );
	return 0;
}

int CausalGridTest( void )
{
	RUN_SUBTEST( CausalGridLightConeTest );
	RUN_SUBTEST( CausalGridConstitutiveTest );
	RUN_SUBTEST( CausalGridObliqueModesTest );
	RUN_SUBTEST( CausalGridBoostedWaveTest );
	RUN_SUBTEST( CausalGridRejectedStepTest );
	return 0;
}
