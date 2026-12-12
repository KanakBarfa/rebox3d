// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_bar.h"
#include "test_macros.h"

#include <math.h>
#include <stdlib.h>

static const double lightSpeed = 1.0;
static const double modulus = 0.01;

static int CausalBarConfigurationTest( void )
{
	r3CausalBar bar;
	// An axial hop would fit, but the diagonal hop would be spacelike.
	ENSURE( !r3CreateCausalBar( &bar, 3, 3, 3, 1.0, 2.5, lightSpeed, modulus ) );
	// A timestep can also be too long to integrate the chosen stiffness.
	ENSURE( !r3CreateCausalBar( &bar, 3, 3, 3, 1.0, 4.0, lightSpeed, modulus ) );
	return 0;
}

static int CausalBarHalfStepTest( void )
{
	r3CausalBar bar;
	const double dt = 3.0;
	ENSURE( r3CreateCausalBar( &bar, 3, 3, 3, 1.0, dt, lightSpeed, modulus ) );
	r3BarNode* source = bar.nodes + r3BarIndex( &bar, 1, 1, 1 );
	source->displacement[0] = 0.001;
	const double zero[3] = { 0 };
	ENSURE( r3StepCausalBar( &bar, -1, zero ) == 0.0 );
	const r3BarNode* diagonal = bar.nodes + r3BarIndex( &bar, 2, 2, 1 );
	ENSURE_SMALL( diagonal->velocity[1] - dt * modulus * 0.001 / 2.0, 1e-18 );
	for ( int x = 0; x < 3; ++x )
	{
		for ( int y = 0; y < 3; ++y )
		{
			for ( int z = 0; z < 3; ++z )
			{
				// Only the cube corners are beyond light's reach at dt/2.
				if ( x != 1 && y != 1 && z != 1 )
				{
					const r3BarNode* corner = bar.nodes + r3BarIndex( &bar, x, y, z );
					for ( int k = 0; k < 3; ++k )
					{
						ENSURE( corner->velocity[k] == 0.0 && corner->displacement[k] == 0.0 );
					}
				}
			}
		}
	}
	r3DestroyCausalBar( &bar );
	return 0;
}

static int CheckBarStrike( int divisions )
{
	const double h = 1.0 / divisions;
	const int length = 3 * divisions;
	const int center = divisions / 2;
	const double dt = 3.0 * h / lightSpeed;
	r3CausalBar bar;
	ENSURE( r3CreateCausalBar( &bar, length + 1, divisions + 1, divisions + 1, h, dt, lightSpeed,
							   modulus * h ) );
	const int source = r3BarIndex( &bar, 0, center, center );
	const double strike[3] = { 0.001 * bar.mass, 0.0006 * bar.mass, -0.0004 * bar.mass };
	const double zero[3] = { 0 };
	double applied[3] = { 0 };
	double work = 0.0;
	double firstArrival = 0.0;
	double measuredArrival = 0.0;
	for ( int step = 1; step * dt <= 36.0; ++step )
	{
		const double* impulse = step <= 3 ? strike : zero;
		work += r3StepCausalBar( &bar, source, impulse );
		r3BarBalance balance = r3GetBarBalance( &bar );
		for ( int k = 0; k < 3; ++k )
		{
			applied[k] += impulse[k];
			ENSURE_SMALL( ( balance.momentum[k] - applied[k] ) / strike[0], 1e-11 );
		}
		ENSURE( work > 0.0 );
		ENSURE_SMALL( ( balance.energy - work ) / work, 1e-11 );
		if ( step == 1 )
		{
			double impulseSquared = 0.0;
			for ( int k = 0; k < 3; ++k )
			{
				impulseSquared += strike[k] * strike[k];
			}
			ENSURE_SMALL( work / bar.mass - 0.5 * impulseSquared / ( bar.mass * bar.mass ), 1e-17 );
		}

		double velocityTime = ( step - 0.5 ) * dt;
		double lightRadius = lightSpeed * velocityTime;
		double endMomentum = 0.0;
		for ( int x = 0; x <= length; ++x )
		{
			for ( int y = 0; y <= divisions; ++y )
			{
				for ( int z = 0; z <= divisions; ++z )
				{
					const r3BarNode* node = bar.nodes + r3BarIndex( &bar, x, y, z );
					int dy = y - center, dz = z - center;
					int offsetSum = x + abs( dy ) + abs( dz );
					// A hop spans at most one interval on any axis and two in total.
					bool outsideStencil = x >= step || abs( dy ) >= step || abs( dz ) >= step ||
										  offsetSum > 2 * ( step - 1 );
					double distanceSquared = h * h * ( x * x + dy * dy + dz * dz );
					if ( outsideStencil || distanceSquared > lightRadius * lightRadius )
					{
						for ( int k = 0; k < 3; ++k )
						{
							ENSURE( node->velocity[k] == 0.0 && node->displacement[k] == 0.0 );
						}
					}
					if ( x == length )
					{
						endMomentum += bar.mass * node->velocity[0];
						if ( firstArrival == 0.0 && node->velocity[0] != 0.0 )
						{
							firstArrival = velocityTime;
						}
					}
				}
			}
		}
		if ( step == 2 )
		{
			// All three types of face diagonal carry load on the first allowed step.
			const r3BarNode* xy = bar.nodes + r3BarIndex( &bar, 1, center + 1, center );
			const r3BarNode* xz = bar.nodes + r3BarIndex( &bar, 1, center, center + 1 );
			const r3BarNode* yz = bar.nodes + r3BarIndex( &bar, 0, center + 1, center + 1 );
			ENSURE( xy->velocity[1] > 0.0 && xz->velocity[2] > 0.0 && yz->velocity[2] > 0.0 );
		}
		if ( measuredArrival == 0.0 && endMomentum > 0.01 * applied[0] )
		{
			measuredArrival = velocityTime;
		}
	}
	printf(
		"    h=%.4f, light transit=%.3f, first nonzero=%.3f, 1%% axial impulse at far face=%.3f\n",
		h, length * h / lightSpeed, firstArrival, measuredArrival );
	ENSURE_SMALL( firstArrival - ( length + 0.5 ) * dt, 1e-12 );
	ENSURE( measuredArrival > firstArrival && measuredArrival < 36.0 );
	r3DestroyCausalBar( &bar );
	return 0;
}

static int CausalBarStrikeTest( void )
{
	ENSURE( CheckBarStrike( 4 ) == 0 );
	ENSURE( CheckBarStrike( 8 ) == 0 );
	ENSURE( CheckBarStrike( 16 ) == 0 );
	return 0;
}

static int CheckBulkMode( int divisions, int polarization, double* error )
{
	double h = 1.0 / divisions;
	double dt = 3.0 * h / lightSpeed;
	int width = 2 * divisions + 1;
	r3CausalBar bar;
	ENSURE( r3CreateCausalBar( &bar, width, width, width, h, dt, lightSpeed, modulus * h ) );

	double amplitude = 0.001;
	double waveNumber = acos( 0.0 );
	// Along x, projections of the axial and diagonal bonds give a modulus
	// of 3*k/h for longitudinal waves and k/h for either shear polarization.
	double waveSpeed = sqrt( ( polarization == 0 ? 3.0 : 1.0 ) * modulus );
	double phaseStep = 2.0 * asin( waveSpeed * dt / h * sin( 0.5 * waveNumber * h ) );
	for ( int x = 0; x < width; ++x )
	{
		double displacement = amplitude * sin( waveNumber * x * h );
		for ( int y = 0; y < width; ++y )
		{
			for ( int z = 0; z < width; ++z )
			{
				r3BarNode* node = bar.nodes + r3BarIndex( &bar, x, y, z );
				node->displacement[polarization] = displacement;
				node->velocity[polarization] = displacement * ( 1.0 - cos( phaseStep ) ) / dt;
			}
		}
	}

	// Sample the center at a fixed time before a boundary can affect it.
	const double zero[3] = { 0 };
	int ticks = divisions / 2;
	r3BarBalance initial = r3GetBarBalance( &bar );
	ENSURE( initial.energy > 0.0 );
	for ( int i = 0; i < ticks; ++i )
	{
		ENSURE( r3StepCausalBar( &bar, -1, zero ) == 0.0 );
	}
	r3BarBalance final = r3GetBarBalance( &bar );
	ENSURE_SMALL( final.energy / initial.energy - 1.0, 1e-11 );
	for ( int k = 0; k < 3; ++k )
	{
		ENSURE_SMALL( final.momentum[k] - initial.momentum[k], 1e-14 );
	}
	const r3BarNode* probe = bar.nodes + r3BarIndex( &bar, divisions, divisions, divisions );
	double measured = probe->displacement[polarization] / amplitude;
	ENSURE_SMALL( measured - cos( ticks * phaseStep ), 1e-12 );
	for ( int k = 0; k < 3; ++k )
	{
		if ( k != polarization )
		{
			ENSURE_SMALL( probe->displacement[k] / amplitude, 1e-12 );
		}
	}
	*error = fabs( measured - cos( waveNumber * waveSpeed * ticks * dt ) );
	r3DestroyCausalBar( &bar );
	return 0;
}

static int CausalBarBulkModesTest( void )
{
	for ( int polarization = 0; polarization < 3; ++polarization )
	{
		double coarse, fine;
		ENSURE( CheckBulkMode( 4, polarization, &coarse ) == 0 );
		ENSURE( CheckBulkMode( 8, polarization, &fine ) == 0 );
		ENSURE( fine < 0.27 * coarse && fine < 0.00025 );
	}
	return 0;
}

int CausalBarTest( void )
{
	RUN_SUBTEST( CausalBarConfigurationTest );
	RUN_SUBTEST( CausalBarHalfStepTest );
	RUN_SUBTEST( CausalBarStrikeTest );
	RUN_SUBTEST( CausalBarBulkModesTest );
	return 0;
}
