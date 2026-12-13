// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/causal.h"

#include <math.h>

static const r3PrismImpactDef unequal = {
	.length = { 2.5, 4.0 },
	.relaxedEnergyDensity = { 3.0, 1.5 },
	.incomingBeta = { 0.25, -0.25 },
	.width = 0.8,
	.height = 1.1,
};

static void BoostMatrix( const double beta[3], double matrix[4][4] )
{
	double squared = beta[0] * beta[0] + beta[1] * beta[1] + beta[2] * beta[2];
	double gamma = 1.0 / sqrt( 1.0 - squared );
	matrix[0][0] = gamma;
	for ( int i = 0; i < 3; ++i )
	{
		matrix[0][i + 1] = gamma * beta[i];
		matrix[i + 1][0] = matrix[0][i + 1];
		for ( int j = 0; j < 3; ++j )
		{
			matrix[i + 1][j + 1] =
				( i == j ? 1.0 : 0.0 ) + gamma * gamma / ( gamma + 1.0 ) * beta[i] * beta[j];
		}
	}
}

static void LabEvent( double matrix[4][4], const double reference[4], double lab[4] )
{
	for ( int i = 0; i < 4; ++i )
	{
		lab[i] = 0.0;
		for ( int j = 0; j < 4; ++j )
		{
			lab[i] += matrix[i][j] * reference[j];
		}
	}
}

static int CausalMaterialTest( void )
{
	const double relaxed[3][4] = { { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };
	const double singular[3][4] = { { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 1, 0, 0 } };
	const double timelike[3][4] = { { 2, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };
	const double strained[3][4] = { { 0, 0, 2, 0 }, { 0, -0.5, 0, 0 }, { 0, 0, 0, 1.5 } };
	r3ElasticState state;
	ENSURE( !r3EvaluateElasticState( 2.0, singular, &state ) );
	ENSURE( !r3EvaluateElasticState( 2.0, timelike, &state ) );
	ENSURE( !r3EvaluateElasticState( -2.0, relaxed, &state ) );
	ENSURE( r3EvaluateElasticState( 2.0, relaxed, &state ) );
	ENSURE_SMALL( state.properMaterialDensityRatio - 1.0, 1e-14 );
	ENSURE_SMALL( state.properEnergyDensity - 2.0, 1e-14 );
	for ( int i = 1; i < 4; ++i )
	{
		ENSURE_SMALL( state.stressEnergy[i][i], 1e-14 );
	}
	ENSURE( r3EvaluateElasticState( 2.0, strained, &state ) );
	double density = 2.0 * ( 1.0 + 4.0 ) * ( 1.0 + 0.25 ) * ( 1.0 + 2.25 ) / 8.0;
	ENSURE_SMALL( state.properEnergyDensity - density, 1e-14 );
	ENSURE_SMALL( state.properMaterialDensityRatio - 1.5, 1e-14 );
	ENSURE_SMALL( state.stressEnergy[1][1] + 0.6 * density, 1e-14 );
	ENSURE_SMALL( state.stressEnergy[2][2] - 0.6 * density, 1e-14 );
	ENSURE_SMALL( state.stressEnergy[3][3] - ( 1.25 / 3.25 ) * density, 1e-14 );

	// Rotate the principal axes relative to label axes without changing B's spectrum.
	const double oblique[3][4] = { { 0, 1, 1, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } };
	ENSURE( r3EvaluateElasticState( 2.0, oblique, &state ) );
	ENSURE_SMALL( state.properEnergyDensity - 2.5, 1e-14 );
	ENSURE_SMALL( state.properMaterialDensityRatio - 1.0, 1e-14 );
	ENSURE_SMALL( state.stressEnergy[1][2] - 1.0, 1e-14 );
	return 0;
}

static double UnequalContactBeta( void )
{
	// Independent quadratic root for this fixture's opposing speeds.
	double doppler = ( 1.0 + unequal.incomingBeta[0] ) / ( 1.0 - unequal.incomingBeta[0] );
	double ratio = unequal.relaxedEnergyDensity[0] / unequal.relaxedEnergyDensity[1];
	double coefficient = ( ratio - 1.0 ) / doppler;
	double expTwiceRapidity =
		0.5 * ( sqrt( coefficient * coefficient + 4.0 * ratio ) - coefficient );
	return ( expTwiceRapidity - 1.0 ) / ( expTwiceRapidity + 1.0 );
}

static int CausalPrismTractionTest( void )
{
	const double zero[3] = { 0 };
	double horizon;
	ENSURE( r3GetPrismImpactHorizon( &unequal, &horizon ) && isfinite( horizon ) && horizon > 2.0 );
	r3PrismSample state[2], upstream[2];
	double contact = UnequalContactBeta();
	double ct = 0.5;
	for ( int i = 0; i < 2; ++i )
	{
		double sign = i == 0 ? -1.0 : 1.0;
		double lip[4] = { ct, contact * ct + sign * 0.001, 0.2, -0.3 };
		double ahead[4] = { ct, sign * ( ct + 0.001 ), 0.2, -0.3 };
		ENSURE( r3SamplePrismImpact( &unequal, lip, zero, state + i ) );
		ENSURE( r3SamplePrismImpact( &unequal, ahead, zero, upstream + i ) );
		ENSURE( state[i].region == r3_prismCompressed && state[i].side == i );
		ENSURE( upstream[i].region == r3_prismRelaxed && upstream[i].side == i );
		ENSURE_SMALL( upstream[i].material.properEnergyDensity - unequal.relaxedEnergyDensity[i],
					  1e-13 );
		for ( int mu = 0; mu < 4; ++mu )
		{
			const r3ElasticState* near = &state[i].material;
			const r3ElasticState* far = &upstream[i].material;
			double jump0 = near->stressEnergy[mu][0] - far->stressEnergy[mu][0];
			double jump1 = near->stressEnergy[mu][1] - far->stressEnergy[mu][1];
			ENSURE_SMALL( jump1 - sign * jump0, 1e-13 );
			ENSURE_SMALL( near->stressEnergy[mu][2], 1e-13 );
			ENSURE_SMALL( near->stressEnergy[mu][3], 1e-13 );
		}
	}

	for ( int mu = 0; mu < 4; ++mu )
	{
		double jumpTime =
			state[1].material.stressEnergy[mu][0] - state[0].material.stressEnergy[mu][0];
		double jumpSpace =
			state[1].material.stressEnergy[mu][1] - state[0].material.stressEnergy[mu][1];
		ENSURE_SMALL( jumpSpace - contact * jumpTime, 1e-13 );
	}

	r3PrismSample sample;
	const double outside[] = { ct, contact * ct, 0.401, 0.0 };
	const double pastHorizon[] = { horizon + 0.01, 0, 0, 0 };
	ENSURE( r3SamplePrismImpact( &unequal, outside, zero, &sample ) &&
			sample.region == r3_prismVacuum );
	ENSURE( !r3SamplePrismImpact( &unequal, pastHorizon, zero, &sample ) );
	return 0;
}

static int CausalPrismBoostTest( void )
{
	const double zero[3] = { 0 };
	const double boosts[][3] = { { -0.55, 0, 0 }, { 0, 0.4, 0.2 }, { 0.25, -0.42, 0.31 } };
	const double probes[][4] = { { -1.0, -0.9, 0.2, 0.3 },
								 { 0.5, 0.2, -0.2, 0.3 },
								 { 0.5, 0.7, -0.2, -0.3 },
								 { 2.2, -1.8, 0.2, 0.3 },
								 { 0.2, 0, 0.6, 0.3 } };
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double matrix[4][4];
		BoostMatrix( boosts[i], matrix );
		for ( int j = 0; j < ARRAY_COUNT( probes ); ++j )
		{
			r3PrismSample rest, lab;
			double event[4];
			LabEvent( matrix, probes[j], event );
			ENSURE( r3SamplePrismImpact( &unequal, probes[j], zero, &rest ) );
			ENSURE( r3SamplePrismImpact( &unequal, event, boosts[i], &lab ) );
			ENSURE( rest.region == lab.region && rest.side == lab.side );
			ENSURE_SMALL( lab.material.properMaterialDensityRatio -
							  rest.material.properMaterialDensityRatio,
						  1e-13 );
			ENSURE_SMALL( lab.material.properEnergyDensity - rest.material.properEnergyDensity,
						  1e-13 );
			for ( int mu = 0; mu < 4; ++mu )
			{
				for ( int nu = 0; nu < 4; ++nu )
				{
					double transformed = 0.0;
					for ( int a = 0; a < 4; ++a )
					{
						for ( int b = 0; b < 4; ++b )
						{
							transformed +=
								matrix[mu][a] * matrix[nu][b] * rest.material.stressEnergy[a][b];
						}
					}
					ENSURE_SMALL( lab.material.stressEnergy[mu][nu] - transformed, 2e-13 );
				}
			}
		}
	}
	return 0;
}

static int CausalPrismSliceBalanceTest( void )
{
	const double boosts[][3] = { { 0, 0, 0 }, { 0.22, 0.16, -0.19 }, { -0.22, -0.16, 0.19 } };
	double area = unequal.width * unequal.height;
	double velocities[5] = { unequal.incomingBeta[0], -1, UnequalContactBeta(), 1,
							 unequal.incomingBeta[1] };
	double intercepts[5] = { -unequal.length[0] * sqrt( 1.0 - velocities[0] * velocities[0] ), 0, 0,
							 0, unequal.length[1] * sqrt( 1.0 - velocities[4] * velocities[4] ) };
	double fourMomentum[4] = { 0 };
	for ( int i = 0; i < 2; ++i )
	{
		double beta = unequal.incomingBeta[i];
		double energy =
			area * unequal.length[i] * unequal.relaxedEnergyDensity[i] / sqrt( 1.0 - beta * beta );
		fourMomentum[0] += energy;
		fourMomentum[1] += beta * energy;
	}

	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		const double* beta = boosts[i];
		double matrix[4][4];
		BoostMatrix( beta, matrix );
		double gamma = matrix[0][0];
		double measured[4] = { 0 };
		double labTime = 0.65;

		// On a lab slice ct = labTime/gamma - beta dot x. The four
		// occupied slabs have piecewise constant T0u. Their x widths
		// are affine in y,z, so transverse midpoint integration is exact.
		double bounds[5];
		for ( int j = 0; j < 5; ++j )
		{
			bounds[j] = ( intercepts[j] + velocities[j] * labTime / gamma ) /
						( 1.0 + velocities[j] * beta[0] );
		}
		for ( int j = 0; j < 4; ++j )
		{
			double x = 0.5 * ( bounds[j] + bounds[j + 1] );
			const double reference[4] = { labTime / gamma - beta[0] * x, x, 0, 0 };
			double lab[4];
			LabEvent( matrix, reference, lab );
			ENSURE_SMALL( lab[0] - labTime, 1e-14 );
			r3PrismSample sample;
			ENSURE( r3SamplePrismImpact( &unequal, lab, beta, &sample ) );
			ENSURE( sample.region == ( j == 1 || j == 2 ? r3_prismCompressed : r3_prismRelaxed ) );
			double labVolume = area * ( bounds[j + 1] - bounds[j] ) / gamma;
			for ( int mu = 0; mu < 4; ++mu )
			{
				measured[mu] += labVolume * sample.material.stressEnergy[mu][0];
			}
		}
		for ( int mu = 0; mu < 4; ++mu )
		{
			double expected = matrix[mu][0] * fourMomentum[0] + matrix[mu][1] * fourMomentum[1];
			ENSURE_SMALL( measured[mu] - expected, 2e-12 );
		}
	}
	return 0;
}

static int CausalPrismReleaseTest( void )
{
	r3PrismImpactDef equal = unequal;
	equal.length[1] = equal.length[0];
	equal.relaxedEnergyDensity[1] = equal.relaxedEnergyDensity[0];
	const double zero[3] = { 0 };
	double horizon;
	ENSURE( r3GetPrismImpactHorizon( &equal, &horizon ) && isinf( horizon ) );
	double reflection = equal.length[0] * sqrt( 0.75 / 1.25 );
	const double before[4] = { 1.5 * reflection, 0.3 * reflection, 0, 0 };
	const double after[4] = { 1.5 * reflection, 0.6 * reflection, 0, 0 };
	const double gap[4] = { 3.0 * reflection, 0, 0, 0 };
	const double separated[4] = { 3.0 * reflection, 0.5 * reflection, 0, 0 };
	r3PrismSample sample;
	ENSURE( r3SamplePrismImpact( &equal, before, zero, &sample ) &&
			sample.region == r3_prismCompressed );
	ENSURE( r3SamplePrismImpact( &equal, after, zero, &sample ) &&
			sample.region == r3_prismReleased );
	ENSURE( r3SamplePrismImpact( &equal, gap, zero, &sample ) && sample.region == r3_prismVacuum );
	ENSURE( r3SamplePrismImpact( &equal, separated, zero, &sample ) &&
			sample.region == r3_prismReleased );
	ENSURE_SMALL( sample.material.properMaterialDensityRatio - 1.0, 1e-14 );
	ENSURE_SMALL( sample.material.stressEnergy[0][1] / sample.material.stressEnergy[0][0] - 0.25,
				  1e-14 );
	return 0;
}

int CausalPrismTest( void )
{
	RUN_SUBTEST( CausalMaterialTest );
	RUN_SUBTEST( CausalPrismTractionTest );
	RUN_SUBTEST( CausalPrismBoostTest );
	RUN_SUBTEST( CausalPrismSliceBalanceTest );
	RUN_SUBTEST( CausalPrismReleaseTest );
	return 0;
}
