// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_material.h"

#include "rebox3d/causal.h"

#include <math.h>

static bool r3FactorMaterialMatrix( double matrix[3][3], double lower[3][3], double* sqrtDet )
{
	*sqrtDet = 1.0;
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j <= i; ++j )
		{
			double value = matrix[i][j];
			for ( int k = 0; k < j; ++k )
			{
				value -= lower[i][k] * lower[j][k];
			}
			if ( i == j )
			{
				if ( !( value > 0.0 && isfinite( value ) ) )
				{
					return false;
				}
				lower[i][i] = sqrt( value );
				*sqrtDet *= lower[i][i];
			}
			else
			{
				lower[i][j] = value / lower[j][j];
			}
		}
	}
	return isfinite( *sqrtDet ) && *sqrtDet > 0.0;
}

bool r3EvaluateElasticState( double relaxedEnergyDensity, const double labelGradient[3][4],
							 r3ElasticState* state )
{
	if ( !( isfinite( relaxedEnergyDensity ) && relaxedEnergyDensity > 0.0 ) ||
		 labelGradient == NULL || state == NULL )
	{
		return false;
	}

	const double metric[4] = { -1.0, 1.0, 1.0, 1.0 };
	double raised[3][4];
	for ( int i = 0; i < 3; ++i )
	{
		for ( int mu = 0; mu < 4; ++mu )
		{
			raised[i][mu] = metric[mu] * labelGradient[i][mu];
		}
	}

	// B is the Gram matrix of the label gradients. Positive definiteness
	// ensures their common kernel is a timelike material worldline.
	double gram[3][3] = { 0 };
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j <= i; ++j )
		{
			for ( int mu = 0; mu < 4; ++mu )
			{
				gram[i][j] += raised[i][mu] * labelGradient[j][mu];
			}
		}
	}

	double lower[3][3];
	r3ElasticState result;
	if ( !r3FactorMaterialMatrix( gram, lower, &result.properMaterialDensityRatio ) )
	{
		return false;
	}
	for ( int i = 0; i < 3; ++i )
	{
		gram[i][i] += 1.0;
	}

	double sqrtDet;
	if ( !r3FactorMaterialMatrix( gram, lower, &sqrtDet ) )
	{
		return false;
	}

	// rho = rho0 det(I+B)/8. Differentiate with respect to the metric:
	// T^uv = rho (2 d^u Z^T (I+B)^-1 d^v Z - g^uv).
	double rho = ( relaxedEnergyDensity * 0.125 * sqrtDet ) * sqrtDet;
	if ( !( isfinite( rho ) && rho > 0.0 ) )
	{
		return false;
	}
	result.properEnergyDensity = rho;

	// Solve the triangular system once for each coordinate. The product of
	// the transformed gradients gives the inverse quadratic form directly.
	double solved[3][4];
	for ( int i = 0; i < 3; ++i )
	{
		for ( int mu = 0; mu < 4; ++mu )
		{
			double value = raised[i][mu];
			for ( int j = 0; j < i; ++j )
			{
				value -= lower[i][j] * solved[j][mu];
			}
			solved[i][mu] = value / lower[i][i];
		}
	}
	for ( int mu = 0; mu < 4; ++mu )
	{
		for ( int nu = 0; nu <= mu; ++nu )
		{
			double value = mu == nu ? -metric[mu] : 0.0;
			for ( int i = 0; i < 3; ++i )
			{
				value += 2.0 * solved[i][mu] * solved[i][nu];
			}
			double stress = rho * value;
			if ( !isfinite( stress ) )
			{
				return false;
			}
			result.stressEnergy[mu][nu] = stress;
			result.stressEnergy[nu][mu] = stress;
		}
	}

	*state = result;
	return true;
}

double r3MatchElasticTraction( double leftEta, double rightEta, double leftRho, double rightRho )
{
	if ( leftRho == rightRho || leftEta == rightEta )
	{
		return 0.5 * ( leftEta + rightEta );
	}
	double minEta = fmin( leftEta, rightEta );
	double maxEta = fmax( leftEta, rightEta );
	double scale = fmax( leftRho, rightRho );
	double leftWeight = leftRho / scale;
	double rightWeight = rightRho / scale;
	for ( int i = 0; i < 64; ++i )
	{
		double eta = minEta + 0.5 * ( maxEta - minEta );
		if ( eta == minEta || eta == maxEta )
		{
			break;
		}
		double leftPressure = leftWeight * expm1( 2.0 * ( leftEta - eta ) );
		double rightPressure = rightWeight * expm1( 2.0 * ( eta - rightEta ) );
		if ( leftPressure > rightPressure )
		{
			minEta = eta;
		}
		else
		{
			maxEta = eta;
		}
	}
	return minEta + 0.5 * ( maxEta - minEta );
}

bool r3MakeCausalBoost( const double beta[3], r3CausalBoost* boost )
{
	if ( beta == NULL )
	{
		return false;
	}
	double squared = beta[0] * beta[0] + beta[1] * beta[1] + beta[2] * beta[2];
	if ( !( squared < 1.0 ) )
	{
		return false;
	}
	double gamma = 1.0 / sqrt( 1.0 - squared );
	*boost = (r3CausalBoost){
		gamma, gamma * ( gamma / ( gamma + 1.0 ) ), { beta[0], beta[1], beta[2] } };
	return true;
}

bool r3GetCausalReferenceEvent( const r3CausalBoost* boost, const double lab[4],
								double reference[4] )
{
	if ( lab == NULL )
	{
		return false;
	}
	double projection = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		projection += boost->beta[i] * lab[i + 1];
	}
	reference[0] = boost->gamma * ( lab[0] - projection );
	for ( int i = 0; i < 3; ++i )
	{
		reference[i + 1] =
			lab[i + 1] +
			( boost->longitudinalFactor * projection - boost->gamma * lab[0] ) * boost->beta[i];
	}
	return isfinite( reference[0] ) && isfinite( reference[1] ) && isfinite( reference[2] ) &&
		   isfinite( reference[3] );
}

void r3BoostLabelGradients( const r3CausalBoost* boost, double gradients[3][4] )
{
	for ( int j = 0; j < 3; ++j )
	{
		double temporal = gradients[j][0];
		double spatial = boost->beta[0] * gradients[j][1] + boost->beta[1] * gradients[j][2] +
						 boost->beta[2] * gradients[j][3];
		gradients[j][0] = boost->gamma * ( temporal - spatial );
		for ( int k = 0; k < 3; ++k )
		{
			gradients[j][k + 1] +=
				( boost->longitudinalFactor * spatial - boost->gamma * temporal ) * boost->beta[k];
		}
	}
}
