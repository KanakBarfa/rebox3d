// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_material.h"

#include "rebox3d/causal.h"

#include <math.h>

typedef struct r3PrismSide
{
	double incoming;
	double contact;
	double released;
	double relaxedExtent;
	double compression;
	double reflection;
	double returnTime;
} r3PrismSide;

typedef struct r3PrismImpact
{
	r3PrismSide sides[2];
	double horizon;
} r3PrismImpact;

static bool r3PreparePrismImpact( const r3PrismImpactDef* def, r3PrismImpact* impact )
{
	if ( def == NULL || !( isfinite( def->width ) && def->width > 0.0 && isfinite( def->height ) &&
						   def->height > 0.0 && def->incomingBeta[0] > def->incomingBeta[1] ) )
	{
		return false;
	}
	for ( int i = 0; i < 2; ++i )
	{
		if ( !( fabs( def->incomingBeta[i] ) < 1.0 && isfinite( def->length[i] ) &&
				def->length[i] > 0.0 && isfinite( def->relaxedEnergyDensity[i] ) &&
				def->relaxedEnergyDensity[i] > 0.0 ) )
		{
			return false;
		}
	}

	// At first contact each incoming null invariant is fixed by the relaxed
	// material. In terms of rapidity eta, the compressions are exp(etaL-etaC)
	// and exp(etaC-etaR). Pressure matching is monotone in etaC.
	double leftEta = atanh( def->incomingBeta[0] );
	double rightEta = atanh( def->incomingBeta[1] );
	double contactEta = r3MatchElasticTraction( leftEta, rightEta, def->relaxedEnergyDensity[0],
												def->relaxedEnergyDensity[1] );

	for ( int i = 0; i < 2; ++i )
	{
		// Internally each side's coordinate increases away from the contact.
		double sign = i == 0 ? -1.0 : 1.0;
		double incomingEta = i == 0 ? -leftEta : rightEta;
		double boundaryEta = sign * contactEta;
		r3PrismSide side = {
			.incoming = sign * def->incomingBeta[i],
			.contact = tanh( boundaryEta ),
			.released = tanh( 2.0 * boundaryEta - incomingEta ),
			.relaxedExtent = def->length[i] / cosh( incomingEta ),
			.compression = exp( boundaryEta - incomingEta ),
			.reflection = def->length[i] * exp( incomingEta ),
		};
		side.returnTime = side.reflection / ( 0.5 * ( 1.0 + side.contact ) );
		if ( !( side.relaxedExtent > 0.0 && side.reflection > 0.0 && isfinite( side.returnTime ) &&
				fabs( side.released ) < 1.0 &&
				isfinite( def->relaxedEnergyDensity[i] * side.compression * side.compression ) ) )
		{
			return false;
		}
		impact->sides[i] = side;
	}

	double t0 = impact->sides[0].returnTime;
	double t1 = impact->sides[1].returnTime;
	impact->horizon = t0 == t1 ? INFINITY : fmin( t0, t1 );
	return true;
}

bool r3GetPrismImpactHorizon( const r3PrismImpactDef* def, double* horizon )
{
	r3PrismImpact impact;
	if ( horizon == NULL || !r3PreparePrismImpact( def, &impact ) )
	{
		return false;
	}
	*horizon = impact.horizon;
	return true;
}

static r3PrismRegion r3SamplePrismSide( const r3PrismSide* side, double ct, double outward,
										double* beta, double* compression )
{
	double inner = ( ct < 0.0 ? side->incoming : side->contact ) * ct;
	double outer;
	if ( ct >= side->reflection )
	{
		outer = side->reflection + side->released * ( ct - side->reflection );
	}
	else
	{
		outer = side->relaxedExtent + side->incoming * ct;
	}
	if ( ct > side->returnTime )
	{
		inner = side->contact * side->returnTime + side->released * ( ct - side->returnTime );
	}
	if ( outward < inner || outward > outer )
	{
		return r3_prismVacuum;
	}

	*compression = 1.0;
	if ( ct <= 0.0 || outward >= ct )
	{
		*beta = side->incoming;
		return r3_prismRelaxed;
	}
	if ( ct > side->returnTime ||
		 ( ct >= side->reflection && outward > 2.0 * side->reflection - ct ) )
	{
		*beta = side->released;
		return r3_prismReleased;
	}

	*beta = side->contact;
	*compression = side->compression;
	return r3_prismCompressed;
}

bool r3SamplePrismImpact( const r3PrismImpactDef* def, const double labEvent[4],
						  const double boost[3], r3PrismSample* sample )
{
	r3PrismImpact impact;
	if ( sample == NULL || labEvent == NULL || boost == NULL ||
		 !r3PreparePrismImpact( def, &impact ) )
	{
		return false;
	}

	double betaSquared = 0.0;
	double projection = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		betaSquared += boost[i] * boost[i];
		projection += boost[i] * labEvent[i + 1];
	}
	if ( !( betaSquared < 1.0 ) )
	{
		return false;
	}
	double gamma = 1.0 / sqrt( 1.0 - betaSquared );
	double longitudinalFactor = gamma * ( gamma / ( gamma + 1.0 ) );
	double reference[4] = { gamma * ( labEvent[0] - projection ) };
	for ( int i = 0; i < 3; ++i )
	{
		reference[i + 1] =
			labEvent[i + 1] + ( longitudinalFactor * projection - gamma * labEvent[0] ) * boost[i];
	}
	for ( int mu = 0; mu < 4; ++mu )
	{
		if ( !isfinite( reference[mu] ) )
		{
			return false;
		}
	}

	double ct = reference[0];
	if ( ct > impact.horizon )
	{
		return false;
	}
	r3PrismSample result = { .region = r3_prismVacuum, .side = -1 };
	if ( fabs( reference[2] ) <= 0.5 * def->width && fabs( reference[3] ) <= 0.5 * def->height )
	{
		for ( int i = 0; i < 2; ++i )
		{
			double sign = i == 0 ? -1.0 : 1.0;
			double beta, compression;
			r3PrismRegion region =
				r3SamplePrismSide( impact.sides + i, ct, sign * reference[1], &beta, &compression );
			if ( region == r3_prismVacuum )
			{
				continue;
			}

			// In the reference frame dZ = (-n gamma v, n gamma, 0, 0)
			// for the axial label. Transform every covector with the inverse
			// coordinate Jacobian before evaluating the lab stress-energy.
			beta *= sign;
			double axial = compression / sqrt( ( 1.0 - beta ) * ( 1.0 + beta ) );
			double gradients[3][4] = { { -axial * beta, axial }, { 0, 0, 1 }, { 0, 0, 0, 1 } };
			for ( int j = 0; j < 3; ++j )
			{
				double temporal = gradients[j][0];
				double spatial = boost[0] * gradients[j][1] + boost[1] * gradients[j][2] +
								 boost[2] * gradients[j][3];
				gradients[j][0] = gamma * ( temporal - spatial );
				for ( int k = 0; k < 3; ++k )
				{
					gradients[j][k + 1] +=
						( longitudinalFactor * spatial - gamma * temporal ) * boost[k];
				}
			}
			if ( !r3EvaluateElasticState( def->relaxedEnergyDensity[i],
										  (const double ( * )[4])gradients, &result.material ) )
			{
				return false;
			}
			result.region = region;
			result.side = i;
			break;
		}
	}

	*sample = result;
	return true;
}
