// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_rod.h"

#include <math.h>

static double r3RodBoostBeta( double beta, double boost )
{
	return ( beta + boost ) / ( 1.0 + beta * boost );
}

static void r3AppendRodSpan( r3RodSlice* slice, double left, double right, double beta,
							 double compression )
{
	if ( left < right )
	{
		slice->spans[slice->count++] = (r3RodSpan){ left, right, beta, compression };
	}
}

static bool r3SliceDrivenRod( r3CausalRod rod, double labCT, double boost, bool releasePiston,
							  r3RodSlice* slice )
{
	*slice = (r3RodSlice){ 0 };
	if ( !isfinite( rod.length ) || rod.length <= 0.0 || !isfinite( rod.restEnergyPerLength ) ||
		 rod.restEnergyPerLength <= 0.0 || !isfinite( labCT ) || !( fabs( boost ) < 1.0 ) ||
		 !( 0.0 <= rod.pistonBeta && rod.pistonBeta < 1.0 ) )
	{
		return false;
	}

	double piston = rod.pistonBeta;
	double gamma = 1.0 / sqrt( ( 1.0 - boost ) * ( 1.0 + boost ) );
	if ( piston == 0.0 )
	{
		double left = boost * labCT;
		r3AppendRodSpan( slice, left, left + rod.length / gamma, boost, 1.0 );
		return true;
	}

	double turnaroundCT = 2.0 * rod.length / ( 1.0 + piston );
	double labReturn = gamma * ( 1.0 + boost * piston ) * turnaroundCT;
	if ( !isfinite( labReturn ) || ( !releasePiston && labCT >= labReturn ) )
	{
		return false;
	}

	// The relaxed material label has characteristic derivatives (1/2, 1/2).
	// The piston prescribes their ratio (1 + beta)/(1 - beta). At the free
	// end the returning derivative makes their product 1/4, i.e. zero stress.
	double compression = sqrt( ( 1.0 + piston ) / ( 1.0 - piston ) );
	double releasedBeta = ( 2.0 * piston ) / ( 1.0 + piston * piston );
	double labPiston = r3RodBoostBeta( piston, boost );
	double labReleased = r3RodBoostBeta( releasedBeta, boost );
	if ( !( fabs( labPiston ) < 1.0 && fabs( labReleased ) < 1.0 ) )
	{
		return false;
	}

	// The piston and the free end change worldline at the launch and reflection events.
	double left = ( labCT < 0.0 ? boost : labPiston ) * labCT;
	double reflection = gamma * ( 1.0 + boost ) * rod.length;
	if ( labCT < reflection )
	{
		double right = rod.length / gamma + boost * labCT;
		double front = fmax( left, fmin( labCT, right ) );
		r3AppendRodSpan( slice, left, front, labPiston, compression );
		r3AppendRodSpan( slice, front, right, boost, 1.0 );
	}
	else
	{
		double right = reflection + labReleased * ( labCT - reflection );
		if ( labCT >= labReturn )
		{
			// Once the release front reaches the interface, the now traction-free
			// material separates. The released state continues on both endpoints.
			left = labPiston * labReturn + labReleased * ( labCT - labReturn );
			r3AppendRodSpan( slice, left, right, labReleased, 1.0 );
		}
		else
		{
			double front = fmax( left, fmin( reflection - ( labCT - reflection ), right ) );
			r3AppendRodSpan( slice, left, front, labPiston, compression );
			r3AppendRodSpan( slice, front, right, labReleased, 1.0 );
		}
	}
	return true;
}

bool r3SliceCausalRod( r3CausalRod rod, double labCT, double boost, r3RodSlice* slice )
{
	return r3SliceDrivenRod( rod, labCT, boost, false, slice );
}

bool r3SliceRodCollision( r3CausalRod rod, double labCT, double boost, r3RodSlice* left,
						  r3RodSlice* right )
{
	if ( !( 0.0 < rod.pistonBeta && rod.pistonBeta < 1.0 && fabs( boost ) < 1.0 ) )
	{
		return false;
	}

	// Face symmetry makes the interface a stationary material boundary in the
	// COM frame during contact. Equal pressure on the two sides supplies the
	// reaction locally. Use each upstream rest frame with its axis pointing outward.
	double rightBoost = r3RodBoostBeta( -rod.pistonBeta, boost );
	double leftBoost = r3RodBoostBeta( -rod.pistonBeta, -boost );
	r3RodSlice outward;
	if ( !r3SliceDrivenRod( rod, labCT, rightBoost, true, right ) ||
		 !r3SliceDrivenRod( rod, labCT, leftBoost, true, &outward ) )
	{
		return false;
	}

	*left = (r3RodSlice){ 0 };
	for ( int i = outward.count - 1; i >= 0; --i )
	{
		r3RodSpan span = outward.spans[i];
		r3AppendRodSpan( left, -span.right, -span.left, -span.beta, span.compression );
	}
	return true;
}

r3RodStressEnergy r3GetRodStressEnergy( r3RodMaterialState state )
{
	double beta = state.beta;
	double boostedEnthalpy =
		( state.properEnergyDensity + state.pressure ) / ( ( 1.0 - beta ) * ( 1.0 + beta ) );
	return (r3RodStressEnergy){
		boostedEnthalpy - state.pressure,
		boostedEnthalpy * beta,
		boostedEnthalpy * beta * beta + state.pressure,
	};
}

r3RodIntegral r3IntegrateCausalRod( r3CausalRod rod, const r3RodSlice* slice )
{
	r3RodIntegral result = { 0 };
	for ( int i = 0; i < slice->count; ++i )
	{
		r3RodSpan span = slice->spans[i];
		double width = span.right - span.left;
		double pressure =
			0.5 * rod.restEnergyPerLength * ( span.compression * span.compression - 1.0 );
		r3RodMaterialState material = { span.compression, span.beta,
										rod.restEnergyPerLength + pressure, pressure };
		r3RodStressEnergy stress = r3GetRodStressEnergy( material );
		double inverseGammaSquared = ( 1.0 - span.beta ) * ( 1.0 + span.beta );
		result.energy += width * stress.energyDensity;
		result.momentumTimesC += width * stress.momentumDensityTimesC;
		double properWidth = width / sqrt( inverseGammaSquared );
		double strain = span.compression - 1.0;
		result.materialLength += properWidth * span.compression;
		result.restFrameStrainEnergy +=
			0.5 * rod.restEnergyPerLength * properWidth * strain * strain;
	}
	return result;
}

// Compact C^3 data: both outgoing characteristics and their first derivatives
// match the relaxed material at the edges.
static double r3RodInitialRapidity( r3RodPulse pulse, double label )
{
	double sine = sin( 3.14159265358979323846 * label / pulse.width );
	double square = sine * sine;
	return pulse.peakRapidity * square * square;
}

bool r3SampleRodPulse( r3RodPulse pulse, double ct, double x, double boost,
					   r3RodMaterialState* state )
{
	double s = pulse.soundSpeed;
	if ( !( 0.0 < s && s < 1.0 && fabs( boost ) < 1.0 ) || !isfinite( ct ) || !isfinite( x ) ||
		 !isfinite( pulse.width ) || pulse.width <= 0.0 || !isfinite( pulse.peakRapidity ) ||
		 !isfinite( pulse.restEnergyPerLength ) || pulse.restEnergyPerLength <= 0.0 )
	{
		return false;
	}

	double gamma = 1.0 / sqrt( ( 1.0 - boost ) * ( 1.0 + boost ) );
	double t = gamma * ( ct - boost * x );
	double position = gamma * ( x - boost * ct );
	// d tanh(eta + atanh(s))/da is bounded by |d eta/da|, so this
	// conservative time limit keeps the characteristic map strictly ordered.
	double maxSlope = 4.0 * 3.14159265358979323846 * fabs( pulse.peakRapidity ) / pulse.width;
	if ( !isfinite( t ) || !isfinite( position ) || t < 0.0 || !( t * maxSlope < 1.0 ) )
	{
		return false;
	}

	double eta = 0.0;
	if ( s * t < position && position < pulse.width + s * t )
	{
		// Every candidate label lies in the intersection of the support and the
		// past light cone on the initial slice. No stencil or remap couples the exterior.
		double lower = fmax( 0.0, position - t );
		double upper = fmin( pulse.width, position + t );
		double soundRapidity = atanh( s );
		for ( int i = 0; i < 56 && lower < upper; ++i )
		{
			double mid = lower + 0.5 * ( upper - lower );
			double speed = tanh( r3RodInitialRapidity( pulse, mid ) + soundRapidity );
			if ( mid + speed * t < position )
			{
				lower = mid;
			}
			else
			{
				upper = mid;
			}
		}
		eta = r3RodInitialRapidity( pulse, lower + 0.5 * ( upper - lower ) );
	}

	// The left-going invariant eta - s log(n) stays at its relaxed value.
	double logCompression = eta / s;
	double compression = exp( logCompression );
	double change =
		pulse.restEnergyPerLength * expm1( ( 1.0 + s * s ) * logCompression ) / ( 1.0 + s * s );
	double energy = pulse.restEnergyPerLength + change;
	if ( !isfinite( energy ) || !( energy > 0.0 && compression > 0.0 ) )
	{
		return false;
	}
	*state = (r3RodMaterialState){ compression, r3RodBoostBeta( tanh( eta ), boost ), energy,
								   s * s * change };
	return true;
}
