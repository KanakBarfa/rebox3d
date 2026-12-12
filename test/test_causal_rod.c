// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_rod.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"

static const r3CausalRod rod = { .length = 2.0, .restEnergyPerLength = 3.0, .pistonBeta = 0.25 };

static const r3RodSpan* RodSpanAt( const r3RodSlice* slice, double x )
{
	for ( int i = 0; i < slice->count; ++i )
	{
		if ( slice->spans[i].left <= x && x <= slice->spans[i].right )
		{
			return slice->spans + i;
		}
	}
	return NULL;
}

static int CausalRodWavefrontTest( void )
{
	const double boosts[] = { -0.6, 0.0, 0.6 };
	double length = rod.length;
	double piston = rod.pistonBeta;
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double boost = boosts[i];
		double gamma = 1.0 / sqrt( 1.0 - boost * boost );
		double reflection = gamma * ( 1.0 + boost ) * length;

		r3RodSlice slice;
		double before = 0.75 * reflection;
		double after = 1.1 * reflection;
		ENSURE( r3SliceCausalRod( rod, before, boost, &slice ) && slice.count == 2 );
		ENSURE_SMALL( slice.spans[0].right - before, 1e-12 );
		ENSURE_SMALL( slice.spans[1].beta - boost, 1e-12 );
		ENSURE( r3SliceCausalRod( rod, reflection, boost, &slice ) && slice.count == 1 );
		ENSURE_SMALL( slice.spans[0].right - reflection, 1e-12 );
		ENSURE( r3SliceCausalRod( rod, after, boost, &slice ) && slice.count == 2 );
		ENSURE_SMALL( slice.spans[0].right - ( 2.0 * reflection - after ), 1e-12 );
		ENSURE_SMALL( slice.spans[1].compression - 1.0, 1e-12 );

		// Sample the same interior events in each frame. The control and the loaded
		// rod agree before the first null front reaches the sample.
		double x = 0.65 * length;
		const double times[] = { 0.60 * length, 0.70 * length, 0.97 * length, 1.30 * length,
								 1.40 * length };
		double released = 2.0 * piston / ( 1.0 + piston * piston );
		const double expectedVelocity[] = { 0, piston, piston, piston, released };
		const double expectedCompression[] = { 1.0, sqrt( 5.0 / 3.0 ), sqrt( 5.0 / 3.0 ),
											   sqrt( 5.0 / 3.0 ), 1.0 };
		for ( int j = 0; j < ARRAY_COUNT( times ); ++j )
		{
			double labX = gamma * ( x + boost * times[j] );
			double labCT = gamma * ( times[j] + boost * x );
			ENSURE( r3SliceCausalRod( rod, labCT, boost, &slice ) );
			const r3RodSpan* span = RodSpanAt( &slice, labX );
			ENSURE( span != NULL );
			double beta = ( span->beta - boost ) / ( 1.0 - span->beta * boost );
			ENSURE_SMALL( beta - expectedVelocity[j], 1e-12 );
			ENSURE_SMALL( span->compression - expectedCompression[j], 1e-12 );
			if ( j == 0 )
			{
				r3CausalRod control = rod;
				control.pistonBeta = 0.0;
				r3RodSlice relaxed;
				ENSURE( r3SliceCausalRod( control, labCT, boost, &relaxed ) );
				const r3RodSpan* quiet = RodSpanAt( &relaxed, labX );
				ENSURE( quiet != NULL && quiet->beta == span->beta &&
						quiet->compression == span->compression );
			}
		}
	}
	return 0;
}

static int CausalRodBoundaryBalanceTest( void )
{
	const double boosts[] = { -0.6, 0.0, 0.6 };
	const double piston = rod.pistonBeta;
	const double relaxedEnergy = rod.length * rod.restEnergyPerLength;
	const double pressure = rod.restEnergyPerLength * piston / ( 1.0 - piston );
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double boost = boosts[i];
		double gamma = 1.0 / sqrt( 1.0 - boost * boost );
		// These cuts pass the launch and the reflection. The ledger uses the
		// piston event on each slice and the free end carries zero boundary traction.
		double reflectionCT = gamma * ( 1.0 + boost ) * rod.length;
		double returnCT = gamma * ( 1.0 + boost * piston ) * 2.0 * rod.length / ( 1.0 + piston );
		const double times[] = { -0.1 * rod.length, 0.0, 0.5 * reflectionCT, reflectionCT,
								 0.5 * ( reflectionCT + returnCT ) };
		for ( int j = 0; j < ARRAY_COUNT( times ); ++j )
		{
			double labCT = times[j];
			r3RodSlice slice;
			ENSURE( r3SliceCausalRod( rod, labCT, boost, &slice ) );
			r3RodIntegral actual = r3IntegrateCausalRod( rod, &slice );
			double pistonCT = fmax( 0.0, labCT / ( gamma * ( 1.0 + boost * piston ) ) );
			double impulseTimesC = pistonCT * pressure;
			double work = piston * impulseTimesC;
			double expectedEnergy = gamma * ( relaxedEnergy + work + boost * impulseTimesC );
			double expectedMomentum = gamma * ( impulseTimesC + boost * ( relaxedEnergy + work ) );
			ENSURE_SMALL( actual.energy - expectedEnergy, 1e-11 );
			ENSURE_SMALL( actual.momentumTimesC - expectedMomentum, 1e-11 );
			ENSURE_SMALL( actual.materialLength - rod.length, 1e-12 );
			if ( j <= 1 )
			{
				ENSURE( actual.restFrameStrainEnergy == 0.0 );
			}
			else
			{
				ENSURE( actual.restFrameStrainEnergy > 0.0 );
			}
		}
		r3RodSlice pastReturn;
		ENSURE( !r3SliceCausalRod( rod, returnCT + 0.01, boost, &pastReturn ) );
	}
	return 0;
}

static int RodContactTest( void )
{
	const double boosts[] = { -0.6, 0.0, 0.6 };
	double v = rod.pistonBeta;
	double energyCOM = 2.0 * rod.restEnergyPerLength * rod.length / sqrt( 1.0 - v * v );
	double turnaround = 2.0 * rod.length * sqrt( ( 1.0 - v ) / ( 1.0 + v ) );
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double boost = boosts[i];
		double gamma = 1.0 / sqrt( 1.0 - boost * boost );
		double times[] = {
			-0.5, 0.0, 0.25, 1.0, 0.9 * gamma * turnaround, 1.1 * gamma * turnaround };
		for ( int j = 0; j < ARRAY_COUNT( times ); ++j )
		{
			double t = times[j];
			r3RodSlice left, right;
			ENSURE( r3SliceRodCollision( rod, t, boost, &left, &right ) );
			ENSURE( left.count > 0 && right.count > 0 );
			r3RodSpan a = left.spans[left.count - 1];
			r3RodSpan b = right.spans[0];
			if ( t > 0.0 && t < gamma * turnaround )
			{
				ENSURE_SMALL( a.right - b.left, 1e-12 );
				ENSURE_SMALL( b.left - boost * t, 1e-12 );
				ENSURE_SMALL( a.beta - b.beta, 1e-12 );
				ENSURE_SMALL( a.compression - b.compression, 1e-12 );
				ENSURE( b.compression > 1.0 );
			}
			else if ( t != 0.0 )
			{
				ENSURE( a.right < b.left );
				ENSURE( a.compression == 1.0 && b.compression == 1.0 );
			}
			r3RodIntegral p = r3IntegrateCausalRod( rod, &left );
			r3RodIntegral q = r3IntegrateCausalRod( rod, &right );
			ENSURE_SMALL( p.energy + q.energy - gamma * energyCOM, 1e-11 );
			ENSURE_SMALL( p.momentumTimesC + q.momentumTimesC - gamma * boost * energyCOM, 1e-11 );
			ENSURE_SMALL( p.materialLength - rod.length, 1e-12 );
			ENSURE_SMALL( q.materialLength - rod.length, 1e-12 );
		}

		// Both rods still have relaxed material outside the future light cone
		// of the contact even though the interface is exchanging momentum.
		double ct = 0.2;
		for ( int side = -1; side <= 1; side += 2 )
		{
			double x = side * 0.6;
			r3RodSlice left, right;
			ENSURE( r3SliceRodCollision( rod, gamma * ( ct + boost * x ), boost, &left, &right ) );
			const r3RodSpan* span =
				RodSpanAt( side < 0 ? &left : &right, gamma * ( x + boost * ct ) );
			ENSURE( span != NULL && span->compression == 1.0 );
			ENSURE_SMALL( ( span->beta - boost ) / ( 1.0 - span->beta * boost ) + side * v, 1e-12 );
		}
	}
	return 0;
}

static int SubluminalRodPulseTest( void )
{
	r3RodPulse pulse = {
		.width = 2.0, .peakRapidity = 0.12, .soundSpeed = 0.4, .restEnergyPerLength = 3.0 };
	const double boosts[] = { -0.6, 0.0, 0.6 };
	double s = pulse.soundSpeed;
	double t = 0.7;
	double crestBeta = tanh( pulse.peakRapidity );
	double crest = 0.5 * pulse.width + t * ( crestBeta + s ) / ( 1.0 + crestBeta * s );
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double b = boosts[i];
		double g = 1.0 / sqrt( 1.0 - b * b );
		const double positions[] = { s * t - 0.01, crest, s * t + pulse.width + 0.01 };
		for ( int j = 0; j < ARRAY_COUNT( positions ); ++j )
		{
			double x = positions[j];
			r3RodMaterialState state;
			ENSURE( r3SampleRodPulse( pulse, g * ( t + b * x ), g * ( x + b * t ), b, &state ) );
			if ( j == 1 )
			{
				ENSURE_SMALL( state.compression - exp( pulse.peakRapidity / s ), 1e-12 );
				ENSURE_SMALL( ( state.beta - b ) / ( 1.0 - state.beta * b ) - crestBeta, 1e-12 );
				ENSURE_SMALL( state.pressure -
								  s * s * ( state.properEnergyDensity - pulse.restEnergyPerLength ),
							  1e-12 );
			}
			else
			{
				ENSURE( state.compression == 1.0 && state.beta == b && state.pressure == 0.0 );
			}
		}
	}

	// Alter the Cauchy data entirely outside the event's backward light cone.
	// The exact and numerical domains of dependence both exclude this edit.
	r3RodMaterialState state;
	r3RodPulse distant = pulse;
	distant.width *= 2.0;
	double quietX = -0.2;
	for ( int i = 0; i < 2; ++i )
	{
		r3RodPulse input = i == 0 ? pulse : distant;
		ENSURE( r3SampleRodPulse( input, 0.1, quietX, 0.0, &state ) );
		ENSURE( state.compression == 1.0 && state.beta == 0.0 );
	}
	ENSURE( !r3SampleRodPulse( pulse, 2.0, 0.0, 0.0, &state ) );
	return 0;
}

static int IntegratePulseExcess( r3RodPulse pulse, double ct, double boost, int cellCount,
								 r3RodIntegral* integral )
{
	*integral = (r3RodIntegral){ 0 };
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	double frontSpeed = ( pulse.soundSpeed + boost ) / ( 1.0 + pulse.soundSpeed * boost );
	double left = frontSpeed * ct;
	double width = pulse.width / ( gamma * ( 1.0 + boost * pulse.soundSpeed ) );
	double dx = width / cellCount;
	r3RodStressEnergy background =
		r3GetRodStressEnergy( (r3RodMaterialState){ 1.0, boost, pulse.restEnergyPerLength, 0.0 } );
	for ( int i = 0; i < cellCount; ++i )
	{
		r3RodMaterialState state;
		ENSURE( r3SampleRodPulse( pulse, ct, left + ( i + 0.5 ) * dx, boost, &state ) );
		r3RodStressEnergy stress = r3GetRodStressEnergy( state );
		integral->energy += dx * ( stress.energyDensity - background.energyDensity );
		integral->momentumTimesC +=
			dx * ( stress.momentumDensityTimesC - background.momentumDensityTimesC );
		integral->materialLength +=
			dx * ( state.compression / sqrt( 1.0 - state.beta * state.beta ) - gamma );
	}
	return 0;
}

static int SubluminalRodBalanceTest( void )
{
	const r3RodPulse pulse = {
		.width = 2.0, .peakRapidity = 0.08, .soundSpeed = 0.4, .restEnergyPerLength = 3.0 };
	r3RodIntegral initial;
	ENSURE( IntegratePulseExcess( pulse, 0.0, 0.0, 1024, &initial ) == 0 );
	const double boosts[] = { -0.6, 0.0, 0.6 };
	for ( int i = 0; i < ARRAY_COUNT( boosts ); ++i )
	{
		double boost = boosts[i];
		double gamma = 1.0 / sqrt( 1.0 - boost * boost );
		double expectedEnergy = gamma * ( initial.energy + boost * initial.momentumTimesC );
		double expectedMomentum = gamma * ( initial.momentumTimesC + boost * initial.energy );
		double ct = gamma * ( 0.8 + boost * ( 0.5 * pulse.width + pulse.soundSpeed * 0.8 ) );
		double previousError = INFINITY;
		for ( int cells = 32; cells <= 256; cells *= 2 )
		{
			r3RodIntegral integral;
			ENSURE( IntegratePulseExcess( pulse, ct, boost, cells, &integral ) == 0 );
			double error = hypot( integral.energy - expectedEnergy,
								  integral.momentumTimesC - expectedMomentum );
			ENSURE( error <= fmax( previousError, 1e-10 ) );
			previousError = error;
			ENSURE_SMALL( integral.materialLength - initial.materialLength, 2e-7 );
		}
		ENSURE( previousError < 1e-8 );
	}
	return 0;
}

static int QuasiRigidPulseChainTest( void )
{
	const float dt = 1.0f / 1024.0f;
	for ( int trial = 0; trial < 2; ++trial )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.relativityMode = r3_relativitySpecial;
		def.relativityFallbackPolicy = r3_relativityFallbackStrict;
		def.gravityModel = r3_gravityModelOff;
		def.speedOfLight = 10.0;
		def.enableSleep = false;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId bodies[3];
		for ( int i = 0; i < ARRAY_COUNT( bodies ); ++i )
		{
			r3BodyDef body = r3DefaultBodyDef();
			body.type = r3_dynamicBody;
			body.position.x = i;
			bodies[i] = r3CreateBody( world, &body );
			r3Body_SetMassData( bodies[i], (r3MassData){ .mass = 1.0f } );
			if ( i > 0 )
			{
				r3DistanceJointDef joint = r3DefaultDistanceJointDef();
				joint.base.bodyIdA = bodies[i - 1];
				joint.base.bodyIdB = bodies[i];
				joint.length = 1.0f;
				r3CreateDistanceJoint( world, &joint );
			}
		}
		if ( trial == 1 )
		{
			r3Body_ApplyLinearImpulseToCenter( bodies[0], (r3Vec3){ -1.0f, 0, 0 }, true );
		}

		r3BodyId end = bodies[2];
		ENSURE( r3Body_GetMomentum( end ).x == 0.0f );
		ENSURE( dt < 2.0 / def.speedOfLight );
		r3World_Step( world, dt, 1 );
		float momentum = r3Body_GetMomentum( end ).x;
		// Characterize the existing quasi-rigid solver's same-step transmission.
		ENSURE( trial == 0 ? momentum == 0.0f : momentum < -0.1f );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

int CausalRodTest( void )
{
	RUN_SUBTEST( CausalRodWavefrontTest );
	RUN_SUBTEST( CausalRodBoundaryBalanceTest );
	RUN_SUBTEST( RodContactTest );
	RUN_SUBTEST( SubluminalRodPulseTest );
	RUN_SUBTEST( SubluminalRodBalanceTest );
	RUN_SUBTEST( QuasiRigidPulseChainTest );
	return 0;
}
