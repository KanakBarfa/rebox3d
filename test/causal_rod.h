// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>

// Exact 1+1 characteristic prototype. The time coordinate is ct; velocities are v/c.
// The rod is initially at rest on [0, length]. A piston starts at the left end at ct=0
// and moves at a prescribed constant speed. The right end is free.
typedef struct r3CausalRod
{
	double length;
	double restEnergyPerLength;
	double pistonBeta;
} r3CausalRod;

typedef struct r3RodSpan
{
	double left, right;
	double beta;
	double compression; // Proper material density divided by the relaxed density.
} r3RodSpan;

typedef struct r3RodSlice
{
	r3RodSpan spans[2];
	int count;
} r3RodSlice;

typedef struct r3RodIntegral
{
	double energy;
	double momentumTimesC;
	double materialLength;
	// Sum of local excess rest energy over relaxed material on the chosen slice.
	double restFrameStrainEnergy;
} r3RodIntegral;

// Build a lab-time slice with ct' = gamma (ct + boost * x), up to the first return
// of the reflected wave. With the piston at rest, the relaxed state persists.
bool r3SliceCausalRod( r3CausalRod rod, double labCT, double boost, r3RodSlice* slice );

// Integrate the stress-energy tensor and material current on that slice.
r3RodIntegral r3IntegrateCausalRod( r3CausalRod rod, const r3RodSlice* slice );

// Identical relaxed rods meet head-on at ct=x=0 in their COM frame. The piston
// parameter gives each incoming speed. Output is in global left-to-right coordinates.
bool r3SliceRodCollision( r3CausalRod rod, double labCT, double boost, r3RodSlice* left,
						  r3RodSlice* right );

typedef struct r3RodPulse
{
	double width;
	double peakRapidity;
	double soundSpeed; // In units of c.
	double restEnergyPerLength;
} r3RodPulse;

typedef struct r3RodMaterialState
{
	double compression;
	double beta;
	double properEnergyDensity;
	double pressure;
} r3RodMaterialState;

// A smooth right-going simple wave initialized on ct=0 in the material reference
// frame. Returns false before initialization or beyond a safe pre-shock horizon.
bool r3SampleRodPulse( r3RodPulse pulse, double ct, double x, double boost,
					   r3RodMaterialState* state );

typedef struct r3RodStressEnergy
{
	double energyDensity;
	double momentumDensityTimesC;
	double longitudinalStress;
} r3RodStressEnergy;

// T00, T01, and T11 in lab coordinates, using the same ct convention as the rod.
r3RodStressEnergy r3GetRodStressEnergy( r3RodMaterialState state );
