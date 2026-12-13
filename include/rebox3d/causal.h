// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"

/// Minkowski coordinates are (ct, x, y, z), signature (-,+,+,+).
/// T00 is energy density, T0i is momentum density times c, and Tij is stress.
typedef struct r3ElasticState
{
	double properEnergyDensity;
	double properMaterialDensityRatio;
	double stressEnergy[4][4];
} r3ElasticState;

/// Evaluate Brotas elastic material from the gradients of three material labels.
/// labelGradient[A][mu] is the derivative of label A with respect to coordinate mu.
/// Labels have units of length and coincide with Euclidean coordinates in
/// relaxed material. Returns false for invalid or degenerate material states.
R3_API bool r3EvaluateElasticState( double relaxedEnergyDensity, const double labelGradient[3][4],
									r3ElasticState* state );

/// Two relaxed, coextensive rectangular faces first meet at x=ct=0 in this
/// reference frame. Incoming motion is along x. The cross section is centered
/// on y=z=0. The material and lengths may differ by side (left=0, right=1).
typedef struct r3PrismImpactDef
{
	double length[2];
	double relaxedEnergyDensity[2];
	double incomingBeta[2];
	double width;
	double height;
} r3PrismImpactDef;

/// End of the supported reference-time interval in ct units. This is
/// the first reflected wave's return to the contact, or infinity if both
/// returns are simultaneous and the prisms separate. False for invalid data.
R3_API bool r3GetPrismImpactHorizon( const r3PrismImpactDef* def, double* horizon );

typedef enum r3PrismRegion
{
	r3_prismVacuum,
	r3_prismRelaxed,
	r3_prismCompressed,
	r3_prismReleased,
} r3PrismRegion;

typedef struct r3PrismSample
{
	r3PrismRegion region;
	int side; ///< -1 in vacuum, 0 for left material, 1 for right material.
	r3ElasticState material;
} r3PrismSample;

/// Sample an event in an inertial lab. The lab is related to the reference by
/// a positive active boost with the given 3-vector v/c and a common origin.
/// Values at internal discontinuities are taken on the incoming side of a
/// front. At the shared contact, the value from the left material is returned.
/// Returns false for invalid inputs or events outside the supported interval.
R3_API bool r3SamplePrismImpact( const r3PrismImpactDef* def, const double labEvent[4],
								 const double boost[3], r3PrismSample* sample );
