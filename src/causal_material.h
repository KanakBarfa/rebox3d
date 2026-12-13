// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>

// The relaxed rapidities associated with the two incoming characteristics
// bracket the rapidity at which the two proper normal stresses are equal.
double r3MatchElasticTraction( double leftEta, double rightEta, double leftRho, double rightRho );

typedef struct r3CausalBoost
{
	double gamma;
	double longitudinalFactor;
	double beta[3];
} r3CausalBoost;

bool r3MakeCausalBoost( const double beta[3], r3CausalBoost* boost );
bool r3GetCausalReferenceEvent( const r3CausalBoost* boost, const double lab[4],
								double reference[4] );
void r3BoostLabelGradients( const r3CausalBoost* boost, double gradients[3][4] );
