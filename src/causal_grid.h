// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/causal.h"

typedef struct r3GridConserved
{
	double energy;		// T00 divided by relaxed energy density.
	double momentum[3]; // T0i divided by relaxed energy density.
	double gradient[3][3];
} r3GridConserved;

typedef struct r3GridPrimitive
{
	double beta[3];
	double stress[3][3];
	double materialFlux[3];
	double properDensity, properEnergy;
} r3GridPrimitive;

bool r3SetGridFields( const r3ElasticGridCell* cell, r3GridConserved* conserved,
					  r3GridPrimitive* field );
bool r3RecoverGridFields( const r3GridConserved* cell, r3GridPrimitive* field );
