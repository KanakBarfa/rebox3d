// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>

typedef struct r3BarNode
{
	double displacement[3];
	double velocity[3]; // Staggered half a step behind displacement.
	double force[3];
} r3BarNode;

typedef struct r3BarBond
{
	int a, b;
	double direction[3];
} r3BarBond;

typedef struct r3CausalBar
{
	r3BarNode* nodes;
	r3BarBond* bonds;
	int size[3];
	int nodeCount;
	int bondCount;
	double step;
	double mass;
	double stiffness;
} r3CausalBar;

typedef struct r3BarBalance
{
	double momentum[3];
	double energy;
} r3BarBalance;

// Fixed material rest frame, linear strain, unit rest density.
bool r3CreateCausalBar( r3CausalBar* bar, int nx, int ny, int nz, double spacing, double step,
						double lightSpeed, double stiffness );
void r3DestroyCausalBar( r3CausalBar* bar );
int r3BarIndex( const r3CausalBar* bar, int x, int y, int z );

// Apply an impulse at one node during this kick. Returns the discrete work.
double r3StepCausalBar( r3CausalBar* bar, int loadNode, const double impulse[3] );
r3BarBalance r3GetBarBalance( const r3CausalBar* bar );
