// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/causal.h"

typedef struct r3BlockCell
{
	double center[3];
	double deformation[3][3]; // Derivative of lab position with respect to reference labels.
	double balance[4];		  // Four-momentum density times c per unit reference volume.
	double beta[3];
	double flux[3][4];
} r3BlockCell;

struct r3ElasticBlock
{
	r3BlockCell* current;
	r3BlockCell* next;
	const r3ElasticBlockPair* pair;
	int size[3];
	int count;
	uint64_t steps;
	double spacing;
	double step;
	double density;
};

typedef struct r3BlockFaceFlux
{
	double balance[4]; // Outward flux per unit reference area in the cell's coordinates.
	double velocity[3];
} r3BlockFaceFlux;

bool r3InitializeBlockVelocity( r3BlockCell* cell, const double beta[3] );
bool r3PrepareElasticBoundaryStep( r3ElasticBlock* block, const r3BlockFaceFlux* faceFluxes[6] );
void r3PublishBlockStep( r3ElasticBlock* block );
bool r3BlockInCone( const double old[3], const double next[3], double ct );
void r3BlockAreaVector( const double deformation[3][3], int axis, double area[3] );
