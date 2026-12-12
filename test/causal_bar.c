// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_bar.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int r3BarIndex( const r3CausalBar* bar, int x, int y, int z )
{
	return ( x * bar->size[1] + y ) * bar->size[2] + z;
}

bool r3CreateCausalBar( r3CausalBar* bar, int nx, int ny, int nz, double spacing, double step,
						double lightSpeed, double stiffness )
{
	// Nine forward bonds per node. Face diagonals provide resistance to shear.
	static const int offsets[][3] = { { 1, 0, 0 },	{ 0, 1, 0 },  { 0, 0, 1 },
									  { 1, 1, 0 },	{ 1, -1, 0 }, { 1, 0, 1 },
									  { 1, 0, -1 }, { 0, 1, 1 },  { 0, 1, -1 } };
	enum
	{
		bondLimit = sizeof( offsets ) / sizeof( offsets[0] )
	};

	*bar = (r3CausalBar){ 0 };
	// The small test grids use signed indices. Bound sizes before multiplying.
	if ( nx < 2 || ny < 2 || nz < 2 || nx > 128 || ny > 128 || nz > 128 )
	{
		return false;
	}
	double mass = spacing * spacing * spacing;
	double longestBond = sqrt( 2.0 ) * spacing;
	// Forces read integer-time displacements and update velocity half a step later.
	// Budget that half-step for the longest spatial dependency.
	// Each node can touch 18 bonds. The squared maximum normal frequency is
	// bounded by 36*k/m. Leapfrog requires dt*omega < 2.
	if ( !( isfinite( mass ) && mass > 0.0 && isfinite( stiffness ) && stiffness > 0.0 &&
			isfinite( lightSpeed ) && lightSpeed > 0.0 && isfinite( step ) && step > 0.0 &&
			longestBond <= lightSpeed * ( 0.5 * step ) &&
			36.0 * stiffness / mass * step * step < 4.0 ) )
	{
		return false;
	}

	int nodeCount = nx * ny * nz;
	bar->nodes = calloc( (size_t)nodeCount, sizeof( r3BarNode ) );
	bar->bonds = calloc( (size_t)nodeCount * bondLimit, sizeof( r3BarBond ) );
	if ( bar->nodes == NULL || bar->bonds == NULL )
	{
		r3DestroyCausalBar( bar );
		return false;
	}

	bar->size[0] = nx;
	bar->size[1] = ny;
	bar->size[2] = nz;
	bar->nodeCount = nodeCount;
	bar->step = step;
	bar->mass = mass;
	bar->stiffness = stiffness;
	for ( int x = 0; x < nx; ++x )
	{
		for ( int y = 0; y < ny; ++y )
		{
			for ( int z = 0; z < nz; ++z )
			{
				int a = r3BarIndex( bar, x, y, z );
				for ( int i = 0; i < bondLimit; ++i )
				{
					const int* offset = offsets[i];
					int bx = x + offset[0];
					int by = y + offset[1];
					int bz = z + offset[2];
					if ( bx >= nx || by < 0 || by >= ny || bz < 0 || bz >= nz )
					{
						// Missing exterior bonds give a free boundary.
						continue;
					}
					r3BarBond* bond = bar->bonds + bar->bondCount++;
					bond->a = a;
					bond->b = r3BarIndex( bar, bx, by, bz );
					double length = sqrt( offset[0] * offset[0] + offset[1] * offset[1] +
										  offset[2] * offset[2] );
					for ( int k = 0; k < 3; ++k )
					{
						bond->direction[k] = offset[k] / length;
					}
				}
			}
		}
	}
	return true;
}

double r3StepCausalBar( r3CausalBar* bar, int loadNode, const double impulse[3] )
{
	for ( int i = 0; i < bar->nodeCount; ++i )
	{
		memset( bar->nodes[i].force, 0, sizeof( bar->nodes[i].force ) );
	}
	// Read every bond from the same displacement slice before either endpoint moves.
	for ( int i = 0; i < bar->bondCount; ++i )
	{
		const r3BarBond* bond = bar->bonds + i;
		r3BarNode* a = bar->nodes + bond->a;
		r3BarNode* b = bar->nodes + bond->b;
		double extension = 0.0;
		for ( int k = 0; k < 3; ++k )
		{
			extension += ( b->displacement[k] - a->displacement[k] ) * bond->direction[k];
		}
		for ( int k = 0; k < 3; ++k )
		{
			double force = bar->stiffness * extension * bond->direction[k];
			a->force[k] += force;
			b->force[k] -= force;
		}
	}

	double work = 0.0;
	for ( int i = 0; i < bar->nodeCount; ++i )
	{
		r3BarNode* node = bar->nodes + i;
		for ( int k = 0; k < 3; ++k )
		{
			double applied = i == loadNode ? impulse[k] : 0.0;
			double before = node->velocity[k];
			double after = before + ( bar->step * node->force[k] + applied ) / bar->mass;
			node->velocity[k] = after;
			node->displacement[k] += bar->step * after;
			work += applied * ( before + after ) * 0.5;
		}
	}
	return work;
}

r3BarBalance r3GetBarBalance( const r3CausalBar* bar )
{
	r3BarBalance balance = { 0 };
	for ( int i = 0; i < bar->nodeCount; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			double v = bar->nodes[i].velocity[k];
			balance.momentum[k] += bar->mass * v;
			balance.energy += 0.5 * bar->mass * v * v;
		}
	}
	// Leapfrog's exact discrete energy uses the product of bond extensions
	// on the two slices bracketing the stored half-step velocity.
	for ( int i = 0; i < bar->bondCount; ++i )
	{
		const r3BarBond* bond = bar->bonds + i;
		const r3BarNode* a = bar->nodes + bond->a;
		const r3BarNode* b = bar->nodes + bond->b;
		double extension = 0.0;
		double rate = 0.0;
		for ( int k = 0; k < 3; ++k )
		{
			extension += ( b->displacement[k] - a->displacement[k] ) * bond->direction[k];
			rate += ( b->velocity[k] - a->velocity[k] ) * bond->direction[k];
		}
		double previousExtension = extension - bar->step * rate;
		balance.energy += 0.5 * bar->stiffness * previousExtension * extension;
	}
	return balance;
}

void r3DestroyCausalBar( r3CausalBar* bar )
{
	free( bar->nodes );
	free( bar->bonds );
	*bar = (r3CausalBar){ 0 };
}
