// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "core.h"

#include "rebox3d/causal.h"

#include <math.h>
#include <string.h>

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

struct r3ElasticGrid
{
	r3GridConserved* current;
	r3GridConserved* next;
	r3GridPrimitive* fields;
	r3GridPrimitive* nextFields;
	int size[3];
	int count;
	double spacing;
	double density;
	uint64_t steps;
};

// The relaxed longitudinal squared speed equals this fraction of Brotas
// solid. The remainder is pressureless material with the same labels.
static const double r3_elasticFraction = 1.0 / 64.0;
static const double r3_elasticMaxBetaSquared = 1.0 / 64.0;

static double r3GridDot( const double a[3], const double b[3] )
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static double r3GridDet( const double a[3][3] )
{
	return a[0][0] * ( a[1][1] * a[2][2] - a[1][2] * a[2][1] ) -
		   a[0][1] * ( a[1][0] * a[2][2] - a[1][2] * a[2][0] ) +
		   a[0][2] * ( a[1][0] * a[2][1] - a[1][1] * a[2][0] );
}

// Invert a symmetric positive definite 3x3 matrix. The allowed strain
// range keeps the matrices in this solver away from singularity.
static double r3GridInvert( double a[3][3], double inverse[3][3] )
{
	double cofactors[3][3] = {
		{ a[1][1] * a[2][2] - a[1][2] * a[1][2], a[0][2] * a[1][2] - a[0][1] * a[2][2],
		  a[0][1] * a[1][2] - a[0][2] * a[1][1] },
		{ 0, a[0][0] * a[2][2] - a[0][2] * a[0][2], a[0][1] * a[0][2] - a[0][0] * a[1][2] },
		{ 0, 0, a[0][0] * a[1][1] - a[0][1] * a[0][1] },
	};
	double det = r3GridDot( a[0], cofactors[0] );
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = i; j < 3; ++j )
		{
			inverse[i][j] = cofactors[i][j] / det;
			inverse[j][i] = inverse[i][j];
		}
	}
	return det;
}

typedef struct r3GridMaterial
{
	double spatialDensity;
	double zeroVelocityElasticEnergy; // Elastic energy evaluated at beta=0.
	double q[3][3];
} r3GridMaterial;

static bool r3PrepareGridMaterial( const double gradient[3][3], r3GridMaterial* material )
{
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			double error = gradient[i][j] - ( i == j ? 1.0 : 0.0 );
			if ( !( fabs( error ) <= 0.125 ) )
			{
				return false;
			}
		}
	}
	double c[3][3];
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = i; j < 3; ++j )
		{
			double value = i == j ? 1.0 : 0.0;
			for ( int k = 0; k < 3; ++k )
			{
				value += gradient[k][i] * gradient[k][j];
			}
			c[i][j] = value;
			c[j][i] = value;
		}
	}

	double inverse[3][3];
	double det = r3GridInvert( c, inverse );
	material->spatialDensity = r3GridDet( gradient );
	material->zeroVelocityElasticEnergy = r3_elasticFraction * det / 8.0;
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			material->q[i][j] = ( i == j ? 1.0 : 0.0 ) - inverse[i][j];
		}
	}
	return true;
}

static void r3FillGridFields( const r3GridConserved* cell, const r3GridMaterial* material,
							  double labDustEnergy, r3GridPrimitive* field )
{
	double betaSquared = r3GridDot( field->beta, field->beta );
	double inverseGamma = sqrt( 1.0 - betaSquared );
	double qv[3];
	for ( int i = 0; i < 3; ++i )
	{
		qv[i] = r3GridDot( material->q[i], field->beta );
		field->materialFlux[i] = r3GridDot( cell->gradient[i], field->beta );
	}

	double vmv = r3GridDot( field->beta, qv );
	double elastic = material->zeroVelocityElasticEnergy;
	field->properDensity = material->spatialDensity * inverseGamma;
	field->properEnergy = elastic * ( 1.0 - vmv ) + labDustEnergy * ( 1.0 - betaSquared );
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			field->stress[i][j] =
				2.0 * elastic * ( ( 1.0 - vmv ) * material->q[i][j] + qv[i] * qv[j] ) +
				labDustEnergy * field->beta[i] * field->beta[j] -
				( i == j ? elastic * ( 1.0 - vmv ) : 0.0 );
		}
	}
}

static bool r3RecoverGridFields( const r3GridConserved* cell, r3GridPrimitive* field )
{
	r3GridMaterial material;
	if ( !r3PrepareGridMaterial( cell->gradient, &material ) )
	{
		return false;
	}

	// The dust contribution to T00 is E minus the elastic contribution.
	// T0i = (2 E_elastic(beta=0) Q + E_dust I) v. The feedback
	// from velocity to the dust energy is quadratic and small here.
	double elastic = material.zeroVelocityElasticEnergy;
	double labDustEnergy = cell->energy - elastic;
	double betaSquared = 0.0;
	for ( int iteration = 0; iteration < 12; ++iteration )
	{
		if ( !( isfinite( labDustEnergy ) && labDustEnergy > 0.0 ) )
		{
			return false;
		}
		double lhs[3][3], inverse[3][3];
		for ( int i = 0; i < 3; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				lhs[i][j] = 2.0 * elastic * material.q[i][j] + ( i == j ? labDustEnergy : 0.0 );
			}
		}
		r3GridInvert( lhs, inverse );
		for ( int i = 0; i < 3; ++i )
		{
			field->beta[i] = r3GridDot( inverse[i], cell->momentum );
		}

		betaSquared = r3GridDot( field->beta, field->beta );
		if ( !( betaSquared < 0.02 ) )
		{
			return false;
		}
		double qv[3];
		for ( int i = 0; i < 3; ++i )
		{
			qv[i] = r3GridDot( material.q[i], field->beta );
		}
		double updated = cell->energy - elastic * ( 1.0 + r3GridDot( field->beta, qv ) );
		if ( updated == labDustEnergy )
		{
			break;
		}
		labDustEnergy = updated;
	}
	double normalDust = ( 1.0 - r3_elasticFraction ) * material.spatialDensity;
	double dustRatio = labDustEnergy * sqrt( 1.0 - betaSquared ) / normalDust;
	if ( betaSquared > r3_elasticMaxBetaSquared || !( fabs( dustRatio - 1.0 ) <= 0.125 ) )
	{
		return false;
	}
	r3FillGridFields( cell, &material, labDustEnergy, field );
	return true;
}

static int r3ElasticGridIndex( const r3ElasticGrid* grid, int x, int y, int z )
{
	return ( x * grid->size[1] + y ) * grid->size[2] + z;
}

static bool r3ElasticGridHasCell( const r3ElasticGrid* grid, int x, int y, int z )
{
	return grid != NULL && x >= 0 && x < grid->size[0] && y >= 0 && y < grid->size[1] && z >= 0 &&
		   z < grid->size[2];
}

r3ElasticGrid* r3CreateElasticGrid( int nx, int ny, int nz, double spacing,
									double relaxedEnergyDensity )
{
	if ( nx < 3 || ny < 3 || nz < 3 || nx > 128 || ny > 128 || nz > 128 ||
		 !( isfinite( spacing ) && spacing > 0.0 && isfinite( relaxedEnergyDensity ) &&
			relaxedEnergyDensity > 0.0 ) )
	{
		return NULL;
	}
	const int count = nx * ny * nz;
	r3ElasticGrid* grid = r3Alloc( sizeof( *grid ) );
	*grid = (r3ElasticGrid){
		.size = { nx, ny, nz },
		.count = count,
		.spacing = spacing,
		.density = relaxedEnergyDensity,
	};
	grid->current = r3Alloc( (size_t)count * sizeof( *grid->current ) );
	grid->next = r3Alloc( (size_t)count * sizeof( *grid->next ) );
	grid->fields = r3Alloc( (size_t)count * sizeof( *grid->fields ) );
	grid->nextFields = r3Alloc( (size_t)count * sizeof( *grid->nextFields ) );
	r3GridConserved relaxed = { .energy = 1.0, .gradient = { { 1 }, { 0, 1 }, { 0, 0, 1 } } };
	r3GridPrimitive rest;
	r3RecoverGridFields( &relaxed, &rest );
	for ( int i = 0; i < count; ++i )
	{
		grid->current[i] = relaxed;
		grid->fields[i] = rest;
	}
	return grid;
}

void r3DestroyElasticGrid( r3ElasticGrid* grid )
{
	if ( grid == NULL )
	{
		return;
	}
	r3Free( grid->current, (size_t)grid->count * sizeof( *grid->current ) );
	r3Free( grid->next, (size_t)grid->count * sizeof( *grid->next ) );
	r3Free( grid->fields, (size_t)grid->count * sizeof( *grid->fields ) );
	r3Free( grid->nextFields, (size_t)grid->count * sizeof( *grid->nextFields ) );
	r3Free( grid, sizeof( *grid ) );
}

bool r3ElasticGrid_SetCell( r3ElasticGrid* grid, int x, int y, int z,
							const r3ElasticGridCell* cell )
{
	if ( cell == NULL || !r3ElasticGridHasCell( grid, x, y, z ) || grid->steps != 0 )
	{
		return false;
	}

	r3GridMaterial material;
	double betaSquared = r3GridDot( cell->beta, cell->beta );
	if ( !( betaSquared <= r3_elasticMaxBetaSquared ) ||
		 !r3PrepareGridMaterial( cell->labelGradient, &material ) )
	{
		return false;
	}
	int index = r3ElasticGridIndex( grid, x, y, z );
	r3GridConserved* conserved = grid->current + index;
	r3GridPrimitive* field = grid->fields + index;
	double dustGamma =
		( 1.0 - r3_elasticFraction ) * material.spatialDensity / sqrt( 1.0 - betaSquared );
	for ( int i = 0; i < 3; ++i )
	{
		conserved->momentum[i] =
			2.0 * material.zeroVelocityElasticEnergy * r3GridDot( material.q[i], cell->beta ) +
			dustGamma * cell->beta[i];
	}
	memcpy( conserved->gradient, cell->labelGradient, sizeof( conserved->gradient ) );
	memcpy( field->beta, cell->beta, sizeof( field->beta ) );
	double vmv = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		vmv += cell->beta[i] * r3GridDot( material.q[i], cell->beta );
	}
	conserved->energy = material.zeroVelocityElasticEnergy * ( 1.0 + vmv ) + dustGamma;
	r3FillGridFields( conserved, &material, dustGamma, field );
	return true;
}

bool r3ElasticGrid_GetCell( const r3ElasticGrid* grid, int x, int y, int z, r3ElasticGridCell* cell,
							r3ElasticState* material )
{
	if ( !r3ElasticGridHasCell( grid, x, y, z ) || ( cell == NULL && material == NULL ) )
	{
		return false;
	}

	int index = r3ElasticGridIndex( grid, x, y, z );
	const r3GridConserved* conserved = grid->current + index;
	const r3GridPrimitive* field = grid->fields + index;
	if ( cell != NULL )
	{
		memcpy( cell->labelGradient, conserved->gradient, sizeof( cell->labelGradient ) );
		memcpy( cell->beta, field->beta, sizeof( cell->beta ) );
	}
	if ( material != NULL )
	{
		double rho = grid->density;
		material->properEnergyDensity = rho * field->properEnergy;
		material->properMaterialDensityRatio = field->properDensity;
		material->stressEnergy[0][0] = rho * conserved->energy;
		for ( int i = 0; i < 3; ++i )
		{
			material->stressEnergy[i + 1][0] = rho * conserved->momentum[i];
			material->stressEnergy[0][i + 1] = material->stressEnergy[i + 1][0];
			for ( int j = 0; j < 3; ++j )
			{
				material->stressEnergy[i + 1][j + 1] = rho * field->stress[i][j];
			}
		}
	}
	return true;
}

bool r3ElasticGrid_Step( r3ElasticGrid* grid )
{
	if ( grid == NULL || grid->steps == UINT64_MAX ||
		 !isfinite( (double)( grid->steps + 1 ) * grid->spacing ) )
	{
		return false;
	}
	int index = 0;
	for ( int x = 0; x < grid->size[0]; ++x )
	{
		for ( int y = 0; y < grid->size[1]; ++y )
		{
			for ( int z = 0; z < grid->size[2]; ++z, ++index )
			{
				const int coordinates[3] = { x, y, z };
				const int stride[3] = { grid->size[1] * grid->size[2], grid->size[2], 1 };
				r3GridConserved state = grid->current[index];
				// Unsplit local Lax-Friedrichs at dt/h=1 in ct coordinates.
				// The dependencies are the six adjacent cells, all at null separation.
				for ( int axis = 0; axis < 3; ++axis )
				{
					int extent = grid->size[axis];
					int lower = coordinates[axis] == 0 ? index + ( extent - 1 ) * stride[axis]
													   : index - stride[axis];
					int upper = coordinates[axis] == extent - 1
									? index - ( extent - 1 ) * stride[axis]
									: index + stride[axis];
					const r3GridConserved* lo = grid->current + lower;
					const r3GridConserved* hi = grid->current + upper;
					const r3GridConserved* center = grid->current + index;
					const r3GridPrimitive* flo = grid->fields + lower;
					const r3GridPrimitive* fhi = grid->fields + upper;
					const double diffusion = 0.15;
					state.energy +=
						diffusion * ( lo->energy - center->energy + hi->energy - center->energy ) -
						0.5 * ( hi->momentum[axis] - lo->momentum[axis] );
					for ( int i = 0; i < 3; ++i )
					{
						state.momentum[i] += diffusion * ( lo->momentum[i] - center->momentum[i] +
														   hi->momentum[i] - center->momentum[i] ) -
											 0.5 * ( fhi->stress[i][axis] - flo->stress[i][axis] );
						for ( int j = 0; j < 3; ++j )
						{
							state.gradient[i][j] +=
								diffusion * ( lo->gradient[i][j] - center->gradient[i][j] +
											  hi->gradient[i][j] - center->gradient[i][j] );
						}
						state.gradient[i][axis] -=
							0.5 * ( fhi->materialFlux[i] - flo->materialFlux[i] );
					}
				}
				grid->next[index] = state;
				if ( !r3RecoverGridFields( &state, grid->nextFields + index ) )
				{
					return false;
				}
			}
		}
	}
	r3GridConserved* previous = grid->current;
	r3GridPrimitive* previousFields = grid->fields;
	grid->current = grid->next;
	grid->fields = grid->nextFields;
	grid->next = previous;
	grid->nextFields = previousFields;
	grid->steps += 1;
	return true;
}

double r3ElasticGrid_GetTime( const r3ElasticGrid* grid )
{
	return grid == NULL ? NAN : (double)grid->steps * grid->spacing;
}
