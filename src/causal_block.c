// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_grid.h"
#include "core.h"

#include <math.h>
#include <string.h>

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
	int size[3];
	int count;
	uint64_t steps;
	double spacing;
	double step;
	double density;
};

typedef struct r3BlockPatch
{
	double x[2];
	double normalBeta[2];
	double pressureFlux;
	double energyFlux;
	bool attached;
} r3BlockPatch;

struct r3ElasticBlockPair
{
	r3ElasticBlock* blocks[2];
	r3BlockPatch* current;
	r3BlockPatch* next;
	int count;
};

static double r3BlockInverse( const double deformation[3][3], double inverse[3][3],
							  double cofactor[3][3] )
{
	for ( int axis = 0; axis < 3; ++axis )
	{
		int j = ( axis + 1 ) % 3;
		int k = ( axis + 2 ) % 3;
		for ( int i = 0; i < 3; ++i )
		{
			int p = ( i + 1 ) % 3;
			int q = ( i + 2 ) % 3;
			cofactor[axis][i] =
				deformation[p][j] * deformation[q][k] - deformation[q][j] * deformation[p][k];
		}
	}
	double jacobian = deformation[0][0] * cofactor[0][0] + deformation[1][0] * cofactor[0][1] +
					  deformation[2][0] * cofactor[0][2];
	if ( !( jacobian > 0.0 && isfinite( jacobian ) ) )
	{
		return 0.0;
	}
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			inverse[i][j] = cofactor[i][j] / jacobian;
		}
	}
	return jacobian;
}

static bool r3RecoverBlockCell( r3BlockCell* cell )
{
	r3GridConserved lab;
	double cofactor[3][3];
	double jacobian =
		r3BlockInverse( (const double ( * )[3])cell->deformation, lab.gradient, cofactor );
	if ( jacobian == 0.0 )
	{
		return false;
	}
	lab.energy = cell->balance[0] / jacobian;
	for ( int i = 0; i < 3; ++i )
	{
		lab.momentum[i] = cell->balance[i + 1] / jacobian;
	}
	r3GridPrimitive state;
	if ( !r3RecoverGridFields( &lab, &state ) )
	{
		return false;
	}
	memcpy( cell->beta, state.beta, sizeof( cell->beta ) );

	// The control volume moves with the material. Subtract its advective
	// flux before pulling back each oriented area to reference coordinates.
	for ( int face = 0; face < 3; ++face )
	{
		memset( cell->flux[face], 0, sizeof( cell->flux[face] ) );
		for ( int axis = 0; axis < 3; ++axis )
		{
			double area = cofactor[face][axis];
			cell->flux[face][0] += area * ( lab.momentum[axis] - state.beta[axis] * lab.energy );
			for ( int i = 0; i < 3; ++i )
			{
				cell->flux[face][i + 1] +=
					area * ( state.stress[axis][i] - state.beta[axis] * lab.momentum[i] );
			}
		}
	}
	return true;
}

static int r3BlockIndex( const r3ElasticBlock* block, int i, int j, int k )
{
	if ( block == NULL || i < 0 || i >= block->size[0] || j < 0 || j >= block->size[1] || k < 0 ||
		 k >= block->size[2] )
	{
		return -1;
	}
	return ( i * block->size[1] + j ) * block->size[2] + k;
}

r3ElasticBlock* r3CreateElasticBlock( int nx, int ny, int nz, double h,
									  double relaxedEnergyDensity )
{
	if ( nx < 2 || ny < 2 || nz < 2 || nx > 128 || ny > 128 || nz > 128 ||
		 !( h > 0.0 && isfinite( h * 128.0 ) && isfinite( relaxedEnergyDensity ) &&
			relaxedEnergyDensity > 0.0 ) )
	{
		return NULL;
	}

	r3ElasticBlock* block = r3Alloc( sizeof( *block ) );
	*block = (r3ElasticBlock){
		.size = { nx, ny, nz },
		.count = nx * ny * nz,
		.spacing = h,
		.step = 1.25 * h,
		.density = relaxedEnergyDensity,
	};
	block->current = r3Alloc( (size_t)block->count * sizeof( *block->current ) );
	block->next = r3Alloc( (size_t)block->count * sizeof( *block->next ) );
	for ( int i = 0; i < nx; ++i )
	{
		for ( int j = 0; j < ny; ++j )
		{
			for ( int k = 0; k < nz; ++k )
			{
				r3BlockCell cell = {
					.center = { h * ( i + 0.5 ), h * ( j + 0.5 ), h * ( k + 0.5 ) },
					.deformation = { { 1 }, { 0, 1 }, { 0, 0, 1 } },
					.balance = { 1.0 },
				};
				r3RecoverBlockCell( &cell );
				block->current[r3BlockIndex( block, i, j, k )] = cell;
			}
		}
	}
	return block;
}

void r3DestroyElasticBlock( r3ElasticBlock* block )
{
	if ( block == NULL )
	{
		return;
	}
	size_t bytes = (size_t)block->count * sizeof( *block->current );
	r3Free( block->current, bytes );
	r3Free( block->next, bytes );
	r3Free( block, sizeof( *block ) );
}

static bool r3InitializeBlockVelocity( r3BlockCell* cell, const double beta[3] )
{
	r3ElasticGridCell input = { .beta = { beta[0], beta[1], beta[2] } };
	double cofactor[3][3];
	double jacobian =
		r3BlockInverse( (const double ( * )[3])cell->deformation, input.labelGradient, cofactor );
	r3GridConserved lab;
	r3GridPrimitive state;
	if ( jacobian == 0.0 || !r3SetGridFields( &input, &lab, &state ) )
	{
		return false;
	}
	cell->balance[0] = jacobian * lab.energy;
	for ( int axis = 0; axis < 3; ++axis )
	{
		cell->balance[axis + 1] = jacobian * lab.momentum[axis];
	}
	return r3RecoverBlockCell( cell );
}

bool r3ElasticBlock_SetVelocity( r3ElasticBlock* block, int i, int j, int k, const double beta[3] )
{
	int index = r3BlockIndex( block, i, j, k );
	if ( index < 0 || beta == NULL || block->steps != 0 )
	{
		return false;
	}
	r3BlockCell candidate = block->current[index];
	if ( !r3InitializeBlockVelocity( &candidate, beta ) )
	{
		return false;
	}
	block->current[index] = candidate;
	return true;
}

static bool r3BlockInCone( const double old[3], const double next[3], double ct )
{
	double squared = 0.0;
	for ( int axis = 0; axis < 3; ++axis )
	{
		double delta = ( next[axis] - old[axis] ) / ct;
		squared += delta * delta;
	}
	return squared <= 1.0;
}

static void r3BlockUpdateFace( r3BlockCell* next, const r3BlockCell* center,
							   const r3BlockCell* neighbor, int axis, int sign )
{
	double scale = 1.25 * sign;
	if ( neighbor == NULL )
	{
		// The free face has zero co-moving energy-momentum flux.
		// Its kinematic flux uses the adjacent material velocity.
		for ( int i = 0; i < 3; ++i )
		{
			next->deformation[i][axis] += scale * center->beta[i];
		}
		return;
	}

	const double diffusion = 0.1; // Half the Rusanov dissipation speed.
	for ( int i = 0; i < 4; ++i )
	{
		double flux = 0.5 * ( center->flux[axis][i] + neighbor->flux[axis][i] ) -
					  sign * diffusion * ( neighbor->balance[i] - center->balance[i] );
		next->balance[i] -= scale * flux;
	}
	for ( int i = 0; i < 3; ++i )
	{
		next->deformation[i][axis] += 0.5 * scale * ( center->beta[i] + neighbor->beta[i] );
	}
}

static bool r3PrepareBlockStep( r3ElasticBlock* block, const r3BlockPatch* patches, int side )
{
	if ( block == NULL || block->steps == UINT64_MAX ||
		 !isfinite( block->step * (double)( block->steps + 1 ) ) )
	{
		return false;
	}

	const int stride[3] = { block->size[1] * block->size[2], block->size[2], 1 };
	int index = 0;
	for ( int i = 0; i < block->size[0]; ++i )
	{
		for ( int j = 0; j < block->size[1]; ++j )
		{
			for ( int k = 0; k < block->size[2]; ++k, ++index )
			{
				const int xyz[3] = { i, j, k };
				const r3BlockCell* center = block->current + index;
				r3BlockCell next = *center;
				for ( int axis = 0; axis < 3; ++axis )
				{
					next.center[axis] =
						fma( block->step, center->beta[axis], center->center[axis] );
				}
				if ( !r3BlockInCone( center->center, next.center, block->step ) )
				{
					return false;
				}
				for ( int axis = 0; axis < 3; ++axis )
				{
					for ( int sign = -1; sign <= 1; sign += 2 )
					{
						int coordinate = xyz[axis] + sign;
						const r3BlockCell* neighbor = NULL;
						if ( coordinate >= 0 && coordinate < block->size[axis] )
						{
							neighbor = center + sign * stride[axis];
							if ( !r3BlockInCone( neighbor->center, next.center, block->step ) )
							{
								return false;
							}
						}
						bool patchFace = patches != NULL && neighbor == NULL && axis == 0 &&
										 sign == ( side == 0 ? 1 : -1 );
						if ( patchFace )
						{
							const r3BlockPatch* patch = patches + j * block->size[2] + k;
							double scale = 1.25 * sign;
							next.balance[0] -= scale * patch->energyFlux / block->density;
							next.balance[1] -= scale * patch->pressureFlux / block->density;
							next.deformation[0][0] += scale * patch->normalBeta[side];
							for ( int n = 1; n < 3; ++n )
							{
								next.deformation[n][0] += scale * center->beta[n];
							}
						}
						else
						{
							r3BlockUpdateFace( &next, center, neighbor, axis, sign );
						}
					}
				}
				if ( !r3RecoverBlockCell( &next ) )
				{
					return false;
				}
				block->next[index] = next;
			}
		}
	}
	return true;
}

static void r3PublishBlockStep( r3ElasticBlock* block )
{
	r3BlockCell* previous = block->current;
	block->current = block->next;
	block->next = previous;
	block->steps += 1;
}

bool r3ElasticBlock_Step( r3ElasticBlock* block )
{
	if ( !r3PrepareBlockStep( block, NULL, 0 ) )
	{
		return false;
	}
	r3PublishBlockStep( block );
	return true;
}

double r3ElasticBlock_GetTime( const r3ElasticBlock* block )
{
	return block == NULL ? NAN : (double)block->steps * block->step;
}

bool r3ElasticBlock_GetCell( const r3ElasticBlock* block, int i, int j, int k, double center[3],
							 r3ElasticGridCell* cell )
{
	int index = r3BlockIndex( block, i, j, k );
	if ( index < 0 )
	{
		return false;
	}
	const r3BlockCell* state = block->current + index;
	if ( center != NULL )
	{
		memcpy( center, state->center, sizeof( state->center ) );
	}
	if ( cell != NULL )
	{
		double cofactor[3][3];
		r3BlockInverse( state->deformation, cell->labelGradient, cofactor );
		memcpy( cell->beta, state->beta, sizeof( state->beta ) );
	}
	return true;
}

void r3ElasticBlock_GetEnergyMomentum( const r3ElasticBlock* block, double energyMomentum[4] )
{
	double sum[4] = { 0 };
	for ( int i = 0; i < block->count; ++i )
	{
		const r3BlockCell* cell = block->current + i;
		for ( int mu = 0; mu < 4; ++mu )
		{
			sum[mu] += cell->balance[mu];
		}
	}
	double volume = block->spacing * block->spacing * block->spacing;
	for ( int mu = 0; mu < 4; ++mu )
	{
		energyMomentum[mu] = block->density * volume * sum[mu];
	}
}

r3ElasticBlockPair* r3CreateElasticBlockPair( int leftNx, int rightNx, int ny, int nz, double h,
											  double leftDensity, double rightDensity,
											  double initialGap )
{
	if ( !( initialGap >= 0.0 && isfinite( initialGap + 256.0 * h ) ) )
	{
		return NULL;
	}
	r3ElasticBlock* left = r3CreateElasticBlock( leftNx, ny, nz, h, leftDensity );
	r3ElasticBlock* right = r3CreateElasticBlock( rightNx, ny, nz, h, rightDensity );
	if ( left == NULL || right == NULL )
	{
		r3DestroyElasticBlock( left );
		r3DestroyElasticBlock( right );
		return NULL;
	}

	double offset = leftNx * h + initialGap;
	for ( int n = 0; n < right->count; ++n )
	{
		right->current[n].center[0] += offset;
	}
	r3ElasticBlockPair* pair = r3Alloc( sizeof( *pair ) );
	*pair = (r3ElasticBlockPair){ .blocks = { left, right }, .count = ny * nz };
	size_t bytes = (size_t)pair->count * sizeof( *pair->current );
	pair->current = r3Alloc( bytes );
	pair->next = r3Alloc( bytes );
	for ( int n = 0; n < pair->count; ++n )
	{
		pair->current[n] = (r3BlockPatch){ .x = { leftNx * h, offset } };
	}
	return pair;
}

void r3DestroyElasticBlockPair( r3ElasticBlockPair* pair )
{
	if ( pair == NULL )
	{
		return;
	}
	r3DestroyElasticBlock( pair->blocks[0] );
	r3DestroyElasticBlock( pair->blocks[1] );
	size_t bytes = (size_t)pair->count * sizeof( *pair->current );
	r3Free( pair->current, bytes );
	r3Free( pair->next, bytes );
	r3Free( pair, sizeof( *pair ) );
}

bool r3ElasticBlockPair_SetVelocity( r3ElasticBlockPair* pair, int side, int i, int j, int k,
									 const double beta[3] )
{
	return pair != NULL && side >= 0 && side < 2 &&
		   r3ElasticBlock_SetVelocity( pair->blocks[side], i, j, k, beta );
}

const r3ElasticBlock* r3ElasticBlockPair_GetBlock( const r3ElasticBlockPair* pair, int side )
{
	return pair != NULL && side >= 0 && side < 2 ? pair->blocks[side] : NULL;
}

bool r3ElasticBlockPair_GetGap( const r3ElasticBlockPair* pair, int j, int k, double* gap )
{
	if ( pair == NULL || gap == NULL || r3BlockIndex( pair->blocks[1], 0, j, k ) < 0 )
	{
		return false;
	}
	const r3BlockPatch* patch = pair->current + j * pair->blocks[1]->size[2] + k;
	*gap = patch->x[1] - patch->x[0];
	return true;
}

bool r3ElasticBlockPair_SetIncomingMotion( r3ElasticBlockPair* pair, double leftBeta,
										   double rightBeta )
{
	if ( pair == NULL || pair->blocks[0]->steps != 0 ||
		 !( fabs( leftBeta ) <= 0.125 && fabs( rightBeta ) <= 0.125 ) )
	{
		return false;
	}
	r3BlockCell initial[2];
	double beta[2] = { leftBeta, rightBeta };
	for ( int i = 0; i < 2; ++i )
	{
		const double drift[3] = { beta[i], 0, 0 };
		initial[i] = (r3BlockCell){
			.deformation = { { sqrt( 1.0 - beta[i] * beta[i] ) }, { 0, 1 }, { 0, 0, 1 } } };
		if ( !r3InitializeBlockVelocity( initial + i, drift ) )
		{
			return false;
		}
	}
	double h = pair->blocks[0]->spacing;
	double oldGap = pair->current[0].x[1] - pair->current[0].x[0];
	double leftEnd = pair->blocks[0]->size[0] * h * initial[0].deformation[0][0];
	double rightStart = leftEnd + oldGap;
	for ( int i = 0; i < 2; ++i )
	{
		r3ElasticBlock* block = pair->blocks[i];
		for ( int x = 0; x < block->size[0]; ++x )
		{
			for ( int y = 0; y < block->size[1]; ++y )
			{
				for ( int z = 0; z < block->size[2]; ++z )
				{
					r3BlockCell state = initial[i];
					state.center[0] =
						( i == 0 ? 0.0 : rightStart ) + h * ( x + 0.5 ) * state.deformation[0][0];
					state.center[1] = h * ( y + 0.5 );
					state.center[2] = h * ( z + 0.5 );
					block->current[r3BlockIndex( block, x, y, z )] = state;
				}
			}
		}
	}
	for ( int i = 0; i < pair->count; ++i )
	{
		pair->current[i].x[0] = leftEnd;
		pair->current[i].x[1] = rightStart;
	}
	return true;
}

bool r3ElasticBlockPair_AttachPatch( r3ElasticBlockPair* pair, int j, int k )
{
	if ( pair == NULL || pair->blocks[0]->steps != 0 ||
		 r3BlockIndex( pair->blocks[1], 0, j, k ) < 0 )
	{
		return false;
	}
	r3BlockPatch* patch = pair->current + j * pair->blocks[1]->size[2] + k;
	if ( patch->x[0] != patch->x[1] )
	{
		return false;
	}
	patch->attached = true;
	return true;
}

static double r3BlockNormalArea( const double deformation[3][3] )
{
	// The two co-ordinate columns tangent to the reference face give the
	// projection of the deformed area on the matched lab plane.
	return deformation[1][1] * deformation[2][2] - deformation[1][2] * deformation[2][1];
}

static bool r3PrepareBlockPatch( const r3ElasticBlockPair* pair, int n )
{
	const r3ElasticBlock* left = pair->blocks[0];
	const r3ElasticBlock* right = pair->blocks[1];
	const r3BlockCell* a = left->current + ( left->size[0] - 1 ) * pair->count + n;
	const r3BlockCell* b = right->current + n;
	const r3BlockPatch* old = pair->current + n;
	double dt = left->step;
	double y = ( n / left->size[2] + 0.5 ) * left->spacing;
	double z = ( n % left->size[2] + 0.5 ) * left->spacing;
	const double oldPatchA[3] = { old->x[0], y, z };
	const double oldPatchB[3] = { old->x[1], y, z };
	double areaA = r3BlockNormalArea( a->deformation );
	double areaB = r3BlockNormalArea( b->deformation );
	double pA = left->density * a->flux[0][1] / areaA;
	double pB = right->density * b->flux[0][1] / areaB;
	double impedanceA = left->density * 0.125;
	double impedanceB = right->density * 0.125;
	// Local acoustic outward releases to zero pressure. When the two
	// free traces close, the common velocity matches their tractions.
	double etaA = atanh( a->beta[0] ) + pA / impedanceA;
	double etaB = atanh( b->beta[0] ) - pB / impedanceB;
	double freeA = tanh( etaA );
	double freeB = tanh( etaB );
	if ( !( fabs( freeA ) < 1.0 && fabs( freeB ) < 1.0 ) )
	{
		return false;
	}
	double gap = old->x[1] - old->x[0];
	double closing = freeA - freeB;
	r3BlockPatch next = {
		.x = { fma( dt, freeA, old->x[0] ), fma( dt, freeB, old->x[1] ) },
		.normalBeta = { freeA, freeB },
		.attached = old->attached,
	};
	if ( old->attached || ( gap == 0.0 && closing > 0.0 ) )
	{
		double denominator = fmax( impedanceA, impedanceB );
		double scaledA = impedanceA / denominator;
		double scaledB = impedanceB / denominator;
		double weightA = scaledA / ( scaledA + scaledB );
		double weightB = scaledB / ( scaledA + scaledB );
		double shared = tanh( weightA * etaA + weightB * etaB );
		double traction = fmin( impedanceA * weightB, impedanceB * weightA ) * ( etaA - etaB );
		double endpoint = fma( dt, shared, old->x[0] );
		double newA[3], newB[3];
		for ( int axis = 0; axis < 3; ++axis )
		{
			newA[axis] = fma( dt, a->beta[axis], a->center[axis] );
			newB[axis] = fma( dt, b->beta[axis], b->center[axis] );
		}
		const double newPatch[3] = { endpoint, y, z };
		// Corresponding patches must still overlap tangentially, and every
		// dependency in the joint face update must fit inside one time hop.
		if ( fabs( newA[1] - newB[1] ) > 0.5 * left->spacing ||
			 fabs( newA[2] - newB[2] ) > 0.5 * left->spacing ||
			 !r3BlockInCone( a->center, newB, dt ) || !r3BlockInCone( b->center, newA, dt ) ||
			 !r3BlockInCone( oldPatchA, newB, dt ) || !r3BlockInCone( oldPatchB, newA, dt ) ||
			 !r3BlockInCone( oldPatchA, newPatch, dt ) ||
			 !r3BlockInCone( oldPatchB, newPatch, dt ) )
		{
			return false;
		}
		next.x[0] = endpoint;
		next.x[1] = endpoint;
		next.normalBeta[0] = shared;
		next.normalBeta[1] = shared;
		next.pressureFlux = traction * 0.5 * ( areaA + areaB );
		next.energyFlux = shared * next.pressureFlux;
	}
	else if ( closing > 0.0 && ( gap <= dt * closing || next.x[0] > next.x[1] ) )
	{
		// Register a newly closed patch on the next slice. Do not apply
		// traction this step: the contact event may be too late for its
		// signal to reach either destination cell within this step.
		double flight = fmin( gap / closing, dt );
		double meet = fma( flight, freeA, old->x[0] );
		const double newPatch[3] = { meet, y, z };
		if ( !r3BlockInCone( oldPatchA, newPatch, dt ) ||
			 !r3BlockInCone( oldPatchB, newPatch, dt ) )
		{
			return false;
		}
		next.x[0] = meet;
		next.x[1] = meet;
	}

	const double patchA[3] = { next.x[0], y, z };
	const double patchB[3] = { next.x[1], y, z };
	if ( !r3BlockInCone( a->center, patchA, dt ) || !r3BlockInCone( b->center, patchB, dt ) )
	{
		return false;
	}
	pair->next[n] = next;
	return true;
}

bool r3ElasticBlockPair_Step( r3ElasticBlockPair* pair )
{
	if ( pair == NULL )
	{
		return false;
	}
	for ( int n = 0; n < pair->count; ++n )
	{
		if ( !r3PrepareBlockPatch( pair, n ) )
		{
			return false;
		}
	}
	for ( int side = 0; side < 2; ++side )
	{
		if ( !r3PrepareBlockStep( pair->blocks[side], pair->next, side ) )
		{
			return false;
		}
	}
	for ( int side = 0; side < 2; ++side )
	{
		r3PublishBlockStep( pair->blocks[side] );
	}
	r3BlockPatch* previous = pair->current;
	pair->current = pair->next;
	pair->next = previous;
	return true;
}

r3ElasticAdvanceResult r3ElasticBlockPair_AdvanceTo( r3ElasticBlockPair* pair, double targetCT,
													 int stepLimit )
{
	if ( pair == NULL || stepLimit <= 0 || !isfinite( targetCT ) )
	{
		return r3_elasticAdvanceInvalid;
	}
	const r3ElasticBlock* left = pair->blocks[0];
	if ( targetCT < r3ElasticBlock_GetTime( left ) )
	{
		return r3_elasticAdvanceInvalid;
	}
	for ( int count = 0;
		  left->steps < UINT64_MAX && (double)( left->steps + 1 ) * left->step <= targetCT;
		  ++count )
	{
		if ( count == stepLimit )
		{
			return r3_elasticAdvanceStepLimit;
		}
		if ( !r3ElasticBlockPair_Step( pair ) )
		{
			return r3_elasticAdvanceInvalid;
		}
	}
	return r3_elasticAdvanceComplete;
}
