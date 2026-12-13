// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_block.h"

#include "causal_grid.h"
#include "core.h"

#include <math.h>
#include <string.h>

typedef struct r3BlockPatch
{
	double x[2];
	double velocity[2][3];
	double momentumFlux[3];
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

static double r3BlockDot( const double a[3], const double b[3] )
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void r3BlockAreaVector( const double deformation[3][3], int axis, double area[3] )
{
	int j = ( axis + 1 ) % 3;
	int k = ( axis + 2 ) % 3;
	for ( int i = 0; i < 3; ++i )
	{
		int p = ( i + 1 ) % 3;
		int q = ( i + 2 ) % 3;
		area[i] = deformation[p][j] * deformation[q][k] - deformation[q][j] * deformation[p][k];
	}
}

static double r3BlockInverse( const double deformation[3][3], double inverse[3][3],
							  double cofactor[3][3] )
{
	for ( int axis = 0; axis < 3; ++axis )
	{
		r3BlockAreaVector( deformation, axis, cofactor[axis] );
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

bool r3InitializeBlockVelocity( r3BlockCell* cell, const double beta[3] )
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

bool r3BlockInCone( const double old[3], const double next[3], double ct )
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
							   const r3BlockCell* neighbor, int axis, int sign, double ratio )
{
	double scale = ratio * sign;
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

	const double diffusion = fmin( 0.1, 0.16 / ratio ); // Half the Rusanov dissipation speed.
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

static bool r3PrepareBlockStep( r3ElasticBlock* block, const r3BlockPatch* patches, int side,
								const r3BlockFaceFlux* faceFluxes[6] )
{
	if ( block == NULL || block->steps == UINT64_MAX ||
		 !isfinite( block->step * (double)( block->steps + 1 ) ) )
	{
		return false;
	}

	double ratio = block->step / block->spacing;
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
							for ( int n = 0; n < 3; ++n )
							{
								next.balance[n + 1] -=
									scale * patch->momentumFlux[n] / block->density;
								next.deformation[n][0] += scale * patch->velocity[side][n];
							}
						}
						else if ( faceFluxes != NULL && neighbor == NULL )
						{
							int u = ( axis + 1 ) % 3;
							int v = ( axis + 2 ) % 3;
							int face = 2 * axis + ( sign > 0 );
							const r3BlockFaceFlux* flux =
								faceFluxes[face] + xyz[u] * block->size[v] + xyz[v];
							for ( int n = 0; n < 4; ++n )
							{
								next.balance[n] -= ratio * flux->balance[n] / block->density;
							}
							for ( int n = 0; n < 3; ++n )
							{
								next.deformation[n][axis] += ratio * sign * flux->velocity[n];
							}
						}
						else
						{
							r3BlockUpdateFace( &next, center, neighbor, axis, sign, ratio );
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

bool r3PrepareElasticBoundaryStep( r3ElasticBlock* block, const r3BlockFaceFlux* faceFluxes[6] )
{
	return r3PrepareBlockStep( block, NULL, 0, faceFluxes );
}

void r3PublishBlockStep( r3ElasticBlock* block )
{
	r3BlockCell* previous = block->current;
	block->current = block->next;
	block->next = previous;
	block->steps += 1;
}

bool r3ElasticBlock_Step( r3ElasticBlock* block )
{
	if ( !r3PrepareBlockStep( block, NULL, 0, NULL ) )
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

bool r3ElasticBlock_GetFacePatch( const r3ElasticBlock* block, int axis, bool highFace, int u,
								  int v, r3ElasticFacePatch* patch )
{
	if ( block == NULL || patch == NULL || axis < 0 || axis >= 3 )
	{
		return false;
	}
	int first = ( axis + 1 ) % 3;
	int second = ( axis + 2 ) % 3;
	int coordinates[3];
	coordinates[axis] = highFace ? block->size[axis] - 1 : 0;
	coordinates[first] = u;
	coordinates[second] = v;
	int index = r3BlockIndex( block, coordinates[0], coordinates[1], coordinates[2] );
	if ( index < 0 )
	{
		return false;
	}
	const r3BlockCell* cell = block->current + index;
	double half = 0.5 * block->spacing;
	double sign = highFace ? 1.0 : -1.0;
	double normal[3];
	r3BlockAreaVector( cell->deformation, axis, normal );
	double area = sqrt( r3BlockDot( normal, normal ) );
	static const double corners[4][2] = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } };
	for ( int i = 0; i < 3; ++i )
	{
		patch->normal[i] = sign * normal[i] / area;
		for ( int j = 0; j < 4; ++j )
		{
			patch->corners[j][i] =
				cell->center[i] + half * ( sign * cell->deformation[i][axis] +
										   corners[j][0] * cell->deformation[i][first] +
										   sign * corners[j][1] * cell->deformation[i][second] );
		}
	}
	// The facing patch has an independently evolved contact trace. Keep
	// its reconstructed tangents, and put the plane through that trace.
	const r3ElasticBlockPair* pair = block->pair;
	if ( pair != NULL && axis == 0 && highFace == ( block == pair->blocks[0] ) )
	{
		int side = highFace ? 0 : 1;
		double traceX = pair->current[u * block->size[2] + v].x[side];
		double dy = block->spacing * ( u + 0.5 ) - cell->center[1];
		double dz = block->spacing * ( v + 0.5 ) - cell->center[2];
		double centerX = traceX + ( normal[1] * dy + normal[2] * dz ) / normal[0];
		for ( int j = 0; j < 4; ++j )
		{
			patch->corners[j][0] =
				centerX + half * ( corners[j][0] * cell->deformation[0][first] +
								   sign * corners[j][1] * cell->deformation[0][second] );
		}
	}
	patch->area = area * block->spacing * block->spacing;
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
	left->pair = pair;
	right->pair = pair;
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

typedef struct r3BlockBoundary
{
	const r3BlockCell* cell;
	double area;
	double normal[3];
	double impedance;
	double pressure;
	double freeBeta;
	double traceBeta;
} r3BlockBoundary;

static bool r3ReadBlockBoundary( const r3BlockCell* cell, double density, int sign,
								 r3BlockBoundary* boundary )
{
	double areaVector[3];
	r3BlockAreaVector( cell->deformation, 0, areaVector );
	boundary->cell = cell;
	boundary->area = sqrt( r3BlockDot( areaVector, areaVector ) );
	for ( int i = 0; i < 3; ++i )
	{
		boundary->normal[i] = areaVector[i] / boundary->area;
	}
	boundary->impedance = 0.125 * density;
	boundary->pressure =
		density * r3BlockDot( cell->flux[0] + 1, boundary->normal ) / boundary->area;
	double eta = atanh( r3BlockDot( cell->beta, boundary->normal ) );
	boundary->freeBeta = tanh( eta + sign * boundary->pressure / boundary->impedance );
	boundary->traceBeta = boundary->freeBeta / boundary->normal[0];
	return fabs( boundary->traceBeta ) < 1.0;
}

static void r3SetBlockNormalSpeed( const r3BlockCell* cell, const double normal[3], double speed,
								   double velocity[3] )
{
	double difference = speed - r3BlockDot( cell->beta, normal );
	for ( int axis = 0; axis < 3; ++axis )
	{
		velocity[axis] = fma( difference, normal[axis], cell->beta[axis] );
	}
}

static bool r3BlockPatchCanExchange( const r3BlockBoundary sides[2], const double oldPatchA[3],
									 const double oldPatchB[3], const double newPatch[3], double dt,
									 double h )
{
	double nextA[3], nextB[3];
	for ( int axis = 0; axis < 3; ++axis )
	{
		nextA[axis] = fma( dt, sides[0].cell->beta[axis], sides[0].cell->center[axis] );
		nextB[axis] = fma( dt, sides[1].cell->beta[axis], sides[1].cell->center[axis] );
	}
	return fabs( nextA[1] - nextB[1] ) <= 0.5 * h && fabs( nextA[2] - nextB[2] ) <= 0.5 * h &&
		   r3BlockInCone( sides[0].cell->center, nextB, dt ) &&
		   r3BlockInCone( sides[1].cell->center, nextA, dt ) &&
		   r3BlockInCone( oldPatchA, nextB, dt ) && r3BlockInCone( oldPatchB, nextA, dt ) &&
		   r3BlockInCone( oldPatchA, newPatch, dt ) && r3BlockInCone( oldPatchB, newPatch, dt );
}

typedef struct r3BlockPoint2
{
	double y, z;
} r3BlockPoint2;

static double r3BlockEdgeDistance( r3BlockPoint2 a, r3BlockPoint2 b, r3BlockPoint2 p )
{
	return ( b.y - a.y ) * ( p.z - a.z ) - ( b.z - a.z ) * ( p.y - a.y );
}

static void r3BlockProjectedCorners( const r3BlockCell* cell, double side, double h,
									 const double origin[3], r3BlockPoint2 corners[4] )
{
	static const double offsets[4][2] = {
		{ -0.5, -0.5 }, { 0.5, -0.5 }, { 0.5, 0.5 }, { -0.5, 0.5 } };
	for ( int i = 0; i < 4; ++i )
	{
		double projected[2];
		for ( int j = 0; j < 2; ++j )
		{
			const double* row = cell->deformation[j + 1];
			double center = ( cell->center[j + 1] - origin[j + 1] ) / h;
			projected[j] =
				center + 0.5 * side * row[0] + offsets[i][0] * row[1] + offsets[i][1] * row[2];
		}
		corners[i] = (r3BlockPoint2){ projected[0], projected[1] };
	}
}

static double r3BlockPatchOverlap( const r3BlockCell* left, const r3BlockCell* right, double h,
								   double normalX )
{
	// Clip the two nearly aligned convex faces on the fixed transverse plane.
	// The coordinates are scaled by h, making the result an area ratio.
	r3BlockPoint2 polygon[16], clipped[16], edges[4];
	r3BlockProjectedCorners( left, 1.0, h, left->center, polygon );
	r3BlockProjectedCorners( right, -1.0, h, left->center, edges );
	int count = 4;
	for ( int i = 0; i < 4 && count > 0; ++i )
	{
		r3BlockPoint2 a = edges[i], b = edges[( i + 1 ) % 4];
		r3BlockPoint2 previous = polygon[count - 1];
		double d0 = r3BlockEdgeDistance( a, b, previous );
		int nextCount = 0;
		for ( int j = 0; j < count; ++j )
		{
			r3BlockPoint2 point = polygon[j];
			double d1 = r3BlockEdgeDistance( a, b, point );
			if ( ( d0 < 0.0 && d1 > 0.0 ) || ( d0 > 0.0 && d1 < 0.0 ) )
			{
				double t = d0 / ( d0 - d1 );
				clipped[nextCount++] =
					(r3BlockPoint2){ fma( t, point.y - previous.y, previous.y ),
									 fma( t, point.z - previous.z, previous.z ) };
			}
			if ( d1 >= 0.0 )
			{
				clipped[nextCount++] = point;
			}
			previous = point;
			d0 = d1;
		}
		memcpy( polygon, clipped, (size_t)nextCount * sizeof( *polygon ) );
		count = nextCount;
	}

	double area = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		r3BlockPoint2 a = polygon[i];
		r3BlockPoint2 b = polygon[( i + 1 ) % count];
		area += a.y * b.z - a.z * b.y;
	}
	return 0.5 * area / normalX;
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

	r3BlockBoundary sides[2];
	if ( !r3ReadBlockBoundary( a, left->density, 1, sides ) ||
		 !r3ReadBlockBoundary( b, right->density, -1, sides + 1 ) )
	{
		return false;
	}
	double traceA = sides[0].traceBeta;
	double traceB = sides[1].traceBeta;
	double gap = old->x[1] - old->x[0];
	double closing = traceA - traceB;
	r3BlockPatch next = { .x = { fma( dt, traceA, old->x[0] ), fma( dt, traceB, old->x[1] ) },
						  .attached = old->attached };
	for ( int i = 0; i < 2; ++i )
	{
		r3SetBlockNormalSpeed( sides[i].cell, sides[i].normal, sides[i].freeBeta,
							   next.velocity[i] );
	}

	if ( old->attached || ( gap == 0.0 && closing > 0.0 ) )
	{
		double alignment = r3BlockDot( sides[0].normal, sides[1].normal );
		if ( alignment < 0.98 )
		{
			return false;
		}
		double normal[3];
		double sumLength = sqrt( 2.0 + 2.0 * alignment );
		for ( int axis = 0; axis < 3; ++axis )
		{
			normal[axis] = ( sides[0].normal[axis] + sides[1].normal[axis] ) / sumLength;
		}
		double etaA =
			atanh( r3BlockDot( a->beta, normal ) ) + sides[0].pressure / sides[0].impedance;
		double etaB =
			atanh( r3BlockDot( b->beta, normal ) ) - sides[1].pressure / sides[1].impedance;
		double scale = fmax( sides[0].impedance, sides[1].impedance );
		double scaledA = sides[0].impedance / scale;
		double scaledB = sides[1].impedance / scale;
		double weightA = scaledA / ( scaledA + scaledB );
		double weightB = scaledB / ( scaledA + scaledB );
		double shared = tanh( weightA * etaA + weightB * etaB );
		double traction =
			fmin( sides[0].impedance * weightB, sides[1].impedance * weightA ) * ( etaA - etaB );
		if ( !old->attached )
		{
			traction = fmax( traction, 0.0 );
		}
		double endpoint = fma( dt, shared / normal[0], old->x[0] );
		const double newPatch[3] = { endpoint, y, z };
		if ( !r3BlockPatchCanExchange( sides, oldPatchA, oldPatchB, newPatch, dt, left->spacing ) )
		{
			return false;
		}
		next.x[0] = endpoint;
		next.x[1] = endpoint;
		r3SetBlockNormalSpeed( a, normal, shared, next.velocity[0] );
		r3SetBlockNormalSpeed( b, normal, shared, next.velocity[1] );
		double area = old->attached ? 0.5 * ( sides[0].area + sides[1].area )
									: r3BlockPatchOverlap( a, b, left->spacing, normal[0] );
		if ( !( area > 0.0 ) )
		{
			return false;
		}
		double integrated = traction * area;
		for ( int axis = 0; axis < 3; ++axis )
		{
			next.momentumFlux[axis] = integrated * normal[axis];
		}
		next.energyFlux = shared * integrated;
	}
	else if ( closing > 0.0 && ( gap <= dt * closing || next.x[0] > next.x[1] ) )
	{
		// Register contact on the next slice. A newly detected collision
		// may occur too late to influence either cell during this step.
		double flight = fmin( gap / closing, dt );
		double meet = fma( flight, traceA, old->x[0] );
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
		if ( !r3PrepareBlockStep( pair->blocks[side], pair->next, side, NULL ) )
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
