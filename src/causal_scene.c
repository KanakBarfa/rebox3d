// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_block.h"
#include "core.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct r3ElasticSceneBody
{
	r3ElasticBlock* block;
	double axes[3][3];
	double origin[3];
	int faceStart[6];
} r3ElasticSceneBody;

typedef struct r3SceneFace
{
	int body;
	int cell;
	int axis;
	int sign;
	int attachment;
	double center[3]; // Boundary trace at the current time, in lab coordinates.
} r3SceneFace;

typedef struct r3SceneFaceState
{
	double vertex[4][3];
	double normal[3];
	double beta[3];
	double cell[3], nextCell[3];
	double freeVelocity[3];
	double area;
	double pressure;
	double impedance;
	double coveredArea;
} r3SceneFaceState;

typedef struct r3SceneFaceBounds
{
	int face;
	double min[3], max[3];
} r3SceneFaceBounds;

struct r3ElasticScene
{
	r3ElasticSceneBody* bodies;
	r3SceneFace* faces;
	r3SceneFaceState* states;
	r3SceneFaceBounds* bounds;
	r3BlockFaceFlux* fluxes;
	double ( *nextCenters )[3];
	int bodyCount;
	int faceCount;
	double h;
	double step;
	uint64_t steps;
};

static double r3SceneDot( const double a[3], const double b[3] )
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void r3SceneCross( const double a[3], const double b[3], double c[3] )
{
	c[0] = a[1] * b[2] - a[2] * b[1];
	c[1] = a[2] * b[0] - a[0] * b[2];
	c[2] = a[0] * b[1] - a[1] * b[0];
}

static void r3SceneWorldVector( const r3ElasticSceneBody* body, const double local[3],
								double world[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		world[i] =
			body->axes[0][i] * local[0] + body->axes[1][i] * local[1] + body->axes[2][i] * local[2];
	}
}

static void r3SceneLocalVector( const r3ElasticSceneBody* body, const double world[3],
								double local[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		local[i] = r3SceneDot( body->axes[i], world );
	}
}

static void r3SceneWorldPoint( const r3ElasticSceneBody* body, const double local[3],
							   double world[3] )
{
	r3SceneWorldVector( body, local, world );
	for ( int i = 0; i < 3; ++i )
	{
		world[i] += body->origin[i];
	}
}

static int r3SceneCellIndex( const r3ElasticBlock* block, int i, int j, int k )
{
	if ( i < 0 || i >= block->size[0] || j < 0 || j >= block->size[1] || k < 0 ||
		 k >= block->size[2] )
	{
		return -1;
	}
	return ( i * block->size[1] + j ) * block->size[2] + k;
}

static int r3SceneFaceIndex( const r3ElasticScene* scene, r3ElasticFaceId face )
{
	if ( scene == NULL || face.bodyIndex < 0 || face.bodyIndex >= scene->bodyCount ||
		 face.axis < 0 || face.axis >= 3 )
	{
		return -1;
	}
	const r3ElasticSceneBody* body = scene->bodies + face.bodyIndex;
	int uSize = body->block->size[( face.axis + 1 ) % 3];
	int vSize = body->block->size[( face.axis + 2 ) % 3];
	if ( face.u < 0 || face.u >= uSize || face.v < 0 || face.v >= vSize )
	{
		return -1;
	}
	return body->faceStart[2 * face.axis + face.highFace] + face.u * vSize + face.v;
}

r3ElasticSceneBodyDef r3DefaultElasticSceneBodyDef( void )
{
	return (r3ElasticSceneBodyDef){
		.cellCount = { 3, 3, 3 },
		.relaxedEnergyDensity = 1.0,
		.axes = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } },
	};
}

static bool r3SceneInitializeBody( r3ElasticSceneBody* body, const r3ElasticSceneBodyDef* def,
								   double h )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( !isfinite( def->origin[i] ) || def->cellCount[i] < 2 || def->cellCount[i] > 128 )
		{
			return false;
		}
		for ( int j = 0; j <= i; ++j )
		{
			double error = r3SceneDot( def->axes[i], def->axes[j] ) - ( i == j ? 1.0 : 0.0 );
			if ( !( fabs( error ) <= 1e-12 ) )
			{
				return false;
			}
		}
	}
	double cross[3];
	r3SceneCross( def->axes[0], def->axes[1], cross );
	double v2 = r3SceneDot( def->beta, def->beta );
	if ( !( r3SceneDot( cross, def->axes[2] ) > 0.0 && v2 <= 0.125 * 0.125 ) )
	{
		return false;
	}

	memcpy( body->axes, def->axes, sizeof( body->axes ) );
	memcpy( body->origin, def->origin, sizeof( body->origin ) );
	double beta[3];
	r3SceneLocalVector( body, def->beta, beta );

	r3BlockCell prototype = { 0 };
	double contraction = -1.0 / ( sqrt( 1.0 - v2 ) + 1.0 );
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			prototype.deformation[i][j] = ( i == j ? 1.0 : 0.0 ) + contraction * beta[i] * beta[j];
		}
	}
	if ( !r3InitializeBlockVelocity( &prototype, beta ) )
	{
		return false;
	}

	int nx = def->cellCount[0], ny = def->cellCount[1], nz = def->cellCount[2];
	r3ElasticBlock* block = r3CreateElasticBlock( nx, ny, nz, h, def->relaxedEnergyDensity );
	if ( block == NULL )
	{
		return false;
	}
	body->block = block;
	block->step = 2.0 * h;
	for ( int i = 0; i < nx; ++i )
	{
		for ( int j = 0; j < ny; ++j )
		{
			for ( int k = 0; k < nz; ++k )
			{
				r3BlockCell cell = prototype;
				const double reference[3] = { h * ( i + 0.5 ), h * ( j + 0.5 ), h * ( k + 0.5 ) };
				for ( int axis = 0; axis < 3; ++axis )
				{
					cell.center[axis] = r3SceneDot( prototype.deformation[axis], reference );
				}
				block->current[r3SceneCellIndex( block, i, j, k )] = cell;
			}
		}
	}
	return true;
}

typedef struct r3SceneInitialBox
{
	double center[3];
	double edges[3][3];
	double direction[3][3];
	double normals[3][3];
} r3SceneInitialBox;

static r3SceneInitialBox r3SceneGetInitialBox( const r3ElasticSceneBody* body )
{
	const r3ElasticBlock* block = body->block;
	const r3BlockCell* cell = block->current;
	r3SceneInitialBox box;
	memcpy( box.center, body->origin, sizeof( box.center ) );
	for ( int axis = 0; axis < 3; ++axis )
	{
		double local[3];
		for ( int i = 0; i < 3; ++i )
		{
			local[i] = cell->deformation[i][axis];
		}
		r3SceneWorldVector( body, local, box.direction[axis] );
		for ( int i = 0; i < 3; ++i )
		{
			box.edges[axis][i] = block->spacing * block->size[axis] * box.direction[axis][i];
			box.center[i] += 0.5 * box.edges[axis][i];
		}
		double area[3];
		r3BlockAreaVector( cell->deformation, axis, area );
		r3SceneWorldVector( body, area, box.normals[axis] );
	}
	return box;
}

static bool r3SceneBoxesSeparatedOn( const r3SceneInitialBox* a, const r3SceneInitialBox* b,
									 const double axis[3], double tolerance )
{
	double lengthSquared = r3SceneDot( axis, axis );
	if ( lengthSquared < 1e-24 )
	{
		return false;
	}
	const double delta[3] = { b->center[0] - a->center[0], b->center[1] - a->center[1],
							  b->center[2] - a->center[2] };
	double distance = fabs( r3SceneDot( delta, axis ) );
	double extent = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		extent += 0.5 * ( fabs( r3SceneDot( a->edges[i], axis ) ) +
						  fabs( r3SceneDot( b->edges[i], axis ) ) );
	}
	return distance + sqrt( lengthSquared ) * tolerance >= extent;
}

static bool r3SceneInitialBoxesDisjoint( const r3ElasticScene* scene )
{
	r3SceneInitialBox boxes[32];
	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		boxes[i] = r3SceneGetInitialBox( scene->bodies + i );
		for ( int j = 0; j < 3; ++j )
		{
			if ( !isfinite( boxes[i].center[j] ) )
			{
				return false;
			}
		}
	}

	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		for ( int j = i + 1; j < scene->bodyCount; ++j )
		{
			const r3SceneInitialBox* a = boxes + i;
			const r3SceneInitialBox* b = boxes + j;
			double tolerance = 1e-10 * scene->h;
			bool separated = false;
			for ( int k = 0; k < 3 && !separated; ++k )
			{
				separated = r3SceneBoxesSeparatedOn( a, b, a->normals[k], tolerance ) ||
							r3SceneBoxesSeparatedOn( a, b, b->normals[k], tolerance );
				for ( int l = 0; l < 3 && !separated; ++l )
				{
					double axis[3];
					r3SceneCross( a->direction[k], b->direction[l], axis );
					separated = r3SceneBoxesSeparatedOn( a, b, axis, tolerance );
				}
			}
			if ( !separated )
			{
				return false;
			}
		}
	}
	return true;
}

r3ElasticScene* r3CreateElasticScene( const r3ElasticSceneBodyDef* defs, int bodyCount, double h )
{
	if ( defs == NULL || bodyCount < 1 || bodyCount > 32 || !( isfinite( h ) && h > 0.0 ) )
	{
		return NULL;
	}
	r3ElasticScene* scene = r3AllocZero( sizeof( *scene ) );
	scene->bodyCount = bodyCount;
	scene->h = h;
	scene->step = 2.0 * h;
	scene->bodies = r3AllocZero( (size_t)bodyCount * sizeof( *scene->bodies ) );
	for ( int i = 0; i < bodyCount; ++i )
	{
		r3ElasticSceneBody* body = scene->bodies + i;
		if ( !r3SceneInitializeBody( body, defs + i, h ) )
		{
			r3DestroyElasticScene( scene );
			return NULL;
		}
		for ( int face = 0; face < 6; ++face )
		{
			int axis = face / 2;
			int* size = body->block->size;
			body->faceStart[face] = scene->faceCount;
			scene->faceCount += size[( axis + 1 ) % 3] * size[( axis + 2 ) % 3];
		}
	}

	if ( !r3SceneInitialBoxesDisjoint( scene ) )
	{
		r3DestroyElasticScene( scene );
		return NULL;
	}

	size_t count = (size_t)scene->faceCount;
	scene->faces = r3Alloc( count * sizeof( *scene->faces ) );
	scene->states = r3Alloc( count * sizeof( *scene->states ) );
	scene->bounds = r3Alloc( count * sizeof( *scene->bounds ) );
	scene->fluxes = r3Alloc( count * sizeof( *scene->fluxes ) );
	scene->nextCenters = r3Alloc( count * sizeof( *scene->nextCenters ) );
	int index = 0;
	for ( int i = 0; i < bodyCount; ++i )
	{
		const r3ElasticSceneBody* body = scene->bodies + i;
		const r3ElasticBlock* block = body->block;
		for ( int f = 0; f < 6; ++f )
		{
			int axis = f / 2;
			int sign = f % 2 == 0 ? -1 : 1;
			int u = ( axis + 1 ) % 3;
			int v = ( axis + 2 ) % 3;
			int xyz[3];
			xyz[axis] = sign > 0 ? block->size[axis] - 1 : 0;
			for ( xyz[u] = 0; xyz[u] < block->size[u]; ++xyz[u] )
			{
				for ( xyz[v] = 0; xyz[v] < block->size[v]; ++xyz[v], ++index )
				{
					int cellIndex = r3SceneCellIndex( block, xyz[0], xyz[1], xyz[2] );
					r3SceneFace* face = scene->faces + index;
					*face = (r3SceneFace){ .body = i,
										   .cell = cellIndex,
										   .axis = axis,
										   .sign = sign,
										   .attachment = -1 };
					const r3BlockCell* cell = block->current + cellIndex;
					double local[3];
					for ( int j = 0; j < 3; ++j )
					{
						local[j] = cell->center[j] + 0.5 * h * sign * cell->deformation[j][axis];
					}
					r3SceneWorldPoint( body, local, face->center );
				}
			}
		}
	}
	return scene;
}

void r3DestroyElasticScene( r3ElasticScene* scene )
{
	if ( scene == NULL )
	{
		return;
	}
	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		r3DestroyElasticBlock( scene->bodies[i].block );
	}
	size_t count = (size_t)scene->faceCount;
	r3Free( scene->faces, count * sizeof( *scene->faces ) );
	r3Free( scene->states, count * sizeof( *scene->states ) );
	r3Free( scene->bounds, count * sizeof( *scene->bounds ) );
	r3Free( scene->fluxes, count * sizeof( *scene->fluxes ) );
	r3Free( scene->nextCenters, count * sizeof( *scene->nextCenters ) );
	r3Free( scene->bodies, (size_t)scene->bodyCount * sizeof( *scene->bodies ) );
	r3Free( scene, sizeof( *scene ) );
}

static void r3SceneBuildFace( const r3ElasticScene* scene, int index, r3SceneFaceState* state )
{
	const r3SceneFace* face = scene->faces + index;
	const r3ElasticSceneBody* body = scene->bodies + face->body;
	const r3ElasticBlock* block = body->block;
	const r3BlockCell* cell = block->current + face->cell;
	int axis = face->axis;
	int u = ( axis + 1 ) % 3, v = ( axis + 2 ) % 3;
	double area[3];
	r3BlockAreaVector( cell->deformation, axis, area );
	state->area = sqrt( r3SceneDot( area, area ) );
	double localNormal[3];
	for ( int i = 0; i < 3; ++i )
	{
		localNormal[i] = face->sign * area[i] / state->area;
	}
	r3SceneWorldVector( body, localNormal, state->normal );
	r3SceneWorldVector( body, cell->beta, state->beta );
	r3SceneWorldPoint( body, cell->center, state->cell );
	state->coveredArea = 0.0;
	state->pressure =
		block->density * face->sign * r3SceneDot( localNormal, cell->flux[axis] + 1 ) / state->area;
	state->impedance = 0.125 * block->density;
	double normalBeta = r3SceneDot( state->beta, state->normal );
	double freeBeta = tanh( atanh( normalBeta ) + state->pressure / state->impedance );
	for ( int i = 0; i < 3; ++i )
	{
		state->freeVelocity[i] = fma( freeBeta - normalBeta, state->normal[i], state->beta[i] );
		state->nextCell[i] = fma( scene->step, state->beta[i], state->cell[i] );
	}

	static const double offsets[4][2] = {
		{ -0.5, -0.5 }, { 0.5, -0.5 }, { 0.5, 0.5 }, { -0.5, 0.5 } };
	for ( int j = 0; j < 4; ++j )
	{
		double local[3], edge[3];
		for ( int i = 0; i < 3; ++i )
		{
			local[i] = scene->h * ( offsets[j][0] * cell->deformation[i][u] +
									face->sign * offsets[j][1] * cell->deformation[i][v] );
		}
		r3SceneWorldVector( body, local, edge );
		for ( int i = 0; i < 3; ++i )
		{
			state->vertex[j][i] = face->center[i] + edge[i];
		}
	}
}

typedef struct r3ScenePoint2
{
	double u, v;
} r3ScenePoint2;

typedef struct r3SceneLine
{
	double u, v, offset;
} r3SceneLine;

static const double r3_maxSceneTraceBeta = 0.25;

enum
{
	r3_maxSceneOverlapPoints = 24
};

typedef struct r3SceneOverlap
{
	double normal[3];
	double u[3], v[3];
	double area;
	r3SceneLine height[2];
	r3ScenePoint2 polygon[r3_maxSceneOverlapPoints];
	int count;
} r3SceneOverlap;

static double r3SceneLineValue( r3SceneLine line, r3ScenePoint2 p )
{
	return line.offset + line.u * p.u + line.v * p.v;
}

static void r3SceneClip( r3SceneOverlap* overlap, r3SceneLine line )
{
	int count = overlap->count;
	if ( count == 0 )
	{
		return;
	}
	r3ScenePoint2 output[r3_maxSceneOverlapPoints];
	int newCount = 0;
	r3ScenePoint2 prior = overlap->polygon[count - 1];
	double previous = r3SceneLineValue( line, prior );
	for ( int i = 0; i < count; ++i )
	{
		r3ScenePoint2 point = overlap->polygon[i];
		double current = r3SceneLineValue( line, point );
		if ( ( previous < 0.0 && current > 0.0 ) || ( previous > 0.0 && current < 0.0 ) )
		{
			double fraction = previous / ( previous - current );
			output[newCount++] = (r3ScenePoint2){ fma( fraction, point.u - prior.u, prior.u ),
												  fma( fraction, point.v - prior.v, prior.v ) };
		}
		if ( current >= 0.0 )
		{
			output[newCount++] = point;
		}
		prior = point;
		previous = current;
	}
	memcpy( overlap->polygon, output, (size_t)newCount * sizeof( *output ) );
	overlap->count = newCount;
}

static void r3SceneMeasureOverlap( r3SceneOverlap* overlap )
{
	double area = 0.0;
	for ( int i = 0; i < overlap->count; ++i )
	{
		r3ScenePoint2 p = overlap->polygon[i];
		r3ScenePoint2 q = overlap->polygon[( i + 1 ) % overlap->count];
		area += p.u * q.v - p.v * q.u;
	}
	overlap->area = 0.5 * area;
}

static bool r3InitSceneOverlap( const r3ElasticScene* scene, const r3SceneFaceState* a,
								const r3SceneFaceState* b, const double centers[2][3],
								r3SceneOverlap* overlap )
{
	double alignment = r3SceneDot( a->normal, b->normal );
	if ( alignment > -0.5 )
	{
		return false;
	}
	double length = sqrt( 2.0 - 2.0 * alignment );
	int axis = 0;
	for ( int i = 0; i < 3; ++i )
	{
		overlap->normal[i] = ( a->normal[i] - b->normal[i] ) / length;
		if ( fabs( overlap->normal[i] ) < fabs( overlap->normal[axis] ) )
		{
			axis = i;
		}
	}
	double basis[3] = { 0 };
	basis[axis] = 1.0;
	r3SceneCross( basis, overlap->normal, overlap->u );
	double uLen = sqrt( r3SceneDot( overlap->u, overlap->u ) );
	for ( int i = 0; i < 3; ++i )
	{
		overlap->u[i] /= uLen;
	}
	r3SceneCross( overlap->normal, overlap->u, overlap->v );
	const r3SceneFaceState* points[2] = { a, b };
	for ( int side = 0; side < 2; ++side )
	{
		const r3SceneFaceState* state = points[side];
		double shift[3];
		for ( int i = 0; i < 3; ++i )
		{
			shift[i] = ( centers[side][i] - centers[0][i] ) / scene->h;
		}
		double denom = r3SceneDot( state->normal, overlap->normal );
		overlap->height[side] = (r3SceneLine){
			-r3SceneDot( state->normal, overlap->u ) / denom,
			-r3SceneDot( state->normal, overlap->v ) / denom,
			r3SceneDot( state->normal, shift ) / denom,
		};
	}
	return true;
}

static void r3SceneProjectFace( const r3ElasticScene* scene, const r3SceneOverlap* overlap,
								const r3SceneFaceState* face, const double origin[3], bool reverse,
								r3ScenePoint2 polygon[4] )
{
	for ( int i = 0; i < 4; ++i )
	{
		int n = reverse ? 3 - i : i;
		double delta[3];
		for ( int j = 0; j < 3; ++j )
		{
			delta[j] = ( face->vertex[n][j] - origin[j] ) / scene->h;
		}
		polygon[i] =
			(r3ScenePoint2){ r3SceneDot( delta, overlap->u ), r3SceneDot( delta, overlap->v ) };
	}
}

static bool r3GetSceneOverlap( const r3ElasticScene* scene, const r3SceneFaceState* a,
							   const r3SceneFaceState* b, const double centers[2][3],
							   double upperGap, double lowerGap, r3SceneOverlap* overlap )
{
	if ( !r3InitSceneOverlap( scene, a, b, centers, overlap ) )
	{
		return false;
	}
	r3ScenePoint2 clip[4];
	overlap->count = 4;
	r3SceneProjectFace( scene, overlap, a, centers[0], false, overlap->polygon );
	// The incident outward winding is reversed in the common plane.
	r3SceneProjectFace( scene, overlap, b, centers[0], true, clip );

	for ( int i = 0; i < 4; ++i )
	{
		r3ScenePoint2 p = clip[i], q = clip[( i + 1 ) % 4];
		double u = p.v - q.v, v = q.u - p.u;
		r3SceneClip( overlap, (r3SceneLine){ u, v, -u * p.u - v * p.v } );
	}

	// Each face height is affine above the common tangent plane. Keep only
	// the part of the overlap that actually meets on this time slice.
	r3SceneLine ha = overlap->height[0], hb = overlap->height[1];
	r3SceneClip( overlap,
				 (r3SceneLine){ ha.u - hb.u, ha.v - hb.v, upperGap + ha.offset - hb.offset } );
	r3SceneClip( overlap,
				 (r3SceneLine){ hb.u - ha.u, hb.v - ha.v, hb.offset - ha.offset - lowerGap } );
	r3SceneMeasureOverlap( overlap );
	return overlap->area > 1e-12;
}

static bool r3SceneCheckSources( const r3ElasticScene* scene, int ia, int ib )
{
	const r3SceneFaceState* a = scene->states + ia;
	const r3SceneFaceState* b = scene->states + ib;
	const r3SceneFace* af = scene->faces + ia;
	const r3SceneFace* bf = scene->faces + ib;
	double dt = scene->step;
	if ( !r3BlockInCone( a->cell, b->nextCell, dt ) || !r3BlockInCone( b->cell, a->nextCell, dt ) )
	{
		return false;
	}

	// The traces may move by at most dt/4 in the candidate step. Check a
	// smaller cone into the old centers, so their eventual updates satisfy
	// the full cone regardless of the other contacts collected this step.
	double traceCone = ( 1.0 - r3_maxSceneTraceBeta ) * dt;
	if ( !r3BlockInCone( a->cell, bf->center, traceCone ) ||
		 !r3BlockInCone( b->cell, af->center, traceCone ) ||
		 !r3BlockInCone( af->center, b->nextCell, dt ) ||
		 !r3BlockInCone( bf->center, a->nextCell, dt ) ||
		 !r3BlockInCone( af->center, bf->center, traceCone ) )
	{
		return false;
	}
	return true;
}

static bool r3SceneCheckCone( const r3ElasticScene* scene, int ia, int ib,
							  const r3SceneOverlap* overlap )
{
	if ( !r3SceneCheckSources( scene, ia, ib ) )
	{
		return false;
	}
	const r3SceneFaceState* a = scene->states + ia;
	const r3SceneFaceState* b = scene->states + ib;
	const r3SceneFace* af = scene->faces + ia;
	const r3SceneFace* bf = scene->faces + ib;
	double dt = scene->step;
	double traceCone = ( 1.0 - r3_maxSceneTraceBeta ) * dt;
	for ( int i = 0; i < overlap->count; ++i )
	{
		r3ScenePoint2 p = overlap->polygon[i];
		// For shallow penetration, check both sides of the clipped segment.
		// These vertices bound the exchange region by convexity of the cone.
		for ( int side = 0; side < 2; ++side )
		{
			double height = r3SceneLineValue( overlap->height[side], p );
			double event[3];
			for ( int j = 0; j < 3; ++j )
			{
				event[j] = af->center[j] + scene->h * ( p.u * overlap->u[j] + p.v * overlap->v[j] +
														height * overlap->normal[j] );
			}
			if ( !r3BlockInCone( event, a->nextCell, dt ) ||
				 !r3BlockInCone( event, b->nextCell, dt ) ||
				 !r3BlockInCone( event, af->center, traceCone ) ||
				 !r3BlockInCone( event, bf->center, traceCone ) )
			{
				return false;
			}
		}
	}
	return true;
}

static void r3SceneAddImpulse( r3ElasticScene* scene, int index, const r3SceneOverlap* overlap,
							   double pressure, double contactBeta, double orientation )
{
	const r3SceneFace* face = scene->faces + index;
	r3SceneFaceState* state = scene->states + index;
	const r3ElasticSceneBody* body = scene->bodies + face->body;
	const double* normal = overlap->normal;
	double localNormal[3];
	r3SceneLocalVector( body, normal, localNormal );
	r3BlockFaceFlux* flux = scene->fluxes + index;
	double traction = orientation * pressure * overlap->area;
	flux->balance[0] += contactBeta * traction;
	double fraction = overlap->area / state->area;
	double change = fraction * ( contactBeta - r3SceneDot( state->freeVelocity, normal ) );
	for ( int i = 0; i < 3; ++i )
	{
		flux->balance[i + 1] += traction * localNormal[i];
		flux->velocity[i] += change * localNormal[i];
	}
	state->coveredArea += overlap->area;
}

static bool r3SceneMatchTraction( const r3SceneFaceState* a, const r3SceneFaceState* b,
								  const double normal[3], bool attached, double* speed,
								  double* pressure )
{
	double etaA = atanh( r3SceneDot( a->beta, normal ) ) + a->pressure / a->impedance;
	double etaB = atanh( r3SceneDot( b->beta, normal ) ) - b->pressure / b->impedance;
	if ( !attached && etaA <= etaB )
	{
		return false;
	}
	double scale = fmax( a->impedance, b->impedance );
	double za = a->impedance / scale, zb = b->impedance / scale;
	double weightA = za / ( za + zb ), weightB = zb / ( za + zb );
	*speed = tanh( weightA * etaA + weightB * etaB );
	*pressure = fmin( a->impedance * weightB, b->impedance * weightA ) * ( etaA - etaB );
	return true;
}

static double r3SceneSweptArea( const r3ElasticScene* scene, int ia, int ib,
								const r3SceneOverlap* overlap, double fromA, double closing )
{
	const r3SceneFaceState* a = scene->states + ia;
	const r3SceneFaceState* b = scene->states + ib;
	const double* af = scene->faces[ia].center;
	const double* bf = scene->faces[ib].center;
	double fractions[r3_maxSceneOverlapPoints];
	for ( int i = 0; i < overlap->count; ++i )
	{
		r3ScenePoint2 p = overlap->polygon[i];
		double hA = r3SceneLineValue( overlap->height[0], p );
		double gap = r3SceneLineValue( overlap->height[1], p ) - hA;
		double flight = fmax( 0.0, scene->h * gap / closing );
		double event[3];
		for ( int j = 0; j < 3; ++j )
		{
			event[j] =
				af[j] +
				scene->h * ( p.u * overlap->u[j] + p.v * overlap->v[j] + hA * overlap->normal[j] ) +
				flight * fromA * overlap->normal[j];
		}
		double left = scene->step - flight;
		double trace = left - r3_maxSceneTraceBeta * scene->step;
		if ( trace <= 0.0 || !r3BlockInCone( event, a->nextCell, left ) ||
			 !r3BlockInCone( event, b->nextCell, left ) || !r3BlockInCone( event, af, trace ) ||
			 !r3BlockInCone( event, bf, trace ) )
		{
			return 0.0;
		}
		fractions[i] = left / scene->step;
	}

	// Arrival time is affine on the positive-gap polygon. Integrate the
	// remaining contact time exactly in each triangle.
	double weightedArea = 0.0;
	r3ScenePoint2 origin = overlap->polygon[0];
	for ( int i = 1; i + 1 < overlap->count; ++i )
	{
		r3ScenePoint2 p = overlap->polygon[i], q = overlap->polygon[i + 1];
		double triangle = 0.5 * ( ( p.u - origin.u ) * ( q.v - origin.v ) -
								  ( p.v - origin.v ) * ( q.u - origin.u ) );
		weightedArea += triangle * ( fractions[0] + fractions[i] + fractions[i + 1] ) / 3.0;
	}
	return weightedArea;
}

static void r3SceneClipMovingFace( const r3ElasticScene* scene, r3SceneOverlap* overlap,
								   const r3SceneFaceState* face, const double origin[3],
								   bool reverse, r3SceneLine gap, double closing )
{
	r3ScenePoint2 polygon[4];
	r3SceneProjectFace( scene, overlap, face, origin, reverse, polygon );
	double moveU = r3SceneDot( face->freeVelocity, overlap->u );
	double moveV = r3SceneDot( face->freeVelocity, overlap->v );
	for ( int i = 0; i < 4; ++i )
	{
		r3ScenePoint2 p = polygon[i], q = polygon[( i + 1 ) % 4];
		double u = p.v - q.v, v = q.u - p.u;
		double travel = ( u * moveU + v * moveV ) / closing;
		// At the meeting time, the original edge has translated by
		// gap/closing times the face velocity (in units of h).
		r3SceneClip( overlap, (r3SceneLine){ u - travel * gap.u, v - travel * gap.v,
											 -u * p.u - v * p.v - travel * gap.offset } );
	}
}

static void r3SceneExchangeSwept( r3ElasticScene* scene, int ia, int ib,
								  const double centers[2][3] )
{
	const r3SceneFaceState* a = scene->states + ia;
	const r3SceneFaceState* b = scene->states + ib;
	r3SceneOverlap overlap;
	if ( !r3InitSceneOverlap( scene, a, b, centers, &overlap ) )
	{
		return;
	}
	double fromA =
		r3SceneDot( a->freeVelocity, a->normal ) / r3SceneDot( a->normal, overlap.normal );
	double fromB =
		r3SceneDot( b->freeVelocity, b->normal ) / r3SceneDot( b->normal, overlap.normal );
	double closing = fromA - fromB;
	if ( !( closing > 0.0 ) )
	{
		return;
	}
	r3SceneLine ha = overlap.height[0], hb = overlap.height[1];
	double horizon = ( 1.0 - r3_maxSceneTraceBeta ) * scene->step;
	double reach = ( closing / scene->h ) * horizon;
	if ( !( reach > 1e-10 ) )
	{
		return;
	}

	// Bound the swept footprint of A before clipping against both faces
	// at their meeting time. Starting overlap is not required.
	r3ScenePoint2 footprint[4];
	r3SceneProjectFace( scene, &overlap, a, centers[0], false, footprint );
	double minU = footprint[0].u, maxU = minU;
	double minV = footprint[0].v, maxV = minV;
	for ( int i = 1; i < 4; ++i )
	{
		minU = fmin( minU, footprint[i].u );
		maxU = fmax( maxU, footprint[i].u );
		minV = fmin( minV, footprint[i].v );
		maxV = fmax( maxV, footprint[i].v );
	}
	double moveU = ( horizon / scene->h ) * r3SceneDot( a->freeVelocity, overlap.u );
	double moveV = ( horizon / scene->h ) * r3SceneDot( a->freeVelocity, overlap.v );
	minU += fmin( moveU, 0.0 );
	maxU += fmax( moveU, 0.0 );
	minV += fmin( moveV, 0.0 );
	maxV += fmax( moveV, 0.0 );
	overlap.count = 4;
	overlap.polygon[0] = (r3ScenePoint2){ minU, minV };
	overlap.polygon[1] = (r3ScenePoint2){ maxU, minV };
	overlap.polygon[2] = (r3ScenePoint2){ maxU, maxV };
	overlap.polygon[3] = (r3ScenePoint2){ minU, maxV };

	r3SceneLine gap = { hb.u - ha.u, hb.v - ha.v, hb.offset - ha.offset };
	r3SceneClip( &overlap, (r3SceneLine){ gap.u, gap.v, gap.offset - 1e-10 } );
	r3SceneClip( &overlap, (r3SceneLine){ -gap.u, -gap.v, reach - gap.offset } );
	r3SceneClipMovingFace( scene, &overlap, a, centers[0], false, gap, closing );
	r3SceneClipMovingFace( scene, &overlap, b, centers[0], true, gap, closing );
	r3SceneMeasureOverlap( &overlap );
	double pressure, speed;
	if ( overlap.area <= 1e-12 ||
		 !r3SceneMatchTraction( a, b, overlap.normal, false, &speed, &pressure ) ||
		 !r3SceneCheckSources( scene, ia, ib ) )
	{
		return;
	}

	overlap.area = r3SceneSweptArea( scene, ia, ib, &overlap, fromA, closing );
	if ( overlap.area > 0.0 )
	{
		r3SceneAddImpulse( scene, ia, &overlap, pressure, speed, 1.0 );
		r3SceneAddImpulse( scene, ib, &overlap, pressure, speed, -1.0 );
	}
}

static bool r3SceneExchange( r3ElasticScene* scene, int ia, int ib, bool attached )
{
	const r3SceneFaceState* a = scene->states + ia;
	const r3SceneFaceState* b = scene->states + ib;
	double centers[2][3];
	memcpy( centers[0], scene->faces[ia].center, sizeof( centers[0] ) );
	memcpy( centers[1], scene->faces[ib].center, sizeof( centers[1] ) );
	r3SceneOverlap overlap;
	if ( r3GetSceneOverlap( scene, a, b, (const double ( * )[3])centers, attached ? 0.2 : 1e-10,
							-0.5, &overlap ) )
	{
		double speed, pressure;
		if ( r3SceneMatchTraction( a, b, overlap.normal, attached, &speed, &pressure ) )
		{
			for ( int i = 0; i < overlap.count; ++i )
			{
				r3ScenePoint2 point = overlap.polygon[i];
				double gap = r3SceneLineValue( overlap.height[1], point ) -
							 r3SceneLineValue( overlap.height[0], point );
				if ( gap < -0.2 )
				{
					return false;
				}
			}
			if ( !r3SceneCheckCone( scene, ia, ib, &overlap ) )
			{
				return false;
			}
			r3SceneAddImpulse( scene, ia, &overlap, pressure, speed, 1.0 );
			r3SceneAddImpulse( scene, ib, &overlap, pressure, speed, -1.0 );
		}
	}
	else if ( attached )
	{
		return false;
	}

	if ( !attached )
	{
		r3SceneExchangeSwept( scene, ia, ib, (const double ( * )[3])centers );
	}
	return true;
}

static int r3CompareSceneFaceBounds( const void* p, const void* q )
{
	const r3SceneFaceBounds* a = p;
	const r3SceneFaceBounds* b = q;
	if ( a->min[0] != b->min[0] )
	{
		return a->min[0] < b->min[0] ? -1 : 1;
	}
	return a->face - b->face;
}

bool r3ElasticScene_Attach( r3ElasticScene* scene, r3ElasticFaceId a, r3ElasticFaceId b )
{
	int ia = r3SceneFaceIndex( scene, a );
	int ib = r3SceneFaceIndex( scene, b );
	if ( ia < 0 || ib < 0 || scene->steps != 0 || a.bodyIndex == b.bodyIndex ||
		 scene->faces[ia].attachment >= 0 || scene->faces[ib].attachment >= 0 )
	{
		return false;
	}
	r3SceneFaceState fa, fb;
	r3SceneBuildFace( scene, ia, &fa );
	r3SceneBuildFace( scene, ib, &fb );
	double centers[2][3];
	memcpy( centers[0], scene->faces[ia].center, sizeof( centers[0] ) );
	memcpy( centers[1], scene->faces[ib].center, sizeof( centers[1] ) );
	r3SceneOverlap overlap;
	if ( !r3GetSceneOverlap( scene, &fa, &fb, (const double ( * )[3])centers, 1e-10, -1e-10,
							 &overlap ) )
	{
		return false;
	}
	scene->faces[ia].attachment = ib;
	scene->faces[ib].attachment = ia;
	return true;
}

bool r3ElasticScene_Step( r3ElasticScene* scene )
{
	if ( scene == NULL || scene->steps == UINT64_MAX ||
		 !isfinite( (double)( scene->steps + 1 ) * scene->step ) )
	{
		return false;
	}

	for ( int i = 0; i < scene->faceCount; ++i )
	{
		const r3SceneFace* face = scene->faces + i;
		r3SceneFaceState* state = scene->states + i;
		r3SceneBuildFace( scene, i, state );
		r3BlockFaceFlux* flux = scene->fluxes + i;
		memset( flux, 0, sizeof( *flux ) );
		r3SceneLocalVector( scene->bodies + face->body, state->freeVelocity, flux->velocity );

		r3SceneFaceBounds* bounds = scene->bounds + i;
		bounds->face = i;
		for ( int j = 0; j < 3; ++j )
		{
			double min = state->vertex[0][j], max = min;
			for ( int k = 1; k < 4; ++k )
			{
				min = fmin( min, state->vertex[k][j] );
				max = fmax( max, state->vertex[k][j] );
			}
			if ( !isfinite( min ) || !isfinite( max ) )
			{
				return false;
			}
			double travel = scene->step * state->freeVelocity[j];
			bounds->min[j] = min + fmin( travel, 0.0 ) - 0.25 * scene->h;
			bounds->max[j] = max + fmax( travel, 0.0 ) + 0.25 * scene->h;
		}
	}

	for ( int i = 0; i < scene->faceCount; ++i )
	{
		int attached = scene->faces[i].attachment;
		if ( attached > i && !r3SceneExchange( scene, i, attached, true ) )
		{
			return false;
		}
	}
	qsort( scene->bounds, (size_t)scene->faceCount, sizeof( *scene->bounds ),
		   r3CompareSceneFaceBounds );
	for ( int i = 0; i < scene->faceCount; ++i )
	{
		const r3SceneFaceBounds* a = scene->bounds + i;
		const r3SceneFace* af = scene->faces + a->face;
		for ( int j = i + 1; j < scene->faceCount && scene->bounds[j].min[0] <= a->max[0]; ++j )
		{
			const r3SceneFaceBounds* b = scene->bounds + j;
			if ( scene->faces[b->face].body == af->body || af->attachment == b->face ||
				 a->max[1] < b->min[1] || b->max[1] < a->min[1] || a->max[2] < b->min[2] ||
				 b->max[2] < a->min[2] )
			{
				continue;
			}
			if ( !r3SceneExchange( scene, a->face, b->face, false ) )
			{
				return false;
			}
		}
	}

	for ( int i = 0; i < scene->faceCount; ++i )
	{
		const r3SceneFace* face = scene->faces + i;
		const r3SceneFaceState* state = scene->states + i;
		const r3BlockFaceFlux* flux = scene->fluxes + i;
		if ( state->coveredArea > 1.125 * state->area ||
			 !( r3SceneDot( flux->velocity, flux->velocity ) <=
				r3_maxSceneTraceBeta * r3_maxSceneTraceBeta ) )
		{
			return false;
		}
		double beta[3];
		r3SceneWorldVector( scene->bodies + face->body, flux->velocity, beta );
		for ( int j = 0; j < 3; ++j )
		{
			scene->nextCenters[i][j] = fma( scene->step, beta[j], face->center[j] );
		}
		if ( !r3BlockInCone( state->cell, scene->nextCenters[i], scene->step ) ||
			 !r3BlockInCone( face->center, state->nextCell, scene->step ) )
		{
			return false;
		}
	}

	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		const r3ElasticSceneBody* body = scene->bodies + i;
		const r3BlockFaceFlux* byFace[6];
		for ( int j = 0; j < 6; ++j )
		{
			byFace[j] = scene->fluxes + body->faceStart[j];
		}
		if ( !r3PrepareElasticBoundaryStep( body->block, byFace ) )
		{
			return false;
		}
	}
	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		r3PublishBlockStep( scene->bodies[i].block );
	}
	for ( int i = 0; i < scene->faceCount; ++i )
	{
		memcpy( scene->faces[i].center, scene->nextCenters[i], sizeof( scene->faces[i].center ) );
	}
	scene->steps += 1;
	return true;
}

double r3ElasticScene_GetTime( const r3ElasticScene* scene )
{
	return scene == NULL ? NAN : (double)scene->steps * scene->step;
}

r3ElasticAdvanceResult r3ElasticScene_AdvanceTo( r3ElasticScene* scene, double targetCT,
												 int stepLimit )
{
	if ( scene == NULL || stepLimit <= 0 ||
		 !( isfinite( targetCT ) && targetCT >= r3ElasticScene_GetTime( scene ) ) )
	{
		return r3_elasticAdvanceInvalid;
	}
	for ( int count = 0;
		  scene->steps < UINT64_MAX && (double)( scene->steps + 1 ) * scene->step <= targetCT;
		  ++count )
	{
		if ( count == stepLimit )
		{
			return r3_elasticAdvanceStepLimit;
		}
		if ( !r3ElasticScene_Step( scene ) )
		{
			return r3_elasticAdvanceInvalid;
		}
	}
	return r3_elasticAdvanceComplete;
}

bool r3ElasticScene_SetCellVelocity( r3ElasticScene* scene, int bodyIndex, int i, int j, int k,
									 const double beta[3] )
{
	if ( scene == NULL || beta == NULL || bodyIndex < 0 || bodyIndex >= scene->bodyCount )
	{
		return false;
	}
	const r3ElasticSceneBody* body = scene->bodies + bodyIndex;
	double local[3];
	r3SceneLocalVector( body, beta, local );
	return r3ElasticBlock_SetVelocity( body->block, i, j, k, local );
}

bool r3ElasticScene_GetCell( const r3ElasticScene* scene, int bodyIndex, int i, int j, int k,
							 double position[3], double beta[3] )
{
	if ( scene == NULL || bodyIndex < 0 || bodyIndex >= scene->bodyCount )
	{
		return false;
	}
	const r3ElasticSceneBody* body = scene->bodies + bodyIndex;
	int index = r3SceneCellIndex( body->block, i, j, k );
	if ( index < 0 )
	{
		return false;
	}
	const r3BlockCell* cell = body->block->current + index;
	if ( position != NULL )
	{
		r3SceneWorldPoint( body, cell->center, position );
	}
	if ( beta != NULL )
	{
		r3SceneWorldVector( body, cell->beta, beta );
	}
	return true;
}

bool r3ElasticScene_GetFace( const r3ElasticScene* scene, r3ElasticFaceId face,
							 r3ElasticFacePatch* patch )
{
	int index = r3SceneFaceIndex( scene, face );
	if ( index < 0 || patch == NULL )
	{
		return false;
	}
	r3SceneFaceState state;
	r3SceneBuildFace( scene, index, &state );
	memcpy( patch->corners, state.vertex, sizeof( patch->corners ) );
	memcpy( patch->normal, state.normal, sizeof( patch->normal ) );
	patch->area = state.area * scene->h * scene->h;
	return true;
}

bool r3ElasticScene_GetEnergyMomentum( const r3ElasticScene* scene, int bodyIndex,
									   double energyMomentum[4] )
{
	if ( scene == NULL || energyMomentum == NULL || bodyIndex < -1 ||
		 bodyIndex >= scene->bodyCount )
	{
		return false;
	}
	double sum[4] = { 0 };
	int start = bodyIndex == -1 ? 0 : bodyIndex;
	int end = bodyIndex == -1 ? scene->bodyCount : bodyIndex + 1;
	for ( int i = start; i < end; ++i )
	{
		const r3ElasticSceneBody* body = scene->bodies + i;
		double material[4], momentum[3];
		r3ElasticBlock_GetEnergyMomentum( body->block, material );
		r3SceneWorldVector( body, material + 1, momentum );
		sum[0] += material[0];
		for ( int j = 0; j < 3; ++j )
		{
			sum[j + 1] += momentum[j];
		}
	}
	memcpy( energyMomentum, sum, sizeof( sum ) );
	return true;
}
