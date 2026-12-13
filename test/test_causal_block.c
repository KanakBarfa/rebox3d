// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

#include <math.h>

static int CausalBlockStrikeTest( void )
{
	enum
	{
		nx = 11,
		ny = 7,
		nz = 7,
		y0 = 3,
		z0 = 3
	};
	double h = 0.2;
	r3ElasticBlock* block = r3CreateElasticBlock( nx, ny, nz, h, 2.0 );
	ENSURE( block != NULL );
	const double kick[3] = { 0.02, -0.01, 0.015 };
	ENSURE( r3ElasticBlock_SetVelocity( block, 0, y0, z0, kick ) );
	double initial[4];
	r3ElasticBlock_GetEnergyMomentum( block, initial );
	for ( int tick = 1; tick <= 15; ++tick )
	{
		ENSURE( r3ElasticBlock_Step( block ) );
		double ct = r3ElasticBlock_GetTime( block );
		ENSURE_SMALL( ct - tick * 1.25 * h, 1e-14 );
		double integrated[4];
		r3ElasticBlock_GetEnergyMomentum( block, integrated );
		for ( int mu = 0; mu < 4; ++mu )
		{
			ENSURE_SMALL( integrated[mu] - initial[mu], 2e-13 );
		}
		for ( int i = 0; i < nx; ++i )
		{
			for ( int j = 0; j < ny; ++j )
			{
				for ( int k = 0; k < nz; ++k )
				{
					const double initialCenter[3] = { h * ( i + 0.5 ), h * ( j + 0.5 ),
													  h * ( k + 0.5 ) };
					double center[3];
					r3ElasticGridCell cell;
					ENSURE( r3ElasticBlock_GetCell( block, i, j, k, center, &cell ) );
					double dx = center[0] - 0.5 * h;
					double dy = center[1] - ( y0 + 0.5 ) * h;
					double dz = center[2] - ( z0 + 0.5 ) * h;
					if ( dx * dx + dy * dy + dz * dz > ct * ct )
					{
						for ( int n = 0; n < 3; ++n )
						{
							ENSURE( center[n] == initialCenter[n] && cell.beta[n] == 0.0 );
						}
					}
				}
			}
		}
	}
	double far[3], near[3];
	r3ElasticGridCell response;
	ENSURE( r3ElasticBlock_GetCell( block, 0, y0, z0, near, NULL ) );
	ENSURE( near[0] > 0.5 * h && near[1] < ( y0 + 0.5 ) * h );
	ENSURE( r3ElasticBlock_GetCell( block, nx - 1, y0, z0, far, &response ) );
	ENSURE( fabs( response.beta[0] ) > 1e-10 );
	ENSURE( far[0] != ( nx - 0.5 ) * h );
	r3DestroyElasticBlock( block );
	return 0;
}

static int CheckFreeBlockMode( int divisions, double* error )
{
	double h = 1.0 / divisions;
	double amplitude = 1e-5;
	double pi = acos( -1.0 );
	r3ElasticBlock* block = r3CreateElasticBlock( divisions, 3, 3, h, 1.0 );
	ENSURE( block != NULL );
	for ( int i = 0; i < divisions; ++i )
	{
		const double beta[3] = { amplitude * cos( pi * h * ( i + 0.5 ) ), 0, 0 };
		for ( int j = 0; j < 3; ++j )
		{
			for ( int k = 0; k < 3; ++k )
			{
				ENSURE( r3ElasticBlock_SetVelocity( block, i, j, k, beta ) );
			}
		}
	}
	for ( int tick = 0; tick < divisions; ++tick )
	{
		ENSURE( r3ElasticBlock_Step( block ) );
	}
	double ct = r3ElasticBlock_GetTime( block );
	*error = 0.0;
	for ( int i = 0; i < divisions; ++i )
	{
		double x = h * ( i + 0.5 );
		double center[3];
		r3ElasticGridCell sample;
		ENSURE( r3ElasticBlock_GetCell( block, i, 1, 1, center, &sample ) );
		ENSURE_SMALL( sample.beta[1], 1e-10 );
		ENSURE_SMALL( sample.beta[2], 1e-10 );
		double expectedVelocity = cos( pi * x ) * cos( 0.125 * pi * ct );
		double velocityError = sample.beta[0] / amplitude - expectedVelocity;
		double expectedCenter = cos( pi * x ) * sin( 0.125 * pi * ct ) / ( 0.125 * pi );
		double centerError = ( center[0] - x ) / amplitude - expectedCenter;
		*error += ( velocityError * velocityError + centerError * centerError ) / divisions;
	}
	*error = sqrt( *error );
	r3DestroyElasticBlock( block );
	return 0;
}

static int CausalBlockFreeFaceTest( void )
{
	double coarse, fine;
	ENSURE( CheckFreeBlockMode( 16, &coarse ) == 0 );
	ENSURE( CheckFreeBlockMode( 32, &fine ) == 0 );
	ENSURE( fine < 0.65 * coarse );
	return 0;
}

static int CausalBlockLocalContactTest( void )
{
	enum
	{
		leftNx = 4,
		rightNx = 6,
		ny = 7,
		nz = 7,
		y0 = 3,
		z0 = 3
	};
	double h = 0.2;
	r3ElasticBlockPair* pair =
		r3CreateElasticBlockPair( leftNx, rightNx, ny, nz, h, 2.0, 3.0, 0.0 );
	ENSURE( pair != NULL );
	const double kick[3] = { 0.035, -0.02, 0.015 };
	ENSURE( r3ElasticBlockPair_SetVelocity( pair, 0, leftNx - 1, y0, z0, kick ) );
	const r3ElasticBlock* left = r3ElasticBlockPair_GetBlock( pair, 0 );
	const r3ElasticBlock* right = r3ElasticBlockPair_GetBlock( pair, 1 );
	double initialA[4], initialB[4];
	r3ElasticBlock_GetEnergyMomentum( left, initialA );
	r3ElasticBlock_GetEnergyMomentum( right, initialB );
	for ( int tick = 1; tick <= 12; ++tick )
	{
		ENSURE( r3ElasticBlockPair_Step( pair ) );
		double ct = r3ElasticBlock_GetTime( left );
		ENSURE( ct == r3ElasticBlock_GetTime( right ) );
		double bodyA[4], bodyB[4];
		r3ElasticBlock_GetEnergyMomentum( left, bodyA );
		r3ElasticBlock_GetEnergyMomentum( right, bodyB );
		for ( int mu = 0; mu < 4; ++mu )
		{
			ENSURE_SMALL( bodyA[mu] + bodyB[mu] - initialA[mu] - initialB[mu], 1e-12 );
		}
		if ( tick == 2 )
		{
			r3ElasticFacePatch tilted;
			ENSURE( r3ElasticBlock_GetFacePatch( left, 0, true, y0 + 1, z0, &tilted ) );
			ENSURE( fabs( tilted.normal[1] ) > 1e-5 );
			ENSURE( fabs( bodyB[2] ) + fabs( bodyB[3] ) > 1e-12 );
		}
		if ( tick == 1 )
		{
			ENSURE( bodyB[1] > 0.0 && bodyB[0] > initialB[0] );
			ENSURE_SMALL( bodyB[2], 1e-15 );
			ENSURE_SMALL( bodyB[3], 1e-15 );
		}
		for ( int i = 0; i < rightNx; ++i )
		{
			for ( int j = 0; j < ny; ++j )
			{
				for ( int k = 0; k < nz; ++k )
				{
					double center[3];
					r3ElasticGridCell cell;
					ENSURE( r3ElasticBlock_GetCell( right, i, j, k, center, &cell ) );
					double dx = center[0] - ( leftNx - 0.5 ) * h;
					double dy = center[1] - ( y0 + 0.5 ) * h;
					double dz = center[2] - ( z0 + 0.5 ) * h;
					if ( dx * dx + dy * dy + dz * dz > ct * ct )
					{
						ENSURE( cell.beta[0] == 0.0 && cell.beta[1] == 0.0 && cell.beta[2] == 0.0 );
					}
				}
			}
		}
	}
	r3DestroyElasticBlockPair( pair );
	return 0;
}

static int CausalBlockGapTest( void )
{
	enum
	{
		extent = 5
	};
	double h = 0.125;
	double gap = 0.012;
	r3ElasticBlockPair* pair = r3CreateElasticBlockPair( extent, extent, 3, 3, h, 1.0, 1.0, gap );
	ENSURE( pair != NULL );
	const double velocities[2][3] = { { 0.025 }, { -0.025 } };
	for ( int side = 0; side < 2; ++side )
	{
		for ( int i = 0; i < extent; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				for ( int k = 0; k < 3; ++k )
				{
					ENSURE(
						r3ElasticBlockPair_SetVelocity( pair, side, i, j, k, velocities[side] ) );
				}
			}
		}
	}
	const r3ElasticBlock* body = r3ElasticBlockPair_GetBlock( pair, 1 );
	double initial[4];
	r3ElasticBlock_GetEnergyMomentum( body, initial );
	ENSURE( r3ElasticBlockPair_Step( pair ) );
	double after[4], measuredGap;
	r3ElasticBlock_GetEnergyMomentum( body, after );
	ENSURE_SMALL( after[1] - initial[1], 1e-15 );
	ENSURE( r3ElasticBlockPair_GetGap( pair, 1, 1, &measuredGap ) && measuredGap > 0.0 &&
			measuredGap < gap );

	ENSURE( r3ElasticBlockPair_Step( pair ) );
	r3ElasticBlock_GetEnergyMomentum( body, after );
	ENSURE_SMALL( after[1] - initial[1], 1e-15 );
	ENSURE( r3ElasticBlockPair_GetGap( pair, 1, 1, &measuredGap ) && measuredGap == 0.0 );
	ENSURE( r3ElasticBlockPair_Step( pair ) );
	r3ElasticBlock_GetEnergyMomentum( body, after );
	ENSURE( after[1] > initial[1] );
	r3DestroyElasticBlockPair( pair );
	return 0;
}

static int CausalBlockAttachmentTest( void )
{
	r3ElasticBlockPair* pair = r3CreateElasticBlockPair( 4, 4, 5, 5, 0.125, 2.0, 1.0, 0.0 );
	ENSURE( pair != NULL && r3ElasticBlockPair_AttachPatch( pair, 2, 2 ) );
	const double pull[3] = { -0.02, 0, 0 };
	ENSURE( r3ElasticBlockPair_SetVelocity( pair, 0, 3, 2, 2, pull ) );
	ENSURE( r3ElasticBlockPair_SetVelocity( pair, 0, 3, 3, 3, pull ) );
	ENSURE( r3ElasticBlockPair_Step( pair ) );
	const r3ElasticBlock* right = r3ElasticBlockPair_GetBlock( pair, 1 );
	r3ElasticGridCell coupled, quiet;
	ENSURE( r3ElasticBlock_GetCell( right, 0, 2, 2, NULL, &coupled ) && coupled.beta[0] < 0.0 );
	ENSURE( r3ElasticBlock_GetCell( right, 0, 3, 3, NULL, &quiet ) && quiet.beta[0] == 0.0 );
	ENSURE( r3ElasticBlock_GetCell( right, 3, 2, 2, NULL, &quiet ) && quiet.beta[0] == 0.0 );
	double gap;
	ENSURE( r3ElasticBlockPair_GetGap( pair, 2, 2, &gap ) && gap == 0.0 );
	ENSURE( r3ElasticBlockPair_GetGap( pair, 3, 3, &gap ) && gap > 0.0 );
	r3DestroyElasticBlockPair( pair );
	return 0;
}

static int CausalBlockEngineTest( void )
{
	r3ElasticBlockPair* pair = r3CreateElasticBlockPair( 4, 4, 4, 4, 0.125, 1.0, 2.0, 0.0 );
	ENSURE( pair != NULL && r3ElasticBlockPair_SetIncomingMotion( pair, 0.012, -0.008 ) );
	r3WorldId id = r3CreateWorldWithElasticBlocks( pair, 2.0, 2 );
	ENSURE( r3World_IsValid( id ) );
	ENSURE( r3World_GetElasticBlocks( id ) == pair && r3World_GetPrismWorld( id ) == NULL );
	r3BodyDef rigid = r3DefaultBodyDef();
	ENSURE( R3_IS_NULL( r3CreateBody( id, &rigid ) ) );
	const r3ElasticBlock* body = r3ElasticBlockPair_GetBlock( pair, 0 );
	r3World_Step( id, 0.03125f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( id ) == r3_elasticAdvanceComplete );
	ENSURE( r3ElasticBlock_GetTime( body ) == 0.0 );
	r3World_Step( id, 0.21875f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( id ) == r3_elasticAdvanceStepLimit );
	ENSURE( r3ElasticBlock_GetTime( body ) == 0.3125 );
	r3World_Step( id, 0.0f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( id ) == r3_elasticAdvanceComplete );
	ENSURE( r3ElasticBlock_GetTime( body ) == 0.46875 );
	r3DestroyWorld( id );
	ENSURE( r3World_GetElasticBlocks( id ) == NULL );
	return 0;
}

static int CheckBlockCollisionBoost( int extent, double boost, double impulse[2] )
{
	double h = 1.0 / extent;
	double leftBeta = 0.009;
	double rightBeta = -0.006;
	double leftDensity = 1.0, rightDensity = 1.5;
	double contact = tanh( ( leftDensity * atanh( leftBeta ) + rightDensity * atanh( rightBeta ) ) /
						   ( leftDensity + rightDensity ) );
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	double target = 0.6 * gamma * ( 1.0 + contact * boost );
	r3ElasticBlockPair* pair =
		r3CreateElasticBlockPair( extent, extent, 3, 3, h, leftDensity, rightDensity, 0.0 );
	ENSURE( pair != NULL );
	double labLeft = ( leftBeta + boost ) / ( 1.0 + leftBeta * boost );
	double labRight = ( rightBeta + boost ) / ( 1.0 + rightBeta * boost );
	ENSURE( r3ElasticBlockPair_SetIncomingMotion( pair, labLeft, labRight ) );
	const r3ElasticBlock* body = r3ElasticBlockPair_GetBlock( pair, 1 );
	const r3ElasticBlock* left = r3ElasticBlockPair_GetBlock( pair, 0 );
	double initial[4], initialLeft[4], before[4], after[4];
	r3ElasticBlock_GetEnergyMomentum( body, initial );
	r3ElasticBlock_GetEnergyMomentum( left, initialLeft );
	double area = 9.0 * h * h;
	double expectedRightEnergy = area * rightDensity / sqrt( 1.0 - labRight * labRight );
	ENSURE_SMALL( initial[0] - expectedRightEnergy, 1e-13 );
	double start, end = 0.0;
	do
	{
		start = end;
		r3ElasticBlock_GetEnergyMomentum( body, before );
		ENSURE( r3ElasticBlockPair_Step( pair ) );
		end = r3ElasticBlock_GetTime( body );
	}
	while ( end < target );
	r3ElasticBlock_GetEnergyMomentum( body, after );
	double remaining[4];
	r3ElasticBlock_GetEnergyMomentum( left, remaining );
	double fraction = ( target - start ) / ( end - start );
	for ( int mu = 0; mu <= 1; ++mu )
	{
		ENSURE_SMALL( after[mu] + remaining[mu] - initial[mu] - initialLeft[mu], 1e-12 );
		impulse[mu] = ( before[mu] - initial[mu] + fraction * ( after[mu] - before[mu] ) ) / area;
	}
	r3DestroyElasticBlockPair( pair );
	return 0;
}

static int CausalBlockCollisionBoostTest( void )
{
	const int meshes[] = { 12, 24 };
	const double boost = 0.045;
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	for ( int i = 0; i < ARRAY_COUNT( meshes ); ++i )
	{
		double rest[2], lab[2];
		ENSURE( CheckBlockCollisionBoost( meshes[i], 0.0, rest ) == 0 );
		ENSURE( CheckBlockCollisionBoost( meshes[i], boost, lab ) == 0 );
		ENSURE( rest[1] > 0.0 );
		double mismatchE = ( lab[0] - gamma * ( rest[0] + boost * rest[1] ) ) / rest[1];
		double mismatchP = ( lab[1] - gamma * ( rest[1] + boost * rest[0] ) ) / rest[1];
		printf( "    h=1/%d: boosted contact work mismatch %.3g, impulse mismatch %.3g\n",
				meshes[i], mismatchE, mismatchP );
		ENSURE_SMALL( lab[0] - gamma * ( rest[0] + boost * rest[1] ), 0.004 * rest[1] );
		ENSURE_SMALL( lab[1] - gamma * ( rest[1] + boost * rest[0] ), 0.02 * rest[1] );
	}
	return 0;
}

static int CausalBlockSurfaceGeometryTest( void )
{
	const int extent[3] = { 3, 4, 5 };
	const double h = 0.125;
	r3ElasticBlock* block = r3CreateElasticBlock( extent[0], extent[1], extent[2], h, 1.0 );
	ENSURE( block != NULL );
	for ( int axis = 0; axis < 3; ++axis )
	{
		for ( int side = 0; side < 2; ++side )
		{
			r3ElasticFacePatch patch;
			ENSURE( r3ElasticBlock_GetFacePatch( block, axis, side != 0, 1, 0, &patch ) );
			ENSURE( patch.area == h * h );
			double u[3], v[3];
			for ( int i = 0; i < 3; ++i )
			{
				u[i] = patch.corners[1][i] - patch.corners[0][i];
				v[i] = patch.corners[2][i] - patch.corners[1][i];
				ENSURE( patch.normal[i] == ( i == axis ? 2 * side - 1 : 0 ) );
				ENSURE( patch.corners[i][axis] == side * extent[axis] * h );
			}
			double facingArea = ( u[( axis + 1 ) % 3] * v[( axis + 2 ) % 3] -
								  u[( axis + 2 ) % 3] * v[( axis + 1 ) % 3] );
			ENSURE( facingArea == patch.normal[axis] * patch.area );
		}
	}
	r3ElasticFacePatch unused;
	ENSURE( !r3ElasticBlock_GetFacePatch( block, 3, true, 1, 0, &unused ) );
	ENSURE( !r3ElasticBlock_GetFacePatch( block, 0, true, 4, 0, &unused ) );
	r3DestroyElasticBlock( block );
	return 0;
}

static int CausalBlockContactGeometryTest( void )
{
	const double h = 0.125;
	r3ElasticBlockPair* pair = r3CreateElasticBlockPair( 3, 3, 3, 3, h, 1.0, 1.0, 0.0 );
	ENSURE( pair != NULL && r3ElasticBlockPair_SetIncomingMotion( pair, 0.04, -0.04 ) );
	for ( int i = 0; i < 2; ++i )
	{
		ENSURE( r3ElasticBlockPair_Step( pair ) );
		r3ElasticFacePatch a, b;
		double gap;
		ENSURE( r3ElasticBlockPair_GetGap( pair, 1, 1, &gap ) && gap == 0.0 );
		ENSURE( r3ElasticBlock_GetFacePatch( r3ElasticBlockPair_GetBlock( pair, 0 ), 0, true, 1, 1,
											 &a ) );
		ENSURE( r3ElasticBlock_GetFacePatch( r3ElasticBlockPair_GetBlock( pair, 1 ), 0, false, 1, 1,
											 &b ) );
		for ( int j = 0; j < 4; ++j )
		{
			ENSURE_SMALL( b.corners[j][0] - a.corners[j][0] - gap, 1e-14 );
		}
	}
	r3DestroyElasticBlockPair( pair );
	return 0;
}

int CausalBlockTest( void )
{
	RUN_SUBTEST( CausalBlockSurfaceGeometryTest );
	RUN_SUBTEST( CausalBlockContactGeometryTest );
	RUN_SUBTEST( CausalBlockStrikeTest );
	RUN_SUBTEST( CausalBlockFreeFaceTest );
	RUN_SUBTEST( CausalBlockLocalContactTest );
	RUN_SUBTEST( CausalBlockGapTest );
	RUN_SUBTEST( CausalBlockAttachmentTest );
	RUN_SUBTEST( CausalBlockEngineTest );
	RUN_SUBTEST( CausalBlockCollisionBoostTest );
	return 0;
}
