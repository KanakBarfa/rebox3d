// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

#include <math.h>

static void RotateSceneFixture( r3ElasticSceneBodyDef* def )
{
	double x = def->origin[0];
	def->origin[0] = -def->origin[1];
	def->origin[1] = x;
	x = def->beta[0];
	def->beta[0] = -def->beta[1];
	def->beta[1] = x;
	for ( int i = 0; i < 3; ++i )
	{
		x = def->axes[i][0];
		def->axes[i][0] = -def->axes[i][1];
		def->axes[i][1] = x;
	}
}

static void SceneSlidingFixture( r3ElasticSceneBodyDef defs[2] )
{
	defs[0] = r3DefaultElasticSceneBodyDef();
	defs[1] = r3DefaultElasticSceneBodyDef();
	defs[0].cellCount[0] = 8;
	defs[0].cellCount[1] = 7;
	defs[0].cellCount[2] = 6;
	defs[1].cellCount[0] = 7;
	defs[1].cellCount[1] = 4;
	defs[1].cellCount[2] = 4;
	defs[0].beta[0] = 0.006;
	defs[1].beta[0] = -0.005;
	defs[1].beta[1] = 0.055;
	defs[1].relaxedEnergyDensity = 1.25;
	double theta = 0.33;
	defs[1].axes[1][1] = cos( theta );
	defs[1].axes[1][2] = sin( theta );
	defs[1].axes[2][1] = -sin( theta );
	defs[1].axes[2][2] = cos( theta );
	// Put the smaller rotated face inside the larger face with an axial gap.
	defs[1].origin[0] = sqrt( 1.0 - 0.006 * 0.006 ) + 0.002;
	defs[1].origin[1] = 0.25;
	defs[1].origin[2] = 0.095;
}

static int CausalSceneSlidingTest( void )
{
	r3ElasticSceneBodyDef defs[2];
	SceneSlidingFixture( defs );
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, 0.125 );
	ENSURE( scene != NULL );
	double initial[4], initialB[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, initial ) );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, initialB ) );
	double initialPosition[3], after[4];
	ENSURE( r3ElasticScene_GetCell( scene, 1, 0, 1, 1, initialPosition, NULL ) );
	for ( int i = 0; i < 12; ++i )
	{
		ENSURE( r3ElasticScene_Step( scene ) );
		ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, after ) );
		for ( int j = 0; j < 4; ++j )
		{
			ENSURE_SMALL( after[j] - initial[j], 1e-12 );
		}
		if ( i == 0 )
		{
			ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, after ) );
			ENSURE_SMALL( after[1] - initialB[1], 1e-14 );
		}
	}
	double position[3];
	ENSURE( r3ElasticScene_GetCell( scene, 1, 0, 1, 1, position, NULL ) );
	ENSURE( position[1] - initialPosition[1] > 0.125 );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, after ) );
	ENSURE( after[1] - initialB[1] > 1e-5 );
	r3DestroyElasticScene( scene );
	return 0;
}

static int CausalSceneRotationTest( void )
{
	r3ElasticSceneBodyDef defs[2];
	SceneSlidingFixture( defs );
	defs[1].beta[1] = 0.01;
	r3ElasticScene* base = r3CreateElasticScene( defs, 2, 0.125 );
	RotateSceneFixture( defs );
	RotateSceneFixture( defs + 1 );
	r3ElasticScene* rotated = r3CreateElasticScene( defs, 2, 0.125 );
	ENSURE( base != NULL && rotated != NULL );
	for ( int i = 0; i < 7; ++i )
	{
		ENSURE( r3ElasticScene_Step( base ) && r3ElasticScene_Step( rotated ) );
		double first[4], second[4];
		ENSURE( r3ElasticScene_GetEnergyMomentum( base, 1, first ) );
		ENSURE( r3ElasticScene_GetEnergyMomentum( rotated, 1, second ) );
		ENSURE_SMALL( first[0] - second[0], 1e-12 );
		ENSURE_SMALL( first[1] - second[2], 1e-12 );
		ENSURE_SMALL( first[2] + second[1], 1e-12 );
		ENSURE_SMALL( first[3] - second[3], 1e-12 );
	}
	r3DestroyElasticScene( base );
	r3DestroyElasticScene( rotated );
	return 0;
}

static int CausalSceneLightConeTest( void )
{
	const double h = 0.125;
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	defs[0].cellCount[2] = 7;
	defs[1].cellCount[2] = 7;
	defs[1].origin[0] = 3.0 * h;
	RotateSceneFixture( defs );
	defs[1].origin[0] = 0.0;
	defs[1].origin[1] = 6.0 * h;
	defs[1].axes[0][0] = -1.0;
	defs[1].axes[1][1] = -1.0;
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, h );
	ENSURE( scene != NULL );
	const r3ElasticFaceId a = { .bodyIndex = 0, .axis = 0, .highFace = true, .u = 1, .v = 2 };
	const r3ElasticFaceId b = { .bodyIndex = 1, .axis = 1, .highFace = true, .u = 2, .v = 1 };
	ENSURE( r3ElasticScene_Attach( scene, a, b ) );
	const double pull[3] = { 0, -0.025, 0.012 };
	ENSURE( r3ElasticScene_SetCellVelocity( scene, 0, 2, 1, 2, pull ) );
	double source[3];
	ENSURE( r3ElasticScene_GetCell( scene, 0, 2, 1, 2, source, NULL ) );
	r3WorldId world = r3CreateWorldWithElasticScene( scene, 1.0, 1 );
	ENSURE( r3World_IsValid( world ) );
	r3World_Step( world, 0.25f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( world ) == r3_elasticAdvanceComplete );
	double velocity[3];
	ENSURE( r3ElasticScene_GetCell( scene, 1, 1, 2, 2, NULL, velocity ) );
	ENSURE( velocity[1] < 0.0 );
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			for ( int k = 0; k < 7; ++k )
			{
				double location[3];
				ENSURE( r3ElasticScene_GetCell( scene, 1, i, j, k, location, velocity ) );
				double x = location[0] - source[0], y = location[1] - source[1],
					   z = location[2] - source[2];
				if ( x * x + y * y + z * z > 4.0 * h * h )
				{
					ENSURE( velocity[0] == 0.0 && velocity[1] == 0.0 && velocity[2] == 0.0 );
				}
			}
		}
	}
	r3DestroyWorld( world );
	return 0;
}

static int CausalSceneTiltTest( void )
{
	const double h = 0.125;
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	for ( int i = 0; i < 2; ++i )
	{
		defs[i].cellCount[0] = 5;
		defs[i].cellCount[1] = 5;
		defs[i].cellCount[2] = 4;
	}
	double theta = 0.18;
	defs[0].beta[0] = 0.004;
	defs[1].beta[0] = -0.005;
	defs[1].axes[0][0] = cos( theta );
	defs[1].axes[0][1] = sin( theta );
	defs[1].axes[1][0] = -sin( theta );
	defs[1].axes[1][1] = cos( theta );
	defs[1].origin[0] = 5.0 * h * ( sqrt( 1.0 - 0.004 * 0.004 ) + sin( theta ) ) + 0.001;
	defs[1].origin[1] = -0.03;
	defs[1].origin[2] = 0.04;
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, h );
	ENSURE( scene != NULL );

	double before[4], after[4], initial[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, initial ) );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, before ) );
	// This scene is stepped through the normal engine entry point.
	r3WorldId world = r3CreateWorldWithElasticScene( scene, 2.0, 4 );
	ENSURE( r3World_IsValid( world ) );
	ENSURE( r3World_GetElasticScene( world ) == scene );
	r3BodyDef rigid = r3DefaultBodyDef();
	ENSURE( R3_IS_NULL( r3CreateBody( world, &rigid ) ) );
	r3World_Step( world, 0.75f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( world ) == r3_elasticAdvanceStepLimit );
	ENSURE( r3ElasticScene_GetTime( scene ) == 1.0 );
	r3World_Step( world, 0.0f, 1 );
	ENSURE( r3World_GetElasticAdvanceResult( world ) == r3_elasticAdvanceComplete );
	ENSURE( r3ElasticScene_GetTime( scene ) == 1.5 );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, after ) );
	ENSURE( after[1] > before[1] && after[2] > before[2] );
	double deflection = ( after[2] - before[2] ) / ( after[1] - before[1] );
	ENSURE( deflection > 0.04 && deflection < 0.16 );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, after ) );
	for ( int i = 0; i < 4; ++i )
	{
		ENSURE_SMALL( initial[i] - after[i], 2e-13 );
	}
	r3DestroyWorld( world );
	ENSURE( r3World_GetElasticScene( world ) == NULL );
	return 0;
}

static int CheckBoostedScene( int extent, double boost, double impulse[2] )
{
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	double h = 1.0 / extent;
	for ( int i = 0; i < 2; ++i )
	{
		defs[i].cellCount[0] = extent;
		defs[i].cellCount[1] = ( i == 0 ? 3 : 2 ) * extent / 4;
		defs[i].cellCount[2] = defs[i].cellCount[1];
	}
	double va = 0.006, vb = -0.005;
	defs[1].relaxedEnergyDensity = 1.3;
	defs[0].beta[0] = ( va + boost ) / ( 1.0 + va * boost );
	defs[1].beta[0] = ( vb + boost ) / ( 1.0 + vb * boost );
	defs[1].origin[0] = sqrt( 1.0 - defs[0].beta[0] * defs[0].beta[0] );
	defs[1].origin[1] = 0.17;
	defs[1].origin[2] = 0.065;
	double theta = 0.28;
	defs[1].axes[1][1] = cos( theta );
	defs[1].axes[1][2] = sin( theta );
	defs[1].axes[2][1] = -sin( theta );
	defs[1].axes[2][2] = cos( theta );
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, h );
	ENSURE( scene != NULL );

	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	double vContact = tanh( ( atanh( va ) + defs[1].relaxedEnergyDensity * atanh( vb ) ) /
							( 1.0 + defs[1].relaxedEnergyDensity ) );
	double target = 0.63 * gamma * ( 1.0 + boost * vContact );
	r3WorldId world = r3CreateWorldWithElasticScene( scene, 1.0, 1 );
	ENSURE( r3World_IsValid( world ) );
	float step = nextafterf( (float)( 2.0 * h ), INFINITY );
	double initial[4], before[4], after[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, initial ) );
	double start, end = 0.0;
	do
	{
		start = end;
		ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, before ) );
		r3World_Step( world, step, 1 );
		ENSURE( r3World_GetElasticAdvanceResult( world ) == r3_elasticAdvanceComplete );
		end = r3ElasticScene_GetTime( scene );
	}
	while ( end < target );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, after ) );
	double blend = ( target - start ) / ( end - start );
	for ( int i = 0; i < 2; ++i )
	{
		impulse[i] = before[i] - initial[i] + blend * ( after[i] - before[i] );
	}
	r3DestroyWorld( world );
	return 0;
}

static int CausalSceneBoostTest( void )
{
	double boost = 0.045;
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	const int extents[] = { 12, 24 };
	for ( int i = 0; i < ARRAY_COUNT( extents ); ++i )
	{
		double reference[2], boosted[2];
		ENSURE( CheckBoostedScene( extents[i], 0.0, reference ) == 0 );
		ENSURE( CheckBoostedScene( extents[i], boost, boosted ) == 0 );
		ENSURE( reference[1] > 0.0 );
		double energyError =
			( boosted[0] - gamma * ( reference[0] + boost * reference[1] ) ) / reference[1];
		double momentumError =
			( boosted[1] - gamma * ( reference[1] + boost * reference[0] ) ) / reference[1];
		printf( "    h=1/%d: tilted grid work mismatch %.4g, impulse mismatch %.4g\n", extents[i],
				energyError, momentumError );
		ENSURE_SMALL( energyError, 0.005 );
		ENSURE_SMALL( momentumError, 0.025 );
	}
	return 0;
}

static void BoostSceneBodyTransversely( r3ElasticSceneBodyDef* def, double boost )
{
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	double incoming = def->beta[0];
	double velocity[3] = { incoming / gamma, boost, 0.0 };
	def->origin[0] -= gamma * boost * velocity[0] * def->origin[1];
	def->origin[1] /= gamma;

	// Transform each relaxed material edge from the original lab's
	// contracted spatial map, then remove the new lab contraction.
	double inverseGamma = sqrt( 1.0 - velocity[0] * velocity[0] - velocity[1] * velocity[1] );
	double inverseContraction = 1.0 / ( inverseGamma * ( 1.0 + inverseGamma ) );
	for ( int i = 0; i < 3; ++i )
	{
		double x = sqrt( 1.0 - incoming * incoming ) * def->axes[i][0] -
				   gamma * boost * velocity[0] * def->axes[i][1];
		double y = def->axes[i][1] / gamma;
		double projection = velocity[0] * x + velocity[1] * y;
		def->axes[i][0] = x + inverseContraction * velocity[0] * projection;
		def->axes[i][1] = y + inverseContraction * velocity[1] * projection;
	}
	def->beta[0] = velocity[0];
	def->beta[1] = boost;
}

static int ReadSceneEvent( r3WorldId world, float step, int x, int y, int z, double ct,
						   double position[3], double velocity[3] )
{
	const r3ElasticScene* scene = r3World_GetElasticScene( world );
	double earlier[3], earlierBeta[3], later[3], laterBeta[3];
	double lo, hi = 0.0;
	do
	{
		lo = hi;
		ENSURE( r3ElasticScene_GetCell( scene, 0, x, y, z, earlier, earlierBeta ) );
		r3World_Step( world, step, 1 );
		ENSURE( r3World_GetElasticAdvanceResult( world ) == r3_elasticAdvanceComplete );
		hi = r3ElasticScene_GetTime( scene );
	}
	while ( hi < ct );
	ENSURE( r3ElasticScene_GetCell( scene, 0, x, y, z, later, laterBeta ) );
	double t = ( ct - lo ) / ( hi - lo );
	for ( int i = 0; i < 3; ++i )
	{
		position[i] = fma( t, later[i] - earlier[i], earlier[i] );
		velocity[i] = fma( t, laterBeta[i] - earlierBeta[i], earlierBeta[i] );
	}
	return 0;
}

static int CheckTransverseSceneBoost( int extent, double* mismatch )
{
	double h = 1.0 / extent;
	double boost = 0.05;
	double gamma = 1.0 / sqrt( 1.0 - boost * boost );
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	for ( int i = 0; i < 2; ++i )
	{
		defs[i].cellCount[0] = extent;
		defs[i].cellCount[1] = extent / 2;
		defs[i].cellCount[2] = extent / 2;
	}
	defs[0].beta[0] = 0.006;
	defs[1].beta[0] = -0.006;
	defs[1].origin[0] = sqrt( 1.0 - 0.006 * 0.006 ) + 0.008;
	defs[1].origin[1] = 0.044;
	defs[1].origin[2] = -0.017;
	double angle = 0.26;
	defs[1].axes[1][1] = cos( angle );
	defs[1].axes[1][2] = sin( angle );
	defs[1].axes[2][1] = -sin( angle );
	defs[1].axes[2][2] = cos( angle );
	r3ElasticScene* reference = r3CreateElasticScene( defs, 2, h );
	BoostSceneBodyTransversely( defs, boost );
	BoostSceneBodyTransversely( defs + 1, boost );
	r3ElasticScene* lab = r3CreateElasticScene( defs, 2, h );
	ENSURE( reference != NULL && lab != NULL );

	r3WorldId refWorld = r3CreateWorldWithElasticScene( reference, 1.0, 1 );
	r3WorldId labWorld = r3CreateWorldWithElasticScene( lab, 1.0, 1 );
	ENSURE( r3World_IsValid( refWorld ) && r3World_IsValid( labWorld ) );
	float step = nextafterf( (float)( 2.0 * h ), INFINITY );
	double t = 1.48;
	double x[3], v[3], labX[3], labV[3];
	ENSURE( ReadSceneEvent( refWorld, step, extent - 1, extent / 4, extent / 4, t, x, v ) == 0 );
	double labCT = gamma * ( t + boost * x[1] );
	ENSURE( ReadSceneEvent( labWorld, step, extent - 1, extent / 4, extent / 4, labCT, labX,
							labV ) == 0 );
	double factor = 1.0 + boost * v[1];
	ENSURE_SMALL( labX[1] - gamma * ( x[1] + boost * t ), 1e-4 );
	double error = labV[0] - v[0] / ( gamma * factor );
	*mismatch = fabs( error );
	double unstruck = 0.006;
	ENSURE( v[0] < 0.85 * unstruck ); // Measure an event influenced by contact.
	ENSURE_SMALL( labV[1] - ( v[1] + boost ) / factor, 1e-4 );
	double restP[4], movingP[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( reference, -1, restP ) );
	ENSURE( r3ElasticScene_GetEnergyMomentum( lab, -1, movingP ) );
	ENSURE_SMALL( movingP[0] - gamma * ( restP[0] + boost * restP[2] ), 1e-12 );
	ENSURE_SMALL( movingP[2] - gamma * ( restP[2] + boost * restP[0] ), 1e-12 );
	r3DestroyWorld( refWorld );
	r3DestroyWorld( labWorld );
	return 0;
}

static int CausalSceneTransverseBoostTest( void )
{
	double coarse, fine;
	ENSURE( CheckTransverseSceneBoost( 12, &coarse ) == 0 );
	ENSURE( CheckTransverseSceneBoost( 24, &fine ) == 0 );
	printf( "    transverse boost velocity mismatch at h=1/12 and 1/24: %.4g, %.4g\n", coarse,
			fine );
	ENSURE( coarse < 1e-5 && fine < 0.5 * coarse );
	return 0;
}

static int CausalSceneOverlapValidationTest( void )
{
	r3ElasticSceneBodyDef def[2] = { r3DefaultElasticSceneBodyDef(),
									 r3DefaultElasticSceneBodyDef() };
	ENSURE( r3CreateElasticScene( def, 2, 0.125 ) == NULL );
	def[1].origin[0] = 0.373;
	ENSURE( r3CreateElasticScene( def, 2, 0.125 ) == NULL );
	def[1].origin[0] = 0.375;
	r3ElasticScene* scene = r3CreateElasticScene( def, 2, 0.125 );
	ENSURE( scene != NULL );
	r3DestroyElasticScene( scene );
	return 0;
}

static int CausalSceneConnectorTest( void )
{
	const double h = 0.125;
	r3ElasticSceneBodyDef defs[3];
	for ( int i = 0; i < 3; ++i )
	{
		defs[i] = r3DefaultElasticSceneBodyDef();
		defs[i].cellCount[0] = 5;
		defs[i].origin[0] = i * 5.0 * h;
		defs[i].relaxedEnergyDensity = i == 1 ? 0.75 : 1.0;
		RotateSceneFixture( defs + i );
	}
	r3ElasticScene* scene = r3CreateElasticScene( defs, 3, h );
	ENSURE( scene != NULL );
	const r3ElasticFaceId ids[4] = {
		{ .bodyIndex = 0, .axis = 0, .highFace = true, .u = 1, .v = 1 },
		{ .bodyIndex = 1, .axis = 0, .u = 1, .v = 1 },
		{ .bodyIndex = 1, .axis = 0, .highFace = true, .u = 1, .v = 1 },
		{ .bodyIndex = 2, .axis = 0, .u = 1, .v = 1 },
	};
	ENSURE( r3ElasticScene_Attach( scene, ids[0], ids[1] ) );
	ENSURE( r3ElasticScene_Attach( scene, ids[2], ids[3] ) );
	const double pull[3] = { 0, -0.022, 0 };
	ENSURE( r3ElasticScene_SetCellVelocity( scene, 0, 4, 1, 1, pull ) );
	double initial[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, initial ) );

	double launch[3];
	ENSURE( r3ElasticScene_GetCell( scene, 0, 4, 1, 1, launch, NULL ) );
	bool arrived = false;
	for ( int i = 0; i < 10; ++i )
	{
		ENSURE( r3ElasticScene_Step( scene ) );
		double ct = r3ElasticScene_GetTime( scene );
		double x[3], v[3];
		ENSURE( r3ElasticScene_GetCell( scene, 2, 0, 1, 1, x, v ) );
		if ( x[1] - launch[1] > ct )
		{
			ENSURE( v[1] == 0.0 );
		}
		if ( v[1] < -1e-8 )
		{
			arrived = true;
		}
		double end[4];
		ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, end ) );
		for ( int j = 0; j < 4; ++j )
		{
			ENSURE_SMALL( end[j] - initial[j], 1e-13 );
		}
	}
	ENSURE( arrived );
	r3DestroyElasticScene( scene );
	return 0;
}

static int CausalSceneRejectedStepTest( void )
{
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	double v = 0.11;
	defs[0].beta[0] = v;
	defs[1].beta[0] = -v;
	defs[1].origin[0] = 0.375 * sqrt( 1.0 - v * v );
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, 0.125 );
	ENSURE( scene != NULL );
	double before[3], after[3];
	ENSURE( r3ElasticScene_GetCell( scene, 0, 2, 1, 1, before, NULL ) );
	ENSURE( !r3ElasticScene_Step( scene ) );
	ENSURE( r3ElasticScene_GetTime( scene ) == 0.0 );
	ENSURE( r3ElasticScene_GetCell( scene, 0, 2, 1, 1, after, NULL ) );
	for ( int i = 0; i < 3; ++i )
	{
		ENSURE( before[i] == after[i] );
	}
	r3DestroyElasticScene( scene );
	return 0;
}

static int CausalSceneSeparationTest( void )
{
	r3ElasticSceneBodyDef d[2] = { r3DefaultElasticSceneBodyDef(), r3DefaultElasticSceneBodyDef() };
	const double h = 0.125;
	const double beta = 0.005;
	for ( int i = 0; i < 2; ++i )
	{
		d[i].cellCount[0] = 2;
		d[i].cellCount[1] = 4;
		d[i].cellCount[2] = 4;
	}
	d[0].beta[0] = beta;
	d[1].beta[0] = -beta;
	d[1].origin[0] = 2.0 * h * sqrt( 1.0 - beta * beta );
	r3ElasticScene* scene = r3CreateElasticScene( d, 2, h );
	ENSURE( scene != NULL );
	double initial[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, -1, initial ) );
	bool reversed = false;
	double gap = 0.0;
	for ( int i = 0; i < 40; ++i )
	{
		ENSURE( r3ElasticScene_Step( scene ) );
		const r3ElasticFaceId a = { .bodyIndex = 0, .axis = 0, .highFace = true, .u = 1, .v = 1 };
		const r3ElasticFaceId b = { .bodyIndex = 1, .axis = 0, .u = 1, .v = 1 };
		r3ElasticFacePatch aPatch, bPatch;
		ENSURE( r3ElasticScene_GetFace( scene, a, &aPatch ) &&
				r3ElasticScene_GetFace( scene, b, &bPatch ) );
		gap = bPatch.corners[0][0] - aPatch.corners[0][0];
		double left[4], right[4];
		ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 0, left ) &&
				r3ElasticScene_GetEnergyMomentum( scene, 1, right ) );
		reversed |= left[1] < 0.0 && right[1] > 0.0;
		for ( int j = 0; j < 4; ++j )
		{
			ENSURE_SMALL( left[j] + right[j] - initial[j], 1e-13 );
		}
	}
	ENSURE( reversed && gap > 0.002 );
	r3DestroyElasticScene( scene );
	return 0;
}

static int CheckSceneSweptImpulse( double flightInCells, double lateralOffset, double lateralBeta,
								   double* transferred )
{
	const double h = 0.125;
	const double beta = 0.025;
	r3ElasticSceneBodyDef defs[2] = { r3DefaultElasticSceneBodyDef(),
									  r3DefaultElasticSceneBodyDef() };
	defs[0].beta[0] = beta;
	defs[1].beta[0] = -beta;
	defs[1].beta[1] = lateralBeta;
	defs[1].origin[0] = 3.0 * h * sqrt( 1.0 - beta * beta ) + flightInCells * h * 2.0 * beta;
	defs[1].origin[1] = lateralOffset;
	r3ElasticScene* scene = r3CreateElasticScene( defs, 2, h );
	ENSURE( scene != NULL );
	double before[4], after[4];
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, before ) );
	ENSURE( r3ElasticScene_Step( scene ) );
	ENSURE( r3ElasticScene_GetEnergyMomentum( scene, 1, after ) );
	*transferred = after[1] - before[1];
	r3DestroyElasticScene( scene );
	return 0;
}

static int CausalSceneSweptFootprintTest( void )
{
	double miss, hit;
	// The narrow starting overlap disappears well before the normal contact.
	ENSURE( CheckSceneSweptImpulse( 0.4, 0.3745, 0.08, &miss ) == 0 );
	ENSURE_SMALL( miss, 1e-15 );
	// Initially disjoint patches enter overlap before the normal contact.
	ENSURE( CheckSceneSweptImpulse( 0.4, 0.3755, -0.08, &hit ) == 0 );
	ENSURE( hit > 1e-7 );
	return 0;
}

static int CausalSceneSweptTimingTest( void )
{
	double early, reachable, late;
	// Flight times straddle the old 35%-of-step cutoff. Both contact
	// events can reach the cells and boundary traces within the step.
	ENSURE( CheckSceneSweptImpulse( 0.68, 0.0, 0.0, &early ) == 0 );
	ENSURE( CheckSceneSweptImpulse( 0.72, 0.0, 0.0, &reachable ) == 0 );
	ENSURE( early > 1e-5 );
	ENSURE_SMALL( reachable / early - ( 2.0 - 0.72 ) / ( 2.0 - 0.68 ), 1e-10 );
	// A meeting too late to reach either trace must not apply a same-step impulse.
	ENSURE( CheckSceneSweptImpulse( 1.5, 0.0, 0.0, &late ) == 0 );
	ENSURE_SMALL( late, 1e-15 );
	return 0;
}

int CausalSceneTest( void )
{
	RUN_SUBTEST( CausalSceneSlidingTest );
	RUN_SUBTEST( CausalSceneSweptFootprintTest );
	RUN_SUBTEST( CausalSceneSweptTimingTest );
	RUN_SUBTEST( CausalSceneRotationTest );
	RUN_SUBTEST( CausalSceneLightConeTest );
	RUN_SUBTEST( CausalSceneTiltTest );
	RUN_SUBTEST( CausalSceneBoostTest );
	RUN_SUBTEST( CausalSceneTransverseBoostTest );
	RUN_SUBTEST( CausalSceneOverlapValidationTest );
	RUN_SUBTEST( CausalSceneConnectorTest );
	RUN_SUBTEST( CausalSceneRejectedStepTest );
	RUN_SUBTEST( CausalSceneSeparationTest );
	return 0;
}
