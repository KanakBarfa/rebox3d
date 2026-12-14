// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_sphere.h"
#include "rendezvous.h"
#include "test_macros.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"
#include "rebox3d/rebox3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>

/// Free particles maintain constant velocity, momentum, energy, and proper-time rate.
static int FreeParticleMassShellTest( void )
{
	const struct
	{
		r3Vec3 velocity;
		float density;
		float dt;
		int subSteps;
	} cases[] = {
		{ { 30.0f, 40.0f, 0.0f }, 1.0f, 0.015625f, 1 },
		{ { -48.0f, 16.0f, -36.0f }, 4.5f, 0.03125f, 3 },
		{ { 0.0f, 0.0f, 90.0f }, 0.25f, 0.0625f, 5 },
	};

	for ( int j = 0; j < ARRAY_COUNT( cases ); ++j )
	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativitySpecial;
		worldDef.speedOfLight = 100.0;
		worldDef.gravity = r3Vec3_zero;
		r3WorldId world = r3CreateWorld( &worldDef );
		ENSURE( r3World_IsValid( world ) );

		r3Vec3 velocity = cases[j].velocity;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.linearVelocity = velocity;
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3Sphere sphere = { .radius = 1.0f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = cases[j].density;
		r3CreateSphereShape( body, &shapeDef, &sphere );

		double mass = r3Body_GetRestMass( body );
		double c = worldDef.speedOfLight;
		double speedSquared = r3Dot( velocity, velocity );
		double gamma = 1.0 / sqrt( 1.0 - speedSquared / ( c * c ) );
		double restEnergy = mass * c * c;
		double restEnergySquared = restEnergy * restEnergy;
		ENSURE( mass > 0.0 );
		ENSURE( fabs( r3Body_GetRelativisticMass( body ) / ( gamma * mass ) - 1.0 ) < 1e-12 );

		float dt = cases[j].dt;
		int steps = (int)( 2.0f / dt );
		for ( int i = 0; i < steps; ++i )
		{
			r3World_Step( world, dt, cases[j].subSteps );

			r3Vec3 measuredVelocity = r3Body_GetLinearVelocity( body );
			ENSURE( r3Length( r3Sub( measuredVelocity, velocity ) ) < 1e-5 );
			r3Vec3 momentum = r3Body_GetMomentum( body );
			r3Vec3 expectedMomentum = r3MulSV( (float)( mass * gamma ), velocity );
			ENSURE( r3Length( r3Sub( momentum, expectedMomentum ) ) < 2e-7 * mass * gamma * c );
			double energy = r3Body_GetTotalEnergy( body );
			ENSURE( fabs( energy / ( gamma * restEnergy ) - 1.0 ) < 1e-12 );
			double momentumSquared = (double)momentum.x * momentum.x +
									 (double)momentum.y * momentum.y +
									 (double)momentum.z * momentum.z;
			double shell = energy * energy - momentumSquared * c * c;
			ENSURE( fabs( shell / restEnergySquared - 1.0 ) < 1e-6 );
		}

		r3Pos p = r3Body_GetPosition( body );
		double labTime = (double)dt * steps;
		ENSURE( fabs( p.x - velocity.x * labTime ) < 4e-4 );
		ENSURE( fabs( p.y - velocity.y * labTime ) < 4e-4 );
		ENSURE( fabs( p.z - velocity.z * labTime ) < 4e-4 );
		ENSURE( fabs( r3Body_GetProperTime( body ) - labTime / gamma ) < 1e-12 );
		r3DestroyWorld( world );
	}

	return 0;
}

/// Constant lab force from rest gives hyperbolic motion. Position and proper time are first order.
static int HyperbolicMotionTest( void )
{
	const struct
	{
		float mass;
		r3Vec3 gravity;
		float gravityScale;
		r3GravityModel gravityModel;
		r3Vec3 force;
	} cases[] = {
		{ 2.0f, { 20.0f, 0.0f, 0.0f }, 1.5f, r3_gravityModelDefault, { 0.0f, 0.0f, 0.0f } },
		{ 0.75f, { 0.0f, -9.81f, 0.0f }, 1.0f, r3_gravityModelOff, { -8.0f, 16.0f, -24.0f } },
		{ 3.0f,
		  { 12.0f, 16.0f, 4.0f },
		  -0.5f,
		  r3_gravityModelUniformForce,
		  { 9.0f, 18.0f, 33.0f } },
	};
	const float timeSteps[] = { 0.0625f, 0.03125f, 0.03125f };
	const int subSteps[] = { 1, 2, 8 };
	const double totalTime = 2.0;

	for ( int j = 0; j < ARRAY_COUNT( cases ); ++j )
	{
		double mass = cases[j].mass;
		r3Vec3 gravity = cases[j].gravity;
		double gravityScale =
			cases[j].gravityModel == r3_gravityModelOff ? 0.0 : cases[j].gravityScale;
		r3Vec3 force = cases[j].force;
		double ax = gravityScale * gravity.x + force.x / mass;
		double ay = gravityScale * gravity.y + force.y / mass;
		double az = gravityScale * gravity.z + force.z / mass;
		double a = sqrt( ax * ax + ay * ay + az * az );
		double previousPositionError = 0.0;
		double previousClockError = 0.0;

		for ( int level = 0; level < ARRAY_COUNT( timeSteps ); ++level )
		{
			r3WorldDef worldDef = r3DefaultWorldDef();
			worldDef.relativityMode = r3_relativitySpecial;
			worldDef.speedOfLight = 100.0;
			worldDef.gravity = gravity;
			worldDef.gravityModel = cases[j].gravityModel;
			r3WorldId world = r3CreateWorld( &worldDef );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.enableSleep = false;
			bodyDef.gravityScale = cases[j].gravityScale;
			r3BodyId body = r3CreateBody( world, &bodyDef );
			r3Body_SetMassData( body, (r3MassData){ .mass = (float)mass } );

			double positionError = 0.0;
			double clockError = 0.0;
			float dt = timeSteps[level];
			double h = (double)dt / subSteps[level];
			int steps = (int)( totalTime / dt );
			double c = worldDef.speedOfLight;
			for ( int i = 1; i <= steps; ++i )
			{
				r3Body_ApplyForceToCenter( body, force, true );
				r3World_Step( world, dt, subSteps[level] );

				double t = (double)i * dt;
				double gamma = hypot( 1.0, a * t / c );
				double displacement = t * t / ( gamma + 1.0 );
				double expectedTime = c / a * asinh( a * t / c );

				r3Vec3 momentum = r3Body_GetMomentum( body );
				ENSURE( fabs( momentum.x - ax * mass * t ) < 2e-5 );
				ENSURE( fabs( momentum.y - ay * mass * t ) < 2e-5 );
				ENSURE( fabs( momentum.z - az * mass * t ) < 2e-5 );
				ENSURE( fabs( r3Body_GetGamma( body ) - gamma ) < 1e-12 );
				ENSURE( fabs( r3Body_GetSpeed( body ) - a * t / gamma ) < 1e-10 );
				r3Vec3 velocity = r3Body_GetLinearVelocity( body );
				ENSURE( fabs( velocity.x - ax * t / gamma ) < 1e-5 );
				ENSURE( fabs( velocity.y - ay * t / gamma ) < 1e-5 );
				ENSURE( fabs( velocity.z - az * t / gamma ) < 1e-5 );

				r3Pos position = r3Body_GetPosition( body );
				double dx = position.x - ax * displacement;
				double dy = position.y - ay * displacement;
				double dz = position.z - az * displacement;
				positionError = sqrt( dx * dx + dy * dy + dz * dz );
				clockError = fabs( r3Body_GetProperTime( body ) - expectedTime );
				ENSURE( positionError < h * a * t / gamma );
				ENSURE( clockError < h * ( 1.0 - 1.0 / gamma ) );
			}

			if ( level > 0 )
			{
				ENSURE( positionError < 0.35 * previousPositionError );
				ENSURE( clockError < 0.35 * previousClockError );
			}

			previousPositionError = positionError;
			previousClockError = clockError;
			r3DestroyWorld( world );
		}
	}

	return 0;
}

/// Proper time dilation matches dt / gamma across multiple relativistic velocities.
static int ProperTimeDilationTest( void )
{
	double testFractions[] = { 0.0, 0.2, 0.5, 0.8, 0.95 };
	int testCount = (int)( sizeof( testFractions ) / sizeof( testFractions[0] ) );

	for ( int idx = 0; idx < testCount; ++idx )
	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativitySpecial;
		worldDef.speedOfLight = 1000.0;
		worldDef.gravity = r3Vec3_zero;

		r3WorldId worldId = r3CreateWorld( &worldDef );
		ENSURE( r3World_IsValid( worldId ) );

		double beta = testFractions[idx];
		double speed = beta * worldDef.speedOfLight;
		double gamma = 1.0 / sqrt( 1.0 - beta * beta );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.enableSleep = false;
		bodyDef.position = (r3Pos){ 0.0f, 0.0f, 0.0f };
		bodyDef.linearVelocity = (r3Vec3){ (float)speed, 0.0f, 0.0f };

		r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
		r3Sphere sphere = { .center = r3Vec3_zero, .radius = 0.5f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );

		float timeStep = 0.01f;
		int stepCount = 100;
		float totalLabTime = timeStep * (float)stepCount;

		for ( int s = 0; s < stepCount; ++s )
		{
			r3World_Step( worldId, timeStep, 1 );
		}

		double expectedProperTime = (double)totalLabTime / gamma;
		double actualProperTime = r3Body_GetProperTime( bodyId );

		if ( fabs( actualProperTime - expectedProperTime ) >= 1e-4 )
		{
			printf( "FAIL idx=%d beta=%f actual=%f expected=%f diff=%e\n", idx, beta,
					actualProperTime, expectedProperTime,
					fabs( actualProperTime - expectedProperTime ) );
		}
		ENSURE( fabs( actualProperTime - expectedProperTime ) < 1e-4 );

		r3DestroyWorld( worldId );
	}

	return 0;
}

/// Dynamic speed never reaches or exceeds speed of light and respects maxGamma.
static int SpeedLimitEnforcementTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 200.0;
	worldDef.maxGamma = 10.0;
	worldDef.gravity = r3Vec3_zero;

	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 0.0f, 0.0f };

	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3Sphere sphere = { .center = r3Vec3_zero, .radius = 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	double c = worldDef.speedOfLight;
	double maxRelSpeed = c * sqrt( 1.0 - 1.0 / ( worldDef.maxGamma * worldDef.maxGamma ) );

	// Test 1: Apply colossal linear impulse
	r3Vec3 hugeImpulse = { 1.0e10f, 0.0f, 0.0f };
	r3Body_ApplyLinearImpulseToCenter( bodyId, hugeImpulse, true );

	double speedAfterImpulse = r3Body_GetSpeed( bodyId );
	double gammaAfterImpulse = r3Body_GetGamma( bodyId );

	ENSURE( speedAfterImpulse < c );
	ENSURE( speedAfterImpulse <= maxRelSpeed + 1e-5 );
	ENSURE( gammaAfterImpulse <= worldDef.maxGamma + 1e-5 );

	// Test 2: Apply enormous continuous force for many steps
	r3World_SetGravity( worldId, (r3Vec3){ 1.0e6f, 0.0f, 0.0f } );
	for ( int i = 0; i < 50; ++i )
	{
		r3World_Step( worldId, 0.02f, 1 );
		double s = r3Body_GetSpeed( bodyId );
		double g = r3Body_GetGamma( bodyId );
		ENSURE( s < c );
		ENSURE( s <= maxRelSpeed + 1e-5 );
		ENSURE( g <= worldDef.maxGamma + 1e-5 );
		ENSURE( !isnan( s ) );
	}

	// Test 3: Attempt to directly set superluminal velocity
	r3Body_SetLinearVelocity( bodyId, (r3Vec3){ (float)( 2.0 * c ), 0.0f, 0.0f } );
	double sSet = r3Body_GetSpeed( bodyId );
	ENSURE( sSet < c );
	ENSURE( sSet <= maxRelSpeed + 1e-5 );

	r3DestroyWorld( worldId );
	return 0;
}

/// Lorentz contraction produces the correct lab-time affine transform.
static int LorentzContractionTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	worldDef.contractShapes = true;

	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_IsValid( worldId ) );

	// Velocity = 0.8c along X => gamma = 1 / sqrt(1 - 0.64) = 1 / 0.6 = 5/3 ~ 1.6667
	// Contraction factor along X is 1 / gamma = 0.6
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 10.0f, 20.0f, 30.0f };
	bodyDef.linearVelocity = (r3Vec3){ 80.0f, 0.0f, 0.0f };

	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );
	r3Sphere sphere = { .center = r3Vec3_zero, .radius = 1.0f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	r3AffineTransform affine = r3Body_GetAffineTransform( bodyId );

	// Contraction matrix column cx should have x contracted to 0.6
	ENSURE( fabs( affine.linear.cx.x - 0.6f ) < 1e-4 );
	ENSURE( fabs( affine.linear.cx.y ) < 1e-4 );
	ENSURE( fabs( affine.linear.cx.z ) < 1e-4 );

	// Transverse axes cy and cz must remain uncontracted (length 1.0)
	ENSURE( fabs( affine.linear.cy.y - 1.0f ) < 1e-4 );
	ENSURE( fabs( affine.linear.cz.z - 1.0f ) < 1e-4 );

	// Local point (2, 0, 0) should transform to world (10 + 2 * 0.6, 20, 30) = (11.2, 20, 30)
	r3Pos transformedPoint = r3TransformAffinePoint( affine, (r3Vec3){ 2.0f, 0.0f, 0.0f } );
	ENSURE( fabs( (double)transformedPoint.x - 11.2 ) < 1e-4 );
	ENSURE( fabs( (double)transformedPoint.y - 20.0 ) < 1e-4 );
	ENSURE( fabs( (double)transformedPoint.z - 30.0 ) < 1e-4 );

	// Transverse point (0, 2, 0) transforms to (10, 22, 30) without contraction
	r3Pos transversePoint = r3TransformAffinePoint( affine, (r3Vec3){ 0.0f, 2.0f, 0.0f } );
	ENSURE( fabs( (double)transversePoint.x - 10.0 ) < 1e-4 );
	ENSURE( fabs( (double)transversePoint.y - 22.0 ) < 1e-4 );
	ENSURE( fabs( (double)transversePoint.z - 30.0 ) < 1e-4 );

	r3DestroyWorld( worldId );
	return 0;
}

/// At low speeds or c -> infinity, relativistic dynamics match classical results.
static int ClassicalLimitTest( void )
{
	// Simulate classical world
	r3WorldDef classicalDef = r3DefaultWorldDef();
	classicalDef.relativityMode = r3_relativityOff;
	classicalDef.gravity = (r3Vec3){ 0.0f, -9.81f, 0.0f };

	r3WorldId classicalWorld = r3CreateWorld( &classicalDef );
	r3BodyDef bDef = r3DefaultBodyDef();
	bDef.type = r3_dynamicBody;
	bDef.position = (r3Pos){ 0.0f, 10.0f, 0.0f };
	bDef.linearVelocity = (r3Vec3){ 5.0f, 2.0f, 0.0f };

	r3BodyId cBody = r3CreateBody( classicalWorld, &bDef );
	r3Sphere sphere = { .center = r3Vec3_zero, .radius = 1.0f };
	r3ShapeDef sDef = r3DefaultShapeDef();
	r3CreateSphereShape( cBody, &sDef, &sphere );

	// Simulate relativistic world with large c
	r3WorldDef relDef = r3DefaultWorldDef();
	relDef.relativityMode = r3_relativitySpecial;
	relDef.speedOfLight = 3.0e8;
	relDef.gravity = (r3Vec3){ 0.0f, -9.81f, 0.0f };

	r3WorldId relWorld = r3CreateWorld( &relDef );
	r3BodyId rBody = r3CreateBody( relWorld, &bDef );
	r3CreateSphereShape( rBody, &sDef, &sphere );

	float timeStep = 0.016f;
	for ( int i = 0; i < 100; ++i )
	{
		r3World_Step( classicalWorld, timeStep, 1 );
		r3World_Step( relWorld, timeStep, 1 );
	}

	r3Pos cPos = r3Body_GetPosition( cBody );
	r3Pos rPos = r3Body_GetPosition( rBody );
	r3Vec3 cVel = r3Body_GetLinearVelocity( cBody );
	r3Vec3 rVel = r3Body_GetLinearVelocity( rBody );

	ENSURE( fabs( (double)cPos.x - (double)rPos.x ) < 1e-4 );
	ENSURE( fabs( (double)cPos.y - (double)rPos.y ) < 1e-4 );
	ENSURE( fabs( (double)cPos.z - (double)rPos.z ) < 1e-4 );
	ENSURE( fabs( (double)cVel.x - (double)rVel.x ) < 1e-4 );
	ENSURE( fabs( (double)cVel.y - (double)rVel.y ) < 1e-4 );
	ENSURE( fabs( (double)cVel.z - (double)rVel.z ) < 1e-4 );

	r3DestroyWorld( classicalWorld );
	r3DestroyWorld( relWorld );
	return 0;
}

// A float lab velocity loses resolution long before the default maxGamma cap.
static int HighGammaMomentumTest( void )
{
	const r3WorldDef defaults = r3DefaultWorldDef();
	const double speedsOfLight[] = { 100.0, defaults.speedOfLight };
	const r3Vec3 directions[] = { { 1.0f, 0.0f, 0.0f }, { -0.6f, 0.8f, 0.0f } };

	for ( int j = 0; j < ARRAY_COUNT( speedsOfLight ); ++j )
	{
		double c = speedsOfLight[j];
		r3WorldDef worldDef = defaults;
		worldDef.relativityMode = r3_relativitySpecial;
		worldDef.speedOfLight = c;
		worldDef.gravity = r3Vec3_zero;
		worldDef.contractShapes = true;
		r3WorldId world = r3CreateWorld( &worldDef );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.enableSleep = false;
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3Sphere sphere = { .radius = 0.5f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateSphereShape( body, &shapeDef, &sphere );

		double mass = r3Body_GetRestMass( body );
		r3Vec3 impulse = r3MulSV( (float)( 24000.0 * mass * c ), directions[j] );
		r3Body_ApplyLinearImpulseToCenter( body, impulse, true );

		double impulseMagnitude = hypot( (double)impulse.x, (double)impulse.y );
		double expectedGamma = hypot( 1.0, impulseMagnitude / ( mass * c ) );
		double expectedEnergy = expectedGamma * mass * c * c;
		float dt = (float)( 2.0 / c );
		double previousTime = 0.0;
		for ( int i = 0; i < 10; ++i )
		{
			r3World_Step( world, dt, 5 );
			r3Vec3 momentum = r3Body_GetMomentum( body );
			ENSURE( momentum.x == impulse.x && momentum.y == impulse.y && momentum.z == impulse.z );
			ENSURE( fabs( r3Body_GetGamma( body ) / expectedGamma - 1.0 ) < 1e-12 );
			ENSURE( fabs( r3Body_GetTotalEnergy( body ) / expectedEnergy - 1.0 ) < 1e-12 );
			ENSURE( fabs( r3Body_GetKineticEnergy( body ) / ( expectedEnergy - mass * c * c ) -
						  1.0 ) < 1e-12 );
			double speed = r3Body_GetSpeed( body );
			ENSURE( isfinite( speed ) && speed > 0.999999 * c && speed < c );
			r3Vec3 velocity = r3Body_GetLinearVelocity( body );
			ENSURE( hypot( (double)velocity.x, (double)velocity.y ) < c );

			double properTime = r3Body_GetProperTime( body );
			double expectedTime = ( ( i + 1 ) * (double)dt ) / expectedGamma;
			ENSURE( properTime > previousTime && fabs( properTime / expectedTime - 1.0 ) < 1e-12 );
			previousTime = properTime;
		}

		r3Pos position = r3Body_GetPosition( body );
		double distance = 10.0 * dt * c;
		ENSURE( fabs( position.x - distance * impulse.x / impulseMagnitude ) < 1e-4 );
		ENSURE( fabs( position.y - distance * impulse.y / impulseMagnitude ) < 1e-4 );
		r3AffineTransform affine = r3Body_GetAffineTransform( body );
		r3Vec3 contractedDirection = r3MulMV( affine.linear, directions[j] );
		ENSURE( fabs( r3Length( contractedDirection ) * expectedGamma - 1.0 ) < 0.002 );

		r3MassData massData = r3Body_GetMassData( body );
		massData.mass *= 2.0f;
		r3Body_SetMassData( body, massData );
		r3Vec3 momentum = r3Body_GetMomentum( body );
		ENSURE( momentum.x == 2.0f * impulse.x && momentum.y == 2.0f * impulse.y );
		ENSURE( fabs( r3Body_GetGamma( body ) / expectedGamma - 1.0 ) < 1e-12 );

		if ( c == (double)(float)c )
		{
			r3Body_SetLinearVelocity( body, (r3Vec3){ (float)c, 0.0f, 0.0f } );
			ENSURE( fabs( r3Body_GetGamma( body ) / worldDef.maxGamma - 1.0 ) < 1e-12 );
			ENSURE( r3Body_GetSpeed( body ) < c );
		}

		r3Body_SetLinearVelocity( body, (r3Vec3){ (float)( 2.0 * c ), (float)( -1.5 * c ), 0.0f } );
		ENSURE( fabs( r3Body_GetGamma( body ) / worldDef.maxGamma - 1.0 ) < 1e-12 );
		ENSURE( r3Body_GetSpeed( body ) < c );
		r3World_Step( world, dt, 3 );
		ENSURE( fabs( r3Body_GetGamma( body ) / worldDef.maxGamma - 1.0 ) < 1e-12 );

		r3World_SetMaxGamma( world, 2.0 );
		ENSURE( fabs( r3Body_GetGamma( body ) - 2.0 ) < 1e-12 );
		r3World_SetMaxGamma( world, 1.0 );
		r3Body_ApplyLinearImpulseToCenter( body, impulse, true );
		r3World_Step( world, dt, 3 );
		ENSURE( r3Body_GetGamma( body ) == 1.0 );
		ENSURE( r3Body_GetSpeed( body ) == 0.0 );
		r3DestroyWorld( world );
	}

	return 0;
}

static int DefaultLightSpeedLimitTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	ENSURE( worldDef.relativityMode == r3_relativitySpecial );
	ENSURE( worldDef.relativityFallbackPolicy == r3_relativityFallbackStrict );
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	ENSURE( r3World_GetRelativityMode( worldId ) == r3_relativitySpecial );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	r3BodyId body = r3CreateBody( worldId, &bodyDef );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 3.0e8f, 1.0e8f, 0.0f } );
	ENSURE( fabs( r3Body_GetGamma( body ) / worldDef.maxGamma - 1.0 ) < 1e-12 );
	ENSURE( r3Body_GetSpeed( body ) < worldDef.speedOfLight );

	r3World_SetRelativityMode( worldId, r3_relativityOff );
	ENSURE( r3World_GetMaximumLinearSpeed( worldId ) == worldDef.maximumLinearSpeed );

	r3DestroyWorld( worldId );
	return 0;
}

static int DormantClockTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId station = r3CreateBody( worldId, &bodyDef );
	bodyDef.type = r3_dynamicBody;
	bodyDef.isAwake = false;
	r3BodyId sleeper = r3CreateBody( worldId, &bodyDef );
	r3Sphere sphere = { .radius = 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( sleeper, &shapeDef, &sphere );

	float dt = 0.125f;
	ENSURE( r3Body_GetProperTime( station ) == 0.0 );
	ENSURE( r3Body_GetProperTime( sleeper ) == 0.0 );
	r3World_Step( worldId, dt, 3 );
	ENSURE( r3Body_GetProperTime( station ) == dt );
	ENSURE( r3Body_GetProperTime( sleeper ) == dt );

	r3Body_SetLinearVelocity( sleeper, (r3Vec3){ 60.0f, 0.0f, 0.0f } );
	ENSURE( r3Body_IsAwake( sleeper ) );
	r3World_Step( worldId, dt, 5 );
	ENSURE( fabs( r3Body_GetProperTime( sleeper ) - 1.8 * dt ) < 1e-12 );

	r3Body_SetAwake( sleeper, false );
	ENSURE( !r3Body_IsAwake( sleeper ) );
	ENSURE( r3Body_GetGamma( sleeper ) == 1.0 );
	ENSURE( r3Body_GetMomentum( sleeper ).x == 0.0f );
	ENSURE( fabs( r3Body_GetTotalEnergy( sleeper ) - 10000.0 * r3Body_GetRestMass( sleeper ) ) <
			1e-10 );
	r3World_Step( worldId, dt, 2 );
	ENSURE( fabs( r3Body_GetProperTime( sleeper ) - 2.8 * dt ) < 1e-12 );

	r3Body_Disable( sleeper );
	r3World_Step( worldId, dt, 2 );
	ENSURE( fabs( r3Body_GetProperTime( sleeper ) - 2.8 * dt ) < 1e-12 );
	r3Body_Enable( sleeper );
	ENSURE( r3Body_GetSpeed( sleeper ) == 0.0 );
	r3World_Step( worldId, dt, 2 );
	ENSURE( fabs( r3Body_GetProperTime( sleeper ) - 3.8 * dt ) < 1e-12 );
	r3World_Step( worldId, 0.0f, 2 );
	ENSURE( r3Body_GetProperTime( station ) == 5.0 * dt );

	// Through automatic sleep, the clock still gains exactly one lab step per step.
	for ( int i = 0; i < 8; ++i )
	{
		r3World_Step( worldId, dt, 3 );
		ENSURE( fabs( r3Body_GetProperTime( sleeper ) - ( 4.8 + i ) * dt ) < 1e-12 );
	}
	ENSURE( !r3Body_IsAwake( sleeper ) );

	r3DestroyWorld( worldId );
	return 0;
}

static int KinematicMomentumDampingTest( void )
{
	for ( int useSetter = 0; useSetter <= 1; ++useSetter )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.speedOfLight = 100.0;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;
		bodyDef.linearVelocity.x = 20.0f;
		bodyDef.linearDamping = useSetter ? 0.0f : 10.0f;
		r3BodyId body = r3CreateBody( world, &bodyDef );
		if ( useSetter )
		{
			r3Body_SetLinearDamping( body, 10.0f );
		}
		r3World_Step( world, 0.1f, 1 );
		double momentumPerMass = 10.0 / sqrt( 1.0 - 0.2 * 0.2 );
		double expected = 100.0 * momentumPerMass / hypot( 100.0, momentumPerMass );
		r3Vec3 velocity = r3Body_GetLinearVelocity( body );
		ENSURE( fabs( velocity.x - expected ) < 2e-6 && velocity.y == 0.0f );
		ENSURE( fabs( r3Body_GetPosition( body ).x - 0.1 * expected ) < 2e-6 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int KinematicClockTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;
	bodyDef.enableSleep = false;
	bodyDef.linearVelocity.x = 60.0f;
	r3BodyId body = r3CreateBody( worldId, &bodyDef );
	r3Sphere sphere = { .radius = 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateSphereShape( body, &shapeDef, &sphere );

	float dt = 0.125f;
	r3World_Step( worldId, dt, 3 );
	ENSURE( fabs( r3Body_GetPosition( body ).x - 60.0 * dt ) < 1e-6 );
	ENSURE( fabs( r3Body_GetGamma( body ) - 1.25 ) < 1e-12 );

	r3Body_SetLinearVelocity( body, (r3Vec3){ 80.0f, 0.0f, 0.0f } );
	r3World_Step( worldId, dt, 5 );
	ENSURE( fabs( r3Body_GetSpeed( body ) - 80.0 ) < 1e-12 );
	ENSURE( fabs( r3Body_GetPosition( body ).x - 140.0 * dt ) < 1e-6 );
	ENSURE( fabs( r3Body_GetProperTime( body ) - 1.4 * dt ) < 1e-12 );
	ENSURE( r3Body_GetMomentum( body ).x == 0.0f );
	ENSURE( fabs( r3Body_GetRapidity( body ) - atanh( 0.8 ) ) < 1e-12 );

	r3WorldTransform target = r3Body_GetTransform( body );
	target.p.x += 50.0f * dt;
	r3Body_SetTargetTransform( body, target, dt, true );
	r3World_Step( worldId, dt, 4 );
	ENSURE( fabs( r3Body_GetPosition( body ).x - target.p.x ) < 1e-6 );
	ENSURE( fabs( r3Body_GetProperTime( body ) - ( 1.4 + sqrt( 0.75 ) ) * dt ) < 1e-12 );

	r3World_SetMaximumLinearSpeed( worldId, 25.0f );
	ENSURE( fabs( r3Body_GetSpeed( body ) - 25.0 ) < 1e-12 );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 0.0f, 200.0f, 0.0f } );
	ENSURE( fabs( r3Body_GetSpeed( body ) - 25.0 ) < 1e-12 );
	ENSURE( fabs( r3Body_GetLinearVelocity( body ).y - 25.0 ) < 1e-6 );

	r3DestroyWorld( worldId );
	return 0;
}

static int BodyMassLifecycleTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	worldDef.gravity = r3Vec3_zero;
	worldDef.contractShapes = true;
	r3WorldId world = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 3.0f, 0.0f, 0.0f };
	bodyDef.linearVelocity = (r3Vec3){ 0.0f, 60.0f, 0.0f };
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .center = { 2.0f, 0.0f, 0.0f }, .radius = 0.5f };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shape = r3CreateSphereShape( body, &shapeDef, &sphere );
	float originalMass = r3Body_GetRestMass( body );
	ENSURE( originalMass > 0.0f );
	ENSURE( r3Body_GetWorldCenter( body ).x == 5.0f );

	r3DestroyShape( shape, true );
	ENSURE( r3Body_GetRestMass( body ) == 0.0f );
	ENSURE( r3Body_GetWorldCenter( body ).x == 3.0f );
	ENSURE( r3Body_GetAffineTransform( body ).translation.x == 3.0f );
	ENSURE( fabs( r3Body_GetGamma( body ) - 1.25 ) < 1e-12 );
	r3World_Step( world, 0.125f, 1 );
	ENSURE( r3Body_GetPosition( body ).x == 3.0f );
	ENSURE( r3Body_GetPosition( body ).y == 7.5f );

	r3CreateSphereShape( body, &shapeDef, &sphere );
	ENSURE( r3Body_GetRestMass( body ) == originalMass );
	ENSURE( r3Body_GetWorldCenter( body ).x == 5.0f );
	r3Body_SetType( body, r3_kinematicBody );
	ENSURE( r3Body_GetWorldCenter( body ).x == 3.0f );
	ENSURE( fabs( r3Body_GetGamma( body ) - 1.25 ) < 1e-12 );

	// Discarding a custom mass on a prescribed body must preserve its velocity.
	r3Body_SetMassData( body, (r3MassData){ .mass = 8.0f } );
	r3Body_SetType( body, r3_dynamicBody );
	ENSURE( r3Body_GetRestMass( body ) == originalMass );
	ENSURE( fabs( r3Body_GetGamma( body ) - 1.25 ) < 1e-12 );
	ENSURE( fabs( r3Body_GetProperTime( body ) - 0.1 ) < 1e-12 );

	r3DestroyWorld( world );
	return 0;
}

static int RelativisticMotionLockTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	worldDef.gravity = (r3Vec3){ 100000.0f, 0.0f, 0.0f };
	r3WorldId world = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.motionLocks.linearX = true;
	bodyDef.linearVelocity = (r3Vec3){ 0.0f, 60.0f, 0.0f };
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3Body_SetMassData( body, (r3MassData){ .mass = 2.0f } );
	r3Body_ApplyLinearImpulseToCenter( body, (r3Vec3){ 1.0e10f, 0.0f, 0.0f }, true );
	ENSURE( r3Body_GetMomentum( body ).x == 0.0f && r3Body_GetMomentum( body ).y == 150.0f );

	r3Body_ApplyForceToCenter( body, (r3Vec3){ 100000.0f, 0.0f, 0.0f }, true );
	r3World_Step( world, 0.125f, 3 );
	ENSURE( fabs( r3Body_GetGamma( body ) - 1.25 ) < 1e-12 );
	ENSURE( r3Body_GetMomentum( body ).x == 0.0f && r3Body_GetMomentum( body ).y == 150.0f );
	ENSURE( r3Body_GetPosition( body ).x == 0.0f );
	ENSURE( fabs( r3Body_GetPosition( body ).y - 7.5 ) < 1e-6 );
	ENSURE( fabs( r3Body_GetProperTime( body ) - 0.1 ) < 1e-12 );

	r3DestroyWorld( world );
	return 0;
}

// Relativity currently uses the classical constraint solver. Its final restitution
// edit must be visible in both the lab velocity and canonical momentum.
static int ConstraintVelocitySyncTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 100.0;
	worldDef.gravity = r3Vec3_zero;
	worldDef.enableContinuous = false;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.restitution = 1.0f;
	shapeDef.baseMaterial.friction = 0.0f;
	r3Sphere sphere = { .radius = 0.5f };
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId wall = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( wall, &shapeDef, &sphere );

	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -1.0f;
	bodyDef.linearVelocity.x = 20.0f;
	r3BodyId ball = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( ball, &shapeDef, &sphere );

	float dt = 0.01f;
	r3World_Step( worldId, dt, 1 );
	r3Vec3 velocity = r3Body_GetLinearVelocity( ball );
	r3Vec3 momentum = r3Body_GetMomentum( ball );
	ENSURE( velocity.x < -5.0f );
	double expected = r3Body_GetRestMass( ball ) * r3Body_GetGamma( ball ) * velocity.x;
	ENSURE( fabs( momentum.x / expected - 1.0 ) < 1e-6 );

	r3Pos position = r3Body_GetPosition( ball );
	r3World_Step( worldId, dt, 1 );
	ENSURE( r3Body_GetPosition( ball ).x < position.x );
	r3DestroyWorld( worldId );
	return 0;
}

/// Stage 2: Launch and reunion clocks, stationary intervals, and step-size convergence.
static int RendezvousClockConvergenceTest( void )
{
	const struct
	{
		r3Pos stationPos;
		r3Vec3 travelAxis;
		double speedOfLight;
		double cruiseBeta;
	} cases[] = {
		{ { 0.0f, 1.5f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 20.0, 0.8 },
		{ { -4.0f, 2.0f, 3.0f }, { 0.6f, 0.0f, 0.8f }, 100.0, 0.6 },
	};
	const float timeSteps[] = { 0.25f, 0.125f, 0.0625f, 0.03125f };

	for ( int cIdx = 0; cIdx < ARRAY_COUNT( cases ); ++cIdx )
	{
		double prevReunionClockError = 0.0;
		double prevMaxPosError = 0.0;

		for ( int level = 0; level < ARRAY_COUNT( timeSteps ); ++level )
		{
			RendezvousParams params = RendezvousDefaultParams();
			params.stationPosition = cases[cIdx].stationPos;
			params.travelAxis = cases[cIdx].travelAxis;
			params.speedOfLight = cases[cIdx].speedOfLight;
			params.cruiseBeta = cases[cIdx].cruiseBeta;
			params.pulseProperInterval = 0.0;

			r3WorldDef worldDef = r3DefaultWorldDef();
			r3WorldId world = r3CreateWorld( &worldDef );
			RendezvousData data = CreateRendezvous( world, &params );

			float dt = timeSteps[level];
			const double* tPhase = data.schedule.phaseLabTimes;
			int launchStep = (int)llround( tPhase[1] / dt );
			int apogeeStartStep = (int)llround( tPhase[4] / dt );
			int apogeeEndStep = (int)llround( tPhase[5] / dt );
			int reunionStep = (int)llround( tPhase[8] / dt );
			int endStep = (int)llround( tPhase[9] / dt );

			double maxPosError = 0.0;
			double launchStationTau = 0.0;
			double launchTravelerTau = 0.0;
			double apogeeStartTau = 0.0;
			double apogeeEndTau = 0.0;
			double reunionStationTau = 0.0;
			double reunionTravelerTau = 0.0;

			for ( int step = 1; step <= endStep; ++step )
			{
				StepRendezvous( world, &data, dt, 1 );

				double t = data.labTime;
				r3Pos expectedPos = RendezvousAnalyticPosition( &data.schedule, t );
				r3Pos actualPos = r3Body_GetPosition( data.travelerId );
				r3Vec3 diff = r3SubPos( actualPos, expectedPos );
				double posError = sqrt( (double)diff.x * diff.x + (double)diff.y * diff.y +
										(double)diff.z * diff.z );
				if ( posError > maxPosError )
				{
					maxPosError = posError;
				}

				if ( step == launchStep )
				{
					launchStationTau = r3Body_GetProperTime( data.stationId );
					launchTravelerTau = r3Body_GetProperTime( data.travelerId );
					ENSURE( fabs( launchStationTau - tPhase[1] ) < 1e-12 );
					ENSURE( fabs( launchTravelerTau - launchStationTau ) < 1e-12 );
					r3Vec3 launchOffset = r3SubPos( actualPos, params.stationPosition );
					ENSURE( r3Length( launchOffset ) < 1e-6f );
				}
				else if ( step == apogeeStartStep )
				{
					apogeeStartTau = r3Body_GetProperTime( data.travelerId );
				}
				else if ( step == apogeeEndStep )
				{
					apogeeEndTau = r3Body_GetProperTime( data.travelerId );
					double holdDt = tPhase[5] - tPhase[4];
					ENSURE( fabs( ( apogeeEndTau - apogeeStartTau ) - holdDt ) < 1e-12 );
				}
				else if ( step == reunionStep )
				{
					reunionStationTau = r3Body_GetProperTime( data.stationId );
					reunionTravelerTau = r3Body_GetProperTime( data.travelerId );
					r3Vec3 reunionOffset = r3SubPos( actualPos, params.stationPosition );
					ENSURE( r3Length( reunionOffset ) < 1e-3f );
				}
			}

			double expectedReunionTau = data.schedule.phaseProperTimes[8];
			double reunionClockError = fabs( reunionTravelerTau - expectedReunionTau );
			ENSURE( fabs( reunionStationTau - tPhase[8] ) < 1e-12 );
			ENSURE( reunionTravelerTau < reunionStationTau );

			// Post-reunion stationary interval preserves the twin clock gap.
			double endStationTau = r3Body_GetProperTime( data.stationId );
			double endTravelerTau = r3Body_GetProperTime( data.travelerId );
			double postGap = endStationTau - endTravelerTau;
			double reunionGap = reunionStationTau - reunionTravelerTau;
			ENSURE( fabs( postGap - reunionGap ) < 1e-12 );

			if ( level == 0 )
			{
				ENSURE( reunionClockError > 1e-4 );
				ENSURE( maxPosError > 1e-4 );
			}
			else
			{
				ENSURE( reunionClockError < 0.30 * prevReunionClockError );
				ENSURE( maxPosError < 0.30 * prevMaxPosError );
			}

			prevReunionClockError = reunionClockError;
			prevMaxPosError = maxPosError;

			DestroyRendezvous( &data );
			r3DestroyWorld( world );
		}
	}

	// Also exercise prescribed motion via r3Body_SetTargetTransform.
	{
		double prevTargetTauError = 0.0;
		const float targetSteps[] = { 0.0625f, 0.03125f };
		for ( int level = 0; level < ARRAY_COUNT( targetSteps ); ++level )
		{
			RendezvousParams params = RendezvousDefaultParams();
			params.useTargetTransform = true;
			params.pulseProperInterval = 0.0;

			r3WorldDef worldDef = r3DefaultWorldDef();
			r3WorldId world = r3CreateWorld( &worldDef );
			RendezvousData data = CreateRendezvous( world, &params );

			float dt = targetSteps[level];
			int endStep = (int)llround( data.schedule.phaseLabTimes[9] / dt );
			for ( int step = 1; step <= endStep; ++step )
			{
				StepRendezvous( world, &data, dt, 1 );
			}

			double expectedEndTau = data.schedule.phaseProperTimes[9];
			double actualEndTau = r3Body_GetProperTime( data.travelerId );
			double tauError = fabs( actualEndTau - expectedEndTau );
			ENSURE( tauError < 1e-3 );
			if ( level > 0 )
			{
				ENSURE( tauError < 0.30 * prevTargetTauError );
			}
			prevTargetTauError = tauError;
			r3Vec3 finalOffset =
				r3SubPos( r3Body_GetPosition( data.travelerId ), params.stationPosition );
			ENSURE( r3Length( finalOffset ) < 1e-4f );

			DestroyRendezvous( &data );
			r3DestroyWorld( world );
		}
	}

	return 0;
}

/// Stage 2: Null-ray light travel times and Doppler ratios on receding and approaching legs.
static int RendezvousRadioDopplerTest( void )
{
	const struct
	{
		r3Vec3 travelAxis;
		double speedOfLight;
		double cruiseBeta;
		double cadence;
	} cases[] = {
		{ { 1.0f, 0.0f, 0.0f }, 20.0, 0.8, 0.2 },
		{ { -0.6f, 0.0f, 0.8f }, 50.0, 0.6, 0.25 },
	};

	for ( int cIdx = 0; cIdx < ARRAY_COUNT( cases ); ++cIdx )
	{
		RendezvousParams params = RendezvousDefaultParams();
		params.travelAxis = cases[cIdx].travelAxis;
		params.speedOfLight = cases[cIdx].speedOfLight;
		params.cruiseBeta = cases[cIdx].cruiseBeta;
		params.pulseProperInterval = cases[cIdx].cadence;

		r3WorldDef worldDef = r3DefaultWorldDef();
		r3WorldId world = r3CreateWorld( &worldDef );
		RendezvousData data = CreateRendezvous( world, &params );

		float dt = 1.0f / 128.0f;
		int endStep = (int)llround( data.schedule.phaseLabTimes[9] / dt );
		for ( int step = 1; step <= endStep; ++step )
		{
			StepRendezvous( world, &data, dt, 2 );
		}

		double c = params.speedOfLight;
		double beta = params.cruiseBeta;
		double expectedRecedeDoppler = sqrt( ( 1.0 + beta ) / ( 1.0 - beta ) );
		double expectedApproachDoppler = sqrt( ( 1.0 - beta ) / ( 1.0 + beta ) );

		const RendezvousPulse* lastByDir[2] = { NULL, NULL };
		int countByDir[2] = { 0, 0 };
		int recedePairs[2] = { 0, 0 };
		int approachPairs[2] = { 0, 0 };
		int stationaryPairs[2] = { 0, 0 };

		for ( int i = 0; i < data.pulseCount; ++i )
		{
			const RendezvousPulse* p = &data.pulses[i];
			int dir = (int)p->direction;
			countByDir[dir] += 1;

			// Every pulse emitted before the post-reunion tail must be received.
			if ( p->emitLabTime <= data.schedule.phaseLabTimes[8] )
			{
				ENSURE( p->received );
			}
			if ( !p->received )
			{
				continue;
			}

			// Null-ray relation holds on the discrete worldline reception.
			ENSURE( fabs( p->lightDistance - c * p->lightTravelTime ) < 1e-5 );
			ENSURE( fabs( p->receiveLabTime - p->analyticReceiveLabTime ) < 2e-4 );
			ENSURE( fabs( p->receiveProperTime - p->analyticReceiveProperTime ) < 2e-4 );
			ENSURE( fabs( p->lightTravelTime - p->analyticLightTravelTime ) < 2e-4 );

			const RendezvousPulse* prev = lastByDir[dir];
			if ( prev != NULL )
			{
				double dTauEmit = p->emitProperTime - prev->emitProperTime;
				double dTauRecv = p->receiveProperTime - prev->receiveProperTime;
				double ratio = dTauRecv / dTauEmit;

				if ( p->direction == Rendezvous_StationToTraveler )
				{
					if ( prev->receivePhase == RendezvousPhase_OutboundCruise &&
						 p->receivePhase == RendezvousPhase_OutboundCruise )
					{
						ENSURE( fabs( ratio - expectedRecedeDoppler ) < 1e-4 );
						recedePairs[dir] += 1;
					}
					else if ( prev->receivePhase == RendezvousPhase_InboundCruise &&
							  p->receivePhase == RendezvousPhase_InboundCruise )
					{
						ENSURE( fabs( ratio - expectedApproachDoppler ) < 1e-4 );
						approachPairs[dir] += 1;
					}
					else if ( ( prev->emitPhase == RendezvousPhase_PreLaunch &&
								p->receivePhase == RendezvousPhase_PreLaunch ) ||
							  ( prev->emitPhase == RendezvousPhase_PostReunion &&
								p->receivePhase == RendezvousPhase_PostReunion ) )
					{
						ENSURE( fabs( ratio - 1.0 ) < 1e-5 );
						stationaryPairs[dir] += 1;
					}
				}
				else
				{
					if ( prev->emitPhase == RendezvousPhase_OutboundCruise &&
						 p->emitPhase == RendezvousPhase_OutboundCruise )
					{
						ENSURE( fabs( ratio - expectedRecedeDoppler ) < 1e-4 );
						recedePairs[dir] += 1;
					}
					else if ( prev->emitPhase == RendezvousPhase_InboundCruise &&
							  p->emitPhase == RendezvousPhase_InboundCruise )
					{
						ENSURE( fabs( ratio - expectedApproachDoppler ) < 1e-4 );
						approachPairs[dir] += 1;
					}
					else if ( ( prev->emitPhase == RendezvousPhase_PreLaunch &&
								p->receivePhase == RendezvousPhase_PreLaunch ) ||
							  ( prev->emitPhase == RendezvousPhase_ApogeeHold &&
								p->emitPhase == RendezvousPhase_ApogeeHold ) ||
							  ( prev->emitPhase == RendezvousPhase_PostReunion &&
								p->receivePhase == RendezvousPhase_PostReunion ) )
					{
						ENSURE( fabs( ratio - 1.0 ) < 1e-5 );
						stationaryPairs[dir] += 1;
					}
				}
			}

			lastByDir[dir] = p;
		}

		for ( int dir = 0; dir < 2; ++dir )
		{
			ENSURE( countByDir[dir] > 20 );
			ENSURE( recedePairs[dir] >= 2 );
			ENSURE( approachPairs[dir] >= 2 );
			ENSURE( stationaryPairs[dir] >= 2 );
		}

		DestroyRendezvous( &data );
		r3DestroyWorld( world );
	}

	return 0;
}

/// A transmitter resumes on its original proper-time cadence, skipping muted ticks.
static int RendezvousPulseResumeTest( void )
{
	RendezvousParams params = RendezvousDefaultParams();
	params.pulseProperInterval = 0.25;
	r3WorldDef def = r3DefaultWorldDef();
	r3WorldId world = r3CreateWorld( &def );
	RendezvousData data = CreateRendezvous( world, &params );

	const float dt = 1.0f / 64.0f;
	for ( int i = 0; i < 64; ++i )
	{
		StepRendezvous( world, &data, dt, 1 );
	}
	int countBeforeMute = data.pulseCount;
	ENSURE( countBeforeMute == 8 );

	data.schedule.params.emitStationPulses = false;
	data.schedule.params.emitTravelerPulses = false;
	for ( int i = 0; i < 128; ++i )
	{
		StepRendezvous( world, &data, dt, 1 );
	}
	ENSURE( data.pulseCount == countBeforeMute );

	double resumeTime = data.labTime;
	double resumeClocks[] = { RendezvousClock( &data, data.stationId ),
							  RendezvousClock( &data, data.travelerId ) };
	data.schedule.params.emitStationPulses = true;
	data.schedule.params.emitTravelerPulses = true;
	for ( int i = 0; i < 64; ++i )
	{
		StepRendezvous( world, &data, dt, 1 );
	}

	int resumed[2] = { 0, 0 };
	for ( int i = countBeforeMute; i < data.pulseCount; ++i )
	{
		const RendezvousPulse* pulse = &data.pulses[i];
		int dir = pulse->direction;
		double firstTick = floor( resumeClocks[dir] / params.pulseProperInterval ) + 1.0;
		double expectedTau = ( firstTick + resumed[dir] ) * params.pulseProperInterval;
		ENSURE( pulse->emitLabTime > resumeTime );
		ENSURE( fabs( pulse->emitProperTime - expectedTau ) < 1e-10 );
		resumed[dir] += 1;
	}
	ENSURE( resumed[Rendezvous_StationToTraveler] == 4 );
	ENSURE( resumed[Rendezvous_TravelerToStation] >= 2 );

	DestroyRendezvous( &data );
	r3DestroyWorld( world );
	return 0;
}

/// Stage 2: The comparison mode keeps lab clocks, receives pulses, and skips contraction.
static int RendezvousClassicalModeTest( void )
{
	RendezvousParams params = RendezvousDefaultParams();
	params.specialRelativity = false;

	r3WorldDef worldDef = r3DefaultWorldDef();
	r3WorldId world = r3CreateWorld( &worldDef );
	RendezvousData data = CreateRendezvous( world, &params );
	ENSURE( r3World_GetRelativityMode( world ) == r3_relativityOff );

	float dt = 1.0f / 64.0f;
	int endStep = (int)llround( 5.0 / dt );
	for ( int step = 1; step <= endStep; ++step )
	{
		StepRendezvous( world, &data, dt, 1 );
	}

	ENSURE( fabs( RendezvousClock( &data, data.stationId ) - data.labTime ) < 1e-12 );
	ENSURE( fabs( RendezvousClock( &data, data.travelerId ) - data.labTime ) < 1e-12 );

	RendezvousAnalyticState analytic = RendezvousEvalAnalytic( &data.schedule, data.labTime );
	ENSURE( fabs( analytic.properTime - data.labTime ) < 1e-12 );

	r3AffineTransform affine = r3Body_GetAffineTransform( data.travelerId );
	ENSURE( fabs( affine.linear.cx.x - 1.0 ) < 1e-6 );
	ENSURE( fabs( affine.linear.cy.y - 1.0 ) < 1e-6 );
	ENSURE( fabs( affine.linear.cz.z - 1.0 ) < 1e-6 );
	ENSURE( fabs( affine.linear.cx.y ) < 1e-6 );
	ENSURE( fabs( affine.linear.cx.z ) < 1e-6 );

	int received = 0;
	for ( int i = 0; i < data.pulseCount; ++i )
	{
		const RendezvousPulse* pulse = &data.pulses[i];
		if ( pulse->received == false )
		{
			continue;
		}
		received += 1;
		ENSURE( fabs( pulse->lightDistance - params.speedOfLight * pulse->lightTravelTime ) <
				1e-4 );
		ENSURE( fabs( pulse->receiveProperTime - pulse->receiveLabTime ) < 1e-12 );
	}
	ENSURE( received > 0 );

	DestroyRendezvous( &data );
	r3DestroyWorld( world );
	return 0;
}

static int ContractedSphereSupportTest( void )
{
	const r3Vec3d direction = { 2.0, -3.0, 4.0 };
	const r3Vec3d stationary = { 0.0, 0.0, 0.0 };
	const double radius = 2.0;
	const double inverseGamma = 0.5;
	r3RelativisticSphere sphere = r3MakeRelativisticSphere( radius, stationary, 1.0 );
	r3Vec3d point = r3RelativisticSphereSupport( sphere, direction );
	r3Vec3d spherePoint = r3Scale3d( radius / sqrt( 29.0 ), direction );
	ENSURE( fabs( point.x - spherePoint.x ) < 1e-14 );
	ENSURE( fabs( point.y - spherePoint.y ) < 1e-14 );
	ENSURE( fabs( point.z - spherePoint.z ) < 1e-14 );

	sphere = r3MakeRelativisticSphere( radius, (r3Vec3d){ 8.0, 0.0, 0.0 }, inverseGamma );
	point = r3RelativisticSphereSupport( sphere, (r3Vec3d){ -3.0, 0.0, 0.0 } );
	ENSURE( point.x == -1.0 && point.y == 0.0 && point.z == 0.0 );
	point = r3RelativisticSphereSupport( sphere, (r3Vec3d){ 0.0, 5.0, 0.0 } );
	ENSURE( point.x == 0.0 && point.y == radius && point.z == 0.0 );

	// C^2 has diagonals (0.73, 0.52, 1) and its xy entry is -0.36.
	sphere = r3MakeRelativisticSphere( radius, (r3Vec3d){ 3.0, 4.0, 0.0 }, inverseGamma );
	point = r3RelativisticSphereSupport( sphere, direction );
	double scale = radius / sqrt( 27.92 );
	ENSURE( fabs( point.x - 2.54 * scale ) < 1e-14 );
	ENSURE( fabs( point.y + 2.28 * scale ) < 1e-14 );
	ENSURE( fabs( point.z - 4.0 * scale ) < 1e-14 );
	return 0;
}

static int ContractedSphereBoundsTest( void )
{
	const double radius = 2.0;
	const r3Pos center = { 3.0, -5.0, 7.0 };
	r3RelativisticSphere sphere =
		r3MakeRelativisticSphere( radius, (r3Vec3d){ 0.0, 0.0, 0.0 }, 1.0 );
	r3AABB bounds = r3ComputeRelativisticSphereAABB( sphere, center );
	ENSURE( bounds.lowerBound.x == 1.0f && bounds.upperBound.x == 5.0f );
	ENSURE( bounds.lowerBound.y == -7.0f && bounds.upperBound.y == -3.0f );
	ENSURE( bounds.lowerBound.z == 5.0f && bounds.upperBound.z == 9.0f );

	sphere = r3MakeRelativisticSphere( radius, (r3Vec3d){ 8.0, 0.0, 0.0 }, 0.5 );
	bounds = r3ComputeRelativisticSphereAABB( sphere, center );
	ENSURE( bounds.lowerBound.x == 2.0f && bounds.upperBound.x == 4.0f );
	ENSURE( bounds.lowerBound.y == -7.0f && bounds.upperBound.y == -3.0f );
	ENSURE( bounds.lowerBound.z == 5.0f && bounds.upperBound.z == 9.0f );

	sphere = r3MakeRelativisticSphere( radius, (r3Vec3d){ 3.0, 4.0, 0.0 }, 0.5 );
	bounds = r3ComputeRelativisticSphereAABB( sphere, center );
	double extentX = radius * sqrt( 0.73 );
	double extentY = radius * sqrt( 0.52 );
	ENSURE( bounds.lowerBound.x <= center.x - extentX &&
			nextafterf( bounds.lowerBound.x, INFINITY ) > center.x - extentX );
	ENSURE( bounds.upperBound.x >= center.x + extentX &&
			nextafterf( bounds.upperBound.x, -INFINITY ) < center.x + extentX );
	ENSURE( bounds.lowerBound.y <= center.y - extentY &&
			nextafterf( bounds.lowerBound.y, INFINITY ) > center.y - extentY );
	ENSURE( bounds.upperBound.y >= center.y + extentY &&
			nextafterf( bounds.upperBound.y, -INFINITY ) < center.y + extentY );
	ENSURE( bounds.lowerBound.z == 5.0f && bounds.upperBound.z == 9.0f );

#if defined( RBOX3D_DOUBLE_PRECISION )
	// A point halfway between floats needs two distinct bounds even at zero radius.
	double x = 1.0 + 0.5 * FLT_EPSILON;
	sphere = r3MakeRelativisticSphere( 0.0, (r3Vec3d){ 0.0, 0.0, 0.0 }, 1.0 );
	bounds = r3ComputeRelativisticSphereAABB( sphere, (r3Pos){ x, 0.0, 0.0 } );
	ENSURE( bounds.lowerBound.x == 1.0f && bounds.upperBound.x == 1.0f + FLT_EPSILON );
#endif
	return 0;
}

static int HighGammaContractedSphereTest( void )
{
	r3Vec4d momentum = r3MomentumFromSpatial( (r3Vec3d){ 1e12, 0.0, 0.0 }, 1.0, 1.0 );
	double inverseGamma = 1.0 / r3GammaFromMomentum( momentum, 1.0, 1.0 );
	r3RelativisticSphere sphere =
		r3MakeRelativisticSphere( 2.0, r3VelocityFromMomentum( momentum, 1.0 ), inverseGamma );
	double extent = 2.0 * inverseGamma;
	r3Vec3d point = r3RelativisticSphereSupport( sphere, (r3Vec3d){ 1.0, 0.0, 0.0 } );
	ENSURE( fabs( point.x / extent - 1.0 ) < 1e-14 );

	r3AABB bounds = r3ComputeRelativisticSphereAABB( sphere, (r3Pos){ 0.0, 0.0, 0.0 } );
	ENSURE( bounds.upperBound.x >= extent && bounds.upperBound.x < extent * ( 1.0 + FLT_EPSILON ) );
	ENSURE( bounds.lowerBound.x == -bounds.upperBound.x );

	// The center is exactly representable in float, but adding the tiny radius rounds to the
	// same coordinate even in double. The box must still enclose both sides of the center.
	r3Pos distantCenter = { 1048576.0, 0.0, 0.0 };
	bounds = r3ComputeRelativisticSphereAABB( sphere, distantCenter );
	ENSURE( bounds.lowerBound.x == nextafterf( (float)distantCenter.x, -INFINITY ) );
	ENSURE( bounds.upperBound.x == nextafterf( (float)distantCenter.x, INFINITY ) );
	return 0;
}

static int SpherePairContactTest( void )
{
	const r3Vec3d zero = { 0.0, 0.0, 0.0 };
	r3RelativisticSphere a = r3MakeRelativisticSphere( 2.0, zero, 1.0 );
	r3RelativisticSphere b = r3MakeRelativisticSphere( 3.0, zero, 1.0 );
	r3RelativisticSphereContact contact =
		r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 3.0, 4.0, 0.0 } );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 );
	ENSURE( fabs( contact.normal.x - 0.6 ) < 1e-14 && fabs( contact.normal.y - 0.8 ) < 1e-14 );

	contact = r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 2.5, 0.0, 0.0 } );
	ENSURE( contact.type == r3_sphereOverlapping && contact.scaleSquared == 0.25 );
	contact = r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 0.0, -10.0, 0.0 } );
	ENSURE( contact.type == r3_sphereSeparated && contact.scaleSquared == 4.0 &&
			contact.normal.y == -1.0 );

	a = r3MakeRelativisticSphere( 2.0, (r3Vec3d){ 1.0, 0.0, 0.0 }, 0.5 );
	b = r3MakeRelativisticSphere( 3.0, (r3Vec3d){ -1.0, 0.0, 0.0 }, 0.25 );
	contact = r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 1.75, 0.0, 0.0 } );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 );
	ENSURE( contact.normal.x == 1.0 && contact.normal.y == 0.0 && contact.normal.z == 0.0 );
	contact = r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 0.0, 5.0, 0.0 } );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 );
	ENSURE( contact.normal.x == 0.0 && contact.normal.y == 1.0 && contact.normal.z == 0.0 );

	contact = r3ComputeRelativisticSphereContact( a, b, zero );
	ENSURE( contact.type == r3_sphereOverlapping && contact.scaleSquared == 0.0 );
	ENSURE( r3Length3d( contact.normal ) == 0.0 );

	r3RelativisticSphere point = r3MakeRelativisticSphere( 0.0, zero, 1.0 );
	contact = r3ComputeRelativisticSphereContact( point, a, (r3Vec3d){ -1.0, 0.0, 0.0 } );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 &&
			contact.normal.x == -1.0 );
	contact = r3ComputeRelativisticSphereContact( point, point, zero );
	ENSURE( contact.type == r3_sphereTouching && contact.scaleSquared == 0.0 );
	ENSURE( r3Length3d( contact.normal ) == 0.0 );
	contact = r3ComputeRelativisticSphereContact( point, point, (r3Vec3d){ 0.0, 0.0, 1.0 } );
	ENSURE( contact.type == r3_sphereSeparated && isinf( contact.scaleSquared ) &&
			contact.normal.z == 1.0 );
	return 0;
}

static int ObliqueSpherePairContactTest( void )
{
	// The common normal is parallel to (2, -1, 2). The point on each ellipsoid with that
	// normal is Q*n/sqrt(n^T*Q*n) relative to its center. Adding those offsets gives external
	// tangency, and radial scaling creates a known overlap or separation without changing the
	// normal.
	r3RelativisticSphere a = r3MakeRelativisticSphere( 2.0, (r3Vec3d){ 1.0, 0.0, 0.0 }, 0.5 );
	r3RelativisticSphere b = r3MakeRelativisticSphere( 3.0, (r3Vec3d){ 0.0, 3.0, 4.0 }, 0.8 );
	r3Vec3d qANormal = { 2.0, -4.0, 8.0 };
	r3Vec3d qBNormal = { 18.0, 9.0 * ( -0.8704 - 2.0 * 0.1728 ), 9.0 * ( 0.1728 + 2.0 * 0.7696 ) };
	r3Vec3d normal = { 2.0, -1.0, 2.0 };
	r3Vec3d d = r3Add3d( r3Scale3d( 1.0 / sqrt( r3Dot3d( normal, qANormal ) ), qANormal ),
						 r3Scale3d( 1.0 / sqrt( r3Dot3d( normal, qBNormal ) ), qBNormal ) );
	normal = r3Scale3d( 1.0 / 3.0, normal );

	const struct
	{
		double scale;
		r3RelativisticSphereContactType type;
	} cases[] = {
		{ 1.0 - 1e-8, r3_sphereOverlapping },
		{ 1.0, r3_sphereTouching },
		{ 1.0 + 1e-8, r3_sphereSeparated },
	};
	for ( int i = 0; i < ARRAY_COUNT( cases ); ++i )
	{
		double scale = cases[i].scale;
		r3RelativisticSphereContact contact =
			r3ComputeRelativisticSphereContact( a, b, r3Scale3d( scale, d ) );
		ENSURE( contact.type == cases[i].type );
		ENSURE( fabs( contact.scaleSquared - scale * scale ) < 1e-14 );
		ENSURE( r3Length3d( r3Add3d( contact.normal, r3Scale3d( -1.0, normal ) ) ) < 1e-14 );

		r3RelativisticSphereContact reversed =
			r3ComputeRelativisticSphereContact( b, a, r3Scale3d( -scale, d ) );
		ENSURE( reversed.type == contact.type &&
				fabs( reversed.scaleSquared - contact.scaleSquared ) < 1e-14 );
		ENSURE( r3Length3d( r3Add3d( reversed.normal, contact.normal ) ) < 1e-14 );
	}
	return 0;
}

static int HighGammaSpherePairContactTest( void )
{
	r3RelativisticSphere a = r3MakeRelativisticSphere( 2.0, (r3Vec3d){ 3.0, 4.0, 0.0 }, 1e-12 );
	r3RelativisticSphere b = r3MakeRelativisticSphere( 3.0, (r3Vec3d){ -3.0, -4.0, 0.0 }, 2e-12 );
	r3Vec3d axis = { 0.6, 0.8, 0.0 };
	double axialDistance = 2.0e-12 + 6.0e-12;
	r3RelativisticSphereContact contact =
		r3ComputeRelativisticSphereContact( a, b, r3Scale3d( axialDistance, axis ) );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 );
	ENSURE( fabs( contact.normal.x - axis.x ) < 1e-14 &&
			fabs( contact.normal.y - axis.y ) < 1e-14 );
	contact = r3ComputeRelativisticSphereContact(
		a, b, r3Scale3d( axialDistance * ( 1.0 + 1e-8 ), axis ) );
	ENSURE( contact.type == r3_sphereSeparated &&
			fabs( contact.scaleSquared - ( 1.0 + 2e-8 ) ) < 1e-14 );
	contact = r3ComputeRelativisticSphereContact( a, b, (r3Vec3d){ 0.0, 0.0, 5.0 } );
	ENSURE( contact.type == r3_sphereTouching && fabs( contact.scaleSquared - 1.0 ) < 1e-14 );
	ENSURE( contact.normal.z == 1.0 );
	return 0;
}

static r3RelativisticSphereMotion MakeSphereMotion( double radius, r3Vec3d center, r3Vec3d velocity,
													double inverseGamma )
{
	r3RelativisticSphereMotion motion;
	motion.sphere = r3MakeRelativisticSphere( radius, velocity, inverseGamma );
	motion.center = center;
	motion.velocity = velocity;
	return motion;
}

static int SweptSphereHeadOnTest( void )
{
	const r3Vec3d zero = { 0.0, 0.0, 0.0 };
	r3RelativisticSphereMotion a =
		MakeSphereMotion( 2.0, (r3Vec3d){ -10.0, 0.0, 0.0 }, (r3Vec3d){ 5.0, 0.0, 0.0 }, 1.0 );
	r3RelativisticSphereMotion b =
		MakeSphereMotion( 3.0, (r3Vec3d){ 10.0, 0.0, 0.0 }, (r3Vec3d){ -5.0, 0.0, 0.0 }, 1.0 );

	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( a, b, 2.0 );
	ENSURE( sweep.hit );
	ENSURE( fabs( sweep.time - 1.5 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 && sweep.normal.y == 0.0 &&
			sweep.normal.z == 0.0 );

	sweep = r3ComputeRelativisticSphereSweep( a, b, 1.5 );
	ENSURE( sweep.hit && !sweep.grazing && fabs( sweep.time - 1.5 ) < 1e-12 );
	sweep = r3ComputeRelativisticSphereSweep( a, b, 1.499 );
	ENSURE( !sweep.hit );

	// Touching at the start.
	a.center = (r3Vec3d){ -2.5, 0.0, 0.0 };
	b.center = (r3Vec3d){ 2.5, 0.0, 0.0 };
	sweep = r3ComputeRelativisticSphereSweep( a, b, 1.0 );
	ENSURE( sweep.hit && sweep.time == 0.0 && sweep.normal.x == 1.0 );

	// Moving apart from a separated state.
	a.center = (r3Vec3d){ -10.0, 0.0, 0.0 };
	b.center = (r3Vec3d){ 10.0, 0.0, 0.0 };
	a.velocity = (r3Vec3d){ -5.0, 0.0, 0.0 };
	b.velocity = (r3Vec3d){ 5.0, 0.0, 0.0 };
	a.sphere = r3MakeRelativisticSphere( 2.0, a.velocity, 1.0 );
	b.sphere = r3MakeRelativisticSphere( 3.0, b.velocity, 1.0 );
	sweep = r3ComputeRelativisticSphereSweep( a, b, 10.0 );
	ENSURE( !sweep.hit );

	// Stationary and coincident.
	a.velocity = zero;
	b.velocity = zero;
	a.sphere = r3MakeRelativisticSphere( 2.0, zero, 1.0 );
	b.sphere = r3MakeRelativisticSphere( 3.0, zero, 1.0 );
	sweep = r3ComputeRelativisticSphereSweep( a, b, 10.0 );
	ENSURE( !sweep.hit );
	a.center = zero;
	b.center = zero;
	sweep = r3ComputeRelativisticSphereSweep( a, b, 10.0 );
	ENSURE( sweep.hit && sweep.time == 0.0 && r3Length3d( sweep.normal ) == 0.0 );

	// Invalid horizons do not report contact.
	sweep = r3ComputeRelativisticSphereSweep( a, b, -1.0 );
	ENSURE( !sweep.hit );
	sweep = r3ComputeRelativisticSphereSweep( a, b, NAN );
	ENSURE( !sweep.hit );
	return 0;
}

static int SweptSphereContractionTest( void )
{
	r3RelativisticSphereMotion a =
		MakeSphereMotion( 2.0, (r3Vec3d){ -10.0, 0.0, 0.0 }, (r3Vec3d){ 10.0, 0.0, 0.0 }, 0.5 );
	r3RelativisticSphereMotion b =
		MakeSphereMotion( 3.0, (r3Vec3d){ 10.0, 0.0, 0.0 }, (r3Vec3d){ -10.0, 0.0, 0.0 }, 0.5 );

	// Longitudinal contact distance is (2 + 3) * 0.5 = 2.5, closing at 20.
	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( a, b, 2.0 );
	ENSURE( sweep.hit && fabs( sweep.time - 0.875 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 );

	// Different contraction factors along the same axis give 2 * 0.5 + 3 * 0.8 = 3.4.
	b.sphere = r3MakeRelativisticSphere( 3.0, b.velocity, 0.8 );
	sweep = r3ComputeRelativisticSphereSweep( a, b, 2.0 );
	ENSURE( sweep.hit && fabs( sweep.time - 0.83 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 );

	// A transverse offset sees the ellipsoid: x = 2.5 * sqrt(1 - (3/5)^2) = 2.
	b.sphere = r3MakeRelativisticSphere( 3.0, b.velocity, 0.5 );
	b.center = (r3Vec3d){ 10.0, 3.0, 0.0 };
	sweep = r3ComputeRelativisticSphereSweep( a, b, 2.0 );
	ENSURE( sweep.hit && fabs( sweep.time - 0.9 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 0.9363291775690445 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.y - 0.3511234415883917 ) < 1e-12 );
	return 0;
}

static int SweptSphereHighGammaTest( void )
{
	const double speedOfLight = 100.0;
	const double speed = 0.99 * speedOfLight;
	const double inverseGamma = sqrt( 1.0 - 0.99 * 0.99 );
	r3RelativisticSphereMotion a = MakeSphereMotion( 2.0, (r3Vec3d){ -10.0, 0.0, 0.0 },
													 (r3Vec3d){ speed, 0.0, 0.0 }, inverseGamma );
	r3RelativisticSphereMotion b = MakeSphereMotion( 3.0, (r3Vec3d){ 10.0, 0.0, 0.0 },
													 (r3Vec3d){ -speed, 0.0, 0.0 }, inverseGamma );

	double contactDistance = 5.0 * inverseGamma;
	double expectedTime = ( 20.0 - contactDistance ) / ( 2.0 * speed );
	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( a, b, 1.0 );
	ENSURE( sweep.hit );
	ENSURE( fabs( sweep.time - expectedTime ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 );

	// Different speeds exercise the general two-contraction contact path.
	b.velocity = (r3Vec3d){ -50.0, 0.0, 0.0 };
	b.sphere = r3MakeRelativisticSphere( 3.0, b.velocity, sqrt( 1.0 - 0.25 ) );
	double contactDistance2 = 2.0 * inverseGamma + 3.0 * sqrt( 0.75 );
	double expectedTime2 = ( 20.0 - contactDistance2 ) / ( speed + 50.0 );
	sweep = r3ComputeRelativisticSphereSweep( a, b, 1.0 );
	ENSURE( sweep.hit && fabs( sweep.time - expectedTime2 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 );
	return 0;
}

static int SweptSphereGrazingTest( void )
{
	r3RelativisticSphereMotion a =
		MakeSphereMotion( 1.0, (r3Vec3d){ 0.0, 0.0, 0.0 }, (r3Vec3d){ 0.0, 0.0, 0.0 }, 1.0 );
	r3RelativisticSphereMotion b =
		MakeSphereMotion( 1.0, (r3Vec3d){ -10.0, 2.0, 0.0 }, (r3Vec3d){ 5.0, 0.0, 0.0 }, 1.0 );

	// The pass is exactly tangent at t = 2, so the time is only well conditioned to
	// about sqrt(DBL_EPSILON) while the normal is still accurate.
	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( a, b, 4.0 );
	ENSURE( sweep.hit && sweep.grazing );
	ENSURE( fabs( sweep.time - 2.0 ) < 1e-6 );
	ENSURE( sweep.normal.y > 0.999 );

	sweep = r3ComputeRelativisticSphereSweep( a, b, 2.0 );
	ENSURE( sweep.hit && sweep.grazing && fabs( sweep.time - 2.0 ) < 1e-6 );

	b.center.y = 2.0 + 1e-6;
	sweep = r3ComputeRelativisticSphereSweep( a, b, 4.0 );
	ENSURE( !sweep.hit );

	b.center.y = 2.0 - 1e-6;
	sweep = r3ComputeRelativisticSphereSweep( a, b, 4.0 );
	ENSURE( sweep.hit && !sweep.grazing );
	ENSURE( sweep.time > 1.999 && sweep.time < 2.0 );
	ENSURE( sweep.normal.y > 0.999 );
	return 0;
}

static int SweptSphereObliqueTest( void )
{
	const r3Vec3d zero = { 0.0, 0.0, 0.0 };
	r3RelativisticSphereMotion a = MakeSphereMotion( 2.0, zero, (r3Vec3d){ 0.0, 10.0, 0.0 }, 0.5 );
	r3RelativisticSphereMotion b = MakeSphereMotion( 2.0, zero, (r3Vec3d){ -10.0, 0.0, 0.0 }, 0.5 );

	// The equal radii make the Minkowski difference symmetric about (1, 1, 0), so the
	// contact normal there is exactly the bisector and the relative velocity is -normal.
	r3Vec3d probe = { 1.0, 1.0, 0.0 };
	r3RelativisticSphereContact contact =
		r3ComputeRelativisticSphereContact( a.sphere, b.sphere, probe );
	r3Vec3d contactDisplacement = r3Scale3d( 1.0 / sqrt( contact.scaleSquared ), probe );
	double diagonal = 1.0 / sqrt( 2.0 );
	ENSURE( fabs( contact.normal.x - diagonal ) < 1e-12 );
	ENSURE( fabs( contact.normal.y - diagonal ) < 1e-12 );

	double time = 0.5;
	double speed = r3Length3d( r3Sub3d( b.velocity, a.velocity ) );
	b.center = r3Add3d( contactDisplacement, r3Scale3d( speed * time, contact.normal ) );
	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( a, b, 1.0 );
	ENSURE( sweep.hit );
	ENSURE( fabs( sweep.time - time ) < 1e-10 );
	ENSURE( r3Length3d( r3Sub3d( sweep.normal, contact.normal ) ) < 1e-10 );

	sweep = r3ComputeRelativisticSphereSweep( a, b, time - 1e-6 );
	ENSURE( !sweep.hit );
	return 0;
}

static int SweptSpherePointTest( void )
{
	const r3Vec3d zero = { 0.0, 0.0, 0.0 };
	r3RelativisticSphereMotion point = MakeSphereMotion( 0.0, zero, zero, 1.0 );
	r3RelativisticSphereMotion sphere =
		MakeSphereMotion( 2.0, (r3Vec3d){ 10.0, 0.0, 0.0 }, (r3Vec3d){ -3.0, 0.0, 0.0 }, 1.0 );
	r3RelativisticSphereSweep sweep = r3ComputeRelativisticSphereSweep( point, sphere, 10.0 );
	ENSURE( sweep.hit && fabs( sweep.time - 8.0 / 3.0 ) < 1e-12 );
	ENSURE( fabs( sweep.normal.x - 1.0 ) < 1e-12 );

	r3RelativisticSphereMotion pointA =
		MakeSphereMotion( 0.0, zero, (r3Vec3d){ 1.0, 0.0, 0.0 }, 1.0 );
	r3RelativisticSphereMotion pointB =
		MakeSphereMotion( 0.0, (r3Vec3d){ 2.0, 0.0, 0.0 }, (r3Vec3d){ -1.0, 0.0, 0.0 }, 1.0 );
	sweep = r3ComputeRelativisticSphereSweep( pointA, pointB, 2.0 );
	ENSURE( sweep.hit && fabs( sweep.time - 1.0 ) < 1e-12 );
	ENSURE( r3Length3d( sweep.normal ) == 0.0 );

	pointB.center.y = 1e-6;
	sweep = r3ComputeRelativisticSphereSweep( pointA, pointB, 2.0 );
	ENSURE( !sweep.hit );
	return 0;
}

static int ThomasPrecessionTest( void )
{
	const double pi = 3.14159265358979323846;
	const double c = 10.0;
	const double gamma = 1.25;
	const double speed = 6.0;
	const int steps = 512;
	const float dt = 1.0f / 128.0f;
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = c;
	worldDef.gravity = r3Vec3_zero;
	worldDef.enableSleep = false;
	r3WorldId world = r3CreateWorld( &worldDef );

	r3BodyDef def = r3DefaultBodyDef();
	def.type = r3_dynamicBody;
	def.linearVelocity = (r3Vec3){ (float)speed, 0.0f, 0.0f };
	r3BodyId body = r3CreateBody( world, &def );
	def.motionLocks.angularZ = true;
	r3BodyId lockedBody = r3CreateBody( world, &def );
	r3MassData mass = { .mass = 1.0f, .inertia = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
	r3Body_SetMassData( body, mass );
	r3Body_SetMassData( lockedBody, mass );

	// Kick through a polygon at fixed gamma. In the circular limit, the
	// transported axes precess by -2*pi*(gamma - 1) about the orbit normal.
	for ( int i = 0; i < steps; ++i )
	{
		double a = 2.0 * pi * i / steps;
		double b = 2.0 * pi * ( i + 1 ) / steps;
		double scale = mass.mass * gamma * speed / dt;
		r3Vec3 force = { (float)( scale * ( cos( b ) - cos( a ) ) ),
						 (float)( scale * ( sin( b ) - sin( a ) ) ), 0.0f };
		r3Body_ApplyForceToCenter( body, force, true );
		r3Body_ApplyForceToCenter( lockedBody, force, true );
		r3World_Step( world, dt, 1 );
	}

	ENSURE( fabs( r3Body_GetGamma( body ) - gamma ) < 2e-6 );
	r3Vec3 axis = r3RotateVector( r3Body_GetRotation( body ), r3Vec3_axisX );
	ENSURE( r3Length( r3Sub( axis, (r3Vec3){ 0.0f, -1.0f, 0.0f } ) ) < 1e-4f );
	ENSURE( r3LengthSquared( r3Body_GetAngularVelocity( body ) ) == 0.0f );
	ENSURE( r3Body_GetRotation( lockedBody ).s == 1.0f );
	r3DestroyWorld( world );
	return 0;
}

static int LockedRestSpinTest( void )
{
	for ( int boosted = 0; boosted <= 1; ++boosted )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.speedOfLight = 10.0;
		def.gravity = r3Vec3_zero;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.motionLocks.angularZ = true;
		bodyDef.angularVelocity.z = 2.0f;
		bodyDef.linearVelocity.x = boosted ? 8.0f : 0.0f;
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3ShapeDef shape = r3DefaultShapeDef();
		r3Sphere sphere = { .radius = 0.5f };
		r3CreateSphereShape( body, &shape, &sphere );
		ENSURE( r3Body_GetAngularVelocity( body ).z == 0.0f );
		r3Body_ApplyAngularImpulse( body, (r3Vec3){ 0, 0, 1 }, true );
		r3Body_ApplyLinearImpulse( body, (r3Vec3){ 0, 0.1f, 0 }, (r3Pos){ 0.3, 0, 0 }, true );
		ENSURE( r3Body_GetAngularVelocity( body ).z == 0.0f );
		r3Body_ApplyTorque( body, (r3Vec3){ 0, 0, 1 }, true );
		if ( boosted )
		{
			// The boost changes direction, producing transport about the locked axis.
			r3Body_ApplyForceToCenter( body, (r3Vec3){ 0, 1, 0 }, true );
		}
		r3World_Step( world, 0.1f, 1 );
		ENSURE( r3Body_GetAngularVelocity( body ).z == 0.0f );
		ENSURE( r3Body_GetRotation( body ).v.z == 0.0f );
		r3Body_ApplyTorque( body, (r3Vec3){ 1, 0, 0 }, true );
		r3World_Step( world, 0.1f, 1 );
		ENSURE( r3Body_GetAngularVelocity( body ).x > 0.0f );
		ENSURE( r3Body_GetAngularVelocity( body ).z == 0.0f );
		r3DestroyWorld( world );
	}
	return 0;
}

static int BoostedPointLoadTest( void )
{
	const float dt = 1.0f / 128.0f;
	const float impulse = 0.01f;
	for ( int aligned = 0; aligned <= 1; ++aligned )
	{
		for ( int useForce = 0; useForce <= 1; ++useForce )
		{
			r3WorldDef worldDef = r3DefaultWorldDef();
			worldDef.speedOfLight = 100.0;
			worldDef.gravity = r3Vec3_zero;
			r3WorldId world = r3CreateWorld( &worldDef );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.linearVelocity.x = 80.0f;
			r3BodyId body = r3CreateBody( world, &bodyDef );
			r3Sphere sphere = { .radius = 0.5f };
			r3ShapeDef shape = r3DefaultShapeDef();
			r3CreateSphereShape( body, &shape, &sphere );
			r3Pos point = aligned ? (r3Pos){ 0.3, 0, 0 } : (r3Pos){ 0, -0.5, 0 };
			r3Vec3 load = aligned ? (r3Vec3){ 0, impulse, 0 } : (r3Vec3){ impulse, 0, 0 };
			if ( useForce )
			{
				r3Body_ApplyForce( body, r3MulSV( 1.0f / dt, load ), point, true );
				r3World_Step( world, dt, 4 );
			}
			else
			{
				r3Body_ApplyLinearImpulse( body, load, point, true );
			}
			double spin = r3Body_GetRestRotationalInertia( body ).cz.z * r3Body_GetAngularVelocity( body ).z;
			double expectedSpin = ( aligned ? 0.5 : 0.3 ) * impulse;
			ENSURE( fabs( spin - expectedSpin ) < 2e-6 );
			r3DestroyWorld( world );
		}
	}
	return 0;
}

static int BoostedSpinKinematicsTest( void )
{
	for ( int i = 0; i < 2; ++i )
	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativitySpecial;
		worldDef.speedOfLight = 10.0;
		worldDef.gravity = r3Vec3_zero;
		worldDef.contractShapes = i == 0;
		r3WorldId world = r3CreateWorld( &worldDef );

		r3BodyDef def = r3DefaultBodyDef();
		def.type = r3_dynamicBody;
		def.linearVelocity = (r3Vec3){ 8.0f, 0.0f, 0.0f };
		def.angularVelocity = (r3Vec3){ 0.0f, 0.0f, 2.0f };
		r3BodyId body = r3CreateBody( world, &def );
		r3Sphere sphere = { .radius = 1.0f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateSphereShape( body, &shapeDef, &sphere );

		float inverseGamma = 0.6f;
		float spatialScale = worldDef.contractShapes ? inverseGamma : 1.0f;
		r3Vec3 v = r3Body_GetLocalPointVelocity( body, r3Vec3_axisX );
		ENSURE( r3Length( r3Sub( v, (r3Vec3){ 8.0f, 2.0f * inverseGamma, 0.0f } ) ) < 1e-6f );
		r3Vec3 vWorld = r3Body_GetWorldPointVelocity( body, (r3Pos){ spatialScale, 0.0f, 0.0f } );
		ENSURE( r3Length( r3Sub( v, vWorld ) ) < 1e-6f );
		v = r3Body_GetLocalPointVelocity( body, r3Vec3_axisY );
		ENSURE( fabsf( v.x - ( 8.0f - 2.0f * inverseGamma * spatialScale ) ) < 1e-6f );

		for ( int j = 0; j < 16; ++j )
		{
			r3World_Step( world, 0.0625f, 4 );
		}
		float angle = 2.0f * inverseGamma;
		r3Vec3 axis = r3RotateVector( r3Body_GetRotation( body ), r3Vec3_axisX );
		ENSURE( r3Length( r3Sub( axis, (r3Vec3){ cosf( angle ), sinf( angle ), 0.0f } ) ) < 1e-5f );
		ENSURE( r3Body_GetAngularVelocity( body ).z == 2.0f );

		// A target pose still takes lab time even though the dynamic spin rate is proper-time
		// based.
		r3Quat turn = { { 0.0f, 0.0f, sinf( 0.05f ) }, cosf( 0.05f ) };
		r3WorldTransform target = r3Body_GetTransform( body );
		target.p.x += 0.5f;
		target.q = r3MulQuat( turn, target.q );
		r3Body_SetTargetTransform( body, target, 0.0625f, true );
		r3World_Step( world, 0.0625f, 4 );
		axis = r3RotateVector( r3Body_GetRotation( body ), r3Vec3_axisX );
		ENSURE( r3Length( r3Sub( axis, r3RotateVector( target.q, r3Vec3_axisX ) ) ) < 1e-5f );
		r3DestroyWorld( world );
	}
	return 0;
}

static int TorqueFreeSymmetricTopTest( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativitySpecial;
	worldDef.speedOfLight = 10.0;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &worldDef );
	r3BodyDef def = r3DefaultBodyDef();
	def.type = r3_dynamicBody;
	def.linearVelocity = (r3Vec3){ 8.0f, 0.0f, 0.0f };
	def.angularVelocity = (r3Vec3){ 1.0f, 0.0f, 2.0f };
	r3BodyId body = r3CreateBody( world, &def );
	r3MassData mass = { .mass = 2.0f, .inertia = { { 2, 0, 0 }, { 0, 2, 0 }, { 0, 0, 3 } } };
	r3Body_SetMassData( body, mass );

	for ( int i = 0; i < 256; ++i )
	{
		r3World_Step( world, 0.0078125f, 1 );
	}

	// For I_x = I_y, the symmetric top factors into a rotation about fixed
	// spatial angular momentum and a rotation about the local symmetry axis.
	float tau = 1.2f;
	r3Vec3 l0 = r3MulMV( mass.inertia, def.angularVelocity );
	float halfAngleL = tau * r3Length( l0 ) / 4.0f;
	r3Quat aboutL = { r3MulSV( sinf( halfAngleL ), r3Normalize( l0 ) ), cosf( halfAngleL ) };
	r3Quat aboutZ = { { 0.0f, 0.0f, -sinf( 0.5f * tau ) }, cosf( 0.5f * tau ) };
	r3Quat actual = r3Body_GetRotation( body );
	r3Quat expected = r3MulQuat( aboutL, aboutZ );
	ENSURE( r3Length( r3Sub( r3RotateVector( actual, r3Vec3_axisX ),
							 r3RotateVector( expected, r3Vec3_axisX ) ) ) < 2e-4f );
	ENSURE( r3Length( r3Sub( r3RotateVector( actual, r3Vec3_axisZ ),
							 r3RotateVector( expected, r3Vec3_axisZ ) ) ) < 2e-4f );
	r3Vec3 w = r3Body_GetAngularVelocity( body );
	r3Vec3 l = r3RotateVector( actual, r3MulMV( mass.inertia, r3InvRotateVector( actual, w ) ) );
	ENSURE( r3Length( r3Sub( l, l0 ) ) < 2e-4f );
	ENSURE( fabsf( r3Dot( w, l ) - r3Dot( def.angularVelocity, l0 ) ) < 3e-4f );
	r3DestroyWorld( world );
	return 0;
}

static int BodyEnergyBreakdownTest( void )
{
	for ( int mode = 0; mode < 2; ++mode )
	{
		bool sr = mode == 1;
		r3WorldDef def = r3DefaultWorldDef();
		def.relativityMode = sr ? r3_relativitySpecial : r3_relativityOff;
		def.gravityModel = r3_gravityModelOff;
		def.speedOfLight = 100.0;
		def.enableSleep = false;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI );
		r3BodyId body = r3CreateBody( world, &bodyDef );
		r3MassData mass = { .mass = 2.0f, .inertia = { { 2, 0, 0 }, { 0, 4, 0 }, { 0, 0, 5 } } };
		r3Body_SetMassData( body, mass );
		r3Body_SetLinearVelocity( body, (r3Vec3){ 60, 0, 0 } );
		r3Body_SetAngularVelocity( body, (r3Vec3){ -3, 0, 0 } );
		r3Body_SetInternalEnergy( body, 5000.0 );

		r3BodyEnergyBreakdown energy = r3Body_GetEnergyBreakdown( body );
		ENSURE( energy.restFrameHeat == 5000.0 );
		ENSURE( energy.coldRestEnergy == ( sr ? 20000.0 : 0.0 ) );
		ENSURE_SMALL( energy.restFrameSpinEnergy - ( sr ? 22.5 : 18.0 ), 1e-5 );
		ENSURE_SMALL( energy.labTranslationalKineticEnergy - ( sr ? 6250.0 : 3600.0 ), 1e-9 );
		ENSURE_SMALL( energy.labMassShellEnergy - ( sr ? 31250.0 : 3600.0 ), 1e-9 );
		double expectedSpinInclusive = sr ? hypot( 18750.0, 25022.5 ) : 3618.0;
		ENSURE_SMALL( energy.labSpinInclusiveEnergy - expectedSpinInclusive, 1e-5 );
		ENSURE( energy.labMassShellEnergy == r3Body_GetTotalEnergy( body ) );
		ENSURE( energy.labTranslationalKineticEnergy == r3Body_GetKineticEnergy( body ) );

		bodyDef.type = r3_kinematicBody;
		r3BodyId prescribed = r3CreateBody( world, &bodyDef );
		r3Body_SetInternalEnergy( prescribed, 2.0 );
		energy = r3Body_GetEnergyBreakdown( prescribed );
		ENSURE( energy.restFrameHeat == 2.0 && energy.labSpinInclusiveEnergy == 0.0 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int EnergyAuditForceAndTorqueTest( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.gravityModel = r3_gravityModelOff;
	def.speedOfLight = 100.0;
	def.maximumLinearSpeed = 30.0f;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.linearDamping = 2.0f;
	bodyDef.angularDamping = 3.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3MassData mass = { .mass = 2.0f, .inertia = { { 4, 0, 0 }, { 0, 4, 0 }, { 0, 0, 4 } } };
	r3Body_SetMassData( body, mass );
	r3Body_SetInternalEnergy( body, 5000.0 );
	r3Body_SetLinearVelocity( body, (r3Vec3){ 20, 0, 0 } );
	r3Body_SetAngularVelocity( body, (r3Vec3){ 0, 0, 2 } );
	r3Body_ApplyForceToCenter( body, (r3Vec3){ 2400, 0, 0 }, true );
	r3Body_ApplyTorque( body, (r3Vec3){ 0, 0, 20 }, true );

	const float dt = 0.0625f;
	const double c = def.speedOfLight;
	const double restEnergy = 25000.0;
	const double inertia = 5.0;
	const double spin = 0.5 * inertia * 4.0;
	double p0 = ( restEnergy / c ) * 0.2 / sqrt( 1.0 - 0.2 * 0.2 );
	double p1 = p0 + 2400.0 * dt;
	double p2 = p1 / ( 1.0 + 2.0 * dt );
	double inverseGamma = sqrt( 1.0 - 0.3 * 0.3 );
	double p3 = ( restEnergy / c ) * 0.3 / inverseGamma;
	double spinAfterTorque = 2.0 + 20.0 * dt * inverseGamma / inertia;
	double spinAfterDamping = spinAfterTorque / ( 1.0 + 3.0 * dt * inverseGamma );
	double e0 = hypot( c * p0, restEnergy + spin );
	double e1 = hypot( c * p1, restEnergy + spin );
	double e2 = hypot( c * p2, restEnergy + spin );
	double e3 = hypot( c * p3, restEnergy + spin );
	double e4 = hypot( c * p3, restEnergy + 0.5 * inertia * spinAfterTorque * spinAfterTorque );
	double e5 = hypot( c * p3, restEnergy + 0.5 * inertia * spinAfterDamping * spinAfterDamping );

	r3World_Step( world, dt, 1 );
	r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
	ENSURE( audit.valid );
	ENSURE_SMALL( audit.before.energy - e0, 1e-8 );
	ENSURE_SMALL( audit.after.energy - e5, 5e-6 );
	ENSURE_SMALL( audit.after.momentum[0] - p3, 1e-9 );
	ENSURE_SMALL( audit.externalWork - ( e1 - e0 + e4 - e3 ), 5e-6 );
	ENSURE_SMALL( audit.dampingLoss - ( e1 - e2 + e4 - e5 ), 5e-6 );
	ENSURE_SMALL( audit.speedCapLoss - ( e2 - e3 ), 1e-8 );
	ENSURE_SMALL( audit.unresolvedEnergy, 5e-6 );
	ENSURE( audit.jointWork == 0.0 && audit.heatAdded == 0.0 );

	r3EnergyMomentumV1 sample = r3Body_GetEnergyMomentumV1( body );
	r3BodyEnergyBreakdown breakdown = r3Body_GetEnergyBreakdown( body );
	ENSURE( sample.energy == audit.after.energy && sample.momentum[0] == audit.after.momentum[0] );
	ENSURE( sample.energy == breakdown.labSpinInclusiveEnergy );
	r3World_Step( world, 0.0f, 1 );
	ENSURE( !r3World_GetEnergyAuditV1( world ).valid );
	r3World_SetEnergyAccounting( world, false );
	r3World_Step( world, dt, 1 );
	ENSURE( !r3World_GetEnergyAuditV1( world ).valid );
	r3DestroyWorld( world );
	return 0;
}

static int EnergyAuditPrecisionTest( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.gravityModel = r3_gravityModelOff;
	def.speedOfLight = 1e8;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId hot = r3CreateBody( world, &bodyDef );
	r3BodyId moving = r3CreateBody( world, &bodyDef );
	r3Body_SetMassData( hot, (r3MassData){ .mass = 1.0f } );
	r3Body_SetMassData( moving, (r3MassData){ .mass = 2.0f } );
	r3Body_SetInternalEnergy( hot, 1e20 );
	r3Body_ApplyForceToCenter( moving, (r3Vec3){ 32, 0, 0 }, true );
	r3World_Step( world, 0.125f, 1 );

	r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
	ENSURE( audit.valid && audit.before.energy == audit.after.energy );
	ENSURE_SMALL( audit.energyChange - 4.0, 1e-12 );
	ENSURE_SMALL( audit.externalWork - 4.0, 1e-12 );
	ENSURE_SMALL( audit.after.momentum[0] - 4.0, 1e-12 );
	ENSURE_SMALL( audit.unresolvedEnergy, 1e-12 );
	r3DestroyWorld( world );
	return 0;
}

static int EnergyAuditJointWorkTest( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.gravityModel = r3_gravityModelOff;
	def.speedOfLight = 100.0;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = -1.0;
	r3BodyId a = r3CreateBody( world, &bodyDef );
	bodyDef.position.x = 1.0;
	r3BodyId b = r3CreateBody( world, &bodyDef );
	r3Body_SetMassData( a, (r3MassData){ .mass = 1.0f } );
	r3Body_SetMassData( b, (r3MassData){ .mass = 1.0f } );
	r3Body_SetLinearVelocity( a, (r3Vec3){ -8, 0, 0 } );
	r3Body_SetLinearVelocity( b, (r3Vec3){ 8, 0, 0 } );
	r3DistanceJointDef joint = r3DefaultDistanceJointDef();
	joint.base.bodyIdA = a;
	joint.base.bodyIdB = b;
	joint.length = 2.0f;
	r3CreateDistanceJoint( world, &joint );

	r3World_Step( world, 1.0f / 32.0f, 4 );
	r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
	ENSURE( audit.valid && audit.jointWork < -1.0 );
	ENSURE( audit.externalWork == 0.0 && audit.heatAdded == 0.0 );
	ENSURE_SMALL( audit.energyChange - audit.jointWork, 1e-10 );
	ENSURE_SMALL( audit.after.momentum[0] - audit.before.momentum[0], 1e-10 );
	ENSURE_SMALL( audit.unresolvedEnergy, 1e-10 );
	r3DestroyWorld( world );
	return 0;
}

int RelativityTest( void )
{
	RUN_SUBTEST( FreeParticleMassShellTest );
	RUN_SUBTEST( BodyEnergyBreakdownTest );
	RUN_SUBTEST( EnergyAuditForceAndTorqueTest );
	RUN_SUBTEST( EnergyAuditPrecisionTest );
	RUN_SUBTEST( EnergyAuditJointWorkTest );
	RUN_SUBTEST( HyperbolicMotionTest );
	RUN_SUBTEST( ThomasPrecessionTest );
	RUN_SUBTEST( LockedRestSpinTest );
	RUN_SUBTEST( BoostedPointLoadTest );
	RUN_SUBTEST( BoostedSpinKinematicsTest );
	RUN_SUBTEST( TorqueFreeSymmetricTopTest );
	RUN_SUBTEST( ProperTimeDilationTest );
	RUN_SUBTEST( SpeedLimitEnforcementTest );
	RUN_SUBTEST( LorentzContractionTest );
	RUN_SUBTEST( ClassicalLimitTest );
	RUN_SUBTEST( HighGammaMomentumTest );
	RUN_SUBTEST( DefaultLightSpeedLimitTest );
	RUN_SUBTEST( DormantClockTest );
	RUN_SUBTEST( KinematicClockTest );
	RUN_SUBTEST( KinematicMomentumDampingTest );
	RUN_SUBTEST( BodyMassLifecycleTest );
	RUN_SUBTEST( RelativisticMotionLockTest );
	RUN_SUBTEST( ConstraintVelocitySyncTest );
	RUN_SUBTEST( RendezvousClockConvergenceTest );
	RUN_SUBTEST( RendezvousRadioDopplerTest );
	RUN_SUBTEST( RendezvousPulseResumeTest );
	RUN_SUBTEST( RendezvousClassicalModeTest );
	RUN_SUBTEST( ContractedSphereSupportTest );
	RUN_SUBTEST( ContractedSphereBoundsTest );
	RUN_SUBTEST( HighGammaContractedSphereTest );
	RUN_SUBTEST( SpherePairContactTest );
	RUN_SUBTEST( ObliqueSpherePairContactTest );
	RUN_SUBTEST( HighGammaSpherePairContactTest );
	RUN_SUBTEST( SweptSphereHeadOnTest );
	RUN_SUBTEST( SweptSphereContractionTest );
	RUN_SUBTEST( SweptSphereHighGammaTest );
	RUN_SUBTEST( SweptSphereGrazingTest );
	RUN_SUBTEST( SweptSphereObliqueTest );
	RUN_SUBTEST( SweptSpherePointTest );

	return 0;
}
