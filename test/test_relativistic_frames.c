// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativity.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"

#include <math.h>

static const double lightSpeed = 100.0;
static const double sampleTime = 0.125;

typedef struct FrameBody
{
	r3Vec3d position, velocity;
	float forceX;
	r3Vec3 spin;
	bool slab, compound;
} FrameBody;

typedef struct FrameError
{
	double position, momentum, properTime, rotation, heat, hitTime, hitPoint;
} FrameError;

typedef struct FrameScene
{
	const char* name;
	FrameBody bodies[4];
	int bodyCount;
	bool joint, friction;
	int hitCount;
	int boostAxis;
	FrameError bounds;
} FrameScene;

typedef struct FrameSample
{
	r3Vec4d event, momentum;
	double properTime, heat;
	r3Quat rotation;
} FrameSample;

typedef struct FrameHit
{
	int a, b;
	double labTime;
	r3Vec4d event;
} FrameHit;

typedef struct FrameResult
{
	FrameSample bodies[4];
	FrameHit hits[4];
	int hitCount;
} FrameResult;

// The length-valued fourth component is ct for events and E/c for momentum.
static r3Vec4d Boost( r3Vec4d value, int axis, double beta )
{
	double gamma = 1.0 / sqrt( 1.0 - beta * beta );
	double* coordinate = axis == 1 ? &value.y : &value.z;
	double along = *coordinate;
	*coordinate = gamma * ( along + beta * value.w );
	value.w = gamma * ( value.w + beta * along );
	return value;
}

static double InitialReferenceTime( const FrameBody* body, int axis, double beta )
{
	double position = axis == 1 ? body->position.y : body->position.z;
	double velocity = axis == 1 ? body->velocity.y : body->velocity.z;
	return -beta * position / ( lightSpeed + beta * velocity );
}

static r3BodyId CreateFrameBody( r3WorldId world, const FrameBody* input, int axis, double beta,
								 bool friction, r3ShapeId* shape )
{
	r3Vec3d p = input->position, v = input->velocity;
	// Solve t' = 0 along the incoming inertial worldline, then transform that event.
	double time = InitialReferenceTime( input, axis, beta );
	r3Vec4d start =
		Boost( (r3Vec4d){ p.x + v.x * time, p.y + v.y * time, p.z + v.z * time, lightSpeed * time },
			   axis, beta );
	r3Vec4d velocity = Boost( (r3Vec4d){ v.x, v.y, v.z, lightSpeed }, axis, beta );
	double scale = lightSpeed / velocity.w;

	r3BodyDef def = r3DefaultBodyDef();
	def.type = r3_dynamicBody;
	def.position = (r3Pos){ start.x, start.y, start.z };
	def.linearVelocity = (r3Vec3){ (float)( scale * velocity.x ), (float)( scale * velocity.y ),
								   (float)( scale * velocity.z ) };
	def.angularVelocity = input->spin;
	r3BodyId body = r3CreateBody( world, &def );
	r3ShapeDef material = r3DefaultShapeDef();
	material.density = 1.0f;
	material.baseMaterial.friction = friction ? 0.7f : 0.0f;
	material.baseMaterial.restitution = friction ? 0.0f : 1.0f;
	material.enableHitEvents = true;
	if ( input->slab )
	{
		r3BoxHull box = r3MakeBoxHull( 5.0f, 0.5f, 5.0f );
		*shape = r3CreateHullShape( body, &material, &box.base );
	}
	else
	{
		r3Sphere sphere = { .radius = 0.5f };
		if ( input->compound )
		{
			sphere.center.y = 0.75f;
			r3CreateSphereShape( body, &material, &sphere );
			sphere.center.y = -0.75f;
		}
		*shape = r3CreateSphereShape( body, &material, &sphere );
	}
	r3MassData mass = r3Body_GetMassData( body );
	mass.mass = 1.0f;
	mass.inertia = (r3Matrix3){ { 0.2f, 0, 0 }, { 0, 0.2f, 0 }, { 0, 0, 0.2f } };
	r3Body_SetMassData( body, mass );
	return body;
}

static FrameSample ReadFrameSample( r3BodyId body, double labTime, int axis, double beta )
{
	r3Pos x = r3Body_GetPosition( body );
	r3Vec3 p = r3Body_GetMomentum( body );
	return (FrameSample){
		.event = Boost( (r3Vec4d){ x.x, x.y, x.z, labTime * lightSpeed }, axis, -beta ),
		.momentum = Boost( (r3Vec4d){ p.x, p.y, p.z, r3Body_GetTotalEnergy( body ) / lightSpeed },
						   axis, -beta ),
		.properTime = r3Body_GetProperTime( body ),
		.heat = r3Body_GetInternalEnergy( body ),
		.rotation = r3Body_GetRotation( body ),
	};
}

static r3Vec4d Interpolate4( r3Vec4d a, r3Vec4d b, double alpha )
{
	return (r3Vec4d){ a.x + alpha * ( b.x - a.x ), a.y + alpha * ( b.y - a.y ),
					  a.z + alpha * ( b.z - a.z ), a.w + alpha * ( b.w - a.w ) };
}

static int ShapeIndex( const r3ShapeId* shapes, int count, r3ShapeId shape )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( R3_ID_EQUALS( shapes[i], shape ) )
		{
			return i;
		}
	}
	return -1;
}

static int RunFrame( const FrameScene* scene, int axis, double beta, float dt, FrameResult* result )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.speedOfLight = lightSpeed;
	def.gravityModel = r3_gravityModelOff;
	def.enableSleep = false;
	def.enableContinuous = !scene->friction;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyId bodies[4];
	r3ShapeId shapes[4];
	FrameSample previous[4];
	bool sampled[4] = { false };
	double clockOffset[4];
	int remaining = scene->bodyCount;
	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		bodies[i] =
			CreateFrameBody( world, scene->bodies + i, axis, beta, scene->friction, shapes + i );
		const FrameBody* input = scene->bodies + i;
		double speed = hypot( hypot( input->velocity.x, input->velocity.y ), input->velocity.z );
		clockOffset[i] = InitialReferenceTime( input, axis, beta ) *
						 sqrt( 1.0 - ( speed / lightSpeed ) * ( speed / lightSpeed ) );
		previous[i] = ReadFrameSample( bodies[i], 0.0, axis, beta );
		previous[i].properTime += clockOffset[i];
	}
	if ( scene->joint )
	{
		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = bodies[0];
		joint.base.bodyIdB = bodies[1];
		joint.length = 2.0f;
		r3CreateDistanceJoint( world, &joint );
	}

	for ( int step = 0; step < (int)( 0.5 / dt ) && remaining > 0; ++step )
	{
		for ( int i = 0; i < scene->bodyCount; ++i )
		{
			float force = scene->bodies[i].forceX;
			if ( force != 0.0f )
			{
				// Transform dP/dt by boosting the four-momentum differential and
				// converting it to a derivative with respect to lab coordinate time.
				r3Vec3 v = r3Body_GetLinearVelocity( bodies[i] );
				double gamma = 1.0 / sqrt( 1.0 - beta * beta );
				double along = axis == 1 ? v.y : v.z;
				float parallel = (float)( gamma * beta * force * v.x / lightSpeed );
				r3Vec3 labForce = { (float)( force * gamma * ( 1.0 - beta * along / lightSpeed ) ),
									axis == 1 ? parallel : 0.0f, axis == 2 ? parallel : 0.0f };
				r3Body_ApplyForceToCenter( bodies[i], labForce, true );
			}
		}
		r3World_Step( world, dt, 2 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( report.entries[i].classicalCount == 0 && report.entries[i].skippedCount == 0 );
		}

		r3ContactEvents events = r3World_GetContactEvents( world );
		for ( int i = 0; i < events.hitCount; ++i )
		{
			const r3ContactHitEvent* hit = events.hitEvents + i;
			if ( !hit->hasImpactTime )
			{
				ENSURE( scene->friction );
				continue;
			}
			ENSURE( 0.0 <= hit->impactTime && hit->impactTime <= dt );
			ENSURE( result->hitCount < ARRAY_COUNT( result->hits ) );
			double labTime = step * (double)dt + hit->impactTime;
			int a = ShapeIndex( shapes, scene->bodyCount, hit->shapeIdA );
			int b = ShapeIndex( shapes, scene->bodyCount, hit->shapeIdB );
			ENSURE( a >= 0 && b > a );
			r3Pos p = hit->point;
			result->hits[result->hitCount++] = (FrameHit){
				a,
				b,
				labTime,
				Boost( (r3Vec4d){ p.x, p.y, p.z, labTime * lightSpeed }, axis, -beta ),
			};
		}

		for ( int i = 0; i < scene->bodyCount; ++i )
		{
			if ( sampled[i] )
			{
				continue;
			}
			FrameSample b = ReadFrameSample( bodies[i], ( step + 1 ) * (double)dt, axis, beta );
			b.properTime += clockOffset[i];
			if ( b.event.w >= lightSpeed * sampleTime )
			{
				// Match center worldline events at a common reference time. These samples
				// bracket a late observation, after any discontinuous swept impulses.
				FrameSample a = previous[i];
				double fraction =
					( lightSpeed * sampleTime - a.event.w ) / ( b.event.w - a.event.w );
				ENSURE( 0.0 <= fraction && fraction <= 1.0 );
				result->bodies[i] = (FrameSample){
					.event = Interpolate4( a.event, b.event, fraction ),
					.momentum = Interpolate4( a.momentum, b.momentum, fraction ),
					.properTime = a.properTime + fraction * ( b.properTime - a.properTime ),
					.heat = a.heat + fraction * ( b.heat - a.heat ),
					.rotation = r3NLerp( a.rotation, b.rotation, (float)fraction ),
				};
				sampled[i] = true;
				remaining -= 1;
			}
			previous[i] = b;
		}
	}

	r3DestroyWorld( world );
	ENSURE( remaining == 0 && result->hitCount == scene->hitCount );
	return 0;
}

static double SpatialDifference( r3Vec4d a, r3Vec4d b )
{
	return hypot( hypot( a.x - b.x, a.y - b.y ), a.z - b.z );
}

static int CompareFrames( const FrameScene* scene, const FrameResult* reference,
						  const FrameResult* moving, FrameError* error )
{
	for ( int i = 0; i < scene->bodyCount; ++i )
	{
		FrameSample a = reference->bodies[i], b = moving->bodies[i];
		error->position = fmax( error->position, SpatialDifference( a.event, b.event ) );
		error->momentum = fmax( error->momentum, hypot( SpatialDifference( a.momentum, b.momentum ),
														a.momentum.w - b.momentum.w ) );
		error->properTime = fmax( error->properTime, fabs( a.properTime - b.properTime ) );
		error->heat = fmax( error->heat, fabs( a.heat - b.heat ) );
		// The free spinner is at rest in the reference frame, so its canonical
		// rest axes coincide with the axes of the single boost used in this fixture.
		if ( r3LengthSquared( scene->bodies[i].spin ) > 0 )
		{
			r3Quat q = r3MulQuat( b.rotation, r3Conjugate( a.rotation ) );
			error->rotation = fmax( error->rotation, 2.0 * atan2( r3Length( q.v ), fabs( q.s ) ) );
		}
	}
	for ( int i = 0; i < reference->hitCount; ++i )
	{
		FrameHit hit = reference->hits[i];
		int matches = 0;
		for ( int j = 0; j < moving->hitCount; ++j )
		{
			FrameHit other = moving->hits[j];
			if ( hit.a == other.a && hit.b == other.b )
			{
				error->hitTime =
					fmax( error->hitTime, fabs( hit.event.w - other.event.w ) / lightSpeed );
				error->hitPoint =
					fmax( error->hitPoint, SpatialDifference( hit.event, other.event ) );
				matches += 1;
			}
		}
		ENSURE( matches == 1 );
	}
	return 0;
}

static void PrintFrameError( const char* name, const char* comparison, float dt, FrameError error )
{
	printf( "    %s %s dt=%.7g dx=%.6g dP=%.6g dtau=%.6g dq=%.6g dQ=%.6g dhit_t=%.6g dhit_x=%.6g\n",
			name, comparison, dt, error.position, error.momentum, error.properTime, error.rotation,
			error.heat, error.hitTime, error.hitPoint );
}

static int CheckFrameError( FrameError error, FrameError bounds )
{
	ENSURE( error.position <= bounds.position );
	ENSURE( error.momentum <= bounds.momentum );
	ENSURE( error.properTime <= bounds.properTime );
	ENSURE( error.rotation <= bounds.rotation );
	ENSURE( error.heat <= bounds.heat );
	ENSURE( error.hitTime <= bounds.hitTime );
	ENSURE( error.hitPoint <= bounds.hitPoint );
	return 0;
}

static int CrossFrameFixtures( void )
{
	const FrameScene scenes[] = {
		{ .name = "oblique impact, out-of-plane boost",
		  .bodyCount = 2,
		  .hitCount = 1,
		  .boostAxis = 2,
		  .bounds = { .position = 0.7,
					  .momentum = 12,
					  .properTime = 1e-6,
					  .hitTime = 7e-4,
					  .hitPoint = 0.25 },
		  .bodies = { { .position = { -3, -0.25, 0 }, .velocity = { 70, 0, 0 } },
					  { .position = { 3, 0.25, 0 }, .velocity = { -70, 0, 0 } } } },
		{ .name = "oblique impact, in-plane transverse boost",
		  .bodyCount = 2,
		  .hitCount = 1,
		  .boostAxis = 1,
		  .bounds =
			  { .position = 2, .momentum = 40, .properTime = 0.01, .hitTime = 0.01, .hitPoint = 1 },
		  .bodies = { { .position = { -3, -0.25, 0 }, .velocity = { 70, 0, 0 } },
					  { .position = { 3, 0.25, 0 }, .velocity = { -70, 0, 0 } } } },
		{ .name = "accelerating compound",
		  .bodyCount = 1,
		  .boostAxis = 2,
		  .bounds = { .position = 0.008, .momentum = 0.10, .properTime = 1.3e-5 },
		  .bodies = { { .forceX = 400.0f, .compound = true } } },
		{ .name = "free spin",
		  .bodyCount = 1,
		  .boostAxis = 2,
		  .bounds = { .position = 1e-5, .momentum = 1e-5, .properTime = 1e-7, .rotation = 2e-6 },
		  .bodies = { { .spin = { 4, 0, 0 } } } },
		{ .name = "simultaneous three-body impact",
		  .bodyCount = 3,
		  .hitCount = 2,
		  .boostAxis = 2,
		  .bounds = { .position = 1.6,
					  .momentum = 22,
					  .properTime = 1.6e-3,
					  .hitTime = 2.2e-4,
					  .hitPoint = 0.07 },
		  .bodies = { { .position = { -3, 0, 0 }, .velocity = { 40, 0, 0 } },
					  { .position = { 0 } },
					  { .position = { 3, 0, 0 }, .velocity = { -40, 0, 0 } } } },
		{ .name = "moving friction pair",
		  .bodyCount = 2,
		  .friction = true,
		  .boostAxis = 2,
		  .bounds = { .position = 0.036, .momentum = 0.30, .properTime = 8e-6, .heat = 0.85 },
		  .bodies = { { .position = { 0, -0.5, 0 }, .velocity = { 24, 6, 0 }, .slab = true },
					  { .position = { 0, 0.5, 0 }, .velocity = { -24, -6, 0 } } } },
		{ .name = "accelerating distance joint",
		  .bodyCount = 2,
		  .joint = true,
		  .boostAxis = 2,
		  .bounds = { .position = 0.08, .momentum = 1.8, .properTime = 2.6e-5 },
		  .bodies = { { .position = { -1, 0, 0 }, .forceX = -400.0f },
					  { .position = { 1, 0, 0 } } } },
	};
	for ( int i = 0; i < ARRAY_COUNT( scenes ); ++i )
	{
		const FrameScene* scene = scenes + i;
		FrameError errors[3] = { 0 };
		FrameResult previousReference = { 0 }, previousMoving = { 0 };
		for ( int level = 0; level < ARRAY_COUNT( errors ); ++level )
		{
			float dt = 1.0f / (float)( 128 << level );
			FrameResult reference = { 0 }, moving = { 0 };
			ENSURE( RunFrame( scene, scene->boostAxis, 0.0, dt, &reference ) == 0 );
			ENSURE( RunFrame( scene, scene->boostAxis, 0.6, dt, &moving ) == 0 );
			ENSURE( CompareFrames( scene, &reference, &moving, errors + level ) == 0 );
			PrintFrameError( scene->name, "between frames", dt, errors[level] );
			if ( level > 0 )
			{
				FrameError refinement = { 0 };
				ENSURE( CompareFrames( scene, &previousReference, &reference, &refinement ) == 0 );
				ENSURE( CompareFrames( scene, &previousMoving, &moving, &refinement ) == 0 );
				PrintFrameError( scene->name, "within frames", dt, refinement );
			}
			previousReference = reference;
			previousMoving = moving;
			if ( scene->bodies[0].compound )
			{
				double force = scene->bodies[0].forceX;
				double p = force * sampleTime;
				double exactX = lightSpeed / force * ( hypot( lightSpeed, p ) - lightSpeed );
				double exactClock = lightSpeed / force * asinh( p / lightSpeed );
				ENSURE_SMALL( reference.bodies[0].event.x - exactX, 15.0 * dt );
				ENSURE_SMALL( reference.bodies[0].momentum.x - p, 1e-5 );
				ENSURE_SMALL( reference.bodies[0].properTime - exactClock, 0.04 * dt );
				if ( level > 0 )
				{
					ENSURE( errors[level].position < 0.6 * errors[level - 1].position );
					ENSURE( errors[level].momentum < 0.6 * errors[level - 1].momentum );
				}
			}
			if ( scene->hitCount == 1 )
			{
				// The reference spheres have opposite velocities, identical contraction,
				// and an impact parameter of 0.5. Their impact point is the midpoint.
				double width = sqrt( 1.0 - 0.7 * 0.7 ) * sqrt( 1.0 - 0.5 * 0.5 );
				double expectedHitTime = ( 6.0 - width ) / 140.0;
				ENSURE_SMALL( reference.hits[0].labTime - expectedHitTime, 1e-8 );
				ENSURE( SpatialDifference( reference.hits[0].event, (r3Vec4d){ 0 } ) < 1e-5 );
			}
			if ( scene->friction )
			{
				ENSURE( reference.bodies[0].heat > 1.0 && moving.bodies[0].heat > 1.0 );
			}
			if ( scene->bodies[0].spin.x != 0.0f )
			{
				ENSURE_SMALL( 2.0 * atan2( reference.bodies[0].rotation.v.x,
										   reference.bodies[0].rotation.s ) -
								  4.0 * sampleTime,
							  1e-5 );
			}
		}
		ENSURE( CheckFrameError( errors[2], scene->bounds ) == 0 );
	}
	return 0;
}

static int SeparatedHitOrder( void )
{
	const FrameScene scene = {
		.name = "spacelike-separated simultaneous impacts",
		.bodyCount = 4,
		.hitCount = 2,
		.bodies = { { .position = { -3, 0, -2 }, .velocity = { 40, 0, 0 } },
					{ .position = { 3, 0, -2 }, .velocity = { -40, 0, 0 } },
					{ .position = { -3, 0, 2 }, .velocity = { 40, 0, 0 } },
					{ .position = { 3, 0, 2 }, .velocity = { -40, 0, 0 } } },
	};
	for ( int level = 0; level < 3; ++level )
	{
		float dt = 1.0f / (float)( 128 << level );
		FrameResult reference = { 0 }, forward = { 0 }, backward = { 0 };
		ENSURE( RunFrame( &scene, 2, 0.0, dt, &reference ) == 0 );
		ENSURE( RunFrame( &scene, 2, 0.6, dt, &forward ) == 0 );
		ENSURE( RunFrame( &scene, 2, -0.6, dt, &backward ) == 0 );
		ENSURE_SMALL( reference.hits[0].labTime - reference.hits[1].labTime, 1e-7 );
		double expectedHitTime = ( 6.0 - sqrt( 1.0 - 0.4 * 0.4 ) ) / 80.0;
		ENSURE_SMALL( reference.hits[0].labTime - expectedHitTime, 1e-8 );
		ENSURE( forward.hits[0].a == 0 && backward.hits[0].a == 2 );
		ENSURE_SMALL( forward.hits[1].labTime - forward.hits[0].labTime - 0.03, 1e-6 );
		ENSURE_SMALL( backward.hits[1].labTime - backward.hits[0].labTime - 0.03, 1e-6 );
		FrameError error = { 0 };
		ENSURE( CompareFrames( &scene, &reference, &forward, &error ) == 0 );
		ENSURE( CompareFrames( &scene, &reference, &backward, &error ) == 0 );
		PrintFrameError( scene.name, "between frames", dt, error );
		FrameError bounds = { .position = 0.035,
							  .momentum = 1e-5,
							  .properTime = 1e-7,
							  .hitTime = 4.2e-4,
							  .hitPoint = 0.14 };
		ENSURE( CheckFrameError( error, bounds ) == 0 );
	}
	return 0;
}

int RelativisticFramesTest( void )
{
	RUN_SUBTEST( CrossFrameFixtures );
	RUN_SUBTEST( SeparatedHitOrder );
	return 0;
}
