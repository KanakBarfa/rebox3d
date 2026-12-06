// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "geometric_mover.h"

#include "gfx/draw.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/math_functions.h"

#include <assert.h>
#include <float.h>

static bool MoverFilterCallback( r3ShapeId shapeId, void* context )
{
	GeometricMover* self = (GeometricMover*)context;
	for ( int i = 0; i < self->m_ignoreCount; ++i )
	{
		if ( R3_ID_EQUALS( shapeId, self->m_ignoreShapeIds[i] ) )
		{
			return false;
		}
	}

	return true;
}

static bool PlaneResultFcn( r3ShapeId shapeId, const r3PlaneResult* planeResults, int planeCount,
							void* context )
{
	if ( MoverFilterCallback( shapeId, context ) == false )
	{
		// ignore these planes but continue looking for more
		return true;
	}

	GeometricMover* self = static_cast<GeometricMover*>( context );
	float maxPush = FLT_MAX;
	bool clipVelocity = true;
	MoverShapeUserData* userData =
		static_cast<MoverShapeUserData*>( r3Shape_GetUserData( shapeId ) );
	if ( userData != nullptr )
	{
		maxPush = userData->maxPush;
		clipVelocity = userData->clipVelocity;
	}

	for ( int i = 0; i < planeCount && self->m_planeCount < GeometricMover::m_planeCapacity; ++i )
	{
		assert( r3IsValidPlane( planeResults[i].plane ) );
		self->m_planes[self->m_planeCount] = {
			.plane = planeResults[i].plane,
			.pushLimit = maxPush,
			.push = 0.0f,
			.clipVelocity = clipVelocity,
		};

		// The plane point is relative to the origin passed to the collide call
		self->m_planeExtras[self->m_planeCount] = {
			.point = r3OffsetPos( self->m_position, planeResults[i].point ),
			.shapeId = shapeId,
		};
		self->m_planeCount += 1;
	}

	return true;
}

GeometricMover::GeometricMover()
{
	GeometricMoverDef def;
	m_jumpSpeed = def.jumpSpeed;
	m_maxSpeed = def.maxSpeed;
	m_minSpeed = def.minSpeed;
	m_stopSpeed = def.stopSpeed;
	m_accelerate = def.accelerate;
	m_friction = def.friction;
	m_gravity = def.gravity;
	m_pogoRestLength = def.pogoRestLength;
	m_pogoHertz = def.pogoHertz;
	m_pogoDampingRatio = def.pogoDampingRatio;
	m_clipVelocity = true;
	m_ignoreShapeIds = nullptr;
	m_ignoreCount = 0;

	m_capsule = def.capsule;
	m_worldId = r3_nullWorldId;
	m_position = def.position;
	m_velocity = r3Vec3_zero;
	m_pogoVelocity = 0.0f;
	m_onGround = false;

	m_planeCount = 0;
	m_totalIterations = 0;

	m_pogoOrigin = r3Pos_zero;
	m_pogoTranslation = r3Vec3_zero;
	m_pogoPoint = r3Pos_zero;
	m_pogoHit = false;
}

void GeometricMover::Create( r3WorldId worldId, const GeometricMoverDef* def )
{
	m_capsule = def->capsule;
	m_jumpSpeed = def->jumpSpeed;
	m_maxSpeed = def->maxSpeed;
	m_minSpeed = def->minSpeed;
	m_stopSpeed = def->stopSpeed;
	m_accelerate = def->accelerate;
	m_friction = def->friction;
	m_gravity = def->gravity;
	m_pogoRestLength = def->pogoRestLength;
	m_pogoHertz = def->pogoHertz;
	m_pogoDampingRatio = def->pogoDampingRatio;

	m_worldId = worldId;
	m_position = def->position;
	m_velocity = r3Vec3_zero;
	m_pogoVelocity = 0.0f;
	m_onGround = false;
	m_planeCount = 0;
	m_totalIterations = 0;
	m_pogoHit = false;
}

bool GeometricMover::Jump()
{
	if ( m_onGround == false )
	{
		return false;
	}

	m_velocity.y = m_jumpSpeed;
	m_onGround = false;
	return true;
}

// Solve a normal constraint between the mover and each touched rigid body. This is the
// same velocity constraint the solver uses for a contact, except the mover is treated as
// having infinite mass, so all of the impulse lands on the body.
void GeometricMover::PushBodies()
{
	for ( int i = 0; i < m_planeCount; ++i )
	{
		r3BodyId bodyId = r3Shape_GetBody( m_planeExtras[i].shapeId );
		if ( r3Body_GetType( bodyId ) != r3_dynamicBody )
		{
			continue;
		}

		MoverShapeUserData* userData =
			static_cast<MoverShapeUserData*>( r3Shape_GetUserData( m_planeExtras[i].shapeId ) );
		if ( userData != nullptr && userData->canMoverPush == false )
		{
			continue;
		}

		// Plane normals point at the mover
		r3Pos point = m_planeExtras[i].point;
		r3Vec3 normal = r3Neg( m_planes[i].plane.normal );

		float invMassA = 0.0f;
		float invMassB = r3Body_GetInverseMass( bodyId );
		r3Matrix3 invIB = r3Body_GetWorldInverseRotationalInertia( bodyId );

		r3Pos centerB = r3Body_GetWorldCenter( bodyId );
		r3Vec3 rB = r3SubPos( point, centerB );

		r3Vec3 rnB = r3Cross( rB, normal );
		float kNormal = invMassA + invMassB + r3Dot( rnB, r3MulMV( invIB, rnB ) );
		float normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;

		r3Vec3 vB = r3Body_GetLinearVelocity( bodyId );
		r3Vec3 omegaB = r3Body_GetAngularVelocity( bodyId );
		r3Vec3 vrB = r3Add( vB, r3Cross( omegaB, rB ) );
		float vn = r3Dot( r3Sub( vrB, m_velocity ), normal );

		// Push only, a separating body is left alone
		float impulse = r3MaxFloat( -normalMass * vn, 0.0f );

		r3Vec3 P = r3MulSV( impulse, normal );
		m_velocity = r3MulSub( m_velocity, invMassA, P );

		r3Body_ApplyLinearImpulse( bodyId, P, point, true );
	}
}

// Movement follows the Quake ground and air model:
// https://github.com/id-Software/Quake/blob/master/QW/client/pmove.c#L390
void GeometricMover::Update( float timeStep, r3Vec3 forward, r3Vec3 right, r3Vec2 throttle,
							 float speedScale )
{
	// Friction
	float speed = r3Length( m_velocity );
	if ( speed < m_minSpeed )
	{
		m_velocity.x = 0.0f;
		m_velocity.z = 0.0f;
	}
	else
	{
		// Linear damping above stopSpeed and fixed reduction below stopSpeed
		float control = speed < m_stopSpeed ? m_stopSpeed : speed;

		// friction has units of 1/time
		float drop = control * m_friction * timeStep;
		float newSpeed = r3MaxFloat( 0.0f, speed - drop );
		float ratio = newSpeed / speed;
		m_velocity.x *= ratio;
		m_velocity.z *= ratio;
	}

	float maxSpeed = speedScale * m_maxSpeed;

	r3Vec3 desiredVelocity = maxSpeed * throttle.x * forward + maxSpeed * throttle.y * right;
	float desiredSpeed;
	r3Vec3 desiredDirection = r3GetLengthAndNormalize( &desiredSpeed, desiredVelocity );

	if ( desiredSpeed > maxSpeed )
	{
		desiredSpeed = maxSpeed;
	}

	if ( m_onGround )
	{
		m_velocity.y = 0.0f;
	}

	// Accelerate
	float currentSpeed = r3Dot( m_velocity, desiredDirection );
	float addSpeed = desiredSpeed - currentSpeed;
	if ( addSpeed > 0.0f )
	{
		float accelSpeed = m_accelerate * maxSpeed * timeStep;
		if ( accelSpeed > addSpeed )
		{
			accelSpeed = addSpeed;
		}

		m_velocity += accelSpeed * desiredDirection;
	}

	m_velocity.y -= m_gravity * timeStep;

	// The probe reaches past the rest length so the spring can be stretched
	float rayLength = m_pogoRestLength + m_capsule.radius;
	r3Pos rayOrigin = m_position + m_capsule.center1;
	r3Vec3 rayTranslation = -rayLength * r3Vec3_axisY;
	r3QueryFilter pogoFilter = { 1, ~2ull, 0, "pogo" };
	r3RayResult rayResult =
		r3World_CastRayClosest( m_worldId, rayOrigin, rayTranslation, pogoFilter );

	m_pogoOrigin = rayOrigin;
	m_pogoTranslation = rayTranslation;
	m_pogoPoint = rayResult.point;

	// After gravity was applied, disable pogo when still moving up.
	// Avoids getting pulled back to the ground when jumping.
	bool suppressPogo = m_velocity.y > 0.0f;

	if ( rayResult.hit == false || suppressPogo )
	{
		m_onGround = false;
		m_pogoVelocity = 0.0f;
	}
	else
	{
		m_onGround = true;
		float pogoCurrentLength = rayResult.fraction * rayLength;
		float offset = pogoCurrentLength - m_pogoRestLength;
		m_pogoVelocity =
			r3SpringDamper( m_pogoHertz, m_pogoDampingRatio, offset, m_pogoVelocity, timeStep );
	}

	m_pogoHit = m_onGround;

	r3Pos startPosition = m_position;
	r3Pos target = m_position + timeStep * m_velocity + timeStep * m_pogoVelocity * r3Vec3_axisY;

	// Want the mover to collide with allies
	r3QueryFilter moverFilter = {
		.categoryBits = 1, .maskBits = ~0ull, .id = 1, .name = "mover_collide" };

	// The cast should ignore allies
	r3QueryFilter castFilter = {
		.categoryBits = 1, .maskBits = ~2ull, .id = 1, .name = "mover_cast" };

	m_totalIterations = 0;
	float tolerance = 0.01f;

	for ( int iteration = 0; iteration < 5; ++iteration )
	{
		m_planeCount = 0;

		r3World_CollideMover( m_worldId, m_position, &m_capsule, moverFilter, PlaneResultFcn,
							  this );

		r3Vec3 targetDelta = target - m_position;
		r3PlaneSolverResult result = r3SolvePlanes( targetDelta, m_planes, m_planeCount );

		m_totalIterations += result.iterationCount;

		float fraction = r3World_CastMover( m_worldId, m_position, &m_capsule, result.delta,
											castFilter, MoverFilterCallback, this );

		r3Vec3 delta = fraction * result.delta;
		m_position = m_position + delta;

		if ( r3LengthSquared( delta ) < tolerance * tolerance )
		{
			break;
		}
	}

	PushBodies();

	if ( m_clipVelocity )
	{
		// Stop pushing into surfaces so speed can't accumulate against a wall
		m_velocity = r3ClipVector( m_velocity, m_planes, m_planeCount );
	}
	else if ( timeStep > 0.0f )
	{
		m_velocity = ( 1.0f / timeStep ) * ( m_position - startPosition );
	}
}

void GeometricMover::Draw() const
{
	if ( m_pogoHit )
	{
		DrawLine( m_pogoOrigin, m_pogoPoint, MakeColor( r3_colorGreen ) );
	}
	else
	{
		DrawLine( m_pogoOrigin, r3OffsetPos( m_pogoOrigin, m_pogoTranslation ),
				  MakeColor( r3_colorGray ) );
	}

	for ( int i = 0; i < m_planeCount; ++i )
	{
		r3Plane plane = m_planes[i].plane;
		r3Pos p1 = m_position + ( plane.offset - m_capsule.radius ) * plane.normal;
		r3Pos p2 = p1 + 0.1f * plane.normal;
		DrawPoint( p1, 5.0f, MakeColor( r3_colorYellow ) );
		DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
	}

	DrawSolidCapsule( { m_position, r3Quat_identity }, m_capsule, MakeColor( r3_colorBlue ) );
	DrawLine( m_position, m_position + m_velocity, MakeColor( r3_colorPurple ) );
}
