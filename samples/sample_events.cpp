// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "imgui.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <assert.h>

class SensorVisit : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new SensorVisit( context );
	}

	explicit SensorVisit( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 20.0f, { 0.0f, 5.0f, 0.0f } );
		}

		// Visitor
		r3BoxHull dynamicBox = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 12.5f, 0.0f };
		r3BodyId dynamicBody = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableSensorEvents = true;
		r3CreateHullShape( dynamicBody, &shapeDef, &dynamicBox.base );

		// Sensor
		r3BoxHull sensorBox = r3MakeBoxHull( 2.0f, 2.0f, 2.0f );

		bodyDef.type = r3_kinematicBody;
		bodyDef.position = { 0.0f, 2.0f, 0.0f };
		r3BodyId sensorBody = r3CreateBody( m_worldId, &bodyDef );
		shapeDef.isSensor = true;
		shapeDef.enableSensorEvents = true;
		m_sensorShapeId = r3CreateHullShape( sensorBody, &shapeDef, &sensorBox.base );
	}

	void Render() override
	{
		DrawGroundGrid( 10 );
		Sample::Render();
	}

	void Step() override
	{
		Sample::Step();

		r3SensorEvents events = r3World_GetSensorEvents( m_worldId );

		for ( int i = 0; i < events.beginCount; ++i )
		{
			r3SensorBeginTouchEvent* event = events.beginEvents + i;
			if ( R3_ID_EQUALS( event->sensorShapeId, m_sensorShapeId ) )
			{
				r3BodyId bodyId = r3Shape_GetBody( event->visitorShapeId );
				r3DestroyBody( bodyId );
				break;
			}
		}
	}

	r3ShapeId m_sensorShapeId;
};

static int sampleSensorVisit = RegisterSample( "Events", "Sensor Visit", SensorVisit::Create );

class HitEvent : public Sample
{
public:
	enum
	{
		e_maxEvents = 32,
	};

	static Sample* Create( SampleContext* context )
	{
		return new HitEvent( context );
	}

	explicit HitEvent( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 100.0f, { 0.0f, 5.0f, 0.0f } );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			constexpr int materialCount = 6;
			m_gridMesh = r3CreateGridMesh( 20, 20, 8.0f, materialCount, true );
			r3ShapeDef shapeDef = r3DefaultShapeDef();

			r3SurfaceMaterial materials[materialCount];
			for ( int i = 0; i < materialCount; ++i )
			{
				materials[i] = r3DefaultSurfaceMaterial();
				materials[i].userMaterialId = i + 1;
			}

			shapeDef.materials = materials;
			shapeDef.materialCount = materialCount;

			r3CreateMeshShape( groundId, &shapeDef, m_gridMesh, r3Vec3_one );
			// r3BoxHull groundBox = r3MakeTransformedBoxHull( 80.0f, 1.0f, 80.0f, { { 0.0f, -1.0f, 0.0f }, r3Quat_identity } );
			// r3CreateHullShape( groundId, &shapeDef, &groundBox.base );
		}

		r3WeldJointDef jointDef = r3DefaultWeldJointDef();
		jointDef.angularHertz = 10.0f;
		jointDef.angularDampingRatio = 2.0f;

		float r = 0.75f;
		float y = r;
		float l = 1.5f;
		float offset = 0.05f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableHitEvents = true;
		shapeDef.baseMaterial.rollingResistance = 0.2f;
		shapeDef.baseMaterial.userMaterialId = 42;
		shapeDef.updateBodyMass = false;

		r3Vec3 origin = { 0.0f, 0.0f, 0.0f };

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = r3OffsetPos( r3Pos_zero, origin );

		r3BodyId prevBodyId = {};
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
		int shapeCount = 22;
		float velocityScale = 0.5f;
		int shapesPerBody = 3;

		for ( int i = 0; i < shapeCount; ++i )
		{
			r3Capsule capsule = { { offset, y, 0.0f }, { 0.0f, y + l, -offset }, r };
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );

			if ( ( i + 1 ) % shapesPerBody == 0 || i == shapeCount - 1 )
			{
				r3Body_ApplyMassFromShapes( bodyId );

				r3Pos center = r3Body_GetWorldCenter( bodyId );
				r3Vec3 omega = { 0.0f, 0.0f, -1.0f * velocityScale };
				r3Vec3 v = r3Cross( omega, r3SubPos( center, r3OffsetPos( r3Pos_zero, origin ) ) );
				r3Body_SetAngularVelocity( bodyId, omega );
				r3Body_SetLinearVelocity( bodyId, v );

				if ( i < shapeCount - 1 )
				{
					prevBodyId = bodyId;

					if ( i < shapeCount - 1 )
					{
						bodyId = r3CreateBody( m_worldId, &bodyDef );

						if ( R3_IS_NON_NULL( prevBodyId ) )
						{
							jointDef.base.bodyIdA = prevBodyId;
							jointDef.base.bodyIdB = bodyId;
							jointDef.base.localFrameA.p = { 0.0f, y + l + r, 0.0f };
							jointDef.base.localFrameB.p = { 0.0f, y + l + r, 0.0f };

							r3CreateWeldJoint( m_worldId, &jointDef );
						}

						velocityScale *= 0.75f;
					}
				}
			}

			y += l + 2.0f * r;
			r = 0.95f * r;
			offset = -offset;
		}

		m_eventCount = 0;
	}

	~HitEvent() override
	{
		r3DestroyMesh( m_gridMesh );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.1f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 4.0f );

		for ( int i = 0; i < m_eventCount; ++i )
		{
			// void DrawLine(Scene * Scene, r3Vector3 Vertex1, r3Vector3 Vertex2, r3Color Color);
			// void DrawPoint(Scene * Scene, r3Vector3 Point, r3Color Color, float Size);

			r3Pos p1 = m_events[i].point;
			r3Pos p2 = r3OffsetPos( p1, -m_events[i].approachSpeed * m_events[i].normal );

			DrawPoint( p1, 10.0f, MakeColor( r3_colorYellow ) );
			DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
			DrawString3D( p1, MakeColor( r3_colorWhite ), "%.1f, %d", m_events[i].approachSpeed,
						  (int)m_events[i].userMaterialIdA );
		}

		DrawTextLine( "event count = %d", m_eventCount );
	}

	void Step() override
	{
		Sample::Step();

		r3ContactEvents events = r3World_GetContactEvents( m_worldId );
		for ( int i = 0; i < events.hitCount && m_eventCount < e_maxEvents; ++i )
		{
			m_events[m_eventCount] = events.hitEvents[i];
			m_eventCount += 1;
		}
	}

	static constexpr int m_maxEvents = 32;
	r3MeshData* m_gridMesh;
	r3ContactHitEvent m_events[m_maxEvents] = {};
	int m_eventCount;
};

static int sampleHitEvent = RegisterSample( "Events", "Hit", HitEvent::Create );

class MoveEvent : public Sample
{
public:
	explicit MoveEvent( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 40.0f, { 0.0f, 5.0f, 0.0f } );
		}

		AddGroundBox( 40.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3Pos pivot = { 0.0f, 1.0f, 0.0f };
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = pivot;
		bodyDef.name = "big box";
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		m_localPivot = r3Body_GetLocalPoint( m_bodyId, pivot );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableHitEvents = true;
		r3BoxHull dynamicBox = r3MakeTransformedBoxHull( 0.5f, 10.0f, 0.5f, { { 0.0f, 10.0f, 0.0f }, r3Quat_identity } );
		r3CreateHullShape( m_bodyId, &shapeDef, &dynamicBox.base );

		r3Pos center = r3Body_GetWorldCenter( m_bodyId );

		r3Vec3 r = r3SubPos( pivot, center );
		float rr = r3LengthSquared( r );
		if ( rr > 0.0f )
		{
			r3Vec3 v = { -10.0f, 0.0f, 0.0f };
			r3Vec3 omega = ( 1.0f / rr ) * r3Cross( v, r );
			r3Body_SetAngularVelocity( m_bodyId, omega );
			r3Body_SetLinearVelocity( m_bodyId, v );
		}
	}

	void Render() override
	{
		Sample::Render();

		r3Vec3 vp = r3Body_GetLocalPointVelocity( m_bodyId, m_localPivot );
		r3Vec3 v = r3Body_GetLinearVelocity( m_bodyId );
		r3Vec3 omega = r3Body_GetAngularVelocity( m_bodyId );

		DrawTextLine( "vp = [%.2f, %.2f, %.2f], v = [%.2f, %.2f, %.2f], w = [%.2f, %.2f, %.2f]", vp.x, vp.y, vp.z, v.x, v.y, v.z,
					  omega.x, omega.y, omega.z );
	}

	void Step() override
	{
		Sample::Step();

		r3BodyEvents moveEvents = r3World_GetBodyEvents( m_worldId );
		for ( int i = 0; i < moveEvents.moveCount; ++i )
		{
			r3BodyId body = moveEvents.moveEvents[i].bodyId;
			if ( moveEvents.moveEvents[i].fellAsleep )
			{
				DrawTextLine( "%s fell asleep", r3Body_GetName( body ) );
			}
			else
			{
				DrawTextLine( "%s moved", r3Body_GetName( body ) );
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new MoveEvent( context );
	}

	r3BodyId m_bodyId;
	r3Vec3 m_localPivot;
};

static int sampleMoveEvent = RegisterSample( "Events", "Move", MoveEvent::Create );

// This sample shows how to break joints when the internal reaction force becomes large. Instead of polling, this uses events.
class JointEvent : public Sample
{
public:
	enum
	{
		e_count = 6
	};

	explicit JointEvent( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 40.0f, { 0.0f, 5.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		r3BodyId groundId;
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			groundId = r3CreateBody( m_worldId, &bodyDef );
		}

		for ( int i = 0; i < e_count; ++i )
		{
			m_jointIds[i] = r3_nullJointId;
		}

		r3Vec3 position = { -12.5f, 10.0, 0.0f };
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.enableSleep = false;

		r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 0.5f );

		int index = 0;

		float forceThreshold = 3000.0f;
		float torqueThreshold = 10000.0f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;

		// distance joint
		{
			assert( index < e_count );

			bodyDef.position = r3OffsetPos( r3Pos_zero, position );
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			float length = 2.0f;
			r3Pos pivot1 = { position.x, position.y + 1.0f + length, 0.0f };
			r3Pos pivot2 = { position.x, position.y + 1.0f, 0.0f };
			r3DistanceJointDef jointDef = r3DefaultDistanceJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( jointDef.base.bodyIdA, pivot1 );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( jointDef.base.bodyIdB, pivot2 );
			jointDef.length = length;
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreateDistanceJoint( m_worldId, &jointDef );
		}

		position.x += 5.0f;
		++index;

		// motor joint
#if 0
		{
			assert( index < e_count );

			bodyDef.position = position;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3MotorJointDef jointDef = r3DefaultMotorJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = position;
			jointDef.maxForce = 1000.0f;
			jointDef.maxTorque = 20.0f;
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreateMotorJoint( m_worldId, &jointDef );
		}
#else
		m_jointIds[index] = {};
#endif

		position.x += 5.0f;
		++index;

		// prismatic joint
		{
			assert( index < e_count );

			bodyDef.position = r3OffsetPos( r3Pos_zero, position );
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3Pos pivot = { position.x - 1.0f, position.y, 0.0f };
			r3PrismaticJointDef jointDef = r3DefaultPrismaticJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( jointDef.base.bodyIdA, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( jointDef.base.bodyIdB, pivot );
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreatePrismaticJoint( m_worldId, &jointDef );
		}

		position.x += 5.0f;
		++index;

		// revolute joint
		{
			assert( index < e_count );

			bodyDef.position = r3OffsetPos( r3Pos_zero, position );
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3Pos pivot = { position.x - 1.0f, position.y, 0.0f };
			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( jointDef.base.bodyIdA, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( jointDef.base.bodyIdB, pivot );
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		position.x += 5.0f;
		++index;

		// weld joint
		{
			assert( index < e_count );

			bodyDef.position = r3OffsetPos( r3Pos_zero, position );
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3Pos pivot = { position.x - 1.0f, position.y, 0.0f };
			r3WeldJointDef jointDef = r3DefaultWeldJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( jointDef.base.bodyIdA, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( jointDef.base.bodyIdB, pivot );
			jointDef.angularHertz = 2.0f;
			jointDef.angularDampingRatio = 0.5f;
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreateWeldJoint( m_worldId, &jointDef );
		}

		position.x += 5.0f;
		++index;

		// wheel joint
#if 0
		{
			assert( index < e_count );

			bodyDef.position = position;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3Vec3 pivot = { position.x - 1.0f, position.y, 0.0f };
			r3WheelJointDef jointDef = r3DefaultWheelJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( jointDef.base.bodyIdA, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( jointDef.base.bodyIdB, pivot );
			jointDef.hertz = 1.0f;
			jointDef.dampingRatio = 0.7f;
			jointDef.lowerTranslation = -1.0f;
			jointDef.upperTranslation = 1.0f;
			jointDef.enableLimit = true;
			jointDef.enableMotor = true;
			jointDef.maxMotorTorque = 10.0f;
			jointDef.motorSpeed = 1.0f;
			jointDef.base.forceThreshold = forceThreshold;
			jointDef.base.torqueThreshold = torqueThreshold;
			jointDef.base.collideConnected = true;
			jointDef.base.userData = (void*)(intptr_t)index;
			m_jointIds[index] = r3CreateWheelJoint( m_worldId, &jointDef );
		}
#else
		m_jointIds[index] = {};
#endif

		position.x += 5.0f;
		++index;
	}

	void Step() override
	{
		Sample::Step();

		// Process joint events
		r3JointEvents events = r3World_GetJointEvents( m_worldId );
		for ( int i = 0; i < events.count; ++i )
		{
			// Destroy the joint if it is still valid
			const r3JointEvent* event = events.jointEvents + i;

			if ( r3Joint_IsValid( event->jointId ) )
			{
				int index = (int)(intptr_t)event->userData;
				assert( 0 <= index && index < e_count );
				r3DestroyJoint( event->jointId, true );
				m_jointIds[index] = r3_nullJointId;
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new JointEvent( context );
	}

	r3JointId m_jointIds[e_count];
};

static int sampleJointEvent = RegisterSample( "Events", "Joint", JointEvent::Create );

struct BodyUserData
{
	int index;
};

// This shows how to use contact events to transfer shapes from one body to another.
class ContactEvent : public Sample
{
public:
	enum
	{
		e_count = 200
	};

	explicit ContactEvent( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 35.0f, 60.0f, r3Pos_zero );
		}

		m_groundExtent = 80.0f;
		r3BodyId groundId = AddGroundBox( m_groundExtent );

		// The walls live on their own body so a contact can be told apart from the floor. The player
		// rides on the floor at all times, so treating every non-debris body as a wall would strip
		// each pickup the moment it dragged along the ground.
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "walls";
			m_wallsId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();

			float extent = m_groundExtent + 0.5f;
			float height = 5.0f;
			float thickness = 0.5f;

			r3BoxHull wall = r3MakeTransformedBoxHull( thickness, height, extent, { { extent, height, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( m_wallsId, &shapeDef, &wall.base );

			wall = r3MakeTransformedBoxHull( thickness, height, extent, { { -extent, height, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( m_wallsId, &shapeDef, &wall.base );

			wall = r3MakeTransformedBoxHull( extent, height, thickness, { { 0.0f, height, extent }, r3Quat_identity } );
			r3CreateHullShape( m_wallsId, &shapeDef, &wall.base );

			wall = r3MakeTransformedBoxHull( extent, height, thickness, { { 0.0f, height, -extent }, r3Quat_identity } );
			r3CreateHullShape( m_wallsId, &shapeDef, &wall.base );
		}

		// Player
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.name = "player";
			bodyDef.position = { 0.0f, 1.0f, 0.0f };
			bodyDef.angularDamping = 0.1f;
			bodyDef.enableSleep = false;
			m_playerId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();

			// Contact events fire when either shape enables them, so opting in the player alone
			// still reports every collision it has while debris hitting debris stays silent.
			shapeDef.enableContactEvents = true;

			// Friction is what turns the drive torque into motion
			shapeDef.baseMaterial.friction = 0.6f;
			shapeDef.baseMaterial.rollingResistance = 0.1f;
			shapeDef.baseMaterial.customColor = r3MakeDebugColor( r3_colorPlum, r3_debugMaterialMetallic );

			r3Sphere sphere = { r3Vec3_zero, 1.0f };
			m_coreShapeId = r3CreateSphereShape( m_playerId, &shapeDef, &sphere );

			m_torque = 30000.0f;

			r3MotorJointDef jointDef = r3DefaultMotorJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = m_playerId;
			jointDef.base.collideConnected = true;
			jointDef.maxVelocityTorque = m_torque;
			m_motorId = r3CreateMotorJoint( m_worldId, &jointDef );
		}

		for ( int i = 0; i < e_count; ++i )
		{
			m_debrisIds[i] = r3_nullBodyId;
			m_bodyUserData[i].index = i;
		}

		r3AABB bounds = r3Body_ComputeAABB( m_playerId );
		r3Vec3 extents = r3AABB_Extents( bounds );
		float mass = r3Body_GetMass( m_playerId );
		m_massExtent = ( mass / 3.0f ) * ( extents.x + extents.y + extents.z );
		m_wait = 0.5f;
	}

	void SpawnDebris()
	{
		int index = -1;
		for ( int i = 0; i < e_count; ++i )
		{
			if ( R3_IS_NULL( m_debrisIds[i] ) )
			{
				index = i;
				break;
			}
		}

		if ( index == -1 )
		{
			return;
		}

		float a = m_groundExtent - 2.0f;
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = RandomPos( { -a, 1.0f, -a }, { a, 6.0f, a } );
		bodyDef.rotation = RandomQuat();
		bodyDef.linearVelocity = RandomVec3Uniform( -2.0f, 2.0f );
		bodyDef.angularVelocity = RandomVec3Uniform( -1.0f, 1.0f );
		bodyDef.userData = m_bodyUserData + index;
		m_debrisIds[index] = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.restitution = 0.3f;

		if ( ( index + 1 ) % 3 == 0 )
		{
			r3Sphere sphere = { r3Vec3_zero, 0.5f };
			r3CreateSphereShape( m_debrisIds[index], &shapeDef, &sphere );
		}
		else if ( ( index + 1 ) % 2 == 0 )
		{
			r3Capsule capsule = { { 0.0f, -0.25f, 0.0f }, { 0.0f, 0.25f, 0.0f }, 0.25f };
			r3CreateCapsuleShape( m_debrisIds[index], &shapeDef, &capsule );
		}
		else
		{
			r3BoxHull box = r3MakeBoxHull( 0.4f, 0.6f, 0.5f );
			r3CreateHullShape( m_debrisIds[index], &shapeDef, &box.base );
		}
	}

	// Rebuild a debris shape in the player frame and destroy the body it came from
	void AttachDebris( int index )
	{
		r3BodyId debrisId = m_debrisIds[index];
		if ( R3_IS_NULL( debrisId ) )
		{
			return;
		}

		r3WorldTransform playerTransform = r3Body_GetTransform( m_playerId );
		r3WorldTransform debrisTransform = r3Body_GetTransform( debrisId );
		r3Transform relativeTransform = r3InvMulWorldTransforms( playerTransform, debrisTransform );

		r3ShapeId shapeId;
		if ( r3Body_GetShapes( debrisId, &shapeId, 1 ) == 0 )
		{
			return;
		}

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableContactEvents = true;
		shapeDef.baseMaterial.customColor = r3_colorGold;

		// Several shapes may land in one step, so take the mass update once at the end
		shapeDef.updateBodyMass = false;

		switch ( r3Shape_GetType( shapeId ) )
		{
			case r3_sphereShape:
			{
				r3Sphere sphere = r3Shape_GetSphere( shapeId );
				sphere.center = r3TransformPoint( relativeTransform, sphere.center );

				r3CreateSphereShape( m_playerId, &shapeDef, &sphere );
			}
			break;

			case r3_capsuleShape:
			{
				r3Capsule capsule = r3Shape_GetCapsule( shapeId );
				capsule.center1 = r3TransformPoint( relativeTransform, capsule.center1 );
				capsule.center2 = r3TransformPoint( relativeTransform, capsule.center2 );

				r3CreateCapsuleShape( m_playerId, &shapeDef, &capsule );
			}
			break;

			case r3_hullShape:
			{
				// The hull is cloned and baked, so the source body can go away right after
				const r3HullData* hull = r3Shape_GetHull( shapeId );
				r3CreateTransformedHullShape( m_playerId, &shapeDef, hull, relativeTransform, r3Vec3_one );
			}
			break;

			default:
				assert( false );
		}

		r3DestroyBody( debrisId );
		m_debrisIds[index] = r3_nullBodyId;
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );
		ImGui::SliderFloat( "torque", &m_torque, 0.0f, 60000.0f, "%.0f" );
		ImGui::PopItemWidth();

		return true;
	}

	void Step() override
	{
		// Drive relative to the camera so the controls hold up as the view orbits
		r3Vec2 throttle = { 0.0f, 0.0f };

		if ( IsKeyDown( KEY_W ) )
		{
			throttle.x += 1.0f;
		}

		if ( IsKeyDown( KEY_S ) )
		{
			throttle.x -= 1.0f;
		}

		if ( IsKeyDown( KEY_A ) )
		{
			throttle.y -= 1.0f;
		}

		if ( IsKeyDown( KEY_D ) )
		{
			throttle.y += 1.0f;
		}

		r3Vec3 forward = -m_camera->GetForward();
		forward.y = 0.0f;
		forward = r3Normalize( forward );

		r3Vec3 right = m_camera->GetRight();
		right.y = 0.0f;
		right = r3Normalize( right );

		r3Vec3 direction = throttle.x * forward + throttle.y * right;
		if ( r3LengthSquared( direction ) > 0.0f )
		{
			r3AABB bounds = r3Body_ComputeAABB( m_playerId );
			r3Vec3 extents = r3AABB_Extents( bounds );
			float mass = r3Body_GetMass( m_playerId );
			float massExtent = ( mass / 3.0f ) * ( extents.x + extents.y + extents.z );
			float scale = massExtent / m_massExtent;

			// Rolling without slipping spins about up cross velocity
			r3Vec3 axis = r3Cross( r3Vec3_axisY, r3Normalize( direction ) );
			float speed = 5.0f;
			r3MotorJoint_SetMaxVelocityTorque( m_motorId, scale * m_torque );
			r3MotorJoint_SetAngularVelocity( m_motorId, speed * axis );
		}
		else
		{
			r3MotorJoint_SetAngularVelocity( m_motorId, r3Vec3_zero );
			
		}

		Sample::Step();

		int debrisToAttach[e_count] = {};
		r3ShapeId shapesToDestroy[e_count] = {};
		int attachCount = 0;
		int destroyCount = 0;

		r3ContactEvents contactEvents = r3World_GetContactEvents( m_worldId );
		for ( int i = 0; i < contactEvents.beginCount; ++i )
		{
			r3ContactBeginTouchEvent event = contactEvents.beginEvents[i];

			r3ShapeId playerShapeId = event.shapeIdA;
			r3ShapeId otherShapeId = event.shapeIdB;
			if ( R3_ID_EQUALS( r3Shape_GetBody( playerShapeId ), m_playerId ) == false )
			{
				playerShapeId = event.shapeIdB;
				otherShapeId = event.shapeIdA;
			}

			// Only the player enables contact events, so one side is always the player
			assert( R3_ID_EQUALS( r3Shape_GetBody( playerShapeId ), m_playerId ) );

			r3BodyId otherBodyId = r3Shape_GetBody( otherShapeId );
			BodyUserData* userData = static_cast<BodyUserData*>( r3Body_GetUserData( otherBodyId ) );

			if ( userData != nullptr )
			{
				if ( attachCount < e_count )
				{
					debrisToAttach[attachCount] = userData->index;
					attachCount += 1;
				}
			}
			else if ( R3_ID_EQUALS( otherBodyId, m_wallsId ) && R3_ID_EQUALS( playerShapeId, m_coreShapeId ) == false )
			{
				// An accreted shape scraped a wall. The core is exempt or the player would dissolve.
				bool found = false;
				for ( int j = 0; j < destroyCount; ++j )
				{
					if ( R3_ID_EQUALS( playerShapeId, shapesToDestroy[j] ) )
					{
						found = true;
						break;
					}
				}

				// Avoid double deletion
				if ( found == false && destroyCount < e_count )
				{
					shapesToDestroy[destroyCount] = playerShapeId;
					destroyCount += 1;
				}
			}
		}

		for ( int i = 0; i < attachCount; ++i )
		{
			AttachDebris( debrisToAttach[i] );
		}

		for ( int i = 0; i < destroyCount; ++i )
		{
			bool updateMass = false;
			r3DestroyShape( shapesToDestroy[i], updateMass );
		}

		if ( attachCount > 0 || destroyCount > 0 )
		{
			r3Body_ApplyMassFromShapes( m_playerId );
		}

		if ( m_context->hertz > 0.0f && m_context->pause == false )
		{
			m_wait -= 1.0f / m_context->hertz;
			if ( m_wait < 0.0f )
			{
				SpawnDebris();
				m_wait += 0.5f;
			}
		}

		DrawTextLine( "move using WASD" );
		DrawTextLine( "player shape count = %d", r3Body_GetShapeCount( m_playerId ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ContactEvent( context );
	}

	static constexpr int m_capacity = 200;
	r3BodyId m_playerId;
	r3JointId m_motorId;
	r3BodyId m_wallsId;
	r3ShapeId m_coreShapeId;
	r3BodyId m_debrisIds[m_capacity];
	BodyUserData m_bodyUserData[m_capacity];
	float m_groundExtent;
	float m_massExtent;
	float m_torque;
	float m_wait;
};

static int sampleContactEvent = RegisterSample( "Events", "Contact", ContactEvent::Create );

class PersistentContact : public Sample
{
public:
	explicit PersistentContact( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 40.0f, { 0.0f, 5.0f, 0.0f } );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
			m_meshData = r3CreateGridMesh( 20, 20, 2.0f, 2, true );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateMeshShape( groundId, &shapeDef, m_meshData, r3Vec3_one );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -18.0f, 1.0f, 0.5f };
			bodyDef.linearVelocity = { 4.0f, 0.0f, 0.0f };

			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 20.0f;
			shapeDef.enableContactEvents = true;
			shapeDef.baseMaterial.rollingResistance = 0.01f;
			r3Sphere sphere = { r3Vec3_zero, 0.5f };
			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}

		m_contactId = r3_nullContactId;
	}

	~PersistentContact() override
	{
		r3DestroyMesh( m_meshData );
	}

	void Step() override
	{
		Sample::Step();

		r3ContactEvents events = r3World_GetContactEvents( m_worldId );
		for ( int i = 0; i < events.beginCount && i < 1; ++i )
		{
			m_contactId = events.beginEvents[i].contactId;
		}

		for ( int i = 0; i < events.endCount; ++i )
		{
			if ( R3_ID_EQUALS( m_contactId, events.endEvents[i].contactId ) )
			{
				m_contactId = r3_nullContactId;
				break;
			}
		}

		if ( R3_IS_NON_NULL( m_contactId ) && r3Contact_IsValid( m_contactId ) )
		{
			r3ContactData data = r3Contact_GetData( m_contactId );
			r3Pos centerOfMass = r3Body_GetWorldCenter( r3Shape_GetBody( data.shapeIdA ) );

			for ( int i = 0; i < data.manifoldCount; ++i )
			{
				const r3Manifold* manifold = data.manifolds + i;
				r3Vec3 normal = manifold->normal;
				for ( int j = 0; j < manifold->pointCount; ++j )
				{
					const r3ManifoldPoint* manifoldPoint = manifold->points + j;
					r3Pos p1 = r3OffsetPos( centerOfMass, manifoldPoint->anchorA );
					r3Pos p2 = r3OffsetPos( p1, manifoldPoint->totalNormalImpulse * normal );
					DrawLine( p1, p2, MakeColor( r3_colorCrimson ) );
					DrawPoint( p1, 6.0f, MakeColor( r3_colorCrimson ) );
					DrawString3D( p1, MakeColor( r3_colorGray ), "%.2f", manifoldPoint->totalNormalImpulse );
				}
			}
		}
		else
		{
			m_contactId = r3_nullContactId;
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new PersistentContact( context );
	}

	r3ContactId m_contactId;
	r3MeshData* m_meshData;
};

static int samplePersistentContact = RegisterSample( "Events", "Persistent Contact", PersistentContact::Create );

class SensorHits : public Sample
{
public:
	explicit SensorHits( SampleContext* context )
		: Sample( context )
		, m_transforms{}
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 40.0f, { 0.0f, 5.0f, 0.0f } );
		}

		AddGroundBox( 10.0f );

		r3BodyId groundId;
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "ground";

			groundId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();

			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 5.0f, { { 10.0f, 5.0f, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		m_gridMesh = r3CreateGridMesh( 2, 2, 5.0f, 0, true );

		// Static sensor
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "static sensor";
			bodyDef.position = { -4.0f, 6.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI );

			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.isSensor = true;
			shapeDef.enableSensorEvents = true;

			m_staticSensorId = r3CreateMeshShape( bodyId, &shapeDef, m_gridMesh, r3Vec3_one );
		}

		// Kinematic sensor
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "kinematic sensor";
			bodyDef.type = r3_kinematicBody;
			bodyDef.position = { 0.0f, 6.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI );
			bodyDef.linearVelocity = { 0.5f, 0.0f };

			m_kinematicBodyId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.isSensor = true;
			shapeDef.enableSensorEvents = true;

			m_kinematicSensorId = r3CreateMeshShape( m_kinematicBodyId, &shapeDef, m_gridMesh, r3Vec3_one );
		}

		// Dynamic sensor
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "dynamic sensor";
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 4.0f, 1.0f };

			m_dynamicBodyId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.isSensor = true;
			shapeDef.enableSensorEvents = true;

			r3Capsule capsule = { { 0.0f, 1.0f }, { 0.0f, 9.0f }, 0.1f };
			m_dynamicSensorId = r3CreateCapsuleShape( m_dynamicBodyId, &shapeDef, &capsule );

			r3Pos pivot = r3OffsetPos( bodyDef.position, r3Vec3{ 0.0f, 6.0f, 0.0f } );
			r3PrismaticJointDef jointDef = r3DefaultPrismaticJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = m_dynamicBodyId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( groundId, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( m_dynamicBodyId, pivot );
			jointDef.enableMotor = true;
			jointDef.maxMotorForce = 1000.0f;
			jointDef.motorSpeed = 0.5f;

			m_jointId = r3CreatePrismaticJoint( m_worldId, &jointDef );
		}

		m_beginCount = 0;
		m_endCount = 0;
		m_bodyId = {};
		m_shapeId = {};
		m_transformCount = 0;
		m_isBullet = true;

		Launch();
	}

	~SensorHits() override
	{
		r3DestroyMesh( m_gridMesh );
	}

	void Launch()
	{
		if ( R3_IS_NON_NULL( m_bodyId ) )
		{
			r3DestroyBody( m_bodyId );
		}

		m_transformCount = 0;
		m_beginCount = 0;
		m_endCount = 0;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { -26.7f, 6.0f };
		float speed = RandomFloatRange( 200.0f, 300.0f );
		bodyDef.linearVelocity = { speed, 0.0f };
		bodyDef.isBullet = m_isBullet;
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableSensorEvents = true;
		shapeDef.baseMaterial.friction = 0.8f;
		shapeDef.baseMaterial.rollingResistance = 0.01f;
		r3Sphere sphere = { { 0.0f, 0.0f }, 0.25f };
		m_shapeId = r3CreateSphereShape( m_bodyId, &shapeDef, &sphere );
	}

	bool DrawControls() override
	{
		ImGui::Checkbox( "Bullet", &m_isBullet );

		if ( ImGui::Button( "Launch" ) || IsKeyDown( KEY_B ) )
		{
			Launch();
		}

		return true;
	}

	void CollectTransforms( r3ShapeId sensorShapeId )
	{
		constexpr int capacity = 5;
		r3ShapeId visitorIds[capacity];
		int count = r3Shape_GetSensorData( sensorShapeId, visitorIds, capacity );

		for ( int i = 0; i < count && m_transformCount < m_transformCapacity; ++i )
		{
			r3BodyId sensorBodyId = r3Shape_GetBody( sensorShapeId );
			r3WorldTransform t = r3Body_GetTransform( sensorBodyId );
			t.p = r3Body_GetWorldCenter( sensorBodyId );
			m_transforms[m_transformCount] = t;
			m_transformCount += 1;
		}
	}

	void Step() override
	{
		r3Pos p = r3Body_GetPosition( m_kinematicBodyId );
		if ( p.x > 1.0f )
		{
			r3Body_SetLinearVelocity( m_kinematicBodyId, { -0.5f, 0.0f } );
		}
		else if ( p.x < -1.0f )
		{
			r3Body_SetLinearVelocity( m_kinematicBodyId, { 0.5f, 0.0f } );
		}

		float x = r3PrismaticJoint_GetTranslation( m_jointId );
		if ( x > 1.0f )
		{
			r3PrismaticJoint_SetMotorSpeed( m_jointId, -0.5f );
		}
		else if ( x < -1.0f )
		{
			r3PrismaticJoint_SetMotorSpeed( m_jointId, 0.5f );
		}

		Sample::Step();

		for ( int i = 0; i < m_transformCount; ++i )
		{
			DrawAxes( m_transforms[i], 0.1f );
		}

		r3SensorEvents sensorEvents = r3World_GetSensorEvents( m_worldId );
		m_beginCount += sensorEvents.beginCount;
		m_endCount += sensorEvents.endCount;

		for ( int i = 0; i < sensorEvents.beginCount; ++i )
		{
			const r3SensorBeginTouchEvent* event = sensorEvents.beginEvents + i;
			CollectTransforms( event->sensorShapeId );
		}

		DrawTextLine( "begin touch count = %d", m_beginCount );
		DrawTextLine( "end touch count = %d", m_endCount );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SensorHits( context );
	}

	r3MeshData* m_gridMesh;

	r3ShapeId m_staticSensorId;
	r3ShapeId m_kinematicSensorId;
	r3ShapeId m_dynamicSensorId;

	r3BodyId m_kinematicBodyId;
	r3BodyId m_dynamicBodyId;
	r3JointId m_jointId;

	r3BodyId m_bodyId;
	r3ShapeId m_shapeId;

	static constexpr int m_transformCapacity = 20;
	int m_transformCount;
	r3WorldTransform m_transforms[m_transformCapacity];

	bool m_isBullet;
	int m_beginCount;
	int m_endCount;
};

static int sampleSensorHits = RegisterSample( "Events", "Sensor Hits", SensorHits::Create );
