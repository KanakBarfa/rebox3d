// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "dynamic_mover.h"
#include "geometric_mover.h"
#include "gfx/debug_adapter.h"
#include "gfx/debug_shapes.h"
#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "mesh_loader.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

#include <imgui.h>

#include <math.h>

class CapsulePlane : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new CapsulePlane( context );
	}

	explicit CapsulePlane( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		m_transform = { { 0.0f, 1.0f, 0.4f }, r3Quat_identity };
		m_capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.25f };

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 1.0f, 1.0f };
		r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3CreateHullShape( body, &shapeDef, &box.base );

		m_baseTranslation = r3Pos_zero;
		m_baseX = 0;
		m_baseY = 0;
		m_origin = r3Pos_zero;
		m_tracking = false;
		m_planeCount = 0;
	}

	void Solve()
	{
		r3PlaneSolverResult result = r3SolvePlanes( r3Vec3_zero, m_planes, m_planeCount );
		m_transform.p = m_transform.p + result.delta;
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 2.0f * r3Vec3_axisX ),
				  MakeColor( r3_colorRed ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 2.0f * r3Vec3_axisY ),
				  MakeColor( r3_colorGreen ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 2.0f * r3Vec3_axisZ ),
				  MakeColor( r3_colorBlue ) );
	}

	bool DrawControls() override
	{
		if ( ImGui::Button( "Solve" ) )
		{
			Solve();
		}

		return true;
	}

	static bool PlaneResultFcn( r3ShapeId shape, const r3PlaneResult* results, int planeCount,
								void* context )
	{
		CapsulePlane* self = static_cast<CapsulePlane*>( context );
		for ( int i = 0; i < planeCount && self->m_planeCount < 3; ++i )
		{
			self->m_planes[self->m_planeCount] = { results[i].plane, FLT_MAX, 0.0f, true };
			self->m_planeCount += 1;
		}
		return true;
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && ( modifiers & MOD_ALT ) == 0 )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin + 10.0f * r3Normalize( pickRay.translation );
			m_baseTranslation = m_transform.p;
			m_tracking = true;
		}
	}

	void MouseUp( r3Vec2 p, int button ) override
	{
		m_tracking = false;
	}

	void MouseMove( r3Vec2 p ) override
	{
		if ( m_tracking )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			r3Pos origin = pickRay.origin + 10.0f * r3Normalize( pickRay.translation );
			m_transform.p = m_baseTranslation + r3SubPos( origin, m_origin );
		}
	}

	void Step() override
	{
		m_planeCount = 0;

		DrawSolidCapsule( m_transform, m_capsule, MakeColor( r3_colorGreen ) );
		r3QueryFilter filter = r3DefaultQueryFilter();

		r3Capsule capsule = { m_capsule.center1, m_capsule.center2, m_capsule.radius };
		r3World_CollideMover( m_worldId, m_transform.p, &capsule, filter, PlaneResultFcn, this );

		for ( int i = 0; i < m_planeCount; ++i )
		{
			r3Plane plane = m_planes[i].plane;
			r3Pos p1 = m_transform.p + ( plane.offset - m_capsule.radius ) * plane.normal;
			r3Pos p2 = p1 + 0.1f * plane.normal;
			DrawPoint( p1, 5.0f, MakeColor( r3_colorYellow ) );
			DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
		}
	}

	static constexpr int m_planeCapacity = 3;

	r3WorldTransform m_transform;
	r3Capsule m_capsule;
	r3CollisionPlane m_planes[m_planeCapacity] = {};
	int m_planeCount;

	r3Pos m_baseTranslation;
	r3Pos m_origin;
	int m_baseX;
	int m_baseY;
	bool m_tracking;
};

static int sampleCapsulePlane = RegisterSample( "Character", "CapsulePlane", CapsulePlane::Create );

// Exercises the deep-overlap path of r3World_CollideMover against each primitive
// shape type: drag the mover capsule (yellow) into the static sphere, capsule,
// and box hull and watch the returned planes (lime arrows) and the solved
// push-out position (cyan). The HUD reports the count of planes and the count
// of degenerate (zero) normals; the latter must stay at 0 even when the mover
// is buried inside a shape.
class MoverOverlap : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new MoverOverlap( context );
	}

	explicit MoverOverlap( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 25.0f, 10.0f, { 0.0f, 1.0f, 0.0f } );
		}

		m_capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.35f };
		m_transform = { { 0.0f, 3.5f, 0.0f }, r3Quat_identity };

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		// Static sphere
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -3.0f, 1.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3Sphere sphere = { r3Vec3_zero, 0.6f };
			r3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Static capsule
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3Capsule capsule = { { 0.0f, 0.0f, -0.7f }, { 0.0f, 0.0f, 0.7f }, 0.4f };
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		// Static box hull
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 3.0f, 1.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3BoxHull box = r3MakeBoxHull( 0.6f, 0.6f, 0.6f );
			r3CreateHullShape( body, &shapeDef, &box.base );
		}

		m_baseTranslation = r3Pos_zero;
		m_origin = r3Pos_zero;
		m_tracking = false;
		m_planeCount = 0;
		m_zeroNormalCount = 0;
	}

	void Render() override
	{
		Sample::Render();
		DrawGroundGrid( 12 );
	}

	static bool PlaneResultFcn( r3ShapeId /*shape*/, const r3PlaneResult* results, int planeCount,
								void* context )
	{
		MoverOverlap* self = static_cast<MoverOverlap*>( context );
		for ( int i = 0; i < planeCount && self->m_planeCount < m_planeCapacity; ++i )
		{
			self->m_results[self->m_planeCount] = results[i];
			self->m_planeCount += 1;
		}
		return true;
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && ( modifiers & MOD_ALT ) == 0 )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin + 10.0f * r3Normalize( pickRay.translation );
			m_baseTranslation = m_transform.p;
			m_tracking = true;
		}
	}

	void MouseUp( r3Vec2 /*p*/, int /*button*/ ) override
	{
		m_tracking = false;
	}

	void MouseMove( r3Vec2 p ) override
	{
		if ( m_tracking )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			r3Pos origin = pickRay.origin + 10.0f * r3Normalize( pickRay.translation );
			m_transform.p = m_baseTranslation + r3SubPos( origin, m_origin );
		}
	}

	void Step() override
	{
		// Query overlapping shapes. The mover capsule is relative to the body origin.
		r3Capsule mover = { m_capsule.center1, m_capsule.center2, m_capsule.radius };

		m_planeCount = 0;
		m_zeroNormalCount = 0;
		r3QueryFilter filter = r3DefaultQueryFilter();
		r3World_CollideMover( m_worldId, m_transform.p, &mover, filter, PlaneResultFcn, this );

		// Mover at the queried position.
		DrawSolidCapsule( m_transform, m_capsule, MakeColor( r3_colorYellow ) );

		// One arrow per returned plane, drawn from the contact point along the
		// normal. A degenerate (zero) normal is drawn red to surface the bug.
		r3CollisionPlane solverPlanes[m_planeCapacity];
		for ( int i = 0; i < m_planeCount; ++i )
		{
			r3PlaneResult r = m_results[i];
			bool valid = r3IsNormalized( r.plane.normal );
			r3HexColor color = valid ? r3_colorLimeGreen : r3_colorRed;
			r3Pos rp = r3OffsetPos( m_transform.p, r.point );
			DrawPoint( rp, 6.0f, MakeColor( color ) );
			DrawArrow( rp, r3OffsetPos( rp, 0.5f * r.plane.normal ), MakeColor( color ) );
			if ( valid == false )
			{
				m_zeroNormalCount += 1;
			}
			solverPlanes[i] = { r.plane, FLT_MAX, 0.0f, true };
		}

		// Solve the planes and show the pushed-out capsule pose.
		r3PlaneSolverResult solved = r3SolvePlanes( r3Vec3_zero, solverPlanes, m_planeCount );
		r3WorldTransform pushed = { m_transform.p + solved.delta, m_transform.q };
		DrawSolidCapsule( pushed, m_capsule, MakeColor( r3_colorCyan ) );

		DrawTextLine( "drag the capsule with the left mouse to push it into the shapes" );
		DrawTextLine( "yellow = queried pose, cyan = solved push-out, lime = valid plane normals" );
		DrawTextLine( "planes: %d   degenerate normals: %d", m_planeCount, m_zeroNormalCount );
	}

	bool DrawControls() override
	{
		ImGui::Text( "planes: %d", m_planeCount );
		ImGui::Text( "degenerate normals: %d", m_zeroNormalCount );
		return true;
	}

	static constexpr int m_planeCapacity = 32;

	r3WorldTransform m_transform;
	r3Capsule m_capsule;
	r3PlaneResult m_results[m_planeCapacity] = {};
	int m_planeCount;
	int m_zeroNormalCount;

	r3Pos m_baseTranslation;
	r3Pos m_origin;
	bool m_tracking;
};

static int sampleMoverOverlap = RegisterSample( "Character", "MoverOverlap", MoverOverlap::Create );

// What the mover was last struck with. Stays on screen until the next hit.
struct MoverImpact
{
	r3Pos point;
	r3Vec3 normal;
	float speed;
	bool valid;
};

class GeometricMoverSample : public Sample
{
public:
	explicit GeometricMoverSample( SampleContext* context )
		: Sample( context )
	{
		r3Pos moverPosition = { 7.5f, 0.75f, 9.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 5.0f, moverPosition );
		}

		GeometricMoverDef moverDef;
		moverDef.position = moverPosition;
		m_mover.Create( m_worldId, &moverDef );
		m_mover.m_ignoreShapeIds = &m_ignoreShapeId;
		m_mover.m_ignoreCount = 1;

		{
			m_levelMesh =
				CreateMeshData( "data/meshes/test_map01.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();

			if ( m_levelMesh != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_levelMesh, r3Vec3_one );
			}

			// r3Transform transform = { { 0.0f, 1.0f, 14.0f }, r3MakeQuatFromAxisAngle(
			// r3Vec3_axisY, 0.75f * R3_PI ) }; r3BoxHull box =
			// r3MakeTransformedBoxHull( 5.0f, 1.0f, 0.5f, transform ); r3CreateHullShape( body,
			// &shapeDef, &box.base );

			{
				r3Transform transform = { { 4.0f, 1.0f, 14.0f }, r3Quat_identity };
				r3BoxHull box = r3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				r3CreateHullShape( body, &shapeDef, &box.base );
			}
			{
				r3Transform transform = { { 4.0f, 1.0f, 13.95f }, r3Quat_identity };
				r3BoxHull box = r3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				r3CreateHullShape( body, &shapeDef, &box.base );
			}
			{
				r3Transform transform = { { 5.8f, 1.0f, 13.7f },
										  r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.1f * R3_PI ) };
				r3BoxHull box = r3MakeTransformedBoxHull( 1.0f, 1.0f, 1.0f, transform );
				r3CreateHullShape( body, &shapeDef, &box.base );
			}
		}

		{
			m_stairs = CreateMeshData( "data/meshes/stairs.obj", 1.0f, false, false, true, true );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -10.0f, 0.0f, 0.0f };

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			if ( m_stairs != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_stairs, { 0.75f, 0.75f, -1.5f } );
			}
		}

		{
			m_torus = r3CreateTorusMesh( 10, 12, 2.0f, 1.0f );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -10.0f, 1.0f, -8.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.5f * R3_PI );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateMeshShape( body, &shapeDef, m_torus, { -0.75f, 1.5f, 0.5f } );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 20.0f, 0.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			m_heightField = r3CreateWave( 50.0f, 50.0f, r3Vec3_one, 0.02f, 0.04f, true );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		// The tree is longer than the height field is wide, so topple it along the diagonal.
		{
			r3Vec3 axis = { 1.0f, 0.0f, -1.0f };
			m_treeSpin = 0.5f * r3Normalize( axis );
			m_treeSpawn = { 22.0f, 1.5f, 2.0f };
			m_treeTimer = 0.0f;
			m_treeShapeUserData.maxPush = 10.0f;
			m_treeShapeUserData.clipVelocity = true;
			m_treeShapeUserData.canMoverPush = false;
			m_treeImpact = {};
			CreateFallingTree();
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.4f, 6.0f };

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			m_enemyShape.maxPush = 1.0f;
			m_enemyShape.clipVelocity = true;
			m_enemyShape.canMoverPush = false;

			r3Capsule capsule = {
				{ 0.0f, -0.5f, 0.0f },
				{ 0.0f, 0.5f, 0.0f },
				0.3f,
			};

			// shapeDef.filter = { 2u, ~0u, 0 };
			shapeDef.userData = &m_enemyShape;
			shapeDef.baseMaterial.customColor = r3_colorMediumVioletRed;
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.4f, 5.0f };

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			m_friendlyShape.maxPush = 0.01f;
			m_friendlyShape.clipVelocity = false;
			m_friendlyShape.canMoverPush = false;

			r3Capsule capsule = {
				{ 0.0f, -0.5f, 0.0f },
				{ 0.0f, 0.5f, 0.0f },
				0.3f,
			};

			shapeDef.filter = { 2u, ~0u, 0 };
			shapeDef.userData = &m_friendlyShape;
			shapeDef.baseMaterial.customColor = r3_colorLimeGreen;
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 7.0f, 5.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3Sphere sphere = { r3Vec3_zero, 0.5f };
			r3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Falls through the mover start position on a loop to feed the mover time of impact.
		{
			m_fallingExtent = { 1.0f, 0.1, 1.0f };
			m_fallingSpawn = { 10.5f, 30.0f, 0.0f };
			m_fallingSpin = { 0.0f, 0.0f, 0.0f };

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = m_fallingSpawn;
			bodyDef.angularVelocity = m_fallingSpin;
			m_fallingBoxId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorGold;
			r3BoxHull box =
				r3MakeBoxHull( m_fallingExtent.x, m_fallingExtent.y, m_fallingExtent.z );
			r3CreateHullShape( m_fallingBoxId, &shapeDef, &box.base );

			m_respawnTimer = 0.0f;
			m_impactTransform = { r3Pos_zero, r3Quat_identity };
			m_boxImpact = {};
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 7.0f, 2.0f, -3.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorFloralWhite;
			r3BoxHull box = r3MakeBoxHull( 0.5f, 0.25f, 0.5f );
			m_ignoreShapeId = r3CreateHullShape( body, &shapeDef, &box.base );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -2.0f, 1.6f, 0.0f };
			bodyDef.gravityScale = 2.0f;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1000.0f;

			r3BoxHull box = r3MakeBoxHull( 0.75f, 1.5f, 0.1f );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3Quat axisQuat = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisZ, r3Vec3_axisY );
			r3Vec3 offset = { -0.75f, 0.0f, 0.0f };

			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = bodyId;
			jointDef.base.localFrameA.p = r3ToVec3( bodyDef.position + offset );
			jointDef.base.localFrameA.q = axisQuat;
			jointDef.base.localFrameB.p = offset;
			jointDef.base.localFrameB.q = axisQuat;

			jointDef.enableLimit = true;
			jointDef.lowerAngle = R3_DEG_TO_RAD * -90.0f;
			jointDef.upperAngle = R3_DEG_TO_RAD * 90.0f;
			jointDef.enableSpring = true;
			jointDef.hertz = 1.0f;
			jointDef.dampingRatio = 0.5f;
			jointDef.enableMotor = false;
			jointDef.maxMotorTorque = 100.0f;
			jointDef.base.drawScale = 2.0f;

			r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		//{
		//	r3BodyDef BodyDef = r3DefaultBodyDef();
		//	BodyDef.type = r3_dynamicBody;
		//	BodyDef.position = { 25.0f, 5.0f, 10.0f };
		//	r3BodyId Body = r3CreateBody(m_worldId, &bodyDef );

		//	r3ShapeDef ShapeDef = r3DefaultShapeDef();
		//	r3Sphere Sphere = { r3Vec3_zero, 0.5f };
		//	Body->AddSphere( &ShapeDef, Sphere );
		//}

		m_camera->m_thirdPerson = false;
		// sapp_lock_mouse( true );

		// m_haveMouseLast = false;
		// m_mouseLast = { 0.0f, 0.0f };
		// m_mouseDelta = { 0.0f, 0.0f };
	}

	~GeometricMoverSample() override
	{
		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
		DestroyMeshData( m_levelMesh );
		DestroyMeshData( m_stairs );
		DestroyMeshData( m_torus );
		r3DestroyHeightField( m_heightField );
	}

	void Render() override
	{
		Sample::Render();
		DrawAxes( { { 0.0f, 0.0f, 0.02f }, r3Quat_identity }, 2.0f );
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Clip Velocity", &m_mover.m_clipVelocity );

		return true;
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}
	}

	void CreateFallingTree()
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = m_treeSpawn;
		bodyDef.sleepThreshold = 0.2f;
		m_treeId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.9f;
		shapeDef.baseMaterial.rollingResistance = 0.05f;
		shapeDef.updateBodyMass = false;
		shapeDef.userData = &m_treeShapeUserData;

		float y = 1.0f;
		float r = 0.75f;
		float l = 1.5f;
		for ( int i = 0; i < 22; ++i )
		{
			r3HullData* hull = r3CreateCylinder( l + 2.0f * r, r, y - r, 6 );
			r3CreateHullShape( m_treeId, &shapeDef, hull );
			r3DestroyHull( hull );

			y += l + 2.0f * r;
			r = 0.95f * r;
		}

		r3Body_ApplyMassFromShapes( m_treeId );

		r3Pos center = r3Body_GetWorldCenter( m_treeId );
		r3Body_SetAngularVelocity( m_treeId, m_treeSpin );
		r3Body_SetLinearVelocity( m_treeId,
								  r3Cross( m_treeSpin, r3SubPos( center, m_treeSpawn ) ) );
	}

	// Spin about the base so the trunk sweeps down through anything standing in the fall line.
	void ResetFallingTree()
	{
		r3DestroyBody( m_treeId );
		CreateFallingTree();
	}

	// The normal points from the body to the mover, so approach gives a positive speed.
	MoverImpact MakeImpact( r3BodyId bodyId, const r3BodyTOIResult* toi )
	{
		r3Vec3 pointVelocity = r3Body_GetWorldPointVelocity( bodyId, toi->point );
		float speed = r3Dot( toi->normal, r3Sub( pointVelocity, m_mover.m_velocity ) );

		return { toi->point, toi->normal, speed, true };
	}

	void DrawImpact( const MoverImpact* impact, r3HexColor hexColor )
	{
		if ( impact->valid == false )
		{
			return;
		}

		Vec4 color = MakeColor( hexColor );
		r3Pos tip = impact->point + 0.5f * impact->normal;

		DrawPoint( impact->point, 6.0f, color );
		DrawArrow( impact->point, tip, color );
		DrawString3D( tip, color, " %.1f m/s", impact->speed );
	}

	// True once the body has held still for a second.
	bool SettledForOneSecond( r3BodyId bodyId, float* timer )
	{
		if ( r3Body_IsAwake( bodyId ) )
		{
			*timer = 0.0f;
			return false;
		}

		*timer += m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		if ( *timer < 1.0f )
		{
			return false;
		}

		*timer = 0.0f;
		return true;
	}

	// Same sweep as the box, but the tree reports what the character was struck with.
	void UpdateFallingTree( r3Pos moverStart, r3WorldTransform treeStart )
	{
		r3WorldTransform treeEnd = r3Body_GetTransform( m_treeId );
		r3Vec3 moverTranslation = r3SubPos( m_mover.m_position, moverStart );

		r3BodyTOIResult toi =
			r3Body_TimeOfImpactMover( m_treeId, moverStart, &m_mover.m_capsule, moverTranslation,
									  r3DefaultQueryFilter(), treeStart, treeEnd );

		if ( toi.fraction > 0.0f )
		{
			m_treeImpact = MakeImpact( m_treeId, &toi );
		}

		if ( SettledForOneSecond( m_treeId, &m_treeTimer ) )
		{
			ResetFallingTree();
		}
	}

	// Sweep the mover capsule against the box motion from this step and keep the box pose at first
	// touch. Both sweeps cover the same interval, so the mover translation comes from this step
	// too.
	void UpdateFallingBox( r3Pos moverStart, r3WorldTransform boxStart )
	{
		r3WorldTransform boxEnd = r3Body_GetTransform( m_fallingBoxId );
		r3Vec3 moverTranslation = r3SubPos( m_mover.m_position, moverStart );

		r3BodyTOIResult toi =
			r3Body_TimeOfImpactMover( m_fallingBoxId, moverStart, &m_mover.m_capsule,
									  moverTranslation, r3DefaultQueryFilter(), boxStart, boxEnd );

		// A zero fraction means the box was already resting against the mover, so keep the pose
		// from the step that first reached it.
		if ( toi.fraction > 0.0f )
		{
			m_impactTransform.p = boxStart.p + toi.fraction * r3SubPos( boxEnd.p, boxStart.p );
			m_impactTransform.q = r3NLerp( boxStart.q, boxEnd.q, toi.fraction );
			m_boxImpact = MakeImpact( m_fallingBoxId, &toi );
		}

		if ( SettledForOneSecond( m_fallingBoxId, &m_respawnTimer ) )
		{
			RespawnFallingBox();
		}
	}

	void RespawnFallingBox()
	{
		r3Body_SetTransform( m_fallingBoxId, m_fallingSpawn, r3Quat_identity );
		r3Body_SetLinearVelocity( m_fallingBoxId, r3Vec3_zero );
		r3Body_SetAngularVelocity( m_fallingBoxId, m_fallingSpin );
		r3Body_SetAwake( m_fallingBoxId, true );
	}

	void Step() override
	{
		r3Pos moverStart = m_mover.m_position;
		r3WorldTransform boxStart = r3Body_GetTransform( m_fallingBoxId );
		r3WorldTransform treeStart = r3Body_GetTransform( m_treeId );

		MoverInput input = GetMoverInput();
		if ( input.jump )
		{
			m_mover.Jump();
		}

		float speedScale = 1.0f;
		if ( input.walk )
		{
			speedScale = 0.25f;
		}
		else if ( m_mover.m_onGround && input.sprint )
		{
			speedScale = 1.5f;
		}
		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		m_mover.Update( timeStep, input.forward, input.right, input.throttle, speedScale );

		if ( m_camera->m_thirdPerson )
		{
			m_camera->m_pivot = m_mover.m_position;
			m_camera->UpdateTransform();
		}

		SetDrawOrigin( m_camera->DrawOrigin() );
		m_mover.Draw();

		DrawTextLine( "third person (T) = %d", m_camera->m_thirdPerson );
		DrawTextLine( "deltaX = %g, deltaY = %g", m_mouseDelta.x, m_mouseDelta.y );

		Sample::Step();

		if ( m_didStep )
		{
			UpdateFallingBox( moverStart, boxStart );
			UpdateFallingTree( moverStart, treeStart );
		}

		if ( m_boxImpact.valid )
		{
			DrawCube( m_impactTransform, 2.0f * m_fallingExtent,
					  MakeColorAlpha( r3_colorYellow, 0.4f ) );
		}

		DrawImpact( &m_boxImpact, r3_colorYellow );
		DrawImpact( &m_treeImpact, r3_colorCyan );
	}

	static Sample* Create( SampleContext* context )
	{
		return new GeometricMoverSample( context );
	}

	GeometricMover m_mover;
	MoverShapeUserData m_enemyShape;
	MoverShapeUserData m_friendlyShape;
	MoverShapeUserData m_treeShapeUserData;
	r3MeshData* m_levelMesh;
	r3MeshData* m_stairs;
	r3MeshData* m_torus;
	r3HeightFieldData* m_heightField;
	r3ShapeId m_ignoreShapeId;
	r3BodyId m_fallingBoxId;
	r3BodyId m_treeId;
	r3WorldTransform m_impactTransform;
	MoverImpact m_boxImpact;
	MoverImpact m_treeImpact;
	r3Pos m_treeSpawn;
	r3Vec3 m_treeSpin;
	float m_treeTimer;
	r3Pos m_fallingSpawn;
	r3Vec3 m_fallingExtent;
	r3Vec3 m_fallingSpin;
	float m_respawnTimer;
};

static int sampleMover =
	RegisterSample( "Character", "Geometric Mover", GeometricMoverSample::Create );

class DynamicMoverSample : public Sample
{
public:
	explicit DynamicMoverSample( SampleContext* context )
		: Sample( context )
	{
		r3Pos startPosition = { 0.0f, 1.5f, 0.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 180.0f, 20.0f, 6.0f, startPosition );
		}

		r3BodyId groundId = AddGroundBox( 80.0f );

		{
			DynamicMoverDef def;
			def.position = startPosition;
			def.filter = { MoverBit, AllBits & ~DebrisBit, 0 };
			def.platformMaterialId = m_platformMaterial;
			def.enableSensorEvents = true;
			m_mover.Create( m_worldId, &def );
		}

		// Stairs up to the bridge
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId stairsId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorOliveDrab;

			for ( int i = 0; i < 10; ++i )
			{
				float halfHeight = 0.1f * ( i + 1 );
				r3Transform transform = { { -6.0f, halfHeight, 3.3f + 0.6f * i }, r3Quat_identity };
				r3BoxHull box = r3MakeTransformedBoxHull( 1.5f, halfHeight, 0.3f, transform );
				r3CreateHullShape( stairsId, &shapeDef, &box.base );
			}
		}

		// Platforms next to the bridge
		r3BodyId towerIds[2];
		for ( int i = 0; i < 2; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { i == 0 ? -6.0f : 6.0f, 1.0f, 11.0f };
			towerIds[i] = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorSlateGray;
			r3BoxHull box = r3MakeBoxHull( 1.5f, 1.0f, 2.0f );
			r3CreateHullShape( towerIds[i], &shapeDef, &box.base );
		}

		// Suspension bridge
		{
			int plankCount = 18;
			float plankLength = 9.0f / plankCount;
			float xBase = -4.5f;
			float y = 1.95f;
			float z = 11.0f;

			r3ShapeDef plankShapeDef = r3DefaultShapeDef();
			plankShapeDef.density = 300.0f;
			plankShapeDef.baseMaterial.customColor = r3_colorBurlywood;
			r3BoxHull plank = r3MakeBoxHull( 0.5f * plankLength - 0.01f, 0.05f, 0.75f );

			// The hinge is the local z-axis, across the bridge
			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.enableMotor = true;
			jointDef.maxMotorTorque = 50.0f;

			r3BodyId prevId = towerIds[0];
			for ( int i = 0; i < plankCount; ++i )
			{
				r3BodyDef bodyDef = r3DefaultBodyDef();
				bodyDef.type = r3_dynamicBody;
				bodyDef.position = { xBase + plankLength * ( i + 0.5f ), y, z };
				bodyDef.angularDamping = 0.5f;
				r3BodyId plankId = r3CreateBody( m_worldId, &bodyDef );
				r3CreateHullShape( plankId, &plankShapeDef, &plank.base );

				r3Pos pivot = { xBase + plankLength * i, y, z };
				jointDef.base.bodyIdA = prevId;
				jointDef.base.bodyIdB = plankId;
				jointDef.base.localFrameA.p = r3Body_GetLocalPoint( prevId, pivot );
				jointDef.base.localFrameB.p = r3Body_GetLocalPoint( plankId, pivot );
				r3CreateRevoluteJoint( m_worldId, &jointDef );

				prevId = plankId;
			}

			r3Pos pivot = { xBase + plankLength * plankCount, y, z };
			jointDef.base.bodyIdA = prevId;
			jointDef.base.bodyIdB = towerIds[1];
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( prevId, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( towerIds[1], pivot );
			r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Ramp to bridge.
		AddRamp( { 6.0f, 2.0f, 9.0f }, { 6.0f, 0.0f, 3.5f }, 1.5f, r3_colorOliveDrab );

		// Wall
		AddRamp( { 20.0f, 3.0f, -40.0f }, { 20.0f, -0.5f, -40.0f }, 5.0f, r3_colorLightSteelBlue );

		// Ramp
		AddRamp( { 35.0f, 3.0f, -46.0f }, { 35.0f, -0.5f, -39.5f }, 5.0f, r3_colorLightSteelBlue );

		// Steep
		AddRamp( { 50.0f, 3.0f, -42.5f }, { 50.0f, -0.5f, -39.5f }, 5.0f, r3_colorLightSteelBlue );

		// Curb
		AddRamp( { 65.0f, 0.25f, -40.0f }, { 65.0f, -0.5f, -40.0f }, 5.0f, r3_colorLightSteelBlue );

		// Ledges
		for ( int i = 0; i < 2; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { i == 0 ? 18.0f : 32.0f, 2.0f, 0.0f };
			r3BodyId ledgeId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorDarkSlateGray;
			r3BoxHull box = r3MakeBoxHull( 2.0f, 2.0f, 2.0f );
			r3CreateHullShape( ledgeId, &shapeDef, &box.base );
		}

		// Moving platforms
		for ( int i = 0; i < m_platformCount; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_kinematicBody;
			bodyDef.position = GetPlatformPosition( i, 0.0f );
			m_platformIds[i] = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef platformShapeDef = r3DefaultShapeDef();
			platformShapeDef.filter.categoryBits = DynamicBit;
			platformShapeDef.baseMaterial.userMaterialId = m_platformMaterial;
			platformShapeDef.baseMaterial.customColor = r3_colorGoldenRod;
			r3BoxHull box = r3MakeBoxHull( 1.5f, 0.1f, 1.5f );
			r3CreateHullShape( m_platformIds[i], &platformShapeDef, &box.base );
		}

		// Seesaw
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -14.0f, 0.4f, 0.0f };
			r3BodyId fulcrumId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorSlateGray;
			r3BoxHull fulcrum = r3MakeBoxHull( 0.25f, 0.4f, 0.75f );
			r3CreateHullShape( fulcrumId, &shapeDef, &fulcrum.base );

			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -14.0f, 0.9f, 0.0f };
			r3BodyId plankId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef plankShapeDef = r3DefaultShapeDef();
			plankShapeDef.filter.categoryBits = DynamicBit;
			plankShapeDef.density = 200.0f;
			plankShapeDef.baseMaterial.customColor = r3_colorBurlywood;
			r3BoxHull plank = r3MakeBoxHull( 3.5f, 0.1f, 0.8f );
			r3CreateHullShape( plankId, &plankShapeDef, &plank.base );

			r3Pos pivot = { -14.0f, 0.8f, 0.0f };
			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = fulcrumId;
			jointDef.base.bodyIdB = plankId;
			jointDef.base.localFrameA.p = r3Body_GetLocalPoint( fulcrumId, pivot );
			jointDef.base.localFrameB.p = r3Body_GetLocalPoint( plankId, pivot );
			jointDef.enableLimit = true;
			jointDef.lowerAngle = -0.3f;
			jointDef.upperAngle = 0.3f;
			r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Large pyramid past the seesaw, standing in the yz plane
		{
			int baseCount = m_isDebug ? 20 : 100;

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;

			r3ShapeDef boxShapeDef = r3DefaultShapeDef();
			boxShapeDef.filter.categoryBits = DynamicBit;
			boxShapeDef.density = 50.0f;

			float h = 0.25f;
			r3BoxHull box = r3MakeCubeHull( h );

			for ( int i = 0; i < baseCount; ++i )
			{
				float y = ( 2.0f * i + 1.0f ) * h;

				for ( int j = i; j < baseCount; ++j )
				{
					float z = ( i + 1.0f ) * h + 2.0f * ( j - i ) * h - h * baseCount;

					bodyDef.position = { -50.0f, y, z };
					r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
					r3CreateHullShape( bodyId, &boxShapeDef, &box.base );
				}
			}
		}

		// Door
		{
			r3Pos doorPosition = { -10.0f, 1.6f, -8.0f };
			float doorHalfWidth = 0.75f;
			float doorHalfHeight = 1.5f;

			// The door fits the frame tightly. The joint keeps the two from colliding.
			r3BodyDef frameDef = r3DefaultBodyDef();
			frameDef.position = doorPosition;
			r3BodyId frameId = r3CreateBody( m_worldId, &frameDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorSlateGray;

			float frameHalfWidth = 0.3f;
			float postBottom = -doorPosition.y;
			float postHalfHeight = 0.5f * ( doorHalfHeight - postBottom );
			float postOffset = doorHalfWidth + frameHalfWidth;

			for ( float side : { -1.0f, 1.0f } )
			{
				r3Transform transform = { { side * postOffset, postBottom + postHalfHeight, 0.0f },
										  r3Quat_identity };
				r3BoxHull post =
					r3MakeTransformedBoxHull( frameHalfWidth, postHalfHeight, 0.2f, transform );
				r3CreateHullShape( frameId, &shapeDef, &post.base );
			}

			r3Transform transform = { { 0.0f, doorHalfHeight + frameHalfWidth, 0.0f },
									  r3Quat_identity };
			r3BoxHull lintel = r3MakeTransformedBoxHull( postOffset + frameHalfWidth,
														 frameHalfWidth, 0.2f, transform );
			r3CreateHullShape( frameId, &shapeDef, &lintel.base );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = doorPosition;
			bodyDef.gravityScale = 2.0f;
			r3BodyId doorId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef doorShapeDef = r3DefaultShapeDef();
			doorShapeDef.filter.categoryBits = DynamicBit;
			doorShapeDef.density = 100.0f;
			doorShapeDef.baseMaterial.customColor = r3_colorPeru;
			r3BoxHull box = r3MakeBoxHull( doorHalfWidth, doorHalfHeight, 0.1f );
			r3CreateHullShape( doorId, &doorShapeDef, &box.base );

			r3Quat axisQuat = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisZ, r3Vec3_axisY );
			r3Vec3 offset = { -doorHalfWidth, 0.0f, 0.0f };

			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = frameId;
			jointDef.base.bodyIdB = doorId;
			jointDef.base.localFrameA = { offset, axisQuat };
			jointDef.base.localFrameB = { offset, axisQuat };
			jointDef.enableLimit = true;
			jointDef.lowerAngle = R3_DEG_TO_RAD * -90.0f;
			jointDef.upperAngle = R3_DEG_TO_RAD * 90.0f;
			jointDef.enableSpring = true;
			jointDef.hertz = 1.0f;
			jointDef.dampingRatio = 0.5f;
			jointDef.base.drawScale = 2.0f;
			r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Ball pit
		{
			r3ShapeDef sphereShapeDef = r3DefaultShapeDef();
			sphereShapeDef.density = 100.0f;
			sphereShapeDef.baseMaterial.friction = 0.2f;
			sphereShapeDef.baseMaterial.customColor = r3_colorLightSeaGreen;
			sphereShapeDef.filter.categoryBits = DynamicBit;
			r3Sphere sphere = { r3Vec3_zero, 0.35f };

			r3WeldJointDef jointDef = r3DefaultWeldJointDef();
			jointDef.linearHertz = 0.5f;
			jointDef.linearDampingRatio = 0.2f;
			jointDef.base.bodyIdA = groundId;
			jointDef.base.collideConnected = true;

			int gridCount = 20;
			for ( int i = 0; i < gridCount; ++i )
			{
				for ( int j = 0; j < gridCount; ++j )
				{
					r3Pos position = { -9.5f + 1.0f * i, 1.3f, 17.0f + 1.0f * j };

					r3BodyDef bodyDef = r3DefaultBodyDef();
					bodyDef.type = r3_dynamicBody;
					bodyDef.position = position;
					bodyDef.gravityScale = 0.0f;
					r3BodyId sphereId = r3CreateBody( m_worldId, &bodyDef );
					r3CreateSphereShape( sphereId, &sphereShapeDef, &sphere );

					jointDef.base.bodyIdB = sphereId;
					jointDef.base.localFrameA.p = r3Body_GetLocalPoint( groundId, position );
					jointDef.base.localFrameB.p = r3Vec3_zero;
					r3CreateWeldJoint( m_worldId, &jointDef );
				}
			}
		}

		// Pressure plate
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = m_plateCenter;
			r3BodyId plateId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef plateShapeDef = r3DefaultShapeDef();
			plateShapeDef.density = 20.0f;
			plateShapeDef.baseMaterial.customColor = r3_colorFireBrick;
			// Only allow the mover to press this.
			plateShapeDef.filter = { DynamicBit, MoverBit, 0 };
			plateShapeDef.explosionScale = 0.0f;

			r3BoxHull plate = r3MakeBoxHull( 1.5f, 0.1f, 1.5f );
			r3CreateHullShape( plateId, &plateShapeDef, &plate.base );

			// The motor force works like a preloaded spring. The plate holds its own weight but
			// sinks under the mover.
			float gravity = r3Length( r3World_GetGravity( m_worldId ) );
			float plateWeight = gravity * r3Body_GetMass( plateId );
			float moverWeight =
				m_mover.m_gravityScale * gravity * r3Body_GetMass( m_mover.GetBodyId() );

			// The prismatic axis is the local x-axis, so turn it upright
			r3Quat upright = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI );

			r3PrismaticJointDef jointDef = r3DefaultPrismaticJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = plateId;
			jointDef.base.localFrameA = { r3Body_GetLocalPoint( groundId, m_plateCenter ),
										  upright };
			jointDef.base.localFrameB = { r3Vec3_zero, upright };
			jointDef.enableLimit = true;
			jointDef.lowerTranslation = -m_plateTravel;
			jointDef.upperTranslation = 0.0f;
			jointDef.enableMotor = true;
			jointDef.motorSpeed = 0.5f;
			jointDef.maxMotorForce = plateWeight + 0.5f * moverWeight;
			m_plateJointId = r3CreatePrismaticJoint( m_worldId, &jointDef );
			m_plateArmed = true;
		}

		// Skittles
		if constexpr ( m_isDebug == false )
		{
			r3ShapeDef boxShapeDef = r3DefaultShapeDef();

			// Debris doesn't collide with the mover or other debris.
			boxShapeDef.filter.categoryBits = DebrisBit;
			boxShapeDef.filter.maskBits = DebrisBit | ProjectileBit | DynamicBit | StaticBit;
			boxShapeDef.density = 100.0f;
			boxShapeDef.explosionScale = 0.05f;

			r3HexColor colors[5] = { r3_colorCrimson, r3_colorDarkOrange, r3_colorGold,
									 r3_colorLimeGreen, r3_colorRebeccaPurple };

			constexpr int sides = 6;
			float radius = 0.1f;
			float halfHeight = 0.05f;
			float bulge = 1.3f;
			r3Vec3 points[3 * sides];
			for ( int i = 0; i < sides; ++i )
			{
				r3CosSin cs = r3ComputeCosSin( 2.0f * R3_PI * i / sides );
				r3Vec3 rim = { radius * cs.cosine, 0.0f, radius * cs.sine };
				points[3 * i + 0] = { rim.x, -halfHeight, rim.z };
				points[3 * i + 1] = { bulge * rim.x, 0.0f, bulge * rim.z };
				points[3 * i + 2] = { rim.x, halfHeight, rim.z };
			}

			r3HullData* skittle = r3CreateHull( points, 3 * sides, 3 * sides );

			int gridCount = 32;
			int layerCount = 3;
			float spacing = 0.5f;
			float offset = -0.5f * spacing * ( gridCount - 1 );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.isAwake = false;

			for ( int layer = 0; layer < layerCount; ++layer )
			{
				for ( int i = 0; i < gridCount; ++i )
				{
					for ( int j = 0; j < gridCount; ++j )
					{
						bodyDef.position = { m_plateCenter.x + offset + spacing * i,
											 8.0f + spacing * layer,
											 m_plateCenter.z + offset + spacing * j };
						r3BodyId boxId = r3CreateBody( m_worldId, &bodyDef );
						boxShapeDef.baseMaterial.customColor = colors[( i + 3 * j ) % 5];
						r3CreateHullShape( boxId, &boxShapeDef, skittle );
					}
				}
			}

			r3DestroyHull( skittle );
		}

		// Big sphere
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 6.0f, 1.0f, -6.0f };
			r3BodyId ballId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef ballShapeDef = r3DefaultShapeDef();
			ballShapeDef.filter.categoryBits = DynamicBit;
			ballShapeDef.density = 30.0f;
			ballShapeDef.baseMaterial.rollingResistance = 0.05f;
			ballShapeDef.baseMaterial.customColor = r3_colorTomato;
			r3Sphere sphere = { r3Vec3_zero, 1.0f };
			r3CreateSphereShape( ballId, &ballShapeDef, &sphere );
		}

		// Sweeper
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = m_sweeperCenter;
			r3BodyId sweeperId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.filter.categoryBits = DynamicBit;
			shapeDef.baseMaterial.customColor = r3_colorCrimson;

			r3BoxHull post = r3MakeTransformedBoxHull( 0.3f, 0.6f, 0.3f,
													   { { 0.0f, 0.6f, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( sweeperId, &shapeDef, &post.base );

			r3BoxHull armX = r3MakeTransformedBoxHull( 5.0f, 0.25f, 0.1f,
													   { { 0.0f, 1.0f, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( sweeperId, &shapeDef, &armX.base );

			r3BoxHull armZ = r3MakeTransformedBoxHull( 0.1f, 0.25f, 5.0f,
													   { { 0.0f, 1.0f, 0.0f }, r3Quat_identity } );
			r3CreateHullShape( sweeperId, &shapeDef, &armZ.base );

			r3Quat upright = r3MakeQuatFromAxisAngle( r3Vec3_axisX, -0.5f * R3_PI );

			r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = groundId;
			jointDef.base.bodyIdB = sweeperId;
			jointDef.base.localFrameA = { r3Body_GetLocalPoint( groundId, m_sweeperCenter ),
										  upright };
			jointDef.base.localFrameB = { r3Vec3_zero, upright };
			jointDef.enableMotor = true;
			jointDef.motorSpeed = 1.0f;
			jointDef.maxMotorTorque = 3000.0f;

			r3CreateRevoluteJoint( m_worldId, &jointDef );
		}

		// Jump puzzle
		for ( int i = 0; i < m_pillarCount; ++i )
		{
			r3Pos top = GetPillarTop( i );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { top.x, 0.0f, top.z };
			r3BodyId pillarId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.customColor = r3_colorMediumPurple;
			r3HullData* pillar = r3CreateCylinder( (float)top.y, 0.75f, 0.0f, 12 );
			r3CreateHullShape( pillarId, &shapeDef, pillar );
			r3DestroyHull( pillar );
		}

		SpawnGems();

		m_camera->m_thirdPerson = true;
		sapp_lock_mouse( true );

		m_jumpReleased = true;
		m_drawProbes = true;
		m_useBox = false;

		for ( r3BodyId& id : m_ballIds )
		{
			id = r3_nullBodyId;
		}

		m_ballIndex = 0;
		m_ballSpeed = 50.0f;
		m_aiming = false;
		m_aimBlend = 0.0f;
		m_shootRequested = false;

		// Flat ended so the muzzle sits at the front face
		float launcherLength = m_launcherBack + m_launcherFront + m_launcherRadius;
		m_launcherHull = r3CreateCylinder( launcherLength, m_launcherRadius, -m_launcherBack, 5 );
		m_launcherMesh = FindOrAddHull( m_launcherHull );
		m_time = 0.0f;
	}

	~DynamicMoverSample() override
	{
		ReleaseMeshReference( m_launcherMesh );
		r3DestroyHull( m_launcherHull );

		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
	}

	void AddRamp( r3Vec3 high, r3Vec3 low, float halfWidth, r3HexColor color )
	{
		r3Vec3 axis = r3Sub( high, low );
		float length = r3Length( axis );
		axis = r3MulSV( 1.0f / length, axis );

		r3Quat rotation = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisZ, axis );
		r3Vec3 normal = r3RotateVector( rotation, r3Vec3_axisY );

		float halfThickness = 0.1f;
		r3Vec3 center = r3MulAdd( r3Lerp( low, high, 0.5f ), -halfThickness, normal );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId rampId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.customColor = color;
		r3BoxHull box = r3MakeTransformedBoxHull( halfWidth, halfThickness, 0.5f * length,
												  { center, rotation } );
		r3CreateHullShape( rampId, &shapeDef, &box.base );
	}

	r3Pos GetPlatformPosition( int index, float time ) const
	{
		if ( index == 0 )
		{
			// Vertical
			float y = 1.95f - 1.95f * cosf( 0.6f * time );
			return { 14.0f, y, 0.0f };
		}

		// Horizontal
		float x = 25.0f - 3.5f * cosf( 0.5f * time );
		return { x, 3.9f, 0.0f };
	}

	r3Pos GetPillarTop( int index ) const
	{
		return { -20.0f, 0.5f + 0.6f * index, -3.0f - 5.0f * index };
	}

	void SpawnGems()
	{
		r3Pos positions[m_gemCount] = {
			{ 0.0f, 1.2f, 5.0f },	{ -6.0f, 2.2f, 6.0f },	 { -6.0f, 3.2f, 11.0f },
			{ 0.0f, 3.2f, 11.0f },	{ 6.0f, 3.2f, 11.0f },	 { 6.0f, 2.2f, 6.0f },
			{ 18.0f, 5.2f, 0.0f },	{ 25.0f, 5.2f, 0.0f },	 { 32.0f, 5.2f, 0.0f },
			{ -17.0f, 2.2f, 0.0f }, { -10.0f, 4.4f, -8.0f }, { 6.0f, 1.2f, -9.5f },
			{ 3.0f, 1.2f, -16.0f }, { -3.0f, 1.2f, -16.0f }, { 0.0f, 1.2f, -19.0f },
			{ 0.0f, 1.2f, -13.0f }, { -20.0f, 0.0f, 0.0f },
		};

		positions[m_gemCount - 1] = GetPillarTop( m_pillarCount - 1 );
		positions[m_gemCount - 1].y += 1.2f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.isSensor = true;
		shapeDef.enableSensorEvents = true;
		shapeDef.filter = { GemBit, MoverBit, 0 };
		shapeDef.baseMaterial.customColor = r3_colorGold;

		r3Quat tilt = r3MakeQuatFromAxisAngle( r3Normalize( { 1.0f, 0.0f, -1.0f } ), 0.9553f );
		r3BoxHull gem = r3MakeTransformedBoxHull( 0.2f, 0.2f, 0.2f, { r3Vec3_zero, tilt } );

		for ( int i = 0; i < m_gemCount; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_kinematicBody;
			bodyDef.position = positions[i];
			bodyDef.angularVelocity = { 0.0f, 2.0f, 0.0f };
			m_gemIds[i] = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( m_gemIds[i], &shapeDef, &gem.base );
		}
	}

	void UpdatePressurePlate()
	{
		float translation = r3PrismaticJoint_GetTranslation( m_plateJointId );

		if ( m_plateArmed && translation < -m_plateTravel + 0.01f )
		{
			r3ExplosionDef def = r3DefaultExplosionDef();
			def.position = r3OffsetPos( m_plateCenter, r3Vec3{ 0.0f, -0.1f, 0.0f } );
			def.radius = 10.0f;
			def.falloff = 10.0f;
			def.impulsePerArea = 3000.0f;
			r3World_Explode( m_worldId, &def );

			m_mover.Launch();
			m_plateArmed = false;
		}
		else if ( m_plateArmed == false && translation > -0.01f )
		{
			m_plateArmed = true;
		}
	}

	void CollectGems()
	{
		r3SensorEvents events = r3World_GetSensorEvents( m_worldId );
		for ( int i = 0; i < events.beginCount; ++i )
		{
			r3SensorBeginTouchEvent* event = events.beginEvents + i;
			if ( r3Shape_IsValid( event->visitorShapeId ) == false ||
				 r3Shape_IsValid( event->sensorShapeId ) == false )
			{
				continue;
			}

			r3BodyId visitorId = r3Shape_GetBody( event->visitorShapeId );
			if ( R3_ID_EQUALS( visitorId, m_mover.GetBodyId() ) == false )
			{
				continue;
			}

			r3BodyId gemId = r3Shape_GetBody( event->sensorShapeId );
			for ( r3BodyId& id : m_gemIds )
			{
				if ( R3_ID_EQUALS( id, gemId ) )
				{
					r3DestroyBody( id );
					id = r3_nullBodyId;
					break;
				}
			}
		}
	}

	void SwapMoverShape()
	{
		r3BodyId bodyId = m_mover.GetBodyId();

		r3ShapeId shapeId;
		r3Body_GetShapes( bodyId, &shapeId, 1 );
		float density = r3Shape_GetDensity( shapeId );
		r3DestroyShape( shapeId, false );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 0.0f;
		shapeDef.filter = { MoverBit, AllBits, 0 };
		shapeDef.enableSensorEvents = true;

		r3Capsule capsule = m_mover.m_capsule;
		if ( m_useBox )
		{
			float r = capsule.radius;
			float hy = 0.5f * r3Length( capsule.center2 - capsule.center1 ) + r;
			r3Vec3 c = r3Lerp( capsule.center1, capsule.center2, 0.5f );
			r3BoxHull box = r3MakeOffsetBoxHull( r, hy, r, c );
			shapeDef.density = density;
			r3CreateHullShape( bodyId, &shapeDef, &box.base );
		}
		else
		{
			shapeDef.density = density;
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}
	}

	struct Aim
	{
		r3Pos shoulder;
		r3Pos muzzle;
		r3Vec3 direction;
		r3Vec3 right;
		r3Vec3 velocity;
	};

	Aim ComputeAim() const
	{
		const r3Capsule& capsule = m_mover.m_capsule;

		r3Vec3 right = m_camera->GetRight();
		right.y = 0.0f;
		right = r3Normalize( right );

		Aim aim = {};
		aim.right = right;

		r3Vec3 shoulderOffset = capsule.center2 + ( capsule.radius + m_launcherRadius ) * right;
		aim.shoulder = r3Body_GetPosition( m_mover.GetBodyId() ) + shoulderOffset;
		aim.direction = -m_camera->GetForward();
		aim.muzzle = aim.shoulder + ( m_launcherFront + m_launcherRadius ) * aim.direction;
		aim.velocity = m_ballSpeed * aim.direction;

		return aim;
	}

	void ShootBall( const Aim& aim, float leadTime )
	{
		r3BodyId& ballId = m_ballIds[m_ballIndex];
		if ( r3Body_IsValid( ballId ) )
		{
			r3DestroyBody( ballId );
		}

		// Back up the spawn point so we see it drawn at the muzzle.
		float backDistance =
			r3MinFloat( m_ballSpeed * leadTime, m_launcherFront + m_launcherRadius );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = aim.muzzle - backDistance * aim.direction;
		bodyDef.linearVelocity = aim.velocity;

		// This is good use case for the bullet setting because this is a fast projectile.
		bodyDef.isBullet = true;
		bodyDef.name = "ball";
		ballId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 4000.0f;
		shapeDef.baseMaterial.friction = 0.2f;
		shapeDef.baseMaterial.restitution = 0.5f;
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		shapeDef.baseMaterial.customColor = r3_colorOrangeRed;
		shapeDef.filter = { ProjectileBit, AllBits & ~MoverBit, 0 };
		r3Sphere sphere = { r3Vec3_zero, m_ballRadius };
		r3CreateSphereShape( ballId, &shapeDef, &sphere );

		m_ballIndex = ( m_ballIndex + 1 ) % m_ballCapacity;
	}

	void DrawWeapon( const Aim& aim ) const
	{
		// The cylinder axis is local y. Roll with the camera to keep it steady.
		r3Matrix3 basis = { aim.right, aim.direction, r3Cross( aim.right, aim.direction ) };
		r3WorldTransform launcherTransform = { aim.shoulder, r3MakeQuatFromMatrix( &basis ) };
		r3Transform relative = r3ToRelativeTransform( launcherTransform, GetDrawOrigin() );
		AppendMesh( m_launcherMesh, relative, r3Vec3_one, MakeColor( r3_colorDimGray ), 0.6f, 0.35f,
					MESH_MATERIAL_MODE_SOLID, 0.0f, TRANSPARENT_SHADOW_FULL );
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( m_camera->m_thirdPerson )
		{
			if ( button == 1 )
			{
				m_aiming = true;
			}
			else if ( button == 0 && m_aiming )
			{
				m_shootRequested = true;
			}

			return;
		}

		Sample::MouseDown( p, button, modifiers );
	}

	void MouseUp( r3Vec2 p, int button ) override
	{
		if ( button == 1 )
		{
			m_aiming = false;
		}

		Sample::MouseUp( p, button );
	}

	// Pull the boom in when the view to the mover is blocked
	void FollowMover( r3Pos position )
	{
		if ( m_camera->m_thirdPerson == false )
		{
			m_aiming = false;
			m_aimBlend = 0.0f;
			SetBodyAlpha( r3_nullBodyId, 1.0f );
			return;
		}

		// Frame time so the blend still runs while paused
		float blendTime = 0.2f;
		float blendStep = ImGui::GetIO().DeltaTime / blendTime;
		m_aimBlend = r3ClampFloat( m_aimBlend + ( m_aiming ? blendStep : -blendStep ), 0.0f, 1.0f );
		float blend = m_aimBlend * m_aimBlend * ( 3.0f - 2.0f * m_aimBlend );

		// The zoomed camera sits right behind the mover, so fade it to see past
		SetBodyAlpha( m_mover.GetBodyId(), 1.0f - 0.7f * blend );

		// The wheel zoom stays in the camera radius, aiming only overrides it for this frame
		float savedRadius = m_camera->m_radius;
		float aimRadius = r3MinFloat( savedRadius, 0.8f );
		m_camera->m_radius = savedRadius + blend * ( aimRadius - savedRadius );

		m_camera->m_pivot = position;
		m_camera->UpdateTransform();

		// Over the shoulder so the mover and launcher sit low and left of the crosshair
		if ( blend > 0.0f )
		{
			r3Vec3 shoulder = 0.75f * r3Vec3_axisY + 0.6f * m_camera->GetRight();
			m_camera->m_pivot = position + blend * shoulder;
			m_camera->UpdateTransform();
		}

		r3Vec3 translation = r3SubPos( m_camera->m_worldEye, position );
		float distance = r3Length( translation );
		if ( distance > 0.01f )
		{
			r3QueryFilter filter = { StaticBit, StaticBit, 0, "camera" };
			r3RayResult result = r3World_CastRayClosest( m_worldId, position, translation, filter );
			if ( result.hit )
			{
				m_camera->m_radius = r3MaxFloat( 0.1f, result.fraction * distance - 0.15f );
				m_camera->UpdateTransform();
			}
		}

		m_camera->m_radius = savedRadius;
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}

		// Align movement for video
		if ( key == KEY_K && action == ACTION_PRESS )
		{
			float quarterTurn = 0.5f * R3_PI;
			m_camera->m_yaw = quarterTurn * roundf( m_camera->m_yaw / quarterTurn );
			m_camera->m_pitch = 15.0f * R3_DEG_TO_RAD;

			r3BodyId bodyId = m_mover.GetBodyId();
			r3Pos position = r3Body_GetPosition( bodyId );
			position.x = roundf( position.x );
			position.z = roundf( position.z );
			r3Body_SetTransform( bodyId, position, r3Body_GetRotation( bodyId ) );
			r3Body_SetLinearVelocity( bodyId, r3Vec3_zero );
		}
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Skirt Pogo", &m_mover.m_enableSkirtPogo );
		ImGui::Checkbox( "Draw Probes", &m_drawProbes );

		if ( ImGui::Checkbox( "Box Mover", &m_useBox ) )
		{
			SwapMoverShape();
		}

		ImGui::Separator();

		ImGui::SliderFloat( "Jump Speed", &m_mover.m_jumpSpeed, 0.0f, 20.0f, "%.1f" );
		ImGui::SliderFloat( "Max Speed", &m_mover.m_maxSpeed, 0.0f, 20.0f, "%.0f" );
		ImGui::SliderFloat( "Accelerate", &m_mover.m_accelerate, 0.0f, 100.0f, "%.0f" );
		ImGui::SliderFloat( "Friction", &m_mover.m_friction, 0.0f, 20.0f, "%.1f" );
		ImGui::SliderFloat( "Air Steer", &m_mover.m_airSteer, 0.0f, 1.0f, "%.2f" );

		float gravityScale = m_mover.m_gravityScale;
		if ( ImGui::SliderFloat( "Gravity Scale", &gravityScale, 0.0f, 4.0f, "%.1f" ) )
		{
			m_mover.SetGravityScale( gravityScale );
		}

		ImGui::SliderFloat( "Pogo Hertz", &m_mover.m_pogoHertz, 0.0f, 30.0f, "%.0f" );
		ImGui::SliderFloat( "Pogo Damping", &m_mover.m_pogoDampingRatio, 0.0f, 4.0f, "%.1f" );
		ImGui::SliderFloat( "Ground Force", &m_mover.m_maxGroundForce, 0.0f, 20000.0f, "%.0f" );

		ImGui::Separator();

		ImGui::SliderFloat( "Ball Speed", &m_ballSpeed, 10.0f, 200.0f, "%.0f" );

		return true;
	}

	void Step() override
	{
		bool pause = m_context->pause && m_context->singleStep == 0;
		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;

		if ( pause == false && timeStep > 0.0f )
		{
			m_time += timeStep;

			for ( int i = 0; i < m_platformCount; ++i )
			{
				r3WorldTransform target = { GetPlatformPosition( i, m_time ), r3Quat_identity };
				r3Body_SetTargetTransform( m_platformIds[i], target, timeStep, true );
			}

			MoverInput input = GetMoverInput();

			// Jumping again needs a fresh press
			if ( input.jump )
			{
				if ( m_jumpReleased && m_mover.Jump() )
				{
					m_jumpReleased = false;
				}
			}
			else
			{
				m_jumpReleased = true;
			}

			float speedScale = 1.0f;
			if ( input.walk || m_aiming )
			{
				speedScale = 0.25f;
			}
			else if ( input.sprint )
			{
				speedScale = 1.5f;
			}
			m_mover.Update( timeStep, input.forward, input.right, input.throttle, speedScale );
		}

		// The base step draws the world, so the camera has to be placed before it. Otherwise the
		// world renders from the previous eye and the overlay from the new one.
		FollowMover( r3Body_GetPosition( m_mover.GetBodyId() ) );

		// Shoot before the step so the ball is in the world when it is drawn
		if ( m_aiming && m_shootRequested )
		{
			float leadTime = pause == false ? timeStep : 0.0f;
			ShootBall( ComputeAim(), leadTime );
		}

		m_shootRequested = false;

		Sample::Step();

		if ( m_didStep )
		{
			CollectGems();
			UpdatePressurePlate();
		}

		if ( m_drawProbes )
		{
			m_mover.Draw();
		}

		if ( m_aiming )
		{
			Aim aim = ComputeAim();
			DrawWeapon( aim );
		}

		DrawTextLine( "WASD = move, Space = jump, Shift = sprint, Ctrl = walk" );
		DrawTextLine( "T = camera, RMB = aim, LMB = shoot" );

		float normalY = m_mover.m_castResult.hit ? m_mover.m_castResult.normal.y : 0.0f;
		DrawTextLine( "on ground %d, walkable %d, normal y %.2f", (int)m_mover.m_onGround,
					  (int)m_mover.m_walkable, normalY );
		DrawTextLine( "pogo length %.2f / %.2f", m_mover.m_pogoLength, m_mover.m_pogoRestLength );

		DrawTextLine( "time sliding %.2f", m_mover.m_timeSliding );
	}

	static Sample* Create( SampleContext* context )
	{
		return new DynamicMoverSample( context );
	}

	static constexpr uint64_t StaticBit = 0x1;
	static constexpr uint64_t MoverBit = 0x2;
	static constexpr uint64_t GemBit = 0x4;
	static constexpr uint64_t DynamicBit = 0x10;
	static constexpr uint64_t ProjectileBit = 0x20;
	static constexpr uint64_t DebrisBit = 0x40;
	static constexpr uint64_t AllBits = ~0ull;

	static constexpr int m_ballCapacity = 50;

	static constexpr float m_launcherRadius = 0.03f;
	static constexpr float m_launcherBack = 0.05f;
	static constexpr float m_launcherFront = 0.55f;
	static constexpr float m_ballRadius = 0.1f;

	static constexpr uint64_t m_platformMaterial = 7;
	static constexpr int m_platformCount = 2;
	static constexpr int m_pillarCount = 6;
	static constexpr int m_gemCount = 17;
	static constexpr r3Pos m_sweeperCenter = { 0.0f, 0.0f, -16.0f };
	static constexpr r3Pos m_plateCenter = { 0.0f, 0.05f, 26.5f };
	static constexpr float m_plateTravel = 0.1f;

	DynamicMover m_mover;
	r3JointId m_plateJointId;
	bool m_plateArmed;
	r3BodyId m_platformIds[m_platformCount];
	r3BodyId m_gemIds[m_gemCount];
	float m_time;
	bool m_jumpReleased;
	bool m_drawProbes;
	bool m_useBox;

	r3BodyId m_ballIds[m_ballCapacity];
	int m_ballIndex;
	float m_ballSpeed;
	bool m_aiming;
	float m_aimBlend;
	bool m_shootRequested;
	r3HullData* m_launcherHull;
	MeshHandle m_launcherMesh;
};

static int sampleDynamicMover =
	RegisterSample( "Character", "Dynamic Mover", DynamicMoverSample::Create );

struct ClosestShapeCastContext
{
	r3ShapeId ignoreShapes[16];
	int ignoreCount;
	float closestFraction;
	r3Vec3 closestNormal;
	r3Pos closestPoint;
	r3ShapeId closestShape;
	bool hit;
	bool startedSolid;
};

static float ClosestShapeCastCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal,
									   float fraction, uint64_t userMaterialId, int triangleIndex,
									   int childIndex, void* context )
{
	auto* ctx = static_cast<ClosestShapeCastContext*>( context );

	for ( int i = 0; i < ctx->ignoreCount; ++i )
	{
		if ( R3_ID_EQUALS( shapeId, ctx->ignoreShapes[i] ) )
		{
			return -1.0f;
		}
	}

	if ( fraction == 0.0f )
	{
		ctx->startedSolid = true;
		return -1.0f;
	}

	if ( fraction < ctx->closestFraction )
	{
		ctx->closestFraction = fraction;
		ctx->closestNormal = normal;
		ctx->closestPoint = point;
		ctx->closestShape = shapeId;
		ctx->hit = true;
	}

	return ctx->closestFraction;
}

// --- Trace result matching s&box's SceneTraceResult ---

struct TraceResult
{
	r3Pos endPosition;
	r3Vec3 normal;
	r3Pos hitPoint;
	float fraction;
	bool hit;
	bool startedSolid;
};

// --- RigidbodyCharacter ---

struct RigidbodyCharacter
{
	// s&box unit conversion: 1 unit = 1 inch = 0.0254m (40 units per meter)
	static constexpr float SRC = 0.0254f;

	// Tuning — s&box defaults (converted to meters)
	static constexpr float m_walkSpeed = 230.0f * SRC;
	static constexpr float m_runSpeed = 350.0f * SRC;
	static constexpr float m_jumpSpeed = 300.0f * SRC;
	static constexpr float m_maxSlopeAngle = 45.0f;
	static constexpr float m_characterGravity = 15.0f;
	static constexpr float m_characterMass = 500.0f;
	static constexpr float m_jumpCooldownTime = 0.2f;

	// s&box PlayerController parameters
	static constexpr float m_stepUpHeight = 18.0f * SRC;
	static constexpr float m_stepDownHeight = 18.0f * SRC;
	static constexpr float m_skin = 0.095f * SRC;
	static constexpr float m_brakePower = 0.2f;
	static constexpr float m_surfaceFriction = 0.6f;
	static constexpr float m_airFriction = 0.1f;

	// Character dimensions (radius=16, height=72 in s&box units)
	static constexpr float m_bodyRadius = 16.0f * SRC;
	static constexpr float m_totalHeight = 72.0f * SRC;
	static constexpr float m_feetHeight = m_totalHeight * 0.5f;

	// Physics handles
	r3BodyId m_bodyId;
	r3ShapeId m_bodyCapsuleId;
	r3ShapeId m_feetBoxId;

	// All shapes on this body (for ignore list in traces)
	r3ShapeId m_ownShapes[4];
	int m_ownShapeCount;

	// State
	r3Vec3 m_groundNormal;
	r3Vec3 m_groundVelocity;
	float m_jumpCooldown;
	bool m_onGround;
	bool m_sprint;

	// Step-up state: position to restore after physics step
	bool m_didStep;
	r3Pos m_stepPosition;

	// Debug readouts
	r3Vec3 m_lastWishVelocity;
	r3Pos m_massCenterWorld;

	Sample* m_sample;

	void Initialize( Sample* sample, r3Pos position )
	{
		m_sample = sample;
		m_onGround = false;
		m_sprint = false;
		m_jumpCooldown = 0.0f;
		m_groundNormal = r3Vec3_axisY;
		m_groundVelocity = r3Vec3_zero;
		m_lastWishVelocity = r3Vec3_zero;
		m_didStep = false;
		m_stepPosition = r3Pos_zero;

		// Create dynamic body with all rotation locked
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = position;
		m_massCenterWorld = bodyDef.position;
		bodyDef.motionLocks.angularX = true;
		bodyDef.motionLocks.angularY = true;
		bodyDef.motionLocks.angularZ = true;
		bodyDef.enableSleep = false;
		bodyDef.enableContactRecycling = false;
		bodyDef.name = "character";

		bodyDef.gravityScale = m_characterGravity / 10.0f;

		m_bodyId = r3CreateBody( sample->m_worldId, &bodyDef );

		// --- Feet box (lower half): dynamic friction for braking/sliding ---
		// s&box BodyBox: half-extent = BodyRadius * 0.5 (box width = BodyRadius)
		{
			float halfExtX = m_bodyRadius * 0.5f;
			float halfExtY = m_feetHeight * 0.5f;
			float halfExtZ = m_bodyRadius * 0.5f;

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.friction = 0.0f;
			shapeDef.baseMaterial.restitution = 0.0f;
			shapeDef.baseMaterial.customColor = r3_colorLimeGreen;

			float feetVolume = 8.0f * halfExtX * halfExtY * halfExtZ;
			shapeDef.density = ( m_characterMass * 0.4f ) / feetVolume;

			r3Transform feetTransform = { { 0.0f, -m_totalHeight * 0.5f + halfExtY, 0.0f },
										  r3Quat_identity };
			r3BoxHull feetBox =
				r3MakeTransformedBoxHull( halfExtX, halfExtY, halfExtZ, feetTransform );
			m_feetBoxId = r3CreateHullShape( m_bodyId, &shapeDef, &feetBox.base );
		}

		// --- Body capsule (upper half): zero friction so we slide on walls ---
		{
			float capsuleRadius = m_bodyRadius * 0.707f;
			float capsuleBottom = -m_totalHeight * 0.5f + m_feetHeight * 0.5f + capsuleRadius;
			float capsuleTop = m_totalHeight * 0.5f - capsuleRadius;

			if ( capsuleTop > capsuleBottom )
			{
				r3Capsule capsule = {
					{ 0.0f, capsuleBottom, 0.0f },
					{ 0.0f, capsuleTop, 0.0f },
					capsuleRadius,
				};

				r3ShapeDef shapeDef = r3DefaultShapeDef();
				shapeDef.baseMaterial.friction = 0.0f;
				shapeDef.baseMaterial.restitution = 0.0f;
				shapeDef.baseMaterial.customColor = r3_colorCornflowerBlue;

				float h = capsuleTop - capsuleBottom;
				float r = capsuleRadius;
				float capsuleVolume = R3_PI * r * r * ( h + 4.0f * r / 3.0f );
				shapeDef.density = ( m_characterMass * 0.6f ) / capsuleVolume;

				m_bodyCapsuleId = r3CreateCapsuleShape( m_bodyId, &shapeDef, &capsule );
			}
		}

		// Cache own shapes for ignore list
		m_ownShapeCount = r3Body_GetShapes( m_bodyId, m_ownShapes, 4 );

		UpdateMassCenter( 0.0f );
	}

	// --- TraceBody: box shape cast matching s&box's TraceBody ---
	// Casts a box from `from` to `to` with given radius and height scale.
	TraceResult TraceBody( r3Pos from, r3Pos to, float radiusScale = 1.0f,
						   float heightScale = 1.0f ) const
	{
		TraceResult result = {};
		result.endPosition = to;
		result.normal = r3Vec3_axisY;
		result.hitPoint = to;
		result.fraction = 1.0f;
		result.hit = false;
		result.startedSolid = false;

		r3Vec3 translation = to - from;
		float translationLen = r3Length( translation );
		if ( translationLen < 1e-6f )
		{
			return result;
		}

		// Build box half extents matching s&box's BodyBox
		float halfW = m_bodyRadius * 0.5f * radiusScale;
		float halfH = m_totalHeight * heightScale * 0.5f;
		float halfD = m_bodyRadius * 0.5f * radiusScale;

		// 8 corners of the box centered at `from`, with box bottom at from.y
		// s&box BodyBox: min=(−r*0.5*s, −r*0.5*s, 0), max=(r*0.5*s, r*0.5*s, height*hScale)
		// In rebox3d Y is up, so min.y=0 (feet), max.y=height*hScale (top)
		float boxMinY = 0.0f;
		float boxMaxY = m_totalHeight * heightScale;
		float boxCenterY = ( boxMinY + boxMaxY ) * 0.5f;

		r3Vec3 points[8];
		for ( int i = 0; i < 8; ++i )
		{
			float sx = ( i & 1 ) ? halfW : -halfW;
			float sy = ( i & 2 ) ? halfH : -halfH;
			float sz = ( i & 4 ) ? halfD : -halfD;
			points[i] = { sx, boxCenterY + sy, sz };
		}

		r3ShapeProxy proxy;
		proxy.points = points;
		proxy.count = 8;
		proxy.radius = 0.0f;

		ClosestShapeCastContext ctx = {};
		for ( int i = 0; i < m_ownShapeCount; ++i )
		{
			ctx.ignoreShapes[i] = m_ownShapes[i];
		}
		ctx.ignoreCount = m_ownShapeCount;
		ctx.closestFraction = 1.0f;
		ctx.hit = false;
		ctx.startedSolid = false;
		ctx.closestShape = r3_nullShapeId;

		r3QueryFilter filter = r3DefaultQueryFilter();
		r3World_CastShape( m_sample->m_worldId, from, &proxy, translation, filter,
						   ClosestShapeCastCallback, &ctx );

		result.startedSolid = ctx.startedSolid;
		if ( ctx.hit )
		{
			result.hit = true;
			result.fraction = ctx.closestFraction;
			result.normal = ctx.closestNormal;
			result.hitPoint = ctx.closestPoint;
			result.endPosition = from + ctx.closestFraction * translation;
		}

		return result;
	}

	bool IsStandableSurface( r3Vec3 normal ) const
	{
		float maxSlopeCos = cosf( m_maxSlopeAngle * R3_PI / 180.0f );
		return r3Dot( normal, r3Vec3_axisY ) >= maxSlopeCos;
	}

	// Get feet position from body center position
	r3Pos GetFeetPosition() const
	{
		r3Pos pos = r3Body_GetPosition( m_bodyId );
		return { pos.x, pos.y - m_totalHeight * 0.5f, pos.z };
	}

	// --- CategorizeGround: s&box-style box cast with radius shrinking ---
	void CategorizeGround()
	{
		r3Pos feet = GetFeetPosition();

		// s&box: from = WorldPosition + Up*4, to = WorldPosition + Down*2 (Source units)
		r3Pos from = { feet.x, feet.y + 4.0f * SRC, feet.z };
		r3Pos to = { feet.x, feet.y - 2.0f * SRC, feet.z };

		float radiusScale = 1.0f;
		TraceResult tr = TraceBody( from, to, radiusScale, 0.5f );

		// Shrink radius if started solid or hit non-standable surface
		while ( tr.startedSolid || ( tr.hit && !IsStandableSurface( tr.normal ) ) )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.7f )
			{
				UpdateGround( false, r3Vec3_axisY );
				DrawLine( from, to, MakeColor( r3_colorRed ) );
				return;
			}
			tr = TraceBody( from, to, radiusScale, 0.5f );
		}

		if ( !tr.startedSolid && tr.hit && IsStandableSurface( tr.normal ) &&
			 m_jumpCooldown <= 0.0f )
		{
			UpdateGround( true, tr.normal );
			DrawLine( from, tr.hitPoint, MakeColor( r3_colorGreen ) );
			DrawPoint( tr.hitPoint, 5.0f, MakeColor( r3_colorGreen ) );
		}
		else
		{
			UpdateGround( false, r3Vec3_axisY );
			DrawLine( from, to, MakeColor( r3_colorGray ) );
		}
	}

	void UpdateGround( bool onGround, r3Vec3 normal )
	{
		m_onGround = onGround;
		m_groundNormal = normal;
		if ( !onGround )
		{
			m_groundVelocity = r3Vec3_zero;
		}
	}

	// --- Reground / StickToGround: snap character to surface when on ground ---
	void Reground( float stepSize )
	{
		if ( !m_onGround )
		{
			return;
		}

		r3Pos pos = r3Body_GetPosition( m_bodyId );

		r3Pos from = { pos.x, pos.y + 0.05f, pos.z };
		r3Pos to = { pos.x, pos.y - stepSize, pos.z };

		float radiusScale = 1.0f;
		TraceResult tr = TraceBody( from, to, radiusScale, 0.5f );

		while ( tr.startedSolid )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.7f )
			{
				return;
			}
			tr = TraceBody( from, to, radiusScale, 0.5f );
		}

		if ( tr.hit )
		{
			r3Pos targetPos = { tr.endPosition.x, tr.endPosition.y + 0.01f, tr.endPosition.z };
			float deltaY = targetPos.y - pos.y;

			r3Quat rot = r3Body_GetRotation( m_bodyId );
			r3Body_SetTransform( m_bodyId, targetPos, rot );

			// If we moved upward, kill vertical velocity to prevent bouncing
			if ( deltaY > 0.01f )
			{
				r3Vec3 vel = r3Body_GetLinearVelocity( m_bodyId );
				vel.y = 0.0f;
				r3Body_SetLinearVelocity( m_bodyId, vel );
			}

			DrawLine( from, tr.endPosition, MakeColor( r3_colorCyan ) );
		}
	}

	// --- TryStep: 4-phase trace-based step-up algorithm ---
	// Returns true if a step was taken and m_stepPosition was set.
	bool TryStep( float maxStepHeight )
	{
		r3Pos pos = r3Body_GetPosition( m_bodyId );
		r3Vec3 vel = r3Body_GetLinearVelocity( m_bodyId );

		// Only step when on ground and moving
		if ( !m_onGround )
		{
			return false;
		}

		// Horizontal velocity direction
		r3Vec3 hVel = { vel.x, 0.0f, vel.z };
		float hSpeed = r3Length( hVel );
		if ( hSpeed < 0.01f )
		{
			return false;
		}
		r3Vec3 moveDir = { hVel.x / hSpeed, 0.0f, hVel.z / hSpeed };

		// Phase 1 — FORWARD: trace body forward in velocity direction
		// Start slightly behind (offset by skin)
		float forwardDist =
			hSpeed * ( 1.0f / 60.0f ) + m_bodyRadius; // one frame of movement + radius
		r3Pos forwardFrom = pos - m_skin * moveDir;
		r3Pos forwardTo = pos + forwardDist * moveDir;

		float radiusScale = 1.0f;
		TraceResult trForward = TraceBody( forwardFrom, forwardTo, radiusScale );

		while ( trForward.startedSolid )
		{
			radiusScale -= 0.1f;
			if ( radiusScale < 0.6f )
			{
				DrawLine( forwardFrom, forwardTo, MakeColor( r3_colorRed ) );
				return false;
			}
			trForward = TraceBody( forwardFrom, forwardTo, radiusScale );
		}

		if ( !trForward.hit )
		{
			// No obstacle ahead, no step needed
			return false;
		}

		DrawLine( forwardFrom, trForward.endPosition, MakeColor( r3_colorYellow ) );

		// Remaining velocity direction after hit
		r3Pos hitPos = trForward.endPosition;

		// Phase 2 — UP: trace straight up from hit position
		r3Pos upFrom = hitPos;
		r3Pos upTo = { hitPos.x, hitPos.y + maxStepHeight, hitPos.z };
		TraceResult trUp = TraceBody( upFrom, upTo, radiusScale );

		if ( trUp.startedSolid )
		{
			DrawLine( upFrom, upTo, MakeColor( r3_colorRed ) );
			return false;
		}

		r3Pos topPos = trUp.hit ? trUp.endPosition : upTo;
		float upDistance = topPos.y - upFrom.y;
		if ( upDistance < 0.005f )
		{
			// Too tight to step up
			DrawLine( upFrom, topPos, MakeColor( r3_colorRed ) );
			return false;
		}

		DrawLine( upFrom, topPos, MakeColor( r3_colorYellow ) );

		// Phase 3 — ACROSS: from top position, trace in move direction
		float acrossDist = forwardDist * ( 1.0f - trForward.fraction ) + m_bodyRadius * 0.5f;
		r3Pos acrossFrom = topPos;
		r3Pos acrossTo = topPos + acrossDist * moveDir;
		TraceResult trAcross = TraceBody( acrossFrom, acrossTo, radiusScale );

		if ( trAcross.startedSolid )
		{
			DrawLine( acrossFrom, acrossTo, MakeColor( r3_colorRed ) );
			return false;
		}

		r3Pos acrossPos = trAcross.hit ? trAcross.endPosition : acrossTo;
		DrawLine( acrossFrom, acrossPos, MakeColor( r3_colorYellow ) );

		// Phase 4 — DOWN: from across position, trace straight down
		r3Pos downFrom = acrossPos;
		r3Pos downTo = { acrossPos.x, acrossPos.y - maxStepHeight, acrossPos.z };
		TraceResult trDown = TraceBody( downFrom, downTo, radiusScale );

		if ( !trDown.hit )
		{
			DrawLine( downFrom, downTo, MakeColor( r3_colorRed ) );
			return false;
		}

		if ( !IsStandableSurface( trDown.normal ) )
		{
			DrawLine( downFrom, trDown.endPosition, MakeColor( r3_colorRed ) );
			return false;
		}

		// Check we actually stepped up (not just laterally)
		float stepHeight = trDown.endPosition.y - pos.y;
		if ( stepHeight < 0.01f )
		{
			return false;
		}

		DrawLine( downFrom, trDown.endPosition, MakeColor( r3_colorYellow ) );
		DrawPoint( trDown.endPosition, 8.0f, MakeColor( r3_colorYellow ) );

		// Teleport body to step position
		r3Pos stepPos = { trDown.endPosition.x, trDown.endPosition.y + 0.01f,
						  trDown.endPosition.z };
		r3Quat rot = r3Body_GetRotation( m_bodyId );
		r3Body_SetTransform( m_bodyId, stepPos, rot );

		// Kill vertical velocity, scale horizontal by 0.9
		r3Vec3 newVel = r3Body_GetLinearVelocity( m_bodyId );
		newVel.x *= 0.9f;
		newVel.y = 0.0f;
		newVel.z *= 0.9f;
		r3Body_SetLinearVelocity( m_bodyId, newVel );

		m_stepPosition = stepPos;
		return true;
	}

	void RestoreStep()
	{
		if ( !m_didStep )
		{
			return;
		}

		// After physics, restore to step position to prevent double-velocity
		r3Quat rot = r3Body_GetRotation( m_bodyId );
		r3Body_SetTransform( m_bodyId, m_stepPosition, rot );
		m_didStep = false;
	}

	// --- AddClamped: add vector but cap the addition's magnitude ---
	static r3Vec3 AddClamped( r3Vec3 current, r3Vec3 add, float maxAddLength )
	{
		float addLen = r3Length( add );
		if ( addLen > maxAddLength && addLen > 0.0f )
		{
			add = ( maxAddLength / addLen ) * add;
		}
		return current + add;
	}

	// --- UpdateMassCenter: s&box formula ---
	void UpdateMassCenter( float wishSpeed )
	{
		r3MassData massData = r3Body_GetMassData( m_bodyId );
		float halfHeight = m_totalHeight * 0.5f;

		if ( m_onGround )
		{
			// s&box: massCenter = clamp(WishSpeed, 0, halfHeight)
			float centerOffset = r3ClampFloat( wishSpeed, 0.0f, halfHeight );
			massData.center = { 0.0f, centerOffset - halfHeight, 0.0f };
		}
		else
		{
			massData.center = { 0.0f, 0.0f, 0.0f };
		}

		r3Body_SetMassData( m_bodyId, massData );
	}

	// --- UpdateBody: set friction, gravity, damping per s&box ---
	void UpdateBody( r3Vec3 wishVelocity )
	{
		float wishLen = r3Length( wishVelocity );
		r3Vec3 vel = r3Body_GetLinearVelocity( m_bodyId );
		float velLen = r3Length( vel );

		// Feet friction — s&box: wantsBrakes when wish < 5 Source/s or wish < vel * 0.9
		float feetFriction = 0.0f;
		if ( m_onGround )
		{
			bool wantsBrakes = wishLen < ( 5.0f * SRC ) || wishLen < velLen * 0.9f;
			if ( wantsBrakes )
			{
				// s&box: 1 + 100 * BrakePower * GroundFriction = 1 + 100 * 0.2 * 0.6 = 13.0
				feetFriction = 1.0f + 100.0f * m_brakePower * m_surfaceFriction;
			}
		}
		r3Shape_SetFriction( m_feetBoxId, feetFriction );

		// Mass center
		UpdateMassCenter( wishLen );

		// Gravity: s&box disables gravity when stationary on stable ground
		// s&box: wantsGravity if !onGround || velocity > 1 Source/s || groundVel > 1 Source/s
		bool wantsGravity = false;
		if ( !m_onGround )
			wantsGravity = true;
		if ( velLen > ( 1.0f * SRC ) )
			wantsGravity = true;
		if ( r3Length( m_groundVelocity ) > ( 1.0f * SRC ) )
			wantsGravity = true;
		r3Body_SetGravityScale( m_bodyId, wantsGravity ? ( m_characterGravity / 10.0f ) : 0.0f );

		// Linear damping — s&box: brakes when wish < 1 unit/s && groundVel < 1 unit/s
		bool wantsDamping =
			m_onGround && wishLen < ( 1.0f * SRC ) && r3Length( m_groundVelocity ) < ( 1.0f * SRC );
		r3Body_SetLinearDamping( m_bodyId, wantsDamping ? 10.0f * m_brakePower : m_airFriction );
	}

	// --- AddVelocity: s&box's MoveMode.Walk velocity model ---
	void AddVelocity( r3Vec3 wishVelocity )
	{
		// Walk mode strips vertical component
		r3Vec3 wish = { wishVelocity.x, 0.0f, wishVelocity.z };
		float wishLen = r3Length( wish );
		if ( wishLen < 0.001f )
		{
			return;
		}

		float groundFrictionFactor = 0.25f + m_surfaceFriction * 10.0f;
		r3Vec3 vel = r3Body_GetLinearVelocity( m_bodyId );
		float savedY = vel.y;

		r3Vec3 velocity = vel - m_groundVelocity;
		float speed = r3Length( velocity );
		float maxSpeed = r3MaxFloat( wishLen, speed );

		if ( m_onGround )
		{
			float amount = 1.0f * groundFrictionFactor;
			velocity = AddClamped( velocity, amount * wish, wishLen * amount );
		}
		else
		{
			float amount = 0.05f;
			velocity = AddClamped( velocity, amount * wish, wishLen );
		}

		// Cap at max speed
		float newSpeed = r3Length( velocity );
		if ( newSpeed > maxSpeed && newSpeed > 0.0f )
		{
			velocity = ( maxSpeed / newSpeed ) * velocity;
		}

		velocity = velocity + m_groundVelocity;
		if ( m_onGround )
		{
			velocity.y = savedY;
		}

		r3Body_SetLinearVelocity( m_bodyId, velocity );
	}

	// --- PreStep: UpdateBody + AddVelocity + TryStep ---
	void PreStep( float timeStep, r3Vec3 forward, r3Vec3 right, r3Vec2 throttle )
	{
		if ( m_jumpCooldown > 0.0f )
		{
			m_jumpCooldown -= timeStep;
		}

		// Compute wish velocity from input
		float maxSpeed = m_sprint ? m_runSpeed : m_walkSpeed;
		r3Vec3 wishVelocity = maxSpeed * throttle.x * forward + maxSpeed * throttle.y * right;
		float wishSpeed = r3Length( wishVelocity );
		if ( wishSpeed > maxSpeed )
		{
			wishVelocity = ( maxSpeed / wishSpeed ) * wishVelocity;
		}
		m_lastWishVelocity = wishVelocity;

		// 1. UpdateBody — set friction, mass center, gravity, damping
		UpdateBody( wishVelocity );

		// 2. AddVelocity — apply wish velocity (s&box model)
		AddVelocity( wishVelocity );

		// 3. TryStep — 4-phase step-up
		m_didStep = TryStep( m_stepUpHeight );

		m_massCenterWorld = r3Body_GetWorldCenter( m_bodyId );
	}

	// --- PostStep: RestoreStep + Reground + CategorizeGround ---
	void PostStep( float timeStep )
	{
		// 1. RestoreStep — teleport back to step position if we stepped
		RestoreStep();

		// 2. Reground / StickToGround
		Reground( m_stepDownHeight );

		// 3. CategorizeGround
		CategorizeGround();
	}

	void Jump()
	{
		if ( m_onGround && m_jumpCooldown <= 0.0f )
		{
			r3Vec3 velocity = r3Body_GetLinearVelocity( m_bodyId );
			velocity.y = m_jumpSpeed;
			r3Body_SetLinearVelocity( m_bodyId, velocity );
			m_onGround = false;
			m_jumpCooldown = m_jumpCooldownTime;
		}
	}

	void Step( float timeStep, r3Vec3 forward, r3Vec3 right, r3Vec2 throttle )
	{
		PreStep( timeStep, forward, right, throttle );
	}

	void LateStep( float timeStep )
	{
		PostStep( timeStep );
	}

	void DrawDebug() const
	{
		r3Pos pos = r3Body_GetPosition( m_bodyId );
		r3Vec3 vel = r3Body_GetLinearVelocity( m_bodyId );

		// Draw velocity vector (purple)
		DrawLine( pos, r3OffsetPos( pos, vel ), MakeColor( r3_colorPurple ) );

		// Draw wish velocity (orange)
		DrawLine( pos, r3OffsetPos( pos, m_lastWishVelocity ), MakeColor( r3_colorOrange ) );

		// Draw mass center (yellow dot)
		DrawPoint( m_massCenterWorld, 8.0f, MakeColor( r3_colorYellow ) );

		// Draw ground indicator
		if ( m_onGround )
		{
			r3Pos bottom = { pos.x, pos.y - m_totalHeight * 0.5f, pos.z };
			DrawLine( bottom, r3OffsetPos( bottom, 0.3f * m_groundNormal ),
					  MakeColor( r3_colorGreen ) );
		}
	}
};

class RigidBodyCharacter : public Sample
{
public:
	explicit RigidBodyCharacter( SampleContext* context )
		: Sample( context )
	{
		r3Pos startPosition = { 7.5f, 2.0f, 9.0f };

		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 5.0f, startPosition );
		}

		m_character.Initialize( this, startPosition );

		// --- Main level mesh (test_map01) ---
		{
			m_levelMesh =
				CreateMeshData( "data/meshes/test_map01.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();

			if ( m_levelMesh != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_levelMesh, r3Vec3_one );
			}
		}

		// --- Stairs mesh ---
		{
			m_stairs = CreateMeshData( "data/meshes/stairs.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -10.0f, 0.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( m_stairs != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_stairs, { 0.75f, 0.75f, -1.5f } );
			}
		}

		// --- High-poly building mesh ---
		{
			m_building =
				CreateMeshData( "data/meshes/building.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -5.0f, 0.0f, -10.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( m_building != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_building, r3Vec3_one );
			}
		}

		// --- Voxel meshes (dense tri terrain) ---
		{
			m_voxel01 =
				CreateMeshData( "data/meshes/voxel_mesh_01.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 10.0f, 0.0f, -10.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( m_voxel01 != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_voxel01, r3Vec3_one );
			}
		}
		{
			m_voxel02 =
				CreateMeshData( "data/meshes/voxel_mesh_02.obj", 1.0f, false, false, true, true );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 10.0f, 0.0f, 10.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( m_voxel02 != nullptr )
			{
				r3CreateMeshShape( body, &shapeDef, m_voxel02, r3Vec3_one );
			}
		}

		// --- Height field terrain ---
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 20.0f, 0.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			m_heightField = r3CreateWave( 50.0f, 50.0f, r3Vec3_one, 0.02f, 0.04f, true );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		// --- Hull obstacles on top of mesh level ---
		r3ShapeDef hullShapeDef = r3DefaultShapeDef();
		hullShapeDef.baseMaterial.friction = 0.6f;

		// Ramp (tilted box)
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 6.0f, 1.0f, 4.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, -20.0f * R3_DEG_TO_RAD );
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorOliveDrab;
			r3BoxHull box = r3MakeBoxHull( 3.0f, 0.15f, 1.5f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Steep ramp (too steep to stand on)
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 6.0f, 2.0f, -4.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, -50.0f * R3_DEG_TO_RAD );
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorIndianRed;
			r3BoxHull box = r3MakeBoxHull( 2.5f, 0.15f, 1.5f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Elevated platforms with gaps
		for ( int i = 0; i < 3; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -4.0f + 3.5f * i, 1.2f, -5.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorSlateGray;
			r3BoxHull box = r3MakeBoxHull( 1.2f, 0.15f, 1.2f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Step-height test (increasing lip heights)
		for ( int i = 0; i < 5; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			float lipHeight = 0.05f + 0.08f * i;
			bodyDef.position = { -8.0f, lipHeight, -1.0f + 2.0f * i };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorCornflowerBlue;
			r3BoxHull box = r3MakeBoxHull( 1.0f, lipHeight, 0.6f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Wall
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 1.5f, 10.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorDarkSlateGray;
			r3BoxHull box = r3MakeBoxHull( 4.0f, 1.5f, 0.2f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Dynamic boxes to push around
		for ( int i = 0; i < 3; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 3.0f + 1.5f * i, 0.5f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorGold;
			r3BoxHull box = r3MakeBoxHull( 0.4f, 0.4f, 0.4f );
			r3CreateHullShape( body, &hullShapeDef, &box.base );
		}

		// Dynamic sphere
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -3.0f, 1.0f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			hullShapeDef.baseMaterial.customColor = r3_colorOrange;
			r3Sphere sphere = { r3Vec3_zero, 0.5f };
			r3CreateSphereShape( body, &hullShapeDef, &sphere );
		}

		m_camera->m_thirdPerson = true;
		m_showDebug = true;
		sapp_lock_mouse( true );
	}

	~RigidBodyCharacter() override
	{
		m_camera->m_thirdPerson = false;
		sapp_lock_mouse( false );
		DestroyMeshData( m_levelMesh );
		DestroyMeshData( m_stairs );
		DestroyMeshData( m_building );
		DestroyMeshData( m_voxel01 );
		DestroyMeshData( m_voxel02 );
		r3DestroyHeightField( m_heightField );
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == KEY_T && action == ACTION_PRESS )
		{
			ToggleThirdPerson();
		}

		if ( key == KEY_V && action == ACTION_PRESS )
		{
			m_showDebug = !m_showDebug;
		}
	}

	void Step() override
	{
		float hertz = m_context->hertz;
		float timeStep = hertz > 0.0f ? 1.0f / hertz : 0.0f;

		// Read input
		r3Vec2 throttle = { 0.0f, 0.0f };
		r3Vec3 forward = -m_camera->GetForward();
		r3Vec3 right = m_camera->GetRight();
		forward.y = 0.0f;

		// Normalize forward to horizontal plane
		float forwardLen = r3Length( forward );
		if ( forwardLen > 0.001f )
		{
			forward *= 1.0f / forwardLen;
		}

		if ( m_camera->m_thirdPerson )
		{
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

			if ( IsKeyDown( KEY_SPACE ) )
			{
				m_character.Jump();
			}

			m_character.m_sprint = m_character.m_onGround && IsKeyDown( KEY_LEFT_SHIFT );
		}

		// Pre-step: manipulate velocity before physics
		m_character.Step( timeStep, forward, right, throttle );

		// Run physics
		Sample::Step();

		// Post-step: re-categorize ground and apply corrections
		m_character.LateStep( timeStep );

		// Follow the character with the camera.
		r3Pos charPos = r3Body_GetPosition( m_character.m_bodyId );
		r3Pos pos = charPos;
		if ( m_camera->m_thirdPerson )
		{
			m_camera->m_pivot = charPos;
			m_camera->UpdateTransform();

			// Keep the eye from clipping through geometry. Cast from the character toward the eye
			// and, on a hit, shorten the boom for this frame only. Restoring the radius lets the
			// next frame start from the user's chosen distance instead of ratcheting inward.
			float cameraRadius = 0.15f;
			r3Vec3 translation = r3SubPos( m_camera->m_worldEye, charPos );
			float desiredDist = r3Length( translation );

			if ( desiredDist > 0.01f )
			{
				r3QueryFilter filter = r3DefaultQueryFilter();
				r3RayResult rayResult =
					r3World_CastRayClosest( m_worldId, charPos, translation, filter );

				if ( rayResult.hit )
				{
					float clampedDist = rayResult.fraction * desiredDist - cameraRadius;
					if ( clampedDist < 0.1f )
						clampedDist = 0.1f;

					float savedRadius = m_camera->m_radius;
					m_camera->m_radius = r3MinFloat( savedRadius, clampedDist );
					m_camera->UpdateTransform();
					m_camera->m_radius = savedRadius;
				}
			}
		}

		// Latch the draw origin to the followed eye so the debug overlays demote against the same
		// point the view renders from.
		SetDrawOrigin( m_camera->DrawOrigin() );

		// Debug visualization
		if ( m_showDebug )
		{
			m_character.DrawDebug();
		}

		// HUD text
		r3Vec3 vel = r3Body_GetLinearVelocity( m_character.m_bodyId );
		float speed = sqrtf( vel.x * vel.x + vel.z * vel.z );
		DrawTextLine( "Rigid Body Character (s&box-style)" );
		DrawTextLine( "position: %.2f %.2f %.2f", pos.x, pos.y, pos.z );
		DrawTextLine( "velocity: %.2f %.2f %.2f (horizontal: %.2f)", vel.x, vel.y, vel.z, speed );
		DrawTextLine( "on ground: %s | sprint: %s", m_character.m_onGround ? "yes" : "no",
					  m_character.m_sprint ? "yes" : "no" );
		DrawTextLine( "WASD=move Space=jump Shift=sprint T=camera V=debug" );
	}

	void Render() override
	{
		Sample::Render();
		DrawAxes( { { 0.0f, 0.0f, 0.02f }, r3Quat_identity }, 2.0f );
	}

	bool DrawControls() override
	{
		bool thirdPerson = m_camera->m_thirdPerson;
		if ( ImGui::Checkbox( "Third Person (T)", &thirdPerson ) )
		{
			ToggleThirdPerson();
		}

		ImGui::Checkbox( "Debug (V)", &m_showDebug );

		ImGui::Separator();
		ImGui::Text( "Ground: %s", m_character.m_onGround ? "YES" : "NO" );

		r3Vec3 vel = r3Body_GetLinearVelocity( m_character.m_bodyId );
		float hSpeed = sqrtf( vel.x * vel.x + vel.z * vel.z );
		ImGui::Text( "Speed: %.2f m/s", hSpeed );
		ImGui::Text( "Vertical: %.2f m/s", vel.y );

		r3Pos mc = m_character.m_massCenterWorld;
		r3Pos pos = r3Body_GetPosition( m_character.m_bodyId );
		ImGui::Text( "Mass center offset: %.2f", mc.y - pos.y );

		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RigidBodyCharacter( context );
	}

	RigidbodyCharacter m_character;
	r3MeshData* m_levelMesh;
	r3MeshData* m_stairs;
	r3MeshData* m_building;
	r3MeshData* m_voxel01;
	r3MeshData* m_voxel02;
	r3HeightFieldData* m_heightField;
	bool m_showDebug;
};

static int sampleRBCharacter =
	RegisterSample( "Character", "Rigid Body", RigidBodyCharacter::Create );
