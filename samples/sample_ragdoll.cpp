// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/draw.h"
#include "human.h"
#include "imgui.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

class RagdollOnBox : public Sample
{
public:
	explicit RagdollOnBox( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, r3Pos_zero );
		}

		AddGroundBox( 20.0f );

		m_jointFrictionTorque = 5.0f;
		m_jointHertz = 1.0f;
		m_jointDampingRatio = 0.7f;

		m_human = {};

		Spawn();
	}

	void Spawn()
	{
		CreateHuman( &m_human, m_worldId, { 0.0f, 2.0f, 0.0f }, m_jointFrictionTorque, m_jointHertz, m_jointDampingRatio, 1,
					 nullptr, false );
		// Human_ApplyRandomAngularImpulse( &m_human, 10.0f );
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		if ( ImGui::SliderFloat( "Joint Friction", &m_jointFrictionTorque, 0.0f, 20.0f, "%3.0f" ) )
		{
			Human_SetJointFrictionTorque( &m_human, m_jointFrictionTorque );
		}

		if ( ImGui::SliderFloat( "Hertz", &m_jointHertz, 0.0f, 20.0f, "%3.1f" ) )
		{
			Human_SetJointSpringHertz( &m_human, m_jointHertz );
		}

		if ( ImGui::SliderFloat( "Damping", &m_jointDampingRatio, 0.0f, 4.0f, "%3.1f" ) )
		{
			Human_SetJointDampingRatio( &m_human, m_jointDampingRatio );
		}

		if ( ImGui::Button( "Respawn" ) )
		{
			DestroyHuman( &m_human );
			Spawn();
		}
		ImGui::PopItemWidth();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollOnBox( context );
	}

	Human m_human;
	float m_jointFrictionTorque;
	float m_jointHertz;
	float m_jointDampingRatio;
};

static int sampleRagdollOnBox = RegisterSample( "Ragdoll", "Box", RagdollOnBox::Create );

class RagdollOnMesh : public Sample
{
public:
	explicit RagdollOnMesh( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, r3Pos_zero );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			m_groundId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			m_groundMesh = r3CreateGridMesh( 20, 20, 2.0f, 2, true );
			r3CreateMeshShape( m_groundId, &shapeDef, m_groundMesh, r3Vec3_one );
		}

		{
			r3Transform transform;
			transform.p = { 0.0f, 5.0f, -20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 0.0f, 5.0f, 20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { -20.0f, 5.0f, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 20.0f, 5.0f, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		m_jointFrictionTorque = 5.0f;
		m_jointHertz = 2.0f;
		m_jointDampingRatio = 0.7f;

		m_human = {};

		Spawn();
	}

	~RagdollOnMesh() override
	{
		r3DestroyMesh( m_groundMesh );
	}

	void Spawn()
	{
		CreateHuman( &m_human, m_worldId, { 0.0f, 1.0f, 0.0f }, m_jointFrictionTorque, m_jointHertz, m_jointDampingRatio, 1,
					 nullptr, false );
		// Human_AlignSpring( &m_human, m_worldId, m_groundId, 25.0f, 1.0f );
		//  Human_ApplyRandomAngularImpulse( &m_human, 10.0f );
		// r3Body_SetType( m_human.bones[bone_thigh_l].bodyId, r3_kinematicBody );
		// r3Body_SetType( m_human.bones[bone_thigh_r].bodyId, r3_kinematicBody );
		// r3Body_SetType( m_human.bones[bone_pelvis].bodyId, r3_kinematicBody );
		// Human_CreateMotorAnchors( &m_human, m_worldId );
		Human_CreateParallelAnchors( &m_human, m_worldId );
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		if ( ImGui::SliderFloat( "Joint Friction", &m_jointFrictionTorque, 0.0f, 20.0f, "%3.0f" ) )
		{
			Human_SetJointFrictionTorque( &m_human, m_jointFrictionTorque );
		}

		if ( ImGui::SliderFloat( "Hertz", &m_jointHertz, 0.0f, 20.0f, "%3.1f" ) )
		{
			Human_SetJointSpringHertz( &m_human, m_jointHertz );
		}

		if ( ImGui::SliderFloat( "Damping", &m_jointDampingRatio, 0.0f, 4.0f, "%3.1f" ) )
		{
			Human_SetJointDampingRatio( &m_human, m_jointDampingRatio );
		}

		if ( ImGui::Button( "Respawn" ) )
		{
			DestroyHuman( &m_human );
			Spawn();
		}
		ImGui::PopItemWidth();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollOnMesh( context );
	}

	r3MeshData* m_groundMesh;
	r3BodyId m_groundId;
	Human m_human;
	float m_jointFrictionTorque;
	float m_jointHertz;
	float m_jointDampingRatio;
};

static int sampleRagdollMesh = RegisterSample( "Ragdoll", "Mesh", RagdollOnMesh::Create );

class RagdollPile : public Sample
{
public:
	explicit RagdollPile( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 180.0f, 30.0f, 20.0f, r3Pos_zero );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		m_groundMesh = r3CreateGridMesh( 20, 20, 1.0f, 1, true );
		r3CreateMeshShape( groundId, &shapeDef, m_groundMesh, r3Vec3_one );

		g_randomSeed = 42;
		float a = 0.1f * m_count;
		r3Vec3 lower = { -a, -a, -a };
		r3Vec3 upper = { a, a, a };
		for ( int i = 0; i < m_count; ++i )
		{
			r3Vec3 offset = RandomVec3( lower, upper );
			r3Pos position = { offset.x, 2.0f, offset.z };
			float torque = 10.0f;
			float hertz = 0.5f;
			float damping = 0.7f;
			int groupIndex = i;
			void* userData = nullptr;
			bool colorize = false;
			CreateHuman( m_humans + i, m_worldId, position, torque, hertz, damping, groupIndex, userData, colorize );
		}
	}

	~RagdollPile() override
	{
		r3DestroyMesh( m_groundMesh );
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollPile( context );
	}

	static constexpr int m_count = m_isDebug ? 8 : 20;
	r3MeshData* m_groundMesh;
	Human m_humans[m_count] = {};
};

static int sampleRagdollPile = RegisterSample( "Ragdoll", "Pile", RagdollPile::Create );

class RagdollIncline : public Sample
{
public:
	explicit RagdollIncline( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -20.0f, 30.0f, 25.0f, r3Pos_zero );
		}

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		m_groundMesh = r3CreateGridMesh( 4, 4, 2.0f, 1, true );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -10.0f, 2.0f, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, -0.2f * R3_PI );
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateMeshShape( groundId, &shapeDef, m_groundMesh, r3Vec3_one );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 0.0f, 0.0f };
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
			r3Vec3 scale = { 4.0f, 4.0f, 4.0f };
			r3CreateMeshShape( groundId, &shapeDef, m_groundMesh, scale );
		}

		m_human = {};
		r3Pos position = { -12.0f, 6.0f, 0.0f };
		float torque = 10.0f;
		float hertz = 2.0f;
		float damping = 0.7f;
		int groupIndex = 1;
		void* userData = nullptr;
		bool colorize = false;
		CreateHuman( &m_human, m_worldId, position, torque, hertz, damping, groupIndex, userData, colorize );
		m_time = 0.0f;
		m_motorized = true;
	}

	~RagdollIncline() override
	{
		r3DestroyMesh( m_groundMesh );
	}

	void Step() override
	{
		if ( m_time > 2.0f && m_motorized == true )
		{
			Human_SetJointFrictionTorque( &m_human, 0.5f );
			Human_SetJointSpringHertz( &m_human, 0.5f );
			m_motorized = false;
		}

		m_time += m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new RagdollIncline( context );
	}

	r3MeshData* m_groundMesh;
	Human m_human;
	float m_time;
	bool m_motorized;
};

static int sampleRagdollIncline = RegisterSample( "Ragdoll", "Incline", RagdollIncline::Create );

#if 0
class RagdollPose : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new RagdollPose( context );
	}

	explicit RagdollPose( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 6.0f, r3Vec3_zero );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 0.0f, 0.0f };
		// bodyDef.rotation = r3Rotation(R3_VEC3_AXIS_Y, 0.25f * R3_PI);
		r3BodyId groundId = m_worldId->CreateBody( &bodyDef );
		m_ground = r3CreateGrid( 4, 2.0f, 0.0f );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		groundId->AddMesh( &shapeDef, m_ground );

		r3HullData* Hull = r3CreateOffsetBox( { { -3.0f, 0.5f, 0.0f }, r3Quat_identity }, { 0.25f, 0.5f, 3.0f } );
		groundId->AddHull( &shapeDef, Hull );
		r3DestroyHull( Hull );

		m_motorized = false;
		m_motorHertz = 1.0f;
		m_human.Spawn( m_worldId, { 0.0f, 0.1f, 0.0f }, m_motorHertz, m_motorized );

		m_poseControl = true;
		m_poseHertz = 2.0f;
		m_human.EnablePoseControl( m_worldId, m_poseHertz, m_poseControl );

		m_time = 0.0f;

		{
			r3HullData* Cylinder = r3CreateCylinder( 0.5f, 0.5f, 0.0f, 16 );
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 3.0f, 0.5f, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( R3_VEC3_AXIS_Z, 0.5f * R3_PI );
			r3BodyId Body = m_worldId->CreateBody( &bodyDef );
			Body->AddHull( &shapeDef, Cylinder );
			r3DestroyHull( Cylinder );
		}

		m_angle = 0.0f;
		m_angularVelocity = 0.0f;
	}

	~RagdollPose() override
	{
		r3DestroyMesh( m_ground );
	}

	void OnRenderUI( GLFWwindow* ) override
	{
		ImGui::SetNextWindowPos( ImVec2( 10.0f, 600.0f ) );
		ImGui::SetNextWindowSize( ImVec2( 260.0f, 160.0f ) );
		ImGui::Begin( "Pose", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize );

		if ( ImGui::Checkbox( "motors", &m_motorized ) )
		{
			m_human.EnableMotors( m_motorized );
			m_human.AdjustMotors( m_motorHertz );
		}

		if ( ImGui::SliderFloat( "motor hertz", &m_motorHertz, 0.01f, 20.0f, "%.2f" ) )
		{
			m_human.AdjustMotors( m_motorHertz );
		}

		if ( ImGui::Checkbox( "pose", &m_poseControl ) )
		{
			m_human.EnablePoseControl( m_worldId, m_poseHertz, m_poseControl );
		}

		if ( ImGui::SliderFloat( "pose hertz", &m_poseHertz, 0.01f, 8.0f, "%.2f" ) )
		{
			m_human.AdjustPoseControl( m_poseHertz );
		}

		ImGui::SliderFloat( "omega", &m_angularVelocity, 0.0f, 8.0f, "%.1f" );

		ImGui::End();
	}

	void OnUpdate() override
	{
		float timeStep = 1.0f / m_context->Settings.Frequency;
		m_time += timeStep;

		if ( m_poseControl )
		{
			r3Transform transform = m_human.m_rootBody->GetTransform();
			transform.p.x = 4.0f * sinf( 0.5f * m_time );
			transform.p.y = 0.5f * ( cosf( 1.0f * m_time + R3_PI ) + 1.0f );
			m_angle += m_angularVelocity * timeStep;
			transform.q = r3MakeQuatFromAxisAngle( R3_VEC3_AXIS_Y, m_angle );
			m_human.DriveBase( transform, timeStep );
		}

		// transform = mHuman.m_bones[0].poseJoint->GetRelativeTransform();
		// transform.Translation.Y = 0.5f * ( cosf( 1.0f * mTime + R3_PI ) + 1.0f );
		// mHuman.m_bones[0].poseJoint->SetRelativeTransform( transform );

		Sample::OnUpdate();
	}

	r3MeshData* m_ground;
	Human m_human;
	float m_time;
	float m_motorHertz;
	float m_poseHertz;
	float m_angle;
	float m_angularVelocity;
	bool m_motorized;
	bool m_poseControl;
};

static int sampleRagodllPose = RegisterSample( "Ragdoll", "Pose", RagdollPose::Create );
#endif
