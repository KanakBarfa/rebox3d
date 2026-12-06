// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "human.h"
#include "imgui.h"
#include "mesh_loader.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

class InclinedPlane : public Sample
{
public:
	explicit InclinedPlane( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -55.0f, 30.0f, 60.0f, { 0.0f, 7.5f, 0.0f } );
		}

		AddGroundBox( 50.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 7.5f, -5.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( { 1.0f, 0.0f, 0.0f }, 40.0f * R3_DEG_TO_RAD );
		r3BodyId planeBody = r3CreateBody( m_worldId, &bodyDef );
		r3BoxHull planeBox = r3MakeBoxHull( 16.0f, 0.5f, 10.0f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 1.0f;
		r3CreateHullShape( planeBody, &shapeDef, &planeBox.base );

		r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
		bodyDef.type = r3_dynamicBody;
		for ( int index = 0; index < m_boxCount; ++index )
		{
			bodyDef.position = { -10.0f + 5.0f * index, 14.25f, -10.6f };
			r3BodyId boxBody = r3CreateBody( m_worldId, &bodyDef );
			shapeDef.baseMaterial.friction = ( index + 1 ) * ( index + 1 ) * 0.04f;
			r3CreateHullShape( boxBody, &shapeDef, &box.base );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new InclinedPlane( context );
	}

	static constexpr int m_boxCount = 5;
};

static int sampleInclinedPlane = RegisterSample( "Shapes", "Inclined Plane", InclinedPlane::Create );

class RollingResistance : public Sample
{
public:
	explicit RollingResistance( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -140.0f, 17.0f, 60.0f, { 0.0f, 7.5f, 0.0f } );
		}

		AddGroundBox( 80.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		bodyDef.position = { 0.0f, 2.0f, -20.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( { 1.0f, 0.0f, 0.0f }, 10.0f * R3_DEG_TO_RAD );
		r3BodyId planeBody = r3CreateBody( m_worldId, &bodyDef );

		r3BoxHull plane = r3MakeBoxHull( 32.0f, 0.5f, 15.0f );
		r3CreateHullShape( planeBody, &shapeDef, &plane.base );

		r3Sphere sphere = { r3Vec3_zero, 1.0f };
		bodyDef.type = r3_dynamicBody;
		for ( int index = 0; index < m_count; ++index )
		{
			bodyDef.position = { -25.0f + 5.0f * index, 8.0f, -24.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			shapeDef.baseMaterial.rollingResistance = 0.05f * index;
			r3CreateSphereShape( body, &shapeDef, &sphere );
		}

		r3Capsule capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.5f };
		bodyDef.type = r3_dynamicBody;
		for ( int index = 0; index < m_count; ++index )
		{
			bodyDef.position = { 2.0f + 5.0f * index, 8.0f, -24.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			shapeDef.baseMaterial.rollingResistance = 0.05f * index;
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}
	}

	static constexpr int m_count = 5;

	static Sample* Create( SampleContext* context )
	{
		return new RollingResistance( context );
	}
};

static int sampleRollingResistance = RegisterSample( "Shapes", "Rolling Resistance", RollingResistance::Create );

class HighResistance : public Sample
{
public:
	explicit HighResistance( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 5.0f, 40.0f, { 0.0f, 7.5f, 0.0f } );
		}

		AddGroundBox( 50.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		r3Capsule capsule = { { 0.0f, -1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.5f };
		bodyDef.type = r3_dynamicBody;
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, R3_DEG_TO_RAD * 30.0f );
		for ( int index = 0; index < m_count; ++index )
		{
			bodyDef.position = { -22.0f + 5.0f * index, 1.5f, 0.0f };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

			shapeDef.baseMaterial.rollingResistance = 0.2f * index;
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new HighResistance( context );
	}

	static constexpr int m_count = 10;
};

static int sampleHighResistance = RegisterSample( "Shapes", "High Resistance", HighResistance::Create );

class IsotropicFriction : public Sample
{
public:
	explicit IsotropicFriction( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 150.0f, r3Pos_zero );
		}

		AddGroundBox( 100.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BoxHull box = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
		bodyDef.type = r3_dynamicBody;
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 0.6f;
		for ( int index = 0; index < m_boxCount; ++index )
		{
			float alpha = R3_PI / 16.0f * index;
			r3CosSin cs = r3ComputeCosSin( alpha );
			r3Pos position = { 15.0f * cs.cosine, 1.0f, 15.0f * cs.sine };
			r3Quat orientation = r3MakeQuatFromAxisAngle( { 0.0f, 1.0f, 0.0f }, -alpha );
			r3Vec3 velocity = { 25.0f * cs.cosine, 0.0f, 25.0f * cs.sine };

			bodyDef.position = position;
			bodyDef.rotation = orientation;
			bodyDef.linearVelocity = velocity;
			r3BodyId boxBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( boxBody, &shapeDef, &box.base );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new IsotropicFriction( context );
	}

	static constexpr int m_boxCount = 32;
};

static int sampleIsotropicFriction = RegisterSample( "Shapes", "Isotropic Friction", IsotropicFriction::Create );

// todo what is the point of this?
class SlideTwist : public Sample
{
public:
	explicit SlideTwist( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -30.0f, 17.0f, 30.0f, { 0.0f, 5.0f, 0.0f } );
		}

		AddGroundBox( 50.0f );

		r3Quat orientation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 20.0f * R3_DEG_TO_RAD );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.friction = 1.0f;

		bodyDef.position = { 0.0f, 4.0f, 0.0f };
		bodyDef.rotation = orientation;
		r3BodyId planeBody = r3CreateBody( m_worldId, &bodyDef );

		r3BoxHull plane = r3MakeBoxHull( 10.0f, 0.5f, 10.0f );
		shapeDef.baseMaterial.friction = 0.6f;
		r3CreateHullShape( planeBody, &shapeDef, &plane.base );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 5.0f, 0.0f };
		bodyDef.rotation = orientation;
		bodyDef.angularVelocity = 25.0f * r3RotateVector( orientation, r3Vec3_axisY );
		r3BodyId boxBody = r3CreateBody( m_worldId, &bodyDef );
		r3BoxHull mBox = r3MakeBoxHull( 1.0f, 0.5f, 1.0f );
		shapeDef.baseMaterial.friction = 0.3f;
		r3CreateHullShape( boxBody, &shapeDef, &mBox.base );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SlideTwist( context );
	}
};

static int sampleSlideTwist = RegisterSample( "Shapes", "Slide Twist", SlideTwist::Create );

// This shows an optimization when creating many static shapes you can skip having them invoke collision, assuming
// dynamic bodies are added after the static bodies.
class StaticInvoke : public Sample
{
public:
	explicit StaticInvoke( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 25.0f, 10.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.25f, 1.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = 0.2f;
		r3Sphere sphere = { r3Vec3_zero, 0.5f };
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );

		m_invoke = false;
		m_bodyId = {};
	}

	void CreateStatic()
	{
		if ( R3_IS_NON_NULL( m_bodyId ) )
		{
			r3DestroyBody( m_bodyId );
			m_bodyId = r3_nullBodyId;
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 0.5f, 0.0f };
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );
		r3Sphere sphere = { r3Vec3_zero, 0.5f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.invokeContactCreation = m_invoke;

		r3CreateSphereShape( m_bodyId, &shapeDef, &sphere );
	}

	bool DrawControls() override
	{
		if ( ImGui::RadioButton( "Invoke", m_invoke == true ) )
		{
			m_invoke = true;
		}

		if ( ImGui::RadioButton( "Passive", m_invoke == false ) )
		{
			m_invoke = false;
		}

		if ( R3_IS_NULL( m_bodyId ) )
		{
			if ( ImGui::Button( "Create" ) )
			{
				CreateStatic();
			}
		}
		else
		{
			if ( ImGui::Button( "Destroy" ) )
			{
				r3DestroyBody( m_bodyId );
				m_bodyId = {};
			}
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		if ( m_stepCount == 20 )
		{
			CreateStatic();
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new StaticInvoke( context );
	}

	r3BodyId m_bodyId;
	bool m_invoke;
};

static int sampleStaticInvoke = RegisterSample( "Shapes", "Static Invoke", StaticInvoke::Create );

class ConveyorBelt : public Sample
{
public:
	explicit ConveyorBelt( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 25.0f, 40.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		// Platform
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -5.0f, 5.0f, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.2f );
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 10.0f, 0.25f, 2.0f );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.baseMaterial.friction = 0.8f;
			shapeDef.baseMaterial.tangentVelocity = { 2.0f, 0.0f, 0.0f };
			r3CreateHullShape( bodyId, &shapeDef, &box.base );
		}

		// Boxes
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		for ( int i = 0; i < 5; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -10.0f + 2.0f * i, 7.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new ConveyorBelt( context );
	}
};

static int sampleConveyorBelt = RegisterSample( "Shapes", "Conveyor Belt", ConveyorBelt::Create );

class ConveyorMesh : public Sample
{
public:
	explicit ConveyorMesh( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 65.0f, 25.0f, 28.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		// Mesh
		m_meshData = CreateMeshData( "data/meshes/conveyor.obj", 1.0f, false, true, true, true );

		if ( m_meshData != nullptr )
		{
			int triangleCount = m_meshData->triangleCount;

			uint8_t* materialIndices = (uint8_t*)( (intptr_t)m_meshData + m_meshData->materialOffset );

			memset( materialIndices, 0, triangleCount * sizeof( uint8_t ) );
			m_velocities[0] = { 0.0f, 0.0f, 0.0f };

			// +x -z
			materialIndices[0] = 1;
			materialIndices[4] = 1;
			m_velocities[1] = { 0.7f, 0.0f, -0.2f };

			// +x +z
			materialIndices[9] = 2;
			materialIndices[12] = 2;
			m_velocities[2] = { 0.6f, 0.0f, 0.4f };

			// +z
			materialIndices[21] = 3;
			materialIndices[38] = 3;
			m_velocities[3] = { 0.0f, 0.0f, 1.3f };

			// -x +z
			materialIndices[43] = 4;
			materialIndices[46] = 4;
			m_velocities[4] = { -0.6f, 0.0f, 0.4f };

			// -x -z
			materialIndices[30] = 5;
			materialIndices[33] = 5;
			m_velocities[5] = { -0.75f, 0.0f, -0.4f };

			// -z
			materialIndices[18] = 6;
			materialIndices[24] = 6;
			m_velocities[6] = { 0.0f, 0.0f, -1.3f };

			r3HexColor colors[7] = {
				r3_colorGreen,	   r3_colorGreenYellow, r3_colorHoneyDew, r3_colorHotPink,
				r3_colorIndianRed, r3_colorIndigo,		r3_colorIvory,
			};

			r3SurfaceMaterial materials[7];
			for ( int i = 0; i < 7; ++i )
			{
				materials[i] = r3DefaultSurfaceMaterial();
				materials[i].friction = 0.8f;
				materials[i].tangentVelocity = 2.0f * m_velocities[i];
				materials[i].customColor = colors[i];
			}

			m_meshTransform.p = { 0.0f, 0.5f, 6.0f };
			m_meshTransform.q = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.5f * R3_PI );
			// m_meshTransform.q = r3Quat_identity;

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = m_meshTransform.p;
			bodyDef.rotation = m_meshTransform.q;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.materials = materials;
			shapeDef.materialCount = 7;
			r3CreateMeshShape( bodyId, &shapeDef, m_meshData, r3Vec3_one );
		}

		// High number of sides to stress the collision code
		// Normally the number of sides should be 16 or less.
		m_cylinderHull = r3CreateCylinder( 0.3f, 0.15f, 0.0f, 32 );
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		// Cylinders
		for ( int i = 0; i < 20; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -8.5f + 0.9f * i, 1.5f, -5.5f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3CreateHullShape( bodyId, &shapeDef, m_cylinderHull );
		}

#if 0
		// Boxes
		r3BoxHull cube = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		for ( int i = 0; i < 5; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -8.5f + 3.0f * i, 2.0f, -7.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}
		r3Sphere sphere = { r3Vec3_zero, 0.25f };
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		for ( int i = 0; i < 10; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -8.5f + 2.0f * i, 2.0f, -6.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}
#endif

#if 0
		for ( int i = 0; i < 10; ++i )
		{
			Human human = {};
			CreateHuman( &human, m_worldId, { -8.0f + 2.0f * i, 3.0f, -5.5f }, 10.0f, 1.0f, 1.0f, 0, nullptr, true );
		}
#endif
	}

	~ConveyorMesh() override
	{
		DestroyMeshData( m_meshData );
		r3DestroyHull( m_cylinderHull );
	}

	void Render() override
	{
		Sample::Render();

		if ( m_meshData == nullptr )
		{
			return;
		}

		int triangleCount = m_meshData->triangleCount;
		const r3MeshTriangle* triangles = r3GetMeshTriangles( m_meshData );
		const r3Vec3* vertices = r3GetMeshVertices( m_meshData );
		const uint8_t* materialIndices = r3GetMeshMaterialIndices( m_meshData );

		for ( int i = 0; i < triangleCount; ++i )
		{
			const r3MeshTriangle* t = triangles + i;
			r3Vec3 v1 = vertices[t->index1];
			r3Vec3 v2 = vertices[t->index2];
			r3Vec3 v3 = vertices[t->index3];

			r3Vec3 n = r3Cross( v2 - v1, v3 - v1 );
			n = r3Normalize( n );

			if ( n.y < 0.9f )
			{
				continue;
			}

			r3Pos p = r3TransformWorldPoint( m_meshTransform, 1.0f / 3.0f * ( v1 + v2 + v3 ) );

			DrawString3D( p, MakeColor( r3_colorAqua ), "%d", i );

			int materialIndex = materialIndices[i];

			r3Vec3 v = r3RotateVector( m_meshTransform.q, m_velocities[materialIndex] );
			DrawLine( p, p + v, MakeColor( r3_colorBlueViolet ) );
		}

		DrawAxes( r3WorldTransform_identity, 0.5f );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ConveyorMesh( context );
	}

	r3WorldTransform m_meshTransform;
	r3MeshData* m_meshData;
	r3HullData* m_cylinderHull;
	r3Vec3 m_velocities[7];
};

static int sampleConveyorMesh = RegisterSample( "Shapes", "Conveyor Mesh", ConveyorMesh::Create );

class Wind : public Sample
{
public:
	enum ShapeType
	{
		e_sphereShape = 0,
		e_capsuleShape,
		e_boxShape
	};

	explicit Wind( SampleContext* context )
		: Sample( context )
		, m_bodyIds{}
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 0.0f, 5.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			m_groundId = r3CreateBody( m_worldId, &bodyDef );
		}

		m_shapeType = e_boxShape;
		m_wind = { 6.0f, 0.0f, 0.0f };
		m_drag = 1.0f;
		m_lift = 0.75f;
		m_count = 10;
		m_noise = { 0.0f, 0.0f, 0.0f };

		// Need this to be false for debug draw to work
		m_stepWhilePaused = false;

		CreateScene();
	}

	void CreateScene()
	{
		for ( int i = 0; i < m_maxCount; ++i )
		{
			if ( R3_IS_NON_NULL( m_bodyIds[i] ) )
			{
				r3DestroyBody( m_bodyIds[i] );
				m_bodyIds[i] = r3_nullBodyId;
			}
		}

		float radius = 0.1f;
		float verticalOffset = 2.0f;

		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, radius };
		r3Capsule capsule = { { -radius, 0.0f, 0.0f }, { radius, 0.0f, 0.0f }, 0.5f * radius };
		r3BoxHull box = r3MakeBoxHull( 1.25f * radius, 0.75f * radius, 0.125f * radius );

		r3SphericalJointDef jointDef = r3DefaultSphericalJointDef();
		jointDef.base.bodyIdA = m_groundId;
		jointDef.base.localFrameA.p = { 0.0f, verticalOffset, 0.0f };
		jointDef.base.drawScale = 0.1f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 20.0f;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.5f;
		bodyDef.enableSleep = false;

		for ( int i = 0; i < m_count; ++i )
		{
			bodyDef.position = { ( 2.0f * i + 1.0f ) * radius, verticalOffset, 0.0f };
			m_bodyIds[i] = r3CreateBody( m_worldId, &bodyDef );

			if ( m_shapeType == e_sphereShape )
			{
				r3CreateSphereShape( m_bodyIds[i], &shapeDef, &sphere );
			}
			else if ( m_shapeType == e_capsuleShape )
			{
				r3CreateCapsuleShape( m_bodyIds[i], &shapeDef, &capsule );
			}
			else
			{
				r3CreateHullShape( m_bodyIds[i], &shapeDef, &box.base );
			}

			jointDef.base.bodyIdB = m_bodyIds[i];
			jointDef.base.localFrameB.p = { -radius, 0.0f, 0.0f };
			r3CreateSphericalJoint( m_worldId, &jointDef );

			jointDef.base.bodyIdA = m_bodyIds[i];
			jointDef.base.localFrameA.p = { radius, 0.0f, 0.0f };
		}
	}

	bool DrawControls() override
	{
		const char* shapeTypes[] = { "Circle", "Capsule", "Box" };
		int shapeType = int( m_shapeType );
		if ( ImGui::Combo( "Shape", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_shapeType = ShapeType( shapeType );
			CreateScene();
		}

		ImGui::SliderFloat( "Wind", &m_wind.x, -50.0f, 50.0f, "%.1f" );
		ImGui::SliderFloat( "Drag", &m_drag, 0.0f, 1.0f, "%.2f" );
		ImGui::SliderFloat( "Lift", &m_lift, 0.0f, 4.0f, "%.2f" );
		if ( ImGui::SliderInt( "Count", &m_count, 1, m_maxCount, "%d" ) )
		{
			CreateScene();
		}

		return true;
	}

	void Step() override
	{
		bool shouldStep = m_context->pause == false || m_context->singleStep > 0;
		Sample::Step();

		if ( shouldStep == true )
		{
			float speed;
			r3Vec3 direction = r3GetLengthAndNormalize( &speed, m_wind );
			r3Vec3 wind = r3MulSV( speed, r3Add( direction, m_noise ) );

			for ( int i = 0; i < m_count; ++i )
			{
				r3ShapeId shapeIds[1];
				int count = r3Body_GetShapes( m_bodyIds[i], shapeIds, 1 );
				for ( int j = 0; j < count; ++j )
				{
					r3Shape_ApplyWind( shapeIds[j], wind, m_drag, m_lift, 10.0f, true );
				}
			}

			r3Vec3 rand = RandomVec3( { -0.3f, -0.3f, -0.3f }, { 0.3f, 0.3f, 0.3f } );
			m_noise = r3Lerp( m_noise, rand, 0.05f );

			r3Pos p1 = { 0.0f, 0.5f, 0.0f };
			r3Pos p2 = p1 + r3MulSV( 0.2f, wind );
			DrawArrow( p1, p2, MakeColor( r3_colorFuchsia ) );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new Wind( context );
	}

	static constexpr int m_maxCount = 60;

	ShapeType m_shapeType;
	r3Vec3 m_wind;
	float m_drag;
	float m_lift;
	r3Vec3 m_noise;
	r3BodyId m_groundId;
	r3BodyId m_bodyIds[m_maxCount];
	int m_count;
};

static int sampleWind = RegisterSample( "Shapes", "Wind", Wind::Create );

class WindDrop : public Sample
{
public:
	explicit WindDrop( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -45.0f, 15.0f, 20.0f, { 0.0f, 5.0f, 0.0f } );
		}

		AddGroundBox( 15.0f );

		m_drag = 1.0f;
		m_lift = 4.0f;

		// Need this to be false for debug draw to work
		m_stepWhilePaused = false;

		float radius = 0.1f;
		// r3BoxHull box = r3MakeBoxHull( 0.25f * radius, 1.25f * radius, 0.25f * radius );
		r3BoxHull box = r3MakeBoxHull( 4.0f * radius, 0.1f * radius, 4.0f * radius );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 2.0f;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.linearVelocity = { 0.0f, 0.0f, 0.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.25f );
		bodyDef.gravityScale = 0.5f;

		bodyDef.position = { 0.0f, 10.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		m_shapeId = r3CreateHullShape( bodyId, &shapeDef, &box.base );
	}

	void Step() override
	{
		bool shouldStep = m_context->pause == false || m_context->singleStep > 0;
		Sample::Step();

		if ( shouldStep == true )
		{
			r3Shape_ApplyWind( m_shapeId, r3Vec3_zero, m_drag, m_lift, 10.0f, true );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new WindDrop( context );
	}

	float m_drag;
	float m_lift;
	r3ShapeId m_shapeId;
};

static int sampleWindDrop = RegisterSample( "Shapes", "Wind Drop", WindDrop::Create );

class WindFlap : public Sample
{
public:
	explicit WindFlap( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -35.0f, 15.0f, 65.0f, { 0.0f, 5.0f, 10.0f } );
		}

		AddGroundBox( 50.0f );

		m_drag = 1.0f;
		m_lift = 2.0f;

		// Need this to be false for debug draw to work
		m_stepWhilePaused = false;

		float a = 0.4f;
		// r3BoxHull box = r3MakeBoxHull( 0.25f * radius, 1.25f * radius, 0.25f * radius );
		r3Capsule capsule = { { 0.0f, 0.0f, -a }, { 0.0f, 0.0f, a }, 0.25f * a };
		// r3BoxHull box = r3MakeBoxHull( 2.0f * a, 0.01f, a );
		r3Transform wingTransform1 = { r3Vec3_zero, r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.1f ) };
		r3BoxHull box1 = r3MakeTransformedBoxHull( 2.0f * a, 0.01f, a, wingTransform1 );
		r3Transform wingTransform2 = { r3Vec3_zero, r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.1f ) };
		r3BoxHull box2 = r3MakeTransformedBoxHull( 2.0f * a, 0.01f, a, wingTransform2 );

		float y = 20.0f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		// bodyDef.gravityScale = 0.5f;

		shapeDef.density = 5.0f;
		bodyDef.position = { -2.0f * a, y, 0.0f };
		r3BodyId wingBodyId1 = r3CreateBody( m_worldId, &bodyDef );
		m_shapeId1 = r3CreateHullShape( wingBodyId1, &shapeDef, &box1.base );

		bodyDef.position = { 2.0f * a, y, 0.0f };
		r3BodyId wingBodyId2 = r3CreateBody( m_worldId, &bodyDef );
		m_shapeId2 = r3CreateHullShape( wingBodyId2, &shapeDef, &box2.base );

		bodyDef.position = { 0.0f, y, 0.0f };
		// bodyDef.type = r3_staticBody;
		r3BodyId torsoBodyId = r3CreateBody( m_worldId, &bodyDef );

		shapeDef.density = 10.0f;
		m_torsoShapeId = r3CreateCapsuleShape( torsoBodyId, &shapeDef, &capsule );

		r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
		jointDef.base.drawScale = 0.1f;
		jointDef.base.bodyIdA = torsoBodyId;
		jointDef.base.localFrameA.p = { 0.0f, 0.0f, 0.0f };
		jointDef.base.bodyIdB = wingBodyId1;
		jointDef.base.localFrameB.p = { 2.0f * a, 0.0f, 0.0f };
		jointDef.enableSpring = true;
		jointDef.hertz = 6.0f;
		jointDef.dampingRatio = 0.5f;
		jointDef.enableLimit = true;
		jointDef.lowerAngle = -30.0f * R3_PI / 180.0f;
		jointDef.upperAngle = 30.0f * R3_PI / 180.0f;
		m_jointId1 = r3CreateRevoluteJoint( m_worldId, &jointDef );

		jointDef.base.bodyIdB = wingBodyId2;
		jointDef.base.localFrameB.p = { -2.0f * a, 0.0f, 0.0f };
		m_jointId2 = r3CreateRevoluteJoint( m_worldId, &jointDef );

		r3FilterJointDef filterDef = r3DefaultFilterJointDef();
		filterDef.base.bodyIdA = wingBodyId1;
		filterDef.base.bodyIdB = wingBodyId2;
		r3CreateFilterJoint( m_worldId, &filterDef );

		m_time = 0.0f;
	}

	void Step() override
	{
		bool shouldStep = m_context->pause == false || m_context->singleStep > 0;
		Sample::Step();

		if ( shouldStep == true )
		{
			float maxSpeed = 10.0f;
			bool wake = false;
			r3Shape_ApplyWind( m_shapeId1, r3Vec3_zero, m_drag, m_lift, maxSpeed, wake );
			r3Shape_ApplyWind( m_shapeId2, r3Vec3_zero, m_drag, m_lift, maxSpeed, wake );
			// r3Shape_ApplyWind( m_torsoShapeId, r3Vec3_zero, m_drag, m_lift, maxSpeed, wake );

			float angle = r3Sin( 10.0f * m_time );
			r3RevoluteJoint_SetTargetAngle( m_jointId1, angle );
			r3RevoluteJoint_SetTargetAngle( m_jointId2, -angle );

			m_time += m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new WindFlap( context );
	}

	float m_time;
	float m_drag;
	float m_lift;
	r3ShapeId m_shapeId1;
	r3ShapeId m_shapeId2;
	r3ShapeId m_torsoShapeId;
	r3JointId m_jointId1;
	r3JointId m_jointId2;
};

static int sampleWindFlap = RegisterSample( "Shapes", "Wind Flap", WindFlap::Create );
