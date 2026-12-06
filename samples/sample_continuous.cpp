// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "imgui.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <stdio.h>
#include <stdlib.h>

class ThinWall : public Sample
{
public:
	explicit ThinWall( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 30.0f, r3Pos_zero );
		}

		AddGroundBox( 40.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		bodyDef.position = { 0.0f, 10.0f, 0.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 90.0f * R3_DEG_TO_RAD );
		r3BodyId wallId = r3CreateBody( m_worldId, &bodyDef );
		r3BoxHull wallBox = r3MakeBoxHull( 10.0f, 0.1f, 10.0f );
		r3CreateHullShape( wallId, &shapeDef, &wallBox.base );

		bodyDef.type = r3_dynamicBody;
		bodyDef.rotation = r3Quat_identity;
		shapeDef.baseMaterial.rollingResistance = 0.1f;

		bodyDef.position = { -5.0, 10.0f, 20.0f };
		bodyDef.linearVelocity = { 0.0f, 0.0, -180.0f };
		bodyDef.angularVelocity = { 20.0f, 0.0f, 0.0f };
		r3BodyId sphereBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3Sphere sphere = { r3Vec3_zero, 0.1f };
		r3CreateSphereShape( sphereBodyId, &shapeDef, &sphere );

		bodyDef.position = { 0.0, 10.0f, 20.0f };
		bodyDef.linearVelocity = { 0.0f, 0.0, -180.0f };
		bodyDef.angularVelocity = { 20.0f, -5.0f, 0.0f };
		r3BodyId capsuleBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3Capsule capsule = { { -0.3f, 0.0f, 0.0f }, { 0.3f, 0.0f, 0.0f }, 0.1f };
		r3CreateCapsuleShape( capsuleBodyId, &shapeDef, &capsule );

		bodyDef.position = { 5.0, 10.0f, 20.0f };
		bodyDef.linearVelocity = { 0.0f, 0.0, -180.0f };
		bodyDef.angularVelocity = { 20.0f, 5.0f, 0.0f };
		r3BodyId boxBodyId = r3CreateBody( m_worldId, &bodyDef );
		r3BoxHull box = r3MakeBoxHull( 0.4f, 0.1f, 0.1f );
		r3CreateHullShape( boxBodyId, &shapeDef, &box.base );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ThinWall( context );
	}
};

static int sampleThinWall = RegisterSample( "Continuous", "Thin Wall", ThinWall::Create );

class BounceHouse : public Sample
{
public:
	explicit BounceHouse( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 45.0f, 50.0f, r3Pos_zero );
		}

		AddGroundBox( 10.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();

		bodyDef.position = { 0.0f, -1.0f, 0.0f };
		r3BodyId groundBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		{
			r3Transform transform = { { 10.0f, 5.0f, 0.0f }, r3Quat_identity };
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 10.0f, transform );
			r3CreateHullShape( groundBodyId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform = { { -10.0f, 5.0f, 0.0f }, r3Quat_identity };
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 10.0f, transform );
			r3CreateHullShape( groundBodyId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform = { { 0.0f, 5.0f, -10.0f }, r3Quat_identity };
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 10.0f, 5.0f, 0.1f, transform );
			r3CreateHullShape( groundBodyId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform = { { 0.0f, 5.0f, 10.0f }, r3Quat_identity };
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 10.0f, 5.0f, 0.1f, transform );
			r3CreateHullShape( groundBodyId, &shapeDef, &wallBox.base );
		}

		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.0f;
		bodyDef.position = { -8.0, 4.0f, 0.0f };
		bodyDef.linearVelocity = { 120.0f, 0.0, 120.0f };
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
		r3Sphere sphere = { r3Vec3_zero, 0.5f };
		shapeDef.baseMaterial.friction = 0.0f;
		shapeDef.baseMaterial.restitution = 1.0f;
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );

		// This mesh tries to collide with the hulls. Not a good setup.
		m_dummyMesh = r3CreateBoxMesh( r3Vec3_zero, { 0.8f, 0.4f, 0.4f }, true );
		// r3CreateMeshShape( bodyId, &shapeDef, m_dummyMesh, r3Vec3_one );
	}

	~BounceHouse() override
	{
		r3DestroyMesh( m_dummyMesh );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BounceHouse( context );
	}

	r3MeshData* m_dummyMesh;
};

static int sampleBounceHouse = RegisterSample( "Continuous", "Bounce House", BounceHouse::Create );

class SpinningStick : public Sample
{
public:
	explicit SpinningStick( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 25.0f, 20.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 10.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 0.5f, 0.0f };
		r3BodyId wallBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3BoxHull wallBox = r3MakeBoxHull( 0.125f, 0.5f, 10.0f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateHullShape( wallBodyId, &shapeDef, &wallBox.base );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 20.0f, 0.5f };
		bodyDef.linearVelocity = { 0.0f, -100.0f, 0.0f };
		r3Vec3 range = { 50.0f, 50.0f, 50.0f };
		r3Vec3 omega = RandomVec3( -range, range );
		bodyDef.angularVelocity = omega;
		printf( "%f, %f, %f\n", omega.x, omega.y, omega.z );
		r3BodyId stickBodyId = r3CreateBody( m_worldId, &bodyDef );
		r3BoxHull stickBox = r3MakeBoxHull( 2.0f, 0.1f, 0.1f );
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		r3CreateHullShape( stickBodyId, &shapeDef, &stickBox.base );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SpinningStick( context );
	}
};

static int sampleSpinningStick = RegisterSample( "Continuous", "Spinning Stick", SpinningStick::Create );

// This tests bullets and chain reactions
class BulletVersusStack : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new BulletVersusStack( context );
	}

	explicit BulletVersusStack( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 15.0f, 20.0f, 30.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 50.0f );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, -1.0f, 0.0f };
			r3BodyId groundBodyId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3Transform transform = { { -1.0f, 5.0f, 0.0f }, r3Quat_identity };
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 10.0f, transform );
			r3CreateHullShape( groundBodyId, &shapeDef, &wallBox.base );
		}

		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		for ( int row = 0; row < 10; ++row )
		{
			bodyDef.position = { 0.0f, 0.5f + 1.1f * row, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );
		}

		m_bulletId = r3_nullBodyId;
	}

	void Launch()
	{
		if ( R3_IS_NON_NULL( m_bulletId ) )
		{
			r3DestroyBody( m_bulletId );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.isBullet = true;
		bodyDef.position = { 20.5f, 5.5f, 0.0f };
		bodyDef.linearVelocity = { -500.0f, 0.0f, 0.0f };
		m_bulletId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density *= 10.0f;
		r3Sphere sphere = { r3Vec3_zero, 0.25f };
		r3CreateSphereShape( m_bulletId, &shapeDef, &sphere );
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == 'L' )
		{
			Launch();
		}
	}

	bool DrawControls() override
	{
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		if ( ImGui::Button( "Launch" ) )
		{
			Launch();
		}

		ImGui::PopItemWidth();

		return true;
	}

	r3BodyId m_bulletId;
};

static int sampleContinuous6 = RegisterSample( "Continuous", "Bullet vs Stack", BulletVersusStack::Create );

class NeedleMesh : public Sample
{
public:
	explicit NeedleMesh( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 25.0f, 4.0f, { 0.0f, 1.2f, 0.0f } );
		}

		int slices = 8;
		m_needle1 = CreateNeedle( 0.99f, 0.1f, { 0.2f, 0.0f, 0.2f }, slices );
		m_needle2 = CreateNeedle( 1.01f, 0.1f, { 0.2f, 0.0f, -0.2f }, slices );
		m_needle3 = CreateNeedle( 0.98f, 0.1f, { -0.2f, 0.0f, -0.2f }, slices );
		m_needle4 = CreateNeedle( 1.02f, 0.1f, { -0.2f, 0.0f, 0.2f }, slices );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateMeshShape( groundBodyId, &shapeDef, m_needle1, r3Vec3_one );
		r3CreateMeshShape( groundBodyId, &shapeDef, m_needle2, r3Vec3_one );
		r3CreateMeshShape( groundBodyId, &shapeDef, m_needle3, r3Vec3_one );
		r3CreateMeshShape( groundBodyId, &shapeDef, m_needle4, r3Vec3_one );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 5.0f, 0.0f };
		bodyDef.linearVelocity = { 0.0f, -10.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3BoxHull box = r3MakeBoxHull( 0.3f, 0.01f, 0.3f );
		r3CreateHullShape( bodyId, &shapeDef, &box.base );
	}

	~NeedleMesh() override
	{
		r3DestroyMesh( m_needle4 );
		r3DestroyMesh( m_needle3 );
		r3DestroyMesh( m_needle2 );
		r3DestroyMesh( m_needle1 );
	}

	void Render() override
	{
		DrawGroundGrid( 10 );
		Sample::Render();
	}

	r3MeshData* CreateNeedle( float height, float radius, r3Vec3 center, int slices ) const
	{
		// Vertices
		int vertexCount = slices + 1;
		r3Vec3* vertices = (r3Vec3*)malloc( vertexCount * sizeof( r3Vec3 ) );
		R3_ASSERT( vertices );

		float alpha = 0.0f;
		float deltaAlpha = 2.0f * R3_PI / slices;

		vertices[0] = r3Vec3{ 0.0f, height, 0.0f } + center;
		for ( int index = 1; index < vertexCount; ++index )
		{
			r3CosSin cs = r3ComputeCosSin( alpha );
			vertices[index] = r3Vec3{ radius * cs.cosine, 0.0f, radius * cs.sine } + center;
			alpha += deltaAlpha;
		}

		// Indices
		int triangleCount = slices;
		int* indexBase = (int*)malloc( 3 * triangleCount * sizeof( int ) );
		R3_ASSERT( indexBase );

		int index1 = vertexCount - 1;
		for ( int index = 0; index < triangleCount; ++index )
		{
			int index2 = index + 1;
			indexBase[3 * index + 0] = 0;
			indexBase[3 * index + 1] = index2;
			indexBase[3 * index + 2] = index1;
			index1 = index2;
		}

		r3MeshDef def = {};
		def.vertexCount = vertexCount;
		def.vertices = vertices;
		def.triangleCount = triangleCount;
		def.indices = indexBase;
		def.useMedianSplit = true;

		r3MeshData* data = r3CreateMesh( &def, nullptr, 0 );

		free( vertices );
		free( indexBase );

		return data;
	}

	static Sample* Create( SampleContext* context )
	{
		return new NeedleMesh( context );
	}

	r3MeshData* m_needle1;
	r3MeshData* m_needle2;
	r3MeshData* m_needle3;
	r3MeshData* m_needle4;
	r3HullData* mConvex;
};

static int sampleNeedleMesh = RegisterSample( "Continuous", "Needle Mesh", NeedleMesh::Create );

struct IndexPair
{
	int index1;
	int index2;
};

static inline IndexPair ConvertToPair( void* userData )
{
	static_assert( sizeof( intptr_t ) >= 8 && sizeof( int ) == 4 );
	intptr_t value = (intptr_t)userData;
	int index1 = (int)value;
	int index2 = (int)( value >> 32 );
	return { index1, index2 };
}

static inline void* ConvertToUserData( IndexPair pair )
{
	intptr_t value = (intptr_t)pair.index2 << 32 | (intptr_t)pair.index1;
	return (void*)value;
}

class MeshDrop : public Sample
{
public:
	enum ShapeType
	{
		e_box,
		e_capsule,
		e_cylinder,
		e_sphere,
	};

	explicit MeshDrop( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 20.0f, r3Pos_zero );
			GetGuiDraw()->forceScale = 0.1f;
		}

		m_groundId = r3_nullBodyId;
		m_groundMesh = nullptr;
		m_groundAmplitude = 0.5f;
		CreateGround();

		m_bodies = new r3BodyId[m_bodyCount];
		memset( m_bodies, 0, m_bodyCount * sizeof( r3BodyId ) );

		m_cylinder = r3CreateCylinder( 0.4f, 0.05f, 0.0f, 6 );
		m_shapeType = e_box;
		m_runCount = 0;
		m_failure = false;
		m_autoGenerate = false;
		m_collide = true;
		m_stepWhilePaused = true;

		Generate();
	}

	~MeshDrop() override
	{
		delete[] m_bodies;
		r3DestroyHull( m_cylinder );
		r3DestroyMesh( m_groundMesh );
	}

	void CreateGround()
	{
		if ( R3_IS_NON_NULL( m_groundId ) )
		{
			r3DestroyBody( m_groundId );
			m_groundId = r3_nullBodyId;
		}

		if ( m_groundMesh != nullptr )
		{
			r3DestroyMesh( m_groundMesh );
			m_groundMesh = nullptr;
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		m_groundId = r3CreateBody( m_worldId, &bodyDef );

		int gridCount = 40;
		float cellWidth = 1.0f;
		float rowHz = 0.1f;
		float columnHz = 0.2f;

		m_groundMesh = r3CreateWaveMesh( gridCount, gridCount, cellWidth, m_groundAmplitude, rowHz, columnHz );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.filter.categoryBits = 1;
		r3CreateMeshShape( m_groundId, &shapeDef, m_groundMesh, r3Vec3_one );

		float extent = 0.5f * gridCount * cellWidth;
		float halfHeight = 1.0f;

		{
			r3Transform transform;
			transform.p = { 0.0f, halfHeight, -extent };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( extent, halfHeight, 0.1f, transform );
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 0.0f, halfHeight, extent };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( extent, halfHeight, 0.1f, transform );
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { -extent, halfHeight, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, halfHeight, extent, transform );
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { extent, halfHeight, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, halfHeight, extent, transform );
			r3CreateHullShape( m_groundId, &shapeDef, &wallBox.base );
		}
	}

	void Generate()
	{
		for ( int i = 0; i < m_bodyCount; ++i )
		{
			if ( R3_IS_NULL( m_bodies[i] ) )
			{
				continue;
			}

			r3DestroyBody( m_bodies[i] );
			m_bodies[i] = r3_nullBodyId;
		}

		// The soft contact solver cannot always resolve this small shape at 4 sub-steps.
		// Also this small shape has trouble moving advancing in the time of impact code
		// because the size is very close to the tolerances used.
		// r3BoxHull box = r3MakeBoxHull( 0.01f, 0.1f, 0.02f );
		r3BoxHull box = r3MakeBoxHull( 0.02f, 0.2f, 0.04f );
		r3Capsule capsule = { { 0.0f, -0.2f, 0.0f }, { 0.0f, 0.2f, 0.0f }, 0.05f };
		r3Sphere sphere = { r3Vec3_zero, 0.05f };

		int bodyIndex = 0;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = m_shapeType == e_capsule ? 0.4f : 0.1f;

		// Don't allow shapes to collide with each other. This
		// makes isolating failures easier.
		if ( m_collide == false )
		{
			shapeDef.filter.categoryBits = 2;
			shapeDef.filter.maskBits = 1;
		}

		g_randomSeed = (uint32_t)r3GetTicks();

		bool simulateAll = true;
		// g_randomSeed = 1910133196;

		m_runCount += 1;
		m_stepCount = 0;
		printf( "run %d seed %u\n", m_runCount, g_randomSeed );

		for ( int i = 0; i < m_gridCount; ++i )
		{
			for ( int j = 0; j < m_gridCount; ++j )
			{
				r3Vec3 linearVelocity = RandomVec3Uniform( -1.0f, 1.0f );
				r3Vec3 angularVelocity = RandomVec3Uniform( -5.0f, 5.0f );

				if ( simulateAll || ( i == 19 && j == 20 ) )
				{
					bodyDef.position = { 0.5f * ( i - 0.5f * m_gridCount ), 5.0f, 0.5f * ( j - 0.5f * m_gridCount ) };
					bodyDef.linearVelocity = linearVelocity;
					bodyDef.angularVelocity = angularVelocity;
					// bodyDef.angularDamping = 0.1f;
					bodyDef.userData = ConvertToUserData( { i, j } );
					r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

					if ( m_shapeType == e_box )
					{
						r3CreateHullShape( bodyId, &shapeDef, &box.base );
					}
					else if ( m_shapeType == e_capsule )
					{
						r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
					}
					else if ( m_shapeType == e_cylinder )
					{
						r3CreateHullShape( bodyId, &shapeDef, m_cylinder );
					}
					else
					{
						r3CreateSphereShape( bodyId, &shapeDef, &sphere );
					}

					m_bodies[bodyIndex] = bodyId;
				}
				else
				{
					m_bodies[bodyIndex] = r3_nullBodyId;
				}
				bodyIndex += 1;
			}
		}

		assert( bodyIndex == m_bodyCount );
	}

	bool DrawControls() override
	{
		const char* shapeTypes[] = { "box", "capsule", "cylinder", "sphere" };
		int shapeType = (int)m_shapeType;
		if ( ImGui::Combo( "Type", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_stepCount = 0;
			m_shapeType = ShapeType( shapeType );
			Generate();
		}

		if ( ImGui::SliderFloat( "Amplitude", &m_groundAmplitude, 0.0f, 1.0f ) )
		{
			CreateGround();
			Generate();
		}

		if ( ImGui::Checkbox( "Collide", &m_collide ) )
		{
			Generate();
		}

		if ( ImGui::Button( "Generate" ) )
		{
			Generate();
		}

		if ( ImGui::Button( "Auto Generate" ) )
		{
			m_autoGenerate = !m_autoGenerate;
			m_stepCount = 0;
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		{
			PickRay pickRay = m_camera->BuildPickRay( m_context->mouseX, m_context->mouseY );

			r3RayResult result = r3World_CastRayClosest( m_worldId, pickRay.origin, pickRay.translation, r3DefaultQueryFilter() );

			if ( result.hit )
			{
				r3BodyId bodyId = r3Shape_GetBody( result.shapeId );
				void* userData = r3Body_GetUserData( bodyId );
				IndexPair pair = ConvertToPair( userData );
				DrawTextLine( "indices: (%d, %d)\n", pair.index1, pair.index2 );
			}
		}

		for ( int i = 0; i < m_bodyCount && m_failure == false; i += 1 )
		{
			r3BodyId bodyId = m_bodies[i];
			if ( R3_IS_NULL( bodyId ) )
			{
				continue;
			}

			r3Pos massCenter = r3Body_GetWorldCenter( bodyId );
			if ( massCenter.y < -2.0f )
			{
				IndexPair pair = ConvertToPair( r3Body_GetUserData( bodyId ) );
				printf( "index1: %d - index2: %d\n", pair.index1, pair.index2 );
				printf( "(%6.2f, %6.2f, %6.2f)\n", massCenter.x, massCenter.y, massCenter.z );
				m_context->pause = true;
				m_failure = true;
				m_autoGenerate = false;
			}

			// This is for debugging the fallback inner sphere
			// r3Sphere sphere = {massCenter, 0.015f};
			// DrawSphere( m_scene, r3Transform_identity, sphere, r3_colorLightGray );
		}

		if ( m_autoGenerate )
		{
			r3BodyEvents bodyEvents = r3World_GetBodyEvents( m_worldId );
			if ( bodyEvents.moveCount == 0 )
			{
				Generate();
			}

			float timeStep = 0.0f;
			if ( m_context->pause == false || m_context->singleStep > 0 )
			{
				timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
				m_context->singleStep = r3MaxInt( 0, m_context->singleStep - 1 );
			}

			// Many steps
			if ( timeStep > 0.0f )
			{
				int n = 20;
				for ( int i = 0; i < n; ++i )
				{
					r3World_Step( m_worldId, timeStep, m_context->subStepCount );
				}

				m_stepCount += n;
			}

			int maxSteps = m_shapeType == e_capsule ? 3000 : 1000;
			if ( m_stepCount > maxSteps )
			{
				m_context->pause = true;
				m_failure = true;
				m_autoGenerate = false;
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new MeshDrop( context );
	}

	static constexpr int m_gridCount = 32;
	// static constexpr int m_gridCount = 3;
	static constexpr int m_bodyCount = m_gridCount * m_gridCount;

	r3MeshData* m_groundMesh;
	float m_groundAmplitude;
	r3BodyId m_groundId;
	r3HullData* m_cylinder;
	r3BodyId* m_bodies;
	ShapeType m_shapeType;
	int m_runCount;
	bool m_failure;
	bool m_autoGenerate;
	bool m_collide;
};

static int sampleMeshDrop = RegisterSample( "Continuous", "Mesh Drop", MeshDrop::Create );

// This sample shows that clustering based on the manifold normal can lead to clipping and/or tunneling.
class HumpMesh : public Sample
{
public:
	explicit HumpMesh( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 25.0f, 10.0f, { 0.0f, 1.2f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		m_hump = CreateHump( 8.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundBodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateMeshShape( groundBodyId, &shapeDef, m_hump, r3Vec3_one );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 5.0f, 0.0f };
		bodyDef.linearVelocity = { 0.0f, -50.0f, 0.0f };
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.05f, 1.0f );
		r3CreateHullShape( bodyId, &shapeDef, &box.base );
	}

	~HumpMesh() override
	{
		r3DestroyMesh( m_hump );
	}

	r3MeshData* CreateHump( float cellWidth ) const
	{
		// Vertices
		r3Vec3 vertices[6];

		int index = 0;
		float x = -0.5f * cellWidth;
		for ( int ix = 0; ix <= 1; ++ix )
		{
			float z = -cellWidth;
			for ( int iz = 0; iz <= 2; ++iz )
			{
				vertices[index] = { x, 0.0f, z };
				if ( iz == 1 )
				{
					vertices[index].y = 0.05f * cellWidth;
				}
				z += cellWidth;
				index += 1;
			}
			x += cellWidth;
		}
		R3_ASSERT( index == 6 );

		int triangleCount = 4;
		int indices[3 * 4];

		index = 0;
		for ( int ix = 0; ix < 1; ++ix )
		{
			for ( int iz = 0; iz < 2; ++iz )
			{
				int index1 = iz + 3 * ix;
				int index2 = index1 + 1;
				int index3 = index2 + 3;
				int index4 = index3 - 1;

				R3_ASSERT( index1 < 6 );
				R3_ASSERT( index2 < 6 );
				R3_ASSERT( index3 < 6 );
				R3_ASSERT( index4 < 6 );

				indices[index + 0] = index1;
				indices[index + 1] = index2;
				indices[index + 2] = index3;

				indices[index + 3] = index3;
				indices[index + 4] = index4;
				indices[index + 5] = index1;

				index += 6;
			}
		}
		R3_ASSERT( index == 3 * triangleCount );

		r3MeshDef def = {};
		def.vertexCount = 6;
		def.vertices = vertices;
		def.triangleCount = 4;
		def.indices = indices;
		def.useMedianSplit = true;
		def.identifyEdges = true;

		r3MeshData* meshData = r3CreateMesh( &def, nullptr, 0 );
		return meshData;
	}

	static Sample* Create( SampleContext* context )
	{
		return new HumpMesh( context );
	}

	r3MeshData* m_hump;
};

static int sampleHumpMesh = RegisterSample( "Continuous", "Hump Mesh", HumpMesh::Create );

class IsFast : public Sample
{
public:
	explicit IsFast( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 15.0f, 50.0f, { 0.0f, 15.0f, 0.0f } );
		}

		AddGroundBox( 40.0f );

		r3BoxHull box = r3MakeBoxHull( 0.5f, 10.0f, 0.5f );
		r3Capsule capsule = { { 0.0f, -9.5f, 0.0f }, { 0.0f, 9.5f, 0.0f }, 0.5f };

		bool useCapsule = false;

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -12.0f, 20.0f, 0.0f };
			bodyDef.gravityScale = 0.0f;
			bodyDef.angularVelocity = { 0.0f, 0.0f, 4.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( useCapsule )
			{
				r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
			}
			else
			{
				r3CreateHullShape( bodyId, &shapeDef, &box.base );
			}
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 0.0f, 20.0f, 0.0f };
			bodyDef.gravityScale = 0.0f;
			bodyDef.angularVelocity = { 0.0f, 4.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( useCapsule )
			{
				r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
			}
			else
			{
				r3CreateHullShape( bodyId, &shapeDef, &box.base );
			}
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 12.0f, 20.0f, 0.0f };
			bodyDef.gravityScale = 0.0f;
			bodyDef.angularVelocity = { 4.0f, 0.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			if ( useCapsule )
			{
				r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
			}
			else
			{
				r3CreateHullShape( bodyId, &shapeDef, &box.base );
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new IsFast( context );
	}
};

static int sampleIsFast = RegisterSample( "Continuous", "Is Fast", IsFast::Create );

// CCD versus a dense mesh can stall the solver. CCD does an AABB query so it considers
// along the sweep.
class Stall : public Sample
{
public:
	explicit Stall( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 130.0f, 15.0f, 15.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 500.0f );

		{
			m_mesh = r3CreateTorusMesh( 200, 200, 2.0f, 1.0f );
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "torus";
			bodyDef.position.y = 2.0f;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateMeshShape( bodyId, &shapeDef, m_mesh, r3Vec3_one );
		}

		Launch();
	}

	void Launch()
	{
		if ( R3_IS_NON_NULL( m_bulletId ) )
		{
			r3DestroyBody( m_bulletId );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.isBullet = true;
		bodyDef.name = "rock";
		bodyDef.position = { 0.0f, 1.0f, -10.0f };
		// This exceeds the default maximum speed.
		bodyDef.linearVelocity = { 0.0f, 0.0f, 600.0f };
		bodyDef.angularVelocity = { 0.0f, 0.0f, 20.0f };
		m_bulletId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3HullData* rock = r3CreateRock( 0.25f );
		r3CreateHullShape( m_bulletId, &shapeDef, rock );
		r3DestroyHull( rock );
	}

	bool DrawControls() override
	{
		if ( ImGui::Button( "Launch" ) )
		{
			Launch();
		}

		return true;
	}

	~Stall() override
	{
		r3DestroyMesh( m_mesh );
	}

	static Sample* Create( SampleContext* context )
	{
		return new Stall( context );
	}

	r3MeshData* m_mesh = nullptr;
	r3BodyId m_bulletId = r3_nullBodyId;
};

static int sampleStall = RegisterSample( "Continuous", "Stall", Stall::Create );

// This shows how adjusting the CCD safety factor can engage continuous collision at
// lower speeds to avoid the slight overlap that happens with discrete collision detection.
// The best way to run this sample is:
// 1. press pause (P)
// 2. restart (R) or press the Drop button
// 3. then single step (.)
// Then look at the metrics and overlap. The shape is drawn orange while it is using
// continuous collision detection.
class SafetyFactor : public Sample
{
public:
	explicit SafetyFactor( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 3.0f, 8.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		m_bodyId = r3_nullBodyId;
		m_extent = 0.5f;
		m_height = 0.3f;
		m_safetyFactor = 0.1f;
		m_overlap = 0.0f;

		Launch();
	}

	void Launch()
	{
		if ( R3_IS_NON_NULL( m_bodyId ) )
		{
			r3DestroyBody( m_bodyId );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, m_height + m_extent, 0.0f };
		bodyDef.safetyFactor = m_safetyFactor;
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull box = r3MakeBoxHull( m_extent, m_extent, m_extent );
		r3CreateHullShape( m_bodyId, &shapeDef, &box.base );

		m_overlap = 0.0f;
	}

	void Step() override
	{
		Sample::Step();

		if ( m_didStep )
		{
			// Contacts are computed at the beginning of the step, so the manifold holds the initial separation.
			r3ContactData data;
			int count = r3Body_GetContactData( m_bodyId, &data, 1 );
			if ( count == 1 )
			{
				for ( int i = 0; i < data.manifoldCount; ++i )
				{
					const r3Manifold* manifold = data.manifolds + i;
					for ( int j = 0; j < manifold->pointCount; ++j )
					{
						m_overlap = r3MaxFloat( m_overlap, -manifold->points[j].separation );
					}
				}
			}
		}

		// The overlap line sits below the ground surface, so dash it where the ground hides it
		DrawLineEx( { -3.0f, -m_overlap, 0.0f }, { 3.0f, -m_overlap, 0.0f }, MakeColor( r3_colorRed ),
					DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );

		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		float motion = timeStep * r3Length( r3Body_GetLinearVelocity( m_bodyId ) );

		DrawTextLine( "actual movement = %.3f m", motion );
		DrawTextLine( "fast movement = %.3f m", m_safetyFactor * m_extent );
		DrawTextLine( "overlap = %.4f m", m_overlap );
	}

	bool DrawControls() override
	{
		bool changed = false;

		ImGui::PushItemWidth( 10.0f * ImGui::GetFontSize() );
		changed |= ImGui::SliderFloat( "Height", &m_height, 0.0f, 2.0f, "%.2f" );
		changed |= ImGui::SliderFloat( "Safety", &m_safetyFactor, 0.0f, 1.0f, "%.2f" );
		ImGui::PopItemWidth();

		if ( ImGui::Button( "Drop" ) || changed )
		{
			Launch();
		}

		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new SafetyFactor( context );
	}

	r3BodyId m_bodyId;
	float m_extent;
	float m_height;
	float m_safetyFactor;
	float m_overlap;
};

static int sampleSafetyFactor = RegisterSample( "Continuous", "Safety Factor", SafetyFactor::Create );
