// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "geometric_mover.h"
#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "human.h"
#include "mesh_loader.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <imgui.h>

#include <vector>

class SimpleCompound : public Sample
{
public:
	explicit SimpleCompound( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 45.0f, r3Pos_zero );
		}

		{
			float a = 4.0f;
			r3Vec3 extents = { a, 0.125f * a, a };
			r3SurfaceMaterial material = r3DefaultSurfaceMaterial();
			r3BoxHull box = r3MakeBoxHull( extents.x, extents.y, extents.z );

			r3Transform hullTransform;
			hullTransform.p = { 1.0f, -0.125f * a, 0.0f };
			hullTransform.q = r3MakeQuatFromAxisAngle( r3Normalize( { 1.0f, 0.0f, 1.0f } ), 0.0f * R3_PI );

			r3CompoundHullDef hullDef = {
				.hull = &box.base,
				.transform = hullTransform,
				.material = material,
			};

			r3CompoundDef def = {};
			def.hulls = &hullDef;
			def.hullCount = 1;

			m_compound = r3CreateCompound( &def );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 2.0f, -1.0f, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( { 0.0f, 1.0f, 0.0f }, 0.25f * R3_PI );
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );
		}

		r3World_SetContactRecycleDistance( m_worldId, 0.0f );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 0.0f, 2.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3Sphere sphere = { r3Vec3_zero, 0.25f };
			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}

		//{
		//	r3BodyDef bodyDef = r3DefaultBodyDef();
		//	bodyDef.type = r3_dynamicBody;
		//	bodyDef.position = { 0.0f, 10.0f, 2.0f };
		//	r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		//	r3ShapeDef shapeDef = r3DefaultShapeDef();
		//	r3BoxHull box = r3MakeBoxHull( 0.2f, 0.3f, 0.4f );
		//	r3CreateHullShape( bodyId, &shapeDef, &box.base );
		//}

		m_launchSpeedScale = 1.0f;
	}

	~SimpleCompound() override
	{
		r3DestroyCompound( m_compound );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 1.0f );

		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree height = %d", height );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SimpleCompound( context );
	}

	r3CompoundData* m_compound;
};

static int sampleSimple = RegisterSample( "Compound", "Simple", SimpleCompound::Create );

class CompoundSpheres : public Sample
{
public:
	explicit CompoundSpheres( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 45.0f, r3Pos_zero );
		}

		float h = 10.0f;
		r3Vec3 lower = { -h, -h, -h };
		r3Vec3 upper = { h, h, h };
		r3CompoundSphereDef spheres[m_count];
		for ( int i = 0; i < m_count; ++i )
		{
			spheres[i].sphere.center = RandomVec3( lower, upper );
			spheres[i].sphere.radius = RandomFloatRange( 0.01f * h, 0.05f * h );
			spheres[i].material = r3DefaultSurfaceMaterial();
		}

		r3CompoundDef def = {};
		def.spheres = spheres;
		def.sphereCount = m_count;

		m_compound = r3CreateCompound( &def );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );
	}

	~CompoundSpheres() override
	{
		r3DestroyCompound( m_compound );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 1.0f );

		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree height = %d", height );
	}

	static Sample* Create( SampleContext* context )
	{
		return new CompoundSpheres( context );
	}

	static constexpr int m_count = 20;
	r3CompoundData* m_compound;
};

static int sampleCompoundSpheres = RegisterSample( "Compound", "Spheres", CompoundSpheres::Create );

class CompoundHulls : public Sample
{
public:
	explicit CompoundHulls( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 45.0f, r3Pos_zero );
		}

		float h = 10.0f;
		r3Vec3 lower = { -h, -h, -h };
		r3Vec3 upper = { h, h, h };
		r3SurfaceMaterial material = r3DefaultSurfaceMaterial();
		r3BoxHull boxHulls[m_count];
		r3CompoundHullDef hulls[m_count];
		for ( int i = 0; i < m_count; ++i )
		{
			r3Vec3 extents = {
				.x = RandomFloatRange( 0.01f * h, 0.05f * h ),
				.y = RandomFloatRange( 0.01f * h, 0.05f * h ),
				.z = RandomFloatRange( 0.01f * h, 0.05f * h ),
			};

			r3Transform transform;
			transform.p = RandomVec3( lower, upper );
			transform.q = RandomQuat();

			boxHulls[i] = r3MakeBoxHull( extents.x, extents.y, extents.z );
			hulls[i].hull = &boxHulls[i].base;
			hulls[i].transform = transform;
			hulls[i].material = material;
		}

		r3CompoundDef def = {};
		def.hulls = hulls;
		def.hullCount = m_count;

		m_compound = r3CreateCompound( &def );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );
	}

	~CompoundHulls() override
	{
		r3DestroyCompound( m_compound );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 1.0f );

		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree height = %d", height );
	}

	static Sample* Create( SampleContext* context )
	{
		return new CompoundHulls( context );
	}

	static constexpr int m_count = 20;
	r3CompoundData* m_compound;
};

static int sampleCompoundHulls = RegisterSample( "Compound", "Hulls", CompoundHulls::Create );

class TileFloor : public Sample
{
public:
	explicit TileFloor( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 45.0f, r3Pos_zero );
		}

		{
			constexpr int gridCount = 50;
			constexpr int boxCount = gridCount * gridCount;

			float a = 4.0f;
			r3Vec3 extents = { a, 0.5f * a, a };
			r3SurfaceMaterial material = r3DefaultSurfaceMaterial();
			r3BoxHull box = r3MakeBoxHull( extents.x, extents.y, extents.z );

			// Must allocate to avoid stack overflow
			r3CompoundHullDef* hulls = new r3CompoundHullDef[boxCount];
			r3Transform transform = r3Transform_identity;

			int index = 0;
			for ( int i = 0; i < gridCount; ++i )
			{
				transform.p.x = ( 2.0f * i - gridCount ) * a;

				for ( int j = 0; j < gridCount; ++j )
				{
					transform.p.z = ( 2.0f * j - gridCount ) * a;
					transform.p.y = RandomFloatRange( -0.5f, 0.25f ) * a;

					assert( index < boxCount );

					hulls[index].hull = &box.base;
					hulls[index].transform = transform;
					hulls[index].material = material;

					index += 1;
				}
			}

			r3CompoundDef def = {};
			def.hulls = hulls;
			def.hullCount = boxCount;

			m_compound = r3CreateCompound( &def );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -2.0f, 1.0f, -3.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Normalize( { 1.0f, -1.0f, 0.5f } ), 0.0f );
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );

			delete[] hulls;
			hulls = nullptr;
		}

		// r3World_SetContactRecycleDistance( m_worldId, 0.0f );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 3.0f, 12.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3Sphere sphere = { r3Vec3_zero, 0.25f };
			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}

#if 0
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 0.0f, 10.0f, 2.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3BoxHull box = r3MakeBoxHull( 0.2f, 0.3f, 0.4f );
			r3CreateHullShape( bodyId, &shapeDef, &box.base );
		}
#endif
	}

	~TileFloor() override
	{
		r3DestroyCompound( m_compound );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 1.0f );

		DrawTextLine( "compound hull count = %d, mesh count = %d", m_compound->hullCount, m_compound->meshCount );
		DrawTextLine( "compound byte count = %d", m_compound->byteCount );

		int treeBytes = m_compound->nodeCount * (int)sizeof( r3TreeNode );
		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree byte count = %d, height = %d", treeBytes, height );
	}

	static Sample* Create( SampleContext* context )
	{
		return new TileFloor( context );
	}

	r3CompoundData* m_compound;
};

static int sampleTileFloor = RegisterSample( "Compound", "Tile Floor", TileFloor::Create );

class MeshTile : public Sample
{
public:
	explicit MeshTile( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 45.0f, r3Pos_zero );
		}

		{
			constexpr int gridCount = 2;
			constexpr int boxCount = gridCount * gridCount;

			float a = 4.0f;
			r3Vec3 extents = { a, 0.5f * a, a };
			r3SurfaceMaterial material = r3DefaultSurfaceMaterial();

			r3MeshData* box = r3CreateBoxMesh( { 0.0f, 0.0f, 0.0f }, extents, true );
			r3CompoundMeshDef* meshes = new r3CompoundMeshDef[boxCount];
			r3Transform transform = r3Transform_identity;
			transform.p.y = -0.5f * a;

			int index = 0;
			for ( int i = 0; i < gridCount; ++i )
			{
				transform.p.x = ( 2.0f * i - gridCount ) * a;

				for ( int j = 0; j < gridCount; ++j )
				{
					transform.p.z = ( 2.0f * j - gridCount ) * a;

					transform.p.y = RandomFloatRange( -0.5f, 0.25f ) * a;

					assert( index < boxCount );

					meshes[index].meshData = box;
					meshes[index].transform = transform;
					meshes[index].scale = { 1.0f, 1.0f, 1.0f };
					meshes[index].materials = &material;
					meshes[index].materialCount = 1;

					index += 1;
				}
			}

			r3CompoundDef def = {};
			def.meshes = meshes;
			def.meshCount = boxCount;

			m_compound = r3CreateCompound( &def );
			delete[] meshes;
			r3DestroyMesh( box );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );
		}

#if 0
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { 3.0f, 12.0f, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3Sphere sphere = { r3Vec3_zero, 0.25f };
			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}
#endif
		//{
		//	r3BodyDef bodyDef = r3DefaultBodyDef();
		//	bodyDef.type = r3_dynamicBody;
		//	bodyDef.position = { 0.0f, 10.0f, 2.0f };
		//	r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		//	r3ShapeDef shapeDef = r3DefaultShapeDef();
		//	r3BoxHull box = r3MakeBoxHull( 0.2f, 0.3f, 0.4f );
		//	r3CreateHullShape( bodyId, &shapeDef, &box.base );
		//}
	}

	~MeshTile() override
	{
		r3DestroyCompound( m_compound );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 1.0f );

		DrawTextLine( "compound instance count = %d, byte count = %d", m_compound->meshCount, m_compound->byteCount );

		int treeBytes = m_compound->nodeCount * (int)sizeof( r3TreeNode );
		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree byte count = %d, height = %d", treeBytes, height );
	}

	static Sample* Create( SampleContext* context )
	{
		return new MeshTile( context );
	}

	r3CompoundData* m_compound;
};

static int sampleCompoundMesh = RegisterSample( "Compound", "Mesh Tile", MeshTile::Create );

static bool OverlapResultFcn( r3ShapeId shapeId, void* context )
{
	(void)shapeId;
	bool* overlap = (bool*)context;
	*overlap = true;
	return false;
}

struct VillageBoxQuery
{
	r3AABB aabb;
	int shapeCount;
	int childCount;
};

static bool CountCompoundChildFcn( const r3CompoundData* compound, int childIndex, void* context )
{
	(void)compound;
	(void)childIndex;
	int* count = (int*)context;
	*count += 1;
	return true;
}

// The world query only reaches the compound as a whole, so descend into its children like a game would
static bool VillageBoxQueryFcn( r3ShapeId shapeId, void* context )
{
	VillageBoxQuery* query = (VillageBoxQuery*)context;
	query->shapeCount += 1;

	if ( r3Shape_GetType( shapeId ) == r3_compoundShape )
	{
		r3WorldTransform bodyTransform = r3Body_GetTransform( r3Shape_GetBody( shapeId ) );
		r3Transform worldToLocal = r3InvMulWorldTransforms( bodyTransform, r3WorldTransform_identity );
		r3AABB localBox = r3AABB_Transform( worldToLocal, query->aabb );
		r3QueryCompound( r3Shape_GetCompound( shapeId ), localBox, CountCompoundChildFcn, &query->childCount );
	}

	return true;
}

class Village : public Sample
{
public:
	explicit Village( SampleContext* context )
		: Sample( context )
	{
		constexpr int gridCount = m_isDebug ? 8 : 200;
		constexpr float a = 4.0f;
		m_worldWidth = 2.0f * gridCount * a;

		r3Pos position = { 0.0f, 10.0f, 0.0f };
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 10.0f, 5.0f, position );
		}

		m_launchSpeedScale = 2.0f;
		GeometricMoverDef moverDef;
		moverDef.position = position;
		m_mover.Create( m_worldId, &moverDef );

		{
			constexpr int capsuleCapacity = gridCount * gridCount / 8 + 1;
			constexpr int hullCount = gridCount * gridCount;
			constexpr int sphereCapacity = gridCount * gridCount / 8 + 1;

			r3Vec3 extents = { a, 0.5f * a, a };
			r3SurfaceMaterial material = r3DefaultSurfaceMaterial();
			r3BoxHull box = r3MakeBoxHull( extents.x, extents.y, extents.z );

			// Must allocate to avoid stack overflow
			r3CompoundCapsuleDef* capsules = new r3CompoundCapsuleDef[capsuleCapacity];
			r3CompoundHullDef* hulls = new r3CompoundHullDef[hullCount];
			r3CompoundSphereDef* spheres = new r3CompoundSphereDef[sphereCapacity];

			r3Transform transform = r3Transform_identity;

			int capsuleIndex = 0;
			int hullIndex = 0;
			int sphereIndex = 0;

			for ( int i = 0; i < gridCount; ++i )
			{
				transform.p.x = ( 2.0f * i - gridCount ) * a;

				for ( int j = 0; j < gridCount; ++j )
				{
					transform.p.z = ( 2.0f * j - gridCount ) * a;
					transform.p.y = RandomFloatRange( -0.25f, 0.125f ) * a;

					assert( hullIndex < hullCount );

					if ( ( i & 1 ) && ( j & 1 ) )
					{
						r3Vec3 p1 = transform.p + RandomVec3( { -a, a, -a }, { a, 2.0f * a, a } );
						r3Vec3 p2 = transform.p + RandomVec3( { -a, a, -a }, { a, 2.0f * a, a } );
						float radius = RandomFloatRange( 0.1f, 0.5f );

						if ( capsuleIndex < sphereIndex )
						{
							assert( capsuleIndex < capsuleCapacity );
							capsules[capsuleIndex].capsule = { p1, p2, radius };
							capsules[capsuleIndex].material = material;
							capsules[capsuleIndex].material.userMaterialId = 1;
							capsuleIndex += 1;
						}
						else
						{
							assert( sphereIndex < capsuleCapacity );
							spheres[sphereIndex].sphere = { p1, radius };
							spheres[sphereIndex].material = material;
							spheres[sphereIndex].material.userMaterialId = 2;
							sphereIndex += 1;
						}
					}

					hulls[hullIndex].hull = &box.base;
					hulls[hullIndex].transform = transform;
					hulls[hullIndex].material = material;
					hulls[hullIndex].material.userMaterialId = 3;

					hullIndex += 1;
				}
			}

			assert( capsuleIndex <= capsuleCapacity );
			assert( hullIndex == hullCount );
			assert( sphereIndex <= sphereCapacity );

			constexpr int meshGridCount = gridCount / 4;
			constexpr int meshCount = meshGridCount * meshGridCount;
			constexpr float b = 4.0f * a;
			constexpr int materialCapacity = 5;

			r3SurfaceMaterial meshMaterials[materialCapacity];

			// Without the building mesh the village still stands, just with no buildings
			r3MeshData* buildingMesh = CreateMeshData( "data/meshes/building.obj", 1.0f, false, false, true, true );

			int materialCount = buildingMesh != nullptr ? buildingMesh->materialCount : 0;
			assert( materialCount <= materialCapacity );

			for ( int i = 0; i < materialCount; ++i )
			{
				meshMaterials[i] = r3DefaultSurfaceMaterial();
				if ( i == 0 )
				{
					meshMaterials[i].friction = 0.0f;
				}
				else if ( i == 1 )
				{
					meshMaterials[i].restitution = 0.5f;
				}
				meshMaterials[i].userMaterialId = i + 42;
			}

			r3CompoundMeshDef* meshes = buildingMesh != nullptr ? new r3CompoundMeshDef[meshCount] : nullptr;
			transform = r3Transform_identity;

			int meshIndex = 0;
			for ( int i = 0; meshes != nullptr && i < meshGridCount; ++i )
			{
				transform.p.x = ( 2.0f * i - meshGridCount ) * b + 0.5f * b;

				for ( int j = 0; j < meshGridCount; ++j )
				{
					transform.p.y = 0.5f * a;
					transform.p.z = ( 2.0f * j - meshGridCount ) * b + 0.5f * b;
					transform.q = r3MakeQuatFromAxisAngle( { 0.0f, 1.0f, 0.0 }, RandomFloatRange( -R3_PI, R3_PI ) );

					assert( meshIndex < meshCount );

					meshes[meshIndex].meshData = buildingMesh;
					meshes[meshIndex].transform = transform;
					meshes[meshIndex].scale = RandomVec3( { 0.5f, 0.5f, 0.5f }, { 2.0f, 2.0f, 2.0f } );

					if ( meshIndex & 1 )
					{
						meshes[meshIndex].scale.x = -meshes[meshIndex].scale.x;
					}

					if ( meshIndex & 3 )
					{
						meshes[meshIndex].scale.z = -meshes[meshIndex].scale.z;
					}

					meshes[meshIndex].materials = meshMaterials;
					meshes[meshIndex].materialCount = materialCount;

					meshIndex += 1;
				}
			}

			assert( meshes == nullptr || meshIndex == meshCount );

			r3CompoundDef def = {};
			def.capsules = capsules;
			def.capsuleCount = capsuleIndex;
			def.hullCount = hullCount;
			def.hulls = hulls;
			def.hullCount = hullCount;
			def.meshes = meshes;
			def.meshCount = meshIndex;
			def.spheres = spheres;
			def.sphereCount = sphereIndex;

			m_compound = r3CreateCompound( &def );

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { -1.0f, -0.5f, 2.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( { 0.0f, 1.0f, 0.0f }, -1.15f * R3_PI );
			r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			(void)r3CreateBakedCompoundShape( groundId, &shapeDef, m_compound );

			delete[] capsules;
			capsules = nullptr;

			delete[] hulls;
			hulls = nullptr;

			delete[] meshes;
			meshes = nullptr;

			delete[] spheres;
			spheres = nullptr;

			DestroyMeshData( buildingMesh );
		}

		m_rayOrigin = { -0.45f * m_worldWidth, 20.0f, -0.45f * m_worldWidth };
	}

	~Village() override
	{
		r3DestroyCompound( m_compound );
	}

	void Keyboard( int key, int action, int mods ) override
	{
		if ( key == 'T' && action == 1 )
		{
			ToggleThirdPerson();
		}
	}

	// Fixed seed so timings compare across runs and builds
	void CreateStressQueries()
	{
		uint32_t savedSeed = g_randomSeed;
		g_randomSeed = 271828;

		float h = 0.45f * m_worldWidth;

		m_stressRays.resize( m_stressRayCount );
		for ( StressRay& ray : m_stressRays )
		{
			ray.origin = { RandomFloatRange( -h, h ), 20.0f, RandomFloatRange( -h, h ) };
			ray.translation = { RandomFloatRange( -10.0f, 10.0f ), -40.0f, RandomFloatRange( -10.0f, 10.0f ) };
		}

		m_stressBoxes.resize( m_stressBoxCount );
		for ( r3AABB& box : m_stressBoxes )
		{
			r3Vec3 center = { RandomFloatRange( -h, h ), RandomFloatRange( 0.0f, 8.0f ), RandomFloatRange( -h, h ) };
			r3Vec3 extents = RandomVec3( { 0.5f, 0.5f, 0.5f }, { 4.0f, 4.0f, 4.0f } );
			box = { center - extents, center + extents };
		}

		g_randomSeed = savedSeed;
	}

	void RunStressQueries()
	{
		r3QueryFilter filter = r3DefaultQueryFilter();

		uint64_t ticks = r3GetTicks();

		int rayHitCount = 0;
		for ( const StressRay& ray : m_stressRays )
		{
			CastClosestContext context = {};
			(void)r3World_CastRay( m_worldId, ray.origin, ray.translation, filter, CastClosestCallback, &context );
			rayHitCount += context.hit ? 1 : 0;
		}

		float rayTime = r3GetMillisecondsAndReset( &ticks );

		VillageBoxQuery query = {};
		for ( r3AABB box : m_stressBoxes )
		{
			query.aabb = box;
			(void)r3World_OverlapAABB( m_worldId, box, filter, VillageBoxQueryFcn, &query );
		}

		float boxTime = r3GetMilliseconds( ticks );

		int rayCount = (int)m_stressRays.size();
		int boxCount = (int)m_stressBoxes.size();

		DrawTextLine( "rays = %d, hits = %d", rayCount, rayHitCount );
		DrawTextLine( "ray time = %.3f ms, ave = %.3f us", rayTime, 1000.0f * rayTime / rayCount );
		DrawTextLine( "aabb queries = %d, shapes = %d, children = %d", boxCount, query.shapeCount, query.childCount );
		DrawTextLine( "aabb time = %.3f ms, ave = %.3f us", boxTime, 1000.0f * boxTime / boxCount );
	}

	bool DrawControls() override
	{
		bool changed = ImGui::Checkbox( "Query Stress", &m_stressQueries );
		changed = ImGui::SliderInt( "Rays", &m_stressRayCount, 1, 100000 ) || changed;
		changed = ImGui::SliderInt( "AABB Queries", &m_stressBoxCount, 1, 100000 ) || changed;

		if ( changed && m_stressQueries )
		{
			CreateStressQueries();
		}

		return true;
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.01f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( transform ), 4.0f );

		DrawTextLine( "surface type = %d", (int)m_userMaterialId );
		DrawTextLine( "compound capsules/hulls/meshes/sphere = %d / %d / %d / %d", m_compound->capsuleCount,
					  m_compound->hullCount, m_compound->meshCount, m_compound->sphereCount );
		DrawTextLine( "compound byte count = %d", m_compound->byteCount );

		int treeBytes = m_compound->nodeCount * (int)sizeof( r3TreeNode );
		int height = m_compound->treeHeight;
		DrawTextLine( "compound tree byte count = %d, height = %d", treeBytes, height );

		int total = 0;
		int drawn = GetLastCompoundDrawStats( &total );
		DrawTextLine( "compound children drawn = %d / %d", drawn, total );
	}

	void Step() override
	{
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
		float moverTimeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		m_mover.Update( moverTimeStep, input.forward, input.right, input.throttle, speedScale );

		if ( m_camera->m_thirdPerson )
		{
			m_camera->m_pivot = m_mover.m_position;
			m_camera->UpdateTransform();
		}

		SetDrawOrigin( m_camera->DrawOrigin() );
		m_mover.Draw();

		DrawTextLine( "third person (T) = %d", m_camera->m_thirdPerson );

		if ( m_stressQueries )
		{
			RunStressQueries();
		}

		r3Vec3 translation = { 10.0f, -40.0f, -5.0f };
		r3QueryFilter filter = r3DefaultQueryFilter();

		{
			CastClosestContext context = {};
			(void)r3World_CastRay( m_worldId, m_rayOrigin, translation, filter, CastClosestCallback, &context );

			DrawLine( m_rayOrigin, r3OffsetPos( m_rayOrigin, translation ), MakeColor( r3_colorAliceBlue ) );
			if ( context.hit )
			{
				r3Pos p1 = context.point;
				r3Pos p2 = p1 + 0.5f * context.normal;
				DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
				DrawPoint( p1, 8.0f, MakeColor( r3_colorLightCoral ) );
				DrawTextLine( "ray hit triangle/child/material = %d / %d / %d", context.triangleIndex, context.childIndex,
							  (int)context.materialId );
			}
			else
			{
				DrawTextLine( "ray miss" );
			}
		}

		{
			CastClosestContext context = {};
			r3Pos origin = m_rayOrigin - r3Vec3{ 1.0f, 0.0f, 1.0f };
			r3ShapeProxy proxy = { &r3Vec3_zero, 1, 0.25f };
			r3World_CastShape( m_worldId, origin, &proxy, translation, filter, CastClosestCallback, &context );

			DrawLine( origin, r3OffsetPos( origin, translation ), MakeColor( r3_colorAliceBlue ) );
			if ( context.hit )
			{
				r3Pos position = r3OffsetPos( origin, context.fraction * translation );
				r3Pos p1 = context.point;
				r3Pos p2 = p1 + 0.5f * context.normal;
				DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
				DrawPoint( p1, 8.0f, MakeColor( r3_colorLightCoral ) );
				r3Sphere sphere = { r3Vec3_zero, 0.25f };
				DrawSolidSphere( { position, r3Quat_identity }, sphere, MakeColor( r3_colorOrchid ) );
				DrawTextLine( "shape hit triangle/child/material = %d / %d / %d", context.triangleIndex, context.childIndex,
							  (int)context.materialId );
			}
			else
			{
				DrawTextLine( "shape miss" );
			}
		}

		{
			bool overlap = false;
			r3Pos origin = { m_rayOrigin.x - 1.0f, 2.0f, m_rayOrigin.z - 1.0f };
			r3ShapeProxy proxy = { &r3Vec3_zero, 1, 0.3f };
			r3World_OverlapShape( m_worldId, origin, &proxy, filter, OverlapResultFcn, &overlap );

			r3HexColor color = overlap ? r3_colorDarkMagenta : r3_colorDarkSeaGreen;
			r3Sphere sphere = { r3Vec3_zero, 0.3f };
			DrawSolidSphere( { origin, r3Quat_identity }, sphere, MakeColor( color ) );
		}

		if ( m_rayOrigin.x > 0.45f * m_worldWidth )
		{
			m_rayOrigin.x = -0.45f * m_worldWidth;
			m_rayOrigin.z += 8.0f;
		}

		if ( m_rayOrigin.z > 0.45f * m_worldWidth )
		{
			m_rayOrigin.z = -0.45f * m_worldWidth;
		}

		float timeStep = 0.0f;
		if ( m_context->pause == false || m_context->singleStep > 0 )
		{
			timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		}

		m_rayOrigin.x += 2.0f * timeStep;

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new Village( context );
	}

	struct StressRay
	{
		r3Pos origin;
		r3Vec3 translation;
	};

	r3CompoundData* m_compound;
	GeometricMover m_mover;
	float m_worldWidth;
	r3Pos m_rayOrigin;

	std::vector<StressRay> m_stressRays;
	std::vector<r3AABB> m_stressBoxes;
	int m_stressRayCount = 1000;
	int m_stressBoxCount = 1000;
	bool m_stressQueries = false;
};

static int sampleVillage = RegisterSample( "Compound", "Village", Village::Create );
