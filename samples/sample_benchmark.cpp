// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "benchmarks.h"
#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "imgui.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <set>

#ifdef RBOX3D_INTERNAL_BENCHMARKS
#include "sat_benchmark.h"
#endif

inline bool operator<( r3BodyId a, r3BodyId b )
{
	uint64_t ua = r3StoreBodyId( a );
	uint64_t ub = r3StoreBodyId( b );
	return ua < ub;
}

class BenchmarkLargePyramid : public Sample
{
public:
	explicit BenchmarkLargePyramid( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 40.0f, -10.0f, 110.0f, { 0.0f, 40.0f, 0.0f } );
		}

		m_shadowSplitFar = 180.0f;

		CreateLargePyramid( m_worldId );

		SetGroundShape( GetGroundShapeId() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkLargePyramid( context );
	}
};

static int sampleLargePyramid = RegisterSample( "Benchmark", "Large Pyramid", BenchmarkLargePyramid::Create );

class BenchmarkWidePyramid : public Sample
{
public:
	explicit BenchmarkWidePyramid( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 5.0f, 80.0f, { 0.0f, 18.0f, 0.0f } );
		}

		CreateWidePyramid( m_worldId );

		SetGroundShape( GetGroundShapeId() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkWidePyramid( context );
	}
};

static int sampleWidePyramid = RegisterSample( "Benchmark", "Wide Pyramid", BenchmarkWidePyramid::Create );

class BenchmarkManyPyramids : public Sample
{
public:
	explicit BenchmarkManyPyramids( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -10.0f, 10.0f, 120.0f, { 0.0f, 5.0f, 0.0f } );
		}

		CreateManyPyramids( m_worldId );

		// float frictionTorque = 5.0f;
		// float hertz = 1.0f;
		// float dampingRatio = 0.7f;
		// bool colorize = true;

		// Human human = {};
		// r3Vec3 position = m_isDebug ? r3Vec3{ 0.0f, 20.0f, 0.0f } : r3Vec3{ 5.0f, 20.0f, 53.0f };
		// CreateHuman( &human, m_worldId, position, frictionTorque, hertz, dampingRatio, 0, nullptr, colorize );

		SetGroundShape( GetGroundShapeId() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkManyPyramids( context );
	}
};

static int sampleManyPyramids = RegisterSample( "Benchmark", "Many Pyramids", BenchmarkManyPyramids::Create );

class BenchmarkRain : public Sample
{
public:
	explicit BenchmarkRain( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 25.0f, 10.0f, 70.0f, r3Pos_zero );
			GetGuiDraw()->drawJoints = false;
		}

		r3Capacity capacity = {};
		GetRainCapacity( &capacity );
		CreateWorld( &capacity );

		CreateRain( m_worldId );
	}

	~BenchmarkRain() override
	{
		DestroyRain();
	}

	void Step() override
	{
		StepRain( m_worldId, m_stepCount );

		// This is for testing adjustable worker count
		// if (m_stepCount == 200)
		//{
		//	m_scheduler->Initialize( 3 );
		//	r3World_SetWorkerCount( m_worldId, 3 );
		//}

		Sample::Step();
	}

	void Render() override
	{
		Sample::Render();
		r3Transform t = { { 0.0f, 0.1f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( t ), 2.0f );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkRain( context );
	}
};

static int sampleRain = RegisterSample( "Benchmark", "Rain", BenchmarkRain::Create );

#if 0
class BenchmarkLargeWorld : public Sample
{
public:
	explicit BenchmarkLargeWorld( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 40.0f, r3Vec3_zero );
		}

		CreateRain( m_worldId );
	}

	~BenchmarkLargeWorld() override
	{
		DestroyRain();
	}

	void Step() override
	{
		StepRain( m_worldId, m_stepCount );

		// This is for testing adjustable worker count
		// if (m_stepCount == 200)
		//{
		//	m_scheduler->Initialize( 3 );
		//	r3World_SetWorkerCount( m_worldId, 3 );
		//}

		Sample::Step();
	}

	void Render() override
	{
		Sample::Render();
		r3Transform transform = { { 0.0f, 0.1f, 0.0f }, r3Quat_identity };
		DrawAxes( transform, 2.0f );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkLargeWorld( context );
	}
};

static int sampleLargeWorld = RegisterSample( "Benchmark", "Large World", BenchmarkLargeWorld::Create );
#endif

class BenchmarkJointGrid : public Sample
{
public:
	explicit BenchmarkJointGrid( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -25.0f, 25.0f, 94.0f, { 30.0f, -30.0f, 30.0f } );
		}

		CreateJointGrid( m_worldId );
	}

	void Render() override
	{
		Sample::Render();
		r3Transform t = { { 0.0f, 0.1f, 0.0f }, r3Quat_identity };
		DrawAxes( r3MakeWorldTransform( t ), 4.0f );

		// transform.p.y = 0.0f;
		// transform.p.z = -5.0f;

		// for (int i = 0; i < 100; ++i)
		//{
		//	transform.p.x = -50.0f;
		//	for (int j = 0; j < 100; ++j)
		//	{
		//		AddSphere( m_scene, transform, 0.5f, r3_colorYellowGreen );
		//		transform.p.x += 1.0f;
		//	}

		//	transform.p.y -= 1.0f;
		//}
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkJointGrid( context );
	}
};

static int sampleJointGrid = RegisterSample( "Benchmark", "Joint Grid", BenchmarkJointGrid::Create );

class FallingBoxes : public Sample
{
public:
	explicit FallingBoxes( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 10.0f, 80.0f, { 0.0f, 20.0f, 0.0f } );
		}

		AddGroundBox( 100.0f );

		{
			constexpr int n = m_isDebug ? 4 : 50;
			float a = 0.5f;

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3BoxHull box = r3MakeCubeHull( a );

			for ( int i = 0; i < n; ++i )
			{
				for ( int j = 0; j < 8; ++j )
				{
					for ( int k = 0; k < 8; ++k )
					{
						bodyDef.position = { -16.0f * a + 4.0f * a * j, 4.0f * a * i + 5.0f * a, -16.0f * a + 4.0f * a * k };
						r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
						r3CreateHullShape( bodyId, &shapeDef, &box.base );
					}
				}
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new FallingBoxes( context );
	}
};

static int sampleFallingBoxes = RegisterSample( "Benchmark", "Falling Boxes", FallingBoxes::Create );

class CandyCups : public Sample
{
public:
	explicit CandyCups( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			float radius = m_isDebug ? 20.0f : 70.0f;
			m_camera->SetView( 45.0f, 20.0f, radius, r3Pos_zero );
		}

		AddGroundBox( 60.0f );

		{
			constexpr int n = m_isDebug ? 4 : 16;
			constexpr int m = m_isDebug ? 4 : 16;

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			m_convex = CreateConvex( 0.6f, 0.0f, 0.95f, 1.0f );
			for ( int i = 0; i < n; ++i )
			{
				for ( int j = 0; j < m; ++j )
				{
					for ( int k = 0; k < m; ++k )
					{
						bodyDef.position = { -10.0f + 2.5f * j, 1.0f * i, -10.0f + 2.5f * k };
						r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
						r3CreateHullShape( bodyId, &shapeDef, m_convex );
					}
				}
			}
		}
	}

	~CandyCups() override
	{
		r3DestroyHull( m_convex );
	}

	r3HullData* CreateConvex( float radius1, float height1, float radius2, float height2 ) const
	{
		constexpr int sideCount = 8;
		const float deltaAlpha = 2.0f * R3_PI / sideCount;

		int vertexCount = 2 * sideCount;
		r3Vec3 vertexBase[2 * sideCount];

		float alpha = 0.0f;
		for ( int sideIndex = 0; sideIndex < sideCount; ++sideIndex )
		{
			r3CosSin cs = r3ComputeCosSin( alpha );

			float x1 = radius1 * cs.cosine;
			float z1 = radius1 * cs.sine;
			float x2 = radius2 * cs.cosine;
			float z2 = radius2 * cs.sine;

			vertexBase[2 * sideIndex + 0] = { x1, height1, z1 };
			vertexBase[2 * sideIndex + 1] = { x2, height2, z2 };
			alpha += deltaAlpha;
		}

		return r3CreateHull( vertexBase, vertexCount, vertexCount );
	}

	static Sample* Create( SampleContext* context )
	{
		return new CandyCups( context );
	}

	r3HullData* m_convex;
};

static int sampleSmallConvexes = RegisterSample( "Benchmark", "Candy Cups", CandyCups::Create );

class BenchmarkExplosion : public Sample
{
public:
	explicit BenchmarkExplosion( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			float radius = m_isDebug ? 15.0f : 30.0f;
			m_camera->SetView( 45.0f, 20.0f, radius, { 0.0f, 0.0f, 0.0f } );
		}

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		m_gridMesh = r3CreateGridMesh( 40, 40, 1.0f, 0, true );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
		r3CreateMeshShape( groundId, &shapeDef, m_gridMesh, r3Vec3_one );

		float hy = 1.0f;

		{
			r3Transform transform;
			transform.p = { 0.0f, hy, -20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, hy, 0.1f, transform );
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 0.0f, hy, 20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, hy, 0.1f, transform );
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { -20.0f, hy, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, hy, 20.0f, transform );
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 20.0f, hy, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, hy, 20.0f, transform );
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		// Using 15 sides rather than 16 to avoid manifold degeneracies
		m_cylinder = r3CreateCylinder( 0.5f, 0.2f, 0.0f, 15 );

		constexpr int n = m_isDebug ? 3 : 16;

		bodyDef.type = r3_dynamicBody;
		shapeDef.explosionScale = 2.0f;

		for ( int i = -n; i <= n; ++i )
		{
			for ( int k = -n; k <= n; ++k )
			{
				bodyDef.position = { 1.0f * i, 0.0f, 1.0f * k };

				r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
				r3CreateHullShape( bodyId, &shapeDef, m_cylinder );
			}
		}

		m_impulse = 1000.0f;

		m_stepWhilePaused = false;
	}

	~BenchmarkExplosion() override
	{
		r3DestroyHull( m_cylinder );
		r3DestroyMesh( m_gridMesh );
	}

	void Explode()
	{
		r3ExplosionDef def = r3DefaultExplosionDef();
		def.radius = 16.0f;
		def.position = { 0.0f, -4.0f, 0.0f };
		def.impulsePerArea = m_impulse;

		r3World_Explode( m_worldId, &def );
	}

	bool DrawControls() override
	{
		ImGui::SliderFloat( "Magnitude", &m_impulse, 0.0f, 2000.0f, "%.0f" );

		if ( ImGui::Button( "Explode" ) )
		{
			Explode();
		}

		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkExplosion( context );
	}

	r3MeshData* m_gridMesh;
	r3HullData* m_cylinder;
	float m_impulse;
};

static int sampleExplosion = RegisterSample( "Benchmark", "Explosion", BenchmarkExplosion::Create );

class BenchmarkHeightField : public Sample
{
public:
	struct Context
	{
		r3Pos point;
		r3Vec3 normal;
		float fraction;
		bool hit;
	};

	static float CastCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId,
							   int triangleIndex, int childIndex, void* context )
	{
		(void)shapeId;
		(void)userMaterialId;
		(void)triangleIndex;
		(void)childIndex;

		Context* rayContext = (Context*)context;
		rayContext->point = point;
		rayContext->normal = normal;
		rayContext->fraction = fraction;
		rayContext->hit = true;
		return fraction;
	}

	explicit BenchmarkHeightField( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 20.0f, 50.0f, r3Pos_zero );
		}

		m_columnCount = 50;
		m_rowCount = 50;
		m_radius = 0.1f;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { -0.5f * m_columnCount, 0.0f, -0.5f * m_rowCount };
		r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

		m_heightField = r3CreateWave( 50, 50, r3Vec3_one, 0.02f, 0.04f, true );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateHeightFieldShape( body, &shapeDef, m_heightField );
	}

	~BenchmarkHeightField() override
	{
		r3DestroyHeightField( m_heightField );
	}

	bool DrawControls() override
	{
		ImGui::SliderFloat( "Radius", &m_radius, 0.0f, 1.0f, "%.1f" );
		return true;
	}

	void Render() override
	{
		Sample::Render();

		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisX ), MakeColor( r3_colorRed ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisY ), MakeColor( r3_colorGreen ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisZ ), MakeColor( r3_colorBlue ) );

		int hitCount = 0;
		int iterationCount = 0;
		int innerIterationCount = 0;

		float delta = m_isDebug ? 2.0f * 0.95f : 0.4f;

		float spanX = 0.94f * 0.5f * m_columnCount;
		float spanZ = 0.96f * 0.5f * m_rowCount;

		uint64_t startTick = r3GetTicks();

		r3Vec3 rayTranslation = { 80000.0f, -80000.0f, 8.0f };

		int castCount = 0;

		for ( float x = -spanX; x <= spanX; x += delta )
		{
			for ( float z = -spanZ; z <= spanZ; z += delta )
			{
				r3Pos rayOrigin = { x, 2.0f, z };

				r3RayResult result = {};
				if ( m_radius == 0.0f )
				{
					result = r3World_CastRayClosest( m_worldId, rayOrigin, rayTranslation, r3DefaultQueryFilter() );
				}
				else
				{
					Context context = {};
					r3ShapeProxy proxy = { &r3Vec3_zero, 1, m_radius };
					r3World_CastShape( m_worldId, rayOrigin, &proxy, rayTranslation, r3DefaultQueryFilter(), CastCallback,
									   &context );

					if ( context.hit )
					{
						result.point = context.point;
						result.normal = context.normal;
						result.fraction = context.fraction;
						result.hit = true;
					}
				}

				castCount += 1;

				if ( result.hit )
				{
					hitCount += 1;
					if ( m_isDebug )
					{
						r3Pos point = result.point;
						DrawLine( point, point + 0.5f * result.normal, MakeColor( r3_colorGreen ) );
						DrawPoint( point, 10.0f, MakeColor( r3_colorGreen ) );

						if ( m_radius > 0.0f )
						{
							r3WorldTransform t = r3WorldTransform_identity;
							t.p = rayOrigin + result.fraction * rayTranslation;
							DrawSphereEx( t, m_radius, MakeColorAlpha( r3_colorPurple, 0.5f ), 0.0f, 0.5f,
										  TRANSPARENT_SHADOW_NONE );
						}

						r3Pos rayEnd = rayOrigin + result.fraction * rayTranslation;
						DrawLine( rayOrigin, rayEnd, MakeColor( r3_colorYellow ) );
						DrawPoint( rayOrigin, 2.0f, MakeColor( r3_colorRed ) );
						DrawPoint( rayEnd, 2.0f, MakeColor( r3_colorRed ) );
					}
				}
				else if ( m_isDebug )
				{
					r3Pos rayEnd = rayOrigin + rayTranslation;
					DrawLine( rayOrigin, rayEnd, MakeColor( r3_colorYellow ) );
					DrawPoint( rayOrigin, 2.0f, MakeColor( r3_colorRed ) );
					DrawPoint( rayEnd, 2.0f, MakeColor( r3_colorRed ) );
				}
			}
		}

		float milliseconds = r3GetMilliseconds( startTick );
		int tickCount = (int)(r3GetTicks() - startTick);
		float aveIterations = float( iterationCount ) / float( castCount );
		float aveInner = float( innerIterationCount ) / float( castCount );

		float aveCastTime = 1000.0f * milliseconds / float( castCount );

		DrawTextLine( "count = %d, hit count = %d, iterations = %d, inner = %d, ticks = %d", castCount, hitCount, iterationCount,
					  innerIterationCount, tickCount );

		DrawTextLine( "ave iterations = %.1f, ave inner = %.1f, ave cast us %.3f", aveIterations, aveInner, aveCastTime );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkHeightField( context );
	}

	r3HeightFieldData* m_heightField;
	int m_columnCount;
	int m_rowCount;
	float m_radius;
};

static int sampleHeightFieldBenchmark = RegisterSample( "Benchmark", "Height Field", BenchmarkHeightField::Create );

class BenchmarkFallingTrees : public Sample
{
public:
	explicit BenchmarkFallingTrees( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 20.0f, 0.0f, 140.0f, { 0.0f, 15.0f, 0.0f } );
		}

		m_gridSize = 100;
		CreateTrees100( m_worldId );
	}

	~BenchmarkFallingTrees() override
	{
		DestroyTrees();
	}

	void Generate()
	{
		ResetProfile();

		CreateWorld( nullptr );

		DestroyTrees();

		if ( m_gridSize == 100 )
		{
			CreateTrees100( m_worldId );
		}
		else if ( m_gridSize == 50 )
		{
			CreateTrees50( m_worldId );
		}
		else
		{
			CreateTrees25( m_worldId );
		}
	}

	bool DrawControls() override
	{
		if ( ImGui::RadioButton( "100cm", &m_gridSize, 100 ) )
		{
			Generate();
		}

		if ( ImGui::RadioButton( "50cm", &m_gridSize, 50 ) )
		{
			Generate();
		}

		if ( ImGui::RadioButton( "25cm", &m_gridSize, 25 ) )
		{
			Generate();
		}

		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkFallingTrees( context );
	}

	int m_gridSize;
};

static int sampleFallingTrees = RegisterSample( "Benchmark", "Falling Trees", BenchmarkFallingTrees::Create );

class BenchmarkMeshDrop : public Sample
{
public:
	explicit BenchmarkMeshDrop( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 140.0f, r3Pos_zero );
			GetGuiDraw()->forceScale = 0.1f;
		}

		CreateMeshDropBenchmark( m_worldId );
	}

	~BenchmarkMeshDrop() override
	{
		DestroyMeshDropBenchmark();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkMeshDrop( context );
	}
};

static int sampleMeshDropBenchmark = RegisterSample( "Benchmark", "Mesh Drop", BenchmarkMeshDrop::Create );

class BenchmarkVillage : public Sample
{
public:
	explicit BenchmarkVillage( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 300.0f, r3Pos_zero );
		}

		r3Capacity capacity = {};
		GetVillageCapacity( &capacity );
		CreateWorld( &capacity );

		CreateVillage( m_worldId );
	}

	~BenchmarkVillage() override
	{
		DestroyVillage();
	}

	void Step() override
	{
		StepVillage( m_worldId, m_stepCount );
		Sample::Step();
	}

	bool DrawControls() override
	{
		ImGui::Checkbox( "Draw Casts", &m_drawCasts );
		ImGui::Checkbox( "Draw Spheres", &m_drawSpheres );
		return true;
	}

	void Render() override
	{
		Sample::Render();

		VillageCurtain curtain = GetVillageCurtain();

		int hitCount = 0;
		for ( int i = 0; i < curtain.castCount; ++i )
		{
			const VillageCast& cast = curtain.casts[i];
			hitCount += cast.hit ? 1 : 0;

			if ( m_drawCasts == false )
			{
				continue;
			}

			r3Pos end = cast.origin + cast.fraction * curtain.translation;
			DrawLine( cast.origin, end, MakeColor( cast.hit ? r3_colorYellow : r3_colorGray ) );

			if ( cast.hit == false )
			{
				continue;
			}

			DrawPoint( cast.point, 4.0f, MakeColor( r3_colorGreen ) );
			DrawLine( cast.point, cast.point + 0.5f * cast.normal, MakeColor( r3_colorGreen ) );

			if ( m_drawSpheres )
			{
				r3WorldTransform transform = r3WorldTransform_identity;
				transform.p = end;
				DrawSphereEx( transform, curtain.radius, MakeColorAlpha( r3_colorPurple, 0.5f ), 0.0f, 0.5f,
							  TRANSPARENT_SHADOW_NONE );
			}
		}

		DrawTextLine( "casts = %d, hits = %d", curtain.castCount, hitCount );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkVillage( context );
	}

	bool m_drawCasts = true;
	bool m_drawSpheres = true;
};

static int sampleVillageBenchmark = RegisterSample( "Benchmark", "Village", BenchmarkVillage::Create );

struct ShapeUserData
{
	int row;
	bool active;
};

class BenchmarkSensor : public Sample
{
public:
	explicit BenchmarkSensor( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 0.0f, 250.0f, { 0.0f, 110.0f, 0.0f } );
		}

		r3World_SetCustomFilterCallback( m_worldId, FilterFcn, this );

		m_activeSensor.row = 0;
		m_activeSensor.active = true;

		{
			float gridSize = 3.0f;

			// These destroy anything they touch, including themselves.
			r3BoxHull box = r3MakeCubeHull( 0.48f * gridSize );
			r3BodyDef bodyDef = r3DefaultBodyDef();

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.isSensor = true;
			shapeDef.enableSensorEvents = true;
			shapeDef.userData = &m_activeSensor;
			shapeDef.baseMaterial.customColor = r3MakeDebugColor( (r3HexColor)0x505050u, r3_debugMaterialMetallic );

			float y = 0.0f;
			float x = -40.0f * gridSize;
			for ( int i = 0; i < 81; ++i )
			{
				bodyDef.position = { x, y, 0.0f };
				r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
				r3CreateHullShape( groundId, &shapeDef, &box.base );
				x += gridSize;
			}
		}

		{
			g_randomSeed = 42;

			float shift = 5.0f;
			float xCenter = 0.5f * shift * m_columnCount;

			r3BodyDef bodyDef = r3DefaultBodyDef();

			r3BoxHull box = r3MakeCubeHull( 0.5f );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.isSensor = true;
			shapeDef.enableSensorEvents = true;

			float yStart = 10.0f;
			m_filterRow = m_rowCount >> 1;

			for ( int j = 0; j < m_rowCount; ++j )
			{
				m_passiveSensors[j].row = j;
				m_passiveSensors[j].active = false;
				shapeDef.userData = m_passiveSensors + j;

				if ( j == m_filterRow )
				{
					shapeDef.enableCustomFiltering = true;
					shapeDef.baseMaterial.customColor = r3_colorFuchsia;
				}
				else
				{
					shapeDef.enableCustomFiltering = false;
					shapeDef.baseMaterial.customColor = 0;
				}

				float y = j * shift + yStart;
				for ( int i = 0; i < m_columnCount; ++i )
				{
					float x = i * shift - xCenter;
					bodyDef.position = { x, y, 0.0f };
					r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
					r3CreateHullShape( groundId, &shapeDef, &box.base );
				}
			}
		}

		m_maxBeginCount = 0;
		m_maxEndCount = 0;
		m_lastStepCount = 0;
	}

	void CreateRow( float y )
	{
		float shift = 5.0f;
		float xCenter = 0.5f * shift * m_columnCount;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.0f;
		bodyDef.linearVelocity = { 0.0f, -5.0f };

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.enableSensorEvents = true;

		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		for ( int i = 0; i < m_columnCount; ++i )
		{
			// stagger bodies to avoid bunching up events into a single update
			float yOffset = RandomFloatRange( -1.0f, 1.0f );
			bodyDef.position = { shift * i - xCenter, y + yOffset, 0.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}
	}

	void Step() override
	{
		Sample::Step();

		if ( m_stepCount == m_lastStepCount )
		{
			return;
		}

		std::set<r3BodyId> zombies;

		r3SensorEvents events = r3World_GetSensorEvents( m_worldId );
		for ( int i = 0; i < events.beginCount; ++i )
		{
			r3SensorBeginTouchEvent* event = events.beginEvents + i;

			// shapes on begin touch are always valid

			ShapeUserData* userData = static_cast<ShapeUserData*>( r3Shape_GetUserData( event->sensorShapeId ) );
			if ( userData->active )
			{
				zombies.emplace( r3Shape_GetBody( event->visitorShapeId ) );
			}
			else
			{
				// Check custom filter correctness
				assert( userData->row != m_filterRow );

				// Modify color while overlapped with a sensor
				r3SurfaceMaterial surfaceMaterial = r3Shape_GetSurfaceMaterial( event->visitorShapeId );
				surfaceMaterial.customColor = r3_colorLime;
				r3Shape_SetSurfaceMaterial( event->visitorShapeId, surfaceMaterial );
			}
		}

		for ( int i = 0; i < events.endCount; ++i )
		{
			r3SensorEndTouchEvent* event = events.endEvents + i;

			if ( r3Shape_IsValid( event->visitorShapeId ) == false )
			{
				continue;
			}

			// Restore color to default
			r3SurfaceMaterial surfaceMaterial = r3Shape_GetSurfaceMaterial( event->visitorShapeId );
			surfaceMaterial.customColor = 0;
			r3Shape_SetSurfaceMaterial( event->visitorShapeId, surfaceMaterial );
		}

		for ( r3BodyId bodyId : zombies )
		{
			r3DestroyBody( bodyId );
		}

		int delay = 0x1F;

		if ( ( m_stepCount & delay ) == 0 )
		{
			CreateRow( 10.0f + m_rowCount * 5.0f );
		}

		m_lastStepCount = m_stepCount;

		m_maxBeginCount = r3MaxInt( events.beginCount, m_maxBeginCount );
		m_maxEndCount = r3MaxInt( events.endCount, m_maxEndCount );
		DrawTextLine( "max begin touch events = %d", m_maxBeginCount );
		DrawTextLine( "max end touch events = %d", m_maxEndCount );
	}

	bool Filter( r3ShapeId idA, r3ShapeId idB )
	{
		ShapeUserData* userData = nullptr;
		if ( r3Shape_IsSensor( idA ) )
		{
			userData = (ShapeUserData*)r3Shape_GetUserData( idA );
		}
		else if ( r3Shape_IsSensor( idB ) )
		{
			userData = (ShapeUserData*)r3Shape_GetUserData( idB );
		}

		if ( userData != nullptr )
		{
			return userData->active == true || userData->row != m_filterRow;
		}

		return true;
	}

	static bool FilterFcn( r3ShapeId idA, r3ShapeId idB, void* context )
	{
		BenchmarkSensor* self = (BenchmarkSensor*)context;
		return self->Filter( idA, idB );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkSensor( context );
	}

	static constexpr int m_columnCount = 40;
	static constexpr int m_rowCount = 40;
	int m_maxBeginCount;
	int m_maxEndCount;
	ShapeUserData m_passiveSensors[m_rowCount];
	ShapeUserData m_activeSensor;
	int m_lastStepCount;
	int m_filterRow;
};

static int benchmarkSensor = RegisterSample( "Benchmark", "Sensor", BenchmarkSensor::Create );

class BenchmarkWasher : public Sample
{
public:
	explicit BenchmarkWasher( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 15.0f, 20.0f, 60.0, { 0.0f, 15.0f, 0.0f } );
		}

		r3Capacity capacity = {};
		GetWasherCapacity( &capacity );
		CreateWorld( &capacity );

		CreateWasher( m_worldId );
		SetGroundShape( GetGroundShapeId() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkWasher( context );
	}
};

static int benchmarkWasher = RegisterSample( "Benchmark", "Washer", BenchmarkWasher::Create );

class BenchmarkLargeWorld : public Sample
{
public:
	explicit BenchmarkLargeWorld( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 10.0f, 250.0f, r3Pos_zero );
		}

		r3Capacity capacity = {};
		GetLargeWorldCapacity( &capacity );
		CreateWorld( &capacity );

		CreateLargeWorld( m_worldId );
	}

	void Step() override
	{
		StepLargeWorld( m_worldId, m_stepCount );
		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkLargeWorld( context );
	}
};

static int sampleLargeWorld = RegisterSample( "Benchmark", "Large World", BenchmarkLargeWorld::Create );

class BenchmarkHull : public Sample
{
public:
	explicit BenchmarkHull( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 15.0f, 5.0f, r3Pos_zero );
		}

		g_randomSeed = 42;

		for ( int i = 0; i < m_capacity; ++i )
		{
			m_points[i] = RandomVec3( { -1.0f, -1.0f, -1.0f }, { 1.0f, 1.0f, 1.0f } );
		}

		m_hull = r3CreateHull( m_points, m_capacity, m_count );
		m_scale = { -1.0f, 1.0f, 1.0f };
		m_transformedHull = r3CloneAndTransformHull( m_hull, r3Transform_identity, m_scale );
	}

	~BenchmarkHull() override
	{
		r3DestroyHull( m_hull );
		r3DestroyHull( m_transformedHull );
	}

	void Render() override
	{
		r3Transform t1 = { { -2.0f, 0.0f, 0.0f }, r3Quat_identity };
		r3Transform t2 = { { 2.0f, 0.0f, 0.0f }, r3Quat_identity };

		DrawHull( r3MakeWorldTransform( t1 ), m_hull, MakeColor( r3_colorGreen ) );
		DrawHull( r3MakeWorldTransform( t2 ), m_transformedHull, MakeColor( r3_colorYellow ) );

		Sample::Render();
	}

	void Step() override
	{
		uint64_t startTick = r3GetTicks();
		float area = 0.0f;
		int trials = m_isDebug ? 200 : 2000;

		for ( int i = 0; i < trials; ++i )
		{
			r3HullData* hull = r3CreateHull( m_points, m_capacity, m_count );
			area += hull->surfaceArea;
			r3DestroyHull( hull );
		}

		float createTime = r3GetMillisecondsAndReset( &startTick );

		float scaledArea = 0.0f;
		for ( int i = 0; i < trials; ++i )
		{
			r3HullData* hull = r3CloneAndTransformHull( m_hull, r3Transform_identity, m_scale );
			scaledArea += hull->surfaceArea;
			r3DestroyHull( hull );
		}

		float cloneTime = r3GetMilliseconds( startTick );

		DrawTextLine( "trials = %d", trials );
		DrawTextLine( "createTime (us) = %.2f, area = %.2f", 1000.0f * createTime / trials, area / trials );
		DrawTextLine( "cloneTime (us) = %.2f, area = %.2f", 1000.0f * cloneTime / trials, scaledArea / trials );
		DrawTextLine( "createTime / cloneTime = %.2f", createTime / cloneTime );
		Sample::Step();
	}

	static Sample* Create( SampleContext* sampleContext )
	{
		return new BenchmarkHull( sampleContext );
	}

	static constexpr int m_capacity = 100;
	static constexpr int m_count = 16;
	r3HullData* m_hull;
	r3HullData* m_transformedHull;
	r3Vec3 m_scale;
	r3Vec3 m_points[m_capacity];
};

static int sampleBenchmarkHull = RegisterSample( "Benchmark", "Hull", BenchmarkHull::Create );

class BenchmarkChains : public Sample
{
public:
	explicit BenchmarkChains( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 15.0f, 50.0f, { 0.0f, 5.0f, 0.0f } );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		m_meshData = r3CreateWaveMesh( 80, 80, 1.0f, 0.5f, 0.05f, 0.01f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateMeshShape( groundId, &shapeDef, m_meshData, r3Vec3_one );

		float linkRadius = 0.125f;
		float linkExtent = 0.25f;
		r3Capsule capsule = { { 0.0f, -linkExtent, 0.0f }, { 0.0f, linkExtent, 0.0f }, linkRadius };

		bodyDef.enableSleep = false;

		int linkCount = 4;

		r3SphericalJointDef jointDef = r3DefaultSphericalJointDef();
		jointDef.base.localFrameA = { { 0.0f, -linkExtent, 0.0f }, r3Quat_identity };
		jointDef.base.localFrameB = { { 0.0f, linkExtent, 0.0f }, r3Quat_identity };
		jointDef.enableSpring = true;
		jointDef.hertz = 1.0f;
		jointDef.dampingRatio = 0.7f;
		jointDef.enableMotor = true;
		jointDef.maxMotorTorque = 1.0f;

		int shapeIndex = 0;

		float x = -1.0f * m_gridCount;
		for ( int rowIndex = 0; rowIndex < m_gridCount; ++rowIndex )
		{
			float z = -1.0f * m_gridCount;
			for ( int columnIndex = 0; columnIndex < m_gridCount; ++columnIndex )
			{
				for ( int i = 0; i < linkCount; ++i )
				{
					bodyDef.position = { x, ( 1.0f - 2.0f * i ) * linkExtent + 3.0f, z };

					bodyDef.type = i == 0 ? r3_staticBody : r3_dynamicBody;

					r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

					r3ShapeId shapeId = r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
					if ( i == linkCount - 1 )
					{
						m_shapeIds[shapeIndex] = shapeId;
						shapeIndex += 1;
					}

					if ( i > 0 )
					{
						jointDef.base.bodyIdB = bodyId;
						r3CreateSphericalJoint( m_worldId, &jointDef );
					}

					jointDef.base.bodyIdA = bodyId;
				}

				z += 2.0f;
			}

			x += 2.0f;
		}

		m_noise = {};
	}

	~BenchmarkChains() override
	{
		r3DestroyMesh( m_meshData );
	}

	void Step() override
	{
		r3Vec3 baseWind = { 20.0f, 0.0f, 0.0f };
		float speed;
		r3Vec3 direction = r3GetLengthAndNormalize( &speed, baseWind );
		r3Vec3 wind = r3MulSV( speed, r3Add( direction, m_noise ) );

		for ( int i = 0; i < m_gridCount * m_gridCount; ++i )
		{
			r3Shape_ApplyWind( m_shapeIds[i], wind, 1.0f, 1.0f, 20.0f, false );
		}

		r3Vec3 rand = RandomVec3( { -0.3f, -0.3f, -0.3f }, { 0.3f, 0.3f, 0.3f } );
		m_noise = r3Lerp( m_noise, rand, 0.05f );

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkChains( context );
	}

	static constexpr int m_gridCount = m_isDebug ? 10 : 25;
	r3ShapeId m_shapeIds[m_gridCount * m_gridCount];
	r3MeshData* m_meshData;
	r3Vec3 m_noise;
};

static int sampleBenchmarkChains = RegisterSample( "Benchmark", "Chains", BenchmarkChains::Create );

class BenchmarkDestruction : public Sample
{
public:
	explicit BenchmarkDestruction( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			if ( m_small )
			{
				m_camera->SetView( 0.0f, 40.0f, 20.0f, { 0.0f, 0.0f, 0.0f } );
			}
			else
			{
				m_camera->SetView( 0.0f, 40.0f, 30.0f, { 0.0f, 0.0f, 0.0f } );
			}
		}

		int bodyCapacity = m_gridCount * m_gridCount * m_gridCount;

		r3Capacity capacity = {};
		capacity.dynamicShapeCount = bodyCapacity;
		capacity.dynamicBodyCount = bodyCapacity;
		capacity.contactCount = m_small ? 10000 : 50000;
		CreateWorld( &capacity );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		m_gridMesh = r3CreateGridMesh( 40, 40, 1.0f, 0, true );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );
		r3CreateMeshShape( groundId, &shapeDef, m_gridMesh, r3Vec3_one );

#if 0
		{
			r3Transform transform;
			transform.p = { 0.0f, 5.0f, -20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			shapeDef.name = "wall1";
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 0.0f, 5.0f, 20.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 20.0f, 5.0f, 0.1f, transform );
			shapeDef.name = "wall2";
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { -20.0f, 5.0f, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			shapeDef.name = "wall3";
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}

		{
			r3Transform transform;
			transform.p = { 20.0f, 5.0f, 0.0f };
			transform.q = r3Quat_identity;
			r3BoxHull wallBox = r3MakeTransformedBoxHull( 0.1f, 5.0f, 20.0f, transform );
			shapeDef.name = "wall4";
			r3CreateHullShape( groundId, &shapeDef, &wallBox.base );
		}
#endif

		m_bodyIds = (r3BodyId*)malloc( bodyCapacity * sizeof( r3BodyId ) );
		memset( m_bodyIds, 0, bodyCapacity * sizeof( r3BodyId ) );
		m_bodyCount = 0;

		m_explosionDef = r3DefaultExplosionDef();
		m_explosionDef.radius = m_extent;
		m_explosionDef.falloff = 0.5f * m_extent;
		m_explosionDef.position = { 0.0f, 2.0f * m_extent, 0.0f };
		m_explosionDef.impulsePerArea = m_small ? 200.0f : 1000.0f;

		m_spawnMilliseconds = 0.0f;
		m_destroyMilliseconds = 0.0f;

		Spawn();
	}

	~BenchmarkDestruction() override
	{
		r3DestroyMesh( m_gridMesh );
		free( m_bodyIds );
	}

	void DestroyBodies()
	{
		uint64_t ticks = r3GetTicks();

		for ( int i = 0; i < m_bodyCount; ++i )
		{
			r3DestroyBody( m_bodyIds[i] );
		}

		m_destroyMilliseconds = r3GetMilliseconds( ticks );
	}

	void Spawn()
	{
		uint64_t ticks = r3GetTicks();

		float a = m_extent / m_gridCount;
		r3BoxHull box = r3MakeBoxHull( 0.8f * a, 0.8f * a, 0.8f * a );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		int randomRange = m_small ? 3 : 2;
		m_bodyCount = 0;
		for ( int i = 0; i < m_gridCount; ++i )
		{
			for ( int j = 0; j < m_gridCount; ++j )
			{
				for ( int k = 0; k < m_gridCount; ++k )
				{
					if ( RandomIntRange( 1, randomRange ) == 1 )
					{
						continue;
					}

					bodyDef.position = { ( 2.0f * i - m_gridCount + 1.0f ) * a, ( 2.0f * j + 1.0f ) * a,
										 ( 2.0f * k - m_gridCount + 1.0f ) * a };

					r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
					r3CreateHullShape( bodyId, &shapeDef, &box.base );

					m_bodyIds[m_bodyCount] = bodyId;
					m_bodyCount += 1;
				}
			}
		}

		r3World_Explode( m_worldId, &m_explosionDef );

		m_spawnMilliseconds = r3GetMilliseconds( ticks );
	}

	void Render() override
	{
		Sample::Render();

		DrawTextLine( "spawn = %.2f ms", m_spawnMilliseconds );
		DrawTextLine( "destroy = %.2f ms", m_destroyMilliseconds );

		float r = m_explosionDef.radius;
		r3Sphere sphere1 = { r3Vec3_zero, r };
		DrawWireSphere( { m_explosionDef.position, r3Quat_identity }, &sphere1, 24, MakeColor( r3_colorAqua ) );

		float rf = r + m_explosionDef.falloff;
		r3Sphere sphere2 = { r3Vec3_zero, rf };
		DrawWireSphere( { m_explosionDef.position, r3Quat_identity }, &sphere2, 24, MakeColor( r3_colorCornsilk ) );
	}

	void Step() override
	{
		Sample::Step();

		int spawnStep = m_small ? 80 : 140;
		if ( m_stepCount % spawnStep == 0 )
		{
			DestroyBodies();
			Spawn();
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkDestruction( context );
	}

	static constexpr bool m_small = m_isDebug;
	static constexpr int m_gridCount = m_small ? 6 : 20;
	static constexpr float m_extent = m_small ? 0.75f : 2.5f;

	r3BodyId* m_bodyIds;
	int m_bodyCount;
	r3ExplosionDef m_explosionDef;
	r3MeshData* m_gridMesh;
	float m_spawnMilliseconds;
	float m_destroyMilliseconds;
};

static int sampleDestruction = RegisterSample( "Benchmark", "Destruction", BenchmarkDestruction::Create );

class BenchmarkJunkyard : public Sample
{
public:
	explicit BenchmarkJunkyard( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 125.0f, r3Pos_zero );
			GetGuiDraw()->drawJoints = false;
		}

		r3Capacity capacity = {};
		GetJunkyardCapacity( &capacity );
		CreateWorld( &capacity );

		CreateJunkyard( m_worldId );

		SetGroundShape( GetGroundShapeId() );
	}

	void Step() override
	{
		if ( m_context->pause == false || m_context->singleStep > 0 )
		{
			StepJunkyard( m_worldId, m_stepCount );
		}

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkJunkyard( context );
	}
};

static int sampleJunkyard = RegisterSample( "Benchmark", "Junkyard", BenchmarkJunkyard::Create );

class BenchmarkConvexPile : public Sample
{
public:
	explicit BenchmarkConvexPile( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 20.0f, 150.0f, { 0.0f, 15.0f, 0.0f } );
		}

		// Watched from 150 m out, so the settled pile sits between 100 and 180 m
		// of view depth and the guessed range stops less than halfway into it.
		m_shadowSplitFar = 180.0f;

		r3Capacity capacity = {};
		GetConvexPileCapacity( &capacity );
		CreateWorld( &capacity );

		CreateConvexPile( m_worldId );

		SetGroundShape( GetGroundShapeId() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkConvexPile( context );
	}
};

static int sampleConvexPile = RegisterSample( "Benchmark", "Convex Pile", BenchmarkConvexPile::Create );

class BenchmarkSpinner : public Sample
{
public:
	explicit BenchmarkSpinner( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 12.0f, 45.0f, { 0.0f, 12.0f, 0.0f } );
		}

		r3Capacity capacity = {};
		GetSpinnerCapacity( &capacity );
		CreateWorld( &capacity );

		CreateSpinner( m_worldId );
	}

	~BenchmarkSpinner() override
	{
		DestroySpinner();
	}

	void Step() override
	{
		Sample::Step();

		DrawTextLine( "spinner angle = %.2f", GetSpinnerAngle() );
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkSpinner( context );
	}
};

static int benchmarkSpinner = RegisterSample( "Benchmark", "Spinner", BenchmarkSpinner::Create );

class BenchmarkSleep : public Sample
{
public:
	explicit BenchmarkSleep( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -10.0f, 25.0f, 100.0f, { 0.0f, 3.0f, 0.0f } );
		}

		r3Capacity capacity = {};
		GetSleepCapacity( &capacity );
		CreateWorld( &capacity );

		CreateSleep( m_worldId );
		SetGroundShape( GetGroundShapeId() );
	}

	void Step() override
	{
		if ( m_context->pause == false || m_context->singleStep > 0 )
		{
			StepSleep( m_worldId, m_stepCount );
		}

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkSleep( context );
	}
};

static int benchmarkSleep = RegisterSample( "Benchmark", "Sleep", BenchmarkSleep::Create );

#ifdef RBOX3D_INTERNAL_BENCHMARKS

// GJK versus SAT on hull pairs held inside the speculative margin. Times are per query and smoothed over frames.
class BenchmarkSeparatingAxis : public Sample
{
public:
	explicit BenchmarkSeparatingAxis( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 15.0f, 4.0f, r3Pos_zero );
		}

		m_data = CreateSatBenchmark( (SatHullType)m_typeA, (SatHullType)m_typeB );
	}

	~BenchmarkSeparatingAxis() override
	{
		DestroySatBenchmark( m_data );
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool HasProfile() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		const char* hullNames[] = { "Complex", "Rock", "Cylinder" };
		static_assert( IM_ARRAYSIZE( hullNames ) == satHull_count );

		ImGui::PushItemWidth( 8.0f * ImGui::GetFontSize() );

		bool changed = ImGui::Combo( "Hull A", &m_typeA, hullNames, IM_ARRAYSIZE( hullNames ) );
		changed = ImGui::Combo( "Hull B", &m_typeB, hullNames, IM_ARRAYSIZE( hullNames ) ) || changed;
		if ( changed )
		{
			DestroySatBenchmark( m_data );
			m_data = CreateSatBenchmark( (SatHullType)m_typeA, (SatHullType)m_typeB );
			m_resetAverage = true;
		}

		m_resetAverage = ImGui::Checkbox( "Inscribed Sphere", &m_inscribedSphere ) || m_resetAverage;
		m_resetAverage = ImGui::Checkbox( "Warm Start GJK", &m_warmStart ) || m_resetAverage;
		ImGui::SliderInt( "Pair", &m_pairIndex, 0, SAT_PAIR_COUNT - 1 );

		ImGui::PopItemWidth();
		return true;
	}

	void Render() override
	{
		r3Transform transformB = m_data->transforms[m_pairIndex];
		r3WorldTransform worldA = r3MakeWorldTransform( r3Transform_identity );
		r3WorldTransform worldB = r3MakeWorldTransform( transformB );

		DrawHull( worldA, m_data->hullA, MakeColor( r3_colorGreen ) );
		DrawHull( worldB, m_data->hullB, MakeColor( r3_colorCyan ) );

		r3DistanceInput input = {};
		input.proxyA = { r3GetHullPoints( m_data->hullA ), m_data->hullA->vertexCount, 0.0f };
		input.proxyB = { r3GetHullPoints( m_data->hullB ), m_data->hullB->vertexCount, 0.0f };
		input.transform = transformB;
		input.useRadii = false;

		r3SimplexCache cache = {};
		r3DistanceOutput output = r3ShapeDistance( &input, &cache, nullptr, 0 );

		r3Pos pA = r3TransformWorldPoint( worldA, output.pointA );
		r3Pos pB = r3TransformWorldPoint( worldA, output.pointB );
		DrawPoint( pA, 8.0f, MakeColor( r3_colorRed ) );
		DrawPoint( pB, 8.0f, MakeColor( r3_colorYellow ) );
		DrawLine( pA, pB, MakeColor( r3_colorWhite ) );

		Sample::Render();
	}

	void Step() override
	{
		EnableSatInscribedSphere( m_data, m_inscribedSphere );

		int repeatCount = m_isDebug ? 1 : 10;
		SatBenchmarkResult result = RunSatBenchmark( m_data, repeatCount, m_warmStart );

		float scale = 1000.0f / result.queryCount;
		float distanceTime = scale * result.distanceMs;
		float satTime = scale * result.satMs;

		if ( m_resetAverage )
		{
			m_distanceTime = distanceTime;
			m_satTime = satTime;
			m_resetAverage = false;
		}
		else
		{
			float alpha = 0.05f;
			m_distanceTime = r3LerpFloat( m_distanceTime, distanceTime, alpha );
			m_satTime = r3LerpFloat( m_satTime, satTime, alpha );
		}

		DrawTextLine( "pairs = %d, queries per frame = %d", SAT_PAIR_COUNT, result.queryCount );
		DrawTextLine( "GJK (us) = %.3f, iterations = %.2f", m_distanceTime, result.averageIterations );
		DrawTextLine( "SAT (us) = %.3f", m_satTime );
		DrawTextLine( "SAT / GJK = %.2f", m_satTime / m_distanceTime );
		DrawTextLine( "target dist = %.4f, avg dist = %.4f, avg sep = %.4f", m_data->targetDistance,
					  result.averageDistance, result.averageSeparation );

		if ( result.earlyReturnCount > 0 )
		{
			DrawTextLine( "SAT early returns = %d", result.earlyReturnCount );
		}

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BenchmarkSeparatingAxis( context );
	}

	SatBenchmarkData* m_data;
	int m_typeA = satHull_complex;
	int m_typeB = satHull_complex;
	int m_pairIndex = 0;
	bool m_inscribedSphere = true;
	bool m_warmStart = false;
	bool m_resetAverage = true;
	float m_distanceTime = 0.0f;
	float m_satTime = 0.0f;
};

static int sampleSeparatingAxis = RegisterSample( "Benchmark", "SAT vs GJK", BenchmarkSeparatingAxis::Create );

#endif
