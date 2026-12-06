// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "human.h"
#include "imgui.h"
#include "sample.h"
#include "stability.h"

#include "rebox3d/rebox3d.h"

// Builds an identical box stack a long way from the origin to show off double precision world
// positions. With double precision on, a stack at 1e7 settles exactly like one at the origin and
// renders crisply because the debug draw origin tracks the content. A float build of the same
// sample keeps full speed but loses sub-meter resolution far out, so the stack snaps to a coarse
// grid and jitters. The settled height readout stays put at any offset in double, and drifts in float.
class FarStack : public Sample
{
public:
	static constexpr float m_maxOffset = 10000.0f;

	explicit FarStack( SampleContext* context )
		: Sample( context )
	{
		// Double precision opens at the dramatic offset, float opens at the origin so it is usable
		// out of the box. Either way the slider sweeps the full range.
		m_offsetKilometers = r3IsDoublePrecision() ? m_maxOffset : 0.0f;
		m_columnCount = 6;

		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 8.0f, 16.0f, { 0.0f, 2.0f, 0.0f } );
		}

		BuildScene();
	}

	// Place the ground and stack at the current offset and aim the camera at them. The draw origin
	// rides the camera eye, so the float renderer works in a small relative frame near the content
	// no matter how large the offset.
	void BuildScene()
	{
		r3Pos base = { 1000.0f * m_offsetKilometers, 0.0f, 0.0f };
		m_base = base;
		m_camera->m_pivot = r3OffsetPos( base, { 0.0f, 2.0f, 0.0f } );
		m_camera->UpdateTransform();

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.name = "ground";
		bodyDef.position = r3OffsetPos( base, { 0.0f, -1.0f, 0.0f } );
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull groundHull = r3MakeBoxHull( 12.0f, 1.0f, 12.0f );
		r3ShapeId groundShapeId = r3CreateHullShape( groundId, &shapeDef, &groundHull.base );
		SetGroundShape( groundShapeId );

		r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		r3BodyDef boxDef = r3DefaultBodyDef();
		boxDef.type = r3_dynamicBody;
		r3ShapeDef boxShape = r3DefaultShapeDef();

		m_topBodyId = r3_nullBodyId;
		for ( int i = 0; i < m_columnCount; ++i )
		{
			// A small alternating skew so a float build visibly drifts rather than balancing by luck.
			float skew = 0.02f * ( i & 1 ? 1.0f : -1.0f );
			boxDef.position = r3OffsetPos( base, { skew, 0.5f + 1.0f * i, 0.0f } );
			r3BodyId body = r3CreateBody( m_worldId, &boxDef );
			r3CreateHullShape( body, &boxShape, &box.base );
			m_topBodyId = body;
		}
	}

	void Rebuild()
	{
		r3Capacity capacity = {};
		CreateWorld( &capacity );
		BuildScene();
	}

	bool DrawControls() override
	{
		const float presets[] = { 0.0f, 10.0f, 100.0f, 1000.0f, m_maxOffset };
		const char* labels[] = { "origin", "10km", "100km", "1000km", "10000km" };
		for ( int i = 0; i < 5; ++i )
		{
			if ( ImGui::Button( labels[i] ) )
			{
				m_offsetKilometers = presets[i];
				Rebuild();
			}
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		// Height of the top box above the ground, measured in the offset's own frame. This holds
		// steady at any offset under double precision and drifts once float runs out of resolution.
		r3Vec3 top = r3SubPos( r3Body_GetWorldCenter( m_topBodyId ), m_base );

		DrawTextLine( "double precision: %s", r3IsDoublePrecision() ? "ON" : "OFF" );
		DrawTextLine( "world offset: %.1f km", m_offsetKilometers );
		DrawTextLine( "top box height above ground: %.4f m", top.y );
	}

	static Sample* Create( SampleContext* context )
	{
		return new FarStack( context );
	}

	float m_offsetKilometers;
	int m_columnCount;
	r3BodyId m_topBodyId;
	r3Pos m_base; // world position of the offset content, the frame the height readout uses
};

static int sampleLargeWorld = RegisterSample( "World", "Far Stack", FarStack::Create );

class FarPyramid : public Sample
{
public:
	static constexpr float m_offsetKilometers = 10000.0f;

	explicit FarPyramid( SampleContext* context )
		: Sample( context )
	{
		r3Pos base = { 1000.0f * m_offsetKilometers, 0.0f, 0.0f };

		if ( context->restart == false )
		{
			m_camera->SetView( 40.0f, -10.0f, 60.0f, r3OffsetPos( base, { 0.0f, 20.0f, 0.0f } ) );
		}

		int baseCount = 40;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = r3OffsetPos( base, { 0.0f, -1.0f, 0.0f } );
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BoxHull groundHull = r3MakeBoxHull( 400.0f, 1.0f, 400.0f );
		r3ShapeId groundShapeId = r3CreateHullShape( groundId, &shapeDef, &groundHull.base );
		SetGroundShape( groundShapeId );

		float h = 0.5f;
		float shift = h;
		r3BoxHull box = r3MakeBoxHull( h, h, h );
		shapeDef.density = 100.0f;
		bodyDef.type = r3_dynamicBody;
		for ( int i = 0; i < baseCount; ++i )
		{
			float y = ( 2.0f * i + 1.0f ) * shift;
			for ( int j = i; j < baseCount; ++j )
			{
				float x = ( i + 1.0f ) * shift + 2.0f * ( j - i ) * shift - h * baseCount;
				bodyDef.position = r3OffsetPos( base, { x, y, 0.0f } );
				r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
				r3CreateHullShape( bodyId, &shapeDef, &box.base );
			}
		}
	}

	void Step() override
	{
		Sample::Step();

		DrawTextLine( "double precision: %s", r3IsDoublePrecision() ? "ON" : "OFF" );
		DrawTextLine( "pyramid built %.0f km from the world origin", m_offsetKilometers );
	}

	static Sample* Create( SampleContext* context )
	{
		return new FarPyramid( context );
	}
};

static int sampleFarPyramid = RegisterSample( "World", "Far Pyramid", FarPyramid::Create );

class FarRagdolls : public Sample
{
public:
	static constexpr int m_count = 20;
	static constexpr float m_offsetKilometers = 1000.0f;

	explicit FarRagdolls( SampleContext* context )
		: Sample( context )
	{
		r3Pos base = { 1000.0f * m_offsetKilometers, 0.0f, 0.0f };

		if ( context->restart == false )
		{
			m_camera->SetView( 180.0f, 30.0f, 20.0f, base );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = r3OffsetPos( base, { 0.0f, -1.0f, 0.0f } );
		r3BodyId groundId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		m_groundMesh = r3CreateGridMesh( 20, 20, 1.0f, 1, true );
		r3CreateMeshShape( groundId, &shapeDef, m_groundMesh, r3Vec3_one );

		for ( int i = 0; i < m_count; ++i )
		{
			r3Vec3 offset = {
				0.15f * ( i - 0.5f * m_count ),
				2.0f + 0.25f * i,
				0.15f * ( 0.5f * m_count - i ),
			};
			r3Pos position = r3OffsetPos( base, offset );
			float torque = 10.0f;
			float hertz = 0.5f;
			float damping = 0.7f;
			CreateHuman( m_humans + i, m_worldId, position, torque, hertz, damping, i, nullptr, false );
		}
	}

	~FarRagdolls() override
	{
		r3DestroyMesh( m_groundMesh );
	}

	void Step() override
	{
		Sample::Step();

		DrawTextLine( "double precision: %s", r3IsDoublePrecision() ? "ON" : "OFF" );
		DrawTextLine( "%d ragdolls piled %.0f km from the world origin", m_count, m_offsetKilometers );
	}

	static Sample* Create( SampleContext* context )
	{
		return new FarRagdolls( context );
	}

	r3MeshData* m_groundMesh;
	Human m_humans[m_count] = {};
};

static int sampleFarRagdolls = RegisterSample( "World", "Far Ragdolls", FarRagdolls::Create );

// The Mesh Drop unit test, run 1000 km out in both x and z. A field of thin boxes rains onto a
// wave mesh and must come to rest. Continuous collision and the contact solver work in delta
// space, so the pile settles far from the origin exactly as it does at the origin. Past 300 steps
// any body still moving trips the failure readout, the same check the unit test uses.
class FarMeshDrop : public Sample
{
public:
	static constexpr float m_offsetKilometers = 1000.0f;

	explicit FarMeshDrop( SampleContext* context )
		: Sample( context )
	{
		r3Pos base = { 1000.0f * m_offsetKilometers, 0.0f, 1000.0f * m_offsetKilometers };

		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 20.0f, base );
			GetGuiDraw()->forceScale = 0.1f;
		}

		m_data = CreateMeshDrop( m_worldId, base );
		m_failed = false;
	}

	~FarMeshDrop() override
	{
		DestroyMeshDrop( &m_data );
	}

	void Step() override
	{
		Sample::Step();

		// Once the pile should have settled, any remaining body motion means it did not come to
		// rest far from the origin.
		if ( m_failed == false && m_stepCount >= 300 )
		{
			r3BodyEvents bodyEvents = r3World_GetBodyEvents( m_worldId );
			if ( bodyEvents.moveCount > 0 )
			{
				m_failed = true;
			}
		}

		DrawTextLine( "double precision: %s", r3IsDoublePrecision() ? "ON" : "OFF" );
		DrawTextLine( "mesh drop running %.0f km from the world origin", m_offsetKilometers );
		if ( m_failed )
		{
			DrawTextLine( "failed!" );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new FarMeshDrop( context );
	}

	MeshDropData m_data;
	bool m_failed;
};

static int sampleFarMeshDrop = RegisterSample( "World", "Far Mesh Drop", FarMeshDrop::Create );
