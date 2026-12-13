// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

// A busy showcase scene for the current special-relativity solver. The same
// arena runs with SR on and off so the two renders can be compared side by side.
// The observer variant additionally draws every body at the retarded time its
// light reaches the camera, which makes finite light speed visible in the scene.

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

#include <math.h>
#include <stdio.h>

namespace
{
const float kLaneY = 2.0f;
const float kLaneA = -7.0f;
const float kLaneB = 0.0f;
const float kLaneC = 7.0f;
const double kSpeedOfLight = 20.0;
const double kRequestedBetaC = 2.5;
const int kTrailSamples = 40;
const int kMaxRenderItems = 64;
const int kHistoryCapacity = 2048;

enum class GauntletMode
{
	Lab,
	Observed,
};

// One drawable body. The observed mode samples these from the history ring
// instead of using the live transforms.
struct RenderItem
{
	r3BodyId body;
	r3BodyType type;
	bool isSphere;
	bool moves;
	r3Vec3 extents;
	float radius;
	r3HexColor color;
	r3Pos drawP;
	r3Quat drawQ;
	r3HexColor drawColor;
	float drawSpeed;
	double emissionTime;
	double delay;
};

struct ItemSample
{
	r3Pos p;
	r3Quat q;
	r3HexColor color;
	float speed;
};

struct Snapshot
{
	double time;
	ItemSample items[kMaxRenderItems];
};

struct Trail
{
	r3Pos points[kTrailSamples];
	int head;
	int count;
};

void TrailReset( Trail* trail )
{
	trail->head = 0;
	trail->count = 0;
}

void TrailPush( Trail* trail, r3Pos point )
{
	trail->points[trail->head] = point;
	trail->head = ( trail->head + 1 ) % kTrailSamples;
	if ( trail->count < kTrailSamples )
	{
		trail->count += 1;
	}
}

void DrawTrail( const Trail* trail, r3HexColor color )
{
	if ( trail->count < 2 )
	{
		return;
	}
	int start = ( trail->head - trail->count + kTrailSamples ) % kTrailSamples;
	for ( int i = 1; i < trail->count; ++i )
	{
		r3Pos a = trail->points[( start + i - 1 ) % kTrailSamples];
		r3Pos b = trail->points[( start + i ) % kTrailSamples];
		float fade = (float)i / (float)trail->count;
		DrawLineEx( a, b, MakeColorAlpha( color, 0.12f + 0.72f * fade ), 2.0f,
					OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	}
}

r3HexColor LerpColor( r3HexColor a, r3HexColor b, float t )
{
	t = r3ClampFloat( t, 0.0f, 1.0f );
	uint32_t ua = (uint32_t)a;
	uint32_t ub = (uint32_t)b;
	float ar = (float)( ( ua >> 16 ) & 0xFFu );
	float ag = (float)( ( ua >> 8 ) & 0xFFu );
	float ab = (float)( ua & 0xFFu );
	float br = (float)( ( ub >> 16 ) & 0xFFu );
	float bg = (float)( ( ub >> 8 ) & 0xFFu );
	float bb = (float)( ub & 0xFFu );
	uint32_t r = (uint32_t)( ar + ( br - ar ) * t );
	uint32_t g = (uint32_t)( ag + ( bg - ag ) * t );
	uint32_t blue = (uint32_t)( ab + ( bb - ab ) * t );
	return (r3HexColor)( ( r << 16 ) | ( g << 8 ) | blue );
}

void ConfigureRelativity( r3WorldId worldId, bool sr )
{
	r3World_SetRelativityMode( worldId, sr ? r3_relativitySpecial : r3_relativityOff );
	r3World_SetGravityModel( worldId, r3_gravityModelOff );
	if ( sr )
	{
		r3World_SetSpeedOfLight( worldId, kSpeedOfLight );
		r3World_SetContractShapes( worldId, true );
		r3World_SetEnergyAccounting( worldId, true );
		r3World_SetMaxGamma( worldId, 5.0 );
	}
	else
	{
		r3World_SetContractShapes( worldId, false );
		r3World_SetEnergyAccounting( worldId, false );
	}
}

void DrawAffineBox( r3AffineTransform affine, r3Vec3 e, Vec4 color )
{
	const float signs[2] = { -1.0f, 1.0f };
	r3Pos corners[8];
	for ( int xi = 0; xi < 2; ++xi )
	{
		for ( int yi = 0; yi < 2; ++yi )
		{
			for ( int zi = 0; zi < 2; ++zi )
			{
				r3Vec3 local = { signs[xi] * e.x, signs[yi] * e.y, signs[zi] * e.z };
				corners[( xi << 2 ) | ( yi << 1 ) | zi] = r3TransformAffinePoint( affine, local );
			}
		}
	}

	const int edges[12][2] = {
		{ 0, 4 }, { 4, 5 }, { 5, 1 }, { 1, 0 }, { 2, 6 }, { 6, 7 },
		{ 7, 3 }, { 3, 2 }, { 0, 2 }, { 4, 6 }, { 5, 7 }, { 1, 3 },
	};
	for ( int i = 0; i < 12; ++i )
	{
		DrawLineEx( corners[edges[i][0]], corners[edges[i][1]], color, 1.5f,
					OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	}
}

void DrawAffineWireSphere( r3AffineTransform affine, float radius, Vec4 color )
{
	const int segments = 32;
	r3Pos previous[3] = {};
	for ( int circle = 0; circle < 3; ++circle )
	{
		for ( int i = 0; i <= segments; ++i )
		{
			float angle = 6.2831853f * (float)i / (float)segments;
			float c = radius * cosf( angle );
			float s = radius * sinf( angle );
			r3Vec3 local = { 0.0f, 0.0f, 0.0f };
			if ( circle == 0 )
			{
				local = { c, s, 0.0f };
			}
			else if ( circle == 1 )
			{
				local = { c, 0.0f, s };
			}
			else
			{
				local = { 0.0f, c, s };
			}
			r3Pos point = r3TransformAffinePoint( affine, local );
			if ( i > 0 )
			{
				DrawLineEx( previous[circle], point, color, 1.5f, OVERLAY_THICKNESS_PIXELS,
							OVERLAY_OCCLUSION_HIDE );
			}
			previous[circle] = point;
		}
	}
}

class RelativisticGauntlet : public Sample
{
public:
	RelativisticGauntlet( SampleContext* context, GauntletMode mode )
		: Sample( context )
	{
		m_observed = mode == GauntletMode::Observed;
		// The retarded solver needs sub-light sources, so observer mode always
		// runs the relativistic world regardless of the command line.
		m_sr = m_observed ? true : ( context->relativityOff == false );
		m_time = 0.0f;
		m_shadowSplitNear = 1.0f;
		m_shadowSplitFar = 60.0f;
		m_heatAdded = 0.0;
		m_movingSurfaceWork = 0.0;
		m_sensorBegins = 0;
		m_sensorEnds = 0;
		m_labEnergy = 0.0;
		m_internalEnergy = 0.0;
		m_maxBeta = 0.0;
		m_properLag = 0.0;
		m_bodyCount = 0;
		m_shapeCount = 0;
		m_itemCount = 0;
		m_historyHead = 0;
		m_historyCount = 0;
		m_itemBallA = -1;
		m_itemBallB = -1;
		m_itemBallC = -1;

		for ( int i = 0; i < 3; ++i )
		{
			TrailReset( &m_trails[i] );
		}

		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 36.0f, 30.0f, { 0.0f, 1.4f, 0.0f } );
		}

		ConfigureRelativity( m_worldId, m_sr );
		BuildArena();

		if ( m_observed )
		{
			m_itemBallA = FindItem( m_ballA );
			m_itemBallB = FindItem( m_ballB );
			m_itemBallC = FindItem( m_ballC );
			m_itemPaddleX = FindItem( m_paddleX );
			RecordSnapshot( 0.0 );
			UpdateObserved( 0.0 );
		}
	}

	void Step() override
	{
		if ( m_observed )
		{
			// Let the base step own physics, picking and profiling, but suppress
			// the live-shape draw. The observed pass below draws the same bodies
			// at their light-time-delayed poses instead.
			r3DebugDraw* guiDraw = GetGuiDraw();
			bool savedShapes = guiDraw->drawShapes;
			guiDraw->drawShapes = false;
			Sample::Step();
			guiDraw->drawShapes = savedShapes;
		}
		else
		{
			Sample::Step();
		}

		if ( m_didStep )
		{
			m_time += 1.0f / m_context->hertz;
		}
		else
		{
			return;
		}

		r3EnergyBudget budget = r3World_GetEnergyBudget( m_worldId );
		m_heatAdded += budget.heatAdded;
		m_movingSurfaceWork += budget.externalWork;

		r3SensorEvents events = r3World_GetSensorEvents( m_worldId );
		m_sensorBegins += events.beginCount;
		m_sensorEnds += events.endCount;

		m_labEnergy = 0.0;
		m_internalEnergy = 0.0;
		m_maxBeta = 0.0;
		for ( int i = 0; i < m_bodyCount; ++i )
		{
			r3BodyId bodyId = m_bodies[i];
			if ( r3Body_GetType( bodyId ) != r3_dynamicBody )
			{
				continue;
			}
			r3BodyEnergyBreakdown breakdown = r3Body_GetEnergyBreakdown( bodyId );
			m_labEnergy += breakdown.labTranslationalKineticEnergy;
			m_internalEnergy += breakdown.restFrameHeat;
			double beta = r3Body_GetSpeed( bodyId ) / kSpeedOfLight;
			if ( beta > m_maxBeta )
			{
				m_maxBeta = beta;
			}
		}

		m_properLag = (double)m_time - r3Body_GetProperTime( m_ballC );
		if ( m_properLag < 0.0 )
		{
			m_properLag = 0.0;
		}

		if ( m_observed )
		{
			RecordSnapshot( (double)m_time );
			UpdateObserved( (double)m_time );
			return;
		}

		TrailPush( &m_trails[0], r3Body_GetPosition( m_ballA ) );
		TrailPush( &m_trails[1], r3Body_GetPosition( m_ballB ) );
		TrailPush( &m_trails[2], r3Body_GetPosition( m_ballC ) );

		ApplyHeatTint();
	}

	void Render() override
	{
		if ( m_observed )
		{
			DrawObservedItems();
		}

		DrawGroundGrid( 44 );

		// Lane markers and start/finish lines give the arena a readable structure.
		DrawLine( { -18.0f, 0.02f, kLaneA }, { 18.0f, 0.02f, kLaneA },
				  MakeColorAlpha( r3_colorDimGray, 0.7f ) );
		DrawLine( { -18.0f, 0.02f, kLaneB }, { 18.0f, 0.02f, kLaneB },
				  MakeColorAlpha( r3_colorDimGray, 0.7f ) );
		DrawLine( { -18.0f, 0.02f, kLaneC }, { 18.0f, 0.02f, kLaneC },
				  MakeColorAlpha( r3_colorDimGray, 0.7f ) );
		DrawLine( { -15.0f, 0.03f, -12.0f }, { -15.0f, 0.03f, 12.0f },
				  MakeColorAlpha( r3_colorGray, 0.7f ) );
		DrawLine( { 16.0f, 0.03f, -12.0f }, { 16.0f, 0.03f, 12.0f },
				  MakeColorAlpha( r3_colorGray, 0.7f ) );

		DrawString3D( { -15.0f, 5.4f, kLaneA }, MakeColor( r3_colorWhite ),
				  "1  TARGET IMPACT / RESTITUTION" );
		DrawString3D( { -15.0f, 5.4f, kLaneB }, MakeColor( r3_colorWhite ),
				  "2  HEAD-ON IMPACT / MOVING PADDLE" );
		DrawString3D( { -15.0f, 5.4f, kLaneC }, MakeColor( r3_colorWhite ),
				  "3  FAST SENSOR PASS / CALORIMETER" );

		if ( m_observed == false )
		{
			DrawTrail( &m_trails[0], r3_colorCyan );
			DrawTrail( &m_trails[1], r3_colorOrange );
			DrawTrail( &m_trails[2], r3_colorMagenta );

			DrawContractionOutline( m_ballA, 0.8f, MakeColor( r3_colorWhite ) );
			DrawContractionOutline( m_ballB, 0.8f, MakeColor( r3_colorCyan ) );
			DrawContractionOutline( m_ballC, 0.9f, MakeColor( r3_colorCyan ) );
			DrawBoxOutline( m_targetA, m_targetAExtents, MakeColor( r3_colorSteelBlue ) );
			DrawBoxOutline( m_targetB, m_targetBExtents, MakeColor( r3_colorSteelBlue ) );
			DrawBoxOutline( m_calorimeter, m_calorimeterExtents, MakeColor( r3_colorOrangeRed ) );
		}

		// The sensor gate is drawn explicitly because the auto renderer fades sensors.
		r3WorldTransform gateTransform = r3Body_GetTransform( m_gate );
		r3BoxHull gate = r3MakeBoxHull( 0.08f, 2.2f, 1.4f );
		DrawHull( gateTransform, &gate.base,
				  MakeColor( m_sensorBegins > 0 ? r3_colorLime : r3_colorGreen ) );

		if ( m_observed )
		{
			DrawObservedOverlays();
		}
		else
		{
			DrawBodyLabel( m_ballA, "A 0.60c" );
			DrawBodyLabel( m_ballB, "B 0.85c" );
			char buffer[96];
			snprintf( buffer, sizeof( buffer ), "C %.3fc (req %.2fc)",
					  r3Body_GetSpeed( m_ballC ) / kSpeedOfLight, kRequestedBetaC );
			DrawBodyLabel( m_ballC, buffer );

			DrawPaddleTipLabel();
		}

		DrawSceneText();
	}

	static Sample* Create( SampleContext* context )
	{
		return new RelativisticGauntlet( context, GauntletMode::Lab );
	}

	static Sample* CreateObserved( SampleContext* context )
	{
		return new RelativisticGauntlet( context, GauntletMode::Observed );
	}

private:
	void BuildArena()
	{
		m_ballA = CreateBall( { -15.0f, kLaneY, kLaneA }, { 12.0f, 0.0f, 0.0f }, 0.8f, 650.0f,
							  0.75f, r3_colorCyan );
		m_ballB = CreateBall( { 17.0f, kLaneY, kLaneB }, { -17.0f, 0.0f, 0.0f }, 0.8f, 700.0f, 0.8f,
							  r3_colorOrange );
		m_ballC = CreateBall( { -17.0f, kLaneY, kLaneC }, { 50.0f, 0.0f, 0.0f }, 0.9f, 350.0f, 0.4f,
							  r3_colorMagenta );

		// Walls and floor.
		r3Vec3 wallExtents = { 0.5f, 2.5f, 12.5f };
		CreateBox( r3_staticBody, { -20.5f, kLaneY, 0.0f }, r3Quat_identity, r3Vec3_zero,
				   r3Vec3_zero, wallExtents, 400.0f, 0.25f, 0.55f, r3_colorDarkSlateGray );
		CreateBox( r3_staticBody, { 20.5f, kLaneY, 0.0f }, r3Quat_identity, r3Vec3_zero,
				   r3Vec3_zero, wallExtents, 400.0f, 0.25f, 0.55f, r3_colorDarkSlateGray );
		CreateBox( r3_staticBody, { 0.0f, kLaneY, -12.5f }, r3Quat_identity, r3Vec3_zero,
				   r3Vec3_zero, { 20.5f, 2.5f, 0.5f }, 400.0f, 0.25f, 0.55f,
				   r3_colorDarkSlateGray );
		CreateBox( r3_staticBody, { 0.0f, kLaneY, 12.5f }, r3Quat_identity, r3Vec3_zero,
				   r3Vec3_zero, { 20.5f, 2.5f, 0.5f }, 400.0f, 0.25f, 0.55f,
				   r3_colorDarkSlateGray );

		// Central paddle: two kinematic blades sharing one spin.
		m_paddleX = CreateBox( r3_kinematicBody, { 0.0f, kLaneY, 0.0f }, r3Quat_identity,
							   r3Vec3_zero, { 0.0f, 3.0f, 0.0f }, { 5.5f, 0.18f, 0.35f }, 600.0f,
							   0.3f, 0.85f, r3_colorGold );
		m_paddleZ = CreateBox( r3_kinematicBody, { 0.0f, kLaneY, 0.0f }, r3Quat_identity,
							   r3Vec3_zero, { 0.0f, 3.0f, 0.0f }, { 0.35f, 0.18f, 5.5f }, 600.0f,
							   0.3f, 0.85f, r3_colorGold );

		// Two dynamic spinner targets and the inelastic calorimeter block.
		m_targetAExtents = { 2.2f, 0.28f, 1.5f };
		m_targetA =
			CreateBox( r3_dynamicBody, { 5.0f, 2.45f, kLaneA }, r3Quat_identity, r3Vec3_zero,
					   r3Vec3_zero, m_targetAExtents, 260.0f, 0.45f, 0.55f, r3_colorSteelBlue );

		m_targetBExtents = { 0.45f, 1.4f, 1.5f };
		m_targetB =
			CreateBox( r3_dynamicBody, { 9.5f, 2.35f, kLaneB }, r3Quat_identity, r3Vec3_zero,
					   r3Vec3_zero, m_targetBExtents, 240.0f, 0.5f, 0.6f, r3_colorSteelBlue );

		m_calorimeterExtents = { 2.4f, 2.0f, 1.4f };
		m_calorimeter =
			CreateBox( r3_dynamicBody, { 12.0f, kLaneY, kLaneC }, r3Quat_identity, r3Vec3_zero,
					   r3Vec3_zero, m_calorimeterExtents, 190.0f, 0.55f, 0.15f, r3_colorDimGray );

		// Debris ring around the paddle. The blades sweep it outward.
		const r3HexColor debrisColors[8] = { r3_colorCyan,		r3_colorOrange, r3_colorLime,
											 r3_colorViolet,	r3_colorPink,	r3_colorYellow,
											 r3_colorTurquoise, r3_colorCoral };
		for ( int i = 0; i < 8; ++i )
		{
			float angle = 0.7853982f + 0.7853982f * (float)i;
			float radius = ( i & 1 ) ? 4.1f : 2.7f;
			r3Pos position = { radius * cosf( angle ), kLaneY, radius * sinf( angle ) };
			CreateBox( r3_dynamicBody, position, r3Quat_identity, r3Vec3_zero, r3Vec3_zero,
					   { 0.42f, 0.42f, 0.42f }, 280.0f, 0.25f, 0.85f, debrisColors[i] );
		}

		// Sensor gate on the fast lane.
		r3BodyDef gateDef = r3DefaultBodyDef();
		gateDef.type = r3_staticBody;
		gateDef.position = { -4.0f, kLaneY, kLaneC };
		m_gate = r3CreateBody( m_worldId, &gateDef );

		r3ShapeDef gateShape = r3DefaultShapeDef();
		gateShape.isSensor = true;
		gateShape.enableSensorEvents = true;
		gateShape.density = 0.0f;
		gateShape.baseMaterial.customColor = r3_colorLime;
		r3BoxHull gateHull = r3MakeBoxHull( 0.08f, 2.2f, 1.4f );
		r3CreateHullShape( m_gate, &gateShape, &gateHull.base );
		// The gate is drawn explicitly in Render for both modes, so it is not a
		// history-tracked render item.
	}

	r3BodyId CreateBox( r3BodyType type, r3Pos position, r3Quat rotation, r3Vec3 velocity,
						r3Vec3 angularVelocity, r3Vec3 extents, float density, float friction,
						float restitution, r3HexColor color )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = type;
		bodyDef.position = position;
		bodyDef.rotation = rotation;
		bodyDef.linearVelocity = velocity;
		bodyDef.angularVelocity = angularVelocity;
		bodyDef.enableSleep = false;
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = density;
		shapeDef.baseMaterial.friction = friction;
		shapeDef.baseMaterial.restitution = restitution;
		shapeDef.baseMaterial.customColor = color;
		shapeDef.enableContactEvents = true;
		shapeDef.enableSensorEvents = true;
		r3BoxHull hull = r3MakeBoxHull( extents.x, extents.y, extents.z );
		r3ShapeId shapeId = r3CreateHullShape( bodyId, &shapeDef, &hull.base );

		AddBody( bodyId );
		RegisterShape( shapeId, bodyId, color );
		RegisterItem( bodyId, type, false, extents, 0.0f, color );
		return bodyId;
	}

	r3BodyId CreateBall( r3Pos position, r3Vec3 velocity, float radius, float density,
						 float restitution, r3HexColor color )
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = position;
		bodyDef.linearVelocity = velocity;
		bodyDef.enableSleep = false;
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = density;
		shapeDef.baseMaterial.friction = 0.25f;
		shapeDef.baseMaterial.restitution = restitution;
		shapeDef.baseMaterial.customColor = color;
		shapeDef.enableContactEvents = true;
		shapeDef.enableSensorEvents = true;
		r3Sphere sphere = { r3Vec3_zero, radius };
		r3ShapeId shapeId = r3CreateSphereShape( bodyId, &shapeDef, &sphere );

		AddBody( bodyId );
		RegisterShape( shapeId, bodyId, color );
		RegisterItem( bodyId, r3_dynamicBody, true, r3Vec3_zero, radius, color );
		return bodyId;
	}

	void AddBody( r3BodyId bodyId )
	{
		if ( m_bodyCount < 64 )
		{
			m_bodies[m_bodyCount] = bodyId;
			m_bodyCount += 1;
		}
	}

	void RegisterShape( r3ShapeId shapeId, r3BodyId bodyId, r3HexColor color )
	{
		if ( m_shapeCount < 32 )
		{
			m_shapes[m_shapeCount] = shapeId;
			m_shapeBodies[m_shapeCount] = bodyId;
			m_shapeColdColors[m_shapeCount] = color;
			m_shapeCount += 1;
		}
	}

	void RegisterItem( r3BodyId body, r3BodyType type, bool isSphere, r3Vec3 extents, float radius,
					   r3HexColor color )
	{
		if ( m_itemCount >= kMaxRenderItems )
		{
			return;
		}
		RenderItem& item = m_items[m_itemCount];
		m_itemCount += 1;
		item.body = body;
		item.type = type;
		item.isSphere = isSphere;
		item.moves = type != r3_staticBody;
		item.extents = extents;
		item.radius = radius;
		item.color = color;
		r3WorldTransform transform = r3Body_GetTransform( body );
		item.drawP = transform.p;
		item.drawQ = transform.q;
		item.drawColor = color;
		item.drawSpeed = 0.0f;
		item.emissionTime = 0.0;
		item.delay = 0.0;
	}

	int FindItem( r3BodyId body ) const
	{
		for ( int i = 0; i < m_itemCount; ++i )
		{
			if ( R3_ID_EQUALS( m_items[i].body, body ) )
			{
				return i;
			}
		}
		return -1;
	}

	int PhysicalHistoryIndex( int logical ) const
	{
		int physical = m_historyHead - m_historyCount + logical;
		physical %= kHistoryCapacity;
		if ( physical < 0 )
		{
			physical += kHistoryCapacity;
		}
		return physical;
	}

	double HistoryTime( int logical ) const
	{
		return m_history[PhysicalHistoryIndex( logical )].time;
	}

	r3HexColor HeatColor( const RenderItem& item ) const
	{
		if ( item.type != r3_dynamicBody )
		{
			return item.color;
		}
		r3BodyEnergyBreakdown breakdown = r3Body_GetEnergyBreakdown( item.body );
		double rest = breakdown.coldRestEnergy;
		float fraction = rest > 0.0 ? (float)( breakdown.restFrameHeat / rest ) : 0.0f;
		return LerpColor( item.color, r3_colorOrangeRed,
						  r3ClampFloat( 3.0f * fraction, 0.0f, 1.0f ) );
	}

	void RecordSnapshot( double t )
	{
		Snapshot* snapshot = &m_history[m_historyHead];
		snapshot->time = t;
		for ( int i = 0; i < m_itemCount; ++i )
		{
			const RenderItem& item = m_items[i];
			ItemSample* sample = &snapshot->items[i];
			r3WorldTransform transform = r3Body_GetTransform( item.body );
			sample->p = transform.p;
			sample->q = transform.q;
			sample->color = HeatColor( item );
			sample->speed = (float)r3Body_GetSpeed( item.body );
		}

		m_historyHead = ( m_historyHead + 1 ) % kHistoryCapacity;
		if ( m_historyCount < kHistoryCapacity )
		{
			m_historyCount += 1;
		}
	}

	void SampleItem( int itemIndex, double t, r3Pos* p, r3Quat* q, r3HexColor* color,
					 float* speed ) const
	{
		int last = m_historyCount - 1;
		if ( m_historyCount == 0 )
		{
			return;
		}
		if ( m_historyCount == 1 || t <= HistoryTime( 0 ) )
		{
			const ItemSample* sample = &m_history[PhysicalHistoryIndex( 0 )].items[itemIndex];
			*p = sample->p;
			*q = sample->q;
			*color = sample->color;
			*speed = sample->speed;
			return;
		}
		if ( t >= HistoryTime( last ) )
		{
			const ItemSample* sample = &m_history[PhysicalHistoryIndex( last )].items[itemIndex];
			*p = sample->p;
			*q = sample->q;
			*color = sample->color;
			*speed = sample->speed;
			return;
		}

		int lo = 0;
		int hi = last;
		while ( hi - lo > 1 )
		{
			int mid = ( lo + hi ) / 2;
			if ( HistoryTime( mid ) <= t )
			{
				lo = mid;
			}
			else
			{
				hi = mid;
			}
		}

		double t0 = HistoryTime( lo );
		double t1 = HistoryTime( hi );
		float alpha = t1 > t0 ? (float)( ( t - t0 ) / ( t1 - t0 ) ) : 0.0f;
		const ItemSample* a = &m_history[PhysicalHistoryIndex( lo )].items[itemIndex];
		const ItemSample* b = &m_history[PhysicalHistoryIndex( hi )].items[itemIndex];
		*p = r3LerpPosition( a->p, b->p, alpha );
		*q = r3NLerp( a->q, b->q, alpha );
		*color = LerpColor( a->color, b->color, alpha );
		*speed = a->speed + ( b->speed - a->speed ) * alpha;
	}

	// Solve t_emit + |x(t_emit) - eye| / c = t_obs. The left side is strictly
	// increasing for sub-light motion, so bisection is robust even near beta 1.
	void SolveEmission( int itemIndex, double tObs, r3Pos* p, r3Quat* q, r3HexColor* color,
						float* speed, double* emissionTime )
	{
		const RenderItem& item = m_items[itemIndex];
		if ( m_historyCount == 0 )
		{
			*p = item.drawP;
			*q = item.drawQ;
			*color = item.color;
			*speed = 0.0f;
			*emissionTime = tObs;
			return;
		}

		double t0 = HistoryTime( 0 );
		if ( tObs <= t0 )
		{
			SampleItem( itemIndex, t0, p, q, color, speed );
			*emissionTime = t0;
			return;
		}

		r3Pos eye = m_camera->DrawOrigin();
		auto arrivalMinusObs = [&]( double t ) {
			r3Pos sampleP;
			r3Quat sampleQ;
			r3HexColor sampleColor;
			float sampleSpeed;
			SampleItem( itemIndex, t, &sampleP, &sampleQ, &sampleColor, &sampleSpeed );
			double dx = (double)sampleP.x - (double)eye.x;
			double dy = (double)sampleP.y - (double)eye.y;
			double dz = (double)sampleP.z - (double)eye.z;
			return t + sqrt( dx * dx + dy * dy + dz * dz ) / kSpeedOfLight - tObs;
		};

		if ( arrivalMinusObs( t0 ) >= 0.0 )
		{
			// The light that would arrive now was emitted before the history
			// begins. Freeze on the oldest snapshot.
			SampleItem( itemIndex, t0, p, q, color, speed );
			*emissionTime = t0;
			return;
		}

		double lo = t0;
		double hi = tObs;
		for ( int i = 0; i < 40; ++i )
		{
			double mid = 0.5 * ( lo + hi );
			if ( arrivalMinusObs( mid ) < 0.0 )
			{
				lo = mid;
			}
			else
			{
				hi = mid;
			}
		}

		double te = 0.5 * ( lo + hi );
		SampleItem( itemIndex, te, p, q, color, speed );
		*emissionTime = te;
	}

	void UpdateObserved( double tObs )
	{
		for ( int i = 0; i < m_itemCount; ++i )
		{
			RenderItem& item = m_items[i];
			r3Pos p;
			r3Quat q;
			r3HexColor color;
			float speed;
			if ( item.moves )
			{
				SolveEmission( i, tObs, &p, &q, &color, &speed, &item.emissionTime );
			}
			else
			{
				r3WorldTransform transform = r3Body_GetTransform( item.body );
				p = transform.p;
				q = transform.q;
				color = item.color;
				speed = 0.0f;
				item.emissionTime = tObs;
			}
			item.delay = tObs - item.emissionTime;
			item.drawP = p;
			item.drawQ = q;
			item.drawColor = color;
			item.drawSpeed = speed;
		}
	}

	void DrawObservedItems()
	{
		for ( int i = 0; i < m_itemCount; ++i )
		{
			const RenderItem& item = m_items[i];
			r3WorldTransform transform = { item.drawP, item.drawQ };
			Vec4 color = MakeColor( item.drawColor );
			float roughness = 0.70f;
			if ( item.type == r3_staticBody )
			{
				roughness = 0.40f;
			}
			else if ( item.type == r3_kinematicBody )
			{
				roughness = 0.55f;
			}

			if ( item.isSphere )
			{
				DrawSphereEx( transform, item.radius, color, 0.0f, roughness,
							  TRANSPARENT_SHADOW_FULL );
			}
			else
			{
				r3Vec3 scale = { 2.0f * item.extents.x, 2.0f * item.extents.y,
								 2.0f * item.extents.z };
				DrawCubeEx( transform, scale, color, 0.0f, roughness, TRANSPARENT_SHADOW_FULL );
			}
		}
	}

	void DrawObservedOverlays()
	{
		char buffer[128];
		if ( m_itemBallA >= 0 )
		{
			const RenderItem& item = m_items[m_itemBallA];
			snprintf( buffer, sizeof( buffer ), "A seen %.2fc", item.drawSpeed / kSpeedOfLight );
			DrawString3D( r3OffsetPos( item.drawP, { 0.0f, 1.2f, 0.0f } ),
						  MakeColor( r3_colorWhite ), "%s", buffer );
		}
		if ( m_itemBallB >= 0 )
		{
			const RenderItem& item = m_items[m_itemBallB];
			snprintf( buffer, sizeof( buffer ), "B seen %.2fc", item.drawSpeed / kSpeedOfLight );
			DrawString3D( r3OffsetPos( item.drawP, { 0.0f, 1.2f, 0.0f } ),
						  MakeColor( r3_colorWhite ), "%s", buffer );
		}
		if ( m_itemBallC >= 0 )
		{
			const RenderItem& item = m_items[m_itemBallC];
			snprintf( buffer, sizeof( buffer ), "C seen %.2fc, %.2f s old",
					  item.drawSpeed / kSpeedOfLight, item.delay );
			DrawString3D( r3OffsetPos( item.drawP, { 0.0f, 1.2f, 0.0f } ),
						  MakeColor( r3_colorWhite ), "%s", buffer );
		}

		// Ghost every moving object at the current lab time. The solid render is
		// sampled at the retarded emission time; these outlines show where each
		// object is now, before its light reaches the observer.
		for ( int i = 0; i < m_itemCount; ++i )
		{
			const RenderItem& item = m_items[i];
			if ( item.moves == false || item.delay <= 0.02 )
			{
				continue;
			}

			r3WorldTransform labTransform = r3Body_GetTransform( item.body );
			Vec4 ghostColor = MakeColorAlpha( r3_colorLightGray, 0.35f );
			DrawLineEx( item.drawP, labTransform.p,
						MakeColorAlpha( r3_colorLightGray, 0.6f ), 2.0f,
						OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );
			DrawCrossEx( labTransform.p, 0.6f, MakeColorAlpha( r3_colorLightGray, 0.8f ), 2.0f,
					  OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );

			if ( item.isSphere )
			{
				if ( m_sr )
				{
					DrawAffineWireSphere( r3Body_GetAffineTransform( item.body ), item.radius,
									  ghostColor );
				}
				else
				{
					r3Sphere sphere = { r3Vec3_zero, item.radius };
					DrawWireSphere( labTransform, &sphere, 16, ghostColor );
				}
			}
			else
			{
				r3AffineTransform affine = m_sr ? r3Body_GetAffineTransform( item.body )
											 : r3MakeAffineTransform(
											   r3MakeMatrixFromQuat( labTransform.q ), labTransform.p );
				DrawAffineBox( affine, item.extents, ghostColor );
			}
		}

		if ( m_itemBallC >= 0 && m_items[m_itemBallC].delay > 0.02 )
		{
			const RenderItem& item = m_items[m_itemBallC];
			r3Pos labNow = r3Body_GetPosition( item.body );
			DrawString3D( r3OffsetPos( labNow, { 0.0f, 1.2f, 0.0f } ),
						  MakeColorAlpha( r3_colorLightGray, 0.85f ), "lab now" );
		}

		if ( m_itemPaddleX >= 0 )
		{
			const RenderItem& item = m_items[m_itemPaddleX];
			r3WorldTransform transform = { item.drawP, item.drawQ };
			r3Pos tip = r3TransformWorldPoint( transform, { 5.5f, 0.6f, 0.0f } );
			double tipBeta = 3.0 * 5.5 / kSpeedOfLight;
			DrawString3D( tip, MakeColor( r3_colorGold ), "paddle tips: %.2fc", tipBeta );
		}
	}

	void ApplyHeatTint()
	{
		for ( int i = 0; i < m_shapeCount; ++i )
		{
			r3BodyEnergyBreakdown breakdown = r3Body_GetEnergyBreakdown( m_shapeBodies[i] );
			double heat = breakdown.restFrameHeat;
			double rest = breakdown.coldRestEnergy;
			float fraction = rest > 0.0 ? (float)( heat / rest ) : 0.0f;
			r3SurfaceMaterial material = r3Shape_GetSurfaceMaterial( m_shapes[i] );
			material.customColor = LerpColor( m_shapeColdColors[i], r3_colorOrangeRed,
											  r3ClampFloat( 3.0f * fraction, 0.0f, 1.0f ) );
			r3Shape_SetSurfaceMaterial( m_shapes[i], material );
		}
	}

	void DrawContractionOutline( r3BodyId bodyId, float radius, Vec4 color )
	{
		if ( m_sr == false )
		{
			return;
		}
		double beta = r3Body_GetSpeed( bodyId ) / kSpeedOfLight;
		if ( beta < 0.15 )
		{
			return;
		}
		DrawAffineWireSphere( r3Body_GetAffineTransform( bodyId ), radius, color );
	}

	void DrawBoxOutline( r3BodyId bodyId, r3Vec3 extents, Vec4 color )
	{
		r3WorldTransform transform = r3Body_GetTransform( bodyId );
		r3AffineTransform rest =
			r3MakeAffineTransform( r3MakeMatrixFromQuat( transform.q ), transform.p );
		DrawAffineBox( rest, extents, MakeColorAlpha( r3_colorDimGray, 0.9f ) );
		if ( m_sr )
		{
			double beta = r3Body_GetSpeed( bodyId ) / kSpeedOfLight;
			if ( beta > 0.15 )
			{
				DrawAffineBox( r3Body_GetAffineTransform( bodyId ), extents, color );
			}
		}
	}

	void DrawBodyLabel( r3BodyId bodyId, const char* text )
	{
		r3Pos position = r3Body_GetPosition( bodyId );
		DrawString3D( r3OffsetPos( position, { 0.0f, 1.2f, 0.0f } ), MakeColor( r3_colorWhite ),
					  "%s", text );
	}

	void DrawPaddleTipLabel()
	{
		r3Pos tip = r3Body_GetWorldPoint( m_paddleX, { 5.5f, 0.6f, 0.0f } );
		double tipBeta = 3.0 * 5.5 / kSpeedOfLight;
		DrawString3D( tip, MakeColor( r3_colorGold ), "paddle tips: %.2fc", tipBeta );
	}

	void DrawSceneText()
	{
		int savedTextX = m_textX;
		m_textX = (int)( 0.55f * (float)m_context->windowWidth );

		if ( m_observed )
		{
			double betaC = 0.0;
			double gammaC = 1.0;
			double lag = 0.0;
			double emission = 0.0;
			if ( m_itemBallC >= 0 )
			{
				const RenderItem& item = m_items[m_itemBallC];
				betaC = (double)item.drawSpeed / kSpeedOfLight;
				gammaC = betaC < 1.0 ? 1.0 / sqrt( 1.0 - betaC * betaC ) : 0.0;
				lag = item.delay;
				emission = item.emissionTime;
			}

			r3Pos eye = m_camera->DrawOrigin();
			double eyeDist = sqrt( (double)eye.x * (double)eye.x +
								   ( (double)eye.y - 2.0 ) * ( (double)eye.y - 2.0 ) +
								   (double)eye.z * (double)eye.z );

			DrawTextLine( "SPECIAL RELATIVITY | OBSERVER POV | c = %.1f m/s | lab now = %.2f s",
						  kSpeedOfLight, (double)m_time );
			DrawTextLine( "Camera at rest in lab frame | eye %.1f m from arena center | center "
						  "delay %.2f s",
						  eyeDist, eyeDist / kSpeedOfLight );
			DrawTextLine( "Ball C: light left at t = %.2f s | %.2f s old | beta %.3f | gamma %.2f",
						  emission, lag, betaC, gammaC );
			DrawTextLine( "Solid = light received now | ghost = lab position not yet visible" );
			DrawTextLine( "Translated KE %.3f MJ | stored heat %.3f MJ | heat added %.3f MJ",
						  m_labEnergy * 1.0e-6, m_internalEnergy * 1.0e-6, m_heatAdded * 1.0e-6 );
			DrawTextLine( "Sensor gate: begin = %d | end = %d", m_sensorBegins, m_sensorEnds );
			m_textX = savedTextX;
			return;
		}

		double speedC = r3Body_GetSpeed( m_ballC );
		double betaC = speedC / kSpeedOfLight;
		double gammaC = r3Body_GetGamma( m_ballC );

		DrawTextLine( "%s | c = %.1f m/s | lab time = %.2f s",
					  m_sr ? "SPECIAL RELATIVITY" : "CLASSICAL (SR OFF)", kSpeedOfLight,
					  (double)m_time );
		DrawTextLine( "Ball C: request %.2fc -> %.3fc | gamma %.2f | clock lag %.3f s",
					  kRequestedBetaC, betaC, gammaC > 1.0 ? gammaC : 1.0, m_properLag );
		DrawTextLine( "C speed %.1f m/s | max beta %.3f | sensor %d/%d", speedC, m_maxBeta,
					  m_sensorBegins, m_sensorEnds );
		DrawTextLine( "Translated KE %.3f MJ | stored heat %.3f MJ | heat added %.3f MJ",
					  m_labEnergy * 1.0e-6, m_internalEnergy * 1.0e-6, m_heatAdded * 1.0e-6 );
		DrawTextLine( "Moving-surface work %.3f MJ | proper time lag %.3f s",
					  m_movingSurfaceWork * 1.0e-6, m_properLag );
		DrawTextLine( "%s", m_sr ? "Cyan wire = contracted collision shape | solid = rest shape"
								 : "No contraction outline | no speed limit | no impact heat" );
		m_textX = savedTextX;
	}

	r3BodyId m_ballA;
	r3BodyId m_ballB;
	r3BodyId m_ballC;
	r3BodyId m_targetA;
	r3BodyId m_targetB;
	r3BodyId m_calorimeter;
	r3BodyId m_paddleX;
	r3BodyId m_paddleZ;
	r3BodyId m_gate;

	bool m_observed;
	RenderItem m_items[kMaxRenderItems];
	int m_itemCount;
	int m_itemBallA;
	int m_itemBallB;
	int m_itemBallC;
	int m_itemPaddleX;
	Snapshot m_history[kHistoryCapacity];
	int m_historyHead;
	int m_historyCount;

	r3BodyId m_bodies[64];
	int m_bodyCount;

	r3ShapeId m_shapes[32];
	r3BodyId m_shapeBodies[32];
	r3HexColor m_shapeColdColors[32];
	int m_shapeCount;

	r3Vec3 m_targetAExtents;
	r3Vec3 m_targetBExtents;
	r3Vec3 m_calorimeterExtents;
	Trail m_trails[3];

	bool m_sr;
	float m_time;
	double m_heatAdded;
	double m_movingSurfaceWork;
	double m_labEnergy;
	double m_internalEnergy;
	double m_maxBeta;
	double m_properLag;
	int m_sensorBegins;
	int m_sensorEnds;
};
} // namespace

static int sampleRelativityGauntlet =
	RegisterSample( "Relativity", "Three-Lane Relativity Lab", RelativisticGauntlet::Create );
static int sampleRelativityGauntletObserved = RegisterSample(
	"Relativity", "Relativistic Gauntlet (Observer)", RelativisticGauntlet::CreateObserved );
