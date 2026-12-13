// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

// A busy showcase scene for the current special-relativity solver. The same
// arena runs with SR on and off so the two renders can be compared side by side.

#include "gfx/draw.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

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
	explicit RelativisticGauntlet( SampleContext* context )
		: Sample( context )
	{
		m_sr = context->relativityOff == false;
		m_time = 0.0f;
		m_shadowSplitNear = 1.0f;
		m_shadowSplitFar = 60.0f;
		m_heatAdded = 0.0;
		m_sensorBegins = 0;
		m_sensorEnds = 0;
		m_labEnergy = 0.0;
		m_internalEnergy = 0.0;
		m_maxBeta = 0.0;
		m_properLag = 0.0;
		m_bodyCount = 0;
		m_shapeCount = 0;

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
	}

	void Step() override
	{
		Sample::Step();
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

		TrailPush( &m_trails[0], r3Body_GetPosition( m_ballA ) );
		TrailPush( &m_trails[1], r3Body_GetPosition( m_ballB ) );
		TrailPush( &m_trails[2], r3Body_GetPosition( m_ballC ) );

		ApplyHeatTint();
	}

	void Render() override
	{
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

		DrawTrail( &m_trails[0], r3_colorCyan );
		DrawTrail( &m_trails[1], r3_colorOrange );
		DrawTrail( &m_trails[2], r3_colorMagenta );

		DrawContractionOutline( m_ballA, 0.8f, MakeColor( r3_colorWhite ) );
		DrawContractionOutline( m_ballB, 0.8f, MakeColor( r3_colorCyan ) );
		DrawContractionOutline( m_ballC, 0.9f, MakeColor( r3_colorCyan ) );
		DrawBoxOutline( m_targetA, m_targetAExtents, MakeColor( r3_colorSteelBlue ) );
		DrawBoxOutline( m_targetB, m_targetBExtents, MakeColor( r3_colorSteelBlue ) );
		DrawBoxOutline( m_calorimeter, m_calorimeterExtents, MakeColor( r3_colorOrangeRed ) );

		// The sensor gate is drawn explicitly because the auto renderer fades sensors.
		r3WorldTransform gateTransform = r3Body_GetTransform( m_gate );
		r3BoxHull gate = r3MakeBoxHull( 0.08f, 2.2f, 1.4f );
		DrawHull( gateTransform, &gate.base,
				  MakeColor( m_sensorBegins > 0 ? r3_colorLime : r3_colorGreen ) );

		DrawBodyLabel( m_ballA, "A 0.60c" );
		DrawBodyLabel( m_ballB, "B 0.85c" );
		char buffer[96];
		snprintf( buffer, sizeof( buffer ), "C %.3fc (req %.2fc)",
				  r3Body_GetSpeed( m_ballC ) / kSpeedOfLight, kRequestedBetaC );
		DrawBodyLabel( m_ballC, buffer );

		DrawPaddleTipLabel();

		DrawSceneText();
	}

	static Sample* Create( SampleContext* context )
	{
		return new RelativisticGauntlet( context );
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
		double speedC = r3Body_GetSpeed( m_ballC );
		double betaC = speedC / kSpeedOfLight;
		double gammaC = r3Body_GetGamma( m_ballC );

		int savedTextX = m_textX;
		m_textX = (int)( 0.55f * (float)m_context->windowWidth );
		DrawTextLine( "%s | c = %.1f m/s | lab time = %.2f s",
					  m_sr ? "SPECIAL RELATIVITY" : "CLASSICAL (SR OFF)", kSpeedOfLight,
					  (double)m_time );
		DrawTextLine( "Ball C: request %.2fc -> %.3fc | gamma %.2f | clock lag %.3f s",
					  kRequestedBetaC, betaC, gammaC > 1.0 ? gammaC : 1.0, m_properLag );
		DrawTextLine( "C speed %.1f m/s | max beta %.3f | sensor %d/%d", speedC, m_maxBeta,
					  m_sensorBegins, m_sensorEnds );
		DrawTextLine( "Translated KE %.3f MJ | stored heat %.3f MJ | heat added %.3f MJ",
					  m_labEnergy * 1.0e-6, m_internalEnergy * 1.0e-6, m_heatAdded * 1.0e-6 );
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
	double m_labEnergy;
	double m_internalEnergy;
	double m_maxBeta;
	double m_properLag;
	int m_sensorBegins;
	int m_sensorEnds;
};
} // namespace

static int sampleRelativityGauntlet =
	RegisterSample( "Relativity", "Relativistic Gauntlet", RelativisticGauntlet::Create );
