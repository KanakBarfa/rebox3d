// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

// Visual demonstrations for the Stage 5 relativistic collision and query work.
// Every scene honours --relativity-off so the same setup can be rendered as the
// classical ReBox3d baseline for side-by-side comparison.

#include "gfx/draw.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

namespace
{
const float kSpaceY = 2.0f;

void ConfigureStage5World( r3WorldId worldId, bool sr, double speedOfLight )
{
	r3World_SetRelativityMode( worldId, sr ? r3_relativitySpecial : r3_relativityOff );
	r3World_SetGravityModel( worldId, r3_gravityModelOff );
	if ( sr )
	{
		r3World_SetSpeedOfLight( worldId, speedOfLight );
		r3World_SetContractShapes( worldId, true );
		r3World_SetEnergyAccounting( worldId, true );
		r3World_SetMaxGamma( worldId, 1.0e6 );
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
		DrawLine( corners[edges[i][0]], corners[edges[i][1]], color );
	}
}

void DrawBodyOutlines( r3BodyId bodyId, r3Vec3 extents, bool sr )
{
	r3WorldTransform transform = r3Body_GetTransform( bodyId );
	r3AffineTransform rest =
		r3MakeAffineTransform( r3MakeMatrixFromQuat( transform.q ), transform.p );
	DrawAffineBox( rest, extents, MakeColor( r3_colorDimGray ) );
	if ( sr )
	{
		DrawAffineBox( r3Body_GetAffineTransform( bodyId ), extents, MakeColor( r3_colorCyan ) );
	}
}

void DrawVelocityArrow( r3BodyId bodyId, float scale, Vec4 color )
{
	r3Pos position = r3Body_GetPosition( bodyId );
	r3Vec3 velocity = r3Body_GetLinearVelocity( bodyId );
	float speed = r3Length( velocity );
	if ( speed > 0.05f )
	{
		DrawArrow( position, r3OffsetPos( position, r3MulSV( scale, velocity ) ), color );
	}
}

r3BodyId CreateSphere( r3WorldId worldId, r3Pos position, r3Vec3 velocity, float radius,
					   float restitution, bool enableSensorEvents )
{
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = position;
	bodyDef.linearVelocity = velocity;
	bodyDef.enableSleep = false;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.restitution = restitution;
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.enableSensorEvents = enableSensorEvents;
	r3Sphere sphere = { r3Vec3_zero, radius };
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );
	return bodyId;
}

r3BodyId CreateHullBox( r3WorldId worldId, r3Pos position, r3Vec3 velocity, r3Vec3 extents,
						float restitution, bool kinematic )
{
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = kinematic ? r3_kinematicBody : r3_dynamicBody;
	bodyDef.position = position;
	bodyDef.linearVelocity = velocity;
	bodyDef.enableSleep = false;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.baseMaterial.restitution = restitution;
	shapeDef.baseMaterial.friction = 0.0f;
	r3BoxHull box = r3MakeBoxHull( extents.x, extents.y, extents.z );
	r3CreateHullShape( bodyId, &shapeDef, &box.base );
	return bodyId;
}

class Stage5Sample : public Sample
{
public:
	Stage5Sample( SampleContext* context, double speedOfLight )
		: Sample( context )
	{
		m_sr = context->relativityOff == false;
		m_speedOfLight = speedOfLight;
		m_time = 0.0f;
		m_shadowSplitNear = 1.0f;
		m_shadowSplitFar = 120.0f;
	}

	bool Advance()
	{
		Sample::Step();
		if ( m_didStep )
		{
			m_time += 1.0f / m_context->hertz;
		}
		return m_didStep;
	}

	void Render() override
	{
		DrawGroundGrid( 40 );
		DrawTextLine( "%s | Reference c = %.1f m/s | t = %.3f s",
					  m_sr ? "SPECIAL RELATIVITY" : "CLASSICAL (SR OFF)", m_speedOfLight, m_time );
		DrawSceneText();
	}

	virtual void DrawSceneText() = 0;

	bool m_sr;
	double m_speedOfLight;
	float m_time;
};

class ContractedCcd : public Stage5Sample
{
public:
	explicit ContractedCcd( SampleContext* context )
		: Stage5Sample( context, 10.0 )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 18.0f, 38.0f, { -6.0f, 2.0f, 0.0f } );
		}

		ConfigureStage5World( m_worldId, m_sr, m_speedOfLight );
		m_extents = { 3.0f, 0.45f, 0.45f };
		m_rodId = CreateHullBox( m_worldId, { -12.0f, kSpaceY, 0.0f }, { 9.0f, 0.0f, 0.0f },
								 m_extents, 0.9f, false );
		CreateHullBox( m_worldId, { 0.0f, kSpaceY, 0.0f }, r3Vec3_zero, { 0.4f, 4.0f, 4.0f }, 0.9f,
					   true );
		m_impactTime = -1.0f;
	}

	void Step() override
	{
		if ( Advance() == false )
		{
			return;
		}

		r3Vec3 velocity = r3Body_GetLinearVelocity( m_rodId );
		if ( m_impactTime < 0.0f && velocity.x <= 0.0f )
		{
			m_impactTime = m_time;
		}
	}

	void DrawSceneText() override
	{
		r3Vec3 velocity = r3Body_GetLinearVelocity( m_rodId );
		double gamma = r3Body_GetGamma( m_rodId );
		float restLength = 2.0f * m_extents.x;
		double contractedLength = (double)restLength / gamma;
		DrawTextLine( "Rod vs. stationary wall" );
		DrawTextLine( "Rod beta = %.3f | gamma = %.3f | speed = %.3f m/s",
					  (double)velocity.x / m_speedOfLight, gamma, r3Body_GetSpeed( m_rodId ) );
		DrawTextLine( "Rest length = %.2f m | lab length = %.2f m", restLength, contractedLength );
		if ( m_impactTime >= 0.0f )
		{
			DrawTextLine( "Rebound observed at t = %.3f s", m_impactTime );
		}
		if ( m_sr )
		{
			DrawTextLine( "Solid rod = rest shape | cyan = collision shape" );
		}
	}

	void Render() override
	{
		Stage5Sample::Render();
		DrawBodyOutlines( m_rodId, m_extents, m_sr );
		DrawVelocityArrow( m_rodId, 0.6f, MakeColor( r3_colorCyan ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ContractedCcd( context );
	}

private:
	r3BodyId m_rodId;
	r3Vec3 m_extents;
	float m_impactTime;
};

class HullBilliards : public Stage5Sample
{
public:
	explicit HullBilliards( SampleContext* context )
		: Stage5Sample( context, 20.0 )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 32.0f, 32.0f, 42.0f, { 0.0f, 2.0f, 0.0f } );
		}

		ConfigureStage5World( m_worldId, m_sr, m_speedOfLight );
		m_extents = { 1.0f, 0.6f, 0.6f };
		m_projectileId = CreateHullBox( m_worldId, { -13.0f, kSpaceY + 0.35f, 0.0f },
										{ 18.0f, 0.0f, 0.0f }, m_extents, 1.0f, false );
		m_targetId = CreateHullBox( m_worldId, { 2.0f, kSpaceY - 0.35f, 0.0f }, r3Vec3_zero,
									m_extents, 1.0f, false );
		m_hit = false;
	}

	void Step() override
	{
		if ( Advance() == false )
		{
			return;
		}
		if ( m_hit == false && r3Body_GetSpeed( m_targetId ) > 0.5 )
		{
			m_hit = true;
			m_hitTime = m_time;
		}
	}

	void DrawSceneText() override
	{
		r3Vec3 projectile = r3Body_GetLinearVelocity( m_projectileId );
		r3Vec3 target = r3Body_GetLinearVelocity( m_targetId );
		DrawTextLine( "Off-center collision between two convex hulls" );
		DrawTextLine( "Projectile beta = %.3f | target beta = %.3f",
					  (double)r3Length( projectile ) / m_speedOfLight,
					  (double)r3Length( target ) / m_speedOfLight );
		DrawTextLine( "Projectile gamma = %.3f | target gamma = %.3f",
					  r3Body_GetGamma( m_projectileId ), r3Body_GetGamma( m_targetId ) );
		if ( m_hit )
		{
			DrawTextLine( "Target moved at t = %.3f s", m_hitTime );
		}
	}

	void Render() override
	{
		Stage5Sample::Render();
		DrawBodyOutlines( m_projectileId, m_extents, m_sr );
		DrawBodyOutlines( m_targetId, m_extents, m_sr );
		DrawVelocityArrow( m_projectileId, 0.4f, MakeColor( r3_colorCyan ) );
		DrawVelocityArrow( m_targetId, 0.4f, MakeColor( r3_colorOrange ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new HullBilliards( context );
	}

private:
	r3BodyId m_projectileId;
	r3BodyId m_targetId;
	r3Vec3 m_extents;
	float m_hitTime = 0.0f;
	bool m_hit;
};

class SensorGate : public Stage5Sample
{
public:
	explicit SensorGate( SampleContext* context )
		: Stage5Sample( context, 60.0 )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 12.0f, 17.0f, 30.0f, { 0.0f, kSpaceY, 0.0f } );
		}

		ConfigureStage5World( m_worldId, m_sr, m_speedOfLight );
		m_sphereId =
			CreateSphere( m_worldId, { 0.0f, kSpaceY, 0.0f }, r3Vec3_zero, 0.26f, 0.0f, true );

		r3BodyDef gateDef = r3DefaultBodyDef();
		gateDef.type = r3_kinematicBody;
		// At 60 Hz the gate straddles the target between x = -0.45 and x = 0.45.
		gateDef.position = { -11.25f, kSpaceY, 0.0f };
		gateDef.linearVelocity = { 54.0f, 0.0f, 0.0f };
		m_gateBodyId = r3CreateBody( m_worldId, &gateDef );

		r3ShapeDef gateShape = r3DefaultShapeDef();
		gateShape.isSensor = true;
		gateShape.enableSensorEvents = true;
		gateShape.density = 0.0f;
		gateShape.baseMaterial.customColor = r3_colorLime;
		r3BoxHull gate = r3MakeBoxHull( m_gateExtents.x, m_gateExtents.y, m_gateExtents.z );
		r3CreateHullShape( m_gateBodyId, &gateShape, &gate.base );

		m_beginCount = 0;
		m_endCount = 0;
	}

	void Step() override
	{
		if ( Advance() == false )
		{
			return;
		}

		if ( r3Body_GetPosition( m_gateBodyId ).x > 9.0f )
		{
			r3Body_SetLinearVelocity( m_gateBodyId, r3Vec3_zero );
		}

		r3SensorEvents events = r3World_GetSensorEvents( m_worldId );
		m_beginCount += events.beginCount;
		m_endCount += events.endCount;
	}

	void DrawSceneText() override
	{
		DrawTextLine( "Fast sensor gate crossing a stationary target" );
		DrawTextLine( "Sensor begin events = %d | end events = %d", m_beginCount, m_endCount );
		if ( m_beginCount > 0 )
		{
			DrawTextLine( "Crossing detected" );
		}
		else if ( r3Body_GetPosition( m_gateBodyId ).x > 0.5 )
		{
			DrawTextLine( "Gate passed without an overlap event" );
		}
		else
		{
			DrawTextLine( "Waiting for the gate to cross" );
		}
	}

	void Render() override
	{
		Stage5Sample::Render();
		DrawAffineBox( r3Body_GetAffineTransform( m_gateBodyId ), m_gateExtents,
					   MakeColor( r3_colorLime ) );
		r3Pos position = r3Body_GetPosition( m_sphereId );
		Vec4 color = MakeColor( m_beginCount > 0 ? r3_colorMagenta : r3_colorWhite );
		DrawCross( position, 1.0f, color );
		DrawString3D( r3OffsetPos( position, { 0.0f, 0.8f, 0.0f } ), color, "Target" );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SensorGate( context );
	}

private:
	r3BodyId m_sphereId;
	r3BodyId m_gateBodyId;
	const r3Vec3 m_gateExtents = { 0.08f, 2.0f, 3.0f };
	int m_beginCount;
	int m_endCount;
};

class MovingWallBoost : public Stage5Sample
{
public:
	explicit MovingWallBoost( SampleContext* context )
		: Stage5Sample( context, 20.0 )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 14.0f, 44.0f, { -3.0f, 2.5f, 0.0f } );
		}

		ConfigureStage5World( m_worldId, m_sr, m_speedOfLight );
		m_sphereId = CreateSphere( m_worldId, { -13.0f, kSpaceY + 1.0f, 0.0f },
								   { 12.0f, 0.0f, 0.0f }, 1.0f, 1.0f, false );
		m_wallId = CreateHullBox( m_worldId, { 8.0f, kSpaceY + 1.0f, 0.0f }, { -12.0f, 0.0f, 0.0f },
								  { 0.5f, 5.0f, 5.0f }, 1.0f, true );
		m_bounced = false;
		m_bounceTime = 0.0f;
	}

	void Step() override
	{
		if ( Advance() == false )
		{
			return;
		}
		if ( m_bounced == false && r3Body_GetLinearVelocity( m_sphereId ).x < 0.0f )
		{
			m_bounced = true;
			m_bounceTime = m_time;
		}
	}

	void DrawSceneText() override
	{
		r3Vec3 sphereVelocity = r3Body_GetLinearVelocity( m_sphereId );
		r3Vec3 wallVelocity = r3Body_GetLinearVelocity( m_wallId );
		DrawTextLine( "Swept reflection from a moving kinematic wall" );
		DrawTextLine( "Incoming ball beta = %.3f | wall beta = %.3f", 12.0 / m_speedOfLight,
					  (double)wallVelocity.x / m_speedOfLight );
		DrawTextLine( "Ball speed / reference c = %.3f | gamma = %.3f",
					  (double)r3Length( sphereVelocity ) / m_speedOfLight,
					  r3Body_GetGamma( m_sphereId ) );
		DrawTextLine( "Reflection = %s at t = %.3f s", m_bounced ? "resolved" : "pending",
					  m_bounced ? m_bounceTime : 0.0f );
	}

	void Render() override
	{
		Stage5Sample::Render();
		r3Vec3 wallExtents = { 0.5f, 5.0f, 5.0f };
		DrawBodyOutlines( m_wallId, wallExtents, m_sr );
		DrawVelocityArrow( m_sphereId, 0.5f, MakeColor( r3_colorOrange ) );
		DrawVelocityArrow( m_wallId, 0.3f, MakeColor( r3_colorCyan ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new MovingWallBoost( context );
	}

private:
	r3BodyId m_sphereId;
	r3BodyId m_wallId;
	bool m_bounced;
	float m_bounceTime;
};
} // namespace

static int sampleStage5Ccd =
	RegisterSample( "Relativity", "Stage 5 - Contracted CCD", ContractedCcd::Create );
static int sampleStage5Billiards =
	RegisterSample( "Relativity", "Stage 5 - Hull Billiards", HullBilliards::Create );
static int sampleStage5Sensor =
	RegisterSample( "Relativity", "Stage 5 - Sensor Gate", SensorGate::Create );
static int sampleStage5MovingWall =
	RegisterSample( "Relativity", "Stage 5 - Moving Wall", MovingWallBoost::Create );
