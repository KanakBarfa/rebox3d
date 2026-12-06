// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "imgui.h"
#include "sample.h"

#include "rebox3d/rebox3d.h"

class BodyType : public Sample
{
public:
	explicit BodyType( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 30.0f, { 0.0f, 1.5f, 0.0f } );
		}

		m_type = r3_dynamicBody;
		m_isEnabled = true;

		r3BodyId groundId = AddGroundBox( 20.0f );

		// Define attachment
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -2.0f, 3.0f, 0.0f };
			bodyDef.name = "attach1";
			m_attachmentId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 0.5f );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			r3CreateHullShape( m_attachmentId, &shapeDef, &box.base );
		}

		// Define second attachment
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = m_type;
			bodyDef.isEnabled = m_isEnabled;
			bodyDef.position = { 3.0f, 3.0f };
			bodyDef.name = "attach2";
			m_secondAttachmentId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 0.5f, 2.0f, 0.5f );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 1.0f;
			r3CreateHullShape( m_secondAttachmentId, &shapeDef, &box.base );
		}

		// Define platform
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = m_type;
			bodyDef.isEnabled = m_isEnabled;
			bodyDef.position = { -4.0f, 5.0f };
			bodyDef.name = "platform";
			m_platformId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeTransformedBoxHull(
				0.5f, 4.0f, 0.5f, { { 4.0f, 0.0f, 0.0f }, r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) } );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 2.0f;
			r3CreateHullShape( m_platformId, &shapeDef, &box.base );

			r3RevoluteJointDef revoluteDef = r3DefaultRevoluteJointDef();
			r3Pos pivot = { -2.0f, 5.0f, 0.0f };
			revoluteDef.base.bodyIdA = m_attachmentId;
			revoluteDef.base.bodyIdB = m_platformId;
			revoluteDef.base.localFrameA.p = r3Body_GetLocalPoint( m_attachmentId, pivot );
			revoluteDef.base.localFrameB.p = r3Body_GetLocalPoint( m_platformId, pivot );
			revoluteDef.maxMotorTorque = 50.0f;
			revoluteDef.enableMotor = true;
			r3CreateRevoluteJoint( m_worldId, &revoluteDef );

			pivot = { 3.0f, 5.0f };
			revoluteDef.base.bodyIdA = m_secondAttachmentId;
			revoluteDef.base.bodyIdB = m_platformId;
			revoluteDef.base.localFrameA.p = r3Body_GetLocalPoint( m_secondAttachmentId, pivot );
			revoluteDef.base.localFrameB.p = r3Body_GetLocalPoint( m_platformId, pivot );
			revoluteDef.maxMotorTorque = 50.0f;
			revoluteDef.enableMotor = true;
			r3CreateRevoluteJoint( m_worldId, &revoluteDef );

			r3PrismaticJointDef prismaticDef = r3DefaultPrismaticJointDef();
			r3Pos anchor = { 0.0f, 5.0f, 0.0f };
			prismaticDef.base.bodyIdA = groundId;
			prismaticDef.base.bodyIdB = m_platformId;
			prismaticDef.base.localFrameA.p = r3Body_GetLocalPoint( groundId, anchor );
			prismaticDef.base.localFrameB.p = r3Body_GetLocalPoint( m_platformId, anchor );
			prismaticDef.maxMotorForce = 1000.0f;
			prismaticDef.motorSpeed = 0.0f;
			prismaticDef.enableMotor = true;
			prismaticDef.lowerTranslation = -10.0f;
			prismaticDef.upperTranslation = 10.0f;
			prismaticDef.enableLimit = true;

			r3CreatePrismaticJoint( m_worldId, &prismaticDef );

			m_speed = 3.0f;
		}

		// Create a payload
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = { -3.0f, 8.0f };
			bodyDef.name = "crate1";
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 0.75f, 0.75f, 0.75f );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 2.0f;

			r3CreateHullShape( bodyId, &shapeDef, &box.base );
		}

		// Create a second payload
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = m_type;
			bodyDef.isEnabled = m_isEnabled;
			bodyDef.position = { 2.0f, 8.0f };
			bodyDef.name = "crate2";
			m_secondPayloadId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 0.75f, 0.75f, 0.75f );

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 2.0f;

			r3CreateHullShape( m_secondPayloadId, &shapeDef, &box.base );
		}

		// Create a separate body on the ground
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = m_type;
			bodyDef.isEnabled = m_isEnabled;
			bodyDef.position = { 8.0f, 0.2f };
			bodyDef.name = "debris";
			m_touchingBodyId = r3CreateBody( m_worldId, &bodyDef );

			r3Capsule capsule = { { 0.0f, 0.0f }, { 1.0f, 0.0f }, 0.25f };

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 2.0f;

			r3CreateCapsuleShape( m_touchingBodyId, &shapeDef, &capsule );
		}

		// Create a separate floating body
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = m_type;
			bodyDef.isEnabled = m_isEnabled;
			bodyDef.position = { -8.0f, 12.0f };
			bodyDef.gravityScale = 0.0f;
			bodyDef.name = "floater";
			m_floatingBodyId = r3CreateBody( m_worldId, &bodyDef );

			r3Sphere sphere = { { 0.0f, 0.5f, 0.0f }, 0.25f };

			r3ShapeDef shapeDef = r3DefaultShapeDef();
			shapeDef.density = 2.0f;

			r3CreateSphereShape( m_floatingBodyId, &shapeDef, &sphere );
		}
	}

	bool DrawControls() override
	{
		if ( ImGui::RadioButton( "Static", m_type == r3_staticBody ) )
		{
			m_type = r3_staticBody;
			r3Body_SetType( m_platformId, r3_staticBody );
			r3Body_SetType( m_secondAttachmentId, r3_staticBody );
			r3Body_SetType( m_secondPayloadId, r3_staticBody );
			r3Body_SetType( m_touchingBodyId, r3_staticBody );
			r3Body_SetType( m_floatingBodyId, r3_staticBody );
		}

		if ( ImGui::RadioButton( "Kinematic", m_type == r3_kinematicBody ) )
		{
			m_type = r3_kinematicBody;
			r3Body_SetType( m_platformId, r3_kinematicBody );
			r3Body_SetLinearVelocity( m_platformId, { -m_speed, 0.0f } );
			r3Body_SetAngularVelocity( m_platformId, r3Vec3_zero );

			r3Body_SetType( m_secondAttachmentId, r3_kinematicBody );
			r3Body_SetLinearVelocity( m_secondAttachmentId, r3Vec3_zero );
			r3Body_SetAngularVelocity( m_secondAttachmentId, r3Vec3_zero );

			r3Body_SetType( m_secondPayloadId, r3_kinematicBody );
			r3Body_SetType( m_touchingBodyId, r3_kinematicBody );
			r3Body_SetType( m_floatingBodyId, r3_kinematicBody );
		}

		if ( ImGui::RadioButton( "Dynamic", m_type == r3_dynamicBody ) )
		{
			m_type = r3_dynamicBody;
			r3Body_SetType( m_platformId, r3_dynamicBody );
			r3Body_SetType( m_secondAttachmentId, r3_dynamicBody );
			r3Body_SetType( m_secondPayloadId, r3_dynamicBody );
			r3Body_SetType( m_touchingBodyId, r3_dynamicBody );
			r3Body_SetType( m_floatingBodyId, r3_dynamicBody );
		}

		if ( ImGui::Checkbox( "Enable", &m_isEnabled ) )
		{
			if ( m_isEnabled )
			{
				r3Body_Enable( m_attachmentId );
				r3Body_Enable( m_secondPayloadId );
				r3Body_Enable( m_floatingBodyId );
			}
			else
			{
				r3Body_Disable( m_attachmentId );
				r3Body_Disable( m_secondPayloadId );
				r3Body_Disable( m_floatingBodyId );
			}
		}

		return true;
	}

	void Step() override
	{
		// Drive the kinematic body.
		if ( m_type == r3_kinematicBody )
		{
			r3Pos p = r3Body_GetPosition( m_platformId );
			r3Vec3 v = r3Body_GetLinearVelocity( m_platformId );

			if ( ( p.x < -14.0f && v.x < 0.0f ) || ( p.x > 6.0f && v.x > 0.0f ) )
			{
				v.x = -v.x;
				r3Body_SetLinearVelocity( m_platformId, v );
			}
		}

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new BodyType( context );
	}

	r3BodyId m_attachmentId;
	r3BodyId m_secondAttachmentId;
	r3BodyId m_platformId;
	r3BodyId m_secondPayloadId;
	r3BodyId m_touchingBodyId;
	r3BodyId m_floatingBodyId;
	r3BodyType m_type;
	float m_speed;
	bool m_isEnabled;
};

static int sampleBodyType = RegisterSample( "Bodies", "Body Type", BodyType::Create );

class SpinningBooks : public Sample
{
public:
	explicit SpinningBooks( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 10.0f, { 0.0f, 1.0f, 0.0f } );
		}

		AddGroundBox( 10.0f );

		r3BoxHull box = r3MakeBoxHull( 0.35f, 0.08f, 0.5f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.gravityScale = 0.0f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		bodyDef.position = { -2.0f, 2.0f, 0.0f };
		bodyDef.angularVelocity = { 5.0f, 0.01f, 0.01f };

		r3BodyId body1 = r3CreateBody( m_worldId, &bodyDef );
		r3CreateHullShape( body1, &shapeDef, &box.base );

		bodyDef.position = { 0.0f, 2.0f, 0.0f };
		bodyDef.angularVelocity = { 0.01f, 5.0f, 0.01f };

		r3BodyId body2 = r3CreateBody( m_worldId, &bodyDef );
		r3CreateHullShape( body2, &shapeDef, &box.base );

		bodyDef.position = { 2.0f, 2.0f, 0.0f };
		bodyDef.angularVelocity = { 0.01f, 0.01f, -5.0f };

		r3BodyId body3 = r3CreateBody( m_worldId, &bodyDef );
		r3CreateHullShape( body3, &shapeDef, &box.base );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SpinningBooks( context );
	}
};

static int sampleBook = RegisterSample( "Bodies", "Spinning Book", SpinningBooks::Create );

// Dzhanibekov effect
class GyroscopicTorque : public Sample
{
public:
	explicit GyroscopicTorque( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 20.0f, 4.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 2.0f, 0.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, -0.5f * R3_PI );
		bodyDef.gravityScale = 0.0f;
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.updateBodyMass = false;
		r3HullData* cylinder = r3CreateCylinder( 0.6f, 0.15f, 0.0f, 32 );
		r3BoxHull box = r3MakeBoxHull( 1.0f, 0.05f, 0.1f );
		r3CreateHullShape( m_bodyId, &shapeDef, cylinder );
		r3CreateHullShape( m_bodyId, &shapeDef, &box.base );
		r3Body_ApplyMassFromShapes( m_bodyId );

		// Set the angular velocity after creating the shapes and the local center of mass is fixed.
		r3Body_SetAngularVelocity( m_bodyId, { 0.01f, 0.01f, 10.0f } );

		r3DestroyHull( cylinder );
	}

	void Step() override
	{
		Sample::Step();

		r3Pos c = r3Body_GetWorldCenter( m_bodyId );
		DrawTextLine( "center %.3g %.3g %.3g", c.x, c.y, c.z );
	}

	static Sample* Create( SampleContext* sampleContext )
	{
		return new GyroscopicTorque( sampleContext );
	}

	r3BodyId m_bodyId;
};

static int sampleGyroscopicTorque = RegisterSample( "Bodies", "Gyroscopic Torque", GyroscopicTorque::Create );

// Spinning tops. Ported from PEEL.
// Each top is tilted and spun about its symmetry axis. Gravity torque about the tip is what makes
// them precess instead of toppling. The first top carries a diagnostic that compares the measured
// precession rate against the classical heavy top solution.
class GyroscopicPrecession : public Sample
{
public:
	explicit GyroscopicPrecession( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 40.0f, 30.0f, 75.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 40.0f );

		// Top shape: a wide n-gon rim up top and a point at the origin, so it balances on its tip.
		constexpr int numSegs = 7;
		constexpr float r = 2.0f;
		constexpr float h = 2.0f;
		r3Vec3 hullPoints[numSegs + 1];
		const float dphi = 2.0f * R3_PI / numSegs;
		for ( int i = 0; i < numSegs; ++i )
		{
			hullPoints[i] = { r * cosf( i * dphi ), h, r * sinf( i * dphi ) };
		}
		hullPoints[numSegs] = r3Vec3_zero;
		r3HullData* hull = r3CreateHull( hullPoints, numSegs + 1, numSegs + 1 );

		// Capsule for testing alternate shapes. Keep this.
		//r3Capsule capsule = {{0.0f, -0.6f, 0.0f}, {0.0f, 0.6f, 0.0f }, 0.4f};

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = 0.1f;

		// Tilt the top, then spin it about its own symmetry axis. Gravity does the rest.
		r3Quat rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 15.0f * R3_PI / 180.0f );
		r3Vec3 angularVelocity = r3RotateVector( rotation, { 0.0f, 75.0f, 0.0f } );

		constexpr int count = 8;
		constexpr float separation = 6.0f;
		for ( int x = 0; x < count; ++x )
		{
			for ( int z = 0; z < count; ++z )
			{
				r3BodyDef bodyDef = r3DefaultBodyDef();
				bodyDef.type = r3_dynamicBody;
				bodyDef.position = { ( x - count / 2 ) * separation, h, ( z - count / 2 ) * separation };
				bodyDef.rotation = rotation;

				// The spin rate exceeds the default cap, so bypass it as the test intends.
				bodyDef.allowFastRotation = true;

				r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
				r3CreateHullShape( bodyId, &shapeDef, hull );

				//r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );

				r3Body_SetAngularVelocity( bodyId, angularVelocity );

				if ( x == 0 && z == 0 )
				{
					m_topId = bodyId;
				}
			}
		}

		r3DestroyHull( hull );

		// Mass properties of the measured top. The tip sits at the body origin, so the pivot distance is
		// just the height of the center of mass, and the symmetry axis is the local up axis.
		r3MassData massData = r3Body_GetMassData( m_topId );
		m_mass = massData.mass;
		m_pivotDistance = massData.center.y;
		m_spinInertia = massData.inertia.cy.y;

		// Transverse inertia belongs about the pivot, not the center of mass
		float transverse = 0.5f * ( massData.inertia.cx.x + massData.inertia.cz.z );
		m_transverseInertia = transverse + m_mass * m_pivotDistance * m_pivotDistance;

		m_gravity = r3Length( r3World_GetGravity( m_worldId ) );

		m_azimuth = 0.0f;
		m_actualAngle = 0.0f;
		m_expectedAngle = 0.0f;
		m_elapsed = 0.0f;
		m_groundTime = 0.0f;
		m_rate = 0.0f;
		m_measuring = false;
	}

	// Steady precession rate of a heavy symmetric top about the vertical. The slow root of
	// I1 * W^2 * cos(tilt) - I3 * spin * W + M * g * d = 0. Goldstein 5.7.
	// Collapses to torque over spin momentum for a fast top.
	float ExpectedRate( float spin, float cosTilt ) const
	{
		float momentum = m_spinInertia * spin;
		float torque = m_mass * m_gravity * m_pivotDistance;
		if ( momentum <= FLT_EPSILON )
		{
			return 0.0f;
		}

		float a = m_transverseInertia * cosTilt;
		float discriminant = momentum * momentum - 4.0f * a * torque;
		if ( a <= FLT_EPSILON || discriminant < 0.0f )
		{
			// Axis at or past horizontal, or spinning too slowly to precess steadily
			return torque / momentum;
		}

		return ( momentum - sqrtf( discriminant ) ) / ( 2.0f * a );
	}

	void Step() override
	{
		Sample::Step();

		bool isAwake = r3Body_IsAwake( m_topId );
		if ( isAwake == false )
		{
			DrawTextLine( "top is sleeping" );
			return;
		}

		r3Pos tip = r3Body_GetPosition( m_topId );
		r3Quat quat = r3Body_GetRotation( m_topId );
		r3Vec3 axis = r3RotateVector( quat, r3Vec3_axisY );
		r3Vec3 omega = r3Body_GetAngularVelocity( m_topId );
		float spin = r3Dot( omega, axis );
		float cosTilt = r3ClampFloat( axis.y, -1.0f, 1.0f );
		float expected = ExpectedRate( spin, cosTilt );

		if ( m_didStep )
		{
			float timeStep = 1.0f / m_context->hertz;

			// Gravity exerts no torque about the center of mass while the top is airborne, so the pivot
			// solution only applies once the tip lands. Give the landing impulse time to wash out too,
			// otherwise it biases the average for the rest of the run.
			if ( tip.y < 0.05f )
			{
				m_groundTime += timeStep;
			}

			if ( m_measuring == false )
			{
				if ( m_groundTime > 0.5f )
				{
					m_measuring = true;
					m_azimuth = r3Atan2( -axis.z, axis.x );
				}
			}
			else
			{
				// Right handed angle of the symmetry axis about the world up axis
				float azimuth = r3Atan2( -axis.z, axis.x );
				float delta = r3UnwindAngle( azimuth - m_azimuth );
				m_azimuth = azimuth;

				m_actualAngle += delta;
				m_expectedAngle += expected * timeStep;
				m_elapsed += timeStep;

				// Nutation swings the instantaneous rate between zero and twice the mean, so filter it
				// with a one second time constant.
				float alpha = timeStep / ( timeStep + 1.0f );
				m_rate += alpha * ( delta / timeStep - m_rate );
			}
		}

		DrawLine( tip, r3OffsetPos( tip, 5.0f * axis ), MakeColor( r3_colorYellow ) );

		DrawTextLine( "spin %.1f rad/s, tilt %.1f deg", spin, ( 180.0f / R3_PI ) * acosf( cosTilt ) );
		DrawTextLine( "precession: expected %.4f rad/s, actual %.4f rad/s", expected, m_rate );

		if ( m_elapsed > 0.0f )
		{
			// Average both sides over the same window. The spin decays, so the expected rate drifts with it.
			float expectedAverage = m_expectedAngle / m_elapsed;
			float actualAverage = m_actualAngle / m_elapsed;
			float error = expectedAverage != 0.0f ? 100.0f * ( actualAverage - expectedAverage ) / expectedAverage : 0.0f;
			DrawTextLine( "%.1f s average: expected %.4f, actual %.4f, error %+.1f%%", m_elapsed, expectedAverage, actualAverage,
						  error );
		}
		else
		{
			DrawTextLine( "waiting for the tip to land" );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new GyroscopicPrecession( context );
	}

	r3BodyId m_topId;
	float m_mass;
	float m_gravity;
	float m_pivotDistance;
	float m_spinInertia;
	float m_transverseInertia;
	float m_azimuth;
	float m_actualAngle;
	float m_expectedAngle;
	float m_elapsed;
	float m_groundTime;
	float m_rate;
	bool m_measuring;
};

static int sampleGyroscopicPrecession = RegisterSample( "Bodies", "Gyroscopic Precession", GyroscopicPrecession::Create );

// This show that gyroscopic torque is necessary for plausible behavior on long skinny objects.
class SpinningCapsule : public Sample
{
public:
	explicit SpinningCapsule( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 30.0f, 25.0f, 15.0f, { 0.0f, 1.0f, 0.0f } );
		}

		m_length = 4.0f;
		m_tolerance = r3World_GetIsotropicInertiaTolerance( m_worldId );
		CreateScene();
	}

	void CreateScene()
	{
		// The tolerance only applies to bodies created after it is set
		r3Capacity capacity = {};
		CreateWorld( &capacity );
		r3World_SetIsotropicInertiaTolerance( m_worldId, m_tolerance );

		AddGroundBox( 20.0f );

		float radius = 0.2f;
		float halfLength = 0.5f * m_length;
		r3Capsule capsule = { { 0.0f, -halfLength, 0.0f }, { 0.0f, halfLength, 0.0f }, radius };

		// Stand on the lower cap, tilted about it
		r3Quat rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 15.0f * R3_PI / 180.0f );
		r3Vec3 axis = r3RotateVector( rotation, r3Vec3_axisY );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = r3OffsetPos( { 0.0f, radius, 0.0f }, halfLength * axis );
		bodyDef.rotation = rotation;
		bodyDef.angularVelocity = 20.0f * axis;
		m_capsuleId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateCapsuleShape( m_capsuleId, &shapeDef, &capsule );
	}

	bool DrawControls() override
	{
		bool changed = false;

		ImGui::PushItemWidth( 10.0f * ImGui::GetFontSize() );
		changed |= ImGui::SliderFloat( "Length", &m_length, 0.0f, 8.0f, "%.1f" );
		changed |= ImGui::SliderFloat( "Tolerance", &m_tolerance, 0.0f, 1.0f, "%.3f" );
		ImGui::PopItemWidth();

		if ( ImGui::Button( "Reset" ) || changed )
		{
			CreateScene();
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		// Same measure the world uses to skip the gyroscopic solve: the deviatoric part of the inertia
		// relative to its mean.
		r3Matrix3 inertia = r3Body_GetLocalRotationalInertia( m_capsuleId );
		float mean = ( inertia.cx.x + inertia.cy.y + inertia.cz.z ) / 3.0f;
		float dx = inertia.cx.x - mean;
		float dy = inertia.cy.y - mean;
		float dz = inertia.cz.z - mean;
		float offDiagonal = inertia.cy.x * inertia.cy.x + inertia.cz.x * inertia.cz.x + inertia.cz.y * inertia.cz.y;
		float deviation = dx * dx + dy * dy + dz * dz + 2.0f * offDiagonal;
		float anisotropy = mean > 0.0f ? sqrtf( 2.0f * deviation / 3.0f ) / mean : 0.0f;
		bool isGyroscopic = anisotropy > m_tolerance;

		r3Pos center = r3Body_GetWorldCenter( m_capsuleId );
		r3Vec3 axis = r3RotateVector( r3Body_GetRotation( m_capsuleId ), r3Vec3_axisY );
		r3Vec3 omega = r3Body_GetAngularVelocity( m_capsuleId );
		float tilt = acosf( r3ClampFloat( r3AbsFloat( axis.y ), 0.0f, 1.0f ) );

		DrawLine( center, r3OffsetPos( center, 0.2f * omega ), MakeColor( r3_colorYellow ) );

		DrawTextLine( "anisotropy %.2f, gyroscopic torque %s", anisotropy, isGyroscopic ? "on" : "off" );
		DrawTextLine( "tilt %.0f deg, spin %.1f rad/s", ( 180.0f / R3_PI ) * tilt, r3Dot( omega, axis ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new SpinningCapsule( context );
	}

	r3BodyId m_capsuleId;
	float m_length;
	float m_tolerance;
};

static int sampleSpinningCapsule = RegisterSample( "Bodies", "Spinning Capsule", SpinningCapsule::Create );

class Weeble : public Sample
{
public:
	explicit Weeble( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 25.0f, 25.0f, r3Pos_zero );
		}

		AddGroundBox( 30.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, 3.0f, 0.0f };
		m_weebleId = r3CreateBody( m_worldId, &bodyDef );

		r3Capsule capsule = { { 0.0f, -1.0f }, { 0.0f, 1.0f }, 1.0f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		r3CreateCapsuleShape( m_weebleId, &shapeDef, &capsule );

		float mass = r3Body_GetMass( m_weebleId );
		r3Matrix3 inertiaTensor = r3Body_GetLocalRotationalInertia( m_weebleId );

		r3Vec3 offset = { 0.0f, -1.5f, 0.0f };

		// See: https://en.wikipedia.org/wiki/Parallel_axis_theorem
		inertiaTensor = r3AddMM( inertiaTensor, r3Steiner( mass, offset ) );

		r3MassData massData = {
			.mass = mass,
			.center = offset,
			.inertia = inertiaTensor,
		};

		r3Body_SetMassData( m_weebleId, massData );

		m_explosionPosition = { 0.0f, -0.1f, 0.0f };
		m_explosionRadius = 8.0f;
		m_explosionMagnitude = 20000.0f;
	}

	bool DrawControls() override
	{
		if ( ImGui::Button( "Teleport" ) )
		{
			r3Body_SetTransform( m_weebleId, { 0.0f, 5.0f, 0.0f }, r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.95f * R3_PI ) );
			r3Body_SetAwake( m_weebleId, true );
		}

		if ( ImGui::Button( "Explode" ) )
		{
			r3ExplosionDef def = r3DefaultExplosionDef();
			def.position = m_explosionPosition;
			def.radius = m_explosionRadius;
			def.falloff = 0.1f;
			def.impulsePerArea = m_explosionMagnitude;
			r3World_Explode( m_worldId, &def );
		}
		ImGui::PushItemWidth( 6.0f * ImGui::GetFontSize() );

		ImGui::SliderFloat( "Magnitude", &m_explosionMagnitude, -100000.0f, 100000.0f, "%.0f" );

		ImGui::PopItemWidth();
		return true;
	}

	void Step() override
	{
		Sample::Step();

		r3Sphere sphere = { r3Vec3_zero, m_explosionRadius };
		DrawWireSphere( { m_explosionPosition, r3Quat_identity }, &sphere, 64, MakeColor( r3_colorAzure ) );

		// This shows how to get the velocity of a point on a body
		r3Vec3 localPoint = { 0.0f, 2.0f, 0.0f };
		r3Pos worldPoint = r3Body_GetWorldPoint( m_weebleId, localPoint );

		r3Vec3 v1 = r3Body_GetLocalPointVelocity( m_weebleId, localPoint );
		r3Vec3 v2 = r3Body_GetWorldPointVelocity( m_weebleId, worldPoint );

		r3Vec3 offset = { 0.05f, 0.0f };
		DrawLine( worldPoint, worldPoint + v1, MakeColor( r3_colorRed ) );
		DrawLine( worldPoint + offset, worldPoint + v2 + offset, MakeColor( r3_colorGreen ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new Weeble( context );
	}

	r3BodyId m_weebleId;
	r3Pos m_explosionPosition;
	float m_explosionRadius;
	float m_explosionMagnitude;
};

static int sampleWeeble = RegisterSample( "Bodies", "Weeble", Weeble::Create );

class DisableBody : public Sample
{
public:
	enum
	{
		e_count = 4
	};

	explicit DisableBody( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 45.0f, 25.0f, 10.0f, r3Pos_zero );
		}

		AddGroundBox( 20.0f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		float linkRadius = 0.1f;
		float linkLength = 5.0f * linkRadius;
		r3Capsule capsule = { { 0.0f, 0.0f, 0.0f }, { 0.0f, -linkLength, 0.0f }, linkRadius };

		r3BodyId parentId = {};
		for ( int link = 0; link < e_count; ++link )
		{
			bodyDef.position = { 0.0f, ( float( e_count ) - link ) * linkLength + 1.0f, 0.0f };
			bodyDef.type = R3_IS_NULL( parentId ) ? r3_kinematicBody : r3_dynamicBody;
			r3BodyId childId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateCapsuleShape( childId, &shapeDef, &capsule );
			m_bodyIds[link] = childId;

			if ( R3_IS_NON_NULL( parentId ) )
			{
				r3WeldJointDef jointDef = r3DefaultWeldJointDef();
				jointDef.base.bodyIdA = parentId;
				jointDef.base.bodyIdB = childId;
				jointDef.base.localFrameA.p = { 0.0f, -linkLength, 0.0f };
				jointDef.angularHertz = 10.0f;
				jointDef.angularDampingRatio = 1.0f;
				r3CreateWeldJoint( m_worldId, &jointDef );
			}

			parentId = childId;
		}

		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 3.0f, 3.0f, 0.0f };
		m_ballId = r3CreateBody( m_worldId, &bodyDef );

		r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
		r3CreateSphereShape( m_ballId, &shapeDef, &sphere );
	}

	bool DrawControls() override
	{
		{
			bool enabled = r3Body_IsEnabled( m_bodyIds[2] );
			if ( ImGui::Checkbox( "Enable Link", &enabled ) )
			{
				if ( enabled )
				{
					r3Body_Enable( m_bodyIds[2] );
				}
				else
				{
					r3Body_Disable( m_bodyIds[2] );
				}
			}
		}

		{
			bool enabled = r3Body_IsEnabled( m_ballId );
			if ( ImGui::Checkbox( "Enable Ball", &enabled ) )
			{
				if ( enabled )
				{
					r3Body_Enable( m_ballId );
				}
				else
				{
					r3Body_Disable( m_ballId );
				}
			}
		}

		return true;
	}

	void Step() override
	{
		r3Body_ApplyLinearImpulseToCenter( m_bodyIds[2], { 0.0f, 0.1f, 0.0f }, true );

		Sample::Step();
	}

	static Sample* Create( SampleContext* context )
	{
		return new DisableBody( context );
	}

	r3BodyId m_bodyIds[e_count];
	r3BodyId m_ballId;
};

static int sampleDisable = RegisterSample( "Bodies", "Disable", DisableBody::Create );

class BodyCast : public Sample
{
public:
	explicit BodyCast( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;
		bodyDef.position = { 5.0f, 5.0f, 0.0f };
		bodyDef.angularVelocity = { 0.1f, -0.1f, 0.1f };
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		m_cylinder = r3CreateCylinder( 2.0f, 0.5f, 0.0f, 16 );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3CreateHullShape( m_bodyId, &shapeDef, m_cylinder );

		m_transform.p = { -10.0f, 2.0f, 0.0f };
		m_transform.q = r3MakeQuatFromAxisAngle( r3Normalize( { 1.0f, -2.0f, 3.0f } ), 0.75f * R3_PI );

		m_baseTranslation = r3Pos_zero;
		m_baseX = 0;
		m_baseY = 0;
		m_origin = r3Pos_zero;
		m_tracking = false;
	}

	~BodyCast() override
	{
		r3DestroyHull( m_cylinder );
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && modifiers == MOD_SHIFT )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin + 10.0f * r3Normalize( pickRay.translation );
			m_baseTranslation = m_transform.p;
			m_tracking = true;
		}
		else
		{
			m_tracking = false;
		}
	}

	void MouseUp( r3Vec2 p, int button ) override
	{
		if ( button == 0 )
		{
			m_tracking = false;
		}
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

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		r3WorldTransform t = { { 0.0f, 0.1f, 0.0f }, r3Quat_identity };
		DrawAxes( t, 4.0f );

		DrawHull( m_transform, m_cylinder, MakeColor( r3_colorBlue ) );
	}

	void Step() override
	{
		// Cast ray
		{
			r3Pos origin = { -9.75f, 3.0f, -4.0f };
			r3Vec3 translation = { 0.0f, 0.0f, 8.0f };
			r3QueryFilter filter = r3DefaultQueryFilter();
			float maxFraction = 1.0f;
			r3BodyCastResult result = r3Body_CastRay( m_bodyId, origin, translation, filter, maxFraction, m_transform );

			DrawLine( origin, origin + maxFraction * translation, MakeColor( r3_colorCyan ) );

			if ( result.hit )
			{
				r3Pos hitPoint = result.point;
				DrawLine( hitPoint, hitPoint + 0.2f * result.normal, MakeColor( r3_colorYellow ) );
				DrawPoint( hitPoint, 10.0f, MakeColor( r3_colorYellow ) );
			}

			DrawPoint( origin, 10.0f, MakeColor( r3_colorGreen ) );
			DrawPoint( origin + translation, 10.0f, MakeColor( r3_colorRed ) );
		}

		// Cast sphere
		{
			r3Pos origin = { -14.5f, 2.5f, 0.5f };
			r3Sphere sphere = { r3Vec3_zero, 0.2f };

			r3ShapeProxy proxy = { &sphere.center, 1, sphere.radius };
			r3Vec3 translation = { 8.0f, 0.0f, 0.0f };
			r3QueryFilter filter = r3DefaultQueryFilter();
			float maxFraction = 1.0f;
			bool canEncroach = true;
			r3BodyCastResult result =
				r3Body_CastShape( m_bodyId, origin, &proxy, translation, filter, maxFraction, canEncroach, m_transform );

			r3Pos sphereCenter = r3OffsetPos( origin, sphere.center );
			if ( result.hit )
			{
				r3WorldTransform t = { origin + result.fraction * translation, r3Quat_identity };
				DrawSolidSphere( t, sphere, MakeColor( r3_colorGreen ) );
				r3Pos hitPoint = result.point;
				DrawLine( hitPoint, hitPoint + 0.2f * result.normal, MakeColor( r3_colorYellow ) );
			}
			else
			{
				r3WorldTransform t = { origin + maxFraction * translation, r3Quat_identity };
				DrawSolidSphere( t, sphere, MakeColor( r3_colorWhite ) );
			}

			DrawLine( sphereCenter, sphereCenter + maxFraction * translation, MakeColor( r3_colorWhite ) );
			DrawPoint( sphereCenter, 10.0f, MakeColor( r3_colorGreen ) );
			DrawPoint( sphereCenter + maxFraction * translation, 10.0f, MakeColor( r3_colorRed ) );
		}

		// Overlap capsule
		{
			r3Pos origin = { -10.0f, 1.0f, 0.5f };
			r3Capsule capsule = { { -.5f, 1.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.5f };
			r3ShapeProxy proxy = { &capsule.center1, 2, capsule.radius };
			bool overlaps = r3Body_OverlapShape( m_bodyId, origin, &proxy, r3DefaultQueryFilter(), m_transform );

			if ( overlaps )
			{
				DrawSolidCapsule( { origin, r3Quat_identity }, capsule, MakeColor( r3_colorGreen ) );
			}
			else
			{
				DrawSolidCapsule( { origin, r3Quat_identity }, capsule, MakeColor( r3_colorGray ) );
			}
		}

		// Collide capsule
		{
			r3Pos origin = { -10.0f, 2.0f, -0.75f };
			r3Capsule capsule = { { -0.25f, 0.0f, 0.0f }, { 0.25f, 1.0f, 0.0f }, 0.3f };
			r3BodyPlaneResult bodyPlanes[4];
			int count = r3Body_CollideMover( m_bodyId, bodyPlanes, 4, origin, &capsule, r3DefaultQueryFilter(), m_transform );
			DrawSolidCapsule( { origin, r3Quat_identity }, capsule, MakeColor( r3_colorPurple ) );

			for ( int i = 0; i < count; ++i )
			{
				r3PlaneResult result = bodyPlanes[i].result;
				DrawPlane( result.plane.normal, r3ToPos( result.point ), MakeColor( r3_colorOrange ) );
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new BodyCast( context );
	}

	r3HullData* m_cylinder;
	r3BodyId m_bodyId;
	r3WorldTransform m_transform;

	r3Pos m_baseTranslation;
	r3Pos m_origin;
	int m_baseX;
	int m_baseY;
	bool m_tracking;
};

static int sampleBodyCast = RegisterSample( "Bodies", "Cast", BodyCast::Create );

// This shows how to drive a kinematic body to reach a target
class Kinematic : public Sample
{
public:
	explicit Kinematic( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 10.0f, { 0.0f, 1.5f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		m_amplitude = 2.0f;

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_kinematicBody;
			bodyDef.position.x = 2.0f * m_amplitude;
			bodyDef.position.y = m_amplitude + 1.0f;

			m_bodyId = r3CreateBody( m_worldId, &bodyDef );

			r3BoxHull box = r3MakeBoxHull( 0.1f, 1.0f, 0.2f );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( m_bodyId, &shapeDef, &box.base );
		}

		m_time = 0.0f;
	}

	void Step() override
	{
		float timeStep = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		if ( m_context->pause && m_context->singleStep == 0 )
		{
			timeStep = 0.0f;
		}

		float delay = 2.0f;

		if ( timeStep > 0.0f && m_time > delay )
		{
			float t = m_time - delay;

			r3Pos point;
			point.x = 2.0f * m_amplitude * cosf( t );
			point.y = m_amplitude * ( sinf( 2.0f * t ) + 1.0f ) + 1.0f;
			point.z = 0.0f;
			r3Quat rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 2.0f * t );

			r3Vec3 axis = r3RotateVector( rotation, { 0.0f, 1.0f, 0.0f } );
			DrawLine( point - 0.5f * axis, point + 0.5f * axis, MakeColor( r3_colorPlum ) );
			DrawPoint( point, 10.0f, MakeColor( r3_colorPlum ) );

			r3Body_SetTargetTransform( m_bodyId, { point, rotation }, timeStep, true );
		}

		Sample::Step();

		m_time += timeStep;
	}

	static Sample* Create( SampleContext* context )
	{
		return new Kinematic( context );
	}

	r3BodyId m_bodyId;
	float m_amplitude;
	float m_time;
};

static int sampleKinematic = RegisterSample( "Bodies", "Kinematic", Kinematic::Create );

class LockMixing : public Sample
{
public:
	explicit LockMixing( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 40.0f, r3Pos_zero );
		}

		AddGroundBox( 20.0f );

		r3BoxHull cube = r3MakeBoxHull( 1.0f, 1.0f, 1.0f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.name = "free";
			bodyDef.position = { 0.0f, 2.0f, 0.0f };

			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.name = "angular xz";
			bodyDef.position = { 2.0f, 2.0f, 0.0f };
			bodyDef.motionLocks.angularX = true;
			// bodyDef.motionLocks.angularY = true;
			bodyDef.motionLocks.angularZ = true;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.name = "linear xyz";
			bodyDef.position = { -2.0f, 2.0f, 0.0f };
			bodyDef.motionLocks.linearX = true;
			bodyDef.motionLocks.linearY = true;
			bodyDef.motionLocks.linearZ = true;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.name = "full";
			bodyDef.position = { 0.0f, 1.0f, 2.0f };
			bodyDef.motionLocks.linearX = true;
			bodyDef.motionLocks.linearY = true;
			bodyDef.motionLocks.linearZ = true;
			bodyDef.motionLocks.angularX = true;
			bodyDef.motionLocks.angularY = true;
			bodyDef.motionLocks.angularZ = true;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "static";
			bodyDef.position = { 0.0f, 1.0f, -3.0f };
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( bodyId, &shapeDef, &cube.base );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new LockMixing( context );
	}
};

static int sampleLockMixing = RegisterSample( "Bodies", "Lock Mixing", LockMixing::Create );

// A fully rotation locked body uses a zero inverse inertia tensor
class FixedRotation : public Sample
{
public:
	explicit FixedRotation( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 15.0f, 10.0f, r3Pos_zero );
		}

		AddGroundBox( 20.0f );

		r3Capsule capsule = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, 0.3f };
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.0f, 0.5f, 0.0f };

			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position = { 0.3f, 0.5f, 0.0f };
			bodyDef.type = r3_dynamicBody;
			bodyDef.gravityScale = 0.0f;
			bodyDef.enableSleep = false;
			bodyDef.motionLocks.angularX = true;
			bodyDef.motionLocks.angularY = true;
			bodyDef.motionLocks.angularZ = true;

			capsule.radius = 0.2f;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new FixedRotation( context );
	}
};

static int sampleFixedRotation = RegisterSample( "Bodies", "Fixed Rotation", FixedRotation::Create );

// A spinning class ring flips its heavy gem from bottom to top, like this video:
// https://www.youtube.com/watch?v=_up0BiLCliA
// This is a fiddley test and requires careful tuning.
class ClassRing : public Sample
{
public:
	explicit ClassRing( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 40.0f, 30.0f, 15.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 100.0f );

		constexpr int n = 24;
		constexpr float r = 1.0f;
		constexpr float tubeRadius = 0.1f * r;
		constexpr float axisRadius = r - tubeRadius;

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = { 0.0f, r, 0.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 13.0f * R3_PI / 180.0f );
		bodyDef.allowFastRotation = true;
		bodyDef.enableContactRecycling = false;
		r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;

		// Band built from a loop of capsules.
		r3Vec3 vertices[n];
		float deltaAngle = 2.0f * R3_PI / n;
		r3CosSin cs = r3ComputeCosSin( deltaAngle );
		float x = axisRadius, y = 0.0f;
		for ( int i = 0; i < n; ++i )
		{
			vertices[i] = { x, y, 0.0f };
			float x2 = cs.cosine * x - cs.sine * y;
			float y2 = cs.sine * x + cs.cosine * y;
			x = x2;
			y = y2;
		}

		for ( int i = 0; i < n; ++i )
		{
			r3Capsule capsule = { vertices[i], vertices[( i + 1 ) % n], tubeRadius };
			r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}

		// Heavy gem provides the mass asymmetry that drives the inversion
		shapeDef.density = 2.0f;
		r3Sphere sphere = { .center = { 0.0f, -0.65f * r, 0.0f }, .radius = 0.3f };
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );

		r3Vec3 angularVelocity = r3RotateVector( bodyDef.rotation, { 0.0f, 100.0f, 0.0f } );
		r3Body_SetAngularVelocity( bodyId, angularVelocity );

		m_ringId = bodyId;
	}

	void Step() override
	{
		// This needs a high simulation rate so that contact points keep up with the high speed rotation.
		float hertz = m_context->hertz;
		int subStepCount = m_context->subStepCount;

		// 960Hz simulation
		int multiplier = 16;
		m_context->hertz = multiplier * 60.0f;
		m_context->subStepCount = 8;

		// Multiple hidden steps to keep the render real-time.
		for ( int i = 0; i < multiplier - 1; ++i )
		{
			r3World_Step( m_worldId, 1.0f / m_context->hertz, m_context->subStepCount );
		}

		Sample::Step();

		m_context->hertz = hertz;
		m_context->subStepCount = subStepCount;
	}

	static Sample* Create( SampleContext* context )
	{
		return new ClassRing( context );
	}

	r3BodyId m_ringId;
};

static int sampleClassRing = RegisterSample( "Bodies", "Class Ring", ClassRing::Create );

/*
mandude — 9:34 AM
I've run into a minor, and admittedly pretty niche, issue with kinematic bodies. Because rebox3d will skip mass computations on
kinematic bodies, the center of mass is never set. This means if the origin of a shape attached to the body isn't in the center of
the shape, and you add an angular velocity, the shape will rotate about whatever the shape's origin is. For a simple example, if
you have a cube as a mesh, with opposing corners at (0, 0, 0) and (1, 1, 1), rotation will happen about the corner of the cube.
It's possible to work around this by calling setMassData with zero mass, a custom center of mass, and an identity matrix for the
inertia tensor. That function tries to preserve momentum, so it can have unexpected effects on the velocity if the body is already
moving, so perhaps it would be useful to have a more direct way to specify a custom offset for the origin of a kinematic body?
 */
class OffsetKinematic : public Sample
{
public:
	explicit OffsetKinematic( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 0.0f, 30.0f, 10.0f, { 0.0f, 1.5f, 0.0f } );
		}

		AddGroundBox( 20.0f );

		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.name = "kinematic";
			bodyDef.type = r3_kinematicBody;
			bodyDef.position.y = 3.0;
			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );
			r3Vec3 offset = { 0.5f, 0.5f, 1.0f };
			r3BoxHull box = r3MakeTransformedBoxHull( 0.5f, 0.5f, 1.0f, { .p = offset, .q = r3Quat_identity} );
			r3ShapeDef shapeDef = r3DefaultShapeDef();
			r3CreateHullShape( bodyId, &shapeDef, &box.base );

			r3MassData massData = r3Body_GetMassData( bodyId );
			massData.center = offset;
			r3Body_SetMassData( bodyId, massData );

			r3Vec3 angularVelocity = {1.0f, -1.0f, 2.0f};
			r3Body_SetAngularVelocity( bodyId, angularVelocity );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new OffsetKinematic( context );
	}
};

static int sampleOffsetKinematic = RegisterSample( "Bodies", "Offset Kinematic", OffsetKinematic::Create );
