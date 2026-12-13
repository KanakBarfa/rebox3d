// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/math_functions.h"

// One sub-test per joint type. Each creates the joint, exercises the shared
// r3Joint_* API plus every type-specific accessor, then steps to make sure the
// joint solves without tripping a validation assert.

typedef struct JointFixture
{
	r3WorldId worldId;
	r3BodyId groundId;
	r3BodyId bodyId;
} JointFixture;

// Static ground plus a dynamic box, anchored so a point-coincident joint starts
// satisfied. Gravity is off so the body stays put across the handful of steps
// each sub-test takes.
static JointFixture CreateJointFixture( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;

	JointFixture f;
	f.worldId = r3CreateWorld( &worldDef );

	r3BodyDef groundDef = r3DefaultBodyDef();
	f.groundId = r3CreateBody( f.worldId, &groundDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 0.0f, 4.0f, 0.0f };
	f.bodyId = r3CreateBody( f.worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	r3BoxHull box = r3MakeCubeHull( 0.5f );
	r3CreateHullShape( f.bodyId, &shapeDef, &box.base );

	return f;
}

// Place the joint anchor at the dynamic body so both local frames map to the
// same world point.
static void SetCommonFrames( r3JointDef* base, const JointFixture* f )
{
	base->bodyIdA = f->groundId;
	base->bodyIdB = f->bodyId;
	base->localFrameA.p = (r3Vec3){ 0.0f, 4.0f, 0.0f };
	base->localFrameB.p = (r3Vec3){ 0.0f, 0.0f, 0.0f };
}

// Step a few times, destroy the joint, then the world. Destroying the joint
// explicitly also covers r3DestroyJoint and stale-handle detection.
static int FinishJoint( r3JointId jointId, r3WorldId worldId )
{
	for ( int i = 0; i < 8; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	r3DestroyJoint( jointId, true );
	ENSURE( r3Joint_IsValid( jointId ) == false );

	r3DestroyWorld( worldId );
	return 0;
}

// Exercise the API shared by every joint type. Frames are saved and restored so
// the caller's setup survives.
static int ExerciseJointBase( r3JointId jointId, r3WorldId worldId, r3BodyId bodyIdA, r3BodyId bodyIdB, r3JointType expectedType )
{
	ENSURE( r3Joint_IsValid( jointId ) );
	ENSURE( r3Joint_GetType( jointId ) == expectedType );
	ENSURE( R3_ID_EQUALS( r3Joint_GetBodyA( jointId ), bodyIdA ) );
	ENSURE( R3_ID_EQUALS( r3Joint_GetBodyB( jointId ), bodyIdB ) );

	// R3_ID_EQUALS does not work for world ids
	r3WorldId gotWorld = r3Joint_GetWorld( jointId );
	ENSURE( gotWorld.index1 == worldId.index1 && gotWorld.generation == worldId.generation );

	r3Transform originalA = r3Joint_GetLocalFrameA( jointId );
	r3Transform originalB = r3Joint_GetLocalFrameB( jointId );

	r3Transform frameA = { { 0.1f, 0.2f, 0.3f }, r3Quat_identity };
	r3Joint_SetLocalFrameA( jointId, frameA );
	r3Transform gotA = r3Joint_GetLocalFrameA( jointId );
	ENSURE( gotA.p.x == frameA.p.x && gotA.p.y == frameA.p.y && gotA.p.z == frameA.p.z );

	r3Transform frameB = { { -0.4f, 0.5f, -0.6f }, r3Quat_identity };
	r3Joint_SetLocalFrameB( jointId, frameB );
	r3Transform gotB = r3Joint_GetLocalFrameB( jointId );
	ENSURE( gotB.p.x == frameB.p.x && gotB.p.y == frameB.p.y && gotB.p.z == frameB.p.z );

	r3Joint_SetCollideConnected( jointId, true );
	ENSURE( r3Joint_GetCollideConnected( jointId ) == true );
	r3Joint_SetCollideConnected( jointId, false );
	ENSURE( r3Joint_GetCollideConnected( jointId ) == false );

	int userData = 0;
	r3Joint_SetUserData( jointId, &userData );
	ENSURE( r3Joint_GetUserData( jointId ) == &userData );

	r3Joint_SetConstraintTuning( jointId, 90.0f, 3.0f );
	float hertz = 0.0f;
	float dampingRatio = 0.0f;
	r3Joint_GetConstraintTuning( jointId, &hertz, &dampingRatio );
	ENSURE( hertz == 90.0f );
	ENSURE( dampingRatio == 3.0f );

	r3Joint_SetForceThreshold( jointId, 100.0f );
	ENSURE( r3Joint_GetForceThreshold( jointId ) == 100.0f );

	r3Joint_SetTorqueThreshold( jointId, 200.0f );
	ENSURE( r3Joint_GetTorqueThreshold( jointId ) == 200.0f );

	r3Joint_WakeBodies( jointId );

	// No stable value to assert before the first step, call for coverage
	r3Vec3 force = r3Joint_GetConstraintForce( jointId );
	r3Vec3 torque = r3Joint_GetConstraintTorque( jointId );
	float linearSeparation = r3Joint_GetLinearSeparation( jointId );
	MAYBE_UNUSED( force );
	MAYBE_UNUSED( torque );
	MAYBE_UNUSED( linearSeparation );

	// Wheel joint angular separation is an unimplemented todo in joint.c that
	// asserts. Every other type computes it.
	if ( expectedType != r3_wheelJoint )
	{
		float angularSeparation = r3Joint_GetAngularSeparation( jointId );
		MAYBE_UNUSED( angularSeparation );
	}

	r3Joint_SetLocalFrameA( jointId, originalA );
	r3Joint_SetLocalFrameB( jointId, originalB );

	return 0;
}

static int TestParallelJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3ParallelJointDef def = r3DefaultParallelJointDef();
	SetCommonFrames( &def.base, &f );
	def.hertz = 2.0f;
	def.dampingRatio = 0.5f;
	def.maxTorque = 100.0f;
	r3JointId jointId = r3CreateParallelJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_parallelJoint ) != 0 )
	{
		return 1;
	}

	r3ParallelJoint_SetSpringHertz( jointId, 5.0f );
	ENSURE( r3ParallelJoint_GetSpringHertz( jointId ) == 5.0f );

	r3ParallelJoint_SetSpringDampingRatio( jointId, 0.7f );
	ENSURE( r3ParallelJoint_GetSpringDampingRatio( jointId ) == 0.7f );

	r3ParallelJoint_SetMaxTorque( jointId, 250.0f );
	ENSURE( r3ParallelJoint_GetMaxTorque( jointId ) == 250.0f );

	return FinishJoint( jointId, f.worldId );
}

static int TestDistanceJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3DistanceJointDef def = r3DefaultDistanceJointDef();
	SetCommonFrames( &def.base, &f );
	def.length = 2.0f;
	r3JointId jointId = r3CreateDistanceJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_distanceJoint ) != 0 )
	{
		return 1;
	}

	r3DistanceJoint_SetLength( jointId, 3.0f );
	ENSURE( r3DistanceJoint_GetLength( jointId ) == 3.0f );

	r3DistanceJoint_EnableSpring( jointId, true );
	ENSURE( r3DistanceJoint_IsSpringEnabled( jointId ) == true );

	r3DistanceJoint_SetSpringForceRange( jointId, -50.0f, 75.0f );
	float lowerForce = 0.0f;
	float upperForce = 0.0f;
	r3DistanceJoint_GetSpringForceRange( jointId, &lowerForce, &upperForce );
	ENSURE( lowerForce == -50.0f && upperForce == 75.0f );

	r3DistanceJoint_SetSpringHertz( jointId, 4.0f );
	ENSURE( r3DistanceJoint_GetSpringHertz( jointId ) == 4.0f );

	r3DistanceJoint_SetSpringDampingRatio( jointId, 0.6f );
	ENSURE( r3DistanceJoint_GetSpringDampingRatio( jointId ) == 0.6f );

	r3DistanceJoint_EnableLimit( jointId, true );
	ENSURE( r3DistanceJoint_IsLimitEnabled( jointId ) == true );

	r3DistanceJoint_SetLengthRange( jointId, 1.0f, 5.0f );
	ENSURE( r3DistanceJoint_GetMinLength( jointId ) == 1.0f );
	ENSURE( r3DistanceJoint_GetMaxLength( jointId ) == 5.0f );

	float currentLength = r3DistanceJoint_GetCurrentLength( jointId );
	MAYBE_UNUSED( currentLength );

	r3DistanceJoint_EnableMotor( jointId, true );
	ENSURE( r3DistanceJoint_IsMotorEnabled( jointId ) == true );

	r3DistanceJoint_SetMotorSpeed( jointId, 1.5f );
	ENSURE( r3DistanceJoint_GetMotorSpeed( jointId ) == 1.5f );

	r3DistanceJoint_SetMaxMotorForce( jointId, 25.0f );
	ENSURE( r3DistanceJoint_GetMaxMotorForce( jointId ) == 25.0f );

	float motorForce = r3DistanceJoint_GetMotorForce( jointId );
	MAYBE_UNUSED( motorForce );

	return FinishJoint( jointId, f.worldId );
}

static int TestFilterJoint( void )
{
	JointFixture f = CreateJointFixture();

	// The filter joint has no type-specific API. It only disables collision and
	// keeps both bodies in the same island.
	r3FilterJointDef def = r3DefaultFilterJointDef();
	def.base.bodyIdA = f.groundId;
	def.base.bodyIdB = f.bodyId;
	r3JointId jointId = r3CreateFilterJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_filterJoint ) != 0 )
	{
		return 1;
	}

	return FinishJoint( jointId, f.worldId );
}

static int TestMotorJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3MotorJointDef def = r3DefaultMotorJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateMotorJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_motorJoint ) != 0 )
	{
		return 1;
	}

	r3Vec3 linearVelocity = { 1.0f, 2.0f, 3.0f };
	r3MotorJoint_SetLinearVelocity( jointId, linearVelocity );
	r3Vec3 gotLinear = r3MotorJoint_GetLinearVelocity( jointId );
	ENSURE( gotLinear.x == 1.0f && gotLinear.y == 2.0f && gotLinear.z == 3.0f );

	r3Vec3 angularVelocity = { 0.1f, 0.2f, 0.3f };
	r3MotorJoint_SetAngularVelocity( jointId, angularVelocity );
	r3Vec3 gotAngular = r3MotorJoint_GetAngularVelocity( jointId );
	ENSURE( gotAngular.x == 0.1f && gotAngular.y == 0.2f && gotAngular.z == 0.3f );

	r3MotorJoint_SetMaxVelocityForce( jointId, 500.0f );
	ENSURE( r3MotorJoint_GetMaxVelocityForce( jointId ) == 500.0f );

	r3MotorJoint_SetMaxVelocityTorque( jointId, 600.0f );
	ENSURE( r3MotorJoint_GetMaxVelocityTorque( jointId ) == 600.0f );

	r3MotorJoint_SetLinearHertz( jointId, 3.0f );
	ENSURE( r3MotorJoint_GetLinearHertz( jointId ) == 3.0f );

	r3MotorJoint_SetLinearDampingRatio( jointId, 0.8f );
	ENSURE( r3MotorJoint_GetLinearDampingRatio( jointId ) == 0.8f );

	r3MotorJoint_SetAngularHertz( jointId, 4.0f );
	ENSURE( r3MotorJoint_GetAngularHertz( jointId ) == 4.0f );

	r3MotorJoint_SetAngularDampingRatio( jointId, 0.9f );
	ENSURE( r3MotorJoint_GetAngularDampingRatio( jointId ) == 0.9f );

	r3MotorJoint_SetMaxSpringForce( jointId, 700.0f );
	ENSURE( r3MotorJoint_GetMaxSpringForce( jointId ) == 700.0f );

	r3MotorJoint_SetMaxSpringTorque( jointId, 800.0f );
	ENSURE( r3MotorJoint_GetMaxSpringTorque( jointId ) == 800.0f );

	return FinishJoint( jointId, f.worldId );
}

static int TestMoverJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3MoverJointDef def = r3DefaultMoverJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateMoverJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_moverJoint ) != 0 )
	{
		return 1;
	}

	r3Vec3 velocity = { 1.0f, 2.0f, -3.0f };
	r3MoverJoint_SetLinearVelocity( jointId, velocity );
	r3Vec3 gotVelocity = r3MoverJoint_GetLinearVelocity( jointId );
	ENSURE( gotVelocity.x == 1.0f && gotVelocity.y == 2.0f && gotVelocity.z == -3.0f );

	// The y axis has no force budget, so it must stay at rest while x and z reach the target
	float maxForce = 1000.0f;
	r3MoverJoint_SetMaxVelocityForce( jointId, maxForce );
	float gotForce = r3MoverJoint_GetMaxVelocityForce( jointId );
	ENSURE( gotForce == 1000.0f );

	for ( int i = 0; i < 30; ++i )
	{
		r3World_Step( f.worldId, 1.0f / 60.0f, 4 );
	}

	r3Vec3 v = r3Body_GetLinearVelocity( f.bodyId );
	ENSURE_SMALL( v.x - 1.0f, 1.0e-4f );
	ENSURE_SMALL( v.y, 1.0e-4f );
	ENSURE_SMALL( v.z + 3.0f, 1.0e-4f );

	r3Vec3 w = r3Body_GetAngularVelocity( f.bodyId );
	ENSURE( w.x == 0.0f && w.y == 0.0f && w.z == 0.0f );

	return FinishJoint( jointId, f.worldId );
}

// A box held up by a pogo spring under gravity should settle at the rest length
static int TestPogoJoint( void )
{
	JointFixture f = CreateJointFixture();
	r3World_SetGravity( f.worldId, (r3Vec3){ 0.0f, -10.0f, 0.0f } );

	float restLength = 2.0f;
	float mass = r3Body_GetMass( f.bodyId );

	r3PogoJointDef def = r3DefaultPogoJointDef();
	def.base.bodyIdA = f.groundId;
	def.base.bodyIdB = f.bodyId;
	def.base.localFrameA.p = (r3Vec3){ 0.0f, 1.0f, 0.0f };
	def.base.localFrameB.p = (r3Vec3){ 0.0f, 0.0f, 0.0f };
	def.normal = r3Vec3_axisY;
	def.restLength = restLength;
	def.hertz = 2.0f;
	def.dampingRatio = 1.0f;
	def.maxCompressionForce = 100.0f * 10.0f * mass;
	def.maxTensionForce = 100.0f * 10.0f * mass;
	r3JointId jointId = r3CreatePogoJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_pogoJoint ) != 0 )
	{
		return 1;
	}

	r3PogoJoint_SetRestLength( jointId, restLength );
	ENSURE( r3PogoJoint_GetRestLength( jointId ) == restLength );

	r3PogoJoint_SetSpringHertz( jointId, 3.0f );
	ENSURE( r3PogoJoint_GetSpringHertz( jointId ) == 3.0f );

	r3PogoJoint_SetSpringDampingRatio( jointId, 0.9f );
	ENSURE( r3PogoJoint_GetSpringDampingRatio( jointId ) == 0.9f );

	float maxTension = 50.0f * 10.0f * mass;
	r3PogoJoint_SetMaxTensionForce( jointId, maxTension );
	ENSURE( r3PogoJoint_GetMaxTensionForce( jointId ) == maxTension );

	float maxCompression = 60.0f * 10.0f * mass;
	r3PogoJoint_SetMaxCompressionForce( jointId, maxCompression );
	ENSURE( r3PogoJoint_GetMaxCompressionForce( jointId ) == maxCompression );

	r3Vec3 normal = r3Normalize( (r3Vec3){ 0.2f, 1.0f, 0.0f } );
	r3PogoJoint_SetNormal( jointId, normal );
	r3Vec3 gotNormal = r3PogoJoint_GetNormal( jointId );
	ENSURE( gotNormal.x == normal.x && gotNormal.y == normal.y && gotNormal.z == normal.z );
	r3PogoJoint_SetNormal( jointId, r3Vec3_axisY );

	// Starts stretched by one meter
	ENSURE_SMALL( r3PogoJoint_GetCurrentLength( jointId ) - 3.0f, 1.0e-5f );

	for ( int i = 0; i < 300; ++i )
	{
		r3World_Step( f.worldId, 1.0f / 60.0f, 4 );
	}

	ENSURE_SMALL( r3PogoJoint_GetCurrentLength( jointId ) - restLength, 0.01f );
	ENSURE_SMALL( r3Body_GetLinearVelocity( f.bodyId ).y, 0.01f );

	// Holding the weight takes an impulse of m * g * h each sub-step
	ENSURE_SMALL( r3PogoJoint_GetImpulse( jointId ) - mass * 10.0f / 240.0f, 0.001f * mass );

	r3Vec3 force = r3Joint_GetConstraintForce( jointId );
	ENSURE_SMALL( force.y - mass * 10.0f, 0.1f * mass );

	return FinishJoint( jointId, f.worldId );
}

static int TestPrismaticJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3PrismaticJointDef def = r3DefaultPrismaticJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreatePrismaticJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_prismaticJoint ) != 0 )
	{
		return 1;
	}

	r3PrismaticJoint_EnableSpring( jointId, true );
	ENSURE( r3PrismaticJoint_IsSpringEnabled( jointId ) == true );

	r3PrismaticJoint_SetSpringHertz( jointId, 5.0f );
	ENSURE( r3PrismaticJoint_GetSpringHertz( jointId ) == 5.0f );

	r3PrismaticJoint_SetSpringDampingRatio( jointId, 0.5f );
	ENSURE( r3PrismaticJoint_GetSpringDampingRatio( jointId ) == 0.5f );

	r3PrismaticJoint_SetTargetTranslation( jointId, 1.0f );
	ENSURE( r3PrismaticJoint_GetTargetTranslation( jointId ) == 1.0f );

	r3PrismaticJoint_EnableLimit( jointId, true );
	ENSURE( r3PrismaticJoint_IsLimitEnabled( jointId ) == true );

	r3PrismaticJoint_SetLimits( jointId, -2.0f, 2.0f );
	ENSURE( r3PrismaticJoint_GetLowerLimit( jointId ) == -2.0f );
	ENSURE( r3PrismaticJoint_GetUpperLimit( jointId ) == 2.0f );

	r3PrismaticJoint_EnableMotor( jointId, true );
	ENSURE( r3PrismaticJoint_IsMotorEnabled( jointId ) == true );

	r3PrismaticJoint_SetMotorSpeed( jointId, 1.5f );
	ENSURE( r3PrismaticJoint_GetMotorSpeed( jointId ) == 1.5f );

	r3PrismaticJoint_SetMaxMotorForce( jointId, 30.0f );
	ENSURE( r3PrismaticJoint_GetMaxMotorForce( jointId ) == 30.0f );

	float motorForce = r3PrismaticJoint_GetMotorForce( jointId );
	float translation = r3PrismaticJoint_GetTranslation( jointId );
	float speed = r3PrismaticJoint_GetSpeed( jointId );
	MAYBE_UNUSED( motorForce );
	MAYBE_UNUSED( translation );
	MAYBE_UNUSED( speed );

	return FinishJoint( jointId, f.worldId );
}

static int TestRevoluteJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3RevoluteJointDef def = r3DefaultRevoluteJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateRevoluteJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_revoluteJoint ) != 0 )
	{
		return 1;
	}

	r3RevoluteJoint_EnableSpring( jointId, true );
	ENSURE( r3RevoluteJoint_IsSpringEnabled( jointId ) == true );

	r3RevoluteJoint_SetSpringHertz( jointId, 5.0f );
	ENSURE( r3RevoluteJoint_GetSpringHertz( jointId ) == 5.0f );

	r3RevoluteJoint_SetSpringDampingRatio( jointId, 0.5f );
	ENSURE( r3RevoluteJoint_GetSpringDampingRatio( jointId ) == 0.5f );

	r3RevoluteJoint_SetTargetAngle( jointId, 0.5f );
	ENSURE( r3RevoluteJoint_GetTargetAngle( jointId ) == 0.5f );

	float angle = r3RevoluteJoint_GetAngle( jointId );
	MAYBE_UNUSED( angle );

	r3RevoluteJoint_EnableLimit( jointId, true );
	ENSURE( r3RevoluteJoint_IsLimitEnabled( jointId ) == true );

	r3RevoluteJoint_SetLimits( jointId, -1.0f, 1.0f );
	ENSURE( r3RevoluteJoint_GetLowerLimit( jointId ) == -1.0f );
	ENSURE( r3RevoluteJoint_GetUpperLimit( jointId ) == 1.0f );

	r3RevoluteJoint_EnableMotor( jointId, true );
	ENSURE( r3RevoluteJoint_IsMotorEnabled( jointId ) == true );

	r3RevoluteJoint_SetMotorSpeed( jointId, 2.0f );
	ENSURE( r3RevoluteJoint_GetMotorSpeed( jointId ) == 2.0f );

	r3RevoluteJoint_SetMaxMotorTorque( jointId, 40.0f );
	ENSURE( r3RevoluteJoint_GetMaxMotorTorque( jointId ) == 40.0f );

	float motorTorque = r3RevoluteJoint_GetMotorTorque( jointId );
	MAYBE_UNUSED( motorTorque );

	return FinishJoint( jointId, f.worldId );
}

static int TestSphericalJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3SphericalJointDef def = r3DefaultSphericalJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateSphericalJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_sphericalJoint ) != 0 )
	{
		return 1;
	}

	r3SphericalJoint_EnableConeLimit( jointId, true );
	ENSURE( r3SphericalJoint_IsConeLimitEnabled( jointId ) == true );

	r3SphericalJoint_SetConeLimit( jointId, 0.5f );
	ENSURE( r3SphericalJoint_GetConeLimit( jointId ) == 0.5f );

	float coneAngle = r3SphericalJoint_GetConeAngle( jointId );
	MAYBE_UNUSED( coneAngle );

	r3SphericalJoint_EnableTwistLimit( jointId, true );
	ENSURE( r3SphericalJoint_IsTwistLimitEnabled( jointId ) == true );

	r3SphericalJoint_SetTwistLimits( jointId, -0.5f, 0.5f );
	ENSURE( r3SphericalJoint_GetLowerTwistLimit( jointId ) == -0.5f );
	ENSURE( r3SphericalJoint_GetUpperTwistLimit( jointId ) == 0.5f );

	float twistAngle = r3SphericalJoint_GetTwistAngle( jointId );
	MAYBE_UNUSED( twistAngle );

	r3SphericalJoint_EnableSpring( jointId, true );
	ENSURE( r3SphericalJoint_IsSpringEnabled( jointId ) == true );

	r3SphericalJoint_SetSpringHertz( jointId, 5.0f );
	ENSURE( r3SphericalJoint_GetSpringHertz( jointId ) == 5.0f );

	r3SphericalJoint_SetSpringDampingRatio( jointId, 0.5f );
	ENSURE( r3SphericalJoint_GetSpringDampingRatio( jointId ) == 0.5f );

	// 90 degrees about z, a unit quaternion that round-trips through storage
	r3Quat targetRotation = { { 0.0f, 0.0f, 0.7071068f }, 0.7071068f };
	r3SphericalJoint_SetTargetRotation( jointId, targetRotation );
	r3Quat gotRotation = r3SphericalJoint_GetTargetRotation( jointId );
	ENSURE_SMALL( gotRotation.v.x - targetRotation.v.x, 1.0e-5f );
	ENSURE_SMALL( gotRotation.v.y - targetRotation.v.y, 1.0e-5f );
	ENSURE_SMALL( gotRotation.v.z - targetRotation.v.z, 1.0e-5f );
	ENSURE_SMALL( gotRotation.s - targetRotation.s, 1.0e-5f );

	r3SphericalJoint_EnableMotor( jointId, true );
	ENSURE( r3SphericalJoint_IsMotorEnabled( jointId ) == true );

	r3Vec3 motorVelocity = { 0.1f, 0.2f, 0.3f };
	r3SphericalJoint_SetMotorVelocity( jointId, motorVelocity );
	r3Vec3 gotMotorVelocity = r3SphericalJoint_GetMotorVelocity( jointId );
	ENSURE( gotMotorVelocity.x == 0.1f && gotMotorVelocity.y == 0.2f && gotMotorVelocity.z == 0.3f );

	r3SphericalJoint_SetMaxMotorTorque( jointId, 50.0f );
	ENSURE( r3SphericalJoint_GetMaxMotorTorque( jointId ) == 50.0f );

	r3Vec3 motorTorque = r3SphericalJoint_GetMotorTorque( jointId );
	MAYBE_UNUSED( motorTorque );

	return FinishJoint( jointId, f.worldId );
}

static int TestWeldJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3WeldJointDef def = r3DefaultWeldJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateWeldJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_weldJoint ) != 0 )
	{
		return 1;
	}

	r3WeldJoint_SetLinearHertz( jointId, 3.0f );
	ENSURE( r3WeldJoint_GetLinearHertz( jointId ) == 3.0f );

	r3WeldJoint_SetLinearDampingRatio( jointId, 0.5f );
	ENSURE( r3WeldJoint_GetLinearDampingRatio( jointId ) == 0.5f );

	r3WeldJoint_SetAngularHertz( jointId, 4.0f );
	ENSURE( r3WeldJoint_GetAngularHertz( jointId ) == 4.0f );

	r3WeldJoint_SetAngularDampingRatio( jointId, 0.7f );
	ENSURE( r3WeldJoint_GetAngularDampingRatio( jointId ) == 0.7f );

	return FinishJoint( jointId, f.worldId );
}

static int TestWheelJoint( void )
{
	JointFixture f = CreateJointFixture();

	r3WheelJointDef def = r3DefaultWheelJointDef();
	SetCommonFrames( &def.base, &f );
	r3JointId jointId = r3CreateWheelJoint( f.worldId, &def );

	if ( ExerciseJointBase( jointId, f.worldId, f.groundId, f.bodyId, r3_wheelJoint ) != 0 )
	{
		return 1;
	}

	r3WheelJoint_EnableSuspension( jointId, true );
	ENSURE( r3WheelJoint_IsSuspensionEnabled( jointId ) == true );

	r3WheelJoint_SetSuspensionHertz( jointId, 5.0f );
	ENSURE( r3WheelJoint_GetSuspensionHertz( jointId ) == 5.0f );

	r3WheelJoint_SetSuspensionDampingRatio( jointId, 0.5f );
	ENSURE( r3WheelJoint_GetSuspensionDampingRatio( jointId ) == 0.5f );

	r3WheelJoint_EnableSuspensionLimit( jointId, true );
	ENSURE( r3WheelJoint_IsSuspensionLimitEnabled( jointId ) == true );

	r3WheelJoint_SetSuspensionLimits( jointId, -1.0f, 1.0f );
	ENSURE( r3WheelJoint_GetLowerSuspensionLimit( jointId ) == -1.0f );
	ENSURE( r3WheelJoint_GetUpperSuspensionLimit( jointId ) == 1.0f );

	r3WheelJoint_EnableSpinMotor( jointId, true );
	ENSURE( r3WheelJoint_IsSpinMotorEnabled( jointId ) == true );

	r3WheelJoint_SetSpinMotorSpeed( jointId, 6.0f );
	ENSURE( r3WheelJoint_GetSpinMotorSpeed( jointId ) == 6.0f );

	r3WheelJoint_SetMaxSpinTorque( jointId, 35.0f );
	ENSURE( r3WheelJoint_GetMaxSpinTorque( jointId ) == 35.0f );

	float spinSpeed = r3WheelJoint_GetSpinSpeed( jointId );
	float spinTorque = r3WheelJoint_GetSpinTorque( jointId );
	MAYBE_UNUSED( spinSpeed );
	MAYBE_UNUSED( spinTorque );

	r3WheelJoint_EnableSteering( jointId, true );
	ENSURE( r3WheelJoint_IsSteeringEnabled( jointId ) == true );

	r3WheelJoint_SetSteeringHertz( jointId, 7.0f );
	ENSURE( r3WheelJoint_GetSteeringHertz( jointId ) == 7.0f );

	r3WheelJoint_SetSteeringDampingRatio( jointId, 0.8f );
	ENSURE( r3WheelJoint_GetSteeringDampingRatio( jointId ) == 0.8f );

	r3WheelJoint_SetMaxSteeringTorque( jointId, 45.0f );
	ENSURE( r3WheelJoint_GetMaxSteeringTorque( jointId ) == 45.0f );

	r3WheelJoint_EnableSteeringLimit( jointId, true );
	ENSURE( r3WheelJoint_IsSteeringLimitEnabled( jointId ) == true );

	r3WheelJoint_SetSteeringLimits( jointId, -0.6f, 0.6f );
	ENSURE( r3WheelJoint_GetLowerSteeringLimit( jointId ) == -0.6f );
	ENSURE( r3WheelJoint_GetUpperSteeringLimit( jointId ) == 0.6f );

	r3WheelJoint_SetTargetSteeringAngle( jointId, 0.25f );
	ENSURE( r3WheelJoint_GetTargetSteeringAngle( jointId ) == 0.25f );

	float steeringAngle = r3WheelJoint_GetSteeringAngle( jointId );
	float steeringTorque = r3WheelJoint_GetSteeringTorque( jointId );
	MAYBE_UNUSED( steeringAngle );
	MAYBE_UNUSED( steeringTorque );

	return FinishJoint( jointId, f.worldId );
}

// Issue #117: a joint created with collideConnected false must clear contacts
// that already exist between the two bodies.
static int TestCreateJointClearsContacts( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;

	bodyDef.position = (r3Pos){ 0.0f, 0.0f, 0.0f };
	r3BodyId bodyIdA = r3CreateBody( worldId, &bodyDef );

	// Overlapping so a touching contact forms
	bodyDef.position = (r3Pos){ 0.5f, 0.0f, 0.0f };
	r3BodyId bodyIdB = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CreateHullShape( bodyIdA, &shapeDef, &box.base );
	r3CreateHullShape( bodyIdB, &shapeDef, &box.base );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( r3Body_GetContactCapacity( bodyIdA ) > 0 );

	r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = bodyIdA;
	jointDef.base.bodyIdB = bodyIdB;
	jointDef.base.collideConnected = false;
	r3CreateRevoluteJoint( worldId, &jointDef );

	ENSURE( r3Body_GetContactCapacity( bodyIdA ) == 0 );
	ENSURE( r3Body_GetContactCapacity( bodyIdB ) == 0 );

	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( r3Body_GetContactCapacity( bodyIdA ) == 0 );

	r3DestroyWorld( worldId );
	return 0;
}

// Issue #164: a joint with no dynamic body lives in the static set even when one body is an awake
// kinematic. Disabling and enabling that body has to respect this, whether the joint was created
// that way or got there through body type changes.
static int TestNonDynamicJointDisable( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId bodyIdA = r3CreateBody( worldId, &bodyDef );
	bodyDef.position = (r3Pos){ 2.0f, 0.0f, 0.0f };
	r3BodyId bodyIdB = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3BoxHull box = r3MakeCubeHull( 0.5f );
	r3CreateHullShape( bodyIdA, &shapeDef, &box.base );
	r3CreateHullShape( bodyIdB, &shapeDef, &box.base );

	r3WeldJointDef jointDef = r3DefaultWeldJointDef();
	jointDef.base.bodyIdA = bodyIdA;
	jointDef.base.bodyIdB = bodyIdB;
	r3JointId weldId = r3CreateWeldJoint( worldId, &jointDef );

	r3Body_SetType( bodyIdA, r3_staticBody );
	r3Body_SetType( bodyIdB, r3_kinematicBody );
	r3World_Step( worldId, 1.0f / 60.0f, 4 );

	r3Body_Disable( bodyIdB );
	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	r3Body_Enable( bodyIdB );
	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( r3Joint_IsValid( weldId ) );

	r3Body_SetType( bodyIdB, r3_dynamicBody );
	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( r3Joint_IsAwake( weldId ) );

	// Created directly between a static and a kinematic body
	bodyDef.type = r3_kinematicBody;
	bodyDef.position = (r3Pos){ 4.0f, 0.0f, 0.0f };
	r3BodyId bodyIdC = r3CreateBody( worldId, &bodyDef );
	r3CreateHullShape( bodyIdC, &shapeDef, &box.base );

	r3RevoluteJointDef revoluteDef = r3DefaultRevoluteJointDef();
	revoluteDef.base.bodyIdA = bodyIdA;
	revoluteDef.base.bodyIdB = bodyIdC;
	r3JointId revoluteId = r3CreateRevoluteJoint( worldId, &revoluteDef );

	r3Body_Disable( bodyIdC );
	r3Body_Enable( bodyIdC );
	r3World_Step( worldId, 1.0f / 60.0f, 4 );
	ENSURE( r3Joint_IsAwake( revoluteId ) == false );

	r3DestroyWorld( worldId );
	return 0;
}

static r3BodyId CreateRelativisticJointBody( r3WorldId worldId, float position, float speed )
{
	r3BodyDef def = r3DefaultBodyDef();
	def.type = r3_dynamicBody;
	def.position.x = position;
	def.linearVelocity.x = speed;
	r3BodyId bodyId = r3CreateBody( worldId, &def );
	r3MassData mass = { .mass = 1.0f, .inertia = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
	r3Body_SetMassData( bodyId, mass );
	return bodyId;
}

static int TestRelativisticAcceleratingDistance( void )
{
	for ( int warm = 0; warm < 2; ++warm )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.relativityMode = r3_relativitySpecial;
		def.speedOfLight = 10.0;
		def.gravity = r3Vec3_zero;
		def.enableSleep = false;
		def.workerCount = warm == 0 ? 1 : 4;
		r3WorldId world = r3CreateWorld( &def );
		r3World_EnableWarmStarting( world, warm != 0 );

		r3BodyId a = CreateRelativisticJointBody( world, 0.0f, 6.0f );
		r3BodyId b = CreateRelativisticJointBody( world, 2.0f, 6.0f );
		r3DistanceJointDef jointDef = r3DefaultDistanceJointDef();
		jointDef.base.bodyIdA = a;
		jointDef.base.bodyIdB = b;
		jointDef.base.localFrameB.p.x = 1.0f;
		jointDef.length = 2.8f;
		r3JointId joint = r3CreateDistanceJoint( world, &jointDef );
		ENSURE_SMALL( r3DistanceJoint_GetCurrentLength( joint ) - 2.8, 1e-6 );

		float dt = 1.0f / 128.0f;
		for ( int i = 0; i < 64; ++i )
		{
			r3Body_ApplyForceToCenter( b, (r3Vec3){ 4.0f, 0.0f, 0.0f }, true );
			r3World_Step( world, dt, 4 );
			double momentum = r3Body_GetMomentum( a ).x + r3Body_GetMomentum( b ).x;
			ENSURE_SMALL( momentum - ( 15.0 + 4.0 * dt * ( i + 1 ) ), 3e-6 );
			ENSURE_SMALL( r3DistanceJoint_GetCurrentLength( joint ) - 2.8, 0.002 );
		}
		ENSURE( r3Body_GetPosition( b ).x - r3Body_GetPosition( a ).x > 2.02 );
		r3DestroyWorld( world );
	}
	return 0;
}

static int TestRelativisticDistanceMotorAndLimits( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.maxGamma = 1.25;
	def.gravity = r3Vec3_zero;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );

	r3BodyDef groundDef = r3DefaultBodyDef();
	r3BodyId a = r3CreateBody( world, &groundDef );
	r3BodyId b = CreateRelativisticJointBody( world, 1.0f, 0.0f );
	r3DistanceJointDef jointDef = r3DefaultDistanceJointDef();
	jointDef.base.bodyIdA = a;
	jointDef.base.bodyIdB = b;
	jointDef.length = 1.0f;
	jointDef.enableSpring = true;
	jointDef.enableMotor = true;
	jointDef.motorSpeed = 20.0f;
	jointDef.maxMotorForce = 400.0f;
	r3JointId joint = r3CreateDistanceJoint( world, &jointDef );

	r3World_Step( world, 0.0625f, 1 );
	ENSURE_SMALL( r3Body_GetSpeed( b ) - 6.0, 1e-9 );
	ENSURE( r3DistanceJoint_GetMotorForce( joint ) <= jointDef.maxMotorForce );
	r3DistanceJoint_SetLengthRange( joint, 0.75f, 1.5f );
	r3DistanceJoint_EnableLimit( joint, true );
	for ( int i = 0; i < 4; ++i )
	{
		r3World_Step( world, 0.0625f, 4 );
		ENSURE( r3DistanceJoint_GetCurrentLength( joint ) <= 1.5001f );
		ENSURE( r3Body_GetGamma( b ) <= def.maxGamma + 1e-12 );
	}

	r3DistanceJoint_SetMotorSpeed( joint, -20.0f );
	for ( int i = 0; i < 8; ++i )
	{
		r3World_Step( world, 0.0625f, 4 );
		ENSURE( r3DistanceJoint_GetCurrentLength( joint ) >= 0.7499f );
	}
	ENSURE_SMALL( r3DistanceJoint_GetCurrentLength( joint ) - 0.75, 0.001 );

	r3DistanceJoint_EnableMotor( joint, false );
	r3DistanceJoint_SetSpringHertz( joint, 2.0f );
	r3DistanceJoint_SetSpringDampingRatio( joint, 1.0f );
	for ( int i = 0; i < 32; ++i )
	{
		r3World_Step( world, 0.0625f, 4 );
	}
	ENSURE_SMALL( r3DistanceJoint_GetCurrentLength( joint ) - 1.0, 0.002 );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticAcceleratingWeld( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.gravity = r3Vec3_zero;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );

	r3BodyId a = CreateRelativisticJointBody( world, 0.0f, 6.0f );
	r3BodyId b = CreateRelativisticJointBody( world, 1.6f, 6.0f );
	r3WeldJointDef weld = r3DefaultWeldJointDef();
	weld.base.bodyIdA = a;
	weld.base.bodyIdB = b;
	weld.base.localFrameA.p.x = 1.0f;
	weld.base.localFrameB.p.x = -1.0f;
	r3JointId joint = r3CreateWeldJoint( world, &weld );

	float dt = 1.0f / 128.0f;
	for ( int i = 0; i < 64; ++i )
	{
		r3Body_ApplyForceToCenter( b, (r3Vec3){ 4.0f, 2.0f, 0.0f }, true );
		r3World_Step( world, dt, 4 );
		r3Pos pA =
			r3TransformAffinePoint( r3Body_GetAffineTransform( a ), weld.base.localFrameA.p );
		r3Pos pB =
			r3TransformAffinePoint( r3Body_GetAffineTransform( b ), weld.base.localFrameB.p );
		ENSURE( r3Length( r3SubPos( pB, pA ) ) < 0.004f );
		r3Quat qA = r3Body_GetRotation( a );
		r3Quat qB = r3Body_GetRotation( b );
		ENSURE( r3Length( r3MulQuat( r3Conjugate( qA ), qB ).v ) < 0.002f );
		r3Vec3 momentum = r3Add( r3Body_GetMomentum( a ), r3Body_GetMomentum( b ) );
		ENSURE_SMALL( momentum.x - ( 15.0 + 4.0 * dt * ( i + 1 ) ), 3e-6 );
		ENSURE_SMALL( momentum.y - 2.0 * dt * ( i + 1 ), 3e-6 );
	}
	ENSURE( r3Length( r3Joint_GetConstraintTorque( joint ) ) > 0.1f );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticMotorFrame( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.maxGamma = 1.25;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef groundDef = r3DefaultBodyDef();
	r3BodyId a = r3CreateBody( world, &groundDef );
	r3BodyId b = CreateRelativisticJointBody( world, 0.0f, 0.0f );

	r3MotorJointDef motor = r3DefaultMotorJointDef();
	motor.base.bodyIdA = a;
	motor.base.bodyIdB = b;
	motor.linearVelocity = (r3Vec3){ 3.6f, 4.8f, 0.0f };
	motor.maxVelocityForce = 80.0f;
	motor.angularVelocity.z = 1.0f;
	motor.maxVelocityTorque = 30.0f;
	r3JointId joint = r3CreateMotorJoint( world, &motor );
	float dt = 1.0f / 64.0f;
	for ( int i = 0; i < 32; ++i )
	{
		r3World_Step( world, dt, 4 );
		ENSURE( r3Body_GetGamma( b ) <= def.maxGamma + 1e-12 );
		ENSURE( r3Length( r3Joint_GetConstraintForce( joint ) ) <= motor.maxVelocityForce + 1e-4f );
		ENSURE( r3Length( r3Joint_GetConstraintTorque( joint ) ) <=
				motor.maxVelocityTorque + 1e-4f );
	}
	ENSURE( r3Length( r3Sub( r3Body_GetLinearVelocity( b ), motor.linearVelocity ) ) < 1e-4f );
	ENSURE_SMALL( r3Body_GetAngularVelocity( b ).z / r3Body_GetGamma( b ) - 1.0, 1e-5 );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticRevoluteLimits( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef baseDef = r3DefaultBodyDef();
	baseDef.type = r3_kinematicBody;
	baseDef.linearVelocity.x = 6.0f;
	r3BodyId a = r3CreateBody( world, &baseDef );
	r3BodyId b = CreateRelativisticJointBody( world, 0.0f, 6.0f );

	r3RevoluteJointDef hinge = r3DefaultRevoluteJointDef();
	hinge.base.bodyIdA = a;
	hinge.base.bodyIdB = b;
	hinge.enableMotor = true;
	hinge.maxMotorTorque = 80.0f;
	hinge.motorSpeed = 2.0f;
	hinge.enableLimit = true;
	hinge.lowerAngle = -0.15f;
	hinge.upperAngle = 0.2f;
	r3JointId joint = r3CreateRevoluteJoint( world, &hinge );

	float dt = 1.0f / 128.0f;
	for ( int i = 0; i < 32; ++i )
	{
		r3World_Step( world, dt, 4 );
		ENSURE( r3RevoluteJoint_GetAngle( joint ) <= hinge.upperAngle + 0.001f );
	}
	ENSURE_SMALL( r3RevoluteJoint_GetAngle( joint ) - hinge.upperAngle, 0.001 );
	r3RevoluteJoint_SetMotorSpeed( joint, -2.0f );
	for ( int i = 0; i < 48; ++i )
	{
		r3World_Step( world, dt, 4 );
		ENSURE( r3RevoluteJoint_GetAngle( joint ) >= hinge.lowerAngle - 0.001f );
	}
	ENSURE_SMALL( r3RevoluteJoint_GetAngle( joint ) - hinge.lowerAngle, 0.001 );
	ENSURE( r3Length( r3SubPos( r3Body_GetPosition( b ), r3Body_GetPosition( a ) ) ) < 1e-4f );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticSphericalLimits( void )
{
	for ( int twist = 0; twist < 2; ++twist )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.relativityMode = r3_relativitySpecial;
		def.speedOfLight = 10.0;
		def.gravity = r3Vec3_zero;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef baseDef = r3DefaultBodyDef();
		baseDef.type = r3_kinematicBody;
		baseDef.linearVelocity.x = 6.0f;
		r3BodyId a = r3CreateBody( world, &baseDef );
		r3BodyId b = CreateRelativisticJointBody( world, 0.0f, 6.0f );

		r3SphericalJointDef ball = r3DefaultSphericalJointDef();
		ball.base.bodyIdA = a;
		ball.base.bodyIdB = b;
		ball.enableMotor = true;
		ball.maxMotorTorque = 80.0f;
		ball.motorVelocity = twist ? (r3Vec3){ 0.0f, 0.0f, 3.0f } : (r3Vec3){ 3.0f, 0.0f, 0.0f };
		ball.enableConeLimit = !twist;
		ball.coneAngle = 0.2f;
		ball.enableTwistLimit = twist;
		ball.lowerTwistAngle = -0.15f;
		ball.upperTwistAngle = 0.2f;
		r3JointId joint = r3CreateSphericalJoint( world, &ball );

		float dt = 1.0f / 128.0f;
		for ( int j = 0; j < 32; ++j )
		{
			r3World_Step( world, dt, 4 );
			float angle = twist ? r3SphericalJoint_GetTwistAngle( joint )
								: r3SphericalJoint_GetConeAngle( joint );
			ENSURE( angle <= 0.201f );
			ENSURE( r3Length( r3SphericalJoint_GetMotorTorque( joint ) ) <=
					ball.maxMotorTorque + 1e-4f );
		}
		float angle = twist ? r3SphericalJoint_GetTwistAngle( joint )
							: r3SphericalJoint_GetConeAngle( joint );
		ENSURE_SMALL( angle - 0.2, 0.001 );

		r3SphericalJoint_EnableMotor( joint, false );
		r3SphericalJoint_EnableSpring( joint, true );
		r3SphericalJoint_SetSpringHertz( joint, 4.0f );
		r3SphericalJoint_SetSpringDampingRatio( joint, 1.0f );
		for ( int j = 0; j < 128; ++j )
		{
			r3World_Step( world, dt, 4 );
		}
		angle = twist ? r3SphericalJoint_GetTwistAngle( joint )
					  : r3SphericalJoint_GetConeAngle( joint );
		ENSURE_SMALL( angle, 0.001 );
		ENSURE( r3Length( r3SubPos( r3Body_GetPosition( b ), r3Body_GetPosition( a ) ) ) < 1e-4f );
		r3DestroyWorld( world );
	}
	return 0;
}

static int TestRelativisticParallelTorque( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef groundDef = r3DefaultBodyDef();
	r3BodyId a = r3CreateBody( world, &groundDef );
	r3BodyId b = CreateRelativisticJointBody( world, 0.0f, 8.0f );
	r3Body_SetTransform( b, (r3Pos){ 0 }, r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.4f ) );

	r3ParallelJointDef parallel = r3DefaultParallelJointDef();
	parallel.base.bodyIdA = a;
	parallel.base.bodyIdB = b;
	parallel.hertz = 3.0f;
	parallel.dampingRatio = 1.0f;
	parallel.maxTorque = 10.0f;
	r3JointId joint = r3CreateParallelJoint( world, &parallel );
	r3Vec3 p = r3Body_GetMomentum( b );
	bool torqueLimited = false;
	for ( int i = 0; i < 256; ++i )
	{
		r3World_Step( world, 1.0f / 128.0f, 4 );
		float torque = r3Length( r3Joint_GetConstraintTorque( joint ) );
		ENSURE( torque <= parallel.maxTorque + 1e-4f );
		torqueLimited |= torque > 0.99f * parallel.maxTorque;
	}
	ENSURE( torqueLimited );
	r3Vec3 axis = r3RotateVector( r3Body_GetRotation( b ), r3Vec3_axisZ );
	ENSURE( r3Length( r3Sub( axis, r3Vec3_axisZ ) ) < 0.001f );
	ENSURE( r3LengthSquared( r3Sub( p, r3Body_GetMomentum( b ) ) ) == 0.0f );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticPrismaticRail( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.maxGamma = 1.25;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef groundDef = r3DefaultBodyDef();
	r3BodyId a = r3CreateBody( world, &groundDef );
	r3BodyId b = CreateRelativisticJointBody( world, 0.0f, 0.0f );
	r3PrismaticJointDef slider = r3DefaultPrismaticJointDef();
	slider.base.bodyIdA = a;
	slider.base.bodyIdB = b;
	const r3Quat turn = { { 0.0f, 0.0f, 0.7071067812f }, 0.7071067812f };
	slider.base.localFrameA.q = turn;
	slider.base.localFrameB.q = turn;
	slider.enableMotor = true;
	slider.motorSpeed = 20.0f;
	slider.maxMotorForce = 1000.0f;
	r3JointId joint = r3CreatePrismaticJoint( world, &slider );

	float dt = 1.0f / 32.0f;
	r3World_Step( world, dt, 1 );
	ENSURE_SMALL( r3PrismaticJoint_GetSpeed( joint ) - 6.0, 2e-5 );
	ENSURE( r3Body_GetGamma( b ) <= def.maxGamma + 1e-10 );
	r3PrismaticJoint_SetLimits( joint, -0.2f, 0.25f );
	r3PrismaticJoint_EnableLimit( joint, true );
	for ( int i = 0; i < 4; ++i )
	{
		r3World_Step( world, dt, 4 );
		ENSURE( r3PrismaticJoint_GetTranslation( joint ) <= 0.2501f );
		ENSURE( fabsf( r3PrismaticJoint_GetMotorForce( joint ) ) <= slider.maxMotorForce );
	}
	ENSURE_SMALL( r3PrismaticJoint_GetTranslation( joint ) - 0.25, 1e-4 );
	r3PrismaticJoint_SetMotorSpeed( joint, -20.0f );
	for ( int i = 0; i < 8; ++i )
	{
		r3World_Step( world, dt, 4 );
		ENSURE( r3PrismaticJoint_GetTranslation( joint ) >= -0.2001f );
	}
	ENSURE_SMALL( r3PrismaticJoint_GetTranslation( joint ) + 0.2, 1e-4 );
	r3PrismaticJoint_EnableMotor( joint, false );
	r3PrismaticJoint_EnableSpring( joint, true );
	r3PrismaticJoint_SetSpringHertz( joint, 3.0f );
	r3PrismaticJoint_SetSpringDampingRatio( joint, 1.0f );
	r3PrismaticJoint_SetTargetTranslation( joint, 0.1f );
	for ( int i = 0; i < 48; ++i )
	{
		r3World_Step( world, dt, 4 );
	}
	ENSURE_SMALL( r3PrismaticJoint_GetTranslation( joint ) - 0.1, 1e-3 );
	ENSURE_SMALL( r3Body_GetPosition( b ).x, 1e-4 );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticCharacterJoints( void )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = 10.0;
	def.gravity = r3Vec3_zero;
	def.enableSleep = false;
	r3WorldId world = r3CreateWorld( &def );

	r3BodyDef groundDef = r3DefaultBodyDef();
	r3BodyId ground = r3CreateBody( world, &groundDef );
	r3BodyId character = CreateRelativisticJointBody( world, 0.0f, 0.0f );
	r3Body_SetAngularVelocity( character, (r3Vec3){ 0.0f, 1.0f, 0.0f } );
	r3MoverJointDef mover = r3DefaultMoverJointDef();
	mover.base.bodyIdA = ground;
	mover.base.bodyIdB = character;
	mover.linearVelocity = (r3Vec3){ 3.0f, 8.0f, 4.0f };
	mover.maxForce = 30.0f;
	r3JointId joint = r3CreateMoverJoint( world, &mover );
	for ( int i = 0; i < 32; ++i )
	{
		r3World_Step( world, 1.0f / 64.0f, 4 );
		ENSURE( r3Length( r3Joint_GetConstraintForce( joint ) ) <= mover.maxForce + 1e-3f );
	}
	r3Vec3 velocity = r3Body_GetLinearVelocity( character );
	ENSURE( r3Length( r3Sub( velocity, (r3Vec3){ 3.0f, 0.0f, 4.0f } ) ) < 1e-4f );
	ENSURE_SMALL( r3Length( r3Body_GetAngularVelocity( character ) ) - 1.0, 1e-4 );

	r3DestroyJoint( joint, true );
	r3Body_SetTransform( character, (r3Pos){ 0.0, 0.6, 0.0 }, r3Quat_identity );
	r3Body_SetLinearVelocity( character, (r3Vec3){ 6.0f, 0.0f, 0.0f } );
	r3Body_SetAngularVelocity( character, r3Vec3_zero );
	r3Body_SetMotionLocks(
		character, (r3MotionLocks){ .angularX = true, .angularY = true, .angularZ = true } );
	r3Body_SetMassData( character, (r3MassData){ .mass = 1.0f } );
	r3PogoJointDef spring = r3DefaultPogoJointDef();
	spring.base.bodyIdA = ground;
	spring.base.bodyIdB = character;
	spring.normal = r3Vec3_axisY;
	spring.restLength = 1.0f;
	spring.hertz = 3.0f;
	spring.dampingRatio = 1.0f;
	spring.maxCompressionForce = 40.0f;
	spring.maxTensionForce = 20.0f;
	joint = r3CreatePogoJoint( world, &spring );
	double px = r3Body_GetMomentum( character ).x;
	bool loaded = false;
	for ( int i = 0; i < 320; ++i )
	{
		r3Body_ApplyForceToCenter( character, (r3Vec3){ 0.0f, -8.0f, 0.0f }, true );
		r3World_Step( world, 1.0f / 64.0f, 4 );
		float force = r3Joint_GetConstraintForce( joint ).y;
		ENSURE( force <= spring.maxCompressionForce + 1e-4f &&
				force >= -spring.maxTensionForce - 1e-4f );
		loaded |= force > 1.0f;
	}
	ENSURE( loaded );
	ENSURE_SMALL( r3PogoJoint_GetCurrentLength( joint ) - spring.restLength, 0.002 );
	ENSURE_SMALL( r3Body_GetMomentum( character ).x - px, 1e-6 );
	r3DestroyWorld( world );
	return 0;
}

static int TestRelativisticWheel( void )
{
	for ( int steering = 0; steering < 2; ++steering )
	{
		r3WorldDef def = r3DefaultWorldDef();
		def.relativityMode = r3_relativitySpecial;
		def.speedOfLight = 10.0;
		def.gravity = r3Vec3_zero;
		def.enableSleep = false;
		r3WorldId world = r3CreateWorld( &def );

		r3BodyDef chassisDef = r3DefaultBodyDef();
		chassisDef.type = r3_kinematicBody;
		chassisDef.linearVelocity.z = 6.0f;
		r3BodyId a = r3CreateBody( world, &chassisDef );
		r3BodyId b = CreateRelativisticJointBody( world, 0.07f, 0.0f );
		r3Body_SetLinearVelocity( b, chassisDef.linearVelocity );
		r3WheelJointDef wheel = r3DefaultWheelJointDef();
		wheel.base.bodyIdA = a;
		wheel.base.bodyIdB = b;
		wheel.enableSpinMotor = true;
		wheel.spinSpeed = 3.0f;
		wheel.maxSpinTorque = 50.0f;
		wheel.enableSuspensionSpring = true;
		wheel.suspensionHertz = 4.0f;
		wheel.suspensionDampingRatio = 1.0f;
		wheel.enableSuspensionLimit = true;
		wheel.lowerSuspensionLimit = -0.08f;
		wheel.upperSuspensionLimit = 0.08f;
		wheel.enableSteering = steering != 0;
		wheel.steeringHertz = 4.0f;
		wheel.steeringDampingRatio = 1.0f;
		wheel.maxSteeringTorque = 60.0f;
		wheel.targetSteeringAngle = 0.3f;
		wheel.enableSteeringLimit = true;
		wheel.lowerSteeringLimit = -0.18f;
		wheel.upperSteeringLimit = 0.18f;
		r3JointId joint = r3CreateWheelJoint( world, &wheel );
		for ( int i = 0; i < 96; ++i )
		{
			if ( i < 16 )
			{
				r3Body_ApplyForceToCenter( b, (r3Vec3){ 60.0f, 0.0f, 0.0f }, true );
			}
			r3World_Step( world, 1.0f / 128.0f, 4 );
			ENSURE( fabsf( r3WheelJoint_GetSteeringAngle( joint ) ) <=
					wheel.upperSteeringLimit + 0.002f );
			ENSURE( fabsf( r3WheelJoint_GetSpinTorque( joint ) ) <= wheel.maxSpinTorque + 1e-4f );
			ENSURE( fabs( r3Body_GetPosition( b ).x ) <= wheel.upperSuspensionLimit + 0.002 );
		}
		ENSURE_SMALL( r3WheelJoint_GetSpinSpeed( joint ) - wheel.spinSpeed, 0.005 );
		ENSURE_SMALL( r3WheelJoint_GetSteeringAngle( joint ) -
						  ( steering ? wheel.upperSteeringLimit : 0.0f ),
					  0.002 );
		ENSURE_SMALL( r3Body_GetPosition( b ).x, 0.002 );
		r3DestroyWorld( world );
	}
	return 0;
}

int JointTest( void )
{
	RUN_SUBTEST( TestParallelJoint );
	RUN_SUBTEST( TestDistanceJoint );
	RUN_SUBTEST( TestRelativisticAcceleratingDistance );
	RUN_SUBTEST( TestRelativisticDistanceMotorAndLimits );
	RUN_SUBTEST( TestRelativisticAcceleratingWeld );
	RUN_SUBTEST( TestRelativisticMotorFrame );
	RUN_SUBTEST( TestRelativisticRevoluteLimits );
	RUN_SUBTEST( TestRelativisticSphericalLimits );
	RUN_SUBTEST( TestRelativisticParallelTorque );
	RUN_SUBTEST( TestRelativisticPrismaticRail );
	RUN_SUBTEST( TestRelativisticCharacterJoints );
	RUN_SUBTEST( TestRelativisticWheel );
	RUN_SUBTEST( TestFilterJoint );
	RUN_SUBTEST( TestMotorJoint );
	RUN_SUBTEST( TestMoverJoint );
	RUN_SUBTEST( TestPogoJoint );
	RUN_SUBTEST( TestPrismaticJoint );
	RUN_SUBTEST( TestRevoluteJoint );
	RUN_SUBTEST( TestSphericalJoint );
	RUN_SUBTEST( TestWeldJoint );
	RUN_SUBTEST( TestWheelJoint );
	RUN_SUBTEST( TestCreateJointClearsContacts );
	RUN_SUBTEST( TestNonDynamicJointDisable );

	return 0;
}
