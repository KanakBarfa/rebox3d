// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"

static r3WorldDef FallbackWorld( r3RelativityMode mode, r3RelativityFallbackPolicy policy )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = mode;
	def.relativityFallbackPolicy = policy;
	def.speedOfLight = 100.0;
	def.gravityModel = r3_gravityModelOff;
	def.enableSleep = false;
	return def;
}

static int CheckFallbackCount( r3RelativityFallbackEntry entry, bool strict, int count )
{
	ENSURE( entry.classicalCount == ( strict ? 0 : count ) );
	ENSURE( entry.skippedCount == ( strict ? count : 0 ) );
	return 0;
}

static int PersistentContactFallbackTest( void )
{
	for ( int mode = 0; mode < 3; ++mode )
	{
		bool classical = mode == 0;
		bool strict = mode == 2;
		r3WorldDef def = r3DefaultWorldDef();
		if ( !strict )
		{
			def.relativityMode = classical ? r3_relativityOff : r3_relativitySpecial;
			def.relativityFallbackPolicy = r3_relativityFallbackCompatibility;
		}
		def.speedOfLight = 100.0;
		def.gravityModel = r3_gravityModelOff;
		def.enableSleep = false;
		def.enableContinuous = false;
		def.workerCount = strict ? 4 : 1;
		r3WorldId world = r3CreateWorld( &def );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.enableHitEvents = true;
		shapeDef.baseMaterial.rollingResistance = 0.4f;
		r3Sphere sphere = { .radius = 0.5f };
		r3BodyId bodies[2];
		for ( int i = 0; i < 2; ++i )
		{
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position.x = 4.0 * i;
			bodyDef.type = r3_dynamicBody;
			r3BodyId ground = r3CreateBody( world, &bodyDef );
			shapeDef.baseMaterial.tangentVelocity.x = 1.0f;
			shapeDef.density = 1000.0f;
			r3CreateSphereShape( ground, &shapeDef, &sphere );
			bodyDef.type = r3_dynamicBody;
			bodyDef.position.y = 1.0;
			bodyDef.linearVelocity.y = -4.0f;
			bodyDef.motionLocks.linearZ = true;
			bodies[i] = r3CreateBody( world, &bodyDef );
			shapeDef.baseMaterial.tangentVelocity.x = 0.0f;
			shapeDef.density = 1.0f;
			r3CreateSphereShape( bodies[i], &shapeDef, &sphere );
		}

		r3World_Step( world, 1.0f / 128.0f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( CheckFallbackCount( report.entries[i], strict, 0 ) == 0 );
		}
		for ( int i = 0; i < 2; ++i )
		{
			r3Vec3 v = r3Body_GetLinearVelocity( bodies[i] );
			ENSURE( v.y > -1.0f );
			ENSURE( fabsf( v.x ) > 0.05f );
			ENSURE( v.z == 0.0f );
		}
		r3ContactEvents hits = r3World_GetContactEvents( world );
		ENSURE( hits.hitCount == 2 );
		for ( int i = 0; i < hits.hitCount; ++i )
		{
			ENSURE( !hits.hitEvents[i].hasImpactTime );
		}

		// Massless dynamic bodies cannot use canonical momentum.
		r3BodyDef masslessDef = r3DefaultBodyDef();
		masslessDef.type = r3_dynamicBody;
		masslessDef.position = (r3Pos){ 16.0, 0.0, 0.0 };
		r3BodyId heavy = r3CreateBody( world, &masslessDef );
		shapeDef.baseMaterial.rollingResistance = 0.0f;
		shapeDef.density = 1.0f;
		r3ShapeId heavyShape = r3CreateSphereShape( heavy, &shapeDef, &sphere );
		masslessDef.position.y = 1.0;
		masslessDef.linearVelocity.y = -4.0f;
		r3BodyId massless = r3CreateBody( world, &masslessDef );
		shapeDef.density = 0.0f;
		r3ShapeId masslessShape = r3CreateSphereShape( massless, &shapeDef, &sphere );

		r3World_Step( world, 1.0f / 128.0f, 4 );
		report = r3World_GetRelativityFallbackReport( world );
		r3RelativityFallbackEntry massEntry = report.entries[r3_fallbackContactMasslessBody];
		ENSURE( CheckFallbackCount( massEntry, strict, classical ? 0 : 1 ) == 0 );
		if ( !classical )
		{
			ENSURE( R3_ID_EQUALS( massEntry.shapeIdA, heavyShape ) );
			ENSURE( R3_ID_EQUALS( massEntry.shapeIdB, masslessShape ) );
		}
		ENSURE( strict ? fabsf( r3Body_GetLinearVelocity( heavy ).y ) < 1e-5f
					   : r3Body_GetLinearVelocity( heavy ).y < -0.5f );

		r3World_Step( world, 0.0f, 1 );
		report = r3World_GetRelativityFallbackReport( world );
		for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
		{
			ENSURE( CheckFallbackCount( report.entries[i], strict, 0 ) == 0 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int JointFallbackTest( void )
{
	for ( int mode = 0; mode < 2; ++mode )
	{
		bool strict = mode != 0;
		r3WorldDef def =
			FallbackWorld( r3_relativitySpecial, strict ? r3_relativityFallbackStrict
														: r3_relativityFallbackCompatibility );
		r3WorldId world = r3CreateWorld( &def );
		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3BodyId fixed = r3CreateBody( world, &bodyDef );

		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = 1.0;
		bodyDef.linearVelocity.x = 5.0f;
		bodyDef.motionLocks.linearZ = true;
		r3BodyId moving = r3CreateBody( world, &bodyDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		r3Sphere sphere = { .radius = 0.25f };
		r3CreateSphereShape( moving, &shapeDef, &sphere );

		r3DistanceJointDef jointDef = r3DefaultDistanceJointDef();
		jointDef.base.bodyIdA = fixed;
		jointDef.base.bodyIdB = moving;
		jointDef.length = 1.0f;
		r3CreateDistanceJoint( world, &jointDef );

		bodyDef.position.x = 3.0;
		bodyDef.motionLocks.linearZ = false;
		r3BodyId massless = r3CreateBody( world, &bodyDef );
		jointDef.base.bodyIdB = massless;
		jointDef.length = 3.0f;
		r3JointId empty = r3CreateDistanceJoint( world, &jointDef );

		r3World_Step( world, 1.0f / 60.0f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		r3RelativityFallbackEntry lockEntry = report.entries[r3_fallbackJointLinearLock];
		r3RelativityFallbackEntry massEntry = report.entries[r3_fallbackJointMasslessBody];
		ENSURE( CheckFallbackCount( lockEntry, strict, 0 ) == 0 );
		ENSURE( CheckFallbackCount( massEntry, strict, 1 ) == 0 );
		ENSURE( R3_ID_EQUALS( massEntry.jointId, empty ) );
		float vx = r3Body_GetLinearVelocity( moving ).x;
		ENSURE( fabsf( vx ) < 1.0f );
		if ( strict )
		{
			r3Body_SetMotionLocks( moving, (r3MotionLocks){ 0 } );
			r3World_Step( world, 1.0f / 60.0f, 4 );
			report = r3World_GetRelativityFallbackReport( world );
			ENSURE( CheckFallbackCount( report.entries[r3_fallbackJointLinearLock], true, 0 ) ==
					0 );
			ENSURE( fabsf( r3Body_GetLinearVelocity( moving ).x ) < 1.0f );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

static int ChangingMeshContactSupportTest( void )
{
	r3WorldDef def = FallbackWorld( r3_relativitySpecial, r3_relativityFallbackStrict );
	def.enableContinuous = false;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId ground = r3CreateBody( world, &bodyDef );
	r3BodyId unrelated = r3CreateBody( world, &bodyDef );
	r3MeshData* mesh = r3CreateBoxMesh( (r3Vec3){ 0, -0.5f, 0 }, (r3Vec3){ 4, 0.5f, 4 }, false );
	ENSURE( mesh != NULL );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateMeshShape( ground, &shapeDef, mesh, r3Vec3_one );
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.y = 0.5;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	shapeDef.density = 1.0f;
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( body, &shapeDef, &sphere );

	for ( int pass = 0; pass < 4; ++pass )
	{
		r3JointId jointId = r3_nullJointId;
		if ( pass == 1 )
		{
			r3DistanceJointDef joint = r3DefaultDistanceJointDef();
			joint.base.bodyIdA = ground;
			joint.base.bodyIdB = body;
			joint.base.localFrameA.p = (r3Vec3){ 2, 0.5f, 0 };
			joint.length = 2.0f;
			joint.base.collideConnected = true;
			jointId = r3CreateDistanceJoint( world, &joint );
		}
		else if ( pass == 2 )
		{
			r3FilterJointDef joint = r3DefaultFilterJointDef();
			joint.base.bodyIdA = unrelated;
			joint.base.bodyIdB = body;
			jointId = r3CreateFilterJoint( world, &joint );
		}
		r3Body_SetTransform( body, (r3Pos){ 0, 0.5, 0 }, r3Quat_identity );
		r3Body_SetLinearVelocity( body, (r3Vec3){ 0, -4, 0 } );
		r3World_Step( world, 1.0f / 256.0f, 1 );

		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		r3RelativityFallbackEntry entry = report.entries[r3_fallbackContactJointedBody];
		ENSURE( CheckFallbackCount( entry, true, 0 ) == 0 );
		ENSURE( r3Body_GetLinearVelocity( body ).y > -0.5f );
		if ( pass == 1 || pass == 2 )
		{
			r3DestroyJoint( jointId, true );
		}
	}

	r3DestroyWorld( world );
	r3DestroyMesh( mesh );
	return 0;
}

static int OverflowFallbackTest( void )
{
	r3WorldDef def = FallbackWorld( r3_relativitySpecial, r3_relativityFallbackStrict );
	def.enableContinuous = false;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId ground = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.rollingResistance = 0.4f;
	r3Sphere sphere = { .radius = 0.5f };
	int shapeCount = R3_GRAPH_COLOR_COUNT + 2;
	for ( int i = 0; i < shapeCount; ++i )
	{
		r3CreateSphereShape( ground, &shapeDef, &sphere );
	}
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.y = 1.0;
	bodyDef.linearVelocity.y = -4.0f;
	r3BodyId body = r3CreateBody( world, &bodyDef );
	r3CreateSphereShape( body, &shapeDef, &sphere );

	r3World_Step( world, 1.0f / 128.0f, 1 );
	ENSURE( r3World_GetCounters( world ).colorCounts[R3_GRAPH_COLOR_COUNT - 1] > 0 );
	r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
	ENSURE( CheckFallbackCount( report.entries[r3_fallbackContactRollingResistance], true, 0 ) ==
			0 );
	ENSURE( r3Body_GetLinearVelocity( body ).y > -1.0f );

	// Massless dynamic contact in the overflow graph color still reports the massless boundary.
	bodyDef.position = (r3Pos){ 8.0, 0.0, 0.0 };
	bodyDef.linearVelocity = r3Vec3_zero;
	r3BodyId masslessGround = r3CreateBody( world, &bodyDef );
	shapeDef.density = 0.0f;
	for ( int i = 0; i < shapeCount; ++i )
	{
		r3CreateSphereShape( masslessGround, &shapeDef, &sphere );
	}
	bodyDef.position.y = 1.0;
	bodyDef.linearVelocity.y = -4.0f;
	r3BodyId masslessBody = r3CreateBody( world, &bodyDef );
	r3CreateSphereShape( masslessBody, &shapeDef, &sphere );

	r3World_Step( world, 1.0f / 128.0f, 1 );
	report = r3World_GetRelativityFallbackReport( world );
	ENSURE( CheckFallbackCount( report.entries[r3_fallbackContactMasslessBody], true,
								shapeCount ) == 0 );
	ENSURE_SMALL( r3Body_GetLinearVelocity( masslessBody ).y + 4.0f, 1e-5 );
	r3DestroyWorld( world );
	return 0;
}

static int ContinuousFallbackTest( void )
{
	enum
	{
		pairCount = 16
	};
	for ( int mode = 0; mode < 2; ++mode )
	{
		bool strict = mode != 0;
		r3WorldDef def =
			FallbackWorld( r3_relativitySpecial, strict ? r3_relativityFallbackStrict
														: r3_relativityFallbackCompatibility );
		def.workerCount = 4;
		r3WorldId world = r3CreateWorld( &def );
		r3BodyId movers[pairCount];
		r3BodyId blocked[pairCount];
		r3ShapeId firstA = r3_nullShapeId, firstB = r3_nullShapeId;
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.baseMaterial.rollingResistance = 0.4f;
		shapeDef.baseMaterial.restitution = 1.0f;
		r3Sphere sphere = { .radius = 0.5f };
		for ( int i = 0; i < pairCount; ++i )
		{
			// Non-orthogonal linear locks (linearZ on X impact) reflect natively in SR.
			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.position.y = 4.0 * i;
			bodyDef.type = r3_kinematicBody;
			bodyDef.linearVelocity.x = 0.5f;
			r3BodyId target = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( target, &shapeDef, &sphere );
			bodyDef.type = r3_dynamicBody;
			bodyDef.position.x = -4.0;
			bodyDef.linearVelocity.x = 40.0f;
			bodyDef.motionLocks.linearZ = true;
			bodyDef.isBullet = ( i & 1 ) == 0;
			movers[i] = r3CreateBody( world, &bodyDef );
			r3CreateSphereShape( movers[i], &shapeDef, &sphere );

			// A kinematic wall pushing strictly along a locked linear axis cannot deflect the body.
			r3BodyDef wallDef = r3DefaultBodyDef();
			wallDef.position = (r3Pos){ 20.0, 4.0 * i, 0.0 };
			wallDef.type = r3_kinematicBody;
			wallDef.linearVelocity.x = 40.0f;
			r3BodyId pusher = r3CreateBody( world, &wallDef );
			r3ShapeId a = r3CreateSphereShape( pusher, &shapeDef, &sphere );
			wallDef.type = r3_dynamicBody;
			wallDef.position.x = 24.0;
			wallDef.linearVelocity.x = 0.0f;
			wallDef.motionLocks.linearX = true;
			wallDef.isBullet = ( i & 1 ) == 0;
			blocked[i] = r3CreateBody( world, &wallDef );
			r3ShapeId b = r3CreateSphereShape( blocked[i], &shapeDef, &sphere );
			if ( i == 0 )
			{
				firstA = a;
				firstB = b;
			}
		}

		// This plane can push along y in principle, but its projected
		// required speed is greater than c with the x axis locked.
		r3BodyDef wallDef = r3DefaultBodyDef();
		wallDef.type = r3_kinematicBody;
		wallDef.position = (r3Pos){ 60.0, 100.0, 0.0 };
		wallDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.1f );
		wallDef.linearVelocity.x = 40.0f;
		r3BoxHull plane = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
		r3CreateHullShape( r3CreateBody( world, &wallDef ), &shapeDef, &plane.base );
		r3BodyDef lockDef = r3DefaultBodyDef();
		lockDef.type = r3_dynamicBody;
		lockDef.position = (r3Pos){ 64.0, 100.0, 0.0 };
		lockDef.motionLocks.linearX = true;
		r3BodyId oblique = r3CreateBody( world, &lockDef );
		r3CreateSphereShape( oblique, &shapeDef, &sphere );

		r3World_Step( world, 0.2f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		ENSURE( CheckFallbackCount( report.entries[r3_fallbackContinuousPoseClamp], false, 0 ) ==
				0 );
		r3RelativityFallbackEntry entry = report.entries[r3_fallbackContinuousConstrainedKinematic];
		ENSURE( CheckFallbackCount( entry, true, pairCount + 1 ) == 0 );
		ENSURE( R3_ID_EQUALS( entry.shapeIdA, firstA ) );
		ENSURE( R3_ID_EQUALS( entry.shapeIdB, firstB ) );
		ENSURE_SMALL( r3Body_GetPosition( oblique ).x - 64.0, 1e-6 );
		ENSURE_SMALL( r3Body_GetSpeed( oblique ), 1e-6 );
		for ( int i = 0; i < pairCount; ++i )
		{
			ENSURE( r3Body_GetPosition( movers[i] ).x < -3.0 );
			ENSURE( r3Body_GetLinearVelocity( movers[i] ).x < -30.0f );
			ENSURE_SMALL( r3Body_GetPosition( blocked[i] ).x - 24.0, 1e-6 );
		}
		r3DestroyWorld( world );
	}
	return 0;
}

int RelativisticFallbackTest( void )
{
	RUN_SUBTEST( PersistentContactFallbackTest );
	RUN_SUBTEST( JointFallbackTest );
	RUN_SUBTEST( ChangingMeshContactSupportTest );
	RUN_SUBTEST( OverflowFallbackTest );
	RUN_SUBTEST( ContinuousFallbackTest );
	return 0;
}
