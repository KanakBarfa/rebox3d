// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "physics_world.h"
#include "recording.h"
#include "test_macros.h"

#include "rebox3d/rebox3d.h"

#include <inttypes.h>
#include <string.h>

enum
{
	laneCount = 64,
	stepCount = 36,
};

typedef struct SrStepSignature
{
	uint64_t state;
	uint64_t contacts;
	uint64_t sensors;
	uint64_t movesAndJoints;
	uint64_t fallbacks;
	uint64_t queries;
	uint64_t energy;
} SrStepSignature;

static void Mix( uint64_t* hash, uint64_t value )
{
	*hash = ( *hash ^ value ) * R3_SNAP_FNV_PRIME;
}

static void MixDouble( uint64_t* hash, double value )
{
	uint64_t bits;
	memcpy( &bits, &value, sizeof( bits ) );
	Mix( hash, bits );
}

static void MixVec3( uint64_t* hash, r3Vec3 v )
{
	MixDouble( hash, v.x );
	MixDouble( hash, v.y );
	MixDouble( hash, v.z );
}

// Compare object identity within each world without hashing its slot or struct padding.
#define MIX_ID( hash, id )                                                                         \
	Mix( hash, ( (uint64_t)( id ).generation << 32 ) | (uint32_t)( id ).index1 )

static uint64_t ContactSignature( r3ContactEvents events )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	Mix( &hash, events.beginCount );
	for ( int i = 0; i < events.beginCount; ++i )
	{
		const r3ContactBeginTouchEvent* event = events.beginEvents + i;
		MIX_ID( &hash, event->shapeIdA );
		MIX_ID( &hash, event->shapeIdB );
		MIX_ID( &hash, event->contactId );
	}
	Mix( &hash, events.endCount );
	for ( int i = 0; i < events.endCount; ++i )
	{
		const r3ContactEndTouchEvent* event = events.endEvents + i;
		MIX_ID( &hash, event->shapeIdA );
		MIX_ID( &hash, event->shapeIdB );
		MIX_ID( &hash, event->contactId );
	}
	Mix( &hash, events.hitCount );
	for ( int i = 0; i < events.hitCount; ++i )
	{
		const r3ContactHitEvent* event = events.hitEvents + i;
		MIX_ID( &hash, event->shapeIdA );
		MIX_ID( &hash, event->shapeIdB );
		MIX_ID( &hash, event->contactId );
		hash = r3FnvMixPosition( hash, event->point );
		MixVec3( &hash, event->normal );
		MixDouble( &hash, event->approachSpeed );
		Mix( &hash, event->userMaterialIdA );
		Mix( &hash, event->userMaterialIdB );
		Mix( &hash, event->hasImpactTime );
		if ( event->hasImpactTime )
		{
			MixDouble( &hash, event->impactTime );
		}
	}
	return hash;
}

static uint64_t SensorSignature( r3SensorEvents events )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	Mix( &hash, events.beginCount );
	for ( int i = 0; i < events.beginCount; ++i )
	{
		MIX_ID( &hash, events.beginEvents[i].sensorShapeId );
		MIX_ID( &hash, events.beginEvents[i].visitorShapeId );
	}
	Mix( &hash, events.endCount );
	for ( int i = 0; i < events.endCount; ++i )
	{
		MIX_ID( &hash, events.endEvents[i].sensorShapeId );
		MIX_ID( &hash, events.endEvents[i].visitorShapeId );
	}
	return hash;
}

static uint64_t MoveAndJointSignature( r3BodyEvents moves, r3JointEvents joints )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	Mix( &hash, moves.moveCount );
	for ( int i = 0; i < moves.moveCount; ++i )
	{
		const r3BodyMoveEvent* move = moves.moveEvents + i;
		MIX_ID( &hash, move->bodyId );
		hash = r3FnvMixPosition( hash, move->transform.p );
		MixVec3( &hash, move->transform.q.v );
		MixDouble( &hash, move->transform.q.s );
		Mix( &hash, move->fellAsleep );
	}
	Mix( &hash, joints.count );
	for ( int i = 0; i < joints.count; ++i )
	{
		MIX_ID( &hash, joints.jointEvents[i].jointId );
	}
	return hash;
}

static uint64_t FallbackSignature( const r3RelativityFallbackReport* report )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	for ( int i = 0; i < r3_relativityFallbackReasonCount; ++i )
	{
		const r3RelativityFallbackEntry* entry = report->entries + i;
		Mix( &hash, entry->classicalCount );
		Mix( &hash, entry->skippedCount );
		MIX_ID( &hash, entry->shapeIdA );
		MIX_ID( &hash, entry->shapeIdB );
		MIX_ID( &hash, entry->jointId );
	}
	return hash;
}

static void MixRay( uint64_t* hash, r3RayResult ray )
{
	Mix( hash, ray.hit );
	if ( ray.hit )
	{
		MIX_ID( hash, ray.shapeId );
		*hash = r3FnvMixPosition( *hash, ray.point );
		MixVec3( hash, ray.normal );
		MixDouble( hash, ray.fraction );
		Mix( hash, ray.userMaterialId );
		Mix( hash, ray.triangleIndex );
		Mix( hash, ray.childIndex );
	}
}

#undef MIX_ID

static void MixEnergyMomentum( uint64_t* hash, r3EnergyMomentumV1 value )
{
	MixDouble( hash, value.energy );
	for ( int i = 0; i < 3; ++i )
	{
		MixDouble( hash, value.momentum[i] );
	}
}

static uint64_t EnergySignature( r3EnergyAuditV1 audit )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	Mix( &hash, audit.valid );
	MixEnergyMomentum( &hash, audit.before );
	MixEnergyMomentum( &hash, audit.after );
	MixDouble( &hash, audit.externalWork );
	MixDouble( &hash, audit.dampingLoss );
	MixDouble( &hash, audit.speedCapLoss );
	MixDouble( &hash, audit.jointWork );
	MixDouble( &hash, audit.heatAdded );
	MixDouble( &hash, audit.energyChange );
	MixDouble( &hash, audit.unresolvedEnergy );
	return hash;
}

static int CompareStep( SrStepSignature* reference, SrStepSignature actual, int workers, int step )
{
	if ( workers == 1 )
	{
		*reference = actual;
		return 0;
	}

#define CHECK_SIGNATURE( field )                                                                   \
	do                                                                                             \
	{                                                                                              \
		if ( reference->field != actual.field )                                                    \
		{                                                                                          \
			printf( "  SR worker mismatch at step %d with %d workers for %s (%016" PRIx64          \
					" vs %016" PRIx64 ")\n",                                                       \
					step, workers, #field, reference->field, actual.field );                       \
			return 1;                                                                              \
		}                                                                                          \
	}                                                                                              \
	while ( false )
	CHECK_SIGNATURE( state );
	CHECK_SIGNATURE( contacts );
	CHECK_SIGNATURE( sensors );
	CHECK_SIGNATURE( movesAndJoints );
	CHECK_SIGNATURE( fallbacks );
	CHECK_SIGNATURE( queries );
	CHECK_SIGNATURE( energy );
#undef CHECK_SIGNATURE
	return 0;
}

typedef struct SrLane
{
	r3BodyId compound;
	r3BodyId projectile;
	r3BodyId sleeper;
	r3ShapeId terrain;
	r3ShapeId child;
} SrLane;

static SrLane CreateLane( r3WorldId world, const r3MeshData* mesh, int index )
{
	r3Pos origin = { 0.0, 0.0, 8.0 * index };
	r3ShapeDef shape = r3DefaultShapeDef();
	shape.density = 1.0f;
	shape.enableContactEvents = true;
	shape.enableHitEvents = true;
	shape.baseMaterial.userMaterialId = (uint64_t)index + 1;
	r3BodyDef body = r3DefaultBodyDef();
	body.position = origin;
	r3BodyId terrainBody = r3CreateBody( world, &body );
	r3ShapeId terrain = r3CreateMeshShape( terrainBody, &shape, mesh, r3Vec3_one );

	body.type = r3_dynamicBody;
	body.position.y = 0.61;
	body.linearVelocity = (r3Vec3){ 0.4f + 0.1f * ( index % 4 ), -3.0f, 0.0f };
	r3BodyId compound = r3CreateBody( world, &body );
	r3Sphere ball = { .center = { -0.38f, 0.0f, 0.0f }, .radius = 0.4f };
	r3ShapeId child = r3CreateSphereShape( compound, &shape, &ball );
	r3Capsule capsule = { { 0.38f, 0.0f, -0.15f }, { 0.38f, 0.0f, 0.15f }, 0.4f };
	r3CreateCapsuleShape( compound, &shape, &capsule );

	shape.baseMaterial.friction = index % 4 == 0 ? 0.5f : 0.0f;
	shape.baseMaterial.restitution = 0.75f;
	shape.enableSensorEvents = true;
	shape.filter.categoryBits = 2;
	body.gravityScale = 0.0f;
	body.position = origin;
	body.position.x = 20.0;
	body.linearVelocity = (r3Vec3){ 55.0f, 0.0f, 0.0f };
	ball = (r3Sphere){ .radius = 0.5f };
	r3BodyId projectile = r3CreateBody( world, &body );
	r3CreateSphereShape( projectile, &shape, &ball );
	body.position.x = 24.0;
	body.linearVelocity = r3Vec3_zero;
	body.isAwake = false;
	r3BodyId sleeper = r3CreateBody( world, &body );
	r3CreateSphereShape( sleeper, &shape, &ball );

	body.position.x = 42.0;
	r3BodyId quiet = r3CreateBody( world, &body );
	r3CreateSphereShape( quiet, &shape, &ball );
	r3Body_SetAwake( quiet, true );

	body.type = r3_staticBody;
	shape.baseMaterial.friction = 0.0f;
	body.isAwake = true;
	body.position.x = 30.0;
	r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );
	body.position.x = 22.0;
	shape.filter.categoryBits = 1;
	shape.isSensor = true;
	ball.radius = 0.15f;
	r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );

	body.position.x = -12.0;
	r3BodyId anchor = r3CreateBody( world, &body );
	body.type = r3_dynamicBody;
	body.position.x = -10.9;
	body.linearVelocity.x = 3.0f;
	r3BodyId pendulum = r3CreateBody( world, &body );
	shape.isSensor = false;
	ball.radius = 0.5f;
	r3CreateSphereShape( pendulum, &shape, &ball );
	r3DistanceJointDef joint = r3DefaultDistanceJointDef();
	joint.base.bodyIdA = anchor;
	joint.base.bodyIdB = pendulum;
	joint.base.forceThreshold = 0.01f;
	joint.length = 1.1f;
	r3CreateDistanceJoint( world, &joint );

	// Exercise coupled contact + distance joint, linear locks, and dynamic-dynamic
	// rolling/conveyor materials in the multi-worker determinism check.
	body = r3DefaultBodyDef();
	body.type = r3_dynamicBody;
	body.position = (r3Pos){ -3.5, 0.7, origin.z };
	body.linearVelocity = (r3Vec3){ 0.5f, -2.0f, 0.0f };
	body.motionLocks.linearZ = true;
	r3BodyId jointed = r3CreateBody( world, &body );
	shape.baseMaterial.rollingResistance = 0.2f;
	shape.baseMaterial.friction = 0.4f;
	r3CreateSphereShape( jointed, &shape, &ball );
	joint.base.bodyIdA = terrainBody;
	joint.base.bodyIdB = jointed;
	joint.base.localFrameA.p = (r3Vec3){ -1.5f, 0.7f, 0.0f };
	joint.base.localFrameB.p = r3Vec3_zero;
	joint.base.forceThreshold = FLT_MAX;
	joint.base.collideConnected = true;
	joint.length = 2.0f;
	r3CreateDistanceJoint( world, &joint );

	body = r3DefaultBodyDef();
	body.type = r3_dynamicBody;
	body.position = (r3Pos){ 10.0, 0.0, origin.z };
	body.linearVelocity = (r3Vec3){ 0.0f, 0.2f, 0.0f };
	body.gravityScale = 0.0f;
	r3BodyId lowerBall = r3CreateBody( world, &body );
	shape.baseMaterial.tangentVelocity = (r3Vec3){ 2.0f, 0.0f, 0.0f };
	r3CreateSphereShape( lowerBall, &shape, &ball );
	body.position.y = 0.99;
	body.linearVelocity = (r3Vec3){ 0.0f, -0.2f, 0.0f };
	body.angularVelocity = (r3Vec3){ 0.0f, 0.0f, 5.0f };
	r3BodyId upperBall = r3CreateBody( world, &body );
	shape.baseMaterial.tangentVelocity = r3Vec3_zero;
	r3CreateSphereShape( upperBall, &shape, &ball );
	shape.baseMaterial.rollingResistance = 0.0f;
	shape.baseMaterial.friction = 0.0f;

	// These isolated lanes exercise the moving-wall material response in the
	// same state, event, audit and fallback comparison as the other paths.
	shape.baseMaterial.friction = 0.35f;
	shape.baseMaterial.restitution = 1.0f;
	shape.baseMaterial.rollingResistance = 0.01f;
	shape.baseMaterial.tangentVelocity.y = 5.0f;
	shape.baseMaterial.userMaterialId = 1000;
	body = r3DefaultBodyDef();
	body.position = (r3Pos){ -40.0, 3.0, origin.z };
	body.type = r3_kinematicBody;
	body.linearVelocity.x = 15.0f;
	r3BoxHull wall = r3MakeBoxHull( 0.5f, 2.0f, 2.0f );
	r3CreateHullShape( r3CreateBody( world, &body ), &shape, &wall.base );
	body.type = r3_dynamicBody;
	body.position.x += 3.0;
	body.linearVelocity = r3Vec3_zero;
	body.gravityScale = 0.0f;
	body.isBullet = ( index & 1 ) == 0;
	shape.baseMaterial.tangentVelocity = r3Vec3_zero;
	shape.baseMaterial.userMaterialId = 1001;
	r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );

	return (SrLane){ compound, projectile, sleeper, terrain, child };
}

static int RunSupportedScene( SrStepSignature reference[stepCount], int workers, int* peakTasks )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.workerCount = workers;
	def.speedOfLight = 100.0;
	r3WorldId world = r3CreateWorld( &def );
	ENSURE( r3World_GetWorkerCount( world ) == workers );
	r3MeshData* mesh = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 2.0f, 0.25f, 2.0f }, true );
	ENSURE( mesh != NULL );

	SrLane lanes[laneCount];
	for ( int i = 0; i < laneCount; ++i )
	{
		lanes[i] = CreateLane( world, mesh, i );
		ENSURE( !r3Body_IsAwake( lanes[i].sleeper ) );
	}

	int sensorBegins = 0, sensorEnds = 0, contactBegins = 0, contactEnds = 0;
	int materialHits = 0, sweptHits = 0, persistentHits = 0, jointEvents = 0, sleepEvents = 0,
		terrainRays = 0, projectileRays = 0;
	int maxTasks = 0;
	bool woke = false;
	bool heated = false;
	for ( int s = 0; s < stepCount; ++s )
	{
		if ( s == 7 )
		{
			for ( int i = 0; i < laneCount; ++i )
			{
				r3SurfaceMaterial material = r3Shape_GetMeshSurfaceMaterial( lanes[i].terrain, 0 );
				material.friction = 0.35f;
				material.userMaterialId += 100;
				r3Shape_SetMeshMaterial( lanes[i].terrain, material, 0 );
				r3Sphere edited = { .center = { -0.38f, 0.0f, 0.0f }, .radius = 0.42f };
				r3Shape_SetSphere( lanes[i].child, &edited );
			}
		}
		if ( s == 12 )
		{
			for ( int i = 0; i < laneCount; ++i )
			{
				r3BodyId compound = lanes[i].compound;
				r3Body_SetTransform( compound, (r3Pos){ 0.0, 1.5, 8.0 * i }, r3Quat_identity );
			}
		}

		r3World_Step( world, 1.0f / 48.0f, 2 );
		r3SensorEvents sensors = r3World_GetSensorEvents( world );
		r3ContactEvents contacts = r3World_GetContactEvents( world );
		r3BodyEvents moves = r3World_GetBodyEvents( world );
		r3JointEvents joints = r3World_GetJointEvents( world );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		r3EnergyAuditV1 audit = r3World_GetEnergyAuditV1( world );
		ENSURE( audit.valid );
		for ( int reason = 0; reason < r3_relativityFallbackReasonCount; ++reason )
		{
			ENSURE( report.entries[reason].classicalCount == 0 &&
					report.entries[reason].skippedCount == 0 );
		}

		sensorBegins += sensors.beginCount;
		sensorEnds += sensors.endCount;
		contactBegins += contacts.beginCount;
		contactEnds += contacts.endCount;
		jointEvents += joints.count;
		heated = heated || audit.heatAdded > 0.0;
		woke = woke || r3Body_IsAwake( lanes[0].sleeper );
		for ( int i = 0; i < contacts.hitCount; ++i )
		{
			const r3ContactHitEvent* hit = contacts.hitEvents + i;
			sweptHits += hit->hasImpactTime;
			materialHits +=
				hit->hasImpactTime && hit->userMaterialIdA == 1000 && hit->userMaterialIdB == 1001;
			persistentHits += !contacts.hitEvents[i].hasImpactTime;
		}
		for ( int i = 0; i < moves.moveCount; ++i )
		{
			sleepEvents += moves.moveEvents[i].fellAsleep;
		}

		uint64_t queries = R3_SNAP_FNV_INIT;
		r3QueryFilter filter = r3DefaultQueryFilter();
		r3QueryFilter projectileFilter = filter;
		projectileFilter.maskBits = 2;
		for ( int i = 0; i < laneCount; ++i )
		{
			r3RayResult ray = r3World_CastRayClosest( world, (r3Pos){ 0.1, 4.0, 8.0 * i },
													  (r3Vec3){ 0, -6, 0 }, filter );
			MixRay( &queries, ray );
			terrainRays += ray.hit;
			r3Pos origin = r3Body_GetPosition( lanes[i].projectile );
			origin.x -= 1.5;
			ray = r3World_CastRayClosest( world, origin, (r3Vec3){ 2, 0, 0 }, projectileFilter );
			MixRay( &queries, ray );
			projectileRays += ray.hit;
		}

		maxTasks = r3MaxInt( maxTasks, r3World_GetCounters( world ).taskCount );
		SrStepSignature actual = {
			.state = r3HashWorldState( r3GetWorldFromId( world ) ),
			.contacts = ContactSignature( contacts ),
			.sensors = SensorSignature( sensors ),
			.movesAndJoints = MoveAndJointSignature( moves, joints ),
			.fallbacks = FallbackSignature( &report ),
			.queries = queries,
			.energy = EnergySignature( audit ),
		};
		ENSURE( CompareStep( reference + s, actual, workers, s + 1 ) == 0 );
	}

	ENSURE( sensorBegins > 0 && sensorEnds > 0 );
	ENSURE( contactBegins > 0 && contactEnds > 0 );
	ENSURE( materialHits == laneCount && sweptHits > materialHits && persistentHits > 0 );
	ENSURE( jointEvents > 0 && sleepEvents > 0 && terrainRays > 0 && projectileRays > 0 );
	ENSURE( woke && heated );
	*peakTasks = maxTasks;
	printf( "  SR scene, %d workers, max %d tasks, %d swept hits, %d persistent hits\n", workers,
			maxTasks, sweptHits, persistentHits );

	r3DestroyWorld( world );
	r3DestroyMesh( mesh );
	return 0;
}

static int RunFallbackScene( SrStepSignature reference[3], int workers,
							 r3RelativityFallbackPolicy policy )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = policy;
	def.workerCount = workers;
	def.speedOfLight = 100.0;
	def.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &def );
	r3ShapeId firstTarget = r3_nullShapeId, firstBullet = r3_nullShapeId;
	r3ShapeDef shape = r3DefaultShapeDef();
	shape.density = 1.0f;
	shape.enableContactEvents = true;
	shape.enableHitEvents = true;
	shape.baseMaterial.rollingResistance = 0.4f;
	r3Sphere ball = { .radius = 0.5f };
	for ( int i = 0; i < laneCount; ++i )
	{
		r3BodyDef body = r3DefaultBodyDef();
		body.position.z = 8.0 * i;
		body.type = r3_kinematicBody;
		body.linearVelocity.x = 40.0f;
		r3ShapeId target = r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );
		body.type = r3_dynamicBody;
		body.position.x = 4.0;
		body.linearVelocity.x = 0.0f;
		body.motionLocks.linearX = true;
		body.isBullet = ( i & 1 ) == 0;
		r3ShapeId bullet = r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );

		// Massless dynamic pair in contact triggers r3_fallbackContactMasslessBody,
		// and a fast massless bullet triggers r3_fallbackContinuousPoseClamp.
		body.motionLocks.linearX = false;
		body.type = r3_kinematicBody;
		body.position.x = -12.0;
		body.linearVelocity = r3Vec3_zero;
		body.isBullet = false;
		r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );
		shape.density = 0.0f;
		body.type = r3_dynamicBody;
		body.position.x = -12.8;
		body.linearVelocity.x = 0.5f;
		r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );

		body.position.x = -36.0;
		body.linearVelocity.x = 40.0f;
		body.isBullet = true;
		r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );
		shape.density = 1.0f;
		body.type = r3_staticBody;
		body.position.x = -32.0;
		body.linearVelocity = r3Vec3_zero;
		body.isBullet = false;
		r3CreateSphereShape( r3CreateBody( world, &body ), &shape, &ball );

		body.type = r3_staticBody;
		body.position.x = -24.0;
		body.linearVelocity = r3Vec3_zero;
		r3BodyId anchor = r3CreateBody( world, &body );
		body.type = r3_dynamicBody;
		body.position.x = -23.0;
		body.linearVelocity.x = 2.0f;
		body.motionLocks.linearZ = true;
		r3BodyId constrained = r3CreateBody( world, &body );
		r3DistanceJointDef joint = r3DefaultDistanceJointDef();
		joint.base.bodyIdA = anchor;
		joint.base.bodyIdB = constrained;
		joint.base.forceThreshold = 0.01f;
		r3CreateDistanceJoint( world, &joint );

		if ( i == 0 )
		{
			firstTarget = target;
			firstBullet = bullet;
		}
	}

	for ( int s = 0; s < 3; ++s )
	{
		r3World_Step( world, 0.2f, 4 );
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		if ( s == 0 )
		{
			bool strict = policy == r3_relativityFallbackStrict;
			r3RelativityFallbackReason reasons[] = {
				r3_fallbackContactMasslessBody,
				r3_fallbackJointMasslessBody,
				r3_fallbackContinuousPoseClamp,
			};
			for ( int i = 0; i < ARRAY_COUNT( reasons ); ++i )
			{
				const r3RelativityFallbackEntry* entry = report.entries + reasons[i];
				ENSURE( entry->classicalCount == ( strict ? 0 : laneCount ) );
				ENSURE( entry->skippedCount == ( strict ? laneCount : 0 ) );
			}
			r3RelativityFallbackEntry ccd =
				report.entries[r3_fallbackContinuousConstrainedKinematic];
			ENSURE( ccd.classicalCount == 0 && ccd.skippedCount == laneCount );
			ENSURE( R3_ID_EQUALS( ccd.shapeIdA, firstTarget ) &&
					R3_ID_EQUALS( ccd.shapeIdB, firstBullet ) );
		}
		SrStepSignature actual = {
			.state = r3HashWorldState( r3GetWorldFromId( world ) ),
			.contacts = ContactSignature( r3World_GetContactEvents( world ) ),
			.sensors = SensorSignature( r3World_GetSensorEvents( world ) ),
			.movesAndJoints = MoveAndJointSignature( r3World_GetBodyEvents( world ),
													 r3World_GetJointEvents( world ) ),
			.fallbacks = FallbackSignature( &report ),
			.energy = EnergySignature( r3World_GetEnergyAuditV1( world ) ),
		};
		ENSURE( CompareStep( reference + s, actual, workers, s + 1 ) == 0 );
	}
	r3DestroyWorld( world );
	return 0;
}

static int RunSeparateContactIslands( SrStepSignature reference[8], int workers )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.workerCount = workers;
	def.enableSleep = false;
	def.speedOfLight = 100.0;
	r3WorldId world = r3CreateWorld( &def );
	r3BodyDef body = r3DefaultBodyDef();
	body.position = (r3Pos){ 0.0, -0.5, 14.0 };
	r3ShapeDef shape = r3DefaultShapeDef();
	shape.enableContactEvents = true;
	shape.enableHitEvents = true;
	r3BoxHull floor = r3MakeBoxHull( 3.0f, 0.5f, 17.0f );
	r3CreateHullShape( r3CreateBody( world, &body ), &shape, &floor.base );
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	body.type = r3_dynamicBody;
	for ( int lane = 0; lane < 8; ++lane )
	{
		body.position = (r3Pos){ 0.0, 0.495, 4.0 * lane };
		body.linearVelocity.y = -0.25f * ( lane + 1 );
		r3CreateHullShape( r3CreateBody( world, &body ), &shape, &box.base );
		body.position.y = 1.485;
		r3CreateHullShape( r3CreateBody( world, &body ), &shape, &box.base );
	}

	for ( int i = 0; i < 8; ++i )
	{
		r3World_Step( world, 1.0f / 60.0f, 4 );
		r3ContactEvents contacts = r3World_GetContactEvents( world );
		if ( i == 0 )
		{
			ENSURE( contacts.beginCount == 16 );
		}
		r3RelativityFallbackReport report = r3World_GetRelativityFallbackReport( world );
		for ( int reason = 0; reason < r3_relativityFallbackReasonCount; ++reason )
		{
			ENSURE( report.entries[reason].classicalCount == 0 &&
					report.entries[reason].skippedCount == 0 );
		}
		SrStepSignature actual = {
			.state = r3HashWorldState( r3GetWorldFromId( world ) ),
			.contacts = ContactSignature( contacts ),
			.movesAndJoints = MoveAndJointSignature( r3World_GetBodyEvents( world ),
													 r3World_GetJointEvents( world ) ),
			.fallbacks = FallbackSignature( &report ),
			.energy = EnergySignature( r3World_GetEnergyAuditV1( world ) ),
		};
		ENSURE( CompareStep( reference + i, actual, workers, i + 1 ) == 0 );
	}
	r3DestroyWorld( world );
	return 0;
}

int RelativisticDeterminismTest( void )
{
	SrStepSignature supported[stepCount];
	SrStepSignature separate[8];
	SrStepSignature strict[3];
	SrStepSignature compatibility[3];
	const int workerCounts[] = { 1, 2, 4, 5 };
	int serialTasks = 0;
	for ( int i = 0; i < ARRAY_COUNT( workerCounts ); ++i )
	{
		int workers = workerCounts[i];
		int peakTasks = 0;
		ENSURE( RunSeparateContactIslands( separate, workers ) == 0 );
		ENSURE( RunSupportedScene( supported, workers, &peakTasks ) == 0 );
		if ( workers == 1 )
		{
			serialTasks = peakTasks;
		}
		else
		{
			ENSURE( peakTasks > serialTasks );
		}
		ENSURE( RunFallbackScene( strict, workers, r3_relativityFallbackStrict ) == 0 );
		ENSURE( RunFallbackScene( compatibility, workers, r3_relativityFallbackCompatibility ) ==
				0 );
	}
	return 0;
}
