// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "physics_world.h"

#include "arena_allocator.h"
#include "bitset.h"
#include "body.h"
#include "broad_phase.h"
#include "constraint_graph.h"
#include "contact.h"
#include "core.h"
#include "ctz.h"
#include "hull.h"
#include "island.h"
#include "joint.h"
#include "parallel_for.h"
#include "platform.h"
#include "recording.h"
#include "relativistic_geometry.h"
#include "relativistic_solver.h"
#include "scheduler.h"
#include "sensor.h"
#include "shape.h"
#include "simd.h"
#include "solver.h"
#include "solver_set.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/constants.h"

#include <float.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

_Static_assert( R3_MAX_WORLDS > 0, "must be 1 or more" );
_Static_assert( R3_MAX_WORLDS < UINT16_MAX, "R3_MAX_WORLDS limit exceeded" );
r3World r3_worlds[R3_MAX_WORLDS];
r3AtomicInt r3_worldCount;
int r3_maxWorldCount;

const r3HullData* r3AddHullToDatabase( r3World* world, const r3HullData* src )
{
	r3HullMap* database = world->hullDatabase;

	// Compare by content to de-duplicate. Not trusting the hash.
	r3HullMap_itr itr = r3HullMap_get( database, src );
	if ( r3HullMap_is_end( itr ) == false )
	{
		// Bump reference count.
		itr.data->val += 1;
		return itr.data->key;
	}

	r3HullData* clone = r3CloneHull( src );
	R3_ASSERT( clone != NULL );

	// Start with reference count of 1.
	r3HullMap_insert( database, clone, 1 );
	return clone;
}

const r3HullData* r3AddOwnedHullToDatabase( r3World* world, r3HullData* owned )
{
	r3HullMap* database = world->hullDatabase;

	r3HullMap_itr itr = r3HullMap_get( database, owned );
	if ( r3HullMap_is_end( itr ) == false )
	{
		itr.data->val += 1;
		r3DestroyHull( owned );
		return itr.data->key;
	}

	// Take ownership of input hull.
	r3HullMap_insert( database, owned, 1 );
	return owned;
}

void r3RemoveHullFromDatabase( r3World* world, const r3HullData* data )
{
	r3HullMap* database = world->hullDatabase;

	r3HullMap_itr itr = r3HullMap_get( database, data );
	R3_ASSERT( r3HullMap_is_end( itr ) == false );

	if ( --itr.data->val == 0 )
	{
		// Erase through the iterator we already have so the lookup runs once.
		r3HullData* owned = (r3HullData*)itr.data->key;
		r3HullMap_erase_itr( database, itr );
		r3DestroyHull( owned );
	}
}

r3World* r3GetUnlockedWorldFromId( r3WorldId id )
{
	R3_ASSERT( 1 <= id.index1 && id.index1 <= R3_MAX_WORLDS );
	r3World* world = r3_worlds + ( id.index1 - 1 );
	R3_ASSERT( id.index1 == world->worldId + 1 );
	R3_ASSERT( id.generation == world->generation );

	// A world accessed from an id should not be locked
	if ( world->locked )
	{
		R3_ASSERT( false );
		return NULL;
	}
	return world;
}

r3World* r3GetWorldFromId( r3WorldId id )
{
	R3_ASSERT( 1 <= id.index1 && id.index1 <= R3_MAX_WORLDS );
	r3World* world = r3_worlds + ( id.index1 - 1 );
	R3_ASSERT( id.index1 == world->worldId + 1 );
	R3_ASSERT( id.generation == world->generation );
	return world;
}

r3World* r3GetWorld( int index )
{
	R3_ASSERT( 0 <= index && index < R3_MAX_WORLDS );
	r3World* world = r3_worlds + index;
	R3_ASSERT( world->worldId == index );
	return world;
}

r3World* r3GetUnlockedWorld( int index )
{
	R3_ASSERT( 0 <= index && index < R3_MAX_WORLDS );
	r3World* world = r3_worlds + index;
	R3_ASSERT( world->worldId == index );
	if ( world->locked )
	{
		R3_ASSERT( false );
		return NULL;
	}

	return world;
}

static void* r3DefaultAddTaskFcn( r3TaskCallback* task, void* taskContext, void* userContext, const char* name )
{
	R3_UNUSED( userContext, name );
	task( taskContext );
	return NULL;
}

static void r3DefaultFinishTaskFcn( void* userTask, void* userContext )
{
	R3_UNUSED( userTask );
	R3_UNUSED( userContext );
}

static float r3DefaultFrictionCallback( float frictionA, uint64_t materialA, float frictionB, uint64_t materialB )
{
	R3_UNUSED( materialA, materialB );
	return sqrtf( frictionA * frictionB );
}

static float r3DefaultRestitutionCallback( float restitutionA, uint64_t materialA, float restitutionB, uint64_t materialB )
{
	R3_UNUSED( materialA, materialB );
	return r3MaxFloat( restitutionA, restitutionB );
}

static void r3CreateWorkerContexts( r3World* world )
{
	r3Array_Resize( world->taskContexts, world->workerCount );
	r3Array_MemZero( world->taskContexts );

	r3Array_Resize( world->sensorTaskContexts, world->workerCount );
	r3Array_MemZero( world->sensorTaskContexts );

	for ( int i = 0; i < world->workerCount; ++i )
	{
		world->taskContexts.data[i].arena = r3CreateArena( 128 * 1024 );
		r3Array_Reserve( world->taskContexts.data[i].sensorHits, 8 );
		r3Array_Reserve( world->taskContexts.data[i].pairKeys, 64 );
		world->taskContexts.data[i].contactStateBitSet = r3CreateBitSet( 1024 );
		world->taskContexts.data[i].hitEventBitSet = r3CreateBitSet( 1024 );
		world->taskContexts.data[i].hasHitEvents = false;
		world->taskContexts.data[i].jointStateBitSet = r3CreateBitSet( 1024 );
		world->taskContexts.data[i].awakeIslandBitSet = r3CreateBitSet( 256 );
		world->taskContexts.data[i].splitIslandId = R3_NULL_INDEX;

		world->sensorTaskContexts.data[i].eventBits = r3CreateBitSet( 128 );
	}
}

static void r3DestroyWorkerContexts( r3World* world )
{
	for ( int i = 0; i < world->workerCount; ++i )
	{
		r3DestroyArena( &world->taskContexts.data[i].arena );
		r3Array_Destroy( world->taskContexts.data[i].sensorHits );
		r3Array_Destroy( world->taskContexts.data[i].pairKeys );
		r3DestroyBitSet( &world->taskContexts.data[i].contactStateBitSet );
		r3DestroyBitSet( &world->taskContexts.data[i].hitEventBitSet );
		r3DestroyBitSet( &world->taskContexts.data[i].jointStateBitSet );
		r3DestroyBitSet( &world->taskContexts.data[i].awakeIslandBitSet );

		r3DestroyBitSet( &world->sensorTaskContexts.data[i].eventBits );
	}

	r3Array_Destroy( world->taskContexts );
	r3Array_Destroy( world->sensorTaskContexts );
}

static void r3UpdateAutomaticLinearSpeedLimit( r3World* world )
{
	if ( world->automaticLinearSpeedLimit == false )
	{
		return;
	}

	float classicalLimit = 400.0f * r3GetLengthUnitsPerMeter();
	world->maxLinearSpeed = classicalLimit;
	if ( world->relativityMode == r3_relativitySpecial && world->speedOfLight > classicalLimit )
	{
		// Round the float cap upward so maxGamma remains the limit in the default SR world.
		float speedLimit = (float)world->speedOfLight;
		world->maxLinearSpeed = (double)speedLimit < world->speedOfLight
									? nextafterf( speedLimit, INFINITY )
									: speedLimit;
	}
}

r3WorldId r3CreateWorld( const r3WorldDef* def )
{
	R3_CHECK_DEF( def );

	R3_ASSERT( R3_LINEAR_SLOP <= R3_MESH_REST_OFFSET );
	R3_ASSERT( R3_MESH_REST_OFFSET < R3_SPECULATIVE_DISTANCE );

	int worldId = R3_NULL_INDEX;
	for ( int i = 0; i < R3_MAX_WORLDS; ++i )
	{
		if ( r3_worlds[i].inUse == false )
		{
			worldId = i;
			break;
		}
	}

	if ( worldId == R3_NULL_INDEX )
	{
		r3Log( "R3_MAX_WORLDS of %d exceeded!!!", R3_MAX_WORLDS );
		R3_ASSERT( worldId != R3_NULL_INDEX );
		return (r3WorldId){ 0 };
	}

	// r3Log( "r3_lengthUnitsPerMeter = %g", r3_lengthUnitsPerMeter );

	int oldCount = r3AtomicFetchAddInt( &r3_worldCount, 1 );
	r3_maxWorldCount = r3MaxInt( r3_maxWorldCount, oldCount + 1 );

	// r3Log( "Created world %d", worldId );

	r3InitializeContactRegisters();

	r3World* world = r3_worlds + worldId;
	uint16_t revision = world->generation;

	memset( world, 0, sizeof( r3World ) );

	world->simdWidth = r3GetSIMDWidth();

	world->worldId = (uint16_t)worldId;
	world->generation = revision;
	world->inUse = true;

	world->stack = r3CreateStack( 2048 );

	r3Array_Reserve( world->manifoldAllocators, 16 );
	world->manifoldAllocatorMutex = r3CreateMutex();

	r3CreateBroadPhase( &world->broadPhase, &def->capacity );
	r3CreateGraph( &world->constraintGraph, 16 );

	// pools
	world->bodyIdPool = r3CreateIdPool();

	int bodyCapacity = r3MaxInt( 16, def->capacity.staticBodyCount + def->capacity.dynamicBodyCount );
	r3Array_Reserve( world->bodies, bodyCapacity );
	r3Array_Reserve( world->solverSets, 8 );

	// add empty static, active, and disabled body sets
	world->solverSetIdPool = r3CreateIdPool();
	r3SolverSet set = { 0 };

	// static set
	set.setIndex = r3AllocId( &world->solverSetIdPool );
	r3Array_Push( world->solverSets, set );
	r3Array_Reserve( world->solverSets.data[r3_staticSet].bodySims, r3MaxInt( 16, def->capacity.staticBodyCount ) );
	R3_ASSERT( world->solverSets.data[r3_staticSet].setIndex == r3_staticSet );

	// disabled set
	set.setIndex = r3AllocId( &world->solverSetIdPool );
	r3Array_Push( world->solverSets, set );
	R3_ASSERT( world->solverSets.data[r3_disabledSet].setIndex == r3_disabledSet );

	// awake set
	set.setIndex = r3AllocId( &world->solverSetIdPool );
	r3Array_Push( world->solverSets, set );
	r3Array_Reserve( world->solverSets.data[r3_awakeSet].bodySims, r3MaxInt( 16, def->capacity.dynamicBodyCount ) );
	r3Array_Reserve( world->solverSets.data[r3_awakeSet].bodyStates, r3MaxInt( 16, def->capacity.dynamicBodyCount ) );
	r3Array_Reserve( world->solverSets.data[r3_awakeSet].contactIndices, r3MaxInt( 16, def->capacity.contactCount ) );
	R3_ASSERT( world->solverSets.data[r3_awakeSet].setIndex == r3_awakeSet );

	world->shapeIdPool = r3CreateIdPool();

	int shapeCapacity = r3MaxInt( 16, def->capacity.staticShapeCount + def->capacity.dynamicShapeCount );
	r3Array_Reserve( world->shapes, shapeCapacity );
	r3Array_Reserve( world->fatAABBs, shapeCapacity );

	world->hullDatabase = r3Alloc( sizeof( r3HullMap ) );
	r3HullMap_init( world->hullDatabase );

	world->names = r3CreateNameCache();

	world->contactIdPool = r3CreateIdPool();
	r3Array_Reserve( world->contacts, r3MaxInt( 16, def->capacity.contactCount ) );

	world->jointIdPool = r3CreateIdPool();
	r3Array_Reserve( world->joints, 16 );

	world->islandIdPool = r3CreateIdPool();
	r3Array_Reserve( world->islands, r3MaxInt( 16, def->capacity.dynamicBodyCount ) );

	r3Array_Reserve( world->sensors, 4 );

	r3Array_Reserve( world->bodyMoveEvents, 4 );
	r3Array_Reserve( world->sensorBeginEvents, 4 );
	r3Array_Reserve( world->sensorEndEvents[0], 4 );
	r3Array_Reserve( world->sensorEndEvents[1], 4 );
	r3Array_Reserve( world->contactBeginEvents, 4 );
	r3Array_Reserve( world->contactEndEvents[0], 4 );
	r3Array_Reserve( world->contactEndEvents[1], 4 );
	r3Array_Reserve( world->contactHitEvents, 4 );
	r3Array_Reserve( world->jointEvents, 4 );
	world->endEventArrayIndex = 0;

	world->stepIndex = 0;
	world->splitIslandId = R3_NULL_INDEX;
	world->activeTaskCount = 0;
	world->taskCount = 0;
	world->gravity = def->gravity;
	world->relativityMode = def->relativityMode;
	world->relativityFallbackPolicy = def->relativityFallbackPolicy;
	R3_ASSERT( def->relativityFallbackPolicy == r3_relativityFallbackCompatibility ||
			   def->relativityFallbackPolicy == r3_relativityFallbackStrict );
	world->speedOfLight = def->speedOfLight;
	world->maxGamma = def->maxGamma;
	world->contractShapes = def->contractShapes;
	world->enableEnergyAccounting = def->enableEnergyAccounting;

	if ( def->gravityModel == r3_gravityModelDefault )
	{
		world->gravityModel = def->relativityMode == r3_relativityOff ? r3_gravityModelClassical
																	 : r3_gravityModelUniformForce;
	}
	else
	{
		world->gravityModel = def->gravityModel;
	}

	R3_ASSERT( def->relativityMode == r3_relativityOff || def->relativityMode == r3_relativitySpecial );
	R3_ASSERT( def->gravityModel != r3_gravityModelClassical || def->relativityMode == r3_relativityOff );
	R3_ASSERT( def->speedOfLight > 0.0 );
	R3_ASSERT( def->maxGamma >= 1.0 );

	world->hitEventThreshold = def->hitEventThreshold;
	world->restitutionThreshold = def->restitutionThreshold;
	world->restitutionIterations = r3ClampInt( def->restitutionIterations, 0, R3_MAX_RESTITUTION_ITERATIONS );
	world->enableRestitutionPropagation = def->enableRestitutionPropagation;
	world->maxLinearSpeed = def->maximumLinearSpeed;
	world->automaticLinearSpeedLimit =
		def->maximumLinearSpeed == 400.0f * r3GetLengthUnitsPerMeter();
	r3UpdateAutomaticLinearSpeedLimit( world );
	world->isotropicInertiaTolerance = r3ClampFloat( def->isotropicInertiaTolerance, 0.0f, 1.0f );
	world->contactSpeed = def->contactSpeed;
	world->contactHertz = def->contactHertz;
	world->contactDampingRatio = def->contactDampingRatio;
	world->contactRecycleDistance = R3_CONTACT_RECYCLE_DISTANCE;

	if ( def->frictionCallback == NULL )
	{
		world->frictionCallback = r3DefaultFrictionCallback;
	}
	else
	{
		world->frictionCallback = def->frictionCallback;
	}

	if ( def->restitutionCallback == NULL )
	{
		world->restitutionCallback = r3DefaultRestitutionCallback;
	}
	else
	{
		world->restitutionCallback = def->restitutionCallback;
	}

	world->enableSleep = def->enableSleep;
	world->locked = false;
	world->enableWarmStarting = true;
	world->enableContinuous = def->enableContinuous;
	world->enableSpeculative = true;
	world->userTreeTask = NULL;
	world->userData = def->userData;

	if ( def->workerCount > 0 && def->enqueueTask != NULL && def->finishTask != NULL )
	{
		// External task system
		world->workerCount = r3MinInt( def->workerCount, R3_MAX_WORKERS );
		world->enqueueTaskFcn = def->enqueueTask;
		world->finishTaskFcn = def->finishTask;
		world->userTaskContext = def->userTaskContext;
		world->scheduler = NULL;
	}
	else if ( def->workerCount > 1 )
	{
		// Built-in scheduler
		world->workerCount = r3MinInt( def->workerCount, R3_MAX_WORKERS );
		world->scheduler = r3CreateScheduler( world->workerCount );
		world->enqueueTaskFcn = r3SchedulerEnqueueTask;
		world->finishTaskFcn = r3SchedulerFinishTask;
		world->userTaskContext = world->scheduler;
	}
	else
	{
		// Serial fallback
		world->workerCount = 1;
		world->enqueueTaskFcn = r3DefaultAddTaskFcn;
		world->finishTaskFcn = r3DefaultFinishTaskFcn;
		world->userTaskContext = NULL;
		world->scheduler = NULL;
	}

	r3CreateWorkerContexts( world );

	world->debugBodySet = r3CreateBitSet( 256 );
	world->debugJointSet = r3CreateBitSet( 256 );
	world->debugContactSet = r3CreateBitSet( 256 );
	world->debugIslandSet = r3CreateBitSet( 256 );
	world->createDebugShape = def->createDebugShape;
	world->destroyDebugShape = def->destroyDebugShape;
	world->userDebugShapeContext = def->userDebugShapeContext;

	// add one to worldId so that 0 represents a null r3WorldId
	return (r3WorldId){ (uint16_t)( worldId + 1 ), world->generation };
}

static r3WorldId r3CreateCausalEngineWorld( double speedOfLight )
{
	r3WorldDef def = r3DefaultWorldDef();
	def.gravityModel = r3_gravityModelOff;
	def.relativityMode = r3_relativitySpecial;
	def.speedOfLight = speedOfLight;
	return r3CreateWorld( &def );
}

r3WorldId r3CreateWorldWithPrisms( const r3PrismBodyDef* bodies, int bodyCount, double width, double height,
								  double speedOfLight, int eventLimit )
{
	if ( !( isfinite( speedOfLight ) && speedOfLight > 0.0 ) || eventLimit <= 0 )
	{
		return r3_nullWorldId;
	}
	r3PrismWorld* prisms = r3CreatePrismWorld( bodies, bodyCount, width, height );
	if ( prisms == NULL )
	{
		return r3_nullWorldId;
	}

	r3WorldId id = r3CreateCausalEngineWorld( speedOfLight );
	if ( id.index1 == 0 )
	{
		r3DestroyPrismWorld( prisms );
		return id;
	}
	r3World* world = r3GetUnlockedWorldFromId( id );
	world->prismWorld = prisms;
	world->prismEventLimit = eventLimit;
	return id;
}

const r3PrismWorld* r3World_GetPrismWorld( r3WorldId worldId )
{
	r3World* world = r3World_IsValid( worldId ) ? r3GetUnlockedWorldFromId( worldId ) : NULL;
	return world == NULL ? NULL : world->prismWorld;
}

r3PrismStepResult r3World_GetPrismStepResult( r3WorldId worldId )
{
	r3World* world = r3World_IsValid( worldId ) ? r3GetUnlockedWorldFromId( worldId ) : NULL;
	return world == NULL || world->prismWorld == NULL ? r3_prismStepInvalid : world->prismStepResult;
}

r3WorldId r3CreateWorldWithElasticBlocks( r3ElasticBlockPair* pair, double speedOfLight, int stepLimit )
{
	if ( pair == NULL || !( isfinite( speedOfLight ) && speedOfLight > 0.0 ) || stepLimit <= 0 )
	{
		return r3_nullWorldId;
	}
	r3WorldId id = r3CreateCausalEngineWorld( speedOfLight );
	if ( id.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorldFromId( id );
		world->elasticBlocks = pair;
		world->elasticStepLimit = stepLimit;
		world->causalTargetCT = r3ElasticBlock_GetTime( r3ElasticBlockPair_GetBlock( pair, 0 ) );
	}
	return id;
}

const r3ElasticBlockPair* r3World_GetElasticBlocks( r3WorldId worldId )
{
	r3World* world = r3World_IsValid( worldId ) ? r3GetUnlockedWorldFromId( worldId ) : NULL;
	return world == NULL ? NULL : world->elasticBlocks;
}

r3ElasticAdvanceResult r3World_GetElasticAdvanceResult( r3WorldId worldId )
{
	r3World* world = r3World_IsValid( worldId ) ? r3GetUnlockedWorldFromId( worldId ) : NULL;
	if ( world == NULL || ( world->elasticBlocks == NULL && world->elasticScene == NULL ) )
	{
		return r3_elasticAdvanceInvalid;
	}
	return world->elasticAdvanceResult;
}

r3WorldId r3CreateWorldWithElasticScene( r3ElasticScene* scene, double speedOfLight, int stepLimit )
{
	if ( scene == NULL || !( isfinite( speedOfLight ) && speedOfLight > 0.0 ) || stepLimit <= 0 )
	{
		return r3_nullWorldId;
	}
	r3WorldId id = r3CreateCausalEngineWorld( speedOfLight );
	if ( id.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorldFromId( id );
		world->elasticScene = scene;
		world->elasticStepLimit = stepLimit;
		world->causalTargetCT = r3ElasticScene_GetTime( scene );
	}
	return id;
}

const r3ElasticScene* r3World_GetElasticScene( r3WorldId worldId )
{
	r3World* world = r3World_IsValid( worldId ) ? r3GetUnlockedWorldFromId( worldId ) : NULL;
	return world == NULL ? NULL : world->elasticScene;
}

void r3DestroyWorld( r3WorldId worldId )
{
	r3AtomicFetchAddInt( &r3_worldCount, -1 );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	world->locked = true;

	r3DestroyPrismWorld( world->prismWorld );
	r3DestroyElasticBlockPair( world->elasticBlocks );
	r3DestroyElasticScene( world->elasticScene );

	// Detach any recording before teardown. The user owns and frees the recording buffer.
	r3StopRecordingInternal( world );

	if ( world->scheduler != NULL )
	{
		r3DestroyScheduler( world->scheduler );
		world->scheduler = NULL;
	}

	r3DestroyBitSet( &world->debugBodySet );
	r3DestroyBitSet( &world->debugJointSet );
	r3DestroyBitSet( &world->debugContactSet );
	r3DestroyBitSet( &world->debugIslandSet );

	r3DestroyWorkerContexts( world );

	r3Array_Destroy( world->bodyMoveEvents );
	r3Array_Destroy( world->sensorBeginEvents );
	r3Array_Destroy( world->sensorEndEvents[0] );
	r3Array_Destroy( world->sensorEndEvents[1] );
	r3Array_Destroy( world->contactBeginEvents );
	r3Array_Destroy( world->contactEndEvents[0] );
	r3Array_Destroy( world->contactEndEvents[1] );
	r3Array_Destroy( world->contactHitEvents );
	r3Array_Destroy( world->jointEvents );

	int sensorCount = world->sensors.count;
	for ( int i = 0; i < sensorCount; ++i )
	{
		r3Array_Destroy( world->sensors.data[i].hits );
		r3Array_Destroy( world->sensors.data[i].overlaps1 );
		r3Array_Destroy( world->sensors.data[i].overlaps2 );
	}

	r3Array_Destroy( world->sensors );
	r3Array_Destroy( world->bodies );

	int shapeCapacity = world->shapes.count;
	r3Shape* shapes = world->shapes.data;
	for ( int i = 0; i < shapeCapacity; ++i )
	{
		r3Shape* shape = shapes + i;
		if ( shape->id != R3_NULL_INDEX )
		{
			r3DestroyShapeAllocations( world, shapes + i );
		}
	}

	int contactCapacity = world->contacts.count;
	r3Contact* contacts = world->contacts.data;
	for ( int i = 0; i < contactCapacity; ++i )
	{
		r3Contact* contact = contacts + i;
		if ( contact->contactId != R3_NULL_INDEX )
		{
			if ( contact->flags & r3_simMeshContact )
			{
				r3Array_Destroy( contact->meshContact.triangleCache );
			}
		}
	}

	// Destroying every shape above released all hull references, so the database is empty.
	R3_ASSERT( r3HullMap_size( (r3HullMap*)world->hullDatabase ) == 0 );
	r3HullMap_cleanup( world->hullDatabase );
	r3Free( world->hullDatabase, sizeof( r3HullMap ) );
	world->hullDatabase = NULL;

	r3DestroyNameCache( &world->names );

	r3Array_Destroy( world->shapes );
	r3Array_Destroy( world->fatAABBs );
	r3Array_Destroy( world->contacts );
	r3Array_Destroy( world->joints );

	for ( int i = 0; i < world->islands.count; ++i )
	{
		r3Array_Destroy( world->islands.data[i].bodies );
		r3Array_Destroy( world->islands.data[i].contacts );
		r3Array_Destroy( world->islands.data[i].joints );
	}
	r3Array_Destroy( world->islands );

	// Destroy solver sets
	int setCapacity = world->solverSets.count;
	for ( int i = 0; i < setCapacity; ++i )
	{
		r3SolverSet* set = world->solverSets.data + i;
		if ( set->setIndex != R3_NULL_INDEX )
		{
			r3DestroySolverSet( world, i );
		}
	}

	r3Array_Destroy( world->solverSets );

	r3DestroyGraph( &world->constraintGraph );
	r3DestroyBroadPhase( &world->broadPhase );

	r3DestroyIdPool( &world->bodyIdPool );
	r3DestroyIdPool( &world->shapeIdPool );
	r3DestroyIdPool( &world->contactIdPool );
	r3DestroyIdPool( &world->jointIdPool );
	r3DestroyIdPool( &world->islandIdPool );
	r3DestroyIdPool( &world->solverSetIdPool );

	for ( int i = 0; i < world->manifoldAllocators.count; ++i )
	{
		r3DestroyBlockAllocator( world->manifoldAllocators.data + i );
	}
	r3Array_Destroy( world->manifoldAllocators );
	r3DestroyMutex( world->manifoldAllocatorMutex );

	r3DestroyStack( &world->stack );

	// Wipe world but preserve generation
	uint16_t generation = world->generation;
	memset( world, 0, sizeof( r3World ) );
	world->generation = generation + 1;

	// r3Log( "Destroyed world %d", worldId.index1 - 1 );
}

int r3GetWorldCount( void )
{
	return r3AtomicLoadInt( &r3_worldCount );
}

int r3GetMaxWorldCount( void )
{
	return r3_maxWorldCount;
}

// Issues T0 prefetches across the cache lines of a r3Contact (216 B / 4 lines).
// Used to hide the random-access latency of contact lookups while we work on an
// earlier index.
static inline void r3PrefetchContact( const r3Contact* contact )
{
	const char* p = (const char*)contact;
	r3Prefetch( p );
	r3Prefetch( p + 64 );
	r3Prefetch( p + 128 );
	r3Prefetch( p + 192 );
}

static inline r3BodySim* r3ResolveContactBodySim( r3World* world, r3BodySim* awakeSims, r3BodySim* staticSims, int encodedIndex,
												  int bodyId )
{
	if ( encodedIndex >= 0 )
	{
		return awakeSims + encodedIndex;
	}

	if ( r3IsStaticSimIndex( encodedIndex ) )
	{
		return staticSims - encodedIndex - 2;
	}

	r3Body* body = r3Array_Get( world->bodies, bodyId );
	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	return r3Array_Get( set->bodySims, body->localIndex );
}

static void r3CollideTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( collide_task, "Collide Task", r3_colorDodgerBlue, true );

	r3StepContext* stepContext = (r3StepContext*)context;
	r3World* world = stepContext->world;
	r3ConstraintGraph* graph = &world->constraintGraph;
	r3TaskContext* taskContext = world->taskContexts.data + workerIndex;
	int* contactIndices = stepContext->awakeContactIndices;
	r3Contact* contacts = world->contacts.data;
	r3Shape* shapes = world->shapes.data;
	const r3AABB* fatAABBs = world->fatAABBs.data;
	r3BodySim* awakeSims = world->solverSets.data[r3_awakeSet].bodySims.data;
	r3BodySim* staticSims = world->solverSets.data[r3_staticSet].bodySims.data;

	R3_ASSERT( startIndex < endIndex );

	float recycleDistance = world->contactRecycleDistance;
	float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	float recycleDistanceNonTouching = r3MinFloat( recycleDistance, speculativeDistance );

	const int contactPrefetchDistance = 4;
	int prefetchEnd = endIndex - contactPrefetchDistance;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		if ( i < prefetchEnd )
		{
			r3PrefetchContact( contacts + contactIndices[i + contactPrefetchDistance] );
		}

		int contactIndex = contactIndices[i];
		R3_ASSERT( contactIndex < world->contacts.count );

		r3Contact* contact = contacts + contactIndex;
		R3_VALIDATE( contact->contactId == contactIndex );

		int shapeIdA = contact->shapeIdA;
		int shapeIdB = contact->shapeIdB;

		// Do proxies still overlap?
		bool overlap = r3OverlapV( fatAABBs + shapeIdA, fatAABBs + shapeIdB );
		if ( overlap == false )
		{
			// This contact will be destroyed
			contact->flags |= r3_simDisjoint;
			contact->flags &= ~r3_simTouchingFlag;
			r3SetBit( &taskContext->contactStateBitSet, contactIndex );
			continue;
		}

		r3Shape* shapeA = shapes + shapeIdA;
		r3Shape* shapeB = shapes + shapeIdB;

		// Update contact respecting shape/body order (A,B)
		int encodedA = contact->encodedBodySimA;
		int encodedB = contact->encodedBodySimB;
		r3BodySim* bodySimA = r3ResolveContactBodySim( world, awakeSims, staticSims, encodedA, contact->edges[0].bodyId );
		r3BodySim* bodySimB = r3ResolveContactBodySim( world, awakeSims, staticSims, encodedB, contact->edges[1].bodyId );

		bool wasTouching = ( contact->flags & r3_simTouchingFlag );
		bool useRelativisticImpact =
			r3GetRelativisticImpactRestitution( world, shapeA, bodySimA, shapeB, bodySimB ) >=
				0.0 &&
			!r3PairUsesPersistentContact( world, shapeA, bodySimA, shapeB, bodySimB );

		r3WorldTransform transformA = bodySimA->transform;
		r3WorldTransform transformB = bodySimB->transform;

		// This is really just needed for mesh collision to prevent tunneling.
		bool isFast = ( ( bodySimA->flags | bodySimB->flags ) & r3_isFast ) != 0;

		float recycleTolerance = wasTouching ? recycleDistance : recycleDistanceNonTouching;
		bool hasContraction =
			world->relativityMode == r3_relativitySpecial && world->contractShapes &&
			( r3GetBodyContraction( world, world->bodies.data + shapeA->bodyId, bodySimA )
					  .inverseGamma != 1.0 ||
			  r3GetBodyContraction( world, world->bodies.data + shapeB->bodyId, bodySimB )
					  .inverseGamma != 1.0 );

		// Contact recycling optimization. Please cite this library if you use this optimization.
		// This is inspired by persistent contact manifolds used in some physics engines, such as PhysX.
		// However, this allows larger relative motion and has fewer tuning parameters (just one).
		if ( !useRelativisticImpact && !hasContraction && isFast == false &&
			 recycleDistance > 0.0f && ( contact->flags & r3_relativeTransformValid ) &&
			 ( contact->flags & r3_contactRecycleFlag ) )
		{
			// The scalar part of r3InvMulQuat is just the quaternion dot product.
			// cos(relative_angle/2) = scalar(conj(q1) * q2) = dot(q1, q2)
			// A small relative angle means this value is close to 1. Need to use abs or square
			// due to double cover.
			float angleA = r3DotQuat( transformA.q, contact->cachedRotationA );
			float angleB = r3DotQuat( transformB.q, contact->cachedRotationB );
			float angularDistance = r3MinFloat( angleA * angleA, angleB * angleB );

			r3Transform xf = r3InvMulWorldTransforms( transformA, transformB );
			r3Transform xfc = contact->cachedRelativePose;
			r3Vec3 maxExtentA = r3IsStaticSimIndex( encodedA ) ? r3Vec3_zero : bodySimA->maxExtent;
			r3Vec3 maxExtentB = r3IsStaticSimIndex( encodedB ) ? r3Vec3_zero : bodySimB->maxExtent;
			r3Vec3 maxExtent = r3Max( maxExtentA, maxExtentB );

			// Variation of Conservative Advancement
			// distance + 2 * length(modified_cross(|qr.v|, maxExtent)) < recycleTolerance.
			// 2*|qr.v| == 2*|sin(theta/2)| ~= theta for small angles.
			float distSquared = r3DistanceSquared( xf.p, xfc.p );

			if ( angularDistance > R3_CONTACT_RECYCLE_ANGULAR_DISTANCE && distSquared < recycleTolerance * recycleTolerance )
			{
				float distance = sqrtf( distSquared );
				float slack = recycleTolerance - distance;

				// qr = inv( inv(qA0) * qB0 ) * inv(qA) * qB
				//    = inv(qB0) * qA0 * inv(qA) * qB
				// Suppose A is static
				// qr = inv(qB0) * qA0 * inv(qA0) * qB
				//    = inv(qB0) * qB
				// qB = qB0 * qr
				// Therefore qr is associated with the local angular velocity of body B when A is static.
				r3Quat qr = r3InvMulQuat( xfc.q, xf.q );
				r3Vec3 arc = r3ModifiedCross( r3Abs( qr.v ), maxExtent );

				float arcSq = 4.0f * r3LengthSquared( arc );
				if ( arcSq < slack * slack )
				{
					r3Quat dqA = r3MulQuat( transformA.q, r3Conjugate( contact->cachedRotationA ) );
					r3Quat dqB = r3MulQuat( transformB.q, r3Conjugate( contact->cachedRotationB ) );
					r3Matrix3 matrixA = r3MakeMatrixFromQuat( dqA );
					r3Matrix3 matrixB = r3MakeMatrixFromQuat( dqB );

					// Minimize round-off
					r3Vec3 dc = r3SubPos( bodySimB->center, bodySimA->center );

					int manifoldCount = contact->manifoldCount;
					for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
					{
						r3Manifold* manifold = contact->manifolds + manifoldIndex;
						r3Vec3 normal = manifold->normal;

						int pointCount = manifold->pointCount;
						for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
						{
							// Keep anchors but update separation, same as sub-stepping. This eliminates jitter.
							r3ManifoldPoint* mp = manifold->points + pointIndex;
							r3Vec3 rA = r3MulMV( matrixA, mp->anchorA );
							r3Vec3 rB = r3MulMV( matrixB, mp->anchorB );
							r3Vec3 dp = r3Add( dc, r3Sub( rB, rA ) );
							mp->separation = mp->baseSeparation + r3Dot( dp, normal );
							mp->normalVelocity = 0.0f;
							mp->persisted = true;
						}
					}

					// Diagnostics
					taskContext->recycledContactCount += 1;
					int bucketIndex = r3MinInt( manifoldCount, R3_CONTACT_MANIFOLD_COUNT_BUCKETS - 1 );
					if ( bucketIndex > 0 )
					{
						taskContext->manifoldCounts[bucketIndex - 1] += 1;
					}

					// Contact is recycled. This also skips updating other aspects of the contact
					// such as material parameters.
					continue;
				}
			}
		}

		bool touching = false;
		if ( useRelativisticImpact )
		{
			// The scalar drift owns this pair, including contact at zero time.
			r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
			contact->manifolds = NULL;
			contact->manifoldCount = 0;
			contact->flags &= ~( r3_simTouchingFlag | r3_relativeTransformValid | r3_simEnableHitEvent );
		}
		else
		{
			contact->cachedRotationA = transformA.q;
			contact->cachedRotationB = transformB.q;
			contact->cachedRelativePose = r3InvMulWorldTransforms( transformA, transformB );
			contact->flags |= r3_relativeTransformValid;
			touching = r3UpdateContact( world, workerIndex, contact, shapeA, bodySimA->localCenter,
										transformA, shapeB, bodySimB->localCenter, transformB,
										isFast, taskContext->arena );
		}

		int bucketIndex = r3MinInt( contact->manifoldCount, R3_CONTACT_MANIFOLD_COUNT_BUCKETS - 1 );
		if ( bucketIndex > 0 )
		{
			taskContext->manifoldCounts[bucketIndex - 1] += 1;
		}

		// Update the mesh contact spec
		if ( touching == true && wasTouching == true && ( contact->flags & r3_simMeshContact ) )
		{
			R3_ASSERT( contact->colorIndex != R3_NULL_INDEX );
			R3_ASSERT( 0 <= contact->colorIndex && contact->colorIndex < R3_GRAPH_COLOR_COUNT );
			r3GraphColor* color = graph->colors + contact->colorIndex;
			r3ContactSpec* spec = r3Array_Get( color->contacts, contact->localIndex );
			spec->manifoldCount = (uint16_t)contact->manifoldCount;
		}

		// State changes that affect island connectivity. Also affects contact events.
		if ( touching == true && wasTouching == false )
		{
			contact->flags |= r3_simStartedTouching;
			r3SetBit( &taskContext->contactStateBitSet, contactIndex );
		}
		else if ( touching == false && wasTouching == true )
		{
			contact->flags |= r3_simStoppedTouching;
			r3SetBit( &taskContext->contactStateBitSet, contactIndex );
		}

		if ( touching )
		{
			int manifoldCount = contact->manifoldCount;
			for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
			{
				r3Manifold* manifold = contact->manifolds + manifoldIndex;
				int pointCount = manifold->pointCount;
				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					// Cache separation
					r3ManifoldPoint* mp = manifold->points + pointIndex;
					mp->baseSeparation = mp->separation;
				}
			}
		}
	}

	r3TracyCZoneEnd( collide_task );
}

static void r3AddNonTouchingContact( r3World* world, r3Contact* contact )
{
	R3_ASSERT( contact->setIndex == r3_awakeSet );
	r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
	contact->colorIndex = R3_NULL_INDEX;
	contact->localIndex = set->contactIndices.count;
	r3Array_Push( set->contactIndices, contact->contactId );
}

static void r3RemoveNonTouchingContact( r3World* world, int setIndex, int localIndex )
{
	r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );
	int movedIndex = r3Array_RemoveSwap( set->contactIndices, localIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		int movedContactIndex = set->contactIndices.data[localIndex];
		r3Contact* movedContact = r3Array_Get( world->contacts, movedContactIndex );
		R3_ASSERT( movedContact->setIndex == setIndex );
		R3_ASSERT( movedContact->colorIndex == R3_NULL_INDEX );
		R3_ASSERT( movedContact->localIndex == movedIndex );
		movedContact->localIndex = localIndex;
	}
}

// Narrow-phase collision
static void r3Collide( r3StepContext* context )
{
	r3World* world = context->world;

	R3_ASSERT( world->workerCount > 0 );

	r3TracyCZoneNC( collide, "Collide", r3_colorDarkOrchid, true );

	// Gather contacts from all the graph colors into a single array for easier parallel-for
	int touchingCount = 0;

	r3GraphColor* graphColors = world->constraintGraph.colors;
	for ( int i = 0; i < R3_GRAPH_COLOR_COUNT; ++i )
	{
		touchingCount += graphColors[i].convexContacts.count + graphColors[i].contacts.count;
	}

	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	int nonTouchingCount = awakeSet->contactIndices.count;

	int contactCount = touchingCount + nonTouchingCount;

	if ( contactCount == 0 )
	{
		r3TracyCZoneEnd( collide );
		return;
	}

	int* contactIndices = (int*)r3StackAlloc( &world->stack, contactCount * sizeof( int ), "contact indices" );

	int contactIndex = 0;
	for ( int i = 0; i < R3_GRAPH_COLOR_COUNT; ++i )
	{
		r3GraphColor* color = graphColors + i;
		int count = color->convexContacts.count;
		for ( int j = 0; j < count; ++j )
		{
			contactIndices[contactIndex] = color->convexContacts.data[j];
			contactIndex += 1;
		}

		count = color->contacts.count;
		for ( int j = 0; j < count; ++j )
		{
			contactIndices[contactIndex] = color->contacts.data[j].contactId;
			contactIndex += 1;
		}
	}

	R3_ASSERT( contactIndex == touchingCount );

	if ( nonTouchingCount > 0 )
	{
		int* nonTouchingIndices = awakeSet->contactIndices.data;
		memcpy( contactIndices + touchingCount, nonTouchingIndices, nonTouchingCount * sizeof( int ) );
	}

	context->awakeContactIndices = contactIndices;

	// Contact bit set on ids because contact pointers are unstable as they move between touching and not touching.
	int contactIdCapacity = r3GetIdCapacity( &world->contactIdPool );
	for ( int i = 0; i < world->workerCount; ++i )
	{
		r3TaskContext* taskContext = world->taskContexts.data + i;
		r3SetBitCountAndClear( &taskContext->contactStateBitSet, contactIdCapacity );
		taskContext->satCallCount = 0;
		taskContext->satCacheHitCount = 0;
		taskContext->recycledContactCount = 0;
		memset( taskContext->manifoldCounts, 0, sizeof( taskContext->manifoldCounts ) );
	}

	// Task should take at least 40us on a 4GHz CPU (10K cycles)
	int minRange = 20;
	r3ParallelFor( world, r3CollideTask, contactCount, minRange, context, "collide" );

	r3StackFree( &world->stack, contactIndices );
	context->awakeContactIndices = NULL;
	contactIndices = NULL;

	// Serially update contact state
	// todo bring this zone together with island merge
	r3TracyCZoneNC( contact_state, "Contact State", r3_colorLightSlateGray, true );

	int satMultiplier = context->dt > 0.0f ? 1 : 0;

	// Bitwise OR all contact bits
	r3BitSet* bitSet = &world->taskContexts.data[0].contactStateBitSet;
	world->satCallCount = satMultiplier * world->taskContexts.data[0].satCallCount;
	world->satCacheHitCount = satMultiplier * world->taskContexts.data[0].satCacheHitCount;
	memcpy( world->manifoldCounts, world->taskContexts.data[0].manifoldCounts,
			R3_CONTACT_MANIFOLD_COUNT_BUCKETS * sizeof( int ) );

	for ( int i = 1; i < world->workerCount; ++i )
	{
		r3InPlaceUnion( bitSet, &world->taskContexts.data[i].contactStateBitSet );
		world->satCallCount += world->taskContexts.data[i].satCallCount;
		world->satCacheHitCount += world->taskContexts.data[i].satCacheHitCount;
		for ( int j = 0; j < R3_CONTACT_MANIFOLD_COUNT_BUCKETS; ++j )
		{
			world->manifoldCounts[j] += world->taskContexts.data[i].manifoldCounts[j];
		}
	}

	// Release per-step overflow blocks and grow the backing capacity if last
	// step's demand exceeded it. Contact processing is the only consumer of
	// these arenas and is finished by this point.
	for ( int i = 0; i < world->workerCount; ++i )
	{
		r3ArenaSync( &world->taskContexts.data[i].arena );
	}

	int endEventArrayIndex = world->endEventArrayIndex;

	const r3Shape* shapes = world->shapes.data;
	uint16_t worldId = world->worldId;

	// Process contact state changes. Iterate over set bits
	for ( uint32_t k = 0; k < bitSet->blockCount; ++k )
	{
		uint64_t bits = bitSet->bits[k];
		while ( bits != 0 )
		{
			uint32_t ctz = r3CTZ64( bits );
			int contactId = (int)( 64 * k + ctz );

			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			R3_ASSERT( contact->setIndex == r3_awakeSet );

			const r3Shape* shapeA = shapes + contact->shapeIdA;
			const r3Shape* shapeB = shapes + contact->shapeIdB;
			r3ShapeId shapeIdA = { shapeA->id + 1, worldId, shapeA->generation };
			r3ShapeId shapeIdB = { shapeB->id + 1, worldId, shapeB->generation };
			r3ContactId contactFullId = {
				.index1 = contactId + 1,
				.world0 = worldId,
				.padding = 0,
				.generation = contact->generation,
			};
			uint32_t flags = contact->flags;

			if ( flags & r3_simDisjoint )
			{
				// Bounding boxes no longer overlap
				r3DestroyContact( world, contact, false );
				contact = NULL;
			}
			else if ( flags & r3_simStartedTouching )
			{
				R3_ASSERT( contact->islandId == R3_NULL_INDEX );

				if ( flags & r3_contactEnableContactEvents )
				{
					r3ContactBeginTouchEvent event = { shapeIdA, shapeIdB, contactFullId };
					r3Array_Push( world->contactBeginEvents, event );
				}

				R3_ASSERT( contact->manifoldCount > 0 );
				R3_ASSERT( contact->setIndex == r3_awakeSet );

				// Link first because this wakes colliding bodies and ensures the body sims
				// are in the correct place.
				contact->flags &= ~r3_simStartedTouching;
				contact->flags |= r3_contactTouchingFlag;
				r3LinkContact( world, contact );

				// Make sure these didn't change
				R3_ASSERT( contact->colorIndex == R3_NULL_INDEX );

				// Contact sim pointer may have become orphaned due to awake set growth,
				// so I just need to refresh it.

				int oldLocalIndex = contact->localIndex;

				r3AddContactToGraph( world, contact );
				r3RemoveNonTouchingContact( world, r3_awakeSet, oldLocalIndex );
			}
			else if ( flags & r3_simStoppedTouching )
			{
				contact->flags &= ~r3_simStoppedTouching;
				contact->flags &= ~r3_contactTouchingFlag;

				if ( contact->flags & r3_contactEnableContactEvents )
				{
					r3ContactEndTouchEvent event = { shapeIdA, shapeIdB, contactFullId };
					r3Array_Push( world->contactEndEvents[endEventArrayIndex], event );
				}

				R3_ASSERT( contact->manifoldCount == 0 );

				// Cache these here for the remove below
				int colorIndex = contact->colorIndex;
				int localIndex = contact->localIndex;

				r3UnlinkContact( world, contact );
				int bodyIdA = contact->edges[0].bodyId;
				int bodyIdB = contact->edges[1].bodyId;

				r3AddNonTouchingContact( world, contact );

				bool isMeshContact = contact->flags & r3_simMeshContact;
				r3RemoveContactFromGraph( world, bodyIdA, bodyIdB, colorIndex, localIndex, isMeshContact );
				contact = NULL;
			}

			// Clear the smallest set bit
			bits = bits & ( bits - 1 );
		}
	}

	r3ValidateSolverSets( world );
	r3ValidateContacts( world );

	r3TracyCZoneEnd( contact_state );
	r3TracyCZoneEnd( collide );
}

typedef struct r3EnergySum
{
	double sum, correction;
} r3EnergySum;

static void r3AddEnergy( r3EnergySum* energy, double value )
{
	// Neumaier's compensated sum keeps small changes next to large heat or kinetic terms.
	double sum = energy->sum + value;
	energy->correction += fabs( energy->sum ) >= fabs( value ) ? ( energy->sum - sum ) + value
															   : ( value - sum ) + energy->sum;
	energy->sum = sum;
}

static r3EnergySum r3SampleWorldEnergy( r3World* world, r3EnergyMomentumV1* momentum )
{
	r3EnergySum excess = { 0 };
	double c = world->speedOfLight;
	// Reduce in stable ID order, so sleep and wake transitions preserve summation order.
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		r3Body* body = world->bodies.data + i;
		if ( body->setIndex < r3_awakeSet || body->type != r3_dynamicBody || body->mass <= 0.0f )
		{
			continue;
		}
		const r3BodySim* sim = r3GetBodySim( world, body );
		r3BodyEnergySample sample =
			r3SampleBodyEnergy( body, sim, r3GetBodyState( world, body ), sim->transform.q, c );
		r3AddEnergy( &excess, sample.kineticEnergy );
		r3AddEnergy( &excess, sample.restSpinEnergy );
		r3AddEnergy( &excess, sim->internalEnergy );
		momentum->energy += sample.momentum.w * c;
		momentum->momentum[0] += sample.momentum.x;
		momentum->momentum[1] += sample.momentum.y;
		momentum->momentum[2] += sample.momentum.z;
	}
	return excess;
}

void r3AccumulateEnergyStepWork( r3World* world, const r3EnergyStepWork* work )
{
	world->energyBudget.externalWork += work->legacy.externalWork;
	world->energyBudget.dampingLoss += work->legacy.dampingLoss;
	world->energyBudget.speedCapLoss += work->legacy.speedCapLoss;
	world->energyBudget.heatAdded += work->legacy.heatAdded;
	r3EnergyAuditV1* audit = &world->energyAudit;
	audit->externalWork += work->legacy.externalWork + work->externalWorkCorrection;
	audit->dampingLoss += work->legacy.dampingLoss + work->dampingLossCorrection;
	audit->speedCapLoss += work->legacy.speedCapLoss + work->speedCapLossCorrection;
	audit->jointWork += work->jointWork;
	audit->heatAdded += work->legacy.heatAdded;
}

void r3World_Step( r3WorldId worldId, float timeStep, int subStepCount )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	if ( r3WorldHasCausalSolver( world ) )
	{
		double target = world->causalTargetCT + (double)timeStep * world->speedOfLight;
		if ( !( timeStep >= 0.0f && isfinite( target ) ) )
		{
			world->prismStepResult = r3_prismStepInvalid;
			world->elasticAdvanceResult = r3_elasticAdvanceInvalid;
			return;
		}
		world->locked = true;
		if ( world->prismWorld != NULL )
		{
			world->prismStepResult = r3PrismWorld_StepTo( world->prismWorld, target, world->prismEventLimit );
			world->causalTargetCT =
				world->prismStepResult == r3_prismStepInvalid ? r3PrismWorld_GetTime( world->prismWorld ) : target;
		}
		else if ( world->elasticBlocks != NULL )
		{
			world->elasticAdvanceResult = r3ElasticBlockPair_AdvanceTo( world->elasticBlocks, target, world->elasticStepLimit );
			const r3ElasticBlock* block = r3ElasticBlockPair_GetBlock( world->elasticBlocks, 0 );
			world->causalTargetCT =
				world->elasticAdvanceResult == r3_elasticAdvanceInvalid ? r3ElasticBlock_GetTime( block ) : target;
		}
		else
		{
			world->elasticAdvanceResult = r3ElasticScene_AdvanceTo( world->elasticScene, target, world->elasticStepLimit );
			world->causalTargetCT =
				world->elasticAdvanceResult == r3_elasticAdvanceInvalid ? r3ElasticScene_GetTime( world->elasticScene ) : target;
		}
		world->locked = false;
		return;
	}

	R3_REC( world, Step, worldId, timeStep, subStepCount );

	world->locked = true;

	r3TracyCZoneNC( world_step, "Step", r3_colorBox2DGreen, true );

	// Clear debug buffers
	for ( int i = 0; i < world->workerCount; ++i )
	{
		world->taskContexts.data[i].pointCount = 0;
		world->taskContexts.data[i].lineCount = 0;
		world->taskContexts.data[i].continuousFallback = (r3RelativityFallbackEntry){ 0 };
	}

	// Prepare to capture events
	// Ensure user does not access stale data if there is an early return
	r3Array_Clear( world->bodyMoveEvents );
	r3Array_Clear( world->sensorBeginEvents );
	r3Array_Clear( world->contactBeginEvents );
	r3Array_Clear( world->contactHitEvents );
	r3Array_Clear( world->jointEvents );

	world->profile = (r3Profile){ 0 };
	world->energyBudget = (r3EnergyBudget){ 0 };
	world->energyAudit = (r3EnergyAuditV1){ 0 };
	bool auditEnergy = timeStep > 0.0f && world->enableEnergyAccounting &&
					   world->relativityMode == r3_relativitySpecial;
	r3EnergySum energyBefore =
		auditEnergy ? r3SampleWorldEnergy( world, &world->energyAudit.before ) : (r3EnergySum){ 0 };
	world->relativityFallbackReport = (r3RelativityFallbackReport){ 0 };

	world->activeTaskCount = 0;
	world->taskCount = 0;

	if ( world->scheduler != NULL )
	{
		r3ResetScheduler( world->scheduler );
	}

	uint64_t stepTicks = r3GetTicks();

	{
		r3Capacity* c = &world->maxCapacity;
		c->staticShapeCount = r3MaxInt( c->staticShapeCount, world->broadPhase.trees[r3_staticBody].proxyCount );
		c->dynamicShapeCount = r3MaxInt( c->dynamicShapeCount, world->broadPhase.trees[r3_dynamicBody].proxyCount );

		int staticBodyCount = world->solverSets.data[r3_staticSet].bodySims.count;
		c->staticBodyCount = r3MaxInt( c->staticBodyCount, staticBodyCount );

		// this includes kinematic bodies
		int totalBodyCount = r3GetIdCount( &world->bodyIdPool );
		c->dynamicBodyCount = r3MaxInt( c->dynamicBodyCount, totalBodyCount - staticBodyCount );

		int totalContactCount = r3GetIdCount( &world->contactIdPool );
		c->contactCount = r3MaxInt( c->contactCount, totalContactCount );
	}

	// Update collision pairs and create contacts
	{
		uint64_t pairTicks = r3GetTicks();
		r3UpdateBroadPhasePairs( world );
		world->profile.pairs = r3GetMilliseconds( pairTicks );
	}

	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );

	r3StepContext context = { 0 };
	context.world = world;
	context.states = awakeSet->bodyStates.data;
	context.dt = timeStep;
	context.subStepCount = r3MaxInt( 1, subStepCount );

	if ( timeStep > 0.0f )
	{
		context.inv_dt = 1.0f / timeStep;
		context.h = timeStep / context.subStepCount;
		context.inv_h = context.subStepCount * context.inv_dt;
	}
	else
	{
		context.inv_dt = 0.0f;
		context.h = 0.0f;
		context.inv_h = 0.0f;
	}

	world->inv_h = context.inv_h;
	world->inv_dt = context.inv_dt;

	// Hertz values get reduced for large time steps
	float contactHertz = r3MinFloat( world->contactHertz, 0.125f * context.inv_h );
	context.contactSoftness = r3MakeSoft( contactHertz, world->contactDampingRatio, context.h );
	context.staticSoftness = r3MakeSoft( 2.0f * contactHertz, 0.5f * world->contactDampingRatio, context.h );

	context.maxLinearVelocity = world->maxLinearSpeed;
	context.enableWarmStarting = world->enableWarmStarting;

	// Narrow phase : update contacts
	{
		uint64_t collideTicks = r3GetTicks();
		r3Collide( &context );
		world->profile.collide = r3GetMilliseconds( collideTicks );
	}

	// Integrate velocities, solve velocity constraints, and integrate positions.
	r3SensorPose* sensorPoses = timeStep > 0.0f ? r3CaptureSensorPoses( world ) : NULL;
	if ( timeStep > 0.0f )
	{
		uint64_t solveTicks = r3GetTicks();
		r3Solve( world, &context );
		world->profile.solve = r3GetMilliseconds( solveTicks );
	}

	// Finish the tree task in case r3Solve didn't finish it
	if ( world->userTreeTask )
	{
		world->finishTaskFcn( world->userTreeTask, world->userTaskContext );
		world->userTreeTask = NULL;
		world->activeTaskCount -= 1;
		r3ValidateNoMoved( &world->broadPhase );
	}

	// Update sensors
	{
		uint64_t sensorTicks = r3GetTicks();
		if ( sensorPoses != NULL )
		{
			r3SweepMovingSensors( world, sensorPoses );
			r3StackFree( &world->stack, sensorPoses );
		}
		r3OverlapSensors( world );
		world->profile.sensors = r3GetMilliseconds( sensorTicks );
	}

	if ( auditEnergy )
	{
		r3EnergyAuditV1* audit = &world->energyAudit;
		r3EnergySum energyAfter = r3SampleWorldEnergy( world, &audit->after );
		audit->energyChange = ( energyAfter.sum - energyBefore.sum ) +
							  ( energyAfter.correction - energyBefore.correction );
		audit->unresolvedEnergy = audit->energyChange - ( audit->externalWork - audit->dampingLoss -
														  audit->speedCapLoss + audit->jointWork );
		audit->valid = true;
	}

	world->profile.step = r3GetMilliseconds( stepTicks );

	R3_ASSERT( world->stack.allocation == 0 );

	// Ensure stack is large enough
	r3GrowStack( &world->stack );

	// Make sure all tasks that were started were also finished
	R3_ASSERT( world->activeTaskCount == 0 );

	// Swap end event array buffers
	world->endEventArrayIndex = 1 - world->endEventArrayIndex;
	r3Array_Clear( world->sensorEndEvents[world->endEventArrayIndex] );
	r3Array_Clear( world->contactEndEvents[world->endEventArrayIndex] );
	world->locked = false;

	if ( world->recording != NULL )
	{
		uint64_t hash = r3HashWorldState( world );
		r3RecArgs_StateHash stateHash = { worldId, hash };
		r3RecWrite_StateHash( world->recording, &stateHash );

		// Fold this step's world bounds into the recording so a viewer can frame the whole motion.
		r3AABB worldBounds = { 0 };
		bool haveBounds = false;
		for ( int i = 0; i < r3_bodyTypeCount; ++i )
		{
			r3DynamicTree* tree = world->broadPhase.trees + i;
			if ( r3DynamicTree_GetProxyCount( tree ) == 0 )
			{
				continue;
			}
			r3AABB bounds = r3DynamicTree_GetRootBounds( tree );
			worldBounds = haveBounds ? r3AABB_Union( worldBounds, bounds ) : bounds;
			haveBounds = true;
		}
		if ( haveBounds )
		{
			r3RecAccumulateBounds( world->recording, worldBounds );
		}
	}

	r3TracyCZoneEnd( world_step );
	r3TracyCFrame;
}

typedef struct DrawContext
{
	r3World* world;
	r3DebugDraw* draw;
} DrawContext;

static bool DrawQueryCallback( int proxyId, uint64_t userData, void* context )
{
	int shapeId = (int)userData;

	R3_UNUSED( proxyId );

	struct DrawContext* drawContext = (DrawContext*)context;
	r3World* world = drawContext->world;
	r3DebugDraw* draw = drawContext->draw;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );
	R3_ASSERT( shape->id == shapeId );

	r3SetBit( &world->debugBodySet, shape->bodyId );

	if ( draw->drawShapes )
	{
		r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
		r3BodySim* bodySim = r3GetBodySim( world, body );

		r3HexColor color;

		const r3SurfaceMaterial* surfaceMaterial = r3GetShapeMaterials( shape );
		if ( surfaceMaterial[0].customColor != 0 )
		{
			// May already carry a packed material preset, pass through unchanged
			color = (r3HexColor)surfaceMaterial[0].customColor;
		}
		else
		{
			// Hue carries the state, material carries its energy. Calm matte for the
			// resting masses, glossy for fast bodies, metallic for the driven kinematic.
			// Diagnostic states keep a saturated hue and the default material so they pop.
			r3HexColor rgb;
			r3DebugMaterial material = r3_debugMaterialDefault;

			if ( body->type == r3_dynamicBody && body->mass == 0.0f )
			{
				// Bad body
				rgb = r3_colorRed;
			}
			else if ( body->setIndex == r3_disabledSet )
			{
				rgb = r3_colorSlateGray;
			}
			else if ( shape->sensorIndex != R3_NULL_INDEX )
			{
				rgb = r3_colorWheat;
			}
			else if ( bodySim->flags & r3_hadTimeOfImpact )
			{
				rgb = r3_colorLime;
			}
			else if ( ( bodySim->flags & r3_isBullet ) && body->setIndex == r3_awakeSet )
			{
				rgb = r3_colorTurquoise;
			}
			else if ( body->flags & r3_isSpeedCapped )
			{
				rgb = r3_colorYellow;
			}
			else if ( bodySim->flags & r3_isFast )
			{
				rgb = r3_colorOrange;
				material = r3_debugMaterialGlossy;
			}
			else if ( body->type == r3_staticBody )
			{
				rgb = r3_colorDarkGray;
				material = r3_debugMaterialMatte;
			}
			else if ( body->type == r3_kinematicBody )
			{
				if ( body->setIndex == r3_awakeSet )
				{
					rgb = r3_colorSteelBlue;
					material = r3_debugMaterialMetallic;
				}
				else
				{
					rgb = r3_colorLightSteelBlue;
					material = r3_debugMaterialMatte;
				}
			}
			else if ( body->setIndex == r3_awakeSet )
			{
				rgb = r3_colorTan;
				material = r3_debugMaterialSoft;
			}
			else
			{
				rgb = r3_colorLightSlateGray;
				material = r3_debugMaterialDead;
			}

			color = (r3HexColor)r3MakeDebugColor( rgb, material );
		}

		if ( shape->userShape == NULL && world->createDebugShape != NULL )
		{
			r3DebugShape debugShape = { 0 };
			debugShape.shapeId = (r3ShapeId){
				.world0 = world->worldId,
				.index1 = shapeId + 1,
				.generation = shape->generation,
			};
			debugShape.type = shape->type;

			switch ( shape->type )
			{
				case r3_capsuleShape:
					debugShape.capsule = &shape->capsule;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				case r3_compoundShape:
					debugShape.compound = shape->compound;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				case r3_heightShape:
					debugShape.heightField = shape->heightField;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				case r3_hullShape:
					debugShape.hull = shape->hull;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				case r3_meshShape:
					debugShape.mesh = &shape->mesh;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				case r3_sphereShape:
					debugShape.sphere = &shape->sphere;
					shape->userShape = world->createDebugShape( &debugShape, world->userDebugShapeContext );
					break;
				default:
					R3_ASSERT( false );
					break;
			}
		}

		if ( shape->userShape != NULL )
		{
			draw->DrawShapeFcn( shape->userShape, bodySim->transform, color, draw->context );
		}
	}

	if ( draw->drawBounds )
	{
		draw->DrawBoundsFcn( world->fatAABBs.data[shapeId], r3_colorGold, draw->context );
	}

	return true;
}

void r3World_Draw( r3WorldId worldId, r3DebugDraw* draw, uint64_t maskBits )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_ASSERT( r3IsValidAABB( draw->drawingBounds ) );

	float lengthScale = r3GetLengthUnitsPerMeter();
	float axisScale = 0.3f * lengthScale;
	r3HexColor farColor = r3_colorDarkBlue;
	r3HexColor speculativeColor = r3_colorBlue;
	r3HexColor addColor = r3_colorLimeGreen;
	r3HexColor persistColor = r3_colorLightBlue;
	// r3HexColor normalColors[3] = { r3_colorLightGray, r3_colorLightSalmon, r3_colorLightSeaGreen };
	r3HexColor impulseColor = r3_colorMagenta;
	r3HexColor frictionColor = r3_colorYellow;

	r3HexColor graphColors[R3_GRAPH_COLOR_COUNT] = {
		r3_colorRed,	r3_colorOrange, r3_colorYellow,	   r3_colorGreen,	  r3_colorCyan,		r3_colorBlue,
		r3_colorViolet, r3_colorPink,	r3_colorChocolate, r3_colorGoldenRod, r3_colorCoral,	r3_colorRosyBrown,
		r3_colorAqua,	r3_colorPeru,	r3_colorLime,	   r3_colorGold,	  r3_colorPlum,		r3_colorSnow,
		r3_colorTeal,	r3_colorKhaki,	r3_colorSalmon,	   r3_colorPeachPuff, r3_colorHoneyDew, r3_colorBlack,
	};

	int bodyCapacity = r3GetIdCapacity( &world->bodyIdPool );
	r3SetBitCountAndClear( &world->debugBodySet, bodyCapacity );

	int jointCapacity = r3GetIdCapacity( &world->jointIdPool );
	r3SetBitCountAndClear( &world->debugJointSet, jointCapacity );

	int contactCapacity = r3GetIdCapacity( &world->contactIdPool );
	r3SetBitCountAndClear( &world->debugContactSet, contactCapacity );

	int islandCapacity = r3GetIdCapacity( &world->islandIdPool );
	r3SetBitCountAndClear( &world->debugIslandSet, islandCapacity );

	struct DrawContext drawContext = { world, draw };

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3DynamicTree_Query( world->broadPhase.trees + i, draw->drawingBounds, maskBits, false, DrawQueryCallback, &drawContext );
	}

	uint32_t wordCount = world->debugBodySet.blockCount;
	uint64_t* bits = world->debugBodySet.bits;
	for ( uint32_t wordIndex = 0; wordIndex < wordCount; ++wordIndex )
	{
		uint64_t word = bits[wordIndex];
		while ( word != 0 )
		{
			uint32_t ctz = r3CTZ64( word );
			int bodyId = (int)( 64 * wordIndex + ctz );

			r3Body* body = r3Array_Get( world->bodies, bodyId );
			r3BodySim* bodySim = r3GetBodySim( world, body );

			if ( draw->drawBodyNames && body->nameId != R3_NULL_NAME )
			{
				r3Vec3 offset = { 0.05f, 0.05f, 0.05f };
				r3WorldTransform transform = { bodySim->center, bodySim->transform.q };
				r3Pos p = r3TransformWorldPoint( transform, offset );
				const char* name = r3FindName( &world->names, body->nameId );
				if ( name != NULL )
				{
					draw->DrawStringFcn( p, name, r3_colorWhite, draw->context );
				}
			}

			if ( draw->drawMass )
			{
				r3WorldTransform transform = { bodySim->center, bodySim->transform.q };
				draw->DrawTransformFcn( transform, draw->context );

				if ( body->type == r3_dynamicBody )
				{
					r3Vec3 offset = { 0.05f, 0.05f, 0.05f };
					r3Pos p = r3TransformWorldPoint( transform, offset );
					char buffer[32];
					snprintf( buffer, 32, "%.2f", body->mass );
					draw->DrawStringFcn( p, buffer, r3_colorWhite, draw->context );
				}
			}

			if ( draw->drawSleep )
			{
				r3BodyState* bodyState = r3GetBodyState( world, body );

				if ( bodyState != NULL )
				{
					r3HexColor colors[4] = { r3_colorBlue, r3_colorSkyBlue, r3_colorOrange, r3_colorRed };

					r3HexColor color = r3_colorBlack;
					if ( body->sleepThreshold > 0.0f )
					{
						float ratio = body->sleepVelocity / body->sleepThreshold;
						int index = r3ClampInt( (int)ratio, 0, 3 );
						color = colors[index];
					}

					r3Pos center = bodySim->center;
					draw->DrawPointFcn( center, 10.0f, color, draw->context );

					r3Vec3 offset = { 0.1f, 0.1f, 0.1f };
					r3Pos p = r3OffsetPos( center, offset );

					char buffer[32];
					snprintf( buffer, 32, "  %.3f", body->sleepVelocity );
					draw->DrawStringFcn( p, buffer, color, draw->context );
				}
			}

			if ( draw->drawJoints )
			{
				int jointKey = body->headJointKey;
				while ( jointKey != R3_NULL_INDEX )
				{
					int jointId = jointKey >> 1;
					int edgeIndex = jointKey & 1;
					r3Joint* joint = r3Array_Get( world->joints, jointId );

					// avoid double draw
					if ( r3GetBit( &world->debugJointSet, jointId ) == false )
					{
						r3DrawJoint( draw, world, joint );
						r3SetBit( &world->debugJointSet, jointId );
					}

					jointKey = joint->edges[edgeIndex].nextKey;
				}
			}

			const float speculativeDistance = R3_SPECULATIVE_DISTANCE;
			if ( draw->drawContacts && body->type == r3_dynamicBody && body->setIndex == r3_awakeSet )
			{
				int contactKey = body->headContactKey;
				while ( contactKey != R3_NULL_INDEX )
				{
					int contactId = contactKey >> 1;
					int edgeIndex = contactKey & 1;
					r3Contact* contact = r3Array_Get( world->contacts, contactId );
					contactKey = contact->edges[edgeIndex].nextKey;

					if ( contact->setIndex != r3_awakeSet || contact->colorIndex == R3_NULL_INDEX )
					{
						continue;
					}

					// avoid double draw
					if ( r3GetBit( &world->debugContactSet, contactId ) == false )
					{
						r3Body* bodyA = r3Array_Get( world->bodies, contact->edges[0].bodyId );
						r3BodySim* bodySimA = r3GetBodySim( world, bodyA );
						r3Body* bodyB = r3Array_Get( world->bodies, contact->edges[1].bodyId );
						r3BodySim* bodySimB = r3GetBodySim( world, bodyB );

						for ( int manifoldIndex = 0; manifoldIndex < contact->manifoldCount; ++manifoldIndex )
						{
							const r3Manifold* manifold = contact->manifolds + manifoldIndex;
							R3_ASSERT( manifold->pointCount > 0 );

							r3Vec3 normal = manifold->normal;

							// Average the anchors not the world points so the friction center stays exact far from the origin
							r3Pos contactCenter = draw->drawAnchorA ? bodySimA->center : bodySimB->center;
							r3Vec3 frictionAnchor = r3Vec3_zero;
							float totalWeight = 0.0f;
							float invTau = 1.0f / R3_SPECULATIVE_DISTANCE;

							const r3ManifoldPoint* points = manifold->points;
							for ( int pointIndex = 0; pointIndex < manifold->pointCount; ++pointIndex )
							{
								const r3ManifoldPoint* mp = points + pointIndex;

								char buffer[32];

								r3Vec3 anchor = draw->drawAnchorA ? mp->anchorA : mp->anchorB;
								r3Pos p = r3OffsetPos( contactCenter, anchor );

								// See similar friction anchor weights in r3PrepareContacts_Mesh.
								float weight = r3ClampFloat( 2.0f - mp->separation * invTau, R3_MIN_FRICTION_WEIGHT, 1.0f );
								frictionAnchor = r3MulAdd( frictionAnchor, weight, anchor );
								totalWeight += weight;

								if ( draw->drawContactNormals )
								{
									r3Pos p1 = p;
									r3Pos p2 = r3OffsetPos( p1, r3MulSV( axisScale, normal ) );
									draw->DrawSegmentFcn( p1, p2, r3_colorLightGray, draw->context );

									snprintf( buffer, R3_ARRAY_COUNT( buffer ), "   %.2f", 100.0f * mp->separation );
									draw->DrawStringFcn( p, buffer, r3_colorWhite, draw->context );
								}
								else if ( draw->drawContactForces )
								{
									// Hack inv_dt for single step debugging
									float inv_dt = world->inv_dt > 0.0f ? world->inv_dt : 60.0f;
									float force = mp->totalNormalImpulse * inv_dt;
									r3Pos p1 = p;
									r3Pos p2 = r3OffsetPos( p1, r3MulSV( draw->forceScale * force, normal ) );
									draw->DrawSegmentFcn( p1, p2, impulseColor, draw->context );
									snprintf( buffer, R3_ARRAY_COUNT( buffer ), "  %.1f", force );
									draw->DrawStringFcn( p1, buffer, r3_colorWhite, draw->context );
								}
								else if ( draw->drawContactFeatures )
								{
									snprintf( buffer, R3_ARRAY_COUNT( buffer ), "   %#X", mp->featureId );
									draw->DrawStringFcn( p, buffer, r3_colorWhite, draw->context );
								}

								if ( draw->drawGraphColors )
								{
									// graph color
									float pointSize = contact->colorIndex == R3_OVERFLOW_INDEX ? 15.0f : 10.0f;
									draw->DrawPointFcn( p, pointSize, graphColors[contact->colorIndex], draw->context );
									// g_draw.DrawString(point->position, "%d", point->color);
								}
								else if ( mp->persisted == false )
								{
									// Add
									draw->DrawPointFcn( p, 20.0f, addColor, draw->context );
								}
								else if ( mp->separation > speculativeDistance )
								{
									// Speculative
									draw->DrawPointFcn( p, 10.0f, farColor, draw->context );
								}
								else if ( mp->separation > 0.0f )
								{
									// Speculative
									draw->DrawPointFcn( p, 10.0f, speculativeColor, draw->context );
								}
								else
								{
									// Persist
									draw->DrawPointFcn( p, 10.0f, persistColor, draw->context );
								}
							}

							if ( draw->drawContactForces )
							{
								// Hack inv_dt for single step debugging
								float inv_dt = world->inv_dt > 0.0f ? world->inv_dt : 60.0f;
								frictionAnchor = r3MulSV( 1.0f / totalWeight, frictionAnchor );
								r3Pos p1 = r3OffsetPos( contactCenter, frictionAnchor );
								r3Vec3 frictionForce = r3MulSV( 0.5f * inv_dt, manifold->frictionImpulse );
								r3Pos p2 = r3OffsetPos( p1, r3MulSV( draw->forceScale, frictionForce ) );
								draw->DrawSegmentFcn( p1, p2, frictionColor, draw->context );
								draw->DrawPointFcn( p1, 5.0f, frictionColor, draw->context );

								p1 = r3OffsetPos( p1, r3MulSV( 0.05f * lengthScale, normal ) );
								char buffer[32];
								snprintf( buffer, R3_ARRAY_COUNT( buffer ), "%.2f", r3Length( frictionForce ) );
								draw->DrawStringFcn( p1, buffer, r3_colorWhite, draw->context );
							}
						}

						r3SetBit( &world->debugContactSet, contactId );
					}

					contactKey = contact->edges[edgeIndex].nextKey;
				}
			}

			if ( draw->drawIslands )
			{
				int islandId = body->islandId;
				if ( islandId != R3_NULL_INDEX && r3GetBit( &world->debugIslandSet, islandId ) == false )
				{
					r3Island* island = world->islands.data + islandId;
					if ( island->setIndex == R3_NULL_INDEX )
					{
						continue;
					}

					int shapeCount = 0;
					r3AABB aabb = {
						.lowerBound = { FLT_MAX, FLT_MAX, FLT_MAX },
						.upperBound = { -FLT_MAX, -FLT_MAX, -FLT_MAX },
					};

					for ( int b = 0; b < island->bodies.count; ++b )
					{
						int islandBodyId = island->bodies.data[b];
						r3Body* islandBody = r3Array_Get( world->bodies, islandBodyId );
						int shapeId = islandBody->headShapeId;
						while ( shapeId != R3_NULL_INDEX )
						{
							r3Shape* shape = r3Array_Get( world->shapes, shapeId );
							aabb = r3AABB_Union( aabb, world->fatAABBs.data[shapeId] );
							shapeCount += 1;
							shapeId = shape->nextShapeId;
						}
					}

					if ( shapeCount > 0 )
					{
						draw->DrawBoundsFcn( aabb, r3_colorOrangeRed, draw->context );
					}

					r3SetBit( &world->debugIslandSet, islandId );
				}
			}

			// Clear the smallest set bit
			word = word & ( word - 1 );
		}
	}

	char buffer[32] = { 0 };
	float lengthUnits = r3GetLengthUnitsPerMeter();
	r3Vec3 offset = { 0.002f * lengthUnits, 0.002f * lengthUnits, 0.002f * lengthUnits };
	for ( int i = 0; i < world->workerCount; ++i )
	{
		int pointCount = world->taskContexts.data[i].pointCount;
		r3DebugPoint* points = world->taskContexts.data[i].points;
		for ( int j = 0; j < pointCount; ++j )
		{
			r3DebugPoint* point = points + j;
			r3Pos p = point->p;
			draw->DrawPointFcn( p, 5.0f, point->color, draw->context );
			snprintf( buffer, 32, "   %d, %.2f", point->label, point->value );
			r3Pos ps = r3OffsetPos( p, offset );
			draw->DrawStringFcn( ps, buffer, point->color, draw->context );
		}

		int lineCount = world->taskContexts.data[i].lineCount;
		r3DebugLine* lines = world->taskContexts.data[i].lines;
		for ( int j = 0; j < lineCount; ++j )
		{
			r3DebugLine* line = lines + j;
			r3Pos p1 = line->p1;
			r3Pos p2 = line->p2;
			draw->DrawSegmentFcn( p1, p2, line->color, draw->context );
			draw->DrawPointFcn( p1, 10.0f, line->color, draw->context );
			snprintf( buffer, 32, "%d", line->label );
			r3Pos ps = r3OffsetPos( p1, offset );
			draw->DrawStringFcn( ps, buffer, line->color, draw->context );
		}
	}
}

r3AABB r3World_GetBounds( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3AABB){ 0 };
	}

	r3AABB worldBounds = { 0 };
	bool haveBounds = false;

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3DynamicTree* tree = world->broadPhase.trees + i;
		if ( r3DynamicTree_GetProxyCount( tree ) == 0 )
		{
			continue;
		}

		r3AABB bounds = r3DynamicTree_GetRootBounds( world->broadPhase.trees + i );

		if ( haveBounds )
		{
			worldBounds = r3AABB_Union( worldBounds, bounds );
		}
		else
		{
			worldBounds = bounds;
			haveBounds = true;
		}
	}

	return worldBounds;
}

r3BodyEvents r3World_GetBodyEvents( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3BodyEvents){ 0 };
	}

	int count = world->bodyMoveEvents.count;
	r3BodyEvents events = { world->bodyMoveEvents.data, count };
	return events;
}

r3SensorEvents r3World_GetSensorEvents( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3SensorEvents){ 0 };
	}

	// Careful to use previous buffer
	int endEventArrayIndex = 1 - world->endEventArrayIndex;

	int beginCount = world->sensorBeginEvents.count;
	int endCount = world->sensorEndEvents[endEventArrayIndex].count;

	r3SensorEvents events = {
		.beginEvents = world->sensorBeginEvents.data,
		.endEvents = world->sensorEndEvents[endEventArrayIndex].data,
		.beginCount = beginCount,
		.endCount = endCount,
	};
	return events;
}

r3ContactEvents r3World_GetContactEvents( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3ContactEvents){ 0 };
	}

	// Careful to use previous buffer
	int endEventArrayIndex = 1 - world->endEventArrayIndex;

	int beginCount = world->contactBeginEvents.count;
	int endCount = world->contactEndEvents[endEventArrayIndex].count;
	int hitCount = world->contactHitEvents.count;

	r3ContactEvents events = {
		.beginEvents = world->contactBeginEvents.data,
		.endEvents = world->contactEndEvents[endEventArrayIndex].data,
		.hitEvents = world->contactHitEvents.data,
		.beginCount = beginCount,
		.endCount = endCount,
		.hitCount = hitCount,
	};

	return events;
}

r3JointEvents r3World_GetJointEvents( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointEvents){ 0 };
	}

	int count = world->jointEvents.count;
	r3JointEvents events = { world->jointEvents.data, count };
	return events;
}

bool r3World_IsValid( r3WorldId id )
{
	if ( id.index1 < 1 || R3_MAX_WORLDS < id.index1 )
	{
		return false;
	}

	r3World* world = r3_worlds + ( id.index1 - 1 );

	if ( world->worldId != id.index1 - 1 )
	{
		// world is not allocated
		return false;
	}

	return id.generation == world->generation;
}

bool r3Body_IsValid( r3BodyId id )
{
	if ( R3_MAX_WORLDS <= id.world0 )
	{
		// invalid world
		return false;
	}

	r3World* world = r3_worlds + id.world0;
	if ( world->worldId != id.world0 )
	{
		// world is free
		return false;
	}

	if ( id.index1 < 1 || world->bodies.count < id.index1 )
	{
		// invalid index
		return false;
	}

	r3Body* body = world->bodies.data + ( id.index1 - 1 );
	if ( body->setIndex == R3_NULL_INDEX )
	{
		// this was freed
		return false;
	}

	R3_ASSERT( body->localIndex != R3_NULL_INDEX );

	if ( body->generation != id.generation )
	{
		// this id is orphaned
		return false;
	}

	return true;
}

bool r3Shape_IsValid( r3ShapeId id )
{
	if ( R3_MAX_WORLDS <= id.world0 )
	{
		return false;
	}

	r3World* world = r3_worlds + id.world0;
	if ( world->worldId != id.world0 )
	{
		// world is free
		return false;
	}

	int shapeId = id.index1 - 1;
	if ( shapeId < 0 || world->shapes.count <= shapeId )
	{
		return false;
	}

	r3Shape* shape = world->shapes.data + shapeId;
	if ( shape->id == R3_NULL_INDEX )
	{
		// shape is free
		return false;
	}

	R3_ASSERT( shape->id == shapeId );

	return id.generation == shape->generation;
}

bool r3Joint_IsValid( r3JointId id )
{
	if ( R3_MAX_WORLDS <= id.world0 )
	{
		return false;
	}

	r3World* world = r3_worlds + id.world0;
	if ( world->worldId != id.world0 )
	{
		// world is free
		return false;
	}

	int jointId = id.index1 - 1;
	if ( jointId < 0 || world->joints.count <= jointId )
	{
		return false;
	}

	r3Joint* joint = world->joints.data + jointId;
	if ( joint->jointId == R3_NULL_INDEX )
	{
		// joint is free
		return false;
	}

	R3_ASSERT( joint->jointId == jointId );

	return id.generation == joint->generation;
}

bool r3Contact_IsValid( r3ContactId id )
{
	if ( R3_MAX_WORLDS <= id.world0 )
	{
		return false;
	}

	r3World* world = r3_worlds + id.world0;
	if ( world->worldId != id.world0 )
	{
		// world is free
		return false;
	}

	int contactId = id.index1 - 1;
	if ( contactId < 0 || world->contacts.count <= contactId )
	{
		return false;
	}

	r3Contact* contact = world->contacts.data + contactId;
	if ( contact->contactId == R3_NULL_INDEX )
	{
		// contact is free
		return false;
	}

	R3_ASSERT( contact->contactId == contactId );

	return id.generation == contact->generation;
}

void r3World_EnableSleeping( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	if ( flag == world->enableSleep )
	{
		return;
	}

	R3_REC( world, WorldEnableSleeping, worldId, flag );

	world->enableSleep = flag;

	if ( flag == false )
	{
		int setCount = world->solverSets.count;
		for ( int i = r3_firstSleepingSet; i < setCount; ++i )
		{
			r3SolverSet* set = r3Array_Get( world->solverSets, i );
			if ( set->bodySims.count > 0 )
			{
				r3WakeSolverSet( world, i );
			}
		}
	}
}

bool r3World_IsSleepingEnabled( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->enableSleep;
}

void r3World_EnableWarmStarting( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldEnableWarmStarting, worldId, flag );

	world->enableWarmStarting = flag;
}

bool r3World_IsWarmStartingEnabled( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->enableWarmStarting;
}

void r3World_EnableSSE2Fallback( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	world->simdWidth = flag ? 4 : r3GetSIMDWidth();
}

int r3World_GetAwakeBodyCount( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return 0;
	}
	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	return awakeSet->bodySims.count;
}

void r3World_EnableContinuous( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldEnableContinuous, worldId, flag );

	world->enableContinuous = flag;
}

bool r3World_IsContinuousEnabled( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->enableContinuous;
}

void r3World_SetRestitutionThreshold( r3WorldId worldId, float value )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetRestitutionThreshold, worldId, value );

	world->restitutionThreshold = r3ClampFloat( value, 0.0f, FLT_MAX );
}

float r3World_GetRestitutionThreshold( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->restitutionThreshold;
}

void r3World_SetRestitutionIterations( r3WorldId worldId, int iterations )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	iterations = r3ClampInt( iterations, 0, R3_MAX_RESTITUTION_ITERATIONS );
	if ( iterations == world->restitutionIterations )
	{
		return;
	}

	R3_REC( world, WorldSetRestitutionIterations, worldId, iterations );

	world->restitutionIterations = iterations;
}

int r3World_GetRestitutionIterations( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->restitutionIterations;
}

void r3World_EnableRestitutionPropagation( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	if ( flag == world->enableRestitutionPropagation )
	{
		return;
	}

	R3_REC( world, WorldEnableRestitutionPropagation, worldId, flag );

	world->enableRestitutionPropagation = flag;
}

bool r3World_IsRestitutionPropagationEnabled( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->enableRestitutionPropagation;
}

void r3World_SetHitEventThreshold( r3WorldId worldId, float value )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetHitEventThreshold, worldId, value );

	world->hitEventThreshold = r3ClampFloat( value, 0.0f, FLT_MAX );
}

float r3World_GetHitEventThreshold( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->hitEventThreshold;
}

void r3World_SetContactTuning( r3WorldId worldId, float hertz, float dampingRatio, float contactSpeed )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetContactTuning, worldId, hertz, dampingRatio, contactSpeed );

	world->contactHertz = r3ClampFloat( hertz, 0.0f, FLT_MAX );
	world->contactDampingRatio = r3ClampFloat( dampingRatio, 0.0f, FLT_MAX );
	world->contactSpeed = r3ClampFloat( contactSpeed, 0.0f, FLT_MAX );
}

void r3World_SetContactRecycleDistance( r3WorldId worldId, float recycleDistance )
{
	r3World* world = r3GetWorldFromId( worldId );
	R3_ASSERT( world->locked == false );
	if ( world->locked )
	{
		return;
	}

	R3_REC( world, WorldSetContactRecycleDistance, worldId, recycleDistance );

	world->contactRecycleDistance = r3ClampFloat( recycleDistance, 0.0f, FLT_MAX );
}

float r3World_GetContactRecycleDistance( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->contactRecycleDistance;
}

void r3World_SetMaximumLinearSpeed( r3WorldId worldId, float maximumLinearSpeed )
{
	R3_ASSERT( r3IsValidFloat( maximumLinearSpeed ) && maximumLinearSpeed > 0.0f );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetMaximumLinearSpeed, worldId, maximumLinearSpeed );

	world->maxLinearSpeed = maximumLinearSpeed;
	world->automaticLinearSpeedLimit = false;
	r3WorldSyncRelativityState( world, world->speedOfLight );
}

float r3World_GetMaximumLinearSpeed( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->maxLinearSpeed;
}

void r3World_SetRelativityMode( r3WorldId worldId, r3RelativityMode mode )
{
	R3_ASSERT( mode == r3_relativityOff || mode == r3_relativitySpecial );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || r3WorldHasCausalSolver( world ) )
	{
		return;
	}

	R3_ASSERT( world->stepIndex == 0 );

	R3_REC( world, WorldSetRelativityMode, worldId, mode );

	double oldSpeedOfLight =
		world->relativityMode == r3_relativitySpecial ? world->speedOfLight : 0.0;
	world->relativityMode = mode;
	if ( mode == r3_relativitySpecial && world->gravityModel == r3_gravityModelClassical )
	{
		world->gravityModel = r3_gravityModelUniformForce;
	}

	r3UpdateAutomaticLinearSpeedLimit( world );
	if ( mode == r3_relativityOff && oldSpeedOfLight > 0.0 )
	{
		for ( int i = 0; i < world->bodies.count; ++i )
		{
			r3Body* body = world->bodies.data + i;
			if ( body->id != R3_NULL_INDEX )
			{
				r3BodySim* sim = r3GetBodySim( world, body );
				if ( sim->internalEnergy != 0.0 )
				{
					r3RefreshBodyEffectiveMass( world, body, sim );
				}
			}
		}
	}
	else
	{
		r3WorldSyncRelativityState( world, oldSpeedOfLight );
	}
}

r3RelativityMode r3World_GetRelativityMode( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->relativityMode;
}

void r3World_SetGravityModel( r3WorldId worldId, r3GravityModel model )
{
	R3_ASSERT( model == r3_gravityModelDefault || model == r3_gravityModelClassical ||
			   model == r3_gravityModelUniformForce || model == r3_gravityModelOff );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}
	R3_REC( world, WorldSetGravityModel, worldId, model );

	if ( model == r3_gravityModelDefault )
	{
		world->gravityModel = world->relativityMode == r3_relativityOff ? r3_gravityModelClassical
																		: r3_gravityModelUniformForce;
	}
	else
	{
		R3_ASSERT( model != r3_gravityModelClassical || world->relativityMode == r3_relativityOff );
		world->gravityModel = model;
	}
}

r3GravityModel r3World_GetGravityModel( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->gravityModel;
}

void r3World_SetSpeedOfLight( r3WorldId worldId, double speedOfLight )
{
	R3_ASSERT( speedOfLight > 0.0 );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || r3WorldHasCausalSolver( world ) )
	{
		return;
	}

	R3_ASSERT( world->stepIndex == 0 );

	R3_REC( world, WorldSetSpeedOfLight, worldId, speedOfLight );

	double oldSpeedOfLight = world->speedOfLight;
	world->speedOfLight = speedOfLight;
	r3UpdateAutomaticLinearSpeedLimit( world );
	r3WorldSyncRelativityState( world, oldSpeedOfLight );
}

double r3World_GetSpeedOfLight( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->speedOfLight;
}

void r3World_SetMaxGamma( r3WorldId worldId, double maxGamma )
{
	R3_ASSERT( maxGamma >= 1.0 );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}
	R3_REC( world, WorldSetMaxGamma, worldId, maxGamma );

	world->maxGamma = maxGamma;
	r3WorldSyncRelativityState( world, world->speedOfLight );
}

double r3World_GetMaxGamma( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->maxGamma;
}

void r3World_SetContractShapes( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetContractShapes, worldId, flag );
	world->contractShapes = flag;
}

bool r3World_GetContractShapes( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->contractShapes;
}

void r3World_SetEnergyAccounting( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetEnergyAccounting, worldId, flag );
	world->enableEnergyAccounting = flag;
}

bool r3World_GetEnergyAccounting( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->enableEnergyAccounting;
}

bool r3FallbackPairPrecedes( r3ShapeId a, r3ShapeId b, const r3RelativityFallbackEntry* entry )
{
	return entry->shapeIdA.index1 == 0 || a.index1 < entry->shapeIdA.index1 ||
		   ( a.index1 == entry->shapeIdA.index1 && b.index1 < entry->shapeIdB.index1 );
}

void r3ReportShapeFallback( r3RelativityFallbackEntry* entry, uint16_t worldId, const r3Shape* a,
							const r3Shape* b, bool skip )
{
	if ( a->id > b->id )
	{
		R3_SWAP( a, b );
	}
	r3ShapeId idA = { a->id + 1, worldId, a->generation };
	r3ShapeId idB = { b->id + 1, worldId, b->generation };
	if ( r3FallbackPairPrecedes( idA, idB, entry ) )
	{
		entry->shapeIdA = idA;
		entry->shapeIdB = idB;
	}
	entry->skippedCount += skip;
	entry->classicalCount += !skip;
}

r3RelativityFallbackReport r3World_GetRelativityFallbackReport( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	return world != NULL ? world->relativityFallbackReport : (r3RelativityFallbackReport){ 0 };
}

r3EnergyBudget r3World_GetEnergyBudget( r3WorldId worldId )
{
	const r3World* world = r3GetUnlockedWorldFromId( worldId );
	return world != NULL ? world->energyBudget : (r3EnergyBudget){ 0 };
}

r3EnergyAuditV1 r3World_GetEnergyAuditV1( r3WorldId worldId )
{
	const r3World* world = r3GetUnlockedWorldFromId( worldId );
	return world != NULL ? world->energyAudit : (r3EnergyAuditV1){ 0 };
}

void r3World_SetIsotropicInertiaTolerance( r3WorldId worldId, float tolerance )
{
	R3_ASSERT( r3IsValidFloat( tolerance ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldSetIsotropicInertiaTolerance, worldId, tolerance );

	world->isotropicInertiaTolerance = r3ClampFloat( tolerance, 0.0f, 1.0f );
}

float r3World_GetIsotropicInertiaTolerance( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->isotropicInertiaTolerance;
}

r3Profile r3World_GetProfile( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3Profile){ 0 };
	}
	return world->profile;
}

r3Capacity r3World_GetMaxCapacity( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3Capacity){ 0 };
	}
	return world->maxCapacity;
}

void r3World_SetUserData( r3WorldId worldId, void* userData )
{
	r3World* world = r3GetWorldFromId( worldId );
	world->userData = userData;
}

void* r3World_GetUserData( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->userData;
}

void r3World_SetFrictionCallback( r3WorldId worldId, r3FrictionCallback* callback )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	world->frictionCallback = callback != NULL ? callback : r3DefaultFrictionCallback;
}

void r3World_SetRestitutionCallback( r3WorldId worldId, r3RestitutionCallback* callback )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	world->restitutionCallback = callback != NULL ? callback : r3DefaultRestitutionCallback;
}

void r3World_SetWorkerCount( r3WorldId worldId, int count )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	if ( count == world->workerCount )
	{
		return;
	}

	r3DestroyWorkerContexts( world );
	world->workerCount = r3ClampInt( count, 1, R3_MAX_WORKERS );
	r3CreateWorkerContexts( world );
}

int r3World_GetWorkerCount( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return 0;
	}

	return world->workerCount;
}

void r3World_StartRecording( r3WorldId worldId, r3Recording* recording )
{
	// Must be a step boundary, so refuse a locked world
	r3World* world = r3GetUnlockedWorldFromId( worldId );

	if ( world == NULL || r3WorldHasCausalSolver( world ) || recording == NULL || world->recording != NULL )
	{
		return;
	}

	r3StartRecordingIntoBuffer( world, recording );
}

void r3World_StopRecording( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	r3StopRecordingInternal( world );
}

static uint64_t r3GetWorldByteCount( r3World* world, bool log )
{
	uint64_t total = 0;

	// id pools
	int bodyIdBytes = r3GetIdBytes( &world->bodyIdPool );
	int solverSetIdBytes = r3GetIdBytes( &world->solverSetIdPool );
	int jointIdBytes = r3GetIdBytes( &world->jointIdPool );
	int contactIdBytes = r3GetIdBytes( &world->contactIdPool );
	int islandIdBytes = r3GetIdBytes( &world->islandIdPool );
	int shapeIdBytes = r3GetIdBytes( &world->shapeIdPool );
	total += (uint64_t)bodyIdBytes + solverSetIdBytes + jointIdBytes + contactIdBytes + islandIdBytes + shapeIdBytes;

	if ( log )
	{
		r3Log( "id pools" );
		r3Log( "body ids: %d", bodyIdBytes );
		r3Log( "solver set ids: %d", solverSetIdBytes );
		r3Log( "joint ids: %d", jointIdBytes );
		r3Log( "contact ids: %d", contactIdBytes );
		r3Log( "island ids: %d", islandIdBytes );
		r3Log( "shape ids: %d", shapeIdBytes );
	}

	// Islands own per-island body/contact/joint link arrays
	int islandLinkBytes = 0;
	for ( int i = 0; i < world->islands.count; ++i )
	{
		r3Island* island = world->islands.data + i;
		islandLinkBytes += r3Array_ByteCount( island->bodies );
		islandLinkBytes += r3Array_ByteCount( island->contacts );
		islandLinkBytes += r3Array_ByteCount( island->joints );
	}

	// world arrays
	int bodyArrayBytes = r3Array_ByteCount( world->bodies );
	int solverSetArrayBytes = r3Array_ByteCount( world->solverSets );
	int jointArrayBytes = r3Array_ByteCount( world->joints );
	int contactArrayBytes = r3Array_ByteCount( world->contacts );
	int islandArrayBytes = r3Array_ByteCount( world->islands );
	int shapeArrayBytes = r3Array_ByteCount( world->shapes );
	int sensorArrayBytes = r3Array_ByteCount( world->sensors );
	total += (uint64_t)bodyArrayBytes + solverSetArrayBytes + jointArrayBytes + contactArrayBytes + islandArrayBytes +
			 islandLinkBytes + shapeArrayBytes + sensorArrayBytes;

	if ( log )
	{
		r3Log( "world arrays" );
		r3Log( "bodies: %d", bodyArrayBytes );
		r3Log( "solver sets: %d", solverSetArrayBytes );
		r3Log( "joints: %d", jointArrayBytes );
		r3Log( "contacts: %d", contactArrayBytes );
		r3Log( "islands: %d", islandArrayBytes );
		r3Log( "island links: %d", islandLinkBytes );
		r3Log( "shapes: %d", shapeArrayBytes );
		r3Log( "sensors: %d", sensorArrayBytes );
	}

	// Sensors own overlap tracking arrays. The sensor array is dense.
	int sensorOverlapBytes = 0;
	for ( int i = 0; i < world->sensors.count; ++i )
	{
		r3Sensor* sensor = world->sensors.data + i;
		sensorOverlapBytes += r3Array_ByteCount( sensor->hits );
		sensorOverlapBytes += r3Array_ByteCount( sensor->overlaps1 );
		sensorOverlapBytes += r3Array_ByteCount( sensor->overlaps2 );
	}
	total += sensorOverlapBytes;

	if ( log )
	{
		r3Log( "owned arrays" );
		r3Log( "sensor overlaps: %d", sensorOverlapBytes );
	}

	// Shared hull database. The map owns a combined bucket and metadata allocation
	// plus the small map struct. Each stored key is an owned clone sized by byteCount.
	r3HullMap* hullDatabase = world->hullDatabase;
	int hullCount = (int)r3HullMap_size( hullDatabase );
	int hullBucketCount = (int)r3HullMap_bucket_count( hullDatabase );
	uint64_t hullMapBytes = r3HullMapByteCount( hullDatabase );
	uint64_t hullDataBytes = 0;
	for ( r3HullMap_itr itr = r3HullMap_first( hullDatabase ); r3HullMap_is_end( itr ) == false; itr = r3HullMap_next( itr ) )
	{
		hullDataBytes += itr.data->key->byteCount;
	}
	total += hullMapBytes + hullDataBytes;

	if ( log )
	{
		r3Log( "hulls" );
		r3Log( "database: %d (%d, %d)", (int)hullMapBytes, hullCount, hullBucketCount );
		r3Log( "hull data: %d", (int)hullDataBytes );
	}

	// broad-phase
	int staticTreeBytes = r3DynamicTree_GetByteCount( world->broadPhase.trees + r3_staticBody );
	int kinematicTreeBytes = r3DynamicTree_GetByteCount( world->broadPhase.trees + r3_kinematicBody );
	int dynamicTreeBytes = r3DynamicTree_GetByteCount( world->broadPhase.trees + r3_dynamicBody );
	r3HashSet* pairSet = &world->broadPhase.pairSet;
	int pairSetBytes = r3GetHashSetBytes( pairSet );
	total += (uint64_t)staticTreeBytes + kinematicTreeBytes + dynamicTreeBytes + pairSetBytes;

	if ( log )
	{
		r3Log( "broad-phase" );
		r3Log( "static tree: %d", staticTreeBytes );
		r3Log( "kinematic tree: %d", kinematicTreeBytes );
		r3Log( "dynamic tree: %d", dynamicTreeBytes );
		r3Log( "pairSet: %d (%d, %d)", pairSetBytes, pairSet->count, pairSet->capacity );
	}

	// Manifold block allocators, one per manifold point count
	int manifoldArrayBytes = r3Array_ByteCount( world->manifoldAllocators );
	int manifoldBlockBytes = 0;
	for ( int i = 0; i < world->manifoldAllocators.count; ++i )
	{
		r3BlockAllocator* allocator = world->manifoldAllocators.data + i;
		manifoldBlockBytes += r3Array_ByteCount( allocator->blocks );
		manifoldBlockBytes += allocator->blocks.count * R3_BLOCK_SIZE * allocator->elementSize;
	}
	total += (uint64_t)manifoldArrayBytes + manifoldBlockBytes;

	if ( log )
	{
		r3Log( "manifold allocators" );
		r3Log( "allocator array: %d", manifoldArrayBytes );
		r3Log( "blocks: %d", manifoldBlockBytes );
	}

	// solver sets
	int bodySimCapacity = 0;
	int bodyStateCapacity = 0;
	int jointSimCapacity = 0;
	int contactIndexCapacity = 0;
	int islandSimCapacity = 0;
	int solverSetCapacity = world->solverSets.count;
	for ( int i = 0; i < solverSetCapacity; ++i )
	{
		r3SolverSet* set = world->solverSets.data + i;
		if ( set->setIndex == R3_NULL_INDEX )
		{
			continue;
		}

		bodySimCapacity += set->bodySims.capacity;
		bodyStateCapacity += set->bodyStates.capacity;
		jointSimCapacity += set->jointSims.capacity;
		contactIndexCapacity += set->contactIndices.capacity;
		islandSimCapacity += set->islandSims.capacity;
	}

	int setBodySimBytes = bodySimCapacity * (int)sizeof( r3BodySim );
	int setBodyStateBytes = bodyStateCapacity * (int)sizeof( r3BodyState );
	int setJointSimBytes = jointSimCapacity * (int)sizeof( r3JointSim );
	int setContactSimBytes = contactIndexCapacity * (int)sizeof( int );
	int setIslandSimBytes = islandSimCapacity * (int)sizeof( r3IslandSim );
	total += (uint64_t)setBodySimBytes + setBodyStateBytes + setJointSimBytes + setContactSimBytes + setIslandSimBytes;

	if ( log )
	{
		r3Log( "solver sets" );
		r3Log( "body sim: %d", setBodySimBytes );
		r3Log( "body state: %d", setBodyStateBytes );
		r3Log( "joint sim: %d", setJointSimBytes );
		r3Log( "contact sim: %d", setContactSimBytes );
		r3Log( "island sim: %d", setIslandSimBytes );
	}

	// constraint graph
	int bodyBitSetBytes = 0;
	int graphContactBytes = 0;
	int graphJointSimBytes = 0;
	for ( int i = 0; i < R3_GRAPH_COLOR_COUNT; ++i )
	{
		r3GraphColor* c = world->constraintGraph.colors + i;
		bodyBitSetBytes += r3GetBitSetBytes( &c->bodySet );
		graphContactBytes += r3Array_ByteCount( c->convexContacts ) + r3Array_ByteCount( c->contacts );
		graphJointSimBytes += r3Array_ByteCount( c->jointSims );
	}
	total += (uint64_t)bodyBitSetBytes + graphJointSimBytes + graphContactBytes;

	if ( log )
	{
		r3Log( "constraint graph" );
		r3Log( "body bit sets: %d", bodyBitSetBytes );
		r3Log( "joint sim: %d", graphJointSimBytes );
		r3Log( "contact sim: %d", graphContactBytes );
	}

	// Per worker task storage and its bit sets
	int taskContextBytes = r3Array_ByteCount( world->taskContexts );
	for ( int i = 0; i < world->taskContexts.count; ++i )
	{
		r3TaskContext* taskContext = world->taskContexts.data + i;
		taskContextBytes += r3Array_ByteCount( taskContext->sensorHits );
		taskContextBytes += r3Array_ByteCount( taskContext->pairKeys );
		taskContextBytes += r3GetBitSetBytes( &taskContext->contactStateBitSet );
		taskContextBytes += r3GetBitSetBytes( &taskContext->jointStateBitSet );
		taskContextBytes += r3GetBitSetBytes( &taskContext->hitEventBitSet );
		taskContextBytes += r3GetBitSetBytes( &taskContext->awakeIslandBitSet );
	}

	int sensorTaskContextBytes = r3Array_ByteCount( world->sensorTaskContexts );
	for ( int i = 0; i < world->sensorTaskContexts.count; ++i )
	{
		r3SensorTaskContext* taskContext = world->sensorTaskContexts.data + i;
		sensorTaskContextBytes += r3GetBitSetBytes( &taskContext->eventBits );
	}
	total += (uint64_t)taskContextBytes + sensorTaskContextBytes;

	if ( log )
	{
		r3Log( "task contexts" );
		r3Log( "worker: %d", taskContextBytes );
		r3Log( "sensor: %d", sensorTaskContextBytes );
	}

	// Double buffered event arrays
	int eventBytes = 0;
	eventBytes += r3Array_ByteCount( world->bodyMoveEvents );
	eventBytes += r3Array_ByteCount( world->sensorBeginEvents );
	eventBytes += r3Array_ByteCount( world->contactBeginEvents );
	eventBytes += r3Array_ByteCount( world->sensorEndEvents[0] );
	eventBytes += r3Array_ByteCount( world->sensorEndEvents[1] );
	eventBytes += r3Array_ByteCount( world->contactEndEvents[0] );
	eventBytes += r3Array_ByteCount( world->contactEndEvents[1] );
	eventBytes += r3Array_ByteCount( world->contactHitEvents );
	eventBytes += r3Array_ByteCount( world->jointEvents );
	total += eventBytes;

	if ( log )
	{
		r3Log( "events: %d", eventBytes );
	}

	// Debug draw bit sets
	int debugBytes = 0;
	debugBytes += r3GetBitSetBytes( &world->debugBodySet );
	debugBytes += r3GetBitSetBytes( &world->debugJointSet );
	debugBytes += r3GetBitSetBytes( &world->debugContactSet );
	debugBytes += r3GetBitSetBytes( &world->debugIslandSet );
	total += debugBytes;

	if ( log )
	{
		r3Log( "debug draw: %d", debugBytes );
	}

	// stack allocator
	total += world->stack.capacity;

	if ( log )
	{
		r3Log( "stack allocator: %d", world->stack.capacity );
		r3Log( "total: %u KB", (uint32_t)( total / 1024 ) );
	}

	return total;
}

void r3World_DumpMemoryStats( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	r3GetWorldByteCount( world, true );
}

r3Counters r3World_GetCounters( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3Counters){ 0 };
	}

	r3Counters s = { 0 };
	s.bodyCount = r3GetIdCount( &world->bodyIdPool );
	s.shapeCount = r3GetIdCount( &world->shapeIdPool );
	s.contactCount = r3GetIdCount( &world->contactIdPool );
	s.jointCount = r3GetIdCount( &world->jointIdPool );
	s.islandCount = r3GetIdCount( &world->islandIdPool );

	r3DynamicTree* staticTree = world->broadPhase.trees + r3_staticBody;
	s.staticTreeHeight = r3DynamicTree_GetHeight( staticTree );

	r3DynamicTree* dynamicTree = world->broadPhase.trees + r3_dynamicBody;
	r3DynamicTree* kinematicTree = world->broadPhase.trees + r3_kinematicBody;
	s.treeHeight = r3MaxInt( r3DynamicTree_GetHeight( dynamicTree ), r3DynamicTree_GetHeight( kinematicTree ) );

	s.satCallCount = world->satCallCount;
	s.satCacheHitCount = world->satCacheHitCount;
	memcpy( s.manifoldCounts, world->manifoldCounts, R3_CONTACT_MANIFOLD_COUNT_BUCKETS * sizeof( int ) );
	s.stackUsed = world->stack.maxAllocation;
	s.byteCount = (int64_t)r3GetWorldByteCount( world, false );
	s.taskCount = world->taskCount;

	_Static_assert( R3_GRAPH_COLOR_COUNT == sizeof( s.colorCounts ) / sizeof( s.colorCounts[0] ), "colorCounts size mismatch" );

	s.awakeContactCount = 0;
	for ( int i = 0; i < R3_GRAPH_COLOR_COUNT; ++i )
	{
		r3GraphColor* color = world->constraintGraph.colors + i;
		int colorContactCount = color->convexContacts.count + color->contacts.count;
		s.colorCounts[i] = colorContactCount + color->jointSims.count;
		s.awakeContactCount += colorContactCount;
	}
	s.awakeContactCount += world->solverSets.data[r3_awakeSet].contactIndices.count;

	s.recycledContactCount = 0;
	s.arenaCapacity = 0;
	s.distanceIterations = 0;
	s.pushBackIterations = 0;
	s.rootIterations = 0;
	for ( int i = 0; i < world->workerCount; ++i )
	{
		s.recycledContactCount += world->taskContexts.data[i].recycledContactCount;

		s.distanceIterations = r3MaxInt( s.distanceIterations, world->taskContexts.data[i].distanceIterations );
		s.pushBackIterations = r3MaxInt( s.pushBackIterations, world->taskContexts.data[i].pushBackIterations );
		s.rootIterations = r3MaxInt( s.rootIterations, world->taskContexts.data[i].rootIterations );

		int peak = world->taskContexts.data[i].arena.shared->peakDemand;
		if ( peak > s.arenaCapacity )
		{
			s.arenaCapacity = peak;
		}
	}

	return s;
}

typedef struct WorldQueryContext
{
	r3World* world;
	r3OverlapResultFcn* fcn;
	r3QueryFilter filter;
	void* userContext;
	bool stopped;
} WorldQueryContext;

static bool TreeQueryCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldQueryContext* worldContext = (WorldQueryContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );

	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return true;
	}

	r3ShapeId id = { shapeId + 1, world->worldId, shape->generation };
	worldContext->stopped = !worldContext->fcn( id, worldContext->userContext );
	return !worldContext->stopped;
}

r3TreeStats r3World_OverlapAABB( r3WorldId worldId, r3AABB aabb, r3QueryFilter filter, r3OverlapResultFcn* fcn, void* context )
{
	r3TreeStats treeStats = { 0 };

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return treeStats;
	}

	R3_ASSERT( r3IsValidAABB( aabb ) );

	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.overlapFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_AABB( &recWriter.buf, aabb );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecOverlapTrampoline;
		context = &recWriter;
	}

	WorldQueryContext worldContext = { world, fcn, filter, context, false };

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3TreeStats treeResult =
			r3DynamicTree_Query( world->broadPhase.trees + i, aabb, filter.maskBits, false, TreeQueryCallback, &worldContext );

		treeStats.nodeVisits += treeResult.nodeVisits;
		treeStats.leafVisits += treeResult.leafVisits;
		if ( worldContext.stopped && !world->replayLegacyQueryTermination )
		{
			break;
		}
	}

	if ( world->recording != NULL )
	{
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecW_TREESTATS( &recWriter.buf, treeStats );
		r3RecQueryCommit( world->recording, r3_recOpQueryOverlapAABB, &recWriter );
	}

	return treeStats;
}

typedef struct WorldOverlapContext
{
	r3World* world;
	r3OverlapResultFcn* fcn;
	r3QueryFilter filter;
	r3ShapeProxy proxy;
	r3Pos origin;
	void* userContext;
	bool stopped;
} WorldOverlapContext;

static bool r3TreeOverlapCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldOverlapContext* worldContext = (WorldOverlapContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );

	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return true;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	bool overlapping = r3OverlapBodyShape( world, body, sim, shape, NULL, worldContext->origin,
										   &worldContext->proxy );
	if ( overlapping == false )
	{
		return true;
	}

	r3ShapeId id = { shape->id + 1, world->worldId, shape->generation };
	worldContext->stopped = !worldContext->fcn( id, worldContext->userContext );
	return !worldContext->stopped;
}

r3TreeStats r3World_OverlapShape( r3WorldId worldId, r3Pos origin, const r3ShapeProxy* proxy, r3QueryFilter filter,
								  r3OverlapResultFcn* fcn, void* context )
{
	r3TreeStats treeStats = { 0 };

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return treeStats;
	}

	R3_ASSERT( r3IsValidPosition( origin ) );

	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.overlapFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_SHAPEPROXY( &recWriter.buf, *proxy );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecOverlapTrampoline;
		context = &recWriter;
	}

	// Bound the proxy in origin relative space then lift to a conservative world float box
	r3AABB aabb = r3OffsetAABB( r3MakeAABB( proxy->points, proxy->count, proxy->radius ), origin );
	WorldOverlapContext worldContext = {
		world, fcn, filter, *proxy, origin, context, false,
	};

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3TreeStats treeResult = r3DynamicTree_Query( world->broadPhase.trees + i, aabb, filter.maskBits, false,
													  r3TreeOverlapCallback, &worldContext );

		treeStats.nodeVisits += treeResult.nodeVisits;
		treeStats.leafVisits += treeResult.leafVisits;
		if ( worldContext.stopped && !world->replayLegacyQueryTermination )
		{
			break;
		}
	}

	if ( world->recording != NULL )
	{
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecW_TREESTATS( &recWriter.buf, treeStats );
		r3RecQueryCommit( world->recording, r3_recOpQueryOverlapShape, &recWriter );
	}

	return treeStats;
}

typedef struct WorldMoverContext
{
	r3World* world;
	r3PlaneResultFcn* fcn;
	r3QueryFilter filter;
	r3Capsule mover;
	r3Pos origin;
	void* userContext;
	bool stopped;
} WorldMoverContext;

static bool TreeCollideCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldMoverContext* worldContext = (WorldMoverContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );

	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return true;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	r3PlaneResult buffer[64];
	int count = r3CollideMoverBodyShape( buffer, 64, world, body, sim, shape, NULL,
										 worldContext->origin, &worldContext->mover );

	if ( count > 0 )
	{
		r3ShapeId id = { shape->id + 1, world->worldId, shape->generation };
		worldContext->stopped = !worldContext->fcn( id, buffer, count, worldContext->userContext );
		return !worldContext->stopped;
	}

	return true;
}

// It is tempting to use a shape proxy for the mover, but this makes handling deep overlap difficult and the generality may
// not be worth it.
void r3World_CollideMover( r3WorldId worldId, r3Pos origin, const r3Capsule* mover, r3QueryFilter filter, r3PlaneResultFcn* fcn,
						   void* context )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_ASSERT( r3IsValidPosition( origin ) );

	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.planeFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_CAPSULE( &recWriter.buf, *mover );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecPlaneTrampoline;
		context = &recWriter;
	}

	r3Vec3 r = { mover->radius, mover->radius, mover->radius };

	r3AABB relBox;
	relBox.lowerBound = r3Sub( r3Min( mover->center1, mover->center2 ), r );
	relBox.upperBound = r3Add( r3Max( mover->center1, mover->center2 ), r );
	r3AABB aabb = r3OffsetAABB( relBox, origin );

	WorldMoverContext worldContext = {
		world, fcn, filter, *mover, origin, context, false,
	};

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3DynamicTree_Query( world->broadPhase.trees + i, aabb, filter.maskBits, false, TreeCollideCallback, &worldContext );
		if ( worldContext.stopped && !world->replayLegacyQueryTermination )
		{
			break;
		}
	}

	if ( world->recording != NULL )
	{
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecQueryCommit( world->recording, r3_recOpQueryCollideMover, &recWriter );
	}
}

typedef struct WorldRayCastContext
{
	r3World* world;
	r3CastResultFcn* fcn;
	r3QueryFilter filter;
	float fraction;
	r3Pos origin;
	void* userContext;
} WorldRayCastContext;

static float RayCastCallback( const r3RayCastInput* input, int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldRayCastContext* worldContext = (WorldRayCastContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );
	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return input->maxFraction;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );
	r3WorldCastOutput output =
		r3RayCastBodyShape( world, body, sim, shape, NULL, worldContext->origin, input->translation,
							input->maxFraction );

	if ( output.hit )
	{
		R3_ASSERT( output.fraction <= input->maxFraction );

		r3ShapeId id = { shapeId + 1, world->worldId, shape->generation };
		r3Pos point = output.point;
		int materialIndex = r3ClampInt( output.materialIndex, 0, shape->materialCount - 1 );
		uint64_t userMaterialId = r3GetShapeMaterials( shape )[materialIndex].userMaterialId;

		int triangleIndex = output.triangleIndex;
		int childIndex = output.childIndex;
		float fraction = worldContext->fcn( id, point, output.normal, output.fraction, userMaterialId, triangleIndex, childIndex,
											worldContext->userContext );

		// The user may return -1 to skip this shape
		if ( 0.0f <= fraction && fraction <= input->maxFraction )
		{
			worldContext->fraction = fraction;
		}

		return fraction;
	}

	return input->maxFraction;
}

static r3TreeStats r3CastRayAgainstTree( const r3DynamicTree* tree, const r3RayCastInput* input,
										 WorldRayCastContext* context )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	if ( context->world->relativityMode == r3_relativitySpecial )
	{
		return r3DynamicTree_RayCastWorld( tree, input, context->origin, context->filter.maskBits,
										   RayCastCallback, context );
	}
#endif
	return r3DynamicTree_RayCast( tree, input, context->filter.maskBits, false, RayCastCallback,
								  context );
}

r3TreeStats r3World_CastRay( r3WorldId worldId, r3Pos origin, r3Vec3 translation, r3QueryFilter filter, r3CastResultFcn* fcn,
							 void* context )
{
	r3TreeStats treeStats = { 0 };

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return treeStats;
	}

	R3_ASSERT( r3IsValidPosition( origin ) );
	R3_ASSERT( r3IsValidVec3( translation ) );

	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.castFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_VEC3( &recWriter.buf, translation );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecCastTrampoline;
		context = &recWriter;
	}

	// The precise origin lives in the context for SR tree traversal and for the shape query.
	r3RayCastInput input = { r3ToVec3( origin ), translation, 1.0f };

	WorldRayCastContext worldContext = { world, fcn, filter, 1.0f, origin, context };

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3TreeStats treeResult =
			r3CastRayAgainstTree( world->broadPhase.trees + i, &input, &worldContext );
		treeStats.nodeVisits += treeResult.nodeVisits;
		treeStats.leafVisits += treeResult.leafVisits;

		if ( worldContext.fraction == 0.0f )
		{
			break;
		}

		input.maxFraction = worldContext.fraction;
	}

	if ( world->recording != NULL )
	{
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecW_TREESTATS( &recWriter.buf, treeStats );
		r3RecQueryCommit( world->recording, r3_recOpQueryCastRay, &recWriter );
	}

	return treeStats;
}

// This callback finds the closest hit. This is the most common callback used in games.
static float r3RayCastClosestFcn( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId,
								  int triangleIndex, int childIndex, void* context )
{
	// Ignore initial overlap
	if ( fraction == 0.0f )
	{
		return -1.0f;
	}

	r3RayResult* rayResult = (r3RayResult*)context;
	rayResult->shapeId = shapeId;
	rayResult->point = point;
	rayResult->normal = normal;
	rayResult->fraction = fraction;
	rayResult->userMaterialId = userMaterialId;
	rayResult->triangleIndex = triangleIndex;
	rayResult->childIndex = childIndex;
	rayResult->hit = true;
	return fraction;
}

r3RayResult r3World_CastRayClosest( r3WorldId worldId, r3Pos origin, r3Vec3 translation, r3QueryFilter filter )
{
	r3RayResult result = { 0 };

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return result;
	}

	R3_ASSERT( r3IsValidPosition( origin ) );
	R3_ASSERT( r3IsValidVec3( translation ) );

	// The precise origin lives in the context for SR tree traversal and for the shape query.
	r3RayCastInput input = { r3ToVec3( origin ), translation, 1.0f };
	WorldRayCastContext worldContext = {
		.world = world,
		.fcn = r3RayCastClosestFcn,
		.filter = filter,
		.fraction = 1.0f,
		.origin = origin,
		.userContext = &result,
	};

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3TreeStats treeResult =
			r3CastRayAgainstTree( world->broadPhase.trees + i, &input, &worldContext );
		result.nodeVisits += treeResult.nodeVisits;
		result.leafVisits += treeResult.leafVisits;

		if ( worldContext.fraction == 0.0f )
		{
			break;
		}

		input.maxFraction = worldContext.fraction;
	}

	// Closed query, no user callback: record the inputs and the single result for the replay compare.
	if ( world->recording != NULL )
	{
		r3RecQueryWriter recWriter = { 0 };
		r3RecQueryBegin( &recWriter, NULL, filter.id, filter.name );
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_VEC3( &recWriter.buf, translation );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		r3RecW_RAYRESULT( &recWriter.buf, result );
		r3RecQueryCommit( world->recording, r3_recOpQueryCastRayClosest, &recWriter );
	}

	return result;
}

typedef struct WorldShapeCastContext
{
	r3World* world;
	r3CastResultFcn* fcn;
	r3QueryFilter filter;
	float fraction;
	r3Pos origin;
	// origin relative input
	r3ShapeCastInput input;
	void* userContext;
} WorldShapeCastContext;

static float r3ShapeCastCallback( const r3BoxCastInput* input, int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldShapeCastContext* worldContext = (WorldShapeCastContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );
	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return input->maxFraction;
	}

	// Rebuild from the origin relative input, taking only the advancing fraction from the tree.
	// The tree box is world float and would lose the cast far from the origin.
	r3ShapeCastInput localInput = worldContext->input;
	localInput.maxFraction = input->maxFraction;

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	r3WorldCastOutput output =
		r3CastBodyShape( world, body, sim, shape, NULL, worldContext->origin, &localInput );

	if ( output.hit )
	{
		r3ShapeId id = { shapeId + 1, world->worldId, shape->generation };
		int materialIndex = r3ClampInt( output.materialIndex, 0, shape->materialCount - 1 );
		uint64_t userMaterialId = r3GetShapeMaterials( shape )[materialIndex].userMaterialId;

		int triangleIndex = output.triangleIndex;
		int childIndex = output.childIndex;
		float fraction =
			worldContext->fcn( id, output.point, output.normal, output.fraction, userMaterialId,
							   triangleIndex, childIndex, worldContext->userContext );

		// The user may return -1 to skip this shape
		if ( 0.0f <= fraction && fraction <= input->maxFraction )
		{
			worldContext->fraction = fraction;
		}

		return fraction;
	}

	return input->maxFraction;
}

static r3TreeStats r3CastBoxAgainstTree( const r3World* world, const r3DynamicTree* tree,
										 const r3BoxCastInput* input, r3Pos origin,
										 uint64_t maskBits, r3TreeBoxCastCallbackFcn* callback,
										 void* context )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	if ( world->relativityMode == r3_relativitySpecial )
	{
		return r3DynamicTree_BoxCastWorld( tree, input, origin, maskBits, callback, context );
	}
#else
	R3_UNUSED( world );
#endif
	r3BoxCastInput worldInput = *input;
	worldInput.box = r3OffsetAABB( input->box, origin );
	return r3DynamicTree_BoxCast( tree, &worldInput, maskBits, false, callback, context );
}

r3TreeStats r3World_CastShape( r3WorldId worldId, r3Pos origin, const r3ShapeProxy* proxy, r3Vec3 translation,
							   r3QueryFilter filter, r3CastResultFcn* fcn, void* context )
{
	r3TreeStats treeStats = { 0 };

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return treeStats;
	}

	R3_ASSERT( r3IsValidPosition( origin ) );
	R3_ASSERT( r3IsValidVec3( translation ) );

	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.castFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_SHAPEPROXY( &recWriter.buf, *proxy );
		r3RecW_VEC3( &recWriter.buf, translation );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecCastTrampoline;
		context = &recWriter;
	}

	WorldShapeCastContext worldContext = { 0 };
	worldContext.world = world;
	worldContext.fcn = fcn;
	worldContext.filter = filter;
	worldContext.fraction = 1.0f;
	worldContext.origin = origin;
	worldContext.input.proxy = *proxy;
	worldContext.input.translation = translation;
	worldContext.input.maxFraction = 1.0f;
	worldContext.input.canEncroach = false;
	worldContext.userContext = context;

	// Carry a local box and origin separately for the precise SR sweep.
	r3AABB localBox = r3MakeAABB( proxy->points, proxy->count, proxy->radius );
	r3BoxCastInput treeInput = { localBox, translation, 1.0f };

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3TreeStats treeResult =
			r3CastBoxAgainstTree( world, world->broadPhase.trees + i, &treeInput, origin,
								  filter.maskBits, r3ShapeCastCallback, &worldContext );
		treeStats.nodeVisits += treeResult.nodeVisits;
		treeStats.leafVisits += treeResult.leafVisits;

		if ( worldContext.fraction == 0.0f )
		{
			break;
		}

		treeInput.maxFraction = worldContext.fraction;
	}

	if ( world->recording != NULL )
	{
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecW_TREESTATS( &recWriter.buf, treeStats );
		r3RecQueryCommit( world->recording, r3_recOpQueryCastShape, &recWriter );
	}

	return treeStats;
}

typedef struct WorldMoverCastContext
{
	r3World* world;
	r3MoverFilterFcn* fcn;
	r3QueryFilter filter;
	float fraction;
	r3Pos origin;
	// origin relative input
	r3ShapeCastInput input;
	void* userContext;
} WorldMoverCastContext;

static float MoverCastCallback( const r3BoxCastInput* input, int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	WorldMoverCastContext* worldContext = (WorldMoverCastContext*)context;
	r3World* world = worldContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );
	r3Filter shapeFilter = shape->filter;
	r3QueryFilter queryFilter = worldContext->filter;

	if ( r3ShouldQueryCollide( &shapeFilter, &queryFilter ) == false )
	{
		return worldContext->fraction;
	}

	if ( worldContext->fcn != NULL )
	{
		r3ShapeId id = { shapeId + 1, world->worldId, shape->generation };
		bool shouldCollide = worldContext->fcn( id, worldContext->userContext );
		if ( shouldCollide == false )
		{
			return worldContext->fraction;
		}
	}

	// Rebuild from the origin relative input, taking only the advancing fraction from the tree
	r3ShapeCastInput localInput = worldContext->input;
	localInput.maxFraction = input->maxFraction;

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	r3WorldCastOutput output =
		r3CastBodyShape( world, body, sim, shape, NULL, worldContext->origin, &localInput );
	if ( !output.hit || output.fraction == 0.0f )
	{
		// Ignore overlapping shapes
		return worldContext->fraction;
	}

	worldContext->fraction = output.fraction;
	return output.fraction;
}

float r3World_CastMover( r3WorldId worldId, r3Pos origin, const r3Capsule* mover, r3Vec3 translation, r3QueryFilter filter,
						 r3MoverFilterFcn* fcn, void* context )
{
	R3_ASSERT( r3IsValidPosition( origin ) );
	R3_ASSERT( r3IsValidVec3( translation ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return 1.0f;
	}

	// The mover filter is a per-shape bool(shapeId, ctx) decision, the same shape as an overlap
	// callback, so the overlap trampoline captures it. Installing it even when the user passed no
	// filter records an accept-all stream that replays identically.
	r3RecQueryWriter recWriter = { 0 };
	if ( world->recording != NULL )
	{
		r3RecQueryBegin( &recWriter, context, filter.id, filter.name );
		recWriter.userFcn.moverFilterFcn = fcn;
		r3RecW_WORLDID( &recWriter.buf, worldId );
		r3RecW_POSITION( &recWriter.buf, origin );
		r3RecW_CAPSULE( &recWriter.buf, *mover );
		r3RecW_VEC3( &recWriter.buf, translation );
		r3RecW_QUERYFILTER( &recWriter.buf, filter );
		recWriter.countOffset = r3RecReserveU32( &recWriter.buf );
		fcn = r3RecOverlapTrampoline;
		context = &recWriter;
	}

	WorldMoverCastContext worldContext = {
		.world = world,
		.fcn = fcn,
		.filter = filter,
		.fraction = 1.0f,
		.origin = origin,
		.userContext = context,
	};
	worldContext.input.proxy = (r3ShapeProxy){ &mover->center1, 2, mover->radius };
	worldContext.input.translation = translation;
	worldContext.input.maxFraction = 1.0f;
	worldContext.input.canEncroach = mover->radius > 0.0f;

	// Keep the capsule bounds relative to the origin until traversal.
	r3Vec3 centers[2] = { mover->center1, mover->center2 };
	r3BoxCastInput treeInput = { r3MakeAABB( centers, 2, mover->radius ), translation, 1.0f };

	for ( int i = 0; i < r3_bodyTypeCount; ++i )
	{
		r3CastBoxAgainstTree( world, world->broadPhase.trees + i, &treeInput, origin,
							  filter.maskBits, MoverCastCallback, &worldContext );

		if ( worldContext.fraction == 0.0f )
		{
			break;
		}

		treeInput.maxFraction = worldContext.fraction;
	}

	if ( world->recording != NULL )
	{
		// The mover filter type aliases the overlap trampoline, so the user fcn lands in the same
		// union slot. Backpatch the accept count, then record the returned fraction as the tail.
		r3RecPatchU32( &recWriter.buf, recWriter.countOffset, recWriter.hitCount );
		r3RecW_F32( &recWriter.buf, worldContext.fraction );
		r3RecQueryCommit( world->recording, r3_recOpQueryCastMover, &recWriter );
	}

	return worldContext.fraction;
}

void r3World_SetCustomFilterCallback( r3WorldId worldId, r3CustomFilterFcn* fcn, void* context )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}
	world->customFilterFcn = fcn;
	world->customFilterContext = context;
}

void r3World_SetPreSolveCallback( r3WorldId worldId, r3PreSolveFcn* fcn, void* context )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}
	world->preSolveFcn = fcn;
	world->preSolveContext = context;
}

void r3World_SetGravity( r3WorldId worldId, r3Vec3 gravity )
{
	r3World* world = r3GetWorldFromId( worldId );

	R3_REC( world, WorldSetGravity, worldId, gravity );

	world->gravity = gravity;
}

r3Vec3 r3World_GetGravity( r3WorldId worldId )
{
	r3World* world = r3GetWorldFromId( worldId );
	return world->gravity;
}

typedef struct ExplosionContext
{
	r3World* world;
	r3Pos position;
	float radius;
	float falloff;
	float impulsePerArea;
} ExplosionContext;

static bool ExplosionCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;
	ExplosionContext* explosionContext = (ExplosionContext*)context;
	r3World* world = explosionContext->world;

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );
	if ( shape->explosionScale == 0.0f )
	{
		return true;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	R3_ASSERT( body->type == r3_dynamicBody );

	r3WorldTransform xf = r3GetBodyTransformQuick( world, body );

	// Re-center the explosion into the shape local frame so distance and direction stay precise
	// far from the origin. Everything below runs in that near-origin frame.
	r3Vec3 localPosition = r3InvTransformWorldPoint( xf, explosionContext->position );

	r3DistanceInput input;
	input.proxyA = r3MakeShapeProxy( shape );
	input.proxyB = (r3ShapeProxy){ &localPosition, 1, 0.0f };
	input.transform = r3Transform_identity;
	input.useRadii = true;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

	float radius = explosionContext->radius;
	float falloff = explosionContext->falloff;
	if ( output.distance > radius + falloff )
	{
		return true;
	}

	r3WakeBody( world, body );

	if ( body->setIndex != r3_awakeSet )
	{
		return true;
	}

	// Witness point is already in the body local query frame
	r3Vec3 closestPoint = output.pointA;
	if ( output.distance == 0.0f )
	{
		closestPoint = r3GetShapeCentroid( shape );
	}

	r3Vec3 direction = r3Sub( closestPoint, localPosition );
	if ( r3LengthSquared( direction ) > 100.0f * FLT_EPSILON * FLT_EPSILON )
	{
		direction = r3Normalize( direction );
	}
	else
	{
		direction = (r3Vec3){ 1.0f, 0.0f, 0.0f };
	}

	float area = r3GetShapeProjectedArea( shape, direction );
	float scale = 1.0f;
	if ( output.distance > radius && falloff > 0.0f )
	{
		scale = r3ClampFloat( ( radius + falloff - output.distance ) / falloff, 0.0f, 1.0f );
	}

	float magnitude = explosionContext->impulsePerArea * area * scale * shape->explosionScale;
	r3Vec3 impulse = r3MulSV( magnitude, r3RotateVector( xf.q, direction ) );

	int localIndex = body->localIndex;
	r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
	r3BodyState* state = r3Array_Get( set->bodyStates, localIndex );
	r3BodySim* bodySim = r3Array_Get( set->bodySims, localIndex );
	// Lever arm from the center of mass to the closest point, rotated to world.
	r3Vec3 r = r3RotateVector( xf.q, r3Sub( closestPoint, bodySim->localCenter ) );
	r3Vec3 spinImpulse = r3Cross( r, impulse );
	if ( world->relativityMode == r3_relativitySpecial && bodySim->invMass > 0.0f )
	{
		r3ApplyRelativisticBodyImpulse( world, body, bodySim, state, impulse );
		r3ApplyRelativisticSpinImpulse( bodySim, state, spinImpulse );
	}
	else
	{
		state->linearVelocity = r3MulAdd( state->linearVelocity, bodySim->invMass, impulse );
		state->angularVelocity = r3Add( state->angularVelocity, r3MulMV( bodySim->invInertiaWorld, spinImpulse ) );
	}

	return true;
}

void r3World_Explode( r3WorldId worldId, const r3ExplosionDef* explosionDef )
{
	uint64_t maskBits = explosionDef->maskBits;
	r3Pos position = explosionDef->position;
	float radius = explosionDef->radius;
	float falloff = explosionDef->falloff;
	float impulsePerArea = explosionDef->impulsePerArea;

	R3_ASSERT( r3IsValidPosition( position ) );
	R3_ASSERT( r3IsValidFloat( radius ) && radius >= 0.0f );
	R3_ASSERT( r3IsValidFloat( falloff ) && falloff >= 0.0f );
	R3_ASSERT( r3IsValidFloat( impulsePerArea ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldExplode, worldId, *explosionDef );

	// Locked due to waking
	world->locked = true;

	struct ExplosionContext explosionContext = { world, position, radius, falloff, impulsePerArea };

	// The broad-phase tree is float, so translate a local query box out to world with outward rounding
	float extent = radius + falloff;
	r3AABB localBox = { { -extent, -extent, -extent }, { extent, extent, extent } };
	r3AABB aabb = r3OffsetAABB( localBox, position );

	r3DynamicTree_Query( world->broadPhase.trees + r3_dynamicBody, aabb, maskBits, false, ExplosionCallback, &explosionContext );

	world->locked = false;
}

void r3World_RebuildStaticTree( r3WorldId worldId )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldRebuildStaticTree, worldId );

	r3DynamicTree* staticTree = world->broadPhase.trees + r3_staticBody;
	r3DynamicTree_Rebuild( staticTree, true );
}

void r3World_EnableSpeculative( r3WorldId worldId, bool flag )
{
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, WorldEnableSpeculative, worldId, flag );

	world->enableSpeculative = flag;
}

#if R3_ENABLE_VALIDATION
// This validates island graph connectivity for each body
void r3ValidateConnectivity( r3World* world )
{
	r3Body* bodies = world->bodies.data;
	int bodyCapacity = world->bodies.count;

	for ( int bodyIndex = 0; bodyIndex < bodyCapacity; ++bodyIndex )
	{
		r3Body* body = bodies + bodyIndex;
		if ( body->id == R3_NULL_INDEX )
		{
			r3ValidateFreeId( &world->bodyIdPool, bodyIndex );
			continue;
		}

		R3_ASSERT( bodyIndex == body->id );

		// Need to get the root island because islands are not merged until the next time step
		int bodyIslandId = body->islandId;
		int bodySetIndex = body->setIndex;

		int contactKey = body->headContactKey;
		while ( contactKey != R3_NULL_INDEX )
		{
			int contactId = contactKey >> 1;
			int edgeIndex = contactKey & 1;

			r3Contact* contact = r3Array_Get( world->contacts, contactId );

			bool touching = ( contact->flags & r3_contactTouchingFlag ) != 0;
			if ( touching )
			{
				if ( bodySetIndex != r3_staticSet )
				{
					int contactIslandId = contact->islandId;
					R3_ASSERT( contactIslandId == bodyIslandId );
				}
			}
			else
			{
				R3_ASSERT( contact->islandId == R3_NULL_INDEX );
			}

			contactKey = contact->edges[edgeIndex].nextKey;
		}

		int jointKey = body->headJointKey;
		while ( jointKey != R3_NULL_INDEX )
		{
			int jointId = jointKey >> 1;
			int edgeIndex = jointKey & 1;

			r3Joint* joint = r3Array_Get( world->joints, jointId );

			int otherEdgeIndex = edgeIndex ^ 1;

			r3Body* otherBody = r3Array_Get( world->bodies, joint->edges[otherEdgeIndex].bodyId );

			if ( bodySetIndex == r3_disabledSet || otherBody->setIndex == r3_disabledSet )
			{
				R3_ASSERT( joint->islandId == R3_NULL_INDEX );
			}
			else if ( bodySetIndex == r3_staticSet )
			{
				// Intentional nesting
				if ( otherBody->setIndex == r3_staticSet )
				{
					R3_ASSERT( joint->islandId == R3_NULL_INDEX );
				}
			}
			else if ( body->type != r3_dynamicBody && otherBody->type != r3_dynamicBody )
			{
				R3_ASSERT( joint->islandId == R3_NULL_INDEX );
			}
			else
			{
				int jointIslandId = joint->islandId;
				R3_ASSERT( jointIslandId == bodyIslandId );
			}

			jointKey = joint->edges[edgeIndex].nextKey;
		}
	}
}

// Validates solver sets, but not island connectivity
void r3ValidateSolverSets( r3World* world )
{
	R3_ASSERT( r3GetIdCapacity( &world->bodyIdPool ) == world->bodies.count );
	R3_ASSERT( r3GetIdCapacity( &world->contactIdPool ) == world->contacts.count );
	R3_ASSERT( r3GetIdCapacity( &world->jointIdPool ) == world->joints.count );
	R3_ASSERT( r3GetIdCapacity( &world->islandIdPool ) == world->islands.count );
	R3_ASSERT( r3GetIdCapacity( &world->solverSetIdPool ) == world->solverSets.count );

	// Ensure the encoded body sim indices are correct.
	for ( int contactIndex = 0; contactIndex < world->contacts.count; ++contactIndex )
	{
		r3Contact* contact = world->contacts.data + contactIndex;
		if ( contact->contactId == R3_NULL_INDEX )
		{
			continue;
		}

		r3Body* bodyA = r3Array_Get( world->bodies, contact->edges[0].bodyId );
		r3Body* bodyB = r3Array_Get( world->bodies, contact->edges[1].bodyId );
		R3_ASSERT( contact->encodedBodySimA == r3EncodeBodySimIndex( bodyA ) );
		R3_ASSERT( contact->encodedBodySimB == r3EncodeBodySimIndex( bodyB ) );
	}

	int activeSetCount = 0;
	int totalBodyCount = 0;
	int totalJointCount = 0;
	int totalContactCount = 0;
	int totalIslandCount = 0;

	// Validate all solver sets
	int setCount = world->solverSets.count;
	for ( int setIndex = 0; setIndex < setCount; ++setIndex )
	{
		r3SolverSet* set = world->solverSets.data + setIndex;
		if ( set->setIndex != R3_NULL_INDEX )
		{
			activeSetCount += 1;

			if ( setIndex == r3_staticSet )
			{
				R3_ASSERT( set->contactIndices.count == 0 );
				R3_ASSERT( set->islandSims.count == 0 );
				R3_ASSERT( set->bodyStates.count == 0 );
			}
			else if ( setIndex == r3_disabledSet )
			{
				R3_ASSERT( set->islandSims.count == 0 );
				R3_ASSERT( set->bodyStates.count == 0 );
			}
			else if ( setIndex == r3_awakeSet )
			{
				R3_ASSERT( set->bodySims.count == set->bodyStates.count );
				R3_ASSERT( set->jointSims.count == 0 );
			}
			else
			{
				R3_ASSERT( set->bodyStates.count == 0 );
			}

			// Validate bodies
			{
				r3Body* bodies = world->bodies.data;
				R3_ASSERT( set->bodySims.count >= 0 );
				totalBodyCount += set->bodySims.count;
				for ( int i = 0; i < set->bodySims.count; ++i )
				{
					r3BodySim* bodySim = set->bodySims.data + i;

					int bodyId = bodySim->bodyId;
					R3_ASSERT( 0 <= bodyId && bodyId < world->bodies.count );
					r3Body* body = bodies + bodyId;
					R3_ASSERT( body->setIndex == setIndex );
					R3_ASSERT( body->localIndex == i );

					uint32_t syncedFlags = body->flags & ~( r3_isFast | r3_bodyTransientFlags );
					R3_ASSERT( ( bodySim->flags & syncedFlags ) == syncedFlags );

					r3BodyState* bodyState = r3GetBodyState( world, body );
					if ( bodyState != NULL )
					{
						R3_ASSERT( ( bodyState->flags & syncedFlags ) == syncedFlags );
					}

					if ( body->type == r3_dynamicBody )
					{
						R3_ASSERT( body->flags & r3_dynamicFlag );
					}

					if ( setIndex == r3_disabledSet )
					{
						R3_ASSERT( body->headContactKey == R3_NULL_INDEX );
					}

					// Validate body shapes
					int prevShapeId = R3_NULL_INDEX;
					int shapeId = body->headShapeId;
					while ( shapeId != R3_NULL_INDEX )
					{
						r3Shape* shape = r3Array_Get( world->shapes, shapeId );
						R3_ASSERT( shape->id == shapeId );
						R3_ASSERT( shape->prevShapeId == prevShapeId );

						if ( setIndex == r3_disabledSet )
						{
							R3_ASSERT( shape->proxyKey == R3_NULL_INDEX );
						}
						else if ( setIndex == r3_staticSet )
						{
							R3_ASSERT( R3_PROXY_TYPE( shape->proxyKey ) == r3_staticBody );
						}
						else
						{
							r3BodyType proxyType = R3_PROXY_TYPE( shape->proxyKey );
							R3_ASSERT( proxyType == r3_kinematicBody || proxyType == r3_dynamicBody );
						}

						prevShapeId = shapeId;
						shapeId = shape->nextShapeId;
					}

					// Validate body contacts
					int contactKey = body->headContactKey;
					while ( contactKey != R3_NULL_INDEX )
					{
						int contactId = contactKey >> 1;
						int edgeIndex = contactKey & 1;

						r3Contact* contact = r3Array_Get( world->contacts, contactId );
						R3_ASSERT( contact->setIndex != r3_staticSet );
						R3_ASSERT( contact->edges[0].bodyId == bodyId || contact->edges[1].bodyId == bodyId );
						contactKey = contact->edges[edgeIndex].nextKey;
					}

					// Validate body joints
					int jointKey = body->headJointKey;
					while ( jointKey != R3_NULL_INDEX )
					{
						int jointId = jointKey >> 1;
						int edgeIndex = jointKey & 1;

						r3Joint* joint = r3Array_Get( world->joints, jointId );

						int otherEdgeIndex = edgeIndex ^ 1;

						r3Body* otherBody = r3Array_Get( world->bodies, joint->edges[otherEdgeIndex].bodyId );

						if ( setIndex == r3_disabledSet || otherBody->setIndex == r3_disabledSet )
						{
							R3_ASSERT( joint->setIndex == r3_disabledSet );
						}
						else if ( setIndex == r3_staticSet && otherBody->setIndex == r3_staticSet )
						{
							R3_ASSERT( joint->setIndex == r3_staticSet );
						}
						else if ( body->type != r3_dynamicBody && otherBody->type != r3_dynamicBody )
						{
							R3_ASSERT( joint->setIndex == r3_staticSet );
						}
						else if ( setIndex == r3_awakeSet )
						{
							R3_ASSERT( joint->setIndex == r3_awakeSet );
						}
						else if ( setIndex >= r3_firstSleepingSet )
						{
							R3_ASSERT( joint->setIndex == setIndex );
						}

						r3JointSim* jointSim = r3GetJointSim( world, joint );
						R3_ASSERT( jointSim->jointId == jointId );
						R3_ASSERT( jointSim->bodyIdA == joint->edges[0].bodyId );
						R3_ASSERT( jointSim->bodyIdB == joint->edges[1].bodyId );

						jointKey = joint->edges[edgeIndex].nextKey;
					}
				}
			}

			// Validate contacts
			{
				R3_ASSERT( set->contactIndices.count >= 0 );
				totalContactCount += set->contactIndices.count;
				for ( int i = 0; i < set->contactIndices.count; ++i )
				{
					int contactIndex = set->contactIndices.data[i];
					r3Contact* contact = r3Array_Get( world->contacts, contactIndex );
					if ( setIndex == r3_awakeSet )
					{
						// contact should be non-touching if awake
						// or it could be this contact hasn't been transferred yet
						R3_ASSERT( contact->manifoldCount == 0 || ( contact->flags & r3_simStartedTouching ) != 0 );
					}
					R3_ASSERT( contact->setIndex == setIndex );
					R3_ASSERT( contact->colorIndex == R3_NULL_INDEX );
					R3_ASSERT( contact->localIndex == i );
				}
			}

			// Validate joints
			{
				R3_ASSERT( set->jointSims.count >= 0 );
				totalJointCount += set->jointSims.count;
				for ( int i = 0; i < set->jointSims.count; ++i )
				{
					r3JointSim* jointSim = set->jointSims.data + i;
					r3Joint* joint = r3Array_Get( world->joints, jointSim->jointId );
					R3_ASSERT( joint->setIndex == setIndex );
					R3_ASSERT( joint->colorIndex == R3_NULL_INDEX );
					R3_ASSERT( joint->localIndex == i );
				}
			}

			// Validate islands
			{
				R3_ASSERT( set->islandSims.count >= 0 );
				totalIslandCount += set->islandSims.count;
				for ( int i = 0; i < set->islandSims.count; ++i )
				{
					r3IslandSim* islandSim = set->islandSims.data + i;
					r3Island* island = r3Array_Get( world->islands, islandSim->islandId );
					R3_ASSERT( island->setIndex == setIndex );
					R3_ASSERT( island->localIndex == i );
				}
			}
		}
		else
		{
			R3_ASSERT( set->bodySims.count == 0 );
			R3_ASSERT( set->contactIndices.count == 0 );
			R3_ASSERT( set->jointSims.count == 0 );
			R3_ASSERT( set->islandSims.count == 0 );
			R3_ASSERT( set->bodyStates.count == 0 );
		}
	}

	int setIdCount = r3GetIdCount( &world->solverSetIdPool );
	R3_ASSERT( activeSetCount == setIdCount );

	int bodyIdCount = r3GetIdCount( &world->bodyIdPool );
	R3_ASSERT( totalBodyCount == bodyIdCount );

	int islandIdCount = r3GetIdCount( &world->islandIdPool );
	R3_ASSERT( totalIslandCount == islandIdCount );

	// Validate constraint graph
	for ( int colorIndex = 0; colorIndex < R3_GRAPH_COLOR_COUNT; ++colorIndex )
	{
		r3GraphColor* color = world->constraintGraph.colors + colorIndex;
		int bitCount = 0;

		R3_ASSERT( color->convexContacts.count >= 0 );
		totalContactCount += color->convexContacts.count;
		for ( int i = 0; i < color->convexContacts.count; ++i )
		{
			int contactId = color->convexContacts.data[i];
			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			// contact should be touching in the constraint graph or awaiting transfer to non-touching
			R3_ASSERT( contact->manifoldCount > 0 || ( contact->flags & ( r3_simStoppedTouching | r3_simDisjoint ) ) != 0 );
			R3_ASSERT( contact->setIndex == r3_awakeSet );
			R3_ASSERT( contact->colorIndex == colorIndex );
			R3_ASSERT( contact->localIndex == i );

			int bodyIdA = contact->edges[0].bodyId;
			int bodyIdB = contact->edges[1].bodyId;

			if ( colorIndex < R3_OVERFLOW_INDEX )
			{
				r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
				r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdA ) == ( bodyA->type == r3_dynamicBody ) );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdB ) == ( bodyB->type == r3_dynamicBody ) );

				bitCount += bodyA->type == r3_dynamicBody ? 1 : 0;
				bitCount += bodyB->type == r3_dynamicBody ? 1 : 0;
			}
		}

		totalContactCount += color->contacts.count;
		for ( int i = 0; i < color->contacts.count; ++i )
		{
			int contactId = color->contacts.data[i].contactId;
			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			// contact should be touching in the constraint graph or awaiting transfer to non-touching
			R3_ASSERT( contact->manifoldCount > 0 || ( contact->flags & ( r3_simStoppedTouching | r3_simDisjoint ) ) != 0 );
			R3_ASSERT( contact->setIndex == r3_awakeSet );
			R3_ASSERT( contact->colorIndex == colorIndex );
			R3_ASSERT( contact->localIndex == i );

			int bodyIdA = contact->edges[0].bodyId;
			int bodyIdB = contact->edges[1].bodyId;

			if ( colorIndex < R3_OVERFLOW_INDEX )
			{
				r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
				r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdA ) == ( bodyA->type == r3_dynamicBody ) );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdB ) == ( bodyB->type == r3_dynamicBody ) );

				bitCount += bodyA->type == r3_dynamicBody ? 1 : 0;
				bitCount += bodyB->type == r3_dynamicBody ? 1 : 0;
			}
		}

		R3_ASSERT( color->jointSims.count >= 0 );
		totalJointCount += color->jointSims.count;
		for ( int i = 0; i < color->jointSims.count; ++i )
		{
			r3JointSim* jointSim = color->jointSims.data + i;
			r3Joint* joint = r3Array_Get( world->joints, jointSim->jointId );
			R3_ASSERT( joint->setIndex == r3_awakeSet );
			R3_ASSERT( joint->colorIndex == colorIndex );
			R3_ASSERT( joint->localIndex == i );

			int bodyIdA = joint->edges[0].bodyId;
			int bodyIdB = joint->edges[1].bodyId;

			if ( colorIndex < R3_OVERFLOW_INDEX )
			{
				r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
				r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdA ) == ( bodyA->type == r3_dynamicBody ) );
				R3_ASSERT( r3GetBit( &color->bodySet, bodyIdB ) == ( bodyB->type == r3_dynamicBody ) );

				bitCount += bodyA->type == r3_dynamicBody ? 1 : 0;
				bitCount += bodyB->type == r3_dynamicBody ? 1 : 0;
			}
		}

		// Validate the bit population for this graph color
		R3_ASSERT( bitCount == r3CountSetBits( &color->bodySet ) );
	}

	int contactIdCount = r3GetIdCount( &world->contactIdPool );
	R3_ASSERT( totalContactCount == contactIdCount );
	R3_ASSERT( totalContactCount == (int)world->broadPhase.pairSet.count );

	int jointIdCount = r3GetIdCount( &world->jointIdPool );
	R3_ASSERT( totalJointCount == jointIdCount );

// Validate shapes
// This is very slow on compounds
#if 0
	int shapeCapacity = r3Array(world->shapeArray).count;
	for (int shapeIndex = 0; shapeIndex < shapeCapacity; shapeIndex += 1)
	{
		r3Shape* shape = world->shapeArray + shapeIndex;
		if (shape->id != shapeIndex)
		{
			continue;
		}

		R3_ASSERT(0 <= shape->bodyId && shape->bodyId < r3Array(world->bodyArray).count);

		r3Body* body = world->bodyArray + shape->bodyId;
		R3_ASSERT(0 <= body->setIndex && body->setIndex < r3Array(world->solverSetArray).count);

		r3SolverSet* set = world->solverSetArray + body->setIndex;
		R3_ASSERT(0 <= body->localIndex && body->localIndex < set->sims.count);

		r3BodySim* bodySim = set->sims.mData + body->localIndex;
		R3_ASSERT(bodySim->bodyId == shape->bodyId);

		bool found = false;
		int shapeCount = 0;
		int index = body->headShapeId;
		while (index != R3_NULL_INDEX)
		{
			r3CheckId(world->shapeArray, index);
			r3Shape* s = world->shapeArray + index;
			if (index == shapeIndex)
			{
				found = true;
			}

			index = s->nextShapeId;
			shapeCount += 1;
		}

		R3_ASSERT(found);
		R3_ASSERT(shapeCount == body->shapeCount);
	}
#endif
}

// Validate contact touching status.
void r3ValidateContacts( r3World* world )
{
	r3ConstraintGraph* graph = &world->constraintGraph;
	int contactCount = world->contacts.count;
	R3_ASSERT( contactCount == r3GetIdCapacity( &world->contactIdPool ) );
	int allocatedContactCount = 0;

	for ( int contactIndex = 0; contactIndex < contactCount; ++contactIndex )
	{
		r3Contact* contact = r3Array_Get( world->contacts, contactIndex );
		if ( contact->contactId == R3_NULL_INDEX )
		{
			continue;
		}

		R3_ASSERT( contact->contactId == contactIndex );

		allocatedContactCount += 1;

		bool touching = ( contact->flags & r3_contactTouchingFlag ) != 0;

		int setId = contact->setIndex;
		r3SolverSet* set = r3Array_Get( world->solverSets, setId );

		if ( setId == r3_awakeSet )
		{
			if ( touching )
			{
				R3_ASSERT( 0 <= contact->colorIndex && contact->colorIndex < R3_GRAPH_COLOR_COUNT );

				if ( ( contact->flags & r3_simMeshContact ) != 0 || contact->colorIndex == R3_OVERFLOW_INDEX )
				{
					r3GraphColor* color = graph->colors + contact->colorIndex;
					int contactId = r3Array_Get( color->contacts, contact->localIndex )->contactId;
					R3_ASSERT( contactId == contactIndex );
				}
				else
				{
					r3GraphColor* color = graph->colors + contact->colorIndex;
					int contactId = *r3Array_Get( color->convexContacts, contact->localIndex );
					R3_ASSERT( contactId == contactIndex );
				}
			}
			else
			{
				R3_ASSERT( contact->colorIndex == R3_NULL_INDEX );
				R3_ASSERT( contact->manifolds == NULL );
				R3_ASSERT( contact->manifoldCount == 0 );

				int* index = r3Array_Get( set->contactIndices, contact->localIndex );
				R3_ASSERT( *index == contactIndex );
			}
		}
		else if ( setId >= r3_firstSleepingSet )
		{
			// Only touching contacts allowed in a sleeping set
			R3_ASSERT( touching == true );
			R3_ASSERT( contact->manifolds != NULL );
			R3_ASSERT( contact->manifoldCount > 0 );
			int* index = r3Array_Get( set->contactIndices, contact->localIndex );
			R3_ASSERT( *index == contactIndex );
		}
		else
		{
			// Sleeping and non-touching contacts belong in the disabled set
			R3_ASSERT( touching == false && setId == r3_disabledSet );
			R3_ASSERT( contact->manifolds == NULL );
			R3_ASSERT( contact->manifoldCount == 0 );
			int* index = r3Array_Get( set->contactIndices, contact->localIndex );
			R3_ASSERT( *index == contactIndex );
		}

		if ( contact->flags & r3_simMeshContact )
		{
			int cacheCount = contact->meshContact.triangleCache.count;
			if ( cacheCount > 0 )
			{
				R3_ASSERT( contact->meshContact.triangleCache.data != NULL );
				R3_ASSERT( contact->meshContact.triangleCache.capacity >= cacheCount );

				r3Shape* shapeA = r3Array_Get( world->shapes, contact->shapeIdA );
				if ( shapeA->type == r3_meshShape )
				{
					int triangleCount = shapeA->mesh.data->triangleCount;
					for ( int i = 0; i < cacheCount; ++i )
					{
						int triangleIndex = contact->meshContact.triangleCache.data[i].triangleIndex;
						R3_ASSERT( 0 <= triangleIndex && triangleIndex < triangleCount );
					}
				}
				else if ( shapeA->type == r3_heightShape )
				{
					int triangleCount = r3GetHeightFieldTriangleCount( shapeA->heightField );
					for ( int i = 0; i < cacheCount; ++i )
					{
						int triangleIndex = contact->meshContact.triangleCache.data[i].triangleIndex;
						R3_ASSERT( 0 <= triangleIndex && triangleIndex < triangleCount );
					}
				}
				else
				{
					R3_ASSERT( shapeA->type == r3_compoundShape );
					r3ChildShape child = r3GetCompoundChild( shapeA->compound, contact->childIndex );
					R3_ASSERT( child.type == r3_meshShape );

					int triangleCount = child.mesh.data->triangleCount;
					for ( int i = 0; i < cacheCount; ++i )
					{
						int triangleIndex = contact->meshContact.triangleCache.data[i].triangleIndex;
						R3_ASSERT( 0 <= triangleIndex && triangleIndex < triangleCount );
					}
				}
			}
		}
	}

	int contactIdCount = r3GetIdCount( &world->contactIdPool );
	R3_ASSERT( allocatedContactCount == contactIdCount );
}

#else

void r3ValidateConnectivity( r3World* world )
{
	R3_UNUSED( world );
}

void r3ValidateSolverSets( r3World* world )
{
	R3_UNUSED( world );
}

void r3ValidateContacts( r3World* world )
{
	R3_UNUSED( world );
}

#endif
