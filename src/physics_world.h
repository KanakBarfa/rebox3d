// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "arena_allocator.h"
#include "bitset.h"
#include "block_allocator.h"
#include "broad_phase.h"
#include "constraint_graph.h"
#include "id_pool.h"
#include "name_cache.h"

#include "rebox3d/causal.h"
#include "rebox3d/types.h"

#define R3_DEBUG_POINT_CAPACITY 64
#define R3_DEBUG_LINE_CAPACITY 64

typedef struct r3Body r3Body;
typedef struct r3Recording r3Recording;
typedef struct r3Contact r3Contact;
typedef struct r3Island r3Island;
typedef struct r3Joint r3Joint;
typedef struct r3Sensor r3Sensor;
typedef struct r3SensorTaskContext r3SensorTaskContext;
typedef struct r3SensorHit r3SensorHit;
typedef struct r3Shape r3Shape;
typedef struct r3SolverSet r3SolverSet;

r3DeclareArray( r3BlockAllocator );
r3DeclareArray( r3Body );
r3DeclareArray( r3SolverSet );
r3DeclareArray( r3Joint );
r3DeclareArray( r3Contact );
r3DeclareArray( r3Island );
r3DeclareArray( r3AABB );
r3DeclareArray( r3Shape );
r3DeclareArray( r3Sensor );
r3DeclareArray( r3SensorTaskContext );
r3DeclareArray( r3SensorHit );
r3DeclareArray( r3BodyMoveEvent );
r3DeclareArray( r3SensorBeginTouchEvent );
r3DeclareArray( r3ContactBeginTouchEvent );
r3DeclareArray( r3SensorEndTouchEvent );
r3DeclareArray( r3ContactEndTouchEvent );
r3DeclareArray( r3ContactHitEvent );
r3DeclareArray( r3JointEvent );

enum r3SetType
{
	r3_staticSet = 0,
	r3_disabledSet = 1,
	r3_awakeSet = 2,
	r3_firstSleepingSet = 3,
};

typedef struct r3DebugPoint
{
	r3Pos p;
	int label;
	float value;
	r3HexColor color;
} r3DebugPoint;

typedef struct r3DebugLine
{
	r3Pos p1, p2;
	int label;
	r3HexColor color;
} r3DebugLine;

// Solver setup and the legacy CCD response use the same authorization rule.
static inline bool r3AllowsClassicalResponse( r3RelativityMode mode,
											  r3RelativityFallbackPolicy policy )
{
	return mode == r3_relativityOff || policy == r3_relativityFallbackCompatibility;
}

typedef struct r3EnergyStepWork
{
	r3EnergyBudget legacy;
	double externalWorkCorrection;
	double dampingLossCorrection;
	double speedCapLossCorrection;
	double jointWork;
} r3EnergyStepWork;

void r3AccumulateEnergyStepWork( r3World* world, const r3EnergyStepWork* work );

bool r3FallbackPairPrecedes( r3ShapeId a, r3ShapeId b, const r3RelativityFallbackEntry* entry );
void r3ReportShapeFallback( r3RelativityFallbackEntry* entry, uint16_t worldId, const r3Shape* a,
							const r3Shape* b, bool skip );

// Per thread task storage
typedef struct r3TaskContext
{
	r3Arena arena;

	// Collect per thread sensor continuous hit events.
	r3Array( r3SensorHit ) sensorHits;

	// Broad-phase pairs.
	r3Array( uint64_t ) pairKeys;

	// These bits align with the r3ConstraintGraph::contactBlocks and signal a change in contact status
	r3BitSet contactStateBitSet;

	// These bits align with the joint id capacity and signal a change in contact status
	r3BitSet jointStateBitSet;

	// These bits align with the contact id capacity and signal a hit event.
	r3BitSet hitEventBitSet;

	// Fast-path flag: true when this worker set at least one bit in hitEventBitSet this step.
	bool hasHitEvents;

	// Used to put islands to sleep
	r3BitSet awakeIslandBitSet;

	// Per worker split island candidate
	float splitSleepTime;
	int splitIslandId;

	// Continuous collision diagnostics are reduced after the worker tasks finish.
	r3RelativityFallbackEntry continuousFallback;

	// Profiling
	int satCallCount;
	int satCacheHitCount;
	int distanceIterations;
	int pushBackIterations;
	int rootIterations;

	// Number of contacts recycled this step (collide pass).
	int recycledContactCount;

	r3DebugPoint points[R3_DEBUG_POINT_CAPACITY];
	int pointCount;

	r3DebugLine lines[R3_DEBUG_LINE_CAPACITY];
	int lineCount;

	int manifoldCounts[R3_CONTACT_MANIFOLD_COUNT_BUCKETS];
	// Prevent false sharing
	char cacheLine[64];
} r3TaskContext;

r3DeclareArray( r3TaskContext );

// The world struct manages all physics entities, dynamic simulation,  and asynchronous queries.
// The world also contains efficient memory management facilities.
typedef struct r3World
{
	r3Stack stack;
	r3BroadPhase broadPhase;
	r3ConstraintGraph constraintGraph;

	// Manifold allocators have one allocator for each manifold count.
	r3Array( r3BlockAllocator ) manifoldAllocators;
	r3Mutex* manifoldAllocatorMutex;

	// The body id pool is used to allocate and recycle body ids. Body ids
	// provide a stable identifier for users, but incur caches misses when used
	// to access body data. Aligns with r3Body.
	r3IdPool bodyIdPool;

	// This is a sparse array that maps body ids to the body data
	// stored in solver sets. As sims move within a set or across set.
	// Indices come from id pool.
	r3Array( r3Body ) bodies;

	// Provides free list for solver sets.
	r3IdPool solverSetIdPool;

	// Solvers sets allow sims to be stored in contiguous arrays. The first
	// set is all static sims. The second set is active sims. The third set is disabled
	// sims. The remaining sets are sleeping islands.
	r3Array( r3SolverSet ) solverSets;

	// Used to create stable ids for joints
	r3IdPool jointIdPool;

	// This is a sparse array that maps joint ids to the joint data stored in the constraint graph
	// or in the solver sets.
	r3Array( r3Joint ) joints;

	// Used to create stable ids for contacts
	r3IdPool contactIdPool;

	// This is a sparse array that maps contact ids to the contact data stored in the constraint graph
	// or in the solver sets.
	r3Array( r3Contact ) contacts;

	// Used to create stable ids for islands
	r3IdPool islandIdPool;

	// This is a sparse array that maps island ids to the island data stored in the solver sets.
	r3Array( r3Island ) islands;

	r3IdPool shapeIdPool;

	// These are sparse arrays that point into the pools above
	r3Array( r3Shape ) shapes;

	// This follows the shape array and is split out for the hot path in the narrow phase.
	r3Array( r3AABB ) fatAABBs;

	// Compound shapes are static only, so only the broad-phase static pass can meet one. This
	// lets a world without compounds skip the shape type read in the pair batch.
	int compoundShapeCount;

	// Reference counted store of shared hull data keyed by content. Shapes hold a
	// pointer to the hull stored in the db. Type erased to avoid leaking the verstable map
	// type into this header.
	void* hullDatabase;

	// Name cache for shape and body names. This works with recording.
	r3NameCache names;

	// This is a dense array of sensor data.
	r3Array( r3Sensor ) sensors;

	// Per thread storage
	r3Array( r3TaskContext ) taskContexts;
	r3Array( r3SensorTaskContext ) sensorTaskContexts;

	r3Array( r3BodyMoveEvent ) bodyMoveEvents;
	r3Array( r3SensorBeginTouchEvent ) sensorBeginEvents;
	r3Array( r3ContactBeginTouchEvent ) contactBeginEvents;

	// End events are double buffered so that the user doesn't need to flush events
	r3Array( r3SensorEndTouchEvent ) sensorEndEvents[2];
	r3Array( r3ContactEndTouchEvent ) contactEndEvents[2];
	int endEventArrayIndex;

	r3Array( r3ContactHitEvent ) contactHitEvents;
	r3Array( r3JointEvent ) jointEvents;

	// Used to track debug draw
	r3BitSet debugBodySet;
	r3BitSet debugJointSet;
	r3BitSet debugContactSet;
	r3BitSet debugIslandSet;
	r3CreateDebugShapeCallback* createDebugShape;
	r3DestroyDebugShapeCallback* destroyDebugShape;
	void* userDebugShapeContext;

	// Id that is incremented every time step
	uint64_t stepIndex;

	// Identify islands for splitting as follows:
	// - I want to split islands so smaller islands can sleep
	// - when a body comes to rest and its sleep timer trips, I can look at the island and flag it for splitting
	//   if it has removed constraints
	// - islands that have removed constraints must be put split first because I don't want to wake bodies incorrectly
	// - otherwise I can use the awake islands that have bodies wanting to sleep as the splitting candidates
	// - if no bodies want to sleep then there is no reason to perform island splitting
	int splitIslandId;

	r3Vec3 gravity;
	r3RelativityMode relativityMode;
	r3RelativityFallbackPolicy relativityFallbackPolicy;
	r3RelativityFallbackReport relativityFallbackReport;
	r3GravityModel gravityModel;
	double speedOfLight;
	double maxGamma;
	bool contractShapes;
	bool enableEnergyAccounting;
	r3EnergyBudget energyBudget;
	r3EnergyAuditV1 energyAudit;
	float hitEventThreshold;
	float restitutionThreshold;
	int restitutionIterations;
	bool enableRestitutionPropagation;
	bool automaticLinearSpeedLimit;
	float maxLinearSpeed;
	float isotropicInertiaTolerance;
	float contactSpeed;
	float contactHertz;
	float contactDampingRatio;
	float contactRecycleDistance;

	r3FrictionCallback* frictionCallback;
	r3RestitutionCallback* restitutionCallback;

	uint16_t generation;

	r3Profile profile;
	int satCallCount;
	int satCacheHitCount;
	int manifoldCounts[R3_CONTACT_MANIFOLD_COUNT_BUCKETS];

	r3Capacity maxCapacity;

	r3PreSolveFcn* preSolveFcn;
	void* preSolveContext;

	r3CustomFilterFcn* customFilterFcn;
	void* customFilterContext;

	int workerCount;
	int simdWidth;
	r3EnqueueTaskCallback* enqueueTaskFcn;
	r3FinishTaskCallback* finishTaskFcn;
	void* userTaskContext;
	void* userTreeTask;

	struct r3Scheduler* scheduler;

	void* userData;

	r3PrismWorld* prismWorld;
	double causalTargetCT;
	int prismEventLimit;
	r3PrismStepResult prismStepResult;
	r3ElasticBlockPair* elasticBlocks;
	r3ElasticScene* elasticScene;
	int elasticStepLimit;
	r3ElasticAdvanceResult elasticAdvanceResult;

	// Non-NULL while a recording session is active. Set by r3World_StartRecording,
	// cleared by r3World_StopRecording. Hooks in mutators check this before writing.
	struct r3Recording* recording;
	float replayLengthScale;
	bool replayLegacyQueryTermination;

	// latest inverse sub-step
	float inv_h;

	// latest inverse full-step
	float inv_dt;

	int activeTaskCount;
	int taskCount;

	uint16_t worldId;

	bool enableSleep;

	// This indicates there is a world write operation in progress. This is for debugging and
	// not a real mutex. This should have minimal performance impact.
	bool locked;
	bool enableWarmStarting;
	bool enableContinuous;
	bool enableSpeculative;
	bool inUse;
} r3World;

static inline bool r3WorldHasCausalSolver( const r3World* world )
{
	return world->prismWorld != NULL || world->elasticBlocks != NULL || world->elasticScene != NULL;
}

r3World* r3GetUnlockedWorldFromId( r3WorldId id );
r3World* r3GetWorldFromId( r3WorldId id );

r3World* r3GetUnlockedWorld( int index );
r3World* r3GetWorld( int index );

void r3World_RebuildStaticTree( r3WorldId worldId );

void r3ValidateConnectivity( r3World* world );
void r3ValidateSolverSets( r3World* world );
void r3ValidateContacts( r3World* world );

// Register a hull in the world database, returning the owned shared copy. Identical hulls
// share one copy with a reference count. The input may be freed after this call.
const r3HullData* r3AddHullToDatabase( r3World* world, const r3HullData* src );

// Like r3AddHullToDatabase but takes ownership of a heap hull: inserted directly on a miss,
// freed on a hit. Avoids cloning data the caller already allocated.
const r3HullData* r3AddOwnedHullToDatabase( r3World* world, r3HullData* owned );

// Release a reference to a shared hull. The owned copy is freed when the count reaches zero.
void r3RemoveHullFromDatabase( r3World* world, const r3HullData* data );

static inline r3Manifold* r3AllocateManifolds( r3World* world, int count )
{
	if ( count == 0 )
	{
		return NULL;
	}

	int index = count - 1;

	// Need lock because this is called from the parallel narrow phase
	r3LockMutex( world->manifoldAllocatorMutex );
	int currentCount = world->manifoldAllocators.count;
	for ( int i = currentCount; i < count; ++i )
	{
		r3BlockAllocator allocator = r3CreateBlockAllocator( ( i + 1 ) * sizeof( r3Manifold ), 2 * R3_BLOCK_SIZE );
		r3Array_Push( world->manifoldAllocators, allocator );
	}

	r3BlockAllocator* allocator = r3Array_Get( world->manifoldAllocators, index );
	r3Manifold* manifolds = (r3Manifold*)r3AllocateElement( allocator );
	r3UnlockMutex( world->manifoldAllocatorMutex );
	memset( manifolds, 0, count * sizeof( r3Manifold ) );
	return manifolds;
}

static inline void r3FreeManifolds( r3World* world, r3Manifold* manifolds, int count )
{
	if ( count == 0 )
	{
		return;
	}

	int index = count - 1;
	r3LockMutex( world->manifoldAllocatorMutex );
	r3BlockAllocator* allocator = r3Array_Get( world->manifoldAllocators, index );
	r3FreeElement( allocator, manifolds );
	r3UnlockMutex( world->manifoldAllocatorMutex );
}

