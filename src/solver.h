// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

// Solver work is partitioned into fixed-size blocks that worker threads claim
// in parallel via atomic CAS on a per-block syncIndex. The descriptor (r3SolverBlock)
// and the atomic counter sit in a wrapping r3SyncBlock so the CAS-winner can
// pass the descriptor by value into stage tasks without aliasing the atomic
// memory other threads are CAS-writing. Three properties of this design
// matter for performance:
//
// 1. Distributed contention. Per-block atomic syncIndex avoids the cache line stampede
//    that a single shared fetch_add counter would cause. Once a worker
//    settles into a block range, its CAS targets live in its own L1.
//
// 2. Monotonic syncIndex across iterations. Iterative stages (warm start,
//    solve, relax) reuse the same block array every sub-step iteration.
//    syncIndex grows each iteration; workers CAS (prev, prev+1), so the
//    main thread never touches any per-block state between iterations.
//    Non-iterative stages simply use syncIndex 1.
//
// 3. L2 affinity across iterations. Each worker picks a start offset from
//    its workerIndex, then scans forward and (after wrap) backward:
//
//      blocks:   [0] [1] [2] [3] [4] [5] [6] [7]
//                 ^           ^           ^   ^
//                 W0          W1          W2  W3   <- start offsets
//
//    W0 claims 0,1,2,3 (forward), W1 claims 4,5, etc. Under balanced load
//    each worker re-hits the same block range every iteration, keeping that
//    range's hot data resident in its L2. A failed CAS means a neighbour
//    already claimed the block, so the stealing worker stops -- preserving
//    locality under mild imbalance while still draining the queue.
//
// A graph color stage lays out joint blocks first, then contact blocks:
//
//      stage->blocks ->
//        +------+------+------+------+------+------+------+
//        |  J0  |  J1  |  J2  |  C0  |  C1  |  C2  |  C3  |
//        +------+------+------+------+------+------+------+
//        <-- graphJointBlocks --><---- graphContactBlocks ---->
//
// Each block carries its type so the dispatcher routes J-blocks to the joint
// solver and C-blocks to the SIMD contact solver; both kinds run concurrently
// within the stage -- no barrier between them. The type tag lives on the
// block (not the stage) so that mixed-type stages can keep the concurrency.
//
// The solver threading model is inspired by https://github.com/bepu/bepuphysics2

#pragma once

#include "container.h"
#include "core.h"
#include "relativity.h"

#include "rebox3d/math_functions.h"

#include <stdint.h>

typedef struct r3BodySim r3BodySim;
typedef struct r3BodyState r3BodyState;
typedef struct r3ContactConstraint r3ContactConstraint;
typedef struct r3ContactSpec r3ContactSpec;
typedef struct r3JointSim r3JointSim;
typedef struct r3Manifold r3Manifold;
typedef struct r3ManifoldConstraint r3ManifoldConstraint;
typedef struct r3World r3World;

// Solver stages
typedef enum r3SolverStageType
{
	r3_stagePrepareJoints,
	r3_stagePrepareWideContacts,
	r3_stagePrepareContacts,
	r3_stageIntegrateVelocities,
	r3_stageWarmStart,
	r3_stageSolve,
	r3_stageSolveSrContacts,
	r3_stageIntegratePositions,
	r3_stageRelax,
	r3_stageRestitution,
	r3_stageStoreWideImpulses,
	r3_stageStoreImpulses,
} r3SolverStageType;

typedef enum r3SolverBlockType
{
	// Block for iterating across bodies.
	r3_bodyBlock,

	// Block for iterating across joints. For prepare.
	r3_jointBlock,

	// Block for iterating across wide contacts. For prepare and store.
	r3_wideContactBlock,

	// Block for iterating across contacts. For prepare and store.
	r3_contactBlock,

	// Block for iterating across joints of a single graph color.
	r3_graphJointBlock,

	// Block for iterating across wide contacts of a single graph color.
	r3_graphWideContactBlock,

	// Block for iterating across contacts of a single graph color.
	r3_graphContactBlock,

	// Block for processing overflow constraints
	r3_overflowBlock,
	r3_srContactBlock,
} r3SolverBlockType;

// Solver block describes a multithreaded unit of work.
typedef struct r3SolverBlock
{
	int startIndex;
	uint16_t count;
	// r3SolverBlockType
	uint8_t blockType;
	uint8_t colorIndex;
} r3SolverBlock;

// A unit of multithreaded work along with atomic synchronization. The syncIndex grows
// monotonically allowing the solver block to be re-used across sub-steps.
typedef struct r3SyncBlock
{
	r3SolverBlock block;
	r3AtomicInt syncIndex;
} r3SyncBlock;

// Each stage must be completed before going to the next stage.
// Non-iterative stages use a stage instance once while iterative stages re-use the same instance each iteration.
typedef struct r3SolverStage
{
	r3SyncBlock* blocks;
	r3SolverStageType type;
	int blockCount;
	uint8_t colorIndex;
	r3AtomicInt completionCount;
} r3SolverStage;

// Constraint softness
typedef struct r3Softness
{
	float biasRate;
	float massScale;
	float impulseScale;
} r3Softness;

// Prepare/store run as a flat parallel-for over the whole wide-constraint
// range. Each span maps a slice of that range back to the owning color's
// contacts so workers can decode flat wide-slot indices without touching
// graph state. The spans array has one entry per active color plus a sentinel
// whose start == wideContactCount.
typedef struct r3WidePrepareSpan
{
	int start;
	int count;
	int* contacts;
} r3WidePrepareSpan;

typedef struct r3ContactPrepareSpan
{
	int start;
	int count;
	r3ContactSpec* contacts;
} r3ContactPrepareSpan;

typedef struct r3MeshPrepareSpan
{
	int start;
	int count;
	r3ContactSpec* contacts;
	int* order;
} r3MeshPrepareSpan;

typedef struct r3JointPrepareSpan
{
	int start;
	int count;
	r3JointSim* joints;
} r3JointPrepareSpan;

// Context for a time step. Recreated each time step.
typedef struct r3StepContext
{
	// time step
	float dt;

	// inverse time step (0 if dt == 0).
	float inv_dt;

	// sub-step
	float h;
	float inv_h;

	int subStepCount;

	r3Softness contactSoftness;
	r3Softness staticSoftness;

	float maxLinearVelocity;

	struct r3World* world;
	struct r3ConstraintGraph* graph;

	// shortcut to body states from awake set
	r3BodyState* states;

	// shortcut to body sims from awake set
	r3BodySim* sims;

	struct r3ImpactDrift* impactDrifts;
	// The single awake body can skip CCD workspace allocation.
	r3RestFrameSample singleBodyFrame;
	struct r3SleepingImpacts* sleepingImpacts;
	struct r3RelativisticNormalConstraint* relativisticNormals;
	int relativisticNormalCount;
	struct r3NormalRange* srNormalRanges;
	int srNormalRangeCount;
	bool firstSrSubstep;
	struct r3JointSim** coupledSrJoints;
	bool* coupledSrJointMask;
	int coupledSrJointCount;
	struct r3EnergyStepWork* energyBudgets;

	// array of all shape ids for shapes that have enlarged AABBs
	int* enlargedShapes;
	int enlargedShapeCount;

	// Fast bodies that require continuous collision after kinematic finalization or tree refitting.
	int* deferredCcdBodies;
	r3AtomicInt deferredCcdBodyCount;

	r3AtomicInt anyRestitution;

	// Contact ids for simplified parallel-for access. Used in narrow-phase.
	// These contacts may or may not be touching. They are associated with awake bodies.
	int* awakeContactIndices;

	// Flat view of the wide contact constraint array used by prepare and store.
	// prepareSpans has activeColorCount + 1 entries, the last being a sentinel
	// at wideContactCount. wideContactConstraints is the contiguous base
	// pointer. Per-color slices live at colors[i].wideConstraints.
	void* wideConstraints;
	r3WidePrepareSpan* widePrepareSpans;
	int wideContactCount;

	// Similar for overflow contact constraints.
	r3ContactPrepareSpan* overflowSpans;
	void* wideMeshConstraints;
	int* wideMeshManifoldStarts;
	r3MeshPrepareSpan* meshPrepareSpans;
	r3JointPrepareSpan* jointPrepareSpans;

	int activeColorCount;
	int workerCount;

	r3SolverStage* stages;
	int stageCount;
	bool enableWarmStarting;

	// padding to prevent false sharing
	char padding1[64];

	// This atomic is central to multi-threaded solver task synchronization.
	// It prevents ABA problems by monotonically growing as the solver advances.
	// This means a delayed worker thread will catch up without repeating already completed
	// work (causing a race condition).
	// sync index (16-bits) | stage type (16-bits)
	r3AtomicU32 atomicSyncBits;

	// padding to prevent false sharing
	char padding2[64];

	// Race flag claimed by whichever runner reaches r3SolverTask with workerIndex 0 first.
	// The calling thread of r3World_Step also races for this slot so the orchestrator can
	// always make progress, regardless of how the user's task system schedules tasks (out
	// of order, fewer threads than workers, or synchronously inside enqueueTaskFcn). The
	// loser of the race no-ops as workerIndex 0.
	r3AtomicInt mainClaimed;

	// padding to prevent false sharing
	char padding3[64];
} r3StepContext;

void r3Solve( r3World* world, r3StepContext* stepContext );

static inline r3Softness r3MakeSoft( float hertz, float zeta, float h )
{
	if ( hertz == 0.0f )
	{
		return R3_LITERAL( r3Softness ){
			.biasRate = 0.0f,
			.massScale = 0.0f,
			.impulseScale = 0.0f,
		};
	}

	float omega = 2.0f * R3_PI * hertz;
	float a1 = 2.0f * zeta + h * omega;
	float a2 = h * omega * a1;
	float a3 = 1.0f / ( 1.0f + a2 );

	// bias = w / (2 * z + hw)
	// massScale = hw * (2 * z + hw) / (1 + hw * (2 * z + hw))
	// impulseScale = 1 / (1 + hw * (2 * z + hw))

	// If z == 0
	// bias = 1/h
	// massScale = hw^2 / (1 + hw^2)
	// impulseScale = 1 / (1 + hw^2)

	// w -> inf
	// bias = 1/h
	// massScale = 1
	// impulseScale = 0

	// if w = pi / 4  * inv_h
	// massScale = (pi/4)^2 / (1 + (pi/4)^2) = pi^2 / (16 + pi^2) ~= 0.38
	// impulseScale = 1 / (1 + (pi/4)^2) = 16 / (16 + pi^2) ~= 0.62

	// In all cases:
	// massScale + impulseScale == 1

	return ( r3Softness ){
		.biasRate = omega / a1,
		.massScale = a2 * a3,
		.impulseScale = a3,
	};
}
