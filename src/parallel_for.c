// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "parallel_for.h"

#include "core.h"
#include "physics_world.h"
#include "platform.h"

#include "rebox3d/base.h"
#include "rebox3d/constants.h"

#include <stddef.h>

// Shared state for one r3ParallelFor invocation. Workers race on nextBlock to
// claim work, so a slow chunk can't strand the other threads.
typedef struct r3ParallelForShared
{
	r3AtomicInt nextBlock;
	int blockCount;
	int blockSize;
	int itemCount;
	float lengthScale;
	r3ParallelForCallback* callback;
	void* context;
} r3ParallelForShared;

typedef struct r3ParallelForTask
{
	r3ParallelForShared* shared;
	int workerIndex;
} r3ParallelForTask;

static void r3ParallelForTrampoline( void* taskContext )
{
	r3ParallelForTask* task = (r3ParallelForTask*)taskContext;
	r3ParallelForShared* shared = task->shared;
	int workerIndex = task->workerIndex;
	void* context = shared->context;
	r3ParallelForCallback* callback = shared->callback;
	float previousScale = r3SetLengthUnitsOverride( shared->lengthScale );

	int blockCount = shared->blockCount;
	int blockSize = shared->blockSize;
	int itemCount = shared->itemCount;

	for ( ;; )
	{
		int blockIndex = r3AtomicFetchAddInt( &shared->nextBlock, 1 );
		if ( blockIndex >= blockCount )
		{
			break;
		}

		int start = blockIndex * blockSize;
		int end = start + blockSize;
		if ( end > itemCount )
		{
			end = itemCount;
		}

		callback( start, end, workerIndex, context );
	}
	r3SetLengthUnitsOverride( previousScale );
}

void r3ParallelFor( r3World* world, r3ParallelForCallback* callback, int itemCount, int minRange, void* context,
					const char* name )
{
	if ( itemCount <= 0 )
	{
		return;
	}

	R3_ASSERT( minRange > 0 );

	int workerCount = world->workerCount;
	R3_ASSERT( 0 < workerCount && workerCount <= R3_MAX_WORKERS );

	// Target multiple blocks per worker to reduce thread stalls.
	// block size grows once items exceed maxBlockCount * minRange
	// so the block count stays bounded and per-block sync overhead stays low.
	// Benchmarking shows 32 is optimal for the convex pile benchmark and others.
	// This is a lot different than Box2D because the 3D narrow phase cost
	// varies a lot.
	int blocksPerWorker = 32;
	int maxBlockCount = blocksPerWorker * workerCount;

	int blockSize;
	int blockCount;
	if ( itemCount <= minRange * maxBlockCount )
	{
		blockSize = minRange;
		blockCount = ( itemCount + blockSize - 1 ) / blockSize;
	}
	else
	{
		blockSize = ( itemCount + maxBlockCount - 1 ) / maxBlockCount;
		blockCount = ( itemCount + blockSize - 1 ) / blockSize;
	}
	R3_ASSERT( blockCount >= 1 );
	R3_ASSERT( blockSize * blockCount >= itemCount );

	// No point enqueueing more tasks than blocks.
	int taskCount = workerCount < blockCount ? workerCount : blockCount;

	r3ParallelForShared shared;
	shared.blockCount = blockCount;
	shared.blockSize = blockSize;
	shared.itemCount = itemCount;
	shared.lengthScale = world->replayLengthScale;
	shared.callback = callback;
	shared.context = context;
	r3AtomicStoreInt( &shared.nextBlock, 0 );

	r3ParallelForTask tasks[R3_MAX_WORKERS];
	void* handles[R3_MAX_WORKERS];
	for ( int i = 0; i < taskCount; ++i )
	{
		tasks[i].shared = &shared;
		tasks[i].workerIndex = i;

		if (world->taskCount < R3_MAX_TASKS)
		{
			handles[i] = world->enqueueTaskFcn( &r3ParallelForTrampoline, tasks + i, world->userTaskContext, name );
			world->taskCount += 1;
		}
		else
		{
			handles[i] = NULL;
			r3ParallelForTrampoline( tasks + i );
		}
	}

	for ( int i = 0; i < taskCount; ++i )
	{
		if ( handles[i] != NULL )
		{
			world->finishTaskFcn( handles[i], world->userTaskContext );
		}
	}
}
