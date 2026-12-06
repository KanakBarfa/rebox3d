// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "platform.h"
#include "core.h"
#include "scheduler.h"

#include "rebox3d/base.h"
#include "rebox3d/constants.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

enum r3SchedulerTaskStatus
{
	r3_schedulerFree = 0,
	r3_schedulerPending = 1,
	r3_schedulerClaimed = 2,
	r3_schedulerComplete = 3,
};

typedef struct r3SchedulerTask
{
	r3TaskCallback* callback;
	void* taskContext;
	r3AtomicInt status;
} r3SchedulerTask;

typedef struct r3SchedulerWorkerContext
{
	struct r3Scheduler* scheduler;
	int threadIndex;
} r3SchedulerWorkerContext;

typedef struct r3Scheduler
{
	r3Thread* threads[R3_MAX_WORKERS];
	r3SchedulerWorkerContext workerContexts[R3_MAX_WORKERS];

	// total workers including main thread
	int workerCount;

	// threads created = workerCount - 1
	int threadCount;

	r3SchedulerTask tasks[R3_MAX_TASKS];
	r3AtomicInt nextSlot;

	r3Semaphore* taskSemaphore;
	r3AtomicInt shutdown;
} r3Scheduler;

// Try to claim and execute one pending task.
// Returns true if work was performed, false otherwise.
static bool r3SchedulerExecuteOne( r3Scheduler* scheduler )
{
	int taskCount = r3AtomicLoadInt( &scheduler->nextSlot );
	for ( int t = 0; t < taskCount; ++t )
	{
		r3SchedulerTask* task = scheduler->tasks + t;
		if ( r3AtomicLoadInt( &task->status ) != r3_schedulerPending )
		{
			continue;
		}

		if ( r3AtomicCompareExchangeInt( &task->status, r3_schedulerPending, r3_schedulerClaimed ) == false )
		{
			continue;
		}

		task->callback( task->taskContext );

		r3AtomicStoreInt( &task->status, r3_schedulerComplete );
		return true;
	}

	return false;
}

// Background worker thread entry point.
static void r3SchedulerWorkerMain( void* context )
{
	r3SchedulerWorkerContext* workerContext = context;
	r3Scheduler* scheduler = workerContext->scheduler;

	while ( true )
	{
		r3WaitSemaphore( scheduler->taskSemaphore );

		if ( r3AtomicLoadInt( &scheduler->shutdown ) != 0 )
		{
			break;
		}

		// Claim and execute all available work
		while ( r3SchedulerExecuteOne( scheduler ) )
		{
		}
	}
}

r3Scheduler* r3CreateScheduler( int workerCount )
{
	R3_ASSERT( 0 < workerCount && workerCount <= R3_MAX_WORKERS );

	r3Scheduler* scheduler = r3Alloc( sizeof( r3Scheduler ) );
	memset( scheduler, 0, sizeof( r3Scheduler ) );

	scheduler->workerCount = workerCount;
	int threadCount = workerCount - 1;
	scheduler->threadCount = threadCount;
	scheduler->taskSemaphore = r3CreateSemaphore( 0 );
	r3AtomicStoreInt( &scheduler->shutdown, 0 );
	r3AtomicStoreInt( &scheduler->nextSlot, 0 );

	// Background threads use indices 1..workerCount-1.
	// Main thread uses index 0.
	for ( int i = 0; i < threadCount; ++i )
	{
		scheduler->workerContexts[i].scheduler = scheduler;
		scheduler->workerContexts[i].threadIndex = i + 1;

		char name[32];
		snprintf( name, sizeof( name ), "rebox3d_worker_%02d", i + 1 );
		scheduler->threads[i] = r3CreateThread( r3SchedulerWorkerMain, scheduler->workerContexts + i, name );
	}

	return scheduler;
}

void r3DestroyScheduler( r3Scheduler* scheduler )
{
	r3AtomicStoreInt( &scheduler->shutdown, 1 );

	// Wake all background threads so they see the shutdown flag
	for ( int i = 0; i < scheduler->threadCount; ++i )
	{
		r3SignalSemaphore( scheduler->taskSemaphore );
	}

	for ( int i = 0; i < scheduler->threadCount; ++i )
	{
		r3JoinThread( scheduler->threads[i] );
		scheduler->threads[i] = NULL;
	}

	r3DestroySemaphore( scheduler->taskSemaphore );
	r3Free( scheduler, sizeof( r3Scheduler ) );
}

void r3ResetScheduler( r3Scheduler* scheduler )
{
	r3AtomicStoreInt( &scheduler->nextSlot, 0 );
}

void* r3SchedulerEnqueueTask( r3TaskCallback* task, void* taskContext, void* userContext, const char* name )
{
	R3_UNUSED( name );
	r3Scheduler* scheduler = userContext;

	int slot = r3AtomicFetchAddInt( &scheduler->nextSlot, 1 );
	R3_ASSERT( slot < R3_MAX_TASKS );

	r3SchedulerTask* schedulerTask = scheduler->tasks + slot;
	schedulerTask->callback = task;
	schedulerTask->taskContext = taskContext;

	// Memory fence: status must be published after callback and context are written
	r3AtomicStoreInt( &schedulerTask->status, r3_schedulerPending );

	// One wake per enqueue is enough: at most one worker picks up each task.
	r3SignalSemaphore( scheduler->taskSemaphore );

	return schedulerTask;
}

void r3SchedulerFinishTask( void* userTask, void* userContext )
{
	if ( userTask == NULL )
	{
		return;
	}

	r3Scheduler* scheduler = userContext;
	r3SchedulerTask* waitTask = userTask;

	// Main thread helps execute any available work while waiting for the
	// target task to complete. This keeps the main thread from idling when
	// background threads are busy on other tasks from the same phase.
	while ( r3AtomicLoadInt( &waitTask->status ) != r3_schedulerComplete )
	{
		if ( r3SchedulerExecuteOne( scheduler ) == false )
		{
			r3Yield();
		}
	}
}
