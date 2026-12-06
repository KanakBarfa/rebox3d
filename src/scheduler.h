// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

typedef void r3TaskCallback( void* taskContext );
typedef struct r3Scheduler r3Scheduler;

r3Scheduler* r3CreateScheduler( int workerCount );
void r3DestroyScheduler( r3Scheduler* scheduler );
void r3ResetScheduler( r3Scheduler* scheduler );

// See r3EnqueueTaskCallback and r3FinishTaskCallback
void* r3SchedulerEnqueueTask( r3TaskCallback* task, void* taskContext, void* userContext, const char* name );
void r3SchedulerFinishTask( void* userTask, void* userContext );
