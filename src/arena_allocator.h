// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once
#include "rebox3d/base.h"
#include "container.h"

#include <stdbool.h>
#include <stddef.h>

#define R3_MAX_STACK_ENTRIES 32

typedef struct r3StackEntry
{
	char* data;
	const char* name;
	int size;
	bool usedMalloc;
} r3StackEntry;

// This is a stack-like arena allocator used for fast per step allocations.
// You must nest allocate/free pairs. The code will R3_ASSERT
// if you try to interleave multiple allocate/free pairs.
// This allocator uses the heap if space is insufficient.
// I could remove the need to free entries individually.
typedef struct r3Stack
{
	char* memory;
	int capacity;
	int index;

	int allocation;
	int maxAllocation;

	r3StackEntry entries[R3_MAX_STACK_ENTRIES];
	int entryCount;
} r3Stack;

// Heap-allocated fallback block tracked when an arena bump overflows.
typedef struct r3OverflowBlock
{
	char* data;
	int size;
} r3OverflowBlock;

r3DeclareArray( r3OverflowBlock );

// Shared, heap-allocated state co-owned by every copy of a r3Arena.
// r3Arena is passed by value so its bump pointer auto-restores on
// function return, but overflow tracking and watermarks must persist
// across copies -- hence this pointer-shared block.
typedef struct r3ArenaSharedState
{
	r3Array( r3OverflowBlock ) overflows;
	int maxIndex;          // high water mark of the bump pointer this step
	int overflowBytes;     // total bytes in overflow blocks this step
	int peakDemand;        // all-time peak of (maxIndex + overflowBytes), survives sync
} r3ArenaSharedState;

typedef struct r3Arena
{
	char* memory;
	int capacity;
	int index;
	r3ArenaSharedState* shared;
} r3Arena;

// 16-byte alignment for SSE2 + typical struct alignment.
#define R3_ARENA_ALIGNMENT 16

r3Stack r3CreateStack( int capacity );
void r3DestroyStack( r3Stack* stack );

void* r3StackAlloc( r3Stack* stack, int size, const char* name );
void r3StackFree( r3Stack* stack, void* mem );

// Grow the stack based on usage
void r3GrowStack( r3Stack* stack );

int r3GetStackCapacity( r3Stack* stack );
int r3GetStackAllocation( r3Stack* stack );
int r3GetMaxStackAllocation( r3Stack* stack );

r3Arena r3CreateArena( int capacity );
void r3DestroyArena( r3Arena* arena );

// Heap-allocate an overflow block, register it in the shared state, return it.
void* r3ArenaOverflowAlloc( r3Arena* arena, int size );

// Call between simulation steps. Frees this step's overflow blocks and grows
// the backing capacity if last step's demand (maxIndex + overflowBytes) exceeded it.
void r3ArenaSync( r3Arena* arena );

static inline void* r3Bump( r3Arena* arena, int size )
{
	if ( size == 0 )
	{
		return NULL;
	}

	int aligned = ( arena->index + ( R3_ARENA_ALIGNMENT - 1 ) ) & ~( R3_ARENA_ALIGNMENT - 1 );

	if ( aligned + size > arena->capacity )
	{
		return r3ArenaOverflowAlloc( arena, size );
	}

	arena->index = aligned + size;
	if ( arena->index > arena->shared->maxIndex )
	{
		arena->shared->maxIndex = arena->index;
	}
	return arena->memory + aligned;
}
