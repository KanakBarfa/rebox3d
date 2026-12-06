// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "arena_allocator.h"

#include "core.h"

#include <stdbool.h>
#include <stddef.h>

r3Stack r3CreateStack( int capacity )
{
	R3_ASSERT( capacity >= 0 );
	r3Stack stack = { 0 };
	stack.capacity = capacity;
	stack.memory = (char*)r3Alloc( capacity );
	return stack;
}

void r3DestroyStack( r3Stack* stack )
{
	r3Free( stack->memory, stack->capacity );
}

void* r3StackAlloc( r3Stack* stack, int size, const char* name )
{
	if ( stack->entryCount == R3_MAX_STACK_ENTRIES )
	{
		R3_ASSERT( false );
		return NULL;
	}

	int alignedSize = ( ( size - 1 ) | ( R3_ALIGNMENT - 1 ) ) + 1;

	r3StackEntry entry;
	entry.size = alignedSize;
	entry.name = name;
	if ( stack->index + alignedSize > stack->capacity )
	{
		// fall back to the heap (undesirable)
		entry.data = (char*)r3Alloc( alignedSize );
		entry.usedMalloc = true;

		R3_ASSERT( ( (uintptr_t)entry.data & ( R3_ALIGNMENT - 1 ) ) == 0 );
	}
	else
	{
		entry.data = stack->memory + stack->index;
		entry.usedMalloc = false;
		stack->index += alignedSize;

		R3_ASSERT( ( (uintptr_t)entry.data & ( R3_ALIGNMENT - 1 ) ) == 0 );
	}

	stack->allocation += alignedSize;
	if ( stack->allocation > stack->maxAllocation )
	{
		stack->maxAllocation = stack->allocation;
	}

	stack->entries[stack->entryCount] = entry;
	stack->entryCount += 1;
	return entry.data;
}

void r3StackFree( r3Stack* stack, void* mem )
{
	int entryCount = stack->entryCount;
	R3_ASSERT( entryCount > 0 );
	r3StackEntry* entry = stack->entries + ( entryCount - 1 );
	R3_ASSERT( mem == entry->data );
	if ( entry->usedMalloc )
	{
		r3Free( mem, entry->size );
	}
	else
	{
		stack->index -= entry->size;
	}
	stack->allocation -= entry->size;
	stack->entryCount -= 1;
}

void r3GrowStack( r3Stack* stack )
{
	// Stack must not be in use
	R3_ASSERT( stack->allocation == 0 );

	if ( stack->maxAllocation > stack->capacity )
	{
		r3Free( stack->memory, stack->capacity );
		stack->capacity = stack->maxAllocation + stack->maxAllocation / 2;
		stack->memory = (char*)r3Alloc( stack->capacity );
	}
}

int r3GetStackCapacity( r3Stack* stack )
{
	return stack->capacity;
}

int r3GetStackAllocation( r3Stack* stack )
{
	return stack->allocation;
}

int r3GetMaxStackAllocation( r3Stack* stack )
{
	return stack->maxAllocation;
}

r3Arena r3CreateArena( int capacity )
{
	int c = capacity > 8 ? capacity : 8;
	r3ArenaSharedState* shared = (r3ArenaSharedState*)r3Alloc( sizeof( r3ArenaSharedState ) );
	*shared = (r3ArenaSharedState){ 0 };

	return (r3Arena){
		.memory = (char*)r3Alloc( c ),
		.capacity = c,
		.index = 0,
		.shared = shared,
	};
}

void r3DestroyArena( r3Arena* arena )
{
	r3ArenaSharedState* shared = arena->shared;
	if ( shared != NULL )
	{
		for ( int i = 0; i < shared->overflows.count; ++i )
		{
			r3Free( shared->overflows.data[i].data, shared->overflows.data[i].size );
		}
		r3Array_Destroy( shared->overflows );
		r3Free( shared, sizeof( r3ArenaSharedState ) );
	}
	r3Free( arena->memory, arena->capacity );
	*arena = (r3Arena){ 0 };
}

void* r3ArenaOverflowAlloc( r3Arena* arena, int size )
{
	r3ArenaSharedState* shared = arena->shared;
	char* data = (char*)r3Alloc( size );
	r3OverflowBlock block = { data, size };
	r3Array_Push( shared->overflows, block );
	shared->overflowBytes += size;
	return data;
}

void r3ArenaSync( r3Arena* arena )
{
	r3ArenaSharedState* shared = arena->shared;

	for ( int i = 0; i < shared->overflows.count; ++i )
	{
		r3Free( shared->overflows.data[i].data, shared->overflows.data[i].size );
	}
	r3Array_Clear( shared->overflows );

	int demand = shared->maxIndex + shared->overflowBytes;
	if ( demand > shared->peakDemand )
	{
		shared->peakDemand = demand;
	}
	if ( demand > arena->capacity )
	{
		r3Free( arena->memory, arena->capacity );
		int newCapacity = demand + demand / 2;
		arena->memory = (char*)r3Alloc( newCapacity );
		arena->capacity = newCapacity;
	}

	arena->index = 0;
	shared->maxIndex = 0;
	shared->overflowBytes = 0;
}
