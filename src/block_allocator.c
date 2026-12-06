// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "block_allocator.h"

#include "core.h"

r3BlockAllocator r3CreateBlockAllocator( int elementSize, int initialCount )
{
	R3_ASSERT( elementSize >= (int)sizeof( void* ) );

	// The free list stores a pointer inside each element, so the stride must keep every element aligned.
	// Blocks come from r3Alloc, so a stride that is a multiple of R3_BLOCK_ALIGNMENT aligns all elements.
	elementSize = ( ( elementSize - 1 ) | ( R3_BLOCK_ALIGNMENT - 1 ) ) + 1;

	r3BlockAllocator allocator = { 0 };

	r3Array_Create( allocator.blocks );
	allocator.elementSize = elementSize;
	allocator.freeList = NULL;
	allocator.nextIndex = 0;
	allocator.allocationCount = 0;

	if ( initialCount > 0 )
	{
		int count = ( initialCount + R3_BLOCK_SIZE - 1 ) >> R3_BLOCK_EXPONENT;
		r3Array_Resize( allocator.blocks, count );

		for ( int i = 0; i < allocator.blocks.count; ++i )
		{
			allocator.blocks.data[i].memory = r3Alloc( R3_BLOCK_SIZE * elementSize );
		}
	}

	return allocator;
}

void r3DestroyBlockAllocator( r3BlockAllocator* allocator )
{
	for ( int i = 0; i < allocator->blocks.count; ++i )
	{
		r3Free( allocator->blocks.data[i].memory, R3_BLOCK_SIZE * allocator->elementSize );
	}

	r3Array_Destroy( allocator->blocks );
}

void* r3AllocateElement( r3BlockAllocator* allocator )
{
	R3_ASSERT( allocator != NULL );

	allocator->allocationCount += 1;

	// Pop from free list first
	if ( allocator->freeList != NULL )
	{
		void* element = allocator->freeList;
		allocator->freeList = *(void**)element;
		return element;
	}

	int index = allocator->nextIndex++;

	int requiredBlockCount = ( index >> R3_BLOCK_EXPONENT ) + 1;

	if ( requiredBlockCount > allocator->blocks.count )
	{
		int oldCount = allocator->blocks.count;
		r3Array_Resize( allocator->blocks, requiredBlockCount );

		for ( int i = oldCount; i < requiredBlockCount; ++i )
		{
			allocator->blocks.data[i].memory = r3Alloc( R3_BLOCK_SIZE * allocator->elementSize );
		}
	}

	int blockIndex = index >> R3_BLOCK_EXPONENT;
	int blockOffset = index & ( R3_BLOCK_SIZE - 1 );

	return allocator->blocks.data[blockIndex].memory + blockOffset * allocator->elementSize;
}

void r3FreeElement( r3BlockAllocator* allocator, void* element )
{
	R3_ASSERT( allocator != NULL );
	R3_ASSERT( element != NULL );
	R3_ASSERT( allocator->allocationCount > 0 );
	R3_ASSERT( ( (uintptr_t)element & ( R3_BLOCK_ALIGNMENT - 1 ) ) == 0 );

	allocator->allocationCount -= 1;

	// Push onto free list
	*(void**)element = allocator->freeList;
	allocator->freeList = element;
}
