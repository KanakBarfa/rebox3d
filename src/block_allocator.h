// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"

#include "rebox3d/base.h"

#define R3_BLOCK_EXPONENT 8
#define R3_BLOCK_SIZE ( 1 << R3_BLOCK_EXPONENT )
#define R3_BLOCK_ALIGNMENT 16

typedef struct r3Block
{
	char* memory;
} r3Block;

r3DeclareArray( r3Block );

typedef struct r3BlockAllocator
{
	r3Array( r3Block ) blocks;
	void* freeList;
	int elementSize;
	int nextIndex;
	int allocationCount;
} r3BlockAllocator;

// Element must be large enough to hold a pointer. The element size is rounded up to R3_BLOCK_ALIGNMENT.
r3BlockAllocator r3CreateBlockAllocator( int elementSize, int initialCount );
void r3DestroyBlockAllocator( r3BlockAllocator* allocator );

// Returns one element of elementSize contiguous bytes. Address is stable until freed.
void* r3AllocateElement( r3BlockAllocator* allocator );
void r3FreeElement( r3BlockAllocator* allocator, void* element );
