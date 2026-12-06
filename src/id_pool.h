// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"

typedef struct r3IdPool
{
	r3Array( int ) freeArray;
	int nextIndex;
} r3IdPool;

r3IdPool r3CreateIdPool( void );
void r3DestroyIdPool( r3IdPool* pool );

int r3AllocId( r3IdPool* pool );
void r3FreeId( r3IdPool* pool, int id );
void r3ValidateFreeId( const r3IdPool* pool, int id );

static inline int r3GetIdCount( const r3IdPool* pool )
{
	return pool->nextIndex - pool->freeArray.count;
}

static inline int r3GetIdCapacity( const r3IdPool* pool )
{
	return pool->nextIndex;
}

static inline int r3GetIdBytes( const r3IdPool* pool )
{
	return r3Array_ByteCount( pool->freeArray );
}
