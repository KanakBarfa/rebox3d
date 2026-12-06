// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "id_pool.h"

r3IdPool r3CreateIdPool( void )
{
	r3IdPool pool = { 0 };
	r3Array_Reserve( pool.freeArray, 32 );
	return pool;
}

void r3DestroyIdPool( r3IdPool* pool )
{
	r3Array_Destroy( pool->freeArray );
	*pool = (r3IdPool){ 0 };
}

int r3AllocId( r3IdPool* pool )
{
	int count = pool->freeArray.count;
	if ( count > 0 )
	{
		int id = r3Array_Pop( pool->freeArray );
		return id;
	}

	int id = pool->nextIndex;
	pool->nextIndex += 1;
	return id;
}

void r3FreeId( r3IdPool* pool, int id )
{
	R3_ASSERT( pool->nextIndex > 0 );
	R3_ASSERT( 0 <= id && id < pool->nextIndex );

	// todo does not work with assertion above
	// should probably be `id == pool->nextIndex - 1`
	if ( id == pool->nextIndex )
	{
		pool->nextIndex -= 1;
		return;
	}

	r3Array_Push( pool->freeArray, id );
}

#if R3_ENABLE_VALIDATION

void r3ValidateFreeId( const r3IdPool* pool, int id )
{
	int freeCount = pool->freeArray.count;
	for ( int i = 0; i < freeCount; ++i )
	{
		if ( pool->freeArray.data[i] == id )
		{
			return;
		}
	}

	R3_ASSERT( 0 );
}

#else

void r3ValidateFreeId( const r3IdPool* pool, int id )
{
	R3_UNUSED( pool );
	R3_UNUSED( id );
}

#endif
