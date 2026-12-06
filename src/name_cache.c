// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "name_cache.h"

#include "recording.h"

#include <string.h>

#define NAME r3NameMap
#define KEY_TY uint32_t
#define VAL_TY int
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

#define FNV32_OFFSET_BASIS 0x811c9dc5u
#define FNV32_PRIME 0x01000193u

// This is designed to hash small strings and while avoiding collisions
// for a 32-bit hash.
// Note: changing this will break recordings
uint32_t r3Hash32( const void* data, size_t length )
{
	// Cast to unsigned to avoid sign extension
	const unsigned char* p = data;

	// FNV-1a
	uint32_t h = FNV32_OFFSET_BASIS;
	for ( size_t i = 0; i < length; ++i )
	{
		h ^= p[i];
		h *= FNV32_PRIME;
	}

	// Murmur3 finalizer to help with short strings
	h ^= h >> 16;
	h *= 0x85ebca6bu;
	h ^= h >> 13;
	h *= 0xc2b2ae35u;
	h ^= h >> 16;
	return h;
}

r3NameCache r3CreateNameCache( void )
{
	r3NameCache cache = { 0 };
	r3Array_Create( cache.entries );

	r3NameMap* map = r3Alloc( sizeof( r3NameMap ) );
	r3NameMap_init( map );
	cache.map = map;
	return cache;
}

void r3DestroyNameCache( r3NameCache* cache )
{
	int count = cache->entries.count;
	for ( int i = 0; i < count; ++i )
	{
		r3NameEntry* entry = cache->entries.data + i;
		r3Free( entry->name, entry->length + 1 );
	}

	r3Array_Destroy( cache->entries );
	r3NameMap_cleanup( (r3NameMap*)cache->map );
	r3Free( cache->map, sizeof( r3NameMap ) );
}

uint32_t r3AddName( r3NameCache* cache, const char* name )
{
	if ( name == NULL || name[0] == 0 )
	{
		return R3_NULL_NAME;
	}

	size_t length = strlen( name );
	uint32_t id = r3Hash32( name, length );

	id = id == 0 ? 1 : id;

	r3NameMap* map = cache->map;
	r3NameMap_itr itr = r3NameMap_get( map, id );
	if ( r3NameMap_is_end( itr ) == false )
	{
		if ( strcmp( cache->entries.data[itr.data->val].name, name ) != 0 )
		{
			// Different name, same hash
			r3Log( "Hash collision on %s", name );
		}
		return id;
	}

	char* clone = r3Alloc( length + 1 );
	memcpy( clone, name, length + 1 );
	int index = cache->entries.count;
	r3NameEntry entry = {
		.hash = id,
		.name = clone,
		.length = (int)length,
	};

	r3Array_Push( cache->entries, entry );

	r3NameMap_insert( map, id, index );
	return id;
}

const char* r3FindName( const r3NameCache* cache, uint32_t id )
{
	r3NameMap* map = cache->map;
	r3NameMap_itr itr = r3NameMap_get( map, id );
	if ( r3NameMap_is_end( itr ) == false )
	{
		int index = itr.data->val;
		const r3NameEntry* entry = r3Array_Get( cache->entries, index );
		return entry->name;
	}

	return NULL;
}

void r3LoadName( r3NameCache* cache, uint32_t id, char* name, int length )
{
	if ( name == NULL )
	{
		return;
	}

	if ( name[0] == 0 || id == R3_NULL_NAME )
	{
		r3Free( name, length + 1 );
		return;
	}

	r3NameMap* map = cache->map;
	r3NameMap_itr itr = r3NameMap_get( map, id );
	if ( r3NameMap_is_end( itr ) == false )
	{
		r3Free( name, length + 1 );
		return;
	}

	int index = cache->entries.count;
	r3NameEntry entry = {
		.hash = id,
		.name = name,
		.length = length,
	};

	r3Array_Push( cache->entries, entry );
	r3NameMap_insert( map, id, index );
}
