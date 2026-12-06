// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "table.h"

#include "bitset.h"
#include "core.h"
#include "ctz.h"
#include "platform.h"

#include <string.h>

#if R3_DEBUG
r3AtomicInt r3_probeCount;
#endif

_Static_assert( 2 * R3_SHAPE_POWER + R3_CHILD_POWER == 64, "compound power" );
_Static_assert( R3_CHILD_POWER > 8, "compound child power" );

r3HashSet r3CreateSet( int32_t capacity )
{
	r3HashSet set = { 0 };

	// Capacity must be a power of 2
	if ( capacity > 16 )
	{
		set.capacity = r3RoundUpPowerOf2( capacity );
	}
	else
	{
		set.capacity = 16;
	}

	set.count = 0;
	set.items = (r3SetItem*)r3Alloc( set.capacity * sizeof( r3SetItem ) );
	memset( set.items, 0, set.capacity * sizeof( r3SetItem ) );

	return set;
}

void r3DestroySet( r3HashSet* set )
{
	r3Free( set->items, set->capacity * sizeof( r3SetItem ) );
	set->items = NULL;
	set->count = 0;
	set->capacity = 0;
}

void r3ClearSet( r3HashSet* set )
{
	set->count = 0;
	memset( set->items, 0, set->capacity * sizeof( r3SetItem ) );
}

static int32_t r3FindSlot( const r3HashSet* set, uint64_t key, uint32_t hash )
{
	uint32_t capacity = set->capacity;
	int32_t index = hash & ( capacity - 1 );
	const r3SetItem* items = set->items;
	while ( items[index].hash != 0 && items[index].key != key )
	{
#if R3_DEBUG
		r3AtomicFetchAddInt( &r3_probeCount, 1 );
#endif
		index = ( index + 1 ) & ( capacity - 1 );
	}

	return index;
}

static void r3AddKeyHaveCapacity( r3HashSet* set, uint64_t key, uint32_t hash )
{
	int32_t index = r3FindSlot( set, key, hash );
	r3SetItem* items = set->items;
	R3_ASSERT( items[index].hash == 0 );

	items[index].key = key;
	items[index].hash = hash;
	set->count += 1;
}

static void r3GrowTable( r3HashSet* set )
{
	uint32_t oldCount = set->count;
	R3_UNUSED( oldCount );

	uint32_t oldCapacity = set->capacity;
	r3SetItem* oldItems = set->items;

	set->count = 0;
	// Capacity must be a power of 2
	set->capacity = 2 * oldCapacity;
	set->items = (r3SetItem*)r3Alloc( set->capacity * sizeof( r3SetItem ) );
	memset( set->items, 0, set->capacity * sizeof( r3SetItem ) );

	// Transfer items into new array
	for ( uint32_t i = 0; i < oldCapacity; ++i )
	{
		r3SetItem* item = oldItems + i;
		if ( item->hash == 0 )
		{
			// this item was empty
			continue;
		}

		r3AddKeyHaveCapacity( set, item->key, item->hash );
	}

	R3_ASSERT( set->count == oldCount );

	r3Free( oldItems, oldCapacity * sizeof( r3SetItem ) );
}

bool r3ContainsKey( const r3HashSet* set, uint64_t key )
{
	// key of zero is a sentinel
	R3_ASSERT( key != 0 );
	uint32_t hash = r3KeyHash( key );
	int32_t index = r3FindSlot( set, key, hash );
	return set->items[index].key == key;
}

// The caller already has the hash, which lets a batch prefetch the slots before probing them.
bool r3ContainsHashedKey( const r3HashSet* set, uint64_t key, uint32_t hash )
{
	R3_ASSERT( key != 0 );
	R3_ASSERT( hash == r3KeyHash( key ) );
	int32_t index = r3FindSlot( set, key, hash );
	return set->items[index].key == key;
}

int r3GetHashSetBytes( r3HashSet* set )
{
	return set->capacity * (int)sizeof( r3SetItem );
}

bool r3AddKey( r3HashSet* set, uint64_t key )
{
	// key of zero is a sentinel
	R3_ASSERT( key != 0 );

	uint32_t hash = r3KeyHash( key );
	R3_ASSERT( hash != 0 );

	int32_t index = r3FindSlot( set, key, hash );
	if ( set->items[index].hash != 0 )
	{
		// Already in set
		R3_ASSERT( set->items[index].hash == hash && set->items[index].key == key );
		return true;
	}

	if ( 2 * set->count >= set->capacity )
	{
		r3GrowTable( set );
	}

	r3AddKeyHaveCapacity( set, key, hash );
	return false;
}

// See https://en.wikipedia.org/wiki/Open_addressing
bool r3RemoveKey( r3HashSet* set, uint64_t key )
{
	uint32_t hash = r3KeyHash( key );
	int32_t i = r3FindSlot( set, key, hash );
	r3SetItem* items = set->items;
	if ( items[i].hash == 0 )
	{
		// Not in set
		return false;
	}

	// Mark item i as unoccupied
	items[i].key = 0;
	items[i].hash = 0;

	R3_ASSERT( set->count > 0 );
	set->count -= 1;

	// Attempt to fill item i
	int32_t j = i;
	uint32_t capacity = set->capacity;
	for ( ;; )
	{
		j = ( j + 1 ) & ( capacity - 1 );
		if ( items[j].hash == 0 )
		{
			break;
		}

		// k is the first item for the hash of j
		int32_t k = items[j].hash & ( capacity - 1 );

		// determine if k lies cyclically in (i,j]
		// i <= j: | i..k..j |
		// i > j: |.k..j  i....| or |....j     i..k.|
		if ( i <= j )
		{
			if ( i < k && k <= j )
			{
				continue;
			}
		}
		else
		{
			if ( i < k || k <= j )
			{
				continue;
			}
		}

		// Move j into i
		items[i] = items[j];

		// Mark item j as unoccupied
		items[j].key = 0;
		items[j].hash = 0;

		i = j;
	}

	return true;
}

// This function is here because ctz.h is included by
// this file but not in bitset.c
int r3CountSetBits( r3BitSet* bitSet )
{
	int popCount = 0;
	uint32_t blockCount = bitSet->blockCount;
	for ( uint32_t i = 0; i < blockCount; ++i )
	{
		popCount += r3PopCount64( bitSet->bits[i] );
	}

	return popCount;
}
