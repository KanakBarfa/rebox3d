// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/base.h"
#include "rebox3d/constants.h"

#include <stdbool.h>
#include <stdint.h>

// I need a good hash because the keys are built from pairs of increasing integers.
// A simple hash like hash = (integer1 XOR integer2) has many collisions.
// https://lemire.me/blog/2018/08/15/fast-strongly-universal-64-bit-hashing-everywhere/
// https://preshing.com/20130107/this-hash-set-is-faster-than-a-judy-array/
// todo try: https://www.jandrewrogers.com/2019/02/12/fast-perfect-hashing/
// todo try:
// https://probablydance.com/2018/06/16/fibonacci-hashing-the-optimization-that-the-world-forgot-or-a-better-alternative-to-integer-modulo/
R3_FORCE_INLINE uint32_t r3KeyHash( uint64_t key )
{
	uint64_t h = key;
	h ^= h >> 33;
	h *= 0xff51afd7ed558ccdL;
	h ^= h >> 33;
	h *= 0xc4ceb9fe1a85ec53L;
	h ^= h >> 33;

	return (uint32_t)h;
}

typedef struct r3SetItem
{
	uint64_t key;
	uint32_t hash;
} r3SetItem;

typedef struct r3HashSet
{
	r3SetItem* items;
	uint32_t capacity;
	uint32_t count;
} r3HashSet;

#define R3_SHAPE_MASK ( R3_MAX_SHAPES - 1 )
#define R3_CHILD_MASK ( R3_MAX_CHILD_SHAPES - 1 )

static inline uint64_t r3ShapePairKey( int s1, int s2, int c )
{
	if (s1 < s2)
	{
		return ( (uint64_t)( R3_SHAPE_MASK & s1 ) << ( 64 - R3_SHAPE_POWER ) ) |
			   ( (uint64_t)( R3_SHAPE_MASK & s2 ) << ( 64 - 2 * R3_SHAPE_POWER ) ) | ( (uint64_t)( R3_CHILD_MASK & c ) );
	}

	return ( (uint64_t)( R3_SHAPE_MASK & s2 ) << ( 64 - R3_SHAPE_POWER ) ) |
		   ( (uint64_t)( R3_SHAPE_MASK & s1 ) << ( 64 - 2 * R3_SHAPE_POWER ) ) |
		   ( (uint64_t)( R3_CHILD_MASK & c ) );
}

r3HashSet r3CreateSet( int32_t capacity );
void r3DestroySet( r3HashSet* set );

void r3ClearSet( r3HashSet* set );

// Returns true if key was already in set
bool r3AddKey( r3HashSet* set, uint64_t key );

// Returns true if the key was found
bool r3RemoveKey( r3HashSet* set, uint64_t key );

bool r3ContainsKey( const r3HashSet* set, uint64_t key );
bool r3ContainsHashedKey( const r3HashSet* set, uint64_t key, uint32_t hash );

int r3GetHashSetBytes( r3HashSet* set );
