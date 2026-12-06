// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "core.h"

#include <stdint.h>
#include <stdbool.h>

// Bit set provides fast operations on large arrays of bits.
typedef struct r3BitSet
{
	uint64_t* bits;
	uint32_t blockCapacity;
	uint32_t blockCount;
} r3BitSet;


r3BitSet r3CreateBitSet( uint32_t bitCapacity );
void r3DestroyBitSet( r3BitSet* bitSet );
void r3SetBitCountAndClear( r3BitSet* bitSet, uint32_t bitCount );
void r3InPlaceUnion( r3BitSet* setA, const r3BitSet* setB );
void r3GrowBitSet( r3BitSet* bitSet, uint32_t blockCount );
int r3CountSetBits( r3BitSet* bitSet );

static inline void r3SetBit( r3BitSet* bitSet, uint32_t bitIndex )
{
	uint32_t blockIndex = bitIndex / 64;
	R3_ASSERT( blockIndex < bitSet->blockCount );
	bitSet->bits[blockIndex] |= ( (uint64_t)1 << bitIndex % 64 );
}

static inline void r3SetBitGrow( r3BitSet* bitSet, uint32_t bitIndex )
{
	uint32_t blockIndex = bitIndex / 64;
	if ( blockIndex >= bitSet->blockCount )
	{
		r3GrowBitSet( bitSet, blockIndex + 1 );
	}
	bitSet->bits[blockIndex] |= ( (uint64_t)1 << bitIndex % 64 );
}

static inline void r3ClearBit( r3BitSet* bitSet, uint32_t bitIndex )
{
	uint32_t blockIndex = bitIndex / 64;
	if ( blockIndex >= bitSet->blockCount )
	{
		return;
	}
	bitSet->bits[blockIndex] &= ~( (uint64_t)1 << bitIndex % 64 );
}

static inline bool r3GetBit( const r3BitSet* bitSet, uint32_t bitIndex )
{
	uint32_t blockIndex = bitIndex / 64;
	if ( blockIndex >= bitSet->blockCount )
	{
		return false;
	}
	return ( bitSet->bits[blockIndex] & ( (uint64_t)1 << bitIndex % 64 ) ) != 0;
}

static inline int r3GetBitSetBytes( r3BitSet* bitSet )
{
	return bitSet->blockCapacity * sizeof( uint64_t );
}
