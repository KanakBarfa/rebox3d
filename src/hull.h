// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/types.h"

#include <stddef.h>

// Big enough to handle AVX2.
#define R3_HULL_SOA_PADDING 8

static inline int r3GetHullSoaStride( int count )
{
	return ( count + R3_HULL_SOA_PADDING - 1 ) & ~( R3_HULL_SOA_PADDING - 1 );
}

uint64_t r3HashHullData( const r3HullData* hull );
bool r3CompareHullData( const r3HullData* hull1, const r3HullData* hull2 );

struct r3Contraction;
// Build transient SAT geometry without changing the rest hull or its topology.
void r3MakeContractedHull( r3HullData* target, const r3HullData* source,
						   const struct r3Contraction* contraction, r3Vec3 localCenter );

// Map keyed by hull content. The world hull database uses the value as a reference count,
// while compound baking stores uses the value as a byte offset. Implementation is in hull.c.
#define NAME r3HullMap
#define KEY_TY const r3HullData*
#define VAL_TY int
#define HEADER_MODE
#include "verstable.h"

// Total map allocation in bytes, excluding the stored hull data
size_t r3HullMapByteCount( r3HullMap* map );
