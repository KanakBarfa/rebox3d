// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include <stdint.h>

// Note: this file should be stand-alone

/**
 * @defgroup id Ids
 * These ids serve as handles to internal ReBox3d objects.
 * These should be considered opaque data and passed by value.
 * Include this header if you need the id types and not the whole ReBox3d API.
 * All ids are considered null if initialized to zero.
 *
 * For example in C++:
 *
 * @code{.cxx}
 * r3WorldId worldId = {};
 * @endcode
 *
 * Or in C:
 *
 * @code{.c}
 * r3WorldId worldId = {0};
 * @endcode
 *
 * These are both considered null.
 *
 * @warning Do not use the internals of these ids. They are subject to change. Ids should be treated as opaque objects.
 * @warning You should use ids to access objects in ReBox3d. Do not access files within the src folder. Such usage is unsupported.
 * @{
 */

/// World id references a world instance. This should be treated as an opaque handle.
typedef struct r3WorldId
{
	uint16_t index1;
	uint16_t generation;
} r3WorldId;

/// Body id references a body instance. This should be treated as an opaque handle.
typedef struct r3BodyId
{
	int32_t index1;
	uint16_t world0;
	uint16_t generation;
} r3BodyId;

/// Shape id references a shape instance. This should be treated as an opaque handle.
typedef struct r3ShapeId
{
	int32_t index1;
	uint16_t world0;
	uint16_t generation;
} r3ShapeId;

/// Joint id references a joint instance. This should be treated as an opaque handle.
typedef struct r3JointId
{
	int32_t index1;
	uint16_t world0;
	uint16_t generation;
} r3JointId;

/// Contact id references a contact instance. This should be treated as an opaque handle.
typedef struct r3ContactId
{
	int32_t index1;
	uint16_t world0;
	int16_t padding;
	uint32_t generation;
} r3ContactId;

// clang-format off
#ifdef __cplusplus
	/// A null id. Works for any id type.
	#define R3_NULL_ID {}
	#define R3_ID_INLINE inline
#else
	/// A null id. Works for any id type.
	#define R3_NULL_ID { 0 }

	/// This macro bridges C and C++ inline functions. C++ has the one definition rule that C lacks.
	#define R3_ID_INLINE static inline
#endif
// clang-format on

/// Use these to make your identifiers null.
/// You may also use zero initialization to get null.
static const r3WorldId r3_nullWorldId = R3_NULL_ID;
static const r3BodyId r3_nullBodyId = R3_NULL_ID;
static const r3ShapeId r3_nullShapeId = R3_NULL_ID;
static const r3JointId r3_nullJointId = R3_NULL_ID;
static const r3ContactId r3_nullContactId = R3_NULL_ID;

/// Macro to determine if any id is null.
#define R3_IS_NULL( id ) ( ( id ).index1 == 0 )

/// Macro to determine if any id is non-null.
#define R3_IS_NON_NULL( id ) ( ( id ).index1 != 0 )

/// Compare two ids for equality. Doesn't work for r3WorldId. Don't mix types.
#define R3_ID_EQUALS( id1, id2 )                                                                                                 \
	( ( id1 ).index1 == ( id2 ).index1 && ( id1 ).world0 == ( id2 ).world0 && ( id1 ).generation == ( id2 ).generation )

/// Store a world id into a uint32_t.
R3_ID_INLINE uint32_t r3StoreWorldId( r3WorldId id )
{
	return ( (uint32_t)id.index1 << 16 ) | (uint32_t)id.generation;
}

/// Load a uint32_t into a world id.
R3_ID_INLINE r3WorldId r3LoadWorldId( uint32_t x )
{
	r3WorldId id = { (uint16_t)( x >> 16 ), (uint16_t)( x ) };
	return id;
}

/// Store a body id into a uint64_t.
R3_ID_INLINE uint64_t r3StoreBodyId( r3BodyId id )
{
	return ( (uint64_t)id.index1 << 32 ) | ( (uint64_t)id.world0 ) << 16 | (uint64_t)id.generation;
}

/// Load a uint64_t into a body id.
R3_ID_INLINE r3BodyId r3LoadBodyId( uint64_t x )
{
	r3BodyId id = { (int32_t)( x >> 32 ), (uint16_t)( x >> 16 ), (uint16_t)( x ) };
	return id;
}

/// Store a shape id into a uint64_t.
R3_ID_INLINE uint64_t r3StoreShapeId( r3ShapeId id )
{
	return ( (uint64_t)id.index1 << 32 ) | ( (uint64_t)id.world0 ) << 16 | (uint64_t)id.generation;
}

/// Load a uint64_t into a shape id.
R3_ID_INLINE r3ShapeId r3LoadShapeId( uint64_t x )
{
	r3ShapeId id = { (int32_t)( x >> 32 ), (uint16_t)( x >> 16 ), (uint16_t)( x ) };
	return id;
}

/// Store a joint id into a uint64_t.
R3_ID_INLINE uint64_t r3StoreJointId( r3JointId id )
{
	return ( (uint64_t)id.index1 << 32 ) | ( (uint64_t)id.world0 ) << 16 | (uint64_t)id.generation;
}

/// Load a uint64_t into a joint id.
R3_ID_INLINE r3JointId r3LoadJointId( uint64_t x )
{
	r3JointId id = { (int32_t)( x >> 32 ), (uint16_t)( x >> 16 ), (uint16_t)( x ) };
	return id;
}

/// Store a contact id into three uint32 values
R3_ID_INLINE void r3StoreContactId( r3ContactId id, uint32_t values[3] )
{
	values[0] = (uint32_t)id.index1;
	values[1] = (uint32_t)id.world0;
	values[2] = (uint32_t)id.generation;
}

/// Load a contact id from three uint32 values.
R3_ID_INLINE r3ContactId r3LoadContactId( uint32_t values[3] )
{
	r3ContactId id;
	id.index1 = (int32_t)values[0];
	id.world0 = (uint16_t)values[1];
	id.padding = 0;
	id.generation = (uint32_t)values[2];
	return id;
}

/**@}*/
