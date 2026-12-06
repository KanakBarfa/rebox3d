// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Compile-time options. Edit rebox3d/config.h, or define RBOX3D_USER_CONFIG to
// point at your own copy.
#ifdef RBOX3D_USER_CONFIG
#include RBOX3D_USER_CONFIG
#endif
#include "config.h"

// clang-format off
// 
// Shared library macros
// Predefine RBOX3D_EXPORT to reuse an existing export/import scheme, for example
// when compiling ReBox3d into another shared library.
#ifndef RBOX3D_EXPORT
#if defined(_WIN32) && defined(rebox3d_EXPORTS)
	// build the Windows DLL
	#define RBOX3D_EXPORT __declspec(dllexport)
#elif defined(_WIN32) && defined(RBOX3D_DLL)
	// using the Windows DLL
	#define RBOX3D_EXPORT __declspec(dllimport)
#elif defined(rebox3d_EXPORTS)
	// building or using the shared library
	#define RBOX3D_EXPORT __attribute__((visibility("default")))
#else
	// static library
	#define RBOX3D_EXPORT
#endif
#endif

// C++ macros
#ifdef __cplusplus
	#define R3_API extern "C" RBOX3D_EXPORT
	#define R3_INLINE inline
	#define R3_ALIGN_AS(N) alignas(N)
#if defined( _MSC_VER )
	#define R3_FORCE_INLINE __forceinline
#elif defined( __GNUC__ ) || defined( __clang__ )
	#define R3_FORCE_INLINE inline __attribute__((always_inline))
#else
	#define R3_FORCE_INLINE inline
#endif

	#define R3_LITERAL(T) T
	#define R3_ZERO_INIT {}
#else
	#define R3_API RBOX3D_EXPORT
	#define R3_INLINE static inline
	#define R3_ALIGN_AS(N) _Alignas(N)

#if defined( _MSC_VER )
	#define R3_FORCE_INLINE static __forceinline
#elif defined( __GNUC__ ) || defined( __clang__ )
	#define R3_FORCE_INLINE static inline __attribute__((always_inline))
#else
	#define R3_FORCE_INLINE static inline
#endif

/// Used for C literals like (r3Vec3){1.0f, 2.0f, 3.0f} where C++ requires r3Vec3{1.0f, 2.0f, 3.0f}
	#define R3_LITERAL(T) (T)
	#define R3_ZERO_INIT {0}
#endif
// clang-format on

// This is used to validate arguments for functions similar to printf.
#if defined( __GNUC__ ) || defined( __clang__ )
#define R3_PRINTF_FORMAT( INDEX1, INDEX2 ) __attribute__( ( format( printf, INDEX1, INDEX2 ) ) )
#else
#define R3_PRINTF_FORMAT( INDEX1, INDEX2 )
#endif

#if defined( RBOX3D_VALIDATE ) && !defined( NDEBUG )
#define R3_ENABLE_VALIDATION 1
#else
#define R3_ENABLE_VALIDATION 0
#endif

/**
 * @defgroup base Base
 * Base functionality
 * @{
 */

/// This is used to indicate null for interfaces that work with indices instead of pointers
#define R3_NULL_INDEX -1

/// Prototype for user allocation function.
///	@param size the allocation size in bytes
///	@param alignment the required alignment, guaranteed to be a power of 2
typedef void* r3AllocFcn( size_t size, int32_t alignment );

/// Prototype for user free function.
///	@param mem the memory previously allocated through `r3AllocFcn`
///	@param size the size of the allocation in bytes.
typedef void r3FreeFcn( void* mem, size_t size );

/// Prototype for the user assert callback. Return 0 to skip the debugger break.
typedef int r3AssertFcn( const char* condition, const char* fileName, int lineNumber );

/// Prototype for user log callback. Used to log warnings.
typedef void r3LogFcn( const char* message );

/// This allows the user to override the allocation functions. These should be
///	set during application startup.
R3_API void r3SetAllocator( r3AllocFcn* allocFcn, r3FreeFcn* freeFcn );

/// Total bytes allocated by ReBox3d
R3_API int64_t r3GetByteCount( void );

/// Override the default assert callback.
///	@param assertFcn a non-null assert callback
R3_API void r3SetAssertFcn( r3AssertFcn* assertFcn );

/// see https://github.com/scottt/debugbreak
#if defined( _MSC_VER )
/// Break to the debugger
#define R3_BREAKPOINT __debugbreak()
#elif defined( __GNUC__ ) || defined( __clang__ )
#define R3_BREAKPOINT __builtin_trap()
#else
/// Unknown compiler
#include <assert.h>
#define R3_BREAKPOINT assert( 0 )
#endif

#if !defined( NDEBUG ) || defined( R3_ENABLE_ASSERT )
/// Internal assertion handler. Allows for host intervention.
R3_API int r3InternalAssert( const char* condition, const char* fileName, int lineNumber );
/// Assert that a condition is true.
#define R3_ASSERT( condition )                                                                                                   \
	( (void)( ( !!( condition ) ) || ( r3InternalAssert( #condition, __FILE__, (int)( __LINE__ ) ), 0 ) ) )
#else
#define R3_ASSERT( ... ) ( (void)0 )
#endif

#if R3_ENABLE_VALIDATION
/// Validation is typically only enabled in debug builds.
/// Floating point tolerance checks should use this instead of the regular assertion
#define R3_VALIDATE( condition ) R3_ASSERT( condition )
#else
/// Validation is typically only enabled in debug builds.
/// Floating point tolerance checks should use this instead of the regular assertion
#define R3_VALIDATE( ... ) ( (void)0 )
#endif

/// Override the default logging callback.
R3_API void r3SetLogFcn( r3LogFcn* logFcn );

/// Version numbering scheme.
/// See https://semver.org/
typedef struct r3Version
{
	/// Significant changes
	int major;

	/// Incremental changes
	int minor;

	/// Bug fixes
	int revision;
} r3Version;

/// Get the current version of ReBox3d
R3_API r3Version r3GetVersion( void );

/// @return true if the library was built with RBOX3D_DOUBLE_PRECISION (large world mode)
R3_API bool r3IsDoublePrecision( void );

/// @return the value of R3_MAX_MANIFOLD_POINTS the library was compiled with. Useful for
/// an ABI test.
R3_API int r3GetMaxManifoldPoints( void );

/// @return true if the current CPU has the AVX2 instruction set.
R3_API bool r3IsAVX2Available( void );

/**@}*/

//! @cond

/// Get the absolute number of system ticks. The value is platform specific.
R3_API uint64_t r3GetTicks( void );

/// Get the milliseconds passed from an initial tick value.
R3_API float r3GetMilliseconds( uint64_t ticks );

/// Get the milliseconds passed from an initial tick value.
R3_API float r3GetMillisecondsAndReset( uint64_t* ticks );

/// Yield to be used in a busy loop.
R3_API void r3Yield( void );

/// Sleep the current thread for a number of milliseconds.
R3_API void r3Sleep( int milliseconds );

// Simple djb2 hash function for determinism testing
#define R3_HASH_INIT 5381
R3_API uint32_t r3Hash( uint32_t hash, const uint8_t* data, int count );

//! @endcond
