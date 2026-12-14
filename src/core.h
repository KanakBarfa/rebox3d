// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/base.h"

#include <stddef.h>

// clang-format off

#ifdef NDEBUG
	#define R3_DEBUG 0
#else
	#define R3_DEBUG 1
#endif

// Define platform
#if defined(_WIN32) || defined(_WIN64)
	#define R3_PLATFORM_WINDOWS
#elif defined( __ANDROID__ )
	#define R3_PLATFORM_ANDROID
#elif defined( __linux__ )
	#define R3_PLATFORM_LINUX
#elif defined( __APPLE__ )
	#include <TargetConditionals.h>
	#if defined( TARGET_OS_IPHONE ) && !TARGET_OS_IPHONE
		#define R3_PLATFORM_MACOS
	#else
		#define R3_PLATFORM_IOS
	#endif
#elif defined( __EMSCRIPTEN__ )
	#define R3_PLATFORM_WASM
#else
	#define R3_PLATFORM_UNKNOWN
#endif

// Define CPU
#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
	#define R3_CPU_X86_X64
#elif defined( __aarch64__ ) || defined( _M_ARM64 ) || defined( __arm__ ) || defined( _M_ARM )
	#define R3_CPU_ARM
#elif defined( __EMSCRIPTEN__ )
	#define R3_CPU_WASM
#else
	#define R3_CPU_UNKNOWN
#endif

// Define SIMD
#if defined( RBOX3D_DISABLE_SIMD )
	#define R3_SIMD_NONE
	//#pragma message("R3_SIMD_NONE")
#else
	#if defined( R3_CPU_X86_X64 )
		#define R3_SIMD_SSE2
		#if !defined( RBOX3D_DISABLE_AVX2 )
			#define R3_SIMD_HAS_WIDTH_8
			#if defined( __AVX2__ ) || ( defined( R3_SIMD_WIDTH ) && R3_SIMD_WIDTH == 8 )
				#define R3_SIMD_AVX2
			#endif
		#endif
	#elif defined( R3_CPU_ARM )
		// ARMv7 Neon doesn't have divide or sqrt so cannot be used.
		#if defined( __aarch64__ ) || defined( _M_ARM64 )
			#define R3_SIMD_NEON
		#else
			#define R3_SIMD_NONE
		#endif
		//#pragma message("R3_SIMD_NEON")
	#elif defined( R3_CPU_WASM )
		#define R3_SIMD_SSE2
		//#pragma message("R3_SIMD_SSE2")
	#else
		#define R3_SIMD_NONE
		//#pragma message("R3_SIMD_NONE")
	#endif
#endif

#if !defined( R3_SIMD_NONE )
	#define R3_SIMD_ENABLED
#endif

#if defined( R3_SIMD_AVX2 ) && defined( __clang__ )
	#define R3_AVX2_BEGIN _Pragma( "clang attribute push( __attribute__( ( target( \"avx2\" ) ) ), apply_to = function )" )
	#define R3_AVX2_END _Pragma( "clang attribute pop" )
#elif defined( R3_SIMD_AVX2 ) && defined( __GNUC__ )
	#define R3_AVX2_BEGIN _Pragma( "GCC push_options" ) _Pragma( "GCC target( \"avx2\" )" )
	#define R3_AVX2_END _Pragma( "GCC pop_options" )
#else
	#define R3_AVX2_BEGIN
	#define R3_AVX2_END
#endif

// Define compiler
#if defined( __clang__ )
	#define R3_COMPILER_CLANG
#elif defined( __GNUC__ )
	#define R3_COMPILER_GCC
#elif defined( _MSC_VER )
	#define R3_COMPILER_MSVC
#endif

/// Tracy profiler instrumentation
/// https://github.com/wolfpld/tracy
#ifdef RBOX3D_PROFILE
	#include <tracy/TracyC.h>
	#define r3TracyCZoneC( ctx, color, active ) TracyCZoneC( ctx, color, active )
	#define r3TracyCZoneNC( ctx, name, color, active ) TracyCZoneNC( ctx, name, color, active )
	#define r3TracyCZoneEnd( ctx ) TracyCZoneEnd( ctx )
	#define r3TracyCFrame TracyCFrameMark
#else
	#define r3TracyCZoneC( ctx, color, active )
	#define r3TracyCZoneNC( ctx, name, color, active )
	#define r3TracyCZoneEnd( ctx )
	#define r3TracyCFrame
#endif

// clang-format on

typedef struct r3AtomicInt
{
	int value;
} r3AtomicInt;

typedef struct r3AtomicU32
{
	uint32_t value;
} r3AtomicU32;

typedef struct r3AtomicI64
{
	// 64-bit atomic wants 8-byte alignment
	_Alignas( 8 ) int64_t value;
} r3AtomicI64;

// Minimum memory alignment used for all allocations
#define R3_ALIGNMENT 32

#define R3_RESTRICT restrict

// Returns the number of elements of an array
#define R3_ARRAY_COUNT( A ) (int)( sizeof( A ) / sizeof( A[0] ) )

// Used to prevent the compiler from warning about unused variables
#define R3_UNUSED( ... ) (void)sizeof( ( __VA_ARGS__, 0 ) )

// Use to validate definitions. Do not take my cookie.
#define R3_SECRET_COOKIE 1152023

#define R3_CHECK_DEF( DEF ) R3_ASSERT( DEF->internalValue == R3_SECRET_COOKIE )
#define R3_CHECK_JOINT_DEF( DEF ) R3_ASSERT( DEF->base.internalValue == R3_SECRET_COOKIE )

// Temporarily use recorded units on this thread. Zero uses the application setting.
float r3SetLengthUnitsOverride( float lengthUnits );

// These macros help avoid sizeof bugs
#define R3_ALLOC( T, N ) (T*)r3Alloc( N * sizeof( T ) );
#define R3_FREE( M, T, N ) r3Free( M, N * sizeof( T ) );

void* r3Alloc( size_t size );
void* r3AllocZero( size_t size );
void r3Free( void* mem, size_t size );
void* r3GrowAlloc( void* oldMem, int oldSize, int newSize );
void* r3GrowAllocZeroed( void* oldMem, int oldSize, int newSize );

#define R3_GROW( A, N, M ) r3GrowAlloc( ( A ), (int)( ( N ) * sizeof( *( A ) ) ), (int)( ( M ) * sizeof( *( A ) ) ) )
#define R3_GROW_ZERO( A, N, M ) r3GrowAllocZeroed( ( A ), (int)( ( N ) * sizeof( *( A ) ) ), (int)( ( M ) * sizeof( *( A ) ) ) )

R3_PRINTF_FORMAT( 1, 2 )
void r3Log( const char* format, ... );

typedef struct r3Mutex r3Mutex;
r3Mutex* r3CreateMutex( void );
void r3DestroyMutex( r3Mutex* m );
void r3LockMutex( r3Mutex* m );
void r3UnlockMutex( r3Mutex* m );

typedef struct r3Semaphore r3Semaphore;
r3Semaphore* r3CreateSemaphore( int initCount );
void r3DestroySemaphore( r3Semaphore* s );
void r3WaitSemaphore( r3Semaphore* s );
void r3SignalSemaphore( r3Semaphore* s );

typedef void r3ThreadFunction( void* context );
typedef struct r3Thread r3Thread;
// Name may be NULL, otherwise it is copied.
r3Thread* r3CreateThread( r3ThreadFunction* function, void* context, const char* name );
void r3JoinThread( r3Thread* t );

void r3StrCpy( char* dst, int size, const char* src );

uint64_t r3Hash64NonZero( const uint8_t* bytes, int n );
