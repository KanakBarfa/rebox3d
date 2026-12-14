// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( R3_COMPILER_MSVC )
// CRTDBG requires these to be included first
#define _CRTDBG_MAP_ALLOC
#include <crtdbg.h>
#include <stdlib.h>
#else
#include <stdlib.h>
#endif

#include "core.h"
#include "rapidhash.h"

#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <stdarg.h>
#include <string.h>

#ifdef RBOX3D_PROFILE

#include <tracy/TracyC.h>
#define r3TracyCAlloc( ptr, size ) TracyCAlloc( ptr, size )
#define r3TracyCFree( ptr ) TracyCFree( ptr )

#else

#define r3TracyCAlloc( ptr, size )
#define r3TracyCFree( ptr )

#endif

#include "platform.h"

#include <stdio.h>

_Static_assert( R3_MAX_MANIFOLD_POINTS >= 4, "R3_MAX_MANIFOLD_POINTS must be at least 4" );

// This allows the user to change the length units at runtime
static float r3_lengthUnitsPerMeter = 1.0f;
#if defined( _MSC_VER )
static __declspec( thread ) float r3_lengthUnitsOverride;
#else
static _Thread_local float r3_lengthUnitsOverride;
#endif

float r3SetLengthUnitsOverride( float lengthUnits )
{
	float previous = r3_lengthUnitsOverride;
	r3_lengthUnitsOverride = lengthUnits;
	return previous;
}

void r3SetLengthUnitsPerMeter( float lengthUnits )
{
	R3_ASSERT( r3IsValidFloat( lengthUnits ) && lengthUnits > 0.0f );
	r3_lengthUnitsPerMeter = lengthUnits;
}

float r3GetLengthUnitsPerMeter( void )
{
	return r3_lengthUnitsOverride > 0.0f ? r3_lengthUnitsOverride : r3_lengthUnitsPerMeter;
}

static int r3DefaultAssertFcn( const char* condition, const char* fileName, int lineNumber )
{
	printf( "RBOX3D ASSERTION: %s, %s, line %d\n", condition, fileName, lineNumber );

	// return non-zero to break to debugger
	return 1;
}

r3AssertFcn* r3AssertHandler = r3DefaultAssertFcn;

void r3SetAssertFcn( r3AssertFcn* assertFcn )
{
	R3_ASSERT( assertFcn != NULL );
	r3AssertHandler = assertFcn;
}

#if !defined( NDEBUG ) || defined( R3_ENABLE_ASSERT )
int r3InternalAssert( const char* condition, const char* fileName, int lineNumber )
{
	int result = r3AssertHandler( condition, fileName, lineNumber );
	if ( result )
	{
		R3_BREAKPOINT;
	}
	return result;
}
#endif

static void r3DefaultLogFcn( const char* message )
{
	printf( "ReBox3d: %s\n", message );
}

r3LogFcn* r3LogHandler = r3DefaultLogFcn;

void r3SetLogFcn( r3LogFcn* logFcn )
{
	R3_ASSERT( logFcn != NULL );
	r3LogHandler = logFcn;
}

void r3Log( const char* format, ... )
{
	va_list args;
	va_start( args, format );
	char buffer[512];
	vsnprintf( buffer, sizeof( buffer ), format, args );
	r3LogHandler( buffer );
	va_end( args );
}

r3Version r3GetVersion( void )
{
	return (r3Version){ 0, 2, 0 };
}

bool r3IsDoublePrecision( void )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	return true;
#else
	return false;
#endif
}

int r3GetMaxManifoldPoints( void )
{
	return R3_MAX_MANIFOLD_POINTS;
}

static r3AllocFcn* r3_allocFcn = NULL;
static r3FreeFcn* r3_freeFcn = NULL;

static r3AtomicI64 r3_byteCount;

void r3SetAllocator( r3AllocFcn* allocFcn, r3FreeFcn* freeFcn )
{
	r3_allocFcn = allocFcn;
	r3_freeFcn = freeFcn;
}

void* r3Alloc( size_t size )
{
	if ( size == 0 )
	{
		return NULL;
	}

	r3AtomicFetchAddI64( &r3_byteCount, (int)size );

	// Allocation must be a multiple of R3_ALIGNMENT (required by spec).
	// https://en.cppreference.com/w/c/memory/aligned_alloc
	size_t alignedSize = ( ( size - 1 ) | ( R3_ALIGNMENT - 1 ) ) + 1;

	if ( r3_allocFcn != NULL )
	{
		void* ptr = r3_allocFcn( alignedSize, R3_ALIGNMENT );
		r3TracyCAlloc( ptr, size );

		R3_ASSERT( ptr != NULL );
		R3_ASSERT( ( (uintptr_t)ptr & ( R3_ALIGNMENT - 1 ) ) == 0 );

		return ptr;
	}

#ifdef R3_PLATFORM_WINDOWS
	void* ptr = _aligned_malloc( alignedSize, R3_ALIGNMENT );
#elif defined( R3_PLATFORM_ANDROID )
	void* ptr = NULL;
	if ( posix_memalign( &ptr, R3_ALIGNMENT, alignedSize ) != 0 )
	{
		// allocation failed, exit the application
		exit( EXIT_FAILURE );
	}
#else
	void* ptr = aligned_alloc( R3_ALIGNMENT, alignedSize );
#endif

	r3TracyCAlloc( ptr, size );

	R3_ASSERT( ptr != NULL );
	R3_ASSERT( ( (uintptr_t)ptr & ( R3_ALIGNMENT - 1 ) ) == 0 );

	return ptr;
}

void r3Free( void* mem, size_t size )
{
	if ( mem == NULL )
	{
		return;
	}

	r3TracyCFree( mem );

	if ( r3_freeFcn != NULL )
	{
		size_t alignedSize = size > 0 ? ( ( size - 1 ) | ( R3_ALIGNMENT - 1 ) ) + 1 : 0;
		r3_freeFcn( mem, alignedSize );
	}
	else
	{
#ifdef R3_PLATFORM_WINDOWS
		_aligned_free( mem );
#else
		free( mem );
#endif
	}

	r3AtomicFetchAddI64( &r3_byteCount, -(int64_t)size );
}

void* r3GrowAlloc( void* oldMem, int oldSize, int newSize )
{
	R3_ASSERT( newSize > oldSize );
	void* newMem = r3Alloc( newSize );
	if ( oldSize > 0 )
	{
		memcpy( newMem, oldMem, oldSize );
		r3Free( oldMem, oldSize );
	}
	return newMem;
}

void* r3GrowAllocZeroed( void* oldMem, int oldSize, int newSize )
{
	void* newMem = r3GrowAlloc( oldMem, oldSize, newSize );
	memset( (char*)newMem + oldSize, 0, (size_t)( newSize - oldSize ) );
	return newMem;
}

int64_t r3GetByteCount( void )
{
	return r3AtomicLoadI64( &r3_byteCount );
}

void* r3AllocZero( size_t size )
{
	void* mem = r3Alloc( size );
	if ( size > 0 )
	{
		memset( mem, 0, size );
	}
	return mem;
}

// Not used. Keeping around in case I need this.
void r3StrCpy( char* dst, int size, const char* src )
{
	R3_ASSERT( size > 0 );

	if ( src != NULL )
	{
#if defined( _MSC_VER )
		strncpy_s( dst, size, src, size - 1 );
#else
		strncpy( dst, src, size - 1 );
		dst[size - 1] = 0;
#endif
	}
	else
	{
		memset( dst, 0, size );
	}
}

uint64_t r3Hash64NonZero( const uint8_t* bytes, int n )
{
	if ( n <= 0 )
	{
		return 1;
	}

	uint64_t h = rapidhash( bytes, n );
	return h == 0 ? 1 : h;
}
