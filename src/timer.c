// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

// Required on Linux to expose pthread_setname_np. Must be defined before any
// system header is included.
#if defined( __linux__ ) && !defined( _GNU_SOURCE )
#define _GNU_SOURCE
#endif

#include "core.h"

#include "rebox3d/base.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define NAME_LENGTH 16

#if defined( _WIN32 )

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN 1
#endif

// Lower-case windows.h intentionally for cross compiling on mingw.
#include <windows.h>
#include <limits.h>

static double s_invFrequency = 0.0;

uint64_t r3GetTicks( void )
{
	LARGE_INTEGER counter;
	QueryPerformanceCounter( &counter );
	return (uint64_t)counter.QuadPart;
}

float r3GetMilliseconds( uint64_t ticks )
{
	if ( s_invFrequency == 0.0 )
	{
		LARGE_INTEGER frequency;
		QueryPerformanceFrequency( &frequency );

		s_invFrequency = (double)frequency.QuadPart;
		if ( s_invFrequency > 0.0 )
		{
			s_invFrequency = 1000.0 / s_invFrequency;
		}
	}

	uint64_t ticksNow = r3GetTicks();
	return (float)( s_invFrequency * ( ticksNow - ticks ) );
}

float r3GetMillisecondsAndReset( uint64_t* ticks )
{
	if ( s_invFrequency == 0.0 )
	{
		LARGE_INTEGER frequency;
		QueryPerformanceFrequency( &frequency );

		s_invFrequency = (double)frequency.QuadPart;
		if ( s_invFrequency > 0.0 )
		{
			s_invFrequency = 1000.0 / s_invFrequency;
		}
	}

	uint64_t ticksNow = r3GetTicks();
	float ms = (float)( s_invFrequency * ( ticksNow - *ticks ) );
	*ticks = ticksNow;
	return ms;
}

void r3Yield( void )
{
	SwitchToThread();
}

void r3Sleep( int milliseconds )
{
	Sleep( (DWORD)milliseconds );
}

typedef struct r3Mutex
{
	CRITICAL_SECTION cs;
} r3Mutex;

r3Mutex* r3CreateMutex( void )
{
	r3Mutex* m = r3Alloc( sizeof( r3Mutex ) );
	InitializeCriticalSection( &m->cs );
	return m;
}

void r3DestroyMutex( r3Mutex* m )
{
	DeleteCriticalSection( &m->cs );
	*m = (r3Mutex){ 0 };
	r3Free( m, sizeof( r3Mutex ) );
}

void r3LockMutex( r3Mutex* m )
{
	EnterCriticalSection( &m->cs );
}

void r3UnlockMutex( r3Mutex* m )
{
	LeaveCriticalSection( &m->cs );
}

typedef struct r3Semaphore
{
	HANDLE semaphore;
} r3Semaphore;

r3Semaphore* r3CreateSemaphore( int initCount )
{
	r3Semaphore* s = r3Alloc( sizeof( r3Semaphore ) );
	s->semaphore = CreateSemaphoreExW( NULL, initCount, INT_MAX, NULL, 0, SEMAPHORE_ALL_ACCESS );
	return s;
}

void r3DestroySemaphore( r3Semaphore* s )
{
	CloseHandle( s->semaphore );
	*s = (r3Semaphore){ 0 };
	r3Free( s, sizeof( r3Semaphore ) );
}

void r3WaitSemaphore( r3Semaphore* s )
{
	WaitForSingleObjectEx( s->semaphore, INFINITE, FALSE );
}

void r3SignalSemaphore( r3Semaphore* s )
{
	ReleaseSemaphore( s->semaphore, 1, NULL );
}

typedef struct r3Thread
{
	HANDLE thread;
	r3ThreadFunction* function;
	void* context;
	char name[NAME_LENGTH];
} r3Thread;

typedef HRESULT( WINAPI* r3SetThreadDescriptionFn )( HANDLE, PCWSTR );

// SetThreadDescription exists on Windows 10 1607+. Resolve it dynamically so
// older Windows versions still link. Resolved once, cached for subsequent calls.
static void r3SetCurrentThreadName( const char* name )
{
	if ( name == NULL || name[0] == 0 )
	{
		return;
	}

	static r3SetThreadDescriptionFn pfn = NULL;
	static int resolved = 0;

	if ( resolved == 0 )
	{
		HMODULE kernel = GetModuleHandleW( L"kernel32.dll" );
		if ( kernel != NULL )
		{
			// MSVC /Wall warns C4191 and GCC/Clang -Wcast-function-type
			// warns on every FARPROC function-pointer cast. This is the
			// intended use of GetProcAddress, so suppress locally.
#if defined( __clang__ )
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wcast-function-type"
#elif defined( _MSC_VER )
#pragma warning( push )
#pragma warning( disable : 4191 )
#elif defined( __GNUC__ )
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-function-type"
#endif
			pfn = (r3SetThreadDescriptionFn)GetProcAddress( kernel, "SetThreadDescription" );
#if defined( __clang__ )
#pragma clang diagnostic pop
#elif defined( _MSC_VER )
#pragma warning( pop )
#elif defined( __GNUC__ )
#pragma GCC diagnostic pop
#endif
		}
		resolved = 1;
	}

	if ( pfn == NULL )
	{
		return;
	}

	wchar_t wide[NAME_LENGTH];
	int n = MultiByteToWideChar( CP_UTF8, 0, name, -1, wide, (int)( sizeof( wide ) / sizeof( wide[0] ) ) );
	if ( n > 0 )
	{
		pfn( GetCurrentThread(), wide );
	}
}

static DWORD WINAPI r3ThreadStart( LPVOID param )
{
	r3Thread* t = (r3Thread*)param;
	r3SetCurrentThreadName( t->name );
	t->function( t->context );
	return 0;
}

r3Thread* r3CreateThread( r3ThreadFunction* function, void* context, const char* name )
{
	r3Thread* t = r3Alloc( sizeof( r3Thread ) );
	t->function = function;
	t->context = context;
	if ( name != NULL )
	{
		snprintf( t->name, sizeof( t->name ), "%s", name );
	}
	else
	{
		t->name[0] = 0;
	}
	t->thread = CreateThread( NULL, 0, r3ThreadStart, t, 0, NULL );
	return t;
}

void r3JoinThread( r3Thread* t )
{
	WaitForSingleObject( t->thread, INFINITE );
	CloseHandle( t->thread );
	*t = (r3Thread){ 0 };
	r3Free( t, sizeof( r3Thread ) );
}

#elif defined( __linux__ ) || defined( __EMSCRIPTEN__ )

#include <sched.h>
#include <time.h>

uint64_t r3GetTicks( void )
{
	struct timespec ts;
	clock_gettime( CLOCK_MONOTONIC, &ts );
	return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

float r3GetMilliseconds( uint64_t ticks )
{
	uint64_t ticksNow = r3GetTicks();
	return (float)( ( ticksNow - ticks ) / 1000000.0 );
}

float r3GetMillisecondsAndReset( uint64_t* ticks )
{
	uint64_t ticksNow = r3GetTicks();
	float ms = (float)( ( ticksNow - *ticks ) / 1000000.0 );
	*ticks = ticksNow;
	return ms;
}

void r3Yield( void )
{
	sched_yield();
}

void r3Sleep( int milliseconds )
{
	struct timespec ts;
	ts.tv_sec = milliseconds / 1000;
	ts.tv_nsec = ( milliseconds % 1000 ) * 1000000L;
	nanosleep( &ts, NULL );
}

#include <pthread.h>
typedef struct r3Mutex
{
	pthread_mutex_t mtx;
} r3Mutex;

r3Mutex* r3CreateMutex( void )
{
	r3Mutex* m = r3Alloc( sizeof( r3Mutex ) );
	pthread_mutex_init( &m->mtx, NULL );
	return m;
}

void r3DestroyMutex( r3Mutex* m )
{
	pthread_mutex_destroy( &m->mtx );
	*m = (r3Mutex){ 0 };
	r3Free( m, sizeof( r3Mutex ) );
}

void r3LockMutex( r3Mutex* m )
{
	pthread_mutex_lock( &m->mtx );
}

void r3UnlockMutex( r3Mutex* m )
{
	pthread_mutex_unlock( &m->mtx );
}

#include <semaphore.h>

typedef struct r3Semaphore
{
	sem_t semaphore;
} r3Semaphore;

r3Semaphore* r3CreateSemaphore( int initCount )
{
	r3Semaphore* s = r3Alloc( sizeof( r3Semaphore ) );
	sem_init( &s->semaphore, 0, (unsigned int)initCount );
	return s;
}

void r3DestroySemaphore( r3Semaphore* s )
{
	sem_destroy( &s->semaphore );
	*s = (r3Semaphore){ 0 };
	r3Free( s, sizeof( r3Semaphore ) );
}

void r3WaitSemaphore( r3Semaphore* s )
{
	sem_wait( &s->semaphore );
}

void r3SignalSemaphore( r3Semaphore* s )
{
	sem_post( &s->semaphore );
}

typedef struct r3Thread
{
	pthread_t thread;
	r3ThreadFunction* function;
	void* context;
	char name[NAME_LENGTH];
} r3Thread;

static void r3SetCurrentThreadName( const char* name )
{
	if ( name == NULL || name[0] == 0 )
	{
		return;
	}

#if defined( __linux__ )
	// Linux caps thread names at 15 chars + null terminator.
	char truncated[NAME_LENGTH];
	snprintf( truncated, sizeof( truncated ), "%s", name );
	pthread_setname_np( pthread_self(), truncated );
#else
	(void)name;
#endif
}

static void* r3ThreadStart( void* param )
{
	r3Thread* t = (r3Thread*)param;
	r3SetCurrentThreadName( t->name );
	t->function( t->context );
	return NULL;
}

r3Thread* r3CreateThread( r3ThreadFunction* function, void* context, const char* name )
{
	r3Thread* t = r3Alloc( sizeof( r3Thread ) );
	t->function = function;
	t->context = context;
	if ( name != NULL )
	{
		snprintf( t->name, sizeof( t->name ), "%s", name );
	}
	else
	{
		t->name[0] = 0;
	}
	pthread_create( &t->thread, NULL, r3ThreadStart, t );
	return t;
}

void r3JoinThread( r3Thread* t )
{
	pthread_join( t->thread, NULL );
	*t = (r3Thread){ 0 };
	r3Free( t, sizeof( r3Thread ) );
}

#elif defined( __APPLE__ )

#include <mach/mach_time.h>
#include <sched.h>
#include <sys/time.h>
#include <time.h>

static double s_invFrequency = 0.0;

uint64_t r3GetTicks( void )
{
	return mach_absolute_time();
}

float r3GetMilliseconds( uint64_t ticks )
{
	if ( s_invFrequency == 0 )
	{
		mach_timebase_info_data_t timebase;
		mach_timebase_info( &timebase );

		// convert to ns then to ms
		s_invFrequency = 1e-6 * (double)timebase.numer / (double)timebase.denom;
	}

	uint64_t ticksNow = r3GetTicks();
	return (float)( s_invFrequency * ( ticksNow - ticks ) );
}

float r3GetMillisecondsAndReset( uint64_t* ticks )
{
	if ( s_invFrequency == 0 )
	{
		mach_timebase_info_data_t timebase;
		mach_timebase_info( &timebase );

		// convert to ns then to ms
		s_invFrequency = 1e-6 * (double)timebase.numer / (double)timebase.denom;
	}

	uint64_t ticksNow = r3GetTicks();
	float ms = (float)( s_invFrequency * ( ticksNow - *ticks ) );
	*ticks = ticksNow;
	return ms;
}

void r3Yield( void )
{
	sched_yield();
}

void r3Sleep( int milliseconds )
{
	struct timespec ts;
	ts.tv_sec = milliseconds / 1000;
	ts.tv_nsec = ( milliseconds % 1000 ) * 1000000L;
	nanosleep( &ts, NULL );
}

#include <pthread.h>
typedef struct r3Mutex
{
	pthread_mutex_t mtx;
} r3Mutex;

r3Mutex* r3CreateMutex( void )
{
	r3Mutex* m = r3Alloc( sizeof( r3Mutex ) );
	pthread_mutex_init( &m->mtx, NULL );
	return m;
}

void r3DestroyMutex( r3Mutex* m )
{
	pthread_mutex_destroy( &m->mtx );
	*m = (r3Mutex){ 0 };
	r3Free( m, sizeof( r3Mutex ) );
}

void r3LockMutex( r3Mutex* m )
{
	pthread_mutex_lock( &m->mtx );
}

void r3UnlockMutex( r3Mutex* m )
{
	pthread_mutex_unlock( &m->mtx );
}

#include <dispatch/dispatch.h>

typedef struct r3Semaphore
{
	dispatch_semaphore_t semaphore;
	int initialCount;
} r3Semaphore;

r3Semaphore* r3CreateSemaphore( int initCount )
{
	r3Semaphore* s = r3Alloc( sizeof( r3Semaphore ) );
	s->semaphore = dispatch_semaphore_create( (long)initCount );
	s->initialCount = initCount;
	return s;
}

void r3DestroySemaphore( r3Semaphore* s )
{
	// libdispatch aborts if the current count is less than the initial count at release time.
	// Pad with signals so the invariant always holds; no one is waiting at this point.
	for ( int i = 0; i < s->initialCount; ++i )
	{
		dispatch_semaphore_signal( s->semaphore );
	}
	dispatch_release( s->semaphore );
	*s = (r3Semaphore){ 0 };
	r3Free( s, sizeof( r3Semaphore ) );
}

void r3WaitSemaphore( r3Semaphore* s )
{
	dispatch_semaphore_wait( s->semaphore, DISPATCH_TIME_FOREVER );
}

void r3SignalSemaphore( r3Semaphore* s )
{
	dispatch_semaphore_signal( s->semaphore );
}

typedef struct r3Thread
{
	pthread_t thread;
	r3ThreadFunction* function;
	void* context;
	char name[NAME_LENGTH];
} r3Thread;

// macOS pthread_setname_np takes only the name, it always names the calling thread.
static void r3SetCurrentThreadName( const char* name )
{
	if ( name == NULL || name[0] == 0 )
	{
		return;
	}
	pthread_setname_np( name );
}

static void* r3ThreadStart( void* param )
{
	r3Thread* t = (r3Thread*)param;
	r3SetCurrentThreadName( t->name );
	t->function( t->context );
	return NULL;
}

r3Thread* r3CreateThread( r3ThreadFunction* function, void* context, const char* name )
{
	r3Thread* t = r3Alloc( sizeof( r3Thread ) );
	t->function = function;
	t->context = context;
	if ( name != NULL )
	{
		snprintf( t->name, sizeof( t->name ), "%s", name );
	}
	else
	{
		t->name[0] = 0;
	}
	pthread_create( &t->thread, NULL, r3ThreadStart, t );
	return t;
}

void r3JoinThread( r3Thread* t )
{
	pthread_join( t->thread, NULL );
	*t = (r3Thread){ 0 };
	r3Free( t, sizeof( r3Thread ) );
}

#else

uint64_t r3GetTicks( void )
{
	return 0;
}

float r3GetMilliseconds( uint64_t ticks )
{
	( (void)( ticks ) );
	return 0.0f;
}

float r3GetMillisecondsAndReset( uint64_t* ticks )
{
	( (void)( ticks ) );
	return 0.0f;
}

void r3Yield( void )
{
}

void r3Sleep( int milliseconds )
{
	( (void)( milliseconds ) );
}

typedef struct r3Mutex
{
	int dummy;
} r3Mutex;

r3Mutex* r3CreateMutex( void )
{
	r3Mutex* m = r3Alloc( sizeof( r3Mutex ) );
	m->dummy = 42;
	return m;
}

void r3DestroyMutex( r3Mutex* m )
{
	*m = (r3Mutex){ 0 };
	r3Free( m, sizeof( r3Mutex ) );
}

void r3LockMutex( r3Mutex* m )
{
	(void)m;
}

void r3UnlockMutex( r3Mutex* m )
{
	(void)m;
}

typedef struct r3Semaphore
{
	int dummy;
} r3Semaphore;

r3Semaphore* r3CreateSemaphore( int initCount )
{
	r3Semaphore* s = r3Alloc( sizeof( r3Semaphore ) );
	(void)initCount;
	s->dummy = 42;
	return s;
}

void r3DestroySemaphore( r3Semaphore* s )
{
	*s = (r3Semaphore){ 0 };
	r3Free( s, sizeof( r3Semaphore ) );
}

void r3WaitSemaphore( r3Semaphore* s )
{
	(void)s;
}

void r3SignalSemaphore( r3Semaphore* s )
{
	(void)s;
}

typedef struct r3Thread
{
	int dummy;
} r3Thread;

r3Thread* r3CreateThread( r3ThreadFunction* function, void* context, const char* name )
{
	(void)name;
	function( context );
	r3Thread* t = r3Alloc( sizeof( r3Thread ) );
	t->dummy = 42;
	return t;
}

void r3JoinThread( r3Thread* t )
{
	*t = (r3Thread){ 0 };
	r3Free( t, sizeof( r3Thread ) );
}

#endif

// djb2 hash, folded 8 bytes per iteration to shorten the dependency chain.
// memcpy lowers to a single load on most targets; on big-endian we byte-swap so
// the hash value is identical across endianness (preserving cross-platform determinism).
// Equivalent to byte-wise djb2 only in spirit; values differ from the original recurrence.
uint32_t r3Hash( uint32_t hash, const uint8_t* data, int count )
{
	uint32_t result = hash;
	int i = 0;

	while ( i + 8 <= count )
	{
		uint64_t word;
		memcpy( &word, data + i, sizeof( word ) );
#if defined( __BYTE_ORDER__ ) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
		word = ( ( word & 0x00000000000000FFULL ) << 56 ) | ( ( word & 0x000000000000FF00ULL ) << 40 ) |
			   ( ( word & 0x0000000000FF0000ULL ) << 24 ) | ( ( word & 0x00000000FF000000ULL ) << 8 ) |
			   ( ( word & 0x000000FF00000000ULL ) >> 8 ) | ( ( word & 0x0000FF0000000000ULL ) >> 24 ) |
			   ( ( word & 0x00FF000000000000ULL ) >> 40 ) | ( ( word & 0xFF00000000000000ULL ) >> 56 );
#endif
		result = ( result << 5 ) + result + (uint32_t)word;
		result = ( result << 5 ) + result + (uint32_t)( word >> 32 );
		i += 8;
	}

	while ( i < count )
	{
		result = ( result << 5 ) + result + data[i];
		i++;
	}

	return result;
}
