// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"

#define R3_NULL_NAME 0u

typedef struct r3NameEntry
{
	// Names are used for debugging and I'm favoring simplicity and
	// minimal storage. Collisions will be logged.
	uint32_t hash;
	int length;
	char* name;
} r3NameEntry;

r3DeclareArray( r3NameEntry );

typedef struct r3NameCache
{
	r3Array( r3NameEntry ) entries;
	void* map;
} r3NameCache;

r3NameCache r3CreateNameCache( void );
void r3DestroyNameCache( r3NameCache* cache );

uint32_t r3AddName( r3NameCache* cache, const char* name );
const char* r3FindName( const r3NameCache* cache, uint32_t id );

// Load a name from a recording. Name ownership is transferred.
void r3LoadName( r3NameCache* cache, uint32_t id, char* name, int length );

uint32_t r3Hash32( const void* data, size_t length );

static inline const char* r3FindNameWithDefault( const r3NameCache* cache, uint32_t id, const char* def )
{
	const char* name = r3FindName( cache, id );
	return name == NULL ? def : name;
}
