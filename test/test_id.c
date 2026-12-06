// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/types.h"

int IdTest( void )
{
	uint64_t x = 0x0123456789ABCDEFull;

	{
		r3BodyId id = r3LoadBodyId( x );
		uint64_t y = r3StoreBodyId( id );
		ENSURE( x == y );
	}

	{
		r3ShapeId id = r3LoadShapeId( x );
		uint64_t y = r3StoreShapeId( id );
		ENSURE( x == y );
	}

	{
		r3JointId id = r3LoadJointId( x );
		uint64_t y = r3StoreJointId( id );
		ENSURE( x == y );
	}

	return 0;
}
