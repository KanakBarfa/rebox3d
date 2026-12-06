// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/compat_box3d.h"

int CompatTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld( &worldDef );
	ENSURE( b3World_IsValid( world ) );

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId body = b3CreateBody( world, &bodyDef );
	ENSURE( b3Body_IsValid( body ) );

	b3DestroyWorld( world );
	return 0;
}
