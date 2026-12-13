// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/compat_box3d.h"

int CompatTest( void )
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.relativityMode = b3_relativityOff;
	b3WorldId world = b3CreateWorld( &worldDef );
	ENSURE( b3World_IsValid( world ) );

	b3Recording* recording = b3CreateRecording( 0 );
	b3World_StartRecording( world, recording );
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BodyId body = b3CreateBody( world, &bodyDef );
	ENSURE( b3Body_IsValid( body ) );
	b3World_Step( world, 1.0f / 60.0f, 4 );
	b3World_StopRecording( world );
	b3DestroyWorld( world );

	b3RecPlayer* player = b3CreatePlayer( b3Recording_GetData( recording ), b3Recording_GetSize( recording ), 1 );
	ENSURE( player != NULL );
	ENSURE( b3RecPlayer_StepFrame( player ) && !b3RecPlayer_HasDiverged( player ) );
	ENSURE( b3World_GetRelativityMode( b3RecPlayer_GetWorldId( player ) ) == b3_relativityOff );
	b3DestroyPlayer( player );
	b3DestroyRecording( recording );
	return 0;
}
