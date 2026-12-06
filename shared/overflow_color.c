// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "overflow_color.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

#include <math.h>

#define OVERFLOW_PILE_RING_COUNT 5
#define OVERFLOW_PILE_PER_RING 5

OverflowColorPileData CreateOverflowColorPile( r3WorldId worldId )
{
	OverflowColorPileData data = { 0 };
	data.neighborCount = OVERFLOW_PILE_RING_COUNT * OVERFLOW_PILE_PER_RING;

	// Static ground (top surface at y = 0)
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = (r3Pos){ 0.0f, -1.0f, 0.0f };
		r3BodyId groundId = r3CreateBody( worldId, &bodyDef );

		r3BoxHull box = r3MakeBoxHull( 20.0f, 1.0f, 20.0f );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		data.groundShapeId = r3CreateHullShape( groundId, &shapeDef, &box.base );
	}

	// Tall, heavy hub. Tall so neighbors can ring around it in multiple
	// vertical layers; heavy so it stays roughly still under uneven inward
	// pressure from the ring.
	float hubHalfX = 0.5f;
	float hubHalfY = 2.5f;
	float hubHalfZ = 0.5f;
	{
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position = (r3Pos){ 0.0f, hubHalfY, 0.0f };
		data.hubId = r3CreateBody( worldId, &bodyDef );

		r3BoxHull box = r3MakeBoxHull( hubHalfX, hubHalfY, hubHalfZ );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.density = 50.0f;
		r3CreateHullShape( data.hubId, &shapeDef, &box.base );
	}

	// Neighbors: vertical rings around the hub, each box slightly overlapping
	// the hub so a contact exists on the very first step.
	float neighborHalf = 0.2f;
	float ringRadius = hubHalfX + neighborHalf - 0.03f;

	r3BoxHull neighborBox = r3MakeBoxHull( neighborHalf, neighborHalf, neighborHalf );
	r3ShapeDef neighborShape = r3DefaultShapeDef();

	float ringSpacing = 0.5f;
	float baseY = neighborHalf + 0.05f;

	for ( int ring = 0; ring < OVERFLOW_PILE_RING_COUNT; ++ring )
	{
		float y = baseY + ringSpacing * ring;

		// Offset alternate rings by half a slot so neighbors don't sit
		// directly above each other.
		float thetaOffset = ( ring & 1 ) ? ( R3_PI / OVERFLOW_PILE_PER_RING ) : 0.0f;

		for ( int slot = 0; slot < OVERFLOW_PILE_PER_RING; ++slot )
		{
			float theta = thetaOffset + ( 2.0f * R3_PI * slot ) / OVERFLOW_PILE_PER_RING;

			r3BodyDef bodyDef = r3DefaultBodyDef();
			bodyDef.type = r3_dynamicBody;
			bodyDef.position = (r3Pos){ ringRadius * cosf( theta ), y, ringRadius * sinf( theta ) };
			r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

			r3CreateHullShape( bodyId, &neighborShape, &neighborBox.base );
		}
	}

	return data;
}
