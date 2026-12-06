// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
#pragma once

#include "rebox3d/id.h"

#ifdef __cplusplus
extern "C"
{
#endif

// One heavy dynamic hub surrounded by enough dynamic neighbors that the hub's
// degree in the dyn-dyn contact graph exceeds R3_DYNAMIC_COLOR_COUNT (= 20).
// The excess contacts land in the overflow color (R3_GRAPH_COLOR_COUNT - 1),
// exercising the r3*_Overflow solver path that no other scene reaches.
typedef struct OverflowColorPileData
{
	r3ShapeId groundShapeId;
	r3BodyId hubId;
	int neighborCount;
} OverflowColorPileData;

OverflowColorPileData CreateOverflowColorPile( r3WorldId worldId );

#ifdef __cplusplus
}
#endif
