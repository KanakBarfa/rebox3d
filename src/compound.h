// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "dynamic_tree.h"

#include "rebox3d/types.h"

static inline r3TreeView r3GetCompoundTreeView( const r3CompoundData* compound )
{
	r3TreeView view = {
		.nodes = (const r3TreeNode*)( (intptr_t)compound + compound->nodeOffset ),
		.proxies = NULL,
	};
	return view;
}

r3TOIOutput r3CompoundTimeOfImpact( const r3CompoundData* compound, r3Transform transform, const r3ShapeProxy* proxy,
									const r3Sweep* sweep, float maxFraction );

// Transforms a sweep for a compound child shape
r3Sweep r3MakeCompoundChildSweep( r3Transform compoundTransform, r3Transform childTransform );

int r3CollideMoverAndCompound( r3PlaneResult* planes, int capacity, const r3CompoundData* shape, const r3Capsule* mover );
