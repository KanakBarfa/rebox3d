// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativity.h"
#include "rebox3d/types.h"

typedef struct r3World r3World;
typedef struct r3Body r3Body;
typedef struct r3BodySim r3BodySim;
typedef struct r3Shape r3Shape;

// Lab-space projection about a body's center of mass.
typedef struct r3Contraction
{
	r3Vec3d axis;
	double inverseGamma;
} r3Contraction;

r3Contraction r3GetBodyContraction( const r3World* world, const r3Body* body,
									const r3BodySim* sim );
r3Vec3d r3ApplyContraction( r3Contraction contraction, r3Vec3d vector );

// Cast against the current or supplied body pose. The result is in world coordinates.
r3WorldCastOutput r3RayCastBodyShape( const r3World* world, const r3Body* body,
									  const r3BodySim* sim, const r3Shape* shape,
									  const r3WorldTransform* poseOverride, r3Pos rayOrigin,
									  r3Vec3 translation, float maxFraction );

// Conservative broad-phase envelope for all contraction axes and speeds. Keep
// rigid bounds inside the envelope for geometry paths that still use them.
r3AABB r3ExpandShapeRayBounds( const r3World* world, const r3Body* body, const r3BodySim* sim,
							   const r3Shape* shape, r3AABB rigidBounds );
void r3RefreshBodyRayBounds( r3World* world, const r3Body* body, const r3BodySim* sim );
