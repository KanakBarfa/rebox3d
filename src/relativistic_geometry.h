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

// Query proxies are expressed in lab coordinates relative to origin. The
// target uses its current contraction with the current or supplied pose.
bool r3OverlapBodyShape( const r3World* world, const r3Body* body, const r3BodySim* sim,
						 const r3Shape* shape, const r3WorldTransform* poseOverride, r3Pos origin,
						 const r3ShapeProxy* proxy );
r3WorldCastOutput r3CastBodyShape( const r3World* world, const r3Body* body, const r3BodySim* sim,
								   const r3Shape* shape, const r3WorldTransform* poseOverride,
								   r3Pos origin, const r3ShapeCastInput* input );
bool r3ClosestPointOnContractedShape( const r3World* world, const r3Body* body,
									  const r3BodySim* sim, const r3Shape* shape, r3Vec3 target,
									  bool useRadius, r3Vec3* point, float* distance );

// Conservative broad-phase envelope for all contraction axes and speeds. Keep
// rigid bounds inside the envelope for geometry paths that still use them.
r3AABB r3ExpandShapeQueryBounds( const r3World* world, const r3Body* body, const r3BodySim* sim,
								 const r3Shape* shape, r3AABB rigidBounds );
void r3RefreshBodyQueryBounds( r3World* world, const r3Body* body, const r3BodySim* sim );
