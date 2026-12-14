// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativity.h"
#include "rebox3d/types.h"

typedef struct r3World r3World;
typedef struct r3Body r3Body;
typedef struct r3BodySim r3BodySim;
typedef struct r3Shape r3Shape;
typedef struct r3Arena r3Arena;

// Lab-space projection about a body's center of mass.
typedef struct r3Contraction
{
	r3Vec3d axis;
	double inverseGamma;
} r3Contraction;

r3Contraction r3GetBodyContraction( const r3World* world, const r3Body* body,
									const r3BodySim* sim );
r3Vec3d r3ApplyContraction( r3Contraction contraction, r3Vec3d vector );

static inline r3Vec3d r3RemoveContraction( r3Contraction contraction, r3Vec3d labArm )
{
	contraction.inverseGamma = 1.0 / contraction.inverseGamma;
	return r3ApplyContraction( contraction, labArm );
}

static inline r3Vec3d r3RestSpinImpulse( r3Contraction contraction, r3Vec3d labArm, r3Vec3d labImpulse )
{
	return r3Cross3d( r3RemoveContraction( contraction, labArm ),
					  r3ApplyContraction( contraction, labImpulse ) );
}

static inline r3Vec3d r3LabSpinVelocity( r3Contraction contraction, double inverseGamma,
										 r3Vec3d spin, r3Vec3d restArm )
{
	return r3ApplyContraction( contraction, r3Scale3d( inverseGamma, r3Cross3d( spin, restArm ) ) );
}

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

typedef struct r3LabConvex
{
	r3ShapeProxy proxy;
	r3Contraction contraction;
	r3Matrix3 rotation;
	r3Vec3d localCenter;
} r3LabConvex;

typedef struct r3LabConvexCast
{
	r3Vec3d normal;
	r3Vec3d point;
	double time;
	bool hit;
} r3LabConvexCast;

typedef struct r3LabSurfaceCast
{
	r3LabConvexCast cast;
	int triangleIndex;
	int childIndex;
} r3LabSurfaceCast;

typedef struct r3LabSweepRotation
{
	r3Quat start, end;
	double radius;
} r3LabSweepRotation;

r3LabConvex r3MakeLabConvex( const r3World* world, const r3Body* body, const r3BodySim* sim,
							 const r3Shape* shape, r3Quat rotation );
r3AABB r3ComputeLabConvexAABB( const r3LabConvex* convex, r3Pos center );
r3AABB r3ComputeShapeQueryAABB( const r3World* world, const r3Body* body, const r3BodySim* sim, const r3Shape* shape );
r3LabConvex r3LabConvexInShapeFrame( r3LabConvex convex );
void r3CollideLabTriangle( r3LocalManifold* manifold, const r3Vec3 vertices[3],
						   const r3LabConvex* convex, r3Vec3 localCentroid, float maxSeparation );
r3LabConvexCast r3SweepLabConvexPairAfterKick( const r3LabConvex* a, const r3LabConvex* b,
											   r3Vec3d offset, r3Vec3d velocity, double horizon,
											   const r3Contraction* previousA,
											   const r3Contraction* previousB );
bool r3LabConvexPairSeparated( const r3LabConvex* a, const r3LabConvex* b,
							   r3Vec3d centerDifference );
bool r3OverlapLabConvexPair( const r3LabConvex* a, const r3LabConvex* b, r3Vec3d centerDifference );
bool r3OverlapLabConvexWithSurface( const r3Shape* surface, r3WorldTransform transform,
									const r3LabConvex* convex, r3Pos center );
r3LabSurfaceCast r3SweepLabSurface( const r3Shape* surface, r3Quat rotation,
									const r3LabConvex* convex, r3Vec3d start, r3Vec3d translation,
									r3Vec3 localCentroid, double horizon, bool sensor,
									const r3Contraction* beforeKick, const r3LabSweepRotation* movingRotation );
bool r3ComputeContractedManifold( r3LocalManifold* manifold, r3World* world, const r3Shape* shapeA,
								  r3WorldTransform poseA, const r3Shape* shapeB,
								  r3WorldTransform poseB, r3Arena* arena );
int r3CollideMoverBodyShape( r3PlaneResult* planes, int capacity, const r3World* world,
							 const r3Body* body, const r3BodySim* sim, const r3Shape* shape,
							 const r3WorldTransform* poseOverride, r3Pos origin,
							 const r3Capsule* mover );
// Hold both orientations and contractions fixed during linear motion. The hit
// point is measured from A's center at the time of impact.
r3LabConvexCast r3SweepLabConvexPair( const r3LabConvex* a, const r3LabConvex* b,
									  r3Vec3d centerDifference, r3Vec3d relativeVelocity,
									  double horizon );
// Rotate A about its center along the supplied sweep, using its fixed lab contraction.
// The hit point is measured from A's center at the hit, as in the linear sweep.
r3LabConvexCast r3SweepRotatingLabConvex( r3LabConvex a, const r3LabConvex* b, r3LabSweepRotation rotation,
										 r3Vec3d centerDifference, r3Vec3d relativeVelocity, double horizon );

// Conservative broad-phase envelope for all contraction axes and speeds. Keep
// rigid bounds inside the envelope for geometry paths that still use them.
r3AABB r3ExpandShapeQueryBounds( const r3World* world, const r3Body* body, const r3BodySim* sim,
								 const r3Shape* shape, r3AABB rigidBounds );
void r3RefreshBodyQueryBounds( r3World* world, const r3Body* body, const r3BodySim* sim );
