// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"

/// ReBox3d bases all length units on meters, but you may need different units for your game.
/// You can set this value to use different units. This should be done at application startup
/// and only modified once. Default value is 1.
/// @warning This must be modified before any calls to ReBox3d
R3_API void r3SetLengthUnitsPerMeter( float lengthUnits );

/// Get the current length units per meter.
R3_API float r3GetLengthUnitsPerMeter( void );

// Used to detect bad values. In float mode positions greater than about 16km have precision
// problems, so 100km is a safe limit. Large world mode keeps coordinates accurate much farther
// from the origin, so the sanity limit widens to keep valid far-field positions from tripping it.
#if defined( RBOX3D_DOUBLE_PRECISION )
#define R3_HUGE ( 1.0e9f * r3GetLengthUnitsPerMeter() )
#else
#define R3_HUGE ( 1.0e5f * r3GetLengthUnitsPerMeter() )
#endif

/// Maximum parallel workers. Used for some fixed size arrays.
#define R3_MAX_WORKERS 32

/// Maximum number of tasks queued per world step. r3EnqueueTaskCallback will never be called
/// more than this per world step. This is related to R3_MAX_WORKERS. With 32 workers,
/// the maximum observed task count is 130. This allows an external task system to use a fixed
/// size array for ReBox3d task, which may help with creating stable user task pointers.
#define R3_MAX_TASKS 256

// Maximum number of colors in the constraint graph. Constraints that cannot
// find a color are added to the overflow set which are solved single-threaded.
// The compound barrel benchmark has minor overflow with 24 colors
#define R3_GRAPH_COLOR_COUNT 24

// Number of contact point buckets for counting the number of contact points per
// shape contact pair. This is just for reporting and doesn't affect simulation.
#define R3_CONTACT_MANIFOLD_COUNT_BUCKETS 8

// A small length used as a collision and constraint tolerance. Usually it is
// chosen to be numerically significant, but visually insignificant. In meters.
// @warning modifying this can have a significant impact on stability
#define R3_LINEAR_SLOP ( 0.005f * r3GetLengthUnitsPerMeter() )

/// The minimum length of a capsules. Very short capsules should be created as spheres
/// to avoid numerical problems.
#define R3_MIN_CAPSULE_LENGTH ( R3_LINEAR_SLOP )

/// Minimum contact point friction weight, lower bound for speculative points. Made small
/// enough to be washed away by weights that hit 1.
#define R3_MIN_FRICTION_WEIGHT ( 1e-10f )

/// The distance between shapes where they are considered overlapped. This is needed
/// because GJK may return small positive values for overlapped shapes in degenerate
/// configurations.
#define R3_OVERLAP_SLOP ( 0.1f * R3_LINEAR_SLOP )

/// Maximum number of simultaneous worlds that can be allocated
#ifndef R3_MAX_WORLDS
#define R3_MAX_WORLDS 128
#endif

/// The maximum rotation of a body per time step. This limit is very large and is used
/// to prevent numerical problems. You shouldn't need to adjust this.
/// @warning increasing this to 0.5f * R3_PI or greater will break continuous collision.
#define R3_MAX_ROTATION ( 0.25f * R3_PI )

/// @warning modifying this can have a significant impact on performance and stability
#ifndef R3_SPECULATIVE_DISTANCE
#define R3_SPECULATIVE_DISTANCE ( 4.0f * R3_LINEAR_SLOP )
#endif

/// The rest offset is used for mesh contact to reduce ghost collisions and assist with CCD.
/// The rest offset adjusts the contact point separation value, making the solver push the shapes
/// apart by this distance.
/// Must be at least R3_LINEAR_SLOP and less than R3_SPECULATIVE_DISTANCE.
#define R3_MESH_REST_OFFSET ( 1.0f * R3_LINEAR_SLOP )

/// The default contact recycling distance.
#define R3_CONTACT_RECYCLE_DISTANCE ( 10.0f * R3_LINEAR_SLOP )

/// The default contact recycling world angle threshold. For performance this value
/// is cos(angle/2)^2. This value corresponds to 10 degrees.
#define R3_CONTACT_RECYCLE_ANGULAR_DISTANCE ( 0.99240388f )

/// This is used to fatten AABBs in the dynamic tree. This allows proxies
/// to move by a small amount without triggering a tree adjustment. This is in meters.
/// @warning modifying this can have a significant impact on performance
#define R3_MAX_AABB_MARGIN ( 0.05f * r3GetLengthUnitsPerMeter() )

/// Per-shape AABB margin is a fraction of the shape extent (capped by R3_MAX_AABB_MARGIN).
/// Small shapes get small margins; large shapes are clamped to the cap.
#define R3_AABB_MARGIN_FRACTION 0.125f

/// The time that a body must be still before it will go to sleep. In seconds.
#define R3_TIME_TO_SLEEP 0.5f

/// The maximum number of restitution iterations. Needed to avoid a solver overflow.
#define R3_MAX_RESTITUTION_ITERATIONS 63

/// The maximum number of contact points between two touching shapes.
/// The default and minimum is 4 and this case uses a fast approximate hull to reduce the
/// point count. A larger value builds a 2D convex hull of the candidate points and then
/// simplifies it to the target by dropping the vertices that contribute the least area.
/// Useful for testing, but I don't recommend shipping with it adjusted.
/// WARNING: if you change this you risk breaking ABI and a corrupted runtime.
#ifndef R3_MAX_MANIFOLD_POINTS
#define R3_MAX_MANIFOLD_POINTS 4
#endif

/// The number of iterations for gyroscopic torques.
#ifndef R3_GYROSCOPIC_ITERATIONS
#define R3_GYROSCOPIC_ITERATIONS 1
#endif

/// The maximum number of convex hull vertices. This is fixed for performance reasons.
#define R3_MAX_HULL_VERTICES 128

/// The maximum number of convex hull faces.
#define R3_MAX_HULL_FACES 128

/// The maximum number of convex hull edges. Full edges, not half-edges.
#define R3_MAX_HULL_EDGES 128

/// Relative tolerance used to determine if two edges are parallel.
#define R3_PARALLEL_EDGE_TOL 0.005f

/// The maximum number points to use for shape cast proxies (swept point cloud).
#define R3_MAX_SHAPE_CAST_POINTS R3_MAX_HULL_VERTICES

/// These generous limits allow for easy hashing. See r3ShapePairKey.
#define R3_SHAPE_POWER 22
#define R3_CHILD_POWER ( 64 - 2 * R3_SHAPE_POWER )
#define R3_MAX_SHAPES ( 1 << R3_SHAPE_POWER )
#define R3_MAX_CHILD_SHAPES ( 1 << R3_CHILD_POWER )

/// This is the limit on how many mesh or heightfield triangles a single convex shape can collide with.
/// Increasing this will increase stack usage, so be careful. I recommend to simplify your collision data
/// before increasing this. For example, using render mesh for collision often leads to poor performance.
#ifndef R3_MAX_MESH_CONTACT_TRIANGLES
#define R3_MAX_MESH_CONTACT_TRIANGLES 512
#endif
