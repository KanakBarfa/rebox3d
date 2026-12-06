// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "gfx/draw_overlay.h"
#include "gfx/utility.h"

#include "rebox3d/collision.h"

// Neutral-dielectric material defaults for the short-form shape calls.
#define DEFAULT_METALLIC 0.0f
#define DEFAULT_ROUGHNESS 0.5f

// Thickness/size defaults for the short-form overlay calls
#define DEFAULT_LINE_THICKNESS_PX 1.5f
#define DEFAULT_POINT_SIZE_PX 4.0f

// Arrow head length as a fraction of the shaft length
#define DEFAULT_ARROW_HEAD_FRAC 0.15f

#ifdef __cplusplus
extern "C"
{
#endif

// World space draw API. Every call takes absolute world coordinates and demotes against the
// draw origin (set to the camera focus each frame, SetDrawOrigin) before handing float
// coordinates to the renderer. The shift happens in double far from the origin, so the
// overlay and impostor primitives only ever see small coordinates. Identity in float mode
// where r3Pos aliases r3Vec3 and the origin is zero.
void SetDrawOrigin( r3Pos origin );

// The draw origin the host and engine debug callbacks demote against (the camera focus).
r3Pos GetDrawOrigin( void );

// Cube. transform places and orients the cube. scale is the cube's full side
// lengths (it multiplies the unit cube proxy, which spans [-0.5, 0.5]).
void DrawCube( r3WorldTransform transform, r3Vec3 scale, Vec4 baseColor );
void DrawCubeEx( r3WorldTransform transform, r3Vec3 scale, Vec4 baseColor, float metallic, float roughness,
				 TransparentShadowCast shadowCast );

// Sphere impostor. transform supplies the orientation (rotation drives the
// surface pattern so spin is visible) and the center (translation).
void DrawSphere( r3WorldTransform transform, float radius, Vec4 baseColor );
void DrawSphereEx( r3WorldTransform transform, float radius, Vec4 baseColor, float metallic, float roughness,
				   TransparentShadowCast shadowCast );

// Capsule impostor. transform supplies the orientation (the capsule's local +X
// axis becomes the world long axis, rotation about local +X drives the
// cylinder/cap surface pattern so roll is visible) and the center
// (translation). halfLength is the distance from center to either cap
// center along local +X.
void DrawCapsule( r3WorldTransform transform, float halfLength, float radius, Vec4 baseColor );
void DrawCapsuleEx( r3WorldTransform transform, float halfLength, float radius, Vec4 baseColor, float metallic, float roughness,
					TransparentShadowCast shadowCast );

// Solid shape wrappers over the impostor primitives. They take ReBox3d shape
// types and fold the shape-local frame into the transform, so samples draw
// straight from collision data.
void DrawSolidSphere( r3WorldTransform transform, r3Sphere sphere, Vec4 color );
void DrawSolidCapsule( r3WorldTransform transform, r3Capsule capsule, Vec4 color );

// Convex hull wireframe. Each undirected edge once, in world space.
void DrawHull( r3WorldTransform transform, const r3HullData* hull, Vec4 color );

// Plane as a unit wireframe quad through the point, plus a short normal and a dot.
void DrawPlane( r3Vec3 normal, r3Pos point, Vec4 color );

// All overlay submissions land in the renderer's per-frame overlay arenas
// and are drawn into the MSAA HDR scene target after opaque + sky, before
// the AgX tone map pass. Colors are straight (non-premultiplied) linear RGBA.

void DrawLine( r3Pos a, r3Pos b, Vec4 color );
void DrawLineEx( r3Pos a, r3Pos b, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode );

// Debug point, size in pixels. Dimmed rather than hidden when occluded so
// contact and witness points stay visible through geometry.
void DrawPoint( r3Pos p, float size, Vec4 color );
void DrawPointEx( r3Pos p, Vec4 color, float size, OverlayThicknessUnit sizeUnit, OverlayOcclusionMode occlusionMode );

// Single-arrow shaft from a to b with two short angled head segments at b.
// headLengthFrac is the head length as a fraction of the shaft length
void DrawArrow( r3Pos a, r3Pos b, Vec4 color );
void DrawArrowEx( r3Pos a, r3Pos b, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				  OverlayOcclusionMode occlusionMode, float headLengthFrac );

// Three orthogonal lines through center, total length size per axis, uniform color.
void DrawCross( r3Pos center, float size, Vec4 color );
void DrawCrossEx( r3Pos center, float size, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				  OverlayOcclusionMode occlusionMode );

// Wireframe AABB (12 edges) between world-space min and max corners. The AABB stays float
// world space, so the corners demote against the draw origin in double before they render.
void DrawAabb( r3Vec3 min, r3Vec3 max, Vec4 color );
void DrawAabbEx( r3Vec3 min, r3Vec3 max, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode );

// AABB wireframe expanded outward by `extension` on every side.
void DrawBounds( r3AABB bounds, float extension, Vec4 color );

// Draw RGB axes
void DrawAxes( r3WorldTransform transform, float size );
void DrawAxesEx( r3WorldTransform transform, float size, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode );

// Planar overlay grid centered at `center`, lying in the plane defined by
// `normal`. `halfExtent` is the half-width per in-plane axis, `divisions` the
// cell count per axis. Emits 2 * (divisions + 1) lines along an orthonormal
// basis derived from the normal, so it is not pinned to a Y-up ground plane.
void DrawGrid( r3Pos center, r3Vec3 normal, float halfExtent, int divisions, Vec4 color );

// Gray ground grid in the XZ plane, `size` meters half-extent with 1 m cells.
void DrawGroundGrid( int size );

// Wireframe triangle: three overlay lines a -> b -> c -> a.
void DrawTriangle( r3WorldTransform transform, r3Vec3 a, r3Vec3 b, r3Vec3 c, Vec4 color );

void DrawWireSphere( r3WorldTransform transform, const r3Sphere* sphere, int segments, Vec4 color );
void DrawWireCapsule( r3WorldTransform transform, const r3Capsule* capsule, int segments, Vec4 color );

// printf-style positioned text label. The renderer projects with its latched camera.
R3_PRINTF_FORMAT(3, 4)
void DrawString3D( r3Pos point, Vec4 color, const char* format, ... );

#ifdef __cplusplus
} // extern "C"
#endif
