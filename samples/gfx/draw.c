// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/draw.h"

#include "gfx/overlay.h"
#include "gfx/renderer.h"
#include "gfx/text.h"

#include <stdarg.h>
#include <stdio.h>

// World position every draw demotes against. The host points it at the camera eye each
// frame, so the shift happens in double far from the origin and the overlay and impostor
// primitives only ever see small coordinates. Zero by default, which makes the demotion an
// identity and matches absolute coordinates.
static r3Pos s_drawOrigin;

// Shift a world position into the draw-origin-relative frame the primitives render in.
static inline r3Vec3 ToRelative( r3Pos worldPoint )
{
	return r3SubPos( worldPoint, s_drawOrigin );
}

// Shift a world transform into the relative frame. Rotation rides through unchanged.
static inline r3Transform ToRelativeFrame( r3WorldTransform transform )
{
	return r3ToRelativeTransform( transform, s_drawOrigin );
}

void SetDrawOrigin( r3Pos origin )
{
	s_drawOrigin = origin;
}

r3Pos GetDrawOrigin( void )
{
	return s_drawOrigin;
}

void DrawCubeEx( r3WorldTransform transform, r3Vec3 scale, Vec4 baseColor, float metallic, float roughness,
				 TransparentShadowCast shadowCast )
{
	AppendCube( ToRelativeFrame( transform ), scale, baseColor, metallic, roughness, shadowCast );
}

void DrawCube( r3WorldTransform transform, r3Vec3 scale, Vec4 baseColor )
{
	DrawCubeEx( transform, scale, baseColor, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_FULL );
}

void DrawSphereEx( r3WorldTransform transform, float radius, Vec4 baseColor, float metallic, float roughness,
				   TransparentShadowCast shadowCast )
{
	AppendSphere( ToRelativeFrame( transform ), radius, baseColor, metallic, roughness, shadowCast );
}

void DrawSphere( r3WorldTransform transform, float radius, Vec4 baseColor )
{
	DrawSphereEx( transform, radius, baseColor, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_FULL );
}

void DrawCapsuleEx( r3WorldTransform transform, float halfLength, float radius, Vec4 baseColor, float metallic, float roughness,
					TransparentShadowCast shadowCast )
{
	AppendCapsule( ToRelativeFrame( transform ), halfLength, radius, baseColor, metallic, roughness, shadowCast );
}

void DrawCapsule( r3WorldTransform transform, float halfLength, float radius, Vec4 baseColor )
{
	DrawCapsuleEx( transform, halfLength, radius, baseColor, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_FULL );
}

void DrawSolidSphere( r3WorldTransform transform, r3Sphere sphere, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );
	r3Transform world = { r3TransformPoint( rel, sphere.center ), rel.q };
	AppendSphere( world, sphere.radius, color, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_FULL );
}

void DrawSolidCapsule( r3WorldTransform transform, r3Capsule capsule, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );
	r3Vec3 c1 = r3TransformPoint( rel, capsule.center1 );
	r3Vec3 c2 = r3TransformPoint( rel, capsule.center2 );
	r3Vec3 axis = r3Sub( c2, c1 );
	float length = r3Length( axis );

	// Impostor cylinder runs along local +X, so align +X with the capsule axis.
	r3Quat q = rel.q;
	if ( length > 1e-6f )
	{
		q = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisX, r3MulSV( 1.0f / length, axis ) );
	}

	r3Transform world = { r3MulSV( 0.5f, r3Add( c1, c2 ) ), q };
	AppendCapsule( world, 0.5f * length, capsule.radius, color, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_FULL );
}

void DrawHull( r3WorldTransform transform, const r3HullData* hull, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );
	const r3Vec3* points = r3GetHullPoints( hull );
	const r3HullHalfEdge* edges = r3GetHullEdges( hull );

	// Half-edges come in twin pairs, so draw each undirected edge once.
	for ( int i = 0; i < hull->edgeCount; ++i )
	{
		if ( i >= edges[i].twin )
		{
			continue;
		}
		r3Vec3 p1 = r3TransformPoint( rel, points[edges[i].origin] );
		r3Vec3 p2 = r3TransformPoint( rel, points[edges[edges[i].twin].origin] );
		OverlayAppendLine( p1, p2, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	}
}

void DrawPlane( r3Vec3 normal, r3Pos point, Vec4 color )
{
	r3Vec3 c = ToRelative( point );
	r3Vec3 perp1 = r3Perp( normal );
	r3Vec3 perp2 = r3Cross( perp1, normal );
	r3Vec3 p1 = r3Add( c, r3Add( perp1, perp2 ) );
	r3Vec3 p2 = r3Add( c, r3Sub( perp2, perp1 ) );
	r3Vec3 p3 = r3Sub( c, r3Add( perp1, perp2 ) );
	r3Vec3 p4 = r3Add( c, r3Sub( perp1, perp2 ) );
	float th = DEFAULT_LINE_THICKNESS_PX;
	OverlayAppendLine( p1, p2, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( p2, p3, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( p3, p4, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( p4, p1, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( c, r3Add( c, r3MulSV( 0.5f, normal ) ), color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendPoint( c, color, 10.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
}

void DrawLineEx( r3Pos a, r3Pos b, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode )
{
	OverlayAppendLine( ToRelative( a ), ToRelative( b ), color, thickness, thicknessUnit, occlusionMode );
}

void DrawLine( r3Pos a, r3Pos b, Vec4 color )
{
	DrawLineEx( a, b, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

void DrawPointEx( r3Pos p, Vec4 color, float size, OverlayThicknessUnit sizeUnit, OverlayOcclusionMode occlusionMode )
{
	OverlayAppendPoint( ToRelative( p ), color, size, sizeUnit, occlusionMode );
}

void DrawPoint( r3Pos p, float size, Vec4 color )
{
	DrawPointEx( p, color, size, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
}

void DrawArrowEx( r3Pos a, r3Pos b, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				  OverlayOcclusionMode occlusionMode, float headLengthFrac )
{
	r3Vec3 tail = ToRelative( a );
	r3Vec3 tip = ToRelative( b );
	OverlayAppendLine( tail, tip, color, thickness, thicknessUnit, occlusionMode );

	r3Vec3 shaft = r3Sub( tip, tail );
	float shaftLen = r3Length( shaft );
	if ( shaftLen < 1e-6f )
	{
		return;
	}
	r3Vec3 dir = { shaft.x / shaftLen, shaft.y / shaftLen, shaft.z / shaftLen };
	r3Vec3 perp = r3Perp( dir );
	float headLen = shaftLen * headLengthFrac;

	r3Vec3 backFromTip = r3MulSV( -headLen, dir );
	r3Vec3 sideStep = r3MulSV( headLen * 0.5f, perp );
	r3Vec3 tip1 = r3Add( tip, r3Add( backFromTip, sideStep ) );
	r3Vec3 tip2 = r3Add( tip, r3Sub( backFromTip, sideStep ) );
	OverlayAppendLine( tip, tip1, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( tip, tip2, color, thickness, thicknessUnit, occlusionMode );
}

void DrawArrow( r3Pos a, r3Pos b, Vec4 color )
{
	DrawArrowEx( a, b, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE,
				 DEFAULT_ARROW_HEAD_FRAC );
}

void DrawCrossEx( r3Pos center, float size, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				  OverlayOcclusionMode occlusionMode )
{
	r3Vec3 c = ToRelative( center );
	float h = size * 0.5f;
	OverlayAppendLine( (r3Vec3){ c.x - h, c.y, c.z }, (r3Vec3){ c.x + h, c.y, c.z }, color, thickness, thicknessUnit,
					   occlusionMode );
	OverlayAppendLine( (r3Vec3){ c.x, c.y - h, c.z }, (r3Vec3){ c.x, c.y + h, c.z }, color, thickness, thicknessUnit,
					   occlusionMode );
	OverlayAppendLine( (r3Vec3){ c.x, c.y, c.z - h }, (r3Vec3){ c.x, c.y, c.z + h }, color, thickness, thicknessUnit,
					   occlusionMode );
}

void DrawCross( r3Pos center, float size, Vec4 color )
{
	DrawCrossEx( center, size, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

void DrawAabbEx( r3Vec3 mn, r3Vec3 mx, Vec4 color, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode )
{
	// The box is float world space, so promote each corner and difference against the origin in
	// double before it demotes. Far from the origin a plain narrow could clip a corner.
	r3Vec3 c000 = ToRelative( r3ToPos( (r3Vec3){ mn.x, mn.y, mn.z } ) );
	r3Vec3 c100 = ToRelative( r3ToPos( (r3Vec3){ mx.x, mn.y, mn.z } ) );
	r3Vec3 c010 = ToRelative( r3ToPos( (r3Vec3){ mn.x, mx.y, mn.z } ) );
	r3Vec3 c110 = ToRelative( r3ToPos( (r3Vec3){ mx.x, mx.y, mn.z } ) );
	r3Vec3 c001 = ToRelative( r3ToPos( (r3Vec3){ mn.x, mn.y, mx.z } ) );
	r3Vec3 c101 = ToRelative( r3ToPos( (r3Vec3){ mx.x, mn.y, mx.z } ) );
	r3Vec3 c011 = ToRelative( r3ToPos( (r3Vec3){ mn.x, mx.y, mx.z } ) );
	r3Vec3 c111 = ToRelative( r3ToPos( (r3Vec3){ mx.x, mx.y, mx.z } ) );

	// 4 bottom edges (y = mn.y).
	OverlayAppendLine( c000, c100, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c100, c101, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c101, c001, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c001, c000, color, thickness, thicknessUnit, occlusionMode );
	// 4 top edges (y = mx.y).
	OverlayAppendLine( c010, c110, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c110, c111, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c111, c011, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c011, c010, color, thickness, thicknessUnit, occlusionMode );
	// 4 vertical edges.
	OverlayAppendLine( c000, c010, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c100, c110, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c101, c111, color, thickness, thicknessUnit, occlusionMode );
	OverlayAppendLine( c001, c011, color, thickness, thicknessUnit, occlusionMode );
}

void DrawAabb( r3Vec3 mn, r3Vec3 mx, Vec4 color )
{
	DrawAabbEx( mn, mx, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

void DrawBounds( r3AABB bounds, float extension, Vec4 color )
{
	r3Vec3 e = { extension, extension, extension };
	DrawAabb( r3Sub( bounds.lowerBound, e ), r3Add( bounds.upperBound, e ), color );
}

void DrawAxesEx( r3WorldTransform transform, float size, float thickness, OverlayThicknessUnit thicknessUnit,
				 OverlayOcclusionMode occlusionMode )
{
	r3Transform rel = ToRelativeFrame( transform );
	r3Vec3 origin = rel.p;
	r3Matrix3 basis = r3MakeMatrixFromQuat( rel.q );
	OverlayAppendLine( origin, r3MulAdd( origin, size, basis.cx ), MakeVec4( 1.0f, 0.0f, 0.0f, 1.0f ), thickness, thicknessUnit,
					   occlusionMode );
	OverlayAppendLine( origin, r3MulAdd( origin, size, basis.cy ), MakeVec4( 0.0f, 1.0f, 0.0f, 1.0f ), thickness, thicknessUnit,
					   occlusionMode );
	OverlayAppendLine( origin, r3MulAdd( origin, size, basis.cz ), MakeVec4( 0.0f, 0.0f, 1.0f, 1.0f ), thickness, thicknessUnit,
					   occlusionMode );
}

void DrawAxes( r3WorldTransform transform, float size )
{
	DrawAxesEx( transform, size, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

void DrawGrid( r3Pos center, r3Vec3 normal, float halfExtent, int divisions, Vec4 color )
{
	if ( divisions < 1 || halfExtent <= 0.0f )
	{
		return;
	}
	r3Vec3 c = ToRelative( center );

	// Orthonormal in-plane axes from the normal.
	r3Vec3 n = r3Normalize( normal );
	r3Vec3 u = r3Normalize( r3Perp( n ) );
	r3Vec3 v = r3Cross( n, u );

	const float step = ( 2.0f * halfExtent ) / (float)divisions;
	for ( int i = 0; i <= divisions; ++i )
	{
		const float o = -halfExtent + (float)i * step;
		// Line spanning u at this offset along v.
		r3Vec3 ua = r3Add( c, r3Add( r3MulSV( -halfExtent, u ), r3MulSV( o, v ) ) );
		r3Vec3 ub = r3Add( c, r3Add( r3MulSV( halfExtent, u ), r3MulSV( o, v ) ) );
		OverlayAppendLine( ua, ub, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
		// Line spanning v at this offset along u.
		r3Vec3 va = r3Add( c, r3Add( r3MulSV( o, u ), r3MulSV( -halfExtent, v ) ) );
		r3Vec3 vb = r3Add( c, r3Add( r3MulSV( o, u ), r3MulSV( halfExtent, v ) ) );
		OverlayAppendLine( va, vb, color, DEFAULT_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	}
}

void DrawGroundGrid( int size )
{
	Vec4 color = MakeVec4( 0.3f, 0.3f, 0.3f, 0.3f );
	DrawGrid( r3Pos_zero, r3Vec3_axisY, (float)size, size, color );
}

void DrawTriangle( r3WorldTransform transform, r3Vec3 a, r3Vec3 b, r3Vec3 c, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );

	r3Vec3 ra = r3TransformPoint( rel, a );
	r3Vec3 rb = r3TransformPoint( rel, b );
	r3Vec3 rc = r3TransformPoint( rel, c );
	float th = DEFAULT_LINE_THICKNESS_PX;
	OverlayAppendLine( ra, rb, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( rb, rc, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( rc, ra, color, th, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

// Disc of `segments` lines in the plane through `center` (relative frame) with the given normal.
static void DrawDisc( r3Vec3 center, r3Vec3 normal, float radius, int segments, Vec4 color )
{
	r3Vec3 tangent1 = r3Perp( normal );
	r3Vec3 tangent2 = r3Cross( normal, tangent1 );

	float delta = 2.0f * R3_PI / segments;
	float cosine = cosf( delta );
	float sine = sinf( delta );

	float x1 = radius, y1 = 0.0f;
	r3Vec3 vertex1 = r3Add( center, r3Blend2( x1, tangent1, y1, tangent2 ) );

	for ( int i = 0; i < segments; ++i )
	{
		float x2 = cosine * x1 - sine * y1;
		float y2 = sine * x1 + cosine * y1;
		r3Vec3 vertex2 = r3Add( center, r3Blend2( x2, tangent1, y2, tangent2 ) );

		OverlayAppendLine( vertex1, vertex2, color, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );

		x1 = x2;
		y1 = y2;
		vertex1 = vertex2;
	}
}

// Arc swept `maxDegrees` from `start` about `normal`, in the relative frame.
static void DrawArc( r3Vec3 center, r3Vec3 normal, float radius, r3Vec3 start, float maxDegrees, int segments, Vec4 color )
{
	r3Vec3 tangent1 = r3Normalize( start );
	r3Vec3 tangent2 = r3Cross( normal, tangent1 );

	float deltaDegrees = maxDegrees / segments;
	r3CosSin cs = r3ComputeCosSin( R3_DEG_TO_RAD * deltaDegrees );
	float x1 = radius, y1 = 0.0f;

	r3Vec3 vertex1 = r3Add( center, r3Blend2( x1, tangent1, y1, tangent2 ) );

	for ( float angle = 0.0f; angle < maxDegrees - 0.001f; angle += deltaDegrees )
	{
		float x2 = cs.cosine * x1 - cs.sine * y1;
		float y2 = cs.sine * x1 + cs.cosine * y1;
		r3Vec3 vertex2 = r3Add( center, r3Blend2( x2, tangent1, y2, tangent2 ) );

		OverlayAppendLine( vertex1, vertex2, color, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );

		x1 = x2;
		y1 = y2;
		vertex1 = vertex2;
	}
}

void DrawWireSphere( r3WorldTransform transform, const r3Sphere* sphere, int segments, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );
	r3Vec3 center = r3TransformPoint( rel, sphere->center );
	float radius = sphere->radius;

	r3Vec3 axisX = r3RotateVector( rel.q, (r3Vec3){ 1.0f, 0.0f, 0.0f } );
	r3Vec3 axisY = r3RotateVector( rel.q, (r3Vec3){ 0.0f, 1.0f, 0.0f } );
	r3Vec3 axisZ = r3RotateVector( rel.q, (r3Vec3){ 0.0f, 0.0f, 1.0f } );

	DrawDisc( center, axisX, radius, segments, color );
	DrawDisc( center, axisY, radius, segments, color );
	DrawDisc( center, axisZ, radius, segments, color );
}

void DrawWireCapsule( r3WorldTransform transform, const r3Capsule* capsule, int segments, Vec4 color )
{
	r3Transform rel = ToRelativeFrame( transform );
	r3Vec3 center1 = r3TransformPoint( rel, capsule->center1 );
	r3Vec3 center2 = r3TransformPoint( rel, capsule->center2 );
	float radius = capsule->radius;

	r3Vec3 normal = r3Normalize( r3Sub( center2, center1 ) );
	r3Vec3 tangent1 = r3Perp( normal );
	r3Vec3 tangent2 = r3Cross( normal, tangent1 );

	OverlayAppendLine( r3MulAdd( center1, radius, tangent1 ), r3MulAdd( center2, radius, tangent1 ), color, 2.0f,
					   OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );
	OverlayAppendLine( r3MulAdd( center1, radius, tangent2 ), r3MulAdd( center2, radius, tangent2 ), color, 2.0f,
					   OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );
	OverlayAppendLine( r3MulSub( center1, radius, tangent1 ), r3MulSub( center2, radius, tangent1 ), color, 2.0f,
					   OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );
	OverlayAppendLine( r3MulSub( center1, radius, tangent2 ), r3MulSub( center2, radius, tangent2 ), color, 2.0f,
					   OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DASHED );

	DrawArc( center1, r3Neg( tangent1 ), radius, tangent2, 180.0f, segments / 2, color );
	DrawArc( center1, tangent2, radius, tangent1, 180.0f, segments / 2, color );
	DrawArc( center2, tangent1, radius, tangent2, 180.0f, segments / 2, color );
	DrawArc( center2, r3Neg( tangent2 ), radius, tangent1, 180.0f, segments / 2, color );

	DrawDisc( center1, normal, radius, segments, color );
	DrawDisc( center2, normal, radius, segments, color );
}

void DrawString3D( r3Pos point, Vec4 color, const char* format, ... )
{
	va_list args;
	va_start( args, format );
	char buffer[256];
	vsnprintf( buffer, sizeof( buffer ), format, args );
	va_end( args );
	DrawString( ToRelative( point ), color, buffer );
}
