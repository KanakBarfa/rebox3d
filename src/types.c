// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "rebox3d/types.h"

#include "core.h"

#include "rebox3d/constants.h"

r3WorldDef r3DefaultWorldDef( void )
{
	float lengthUnits = r3GetLengthUnitsPerMeter();

	r3WorldDef def = { 0 };
	def.gravity.x = 0.0f;
	def.gravity.y = -10.0f;
	def.relativityMode = r3_relativitySpecial;
	def.relativityFallbackPolicy = r3_relativityFallbackStrict;
	def.gravityModel = r3_gravityModelDefault;
	def.speedOfLight = 299792458.0 * (double)lengthUnits;
	def.maxGamma = 1.0e6;
	def.contractShapes = true;
	def.enableEnergyAccounting = true;
	def.hitEventThreshold = 1.0f * lengthUnits;
	def.restitutionThreshold = 1.0f * lengthUnits;
	def.restitutionIterations = 2;
	def.enableRestitutionPropagation = false;
	def.contactSpeed = 3.0f * lengthUnits;
	def.contactHertz = 30.0f;
	def.contactDampingRatio = 10.0f;

	// 400 meters per second, faster than the speed of sound
	def.maximumLinearSpeed = 400.0f * lengthUnits;

	def.isotropicInertiaTolerance = 0.2f;

	def.enableSleep = true;
	def.enableContinuous = true;
	def.internalValue = R3_SECRET_COOKIE;
	return def;
}

r3BodyDef r3DefaultBodyDef( void )
{
	r3BodyDef def = { 0 };
	def.type = r3_staticBody;
	def.rotation = r3Quat_identity;
	def.sleepThreshold = 0.05f * r3GetLengthUnitsPerMeter();
	def.safetyFactor = 0.5f;
	def.gravityScale = 1.0f;
	def.enableSleep = true;
	def.isAwake = true;
	def.isEnabled = true;
	def.enableContactRecycling = true;
	def.internalValue = R3_SECRET_COOKIE;
	return def;
}

r3Filter r3DefaultFilter( void )
{
	r3Filter filter = { R3_DEFAULT_CATEGORY_BITS, R3_DEFAULT_MASK_BITS, 0 };
	return filter;
}

r3QueryFilter r3DefaultQueryFilter( void )
{
	r3QueryFilter filter = { R3_DEFAULT_CATEGORY_BITS, R3_DEFAULT_MASK_BITS, 0, NULL };
	return filter;
}

r3SurfaceMaterial r3DefaultSurfaceMaterial( void )
{
	r3SurfaceMaterial surfaceMaterial = { 0 };
	surfaceMaterial.friction = 0.6f;
	return surfaceMaterial;
}

r3ShapeDef r3DefaultShapeDef( void )
{
	float lengthUnits = r3GetLengthUnitsPerMeter();

	r3ShapeDef def = { 0 };
	def.baseMaterial = r3DefaultSurfaceMaterial();
	// density of water
	def.density = 1000.0f / ( lengthUnits * lengthUnits * lengthUnits );
	def.explosionScale = 1.0f;
	def.filter = r3DefaultFilter();
	def.updateBodyMass = true;
	def.invokeContactCreation = true;
	def.enableSpeculativeContact = true;
	def.internalValue = R3_SECRET_COOKIE;
	return def;
}

static void r3EmptyDrawShape( void* userShape, r3WorldTransform transform, r3HexColor color, void* context )
{
	R3_UNUSED( userShape, transform, color, context );
}

static void r3EmptyDrawSegment( r3Pos p1, r3Pos p2, r3HexColor color, void* context )
{
	R3_UNUSED( p1, p2, color, context );
}

static void r3EmptyDrawTransform( r3WorldTransform transform, void* context )
{
	R3_UNUSED( transform, context );
}

static void r3EmptyDrawPoint( r3Pos p, float size, r3HexColor color, void* context )
{
	R3_UNUSED( p, size, color, context );
}

static void r3EmptyDrawSphere( r3Pos p, float radius, r3HexColor color, float alpha, void* context )
{
	R3_UNUSED( p, radius, color, alpha, context );
}

static void r3EmptyDrawCapsule( r3Pos p1, r3Pos p2, float radius, r3HexColor color, float alpha, void* context )
{
	R3_UNUSED( p1, p2, radius, color, alpha, context );
}

static void r3EmptyDrawBounds( r3AABB aabb, r3HexColor color, void* context )
{
	R3_UNUSED( aabb, color, context );
}

static void r3EmptyDrawBox( r3Vec3 extents, r3WorldTransform transform, r3HexColor color, void* context )
{
	R3_UNUSED( extents, transform, color, context );
}

static void r3EmptyDrawString( r3Pos p, const char* s, r3HexColor color, void* context )
{
	R3_UNUSED( p, s, color, context );
}

r3DebugDraw r3DefaultDebugDraw( void )
{
	r3DebugDraw draw = { 0 };

	// These allow the user to skip some implementations and not hit null exceptions.
	draw.DrawShapeFcn = r3EmptyDrawShape;
	draw.DrawSegmentFcn = r3EmptyDrawSegment;
	draw.DrawTransformFcn = r3EmptyDrawTransform;
	draw.DrawPointFcn = r3EmptyDrawPoint;
	draw.DrawSphereFcn = r3EmptyDrawSphere;
	draw.DrawCapsuleFcn = r3EmptyDrawCapsule;
	draw.DrawBoundsFcn = r3EmptyDrawBounds;
	draw.DrawBoxFcn = r3EmptyDrawBox;
	draw.DrawStringFcn = r3EmptyDrawString;

	// Not too small, not too big.
	float h = 100.0f * r3GetLengthUnitsPerMeter();
	draw.drawingBounds = (r3AABB){
		.lowerBound = { -h, -h, -h },
		.upperBound = { h, h, h },
	};

	draw.jointScale = 1.0f;
	draw.forceScale = 0.001f;

	return draw;
}
