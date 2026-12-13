// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "math_internal.h"

#include "rebox3d/collision.h"
#include "rebox3d/types.h"

#include <stdbool.h>

typedef struct r3BroadPhase r3BroadPhase;
typedef struct r3World r3World;

typedef enum r3ShapeFlags
{
	r3_enableSensorEvents = 0x01,
	r3_enableContactEvents = 0x02,
	r3_enableCustomFiltering = 0x04,
	r3_enableHitEvents = 0x08,
	r3_enablePreSolveEvents = 0x10,
	// 0x20 is free, it was the enlarged AABB flag before the broad-phase marked the tree
	r3_enableSpeculative = 0x40,
} r3ShapeFlags;

typedef struct r3Shape
{
	int id;
	int bodyId;
	int prevShapeId;
	int nextShapeId;
	int sensorIndex;
	int proxyKey;
	r3ShapeType type;
	float density;
	float explosionScale;
	float aabbMargin;

	r3AABB aabb;
	r3Vec3 localCentroid;

	int materialCount;
	r3SurfaceMaterial material;
	r3SurfaceMaterial* materials;

	r3Filter filter;
	void* userData;
	void* userShape;

	uint32_t nameId;
	uint16_t generation;

	// r3ShapeFlags
	uint8_t flags;

	union
	{
		r3Capsule capsule;
		r3Sphere sphere;
		const r3HullData* hull;
		r3Mesh mesh;
		const r3HeightFieldData* heightField;
		const r3CompoundData* compound;
	};

} r3Shape;

// A single material shape keeps its material inline. Multi material meshes and compounds own a heap
// array. Reach the materials the same way for both: a single material shape presents its inline
// material as a one element array. Do not cache the pointer, the shapes array can move.
static inline r3SurfaceMaterial* r3GetShapeMaterials( const r3Shape* shape )
{
	return shape->materials != NULL ? shape->materials : (r3SurfaceMaterial*)&shape->material;
}

void r3CreateShapeProxy( r3World* world, r3Shape* shape, r3BodyType type, r3WorldTransform transform, bool forcePairCreation );
void r3DestroyShapeProxy( r3Shape* shape, r3BroadPhase* bp );

void r3DestroyShapeAllocations( r3World* world, r3Shape* shape );

float r3ContactRollingLength( const r3Shape* a, const r3Shape* b, const r3SurfaceMaterial* ma,
							  const r3SurfaceMaterial* mb );
r3MassData r3ComputeShapeMass( const r3Shape* shape );
r3ShapeExtent r3ComputeShapeExtent( const r3Shape* shape, r3Vec3 localCenter );
float r3ComputeShapeMinExtent( const r3Shape* shape, r3Vec3 localCenter );

r3AABB r3ComputeSweptSphereAABB( const r3Sphere* shape, r3Transform xf1, r3Transform xf2 );
r3AABB r3ComputeSweptCapsuleAABB( const r3Capsule* shape, r3Transform xf1, r3Transform xf2 );

r3AABB r3ComputeShapeAABB( const r3Shape* shape, r3Transform transform );

// Conservative world AABB for a shape inflated by extra margin. In double precision mode the
// box is built in the body local frame, translated by the double origin, and rounded outward.
r3AABB r3ComputeFatShapeAABB( const r3Shape* shape, r3WorldTransform transform, float extra );
r3AABB r3ComputeSweptShapeAABB( const r3Shape* shape, const r3Sweep* sweep, float time );
r3Vec3 r3GetShapeCentroid( const r3Shape* shape );
float r3GetShapeArea( const r3Shape* shape );
float r3GetShapeProjectedArea( const r3Shape* shape, r3Vec3 planeNormal );
const r3SurfaceMaterial* r3GetShapeSurfaceMaterial( const r3Shape* shape, int childIndex,
													int triangleIndex );
uint64_t r3GetShapeUserMaterialId( const r3Shape* shape, int childIndex, int triangleIndex );

r3ShapeProxy r3MakeShapeProxy( const r3Shape* shape );
r3ShapeProxy r3MakeLocalProxy( const r3ShapeProxy* proxy, r3Transform transform, r3Vec3* buffer );
r3AABB r3ComputeProxyAABB( const r3ShapeProxy* proxy );

r3CastOutput r3RayCastShape( const r3Shape* shape, r3Transform transform, const r3RayCastInput* input );
r3CastOutput r3ShapeCastShape( const r3Shape* shape, r3Transform transform, const r3ShapeCastInput* input );
bool r3OverlapShape( const r3Shape* shape, r3Transform transform, const r3ShapeProxy* proxy );

float r3GetShapeArea( const r3Shape* shape );
float r3GetShapeProjectedArea( const r3Shape* shape, r3Vec3 planeNormal );
r3TOIOutput r3ShapeTimeOfImpact( r3Shape* shapeA, r3Shape* shapeB, r3Sweep* sweepA, r3Sweep* sweepB, float maxFraction );

int r3CollideMoverAndSphere( r3PlaneResult* result, const r3Sphere* shape, const r3Capsule* mover );
int r3CollideMoverAndCapsule( r3PlaneResult* result, const r3Capsule* shape, const r3Capsule* mover );
int r3CollideMoverAndHull( r3PlaneResult* result, const r3HullData* shape, const r3Capsule* mover );
int r3CollideMoverAndMesh( r3PlaneResult* planes, int capacity, const r3Mesh* shape, const r3Capsule* mover );
int r3CollideMoverAndHeightField( r3PlaneResult* results, int capacity, const r3HeightFieldData* shape, const r3Capsule* mover );
int r3CollideMover( r3PlaneResult* planes, int planeCapacity, const r3Shape* shape, r3Transform transform,
					const r3Capsule* mover );

// Hull
int r3FindHullSupportVertex( const r3HullData* hull, r3Vec3 direction );
int r3FindHullSupportFace( const r3HullData* hull, r3Vec3 direction );
bool r3IsValidHull( const r3HullData* hull );
r3AABB r3ComputeSweptHullAABB( const r3HullData* shape, r3Transform xf1, r3Transform xf2 );
r3ShapeExtent r3ComputeHullExtent( const r3HullData* hull, r3Vec3 origin );
float r3ComputeHullProjectedArea( const r3HullData* hull, r3Vec3 direction );

// Height field
r3Triangle r3GetHeightFieldTriangle( const r3HeightFieldData* heightField, int triangleIndex );
int r3GetHeightFieldMaterial( const r3HeightFieldData* heightField, int triangleIndex );

static inline int r3GetHeightFieldTriangleCount( const r3HeightFieldData* heightField )
{
	int cellCount = ( heightField->rowCount - 1 ) * ( heightField->columnCount - 1 );
	return 2 * cellCount;
}

// Mesh

// Making this inline made the tree benchmarks faster.
static inline r3Triangle r3GetMeshTriangle( const r3Mesh* mesh, int triangleIndex )
{
	R3_ASSERT( 0 <= triangleIndex && triangleIndex < mesh->data->triangleCount );

	const r3MeshTriangle* triangles = r3GetMeshTriangles( mesh->data );
	const uint8_t* flags = r3GetMeshFlags( mesh->data );
	const r3Vec3* vertices = r3GetMeshVertices( mesh->data );

	r3Triangle result;
	r3MeshTriangle triangle = triangles[triangleIndex];
	uint8_t triangleFlags = flags[triangleIndex];

	r3Vec3 scale = mesh->scale;

	result.vertices[0] = r3Mul( scale, vertices[triangle.index1] );
	result.i1 = triangle.index1;

	if ( scale.x * scale.y * scale.z < 0.0f )
	{
		result.vertices[1] = r3Mul( scale, vertices[triangle.index3] );
		result.vertices[2] = r3Mul( scale, vertices[triangle.index2] );

		result.i2 = triangle.index3;
		result.i3 = triangle.index2;

		// mesh is inverted, so concave edges are now convex
		result.flags = 0;
		result.flags |= ( triangleFlags & r3_inverseConcaveEdge1 ) ? r3_concaveEdge1 : 0;
		result.flags |= ( triangleFlags & r3_inverseConcaveEdge2 ) ? r3_concaveEdge2 : 0;
		result.flags |= ( triangleFlags & r3_inverseConcaveEdge3 ) ? r3_concaveEdge3 : 0;
	}
	else
	{
		result.vertices[1] = r3Mul( scale, vertices[triangle.index2] );
		result.vertices[2] = r3Mul( scale, vertices[triangle.index3] );

		result.i2 = triangle.index2;
		result.i3 = triangle.index3;
		result.flags = triangleFlags;
	}

	return result;
}

bool r3IsValidMesh( const r3MeshData* meshData );

static inline bool r3ShouldShapesCollide( r3Filter filterA, r3Filter filterB )
{
	if ( filterA.groupIndex == filterB.groupIndex && filterA.groupIndex != 0 )
	{
		return filterA.groupIndex > 0;
	}

	return ( filterA.maskBits & filterB.categoryBits ) != 0 && ( filterA.categoryBits & filterB.maskBits ) != 0;
}

static inline bool r3ShouldQueryCollide( const r3Filter* shapeFilter, const r3QueryFilter* queryFilter )
{
	return ( shapeFilter->categoryBits & queryFilter->maskBits ) != 0 &&
		   ( shapeFilter->maskBits & queryFilter->categoryBits ) != 0;
}

static inline bool r3IsConvex( r3ShapeType type )
{
	return type == r3_sphereShape || type == r3_capsuleShape || type == r3_hullShape;
}
