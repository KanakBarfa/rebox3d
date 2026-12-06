// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"
#include "math_functions.h"
#include "types.h"

#include <stdbool.h>
#include <stddef.h>

/**
 * @addtogroup tree
 * @{
 */

/// Constructing the tree initializes the node pool.
R3_API r3DynamicTree r3DynamicTree_Create( int proxyCapacity );

/// Destroy the tree, freeing the node pool.
R3_API void r3DynamicTree_Destroy( r3DynamicTree* tree );

/// Create a proxy. Provide an AABB and a userData value.
R3_API int r3DynamicTree_CreateProxy( r3DynamicTree* tree, r3AABB aabb, uint64_t categoryBits, uint64_t userData );

/// Destroy a proxy. This asserts if the id is invalid.
R3_API void r3DynamicTree_DestroyProxy( r3DynamicTree* tree, int proxyId );

/// Move a proxy to a new AABB by removing and reinserting into the tree.
R3_API void r3DynamicTree_MoveProxy( r3DynamicTree* tree, int proxyId, r3AABB aabb );

/// Enlarge a proxy and enlarge ancestors as necessary.
R3_API void r3DynamicTree_EnlargeProxy( r3DynamicTree* tree, int proxyId, r3AABB aabb );

/// Modify the category bits on a proxy. This is an expensive operation.
R3_API void r3DynamicTree_SetCategoryBits( r3DynamicTree* tree, int proxyId, uint64_t categoryBits );

/// Get the category bits on a proxy.
R3_API uint64_t r3DynamicTree_GetCategoryBits( r3DynamicTree* tree, int proxyId );

/// Query an AABB for overlapping proxies. The callback function is called for each proxy that overlaps the supplied AABB.
///	@return performance data
R3_API r3TreeStats r3DynamicTree_Query( const r3DynamicTree* tree, r3AABB aabb, uint64_t maskBits, bool requireAllBits,
										r3TreeQueryCallbackFcn* callback, void* context );

/// Query an AABB for the closest object. The callback function is called for each proxy that might be closest to the supplied
/// point.
/// @param tree the dynamic tree to query
/// @param point the query point
/// @param maskBits proxies are skipped if the bit-wise AND with the proxy category bits is zero
/// @param requireAllBits proxies are skipped if the bit-wise AND with the proxy category bits does not equal the maskBits
/// @param callback a user provided instance of r3TreeQueryClosestCallbackFcn
/// @param context a user context object that is provided to the callback
/// @param minDistanceSqr the initial and final minimum squared distance. Provide a small initial to restrict the search and
/// improve performance. If the value is large this query has performance that scales linearly with the number of proxies and
/// would be slower than a brute force search.
///	@return performance data
R3_API r3TreeStats r3DynamicTree_QueryClosest( const r3DynamicTree* tree, r3Vec3 point, uint64_t maskBits, bool requireAllBits,
											   r3TreeQueryClosestCallbackFcn* callback, void* context, float* minDistanceSqr );

/// Ray cast against the proxies in the tree. This relies on the callback
/// to perform an exact ray cast in the case where the proxy contains a shape.
/// The callback also performs any collision filtering. This has performance
/// roughly equal to k * log(n), where k is the number of collisions and n is the
/// number of proxies in the tree.
/// Bit-wise filtering using mask bits can greatly improve performance in some scenarios.
///	However, this filtering may be approximate, so the user should still apply filtering to results.
/// @param tree the dynamic tree to ray cast
/// @param input the ray cast input data. The ray extends from p1 to p1 + maxFraction * (p2 - p1)
/// @param maskBits bit mask test: `bool accept = (maskBits & proxy->categoryBits) != 0;`
/// @param requireAllBits modifies bit mask test: `bool accept = (maskBits & proxy->categoryBits) == maskBits;`
/// @param callback a callback function that is called for each proxy that is hit by the ray
/// @param context user context that is passed to the callback
///	@return performance data
R3_API r3TreeStats r3DynamicTree_RayCast( const r3DynamicTree* tree, const r3RayCastInput* input, uint64_t maskBits,
										  bool requireAllBits, r3TreeRayCastCallbackFcn* callback, void* context );

/// Sweep an AABB through the tree. The box is in the tree's world float frame and the callback
/// re-differences each shape at full precision against the query origin. Used by the large world
/// spatial queries so the tree traversal stays float while the narrow phase stays precise.
R3_API r3TreeStats r3DynamicTree_BoxCast( const r3DynamicTree* tree, const r3BoxCastInput* input, uint64_t maskBits,
										  bool requireAllBits, r3TreeBoxCastCallbackFcn* callback, void* context );

/// Get the height of the binary tree.
R3_API int r3DynamicTree_GetHeight( const r3DynamicTree* tree );

/// Get the ratio of the sum of the node areas to the root area.
R3_API float r3DynamicTree_GetAreaRatio( const r3DynamicTree* tree );

/// Get the bounding box that contains the entire tree
R3_API r3AABB r3DynamicTree_GetRootBounds( const r3DynamicTree* tree );

/// Get the number of proxies created
R3_API int r3DynamicTree_GetProxyCount( const r3DynamicTree* tree );

/// Rebuild the tree while retaining subtrees that haven't changed. Returns the number of boxes sorted.
R3_API int r3DynamicTree_Rebuild( r3DynamicTree* tree, bool fullBuild );

/// Get the number of bytes used by this tree
R3_API int r3DynamicTree_GetByteCount( const r3DynamicTree* tree );

/// Validate this tree. For testing.
R3_API void r3DynamicTree_Validate( const r3DynamicTree* tree );

/// Validate this tree has no moved nodes. For testing.
R3_API void r3DynamicTree_ValidateNoMoved( const r3DynamicTree* tree );

/// Save this tree to a file for debugging
R3_API void r3DynamicTree_Save( const r3DynamicTree* tree, const char* fileName );

/// Load a file for debugging
R3_API r3DynamicTree r3DynamicTree_Load( const char* fileName, float scale );

/// Get proxy user data
R3_INLINE uint64_t r3DynamicTree_GetUserData( const r3DynamicTree* tree, int proxyId )
{
	return tree->proxies[proxyId].userData;
}

/// Get the AABB of a proxy
R3_INLINE r3AABB r3DynamicTree_GetAABB( const r3DynamicTree* tree, int proxyId )
{
	return tree->nodes[tree->proxies[proxyId].node].aabb;
}

/**@}*/ // tree

/**
 * @addtogroup hull
 * @{
 */

/// Get read only hull vertices.
R3_INLINE const r3HullVertex* r3GetHullVertices( const r3HullData* hull )
{
	if ( hull->vertexOffset == 0 )
	{
		return NULL;
	}

	return (const r3HullVertex*)( (intptr_t)hull + hull->vertexOffset );
}

/// Get read only hull points.
R3_INLINE const r3Vec3* r3GetHullPoints( const r3HullData* hull )
{
	if ( hull->pointOffset == 0 )
	{
		return NULL;
	}

	return (const r3Vec3*)( (intptr_t)hull + hull->pointOffset );
}

/// Get read only hull half edges.
R3_INLINE const r3HullHalfEdge* r3GetHullEdges( const r3HullData* hull )
{
	if ( hull->edgeOffset == 0 )
	{
		return NULL;
	}

	return (const r3HullHalfEdge*)( (intptr_t)hull + hull->edgeOffset );
}

/// Get read only hull planes.
R3_INLINE const r3Plane* r3GetHullPlanes( const r3HullData* hull )
{
	if ( hull->planeOffset == 0 )
	{
		return NULL;
	}

	return (const r3Plane*)( (intptr_t)hull + hull->planeOffset );
}

/// Get read only hull faces.
R3_INLINE const r3HullFace* r3GetHullFaces( const r3HullData* hull )
{
	if ( hull->faceOffset == 0 )
	{
		return NULL;
	}

	return (const r3HullFace*)( (intptr_t)hull + hull->faceOffset );
}

/// Get read only SOA vertices. This is an array of vertices with all x values,
/// y values, and z values as separate arrays. The array lengths are padded to
/// a multiple of 8. The padded values are repeats of the first value.
R3_INLINE const float* r3GetHullSoaVertices( const r3HullData* hull )
{
	if ( hull->soaVertexOffset == 0 )
	{
		return NULL;
	}

	return (const float*)( (intptr_t)hull + hull->soaVertexOffset );
}

/// Get read only SOA unit normal vectors. This is an array of normals with all x values,
/// y values, and z values as separate arrays. The array lengths are padded to
/// a multiple of 8. The padded values are 0.
R3_INLINE const float* r3GetHullSoaNormals( const r3HullData* hull )
{
	if ( hull->soaNormalOffset == 0 )
	{
		return NULL;
	}

	return (const float*)( (intptr_t)hull + hull->soaNormalOffset );
}

/// Get the dot products of the two adjacent face normals for each full edge.
R3_INLINE const float* r3GetHullEdgeCosines( const r3HullData* hull )
{
	if ( hull->edgeCosineOffset == 0 )
	{
		return NULL;
	}

	return (const float*)( (intptr_t)hull + hull->edgeCosineOffset );
}

/// Create a tessellated cylinder as a hull.
R3_API r3HullData* r3CreateCylinder( float height, float radius, float yOffset, int sides );

/// Create a tessellated cone as a hull.
R3_API r3HullData* r3CreateCone( float height, float radius1, float radius2, int slices );

/// Create a rock shaped hull.
R3_API r3HullData* r3CreateRock( float radius );

/// Hull of 32 pseudo random points on a sphere. From the convex pile hull in PEEL.
R3_API r3HullData* r3CreateComplexHull( float radius );

/// Create a generic convex hull. This can fail if R3_MAX_HULL_VERTICES, R3_MAX_HULL_FACES,
/// or R3_MAX_HULL_EDGES is exceeded.
R3_API r3HullData* r3CreateHull( const r3Vec3* points, int pointCount, int maxVertexCount );

/// Deep clone a hull.
R3_API r3HullData* r3CloneHull( const r3HullData* hull );

/// Clone and transform a hull. Supports non-uniform and mirroring scale.
R3_API r3HullData* r3CloneAndTransformHull( const r3HullData* original, r3Transform transform, r3Vec3 scale );

/// Destroy a hull.
R3_API void r3DestroyHull( r3HullData* hull );

/// Make a cube as a hull. Do not call r3DestroyHull on this.
R3_API r3BoxHull r3MakeCubeHull( float halfWidth );

/// Make a box as a hull. Do not call r3DestroyHull on this.
R3_API r3BoxHull r3MakeBoxHull( float hx, float hy, float hz );

/// Make an offset box as a hull. Do not call r3DestroyHull on this.
R3_API r3BoxHull r3MakeOffsetBoxHull( float hx, float hy, float hz, r3Vec3 offset );

/// Make a transformed box as a hull. Do not call r3DestroyHull on this.
/// @param hx, hy, hz positive half widths
/// @param transform local transform of box
R3_API r3BoxHull r3MakeTransformedBoxHull( float hx, float hy, float hz, r3Transform transform );

/// This makes a transformed box hull with post scaling. This is useful for boxes that are scaled in
/// a level editor. Such scaling can have reflection and shear. In the case of shear the result
/// may be approximate. If you need to support shear consider using r3CreateHull.
/// Do not call r3DestroyHull on this.
/// @param halfWidths positive half widths
/// @param transform local transform of box
/// @param postScale scale applied after the transform, may be negative
R3_API r3BoxHull r3MakeScaledBoxHull( r3Vec3 halfWidths, r3Transform transform, r3Vec3 postScale );

/// This takes a box with a transform and post scale and converts it into a box with the post scale
/// resolved with new half-widths and transform. This accepts non-uniform and negative scale.
/// This is approximate if there is shear.
/// @param halfWidths [in/out] the box half widths
/// @param transform [in/out] the box transform with rotation and translation
/// @param postScale the post scale being applied to the box after the transform
/// @param minHalfWidth the minimum half width after scale is applied
R3_API void r3ScaleBox( r3Vec3* halfWidths, r3Transform* transform, r3Vec3 postScale, float minHalfWidth );

/**@}*/ // hull

/**
 * @addtogroup mesh
 * @{
 */

/// Get read only mesh BVH nodes.
R3_INLINE const r3MeshNode* r3GetMeshNodes( const r3MeshData* mesh )
{
	if ( mesh->nodeOffset == 0 )
	{
		return NULL;
	}

	return (const r3MeshNode*)( (intptr_t)mesh + mesh->nodeOffset );
}

/// Get read only mesh vertices.
R3_INLINE const r3Vec3* r3GetMeshVertices( const r3MeshData* mesh )
{
	if ( mesh->vertexOffset == 0 )
	{
		return NULL;
	}

	return (const r3Vec3*)( (intptr_t)mesh + mesh->vertexOffset );
}

/// Get read only mesh triangles.
R3_INLINE const r3MeshTriangle* r3GetMeshTriangles( const r3MeshData* mesh )
{
	if ( mesh->triangleOffset == 0 )
	{
		return NULL;
	}

	return (const r3MeshTriangle*)( (intptr_t)mesh + mesh->triangleOffset );
}

/// Get read only mesh materials. The count is equal to the triangle count.
R3_INLINE const uint8_t* r3GetMeshMaterialIndices( const r3MeshData* mesh )
{
	if ( mesh->materialOffset == 0 )
	{
		return NULL;
	}

	return (const uint8_t*)( (intptr_t)mesh + mesh->materialOffset );
}

/// Get read only mesh flags. The count is equal to the triangle count.
R3_INLINE const uint8_t* r3GetMeshFlags( const r3MeshData* mesh )
{
	if ( mesh->flagsOffset == 0 )
	{
		return NULL;
	}

	return (const uint8_t*)( (intptr_t)mesh + mesh->flagsOffset );
}

/// Create a grid mesh along the x and z axes.
/// @param xCount the number of rows in the x direction
/// @param zCount the number of rows in the z direction
/// @param cellWidth the width of each cell
/// @param materialCount the number of materials to generate
/// @param identifyEdges compute adjacency information
R3_API r3MeshData* r3CreateGridMesh( int xCount, int zCount, float cellWidth, int materialCount, bool identifyEdges );

/// Create a wave mesh along the x and z axes.
R3_API r3MeshData* r3CreateWaveMesh( int xCount, int zCount, float cellWidth, float amplitude, float rowFrequency,
									 float columnFrequency );

/// Create a torus mesh.
R3_API r3MeshData* r3CreateTorusMesh( int radialResolution, int tubularResolution, float radius, float thickness );

/// Create a box mesh.
R3_API r3MeshData* r3CreateBoxMesh( r3Vec3 center, r3Vec3 extent, bool identifyEdges );

/// Create a hollow box mesh.
R3_API r3MeshData* r3CreateHollowBoxMesh( r3Vec3 center, r3Vec3 extent );

/// Create a platform mesh. A truncated pyramid.
R3_API r3MeshData* r3CreatePlatformMesh( r3Vec3 center, float height, float topWidth, float bottomWidth );

/// Create a generic mesh.
R3_API r3MeshData* r3CreateMesh( const r3MeshDef* def, int* degenerateTriangleIndices, int degenerateCapacity );

/// Destroy a mesh.
R3_API void r3DestroyMesh( r3MeshData* mesh );

/// Get the height of the mesh BVH.
R3_API int r3GetHeight( const r3MeshData* mesh );

/**@}*/ // mesh

/**
 * @addtogroup height_field
 * @{
 */

/// Get read only compressed heights. One uint16_t per grid point.
R3_INLINE const uint16_t* r3GetHeightFieldCompressedHeights( const r3HeightFieldData* hf )
{
	if ( hf->heightsOffset == 0 )
	{
		return NULL;
	}

	return (const uint16_t*)( (intptr_t)hf + hf->heightsOffset );
}

/// Get read only material indices. One uint8_t per cell.
R3_INLINE const uint8_t* r3GetHeightFieldMaterialIndices( const r3HeightFieldData* hf )
{
	if ( hf->materialOffset == 0 )
	{
		return NULL;
	}

	return (const uint8_t*)( (intptr_t)hf + hf->materialOffset );
}

/// Get read only triangle flags. One uint8_t per triangle.
R3_INLINE const uint8_t* r3GetHeightFieldFlags( const r3HeightFieldData* hf )
{
	if ( hf->flagsOffset == 0 )
	{
		return NULL;
	}

	return (const uint8_t*)( (intptr_t)hf + hf->flagsOffset );
}

/// Create a generic height field.
R3_API r3HeightFieldData* r3CreateHeightField( const r3HeightFieldDef* data );

/// Create a grid as a height field.
R3_API r3HeightFieldData* r3CreateGrid( int rowCount, int columnCount, r3Vec3 scale, bool makeHoles );

/// Create a wave grid as a height field.
R3_API r3HeightFieldData* r3CreateWave( int rowCount, int columnCount, r3Vec3 scale, float rowFrequency, float columnFrequency,
										bool makeHoles );

/// Destroy a height field.
R3_API void r3DestroyHeightField( r3HeightFieldData* heightField );

/// Save input height data to a file
R3_API void r3DumpHeightData( const r3HeightFieldDef* data, const char* fileName );

/// Create a height field by loading a previously saved height data
R3_API r3HeightFieldData* r3LoadHeightField( const char* fileName );

/**@}*/ // height_field

/**
 * @addtogroup compound
 * @{
 */

/// Get a child shape of a compound.
R3_API r3ChildShape r3GetCompoundChild( const r3CompoundData* compound, int childIndex );

/// Query a compound shape for children that overlap an AABB.
R3_API void r3QueryCompound( const r3CompoundData* compound, r3AABB aabb, r3CompoundQueryFcn* fcn, void* context );

/// Access a child capsule by index.
R3_API r3CompoundCapsule r3GetCompoundCapsule( const r3CompoundData* compound, int index );

/// Access a child hull by index.
R3_API r3CompoundHull r3GetCompoundHull( const r3CompoundData* compound, int index );

/// Access a child mesh by index.
R3_API r3CompoundMesh r3GetCompoundMesh( const r3CompoundData* compound, int index );

/// Access a child sphere by index.
R3_API r3CompoundSphere r3GetCompoundSphere( const r3CompoundData* compound, int index );

/// Access the compound material array.
R3_API const r3SurfaceMaterial* r3GetCompoundMaterials( const r3CompoundData* compound );

/// Create a compound shape. All input data in the definition is cloned into the resulting compound.
R3_API r3CompoundData* r3CreateCompound( const r3CompoundDef* def );

/// Destroy a compound shape.
R3_API void r3DestroyCompound( r3CompoundData* compound );

/// Cast serialized bytes into a compound and validate. Returns null if invalid.
R3_API const r3CompoundData* r3ValidateCompound( const uint8_t* bytes, int byteCount );

/**@}*/ // compound

/**
 * @addtogroup geometry
 * @{
 */

/// Compute mass properties of a sphere
R3_API r3MassData r3ComputeSphereMass( const r3Sphere* shape, float density );

/// Compute mass properties of a capsule
R3_API r3MassData r3ComputeCapsuleMass( const r3Capsule* shape, float density );

/// Compute mass properties of a hull
R3_API r3MassData r3ComputeHullMass( const r3HullData* shape, float density );

/// Compute the bounding box of a transformed sphere
R3_API r3AABB r3ComputeSphereAABB( const r3Sphere* shape, r3Transform transform );

/// Compute the bounding box of a transformed capsule
R3_API r3AABB r3ComputeCapsuleAABB( const r3Capsule* shape, r3Transform transform );

/// Compute the bounding box of a transformed hull
R3_API r3AABB r3ComputeHullAABB( const r3HullData* shape, r3Transform transform );

/// Compute the bounding box of a transformed mesh. Scale may be non-uniform and have negative components.
R3_API r3AABB r3ComputeMeshAABB( const r3MeshData* shape, r3Transform transform, r3Vec3 scale );

/// Compute the bounding box of a transformed height-field
R3_API r3AABB r3ComputeHeightFieldAABB( const r3HeightFieldData* shape, r3Transform transform );

/// Compute the bounding box of a compound
R3_API r3AABB r3ComputeCompoundAABB( const r3CompoundData* shape, r3Transform transform );

/**@}*/ // geometry

/**
 * @addtogroup query
 * @{
 */

/// Use this to ensure your ray cast input is valid and avoid internal assertions.
R3_API bool r3IsValidRay( const r3RayCastInput* input );

/// Overlap shape versus capsule
R3_API bool r3OverlapCapsule( const r3Capsule* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Overlap shape versus compound
R3_API bool r3OverlapCompound( const r3CompoundData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Overlap shape versus height field
R3_API bool r3OverlapHeightField( const r3HeightFieldData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Overlap shape versus hull
R3_API bool r3OverlapHull( const r3HullData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Overlap shape versus mesh
R3_API bool r3OverlapMesh( const r3Mesh* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Overlap shape versus sphere
R3_API bool r3OverlapSphere( const r3Sphere* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy );

/// Ray cast versus sphere in local space. A zero length ray is a point query. Initial overlap
/// reports a hit at the ray origin with zero fraction and zero normal.
R3_API r3CastOutput r3RayCastSphere( const r3Sphere* shape, const r3RayCastInput* input );

/// Ray cast versus a hollow sphere shell in local space. Unlike the solid sphere a ray starting
/// inside is not an overlap: it passes through and hits the far wall.
R3_API r3CastOutput r3RayCastHollowSphere( const r3Sphere* shape, const r3RayCastInput* input );

/// Ray cast versus capsule in local space. A zero length ray is a point query. Initial overlap
/// reports a hit at the ray origin with zero fraction and zero normal.
R3_API r3CastOutput r3RayCastCapsule( const r3Capsule* shape, const r3RayCastInput* input );

/// Ray cast versus compound in local space. A zero length ray is a point query. Initial overlap
/// with a child reports a hit at the ray origin with zero fraction and zero normal.
R3_API r3CastOutput r3RayCastCompound( const r3CompoundData* shape, const r3RayCastInput* input );

/// Ray cast versus hull shape in local space. A zero length ray is a point query. Initial overlap
/// reports a hit at the ray origin with zero fraction and zero normal.
R3_API r3CastOutput r3RayCastHull( const r3HullData* shape, const r3RayCastInput* input );

/// Ray cast versus mesh in local space. A thin surface with no interior, so there is no overlap case.
R3_API r3CastOutput r3RayCastMesh( const r3Mesh* shape, const r3RayCastInput* input );

/// Ray cast versus height field in local space. A thin surface with no interior, so there is no overlap case.
R3_API r3CastOutput r3RayCastHeightField( const r3HeightFieldData* shape, const r3RayCastInput* input );

/// Shape cast versus a sphere. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastSphere( const r3Sphere* shape, const r3ShapeCastInput* input );

/// Shape cast versus a capsule. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastCapsule( const r3Capsule* shape, const r3ShapeCastInput* input );

/// Shape cast versus compound. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastCompound( const r3CompoundData* shape, const r3ShapeCastInput* input );

/// Shape cast versus a hull. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastHull( const r3HullData* shape, const r3ShapeCastInput* input );

/// Shape cast versus a mesh. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastMesh( const r3Mesh* shape, const r3ShapeCastInput* input );

/// Shape cast versus a height field. Initial overlap is treated as a miss.
R3_API r3CastOutput r3ShapeCastHeightField( const r3HeightFieldData* shape, const r3ShapeCastInput* input );

/// Query callback.
typedef bool r3MeshQueryFcn( r3Vec3 a, r3Vec3 b, r3Vec3 c, int triangleIndex, void* context );

/// Query a mesh for triangles overlapping a bounding box in local space. May have false positives. Useful for debug draw.
/// @param mesh the mesh to query, includes scale
/// @param bounds the bounding box in local space
/// @param fcn a user function to collect triangles
/// @param context the context sent to the user function.
R3_API void r3QueryMesh( const r3Mesh* mesh, const r3AABB bounds, r3MeshQueryFcn* fcn, void* context );

/// Query a height field for triangles overlapping a bounding box in local space. May have false positives. Useful for debug draw.
/// @param heightField the height field to query
/// @param bounds the bounding box in local space
/// @param fcn a user function to collect triangles
/// @param context the context sent to the user function.
R3_API void r3QueryHeightField( const r3HeightFieldData* heightField, r3AABB bounds, r3MeshQueryFcn* fcn, void* context );

/// Compute the closest points between two shapes represented as point clouds.
/// r3SimplexCache cache is input/output. On the first call set r3SimplexCache.count to zero.
/// The query runs in frame A, so the witness points and normal are returned in frame A.
/// The underlying GJK algorithm may be debugged by passing in debug simplexes and capacity. You may pass in NULL and 0 for these.
R3_API r3DistanceOutput r3ShapeDistance( const r3DistanceInput* input, r3SimplexCache* cache, r3Simplex* simplexes,
										 int simplexCapacity );

/// Perform a linear shape cast of shape B moving and shape A fixed. Determines the hit point, normal, and translation fraction.
/// The query runs in frame A, so the hit point and normal are returned in frame A. Initially touching shapes are a miss.
R3_API r3CastOutput r3ShapeCast( const r3ShapeCastPairInput* input );

/// Evaluate the transform sweep at a specific time.
R3_API r3Transform r3GetSweepTransform( const r3Sweep* sweep, float time );

/// Compute the upper bound on time before two shapes penetrate. Time is represented as
/// a fraction between [0,tMax]. This uses a swept separating axis and may miss some intermediate,
/// non-tunneling collisions. If you change the time interval, you should call this function
/// again.
R3_API r3TOIOutput r3TimeOfImpact( const r3TOIInput* input );

/**@}*/ // query

/**
 * @addtogroup collision
 * @{
 */

/// Collide two spheres.
R3_API void r3CollideSpheres( r3LocalManifold* manifold, int capacity, const r3Sphere* sphereA, const r3Sphere* sphereB,
							  r3Transform transformBtoA );

/// Collide a capsule and a sphere.
R3_API void r3CollideCapsuleAndSphere( r3LocalManifold* manifold, int capacity, const r3Capsule* capsuleA,
									   const r3Sphere* sphereB, r3Transform transformBtoA );

/// Collide a hull and a sphere.
R3_API void r3CollideHullAndSphere( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3Sphere* sphereB,
									r3Transform transformBtoA, r3SimplexCache* cache );

/// Collide two capsules.
R3_API void r3CollideCapsules( r3LocalManifold* manifold, int capacity, const r3Capsule* capsuleA, const r3Capsule* capsuleB,
							   r3Transform transformBtoA );

/// Collide a hull and a capsule.
R3_API void r3CollideHullAndCapsule( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3Capsule* capsuleB,
									 r3Transform transformBtoA, r3SimplexCache* cache );

/// Collide two hulls.
R3_API void r3CollideHulls( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
							r3Transform transformBtoA, r3SATCache* cache );

/// Collide a triangle and capsule. Normal points from triangle to capsule.
R3_API void r3CollideTriangleAndCapsule( r3LocalManifold* manifold, int capacity, const r3Vec3* triangleA,
										 const r3Capsule* capsuleB, r3SimplexCache* cache );

/// Collide a triangle and hull. Normal points from triangle to hull.
R3_API void r3CollideTriangleAndHull( r3LocalManifold* manifold, int capacity, r3Vec3 v1, r3Vec3 v2, r3Vec3 v3, int triangleFlags,
									  const r3HullData* hullB, r3SATCache* cache, bool enableSpeculative );

/// Collide a triangle and sphere. Normal points from triangle to sphere.
R3_API void r3CollideTriangleAndSphere( r3LocalManifold* manifold, int capacity, const r3Vec3* triangleA,
										const r3Sphere* sphereB );

/// This is used for computing 2D hulls in service of contact manifold simplification.
/// Placed here for testing. Internal.
typedef struct r3Point2D
{
	r3Vec2 p;		   // 2D point
	float separation;  // separation of the associated contact point
	int originalIndex; // original index of the associated contact point
} r3Point2D;

/// Compute a 2D hull. Used internally for contact manifold simplification. Here for testing.
R3_API int r3Hull2D( r3Point2D* pts, int count, r3Point2D* hull );

/// Simplify a 2D hull. Used internally for contact manifold simplification. Here for testing.
R3_API int r3SimplifyHull2D( r3Point2D* hull, int count, int target );

/**@}*/ // collision

/**
 * @addtogroup character
 * @{
 */

/// Solves the position of a mover that satisfies the given collision planes.
/// @param targetDelta the desired translation from the position used to generate the collision planes
/// @param planes the collision planes
/// @param count the number of collision planes
R3_API r3PlaneSolverResult r3SolvePlanes( r3Vec3 targetDelta, r3CollisionPlane* planes, int count );

/// Clips the velocity against the given collision planes. Planes with zero push or clipVelocity
/// set to false are skipped.
R3_API r3Vec3 r3ClipVector( r3Vec3 vector, const r3CollisionPlane* planes, int count );

/**@}*/ // character
