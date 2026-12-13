// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

// r3CollideMoverAndSphere / Capsule / Hull are internal
#include "shape.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"

static int ParallelPlanes( void )
{
	r3CollisionPlane planes[3] = { 0 };
	planes[0].plane.normal = (r3Vec3){ 0.0f, 0.0f, 1.0f };
	planes[0].plane.offset = 0.5f;
	planes[0].pushLimit = FLT_MAX;
	planes[1].plane.normal = (r3Vec3){ 0.0f, 0.0f, 1.0f };
	planes[1].plane.offset = 1.0f;
	planes[1].pushLimit = FLT_MAX;
	// planes[2].plane.normal = r3Normalize((r3Vec3){ 0.2f, 0.0f, 0.9f });
	// planes[2].plane.offset = 0.25f;
	// planes[2].pushLimit = FLT_MAX;

	r3Vec3 target = { 0.0f, 0.0f, 0.0f };
	r3PlaneSolverResult result = r3SolvePlanes( target, planes, 2 );

	ENSURE( result.iterationCount == 2 );
	ENSURE_SMALL( result.delta.z - 1.0f, 0.0055f );

	return 0;
}

static int GamePlanes( void )
{
	// This scenario takes many iterations because the target is deep into the plane.
	r3CollisionPlane planes[3] = { 0 };
	planes[0].plane.normal = (r3Vec3){ 0.0f, -0.23941046f, 0.970918416f };
	planes[0].plane.offset = 0.390724182f;
	planes[0].pushLimit = FLT_MAX;
	planes[1].plane.normal = (r3Vec3){ 0.0f, 0.0f, 1.0f };
	planes[1].plane.offset = 1.49998093f;
	planes[1].pushLimit = FLT_MAX;

	r3Vec3 target = { -2.5390625f, 0.0f, -73.6880798f };

	planes[0].plane.offset -= r3Dot( planes[0].plane.normal, target );
	planes[1].plane.offset -= r3Dot( planes[1].plane.normal, target );
	target = r3Vec3_zero;

	r3PlaneSolverResult result = r3SolvePlanes( target, planes, 2 );

	ENSURE( result.iterationCount == 20 );

	return 0;
}

// Mover-collide overlap handling
// r3CollideMoverAndSphere / Capsule / Hull must never emit a plane with a
// degenerate (zero) normal, even when the mover deeply penetrates the shape.
// On deep overlap the GJK path returns a {0,0,0} normal; these tests guard the
// fix that replaces it with an analytic (sphere/capsule) or dropped (hull) result.
static int MoverSphereSeparated( void )
{
	r3Sphere shape = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3Capsule mover = { { 4.0f, 3.0f, 0.0f }, { 6.0f, 3.0f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndSphere( &result, &shape, &mover );
	ENSURE( count == 0 );

	return 0;
}

static int MoverSphereTouching( void )
{
	r3Sphere shape = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// Mover core segment runs along X at y = 0.6, leaving it 0.1 inside the
	// 0.7 combined radius.
	r3Capsule mover = { { -1.0f, 0.6f, 0.0f }, { 1.0f, 0.6f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndSphere( &result, &shape, &mover );
	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( result.plane.normal ) );

	// Push-out points from the sphere straight up toward the mover.
	ENSURE( result.plane.normal.y > 0.99f );
	ENSURE_SMALL( result.plane.offset - 0.1f, 1e-5f );

	return 0;
}

static int MoverSphereDeepOverlap( void )
{
	r3Sphere shape = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// Mover axis runs straight through the sphere center: the bug case where
	// GJK reports a zero normal.
	r3Capsule mover = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndSphere( &result, &shape, &mover );
	ENSURE( count == 1 );

	// The normal must still be a valid unit vector.
	ENSURE( r3IsNormalized( result.plane.normal ) );

	// The fallback axis is perpendicular to the mover axis (X).
	ENSURE_SMALL( result.plane.normal.x, 1e-5f );

	// Deepest possible penetration: the full combined radius.
	ENSURE_SMALL( result.plane.offset - 0.7f, 1e-5f );

	return 0;
}

static int MoverCapsuleSeparated( void )
{
	r3Capsule shape = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.3f };
	r3Capsule mover = { { -1.0f, 5.0f, 0.0f }, { 1.0f, 5.0f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndCapsule( &result, &shape, &mover );
	ENSURE( count == 0 );

	return 0;
}

static int MoverCapsuleTouching( void )
{
	r3Capsule shape = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.3f };

	// Parallel mover 0.4 above, leaving it 0.1 inside the 0.5 combined radius.
	r3Capsule mover = { { -1.0f, 0.4f, 0.0f }, { 1.0f, 0.4f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndCapsule( &result, &shape, &mover );
	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( result.plane.normal ) );
	ENSURE( result.plane.normal.y > 0.99f );
	ENSURE_SMALL( result.plane.offset - 0.1f, 1e-5f );

	return 0;
}

static int MoverCapsuleDeepOverlap( void )
{
	// Shape capsule along X, mover capsule along Z; their core segments cross
	// exactly at the origin, so GJK reports a zero normal.
	r3Capsule shape = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.3f };
	r3Capsule mover = { { 0.0f, 0.0f, -1.0f }, { 0.0f, 0.0f, 1.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndCapsule( &result, &shape, &mover );
	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( result.plane.normal ) );

	// The separating axis of two crossing segments is perpendicular to both.
	ENSURE_SMALL( result.plane.normal.x, 1e-5f );
	ENSURE_SMALL( result.plane.normal.z, 1e-5f );
	ENSURE_SMALL( result.plane.offset - 0.5f, 1e-5f );

	return 0;
}

static int MoverCapsuleParallelOverlap( void )
{
	// Mover core segment coincides with the shape core segment: the cross-product
	// axis degenerates, so a perpendicular of the mover axis is used instead.
	r3Capsule shape = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.3f };
	r3Capsule mover = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndCapsule( &result, &shape, &mover );
	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( result.plane.normal ) );

	// The fallback axis is perpendicular to the mover axis (X).
	ENSURE_SMALL( result.plane.normal.x, 1e-5f );
	ENSURE_SMALL( result.plane.offset - 0.5f, 1e-5f );

	return 0;
}

static int MoverHullSeparated( void )
{
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3Capsule mover = { { -0.3f, 5.0f, 0.0f }, { 0.3f, 5.0f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndHull( &result, &box.base, &mover );
	ENSURE( count == 0 );

	return 0;
}

static int MoverHullTouching( void )
{
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	// Mover core segment above the +Y face; the 0.2 radius reaches 0.1 into it.
	r3Capsule mover = { { -0.3f, 0.6f, 0.0f }, { 0.3f, 0.6f, 0.0f }, 0.2f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndHull( &result, &box.base, &mover );
	ENSURE( count == 1 );
	ENSURE( r3IsNormalized( result.plane.normal ) );
	ENSURE( result.plane.normal.y > 0.99f );
	ENSURE_SMALL( result.plane.offset - 0.1f, 1e-4f );

	return 0;
}

static int MoverHullDeepOverlap( void )
{
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	// Mover core segment lies entirely inside the box, so GJK reports overlap.
	r3Capsule mover = { { -0.2f, 0.0f, 0.0f }, { 0.2f, 0.0f, 0.0f }, 0.1f };

	r3PlaneResult result = { 0 };
	int count = r3CollideMoverAndHull( &result, &box.base, &mover );

	// The overlap guard drops the plane rather than emit a zero normal.
	// todo replace with SAT once r3CollideMoverAndHull resolves overlaps.
	ENSURE( count == 0 );

	return 0;
}

// Mover queries report which material a contact plane came from
// r3PlaneResult::materialIndex follows different paths per shape type. Meshes
// report the per triangle material index. Compounds remap the child result
// through the child material table. Convex shapes report index 0.
static r3SurfaceMaterial MakeMaterial( float friction, uint64_t userId )
{
	r3SurfaceMaterial m = r3DefaultSurfaceMaterial();
	m.friction = friction;
	m.userMaterialId = userId;
	return m;
}

// Two separated upward facing triangles on the y = 0 plane, one per material. The bake may
// reorder triangles but always keeps a triangle paired with its material index.
static r3MeshData* MakeTwoMaterialMesh( void )
{
	r3Vec3 vertices[6] = {
		{ -3.0f, 0.0f, -1.0f }, { -2.0f, 0.0f, 1.0f }, { -1.0f, 0.0f, -1.0f },
		{ 1.0f, 0.0f, -1.0f },	{ 2.0f, 0.0f, 1.0f },	{ 3.0f, 0.0f, -1.0f },
	};
	int32_t indices[6] = { 0, 1, 2, 3, 4, 5 };
	uint8_t materialIndices[2] = { 0, 1 };

	r3MeshDef def = { 0 };
	def.vertices = vertices;
	def.stride = sizeof( r3Vec3 );
	def.indices = indices;
	def.materialIndices = materialIndices;
	def.vertexCount = 6;
	def.triangleCount = 2;

	return r3CreateMesh( &def, NULL, 0 );
}

// Flat 3x3 vertex field at y = 0, one cell material per entry. Caller destroys.
static r3HeightFieldData* MakeFlatField( uint8_t* materials, bool clockwise )
{
	float heights[9] = { 0 };

	r3HeightFieldDef def = { 0 };
	def.heights = heights;
	def.materialIndices = materials;
	def.scale = (r3Vec3){ 1.0f, 1.0f, 1.0f };
	def.countX = 3;
	def.countZ = 3;
	def.globalMinimumHeight = -1.0f;
	def.globalMaximumHeight = 1.0f;
	def.clockwiseWinding = clockwise;

	return r3CreateHeightField( &def );
}

typedef struct PlaneCapture
{
	r3PlaneResult planes[16];
	int count;
} PlaneCapture;

static bool CapturePlaneFcn( r3ShapeId shapeId, const r3PlaneResult* planes, int planeCount, void* context )
{
	(void)shapeId;
	PlaneCapture* capture = context;
	for ( int i = 0; i < planeCount && capture->count < 16; ++i )
	{
		capture->planes[capture->count++] = planes[i];
	}
	return true;
}

static int MoverWorldMeshMaterials( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MeshData* mesh = MakeTwoMaterialMesh();
	ENSURE( mesh != NULL );
	ENSURE( mesh->materialCount == 2 );

	r3SurfaceMaterial materials[2] = { MakeMaterial( 0.2f, 1 ), MakeMaterial( 0.8f, 2 ) };
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.materials = materials;
	shapeDef.materialCount = 2;
	r3CreateMeshShape( bodyId, &shapeDef, mesh, (r3Vec3){ 1.0f, 1.0f, 1.0f } );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	const uint8_t* bakedMaterialIndices = r3GetMeshMaterialIndices( mesh );

	// Mover hanging just above the first triangle so its radius reaches 0.05 into the surface
	r3Capsule mover = { { -2.0f, 0.15f, 0.0f }, { -2.0f, 0.35f, 0.0f }, 0.2f };

	PlaneCapture capture = { 0 };
	r3World_CollideMover( worldId, r3Pos_zero, &mover, r3DefaultQueryFilter(), CapturePlaneFcn, &capture );

	ENSURE( capture.count == 1 );
	ENSURE( capture.planes[0].plane.normal.y > 0.99f );
	ENSURE_SMALL( capture.planes[0].plane.offset - 0.05f, 1e-4f );
	ENSURE_SMALL( capture.planes[0].point.y, 1e-4f );
	ENSURE( capture.planes[0].materialIndex == 0 );
	ENSURE( capture.planes[0].triangleIndex >= 0 );
	ENSURE( capture.planes[0].triangleIndex < mesh->triangleCount );
	ENSURE( bakedMaterialIndices[capture.planes[0].triangleIndex] == 0 );

	// Same mover over the second triangle
	r3Capsule mover2 = { { 2.0f, 0.15f, 0.0f }, { 2.0f, 0.35f, 0.0f }, 0.2f };

	PlaneCapture capture2 = { 0 };
	r3World_CollideMover( worldId, r3Pos_zero, &mover2, r3DefaultQueryFilter(), CapturePlaneFcn, &capture2 );

	ENSURE( capture2.count == 1 );
	ENSURE( capture2.planes[0].plane.normal.y > 0.99f );
	ENSURE( capture2.planes[0].materialIndex == 1 );
	ENSURE( bakedMaterialIndices[capture2.planes[0].triangleIndex] == 1 );

	r3DestroyWorld( worldId );
	r3DestroyMesh( mesh );
	return 0;
}

static int MoverWorldCompoundMeshMaterials( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MeshData* mesh = MakeTwoMaterialMesh();

	// The hull material and the two mesh materials are distinct, so the compound material
	// table gets one slot per material. Children bake in hull then mesh order.
	r3SurfaceMaterial meshMaterials[2] = { MakeMaterial( 0.3f, 101 ), MakeMaterial( 0.6f, 202 ) };
	r3SurfaceMaterial hullMaterial = MakeMaterial( 0.9f, 303 );

	r3CompoundMeshDef meshChild = {
		.meshData = mesh,
		.transform = r3Transform_identity,
		.scale = { 1.0f, 1.0f, 1.0f },
		.materials = meshMaterials,
		.materialCount = 2,
	};

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CompoundHullDef hullChild = {
		.hull = &box.base,
		.transform = { .p = { -8.0f, 0.0f, 0.0f }, .q = r3Quat_identity },
		.material = hullMaterial,
	};

	r3CompoundDef compoundDef = {
		.hulls = &hullChild,
		.hullCount = 1,
		.meshes = &meshChild,
		.meshCount = 1,
	};
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	ENSURE( compound->materialCount == 3 );

	const r3SurfaceMaterial* bakedMaterials = r3GetCompoundMaterials( compound );
	ENSURE( bakedMaterials[0].userMaterialId == 303 );
	ENSURE( bakedMaterials[1].userMaterialId == 101 );
	ENSURE( bakedMaterials[2].userMaterialId == 202 );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	// Mover on top of the hull child face at y = 0.5
	r3Capsule hullMover = { { -8.0f, 0.65f, 0.0f }, { -8.0f, 0.85f, 0.0f }, 0.2f };

	PlaneCapture hullCapture = { 0 };
	r3World_CollideMover( worldId, r3Pos_zero, &hullMover, r3DefaultQueryFilter(), CapturePlaneFcn, &hullCapture );

	ENSURE( hullCapture.count == 1 );
	ENSURE( hullCapture.planes[0].plane.normal.y > 0.99f );
	ENSURE( hullCapture.planes[0].childIndex == 0 );
	ENSURE( hullCapture.planes[0].materialIndex == 0 );
	ENSURE( bakedMaterials[hullCapture.planes[0].materialIndex].userMaterialId == 303 );

	// Mover over the second mesh triangle. The mesh reports triangle material 1, which the
	// compound remaps through the child material table to the shared slot of meshMaterials[1].
	r3Capsule meshMover = { { 2.0f, 0.15f, 0.0f }, { 2.0f, 0.35f, 0.0f }, 0.2f };

	PlaneCapture meshCapture = { 0 };
	r3World_CollideMover( worldId, r3Pos_zero, &meshMover, r3DefaultQueryFilter(), CapturePlaneFcn, &meshCapture );

	ENSURE( meshCapture.count == 1 );
	ENSURE( meshCapture.planes[0].plane.normal.y > 0.99f );
	ENSURE( meshCapture.planes[0].childIndex == 1 );
	ENSURE( meshCapture.planes[0].materialIndex == 2 );
	ENSURE( bakedMaterials[meshCapture.planes[0].materialIndex].userMaterialId == 202 );

	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );
	r3DestroyMesh( mesh );
	return 0;
}

static int MoverBodyMaterialIndices( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	// One shape of each convex type, spaced out along X
	r3ShapeDef shapeDef = r3DefaultShapeDef();

	r3Sphere sphere = { { 0.0f, 0.5f, 0.0f }, 0.5f };
	r3CreateSphereShape( bodyId, &shapeDef, &sphere );

	r3BoxHull box = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f,
											  (r3Transform){ .p = { 5.0f, 0.0f, 0.0f }, .q = r3Quat_identity } );
	r3CreateHullShape( bodyId, &shapeDef, &box.base );

	r3Capsule capsule = { { 9.0f, 0.0f, 0.0f }, { 11.0f, 0.0f, 0.0f }, 0.3f };
	r3CreateCapsuleShape( bodyId, &shapeDef, &capsule );

	r3WorldTransform bodyTransform = { .p = r3Pos_zero, .q = r3Quat_identity };

	// Convex shapes report the base material as index 0
	r3Capsule movers[3] = {
		{ { 0.0f, 1.15f, 0.0f }, { 0.0f, 1.35f, 0.0f }, 0.2f },
		{ { 5.0f, 0.65f, 0.0f }, { 5.0f, 0.85f, 0.0f }, 0.2f },
		{ { 10.0f, 0.45f, 0.0f }, { 10.0f, 0.65f, 0.0f }, 0.2f },
	};

	for ( int i = 0; i < 3; ++i )
	{
		r3BodyPlaneResult planes[4];
		int count = r3Body_CollideMover( bodyId, planes, 4, r3Pos_zero, &movers[i], r3DefaultQueryFilter(), bodyTransform );

		ENSURE( count == 1 );
		ENSURE( r3Shape_IsValid( planes[0].shapeId ) );
		ENSURE( planes[0].result.plane.normal.y > 0.99f );
		ENSURE( planes[0].result.materialIndex == 0 );
		ENSURE( planes[0].result.childIndex == 0 );
	}

	r3DestroyWorld( worldId );
	return 0;
}

static int MoverBodySkipsMeshAndCompound( void )
{
	// The body level mover query handles convex shapes only. Mesh and compound shapes are
	// skipped, so their material indices are only available through r3World_CollideMover.
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();

	r3MeshData* mesh = MakeTwoMaterialMesh();
	ENSURE( mesh != NULL );
	r3CreateMeshShape( bodyId, &shapeDef, mesh, (r3Vec3){ 1.0f, 1.0f, 1.0f } );

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CompoundHullDef hullChild = {
		.hull = &box.base,
		.transform = { .p = { 10.0f, 0.0f, 0.0f }, .q = r3Quat_identity },
	};
	r3CompoundDef compoundDef = {
		.hulls = &hullChild,
		.hullCount = 1,
	};
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );
	r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );

	r3WorldTransform bodyTransform = { .p = r3Pos_zero, .q = r3Quat_identity };

	// Mover over the mesh triangle and mover over the compound hull child both find nothing
	r3Capsule meshMover = { { -2.0f, 0.15f, 0.0f }, { -2.0f, 0.35f, 0.0f }, 0.2f };
	r3Capsule compoundMover = { { 10.0f, 0.65f, 0.0f }, { 10.0f, 0.85f, 0.0f }, 0.2f };

	r3Capsule movers[2] = { meshMover, compoundMover };
	for ( int i = 0; i < 2; ++i )
	{
		r3BodyPlaneResult planes[4];
		int count = r3Body_CollideMover( bodyId, planes, 4, r3Pos_zero, &movers[i], r3DefaultQueryFilter(), bodyTransform );
		ENSURE( count == 0 );
	}

	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );
	r3DestroyMesh( mesh );
	return 0;
}

// One sided mover collision.
// Mover queries keep only triangles facing the mover. The front side follows the
// baked winding: up for a default mesh or height field, down when the height
// field carries clockwiseWinding. A mirror in the mesh scale must not flip it.
static int MoverMeshBackside( void )
{
	r3MeshData* mesh = MakeTwoMaterialMesh();
	r3Mesh shape = { .data = mesh, .scale = { 1.0f, 1.0f, 1.0f } };

	r3PlaneResult planes[4];

	// On the front of the left triangle, so a plane comes back
	r3Capsule above = { { -2.0f, 0.15f, 0.0f }, { -2.0f, 0.35f, 0.0f }, 0.2f };
	int count = r3CollideMoverAndMesh( planes, 4, &shape, &above );
	ENSURE( count == 1 );
	ENSURE( planes[0].plane.normal.y > 0.99f );
	ENSURE( planes[0].childIndex == 0 );
	ENSURE( planes[0].triangleIndex >= 0 && planes[0].triangleIndex < mesh->triangleCount );

	// The same spot seen from behind the face is culled
	r3Capsule below = { { -2.0f, -0.35f, 0.0f }, { -2.0f, -0.15f, 0.0f }, 0.2f };
	count = r3CollideMoverAndMesh( planes, 4, &shape, &below );
	ENSURE( count == 0 );

	r3DestroyMesh( mesh );
	return 0;
}

static int MoverMeshMirroredScale( void )
{
	r3MeshData* mesh = MakeTwoMaterialMesh();

	// Reflecting the scale flips the triangle winding, the collision swaps it back,
	// so the front stays up. Local x = -2 maps onto the source right triangle, material 1.
	r3Mesh shape = { .data = mesh, .scale = { -1.0f, 1.0f, 1.0f } };

	r3PlaneResult planes[4];

	r3Capsule above = { { -2.0f, 0.15f, 0.0f }, { -2.0f, 0.35f, 0.0f }, 0.2f };
	int count = r3CollideMoverAndMesh( planes, 4, &shape, &above );
	ENSURE( count == 1 );
	ENSURE( planes[0].plane.normal.y > 0.99f );
	ENSURE( planes[0].materialIndex == 1 );
	ENSURE( r3GetMeshMaterialIndices( mesh )[planes[0].triangleIndex] == 1 );

	r3Capsule below = { { -2.0f, -0.35f, 0.0f }, { -2.0f, -0.15f, 0.0f }, 0.2f };
	count = r3CollideMoverAndMesh( planes, 4, &shape, &below );
	ENSURE( count == 0 );

	r3DestroyMesh( mesh );
	return 0;
}

static int MoverHeightFieldBackside( void )
{
	uint8_t materials[4] = { 0, 0, 0, 0 };
	r3HeightFieldData* hf = MakeFlatField( materials, false );

	r3PlaneResult planes[4];

	// Standing on the front (upper) face of the default winding
	r3Capsule above = { { 0.3f, 0.15f, 0.25f }, { 0.3f, 0.35f, 0.25f }, 0.2f };
	int count = r3CollideMoverAndHeightField( planes, 4, hf, &above );
	ENSURE( count == 1 );
	ENSURE( planes[0].plane.normal.y > 0.99f );
	ENSURE_SMALL( planes[0].plane.offset - 0.05f, 1e-4f );

	// Under the surface is the back side and gets culled
	r3Capsule below = { { 0.3f, -0.35f, 0.25f }, { 0.3f, -0.15f, 0.25f }, 0.2f };
	count = r3CollideMoverAndHeightField( planes, 4, hf, &below );
	ENSURE( count == 0 );

	r3DestroyHeightField( hf );
	return 0;
}

static int MoverHeightFieldReport( void )
{
	uint8_t materials[4] = { 1, 2, 0, 0 };
	r3HeightFieldData* hf = MakeFlatField( materials, false );

	r3PlaneResult planes[4];

	// (0.3, 0.25) sits on the x + z <= 1 side of cell (0,0), which holds triangle 0
	r3Capsule first = { { 0.3f, 0.15f, 0.25f }, { 0.3f, 0.35f, 0.25f }, 0.2f };
	int count = r3CollideMoverAndHeightField( planes, 4, hf, &first );
	ENSURE( count == 1 );
	ENSURE( planes[0].triangleIndex == 0 );
	ENSURE( planes[0].childIndex == 0 );
	ENSURE( planes[0].materialIndex == 1 );

	// (1.3, 0.3) sits on the x + z <= 2 side of cell (0,1), which holds triangle 2
	r3Capsule second = { { 1.3f, 0.15f, 0.3f }, { 1.3f, 0.35f, 0.3f }, 0.2f };
	count = r3CollideMoverAndHeightField( planes, 4, hf, &second );
	ENSURE( count == 1 );
	ENSURE( planes[0].triangleIndex == 2 );
	ENSURE( planes[0].materialIndex == 2 );

	r3DestroyHeightField( hf );
	return 0;
}

// A clockwise height field faces down, see HeightFieldWinding. Backside culling
// must respect the flag: below the surface is the front side, above is the back.
static int MoverHeightFieldClockwise( void )
{
	uint8_t materials[4] = { 0, 0, 0, 0 };
	r3HeightFieldData* hf = MakeFlatField( materials, true );

	r3PlaneResult planes[4];

	r3Capsule below = { { 0.3f, -0.35f, 0.25f }, { 0.3f, -0.15f, 0.25f }, 0.2f };
	int count = r3CollideMoverAndHeightField( planes, 4, hf, &below );
	ENSURE( count == 1 );
	ENSURE( planes[0].plane.normal.y < -0.99f );
	ENSURE_SMALL( planes[0].plane.offset - 0.05f, 1e-4f );
	ENSURE( planes[0].triangleIndex == 0 || planes[0].triangleIndex == 1 );

	r3Capsule above = { { 0.3f, 0.15f, 0.25f }, { 0.3f, 0.35f, 0.25f }, 0.2f };
	count = r3CollideMoverAndHeightField( planes, 4, hf, &above );
	ENSURE( count == 0 );

	r3DestroyHeightField( hf );
	return 0;
}

// A mesh can be baked with more materials than the shape carries. The reported index must stay
// inside the shape's material array.
static int MoverWorldMeshMaterialClamp( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_staticBody;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MeshData* mesh = MakeTwoMaterialMesh();
	ENSURE( mesh->materialCount == 2 );

	// Base material only
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3ShapeId shapeId = r3CreateMeshShape( bodyId, &shapeDef, mesh, (r3Vec3){ 1.0f, 1.0f, 1.0f } );
	int shapeMaterialCount = r3Shape_GetMeshMaterialCount( shapeId );
	ENSURE( shapeMaterialCount == 1 );

	r3World_Step( worldId, 1.0f / 60.0f, 1 );

	// Over the triangle baked with material 1
	r3Capsule mover = { { 2.0f, 0.15f, 0.0f }, { 2.0f, 0.35f, 0.0f }, 0.2f };
	PlaneCapture capture = { 0 };
	r3World_CollideMover( worldId, r3Pos_zero, &mover, r3DefaultQueryFilter(), CapturePlaneFcn, &capture );

	ENSURE( capture.count == 1 );
	ENSURE( capture.planes[0].materialIndex == shapeMaterialCount - 1 );

	r3DestroyWorld( worldId );
	r3DestroyMesh( mesh );
	return 0;
}

int MoverTest( void )
{
	RUN_SUBTEST( GamePlanes );
	RUN_SUBTEST( ParallelPlanes );

	RUN_SUBTEST( MoverSphereSeparated );
	RUN_SUBTEST( MoverSphereTouching );
	RUN_SUBTEST( MoverSphereDeepOverlap );

	RUN_SUBTEST( MoverCapsuleSeparated );
	RUN_SUBTEST( MoverCapsuleTouching );
	RUN_SUBTEST( MoverCapsuleDeepOverlap );
	RUN_SUBTEST( MoverCapsuleParallelOverlap );

	RUN_SUBTEST( MoverHullSeparated );
	RUN_SUBTEST( MoverHullTouching );
	RUN_SUBTEST( MoverHullDeepOverlap );

	RUN_SUBTEST( MoverWorldMeshMaterials );
	RUN_SUBTEST( MoverWorldCompoundMeshMaterials );
	RUN_SUBTEST( MoverBodyMaterialIndices );
	RUN_SUBTEST( MoverBodySkipsMeshAndCompound );
	RUN_SUBTEST( MoverMeshBackside );
	RUN_SUBTEST( MoverMeshMirroredScale );
	RUN_SUBTEST( MoverHeightFieldBackside );
	RUN_SUBTEST( MoverHeightFieldReport );
	RUN_SUBTEST( MoverHeightFieldClockwise );
	RUN_SUBTEST( MoverWorldMeshMaterialClamp );

	return 0;
}
