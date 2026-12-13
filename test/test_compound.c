// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

// r3CollideMoverAndCompound, r3GetCompoundChild, r3QueryCompound are internal
#include "compound.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

#include <float.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static r3SurfaceMaterial MakeMaterial( float friction, uint64_t userId )
{
	r3SurfaceMaterial m = r3DefaultSurfaceMaterial();
	m.friction = friction;
	m.userMaterialId = userId;
	return m;
}

static int CompoundCreateMixed( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();

	r3CompoundCapsuleDef capsules[1] = {
		{ .capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.25f }, .material = mat },
	};

	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CompoundHullDef hulls[1] = {
		{ .hull = &box.base, .transform = r3Transform_identity, .material = mat },
	};

	r3MeshData* meshData = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );
	r3CompoundMeshDef meshes[1] = {
		{
			.meshData = meshData,
			.transform = r3Transform_identity,
			.scale = { 1.0f, 1.0f, 1.0f },
			.materials = &mat,
			.materialCount = 1,
		},
	};

	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { 5.0f, 0.0f, 0.0f }, 0.5f }, .material = mat },
		{ .sphere = { { -5.0f, 0.0f, 0.0f }, 0.5f }, .material = mat },
	};

	r3CompoundDef def = {
		.capsules = capsules,
		.capsuleCount = 1,
		.hulls = hulls,
		.hullCount = 1,
		.meshes = meshes,
		.meshCount = 1,
		.spheres = spheres,
		.sphereCount = 2,
	};

	r3CompoundData* compound = r3CreateCompound( &def );
	ENSURE( compound != NULL );
	ENSURE( compound->version == R3_COMPOUND_VERSION );
	ENSURE( compound->byteCount > (int)sizeof( r3CompoundData ) );

	ENSURE( compound->capsuleCount == 1 );
	ENSURE( compound->hullCount == 1 );
	ENSURE( compound->meshCount == 1 );
	ENSURE( compound->sphereCount == 2 );

	ENSURE( compound->materialCount == 1 );
	ENSURE( compound->sharedHullCount == 1 );
	ENSURE( compound->sharedMeshCount == 1 );

	ENSURE( compound->nodeCount >= 2 );
	ENSURE( compound->nodeOffset > 0 );
	ENSURE( compound->bounds.lowerBound.x < compound->bounds.upperBound.x );

	r3DestroyCompound( compound );
	r3DestroyMesh( meshData );
	return 0;
}

static int CompoundCreateSingleType( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();

	// Capsule only
	{
		r3CompoundCapsuleDef cap = { .capsule = { { 0, 0, 0 }, { 1, 0, 0 }, 0.5f }, .material = mat };
		r3CompoundDef def = { .capsules = &cap, .capsuleCount = 1 };
		r3CompoundData* c = r3CreateCompound( &def );
		ENSURE( c != NULL && c->capsuleCount == 1 && c->hullCount == 0 && c->meshCount == 0 && c->sphereCount == 0 );
		r3DestroyCompound( c );
	}

	// Hull only
	{
		r3BoxHull box = r3MakeBoxHull( 1, 1, 1 );
		r3CompoundHullDef h = { .hull = &box.base, .transform = r3Transform_identity, .material = mat };
		r3CompoundDef def = { .hulls = &h, .hullCount = 1 };
		r3CompoundData* c = r3CreateCompound( &def );
		ENSURE( c != NULL && c->hullCount == 1 && c->sharedHullCount == 1 && c->capsuleCount == 0 );
		r3DestroyCompound( c );
	}

	// Mesh only
	{
		r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );
		r3CompoundMeshDef m = {
			.meshData = md,
			.transform = r3Transform_identity,
			.scale = { 1, 1, 1 },
			.materials = &mat,
			.materialCount = 1,
		};
		r3CompoundDef def = { .meshes = &m, .meshCount = 1 };
		r3CompoundData* c = r3CreateCompound( &def );
		ENSURE( c != NULL && c->meshCount == 1 && c->sharedMeshCount == 1 );
		r3DestroyCompound( c );
		r3DestroyMesh( md );
	}

	// Sphere only
	{
		r3CompoundSphereDef s = { .sphere = { { 0, 0, 0 }, 1.0f }, .material = mat };
		r3CompoundDef def = { .spheres = &s, .sphereCount = 1 };
		r3CompoundData* c = r3CreateCompound( &def );
		ENSURE( c != NULL && c->sphereCount == 1 );
		r3DestroyCompound( c );
	}

	return 0;
}

static int CompoundMaterialDedup( void )
{
	r3SurfaceMaterial mat = MakeMaterial( 0.4f, 7 );

	r3CompoundCapsuleDef caps[3];
	for ( int i = 0; i < 3; ++i )
	{
		caps[i].capsule = (r3Capsule){ { (float)i, 0, 0 }, { (float)i + 1, 0, 0 }, 0.25f };
		caps[i].material = mat;
	}

	r3CompoundDef def = { .capsules = caps, .capsuleCount = 3 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->materialCount == 1 );
	for ( int i = 0; i < 3; ++i )
	{
		r3CompoundCapsule cc = r3GetCompoundCapsule( c, i );
		ENSURE( cc.materialIndex == 0 );
	}
	r3DestroyCompound( c );
	return 0;
}

static int CompoundMaterialDistinct( void )
{
	r3CompoundCapsuleDef caps[3];
	for ( int i = 0; i < 3; ++i )
	{
		caps[i].capsule = (r3Capsule){ { (float)i, 0, 0 }, { (float)i + 1, 0, 0 }, 0.25f };
		caps[i].material = MakeMaterial( 0.1f * (float)( i + 1 ), (uint64_t)( i + 1 ) );
	}

	r3CompoundDef def = { .capsules = caps, .capsuleCount = 3 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->materialCount == 3 );

	const r3SurfaceMaterial* mats = r3GetCompoundMaterials( c );
	ENSURE( mats != NULL );

	for ( int i = 0; i < 3; ++i )
	{
		r3CompoundCapsule cc = r3GetCompoundCapsule( c, i );
		ENSURE( cc.materialIndex < 3 );
		ENSURE( mats[cc.materialIndex].userMaterialId == (uint64_t)( i + 1 ) );
	}

	r3DestroyCompound( c );
	return 0;
}

static int CompoundMaterialCrossShape( void )
{
	// One material shared across capsule, hull, and sphere -> 1 material slot.
	r3SurfaceMaterial mat = MakeMaterial( 0.5f, 99 );

	r3CompoundCapsuleDef cap = { .capsule = { { 0, 0, 0 }, { 1, 0, 0 }, 0.25f }, .material = mat };
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CompoundHullDef hull = { .hull = &box.base, .transform = r3Transform_identity, .material = mat };
	r3CompoundSphereDef sph = { .sphere = { { 5, 0, 0 }, 0.5f }, .material = mat };

	r3CompoundDef def = {
		.capsules = &cap,
		.capsuleCount = 1,
		.hulls = &hull,
		.hullCount = 1,
		.spheres = &sph,
		.sphereCount = 1,
	};
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->materialCount == 1 );

	ENSURE( r3GetCompoundCapsule( c, 0 ).materialIndex == 0 );
	ENSURE( r3GetCompoundHull( c, 0 ).materialIndex == 0 );
	ENSURE( r3GetCompoundSphere( c, 0 ).materialIndex == 0 );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundMaterialMeshShared( void )
{
	// Mesh material entries are routed through the same material map as convex
	// materials, so an identical material is deduped across mesh and convex.
	// (The comment in compound.c about meshes "not being shared" refers to the
	// per-instance materialIndices arrays, not the r3SurfaceMaterial table.)
	r3SurfaceMaterial mat = MakeMaterial( 0.3f, 11 );

	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );
	ENSURE( md->materialCount == 1 );

	r3CompoundSphereDef sph = { .sphere = { { 5, 0, 0 }, 0.5f }, .material = mat };
	r3CompoundMeshDef mesh = {
		.meshData = md,
		.transform = r3Transform_identity,
		.scale = { 1, 1, 1 },
		.materials = &mat,
		.materialCount = 1,
	};

	r3CompoundDef def = {
		.meshes = &mesh,
		.meshCount = 1,
		.spheres = &sph,
		.sphereCount = 1,
	};
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->materialCount == 1 );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

// ---------------------------------------------------------------------------
// Hull / mesh blob sharing
// ---------------------------------------------------------------------------

static int CompoundHullSharingPointer( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 1, 1, 1 );

	r3CompoundHullDef hulls[3];
	for ( int i = 0; i < 3; ++i )
	{
		hulls[i].hull = &box.base;
		hulls[i].transform = r3Transform_identity;
		hulls[i].transform.p.x = (float)( 4 * i );
		hulls[i].material = mat;
	}

	r3CompoundDef def = { .hulls = hulls, .hullCount = 3 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->hullCount == 3 );
	ENSURE( c->sharedHullCount == 1 );
	r3DestroyCompound( c );
	return 0;
}

static int CompoundHullSharingContent( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();

	// Two box hulls built independently with identical args are byte-identical
	// (r3MakeBoxHull is deterministic and the hash is computed over the bytes).
	r3BoxHull boxA = r3MakeBoxHull( 1, 1, 1 );
	r3BoxHull boxB = r3MakeBoxHull( 1, 1, 1 );
	ENSURE( &boxA != &boxB );

	r3CompoundHullDef hulls[2] = {
		{ .hull = &boxA.base, .transform = r3Transform_identity, .material = mat },
		{ .hull = &boxB.base, .transform = r3Transform_identity, .material = mat },
	};
	hulls[1].transform.p.x = 5.0f;

	r3CompoundDef def = { .hulls = hulls, .hullCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->sharedHullCount == 1 );
	r3DestroyCompound( c );
	return 0;
}

static int CompoundHullDistinct( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull boxA = r3MakeBoxHull( 1, 1, 1 );
	r3BoxHull boxB = r3MakeBoxHull( 2, 1, 1 );

	r3CompoundHullDef hulls[2] = {
		{ .hull = &boxA.base, .transform = r3Transform_identity, .material = mat },
		{ .hull = &boxB.base, .transform = r3Transform_identity, .material = mat },
	};
	hulls[1].transform.p.x = 5.0f;

	r3CompoundDef def = { .hulls = hulls, .hullCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->sharedHullCount == 2 );
	r3DestroyCompound( c );
	return 0;
}

static int CompoundMeshSharingPointer( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );

	r3CompoundMeshDef meshes[3];
	for ( int i = 0; i < 3; ++i )
	{
		meshes[i].meshData = md;
		meshes[i].transform = r3Transform_identity;
		meshes[i].transform.p.x = (float)( 4 * i );
		meshes[i].scale = (r3Vec3){ 1, 1, 1 };
		meshes[i].materials = &mat;
		meshes[i].materialCount = 1;
	}

	r3CompoundDef def = { .meshes = meshes, .meshCount = 3 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->meshCount == 3 );
	ENSURE( c->sharedMeshCount == 1 );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundMeshSharingContent( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3MeshData* mdA = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );
	r3MeshData* mdB = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );
	ENSURE( mdA != mdB );

	r3CompoundMeshDef meshes[2] = {
		{ .meshData = mdA, .transform = r3Transform_identity, .scale = { 1, 1, 1 }, .materials = &mat, .materialCount = 1 },
		{ .meshData = mdB, .transform = r3Transform_identity, .scale = { 1, 1, 1 }, .materials = &mat, .materialCount = 1 },
	};
	meshes[1].transform.p.x = 5.0f;

	r3CompoundDef def = { .meshes = meshes, .meshCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->sharedMeshCount == 1 );

	r3DestroyCompound( c );
	r3DestroyMesh( mdA );
	r3DestroyMesh( mdB );
	return 0;
}

static int CompoundMeshDistinct( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3MeshData* mdA = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 1, 1, 1 }, false );
	r3MeshData* mdB = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 2, 1, 1 }, false );

	r3CompoundMeshDef meshes[2] = {
		{ .meshData = mdA, .transform = r3Transform_identity, .scale = { 1, 1, 1 }, .materials = &mat, .materialCount = 1 },
		{ .meshData = mdB, .transform = r3Transform_identity, .scale = { 1, 1, 1 }, .materials = &mat, .materialCount = 1 },
	};
	meshes[1].transform.p.x = 5.0f;

	r3CompoundDef def = { .meshes = meshes, .meshCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c->sharedMeshCount == 2 );

	r3DestroyCompound( c );
	r3DestroyMesh( mdA );
	r3DestroyMesh( mdB );
	return 0;
}

static int CompoundChildDispatch( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );

	r3CompoundCapsuleDef caps[2] = {
		{ .capsule = { { 0, 0, 0 }, { 1, 0, 0 }, 0.2f }, .material = mat },
		{ .capsule = { { 0, 2, 0 }, { 1, 2, 0 }, 0.2f }, .material = mat },
	};
	r3CompoundHullDef hulls[1] = { { .hull = &box.base, .transform = r3Transform_identity, .material = mat } };
	hulls[0].transform.p = (r3Vec3){ 5, 0, 0 };
	r3CompoundMeshDef meshes[1] = { {
		.meshData = md,
		.transform = r3Transform_identity,
		.scale = { 1, 1, 1 },
		.materials = &mat,
		.materialCount = 1,
	} };
	meshes[0].transform.p = (r3Vec3){ 0, 0, 5 };
	r3CompoundSphereDef spheres[1] = { { .sphere = { { -5, 0, 0 }, 0.5f }, .material = mat } };

	r3CompoundDef def = {
		.capsules = caps,
		.capsuleCount = 2,
		.hulls = hulls,
		.hullCount = 1,
		.meshes = meshes,
		.meshCount = 1,
		.spheres = spheres,
		.sphereCount = 1,
	};
	r3CompoundData* c = r3CreateCompound( &def );

	// Index ordering is capsules -> hulls -> meshes -> spheres.
	ENSURE( r3GetCompoundChild( c, 0 ).type == r3_capsuleShape );
	ENSURE( r3GetCompoundChild( c, 1 ).type == r3_capsuleShape );
	ENSURE( r3GetCompoundChild( c, 2 ).type == r3_hullShape );
	ENSURE( r3GetCompoundChild( c, 3 ).type == r3_meshShape );
	ENSURE( r3GetCompoundChild( c, 4 ).type == r3_sphereShape );

	// Capsule and sphere children always report identity transform. The position
	// is encoded in the shape itself (capsule->center{1,2}, sphere->center).
	r3ChildShape cap0 = r3GetCompoundChild( c, 0 );
	ENSURE_SMALL( cap0.transform.p.x, FLT_EPSILON );
	ENSURE_SMALL( cap0.transform.p.y, FLT_EPSILON );
	ENSURE_SMALL( cap0.transform.p.z, FLT_EPSILON );
	ENSURE_SMALL( cap0.capsule.center2.x - 1.0f, FLT_EPSILON );

	r3ChildShape sph = r3GetCompoundChild( c, 4 );
	ENSURE_SMALL( sph.transform.p.x, FLT_EPSILON );
	ENSURE_SMALL( sph.sphere.center.x + 5.0f, FLT_EPSILON );

	// Hull and mesh children carry their stored transform.
	r3ChildShape hull = r3GetCompoundChild( c, 2 );
	ENSURE_SMALL( hull.transform.p.x - 5.0f, FLT_EPSILON );

	r3ChildShape mesh = r3GetCompoundChild( c, 3 );
	ENSURE_SMALL( mesh.transform.p.z - 5.0f, FLT_EPSILON );
	ENSURE( mesh.mesh.data != NULL );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundAABBContainsChildren( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3, 0, 0 }, 1.0f }, .material = mat },
		{ .sphere = { { 4, 0, 0 }, 0.5f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3AABB local = r3ComputeCompoundAABB( c, r3Transform_identity );
	ENSURE( local.lowerBound.x <= -4.0f + 1e-5f );
	ENSURE( local.upperBound.x >= 4.5f - 1e-5f );
	ENSURE( local.lowerBound.y <= -1.0f + 1e-5f );
	ENSURE( local.upperBound.y >= 1.0f - 1e-5f );

	// Translation commutes through the bounding-box transform.
	r3Transform xf = { .p = { 10, 20, 30 }, .q = r3Quat_identity };
	r3AABB world = r3ComputeCompoundAABB( c, xf );
	ENSURE_SMALL( world.lowerBound.x - ( local.lowerBound.x + 10.0f ), 1e-4f );
	ENSURE_SMALL( world.upperBound.y - ( local.upperBound.y + 20.0f ), 1e-4f );
	ENSURE_SMALL( world.lowerBound.z - ( local.lowerBound.z + 30.0f ), 1e-4f );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundRayCastMiss( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef sph = { .sphere = { { 0, 0, 0 }, 0.5f }, .material = mat };
	r3CompoundDef def = { .spheres = &sph, .sphereCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	// Ray well above the sphere on a parallel path.
	r3RayCastInput input = { .origin = { -5, 5, 0 }, .translation = { 10, 0, 0 }, .maxFraction = 1.0f };
	r3CastOutput out = r3RayCastCompound( c, &input );
	ENSURE( out.hit == false );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundRayCastClosest( void )
{
	r3SurfaceMaterial matA = MakeMaterial( 0.4f, 100 );
	r3SurfaceMaterial matB = MakeMaterial( 0.4f, 200 );

	// Two unit spheres along +X. Ray from origin must hit the nearer one first.
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { 5, 0, 0 }, 1.0f }, .material = matA },
		{ .sphere = { { 10, 0, 0 }, 1.0f }, .material = matB },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3RayCastInput input = { .origin = { 0, 0, 0 }, .translation = { 20, 0, 0 }, .maxFraction = 1.0f };
	r3CastOutput out = r3RayCastCompound( c, &input );
	ENSURE( out.hit == true );

	// Front face of the nearer sphere is at x=4 -> fraction 4/20 = 0.2.
	ENSURE_SMALL( out.fraction - 0.2f, 1e-4f );
	ENSURE_SMALL( out.normal.x + 1.0f, 1e-4f );
	ENSURE( out.childIndex == 0 );

	const r3SurfaceMaterial* mats = r3GetCompoundMaterials( c );
	ENSURE( mats[out.materialIndex].userMaterialId == 100 );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundRayCastHullNormalRotation( void )
{
	// A unit box rotated 90 degrees about Z, placed at compound +X. The ray hits the
	// face that, in compound space, points back toward -X. Verifies that the
	// normal returned by the cast has been rotated from hull-local space back
	// into compound space.
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 1, 1, 1 );

	r3CompoundHullDef hull = {
		.hull = &box.base,
		.transform = { .p = { 5, 0, 0 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) },
		.material = mat,
	};
	r3CompoundDef def = { .hulls = &hull, .hullCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3RayCastInput input = { .origin = { 0, 0, 0 }, .translation = { 20, 0, 0 }, .maxFraction = 1.0f };
	r3CastOutput out = r3RayCastCompound( c, &input );
	ENSURE( out.hit == true );
	// Box has |hx|=1; with the rotation a face still intersects the +X ray at x=4.
	ENSURE_SMALL( out.fraction - 0.2f, 1e-4f );
	ENSURE_SMALL( out.normal.x + 1.0f, 1e-3f );
	ENSURE_SMALL( out.normal.y, 1e-3f );
	ENSURE_SMALL( out.normal.z, 1e-3f );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundShapeCastClosest( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { 5, 0, 0 }, 1.0f }, .material = mat },
		{ .sphere = { { 10, 0, 0 }, 1.0f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Vec3 point = { 0, 0, 0 };
	r3ShapeCastInput input = {
		.proxy = { .points = &point, .count = 1, .radius = 0.25f },
		.translation = { 20, 0, 0 },
		.maxFraction = 1.0f,
		.canEncroach = false,
	};
	r3CastOutput out = r3ShapeCastCompound( c, &input );
	ENSURE( out.hit == true );
	// Closest contact: caster radius 0.25 + sphere radius 1.0 -> first contact at x ~= 3.75.
	ENSURE_SMALL( out.fraction - 3.75f / 20.0f, 1e-3f );
	ENSURE( out.childIndex == 0 );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundShapeCastMiss( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef sph = { .sphere = { { 5, 0, 0 }, 1.0f }, .material = mat };
	r3CompoundDef def = { .spheres = &sph, .sphereCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Vec3 point = { 0, 5, 0 };
	r3ShapeCastInput input = {
		.proxy = { .points = &point, .count = 1, .radius = 0.25f },
		.translation = { 20, 0, 0 },
		.maxFraction = 1.0f,
		.canEncroach = false,
	};
	ENSURE( r3ShapeCastCompound( c, &input ).hit == false );

	// An empty proxy has nothing to sweep
	input.proxy.count = 0;
	ENSURE( r3ShapeCastCompound( c, &input ).hit == false );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundShapeCastHullNormalRotation( void )
{
	// Same setup as the ray cast rotation test. The result comes back in compound space, so the
	// hull local face the sweep lands on says nothing about the reported normal and point.
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 1, 1, 1 );

	r3CompoundHullDef hull = {
		.hull = &box.base,
		.transform = { .p = { 5, 0, 0 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) },
		.material = mat,
	};
	r3CompoundDef def = { .hulls = &hull, .hullCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Vec3 point = { 0, 0, 0 };
	r3ShapeCastInput input = {
		.proxy = { .points = &point, .count = 1, .radius = 0.25f },
		.translation = { 20, 0, 0 },
		.maxFraction = 1.0f,
		.canEncroach = false,
	};
	r3CastOutput out = r3ShapeCastCompound( c, &input );
	ENSURE( out.hit == true );

	// Near face at x=4, caster radius 0.25 so contact at x=3.75
	ENSURE_SMALL( out.fraction - 3.75f / 20.0f, 1e-3f );
	ENSURE_SMALL( out.normal.x + 1.0f, 1e-3f );
	ENSURE_SMALL( out.normal.y, 1e-3f );
	ENSURE_SMALL( out.normal.z, 1e-3f );
	ENSURE_SMALL( out.point.x - 4.0f, 1e-3f );
	ENSURE_SMALL( out.point.y, 1e-3f );
	ENSURE_SMALL( out.point.z, 1e-3f );
	ENSURE( out.childIndex == 0 );

	r3DestroyCompound( c );
	return 0;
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

static int CompoundMeshMaterialRemap( void )
{
	// A mesh child carries its own small material table. Casts report the triangle material
	// after it has been remapped into the compound material array.
	r3SurfaceMaterial matA = MakeMaterial( 0.3f, 100 );
	r3SurfaceMaterial matB = MakeMaterial( 0.7f, 200 );
	r3SurfaceMaterial materials[2] = { matA, matB };

	r3MeshData* md = MakeTwoMaterialMesh();
	r3CompoundMeshDef mesh = {
		.meshData = md,
		.transform = r3Transform_identity,
		.scale = { 1, 1, 1 },
		.materials = materials,
		.materialCount = 2,
	};
	r3CompoundDef def = { .meshes = &mesh, .meshCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	const r3SurfaceMaterial* table = r3GetCompoundMaterials( c );

	// Straight down onto the material 0 triangle
	r3RayCastInput rayA = { .origin = { -2, 5, 0 }, .translation = { 0, -10, 0 }, .maxFraction = 1.0f };
	r3CastOutput outA = r3RayCastCompound( c, &rayA );
	ENSURE( outA.hit == true );
	ENSURE( table[outA.materialIndex].userMaterialId == 100 );

	r3RayCastInput rayB = { .origin = { 2, 5, 0 }, .translation = { 0, -10, 0 }, .maxFraction = 1.0f };
	r3CastOutput outB = r3RayCastCompound( c, &rayB );
	ENSURE( outB.hit == true );
	ENSURE( table[outB.materialIndex].userMaterialId == 200 );

	// The shape cast path does the same remap
	r3Vec3 point = { 2, 5, 0 };
	r3ShapeCastInput castInput = {
		.proxy = { .points = &point, .count = 1, .radius = 0.1f },
		.translation = { 0, -10, 0 },
		.maxFraction = 1.0f,
		.canEncroach = false,
	};
	r3CastOutput outCast = r3ShapeCastCompound( c, &castInput );
	ENSURE( outCast.hit == true );
	ENSURE( table[outCast.materialIndex].userMaterialId == 200 );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

// Six separated upward facing triangles, one per material index 0 to 5
static r3MeshData* MakeSixMaterialMesh( void )
{
	r3Vec3 vertices[18];
	int32_t indices[18];
	uint8_t materialIndices[6];

	for ( int i = 0; i < 6; ++i )
	{
		float x = 3.0f * (float)i;
		vertices[3 * i + 0] = (r3Vec3){ x - 1.0f, 0.0f, -1.0f };
		vertices[3 * i + 1] = (r3Vec3){ x, 0.0f, 1.0f };
		vertices[3 * i + 2] = (r3Vec3){ x + 1.0f, 0.0f, -1.0f };

		indices[3 * i + 0] = 3 * i + 0;
		indices[3 * i + 1] = 3 * i + 1;
		indices[3 * i + 2] = 3 * i + 2;

		materialIndices[i] = (uint8_t)i;
	}

	r3MeshDef def = { 0 };
	def.vertices = vertices;
	def.stride = sizeof( r3Vec3 );
	def.indices = indices;
	def.materialIndices = materialIndices;
	def.vertexCount = 18;
	def.triangleCount = 6;

	return r3CreateMesh( &def, NULL, 0 );
}

static int CompoundMeshManyMaterials( void )
{
	// The capsule material bakes first so the mesh map is not the identity
	r3SurfaceMaterial capsuleMat = MakeMaterial( 0.4f, 1000 );

	r3MeshData* md = MakeSixMaterialMesh();
	ENSURE( md->materialCount == 6 );

	r3SurfaceMaterial meshMats[6];
	for ( int i = 0; i < 6; ++i )
	{
		meshMats[i] = MakeMaterial( 0.2f + 0.1f * (float)i, (uint64_t)( i + 1 ) );
	}

	r3CompoundCapsuleDef cap = { .capsule = { { -10.0f, 0.0f, 0.0f }, { -9.0f, 0.0f, 0.0f }, 0.25f }, .material = capsuleMat };
	r3CompoundMeshDef mesh = {
		.meshData = md,
		.transform = r3Transform_identity,
		.scale = { 1.0f, 1.0f, 1.0f },
		.materials = meshMats,
		.materialCount = 6,
	};

	r3CompoundDef def = {
		.capsules = &cap,
		.capsuleCount = 1,
		.meshes = &mesh,
		.meshCount = 1,
	};
	r3CompoundData* c = r3CreateCompound( &def );
	ENSURE( c != NULL );
	ENSURE( c->materialCount == 7 );

	const r3SurfaceMaterial* table = r3GetCompoundMaterials( c );

	r3ChildShape capChild = r3GetCompoundChild( c, 0 );
	ENSURE( capChild.type == r3_capsuleShape );
	ENSURE( capChild.materialCount == 1 );
	ENSURE( table[capChild.materialIndices[0]].userMaterialId == 1000 );

	r3ChildShape meshChild = r3GetCompoundChild( c, 1 );
	ENSURE( meshChild.type == r3_meshShape );
	ENSURE( meshChild.materialCount == 6 );
	for ( int k = 0; k < 6; ++k )
	{
		ENSURE( table[meshChild.materialIndices[k]].userMaterialId == (uint64_t)( k + 1 ) );
	}

	// Sixth triangle, material index 5
	const uint8_t* triangleMaterials = r3GetMeshMaterialIndices( md );
	r3RayCastInput ray = { .origin = { 15.0f, 5.0f, 0.0f }, .translation = { 0.0f, -10.0f, 0.0f }, .maxFraction = 1.0f };
	r3CastOutput out = r3RayCastCompound( c, &ray );
	ENSURE( out.hit == true );
	ENSURE( out.childIndex == 1 );
	int rawIndex = triangleMaterials[out.triangleIndex];
	ENSURE( rawIndex >= 4 );
	ENSURE( table[out.materialIndex].userMaterialId == (uint64_t)( rawIndex + 1 ) );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

// Flat quad with every triangle on material index 5, so the mesh has six materials
static r3MeshData* MakeFlatMaterial5Mesh( void )
{
	r3Vec3 vertices[4] = {
		{ -5.0f, 0.0f, -5.0f },
		{ -5.0f, 0.0f, 5.0f },
		{ 5.0f, 0.0f, -5.0f },
		{ 5.0f, 0.0f, 5.0f },
	};
	int32_t indices[6] = { 0, 1, 3, 3, 2, 0 };
	uint8_t materialIndices[2] = { 5, 5 };

	r3MeshDef def = { 0 };
	def.vertices = vertices;
	def.stride = sizeof( r3Vec3 );
	def.indices = indices;
	def.materialIndices = materialIndices;
	def.vertexCount = 4;
	def.triangleCount = 2;

	return r3CreateMesh( &def, NULL, 0 );
}

static uint64_t s_compoundContactMaterialId;

static float CompoundContactFrictionCallback( float frictionA, uint64_t userMaterialIdA, float frictionB,
											  uint64_t userMaterialIdB )
{
	if ( userMaterialIdA == 6 || userMaterialIdB == 6 )
	{
		s_compoundContactMaterialId = 6;
	}
	return 0.5f * ( frictionA + frictionB );
}

static int CompoundMeshContactMaterial( void )
{
	s_compoundContactMaterialId = 0;

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3World_SetFrictionCallback( worldId, CompoundContactFrictionCallback );

	r3BodyDef groundBodyDef = r3DefaultBodyDef();
	groundBodyDef.type = r3_staticBody;
	r3BodyId groundBodyId = r3CreateBody( worldId, &groundBodyDef );

	r3MeshData* md = MakeFlatMaterial5Mesh();
	ENSURE( md->materialCount == 6 );

	r3SurfaceMaterial meshMats[6];
	for ( int i = 0; i < 6; ++i )
	{
		meshMats[i] = MakeMaterial( 0.5f, (uint64_t)( i + 1 ) );
	}

	r3CompoundMeshDef meshChild = {
		.meshData = md,
		.transform = r3Transform_identity,
		.scale = { 1.0f, 1.0f, 1.0f },
		.materials = meshMats,
		.materialCount = 6,
	};
	r3CompoundDef compoundDef = { .meshes = &meshChild, .meshCount = 1 };
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );

	r3ShapeDef groundShapeDef = r3DefaultShapeDef();
	r3ShapeId compoundShapeId = r3CreateBakedCompoundShape( groundBodyId, &groundShapeDef, compound );
	ENSURE( r3Shape_GetCompound( compoundShapeId ) == compound );

	r3BodyDef sphereBodyDef = r3DefaultBodyDef();
	sphereBodyDef.type = r3_dynamicBody;
	sphereBodyDef.position = (r3Pos){ 0.0f, 3.0f, 0.0f };
	r3BodyId sphereBodyId = r3CreateBody( worldId, &sphereBodyDef );
	r3ShapeDef sphereShapeDef = r3DefaultShapeDef();
	sphereShapeDef.density = 1.0f;
	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	r3CreateSphereShape( sphereBodyId, &sphereShapeDef, &sphere );

	for ( int i = 0; i < 120; ++i )
	{
		r3World_Step( worldId, 1.0f / 60.0f, 4 );
	}

	ENSURE( s_compoundContactMaterialId == 6 );

	r3DestroyWorld( worldId );
	r3DestroyCompound( compound );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundOverlap( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3, 0, 0 }, 0.5f }, .material = mat },
		{ .sphere = { { 3, 0, 0 }, 0.5f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	// Proxy at the origin lies in the gap between the two spheres.
	r3Vec3 origin = { 0, 0, 0 };
	r3ShapeProxy gap = { .points = &origin, .count = 1, .radius = 0.25f };
	ENSURE( r3OverlapCompound( c, r3Transform_identity, &gap ) == false );

	// Proxy at the center of the second sphere overlaps it.
	r3Vec3 onSecond = { 3, 0, 0 };
	r3ShapeProxy hit = { .points = &onSecond, .count = 1, .radius = 0.1f };
	ENSURE( r3OverlapCompound( c, r3Transform_identity, &hit ) == true );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundOverlapTransformed( void )
{
	// The tree and the child geometry live in the compound frame while the proxy arrives in world
	// space, so a compound that is moved and turned has to pull the proxy back before querying.
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3, 0, 0 }, 0.5f }, .material = mat },
		{ .sphere = { { 3, 0, 0 }, 0.5f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Transform transform = { .p = { 10, 20, 30 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) };

	r3Vec3 gapPoint = r3TransformPoint( transform, (r3Vec3){ 0, 0, 0 } );
	r3ShapeProxy gap = { .points = &gapPoint, .count = 1, .radius = 0.25f };
	ENSURE( r3OverlapCompound( c, transform, &gap ) == false );

	r3Vec3 hitPoint = r3TransformPoint( transform, (r3Vec3){ 3, 0, 0 } );
	r3ShapeProxy hit = { .points = &hitPoint, .count = 1, .radius = 0.1f };
	ENSURE( r3OverlapCompound( c, transform, &hit ) == true );

	// A proxy left in the compound frame must not register against the moved compound
	r3Vec3 localPoint = { 3, 0, 0 };
	r3ShapeProxy stale = { .points = &localPoint, .count = 1, .radius = 0.1f };
	ENSURE( r3OverlapCompound( c, transform, &stale ) == false );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundOverlapChildTypes( void )
{
	// One child of every type, spaced far enough apart that a hit names the type it came from.
	// Hull and mesh children add a child transform underneath the compound transform.
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );

	r3CompoundCapsuleDef capsule = { .capsule = { { -10, 0, 0 }, { -9, 0, 0 }, 0.25f }, .material = mat };
	r3CompoundHullDef hull = {
		.hull = &box.base,
		.transform = { .p = { 0, 0, 0 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI ) },
		.material = mat,
	};
	r3CompoundMeshDef mesh = {
		.meshData = md,
		.transform = { .p = { 10, 0, 0 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.5f * R3_PI ) },
		.scale = { 1, 1, 1 },
		.materials = &mat,
		.materialCount = 1,
	};
	r3CompoundSphereDef sphere = { .sphere = { { 20, 0, 0 }, 0.5f }, .material = mat };

	r3CompoundDef def = {
		.capsules = &capsule,
		.capsuleCount = 1,
		.hulls = &hull,
		.hullCount = 1,
		.meshes = &mesh,
		.meshCount = 1,
		.spheres = &sphere,
		.sphereCount = 1,
	};
	r3CompoundData* c = r3CreateCompound( &def );

	r3Transform transform = { .p = { 100, 200, 300 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) };

	// Points sitting on or inside each child, then carried out to world space
	r3Vec3 localPoints[4] = {
		{ -9.5f, 0, 0 },  // capsule axis
		{ 0, 0, 0 },	  // hull center
		{ 10, 0.45f, 0 }, // just under a mesh face
		{ 20, 0, 0 },	  // sphere center
	};

	for ( int i = 0; i < 4; ++i )
	{
		r3Vec3 worldPoint = r3TransformPoint( transform, localPoints[i] );
		r3ShapeProxy proxy = { .points = &worldPoint, .count = 1, .radius = 0.1f };
		ENSURE( r3OverlapCompound( c, transform, &proxy ) == true );
	}

	// A gap between the hull and the mesh
	r3Vec3 gapPoint = r3TransformPoint( transform, (r3Vec3){ 5, 0, 0 } );
	r3ShapeProxy gap = { .points = &gapPoint, .count = 1, .radius = 0.1f };
	ENSURE( r3OverlapCompound( c, transform, &gap ) == false );

	r3DestroyCompound( c );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundOverlapSegmentProxy( void )
{
	// A multi point proxy has to be carried into the compound frame point by point
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[2] = {
		{ .sphere = { { -3, 0, 0 }, 0.5f }, .material = mat },
		{ .sphere = { { 3, 0, 0 }, 0.5f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Transform transform = { .p = { -40, 15, 7 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.5f * R3_PI ) };

	// Segment that stays inside the gap
	r3Vec3 inGap[2] = {
		r3TransformPoint( transform, (r3Vec3){ -1, 0, 0 } ),
		r3TransformPoint( transform, (r3Vec3){ 1, 0, 0 } ),
	};
	r3ShapeProxy gap = { .points = inGap, .count = 2, .radius = 0.25f };
	ENSURE( r3OverlapCompound( c, transform, &gap ) == false );

	// Same segment stretched until one end reaches the second sphere
	r3Vec3 reaching[2] = {
		r3TransformPoint( transform, (r3Vec3){ -1, 0, 0 } ),
		r3TransformPoint( transform, (r3Vec3){ 2.9f, 0, 0 } ),
	};
	r3ShapeProxy hit = { .points = reaching, .count = 2, .radius = 0.25f };
	ENSURE( r3OverlapCompound( c, transform, &hit ) == true );

	r3DestroyCompound( c );
	return 0;
}

struct QueryAccumulator
{
	int childIndices[8];
	int count;
	int stopAfter; // -1 = never stop early
};

static bool QueryCallback( const r3CompoundData* compound, int childIndex, void* context )
{
	(void)compound;
	struct QueryAccumulator* acc = context;
	if ( acc->count < (int)( sizeof( acc->childIndices ) / sizeof( acc->childIndices[0] ) ) )
	{
		acc->childIndices[acc->count++] = childIndex;
	}
	if ( acc->stopAfter >= 0 && acc->count >= acc->stopAfter )
	{
		return false;
	}
	return true;
}

static int CompoundQuery( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3CompoundSphereDef spheres[3] = {
		{ .sphere = { { -10, 0, 0 }, 0.5f }, .material = mat },
		{ .sphere = { { 0, 0, 0 }, 0.5f }, .material = mat },
		{ .sphere = { { 10, 0, 0 }, 0.5f }, .material = mat },
	};
	r3CompoundDef def = { .spheres = spheres, .sphereCount = 3 };
	r3CompoundData* c = r3CreateCompound( &def );

	// Tight box around the middle sphere. Only it should be reported.
	r3AABB middle = { { -1, -1, -1 }, { 1, 1, 1 } };
	struct QueryAccumulator acc = { .stopAfter = -1 };
	r3QueryCompound( c, middle, QueryCallback, &acc );
	ENSURE( acc.count == 1 );
	ENSURE( acc.childIndices[0] == 1 );

	// Wide box overlapping all three; early-exit after the first reported child.
	r3AABB wide = { { -20, -1, -1 }, { 20, 1, 1 } };
	struct QueryAccumulator stop = { .stopAfter = 1 };
	r3QueryCompound( c, wide, QueryCallback, &stop );
	ENSURE( stop.count == 1 );

	// Without early-exit, all three are visited.
	struct QueryAccumulator all = { .stopAfter = -1 };
	r3QueryCompound( c, wide, QueryCallback, &all );
	ENSURE( all.count == 3 );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundMover( void )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	// Two boxes side-by-side along X, gap of 1 between them.
	r3CompoundHullDef hulls[2] = {
		{ .hull = &box.base, .transform = { .p = { -1.0f, 0, 0 }, .q = r3Quat_identity }, .material = mat },
		{ .hull = &box.base, .transform = { .p = { 1.0f, 0, 0 }, .q = r3Quat_identity }, .material = mat },
	};
	r3CompoundDef def = { .hulls = hulls, .hullCount = 2 };
	r3CompoundData* c = r3CreateCompound( &def );

	// Small capsule mover sitting on top of the boxes, low enough to penetrate both.
	r3Capsule mover = { { -1.0f, 0.6f, 0 }, { 1.0f, 0.6f, 0 }, 0.2f };

	r3PlaneResult planes[8] = { 0 };
	int planeCount = r3CollideMoverAndCompound( planes, 8, c, &mover );

	// Both boxes contribute at least one plane each; the +Y face of each box
	// should produce a plane whose normal points roughly +Y in compound space.
	ENSURE( planeCount >= 2 );

	int upPlanes = 0;
	for ( int i = 0; i < planeCount; ++i )
	{
		if ( planes[i].plane.normal.y > 0.9f )
		{
			upPlanes += 1;
		}
	}
	ENSURE( upPlanes >= 2 );

	// Capacity cap is honored: ask for 1 and the call must not exceed it.
	r3PlaneResult one[1] = { 0 };
	int capped = r3CollideMoverAndCompound( one, 1, c, &mover );
	ENSURE( capped <= 1 );

	r3DestroyCompound( c );
	return 0;
}

static int CompoundMoverRotatedChild( void )
{
	// The child solves the mover in its own frame, so the plane it returns has to be carried
	// back into the compound frame before the caller sees it.
	r3SurfaceMaterial mat = MakeMaterial( 0.25f, 77 );
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	// Quarter turn about z, so the compound space top face is a side face of the hull
	r3CompoundHullDef hull = {
		.hull = &box.base,
		.transform = { .p = { 0, 0, 0 }, .q = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI ) },
		.material = mat,
	};
	r3CompoundDef def = { .hulls = &hull, .hullCount = 1 };
	r3CompoundData* c = r3CreateCompound( &def );

	r3Capsule mover = { { -0.1f, 0.6f, 0 }, { 0.1f, 0.6f, 0 }, 0.2f };

	r3PlaneResult planes[8] = { 0 };
	int planeCount = r3CollideMoverAndCompound( planes, 8, c, &mover );
	ENSURE( planeCount >= 1 );

	ENSURE_SMALL( planes[0].plane.normal.x, 1e-3f );
	ENSURE_SMALL( planes[0].plane.normal.y - 1.0f, 1e-3f );
	ENSURE_SMALL( planes[0].plane.normal.z, 1e-3f );
	ENSURE_SMALL( planes[0].point.y - 0.5f, 1e-3f );

	ENSURE( planes[0].childIndex == 0 );
	const r3SurfaceMaterial* table = r3GetCompoundMaterials( c );
	ENSURE( table[planes[0].materialIndex].userMaterialId == 77 );

	r3DestroyCompound( c );
	return 0;
}

static r3CompoundData* BuildSerializableCompound( r3MeshData* md )
{
	r3SurfaceMaterial mat = r3DefaultSurfaceMaterial();
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );

	r3CompoundCapsuleDef cap = { .capsule = { { -2, 0, 0 }, { -1, 0, 0 }, 0.2f }, .material = mat };
	r3CompoundHullDef hull = { .hull = &box.base, .transform = { .p = { 5, 0, 0 }, .q = r3Quat_identity }, .material = mat };
	r3CompoundMeshDef mesh = {
		.meshData = md,
		.transform = { .p = { 0, 0, 5 }, .q = r3Quat_identity },
		.scale = { 1, 1, 1 },
		.materials = &mat,
		.materialCount = 1,
	};
	r3CompoundSphereDef sph = { .sphere = { { -5, 0, 0 }, 0.5f }, .material = mat };

	r3CompoundDef def = {
		.capsules = &cap,
		.capsuleCount = 1,
		.hulls = &hull,
		.hullCount = 1,
		.meshes = &mesh,
		.meshCount = 1,
		.spheres = &sph,
		.sphereCount = 1,
	};
	return r3CreateCompound( &def );
}

static int CompoundSerializeRoundtrip( void )
{
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );
	r3CompoundData* a = BuildSerializableCompound( md );

	// Snapshot a few queries on the original.
	r3AABB aabbA = r3ComputeCompoundAABB( a, r3Transform_identity );
	r3RayCastInput rayInput = { .origin = { 0, 0, 0 }, .translation = { 20, 0, 0 }, .maxFraction = 1.0f };
	r3CastOutput rayA = r3RayCastCompound( a, &rayInput );
	ENSURE( rayA.hit );

	int byteCount = a->byteCount;
	uint8_t* buffer = (uint8_t*)malloc( (size_t)byteCount );
	ENSURE( buffer != NULL );

	uint8_t* reference = (uint8_t*)malloc( (size_t)byteCount );
	ENSURE( reference != NULL );

	memcpy( buffer, a, (size_t)byteCount );
	memcpy( reference, a, (size_t)byteCount );
	r3DestroyCompound( a );

	const r3CompoundData* b = r3ValidateCompound( buffer, byteCount );
	ENSURE( b != NULL );
	ENSURE( (const uint8_t*)b == buffer );
	ENSURE( b->byteCount == byteCount );
	ENSURE( b->capsuleCount == 1 );
	ENSURE( b->hullCount == 1 );
	ENSURE( b->meshCount == 1 );
	ENSURE( b->sphereCount == 1 );

	// Validation must not touch the bytes
	ENSURE( memcmp( buffer, reference, (size_t)byteCount ) == 0 );

	// Bounds and ray cast on the deserialized compound match the original.
	r3AABB aabbB = r3ComputeCompoundAABB( b, r3Transform_identity );
	ENSURE_SMALL( aabbA.lowerBound.x - aabbB.lowerBound.x, 1e-5f );
	ENSURE_SMALL( aabbA.upperBound.z - aabbB.upperBound.z, 1e-5f );

	r3CastOutput rayB = r3RayCastCompound( b, &rayInput );
	ENSURE( rayB.hit == rayA.hit );
	ENSURE_SMALL( rayB.fraction - rayA.fraction, 1e-5f );
	ENSURE( rayB.childIndex == rayA.childIndex );

	free( reference );
	free( buffer );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundSerializeBadVersion( void )
{
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );
	r3CompoundData* a = BuildSerializableCompound( md );

	int byteCount = a->byteCount;
	uint8_t* buffer = (uint8_t*)malloc( (size_t)byteCount );
	memcpy( buffer, a, (size_t)byteCount );
	r3DestroyCompound( a );

	// Corrupt the version word (first 8 bytes of r3Compound).
	( (r3CompoundData*)buffer )->version ^= 0x1ull;

	const r3CompoundData* b = r3ValidateCompound( buffer, byteCount );
	ENSURE( b == NULL );

	free( buffer );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundSerializeWrongByteCount( void )
{
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );
	r3CompoundData* a = BuildSerializableCompound( md );

	int byteCount = a->byteCount;
	uint8_t* buffer = (uint8_t*)malloc( (size_t)byteCount );
	memcpy( buffer, a, (size_t)byteCount );
	r3DestroyCompound( a );

	// Off-by-one in the declared length is rejected.
	const r3CompoundData* b = r3ValidateCompound( buffer, byteCount + 1 );
	ENSURE( b == NULL );

	free( buffer );
	r3DestroyMesh( md );
	return 0;
}

static int CompoundSerializeBadNodeCount( void )
{
	r3MeshData* md = r3CreateBoxMesh( r3Vec3_zero, (r3Vec3){ 0.5f, 0.5f, 0.5f }, false );
	r3CompoundData* a = BuildSerializableCompound( md );

	int byteCount = a->byteCount;
	uint8_t* buffer = (uint8_t*)malloc( (size_t)byteCount );
	memcpy( buffer, a, (size_t)byteCount );
	r3DestroyCompound( a );

	r3CompoundData* header = (r3CompoundData*)buffer;
	int nodeCount = header->nodeCount;

	// Node array runs off the end of the buffer
	header->nodeCount = byteCount;
	ENSURE( r3ValidateCompound( buffer, byteCount ) == NULL );

	// Overflow in 32 bit arithmetic must still be caught
	header->nodeCount = INT32_MAX;
	ENSURE( r3ValidateCompound( buffer, byteCount ) == NULL );

	header->nodeCount = nodeCount;
	ENSURE( r3ValidateCompound( buffer, byteCount ) != NULL );

	free( buffer );
	r3DestroyMesh( md );
	return 0;
}

static int RejectedBakedCompoundTypeChangeTest( void )
{
	r3BoxHull box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	r3CompoundHullDef hull = {
		.hull = &box.base,
		.transform = r3Transform_identity,
		.material = r3DefaultSurfaceMaterial(),
	};
	r3CompoundDef compoundDef = { .hulls = &hull, .hullCount = 1 };
	r3CompoundData* compound = r3CreateCompound( &compoundDef );
	ENSURE( compound != NULL );

	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	worldDef.gravity = r3Vec3_zero;
	r3WorldId world = r3CreateWorld( &worldDef );
	r3BodyDef bodyDef = r3DefaultBodyDef();
	r3BodyId ground = r3CreateBody( world, &bodyDef );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	ENSURE( r3Shape_IsValid( r3CreateBakedCompoundShape( ground, &shapeDef, compound ) ) );

	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = 10.0f;
	bodyDef.linearVelocity.x = 2.0f;
	r3BodyId moving = r3CreateBody( world, &bodyDef );
	r3Sphere sphere = { .radius = 0.5f };
	r3CreateSphereShape( moving, &shapeDef, &sphere );
	r3Body_SetType( ground, r3_dynamicBody );
	ENSURE( r3Body_GetType( ground ) == r3_staticBody );
	r3World_Step( world, 0.125f, 1 );
	ENSURE_SMALL( r3Body_GetPosition( moving ).x - 10.25, 1e-6 );
	r3DestroyWorld( world );
	r3DestroyCompound( compound );
	return 0;
}

int CompoundTest( void )
{
	RUN_SUBTEST( CompoundCreateMixed );
	RUN_SUBTEST( CompoundCreateSingleType );
	RUN_SUBTEST( RejectedBakedCompoundTypeChangeTest );

	RUN_SUBTEST( CompoundMaterialDedup );
	RUN_SUBTEST( CompoundMaterialDistinct );
	RUN_SUBTEST( CompoundMaterialCrossShape );
	RUN_SUBTEST( CompoundMaterialMeshShared );

	RUN_SUBTEST( CompoundHullSharingPointer );
	RUN_SUBTEST( CompoundHullSharingContent );
	RUN_SUBTEST( CompoundHullDistinct );
	RUN_SUBTEST( CompoundMeshSharingPointer );
	RUN_SUBTEST( CompoundMeshSharingContent );
	RUN_SUBTEST( CompoundMeshDistinct );

	RUN_SUBTEST( CompoundChildDispatch );

	RUN_SUBTEST( CompoundAABBContainsChildren );

	RUN_SUBTEST( CompoundRayCastMiss );
	RUN_SUBTEST( CompoundRayCastClosest );
	RUN_SUBTEST( CompoundRayCastHullNormalRotation );
	RUN_SUBTEST( CompoundShapeCastClosest );
	RUN_SUBTEST( CompoundShapeCastMiss );
	RUN_SUBTEST( CompoundShapeCastHullNormalRotation );
	RUN_SUBTEST( CompoundMeshMaterialRemap );
	RUN_SUBTEST( CompoundMeshManyMaterials );
	RUN_SUBTEST( CompoundMeshContactMaterial );

	RUN_SUBTEST( CompoundOverlap );
	RUN_SUBTEST( CompoundOverlapTransformed );
	RUN_SUBTEST( CompoundOverlapChildTypes );
	RUN_SUBTEST( CompoundOverlapSegmentProxy );
	RUN_SUBTEST( CompoundQuery );

	RUN_SUBTEST( CompoundMover );
	RUN_SUBTEST( CompoundMoverRotatedChild );

	RUN_SUBTEST( CompoundSerializeRoundtrip );
	RUN_SUBTEST( CompoundSerializeBadVersion );
	RUN_SUBTEST( CompoundSerializeWrongByteCount );
	RUN_SUBTEST( CompoundSerializeBadNodeCount );

	return 0;
}
