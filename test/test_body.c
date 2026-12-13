// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

// Reach into internals to observe body extents and the dirty mass flag.
#include "body.h"
#include "physics_world.h"

#include <float.h>

// r3UpdateBodyMassData shifts each shape's inertia to the body center of mass with the parallel
// axis theorem. When shapes sit far from the body origin the shift term dwarfs the central inertia,
// so any error in the per shape framing blows up the tensor. Spheres make a clean oracle: the
// central inertia is isotropic and independent of placement, so the shift is the only thing tested.

static r3MassData SphereBodyMass( const r3Vec3* centers, int count, float radius, float density )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = density;

	for ( int i = 0; i < count; ++i )
	{
		r3Sphere sphere = { centers[i], radius };
		r3CreateSphereShape( bodyId, &shapeDef, &sphere );
	}

	r3Body_ApplyMassFromShapes( bodyId );
	r3MassData massData = r3Body_GetMassData( bodyId );

	r3DestroyWorld( worldId );
	return massData;
}

// One sphere far from the body origin. The center of mass lands on the sphere and the inertia about
// it must be the bare central inertia, with no trace of the offset.
static int FarSingleSphereMass( void )
{
	float radius = 0.5f;
	float density = 1.0f;
	r3Vec3 center = { 100.0f, -50.0f, 75.0f };
	r3MassData md = SphereBodyMass( &center, 1, radius, density );

	float mass = density * ( 4.0f / 3.0f ) * R3_PI * radius * radius * radius;
	float central = 0.4f * mass * radius * radius;

	ENSURE_SMALL( md.mass - mass, 1e-4f );

	ENSURE_SMALL( md.center.x - center.x, 1e-3f );
	ENSURE_SMALL( md.center.y - center.y, 1e-3f );
	ENSURE_SMALL( md.center.z - center.z, 1e-3f );

	ENSURE_SMALL( md.inertia.cx.x - central, 1e-3f );
	ENSURE_SMALL( md.inertia.cy.y - central, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.z - central, 1e-3f );

	ENSURE_SMALL( md.inertia.cy.x, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.x, 1e-3f );
	ENSURE_SMALL( md.inertia.cz.y, 1e-3f );

	return 0;
}

// Eight equal spheres on the corners of a cube, the whole cube parked far from the body origin.
// The center of mass is the cube center and the products of inertia cancel by symmetry, so the
// tensor stays diagonal no matter how far out the cube sits.
static int FarCubeSphereMass( void )
{
	float radius = 0.5f;
	float density = 1.0f;
	float h = 1.0f;
	r3Vec3 p = { 100.0f, 100.0f, 100.0f };

	r3Vec3 centers[8];
	int k = 0;
	for ( int sx = -1; sx <= 1; sx += 2 )
	{
		for ( int sy = -1; sy <= 1; sy += 2 )
		{
			for ( int sz = -1; sz <= 1; sz += 2 )
			{
				centers[k++] = (r3Vec3){ p.x + sx * h, p.y + sy * h, p.z + sz * h };
			}
		}
	}

	r3MassData md = SphereBodyMass( centers, 8, radius, density );

	float mass = density * ( 4.0f / 3.0f ) * R3_PI * radius * radius * radius;
	float totalMass = 8.0f * mass;

	// Per sphere central inertia summed, plus the parallel axis term for each corner offset
	// (dy^2 + dz^2) = (h^2 + h^2) about every axis.
	float diag = 8.0f * 0.4f * mass * radius * radius + 16.0f * mass * h * h;

	ENSURE_SMALL( md.mass - totalMass, 1e-3f );

	ENSURE_SMALL( md.center.x - p.x, 1e-2f );
	ENSURE_SMALL( md.center.y - p.y, 1e-2f );
	ENSURE_SMALL( md.center.z - p.z, 1e-2f );

	ENSURE_SMALL( md.inertia.cx.x - diag, 1e-2f );
	ENSURE_SMALL( md.inertia.cy.y - diag, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.z - diag, 1e-2f );

	ENSURE_SMALL( md.inertia.cy.x, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.x, 1e-2f );
	ENSURE_SMALL( md.inertia.cz.y, 1e-2f );

	return 0;
}

// Shapes added with updateBodyMass = false defer the mass update, which is also the only place
// body extents are computed. A body that reaches the solver with minExtent == R3_HUGE never passes
// the continuous collision gate. The dirty mass flag must track the deferral, and both
// ApplyMassFromShapes and SetMassData must leave finite extents behind.
static int DeferredMassExtents( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.updateBodyMass = false;

	r3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };

	// Deferred create leaves mass and extents untouched but marks the body dirty.
	r3BodyId applyId = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( applyId, &shapeDef, &sphere );

	r3World* world = r3GetWorld( applyId.world0 );
	r3Body* applyBody = r3GetBodyFullId( world, applyId );
	r3BodySim* applySim = r3GetBodySim( world, applyBody );

	ENSURE( ( applyBody->flags & r3_dirtyMass ) != 0 );
	ENSURE( applySim->minExtent == R3_HUGE );

	// ApplyMassFromShapes computes extents and clears the flag.
	r3Body_ApplyMassFromShapes( applyId );
	ENSURE( ( applyBody->flags & r3_dirtyMass ) == 0 );
	ENSURE( applySim->minExtent < R3_HUGE );

	// SetMassData alone must also produce finite extents and clear the flag (the issue #35 repro).
	r3BodyId massId = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( massId, &shapeDef, &sphere );

	r3Body* massBody = r3GetBodyFullId( world, massId );
	r3BodySim* massSim = r3GetBodySim( world, massBody );
	ENSURE( ( massBody->flags & r3_dirtyMass ) != 0 );

	r3Matrix3 inertia = { { 0.2f, 0.0f, 0.0f }, { 0.0f, 0.2f, 0.0f }, { 0.0f, 0.0f, 0.2f } };
	r3MassData massData = { 2.0f, { 0.0f, 0.0f, 0.0f }, inertia };
	r3Body_SetMassData( massId, massData );

	ENSURE( ( massBody->flags & r3_dirtyMass ) == 0 );
	ENSURE( massSim->minExtent < R3_HUGE );

	r3DestroyWorld( worldId );
	return 0;
}

// r3Body_SetMassData overrides the mass properties directly, bypassing the shapes. It must derive
// everything the solver reads from the supplied tensor: the inverse mass, the local inverse inertia,
// and the world inverse inertia rotated by the body orientation. Fixed rotation zeros the angular part.
// These tests drive it through the public getters, no shapes required.

// Diagonal inertia with inverses that are exact in float, so tolerances stay tight.
static const r3Matrix3 kDiagInertia = { { 2.0f, 0.0f, 0.0f }, { 0.0f, 4.0f, 0.0f }, { 0.0f, 0.0f, 8.0f } };

static int SetMassDataRoundTrip( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 5.0f, -3.0f, 2.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3Vec3 center = { 0.1f, 0.2f, 0.3f };
	r3MassData massData = { 3.0f, center, kDiagInertia };
	r3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( r3Body_GetMass( bodyId ) - 3.0f, 1e-6f );
	ENSURE_SMALL( r3Body_GetInverseMass( bodyId ) - 1.0f / 3.0f, 1e-6f );

	r3MassData md = r3Body_GetMassData( bodyId );
	ENSURE_SMALL( md.mass - 3.0f, 1e-6f );
	ENSURE_SMALL( md.center.x - center.x, 1e-6f );
	ENSURE_SMALL( md.center.y - center.y, 1e-6f );
	ENSURE_SMALL( md.center.z - center.z, 1e-6f );
	ENSURE_SMALL( md.inertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( md.inertia.cz.z - 8.0f, 1e-6f );

	r3Vec3 localCenter = r3Body_GetLocalCenter( bodyId );
	ENSURE_SMALL( localCenter.x - center.x, 1e-6f );
	ENSURE_SMALL( localCenter.y - center.y, 1e-6f );
	ENSURE_SMALL( localCenter.z - center.z, 1e-6f );

	r3Matrix3 localInertia = r3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z - 8.0f, 1e-6f );

	// Identity rotation, so the world inverse inertia is just the local inverse: diag(1/2, 1/4, 1/8).
	r3Matrix3 invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x - 0.5f, 1e-5f );
	ENSURE_SMALL( invWorld.cy.y - 0.25f, 1e-5f );
	ENSURE_SMALL( invWorld.cz.z - 0.125f, 1e-5f );
	ENSURE_SMALL( invWorld.cy.x, 1e-5f );
	ENSURE_SMALL( invWorld.cz.x, 1e-5f );
	ENSURE_SMALL( invWorld.cx.y, 1e-5f );
	ENSURE_SMALL( invWorld.cz.y, 1e-5f );
	ENSURE_SMALL( invWorld.cx.z, 1e-5f );
	ENSURE_SMALL( invWorld.cy.z, 1e-5f );

	// World center of mass is the body origin plus the local center under identity rotation.
	r3Pos worldCenter = r3Body_GetWorldCenter( bodyId );
	ENSURE_SMALL( worldCenter.x - ( 5.0f + center.x ), 1e-5f );
	ENSURE_SMALL( worldCenter.y - ( -3.0f + center.y ), 1e-5f );
	ENSURE_SMALL( worldCenter.z - ( 2.0f + center.z ), 1e-5f );

	r3DestroyWorld( worldId );
	return 0;
}

// The world inverse inertia must be the local inverse rotated into world space. A 90 degree turn about
// z swaps the x and y principal moments, so diag(1/2, 1/4, 1/8) becomes diag(1/4, 1/2, 1/8). This is the
// regression guard: before SetMassData rotated the tensor it left the world inverse inertia stale.
static int SetMassDataWorldInertiaRotated( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.5f * R3_PI );
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MassData massData = { 1.0f, { 0.0f, 0.0f, 0.0f }, kDiagInertia };
	r3Body_SetMassData( bodyId, massData );

	// The local inertia is stored untouched by the world transform.
	r3Matrix3 localInertia = r3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x - 2.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y - 4.0f, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z - 8.0f, 1e-6f );

	r3Matrix3 invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x - 0.25f, 1e-4f );
	ENSURE_SMALL( invWorld.cy.y - 0.5f, 1e-4f );
	ENSURE_SMALL( invWorld.cz.z - 0.125f, 1e-4f );
	ENSURE_SMALL( invWorld.cy.x, 1e-4f );
	ENSURE_SMALL( invWorld.cz.x, 1e-4f );
	ENSURE_SMALL( invWorld.cx.y, 1e-4f );
	ENSURE_SMALL( invWorld.cz.y, 1e-4f );
	ENSURE_SMALL( invWorld.cx.z, 1e-4f );
	ENSURE_SMALL( invWorld.cy.z, 1e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

// Fixed rotation must leave the mass intact but drive the whole angular inertia to zero, even when the
// caller hands in a real tensor.
static int SetMassDataFixedRotation( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	bodyDef.motionLocks.angularZ = true;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MassData massData = { 5.0f, { 0.0f, 0.0f, 0.0f }, kDiagInertia };
	r3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( r3Body_GetMass( bodyId ) - 5.0f, 1e-6f );
	ENSURE_SMALL( r3Body_GetInverseMass( bodyId ) - 0.2f, 1e-6f );

	r3Matrix3 localInertia = r3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z, 1e-6f );

	r3Matrix3 invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z, 1e-6f );

	r3MassData md = r3Body_GetMassData( bodyId );
	ENSURE_SMALL( md.inertia.cx.x, 1e-6f );
	ENSURE_SMALL( md.inertia.cy.y, 1e-6f );
	ENSURE_SMALL( md.inertia.cz.z, 1e-6f );

	r3DestroyWorld( worldId );
	return 0;
}

// Zero mass and a zero tensor have zero determinant, so the inverses must collapse to zero rather than
// divide by it.
static int SetMassDataZeroMass( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3MassData massData = { 0.0f, { 0.0f, 0.0f, 0.0f }, r3Mat3_zero };
	r3Body_SetMassData( bodyId, massData );

	ENSURE_SMALL( r3Body_GetInverseMass( bodyId ), 1e-6f );

	r3Matrix3 localInertia = r3Body_GetLocalRotationalInertia( bodyId );
	ENSURE_SMALL( localInertia.cx.x, 1e-6f );
	ENSURE_SMALL( localInertia.cy.y, 1e-6f );
	ENSURE_SMALL( localInertia.cz.z, 1e-6f );

	r3Matrix3 invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	ENSURE_SMALL( invWorld.cx.x, 1e-6f );
	ENSURE_SMALL( invWorld.cy.y, 1e-6f );
	ENSURE_SMALL( invWorld.cz.z, 1e-6f );

	r3DestroyWorld( worldId );
	return 0;
}

// The stored linear velocity tracks the center of mass. Moving the center picks a different material
// point, so a spinning body must have its velocity re-referenced by omega x (newCenter - oldCenter),
// otherwise the mass edit silently injects or drains kinetic energy. Under identity rotation the world
// shift equals the supplied local center, keeping the expected values exact in float.
static int SetMassDataConsistentVelocity( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position = (r3Pos){ 7.0f, 1.0f, -4.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	// Spin about the origin center, then shift the center of mass off the origin.
	r3Vec3 omega = { 1.0f, 2.0f, 4.0f };
	r3Body_SetLinearVelocity( bodyId, (r3Vec3){ 1.0f, -2.0f, 3.0f } );
	r3Body_SetAngularVelocity( bodyId, omega );

	r3Vec3 center = { 0.5f, 0.25f, 0.125f };
	r3MassData massData = { 3.0f, center, kDiagInertia };
	r3Body_SetMassData( bodyId, massData );

	// omega x center = ( 2*0.125 - 4*0.25, 4*0.5 - 1*0.125, 1*0.25 - 2*0.5 ) = ( -0.75, 1.875, -0.75 )
	r3Vec3 v = r3Body_GetLinearVelocity( bodyId );
	ENSURE_SMALL( v.x - ( 1.0f - 0.75f ), 1e-6f );
	ENSURE_SMALL( v.y - ( -2.0f + 1.875f ), 1e-6f );
	ENSURE_SMALL( v.z - ( 3.0f - 0.75f ), 1e-6f );

	// Only the reference point moved, the angular velocity is untouched.
	r3Vec3 w = r3Body_GetAngularVelocity( bodyId );
	ENSURE_SMALL( w.x - omega.x, 1e-6f );
	ENSURE_SMALL( w.y - omega.y, 1e-6f );
	ENSURE_SMALL( w.z - omega.z, 1e-6f );

	r3DestroyWorld( worldId );
	return 0;
}

// Extents bound the shapes about the center of mass, per axis. An offset shape must count its
// offset, not just its own size.
static int ShapeExtents( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	shapeDef.density = 1.0f;

	// Kinematic bodies measure from the body origin
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_kinematicBody;

	r3BodyId capsuleId = r3CreateBody( worldId, &bodyDef );
	r3Capsule capsule = { { -2.0f, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f }, 0.2f };
	r3CreateCapsuleShape( capsuleId, &shapeDef, &capsule );

	r3Vec3 maxExtent = r3Body_GetMaxExtent( capsuleId );
	ENSURE_SMALL( maxExtent.x - 2.2f, 1e-5f );
	ENSURE_SMALL( maxExtent.y - 0.2f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 0.2f, 1e-5f );
	ENSURE_SMALL( r3Body_GetMinExtent( capsuleId ) - 0.2f, 1e-5f );

	r3BodyId sphereId = r3CreateBody( worldId, &bodyDef );
	r3Sphere sphere = { { 1.0f, 2.0f, 3.0f }, 0.5f };
	r3CreateSphereShape( sphereId, &shapeDef, &sphere );

	maxExtent = r3Body_GetMaxExtent( sphereId );
	ENSURE_SMALL( maxExtent.x - 1.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.y - 2.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 3.5f, 1e-5f );
	ENSURE_SMALL( r3Body_GetMinExtent( sphereId ) - 0.5f, 1e-5f );

	// Dynamic bodies measure from the center of mass. A light sphere hung off a cube pulls the
	// center toward it, so the far side of the sphere is the widest point.
	bodyDef.type = r3_dynamicBody;
	r3BodyId cubeId = r3CreateBody( worldId, &bodyDef );
	r3BoxHull cube = r3MakeCubeHull( 0.5f );
	r3CreateHullShape( cubeId, &shapeDef, &cube.base );
	r3Sphere offsetSphere = { { 1.0f, 0.0f, 0.0f }, 0.2f };
	r3CreateSphereShape( cubeId, &shapeDef, &offsetSphere );

	r3Vec3 localCenter = r3Body_GetLocalCenter( cubeId );
	ENSURE( 0.0f < localCenter.x && localCenter.x < 0.5f );

	maxExtent = r3Body_GetMaxExtent( cubeId );
	ENSURE_SMALL( maxExtent.x - ( 1.2f - localCenter.x ), 1e-5f );
	ENSURE_SMALL( maxExtent.y - 0.5f, 1e-5f );
	ENSURE_SMALL( maxExtent.z - 0.5f, 1e-5f );
	ENSURE_SMALL( r3Body_GetMinExtent( cubeId ) - 0.2f, 1e-5f );

	r3Vec3 originExtent = r3Body_GetMaxExtentOrigin( cubeId );
	ENSURE_SMALL( originExtent.x - 1.2f, 1e-5f );
	ENSURE_SMALL( originExtent.y - 0.5f, 1e-5f );
	ENSURE_SMALL( originExtent.z - 0.5f, 1e-5f );

	// A mesh has no mass, so the sphere alone places the center at x = 1 and the far edge of the
	// mesh at x = -3 is four units out.
	r3Vec3 vertices[6] = {
		{ -3.0f, 0.0f, -1.0f }, { -2.0f, 0.0f, 1.0f }, { -1.0f, 0.0f, -1.0f },
		{ 1.0f, 0.0f, -1.0f },	{ 2.0f, 0.0f, 1.0f },	{ 3.0f, 0.0f, -1.0f },
	};
	int32_t indices[6] = { 0, 1, 2, 3, 4, 5 };
	r3MeshDef meshDef = { 0 };
	meshDef.vertices = vertices;
	meshDef.stride = sizeof( r3Vec3 );
	meshDef.indices = indices;
	meshDef.vertexCount = 6;
	meshDef.triangleCount = 2;
	r3MeshData* mesh = r3CreateMesh( &meshDef, NULL, 0 );

	r3BodyId meshId = r3CreateBody( worldId, &bodyDef );
	r3CreateSphereShape( meshId, &shapeDef, &offsetSphere );
	r3CreateMeshShape( meshId, &shapeDef, mesh, (r3Vec3){ 1.0f, 1.0f, 1.0f } );

	localCenter = r3Body_GetLocalCenter( meshId );
	ENSURE_SMALL( localCenter.x - 1.0f, 1e-5f );

	maxExtent = r3Body_GetMaxExtent( meshId );
	ENSURE_SMALL( maxExtent.x - 4.0f, 1e-4f );
	ENSURE_SMALL( maxExtent.y - 0.2f, 1e-4f );
	ENSURE_SMALL( maxExtent.z - 1.0f, 1e-4f );
	ENSURE_SMALL( r3Body_GetMinExtent( meshId ) - 0.2f, 1e-5f );

	r3DestroyWorld( worldId );
	r3DestroyMesh( mesh );
	return 0;
}

static int CompoundInertiaConsistency( void )
{
	r3WorldDef worldDef = r3DefaultWorldDef();
	worldDef.relativityMode = r3_relativityOff;
	r3WorldId worldId = r3CreateWorld( &worldDef );

	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Normalize( (r3Vec3){ 0.3f, -0.8f, 0.5f } ), 1.3f );
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3BoxHull boxA = r3MakeOffsetBoxHull( 0.5f, 0.25f, 0.5f, (r3Vec3){ 1.0f, 1.0f, 0.0f } );
	r3BoxHull boxB = r3MakeOffsetBoxHull( 0.3f, 0.6f, 0.2f, (r3Vec3){ -0.8f, -0.4f, 0.3f } );
	r3CreateHullShape( bodyId, &shapeDef, &boxA.base );
	r3CreateHullShape( bodyId, &shapeDef, &boxB.base );
	r3Body_ApplyMassFromShapes( bodyId );

	r3Matrix3 local = r3Body_GetLocalRotationalInertia( bodyId );
	ENSURE( r3AbsFloat( local.cy.x ) > 0.1f );

	r3Matrix3 r = r3MakeMatrixFromQuat( bodyDef.rotation );
	r3Matrix3 world = r3MulMM( r3MulMM( r, local ), r3Transpose( r ) );
	r3Matrix3 invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	r3Matrix3 product = r3MulMM( invWorld, world );

	ENSURE_SMALL( product.cx.x - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.y - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cz.z - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cx.y, 1.0e-4f );
	ENSURE_SMALL( product.cx.z, 1.0e-4f );
	ENSURE_SMALL( product.cy.x, 1.0e-4f );
	ENSURE_SMALL( product.cy.z, 1.0e-4f );
	ENSURE_SMALL( product.cz.x, 1.0e-4f );
	ENSURE_SMALL( product.cz.y, 1.0e-4f );

	r3Quat q2 = r3MakeQuatFromAxisAngle( r3Normalize( (r3Vec3){ -1.0f, 0.2f, 0.4f } ), -2.1f );
	r3Body_SetTransform( bodyId, r3Body_GetPosition( bodyId ), q2 );
	r = r3MakeMatrixFromQuat( q2 );
	world = r3MulMM( r3MulMM( r, local ), r3Transpose( r ) );
	invWorld = r3Body_GetWorldInverseRotationalInertia( bodyId );
	product = r3MulMM( invWorld, world );
	ENSURE_SMALL( product.cx.x - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.y - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cz.z - 1.0f, 1.0e-4f );
	ENSURE_SMALL( product.cy.x, 1.0e-4f );
	ENSURE_SMALL( product.cz.y, 1.0e-4f );

	r3DestroyWorld( worldId );
	return 0;
}

static r3BodyId CreateSpinningHullBody( r3WorldId worldId, float x, const r3HullData* hull )
{
	r3BodyDef bodyDef = r3DefaultBodyDef();
	bodyDef.type = r3_dynamicBody;
	bodyDef.position.x = x;
	bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Normalize( (r3Vec3){ 0.3f, -0.8f, 0.5f } ), 1.3f );
	bodyDef.angularVelocity = (r3Vec3){ 1.0f, -2.0f, 3.0f };
	r3BodyId bodyId = r3CreateBody( worldId, &bodyDef );

	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( bodyId, &shapeDef, hull );
	return bodyId;
}

static bool HasGyroscopicTorque( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return ( body->flags & r3_enableGyroscopicTorque ) != 0;
}

// Bodies within the isotropic tolerance skip the gyroscopic solve, so in free flight the world
// angular velocity is untouched. Anisotropic bodies precess.
static int IsotropicInertiaTolerance( void )
{
	r3Vec3 w0 = { 1.0f, -2.0f, 3.0f };

	r3HullData* rock = r3CreateRock( 0.5f );
	r3HullData* complex = r3CreateComplexHull( 0.5f );
	r3BoxHull cube = r3MakeCubeHull( 0.5f );
	r3Transform cubeTransform = { r3Vec3_zero, r3MakeQuatFromAxisAngle( r3Normalize( (r3Vec3){ 1.0f, 2.0f, 3.0f } ), 0.7f ) };
	r3BoxHull rotatedCube = r3MakeTransformedBoxHull( 0.5f, 0.5f, 0.5f, cubeTransform );
	r3BoxHull plank = r3MakeBoxHull( 0.5f, 1.0f, 0.25f );

	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativityOff;
		worldDef.gravity = r3Vec3_zero;
		r3WorldId worldId = r3CreateWorld( &worldDef );

		r3BodyId rockId = CreateSpinningHullBody( worldId, 0.0f, rock );
		r3BodyId complexId = CreateSpinningHullBody( worldId, 5.0f, complex );
		r3BodyId cubeId = CreateSpinningHullBody( worldId, 10.0f, &cube.base );
		r3BodyId rotatedCubeId = CreateSpinningHullBody( worldId, 15.0f, &rotatedCube.base );
		r3BodyId plankId = CreateSpinningHullBody( worldId, 20.0f, &plank.base );

		ENSURE( HasGyroscopicTorque( rockId ) == false );
		ENSURE( HasGyroscopicTorque( complexId ) == false );
		ENSURE( HasGyroscopicTorque( cubeId ) == false );
		ENSURE( HasGyroscopicTorque( rotatedCubeId ) == false );
		ENSURE( HasGyroscopicTorque( plankId ) );

		for ( int i = 0; i < 10; ++i )
		{
			r3World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		r3Vec3 w = r3Body_GetAngularVelocity( rockId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = r3Body_GetAngularVelocity( complexId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = r3Body_GetAngularVelocity( rotatedCubeId );
		ENSURE( w.x == w0.x && w.y == w0.y && w.z == w0.z );
		w = r3Body_GetAngularVelocity( plankId );
		ENSURE( r3Length( r3Sub( w, w0 ) ) > 0.01f );

		r3Body_SetMotionLocks( plankId, (r3MotionLocks){ .angularX = true, .angularY = true, .angularZ = true } );
		ENSURE( HasGyroscopicTorque( plankId ) == false );

		// Gyroscopic torque stays off until a mass update proves the body anisotropic
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_dynamicBody;
		bodyDef.position.x = 25.0f;
		bodyDef.angularVelocity = w0;
		r3BodyId emptyId = r3CreateBody( worldId, &bodyDef );
		ENSURE( HasGyroscopicTorque( emptyId ) == false );

		bodyDef.position.x = 30.0f;
		r3BodyId deferredId = r3CreateBody( worldId, &bodyDef );
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		shapeDef.updateBodyMass = false;
		r3CreateHullShape( deferredId, &shapeDef, &plank.base );
		ENSURE( HasGyroscopicTorque( deferredId ) == false );

		r3Body_ApplyMassFromShapes( deferredId );
		ENSURE( HasGyroscopicTorque( deferredId ) );

		r3DestroyWorld( worldId );
	}

	{
		r3WorldDef worldDef = r3DefaultWorldDef();
		worldDef.relativityMode = r3_relativityOff;
		worldDef.gravity = r3Vec3_zero;
		worldDef.isotropicInertiaTolerance = 0.0f;
		r3WorldId worldId = r3CreateWorld( &worldDef );

		r3BodyId rockId = CreateSpinningHullBody( worldId, 0.0f, rock );
		r3BodyId cubeId = CreateSpinningHullBody( worldId, 10.0f, &cube.base );

		ENSURE( HasGyroscopicTorque( rockId ) );
		ENSURE( HasGyroscopicTorque( cubeId ) == false );

		for ( int i = 0; i < 10; ++i )
		{
			r3World_Step( worldId, 1.0f / 60.0f, 4 );
		}

		r3Vec3 w = r3Body_GetAngularVelocity( rockId );
		ENSURE( r3Length( r3Sub( w, w0 ) ) > 0.001f );

		r3DestroyWorld( worldId );
	}

	r3DestroyHull( rock );
	r3DestroyHull( complex );
	return 0;
}

int BodyTest( void )
{
	RUN_SUBTEST( FarSingleSphereMass );
	RUN_SUBTEST( FarCubeSphereMass );
	RUN_SUBTEST( DeferredMassExtents );
	RUN_SUBTEST( SetMassDataRoundTrip );
	RUN_SUBTEST( SetMassDataWorldInertiaRotated );
	RUN_SUBTEST( SetMassDataFixedRotation );
	RUN_SUBTEST( SetMassDataZeroMass );
	RUN_SUBTEST( SetMassDataConsistentVelocity );
	RUN_SUBTEST( ShapeExtents );
	RUN_SUBTEST( CompoundInertiaConsistency );
	RUN_SUBTEST( IsotropicInertiaTolerance );
	return 0;
}
