// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "compound.h"

#include "dynamic_tree.h"
#include "hull.h"
#include "math_internal.h"
#include "shape.h"

#include "rebox3d/base.h"
#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/types.h"

#include <stdint.h>
#include <string.h>

typedef struct r3SharedHull
{
	const r3HullData* hull;
	int hullOffset;
} r3SharedHull;

typedef struct r3SharedMesh
{
	const r3MeshData* meshData;
	int meshOffset;
} r3SharedMesh;

typedef struct r3HullInstance
{
	r3Transform transform;
	uint32_t hullOffset;
	uint16_t materialIndex;
	uint16_t padding;
} r3HullInstance;

_Static_assert( sizeof( r3HullInstance ) == sizeof( r3Transform ) + sizeof( uint32_t ) + 2 * sizeof( uint16_t ),
				"review padding" );

typedef struct r3MeshInstance
{
	r3Transform transform;
	r3Vec3 scale;
	uint32_t meshOffset;
	uint32_t materialOffset;
	uint32_t materialCount;
} r3MeshInstance;

_Static_assert( sizeof( r3CompoundCapsule ) == sizeof( r3Capsule ) + 2 * sizeof( uint16_t ), "review padding" );
_Static_assert( sizeof( r3CompoundSphere ) == sizeof( r3Sphere ) + 2 * sizeof( uint16_t ), "review padding" );
_Static_assert( sizeof( r3CompoundData ) == sizeof( uint64_t ) + sizeof( r3AABB ) + 16 * sizeof( int ), "review padding" );

const r3SurfaceMaterial* r3GetCompoundMaterials( const r3CompoundData* compound )
{
	if ( compound->materialOffset == 0 )
	{
		return NULL;
	}

	return (r3SurfaceMaterial*)( (intptr_t)compound + compound->materialOffset );
}

r3CompoundCapsule r3GetCompoundCapsule( const r3CompoundData* compound, int index )
{
	R3_ASSERT( 0 <= index && index < compound->capsuleCount && compound->capsuleOffset > 0 );

	r3CompoundCapsule result = { 0 };
	if ( compound->capsuleOffset == 0 )
	{
		return result;
	}

	const r3CompoundCapsule* capsules = (const r3CompoundCapsule*)( (intptr_t)compound + compound->capsuleOffset );
	return capsules[index];
}

r3CompoundHull r3GetCompoundHull( const r3CompoundData* compound, int index )
{
	R3_ASSERT( 0 <= index && index < compound->hullCount && compound->hullOffset > 0 );

	r3CompoundHull result = { 0 };
	if ( compound->hullOffset == 0 )
	{
		return result;
	}

	const r3HullInstance* hullInstances = (const r3HullInstance*)( (intptr_t)compound + compound->hullOffset );
	uint32_t hullOffset = hullInstances[index].hullOffset;
	R3_ASSERT( hullOffset >= compound->hullOffset + compound->hullCount * sizeof( r3HullInstance ) );
	result.hull = (const r3HullData*)( (intptr_t)compound + hullOffset );
	result.transform = hullInstances[index].transform;
	result.materialIndex = hullInstances[index].materialIndex;
	return result;
}

r3CompoundMesh r3GetCompoundMesh( const r3CompoundData* compound, int index )
{
	R3_ASSERT( 0 <= index && index < compound->meshCount && compound->meshOffset > 0 );

	r3CompoundMesh result = { 0 };
	if ( compound->meshOffset == 0 )
	{
		return result;
	}

	const r3MeshInstance* meshInstances = (const r3MeshInstance*)( (intptr_t)compound + compound->meshOffset );
	uint32_t meshOffset = meshInstances[index].meshOffset;
	R3_ASSERT( meshOffset >= compound->meshOffset + compound->meshCount * sizeof( r3HullInstance ) );
	result.meshData = (const r3MeshData*)( (intptr_t)compound + meshOffset );
	result.transform = meshInstances[index].transform;
	result.scale = meshInstances[index].scale;
	result.materialIndices = (const uint16_t*)( (intptr_t)compound + meshInstances[index].materialOffset );
	result.materialCount = (int)meshInstances[index].materialCount;
	return result;
}

r3CompoundSphere r3GetCompoundSphere( const r3CompoundData* compound, int index )
{
	R3_ASSERT( 0 <= index && index < compound->sphereCount && compound->sphereOffset > 0 );

	r3CompoundSphere result = { 0 };
	if ( compound->sphereOffset == 0 )
	{
		return result;
	}

	const r3CompoundSphere* spheres = (const r3CompoundSphere*)( (intptr_t)compound + compound->sphereOffset );
	return spheres[index];
}

r3ChildShape r3GetCompoundChild( const r3CompoundData* compound, int childIndex )
{
	// Capsule?
	if ( 0 <= childIndex && childIndex < compound->capsuleCount )
	{
		R3_ASSERT( compound->capsuleOffset > 0 );
		const r3CompoundCapsule* capsules = (const r3CompoundCapsule*)( (intptr_t)compound + compound->capsuleOffset );
		return (r3ChildShape){
			.capsule = capsules[childIndex].capsule,
			.transform = r3Transform_identity,
			.materialIndices = &capsules[childIndex].materialIndex,
			.materialCount = 1,
			.type = r3_capsuleShape,
		};
	}
	childIndex -= compound->capsuleCount;

	// Hull?
	if ( 0 <= childIndex && childIndex < compound->hullCount )
	{
		R3_ASSERT( compound->hullOffset > 0 );
		const r3HullInstance* hullInstances = (const r3HullInstance*)( (intptr_t)compound + compound->hullOffset );
		uint32_t hullOffset = hullInstances[childIndex].hullOffset;
		return (r3ChildShape){
			.hull = (const r3HullData*)( (intptr_t)compound + hullOffset ),
			.transform = hullInstances[childIndex].transform,
			.materialIndices = &hullInstances[childIndex].materialIndex,
			.materialCount = 1,
			.type = r3_hullShape,
		};
	}
	childIndex -= compound->hullCount;

	// Mesh?
	if ( 0 <= childIndex && childIndex < compound->meshCount )
	{
		r3CompoundMesh compoundMesh = r3GetCompoundMesh( compound, childIndex );

		return (r3ChildShape){
			.mesh =
				{
					.data = compoundMesh.meshData,
					.scale = compoundMesh.scale,
				},
			.transform = compoundMesh.transform,
			.materialIndices = compoundMesh.materialIndices,
			.materialCount = compoundMesh.materialCount,
			.type = r3_meshShape,
		};
	}
	childIndex -= compound->meshCount;

	R3_ASSERT( 0 <= childIndex && childIndex < compound->sphereCount );

	// Sphere?
	{
		R3_ASSERT( compound->sphereOffset > 0 );
		const r3CompoundSphere* spheres = (const r3CompoundSphere*)( (intptr_t)compound + compound->sphereOffset );
		return (r3ChildShape){
			.sphere = spheres[childIndex].sphere,
			.transform = r3Transform_identity,
			.materialIndices = &spheres[childIndex].materialIndex,
			.materialCount = 1,
			.type = r3_sphereShape,
		};
	}
}

static inline size_t vt_wyhash( const void* key, size_t len );

static inline uint64_t r3HashMesh( const r3MeshData* mesh )
{
	return vt_wyhash( mesh, mesh->byteCount );
}

static bool r3CompareMeshes( const r3MeshData* mesh1, const r3MeshData* mesh2 )
{
	if ( mesh1 == mesh2 )
	{
		return true;
	}

	if ( mesh1->byteCount != mesh2->byteCount )
	{
		return false;
	}

	int result = memcmp( mesh1, mesh2, mesh1->byteCount );
	return result == 0;
}

#define NAME r3MeshMap
#define KEY_TY const r3MeshData*
#define VAL_TY int
#define HASH_FN r3HashMesh
#define CMPR_FN r3CompareMeshes
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

_Static_assert( sizeof( r3SurfaceMaterial ) == 40, "review padding" );

static inline uint64_t r3HashMaterial( const r3SurfaceMaterial* material )
{
	R3_ASSERT( material->padding == 0 );

	return vt_wyhash( material, sizeof( r3SurfaceMaterial ) );
}

static bool r3CompareMaterials( const r3SurfaceMaterial* mat1, const r3SurfaceMaterial* mat2 )
{
	R3_ASSERT( mat1->padding == 0 && mat2->padding == 0 );

	if ( mat1 == mat2 )
	{
		return true;
	}

	int result = memcmp( mat1, mat2, sizeof( r3SurfaceMaterial ) );
	return result == 0;
}

#define NAME r3MaterialMap
#define KEY_TY const r3SurfaceMaterial*
#define VAL_TY int
#define HASH_FN r3HashMaterial
#define CMPR_FN r3CompareMaterials
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

r3CompoundData* r3CreateCompound( const r3CompoundDef* def )
{
	int convexCount = def->capsuleCount + def->hullCount + def->sphereCount;
	int shapeCount = convexCount + def->meshCount;

	if ( shapeCount >= R3_MAX_CHILD_SHAPES )
	{
		R3_ASSERT( false );
		return NULL;
	}

	r3DynamicTree tree = r3DynamicTree_Create( shapeCount );

	int childIndex = 0;

	// Instances
	int capsuleCount = def->capsuleCount;
	r3CompoundCapsule* capsuleInstances = r3AllocZero( capsuleCount * sizeof( r3CompoundCapsule ) );
	int hullCount = def->hullCount;
	r3HullInstance* hullInstances = r3AllocZero( hullCount * sizeof( r3HullInstance ) );
	int meshCount = def->meshCount;
	r3MeshInstance* meshInstances = r3AllocZero( meshCount * sizeof( r3MeshInstance ) );
	int sphereCount = def->sphereCount;
	r3CompoundSphere* sphereInstances = r3AllocZero( sphereCount * sizeof( r3CompoundSphere ) );

	// Determine material capacity.
	int materialCapacity = convexCount;
	for ( int i = 0; i < def->meshCount; ++i )
	{
		R3_ASSERT( def->meshes[i].materialCount > 0 );
		materialCapacity += def->meshes[i].materialCount;
	}

	// Material map for convex material sharing. Mesh materials are not shared for simplicity.
	r3MaterialMap materialMap;
	r3MaterialMap_init( &materialMap );
	r3MaterialMap_reserve( &materialMap, materialCapacity );
	r3SurfaceMaterial* materials = r3AllocZero( materialCapacity * sizeof( r3SurfaceMaterial ) );
	int materialCount = 0;

	int meshMaterialTotal = materialCapacity - convexCount;
	uint16_t* meshMaterialStaging = r3AllocZero( meshMaterialTotal * sizeof( uint16_t ) );
	int meshMaterialCursor = 0;

	for ( int i = 0; i < def->capsuleCount; ++i )
	{
		const r3CompoundCapsuleDef* capsuleDef = def->capsules + i;
		capsuleInstances[i].capsule = capsuleDef->capsule;

		// Look for an existing material.
		r3MaterialMap_itr materialItr = r3MaterialMap_get_or_insert( &materialMap, &capsuleDef->material, materialCount );

		// Get the shared material index.
		int materialIndex = materialItr.data->val;
		capsuleInstances[i].materialIndex = (uint16_t)materialIndex;

		// Is this a new material?
		if ( materialIndex == materialCount )
		{
			materials[materialIndex] = capsuleDef->material;
			materialCount += 1;
		}

		r3AABB aabb = r3ComputeCapsuleAABB( &capsuleDef->capsule, r3Transform_identity );
		r3DynamicTree_CreateProxy( &tree, aabb, ~0ull, childIndex );
		childIndex += 1;
	}

	// Hulls
	r3SharedHull* sharedHulls = r3AllocZero( hullCount * sizeof( r3SharedHull ) );
	int sharedHullCount = 0;

	if ( hullCount > 0 )
	{
		r3HullMap hullMap;
		r3HullMap_init( &hullMap );
		r3HullMap_reserve( &hullMap, hullCount );

		for ( int i = 0; i < hullCount; ++i )
		{
			const r3CompoundHullDef* hullDef = def->hulls + i;
			const r3HullData* hull = hullDef->hull;
			r3AABB aabb = r3ComputeHullAABB( hull, hullDef->transform );
			r3DynamicTree_CreateProxy( &tree, aabb, ~0ull, childIndex );
			childIndex += 1;

			// Look for an existing material.
			r3MaterialMap_itr materialItr = r3MaterialMap_get_or_insert( &materialMap, &hullDef->material, materialCount );

			// Get the shared material index.
			int materialIndex = materialItr.data->val;
			hullInstances[i].materialIndex = (uint16_t)materialIndex;

			// Is this a new material?
			if ( materialIndex == materialCount )
			{
				materials[materialIndex] = hullDef->material;
				materialCount += 1;
			}

			hullInstances[i].transform = hullDef->transform;

			// Look for an existing matching hull
			r3HullMap_itr itr = r3HullMap_get_or_insert( &hullMap, hull, sharedHullCount );

			// Get the unique index for this hull
			int sharedHullIndex = itr.data->val;

			// The offset isn't known yet, so store the index of the shared hull
			hullInstances[i].hullOffset = sharedHullIndex;

			// Is this a new hull?
			if ( sharedHullIndex == sharedHullCount )
			{
				// Create a shared hull. The offset is determined below.
				sharedHulls[sharedHullIndex].hull = hull;
				sharedHulls[sharedHullIndex].hullOffset = R3_NULL_INDEX;
				sharedHullCount += 1;
			}
		}

		r3HullMap_cleanup( &hullMap );
	}

	// Meshes
	r3SharedMesh* sharedMeshes = r3AllocZero( meshCount * sizeof( r3SharedMesh ) );
	int sharedMeshCount = 0;

	if ( meshCount > 0 )
	{
		r3MeshMap meshMap;
		r3MeshMap_init( &meshMap );
		r3MeshMap_reserve( &meshMap, meshCount );

		for ( int i = 0; i < meshCount; ++i )
		{
			const r3CompoundMeshDef* meshDef = def->meshes + i;

			const r3MeshData* meshData = meshDef->meshData;
			r3AABB aabb = r3ComputeMeshAABB( meshData, meshDef->transform, meshDef->scale );
			r3DynamicTree_CreateProxy( &tree, aabb, ~0ull, childIndex );
			childIndex += 1;

			// No effort to share mesh materials. It would be easier to do if the number of materials was limited.
			R3_ASSERT( meshData->materialCount == meshDef->materialCount );

			int meshMaterialStart = meshMaterialCursor;

			for ( int j = 0; j < meshDef->materialCount; ++j )
			{
				// Look for an existing material.
				r3MaterialMap_itr materialItr =
					r3MaterialMap_get_or_insert( &materialMap, &meshDef->materials[j], materialCount );

				// Get the shared material index.
				int materialIndex = materialItr.data->val;
				meshMaterialStaging[meshMaterialCursor] = (uint16_t)materialIndex;
				meshMaterialCursor += 1;

				// Is this a new material?
				if ( materialIndex == materialCount )
				{
					materials[materialIndex] = meshDef->materials[j];
					materialCount += 1;
				}
			}

			// Look for an existing matching mesh.
			r3MeshMap_itr itr = r3MeshMap_get_or_insert( &meshMap, meshData, sharedMeshCount );

			// Get the shared mesh index.
			int sharedMeshIndex = itr.data->val;

			// Create mesh instance.
			meshInstances[i].transform = def->meshes[i].transform;
			meshInstances[i].scale = def->meshes[i].scale;

			meshInstances[i].materialOffset = (uint32_t)meshMaterialStart;
			meshInstances[i].materialCount = (uint32_t)meshDef->materialCount;

			// The offset isn't known yet, so store the index of the shared mesh.
			meshInstances[i].meshOffset = sharedMeshIndex;

			// Is this a new mesh?
			if ( sharedMeshIndex == sharedMeshCount )
			{
				// Create a shared mesh. The offset is determined below.
				sharedMeshes[sharedMeshIndex].meshData = meshData;
				sharedMeshes[sharedMeshIndex].meshOffset = R3_NULL_INDEX;
				sharedMeshCount += 1;
			}
		}

		r3MeshMap_cleanup( &meshMap );
	}

	// Spheres
	for ( int i = 0; i < def->sphereCount; ++i )
	{
		const r3CompoundSphereDef* sphereDef = def->spheres + i;
		sphereInstances[i].sphere = sphereDef->sphere;

		// Look for an existing material.
		r3MaterialMap_itr materialItr = r3MaterialMap_get_or_insert( &materialMap, &sphereDef->material, materialCount );

		// Get the shared material index.
		int materialIndex = materialItr.data->val;
		sphereInstances[i].materialIndex = (uint16_t)materialIndex;

		// Is this a new material?
		if ( materialIndex == materialCount )
		{
			materials[materialIndex] = sphereDef->material;
			materialCount += 1;
		}

		r3AABB aabb = r3ComputeSphereAABB( &sphereDef->sphere, r3Transform_identity );
		r3DynamicTree_CreateProxy( &tree, aabb, ~0ull, childIndex );
		childIndex += 1;
	}

	R3_ASSERT( materialCount <= materialCapacity );
	R3_ASSERT( materialCount <= UINT16_MAX );
	R3_ASSERT( tree.proxyCount > 0 );

	r3DynamicTree_Rebuild( &tree, true );

	// Tree nodes. The rebuild is dense, so only the live nodes travel.
	size_t byteCount = r3AlignUp8( sizeof( r3CompoundData ) );
	int nodeOffset = (int)byteCount;
	byteCount += r3AlignUp8( tree.nodeEnd * sizeof( r3TreeNode ) );
	int materialOffset = (int)byteCount;
	byteCount += r3AlignUp8( materialCount * sizeof( r3SurfaceMaterial ) );
	int capsuleOffset = (int)byteCount;
	byteCount += r3AlignUp8( def->capsuleCount * sizeof( r3CompoundCapsule ) );

	// Hull data layout has another level of indirection to allow for tight data packing
	// 1. hull instance array : hull count array of r3HullInstance with individual hull transforms and offsets
	// 2. heterogeneous array of shared hull data : each shared hull can have a different byte count, so direct indexing is not
	// possible
	int hullArrayOffset = (int)byteCount;

	// Array of hull instances
	byteCount += r3AlignUp8( hullCount * sizeof( r3HullInstance ) );

	// Packed shared hull blobs
	for ( int i = 0; i < sharedHullCount; ++i )
	{
		sharedHulls[i].hullOffset = (int)byteCount;
		byteCount += r3AlignUp8( sharedHulls[i].hull->byteCount );
	}

	// Mesh data layout has another level of indirection to allow for tight data packing
	// 1. mesh instance array : mesh count array of r3MeshInstance with individual mesh transform, scale, and offset
	// 2. heterogeneous array of shared mesh data : each shared mesh can have a different byte count, so direct indexing is not
	// possible
	int meshArrayOffset = (int)byteCount;

	// Array of mesh instances
	byteCount += r3AlignUp8( meshCount * sizeof( r3MeshInstance ) );

	int meshMaterialMapOffset = (int)byteCount;
	byteCount += r3AlignUp8( meshMaterialTotal * sizeof( uint16_t ) );

	// Packed shared mesh blobs
	for ( int i = 0; i < sharedMeshCount; ++i )
	{
		sharedMeshes[i].meshOffset = (int)byteCount;
		byteCount += r3AlignUp8( sharedMeshes[i].meshData->byteCount );
	}

	int sphereOffset = (int)byteCount;
	byteCount += r3AlignUp8( def->sphereCount * sizeof( r3CompoundSphere ) );

	r3CompoundData* compound = r3Alloc( byteCount );
	memset( compound, 0, byteCount );

	compound->version = R3_COMPOUND_VERSION;
	compound->byteCount = (int)byteCount;
	compound->nodeOffset = nodeOffset;
	compound->bounds = r3DynamicTree_GetRootBounds( &tree );
	compound->treeHeight = r3DynamicTree_GetHeight( &tree );
	compound->nodeCount = tree.nodeEnd;
	compound->materialOffset = materialOffset;
	compound->materialCount = materialCount;
	compound->capsuleOffset = capsuleOffset;
	compound->capsuleCount = capsuleCount;
	compound->hullOffset = hullArrayOffset;
	compound->hullCount = hullCount;
	compound->meshOffset = meshArrayOffset;
	compound->meshCount = meshCount;
	compound->sphereOffset = sphereOffset;
	compound->sphereCount = sphereCount;

	// Tree nodes
	r3TreeNode* nodes = (r3TreeNode*)( (intptr_t)compound + nodeOffset );
	memcpy( nodes, tree.nodes, tree.nodeEnd * sizeof( r3TreeNode ) );

	// Materials
	R3_ASSERT( materialCount > 0 );
	r3SurfaceMaterial* destinationMaterials = (r3SurfaceMaterial*)( (intptr_t)compound + compound->materialOffset );
	if ( materials != NULL )
	{
		memcpy( destinationMaterials, materials, materialCount * sizeof( r3SurfaceMaterial ) );
	}

	// Capsules
	if ( def->capsuleCount > 0 )
	{
		R3_ASSERT( compound->capsuleOffset > 0 );
		r3CompoundCapsule* capsules = (r3CompoundCapsule*)( (intptr_t)compound + compound->capsuleOffset );
		memcpy( capsules, capsuleInstances, capsuleCount * sizeof( r3CompoundCapsule ) );
	}

	// Hulls
	for ( int i = 0; i < hullCount; ++i )
	{
		// Fix up offsets
		int sharedIndex = hullInstances[i].hullOffset;
		R3_ASSERT( 0 <= sharedIndex && sharedIndex < sharedHullCount );
		hullInstances[i].hullOffset = sharedHulls[sharedIndex].hullOffset;
	}

	if ( hullCount > 0 )
	{
		r3HullInstance* destinationHullInstances =
			(r3HullInstance*)( (intptr_t)compound + hullArrayOffset );
		memcpy( destinationHullInstances, hullInstances, hullCount * sizeof( r3HullInstance ) );
	}

	for ( int i = 0; i < sharedHullCount; ++i )
	{
		int offset = sharedHulls[i].hullOffset;
		r3HullData* destinationHull = (r3HullData*)( (intptr_t)compound + offset );
		memcpy( destinationHull, sharedHulls[i].hull, sharedHulls[i].hull->byteCount );
	}

	compound->sharedHullCount = sharedHullCount;

	// Meshes
	for ( int i = 0; i < meshCount; ++i )
	{
		// Fix up offsets
		int sharedIndex = meshInstances[i].meshOffset;
		R3_ASSERT( 0 <= sharedIndex && sharedIndex < sharedMeshCount );
		meshInstances[i].meshOffset = sharedMeshes[sharedIndex].meshOffset;

		uint32_t materialStart = meshInstances[i].materialOffset;
		meshInstances[i].materialOffset = (uint32_t)meshMaterialMapOffset + materialStart * (uint32_t)sizeof( uint16_t );
	}

	if ( meshCount > 0 )
	{
		r3MeshInstance* destinationMeshInstances =
			(r3MeshInstance*)( (intptr_t)compound + meshArrayOffset );
		memcpy( destinationMeshInstances, meshInstances, meshCount * sizeof( r3MeshInstance ) );
	}

	if ( meshMaterialTotal > 0 )
	{
		uint16_t* destinationMeshMaterials = (uint16_t*)( (intptr_t)compound + meshMaterialMapOffset );
		memcpy( destinationMeshMaterials, meshMaterialStaging, meshMaterialTotal * sizeof( uint16_t ) );
	}

	for ( int i = 0; i < sharedMeshCount; ++i )
	{
		int offset = sharedMeshes[i].meshOffset;
		r3MeshData* destinationMesh = (r3MeshData*)( (intptr_t)compound + offset );
		memcpy( destinationMesh, sharedMeshes[i].meshData, sharedMeshes[i].meshData->byteCount );
	}

	compound->sharedMeshCount = sharedMeshCount;

	// Spheres
	if ( def->sphereCount > 0 )
	{
		R3_ASSERT( compound->sphereOffset > 0 );
		r3CompoundSphere* spheres = (r3CompoundSphere*)( (intptr_t)compound + compound->sphereOffset );
		memcpy( spheres, sphereInstances, sphereCount * sizeof( r3CompoundSphere ) );
	}

	r3MaterialMap_cleanup( &materialMap );
	r3Free( sharedHulls, hullCount * sizeof( r3SharedHull ) );
	r3Free( sharedMeshes, meshCount * sizeof( r3SharedMesh ) );
	r3Free( capsuleInstances, capsuleCount * sizeof( r3CompoundCapsule ) );
	r3Free( hullInstances, hullCount * sizeof( r3HullInstance ) );
	r3Free( meshInstances, meshCount * sizeof( r3MeshInstance ) );
	r3Free( sphereInstances, sphereCount * sizeof( r3CompoundSphere ) );
	r3Free( materials, materialCapacity * sizeof( r3SurfaceMaterial ) );
	r3Free( meshMaterialStaging, meshMaterialTotal * sizeof( uint16_t ) );
	r3DynamicTree_Destroy( &tree );

	return compound;
}

void r3DestroyCompound( r3CompoundData* compound )
{
	r3Free( compound, compound->byteCount );
}

const r3CompoundData* r3ValidateCompound( const uint8_t* bytes, int byteCount )
{
	if ( bytes == NULL || byteCount < (int)sizeof( r3CompoundData ) )
	{
		return NULL;
	}

	const r3CompoundData* compound = (const r3CompoundData*)bytes;
	if ( compound->version != R3_COMPOUND_VERSION )
	{
		return NULL;
	}

	if ( compound->byteCount != byteCount )
	{
		return NULL;
	}

	if ( compound->nodeOffset < (int)sizeof( r3CompoundData ) || ( compound->nodeOffset & 7 ) != 0 )
	{
		return NULL;
	}

	if ( compound->nodeCount < 2 )
	{
		return NULL;
	}

	int64_t nodeEnd = (int64_t)compound->nodeOffset + (int64_t)compound->nodeCount * (int64_t)sizeof( r3TreeNode );
	if ( nodeEnd > byteCount )
	{
		return NULL;
	}

	return compound;
}

r3AABB r3ComputeCompoundAABB( const r3CompoundData* shape, r3Transform transform )
{
	return r3AABB_Transform( transform, shape->bounds );
}

struct r3CompoundOverlapContext
{
	const r3CompoundData* compound;
	// proxy in the compound frame
	r3ShapeProxy proxy;
	bool overlap;
};

static bool r3CompoundOverlapCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int childIndex = (int)userData;
	struct r3CompoundOverlapContext* overlapContext = context;
	r3ChildShape child = r3GetCompoundChild( overlapContext->compound, childIndex );

	bool overlap = false;
	switch ( child.type )
	{
		case r3_capsuleShape:
			overlap = r3OverlapCapsule( &child.capsule, child.transform, &overlapContext->proxy );
			break;

		case r3_hullShape:
			overlap = r3OverlapHull( child.hull, child.transform, &overlapContext->proxy );
			break;

		case r3_meshShape:
			overlap = r3OverlapMesh( &child.mesh, child.transform, &overlapContext->proxy );
			break;

		case r3_sphereShape:
			overlap = r3OverlapSphere( &child.sphere, child.transform, &overlapContext->proxy );
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	if ( overlap )
	{
		// Done
		overlapContext->overlap = true;
		return false;
	}

	// Continue the query if there is no overlap
	return true;
}

// This is dealing with multiple transforms:
// - the compound shape transform
// - the compound child shape transforms
bool r3OverlapCompound( const r3CompoundData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	R3_ASSERT( 0 < proxy->count && proxy->count <= R3_MAX_SHAPE_CAST_POINTS );

	// Use local proxy.
	r3Vec3 buffer[R3_MAX_SHAPE_CAST_POINTS];
	struct r3CompoundOverlapContext context = {
		.compound = shape,
		.proxy = r3MakeLocalProxy( proxy, shapeTransform, buffer ),
		.overlap = false,
	};

	r3AABB aabb = r3ComputeProxyAABB( &context.proxy );

	// This query must be in the compound frame.
	r3TreeView view = r3GetCompoundTreeView( shape );
	(void)r3TreeView_Query( &view, aabb, ~0ull, false, r3CompoundOverlapCallback, &context );

	return context.overlap;
}

struct r3CompoundCastContext
{
	const r3CompoundData* compound;
	r3CastOutput* output;
	// origin of the shape cast, the box cast callback only carries the advancing fraction
	const r3ShapeCastInput* shapeInput;
};

static float r3CompoundRayCastCallback( const r3RayCastInput* input, int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	struct r3CompoundCastContext* castContext = context;
	const r3CompoundData* compound = castContext->compound;

	int childIndex = (int)userData;

	r3ChildShape child = r3GetCompoundChild( compound, childIndex );

	// Get the input in child local space.
	r3RayCastInput localInput = *input;
	localInput.origin = r3InvTransformPoint( child.transform, input->origin );
	localInput.translation = r3InvRotateVector( child.transform.q, input->translation );

	r3CastOutput output = { 0 };

	switch ( child.type )
	{
		case r3_capsuleShape:
			output = r3RayCastCapsule( &child.capsule, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		case r3_hullShape:
			output = r3RayCastHull( child.hull, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		case r3_meshShape:
		{
			output = r3RayCastMesh( &child.mesh, &localInput );
			R3_ASSERT( 0 <= output.materialIndex && output.materialIndex < child.materialCount );
			output.materialIndex = child.materialIndices[output.materialIndex];
		}
		break;

		case r3_sphereShape:
			output = r3RayCastSphere( &child.sphere, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	if ( output.hit )
	{
		output.point = r3TransformPoint( child.transform, output.point );
		output.normal = r3RotateVector( child.transform.q, output.normal );
		output.childIndex = childIndex;
		*castContext->output = output;
		return output.fraction;
	}

	return input->maxFraction;
}

r3CastOutput r3RayCastCompound( const r3CompoundData* shape, const r3RayCastInput* input )
{
	r3CastOutput result = { 0 };

	struct r3CompoundCastContext context = {
		.compound = shape,
		.output = &result,
	};
	r3TreeView view = r3GetCompoundTreeView( shape );
	(void)r3TreeView_RayCast( &view, input, ~0ull, false, r3CompoundRayCastCallback, &context );
	return result;
}

static float r3CompoundShapeCastCallback( const r3BoxCastInput* input, int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	struct r3CompoundCastContext* castContext = context;
	const r3CompoundData* compound = castContext->compound;
	const r3ShapeCastInput* shapeInput = castContext->shapeInput;

	int childIndex = (int)userData;

	r3ChildShape child = r3GetCompoundChild( compound, childIndex );

	// Get the input in the child local space.
	r3ShapeCastInput localInput = { 0 };
	r3Vec3 localPoints[R3_MAX_SHAPE_CAST_POINTS];
	localInput.proxy = r3MakeLocalProxy( &shapeInput->proxy, child.transform, localPoints );
	localInput.translation = r3InvRotateVector( child.transform.q, shapeInput->translation );
	localInput.maxFraction = input->maxFraction;
	localInput.canEncroach = shapeInput->canEncroach;

	r3CastOutput output = { 0 };

	switch ( child.type )
	{
		case r3_capsuleShape:
			output = r3ShapeCastCapsule( &child.capsule, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		case r3_hullShape:
			output = r3ShapeCastHull( child.hull, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		case r3_meshShape:
		{
			output = r3ShapeCastMesh( &child.mesh, &localInput );
			R3_ASSERT( 0 <= output.materialIndex && output.materialIndex < child.materialCount );
			output.materialIndex = child.materialIndices[output.materialIndex];
		}
		break;

		case r3_sphereShape:
			output = r3ShapeCastSphere( &child.sphere, &localInput );
			output.materialIndex = child.materialIndices[0];
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	if ( output.hit )
	{
		output.point = r3TransformPoint( child.transform, output.point );
		output.normal = r3RotateVector( child.transform.q, output.normal );
		output.childIndex = childIndex;
		*castContext->output = output;
		return output.fraction;
	}

	return input->maxFraction;
}

r3CastOutput r3ShapeCastCompound( const r3CompoundData* shape, const r3ShapeCastInput* input )
{
	r3CastOutput result = { 0 };

	if ( input->proxy.count == 0 )
	{
		return result;
	}

	struct r3CompoundCastContext context = {
		.compound = shape,
		.output = &result,
		.shapeInput = input,
	};

	// The compound tree is in the compound local frame, so the proxy box needs no origin offset
	r3AABB box = r3MakeAABB( input->proxy.points, input->proxy.count, input->proxy.radius );
	r3BoxCastInput treeInput = { box, input->translation, input->maxFraction };
	r3TreeView view = r3GetCompoundTreeView( shape );
	(void)r3TreeView_BoxCast( &view, &treeInput, ~0ull, false, r3CompoundShapeCastCallback, &context );
	return result;
}

struct r3CompoundQueryContext
{
	const r3CompoundData* compound;
	r3CompoundQueryFcn* fcn;
	void* userContext;
};

static bool TreeQueryCallbackFcn( int proxyId, uint64_t userData, void* treeContext )
{
	R3_UNUSED( proxyId );
	struct r3CompoundQueryContext* context = treeContext;
	return context->fcn( context->compound, (int)userData, context->userContext );
}

void r3QueryCompound( const r3CompoundData* compound, r3AABB aabb, r3CompoundQueryFcn* fcn, void* context )
{
	struct r3CompoundQueryContext compoundContext = {
		.compound = compound,
		.fcn = fcn,
		.userContext = context,
	};

	r3TreeView view = r3GetCompoundTreeView( compound );
	r3TreeView_Query( &view, aabb, R3_DEFAULT_MASK_BITS, false, TreeQueryCallbackFcn, &compoundContext );
}

#if 0
struct r3CompoundImpactContext
{
	r3TOIInput toiInput;
	r3TOIOutput toiOutput;
	r3Transform compoundTransform;

	// Bounds local to compound
	r3AABB localSweepBoundsB;

	// Centroid of shape in body B local space
	r3Vec3 localCentroidB;
	float fallbackRadius;
};

static bool r3CompoundTimeOfImpactFcn( const r3CompoundData* compound, int childIndex, void* context )
{
	r3CompoundImpactContext* toiContext = (r3CompoundImpactContext*)context;

	r3ChildShape child = r3GetCompoundChild( compound, childIndex );

	r3TOIOutput output = {0 };
	toiContext->toiInput.sweepA = r3MakeCompoundChildSweep( toiContext->compoundTransform, child.transform );

	switch ( child.type )
	{
		case r3_capsuleShape:
		{
			toiContext->toiInput.proxyA.points = &child.capsule.center1;
			toiContext->toiInput.proxyA.count = 2;
			toiContext->toiInput.proxyA.radius = child.capsule.radius;
			output = r3TimeOfImpact( &toiContext->toiInput );
		}
		break;

		case r3_hullShape:
		{
			toiContext->toiInput.proxyA.points = r3GetHullPoints( child.hull );
			toiContext->toiInput.proxyA.count = child.hull->vertexCount;
			toiContext->toiInput.proxyA.radius = 0.0f;
			output = r3TimeOfImpact( &toiContext->toiInput );
		}
		break;

		case r3_meshShape:
		{
			r3MeshImpactContext meshContext = {0};
			meshContext.toiInput = toiContext->toiInput;
			meshContext.isSensor = false;
			meshContext.localCentroidB = toiContext->localCentroidB;
			meshContext.fallbackRadius = toiContext->fallbackRadius;

			r3Transform meshWorldTransform = r3MulTransforms( toiContext->compoundTransform, child.transform );

			const r3Sweep* sweepB = &toiContext->toiInput.sweepB;
			r3Transform xfB1 = {
				.p = sweepB->c1 - r3RotateVector( sweepB->q1, sweepB->localCenter ),
				.q = sweepB->q1,
			};

			r3Transform xfB2 = {
				.p = sweepB->c2 - r3RotateVector( sweepB->q2, sweepB->localCenter ),
				.q = sweepB->q2,
			};

			meshContext.meshLocalCentroidB1 =
				r3InvTransformPoint( meshWorldTransform, r3TransformPoint( xfB1, meshContext.localCentroidB ) );
			meshContext.meshLocalCentroidB2 =
				r3InvTransformPoint( meshWorldTransform, r3TransformPoint( xfB2, meshContext.localCentroidB ) );

			// Bounds local to mesh
			r3AABB localBounds = r3AABB_Transform( r3InvertTransform( child.transform ), toiContext->localSweepBoundsB );

			r3QueryMesh( &child.mesh, localBounds, r3MeshTimeOfImpactFcn, &meshContext );

			output = meshContext.toiOutput;
		}
		break;

		case r3_sphereShape:
		{
			toiContext->toiInput.proxyA.points = &child.sphere.center;
			toiContext->toiInput.proxyA.count = 1;
			toiContext->toiInput.proxyA.radius = child.sphere.radius;
			output = r3TimeOfImpact( &toiContext->toiInput );
		}
		break;

		default:
			R3_ASSERT( false );
			break;
	}

	if ( 0.0f < output.fraction && output.fraction < toiContext->toiInput.maxFraction )
	{
		toiContext->toiOutput = output;
		toiContext->toiInput.maxFraction = output.fraction;
	}

	// Clear this to be safe
	toiContext->toiInput.proxyA = {0};

	// Continue the query
	return true;
}

r3TOIOutput r3CompoundTimeOfImpact(const r3CompoundData* compound, r3Transform transform, const r3ShapeProxy* proxy,
	const r3Sweep* sweep, float maxFraction)
{
	r3CompoundImpactContext context = {0};
	context.toiInput.proxyB = r3MakeShapeProxy( shapeB );
	context.toiInput.sweepB = *sweepB;
	context.toiInput.maxFraction = maxFraction;

	context.compoundTransform = {
		.p = sweepA->c1,
		.q = sweepA->q1,
	};

	r3Vec3 localCentroidB = r3GetShapeCentroid( shapeB );
	context.localCentroidB = localCentroidB;

	r3ShapeExtent extents = r3ComputeShapeExtent( shapeB, context.localCentroidB );
	context.fallbackRadius = r3MaxFloat( 0.5f * extents.minExtent, R3_SPECULATIVE_DISTANCE );

	// Swept bounds of shapeB
	r3AABB aabb = r3ComputeSweptShapeAABB( shapeB, sweepB, maxFraction );

	// Bounds local to mesh
	r3AABB localBounds = r3AABB_Transform( r3InvertTransform( context.compoundTransform ), bounds );
	context.localSweepBoundsB = localBounds;

	r3TreeView view = r3GetCompoundTreeView( compound );
	r3TreeView_Query( &view, aabb, R3_DEFAULT_MASK_BITS, false, TreeQueryCallbackFcn, &compoundContext );

	return context.toiOutput;
}
#endif

// xf = xfP * xfC
r3Sweep r3MakeCompoundChildSweep( r3Transform compoundTransform, r3Transform childTransform )
{
	r3Transform xf = r3MulTransforms( compoundTransform, childTransform );
	return (r3Sweep){
		.localCenter = r3Vec3_zero,
		.c1 = xf.p,
		.c2 = xf.p,
		.q1 = xf.q,
		.q2 = xf.q,
	};
}

struct r3CompoundMoverContext
{
	const r3CompoundData* compound;
	r3PlaneResult* planes;
	int planeCapacity;
	int planeCount;
	r3Capsule mover;
};

static bool r3CompoundMoverCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int childIndex = (int)userData;
	struct r3CompoundMoverContext* moverContext = context;
	r3ChildShape child = r3GetCompoundChild( moverContext->compound, childIndex );

	// Transform mover to child space
	r3Capsule localMover;
	localMover.center1 = r3InvTransformPoint( child.transform, moverContext->mover.center1 );
	localMover.center2 = r3InvTransformPoint( child.transform, moverContext->mover.center2 );
	localMover.radius = moverContext->mover.radius;

	int capacity = moverContext->planeCapacity - moverContext->planeCount;
	R3_ASSERT( capacity > 0 );

	r3PlaneResult* planes = moverContext->planes + moverContext->planeCount;
	int planeCount = 0;

	switch ( child.type )
	{
		case r3_capsuleShape:
			planeCount = r3CollideMoverAndCapsule( planes, &child.capsule, &localMover );
			break;

		case r3_hullShape:
			planeCount = r3CollideMoverAndHull( planes, child.hull, &localMover );
			break;

		case r3_meshShape:
			planeCount = r3CollideMoverAndMesh( planes, capacity, &child.mesh, &localMover );
			break;

		case r3_sphereShape:
			planeCount = r3CollideMoverAndSphere( planes, &child.sphere, &localMover );
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	// Transform results back to shape space
	for ( int i = 0; i < planeCount; ++i )
	{
		planes[i].plane.normal = r3RotateVector( child.transform.q, planes[i].plane.normal );
		planes[i].point = r3TransformPoint( child.transform, planes[i].point );

		planes[i].childIndex = childIndex;
		R3_ASSERT( 0 <= planes[i].materialIndex && planes[i].materialIndex < child.materialCount );
		planes[i].materialIndex = child.materialIndices[planes[i].materialIndex];
	}

	moverContext->planeCount += planeCount;

	// Continue query while there is room for more planes
	return moverContext->planeCount < moverContext->planeCapacity;
}

int r3CollideMoverAndCompound( r3PlaneResult* planes, int capacity, const r3CompoundData* shape, const r3Capsule* mover )
{
	struct r3CompoundMoverContext context = {
		.compound = shape,
		.planes = planes,
		.planeCapacity = capacity,
		.planeCount = 0,
		.mover = *mover,
	};

	r3AABB aabb;
	aabb.lowerBound = r3Min( mover->center1, mover->center2 );
	aabb.upperBound = r3Max( mover->center1, mover->center2 );
	r3Vec3 r = { mover->radius, mover->radius, mover->radius };
	aabb.lowerBound = r3Sub( aabb.lowerBound, r );
	aabb.upperBound = r3Add( aabb.upperBound, r );

	r3TreeView view = r3GetCompoundTreeView( shape );
	(void)r3TreeView_Query( &view, aabb, ~0ull, false, r3CompoundMoverCallback, &context );

	return context.planeCount;
}
