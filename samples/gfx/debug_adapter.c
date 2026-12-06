// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"

#include "gfx/debug_shapes.h"
#include "gfx/draw.h"
#include "gfx/geometry_registry.h"
#include "gfx/highlight_mask.h"
#include "gfx/overlay.h"
#include "gfx/renderer.h"
#include "gfx/text.h"

#include "rebox3d/rebox3d.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RBOX3D_USER_SHAPE_CAPACITY 65536
#define RBOX3D_FREELIST_END ( -1 )
#define RBOX3D_MATERIAL_OVERRIDE_CAPACITY 256

typedef enum
{
	ReBox3dUS_Free = 0,
	ReBox3dUS_Sphere,
	ReBox3dUS_Capsule,
	ReBox3dUS_Hull,
	ReBox3dUS_Mesh,
	ReBox3dUS_HeightField,
	ReBox3dUS_Compound,
} DebugShapeKind;

typedef struct
{
	r3Vec3 center;
	float radius;
} DebugSphere;

typedef struct
{
	r3Transform localFrame;
	float halfLength;
	float radius;
} DebugCapsule;

// Hull/mesh/heightfield. Scale only for mesh.
typedef struct
{
	MeshHandle handle;
	r3Vec3 scale;
} DebugMesh;

typedef struct
{
	DebugShapeKind kind;
	// valid only when kind == ReBox3dUS_Free
	int nextFree;
	r3BodyType bodyType;
	bool isGround;
	r3ShapeId shapeId;
	r3BodyId bodyId;
	bool hasMaterial;
	Vec4 color;
	float metallic;
	float roughness;

	// Compound children are flattened into their own pool slots. A child links
	// to its sibling through nextChild and is placed by childTransform under the
	// owning body transform. Identity transform and no sibling for top-level shapes.
	int nextChild;
	r3Transform childTransform;
	union
	{
		DebugSphere sphere;
		DebugCapsule capsule;
		DebugMesh geom;
		// firstChild walks every child. To draw only the visible ones the
		// compound tree is queried by child index, so keep the source data
		// and a childIndex to pool slot map alongside the list head.
		struct
		{
			int firstChild;
			const r3CompoundData* data;
			int* childMap;
			int childMapCount;
		} compound;
	};
} DebugShape;

typedef struct
{
	r3ShapeId shapeId;
	Vec4 color;
	float metallic;
	float roughness;
} MaterialOverride;

typedef struct
{
	DebugShape pool[RBOX3D_USER_SHAPE_CAPACITY];
	int firstFree;
	int allocCount;

	// Per-shape PBR overrides
	MaterialOverride materialOverrides[RBOX3D_MATERIAL_OVERRIDE_CAPACITY];
	int materialOverrideCount;

	r3BodyId selectedBodyId;
	r3ShapeId selectedShapeId;

	// Function pointers, drawingBounds, and context inside this struct are NOT used.
	// Only used for settings
	r3DebugDraw guiDraw;

	bool transparentDynamic;
	bool transparentKinematic;

	// One body drawn with reduced alpha, such as a character the camera is close to
	r3BodyId alphaBodyId;
	float bodyAlpha;

	// View box for compound child culling, world space, refreshed once per frame.
	r3AABB viewBounds;
	bool hasViewBounds;

	// Compound children appended vs total this frame. Diagnostic readout.
	int lastCompoundAppended;
	int lastCompoundTotal;
} AdapterState;

static AdapterState s_adapter;

// Per-bodyType PBR material defaults. Indexed by r3BodyType
// (r3_staticBody = 0, r3_kinematicBody = 1, r3_dynamicBody = 2).
static const float kBodyTypeMetallic[3] = { 0.0f, 0.0f, 0.0f };
static const float kBodyTypeRoughness[3] = { 0.70f, 0.55f, 0.40f };

// PBR presets packed into the debug color high byte. Indexed by r3DebugMaterial.
// Default (0) is unused here, the caller falls back to the per-bodyType table.
//                                                  default matte soft dead glossy metal
static const float kDebugMaterialMetallic[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.85f };
static const float kDebugMaterialRoughness[6] = { 0.50f, 0.85f, 0.65f, 0.95f, 0.30f, 0.35f };

void InitAdapter( void )
{
	for ( int i = 0; i < RBOX3D_USER_SHAPE_CAPACITY; ++i )
	{
		s_adapter.pool[i].kind = ReBox3dUS_Free;
		s_adapter.pool[i].nextFree = ( i + 1 < RBOX3D_USER_SHAPE_CAPACITY ) ? ( i + 1 ) : RBOX3D_FREELIST_END;
	}
	s_adapter.firstFree = 0;
	s_adapter.allocCount = 0;
	s_adapter.materialOverrideCount = 0;
	s_adapter.selectedBodyId = r3_nullBodyId;
	s_adapter.selectedShapeId = r3_nullShapeId;
	s_adapter.transparentDynamic = false;
	s_adapter.transparentKinematic = false;
	s_adapter.alphaBodyId = r3_nullBodyId;
	s_adapter.bodyAlpha = 1.0f;

	s_adapter.hasViewBounds = false;
	s_adapter.lastCompoundAppended = 0;
	s_adapter.lastCompoundTotal = 0;

	s_adapter.guiDraw = r3DefaultDebugDraw();
	s_adapter.guiDraw.drawShapes = true;
}

void ResetAdapterPool( void )
{
	// Release GPU mesh refs still held by live geom shapes, then rebuild the
	// free list from scratch. Mirrors InitAdapter's pool setup. The O(capacity)
	// sweep is cheap and guarantees a clean slate even if a shape leaked a ref.
	for ( int i = 0; i < RBOX3D_USER_SHAPE_CAPACITY; ++i )
	{
		DebugShape* us = &s_adapter.pool[i];
		if ( us->kind == ReBox3dUS_Hull || us->kind == ReBox3dUS_Mesh || us->kind == ReBox3dUS_HeightField )
		{
			ReleaseMeshReference( us->geom.handle );
		}
		else if ( us->kind == ReBox3dUS_Compound )
		{
			// A scene switch can sweep the pool before the destroy callback fires,
			// so free the child map here too.
			free( us->compound.childMap );
			us->compound.childMap = NULL;
		}
		us->kind = ReBox3dUS_Free;
		us->nextFree = ( i + 1 < RBOX3D_USER_SHAPE_CAPACITY ) ? ( i + 1 ) : RBOX3D_FREELIST_END;
	}
	s_adapter.firstFree = 0;
	s_adapter.allocCount = 0;

	s_adapter.materialOverrideCount = 0;
	s_adapter.selectedBodyId = r3_nullBodyId;
	s_adapter.selectedShapeId = r3_nullShapeId;
	s_adapter.transparentDynamic = false;
	s_adapter.transparentKinematic = false;
	s_adapter.alphaBodyId = r3_nullBodyId;
	s_adapter.bodyAlpha = 1.0f;

	s_adapter.hasViewBounds = false;
	s_adapter.lastCompoundAppended = 0;
	s_adapter.lastCompoundTotal = 0;
}

r3DebugDraw* GetGuiDraw( void )
{
	return &s_adapter.guiDraw;
}

void ApplyGuiFlags( r3DebugDraw* out )
{
	assert( out != NULL );
	out->forceScale = s_adapter.guiDraw.forceScale;
	out->jointScale = s_adapter.guiDraw.jointScale;
	out->drawShapes = s_adapter.guiDraw.drawShapes;
	out->drawJoints = s_adapter.guiDraw.drawJoints;
	out->drawJointExtras = s_adapter.guiDraw.drawJointExtras;
	out->drawBounds = s_adapter.guiDraw.drawBounds;
	out->drawMass = s_adapter.guiDraw.drawMass;
	out->drawSleep = s_adapter.guiDraw.drawSleep;
	out->drawBodyNames = s_adapter.guiDraw.drawBodyNames;
	out->drawContacts = s_adapter.guiDraw.drawContacts;
	out->drawAnchorA = s_adapter.guiDraw.drawAnchorA;
	out->drawGraphColors = s_adapter.guiDraw.drawGraphColors;
	out->drawContactFeatures = s_adapter.guiDraw.drawContactFeatures;
	out->drawContactNormals = s_adapter.guiDraw.drawContactNormals;
	out->drawContactForces = s_adapter.guiDraw.drawContactForces;
	out->drawIslands = s_adapter.guiDraw.drawIslands;
}

void SetTransparentDynamic( bool enabled )
{
	s_adapter.transparentDynamic = enabled;
}

void SetTransparentKinematic( bool enabled )
{
	s_adapter.transparentKinematic = enabled;
}

void SetBodyAlpha( r3BodyId bodyId, float alpha )
{
	s_adapter.alphaBodyId = bodyId;
	s_adapter.bodyAlpha = alpha;
}

void SetViewBounds( r3AABB bounds )
{
	s_adapter.viewBounds = bounds;
	s_adapter.hasViewBounds = true;

	// Called once per frame ahead of the draw walk, so clear the child tally here.
	s_adapter.lastCompoundAppended = 0;
	s_adapter.lastCompoundTotal = 0;
}

int GetLastCompoundDrawStats( int* outTotal )
{
	if ( outTotal != NULL )
	{
		*outTotal = s_adapter.lastCompoundTotal;
	}
	return s_adapter.lastCompoundAppended;
}

void SetGroundShape( r3ShapeId shapeId )
{
	if ( r3Shape_IsValid( shapeId ) == false )
	{
		return;
	}

	r3Shape_SetName( shapeId, RBOX3D_GROUND_SHAPE_NAME );
}

void SetShapeMaterial( r3ShapeId shapeId, Vec4 color, float metallic, float roughness )
{
	for ( int i = 0; i < s_adapter.materialOverrideCount; ++i )
	{
		if ( R3_ID_EQUALS( s_adapter.materialOverrides[i].shapeId, shapeId ) )
		{
			s_adapter.materialOverrides[i].color = color;
			s_adapter.materialOverrides[i].metallic = metallic;
			s_adapter.materialOverrides[i].roughness = roughness;
			return;
		}
	}

	if ( s_adapter.materialOverrideCount >= RBOX3D_MATERIAL_OVERRIDE_CAPACITY )
	{
		return;
	}

	int index = s_adapter.materialOverrideCount++;
	s_adapter.materialOverrides[index].shapeId = shapeId;
	s_adapter.materialOverrides[index].color = color;
	s_adapter.materialOverrides[index].metallic = metallic;
	s_adapter.materialOverrides[index].roughness = roughness;
}

int GetDebugShapeCount( void )
{
	return s_adapter.allocCount;
}

void SetSelectedBody( r3BodyId bodyId )
{
	s_adapter.selectedBodyId = r3Body_IsValid( bodyId ) ? bodyId : r3_nullBodyId;
	s_adapter.selectedShapeId = r3_nullShapeId;
}

void SetSelectedShape( r3ShapeId shapeId )
{
	s_adapter.selectedShapeId = r3Shape_IsValid( shapeId ) ? shapeId : r3_nullShapeId;
	s_adapter.selectedBodyId = r3_nullBodyId;
}

void ClearSelection( void )
{
	s_adapter.selectedBodyId = r3_nullBodyId;
	s_adapter.selectedShapeId = r3_nullShapeId;
}

r3BodyId GetSelectedBody( void )
{
	return s_adapter.selectedBodyId;
}

bool IsBodySelected( r3BodyId bodyId )
{
	if ( R3_IS_NULL( s_adapter.selectedBodyId ) )
	{
		return false;
	}

	return R3_ID_EQUALS( s_adapter.selectedBodyId, bodyId );
}

static bool IsShapeSelected( r3ShapeId shapeId )
{
	if ( R3_IS_NULL( s_adapter.selectedShapeId ) )
	{
		return false;
	}

	return R3_ID_EQUALS( s_adapter.selectedShapeId, shapeId );
}

static HighlightKind ResolveHighlightKind( r3BodyId bodyId, r3ShapeId shapeId )
{
	return ( IsShapeSelected( shapeId ) || IsBodySelected( bodyId ) ) ? HIGHLIGHT_KIND_SELECT : HIGHLIGHT_KIND_NONE;
}

static int AllocDebugShape( void )
{
	if ( s_adapter.firstFree == RBOX3D_FREELIST_END )
	{
		return -1;
	}
	const int index = s_adapter.firstFree;
	s_adapter.firstFree = s_adapter.pool[index].nextFree;
	s_adapter.allocCount += 1;
	return index;
}

static void FreeDebugShape( int index )
{
	assert( index >= 0 && index < RBOX3D_USER_SHAPE_CAPACITY );

	// A sample switch cleans the pool twice: ResetAdapterPool sweeps it, then
	// r3DestroyWorld fires the destroy callback per shape. Relinking a slot
	// that is already free loops the free list, and a later alloc then hands
	// one slot to two shapes so the second overwrites the first.
	if ( s_adapter.pool[index].kind == ReBox3dUS_Free )
	{
		return;
	}

	s_adapter.pool[index].kind = ReBox3dUS_Free;
	s_adapter.pool[index].nextFree = s_adapter.firstFree;
	s_adapter.firstFree = index;
	s_adapter.allocCount -= 1;
}

// Color + transform helpers

// r3HexColor is the SVG palette as 0xRRGGBB hex literals, sRGB-encoded,
// like every CSS/SVG color.

// sRGB values used directly as linear albedo for overlays and in world text
static Vec4 HexColorToVec4( r3HexColor color )
{
	const uint32_t v = (uint32_t)color;
	const float r = (float)( ( v >> 16 ) & 0xFFu ) * ( 1.0f / 255.0f );
	const float g = (float)( ( v >> 8 ) & 0xFFu ) * ( 1.0f / 255.0f );
	const float b = (float)( v & 0xFFu ) * ( 1.0f / 255.0f );
	return MakeVec4( r, g, b, 1.0f );
}

static Vec4 HexColorAToVec4( r3HexColor color, float alpha )
{
	const uint32_t v = (uint32_t)color;
	const float r = (float)( ( v >> 16 ) & 0xFFu ) * ( 1.0f / 255.0f );
	const float g = (float)( ( v >> 8 ) & 0xFFu ) * ( 1.0f / 255.0f );
	const float b = (float)( v & 0xFFu ) * ( 1.0f / 255.0f );
	return MakeVec4( r, g, b, alpha );
}

// sRGB EOTF, the standard piecewise curve (IEC 61966-2-1), one channel.
static float SRGBToLinear( float c )
{
	return ( c <= 0.04045f ) ? ( c * ( 1.0f / 12.92f ) ) : powf( ( c + 0.055f ) * ( 1.0f / 1.055f ), 2.4f );
}

// sRGB 0xRRGGBB -> linear RGBA. Alpha carries no transfer function. Used
// for lit shape base colors, see the hexColorToVec4 note above.
static Vec4 HexColorToLinear( r3HexColor color )
{
	const Vec4 s = HexColorToVec4( color );
	return MakeVec4( SRGBToLinear( s.x ), SRGBToLinear( s.y ), SRGBToLinear( s.z ), s.w );
}

// Get a capsule transform to represent axial spin
static r3Transform GetCapsuleLocalFrame( r3Vec3 c1, r3Vec3 c2, float* outHalfLength )
{
	r3Vec3 d = r3Sub( c2, c1 );
	float length = r3Length( d );
	*outHalfLength = 0.5f * length;

	r3Transform t;
	t.q = r3Quat_identity;
	if ( length > 1.0e-6f )
	{
		r3Vec3 axis = r3MulSV( 1.0f / length, d );

		// For rendering, the capsule axis is along x
		t.q = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisX, axis );
	}
	t.p = r3Lerp( c1, c2, 0.5f );
	return t;
}

static void RefreshMaterialFromOverride( DebugShape* us )
{
	us->hasMaterial = false;
	for ( int i = 0; i < s_adapter.materialOverrideCount; ++i )
	{
		if ( R3_ID_EQUALS( s_adapter.materialOverrides[i].shapeId, us->shapeId ) )
		{
			us->hasMaterial = true;
			us->color = s_adapter.materialOverrides[i].color;
			us->metallic = s_adapter.materialOverrides[i].metallic;
			us->roughness = s_adapter.materialOverrides[i].roughness;
			return;
		}
	}
}

static void PopulateCommonFields( DebugShape* us, const r3DebugShape* debugShape )
{
	const r3BodyId bodyId = r3Shape_GetBody( debugShape->shapeId );
	us->bodyType = r3Body_GetType( bodyId );
	us->isGround = strcmp( r3Shape_GetName( debugShape->shapeId ), RBOX3D_GROUND_SHAPE_NAME ) == 0;
	us->shapeId = debugShape->shapeId;
	us->bodyId = bodyId;
	RefreshMaterialFromOverride( us );
}

// Resolve one compound child into its own pool slot, mirroring the top-level
// create path. Hull and mesh children take a mesh reference released on destroy.
// Common fields are inherited from the parent so material and highlight stay
// keyed to the compound's single shape. Returns the pool index, or -1 if the
// pool is full or the geometry could not be registered.
static int CreateCompoundChild( const r3ChildShape* child, const DebugShape* parent )
{
	const bool needsHandle = ( child->type == r3_hullShape || child->type == r3_meshShape );
	MeshHandle handle = InvalidMeshHandle();
	if ( child->type == r3_hullShape )
	{
		handle = FindOrAddHull( child->hull );
	}
	else if ( child->type == r3_meshShape )
	{
		handle = FindOrAddMesh( child->mesh.data );
	}
	if ( needsHandle && !IsMeshHandleValid( handle ) )
	{
		return -1;
	}

	const int index = AllocDebugShape();
	if ( index < 0 )
	{
		if ( needsHandle )
		{
			ReleaseMeshReference( handle );
		}
		return -1;
	}

	DebugShape* us = &s_adapter.pool[index];
	us->bodyType = parent->bodyType;
	us->isGround = parent->isGround;
	us->shapeId = parent->shapeId;
	us->bodyId = parent->bodyId;
	us->hasMaterial = parent->hasMaterial;
	us->color = parent->color;
	us->metallic = parent->metallic;
	us->roughness = parent->roughness;

	switch ( child->type )
	{
		case r3_sphereShape:
			us->kind = ReBox3dUS_Sphere;
			us->sphere.center = child->sphere.center;
			us->sphere.radius = child->sphere.radius;
			break;
		case r3_capsuleShape:
			us->kind = ReBox3dUS_Capsule;
			us->capsule.localFrame =
				GetCapsuleLocalFrame( child->capsule.center1, child->capsule.center2, &us->capsule.halfLength );
			us->capsule.radius = child->capsule.radius;
			break;
		case r3_hullShape:
			us->kind = ReBox3dUS_Hull;
			us->geom.handle = handle;
			us->geom.scale = r3Vec3_one;
			break;
		case r3_meshShape:
			us->kind = ReBox3dUS_Mesh;
			us->geom.handle = handle;
			us->geom.scale = (r3Vec3){ child->mesh.scale.x, child->mesh.scale.y, child->mesh.scale.z };
			break;
		default:
			assert( false );
			break;
	}

	us->childTransform = child->transform;
	us->nextChild = -1;
	return index;
}

static void* AdapterCreateDebugShape( const r3DebugShape* debugShape, void* context )
{
	(void)context;
	assert( debugShape != NULL );

	if ( debugShape->type == r3_sphereShape )
	{
		int index = AllocDebugShape();
		if ( index < 0 )
		{
			return NULL; // pool exhausted, ReBox3d treats NULL as "skip draw"
		}
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_Sphere;
		PopulateCommonFields( us, debugShape );
		us->sphere.center = debugShape->sphere->center;
		us->sphere.radius = debugShape->sphere->radius;
		return us;
	}

	if ( debugShape->type == r3_capsuleShape )
	{
		int index = AllocDebugShape();
		if ( index < 0 )
		{
			return NULL;
		}
		const r3Capsule* cap = debugShape->capsule;
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_Capsule;
		PopulateCommonFields( us, debugShape );
		us->capsule.localFrame = GetCapsuleLocalFrame( cap->center1, cap->center2, &us->capsule.halfLength );
		us->capsule.radius = cap->radius;
		return us;
	}

	if ( debugShape->type == r3_hullShape )
	{
		const r3HullData* hull = debugShape->hull;
		MeshHandle handle = FindOrAddHull( hull );
		if ( !IsMeshHandleValid( handle ) )
		{
			return NULL;
		}
		int index = AllocDebugShape();
		if ( index < 0 )
		{
			ReleaseMeshReference( handle );
			return NULL;
		}
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_Hull;
		PopulateCommonFields( us, debugShape );
		us->geom.handle = handle;
		us->geom.scale = r3Vec3_one;
		return us;
	}

	if ( debugShape->type == r3_meshShape )
	{
		const r3Mesh* mesh = debugShape->mesh;
		MeshHandle handle = FindOrAddMesh( mesh->data );
		if ( !IsMeshHandleValid( handle ) )
		{
			return NULL;
		}
		int index = AllocDebugShape();
		if ( index < 0 )
		{
			ReleaseMeshReference( handle );
			return NULL;
		}
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_Mesh;
		PopulateCommonFields( us, debugShape );
		us->geom.handle = handle;
		us->geom.scale = (r3Vec3){ mesh->scale.x, mesh->scale.y, mesh->scale.z };
		return us;
	}

	if ( debugShape->type == r3_heightShape )
	{
		const r3HeightFieldData* hf = debugShape->heightField;
		const MeshHandle handle = FindOrAddHeightField( hf );
		if ( !IsMeshHandleValid( handle ) )
		{
			return NULL;
		}
		const int index = AllocDebugShape();
		if ( index < 0 )
		{
			ReleaseMeshReference( handle );
			return NULL;
		}
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_HeightField;
		PopulateCommonFields( us, debugShape );
		us->geom.handle = handle;
		us->geom.scale = r3Vec3_one;
		return us;
	}

	if ( debugShape->type == r3_compoundShape )
	{
		const int index = AllocDebugShape();
		if ( index < 0 )
		{
			return NULL;
		}
		DebugShape* us = &s_adapter.pool[index];
		us->kind = ReBox3dUS_Compound;
		PopulateCommonFields( us, debugShape );

		// Flatten the children once. The fixed pool never relocates, so the
		// parent pointer stays valid while children are allocated.
		const r3CompoundData* compound = debugShape->compound;
		const int total = compound->capsuleCount + compound->hullCount + compound->meshCount + compound->sphereCount;

		// Keep the source data for the cull query and map each tree child index to
		// its pool slot. A NULL map falls back to walking every child.
		us->compound.firstChild = -1;
		us->compound.data = compound;
		us->compound.childMapCount = total;
		us->compound.childMap = ( total > 0 ) ? (int*)malloc( (size_t)total * sizeof( int ) ) : NULL;
		if ( us->compound.childMap != NULL )
		{
			for ( int i = 0; i < total; ++i )
			{
				us->compound.childMap[i] = -1;
			}
		}

		int prev = -1;
		for ( int i = 0; i < total; ++i )
		{
			r3ChildShape child = r3GetCompoundChild( compound, i );
			const int childIndex = CreateCompoundChild( &child, us );
			if ( childIndex < 0 )
			{
				continue; // skip a child we couldn't register, keep the rest
			}
			if ( us->compound.childMap != NULL )
			{
				us->compound.childMap[i] = childIndex;
			}
			if ( prev < 0 )
			{
				us->compound.firstChild = childIndex;
			}
			else
			{
				s_adapter.pool[prev].nextChild = childIndex;
			}
			prev = childIndex;
		}
		return us;
	}

	// Unknown shape type. Return NULL so ReBox3d skips drawing it.
	return NULL;
}

static void DestroyDebugShape( void* userShape, void* context )
{
	(void)context;
	if ( userShape == NULL )
	{
		return;
	}
	DebugShape* us = (DebugShape*)userShape;

	if ( us->kind == ReBox3dUS_Compound )
	{
		int ci = us->compound.firstChild;
		while ( ci != -1 )
		{
			DebugShape* child = &s_adapter.pool[ci];
			const int next = child->nextChild;
			if ( child->kind == ReBox3dUS_Hull || child->kind == ReBox3dUS_Mesh || child->kind == ReBox3dUS_HeightField )
			{
				ReleaseMeshReference( child->geom.handle );
			}
			FreeDebugShape( ci );
			ci = next;
		}
		free( us->compound.childMap );
		us->compound.childMap = NULL;
	}
	else if ( us->kind == ReBox3dUS_Hull || us->kind == ReBox3dUS_Mesh || us->kind == ReBox3dUS_HeightField )
	{
		ReleaseMeshReference( us->geom.handle );
	}

	const int index = (int)( us - s_adapter.pool );
	FreeDebugShape( index );
}

// RBOX3D_GROUND_GRID_CELL_SIZE lives in the header so the host can wrap the draw
// origin to the same grid period.

// Alpha applied to non-static shapes when rebox3dAdapterSetTransparentDynamic is on.
#define RBOX3D_TRANSPARENT_ALPHA 0.5f

// Emit one resolved primitive at baseTransform. The per-kind offset (sphere
// center, capsule frame) layers on top of baseTransform, so the same path
// serves a top-level shape (base = body transform) and a compound child
// (base = body transform composed with the child transform).
static void AppendResolvedShape( const DebugShape* us, r3Transform baseTransform, Vec4 c, float metallic, float roughness,
								 TransparentShadowCast shadowCast, HighlightKind hk )
{
	if ( us->kind == ReBox3dUS_Sphere )
	{
		r3Transform transform = { r3TransformPoint( baseTransform, us->sphere.center ), baseTransform.q };
		AppendSphere( transform, us->sphere.radius, c, metallic, roughness, shadowCast );
		if ( hk != HIGHLIGHT_KIND_NONE )
		{
			AppendHighlightSphere( transform, us->sphere.radius, hk );
		}
	}
	else if ( us->kind == ReBox3dUS_Capsule )
	{
		r3Transform transform = r3MulTransforms( baseTransform, us->capsule.localFrame );
		AppendCapsule( transform, us->capsule.halfLength, us->capsule.radius, c, metallic, roughness, shadowCast );
		if ( hk != HIGHLIGHT_KIND_NONE )
		{
			AppendHighlightCapsule( transform, us->capsule.halfLength, us->capsule.radius, hk );
		}
	}
	else if ( us->kind == ReBox3dUS_Hull || us->kind == ReBox3dUS_Mesh || us->kind == ReBox3dUS_HeightField )
	{
		MeshMaterialMode mode = us->isGround ? MESH_MATERIAL_MODE_GROUND_GRID : MESH_MATERIAL_MODE_SOLID;
		float cell = us->isGround ? RBOX3D_GROUND_GRID_CELL_SIZE : 0.0f;
		AppendMesh( us->geom.handle, baseTransform, us->geom.scale, c, metallic, roughness, mode, cell, shadowCast );
		if ( hk != HIGHLIGHT_KIND_NONE )
		{
			AppendHighlightGeometry( us->geom.handle, baseTransform, us->geom.scale, hk );
		}
	}
}

// Context for the compound cull query. Carries the resolved material and the
// body relative transform so each visited child appends exactly as the full
// walk would.
typedef struct
{
	const DebugShape* parent;
	r3Transform shapeRelative;
	Vec4 color;
	float metallic;
	float roughness;
	TransparentShadowCast shadowCast;
	HighlightKind hk;
	int appended;
} CompoundCullContext;

// The compound tree stores child indices. Remap to the pool slot the flatten
// pass assigned, then append the child under the body transform.
static bool CompoundCullCallback( const r3CompoundData* compound, int childIndex, void* context )
{
	(void)compound;
	CompoundCullContext* ctx = (CompoundCullContext*)context;
	if ( childIndex < 0 || childIndex >= ctx->parent->compound.childMapCount )
	{
		return true;
	}
	const int slot = ctx->parent->compound.childMap[childIndex];
	if ( slot < 0 )
	{
		return true; // child could not be registered at create
	}
	const DebugShape* child = &s_adapter.pool[slot];
	r3Transform base = r3MulTransforms( ctx->shapeRelative, child->childTransform );
	AppendResolvedShape( child, base, ctx->color, ctx->metallic, ctx->roughness, ctx->shadowCast, ctx->hk );
	ctx->appended += 1;
	return true;
}

static void DrawShape( void* userShape, r3WorldTransform shapeTransform, r3HexColor color, void* context )
{
	(void)context;
	if ( userShape == NULL )
	{
		return;
	}

	// Shift the world transform into the camera relative frame the primitives render in
	r3Transform shapeRelative = r3ToRelativeTransform( shapeTransform, GetDrawOrigin() );

	DebugShape* us = (DebugShape*)userShape;

	RefreshMaterialFromOverride( us );

	Vec4 c;
	float metallic;
	float roughness;
	if ( us->hasMaterial )
	{
		c = us->color;
		metallic = us->metallic;
		roughness = us->roughness;
	}
	else
	{
		c = HexColorToLinear( color );

		// State-driven preset rides in the color high byte. Default falls back to
		// the per-bodyType material.
		r3DebugMaterial preset = (r3DebugMaterial)( ( (uint32_t)color >> 24 ) & 0xFFu );
		if ( preset > r3_debugMaterialDefault && preset <= r3_debugMaterialMetallic )
		{
			metallic = kDebugMaterialMetallic[preset];
			roughness = kDebugMaterialRoughness[preset];
		}
		else
		{
			int type = (int)us->bodyType;
			metallic = ( type >= 0 && type < 3 ) ? kBodyTypeMetallic[type] : 0.0f;
			roughness = ( type >= 0 && type < 3 ) ? kBodyTypeRoughness[type] : 0.5f;
		}
	}

	if ( s_adapter.transparentDynamic && us->bodyType == r3_dynamicBody )
	{
		c.w = RBOX3D_TRANSPARENT_ALPHA;
	}

	if ( s_adapter.bodyAlpha < 1.0f && R3_ID_EQUALS( us->bodyId, s_adapter.alphaBodyId ) )
	{
		c.w = r3MinFloat( c.w, s_adapter.bodyAlpha );
	}

	if ( s_adapter.transparentKinematic && us->bodyType == r3_kinematicBody )
	{
		c.w = RBOX3D_TRANSPARENT_ALPHA;
	}

	TransparentShadowCast shadowCast = TRANSPARENT_SHADOW_NONE;

	// Resolve selection state once. A selected shape outlines alone, a selected
	// body outlines all its shapes, compound children included.
	HighlightKind hk = ResolveHighlightKind( us->bodyId, us->shapeId );

	if ( us->kind == ReBox3dUS_Compound )
	{
		bool cull = s_adapter.hasViewBounds && us->compound.data != NULL && us->compound.childMap != NULL;

		r3AABB viewRel = s_adapter.viewBounds;
		if ( cull )
		{
			// Shift the view box into the draw origin frame the primitives render in.
			r3Pos origin = GetDrawOrigin();
			viewRel.lowerBound = r3SubPos( r3ToPos( s_adapter.viewBounds.lowerBound ), origin );
			viewRel.upperBound = r3SubPos( r3ToPos( s_adapter.viewBounds.upperBound ), origin );

			// If the whole compound sits inside the view the query returns every child,
			// so walking the list is cheaper. Both boxes are in the draw origin frame.
			r3AABB rootRel = r3AABB_Transform( shapeRelative, us->compound.data->bounds );
			if ( r3AABB_Contains( viewRel, rootRel ) )
			{
				cull = false;
			}
		}

		if ( cull )
		{
			// Rotate the view box into compound local space to query the child tree.
			r3AABB localCull = r3AABB_Transform( r3InvertTransform( shapeRelative ), viewRel );

			CompoundCullContext ctx = { us, shapeRelative, c, metallic, roughness, shadowCast, hk, 0 };
			r3QueryCompound( us->compound.data, localCull, CompoundCullCallback, &ctx );

			s_adapter.lastCompoundAppended += ctx.appended;
			s_adapter.lastCompoundTotal += us->compound.childMapCount;
		}
		else
		{
			for ( int ci = us->compound.firstChild; ci != -1; ci = s_adapter.pool[ci].nextChild )
			{
				r3Transform base = r3MulTransforms( shapeRelative, s_adapter.pool[ci].childTransform );
				AppendResolvedShape( &s_adapter.pool[ci], base, c, metallic, roughness, shadowCast, hk );
			}
			s_adapter.lastCompoundAppended += us->compound.childMapCount;
			s_adapter.lastCompoundTotal += us->compound.childMapCount;
		}
	}
	else
	{
		AppendResolvedShape( us, shapeRelative, c, metallic, roughness, shadowCast, hk );
	}
}

#define RBOX3D_LINE_THICKNESS_PX 2.5f
#define RBOX3D_TRANSFORM_LENGTH ( 0.25f * r3GetLengthUnitsPerMeter() )

static void DrawSegmentFcn( r3Pos p1, r3Pos p2, r3HexColor color, void* context )
{
	(void)context;
	r3Pos o = GetDrawOrigin();
	OverlayAppendLine( r3SubPos( p1, o ), r3SubPos( p2, o ), HexColorToVec4( color ), RBOX3D_LINE_THICKNESS_PX,
					   OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
}

static void DrawTransformFcn( r3WorldTransform transform, void* context )
{
	(void)context;
	r3Transform local = r3ToRelativeTransform( transform, GetDrawOrigin() );
	r3Vec3 origin = local.p;
	r3Matrix3 basis = r3MakeMatrixFromQuat( local.q );
	float L = RBOX3D_TRANSFORM_LENGTH;
	Vec4 red = MakeVec4( 1.0f, 0.0f, 0.0f, 1.0f );
	Vec4 green = MakeVec4( 0.0f, 1.0f, 0.0f, 1.0f );
	Vec4 blue = MakeVec4( 0.0f, 0.0f, 1.0f, 1.0f );
	OverlayAppendLine( origin, r3MulAdd( origin, L, basis.cx ), red, RBOX3D_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS,
					   OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( origin, r3MulAdd( origin, L, basis.cy ), green, RBOX3D_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS,
					   OVERLAY_OCCLUSION_HIDE );
	OverlayAppendLine( origin, r3MulAdd( origin, L, basis.cz ), blue, RBOX3D_LINE_THICKNESS_PX, OVERLAY_THICKNESS_PIXELS,
					   OVERLAY_OCCLUSION_HIDE );
}

static void DrawPointFcn( r3Pos p, float size, r3HexColor color, void* context )
{
	(void)context;
	OverlayAppendPoint( r3SubPos( p, GetDrawOrigin() ), HexColorToVec4( color ), size, OVERLAY_THICKNESS_PIXELS,
						OVERLAY_OCCLUSION_HIDE );
}

static void DrawSphereFcn( r3Pos p, float radius, r3HexColor color, float alpha, void* context )
{
	(void)context;
	DrawSphereEx( (r3WorldTransform){ p, r3Quat_identity }, radius, HexColorAToVec4( color, alpha ), DEFAULT_METALLIC,
				  DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_NONE );
}

static void DrawCapsuleFcn( r3Pos p1, r3Pos p2, float radius, r3HexColor color, float alpha, void* context )
{
	(void)context;

	r3Vec3 e = r3SubPos(p2, p1);
	float length = r3Length( e );
	if (length < FLT_EPSILON)
	{
		DrawSphereEx( (r3WorldTransform){ p1, r3Quat_identity }, radius, HexColorAToVec4( color, alpha ), DEFAULT_METALLIC,
					  DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_NONE );
		return;
	}

	r3Vec3 en = r3MulSV( 1.0f / length, e );
	r3WorldTransform transform;
	transform.p = r3OffsetPos( p1, r3MulSV( 0.5f, e ));
	transform.q = r3ComputeQuatBetweenUnitVectors( r3Vec3_axisX, en );

	DrawCapsuleEx( transform, 0.5f * length, radius, HexColorAToVec4( color, alpha ), DEFAULT_METALLIC,
				  DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_NONE );
}

static void DrawBoundsFcn( r3AABB aabb, r3HexColor color, void* context )
{
	(void)context;

	// The fat AABB is float world space, difference against the origin in double before the corners demote
	r3Pos origin = GetDrawOrigin();
	r3Vec3 lower = r3SubPos( r3ToPos( aabb.lowerBound ), origin );
	r3Vec3 upper = r3SubPos( r3ToPos( aabb.upperBound ), origin );
	Vec4 c = HexColorToVec4( color );

	r3Vec3 c000 = { lower.x, lower.y, lower.z };
	r3Vec3 c100 = { upper.x, lower.y, lower.z };
	r3Vec3 c010 = { lower.x, upper.y, lower.z };
	r3Vec3 c110 = { upper.x, upper.y, lower.z };
	r3Vec3 c001 = { lower.x, lower.y, upper.z };
	r3Vec3 c101 = { upper.x, lower.y, upper.z };
	r3Vec3 c011 = { lower.x, upper.y, upper.z };
	r3Vec3 c111 = { upper.x, upper.y, upper.z };

	float th = RBOX3D_LINE_THICKNESS_PX;
	OverlayThicknessUnit u = OVERLAY_THICKNESS_PIXELS;
	OverlayOcclusionMode o = OVERLAY_OCCLUSION_HIDE;

	// Bottom face
	OverlayAppendLine( c000, c100, c, th, u, o );
	OverlayAppendLine( c100, c101, c, th, u, o );
	OverlayAppendLine( c101, c001, c, th, u, o );
	OverlayAppendLine( c001, c000, c, th, u, o );

	// Top face
	OverlayAppendLine( c010, c110, c, th, u, o );
	OverlayAppendLine( c110, c111, c, th, u, o );
	OverlayAppendLine( c111, c011, c, th, u, o );
	OverlayAppendLine( c011, c010, c, th, u, o );

	// Vertical edges
	OverlayAppendLine( c000, c010, c, th, u, o );
	OverlayAppendLine( c100, c110, c, th, u, o );
	OverlayAppendLine( c101, c111, c, th, u, o );
	OverlayAppendLine( c001, c011, c, th, u, o );
}

// Oriented box: 8 corners are transform * (+/-ex, +/-ey, +/-ez). 12 edges
// connect adjacent corners along each axis.
static void DrawBoxFcn( r3Vec3 extents, r3WorldTransform transform, r3HexColor color, void* context )
{
	(void)context;
	Vec4 c = HexColorToVec4( color );

	// Shift into the camera relative frame, then transform the local corners
	r3Transform local = r3ToRelativeTransform( transform, GetDrawOrigin() );

	// Local-space corners (8 = 2^3 sign combinations along each axis).
	float signs[2] = { -1.0f, 1.0f };
	r3Vec3 corners[8];
	for ( int xi = 0; xi < 2; ++xi )
	{
		for ( int yi = 0; yi < 2; ++yi )
		{
			for ( int zi = 0; zi < 2; ++zi )
			{
				float lx = signs[xi] * extents.x;
				float ly = signs[yi] * extents.y;
				float lz = signs[zi] * extents.z;
				corners[( xi << 2 ) | ( yi << 1 ) | zi] = r3TransformPoint( local, (r3Vec3){ lx, ly, lz } );
			}
		}
	}

	// Edges: bit-pattern walk where each edge connects two corner indices
	// that differ in exactly one axis bit.
	int edges[12][2] = {
		{ 0, 4 }, { 4, 5 }, { 5, 1 }, { 1, 0 }, // bottom face (yi = 0)
		{ 2, 6 }, { 6, 7 }, { 7, 3 }, { 3, 2 }, // top face (yi = 1)
		{ 0, 2 }, { 4, 6 }, { 5, 7 }, { 1, 3 }, // verticals (yi differs)
	};

	float th = RBOX3D_LINE_THICKNESS_PX;
	OverlayThicknessUnit u = OVERLAY_THICKNESS_PIXELS;
	OverlayOcclusionMode o = OVERLAY_OCCLUSION_HIDE;

	for ( int i = 0; i < 12; ++i )
	{
		OverlayAppendLine( corners[edges[i][0]], corners[edges[i][1]], c, th, u, o );
	}
}

static void DrawStringFcn( r3Pos p, const char* s, r3HexColor color, void* context )
{
	(void)context;
	if ( s == NULL )
	{
		return;
	}
	DrawString( r3SubPos( p, GetDrawOrigin() ), HexColorToVec4( color ), s );
}

void AttachToWorldDef( r3WorldDef* def )
{
	assert( def != NULL );
	def->createDebugShape = AdapterCreateDebugShape;
	def->destroyDebugShape = DestroyDebugShape;
	def->userDebugShapeContext = NULL;
}

void MakeDebugDraw( r3DebugDraw* out )
{
	assert( out != NULL );

	*out = r3DefaultDebugDraw();

	out->DrawShapeFcn = DrawShape;
	out->DrawSegmentFcn = DrawSegmentFcn;
	out->DrawTransformFcn = DrawTransformFcn;
	out->DrawPointFcn = DrawPointFcn;
	out->DrawSphereFcn = DrawSphereFcn;
	out->DrawCapsuleFcn = DrawCapsuleFcn;
	out->DrawBoundsFcn = DrawBoundsFcn;
	out->DrawBoxFcn = DrawBoxFcn;
	out->DrawStringFcn = DrawStringFcn;

	// No context needed because globals are used
	out->context = NULL;
}
