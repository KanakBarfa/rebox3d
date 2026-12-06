// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "gfx/debug_adapter.h"
#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "sample.h"
#include "utils.h"

#include "rebox3d/rebox3d.h"

#include <imgui.h>

class RayCurtain : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new RayCurtain( context );
	}

	explicit RayCurtain( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 20.0f, r3Pos_zero );
		}

		r3BoxHull box = r3MakeBoxHull( 0.6f, 0.6f, 0.6f );

		m_mesh = r3CreateTorusMesh( 10, 12, 0.65f, 0.35f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		bodyDef.position = { -6.0f, 3.0f, 0.0f };
		bodyDef.angularVelocity = { 0.8f, 0.4f, 0.8f };
		r3BodyId sphereBody = r3CreateBody( m_worldId, &bodyDef );
		r3Sphere sphere = { r3Vec3_zero, 0.9f };
		r3CreateSphereShape( sphereBody, &shapeDef, &sphere );

		bodyDef.position = { -2.0f, 3.0f, 0.0f };
		bodyDef.angularVelocity = { 0.8f, 0.4f, 0.8f };
		r3BodyId capsuleBody = r3CreateBody( m_worldId, &bodyDef );
		r3Capsule capsule = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.8f };
		r3CreateCapsuleShape( capsuleBody, &shapeDef, &capsule );

		bodyDef.position = { 2.0f, 3.0f, 0.0f };
		bodyDef.angularVelocity = { 0.8f, 0.4f, 0.8f };
		r3BodyId hullBody = r3CreateBody( m_worldId, &bodyDef );
		r3CreateHullShape( hullBody, &shapeDef, &box.base );

		bodyDef.position = { 6.0f, 3.0f, 0.0f };
		bodyDef.angularVelocity = { 0.8f, 0.4f, 0.8f };
		r3BodyId meshBody = r3CreateBody( m_worldId, &bodyDef );
		r3CreateMeshShape( meshBody, &shapeDef, m_mesh, r3Vec3_one );

		m_absSpeed = 0.015f;
		m_offset = 2.0f;
		m_speed = -m_absSpeed;
	}

	~RayCurtain() override
	{
		r3DestroyMesh( m_mesh );
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisX ), MakeColor( r3_colorRed ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisY ), MakeColor( r3_colorGreen ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisZ ), MakeColor( r3_colorBlue ) );

		for ( float x = -8.0f; x <= 8.0f; x += 0.1f )
		{
			r3Pos rayOrigin = { x, 8.0f, m_offset };
			r3Pos rayEnd = { x, 0.0f, m_offset };
			r3Vec3 rayTranslation = r3SubPos( rayEnd, rayOrigin );

			r3RayResult result = r3World_CastRayClosest( m_worldId, rayOrigin, rayTranslation, r3DefaultQueryFilter() );
			if ( result.hit )
			{
				DrawLine( result.point, r3OffsetPos( result.point, 0.5f * result.normal ), MakeColor( r3_colorGreen ) );
			}

			DrawPoint( rayOrigin, 4.0f, MakeColor( r3_colorGreen ) );
			DrawPoint( r3OffsetPos( rayOrigin, rayTranslation ), 4.0f, MakeColor( r3_colorRed ) );
			DrawLine( rayOrigin, r3OffsetPos( rayOrigin, rayTranslation ), MakeColor( r3_colorYellow ) );
		}

		if ( m_offset > 2.0f )
		{
			m_speed = -m_absSpeed;
		}
		else if ( m_offset < -2.0f )
		{
			m_speed = m_absSpeed;
		}

		if ( m_context->pause == false )
		{
			m_offset += m_speed;
		}
	}

	float m_offset;
	float m_absSpeed;
	float m_speed;
	r3MeshData* m_mesh;
};

static int sampleRayCurtain = RegisterSample( "Collision", "Ray Curtain", RayCurtain::Create );

// Context for ray cast callbacks. Do what you want with this.
struct CastContext
{
	r3Pos points[3];
	r3Vec3 normals[3];
	float fractions[3];
	uint64_t materialIds[3];
	int triangleIndices[3];
	int childIndices[3];
	int count;
	bool initialOverlap;
};

// This callback finds the closest hit. This is the most common callback used in games.
static float RayCastClosestCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t materialId,
									 int triangleIndex, int childIndex, void* context )
{
	CastContext* rayContext = (CastContext*)context;

	// Check for initial overlap
	if ( rayContext->initialOverlap == false && fraction == 0.0f )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	// Ignore a specific shape. Also ignore initial overlap.
	intptr_t ignoreFlag = intptr_t( r3Shape_GetUserData( shapeId ) );
	if ( ignoreFlag == 1 )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	rayContext->points[0] = point;
	rayContext->normals[0] = normal;
	rayContext->fractions[0] = fraction;
	rayContext->materialIds[0] = materialId;
	rayContext->triangleIndices[0] = triangleIndex;
	rayContext->childIndices[0] = childIndex;
	rayContext->count = 1;

	// By returning the current fraction, we instruct the calling code to clip the ray and
	// continue the ray-cast to the next shape. WARNING: do not assume that shapes
	// are reported in order. However, by clipping, we can always get the closest shape.
	return fraction;
}

// This callback finds any hit. For this type of query we are usually just checking for obstruction,
// so the hit data is not relevant.
// NOTE: shape hits are not ordered, so this may not return the closest hit
static float RayCastAnyCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t materialId,
								 int triangleIndex, int childIndex, void* context )
{
	CastContext* rayContext = (CastContext*)context;

	// Check for initial overlap
	if ( rayContext->initialOverlap == false && fraction == 0.0f )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	intptr_t ignoreFlag = intptr_t( r3Shape_GetUserData( shapeId ) );
	if ( ignoreFlag == 1 )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	rayContext->points[0] = point;
	rayContext->normals[0] = normal;
	rayContext->fractions[0] = fraction;
	rayContext->materialIds[0] = materialId;
	rayContext->triangleIndices[0] = triangleIndex;
	rayContext->childIndices[0] = childIndex;
	rayContext->count = 1;

	// At this point we have a hit, so we know the ray is obstructed.
	// By returning 0, we instruct the calling code to terminate the ray-cast.
	return 0.0f;
}

// This ray cast collects multiple hits along the ray.
// The shapes are not necessary reported in order, so we might not capture
// the closest shape.
// NOTE: shape hits are not ordered, so this may return hits in any order. This means that
// if you limit the number of results, you may discard the closest hit. You can see this
// behavior in the sample.
static float RayCastMultipleCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t materialId,
									  int triangleIndex, int childIndex, void* context )
{
	CastContext* rayContext = (CastContext*)context;

	// Check for initial overlap
	if ( rayContext->initialOverlap == false && fraction == 0.0f )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	intptr_t ignoreFlag = intptr_t( r3Shape_GetUserData( shapeId ) );
	if ( ignoreFlag == 1 )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	int count = rayContext->count;
	assert( count < 3 );

	rayContext->points[count] = point;
	rayContext->normals[count] = normal;
	rayContext->fractions[count] = fraction;
	rayContext->materialIds[count] = materialId;
	rayContext->triangleIndices[count] = triangleIndex;
	rayContext->childIndices[count] = childIndex;
	rayContext->count = count + 1;

	if ( rayContext->count == 3 )
	{
		// At this point the buffer is full.
		// By returning 0, we instruct the calling code to terminate the ray-cast.
		return 0.0f;
	}

	// By returning 1, we instruct the caller to continue without clipping the ray.
	return 1.0f;
}

// This ray cast collects multiple hits along the ray and sorts them.
static float RayCastSortedCallback( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction, uint64_t materialId,
									int triangleIndex, int childIndex, void* context )
{
	CastContext* rayContext = (CastContext*)context;

	// Check for initial overlap
	if ( rayContext->initialOverlap == false && fraction == 0.0f )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	intptr_t ignoreFlag = intptr_t( r3Shape_GetUserData( shapeId ) );
	if ( ignoreFlag == 1 )
	{
		// By returning -1, we instruct the calling code to ignore this shape and
		// continue the ray-cast to the next shape.
		return -1.0f;
	}

	int count = rayContext->count;
	assert( count <= 3 );

	int index = 3;
	while ( fraction < rayContext->fractions[index - 1] )
	{
		index -= 1;

		if ( index == 0 )
		{
			break;
		}
	}

	if ( index == 3 )
	{
		// not closer, continue but tell the caller not to consider fractions further than the largest fraction acquired
		// this only happens once the buffer is full
		assert( rayContext->count == 3 );
		assert( rayContext->fractions[2] <= 1.0f );
		return rayContext->fractions[2];
	}

	for ( int j = 2; j > index; --j )
	{
		rayContext->points[j] = rayContext->points[j - 1];
		rayContext->normals[j] = rayContext->normals[j - 1];
		rayContext->fractions[j] = rayContext->fractions[j - 1];
		rayContext->materialIds[j] = rayContext->materialIds[j - 1];
		rayContext->triangleIndices[j] = rayContext->triangleIndices[j - 1];
		rayContext->childIndices[j] = rayContext->childIndices[j - 1];
	}

	rayContext->points[index] = point;
	rayContext->normals[index] = normal;
	rayContext->fractions[index] = fraction;
	rayContext->materialIds[index] = materialId;
	rayContext->triangleIndices[index] = triangleIndex;
	rayContext->childIndices[index] = childIndex;
	rayContext->count = count < 3 ? count + 1 : 3;

	if ( rayContext->count == 3 )
	{
		return rayContext->fractions[2];
	}

	// By returning 1, we instruct the caller to continue without clipping the ray.
	return 1.0f;
}

class CastWorld : public Sample
{
public:
	enum
	{
		e_any = 0,
		e_closest = 1,
		e_multiple = 2,
		e_sorted = 3
	};

	enum
	{
		e_rayCast = 0,
		e_sphereCast = 1,
		e_capsuleCast = 2,
		e_boxCast = 3
	};

	enum
	{
		e_maxCount = 64
	};

	explicit CastWorld( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 20.0f, r3Pos_zero );
		}

		m_sphere = { r3Vec3_zero, 0.9f };
		m_capsule = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.8f };
		m_box = r3MakeBoxHull( 0.6f, 0.6f, 0.6f );
		m_mesh = r3CreateTorusMesh( 10, 12, 0.65f, 0.35f );

		m_heightField = r3CreateWave( 10, 10, 0.5f * r3Vec3_one, 0.03f, 0.09f, false );

		m_bodyIndex = 0;

		for ( int i = 0; i < e_maxCount; ++i )
		{
			m_bodies[i] = {};
		}

		m_mode = e_closest;

		m_castType = e_rayCast;
		m_castRadius = 0.5f;

		m_origin = { -20.0f, 10.0f, 0.0f };
		m_translation = { 20.0f, 10.0f, 0.0f };

		m_castContext = {};
		m_initialOverlap = false;
	}

	~CastWorld() override
	{
		r3DestroyMesh( m_mesh );
		r3DestroyHeightField( m_heightField );
	}

	void CreateShapes( r3ShapeType shapeType, int count )
	{
		r3ShapeDef shapeDef = r3DefaultShapeDef();
		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.gravityScale = 0.0f;

		for ( int i = 0; i < count; ++i )
		{
			if ( R3_IS_NULL( m_bodies[m_bodyIndex] ) == false )
			{
				r3DestroyBody( m_bodies[m_bodyIndex] );
				m_bodies[m_bodyIndex] = r3_nullBodyId;
			}

			if ( m_bodyIndex % 3 == 0 )
			{
				bodyDef.type = r3_kinematicBody;
			}
			else if ( m_bodyIndex % 2 == 0 )
			{
				bodyDef.type = r3_dynamicBody;
			}
			else
			{
				bodyDef.type = r3_staticBody;
			}

			// Heightfield must be a static body
			if ( shapeType == r3_heightShape )
			{
				bodyDef.type = r3_staticBody;
			}

			bodyDef.position = r3OffsetPos( r3Pos_zero, RandomVec3Uniform( -20.0f, 20.0f ) );

			r3Vec3 axis = RandomVec3Uniform( -1.0f, 1.0f );
			axis = r3Normalize( axis );
			float angle = RandomFloatRange( -R3_PI, R3_PI );
			bodyDef.rotation = r3MakeQuatFromAxisAngle( axis, angle );

			r3BodyId bodyId = r3CreateBody( m_worldId, &bodyDef );

			int flag = ( m_bodyIndex & m_ignoreBase ) == m_ignoreBase ? 1 : 0;
			shapeDef.userData = (void*)(intptr_t)flag;

			switch ( shapeType )
			{
				case r3_sphereShape:
					shapeDef.baseMaterial.userMaterialId = 11;
					r3CreateSphereShape( bodyId, &shapeDef, &m_sphere );
					break;

				case r3_capsuleShape:
					shapeDef.baseMaterial.userMaterialId = 22;
					r3CreateCapsuleShape( bodyId, &shapeDef, &m_capsule );
					break;

				case r3_hullShape:
					shapeDef.baseMaterial.userMaterialId = 33;
					r3CreateHullShape( bodyId, &shapeDef, &m_box.base );
					break;

				case r3_meshShape:
					shapeDef.baseMaterial.userMaterialId = 44;
					r3CreateMeshShape( bodyId, &shapeDef, m_mesh, { 4.0f, 3.0f, -2.0f } );
					break;

				case r3_heightShape:
				{
					shapeDef.baseMaterial.userMaterialId = 55;
					r3SurfaceMaterial materials[3] = {
						{
							.userMaterialId = 111,
						},
						{
							.userMaterialId = 222,
						},
						{
							.userMaterialId = 333,
						},
					};
					shapeDef.materials = materials;
					shapeDef.materialCount = 3;

					r3CreateHeightFieldShape( bodyId, &shapeDef, m_heightField );
				}
				break;

				default:
					assert( false );
					break;
			}

			m_bodies[m_bodyIndex] = bodyId;

			m_bodyIndex = ( m_bodyIndex + 1 ) % e_maxCount;
		}
	}

	void DestroyBody()
	{
		for ( int i = 0; i < e_maxCount; ++i )
		{
			if ( R3_IS_NULL( m_bodies[i] ) == false )
			{
				r3DestroyBody( m_bodies[i] );
				m_bodies[i] = r3_nullBodyId;
				return;
			}
		}
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 && modifiers == MOD_CTRL )
		{
			PickRay pickRay = m_camera->BuildPickRay( p.x, p.y );
			m_origin = pickRay.origin;
			m_translation = 100.0f * r3Normalize( pickRay.translation );
		}
	}

	bool DrawControls() override
	{
		const char* castTypes[] = { "Ray", "Sphere", "Capsule", "Box" };
		if ( ImGui::Combo( "Cast Type", &m_castType, castTypes, IM_ARRAYSIZE( castTypes ) ) )
		{
		}

		if ( m_castType != e_rayCast && m_castType != e_boxCast )
		{
			ImGui::SliderFloat( "Radius", &m_castRadius, 0.1f, 2.0f, "%.1f" );
		}

		const char* modes[] = { "Any", "Closest", "Multiple", "Sorted" };
		if ( ImGui::Combo( "Mode", &m_mode, modes, IM_ARRAYSIZE( modes ) ) )
		{
		}

		ImGui::Checkbox( "Initial Overlap", &m_initialOverlap );

		if ( ImGui::Button( "Spheres" ) )
		{
			CreateShapes( r3_sphereShape, 10 );
		}

		if ( ImGui::Button( "Capsules" ) )
		{
			CreateShapes( r3_capsuleShape, 10 );
		}

		if ( ImGui::Button( "Hulls" ) )
		{
			CreateShapes( r3_hullShape, 10 );
		}

		if ( ImGui::Button( "Meshes" ) )
		{
			CreateShapes( r3_meshShape, 1 );
		}

		if ( ImGui::Button( "Height Field" ) )
		{
			CreateShapes( r3_heightShape, 1 );
		}

		if ( ImGui::Button( "Destroy Shape" ) )
		{
			DestroyBody();
		}

		return true;
	}

	void Step() override
	{
		Sample::Step();

		r3HexColor color1 = r3_colorOrange;
		r3HexColor color2 = r3_colorAqua;
		r3HexColor green = r3_colorGreen;
		r3HexColor gray = r3_colorGray;

		r3CastResultFcn* functions[] = { RayCastAnyCallback, RayCastClosestCallback, RayCastMultipleCallback,
										 RayCastSortedCallback };
		r3CastResultFcn* modeFcn = functions[m_mode];

		m_castContext = {};
		m_castContext.initialOverlap = m_initialOverlap;

		// Must initialize fractions for sorting
		m_castContext.fractions[0] = FLT_MAX;
		m_castContext.fractions[1] = FLT_MAX;
		m_castContext.fractions[2] = FLT_MAX;

		r3Sphere sphere = { r3Vec3_zero, m_castRadius };
		r3Capsule capsule = { r3Vec3_zero, r3Vec3{ 0.0f, 1.0f, 0.0f }, m_castRadius };
		r3BoxHull box = {};

		r3Vec3 pointBuffer[2];

		r3ShapeProxy proxy = {};

		switch ( m_castType )
		{
			case e_rayCast:
				proxy.count = 0;
				break;

			case e_sphereCast:
				proxy.count = 1;
				proxy.radius = m_castRadius;
				proxy.points = &sphere.center;
				break;

			case e_capsuleCast:
				proxy.count = 2;
				proxy.radius = m_castRadius;
				pointBuffer[0] = capsule.center1;
				pointBuffer[1] = capsule.center2;
				proxy.points = pointBuffer;
				break;

			case e_boxCast:
			{
				r3Vec3 extent = { m_castRadius, 0.5f * m_castRadius, 0.25f * m_castRadius };
				r3Transform boxXf = { r3Vec3_zero, r3Quat_identity };
				box = r3MakeTransformedBoxHull( extent.x, extent.y, extent.z, boxXf );
				proxy.points = box.boxPoints;
				proxy.count = box.base.vertexCount;
			}
			break;

			default:
				assert( false );
				break;
		}

		r3QueryFilter filter = r3DefaultQueryFilter();
		filter.name = "cast_world";
		if ( m_castType == e_rayCast )
		{
			r3World_CastRay( m_worldId, m_origin, m_translation, filter, modeFcn, &m_castContext );
		}
		else
		{
			r3World_CastShape( m_worldId, m_origin, &proxy, m_translation, filter, modeFcn, &m_castContext );
		}

		if ( m_castContext.count > 0 )
		{
			assert( m_castContext.count <= 3 );
			r3HexColor colors[3] = { r3_colorRed, r3_colorGreen, r3_colorBlue };
			DrawLine( m_origin, r3OffsetPos( m_origin, m_translation ), MakeColor( color2 ) );

			for ( int i = 0; i < m_castContext.count; ++i )
			{
				r3Pos point = m_castContext.points[i];
				r3Vec3 normal = m_castContext.normals[i];
				DrawPoint( point, 10.0f, MakeColor( colors[i] ) );
				r3Pos head = r3OffsetPos( point, 0.5f * normal );

				r3WorldTransform transform = { m_origin + m_castContext.fractions[i] * m_translation, r3Quat_identity };

				if ( m_castType == e_rayCast )
				{
					DrawLine( point, head, MakeColor( colors[i] ) );
				}
				else if ( m_castType == e_sphereCast )
				{
					DrawLine( point, head, MakeColor( color1 ) );
					// DrawWireSphere( transform, &sphere, 32, MakeColorAlpha( colors[i], 0.5f ) );
					DrawSolidSphere( transform, sphere, MakeColorAlpha( colors[i], 0.5f ) );
				}
				else if ( m_castType == e_capsuleCast )
				{
					DrawLine( point, head, MakeColor( color1 ) );
					DrawSolidCapsule( transform, capsule, MakeColor( colors[i] ) );
				}
				else if ( m_castType == e_boxCast )
				{
					DrawLine( point, head, MakeColor( color1 ) );
					DrawHull( transform, &box.base, MakeColor( colors[i] ) );
				}
			}
		}
		else
		{
			DrawLine( m_origin, r3OffsetPos( m_origin, m_translation ), MakeColor( color2 ) );

			r3WorldTransform transform = { m_origin + m_translation, r3Quat_identity };

			if ( m_castType == e_sphereCast )
			{
				DrawSolidSphere( transform, sphere, MakeColor( gray ) );
			}
			else if ( m_castType == e_capsuleCast )
			{
				DrawSolidCapsule( transform, capsule, MakeColor( gray ) );
			}
			else if ( m_castType == e_boxCast )
			{
				DrawHull( transform, &box.base, MakeColor( gray ) );
			}
		}

		DrawPoint( m_origin, 10.0f, MakeColor( green ) );

		DrawTextLine( "Ctrl + left mouse to cast through cursor" );
		DrawTextLine( "Shapes drawn in yellow boxes are ignored by the ray" );

		// Outline the bodies the cast ignores
		for ( int i = 0; i < m_maxCount; ++i )
		{
			if ( ( i & m_ignoreBase ) == m_ignoreBase && R3_IS_NULL( m_bodies[i] ) == false )
			{
				r3AABB bounds = r3Body_ComputeAABB( m_bodies[i] );
				DrawBounds( bounds, 0.0f, MakeColor( r3_colorYellow ) );
			}
		}

		switch ( m_mode )
		{
			case e_any:
				DrawTextLine( "Cast mode: any - check for obstruction - unsorted" );
				break;

			case e_closest:
				DrawTextLine( "Cast mode: closest - find closest shape along the cast" );
				break;

			case e_multiple:
				DrawTextLine( "Cast mode: multiple - gather multiple shapes - unsorted" );
				break;

			case e_sorted:
				DrawTextLine( "Cast mode: sorted - gather multiple shapes sorted by closeness" );
				break;

			default:
				assert( false );
				break;
		}

		for ( int i = 0; i < m_castContext.count; ++i )
		{
			DrawTextLine( "material = %d, triangle = %d", (int)m_castContext.materialIds[i], m_castContext.triangleIndices[i] );
		}

		DrawGroundGrid( 10 );
		DrawAxes( r3WorldTransform_identity, 1.0f );
	}

	static Sample* Create( SampleContext* context )
	{
		return new CastWorld( context );
	}

	static constexpr int m_maxCount = 64;
	static constexpr int m_ignoreBase = 0x7;

	r3Capsule m_capsule;
	r3Sphere m_sphere;
	r3BoxHull m_box;
	r3MeshData* m_mesh;
	r3HeightFieldData* m_heightField;

	r3BodyId m_bodies[m_maxCount];
	int m_bodyIndex;
	int m_mode;
	int m_castType;
	float m_castRadius;
	bool m_initialOverlap;

	r3Pos m_origin;
	r3Vec3 m_translation;

	CastContext m_castContext;
};

static int sampleCastWorld = RegisterSample( "Collision", "Cast World", CastWorld::Create );

class MeshScale : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new MeshScale( context );
	}

	explicit MeshScale( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 45.0f, 30.0f, 20.0f, r3Pos_zero );
		}

		m_mesh = r3CreateBoxMesh( { 0.0f, 0.0f, 0.0f }, { 0.5f, 0.5f, 0.5f }, true );
		m_scale = { 1.0f, 1.0f, 1.0f };

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		m_meshBodyId = r3CreateBody( m_worldId, &bodyDef );
		m_meshShapeId = r3CreateMeshShape( m_meshBodyId, &shapeDef, m_mesh, m_scale );
		m_start = { -2.0f, 0.0f, 0.0f };
		m_sphereCast = true;
	}

	~MeshScale() override
	{
		r3DestroyMesh( m_mesh );
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		r3Vec3 scale = m_scale;
		bool changed = false;
		changed = changed || ImGui::SliderFloat( "Scale X", &scale.x, -2.0f, 2.0f, "%.1f" );
		changed = changed || ImGui::SliderFloat( "Scale Y", &scale.y, -2.0f, 2.0f, "%.1f" );
		changed = changed || ImGui::SliderFloat( "Scale Z", &scale.z, -2.0f, 2.0f, "%.1f" );

		if ( changed )
		{
			m_scale = scale;
			r3Shape_SetMesh( m_meshShapeId, m_mesh, m_scale );
		}

		r3Vec3 delta = r3SubPos( m_start, r3Pos_zero );
		ImGui::SliderFloat( "Start Y", &delta.y, -2.0f, 2.0f, "%.1f" );
		ImGui::SliderFloat( "Start Z", &delta.z, -2.0f, 2.0f, "%.1f" );
		m_start = r3OffsetPos( r3Pos_zero, delta );

		ImGui::Checkbox( "sphere Cast", &m_sphereCast );

		return true;
	}

	void Step() override
	{
		r3Pos rayOrigin = m_start;
		r3Vec3 rayTranslation = { 4.0f, 0.0f, 0.0f };

		DrawPoint( rayOrigin, 8.0f, MakeColor( r3_colorGreen ) );
		DrawPoint( r3OffsetPos( rayOrigin, rayTranslation ), 8.0f, MakeColor( r3_colorRed ) );
		DrawLine( rayOrigin, r3OffsetPos( rayOrigin, rayTranslation ), MakeColor( r3_colorWhite ) );

		if ( m_sphereCast )
		{
			r3Sphere sphere = { r3Vec3_zero, 0.25f };

			CastContext context = {};
			r3ShapeProxy proxy = { &sphere.center, 1, sphere.radius };
			r3World_CastShape( m_worldId, m_start, &proxy, rayTranslation, r3DefaultQueryFilter(), RayCastClosestCallback,
							   &context );

			if ( context.count > 0 )
			{
				r3WorldTransform transform = r3MakeWorldTransform( { context.fractions[0] * rayTranslation, r3Quat_identity } );
				DrawSolidSphere( transform, sphere, MakeColor( r3_colorYellow ) );

				r3Pos point = context.points[0];
				DrawLine( point, r3OffsetPos( point, 0.5f * context.normals[0] ), MakeColor( r3_colorGreen ) );
				DrawPoint( point, 5.0f, MakeColor( r3_colorYellow ) );
			}
			else
			{
				r3WorldTransform transform = r3MakeWorldTransform( { rayTranslation, r3Quat_identity } );
				DrawSolidSphere( transform, sphere, MakeColor( r3_colorGray ) );
			}
		}
		else
		{
			r3RayResult result = r3World_CastRayClosest( m_worldId, rayOrigin, rayTranslation, r3DefaultQueryFilter() );
			if ( result.hit )
			{
				DrawLine( result.point, r3OffsetPos( result.point, 0.5f * result.normal ), MakeColor( r3_colorGreen ) );
				DrawPoint( result.point, 5.0f, MakeColor( r3_colorYellow ) );
			}
		}
	}

	r3Vec3 m_scale;
	r3MeshData* m_mesh;
	r3BodyId m_meshBodyId;
	r3ShapeId m_meshShapeId;
	r3Pos m_start;
	bool m_sphereCast;
};

static int sampleMeshScale = RegisterSample( "Collision", "Mesh Scale", MeshScale::Create );

class ShapeCast : public Sample
{
public:
	explicit ShapeCast( SampleContext* context )
		: Sample( context )
	{
		m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );

		r3BoxHull box = r3MakeBoxHull( 0.6f, 0.6f, 0.6f );
		m_mesh = r3CreateTorusMesh( 10, 12, 0.65f, 0.35f );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		for ( int index = 0; index < 3; ++index )
		{
			bodyDef.position = { -6.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.5f * R3_PI );
			r3BodyId sphereBody = r3CreateBody( m_worldId, &bodyDef );
			r3Sphere sphere = { r3Vec3_zero, 0.9f };
			r3CreateSphereShape( sphereBody, &shapeDef, &sphere );

			bodyDef.position = { -2.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI );
			r3BodyId capsuleBody = r3CreateBody( m_worldId, &bodyDef );
			r3Capsule capsule = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.7f };
			r3CreateCapsuleShape( capsuleBody, &shapeDef, &capsule );

			bodyDef.position = { 2.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI );
			r3BodyId hullBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( hullBody, &shapeDef, &box.base );

			bodyDef.position = { 6.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.5f * R3_PI );
			r3BodyId meshBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateMeshShape( meshBody, &shapeDef, m_mesh, r3Vec3_one );

			// todo add height field
		}

		m_baseX = 0;
		m_baseY = 0;
		m_castOffset = {};
		m_trackingX = false;
		m_trackingY = false;
		m_initialOverlap = false;
	}

	~ShapeCast() override
	{
		r3DestroyMesh( m_mesh );
	}

	void CastSpheres() const
	{
		for ( int castIndex = 0; castIndex < 4; ++castIndex )
		{
			// World space sweep
			r3Sphere sphere = { r3Vec3_zero, 0.3f };
			r3Vec3 offset = r3Vec3{ -6.0f + 4.0f * castIndex, 3.0f, -5.0f } + m_castOffset;
			sphere.center += offset;
			r3Vec3 translation = 10.0f * r3Vec3_axisZ;
			r3ShapeProxy proxy = { &sphere.center, 1, sphere.radius };

			CastContext context = {};
			context.initialOverlap = m_initialOverlap;

			r3World_CastShape( m_worldId, r3Pos_zero, &proxy, translation, r3DefaultQueryFilter(), RayCastClosestCallback,
							   &context );

			DrawSolidSphere( r3WorldTransform_identity, sphere, MakeColor( r3_colorGreen ) );

			if ( context.count > 0 )
			{
				r3Pos point = context.points[0];
				r3Vec3 normal = context.normals[0];
				float fraction = context.fractions[0];

				// final position with overlap resolution
				DrawSolidSphere( r3MakeWorldTransform( { fraction * translation, r3Quat_identity } ), sphere,
								 MakeColor( r3_colorRed ) );

				DrawPoint( point, 2.0f, MakeColor( r3_colorRed ) );
				DrawLine( point, r3OffsetPos( point, 0.2f * normal ), MakeColor( r3_colorYellow ) );
			}
			else
			{
				DrawSolidSphere( r3MakeWorldTransform( { translation, r3Quat_identity } ), sphere, MakeColor( r3_colorGray ) );
			}
		}
	}

	void CastCapsules() const
	{
		for ( int castIndex = 0; castIndex < 4; ++castIndex )
		{
			r3Capsule capsule = { { -0.2f, -0.2f, -0.2f }, { 0.2f, 0.2f, 0.2f }, 0.2f };
			r3Vec3 offset = r3Vec3{ -6.0f + 4.0f * castIndex, 5.0f, -5.0f } + m_castOffset;
			capsule.center1 += offset;
			capsule.center2 += offset;
			r3Vec3 translation = 10.0f * r3Vec3_axisZ;
			r3ShapeProxy proxy = { &capsule.center1, 2, capsule.radius };

			CastContext context = {};
			context.initialOverlap = m_initialOverlap;

			r3World_CastShape( m_worldId, r3Pos_zero, &proxy, translation, r3DefaultQueryFilter(), RayCastClosestCallback,
							   &context );

			DrawSolidCapsule( r3WorldTransform_identity, capsule, MakeColor( r3_colorGreen ) );

			if ( context.count > 0 )
			{
				r3Pos point = context.points[0];
				r3Vec3 normal = context.normals[0];
				float fraction = context.fractions[0];

				DrawSolidCapsule( r3MakeWorldTransform( { fraction * translation, r3Quat_identity } ), capsule,
								  MakeColor( r3_colorRed ) );

				DrawPoint( point, 2.0f, MakeColor( r3_colorRed ) );
				DrawLine( point, r3OffsetPos( point, 0.2f * normal ), MakeColor( r3_colorYellow ) );
			}
			else
			{
				DrawSolidCapsule( r3MakeWorldTransform( { translation, r3Quat_identity } ), capsule, MakeColor( r3_colorGray ) );
			}
		}
	}

	void CastHulls() const
	{
		for ( int castIndex = 0; castIndex < 4; ++castIndex )
		{
			r3Vec3 offset = r3Vec3{ -6.0f + 4.0f * castIndex, 7.0f, -5.0f } + m_castOffset;
			r3Quat qx = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.25f * R3_PI );
			r3Quat qy = r3MakeQuatFromAxisAngle( r3Vec3_axisY, 0.25f * R3_PI );
			r3Quat qz = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI );

			r3Quat q = r3MulQuat( qx, r3MulQuat( qy, qz ) );

			r3Transform transform = { offset, q };

			r3BoxHull box = r3MakeTransformedBoxHull( 0.3f, 0.3f, 0.3f, transform );

			r3Vec3 translation = 10.0f * r3Vec3_axisZ;
			r3ShapeProxy proxy = { box.boxPoints, box.base.vertexCount, 0.0f };

			CastContext context = {};
			context.initialOverlap = m_initialOverlap;

			r3World_CastShape( m_worldId, r3Pos_zero, &proxy, translation, r3DefaultQueryFilter(), RayCastClosestCallback,
							   &context );

			DrawHull( r3WorldTransform_identity, &box.base, MakeColor( r3_colorGreen ) );

			if ( context.count > 0 )
			{
				r3Pos point = context.points[0];
				r3Vec3 normal = context.normals[0];
				float fraction = context.fractions[0];

				// final position with overlap resolution
				DrawHull( r3MakeWorldTransform( { fraction * translation, r3Quat_identity } ), &box.base,
						  MakeColor( r3_colorRed ) );

				DrawPoint( point, 2.0f, MakeColor( r3_colorRed ) );
				DrawLine( point, r3OffsetPos( point, 0.2f * normal ), MakeColor( r3_colorYellow ) );
			}
			else
			{
				DrawHull( r3MakeWorldTransform( { translation, r3Quat_identity } ), &box.base, MakeColor( r3_colorGray ) );
			}
		}
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		ImGui::Checkbox( "Initial Overlap", &m_initialOverlap );
		return true;
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 )
		{
			if ( modifiers == MOD_SHIFT )
			{
				m_trackingX = true;
				m_baseX = p.x;
			}
			else if ( modifiers == MOD_CTRL )
			{
				m_trackingY = true;
				m_baseY = p.y;
			}
		}
	}

	void MouseUp( r3Vec2 p, int button ) override
	{
		if ( button == 0 )
		{
			m_trackingX = false;
			m_trackingY = false;
		}
	}

	void MouseMove( r3Vec2 p ) override
	{
		if ( m_trackingX )
		{
			m_castOffset.z = 0.05f * ( m_baseX - p.x );
		}

		if ( m_trackingY )
		{
			m_castOffset.y = 0.05f * ( m_baseY - p.y );
		}
	}

	void Step() override
	{
		Sample::Step();

		CastSpheres();
		CastCapsules();
		CastHulls();
		DrawTextLine( "Shift + LMB and drag to shift start position" );

		DrawGroundGrid( 10 );
		DrawAxes( r3WorldTransform_identity, 1.0f );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ShapeCast( context );
	}

	r3MeshData* m_mesh;
	int m_baseX;
	int m_baseY;
	r3Vec3 m_castOffset;
	bool m_trackingX;
	bool m_trackingY;
	bool m_initialOverlap;
};

static int sampleShapeCast = RegisterSample( "Collision", "Shape Cast", ShapeCast::Create );

// Tests shape overlap versus world
class OverlapWorld : public Sample
{
public:
	enum
	{
		BODY_COUNT = 12
	};

	static Sample* Create( SampleContext* context )
	{
		return new OverlapWorld( context );
	}

	explicit OverlapWorld( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{

			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		r3World_SetGravity( m_worldId, r3Vec3_zero );

		m_box = r3MakeBoxHull( 0.6f, 0.6f, 0.6f );
		m_mesh = r3CreateTorusMesh( 10, 12, 0.65f, 0.35f );

		m_heightField = r3CreateWave( 10, 10, 0.2f * r3Vec3_one, 0.03f, 0.09f, false );

		r3BodyDef bodyDef = r3DefaultBodyDef();
		r3ShapeDef shapeDef = r3DefaultShapeDef();

		for ( int index = 0; index < 3; ++index )
		{
			r3BodyType type = r3BodyType( index );

			bodyDef.type = type;
			bodyDef.position = { -6.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.5f * R3_PI );
			r3BodyId sphereBody = r3CreateBody( m_worldId, &bodyDef );
			r3Sphere sphere = { r3Vec3_zero, 0.8f };
			r3CreateSphereShape( sphereBody, &shapeDef, &sphere );

			bodyDef.type = type;
			bodyDef.position = { -3.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI );
			r3BodyId capsuleBody = r3CreateBody( m_worldId, &bodyDef );
			r3Capsule capsule = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.5f };
			r3CreateCapsuleShape( capsuleBody, &shapeDef, &capsule );

			bodyDef.type = type;
			bodyDef.position = { 0.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 0.25f * R3_PI );
			r3BodyId hullBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( hullBody, &shapeDef, &m_box.base );

			bodyDef.type = type;
			bodyDef.position = { 3.0f, 3.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, 0.5f * R3_PI );
			r3BodyId meshBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateMeshShape( meshBody, &shapeDef, m_mesh, { -0.5f, 1.5f, -1.0f } );

			// Height fields only on static bodies
			bodyDef.type = r3_staticBody;
			bodyDef.position = { 5.0f, 2.0f + 2.0f * index, 0.0f };
			bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisX, -0.5f * R3_PI );
			r3BodyId heightBody = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHeightFieldShape( heightBody, &shapeDef, m_heightField );
		}

		m_baseX = 0;
		m_castOffset = 0.0f;
		m_tracking = false;
	}

	~OverlapWorld() override
	{
		r3DestroyHeightField( m_heightField );
		r3DestroyMesh( m_mesh );
	}

	static bool OverlapResultFcn( r3ShapeId shapeId, void* context )
	{
		r3HexColor* color = static_cast<r3HexColor*>( context );
		*color = r3_colorRed;

		// terminate the query
		return false;
	}

	void OverlapSpheres() const
	{
		for ( int i = 0; i < 5; ++i )
		{
			r3Sphere sphere = { { -6.0f + 3.0f * i, 3.0f, -5.0f + m_castOffset }, 0.3f };
			r3ShapeProxy proxy = { &sphere.center, 1, sphere.radius };
			r3HexColor color = r3_colorGreen;
			r3World_OverlapShape( m_worldId, r3Pos_zero, &proxy, r3DefaultQueryFilter(), OverlapResultFcn, &color );
			DrawSolidSphere( r3WorldTransform_identity, sphere, MakeColor( color ) );
		}
	}

	void OverlapCapsules() const
	{

		for ( int i = 0; i < 5; ++i )
		{
			r3Vec3 offset = { -6.0f + 3.0f * i, 5.0f, -5.0f + m_castOffset };
			r3Capsule capsule = { { -0.2f, -0.2f, -0.2f }, { 0.2f, 0.2f, 0.2f }, 0.2f };
			capsule.center1 += offset;
			capsule.center2 += offset;
			r3ShapeProxy proxy = { &capsule.center1, 2, capsule.radius };
			r3HexColor color = r3_colorGreen;
			r3World_OverlapShape( m_worldId, r3Pos_zero, &proxy, r3DefaultQueryFilter(), OverlapResultFcn, &color );
			DrawSolidCapsule( r3WorldTransform_identity, capsule, MakeColor( color ) );
		}
	}

	void OverlapHulls() const
	{
		for ( int i = 0; i < 5; ++i )
		{
			r3Transform transform{ { -6.0f + 3.0f * i, 7.0f, -5.0f + m_castOffset }, r3Quat_identity };
			r3BoxHull box = r3MakeTransformedBoxHull( 0.3f, 0.3f, 0.3f, transform );
			r3ShapeProxy proxy = { box.boxPoints, box.base.vertexCount, 0.0f };
			r3HexColor color = r3_colorGreen;
			r3World_OverlapShape( m_worldId, r3Pos_zero, &proxy, r3DefaultQueryFilter(), OverlapResultFcn, &color );
			DrawHull( r3WorldTransform_identity, &box.base, MakeColor( color ) );
		}
	}

	void MouseDown( r3Vec2 p, int button, int modifiers ) override
	{
		if ( button == 0 )
		{
			if ( modifiers == MOD_SHIFT )
			{
				m_tracking = true;
				m_baseX = p.x;
			}
		}
	}

	void MouseUp( r3Vec2 p, int button ) override
	{
		if ( button == 0 )
		{
			m_tracking = false;
		}
	}

	void MouseMove( r3Vec2 p ) override
	{
		if ( m_tracking )
		{
			m_castOffset = 0.05f * ( m_baseX - p.x );
		}
	}

	void Step() override
	{
		Sample::Step();

		OverlapSpheres();
		OverlapCapsules();
		OverlapHulls();
		DrawTextLine( "Shift + LMB and drag to move shapes" );

		DrawGroundGrid( 10 );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisX ), MakeColor( r3_colorRed ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisY ), MakeColor( r3_colorGreen ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisZ ), MakeColor( r3_colorBlue ) );
	}

	r3BoxHull m_box;
	r3MeshData* m_mesh;
	r3HeightFieldData* m_heightField;
	int m_baseX;
	float m_castOffset;
	bool m_tracking;
};

static int sampleOverlapWorld = RegisterSample( "Collision", "Overlap World", OverlapWorld::Create );

// Casts very long rays at a row of shapes to exercise the far-origin accuracy of the ray cast
// solvers. Each ray sweeps a small cone over time, so an accurate solver traces a smooth loop of
// hit points and normals even when the origin is kilometers away.
class LongRayCast : public Sample
{
public:
	enum
	{
		SHAPE_COUNT = 5,
		TRAIL_COUNT = 180
	};

	static Sample* Create( SampleContext* context )
	{
		return new LongRayCast( context );
	}

	explicit LongRayCast( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -35.0f, 22.0f, 34.0f, { 0.0f, 1.0f, 0.0f } );
		}

		r3World_SetGravity( m_worldId, r3Vec3_zero );

		m_hull = r3CreateRock( 1.0f );
		m_mesh = r3CreateWaveMesh( 8, 8, 0.5f, 0.25f, 0.2f, 0.2f );

		int hfCount = 9;
		r3Vec3 hfScale = 0.5f * r3Vec3_one;
		m_heightField = r3CreateWave( hfCount, hfCount, hfScale, 0.08f, 0.16f, false );

		// Aim each ray at a point above its shape so the cone sweeps the hit across the surface.
		float spacing = 5.0f;
		float aimHeight = 2.5f;
		for ( int i = 0; i < SHAPE_COUNT; ++i )
		{
			float x = ( i - 2 ) * spacing;
			m_targets[i] = { x, aimHeight, 0.0f };
			m_trailNext[i] = 0;
			m_trailCount[i] = 0;
			m_failRate[i] = 0.0f;
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_staticBody;
		// bodyDef.position.y = 1.0f;

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		// Sphere
		bodyDef.position.x = m_targets[0].x;
		{
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3Sphere sphere = { r3Vec3_zero, 1.0f };
			r3CreateSphereShape( body, &shapeDef, &sphere );
		}

		// Capsule along the x-axis
		bodyDef.position.x = m_targets[1].x;
		{
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3Capsule capsule = { { -1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, 0.7f };
			r3CreateCapsuleShape( body, &shapeDef, &capsule );
		}

		// Hull
		bodyDef.position.x = m_targets[2].x;
		{
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHullShape( body, &shapeDef, m_hull );
		}

		// Wave mesh, centered on its origin and facing up
		bodyDef.position.x = m_targets[3].x;
		{
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateMeshShape( body, &shapeDef, m_mesh, r3Vec3_one );
		}

		// Height field grows from a corner, so offset the body to center the patch under the ray
		{
			float extentX = hfScale.x * ( hfCount - 1 );
			float extentZ = hfScale.z * ( hfCount - 1 );
			bodyDef.position = { m_targets[4].x - 0.5f * extentX, 0.0f, -0.5f * extentZ };
			r3BodyId body = r3CreateBody( m_worldId, &bodyDef );
			r3CreateHeightFieldShape( body, &shapeDef, m_heightField );
		}

		m_rayLengthKilometers = 1.0f;
		m_coneAngle = 5.0f;
		m_phase = 0.0f;

		memset( m_trail, 0, sizeof( m_trail ) );
	}

	~LongRayCast() override
	{
		r3DestroyHull( m_hull );
		r3DestroyMesh( m_mesh );
		r3DestroyHeightField( m_heightField );
	}

	bool DrawControls() override
	{
		ImGui::SliderFloat( "Ray Length", &m_rayLengthKilometers, 1.0f, 10000.0f, "%.0f km", ImGuiSliderFlags_Logarithmic );
		ImGui::SliderFloat( "Cone Angle", &m_coneAngle, 0.0f, 12.0f, "%.1f deg" );
		return true;
	}

	void Step() override
	{
		Sample::Step();

		// Advance the cone so it completes one loop per trail buffer.
		m_phase += 2.0f * R3_PI / float( TRAIL_COUNT );
		if ( m_phase > 2.0f * R3_PI )
		{
			m_phase -= 2.0f * R3_PI;
		}

		// Unit direction precessing on a small cone about the up axis.
		float halfAngle = m_coneAngle * ( R3_PI / 180.0f );
		r3Vec3 tilted = r3RotateVector( r3MakeQuatFromAxisAngle( r3Vec3_axisX, halfAngle ), r3Vec3_axisY );
		r3Vec3 coneDir = r3RotateVector( r3MakeQuatFromAxisAngle( r3Vec3_axisY, m_phase ), tilted );

		float reach = 5.0f;
		float farDistance = 1000.0f * m_rayLengthKilometers;
		r3QueryFilter filter = r3DefaultQueryFilter();

		for ( int i = 0; i < SHAPE_COUNT; ++i )
		{
			// The long ray under test and a short ray on the same line. The short ray is near
			// enough to be accurate, so it is the ground truth: if it hits where the long ray
			// misses, the miss is an accuracy failure, not the cone tilting off the shape.
			CastHit truth = CastAlong( m_targets[i], coneDir, 50.0f, reach, filter );
			CastHit cast = CastAlong( m_targets[i], coneDir, farDistance, reach, filter );

			float fail = 0.0f;

			if ( cast.hit )
			{
				// Color the hit by how far it drifts from the ground truth.
				float error = truth.hit ? r3Length( cast.point - truth.point ) : 0.0f;
				r3HexColor color = error < 0.05f ? r3_colorGreen : r3_colorOrange;

				m_trail[i][m_trailNext[i]] = cast.point;
				m_trailNext[i] = ( m_trailNext[i] + 1 ) % TRAIL_COUNT;
				if ( m_trailCount[i] < TRAIL_COUNT )
				{
					m_trailCount[i] += 1;
				}

				DrawLine( r3OffsetPos( cast.point, r3MulSV( 3.0f, coneDir ) ), cast.point, MakeColor( r3_colorAqua ) );
				DrawLine( cast.point, r3OffsetPos( cast.point, r3MulSV( 1.5f, cast.normal ) ), MakeColor( r3_colorYellow ) );
				DrawPoint( cast.point, 8.0f, MakeColor( color ) );
			}
			else if ( truth.hit )
			{
				// Accuracy failure: the line does hit, but single precision lost it at distance.
				// Mark where the hit should have been and slash the empty ray red.
				fail = 1.0f;
				r3Pos expected = truth.point;
				DrawPoint( expected, 14.0f, MakeColor( r3_colorRed ) );
				DrawLine( r3OffsetPos( expected, r3MulSV( 2.0f, coneDir ) ), r3OffsetPos( expected, r3MulSV( -2.0f, coneDir ) ),
						  MakeColor( r3_colorRed ) );
			}
			else
			{
				// Geometric miss: the cone tilted the ray off the shape. Not an accuracy problem.
				r3Pos aim = m_targets[i];
				DrawLine( r3OffsetPos( aim, r3MulSV( 2.0f, coneDir ) ), r3OffsetPos( aim, r3MulSV( -4.0f, coneDir ) ),
						  MakeColorAlpha( r3_colorGray, 0.4f ) );
			}

			m_failRate[i] = 0.95f * m_failRate[i] + 0.05f * fail;

			// Fade the trail from oldest to newest so the loop reads as a path.
			int start = ( m_trailNext[i] - m_trailCount[i] + TRAIL_COUNT ) % TRAIL_COUNT;
			for ( int j = 0; j < m_trailCount[i]; ++j )
			{
				int index = ( start + j ) % TRAIL_COUNT;
				float alpha = float( j + 1 ) / float( m_trailCount[i] );
				DrawPoint( m_trail[i][index], 4.0f, MakeColorAlpha( r3_colorGreen, alpha ) );
			}
		}

		DrawTextLine( "Long ray casts" );
		DrawTextLine( "Origin %.0f km. Green: accurate, Orange: drifting, Red: miss.",
					  m_rayLengthKilometers );
		DrawTextLine( "Failures: sphere %.0f%%  capsule %.0f%%  hull %.0f%%  mesh %.0f%%  hf %.0f%%",
					  100.0f * m_failRate[0], 100.0f * m_failRate[1], 100.0f * m_failRate[2], 100.0f * m_failRate[3],
					  100.0f * m_failRate[4] );
	}

	struct CastHit
	{
		r3Pos point;
		r3Vec3 normal;
		bool hit;
	};

	// Cast a ray that passes through the aim point along a cone direction, starting at the given
	// distance above it. Returns the closest hit.
	CastHit CastAlong( r3Pos aim, r3Vec3 coneDir, float distance, float reach, r3QueryFilter filter ) const
	{
		r3Pos origin = r3OffsetPos( aim, r3MulSV( distance, coneDir ) );
		r3Vec3 translation = r3MulSV( -( distance + reach ), coneDir );

		CastContext context = {};
		context.fractions[0] = FLT_MAX;
		context.fractions[1] = FLT_MAX;
		context.fractions[2] = FLT_MAX;
		r3World_CastRay( m_worldId, origin, translation, filter, RayCastClosestCallback, &context );

		CastHit output = {};
		output.hit = context.count > 0;
		if ( output.hit )
		{
			output.point = context.points[0];
			output.normal = context.normals[0];
		}
		return output;
	}

	r3HullData* m_hull;
	r3MeshData* m_mesh;
	r3HeightFieldData* m_heightField;

	r3Pos m_targets[SHAPE_COUNT];
	r3Pos m_trail[SHAPE_COUNT][TRAIL_COUNT];
	int m_trailNext[SHAPE_COUNT];
	int m_trailCount[SHAPE_COUNT];
	float m_failRate[SHAPE_COUNT];

	float m_rayLengthKilometers;
	float m_coneAngle;
	float m_phase;
};

static int sampleLongRayCast = RegisterSample( "Collision", "Long Ray Cast", LongRayCast::Create );

class InitialOverlap : public Sample
{
public:
	explicit InitialOverlap( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( -140.0f, 10.0f, 10.0f, { 0.0f, 0.0f, 0.0f } );
		}

		int indices[] = { 0, 1, 2, 2, 3, 0 };

		r3Vec3 vertices[] = { { -0.5f, 0.5f, 0.5f }, { -0.5f, 0.5f, -0.5f }, { -0.5f, -0.5f, -0.5f }, { -0.5f, -0.5f, 0.5f } };

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.position = { 0.0f, 0.0f, 0.0f };
		bodyDef.rotation = r3MakeQuatFromAxisAngle( r3Vec3_axisZ, 10.0f * R3_DEG_TO_RAD );
		r3BodyId body = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();
		// m_mesh = r3CreateBoxMesh( { 0.0f, 0.0f, 0.0f }, { 0.5f, 0.5f, 0.5f } );
		r3MeshDef def = {};
		def.triangleCount = 2;
		def.indices = indices;
		def.vertexCount = 4;
		def.vertices = vertices;
		def.materialIndices = nullptr;
		def.useMedianSplit = false;

		m_mesh = r3CreateMesh( &def, nullptr, 0 );
		r3CreateMeshShape( body, &shapeDef, m_mesh, 4.0f * r3Vec3_one );

		m_initialOverlap = true;
	}

	~InitialOverlap() override
	{
		r3DestroyMesh( m_mesh );
	}

	void Render() override
	{
		Sample::Render();

		DrawAxes( r3WorldTransform_identity, 1.0f );
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		ImGui::Checkbox( "initial overlap", &m_initialOverlap );
		return true;
	}

	void Step() override
	{
		Sample::Step();

		r3Vec3 offset = { -2.1f, -0.8f, 0.95f };

		CastContext context = {};
		context.initialOverlap = m_initialOverlap;

		r3Capsule capsule = {
			.center1 = offset,
			.center2 = offset + r3Vec3{ 0.0f, 1.0f, 0.0f },
			.radius = 0.25f,
		};

		// zero length cast
		r3Vec3 translation = { 0.0f, 0.0f, 0.0f };

		r3ShapeProxy proxy = { &capsule.center1, 2, capsule.radius };

		DrawSolidCapsule( r3WorldTransform_identity, capsule, MakeColor( r3_colorGreen ) );

		r3World_CastShape( m_worldId, r3Pos_zero, &proxy, translation, r3DefaultQueryFilter(), RayCastClosestCallback, &context );

		float fraction = context.count > 0 ? context.fractions[0] : 1.0f;
		r3WorldTransform shapeEnd = r3MakeWorldTransform( { fraction * translation, r3Quat_identity } );
		DrawSolidCapsule( shapeEnd, capsule, MakeColor( context.count > 0 ? r3_colorRed : r3_colorGreen ) );

		if ( context.count > 0 )
		{
			r3Pos p = context.points[0];
			r3Vec3 n = context.normals[0];
			DrawLine( p, r3OffsetPos( p, 0.5f * n ), MakeColor( r3_colorAliceBlue ) );
			DrawPoint( p, 8.0f, MakeColor( r3_colorAliceBlue ) );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new InitialOverlap( context );
	}

	r3MeshData* m_mesh;
	bool m_initialOverlap;
};

static int sampleInitialOverlap = RegisterSample( "Collision", "Initial Overlap", InitialOverlap::Create );

// pointA[0] = {0.000000000, 0.000000000, 0.000000000}
// pointA[1] = {0.000000000, -6400.000000000, 0.000000000}
// pointA[2] = {6400.000000000, 0.000000000, 22.609375000}
// pointB[i] = {43616.210937500, -100213.000000000, 132631.812500000}
// pointB[i] = {342231.968750000, 359711.687500000, 132631.812500000}
// radiusB = 40.0f
// xfA = {{0.000000000, 0.000000000, 0.000000000}, {{0.000000000, 0.000000000, 0.000000000}, 1.000000000}
// xfB = {{-115200.000000000, -19200.000000000, -202755.000000000}, {{0.000000000, 0.000000000, 0.000000000}, 1.000000000}
// t = {0.008614914, 0.000000000, 72267.117187500}
// maxFraction = 0.970617533, canEncroach = 0
class ShapeCastDebug : public Sample
{
public:
	explicit ShapeCastDebug( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		// this triggers an assert with scale of 1 and r3_lengthUnitsPerMeter of 100
		float scale = 0.01f;
		m_triangle[0] = scale * r3Vec3{ 0.000000000, 0.000000000, 0.000000000 };
		m_triangle[1] = scale * r3Vec3{ 0.000000000, -6400.000000000, 0.000000000 };
		m_triangle[2] = scale * r3Vec3{ 6400.000000000, 0.000000000, 22.609375000 };

		r3Vec3 origin = m_triangle[0];
		m_triangle[0] = r3Vec3_zero;
		m_triangle[1] -= origin;
		m_triangle[2] -= origin;

		m_points[0] = scale * r3Vec3{ 200.305283, 200.460999, 9.53760529 };
		m_points[1] = scale * r3Vec3{ -200.305283, 200.460999, 9.53760529 };
		m_points[2] = scale * r3Vec3{ -200.305283, -200.460999, 9.53760529 };
		m_points[3] = scale * r3Vec3{ 200.305283, -200.460999, 9.53760529 };
		m_points[4] = scale * r3Vec3{ 200.305283, 200.460999, -9.53760529 };
		m_points[5] = scale * r3Vec3{ -200.305283, 200.460999, -9.53760529 };
		m_points[6] = scale * r3Vec3{ -200.305283, -200.460999, -9.53760529 };
		m_points[7] = scale * r3Vec3{ 200.305283, -200.460999, -9.53760529 };

		m_capsule.center1 = scale * r3Vec3{ 43616.210937500, -100213.000000000, 132631.812500000 };
		m_capsule.center2 = scale * r3Vec3{ 342231.968750000, 359711.687500000, 132631.812500000 };
		m_capsule.radius = scale * 1.0f;

		float length = r3Distance( m_capsule.center1, m_capsule.center2 );
		(void)length;

		m_transform = { scale * r3Vec3{ -115200.000000000, -19200.000000000, -202755.000000000 } - origin,
						{ { 0.00000000, 0.00000000, 0.0f }, 1.0f } };

		m_translation = scale * r3Vec3{ 0.008614914, 0.000000000, 72267.117187500 };

		m_box = r3CreateHull( m_points, 8, 8 );
	}

	~ShapeCastDebug() override
	{
		r3DestroyHull( m_box );
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawAxes( r3WorldTransform_identity, 1.0f );

		r3ShapeCastPairInput input;
		input.proxyA = { m_triangle, 3, 0.0f };
		// input.proxyB = { m_points, 8, 0.0f };
		input.proxyB = { &m_capsule.center1, 2, m_capsule.radius };
		input.transform = m_transform;
		input.translationB = m_translation;
		input.maxFraction = 0.970617533;
		input.canEncroach = false;

		r3CastOutput output = r3ShapeCast( &input );

		DrawTriangle( r3WorldTransform_identity, m_triangle[0], m_triangle[1], m_triangle[2], MakeColor( r3_colorCyan ) );
		// DrawHull( m_scene, m_transform, m_box, r3_colorGreen, false );
		DrawSolidCapsule( r3MakeWorldTransform( m_transform ), m_capsule, MakeColor( r3_colorGreen ) );

		if ( output.hit )
		{
			// final position with overlap resolution
			r3Vec3 shapeEnd = m_transform.p + output.fraction * m_translation;
			// DrawHull( m_scene, { shapeEnd, m_transform.q }, m_box, r3_colorRed, false );
			DrawSolidCapsule( r3MakeWorldTransform( { shapeEnd, m_transform.q } ), m_capsule, MakeColor( r3_colorRed ) );
		}

		r3Vec3 shapeEnd = m_transform.p + m_translation;
		// DrawHull( m_scene, { shapeEnd, m_transform.q }, m_box, r3_colorGray, false );
		DrawSolidCapsule( r3MakeWorldTransform( { shapeEnd, m_transform.q } ), m_capsule, MakeColor( r3_colorGray ) );
	}

	static Sample* Create( SampleContext* context )
	{
		return new ShapeCastDebug( context );
	}

	r3Transform m_transform;
	r3Vec3 m_translation;
	r3Capsule m_capsule;
	r3HullData* m_box;
	r3Vec3 m_points[8];
	r3Vec3 m_triangle[3];
};

static int sampleShapeCastDebug = RegisterSample( "Collision", "Shape Cast Debug", ShapeCastDebug::Create );

// Box resting a few millimeters above a ground box, inside the cast target distance.
// With encroach enabled the box can be cast away from the surface. Without it the
// cast reports an initial overlap and the box is stuck.
class EncroachCast : public Sample
{
public:
	explicit EncroachCast( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 120.0f, 25.0f, 8.0f, { 0.0f, 0.5f, 0.0f } );
		}

		m_ground = r3MakeTransformedBoxHull( 3.0f, 0.25f, 3.0f, { { 0.0f, -0.25f, 0.0f }, r3Quat_identity } );
		m_box = r3MakeBoxHull( 0.5f, 0.5f, 0.5f );
		m_gap = 4.0f;
		m_angle = 0.5f;
		m_distance = 2.0f;
		m_canEncroach = true;
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		ImGui::Checkbox( "Can Encroach", &m_canEncroach );
		ImGui::PushItemWidth( 12.0f * ImGui::GetFontSize() );
		ImGui::SliderFloat( "Gap (mm)", &m_gap, 0.0f, 20.0f, "%.1f" );
		ImGui::SliderFloat( "Angle", &m_angle, -5.0f, 5.0f, "%.1f deg" );
		ImGui::SliderFloat( "Distance", &m_distance, 0.0f, 4.0f, "%.1f" );
		ImGui::PopItemWidth();
		return true;
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 20 );

		r3Transform transform = { { 0.0f, 0.5f + 0.001f * m_gap, 0.0f }, r3Quat_identity };
		float radians = m_angle * R3_DEG_TO_RAD;
		r3Vec3 translation = m_distance * r3Vec3{ cosf( radians ), sinf( radians ), 0.0f };

		r3ShapeCastPairInput input = {};
		input.proxyA = { m_ground.boxPoints, m_ground.base.vertexCount, 0.0f };
		input.proxyB = { m_box.boxPoints, m_box.base.vertexCount, 0.0f };
		input.transform = transform;
		input.translationB = translation;
		input.maxFraction = 1.0f;
		input.canEncroach = m_canEncroach;

		r3CastOutput output = r3ShapeCast( &input );

		DrawHull( r3WorldTransform_identity, &m_ground.base, MakeColor( r3_colorSteelBlue ) );
		DrawHull( r3MakeWorldTransform( transform ), &m_box.base, MakeColor( r3_colorGreen ) );

		float fraction = output.hit ? output.fraction : 1.0f;
		r3Transform end = { transform.p + fraction * translation, transform.q };
		DrawHull( r3MakeWorldTransform( end ), &m_box.base, MakeColor( output.hit ? r3_colorRed : r3_colorGray ) );
		DrawLine( r3ToPos( transform.p ), r3ToPos( transform.p + translation ), MakeColor( r3_colorWhite ) );

		if ( output.hit )
		{
			r3Pos p = r3ToPos( output.point );
			DrawPoint( p, 8.0f, MakeColor( r3_colorRed ) );
			DrawLine( p, r3OffsetPos( p, 0.5f * output.normal ), MakeColor( r3_colorYellow ) );
		}

		DrawTextLine( "hit = %s, fraction = %.3f, iterations = %d", output.hit ? "true" : "false", output.fraction,
					  output.iterations );
		DrawTextLine( "Encroach applies to gaps up to %.2f mm", 1250.0f * R3_LINEAR_SLOP );
	}

	static Sample* Create( SampleContext* context )
	{
		return new EncroachCast( context );
	}

	r3BoxHull m_ground;
	r3BoxHull m_box;
	float m_gap;
	float m_angle;
	float m_distance;
	bool m_canEncroach;
};

static int sampleEncroachCast = RegisterSample( "Collision", "Encroach Cast", EncroachCast::Create );

class DistanceDebug : public Sample
{
public:
	explicit DistanceDebug( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		// this triggers an assert with scale of 1 and r3_lengthUnitsPerMeter of 100
		float scale = 0.01f;
		m_triangle[0] = scale * r3Vec3{ 1400.00000, 1600.00000, 70.1534424 };
		m_triangle[1] = scale * r3Vec3{ 1400.00000, 1500.00000, 66.1250000 };
		m_triangle[2] = scale * r3Vec3{ 1500.00000, 1600.00000, 72.3507080 };

		// shifting to the origin give more accuracy
		r3Vec3 origin = m_triangle[0];
		m_triangle[0] = r3Vec3_zero;
		m_triangle[1] -= origin;
		m_triangle[2] -= origin;

		m_points[0] = scale * r3Vec3{ 200.305283, 200.460999, 9.53760529 };
		m_points[1] = scale * r3Vec3{ -200.305283, 200.460999, 9.53760529 };
		m_points[2] = scale * r3Vec3{ -200.305283, -200.460999, 9.53760529 };
		m_points[3] = scale * r3Vec3{ 200.305283, -200.460999, 9.53760529 };
		m_points[4] = scale * r3Vec3{ 200.305283, 200.460999, -9.53760529 };
		m_points[5] = scale * r3Vec3{ -200.305283, 200.460999, -9.53760529 };
		m_points[6] = scale * r3Vec3{ -200.305283, -200.460999, -9.53760529 };
		m_points[7] = scale * r3Vec3{ 200.305283, -200.460999, -9.53760529 };

		m_boxA = r3MakeBoxHull( 40.0f, 1.0f, 40.0f );
		m_boxB = r3MakeTransformedBoxHull( 0.5f, 10.0f, 0.5f, { { 0.0f, 10.0f, 0.0f }, r3Quat_identity } );

		// m_transformA = {
		//	.p = { 0.0f, -1.0f, 0.0f },
		//	.q = r3Quat_identity,
		// };

		m_transformA = r3WorldTransform_identity;
		m_transformB = {
			.p = { -1.64657831e-06, 1.00989532471, 0.0f },
			.q = { { 0.00000000, 0.00000000, 0.00494779600 }, 0.999987781 },
		};

		m_box = r3CreateHull( m_points, 8, 8 );

		m_simplexCount = 0;
		m_simplexIndex = 0;

		memset( m_simplexes, 0, sizeof( m_simplexes ) );
	}

	~DistanceDebug() override
	{
		r3DestroyHull( m_box );
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawAxes( r3WorldTransform_identity, 1.0f );
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		ImGui::SliderInt( "simplex index", &m_simplexIndex, 0, m_simplexCount - 1 );

		return true;
	}

	static void BuildWitnessPoints( const r3Simplex* simplex, r3Vec3& vertexA, r3Vec3& vertexB )
	{
		const r3SimplexVertex* vs = simplex->vertices;
		int count = simplex->count;
		R3_ASSERT( 1 <= count && count <= 4 );

		switch ( count )
		{
			case 1:
				vertexA = vs[0].wA;
				vertexB = vs[0].wB;
				break;

			case 2:
				vertexA = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA;
				vertexB = vs[0].a * vs[0].wB + vs[1].a * vs[1].wB;
				break;

			case 3:
				vertexA = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA + vs[2].a * vs[2].wA;
				vertexB = vs[0].a * vs[0].wB + vs[1].a * vs[1].wB + vs[2].a * vs[2].wB;
				break;

			case 4:
				// Force identical points and *zero* distance
				vertexA = vertexB = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA + vs[2].a * vs[2].wA + vs[3].a * vs[3].wA;
				break;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}
	}

	static r3Vec3 GetClosestPoint( const r3Simplex* simplex )
	{
		int count = simplex->count;
		R3_ASSERT( 1 <= count && count <= 4 );

		const r3SimplexVertex* vs = simplex->vertices;

		switch ( count )
		{
			case 1:
				return simplex->vertices[0].w;

			case 2:
				return vs[0].a * vs[0].w + vs[1].a * vs[1].w;

			case 3:
				return vs[0].a * vs[0].w + vs[1].a * vs[1].w + vs[2].a * vs[2].w;

			case 4:
				return vs[0].a * vs[0].w + vs[1].a * vs[1].w + vs[2].a * vs[2].w + vs[3].a * vs[3].w;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}

		return r3Vec3_zero;
	}

	void Step() override
	{
		r3DistanceInput input;
		input.proxyA = { m_boxA.boxPoints, 8, 0.0f };
		input.proxyB = { m_boxB.boxPoints, 8, 0.0f };
		input.transform = r3InvMulWorldTransforms( m_transformA, m_transformB );
		input.useRadii = false;

		r3SimplexCache cache = {};
		r3DistanceOutput output = r3ShapeDistance( &input, &cache, m_simplexes, 32 );
		m_simplexCount = output.simplexCount;

		// DrawFace( m_scene, m_triangle[0], m_triangle[1], m_triangle[2], r3_colorCyan );
		// DrawHull( m_scene, m_transformB, m_box, r3_colorGreen, false );

		DrawHull( m_transformA, &m_boxA.base, MakeColor( r3_colorGreen ) );
		DrawHull( m_transformB, &m_boxB.base, MakeColor( r3_colorCyan ) );

		for ( int i = 0; i < m_boxB.base.vertexCount; ++i )
		{
			r3Pos p = r3TransformWorldPoint( m_transformB, m_boxB.boxPoints[i] );
			DrawString3D( p, MakeColor( r3_colorAliceBlue ), " %d", i );
		}

		r3Pos pA = r3TransformWorldPoint( m_transformA, output.pointA );
		r3Pos pB = r3TransformWorldPoint( m_transformA, output.pointB );
		DrawPoint( pA, 5.0f, MakeColor( r3_colorWhite ) );
		DrawPoint( pB, 5.0f, MakeColor( r3_colorWhite ) );
		r3Vec3 normal = r3RotateVector( m_transformA.q, output.normal );
		DrawLine( pA, r3OffsetPos( pA, 1.0f * normal ), MakeColor( r3_colorWhite ) );

		DrawTextLine( "distance = %g, normal = %g, %g, %g", output.distance, normal.x, normal.y, normal.z );

		R3_ASSERT( output.distance > 0.0f && r3IsNormalized( output.normal ) );

		if ( m_simplexCount > 0 )
		{
			r3Simplex* simplex = m_simplexes + m_simplexIndex;

			r3Vec3 v1, v2;
			BuildWitnessPoints( simplex, v1, v2 );

			r3Pos wv1 = r3TransformWorldPoint( m_transformA, v1 );
			r3Pos wv2 = r3TransformWorldPoint( m_transformA, v2 );
			DrawPoint( wv1, 10.0f, MakeColor( r3_colorGreen ) );
			DrawPoint( wv2, 10.0f, MakeColor( r3_colorGreen ) );

			for ( int i = 0; i < simplex->count; ++i )
			{
				r3Pos wA = r3TransformWorldPoint( m_transformA, simplex->vertices[i].wA );
				r3Pos wB = r3TransformWorldPoint( m_transformA, simplex->vertices[i].wB );
				DrawPoint( wA, 5.0f, MakeColor( r3_colorRed ) );
				DrawPoint( wB, 5.0f, MakeColor( r3_colorRed ) );
			}

			r3Vec3 p = GetClosestPoint( simplex );
			float distance = r3Length( p );

			DrawTextLine( "current distance = %.5f", distance );
		}

		for ( int i = 0; i < m_simplexCount; ++i )
		{
			r3Simplex* simplex = m_simplexes + i;

			if ( simplex->count == 1 )
			{
				r3SimplexVertex* v1 = simplex->vertices + 0;
				DrawTextLine( "v1s : %d, v2s : %d", v1->indexA, v1->indexB );
			}
			else if ( simplex->count == 2 )
			{
				r3SimplexVertex* v1 = simplex->vertices + 0;
				r3SimplexVertex* v2 = simplex->vertices + 1;
				DrawTextLine( "v1s : %d/%d, v2s : %d/%d", v1->indexA, v2->indexA, v1->indexB, v2->indexB );
			}
			else if ( simplex->count == 3 )
			{
				r3SimplexVertex* v1 = simplex->vertices + 0;
				r3SimplexVertex* v2 = simplex->vertices + 1;
				r3SimplexVertex* v3 = simplex->vertices + 2;
				DrawTextLine( "v1s : %d/%d/%d, v2s : %d/%d/%d", v1->indexA, v2->indexA, v3->indexA, v1->indexB, v2->indexB,
							  v3->indexB );
			}
			else if ( simplex->count == 3 )
			{
				r3SimplexVertex* v1 = simplex->vertices + 0;
				r3SimplexVertex* v2 = simplex->vertices + 1;
				r3SimplexVertex* v3 = simplex->vertices + 2;
				r3SimplexVertex* v4 = simplex->vertices + 3;
				DrawTextLine( "v1s : %d/%d/%d/%d, v2s : %d/%d/%d/%d", v1->indexA, v2->indexA, v3->indexA, v4->indexA, v1->indexB,
							  v2->indexB, v3->indexB, v4->indexB );
			}
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new DistanceDebug( context );
	}

	r3WorldTransform m_transformA;
	r3WorldTransform m_transformB;
	r3HullData* m_box;
	r3BoxHull m_boxA;
	r3BoxHull m_boxB;
	r3Vec3 m_points[8];
	r3Vec3 m_triangle[3];
	r3Simplex m_simplexes[32];
	int m_simplexIndex;
	int m_simplexCount;
};

static int sampleDistanceDebug = RegisterSample( "Collision", "Distance Debug", DistanceDebug::Create );

class ShapeDistance : public Sample
{
public:
	enum ShapeType
	{
		e_point,
		e_segment,
		e_triangle,
		e_box
	};

	explicit ShapeDistance( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -45.0f, 10.0f, 5.0f, { 0.0f, 0.0f, 0.0f } );
		}

		m_point = r3Vec3_zero;
		m_segment[0] = { -0.5f, 0.0f, 0.0f };
		m_segment[1] = { 0.5f, 0.0f, 0.0f };

		m_triangle[0] = { -1.5f, 0.0f, 0.0f };
		m_triangle[1] = { 1.5f, 0.0f, 0.0f };
		m_triangle[2] = { 0.0f, 0.0f, 2.0f };
		m_box = r3MakeBoxHull( 0.125f, 0.25f, 0.5f );

		m_transformA = r3WorldTransform_identity;
		m_transformB = { { 0.0f, 1.0f, 0.0f }, r3Quat_identity };

		m_cache = {};
		m_simplexCount = 0;
		m_simplexIndex = 0;
		m_dragStart = { 0.0f, 0.0f };
		m_basePosition = { 0.0f, 0.0f, 0.0f };
		m_baseQuat = { .v = { .z = 1.0f } };

		m_dragging = false;
		m_rotating = false;
		m_showIndices = false;
		m_useCache = false;
		m_drawSimplex = false;

		m_typeA = e_triangle;
		m_typeB = e_box;
		m_radiusA = 0.0f;
		m_radiusB = 0.0f;

		m_proxyA = MakeProxy( m_typeA, m_radiusA );
		m_proxyB = MakeProxy( m_typeB, m_radiusB );
	}

	r3ShapeProxy MakeProxy( ShapeType type, float radius )
	{
		r3ShapeProxy proxy = {};
		proxy.radius = radius;

		switch ( type )
		{
			case e_point:
				proxy.points = &m_point;
				proxy.count = 1;
				break;

			case e_segment:
				proxy.points = m_segment;
				proxy.count = 2;
				break;

			case e_triangle:
				proxy.points = m_triangle;
				proxy.count = 3;
				break;

			case e_box:
				proxy.points = r3GetHullPoints( &m_box.base );
				proxy.count = m_box.base.vertexCount;
				break;

			default:
				assert( false );
		}

		return proxy;
	}

	void DrawShape( ShapeType type, r3WorldTransform transform, float radius, r3HexColor color )
	{
		switch ( type )
		{
			case e_point:
			{
				if ( radius > 0.0f )
				{
					r3Sphere sphere = {
						.center = m_point,
						.radius = radius,
					};
					DrawSolidSphere( transform, sphere, MakeColor( color ) );
				}
				else
				{
					r3Pos p = r3TransformWorldPoint( transform, m_point );
					DrawPoint( p, 5.0f, MakeColor( color ) );
				}
			}
			break;

			case e_segment:
			{
				if ( radius > 0.0f )
				{
					r3Capsule capsule = {
						.center1 = m_segment[0],
						.center2 = m_segment[1],
						.radius = radius,
					};

					DrawSolidCapsule( transform, capsule, MakeColor( color ) );
				}
				else
				{
					r3Pos p1 = r3TransformWorldPoint( transform, m_segment[0] );
					r3Pos p2 = r3TransformWorldPoint( transform, m_segment[1] );
					DrawLine( p1, p2, MakeColor( color ) );
				}
			}
			break;

			case e_triangle:
			{
				r3Pos p1 = r3TransformWorldPoint( transform, m_triangle[0] );
				r3Pos p2 = r3TransformWorldPoint( transform, m_triangle[1] );
				r3Pos p3 = r3TransformWorldPoint( transform, m_triangle[2] );
				DrawLine( p1, p2, MakeColor( color ) );
				DrawLine( p2, p3, MakeColor( color ) );
				DrawLine( p3, p1, MakeColor( color ) );
			}
			break;

			case e_box:
				DrawHull( transform, &m_box.base, MakeColor( color ) );
				break;

			default:
				assert( false );
		}
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		const char* shapeTypes[] = { "point", "segment", "triangle", "box" };
		int shapeType = int( m_typeA );
		if ( ImGui::Combo( "shape A", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_typeA = ShapeType( shapeType );
			m_proxyA = MakeProxy( m_typeA, m_radiusA );
		}

		if ( ( m_typeA == e_point || m_typeA == e_segment ) && ImGui::SliderFloat( "radius A", &m_radiusA, 0.0f, 0.5f, "%.2f" ) )
		{
			m_proxyA.radius = m_radiusA;
		}

		shapeType = int( m_typeB );
		if ( ImGui::Combo( "shape B", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_typeB = ShapeType( shapeType );
			m_proxyB = MakeProxy( m_typeB, m_radiusB );
		}

		if ( ( m_typeB == e_point || m_typeB == e_segment ) && ImGui::SliderFloat( "radius B", &m_radiusB, 0.0f, 0.5f, "%.2f" ) )
		{
			m_proxyB.radius = m_radiusB;
		}

		ImGui::Separator();

		ImGui::Checkbox( "show indices", &m_showIndices );
		ImGui::Checkbox( "use cache", &m_useCache );

		ImGui::Separator();

		if ( ImGui::Checkbox( "draw simplex", &m_drawSimplex ) )
		{
			m_simplexIndex = 0;
		}

		if ( m_drawSimplex && m_simplexCount > 0 )
		{
			ImGui::SliderInt( "index", &m_simplexIndex, 0, m_simplexCount - 1 );
			m_simplexIndex = r3ClampInt( m_simplexIndex, 0, m_simplexCount - 1 );
		}

		return true;
	}

	void MouseDown( r3Vec2 ps, int button, int mods ) override
	{
		if ( button == MOUSE_LEFT )
		{
			if ( mods == 0 && m_rotating == false )
			{
				m_dragging = true;
				PickRay ray = m_camera->BuildPickRay( ps.x, ps.y );
				r3Vec3 d = r3Normalize( ray.translation );

				// Intersect with plane going through origin
				// p = c + alpha * d
				// dot(p, d) = 0
				// dot(c, d) + alpha = 0
				// p = c - dot(c, d) * d
				m_dragStart = ray.origin - r3Dot( r3SubPos( ray.origin, r3Pos_zero ), d ) * d;
				m_basePosition = m_transformB.p;
			}
			else if ( mods == MOD_SHIFT && m_dragging == false )
			{
				m_rotating = true;
				m_rotateStart = ps.x;
				m_baseQuat = m_transformB.q;
			}
		}
	}

	void MouseUp( r3Vec2, int button ) override
	{
		if ( button == MOUSE_LEFT )
		{
			m_dragging = false;
			m_rotating = false;
		}
	}

	void MouseMove( r3Vec2 ps ) override
	{
		if ( m_dragging )
		{
			PickRay ray = m_camera->BuildPickRay( ps.x, ps.y );
			r3Vec3 d = r3Normalize( ray.translation );
			r3Pos p = ray.origin - r3Dot( r3SubPos( ray.origin, r3Pos_zero ), d ) * d;
			m_transformB.p = m_basePosition + ( p - m_dragStart );
		}
		else if ( m_rotating && m_camera->m_width > 0.0f )
		{
			float dx = ( ps.x - m_rotateStart ) / m_camera->m_width;
			float angle = r3ClampFloat( 2.0f * dx, -R3_PI, R3_PI );
			r3Vec3 axis = m_camera->GetForward();
			r3Quat deltaQuat = r3MakeQuatFromAxisAngle( axis, angle );
			m_transformB.q = r3MulQuat( deltaQuat, m_baseQuat );
		}
	}

	static void ComputeWitnessPoints( r3Vec3* a, r3Vec3* b, const r3Simplex* s )
	{
		const r3SimplexVertex* vs = s->vertices;
		int count = s->count;
		R3_ASSERT( 1 <= count && count <= 4 );

		switch ( count )
		{
			case 1:
				*a = vs[0].wA;
				*b = vs[0].wB;
				break;

			case 2:
				*a = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA;
				*b = vs[0].a * vs[0].wB + vs[1].a * vs[1].wB;
				break;

			case 3:
				*a = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA + vs[2].a * vs[2].wA;
				*b = vs[0].a * vs[0].wB + vs[1].a * vs[1].wB + vs[2].a * vs[2].wB;
				break;

			case 4:
				// Force identical points and *zero* distance
				*a = *b = vs[0].a * vs[0].wA + vs[1].a * vs[1].wA + vs[2].a * vs[2].wA + vs[3].a * vs[3].wA;
				break;

			default:
				R3_ASSERT( !"Should never get here!" );
				break;
		}
	}

	void Render() override
	{
		DrawAxes( r3WorldTransform_identity, 0.5f );
		Sample::Render();
	}

	void Step() override
	{
		r3DistanceInput input;
		input.proxyA = m_proxyA;
		input.proxyB = m_proxyB;
		input.transform = r3InvMulWorldTransforms( m_transformA, m_transformB );
		input.useRadii = m_radiusA > 0.0f || m_radiusB > 0.0f;

		if ( m_useCache == false )
		{
			m_cache.count = 0;
		}

		r3DistanceOutput output = r3ShapeDistance( &input, &m_cache, m_simplexes, m_simplexCapacity );

		if ( output.distance > 0.0f )
		{
			assert( r3IsNormalized( output.normal ) );
			r3Vec3 d = r3Sub( output.pointB, output.pointA );
			float length = r3Length( d );
			assert( r3AbsFloat( length - output.distance ) < 10.0f * FLT_EPSILON );
			r3Vec3 n = r3Normalize( d );
			assert( r3AbsFloat( n.x - output.normal.x ) < 0.0001f );
			assert( r3AbsFloat( n.y - output.normal.y ) < 0.0001f );
			assert( r3AbsFloat( n.z - output.normal.z ) < 0.0001f );
		}

		m_simplexCount = output.simplexCount;

		DrawShape( m_typeA, r3WorldTransform_identity, m_radiusA, r3_colorCyan );
		DrawShape( m_typeB, m_transformB, m_radiusB, r3_colorBisque );

		if ( m_drawSimplex )
		{
			r3Simplex* simplex = m_simplexes + m_simplexIndex;
			r3SimplexVertex* vertices = simplex->vertices;

			if ( m_simplexIndex > 0 )
			{
				// The first recorded simplex does not have valid barycentric coordinates
				r3Vec3 pointA, pointB;
				ComputeWitnessPoints( &pointA, &pointB, simplex );

				r3Pos pA = r3TransformWorldPoint( m_transformA, pointA );
				r3Pos pB = r3TransformWorldPoint( m_transformA, pointB );
				DrawLine( pA, pB, MakeColor( r3_colorWhite ) );
				DrawPoint( pA, 10.0f, MakeColor( r3_colorLightGreen ) );
				DrawPoint( pB, 10.0f, MakeColor( r3_colorLightBlue ) );
			}

			r3HexColor colors[3] = { r3_colorRed, r3_colorGreen, r3_colorBlue };

			for ( int i = 0; i < simplex->count; ++i )
			{
				r3SimplexVertex* vertex = vertices + i;
				r3Pos wA = r3TransformWorldPoint( m_transformA, vertex->wA );
				r3Pos wB = r3TransformWorldPoint( m_transformA, vertex->wB );
				DrawPoint( wA, 10.0f, MakeColor( colors[i] ) );
				DrawPoint( wB, 10.0f, MakeColor( colors[i] ) );
			}
		}
		else
		{
			r3Pos pA = r3TransformWorldPoint( m_transformA, output.pointA );
			r3Pos pB = r3TransformWorldPoint( m_transformA, output.pointB );
			DrawLine( pA, pB, MakeColor( r3_colorDimGray ) );
			DrawPoint( pA, 10.0f, MakeColor( r3_colorLightGreen ) );
			DrawPoint( pB, 10.0f, MakeColor( r3_colorLightBlue ) );

			r3Vec3 normal = r3RotateVector( m_transformA.q, output.normal );
			DrawLine( pA, r3OffsetPos( pA, 0.5f * normal ), MakeColor( r3_colorYellow ) );
		}

		if ( m_showIndices )
		{
			for ( int i = 0; i < m_proxyA.count; ++i )
			{
				r3Pos p = r3TransformWorldPoint( m_transformA, m_proxyA.points[i] );
				DrawString3D( p, MakeColor( r3_colorWhite ), " %d", i );
			}

			for ( int i = 0; i < m_proxyB.count; ++i )
			{
				r3Pos p = r3TransformWorldPoint( m_transformB, m_proxyB.points[i] );
				DrawString3D( p, MakeColor( r3_colorWhite ), " %d", i );
			}
		}

		DrawTextLine( "mouse button 1: drag" );
		DrawTextLine( "mouse button 1 + shift: rotate" );
		DrawTextLine( "distance = %.4f, iterations = %d", output.distance, output.iterations );

		if ( m_cache.count == 1 )
		{
			DrawTextLine( "cache = {%d}, {%d}", m_cache.indexA[0], m_cache.indexB[0] );
		}
		else if ( m_cache.count == 2 )
		{
			DrawTextLine( "cache = {%d, %d}, {%d, %d}", m_cache.indexA[0], m_cache.indexA[1], m_cache.indexB[0],
						  m_cache.indexB[1] );
		}
		else if ( m_cache.count == 3 )
		{
			DrawTextLine( "cache = {%d, %d, %d}, {%d, %d, %d}", m_cache.indexA[0], m_cache.indexA[1], m_cache.indexA[2],
						  m_cache.indexB[0], m_cache.indexB[1], m_cache.indexB[2] );
		}
	}

	static Sample* Create( SampleContext* context )
	{
		return new ShapeDistance( context );
	}

	static constexpr int m_simplexCapacity = 20;

	r3BoxHull m_box;
	r3Vec3 m_triangle[3];
	r3Vec3 m_point;
	r3Vec3 m_segment[2];

	ShapeType m_typeA;
	ShapeType m_typeB;
	float m_radiusA;
	float m_radiusB;
	r3ShapeProxy m_proxyA;
	r3ShapeProxy m_proxyB;

	r3SimplexCache m_cache;
	r3Simplex m_simplexes[m_simplexCapacity];
	int m_simplexCount;
	int m_simplexIndex;

	r3WorldTransform m_transformA;
	r3WorldTransform m_transformB;

	r3Pos m_basePosition;
	r3Pos m_dragStart;

	r3Quat m_baseQuat;
	float m_rotateStart;

	bool m_dragging;
	bool m_rotating;
	bool m_showIndices;
	bool m_useCache;
	bool m_drawSimplex;
};

static int sampleShapeDistance = RegisterSample( "Collision", "Shape Distance", ShapeDistance::Create );

class TimeOfImpact : public Sample
{
public:
	enum ShapeType
	{
		e_box,
		e_capsule,
		e_triangle,
	};

	explicit TimeOfImpact( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( -90.0f, 0.0f, 10.0f, { 0.0f, 0.0f, 0.0f } );
		}

		m_box = r3MakeBoxHull( 0.02f, 0.2f, 0.04f );
		m_capsule = { { 0.0f, -0.2f, 0.0f }, { 0.0f, 0.2f, 0.0f }, 0.02f };
		m_triangle[0] = { -4.0f, 0.0f, -4.0f };
		m_triangle[1] = { -4.0f, 0.0f, -8.0f };
		m_triangle[2] = { -8.0f, 0.0f, -8.0f };

		m_typeA = e_triangle;
		m_typeB = e_capsule;

		m_proxyA = MakeProxy( m_typeA );
		m_proxyB = MakeProxy( m_typeB );

		m_sweepA = {};
		m_sweepA.q1.s = 1.0f;
		m_sweepA.q2.s = 1.0f;

		m_sweepB = {};
		m_sweepB.c1 = { -4.06512070, 0.101333618, -7.87591267 };
		m_sweepB.c2 = { -4.15895557, 0.0356027633, -7.69682646 };
		m_sweepB.q1 = { { -0.860495985, -0.272824734, 0.0724888667 }, 0.424097389 };
		m_sweepB.q2 = { { -0.604184389, -0.424355596, 0.0457959622 }, 0.672894001 };
	}

	r3ShapeProxy MakeProxy( ShapeType type )
	{
		r3ShapeProxy proxy = {};

		switch ( type )
		{
			case e_capsule:
				proxy.points = &m_capsule.center1;
				proxy.radius = m_capsule.radius;
				proxy.count = 2;
				break;

			case e_triangle:
				proxy.points = m_triangle;
				proxy.count = 3;
				break;

			case e_box:
				proxy.points = r3GetHullPoints( &m_box.base );
				proxy.count = m_box.base.vertexCount;
				break;

			default:
				assert( false );
		}

		return proxy;
	}

	void DrawShape( ShapeType type, r3WorldTransform transform, r3HexColor color )
	{
		switch ( type )
		{
			case e_capsule:
			{
				DrawSolidCapsule( transform, m_capsule, MakeColor( color ) );
				r3Vec3 center = r3Lerp( m_capsule.center1, m_capsule.center2, 0.5f );
				r3WorldTransform xf = {
					.p = r3TransformWorldPoint( transform, center ),
					.q = transform.q,
				};
				DrawAxes( xf, 0.025f );
			}
			break;

			case e_triangle:
			{
				r3Pos p1 = r3TransformWorldPoint( transform, m_triangle[0] );
				r3Pos p2 = r3TransformWorldPoint( transform, m_triangle[1] );
				r3Pos p3 = r3TransformWorldPoint( transform, m_triangle[2] );
				DrawLine( p1, p2, MakeColor( color ) );
				DrawLine( p2, p3, MakeColor( color ) );
				DrawLine( p3, p1, MakeColor( color ) );
				DrawString3D( p1, MakeColor( r3_colorWhite ), "0" );
				DrawString3D( p2, MakeColor( r3_colorWhite ), "1" );
				DrawString3D( p3, MakeColor( r3_colorWhite ), "2" );
			}
			break;

			case e_box:
				DrawHull( transform, &m_box.base, MakeColor( color ) );
				break;

			default:
				assert( false );
		}
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		const char* shapeTypes[] = { "point", "segment", "triangle", "box" };
		int shapeType = int( m_typeA );
		if ( ImGui::Combo( "shape A", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_typeA = ShapeType( shapeType );
			m_proxyA = MakeProxy( m_typeA );
		}

		shapeType = int( m_typeB );
		if ( ImGui::Combo( "shape B", &shapeType, shapeTypes, IM_ARRAYSIZE( shapeTypes ) ) )
		{
			m_typeB = ShapeType( shapeType );
			m_proxyB = MakeProxy( m_typeB );
		}

		return true;
	}

	void Render() override
	{
		DrawAxes( r3WorldTransform_identity, 0.5f );
		Sample::Render();
	}

	void Step() override
	{
		r3TOIInput input = {};
		input.proxyA = m_proxyA;
		input.proxyB = m_proxyB;
		input.sweepA = m_sweepA;
		input.sweepB = m_sweepB;
		input.maxFraction = 1.0f;

		r3TOIOutput output = r3TimeOfImpact( &input );

		DrawShape( m_typeA, r3WorldTransform_identity, r3_colorCyan );

		r3Transform transform1 = r3GetSweepTransform( &m_sweepB, 0.0f );
		r3Transform transform2 = r3GetSweepTransform( &m_sweepB, 1.0f );

		// qr = inv(q1) * q2
		r3Quat qr = r3InvMulQuat( transform1.q, transform2.q );
		float angle;
		(void)r3GetAxisAngle( &angle, qr );
		DrawTextLine( "angle = %g", 180.0f * angle / R3_PI );

		DrawShape( m_typeB, r3MakeWorldTransform( transform1 ), r3_colorLightGreen );
		DrawShape( m_typeB, r3MakeWorldTransform( transform2 ), r3_colorLightCoral );

		if ( output.fraction < 1.0f )
		{
			r3Transform transformHit = r3GetSweepTransform( &m_sweepB, output.fraction );
			DrawShape( m_typeB, r3MakeWorldTransform( transformHit ), r3_colorLightCyan );
		}

		if ( output.state == r3_toiStateHit || output.state == r3_toiStateFailed )
		{
			r3Pos p = r3ToPos( output.point );
			DrawLine( p, r3OffsetPos( p, 0.5f * output.normal ), MakeColor( r3_colorDimGray ) );
			DrawPoint( p, 10.0f, MakeColor( r3_colorLightGreen ) );
		}

		switch ( output.state )
		{
			case r3_toiStateUnknown:
				DrawTextLine( "unknown" );
				break;

			case r3_toiStateFailed:
				DrawTextLine( "failed" );
				break;

			case r3_toiStateOverlapped:
				DrawTextLine( "overlapped" );
				break;

			case r3_toiStateHit:
				DrawTextLine( "hit %g", output.fraction );
				break;

			case r3_toiStateSeparated:
				DrawTextLine( "separated" );
				break;

			default:
				assert( false );
				break;
		}

		DrawTextLine( "iterations / push / root = %d / %d / %d", output.distanceIterations, output.pushBackIterations,
					  output.rootIterations );
	}

	static Sample* Create( SampleContext* context )
	{
		return new TimeOfImpact( context );
	}

	r3BoxHull m_box;
	r3Vec3 m_triangle[3];
	r3Capsule m_capsule;

	ShapeType m_typeA;
	ShapeType m_typeB;
	r3ShapeProxy m_proxyA;
	r3ShapeProxy m_proxyB;
	r3Sweep m_sweepA;
	r3Sweep m_sweepB;
};

static int sampleTimeOfImpact = RegisterSample( "Collision", "Time of Impact", TimeOfImpact::Create );

class CapsuleCastRay : public Sample
{
public:
	static Sample* Create( SampleContext* context )
	{
		return new CapsuleCastRay( context );
	}

	explicit CapsuleCastRay( SampleContext* context )
		: Sample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 120.0f, 30.0f, 20.0f, { 0.0f, 1.5f, 0.0f } );
		}

		r3BodyDef bodyDef = r3DefaultBodyDef();
		bodyDef.type = r3_kinematicBody;
		m_bodyId = r3CreateBody( m_worldId, &bodyDef );

		r3ShapeDef shapeDef = r3DefaultShapeDef();

		m_scale = 1.0f;

		// r3Capsule Capsule = {
		//	{ 1.88094640f, 1.13457823f, 30.2966614f }, { -1.37514091f, -2.26233172f, 848.671997f }, 51.7184296f
		// };

		r3Capsule capsule = {
			.center1 = { 0.0f, 0.0f, 0.0f },
			.center2 = { 0.0f, 1.0f, 0.0f },
			.radius = 0.5f,
		};

		m_offset = capsule.center1;

		r3CreateCapsuleShape( m_bodyId, &shapeDef, &capsule );
	}

	void Render() override
	{
		Sample::Render();

		DrawGroundGrid( 10 );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisX ), MakeColor( r3_colorRed ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisY ), MakeColor( r3_colorGreen ) );
		DrawLine( r3Pos_zero, r3OffsetPos( r3Pos_zero, 0.4f * r3Vec3_axisZ ), MakeColor( r3_colorBlue ) );

		r3Pos origin = { -1.0f, 0.5f, 0.0f };
		r3Vec3 translation = { 2.0f, 0.0f, 0.0f };
		r3QueryFilter filter = r3DefaultQueryFilter();
		float maxFraction = 1.0f;
		r3WorldTransform bodyTransform = r3WorldTransform_identity;

		r3BodyCastResult result = r3Body_CastRay( m_bodyId, origin, translation, filter, maxFraction, bodyTransform );

		r3Pos rayEnd = origin + translation;
		DrawLine( origin, rayEnd, MakeColor( r3_colorGray ) );
		DrawPoint( origin, 4.0f, MakeColor( r3_colorGreen ) );
		DrawPoint( rayEnd, 4.0f, MakeColor( r3_colorRed ) );

		if ( result.hit )
		{
			DrawPoint( result.point, 4.0f, MakeColor( r3_colorOrange ) );
		}
	}

	r3BodyId m_bodyId;
	r3Vec3 m_offset;
	float m_scale;
};

static int sampleCapsuleCastRay = RegisterSample( "Collision", "Capsule Cast Ray", CapsuleCastRay::Create );

// The 2D manifold point reduction that runs when R3_MAX_MANIFOLD_POINTS is more than 4.
// Cyan is the convex hull and yellow the simplified version.
class Hull2D : public Sample
{
public:
	enum SourceMode
	{
		e_random = 0,
		e_circle = 1,
		e_sliver = 2,
	};

	static Sample* Create( SampleContext* context )
	{
		return new Hull2D( context );
	}

	explicit Hull2D( SampleContext* context )
		: Sample( context )
	{
		if ( context->restart == false )
		{
			m_camera->SetView( 0.0f, 0.0f, 20.0f, r3Pos_zero );
		}

		m_sourceMode = e_random;
		m_inputCount = 0;
		m_hullCount = 0;
		m_simplifiedCount = 0;
		m_targetCount = 6;
		m_pointCount = 20;
		m_drawScale = 1.0f;
		m_drawLabels = true;

		Generate();
	}

	void Generate()
	{
		if ( m_sourceMode == e_random )
		{
			m_drawScale = 1.0f;
			m_inputCount = m_pointCount;

			for ( int i = 0; i < m_inputCount; ++i )
			{
				m_inputPoints[i].p = { RandomFloatRange( -5.0f, 5.0f ), RandomFloatRange( -5.0f, 5.0f ) };
				m_inputPoints[i].separation = 0.0f;
				m_inputPoints[i].originalIndex = i;
			}
		}
		else if ( m_sourceMode == e_circle )
		{
			// Every vertex of a regular polygon contributes the same area, so this is the case
			// where the simplification has nothing but its pecking order to break ties with.
			// libm rather than r3ComputeCosSin, whose rational approximation is coarse enough
			// to make the areas unequal and hide that.
			m_drawScale = 1.0f;
			m_inputCount = m_pointCount;

			float radius = 5.0f;
			float delta = 2.0f * R3_PI / (float)m_inputCount;

			for ( int i = 0; i < m_inputCount; ++i )
			{
				float angle = delta * (float)i;
				m_inputPoints[i].p = { radius * cosf( angle ), radius * sinf( angle ) };
				m_inputPoints[i].separation = 0.0f;
				m_inputPoints[i].originalIndex = i;
			}
		}
		else
		{
			// A near degenerate sliver with a duplicate pair. Welding and collinear removal have
			// to survive this without producing a zero area hull.
			r3Vec2 points[] = {
				{ 0.0f, 0.0f },
				{ -0.00305632968f, 0.0000554900616f },
				{ -0.00305632968f, 0.0246563386f },
				{ -0.00305632968f, 0.0246562902f },
				{ -0.00305632968f, 0.0800221488f },
			};

			m_drawScale = 50.0f;
			m_inputCount = int( sizeof( points ) / sizeof( points[0] ) );

			for ( int i = 0; i < m_inputCount; ++i )
			{
				m_inputPoints[i].p = points[i];
				m_inputPoints[i].separation = 0.0f;
				m_inputPoints[i].originalIndex = i;
			}
		}

		m_targetCount = r3ClampInt( m_targetCount, 3, m_inputCount );
	}

	void Step() override
	{
		m_targetCount = r3ClampInt( m_targetCount, 3, m_inputCount );

		// r3Hull2D sorts and welds in place, so it needs a scratch copy of the input
		r3Point2D scratch[m_pointCapacity];
		for ( int i = 0; i < m_inputCount; ++i )
		{
			scratch[i] = m_inputPoints[i];
		}

		m_hullCount = r3Hull2D( scratch, m_inputCount, m_hullPoints );

		for ( int i = 0; i < m_hullCount; ++i )
		{
			m_simplifiedPoints[i] = m_hullPoints[i];
		}

		m_simplifiedCount = r3SimplifyHull2D( m_simplifiedPoints, m_hullCount, m_targetCount );
	}

	bool DrawControls() override
	{
		const char* modes[] = { "Random", "Circle", "Sliver" };
		if ( ImGui::Combo( "Source", &m_sourceMode, modes, IM_ARRAYSIZE( modes ) ) )
		{
			Generate();
		}

		if ( m_sourceMode != e_sliver )
		{
			if ( ImGui::SliderInt( "Point Count", &m_pointCount, 4, m_pointCapacity ) )
			{
				Generate();
			}
		}

		if ( m_sourceMode == e_random )
		{
			if ( ImGui::Button( "Regenerate" ) )
			{
				Generate();
			}
		}

		ImGui::SliderInt( "Target Count", &m_targetCount, 3, m_inputCount );
		ImGui::Checkbox( "Draw Labels", &m_drawLabels );

		return true;
	}

	void Render() override
	{
		Sample::Render();

		DrawTextLine( "input = %d, hull = %d, simplified = %d", m_inputCount, m_hullCount, m_simplifiedCount );

		DrawAxes( r3WorldTransform_identity, 0.4f );

		bool onHull[m_pointCapacity] = {};
		for ( int i = 0; i < m_hullCount; ++i )
		{
			onHull[m_hullPoints[i].originalIndex] = true;
		}

		for ( int i = 0; i < m_inputCount; ++i )
		{
			if ( onHull[i] )
			{
				continue;
			}

			r3Pos p = ToWorld( m_inputPoints[i].p, 0.0f );
			DrawPoint( p, 4.0f, MakeColor( r3_colorGray ) );

			if ( m_drawLabels )
			{
				DrawString3D( p, MakeColor( r3_colorGray ), "  %d", i );
			}
		}

		for ( int i = 0; i < m_hullCount; ++i )
		{
			int next = ( i + 1 ) % m_hullCount;
			r3Pos p1 = ToWorld( m_hullPoints[i].p, 0.0f );
			r3Pos p2 = ToWorld( m_hullPoints[next].p, 0.0f );
			DrawLine( p1, p2, MakeColor( r3_colorCyan ) );
			DrawPoint( p1, 6.0f, MakeColor( r3_colorCyan ) );

			if ( m_drawLabels )
			{
				DrawString3D( p1, MakeColor( r3_colorCyan ), "  %d", m_hullPoints[i].originalIndex );
			}
		}

		// Lifted so the survivors read on top of the hull they came from
		for ( int i = 0; i < m_simplifiedCount; ++i )
		{
			int next = ( i + 1 ) % m_simplifiedCount;
			r3Pos p1 = ToWorld( m_simplifiedPoints[i].p, 0.01f );
			r3Pos p2 = ToWorld( m_simplifiedPoints[next].p, 0.01f );
			DrawLine( p1, p2, MakeColor( r3_colorYellow ) );
			DrawPoint( p1, 10.0f, MakeColor( r3_colorYellow ) );
		}
	}

	r3Pos ToWorld( r3Vec2 p, float z ) const
	{
		return r3Pos{ m_drawScale * p.x, m_drawScale * p.y, z };
	}

	static constexpr int m_pointCapacity = 64;

	r3Point2D m_inputPoints[m_pointCapacity];
	r3Point2D m_hullPoints[2 * m_pointCapacity];
	r3Point2D m_simplifiedPoints[2 * m_pointCapacity];
	float m_drawScale;
	int m_sourceMode;
	int m_inputCount;
	int m_hullCount;
	int m_simplifiedCount;
	int m_targetCount;
	int m_pointCount;
	bool m_drawLabels;
};

static int sampleHull2D = RegisterSample( "Collision", "Hull 2D", Hull2D::Create );
