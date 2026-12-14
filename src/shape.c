// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "shape.h"

#include "body.h"
#include "broad_phase.h"
#include "contact.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_geometry.h"
#include "sensor.h"

// needed for dll export
#include "aabb.h"
#include "compound.h"

#include "rebox3d/rebox3d.h"

static r3Shape* r3GetShape( r3World* world, r3ShapeId shapeId )
{
	int id = shapeId.index1 - 1;
	r3Shape* shape = r3Array_Get( world->shapes, id );
	R3_ASSERT( shape->id == id && shape->generation == shapeId.generation );
	return shape;
}

static float r3ComputeShapeMargin( r3Shape* shape )
{
	float margin = 0.0f;

	switch ( shape->type )
	{
		case r3_sphereShape:
		{
			margin = shape->sphere.radius;
		}
		break;

		case r3_capsuleShape:
		{
			margin = 0.5f * r3Distance( shape->capsule.center2, shape->capsule.center1 ) + shape->capsule.radius;
		}
		break;

		case r3_hullShape:
		{
			const r3HullData* hull = shape->hull;
			const r3Vec3* points = r3GetHullPoints( hull );
			float maxExtentSqr = 0.0f;
			int count = hull->vertexCount;
			for ( int i = 0; i < count; ++i )
			{
				float distSqr = r3DistanceSquared( points[i], hull->center );
				maxExtentSqr = r3MaxFloat( maxExtentSqr, distSqr );
			}
			margin = sqrtf( maxExtentSqr );
		}
		break;

		case r3_meshShape:
		case r3_heightShape:
		case r3_compoundShape:
		{
			// Static-only shapes: broadphase uses speculative distance for static
			// proxies, so the per-shape margin is never consumed in practice.
			// Return the cap so any incidental use is generous.
			return R3_MAX_AABB_MARGIN;
		}

		default:
			R3_VALIDATE( false );
			return R3_MAX_AABB_MARGIN;
	}

	return r3MinFloat( R3_MAX_AABB_MARGIN, R3_AABB_MARGIN_FRACTION * margin );
}

static void r3UpdateShapeAABBs( r3World* world, r3Shape* shape, r3AABB* fatAABB,
								r3WorldTransform transform, r3BodyType proxyType )
{
	// Compute a bounding box with a speculative margin
	const float speculativeDistance = R3_SPECULATIVE_DISTANCE;
	const float aabbMargin = shape->aabbMargin;

	r3AABB aabb = r3ComputeFatShapeAABB( shape, transform, speculativeDistance );
	shape->aabb = aabb;
	if ( world->relativityMode == r3_relativitySpecial && proxyType != r3_staticBody )
	{
		r3Body* body = world->bodies.data + shape->bodyId;
		aabb = r3ExpandShapeQueryBounds( world, body, r3GetBodySim( world, body ), shape, aabb );
	}

	// Smaller margin for static bodies. Cannot be zero due to TOI tolerance.
	float margin = proxyType == r3_staticBody ? speculativeDistance : aabbMargin;
	*fatAABB = r3AABB_Inflate( aabb, margin );
}

static r3Shape* r3CreateShapeInternal( r3World* world, r3Body* body, r3WorldTransform bodyTransform, const r3ShapeDef* def,
									   const void* geometry, r3ShapeType shapeType, r3Transform shapeTransform, r3Vec3 scale,
									   bool haveShapeTransform )
{
	int shapeId = r3AllocId( &world->shapeIdPool );

	if ( shapeId == world->shapes.count )
	{
		r3Array_Push( world->shapes, (r3Shape){ 0 } );
		r3Array_Push( world->fatAABBs, (r3AABB){ 0 } );
	}
	else
	{
		R3_ASSERT( world->shapes.data[shapeId].id == R3_NULL_INDEX );
	}

	R3_ASSERT( world->fatAABBs.count == world->shapes.count );

	r3Shape* shape = r3Array_Get( world->shapes, shapeId );

	switch ( shapeType )
	{
		case r3_capsuleShape:
			shape->capsule = *(r3Capsule*)geometry;
			break;

		case r3_compoundShape:
			// Compounds must be a static and not a sensor
			R3_ASSERT( body->type == r3_staticBody );
			R3_ASSERT( def->isSensor == false );
			shape->compound = (r3CompoundData*)geometry;
			break;

		case r3_sphereShape:
			shape->sphere = *(r3Sphere*)geometry;
			break;

		case r3_hullShape:
			if ( haveShapeTransform )
			{
				// The transform and non-uniform scale are baked into fresh data, then shared.
				r3HullData* baked = r3CloneAndTransformHull( (r3HullData*)geometry, shapeTransform, scale );
				if ( baked == NULL )
				{
					// This can fail to produce a valid hull in extreme cases
					r3FreeId( &world->shapeIdPool, shapeId );
					shape->id = R3_NULL_INDEX;
					return NULL;
				}

				shape->hull = r3AddOwnedHullToDatabase( world, baked );
			}
			else
			{
				shape->hull = r3AddHullToDatabase( world, (const r3HullData*)geometry );
			}
			break;

		case r3_meshShape:
		{
			shape->mesh.data = (r3MeshData*)geometry;
			shape->mesh.scale = r3SafeScale( scale );
		}
		break;

		case r3_heightShape:
			shape->heightField = (r3HeightFieldData*)geometry;
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	shape->id = shapeId;
	shape->bodyId = body->id;
	shape->type = shapeType;
	shape->density = def->density;
	shape->explosionScale = def->explosionScale;
	shape->filter = def->filter;
	shape->userData = def->userData;
	shape->userShape = NULL;
	shape->flags = 0;
	shape->flags |= def->enableSensorEvents ? r3_enableSensorEvents : 0;
	shape->flags |= def->enableContactEvents ? r3_enableContactEvents : 0;
	shape->flags |= def->enableCustomFiltering ? r3_enableCustomFiltering : 0;
	shape->flags |= def->enableHitEvents ? r3_enableHitEvents : 0;
	shape->flags |= def->enablePreSolveEvents ? r3_enablePreSolveEvents : 0;
	shape->flags |= def->enableSpeculativeContact ? r3_enableSpeculative : 0;
	shape->proxyKey = R3_NULL_INDEX;
	shape->localCentroid = r3GetShapeCentroid( shape );
	shape->aabbMargin = r3ComputeShapeMargin( shape );
	shape->aabb = (r3AABB){ r3Vec3_zero, r3Vec3_zero };
	world->fatAABBs.data[shapeId] = (r3AABB){ r3Vec3_zero, r3Vec3_zero };
	shape->nameId = r3AddName( &world->names, def->name );
	shape->generation += 1;

	if ( shape->type == r3_compoundShape )
	{
		world->compoundShapeCount += 1;

		// Own a copy of the compound materials so every shape frees its array the same way. Compounds
		// are few, so the copy is cheap and avoids aliasing the geometry blob.
		int materialCount = shape->compound->materialCount;
		shape->materialCount = materialCount;
		shape->materials = r3Alloc( materialCount * sizeof( r3SurfaceMaterial ) );
		memcpy( shape->materials, r3GetCompoundMaterials( shape->compound ), materialCount * sizeof( r3SurfaceMaterial ) );
	}
	else if ( def->materialCount > 1 && def->materials != NULL )
	{
		// Per triangle materials need a heap array.
		shape->materialCount = def->materialCount;
		shape->materials = r3Alloc( def->materialCount * sizeof( r3SurfaceMaterial ) );
		memcpy( shape->materials, def->materials, def->materialCount * sizeof( r3SurfaceMaterial ) );
	}
	else
	{
		// The common case is one material, stored inline with no allocation.
		shape->material = ( def->materialCount == 1 && def->materials != NULL ) ? def->materials[0] : def->baseMaterial;
		shape->materialCount = 1;
		shape->materials = NULL;
	}

	if ( body->setIndex != r3_disabledSet )
	{
		r3BodyType proxyType = body->type;
		bool forcePairCreation = def->invokeContactCreation && shape->type != r3_compoundShape;
		r3CreateShapeProxy( world, shape, proxyType, bodyTransform, forcePairCreation );
	}

	// Add to shape doubly linked list
	if ( body->headShapeId != R3_NULL_INDEX )
	{
		r3Shape* headShape = r3Array_Get( world->shapes, body->headShapeId );
		headShape->prevShapeId = shapeId;
	}

	shape->prevShapeId = R3_NULL_INDEX;
	shape->nextShapeId = body->headShapeId;
	body->headShapeId = shapeId;
	body->shapeCount += 1;

	if ( def->isSensor )
	{
		shape->sensorIndex = world->sensors.count;
		r3Sensor* sensor = r3Array_Emplace( world->sensors );
		r3Array_CreateN( sensor->hits, 4 );
		r3Array_CreateN( sensor->overlaps1, 16 );
		r3Array_CreateN( sensor->overlaps2, 16 );
		sensor->shapeId = shapeId;
	}
	else
	{
		shape->sensorIndex = R3_NULL_INDEX;
	}

	r3ValidateSolverSets( world );

	return shape;
}

static r3ShapeId r3CreateShape( r3BodyId bodyId, const r3ShapeDef* def, const void* geometry, r3ShapeType shapeType,
								r3Transform transform, r3Vec3 scale, bool haveTransform )
{
	R3_CHECK_DEF( def );
	R3_ASSERT( r3IsValidFloat( def->density ) && def->density >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->baseMaterial.friction ) && def->baseMaterial.friction >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->baseMaterial.restitution ) && def->baseMaterial.restitution >= 0.0f );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return (r3ShapeId){ 0 };
	}

	if ( world->shapes.count == R3_MAX_SHAPES && world->shapeIdPool.freeArray.count == 0 )
	{
		R3_ASSERT( false );
		return r3_nullShapeId;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_staticBody && ( shapeType == r3_compoundShape || shapeType == r3_heightShape ) )
	{
		// Compound and height shapes must be on static bodies.
		return r3_nullShapeId;
	}

	world->locked = true;

	r3WorldTransform bodyTransform = r3GetBodyTransformQuick( world, body );

	r3Shape* shape =
		r3CreateShapeInternal( world, body, bodyTransform, def, geometry, shapeType, transform, scale, haveTransform );

	if ( shape == NULL )
	{
		world->locked = false;
		return r3_nullShapeId;
	}

	if ( def->updateBodyMass == true )
	{
		r3UpdateBodyMassData( world, body );
	}
	else if ( ( body->flags & r3_dirtyMass ) == 0 )
	{
		body->flags |= r3_dirtyMass;
		r3SyncBodyFlags( world, body );
	}

	r3ValidateSolverSets( world );

	r3ShapeId id = { shape->id + 1, bodyId.world0, shape->generation };

	world->locked = false;

	return id;
}

r3ShapeId r3CreateSphereShape( r3BodyId bodyId, const r3ShapeDef* def, const r3Sphere* sphere )
{
	r3ShapeId shapeId = r3CreateShape( bodyId, def, sphere, r3_sphereShape, r3Transform_identity, r3Vec3_one, false );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL )
		{
			R3_REC_CREATE( world, CreateSphereShape, shapeId, bodyId, *def, *sphere );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateCapsuleShape( r3BodyId bodyId, const r3ShapeDef* def, const r3Capsule* capsule )
{
	float lengthSqr = r3DistanceSquared( capsule->center1, capsule->center2 );
	r3ShapeId shapeId;
	if ( lengthSqr <= R3_LINEAR_SLOP * R3_LINEAR_SLOP )
	{
		r3Sphere sphere = { r3Lerp( capsule->center1, capsule->center2, 0.5f ), capsule->radius };
		shapeId = r3CreateShape( bodyId, def, &sphere, r3_sphereShape, r3Transform_identity, r3Vec3_one, false );
	}
	else
	{
		shapeId = r3CreateShape( bodyId, def, capsule, r3_capsuleShape, r3Transform_identity, r3Vec3_one, false );
	}
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL )
		{
			R3_REC_CREATE( world, CreateCapsuleShape, shapeId, bodyId, *def, *capsule );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateHullShape( r3BodyId bodyId, const r3ShapeDef* def, const r3HullData* hull )
{
	R3_VALIDATE( r3IsValidHull( hull ) );
	R3_ASSERT( hull->version == R3_HULL_VERSION );
	R3_ASSERT( hull->hash != 0 );

	if ( hull->version != R3_HULL_VERSION )
	{
		return r3_nullShapeId;
	}

	r3ShapeId shapeId = r3CreateShape( bodyId, def, hull, r3_hullShape, r3Transform_identity, r3Vec3_one, false );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL && world->recording != NULL )
		{
			uint32_t geometryId = r3RecInternHull( world->recording, hull );
			r3RecArgs_CreateHullShape createArgs = { bodyId, *def, geometryId };
			r3RecWriteRet_CreateHullShape( world->recording, &createArgs, shapeId );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateTransformedHullShape( r3BodyId bodyId, const r3ShapeDef* def, const r3HullData* hull, r3Transform transform,
										r3Vec3 scale )
{
	R3_VALIDATE( r3IsValidHull( hull ) );
	R3_ASSERT( hull->version == R3_HULL_VERSION );
	R3_ASSERT( hull->hash != 0 );

	if ( hull->version != R3_HULL_VERSION )
	{
		return r3_nullShapeId;
	}

	r3ShapeId shapeId = r3CreateShape( bodyId, def, hull, r3_hullShape, transform, scale, true );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL && world->recording != NULL )
		{
			// The transform and scale are baked into fresh hull data at create time. Record the baked hull
			// as a plain hull shape so replay rebuilds identical geometry with no rebake, and the keyframe
			// registry, which interns the live baked hull, stays seeded.
			r3Shape* shape = r3Array_Get( world->shapes, shapeId.index1 - 1 );
			uint32_t geometryId = r3RecInternHull( world->recording, shape->hull );
			r3RecArgs_CreateHullShape createArgs = { bodyId, *def, geometryId };
			r3RecWriteRet_CreateHullShape( world->recording, &createArgs, shapeId );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateMeshShape( r3BodyId bodyId, const r3ShapeDef* def, const r3MeshData* mesh, r3Vec3 scale )
{
	R3_VALIDATE( r3IsValidMesh( mesh ) );
	R3_ASSERT( mesh->version == R3_MESH_VERSION );
	R3_ASSERT( mesh->hash != 0 );

	if ( mesh->version != R3_MESH_VERSION )
	{
		return r3_nullShapeId;
	}

	r3ShapeId shapeId = r3CreateShape( bodyId, def, mesh, r3_meshShape, r3Transform_identity, scale, true );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL && world->recording != NULL )
		{
			uint32_t geometryId = r3RecInternMesh( world->recording, mesh );
			r3RecArgs_CreateMeshShape createArgs = { bodyId, *def, geometryId, scale };
			r3RecWriteRet_CreateMeshShape( world->recording, &createArgs, shapeId );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateHeightFieldShape( r3BodyId bodyId, const r3ShapeDef* def, const r3HeightFieldData* heightField )
{
	R3_ASSERT( heightField->version == R3_HEIGHT_FIELD_VERSION );
	R3_ASSERT( heightField->hash != 0 );

	if ( heightField->version != R3_HEIGHT_FIELD_VERSION )
	{
		return r3_nullShapeId;
	}

	r3ShapeId shapeId = r3CreateShape( bodyId, def, heightField, r3_heightShape, r3Transform_identity, r3Vec3_one, false );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL && world->recording != NULL )
		{
			uint32_t geometryId = r3RecInternHeightField( world->recording, heightField );
			r3RecArgs_CreateHeightFieldShape createArgs = { bodyId, *def, geometryId };
			r3RecWriteRet_CreateHeightFieldShape( world->recording, &createArgs, shapeId );
		}
	}
	return shapeId;
}

r3ShapeId r3CreateBakedCompoundShape( r3BodyId bodyId, r3ShapeDef* def, const r3CompoundData* compound )
{
	R3_ASSERT( compound->version == R3_COMPOUND_VERSION );

	if ( compound->version != R3_COMPOUND_VERSION )
	{
		return r3_nullShapeId;
	}

	r3ShapeId shapeId = r3CreateShape( bodyId, def, compound, r3_compoundShape, r3Transform_identity, r3Vec3_one, false );
	if ( shapeId.index1 != 0 )
	{
		r3World* world = r3GetUnlockedWorld( bodyId.world0 );
		if ( world != NULL && world->recording != NULL )
		{
			uint32_t geometryId = r3RecInternCompound( world->recording, compound );
			r3RecArgs_CreateCompoundShape createArgs = { bodyId, *def, geometryId };
			r3RecWriteRet_CreateCompoundShape( world->recording, &createArgs, shapeId );
		}
	}
	return shapeId;
}

// Destroy a shape on a body. This doesn't need to be called when destroying a body.
static void r3DestroyShapeInternal( r3World* world, r3Shape* shape, r3Body* body, bool wakeBodies )
{
	int shapeId = shape->id;

	if ( shape->type == r3_compoundShape )
	{
		R3_ASSERT( world->compoundShapeCount > 0 );
		world->compoundShapeCount -= 1;
	}

	// Remove the shape from the body's doubly linked list.
	if ( shape->prevShapeId != R3_NULL_INDEX )
	{
		r3Shape* prevShape = r3Array_Get( world->shapes, shape->prevShapeId );
		prevShape->nextShapeId = shape->nextShapeId;
	}

	if ( shape->nextShapeId != R3_NULL_INDEX )
	{
		r3Shape* nextShape = r3Array_Get( world->shapes, shape->nextShapeId );
		nextShape->prevShapeId = shape->prevShapeId;
	}

	if ( shapeId == body->headShapeId )
	{
		body->headShapeId = shape->nextShapeId;
	}

	body->shapeCount -= 1;

	// Remove from broad-phase.
	r3DestroyShapeProxy( shape, &world->broadPhase );

	// Destroy any contacts associated with the shape.
	int contactKey = body->headContactKey;
	while ( contactKey != R3_NULL_INDEX )
	{
		int contactId = contactKey >> 1;
		int edgeIndex = contactKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contactKey = contact->edges[edgeIndex].nextKey;

		if ( contact->shapeIdA == shapeId || contact->shapeIdB == shapeId )
		{
			r3DestroyContact( world, contact, wakeBodies );
		}
	}

	if ( shape->sensorIndex != R3_NULL_INDEX )
	{
		r3Sensor* sensor = r3Array_Get( world->sensors, shape->sensorIndex );
		for ( int i = 0; i < sensor->overlaps2.count; ++i )
		{
			r3Visitor* ref = sensor->overlaps2.data + i;
			r3SensorEndTouchEvent event = {
				.sensorShapeId =
					{
						.index1 = shapeId + 1,
						.world0 = world->worldId,
						.generation = shape->generation,
					},
				.visitorShapeId =
					{
						.index1 = ref->shapeId + 1,
						.world0 = world->worldId,
						.generation = ref->generation,
					},
			};

			r3Array_Push( world->sensorEndEvents[world->endEventArrayIndex], event );
		}

		// Destroy sensor
		r3Array_Destroy( sensor->hits );
		r3Array_Destroy( sensor->overlaps1 );
		r3Array_Destroy( sensor->overlaps2 );

		int movedIndex = r3Array_RemoveSwap( world->sensors, shape->sensorIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			// Fixup moved sensor
			r3Sensor* movedSensor = r3Array_Get( world->sensors, shape->sensorIndex );
			r3Shape* otherSensorShape = r3Array_Get( world->shapes, movedSensor->shapeId );
			otherSensorShape->sensorIndex = shape->sensorIndex;
		}
	}

	// Destroy every shape member from r3Alloc
	r3DestroyShapeAllocations( world, shape );

	// Return shape to free list.
	r3FreeId( &world->shapeIdPool, shapeId );
	shape->id = R3_NULL_INDEX;

	r3ValidateSolverSets( world );
}

void r3DestroyShape( r3ShapeId shapeId, bool updateBodyMass )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, DestroyShape, shapeId, updateBodyMass );

	world->locked = true;

	r3Shape* shape = r3GetShape( world, shapeId );

	// need to wake bodies because this might be a static body
	bool wakeBodies = true;

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	r3DestroyShapeInternal( world, shape, body, wakeBodies );

	if ( updateBodyMass == true )
	{
		r3UpdateBodyMassData( world, body );
	}

	world->locked = false;
}

r3AABB r3ComputeShapeAABB( const r3Shape* shape, r3Transform transform )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return r3ComputeCapsuleAABB( &shape->capsule, transform );

		case r3_compoundShape:
			return r3ComputeCompoundAABB( shape->compound, transform );

		case r3_heightShape:
			return r3ComputeHeightFieldAABB( shape->heightField, transform );

		case r3_hullShape:
			return r3ComputeHullAABB( shape->hull, transform );

		case r3_meshShape:
			return r3ComputeMeshAABB( shape->mesh.data, transform, shape->mesh.scale );

		case r3_sphereShape:
			return r3ComputeSphereAABB( &shape->sphere, transform );

		default:
		{
			R3_ASSERT( false );
			r3AABB empty = { transform.p, transform.p };
			return empty;
		}
	}
}

r3AABB r3ComputeFatShapeAABB( const r3Shape* shape, r3WorldTransform transform, float extra )
{
	r3Vec3 r = { extra, extra, extra };
#if defined( RBOX3D_DOUBLE_PRECISION )
	// Build the box in the body local frame, inflate, then translate by the double origin and
	// round outward. Inflating before the single rounding matters far from the origin where the
	// float margin would otherwise vanish.
	r3Transform rotation = { r3Vec3_zero, transform.q };
	r3AABB localBox = r3ComputeShapeAABB( shape, rotation );
	localBox.lowerBound = r3Sub( localBox.lowerBound, r );
	localBox.upperBound = r3Add( localBox.upperBound, r );
	return r3OffsetAABB( localBox, transform.p );
#else
	r3AABB aabb = r3ComputeShapeAABB( shape, transform );
	aabb.lowerBound = r3Sub( aabb.lowerBound, r );
	aabb.upperBound = r3Add( aabb.upperBound, r );
	return aabb;
#endif
}

r3AABB r3ComputeSweptShapeAABB( const r3Shape* shape, const r3Sweep* sweep, float time )
{
	R3_ASSERT( 0.0f <= time && time <= 1.0f );
	r3Transform xf1 = { r3Sub( sweep->c1, r3RotateVector( sweep->q1, sweep->localCenter ) ), sweep->q1 };
	r3Transform xf2 = r3GetSweepTransform( sweep, time );

	switch ( shape->type )
	{
		case r3_capsuleShape:
			return r3ComputeSweptCapsuleAABB( &shape->capsule, xf1, xf2 );

		case r3_hullShape:
			return r3ComputeSweptHullAABB( shape->hull, xf1, xf2 );

		case r3_sphereShape:
			return r3ComputeSweptSphereAABB( &shape->sphere, xf1, xf2 );

		default:
			R3_ASSERT( false );
			return (r3AABB){ xf1.p, xf1.p };
	}
}

r3Vec3 r3GetShapeCentroid( const r3Shape* shape )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return r3Lerp( shape->capsule.center1, shape->capsule.center2, 0.5f );
		case r3_compoundShape:
		{
			r3AABB aabb = r3ComputeCompoundAABB( shape->compound, r3Transform_identity );
			return r3AABB_Center( aabb );
		}
		case r3_sphereShape:
			return shape->sphere.center;
		case r3_hullShape:
			return shape->hull->center;
		case r3_meshShape:
		{
			r3AABB aabb = r3ComputeMeshAABB( shape->mesh.data, r3Transform_identity, shape->mesh.scale );
			return r3AABB_Center( aabb );
		}
		case r3_heightShape:
		{
			r3AABB aabb = r3ComputeHeightFieldAABB( shape->heightField, r3Transform_identity );
			return r3AABB_Center( aabb );
		}
		default:
			return r3Vec3_zero;
	}
}

float r3GetShapeArea( const r3Shape* shape )
{
	// todo_erin fix these
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return 2.0f * r3Length( r3Sub( shape->capsule.center1, shape->capsule.center2 ) ) +
				   2.0f * R3_PI * shape->capsule.radius;

		case r3_hullShape:
			return shape->hull->surfaceArea;

		case r3_sphereShape:
			return 2.0f * R3_PI * shape->sphere.radius;

		default:
			return 0.0f;
	}
}

// This projects the shape surface area onto a plane
float r3GetShapeProjectedArea( const r3Shape* shape, r3Vec3 planeNormal )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
		{
			float radius = shape->capsule.radius;
			r3Vec3 axis = r3Sub( shape->capsule.center2, shape->capsule.center1 );
			float projectedLength = r3Length( r3Cross( axis, planeNormal ) );
			float cylinderArea = 2.0f * radius * projectedLength;
			float sphereArea = R3_PI * radius * radius;
			return sphereArea + cylinderArea;
		}

		case r3_hullShape:
			return r3ComputeHullProjectedArea( shape->hull, planeNormal );

		case r3_sphereShape:
			return R3_PI * shape->sphere.radius * shape->sphere.radius;

		default:
			return 0.0f;
	}
}

static float r3RollingRadius( const r3Shape* shape )
{
	switch ( shape->type )
	{
		case r3_sphereShape:
			return shape->sphere.radius;
		case r3_capsuleShape:
			return shape->capsule.radius;
		case r3_hullShape:
			return 0.25f * shape->hull->innerRadius;
		default:
			return 0.0f;
	}
}

float r3ContactRollingLength( const r3Shape* a, const r3Shape* b, const r3SurfaceMaterial* ma,
							  const r3SurfaceMaterial* mb )
{
	float resistance = r3MaxFloat( ma->rollingResistance, mb->rollingResistance );
	return resistance > 0.0f ? resistance * r3MaxFloat( r3RollingRadius( a ), r3RollingRadius( b ) )
							 : 0.0f;
}

r3MassData r3ComputeShapeMass( const r3Shape* shape )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return r3ComputeCapsuleMass( &shape->capsule, shape->density );

		case r3_hullShape:
			return r3ComputeHullMass( shape->hull, shape->density );

		case r3_sphereShape:
			return r3ComputeSphereMass( &shape->sphere, shape->density );

		default:
			return (r3MassData){ 0 };
	}
}

r3ShapeExtent r3ComputeShapeExtent( const r3Shape* shape, r3Vec3 localCenter )
{
	r3ShapeExtent extent = { 0 };

	switch ( shape->type )
	{
		case r3_capsuleShape:
		{
			float radius = shape->capsule.radius;
			extent.minExtent = radius;
			r3Vec3 c1 = r3Sub( shape->capsule.center1, localCenter );
			r3Vec3 c2 = r3Sub( shape->capsule.center2, localCenter );
			r3Vec3 r = { radius, radius, radius };
			extent.maxExtent = r3Add( r3Max( r3Abs( c1 ), r3Abs( c2 ) ), r );
		}
		break;

		case r3_compoundShape:
		{
			// This is shouldn't be needed but here for completeness
			r3AABB aabb = r3ComputeCompoundAABB( shape->compound, r3Transform_identity );
			float r1 = r3Length( r3Sub( aabb.lowerBound, localCenter ) );
			float r2 = r3Length( r3Sub( aabb.upperBound, localCenter ) );
			extent.minExtent = r3MinFloat( r1, r2 );
			r3Vec3 p = r3FarthestPointOnAABB( aabb, localCenter );
			extent.maxExtent = r3Abs( r3Sub( p, localCenter ) );
		}
		break;

		case r3_sphereShape:
		{
			float radius = shape->sphere.radius;
			extent.minExtent = radius;
			r3Vec3 h = r3Abs( r3Sub( shape->sphere.center, localCenter ) );
			r3Vec3 r = { radius, radius, radius };
			extent.maxExtent = r3Add( h, r );
		}
		break;

		case r3_hullShape:
			extent = r3ComputeHullExtent( shape->hull, localCenter );
			break;

		case r3_meshShape:
		{
			// This is needed for kinematic mesh sleeping
			r3AABB aabb = r3ComputeMeshAABB( shape->mesh.data, r3Transform_identity, shape->mesh.scale );
			float r1 = r3Length( r3Sub( aabb.lowerBound, localCenter ) );
			float r2 = r3Length( r3Sub( aabb.upperBound, localCenter ) );
			extent.minExtent = r3MinFloat( r1, r2 );
			r3Vec3 p = r3FarthestPointOnAABB( aabb, localCenter );
			extent.maxExtent = r3Abs( r3Sub( p, localCenter ) );
		}
		break;

		default:
			break;
	}

	return extent;
}

float r3ComputeShapeMinExtent( const r3Shape* shape, r3Vec3 localCenter )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return shape->capsule.radius;

		case r3_sphereShape:
			return shape->sphere.radius;

		case r3_hullShape:
			return shape->hull->innerRadius;

		default:
			return r3ComputeShapeExtent( shape, localCenter ).minExtent;
	}
}

r3CastOutput r3RayCastShape( const r3Shape* shape, r3Transform transform, const r3RayCastInput* input )
{
	r3RayCastInput localInput = *input;
	localInput.origin = r3InvTransformPoint( transform, input->origin );
	localInput.translation = r3InvRotateVector( transform.q, input->translation );

	r3CastOutput output = { 0 };
	switch ( shape->type )
	{
		case r3_capsuleShape:
			output = r3RayCastCapsule( &shape->capsule, &localInput );
			break;
		case r3_compoundShape:
			output = r3RayCastCompound( shape->compound, &localInput );
			break;
		case r3_sphereShape:
			output = r3RayCastSphere( &shape->sphere, &localInput );
			break;
		case r3_hullShape:
			output = r3RayCastHull( shape->hull, &localInput );
			break;
		case r3_meshShape:
			output = r3RayCastMesh( &shape->mesh, &localInput );
			break;
		case r3_heightShape:
			output = r3RayCastHeightField( shape->heightField, &localInput );
			break;
		default:
			return output;
	}

	output.point = r3TransformPoint( transform, output.point );
	output.normal = r3RotateVector( transform.q, output.normal );
	return output;
}

r3CastOutput r3ShapeCastShape( const r3Shape* shape, r3Transform transform, const r3ShapeCastInput* input )
{
	r3ShapeCastInput localInput = *input;
	r3Vec3 localPoints[R3_MAX_SHAPE_CAST_POINTS];

	localInput.proxy.count = r3MinInt( input->proxy.count, R3_MAX_SHAPE_CAST_POINTS );
	for ( int i = 0; i < localInput.proxy.count; ++i )
	{
		localPoints[i] = r3InvTransformPoint( transform, input->proxy.points[i] );
	}

	localInput.proxy.points = localPoints;
	localInput.translation = r3InvRotateVector( transform.q, input->translation );

	r3CastOutput output = { 0 };
	switch ( shape->type )
	{
		case r3_capsuleShape:
			output = r3ShapeCastCapsule( &shape->capsule, &localInput );
			break;

		case r3_compoundShape:
			output = r3ShapeCastCompound( shape->compound, &localInput );
			break;

		case r3_heightShape:
			output = r3ShapeCastHeightField( shape->heightField, &localInput );
			break;

		case r3_hullShape:
			output = r3ShapeCastHull( shape->hull, &localInput );
			break;

		case r3_meshShape:
			output = r3ShapeCastMesh( &shape->mesh, &localInput );
			break;

		case r3_sphereShape:
			output = r3ShapeCastSphere( &shape->sphere, &localInput );
			break;
		default:
			return output;
	}

	output.point = r3TransformPoint( transform, output.point );
	output.normal = r3RotateVector( transform.q, output.normal );
	return output;
}

bool r3OverlapShape( const r3Shape* shape, r3Transform transform, const r3ShapeProxy* proxy )
{
	r3ShapeType type = shape->type;
	switch ( type )
	{
		case r3_capsuleShape:
			return r3OverlapCapsule( &shape->capsule, transform, proxy );

		case r3_compoundShape:
			return r3OverlapCompound( shape->compound, transform, proxy );

		case r3_heightShape:
			return r3OverlapHeightField( shape->heightField, transform, proxy );

		case r3_hullShape:
			return r3OverlapHull( shape->hull, transform, proxy );

		case r3_meshShape:
			return r3OverlapMesh( &shape->mesh, transform, proxy );

		case r3_sphereShape:
			return r3OverlapSphere( &shape->sphere, transform, proxy );

		default:
			R3_ASSERT( false );
			return false;
	}
}

int r3CollideMover( r3PlaneResult* planes, int planeCapacity, const r3Shape* shape, r3Transform transform,
					const r3Capsule* mover )
{
	if ( planeCapacity == 0 )
	{
		return 0;
	}

	r3Capsule localMover;
	localMover.center1 = r3InvTransformPoint( transform, mover->center1 );
	localMover.center2 = r3InvTransformPoint( transform, mover->center2 );
	localMover.radius = mover->radius;

	int planeCount = 0;
	switch ( shape->type )
	{
		case r3_capsuleShape:
			planeCount = r3CollideMoverAndCapsule( planes, &shape->capsule, &localMover );
			break;

		case r3_compoundShape:
			planeCount = r3CollideMoverAndCompound( planes, planeCapacity, shape->compound, &localMover );
			break;

		case r3_sphereShape:
			planeCount = r3CollideMoverAndSphere( planes, &shape->sphere, &localMover );
			break;

		case r3_hullShape:
			planeCount = r3CollideMoverAndHull( planes, shape->hull, &localMover );
			break;

		case r3_meshShape:
			planeCount = r3CollideMoverAndMesh( planes, planeCapacity, &shape->mesh, &localMover );
			break;

		case r3_heightShape:
			planeCount = r3CollideMoverAndHeightField( planes, planeCapacity, shape->heightField, &localMover );
			break;

		default:
			R3_ASSERT( false );
			break;
	}

	for ( int i = 0; i < planeCount; ++i )
	{
		planes[i].plane.normal = r3RotateVector( transform.q, planes[i].plane.normal );
		planes[i].point = r3TransformPoint( transform, planes[i].point );
		planes[i].materialIndex = r3ClampInt( planes[i].materialIndex, 0, shape->materialCount - 1 );
	}

	return planeCount;
}

void r3CreateShapeProxy( r3World* world, r3Shape* shape, r3BodyType type, r3WorldTransform transform, bool forcePairCreation )
{
	R3_ASSERT( shape->proxyKey == R3_NULL_INDEX );

	r3AABB* fatAABB = world->fatAABBs.data + shape->id;
	r3UpdateShapeAABBs( world, shape, fatAABB, transform, type );

	// Create proxies in the broad-phase.
	shape->proxyKey = r3BroadPhase_CreateProxy( &world->broadPhase, type, *fatAABB, shape->filter.categoryBits, shape->id,
												forcePairCreation );
	R3_ASSERT( R3_PROXY_TYPE( shape->proxyKey ) < r3_bodyTypeCount );
}

void r3DestroyShapeProxy( r3Shape* shape, r3BroadPhase* bp )
{
	if ( shape->proxyKey != R3_NULL_INDEX )
	{
		r3BroadPhase_DestroyProxy( bp, shape->proxyKey );
		shape->proxyKey = R3_NULL_INDEX;
	}
}

static void r3DestroyShapeAllocationForShapeChange( r3World* world, r3Shape* shape )
{
	r3ShapeType type = shape->type;
	switch ( type )
	{
		case r3_hullShape:
			r3RemoveHullFromDatabase( world, shape->hull );
			shape->hull = NULL;
			break;

		default:
			break;
	}

	if ( shape->userShape != NULL )
	{
		world->destroyDebugShape( shape->userShape, world->userDebugShapeContext );
		shape->userShape = NULL;
	}
}

void r3DestroyShapeAllocations( r3World* world, r3Shape* shape )
{
	r3DestroyShapeAllocationForShapeChange( world, shape );

	if ( shape->materials != NULL )
	{
		R3_ASSERT( shape->materialCount > 0 );
		r3Free( shape->materials, shape->materialCount * sizeof( r3SurfaceMaterial ) );
		shape->materials = NULL;
		shape->materialCount = 0;
	}

	// Name is stored inline. Sensor data is destroyed elsewhere
}

r3ShapeProxy r3MakeShapeProxy( const r3Shape* shape )
{
	switch ( shape->type )
	{
		case r3_capsuleShape:
			return (r3ShapeProxy){ &shape->capsule.center1, 2, shape->capsule.radius };

		case r3_sphereShape:
			return (r3ShapeProxy){ &shape->sphere.center, 1, shape->sphere.radius };

		case r3_hullShape:
		{
			const r3HullData* hull = shape->hull;
			const r3Vec3* points = r3GetHullPoints( hull );
			return (r3ShapeProxy){ points, hull->vertexCount, 0.0f };
		}

		default:
		{
			R3_ASSERT( false );
			return (r3ShapeProxy){ 0 };
		}
	}
}

r3ShapeProxy r3MakeLocalProxy( const r3ShapeProxy* proxy, r3Transform transform, r3Vec3* buffer )
{
	r3Transform invTransform = r3InvertTransform( transform );
	r3Matrix3 R = r3MakeMatrixFromQuat( invTransform.q );

	int count = r3MinInt( proxy->count, R3_MAX_SHAPE_CAST_POINTS );
	for ( int i = 0; i < count; ++i )
	{
		buffer[i] = r3Add( r3MulMV( R, proxy->points[i] ), invTransform.p );
	}

	return (r3ShapeProxy){
		.points = buffer,
		.count = count,
		.radius = proxy->radius,
	};
}

r3AABB r3ComputeProxyAABB( const r3ShapeProxy* proxy )
{
	const r3Vec3* points = proxy->points;
	r3AABB aabb = {
		.lowerBound = points[0],
		.upperBound = points[0],
	};

	for ( int i = 1; i < proxy->count; ++i )
	{
		aabb.lowerBound = r3Min( aabb.lowerBound, points[i] );
		aabb.upperBound = r3Max( aabb.upperBound, points[i] );
	}

	r3Vec3 r = { proxy->radius, proxy->radius, proxy->radius };
	aabb.lowerBound = r3Sub( aabb.lowerBound, r );
	aabb.upperBound = r3Add( aabb.upperBound, r );
	return aabb;
}

r3BodyId r3Shape_GetBody( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return r3MakeBodyId( world, shape->bodyId );
}

r3WorldId r3Shape_GetWorld( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	return (r3WorldId){ (uint16_t)( shapeId.world0 + 1 ), world->generation };
}

void r3Shape_SetUserData( r3ShapeId shapeId, void* userData )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	shape->userData = userData;
}

void* r3Shape_GetUserData( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->userData;
}

void r3Shape_SetName( r3ShapeId shapeId, const char* name )
{
	r3World* world = r3GetWorld( shapeId.world0 );

	R3_REC( world, ShapeSetName, shapeId, name );

	r3Shape* shape = r3GetShape( world, shapeId );
	shape->nameId = r3AddName( &world->names, name );
}

const char* r3Shape_GetName( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return r3FindNameWithDefault( &world->names, shape->nameId, "" );
}

bool r3Shape_IsSensor( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->sensorIndex != R3_NULL_INDEX;
}

r3WorldCastOutput r3Shape_RayCast( r3ShapeId shapeId, r3Pos origin, r3Vec3 translation )
{
	R3_ASSERT( r3IsValidPosition( origin ) );
	R3_ASSERT( r3IsValidVec3( translation ) );

	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );

	r3Body* body = world->bodies.data + shape->bodyId;
	const r3BodySim* sim = r3GetBodySim( world, body );

	return r3RayCastBodyShape( world, body, sim, shape, NULL, origin, translation, 1.0f );
}

void r3Shape_SetDensity( r3ShapeId shapeId, float density, bool updateBodyMass )
{
	R3_ASSERT( r3IsValidFloat( density ) && density >= 0.0f );

	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeSetDensity, shapeId, density, updateBodyMass );

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( density == shape->density )
	{
		// early return to avoid expensive function
		return;
	}

	shape->density = density;

	if ( updateBodyMass == true )
	{
		r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
		r3UpdateBodyMassData( world, body );
	}
}

float r3Shape_GetDensity( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->density;
}

void r3Shape_SetFriction( r3ShapeId shapeId, float friction )
{
	R3_ASSERT( r3IsValidFloat( friction ) && friction >= 0.0f );
	r3World* world = r3GetWorld( shapeId.world0 );
	R3_REC( world, ShapeSetFriction, shapeId, friction );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type != r3_compoundShape );
	r3GetShapeMaterials( shape )[0].friction = friction;
}

float r3Shape_GetFriction( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return r3GetShapeMaterials( shape )[0].friction;
}

void r3Shape_SetRestitution( r3ShapeId shapeId, float restitution )
{
	R3_ASSERT( r3IsValidFloat( restitution ) && restitution >= 0.0f );
	r3World* world = r3GetWorld( shapeId.world0 );
	R3_REC( world, ShapeSetRestitution, shapeId, restitution );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type != r3_compoundShape );
	r3GetShapeMaterials( shape )[0].restitution = restitution;
}

float r3Shape_GetRestitution( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return r3GetShapeMaterials( shape )[0].restitution;
}

void r3Shape_SetSurfaceMaterial( r3ShapeId shapeId, r3SurfaceMaterial surfaceMaterial )
{
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.friction ) && surfaceMaterial.friction >= 0.0f );
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.restitution ) && surfaceMaterial.restitution >= 0.0f );
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.rollingResistance ) && surfaceMaterial.rollingResistance >= 0.0f );
	R3_ASSERT( r3IsValidVec3( surfaceMaterial.tangentVelocity ) );

	r3World* world = r3GetWorld( shapeId.world0 );
	R3_REC( world, ShapeSetSurfaceMaterial, shapeId, surfaceMaterial );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type != r3_compoundShape );
	r3GetShapeMaterials( shape )[0] = surfaceMaterial;
}

r3SurfaceMaterial r3Shape_GetSurfaceMaterial( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return r3GetShapeMaterials( shape )[0];
}

int r3Shape_GetMeshMaterialCount( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->materialCount;
}

void r3Shape_SetMeshMaterial( r3ShapeId shapeId, r3SurfaceMaterial surfaceMaterial, int index )
{
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.friction ) && surfaceMaterial.friction >= 0.0f );
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.restitution ) && surfaceMaterial.restitution >= 0.0f );
	R3_ASSERT( r3IsValidFloat( surfaceMaterial.rollingResistance ) && surfaceMaterial.rollingResistance >= 0.0f );
	R3_ASSERT( r3IsValidVec3( surfaceMaterial.tangentVelocity ) );

	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );

	R3_ASSERT( 0 <= index && index < shape->materialCount );
	R3_ASSERT( shape->type != r3_compoundShape );

	R3_REC( world, ShapeSetMeshMaterial, shapeId, surfaceMaterial, index );
	r3GetShapeMaterials( shape )[index] = surfaceMaterial;
}

r3SurfaceMaterial r3Shape_GetMeshSurfaceMaterial( r3ShapeId shapeId, int index )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( 0 <= index && index < shape->materialCount );
	return r3GetShapeMaterials( shape )[index];
}

r3Filter r3Shape_GetFilter( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->filter;
}

static void r3ResetProxy( r3World* world, r3Shape* shape, bool wakeBodies, bool destroyProxy )
{
	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );

	int shapeId = shape->id;

	// destroy all contacts associated with this shape
	int contactKey = body->headContactKey;
	while ( contactKey != R3_NULL_INDEX )
	{
		int contactId = contactKey >> 1;
		int edgeIndex = contactKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contactKey = contact->edges[edgeIndex].nextKey;

		if ( contact->shapeIdA == shapeId || contact->shapeIdB == shapeId )
		{
			r3DestroyContact( world, contact, wakeBodies );
		}
	}

	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	if ( shape->proxyKey != R3_NULL_INDEX )
	{
		r3BodyType proxyType = R3_PROXY_TYPE( shape->proxyKey );
		r3AABB* fatAABB = world->fatAABBs.data + shapeId;
		r3UpdateShapeAABBs( world, shape, fatAABB, transform, proxyType );

		if ( destroyProxy )
		{
			r3BroadPhase_DestroyProxy( &world->broadPhase, shape->proxyKey );

			bool forcePairCreation = true;
			shape->proxyKey = r3BroadPhase_CreateProxy( &world->broadPhase, proxyType, *fatAABB, shape->filter.categoryBits,
														shapeId, forcePairCreation );
		}
		else
		{
			r3BroadPhase_MoveProxy( &world->broadPhase, shape->proxyKey, *fatAABB );
		}
	}
	else
	{
		r3BodyType proxyType = body->type;
		r3UpdateShapeAABBs( world, shape, world->fatAABBs.data + shapeId, transform, proxyType );
	}

	r3ValidateSolverSets( world );
}

void r3Shape_SetFilter( r3ShapeId shapeId, r3Filter filter, bool invokeContacts )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeSetFilter, shapeId, filter, invokeContacts );

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( filter.maskBits == shape->filter.maskBits && filter.categoryBits == shape->filter.categoryBits &&
		 filter.groupIndex == shape->filter.groupIndex )
	{
		return;
	}

	shape->filter = filter;

	if ( invokeContacts )
	{
		world->locked = true;
		bool wakeBodies = true;

		// If the category bits change, I need to destroy the proxy because it affects the tree sorting.
		bool destroyProxy = filter.categoryBits == shape->filter.categoryBits;

		// need to wake bodies because a filter change may destroy contacts
		r3ResetProxy( world, shape, wakeBodies, destroyProxy );
		world->locked = false;
	}

	// note: this does not immediately update sensor overlaps. Instead sensor
	// overlaps are updated the next time step
}

void r3Shape_EnableSensorEvents( r3ShapeId shapeId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeEnableSensorEvents, shapeId, flag );

	r3Shape* shape = r3GetShape( world, shapeId );
	shape->flags = flag ? shape->flags | r3_enableSensorEvents : shape->flags & ~r3_enableSensorEvents;
}

bool r3Shape_AreSensorEventsEnabled( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->flags & r3_enableSensorEvents;
}

void r3Shape_EnableContactEvents( r3ShapeId shapeId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeEnableContactEvents, shapeId, flag );

	r3Shape* shape = r3GetShape( world, shapeId );
	shape->flags = flag ? shape->flags | r3_enableContactEvents : shape->flags & ~r3_enableContactEvents;
}

bool r3Shape_AreContactEventsEnabled( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->flags & r3_enableContactEvents;
}

void r3Shape_EnablePreSolveEvents( r3ShapeId shapeId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeEnablePreSolveEvents, shapeId, flag );

	r3Shape* shape = r3GetShape( world, shapeId );
	shape->flags = flag ? shape->flags | r3_enablePreSolveEvents : shape->flags & ~r3_enablePreSolveEvents;
}

bool r3Shape_ArePreSolveEventsEnabled( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->flags & r3_enablePreSolveEvents;
}

void r3Shape_EnableHitEvents( r3ShapeId shapeId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeEnableHitEvents, shapeId, flag );

	r3Shape* shape = r3GetShape( world, shapeId );
	shape->flags = flag ? shape->flags | r3_enableHitEvents : shape->flags & ~r3_enableHitEvents;
}

bool r3Shape_AreHitEventsEnabled( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->flags & r3_enableHitEvents;
}

r3ShapeType r3Shape_GetType( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	return shape->type;
}

r3Sphere r3Shape_GetSphere( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_sphereShape );
	return shape->sphere;
}

r3Capsule r3Shape_GetCapsule( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_capsuleShape );
	return shape->capsule;
}

const r3HullData* r3Shape_GetHull( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_hullShape );
	return shape->hull;
}

r3Mesh r3Shape_GetMesh( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_meshShape );
	return shape->mesh;
}

const r3HeightFieldData* r3Shape_GetHeightField( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_heightShape );
	return shape->heightField;
}

const r3CompoundData* r3Shape_GetCompound( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	r3Shape* shape = r3GetShape( world, shapeId );
	R3_ASSERT( shape->type == r3_compoundShape );
	return shape->compound;
}

void r3Shape_SetSphere( r3ShapeId shapeId, const r3Sphere* sphere )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeSetSphere, shapeId, *sphere );

	world->locked = true;

	r3Shape* shape = r3GetShape( world, shapeId );

	r3DestroyShapeAllocationForShapeChange( world, shape );

	shape->sphere = *sphere;
	shape->type = r3_sphereShape;
	shape->aabbMargin = r3ComputeShapeMargin( shape );

	// need to wake bodies so they can react to the shape change
	bool wakeBodies = true;
	bool destroyProxy = true;
	r3ResetProxy( world, shape, wakeBodies, destroyProxy );

	world->locked = false;
}

void r3Shape_SetCapsule( r3ShapeId shapeId, const r3Capsule* capsule )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeSetCapsule, shapeId, *capsule );

	world->locked = true;

	r3Shape* shape = r3GetShape( world, shapeId );

	r3DestroyShapeAllocationForShapeChange( world, shape );

	shape->capsule = *capsule;
	shape->type = r3_capsuleShape;
	shape->aabbMargin = r3ComputeShapeMargin( shape );

	// need to wake bodies so they can react to the shape change
	bool wakeBodies = true;
	bool destroyProxy = true;
	r3ResetProxy( world, shape, wakeBodies, destroyProxy );

	world->locked = false;
}

void r3Shape_SetHull( r3ShapeId shapeId, const r3HullData* hull )
{
	R3_VALIDATE( r3IsValidHull( hull ) );
	R3_VALIDATE( hull->hash != 0 );

	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	world->locked = true;

	r3Shape* shape = r3GetShape( world, shapeId );

	// Acquire the new hull before releasing the old so the input may safely alias
	// the shape's current shared data.
	const r3HullData* data = r3AddHullToDatabase( world, hull );

	// Same shared hull, avoid destroying contacts and recreating the proxy
	if ( shape->type == r3_hullShape && data == shape->hull )
	{
		r3RemoveHullFromDatabase( world, data );
		world->locked = false;
		return;
	}

	if ( world->recording != NULL )
	{
		// Intern the shared hull.
		uint32_t geometryId = r3RecInternHull( world->recording, data );
		r3RecArgs_ShapeSetHull setArgs = { shapeId, geometryId };
		r3RecWrite_ShapeSetHull( world->recording, &setArgs );
	}

	r3DestroyShapeAllocationForShapeChange( world, shape );

	shape->hull = data;
	shape->type = r3_hullShape;
	shape->aabbMargin = r3ComputeShapeMargin( shape );

	// need to wake bodies so they can react to the shape change
	bool wakeBodies = true;
	bool destroyProxy = true;
	r3ResetProxy( world, shape, wakeBodies, destroyProxy );

	world->locked = false;
}

void r3Shape_SetMesh( r3ShapeId shapeId, const r3MeshData* meshData, r3Vec3 scale )
{
	R3_ASSERT( r3IsValidVec3( scale ) );
	R3_ASSERT( meshData != NULL && r3IsValidMesh( meshData ) );

	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	world->locked = true;

	if ( world->recording != NULL )
	{
		uint32_t geometryId = r3RecInternMesh( world->recording, meshData );
		r3RecArgs_ShapeSetMesh setArgs = { shapeId, geometryId, scale };
		r3RecWrite_ShapeSetMesh( world->recording, &setArgs );
	}

	r3Shape* shape = r3GetShape( world, shapeId );

	r3DestroyShapeAllocationForShapeChange( world, shape );

	shape->mesh.data = meshData;
	shape->mesh.scale = r3SafeScale( scale );
	shape->type = r3_meshShape;
	shape->aabbMargin = r3ComputeShapeMargin( shape );

	// need to wake bodies so they can react to the shape change
	bool wakeBodies = true;
	bool destroyProxy = true;
	r3ResetProxy( world, shape, wakeBodies, destroyProxy );

	world->locked = false;
}

int r3Shape_GetContactCapacity( r3ShapeId shapeId )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( shape->sensorIndex != R3_NULL_INDEX )
	{
		return 0;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );

	// Conservative and fast
	return body->contactCount;
}

int r3Shape_GetContactData( r3ShapeId shapeId, r3ContactData* contactData, int capacity )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( shape->sensorIndex != R3_NULL_INDEX )
	{
		return 0;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	int contactKey = body->headContactKey;
	int index = 0;
	while ( contactKey != R3_NULL_INDEX && index < capacity )
	{
		int contactId = contactKey >> 1;
		int edgeIndex = contactKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );

		// Does contact involve this shape and is it touching?
		if ( ( contact->shapeIdA == shapeId.index1 - 1 || contact->shapeIdB == shapeId.index1 - 1 ) &&
			 ( contact->flags & r3_contactTouchingFlag ) != 0 )
		{
			r3Shape* shapeA = world->shapes.data + contact->shapeIdA;
			r3Shape* shapeB = world->shapes.data + contact->shapeIdB;

			contactData[index].contactId = (r3ContactId){ contact->contactId + 1, shapeId.world0, 0, contact->generation };
			contactData[index].shapeIdA = (r3ShapeId){ shapeA->id + 1, shapeId.world0, shapeA->generation };
			contactData[index].shapeIdB = (r3ShapeId){ shapeB->id + 1, shapeId.world0, shapeB->generation };
			contactData[index].manifolds = contact->manifolds;
			contactData[index].manifoldCount = contact->manifoldCount;
			index += 1;
		}

		contactKey = contact->edges[edgeIndex].nextKey;
	}

	R3_ASSERT( index <= capacity );

	return index;
}

int r3Shape_GetSensorCapacity( r3ShapeId shapeId )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( shape->sensorIndex == R3_NULL_INDEX )
	{
		return 0;
	}

	r3Sensor* sensor = r3Array_Get( world->sensors, shape->sensorIndex );
	return sensor->overlaps2.count;
}

int r3Shape_GetSensorData( r3ShapeId shapeId, r3ShapeId* visitorIds, int capacity )
{
	r3World* world = r3GetUnlockedWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	if ( shape->sensorIndex == R3_NULL_INDEX )
	{
		return 0;
	}

	r3Sensor* sensor = r3Array_Get( world->sensors, shape->sensorIndex );

	int count = r3MinInt( sensor->overlaps2.count, capacity );
	r3Visitor* refs = sensor->overlaps2.data;
	for ( int i = 0; i < count; ++i )
	{
		r3ShapeId visitorId = {
			.index1 = refs[i].shapeId + 1,
			.world0 = shapeId.world0,
			.generation = refs[i].generation,
		};

		visitorIds[i] = visitorId;
	}

	return count;
}

r3AABB r3Shape_GetAABB( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return (r3AABB){ 0 };
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	return r3ComputeShapeQueryAABB( world, body, r3GetBodySim( world, body ), shape );
}

r3MassData r3Shape_ComputeMassData( r3ShapeId shapeId )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return (r3MassData){ 0 };
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	return r3ComputeShapeMass( shape );
}

r3Vec3 r3Shape_GetClosestPoint( r3ShapeId shapeId, r3Vec3 target )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return r3Vec3_zero;
	}

	r3Shape* shape = r3GetShape( world, shapeId );
	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );
	r3Vec3 point;
	float distance;
	if ( r3ClosestPointOnContractedShape( world, body, sim, shape, target, true, &point,
										  &distance ) )
	{
		return point;
	}
	// Low level closest point query is a documented float carve-out far from the origin
	r3Transform transform = r3ToRelativeTransform( sim->transform, r3Pos_zero );

	r3DistanceInput input;
	input.proxyA = r3MakeShapeProxy( shape );
	input.proxyB = (r3ShapeProxy){ &target, 1, 0.0f };
	input.transform = r3InvMulTransforms( transform, r3Transform_identity );
	input.useRadii = true;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

	// Witness point comes back in frame A, lift it back to the query frame
	return r3TransformPoint( transform, output.pointA );
}

#define R3_DEBUG_WIND 0

// https://en.wikipedia.org/wiki/Density_of_air
// https://www.engineeringtoolbox.com/wind-load-d_1775.html
// force = 0.5 * air_density * velocity^2 * area
// https://en.wikipedia.org/wiki/Lift_(force)
void r3Shape_ApplyWind( r3ShapeId shapeId, r3Vec3 wind, float drag, float lift, float maxSpeed, bool wake )
{
	r3World* world = r3GetWorld( shapeId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, ShapeApplyWind, shapeId, wind, drag, lift, maxSpeed, wake );

	r3Shape* shape = r3GetShape( world, shapeId );

	r3ShapeType shapeType = shape->type;
	if ( shapeType != r3_sphereShape && shapeType != r3_capsuleShape && shapeType != r3_hullShape )
	{
		return;
	}

	r3Body* body = r3Array_Get( world->bodies, shape->bodyId );

	if ( body->type != r3_dynamicBody )
	{
		return;
	}

	if ( body->setIndex == r3_disabledSet )
	{
		return;
	}

	if ( body->setIndex >= r3_firstSleepingSet && wake == false )
	{
		return;
	}

	r3BodySim* sim = r3GetBodySim( world, body );

	if ( body->setIndex != r3_awakeSet )
	{
		// Must wake for state to exist
		r3WakeBodyWithLock( world, body );
	}

	R3_ASSERT( body->setIndex == r3_awakeSet );

	r3BodyState* state = r3GetBodyState( world, body );
	// Only the rotation is used below, so the demoted world transform is exact
	r3Transform transform = r3ToRelativeTransform( sim->transform, r3Pos_zero );

	float lengthUnits = r3GetLengthUnitsPerMeter();
	float volumeUnits = lengthUnits * lengthUnits * lengthUnits;

	float airDensity = 1.2250f / ( volumeUnits );

	r3Vec3 force = { 0 };
	r3Vec3 torque = { 0 };

	switch ( shape->type )
	{
		case r3_sphereShape:
		{
			float radius = shape->sphere.radius;
			r3Vec3 centroid = shape->localCentroid;
			r3Vec3 lever = r3RotateVector( transform.q, r3Sub( centroid, sim->localCenter ) );
			r3Vec3 shapeVelocity = r3Add( state->linearVelocity, r3Cross( state->angularVelocity, lever ) );
			r3Vec3 relativeVelocity = r3MulSub( wind, drag, shapeVelocity );
			float speed;
			r3Vec3 direction = r3GetLengthAndNormalize( &speed, relativeVelocity );
			speed = r3MinFloat( speed, maxSpeed );
			float projectedArea = R3_PI * radius * radius;
			force = r3MulSV( 0.5f * airDensity * projectedArea * speed * speed, direction );
			torque = r3Cross( lever, force );
		}
		break;

		case r3_capsuleShape:
		{
			r3Vec3 centroid = shape->localCentroid;
			r3Vec3 lever = r3RotateVector( transform.q, r3Sub( centroid, sim->localCenter ) );
			r3Vec3 shapeVelocity = r3Add( state->linearVelocity, r3Cross( state->angularVelocity, lever ) );
			r3Vec3 relativeVelocity = r3MulSub( wind, drag, shapeVelocity );
			float speed;
			r3Vec3 direction = r3GetLengthAndNormalize( &speed, relativeVelocity );
			speed = r3MinFloat( speed, maxSpeed );

			r3Vec3 d = r3Sub( shape->capsule.center2, shape->capsule.center1 );
			d = r3RotateVector( transform.q, d );

			float radius = shape->capsule.radius;
			float projectedArea = R3_PI * radius * radius + 2.0f * radius * r3Length( r3Cross( d, direction ) );

			// Normal that opposes the wind
			r3Vec3 e = r3Normalize( d );
			r3Vec3 normal = r3Sub( r3MulSV( r3Dot( direction, e ), e ), direction );

			// portion of wind that is perpendicular to surface
			r3Vec3 liftDirection = r3Cross( r3Cross( normal, direction ), direction );

			float forceMagnitude = 0.5f * airDensity * projectedArea * speed * speed;
			force = r3MulSV( forceMagnitude, r3MulAdd( direction, lift, liftDirection ) );

			r3Vec3 edgeLever = r3MulAdd( lever, radius, normal );
			torque = r3Cross( edgeLever, force );
		}
		break;

		case r3_hullShape:
		{
			r3Matrix3 matrix = r3MakeMatrixFromQuat( transform.q );

			int faceCount = shape->hull->faceCount;
			const r3Vec3* points = r3GetHullPoints( shape->hull );
			const r3HullFace* faces = r3GetHullFaces( shape->hull );
			const r3HullHalfEdge* edges = r3GetHullEdges( shape->hull );
			const r3Plane* planes = r3GetHullPlanes( shape->hull );

			r3Vec3 linearVelocity = state->linearVelocity;
			r3Vec3 angularVelocity = state->angularVelocity;
			r3Vec3 localCenterOfMass = sim->localCenter;

			for ( int i = 0; i < faceCount; ++i )
			{
				const r3HullFace* face = faces + i;
				const r3HullHalfEdge* edge1 = edges + face->edge;
				const r3HullHalfEdge* edge2 = edges + edge1->next;
				const r3HullHalfEdge* edge3 = edges + edge2->next;

				R3_ASSERT( edge1 != edge3 );
				R3_ASSERT( edge1->origin < shape->hull->vertexCount );
				R3_ASSERT( edge2->origin < shape->hull->vertexCount );

				r3Vec3 localPoint1 = points[edge1->origin];
				r3Vec3 localPoint2 = points[edge2->origin];
				r3Vec3 v1 = r3MulMV( matrix, localPoint1 );
				r3Vec3 v2 = r3MulMV( matrix, localPoint2 );
				r3Vec3 normal = r3MulMV( matrix, planes[i].normal );

				do
				{
					R3_ASSERT( edge3->origin < shape->hull->vertexCount );
					r3Vec3 localPoint3 = points[edge3->origin];
					r3Vec3 v3 = r3MulMV( matrix, localPoint3 );

					// Triangle center
					r3Vec3 localCenter = r3MulSV( 0.333333f, r3Add( localPoint1, r3Add( localPoint2, localPoint3 ) ) );

					// Lever arm from center of mass to triangle center in world space
					r3Vec3 lever = r3MulMV( matrix, r3Sub( localCenter, localCenterOfMass ) );

					// Velocity of the triangle center in world space
					r3Vec3 centerVelocity = r3Add( linearVelocity, r3Cross( angularVelocity, lever ) );

					r3Vec3 relativeVelocity = r3MulSub( wind, drag, centerVelocity );
					float speed;
					r3Vec3 direction = r3GetLengthAndNormalize( &speed, relativeVelocity );

					// Check for back-side
					if ( r3Dot( normal, direction ) < -FLT_EPSILON )
					{
						float projectedArea = -0.5f * r3Dot( r3Cross( r3Sub( v2, v1 ), r3Sub( v3, v1 ) ), direction );
						R3_VALIDATE( projectedArea >= -FLT_EPSILON );

						r3Vec3 liftDirection = r3Cross( r3Cross( normal, direction ), direction );

						speed = r3MinFloat( speed, maxSpeed );

						float forceMagnitude = 0.5f * airDensity * projectedArea * speed * speed;
						r3Vec3 deltaForce = r3MulSV( forceMagnitude, r3MulAdd( direction, lift, liftDirection ) );
						r3Vec3 deltaTorque = r3Cross( lever, deltaForce );

						force = r3Add( force, deltaForce );
						torque = r3Add( torque, deltaTorque );

#if R3_DEBUG_WIND
						int lineIndex = world->taskContexts.data[0].lineCount;
						if ( lineIndex < R3_DEBUG_LINE_CAPACITY )
						{
							r3DebugLine* line = world->taskContexts.data[0].lines + lineIndex;
							line->p1 = r3OffsetPos( sim->transform.p, r3MulMV( matrix, localCenter ) );
							line->p2 = r3OffsetPos( line->p1, deltaForce );
							line->label = i;
							line->color = r3_colorBlanchedAlmond;
							world->taskContexts.data[0].lineCount += 1;
						}
#endif
					}

					edge2 = edge3;
					edge3 = edges + edge3->next;
					v2 = v3;
					localPoint2 = localPoint3;
				}
				while ( edge1 != edge3 );
			}
		}
		break;

		default:
			break;
	}

	sim->force = r3Add( sim->force, force );
	sim->torque = r3Add( sim->torque, torque );
}

typedef struct r3MeshImpactContext
{
	r3TOIInput toiInput;
	r3TOIOutput toiOutput;
	// Centroid of shape in body B local space
	r3Vec3 localCentroidB;
	// Centroid of shape at beginning and end of sweep in mesh local space. Used for early out.
	r3Vec3 meshLocalCentroidB1, meshLocalCentroidB2;
	float fallbackRadius;
	bool isSensor;
} r3MeshImpactContext;

static bool r3MeshTimeOfImpactFcn( r3Vec3 a, r3Vec3 b, r3Vec3 c, int triangleIndex, void* context )
{
	R3_UNUSED( triangleIndex );

	r3MeshImpactContext* toiContext = context;

	// Early out for parallel movement
	r3Vec3 c1 = toiContext->meshLocalCentroidB1;
	r3Vec3 c2 = toiContext->meshLocalCentroidB2;

	r3Vec3 n = r3Normalize( r3Cross( r3Sub( b, a ), r3Sub( c, a ) ) );
	float offset1 = r3Dot( n, r3Sub( c1, a ) );
	float offset2 = r3Dot( n, r3Sub( c2, a ) );

	if ( offset1 < 0.0f )
	{
		// Started behind or finished in front
		return true;
	}

	if ( toiContext->isSensor == false && offset1 - offset2 < toiContext->fallbackRadius && offset2 > toiContext->fallbackRadius )
	{
		// Finished in front
		return true;
	}

	r3Vec3 triangle[3] = { a, b, c };
	toiContext->toiInput.proxyA.points = triangle;
	toiContext->toiInput.proxyA.count = 3;

	r3TOIOutput output = r3TimeOfImpact( &toiContext->toiInput );

	// It is possible for a hit at fraction == 0

	if ( 0.0f < output.fraction && output.fraction < toiContext->toiInput.maxFraction )
	{
		toiContext->toiOutput = output;
		toiContext->toiInput.maxFraction = output.fraction;
	}
	else if ( 0.0f == output.fraction )
	{
		// fallback to TOI of a small circle around the fast shape centroid
		r3TOIInput fallbackInput = toiContext->toiInput;
		fallbackInput.proxyB = (r3ShapeProxy){ &toiContext->localCentroidB, 1, toiContext->fallbackRadius + R3_LINEAR_SLOP };
		output = r3TimeOfImpact( &fallbackInput );

		if ( 0.0f < output.fraction && output.fraction < toiContext->toiInput.maxFraction )
		{
			toiContext->toiOutput = output;
			toiContext->toiInput.maxFraction = output.fraction;
			toiContext->toiOutput.usedFallback = true;
		}
	}

	// Continue the query
	return true;
}

typedef struct r3CompoundImpactContext
{
	r3TOIInput toiInput;
	r3TOIOutput toiOutput;
	r3Transform compoundTransform;

	// Bounds local to compound
	r3AABB localSweepBoundsB;

	// Centroid of shape in body B local space
	r3Vec3 localCentroidB;
	float fallbackRadius;
} r3CompoundImpactContext;

// Implements r3CompoundQueryFcn
static bool r3CompoundTimeOfImpactFcn( const r3CompoundData* compound, int childIndex, void* context )
{
	r3CompoundImpactContext* toiContext = (r3CompoundImpactContext*)context;

	r3ChildShape child = r3GetCompoundChild( compound, childIndex );

	r3TOIOutput output = { 0 };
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
			r3MeshImpactContext meshContext = { 0 };
			meshContext.toiInput = toiContext->toiInput;
			meshContext.isSensor = false;
			meshContext.localCentroidB = toiContext->localCentroidB;
			meshContext.fallbackRadius = toiContext->fallbackRadius;

			r3Transform meshWorldTransform = r3MulTransforms( toiContext->compoundTransform, child.transform );

			const r3Sweep* sweepB = &toiContext->toiInput.sweepB;
			r3Transform xfB1 = {
				.p = r3Sub( sweepB->c1, r3RotateVector( sweepB->q1, sweepB->localCenter ) ),
				.q = sweepB->q1,
			};

			r3Transform xfB2 = {
				.p = r3Sub( sweepB->c2, r3RotateVector( sweepB->q2, sweepB->localCenter ) ),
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
	toiContext->toiInput.proxyA = (r3ShapeProxy){ 0 };

	// Continue the query
	return true;
}

r3TOIOutput r3ShapeTimeOfImpact( r3Shape* shapeA, r3Shape* shapeB, r3Sweep* sweepA, r3Sweep* sweepB, float maxFraction )
{
	bool isSensor = shapeA->sensorIndex != R3_NULL_INDEX;

	r3ShapeType typeA = shapeA->type;
	if ( typeA == r3_compoundShape )
	{
		// todo implement r3CompoundTimeOfImpact
		r3CompoundImpactContext context = { 0 };
		context.toiInput.proxyB = r3MakeShapeProxy( shapeB );
		context.toiInput.sweepB = *sweepB;
		context.toiInput.maxFraction = maxFraction;

		context.compoundTransform = (r3Transform){
			.p = sweepA->c1,
			.q = sweepA->q1,
		};

		r3Vec3 localCentroidB = r3GetShapeCentroid( shapeB );
		context.localCentroidB = localCentroidB;

		float minExtent = r3ComputeShapeMinExtent( shapeB, context.localCentroidB );
		context.fallbackRadius = r3MaxFloat( 0.75f * minExtent, R3_SPECULATIVE_DISTANCE );

		// Swept bounds of shapeB
		r3AABB bounds = r3ComputeSweptShapeAABB( shapeB, sweepB, maxFraction );

		// Bounds local to mesh
		r3AABB localBounds = r3AABB_Transform( r3InvertTransform( context.compoundTransform ), bounds );
		context.localSweepBoundsB = localBounds;

		r3QueryCompound( shapeA->compound, localBounds, r3CompoundTimeOfImpactFcn, &context );

		return context.toiOutput;
	}

	if ( typeA == r3_heightShape || typeA == r3_meshShape )
	{
		// todo implement r3MeshTimeOfImpact and r3HeightFieldTimeOfImpact
		// Note: assuming mesh is static

		r3MeshImpactContext context = { 0 };
		context.toiInput.sweepA = *sweepA;
		context.toiInput.proxyA.count = 3;
		context.toiInput.proxyB = r3MakeShapeProxy( shapeB );
		context.toiInput.sweepB = *sweepB;
		context.toiInput.maxFraction = maxFraction;
		context.isSensor = isSensor;

		r3Vec3 localCentroidB = r3GetShapeCentroid( shapeB );
		context.localCentroidB = localCentroidB;

		// Assume mesh is static
		r3Transform xfA = {
			.p = r3Sub( sweepA->c1, r3RotateVector( sweepA->q1, sweepA->localCenter ) ),
			.q = sweepA->q1,
		};

		r3Transform xfB1 = {
			.p = r3Sub( sweepB->c1, r3RotateVector( sweepB->q1, sweepB->localCenter ) ),
			.q = sweepB->q1,
		};

		r3Transform xfB2 = {
			.p = r3Sub( sweepB->c2, r3RotateVector( sweepB->q2, sweepB->localCenter ) ),
			.q = sweepB->q2,
		};

		context.meshLocalCentroidB1 = r3InvTransformPoint( xfA, r3TransformPoint( xfB1, localCentroidB ) );
		context.meshLocalCentroidB2 = r3InvTransformPoint( xfA, r3TransformPoint( xfB2, localCentroidB ) );

		float minExtent = r3ComputeShapeMinExtent( shapeB, context.localCentroidB );
		context.fallbackRadius = r3MaxFloat( 0.5f * minExtent, R3_LINEAR_SLOP );

		// Swept bounds of shapeB
		// todo pass in xfA to get local bounds directly
		r3AABB bounds = r3ComputeSweptShapeAABB( shapeB, sweepB, maxFraction );

		// Bounds local to mesh
		r3AABB localBounds = r3AABB_Transform( r3InvertTransform( xfA ), bounds );

		if ( typeA == r3_meshShape )
		{
			r3QueryMesh( &shapeA->mesh, localBounds, r3MeshTimeOfImpactFcn, &context );
		}
		else if ( typeA == r3_heightShape )
		{
			r3QueryHeightField( shapeA->heightField, localBounds, r3MeshTimeOfImpactFcn, &context );
		}

		return context.toiOutput;
	}

	R3_ASSERT( shapeB->type != r3_compoundShape && shapeB->type != r3_meshShape && shapeB->type != r3_heightShape );

	r3TOIInput input;
	input.proxyA = r3MakeShapeProxy( shapeA );
	input.proxyB = r3MakeShapeProxy( shapeB );
	input.sweepA = *sweepA;
	input.sweepB = *sweepB;
	input.maxFraction = maxFraction;

	r3TOIOutput output = r3TimeOfImpact( &input );

#if 0
	// todo I'm not sure this is worth it for convex vs convex.
	if (0.0f < output.fraction && output.fraction < maxFraction)
	{
		return output;
	}

	if (0.0f == output.fraction)
	{
		// fallback to TOI of a small circle around the fast shape centroid
		r3Vec3 centroid = r3GetShapeCentroid( shapeB );
		input.proxyB = ( r3ShapeProxy ){ &centroid, 1, R3_SPECULATIVE_DISTANCE };
		output = r3TimeOfImpact( &input );
		return output;
	}
#endif

	return output;
}

// Resolve the user material id for a hit point on the given shape. Mesh/heightfield shapes
// use the manifold-point triangleIndex to pick a per-triangle material. Compound shapes use
// the contact's childIndex to find the participating child, then for a mesh child apply the
// child's materialIndices indirection on top of the per-triangle index. Convex shapes fall
// back to materials[0]. childIndex is unused for non-compound shapes.
const r3SurfaceMaterial* r3GetShapeSurfaceMaterial( const r3Shape* shape, int childIndex,
													int triangleIndex )
{
	if ( shape->materialCount == 0 )
	{
		return NULL;
	}

	int materialIndex = 0;
	if ( shape->type == r3_meshShape )
	{
		const uint8_t* indices = r3GetMeshMaterialIndices( shape->mesh.data );
		if ( indices != NULL )
		{
			materialIndex = indices[triangleIndex];
		}
	}
	else if ( shape->type == r3_heightShape )
	{
		materialIndex = r3GetHeightFieldMaterial( shape->heightField, triangleIndex );
	}
	else if ( shape->type == r3_compoundShape )
	{
		r3ChildShape child = r3GetCompoundChild( shape->compound, childIndex );
		if ( child.type == r3_meshShape )
		{
			const uint8_t* indices = r3GetMeshMaterialIndices( child.mesh.data );
			int meshMaterialIndex = indices != NULL ? indices[triangleIndex] : 0;
			R3_ASSERT( 0 <= meshMaterialIndex && meshMaterialIndex < child.materialCount );
			materialIndex = child.materialIndices[meshMaterialIndex];
		}
		else
		{
			materialIndex = child.materialIndices[0];
		}
	}

	materialIndex = r3ClampInt( materialIndex, 0, shape->materialCount - 1 );
	return r3GetShapeMaterials( shape ) + materialIndex;
}

uint64_t r3GetShapeUserMaterialId( const r3Shape* shape, int childIndex, int triangleIndex )
{
	const r3SurfaceMaterial* material =
		r3GetShapeSurfaceMaterial( shape, childIndex, triangleIndex );
	return material != NULL ? material->userMaterialId : 0;
}
