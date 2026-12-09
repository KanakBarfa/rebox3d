// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "contact.h"

#include "algorithm.h"
#include "body.h"
#include "island.h"
#include "manifold.h"
#include "physics_world.h"
#include "relativistic_geometry.h"
#include "shape.h"
#include "solver_set.h"
#include "table.h"

#include "rebox3d/rebox3d.h"

// Contacts and determinism
// A deterministic simulation requires contacts to exist in the same order in r3Island no matter the thread count.
// The order must reproduce from run to run. This is necessary because the Gauss-Seidel constraint solver is order dependent.
//
// Creation:
// - Contacts are created using results from r3UpdateBroadPhasePairs
// - These results are ordered according to the order of the broad-phase move array
// - The move array is ordered according to the shape creation order using a bitset.
// - The island/shape/body order is determined by creation order
// - Logically contacts are only created for awake bodies, so they are immediately added to the awake contact array (serially)
//
// Island linking:
// - The awake contact array is built from the body-contact graph for all awake bodies in awake islands.
// - Awake contacts are solved in parallel and they generate contact state changes.
// - These state changes may link islands together using union find.
// - The state changes are ordered using a bit array that encompasses all contacts
// - As long as contacts are created in deterministic order, island link order is deterministic.
// - This keeps the order of contacts in islands deterministic

// Manifold functions should compute important results in local space to improve precision. However, this
// interface function takes two world transforms instead of a relative transform for these reasons:
//
// First:
// The anchors need to be computed relative to the shape origin in world space. This is necessary so the
// solver does not need to access static body transforms. Not even in constraint preparation. This approach
// has world space vectors yet retains precision.
//
// Second:
// r3ManifoldPoint::point is very useful for debugging and it is in world space.
//
// Third:
// The user may call the manifold functions directly and they should be easy to use and have easy to use
// results.
// typedef r3Manifold r3ManifoldFcn( const r3Shape* shapeA, r3Transform xfA, const r3Shape* shapeB, r3Transform xfB,
//								  r3ContactCache* cache );

static r3Contact* r3GetContactFullId( r3World* world, r3ContactId contactId )
{
	int id = contactId.index1 - 1;
	r3Contact* contact = r3Array_Get( world->contacts, id );
	R3_ASSERT( contact->contactId == id && contact->generation == contactId.generation );
	return contact;
}

r3ContactData r3Contact_GetData( r3ContactId contactId )
{
	r3World* world = r3GetWorld( contactId.world0 );
	r3Contact* contact = r3GetContactFullId( world, contactId );

	const r3Shape* shapeA = r3Array_Get( world->shapes, contact->shapeIdA );
	const r3Shape* shapeB = r3Array_Get( world->shapes, contact->shapeIdB );

	r3ContactData data = { 0 };
	data.contactId = contactId;
	data.shapeIdA = (r3ShapeId){
		.index1 = shapeA->id + 1,
		.world0 = contactId.world0,
		.generation = shapeA->generation,
	};
	data.shapeIdB = (r3ShapeId){
		.index1 = shapeB->id + 1,
		.world0 = contactId.world0,
		.generation = shapeB->generation,
	};

	if ( contact->manifoldCount > 0 )
	{
		data.manifolds = contact->manifolds;
		data.manifoldCount = contact->manifoldCount;
	}
	else
	{
		data.manifolds = NULL;
		data.manifoldCount = 0;
	}

	return data;
}

struct r3ContactRegister
{
	// r3ManifoldFcn* fcn;
	bool supported;
	bool primary;
};

static struct r3ContactRegister s_registers[r3_shapeTypeCount][r3_shapeTypeCount];
static bool s_initialized = false;

static void r3AddType( r3ShapeType type1, r3ShapeType type2 )
{
	R3_ASSERT( 0 <= type1 && type1 < r3_shapeTypeCount );
	R3_ASSERT( 0 <= type2 && type2 < r3_shapeTypeCount );

	s_registers[type1][type2].supported = true;
	s_registers[type1][type2].primary = true;

	if ( type1 != type2 )
	{
		s_registers[type2][type1].supported = true;
		s_registers[type2][type1].primary = false;
	}
}

void r3InitializeContactRegisters( void )
{
	if ( s_initialized == false )
	{
		r3AddType( r3_sphereShape, r3_sphereShape );
		r3AddType( r3_capsuleShape, r3_sphereShape );
		r3AddType( r3_capsuleShape, r3_capsuleShape );
		r3AddType( r3_compoundShape, r3_sphereShape );
		r3AddType( r3_compoundShape, r3_capsuleShape );
		r3AddType( r3_compoundShape, r3_hullShape );
		r3AddType( r3_hullShape, r3_sphereShape );
		r3AddType( r3_hullShape, r3_capsuleShape );
		r3AddType( r3_hullShape, r3_hullShape );
		r3AddType( r3_meshShape, r3_sphereShape );
		r3AddType( r3_meshShape, r3_capsuleShape );
		r3AddType( r3_meshShape, r3_hullShape );
		r3AddType( r3_heightShape, r3_sphereShape );
		r3AddType( r3_heightShape, r3_capsuleShape );
		r3AddType( r3_heightShape, r3_hullShape );
		s_initialized = true;
	}
}

void r3CreateContact( r3World* world, r3Shape* shapeA, r3Shape* shapeB, int childIndex )
{
	r3ShapeType typeA = shapeA->type;
	r3ShapeType typeB = shapeB->type;

	R3_ASSERT( 0 <= typeA && typeA < r3_shapeTypeCount );
	R3_ASSERT( 0 <= typeB && typeB < r3_shapeTypeCount );

	if ( s_registers[typeA][typeB].supported == false )
	{
		// For example, no mesh vs mesh collision
		return;
	}

	if ( s_registers[typeA][typeB].primary == false )
	{
		// flip order
		r3CreateContact( world, shapeB, shapeA, childIndex );
		return;
	}

	r3Body* bodyA = r3Array_Get( world->bodies, shapeA->bodyId );
	r3Body* bodyB = r3Array_Get( world->bodies, shapeB->bodyId );

	R3_ASSERT( bodyA->setIndex != r3_disabledSet && bodyB->setIndex != r3_disabledSet );
	R3_ASSERT( bodyA->setIndex != r3_staticSet || bodyB->setIndex != r3_staticSet );

	int setIndex;
	if ( bodyA->setIndex == r3_awakeSet || bodyB->setIndex == r3_awakeSet )
	{
		setIndex = r3_awakeSet;
	}
	else
	{
		// sleeping and non-touching contacts live in the disabled set
		// later if this set is found to be touching then the sleeping
		// islands will be linked and the contact moved to the merged island

		// This is possible if a shape moves slightly then falls asleep
		setIndex = r3_disabledSet;
	}

	r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );

	// Create contact key and contact
	int contactId = r3AllocId( &world->contactIdPool );
	if ( contactId == world->contacts.count )
	{
		r3Contact emptyContact = { 0 };
		r3Array_Push( world->contacts, emptyContact );
	}

	int shapeIdA = shapeA->id;
	int shapeIdB = shapeB->id;

	r3Contact* contact = r3Array_Get( world->contacts, contactId );
	int generation = contact->generation;
	*contact = (r3Contact){ 0 };
	contact->contactId = contactId;
	contact->generation = generation + 1;
	contact->setIndex = setIndex;
	contact->colorIndex = R3_NULL_INDEX;
	contact->localIndex = set->contactIndices.count;
	contact->islandId = R3_NULL_INDEX;
	contact->islandIndex = R3_NULL_INDEX;
	contact->shapeIdA = shapeIdA;
	contact->shapeIdB = shapeIdB;
	contact->childIndex = childIndex;
	contact->encodedBodySimA = r3EncodeBodySimIndex( bodyA );
	contact->encodedBodySimB = r3EncodeBodySimIndex( bodyB );

	if ( shapeA->type == r3_meshShape || shapeA->type == r3_heightShape )
	{
		contact->flags |= r3_simMeshContact;
	}
	else if ( shapeA->type == r3_compoundShape )
	{
		r3ChildShape child = r3GetCompoundChild( shapeA->compound, childIndex );
		if ( child.type == r3_meshShape )
		{
			contact->flags |= r3_simMeshContact;
		}
	}

	// todo impose these restrictions to make life easier
	R3_ASSERT( shapeB->type == r3_sphereShape || shapeB->type == r3_capsuleShape || shapeB->type == r3_hullShape );
	// R3_ASSERT( bodyB->type != r3_staticBody );

	// Is either body static?
	// Note: it is possible to have a dynamic mesh collide with a static convex shape. Maybe I should disallow this.
	if ( bodyA->type == r3_staticBody || bodyB->type == r3_staticBody )
	{
		contact->flags |= r3_contactStaticFlag;
	}

	R3_ASSERT( shapeA->sensorIndex == R3_NULL_INDEX && shapeB->sensorIndex == R3_NULL_INDEX );

	if ( ( shapeA->flags & r3_enableContactEvents ) || ( shapeB->flags & r3_enableContactEvents ) )
	{
		contact->flags |= r3_contactEnableContactEvents;
	}

	if ( ( shapeA->flags & r3_enableSpeculative ) && ( shapeB->flags & r3_enableSpeculative ) )
	{
		contact->flags |= r3_enableSpeculativePoints;
	}

	// Disabling speculative collision also disables recycling.
	if ( ( bodyA->flags & r3_enableContactRecycling ) != 0 && ( bodyB->flags & r3_enableContactRecycling ) != 0 &&
		 ( contact->flags & r3_enableSpeculativePoints ) != 0 )
	{
		contact->flags |= r3_contactRecycleFlag;
	}

	// Connect to body A
	{
		contact->edges[0].bodyId = shapeA->bodyId;
		contact->edges[0].prevKey = R3_NULL_INDEX;
		contact->edges[0].nextKey = bodyA->headContactKey;

		int keyA = ( contactId << 1 ) | 0;
		int headContactKey = bodyA->headContactKey;
		if ( headContactKey != R3_NULL_INDEX )
		{
			r3Contact* headContact = r3Array_Get( world->contacts, headContactKey >> 1 );
			headContact->edges[headContactKey & 1].prevKey = keyA;
		}
		bodyA->headContactKey = keyA;
		bodyA->contactCount += 1;
	}

	// Connect to body B
	{
		contact->edges[1].bodyId = shapeB->bodyId;
		contact->edges[1].prevKey = R3_NULL_INDEX;
		contact->edges[1].nextKey = bodyB->headContactKey;

		int keyB = ( contactId << 1 ) | 1;
		int headContactKey = bodyB->headContactKey;
		if ( bodyB->headContactKey != R3_NULL_INDEX )
		{
			r3Contact* headContact = r3Array_Get( world->contacts, headContactKey >> 1 );
			headContact->edges[headContactKey & 1].prevKey = keyB;
		}
		bodyB->headContactKey = keyB;
		bodyB->contactCount += 1;
	}

	// Add to pair set for fast lookup
	uint64_t pairKey = r3ShapePairKey( shapeIdA, shapeIdB, childIndex );
	r3AddKey( &world->broadPhase.pairSet, pairKey );

	// Contacts are created as non-touching. Later if they are found to be touching
	// they will link islands and be moved into the constraint graph.
	r3Array_Push( set->contactIndices, contactId );

	float radiusA = 0.0f;
	if ( typeA == r3_sphereShape )
	{
		radiusA = shapeA->sphere.radius;
	}
	else if ( typeA == r3_capsuleShape )
	{
		radiusA = shapeA->capsule.radius;
	}

	float radiusB = 0.0f;
	if ( typeB == r3_sphereShape )
	{
		radiusB = shapeB->sphere.radius;
	}
	else if ( typeB == r3_capsuleShape )
	{
		radiusB = shapeB->capsule.radius;
	}

	float maxRadius = r3MaxFloat( radiusA, radiusB );

	// Assuming the rolling resistance doesn't change
	contact->rollingResistance =
		r3MaxFloat( r3GetShapeMaterials( shapeA )[0].rollingResistance, r3GetShapeMaterials( shapeB )[0].rollingResistance ) *
		maxRadius;

	if ( ( shapeA->flags & r3_enablePreSolveEvents ) || ( shapeB->flags & r3_enablePreSolveEvents ) )
	{
		contact->flags |= r3_simEnablePreSolveEvents;
	}
}

// A contact is destroyed when:
// - broad-phase proxies stop overlapping
// - a body is destroyed
// - a body is disabled
// - a body changes type from dynamic to kinematic or static
// - a shape is destroyed
// - contact filtering is modified
void r3DestroyContact( r3World* world, r3Contact* contact, bool wakeBodies )
{
	// Remove pair from set
	uint64_t pairKey = r3ShapePairKey( contact->shapeIdA, contact->shapeIdB, contact->childIndex );
	r3RemoveKey( &world->broadPhase.pairSet, pairKey );

	r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
	contact->manifolds = NULL;
	contact->manifoldCount = 0;

	r3ContactEdge* edgeA = contact->edges + 0;
	r3ContactEdge* edgeB = contact->edges + 1;

	int bodyIdA = edgeA->bodyId;
	int bodyIdB = edgeB->bodyId;
	r3Body* bodyA = r3Array_Get( world->bodies, bodyIdA );
	r3Body* bodyB = r3Array_Get( world->bodies, bodyIdB );

	uint32_t flags = contact->flags;
	bool touching = ( flags & r3_contactTouchingFlag ) != 0;

	// End touch event
	if ( touching && ( flags & r3_contactEnableContactEvents ) != 0 )
	{
		uint16_t worldId = world->worldId;
		const r3Shape* shapeA = r3Array_Get( world->shapes, contact->shapeIdA );
		const r3Shape* shapeB = r3Array_Get( world->shapes, contact->shapeIdB );
		r3ShapeId shapeIdA = { shapeA->id + 1, worldId, shapeA->generation };
		r3ShapeId shapeIdB = { shapeB->id + 1, worldId, shapeB->generation };

		r3ContactId contactId = {
			.index1 = contact->contactId + 1,
			.world0 = world->worldId,
			.padding = 0,
			.generation = contact->generation,
		};

		r3ContactEndTouchEvent event = {
			.shapeIdA = shapeIdA,
			.shapeIdB = shapeIdB,
			.contactId = contactId,
		};

		r3Array_Push( world->contactEndEvents[world->endEventArrayIndex], event );
	}

	// Remove from body A
	if ( edgeA->prevKey != R3_NULL_INDEX )
	{
		r3Contact* prevContact = r3Array_Get( world->contacts, edgeA->prevKey >> 1 );
		r3ContactEdge* prevEdge = prevContact->edges + ( edgeA->prevKey & 1 );
		prevEdge->nextKey = edgeA->nextKey;
	}

	if ( edgeA->nextKey != R3_NULL_INDEX )
	{
		r3Contact* nextContact = r3Array_Get( world->contacts, edgeA->nextKey >> 1 );
		r3ContactEdge* nextEdge = nextContact->edges + ( edgeA->nextKey & 1 );
		nextEdge->prevKey = edgeA->prevKey;
	}

	int contactId = contact->contactId;

	int edgeKeyA = ( contactId << 1 ) | 0;
	if ( bodyA->headContactKey == edgeKeyA )
	{
		bodyA->headContactKey = edgeA->nextKey;
	}

	bodyA->contactCount -= 1;

	// Remove from body B
	if ( edgeB->prevKey != R3_NULL_INDEX )
	{
		r3Contact* prevContact = r3Array_Get( world->contacts, edgeB->prevKey >> 1 );
		r3ContactEdge* prevEdge = prevContact->edges + ( edgeB->prevKey & 1 );
		prevEdge->nextKey = edgeB->nextKey;
	}

	if ( edgeB->nextKey != R3_NULL_INDEX )
	{
		r3Contact* nextContact = r3Array_Get( world->contacts, edgeB->nextKey >> 1 );
		r3ContactEdge* nextEdge = nextContact->edges + ( edgeB->nextKey & 1 );
		nextEdge->prevKey = edgeB->prevKey;
	}

	int edgeKeyB = ( contactId << 1 ) | 1;
	if ( bodyB->headContactKey == edgeKeyB )
	{
		bodyB->headContactKey = edgeB->nextKey;
	}

	bodyB->contactCount -= 1;

	if ( contact->flags & r3_simMeshContact )
	{
		r3Array_Destroy( contact->meshContact.triangleCache );
	}

	// Remove contact from the array that owns it
	if ( contact->islandId != R3_NULL_INDEX )
	{
		r3UnlinkContact( world, contact );
	}

	if ( contact->colorIndex != R3_NULL_INDEX )
	{
		// contact is an active constraint
		R3_ASSERT( contact->setIndex == r3_awakeSet );
		bool meshContact = contact->flags & r3_simMeshContact;
		r3RemoveContactFromGraph( world, bodyIdA, bodyIdB, contact->colorIndex, contact->localIndex, meshContact );
	}
	else
	{
		// contact is non-touching or is sleeping or is a sensor
		R3_ASSERT( contact->setIndex != r3_awakeSet || ( contact->flags & r3_contactTouchingFlag ) == 0 );
		r3SolverSet* set = r3Array_Get( world->solverSets, contact->setIndex );

		int localIndex = contact->localIndex;
		int movedIndex = r3Array_RemoveSwap( set->contactIndices, localIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			int movedContactIndex = set->contactIndices.data[localIndex];
			r3Contact* movedContact = r3Array_Get( world->contacts, movedContactIndex );
			movedContact->localIndex = localIndex;
		}
	}

	// Free contact and id (preserve generation)
	contact->contactId = R3_NULL_INDEX;
	contact->setIndex = R3_NULL_INDEX;
	contact->colorIndex = R3_NULL_INDEX;
	contact->localIndex = R3_NULL_INDEX;
	r3FreeId( &world->contactIdPool, contactId );

	if ( wakeBodies && touching )
	{
		r3WakeBody( world, bodyA );
		r3WakeBody( world, bodyB );
	}
}

static bool r3ComputeConvexManifold( r3World* world, int workerIndex, r3Contact* contact, const r3Shape* shapeA,
									 r3WorldTransform xfA, const r3Shape* shapeB, r3WorldTransform xfB, r3Arena arena )
{
	r3ShapeType typeA = shapeA->type;
	r3ShapeType typeB = shapeB->type;

	r3ContactCache* cache = &contact->convexContact.cache;

	int pointCapacity = R3_MAX_MANIFOLD_POINTS;
	r3LocalManifoldPoint* pointBuffer = (r3LocalManifoldPoint*)r3Bump( &arena, pointCapacity * sizeof( r3LocalManifoldPoint ) );

	r3LocalManifold geomManifold = { 0 };
	geomManifold.points = pointBuffer;

	r3Transform transformBtoA = r3InvMulWorldTransforms( xfA, xfB );

	bool contracted =
		r3ComputeContractedManifold( &geomManifold, world, shapeA, xfA, shapeB, xfB, &arena );
	if ( contracted )
	{
		// A relative rigid pose cannot establish cache validity for a moving
		// contraction axis, even if this manifold has no contact points.
		contact->flags &= ~r3_relativeTransformValid;
	}
	else if ( typeA == r3_sphereShape )
	{
		R3_ASSERT( typeB == r3_sphereShape );
		r3CollideSpheres( &geomManifold, pointCapacity, &shapeA->sphere, &shapeB->sphere, transformBtoA );
	}
	else if ( typeA == r3_capsuleShape )
	{
		if ( typeB == r3_sphereShape )
		{
			r3CollideCapsuleAndSphere( &geomManifold, pointCapacity, &shapeA->capsule, &shapeB->sphere, transformBtoA );
		}
		else
		{
			R3_ASSERT( typeB == r3_capsuleShape );
			r3CollideCapsules( &geomManifold, pointCapacity, &shapeA->capsule, &shapeB->capsule, transformBtoA );
		}
	}
	else
	{
		R3_ASSERT( typeA == r3_hullShape );

		if ( typeB == r3_sphereShape )
		{
			r3CollideHullAndSphere( &geomManifold, pointCapacity, shapeA->hull, &shapeB->sphere, transformBtoA,
									&cache->simplexCache );
		}
		else if ( typeB == r3_capsuleShape )
		{
			r3CollideHullAndCapsule( &geomManifold, pointCapacity, shapeA->hull, &shapeB->capsule, transformBtoA,
									 &cache->simplexCache );
		}
		else
		{
			R3_ASSERT( typeB == r3_hullShape );
			r3CollideHullsAtWidth( &geomManifold, pointCapacity, shapeA->hull, shapeB->hull, transformBtoA, &cache->satCache,
								   world->simdWidth );
			world->taskContexts.data[workerIndex].satCallCount += 1;
			world->taskContexts.data[workerIndex].satCacheHitCount += cache->satCache.hit;
		}
	}

	if ( geomManifold.pointCount == 0 )
	{
		if ( contact->manifoldCount > 0 )
		{
			r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
			contact->manifolds = NULL;
			contact->manifoldCount = 0;
		}

		return false;
	}

	r3ManifoldPoint oldPoints[R3_MAX_MANIFOLD_POINTS];
	int oldCount = 0;
	r3Vec3 oldNormal = r3Vec3_zero;

	if ( contact->manifoldCount == 0 )
	{
		contact->manifolds = r3AllocateManifolds( world, 1 );
		contact->manifoldCount = 1;
	}
	else
	{
		oldNormal = contact->manifolds[0].normal;
		oldCount = contact->manifolds[0].pointCount;
		memcpy( oldPoints, contact->manifolds[0].points, oldCount * sizeof( r3ManifoldPoint ) );
	}

	r3Manifold* manifold = contact->manifolds;
	R3_ASSERT( 0 < geomManifold.pointCount && geomManifold.pointCount <= R3_MAX_MANIFOLD_POINTS );
	manifold->pointCount = geomManifold.pointCount;

	r3Matrix3 matrixA = r3MakeMatrixFromQuat( xfA.q );
	manifold->normal = r3MulMV( matrixA, geomManifold.normal );

	// Store point data in contact
	for ( int i = 0; i < geomManifold.pointCount; ++i )
	{
		const r3LocalManifoldPoint* source = geomManifold.points + i;
		r3ManifoldPoint* target = manifold->points + i;

		// Contact points are computed in frame A
		target->anchorA = r3MulMV( matrixA, source->point );
		target->anchorB = r3Add( target->anchorA, r3SubPos( xfA.p, xfB.p ) );
		target->separation = source->separation;
		target->featureId =
			r3MakeFeatureId( source->pair ) | ( contracted ? UINT32_C( 0x80000000 ) : 0 );
		target->triangleIndex = R3_NULL_INDEX;
		target->normalVelocity = 0.0f;
	}

	// Copy impulses from old points
	r3Vec3 centerOffset = r3Vec3_zero;
	if ( contracted )
	{
		r3Body* body = world->bodies.data + shapeA->bodyId;
		centerOffset = r3RotateVector( xfA.q, r3GetBodySim( world, body )->localCenter );
	}
	for ( int i = 0; i < geomManifold.pointCount; ++i )
	{
		r3ManifoldPoint* pt2 = manifold->points + i;
		pt2->totalNormalImpulse = 0.0f;
		pt2->persisted = false;

		for ( int j = 0; j < oldCount; ++j )
		{
			r3ManifoldPoint* pt1 = oldPoints + j;

			if ( pt2->featureId == pt1->featureId )
			{
				if ( contracted &&
					 ( r3Dot( oldNormal, manifold->normal ) < 0.99f ||
					   r3Distance( pt1->anchorA, r3Sub( pt2->anchorA, centerOffset ) ) >
						   R3_CONTACT_RECYCLE_DISTANCE ) )
				{
					continue;
				}
				pt2->normalImpulse = pt1->normalImpulse;
				pt2->persisted = true;

				// claimed
				pt1->featureId = UINT32_MAX;

				break;
			}
		}

		if ( pt2->persisted == false )
		{
			pt2->normalImpulse = 0.0f;
		}
	}

	return true;
}

static bool r3UpdateConvexContact( r3World* world, int workerIndex, r3Contact* contact, r3Shape* shapeA, r3WorldTransform xfA,
								   r3Shape* shapeB, r3WorldTransform xfB, bool flip, r3Arena arena )
{
	// Compute new manifold
	bool touching = r3ComputeConvexManifold( world, workerIndex, contact, shapeA, xfA, shapeB, xfB, arena );

	if ( touching == false )
	{
		R3_ASSERT( contact->manifolds == NULL && contact->manifoldCount == 0 );
		return false;
	}

	R3_ASSERT( contact->manifoldCount == 1 );

	if ( flip )
	{
		// Not flipping the feature ids because they just need to match and flipping is consistent.
		r3Manifold* manifold = contact->manifolds + 0;
		manifold->normal = r3Neg( manifold->normal );
		int pointCount = manifold->pointCount;
		for ( int i = 0; i < pointCount; ++i )
		{
			r3ManifoldPoint* mp = manifold->points + i;
			R3_SWAP( mp->anchorA, mp->anchorB );
		}
	}

	const r3SurfaceMaterial* materialA = r3GetShapeMaterials( shapeA );
	const r3SurfaceMaterial* materialB = r3GetShapeMaterials( shapeB );

	// Keep these updated in case the values on the shapes are modified
	contact->friction =
		world->frictionCallback( materialA->friction, materialA->userMaterialId, materialB->friction, materialB->userMaterialId );
	contact->restitution = world->restitutionCallback( materialA->restitution, materialA->userMaterialId, materialB->restitution,
													   materialB->userMaterialId );

	if ( materialA->rollingResistance > 0.0f || materialB->rollingResistance > 0.0f )
	{
		r3ShapeType typeA = shapeA->type;
		r3ShapeType typeB = shapeB->type;

		float radiusA = 0.0f;
		if ( typeA == r3_sphereShape )
		{
			radiusA = shapeA->sphere.radius;
		}
		else if ( typeA == r3_capsuleShape )
		{
			radiusA = shapeA->capsule.radius;
		}
		else if ( typeA == r3_hullShape )
		{
			radiusA = 0.25f * shapeA->hull->innerRadius;
		}

		float radiusB = 0.0f;
		if ( typeB == r3_sphereShape )
		{
			radiusB = shapeB->sphere.radius;
		}
		else if ( typeB == r3_capsuleShape )
		{
			radiusB = shapeB->capsule.radius;
		}
		else if ( typeB == r3_hullShape )
		{
			radiusB = 0.25f * shapeB->hull->innerRadius;
		}

		float maxRadius = r3MaxFloat( radiusA, radiusB );
		contact->rollingResistance = r3MaxFloat( materialA->rollingResistance, materialB->rollingResistance ) * maxRadius;
	}
	else
	{
		contact->rollingResistance = 0.0f;
	}

	r3Vec3 tangentVelocityA = r3RotateVector( xfA.q, materialA->tangentVelocity );
	r3Vec3 tangentVelocityB = r3RotateVector( xfB.q, materialB->tangentVelocity );
	contact->tangentVelocity = r3Sub( tangentVelocityA, tangentVelocityB );

	if ( world->preSolveFcn && ( contact->flags & r3_simEnablePreSolveEvents ) != 0 )
	{
		r3ShapeId shapeIdA = { shapeA->id + 1, world->worldId, shapeA->generation };
		r3ShapeId shapeIdB = { shapeB->id + 1, world->worldId, shapeB->generation };

		// this call assumes thread safety
		r3Pos point = r3OffsetPos( xfA.p, contact->manifolds[0].points[0].anchorA );
		r3Vec3 normal = contact->manifolds[0].normal;
		touching = world->preSolveFcn( shapeIdA, shapeIdB, point, normal, world->preSolveContext );
		if ( touching == false )
		{
			// disable contact
			r3FreeManifolds( world, contact->manifolds, contact->manifoldCount );
			contact->manifolds = NULL;
			contact->manifoldCount = 0;

			// Invalidate recycling cache.
			contact->flags &= ~r3_relativeTransformValid;
			return false;
		}
	}

	if ( ( shapeA->flags & r3_enableHitEvents ) || ( shapeB->flags & r3_enableHitEvents ) )
	{
		contact->flags |= r3_simEnableHitEvent;
	}
	else
	{
		contact->flags &= ~r3_simEnableHitEvent;
	}

	return true;
}

// Update the contact manifold and touching status.
// Note: do not assume the shape AABBs are overlapping or are valid.
bool r3UpdateContact( r3World* world, int workerIndex, r3Contact* contact, r3Shape* shapeA, r3Vec3 localCenterA,
					  r3WorldTransform xfA, r3Shape* shapeB, r3Vec3 localCenterB, r3WorldTransform xfB, bool isFast,
					  r3Arena arena )
{
	bool touching;

	R3_ASSERT( shapeB->type != r3_compoundShape );

	if ( shapeA->type == r3_compoundShape )
	{
		int childIndex = contact->childIndex;
		r3ChildShape child = r3GetCompoundChild( shapeA->compound, childIndex );

		// Temporary child shape to match existing function signatures
		r3Shape childShapeA;
		memcpy( &childShapeA, shapeA, sizeof( r3Shape ) );

		childShapeA.type = child.type;

		// Handle child material for non-meshes.
		if ( child.type != r3_meshShape )
		{
			R3_ASSERT( 0 <= child.materialIndices[0] && child.materialIndices[0] < shapeA->materialCount );
			const r3SurfaceMaterial* parentMaterials = r3GetShapeMaterials( shapeA );
			childShapeA.material = parentMaterials[child.materialIndices[0]];
			childShapeA.materials = NULL;
			childShapeA.materialCount = 1;
		}

		if ( child.type == r3_capsuleShape )
		{
			childShapeA.capsule = child.capsule;
			if ( shapeB->type == r3_hullShape )
			{
				// Flip
				bool flip = true;
				touching = r3UpdateConvexContact( world, workerIndex, contact, shapeB, xfB, &childShapeA, xfA, flip, arena );
			}
			else
			{
				bool flip = false;
				touching = r3UpdateConvexContact( world, workerIndex, contact, &childShapeA, xfA, shapeB, xfB, flip, arena );
			}
		}
		else if ( child.type == r3_hullShape )
		{
			childShapeA.hull = child.hull;
			r3WorldTransform xfChild = r3MulWorldTransforms( xfA, child.transform );
			bool flip = false;
			touching = r3UpdateConvexContact( world, workerIndex, contact, &childShapeA, xfChild, shapeB, xfB, flip, arena );
		}
		else if ( child.type == r3_meshShape )
		{
			childShapeA.mesh = child.mesh;
			r3WorldTransform xfChild = r3MulWorldTransforms( xfA, child.transform );

			touching = r3ComputeMeshManifolds( world, workerIndex, contact, &childShapeA, child.materialIndices, xfChild, shapeB,
											   xfB, isFast, arena );

			if ( touching && ( ( shapeA->flags & r3_enableHitEvents ) || ( shapeB->flags & r3_enableHitEvents ) ) )
			{
				contact->flags |= r3_simEnableHitEvent;
			}
			else
			{
				contact->flags &= ~r3_simEnableHitEvent;
			}

			R3_ASSERT( ( touching == true && contact->manifoldCount > 0 ) ||
					   ( touching == false && contact->manifoldCount == 0 ) );
		}
		else
		{
			R3_ASSERT( child.type == r3_sphereShape );

			childShapeA.sphere = child.sphere;
			if ( shapeB->type == r3_capsuleShape || shapeB->type == r3_hullShape )
			{
				// Flip
				bool flip = true;
				touching = r3UpdateConvexContact( world, workerIndex, contact, shapeB, xfB, &childShapeA, xfA, flip, arena );
			}
			else
			{
				bool flip = false;
				touching = r3UpdateConvexContact( world, workerIndex, contact, &childShapeA, xfA, shapeB, xfB, flip, arena );
			}
		}

		// The anchor is relative to the child origin but oriented in world space.
		// Offset the anchor to be relative to the compound origin.
		int manifoldCount = contact->manifoldCount;
		r3Vec3 offset = r3RotateVector( xfA.q, child.transform.p );
		for ( int i = 0; i < manifoldCount; ++i )
		{
			r3Manifold* manifold = contact->manifolds + i;
			int pointCount = manifold->pointCount;
			for ( int j = 0; j < pointCount; ++j )
			{
				r3ManifoldPoint* mp = manifold->points + j;
				mp->anchorA = r3Add( mp->anchorA, offset );
			}
		}
	}
	else if ( shapeA->type == r3_meshShape || shapeA->type == r3_heightShape )
	{
		// Does this contact touch a mesh or height-field?

		// Compute mesh manifolds
		touching = r3ComputeMeshManifolds( world, workerIndex, contact, shapeA, NULL, xfA, shapeB, xfB, isFast, arena );

		if ( touching && ( ( shapeA->flags & r3_enableHitEvents ) || ( shapeB->flags & r3_enableHitEvents ) ) )
		{
			contact->flags |= r3_simEnableHitEvent;
		}
		else
		{
			contact->flags &= ~r3_simEnableHitEvent;
		}

		R3_ASSERT( ( touching == true && contact->manifoldCount > 0 ) || ( touching == false && contact->manifoldCount == 0 ) );
	}
	else
	{
		// Convex-vs-convex
		bool flip = false;
		touching = r3UpdateConvexContact( world, workerIndex, contact, shapeA, xfA, shapeB, xfB, flip, arena );
	}

	if ( touching )
	{
		r3Vec3 centerA = r3RotateVector( xfA.q, localCenterA );
		r3Vec3 centerB = r3RotateVector( xfB.q, localCenterB );

		// Adjust anchors to be relative to center of mass
		for ( int i = 0; i < contact->manifoldCount; ++i )
		{
			r3Manifold* manifold = contact->manifolds + i;
			for ( int j = 0; j < manifold->pointCount; ++j )
			{
				r3ManifoldPoint* mp = manifold->points + j;
				mp->anchorA = r3Sub( mp->anchorA, centerA );
				mp->anchorB = r3Sub( mp->anchorB, centerB );
			}
		}

		contact->flags |= r3_simTouchingFlag;
	}
	else
	{
		contact->flags &= ~r3_simTouchingFlag;
	}

	return touching;
}
