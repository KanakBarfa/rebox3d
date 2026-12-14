// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "body.h"

#include "aabb.h"
#include "contact.h"
#include "core.h"
#include "id_pool.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_geometry.h"
#include "sensor.h"
#include "shape.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"
#include "rebox3d/id.h"

#include <stddef.h>

// Get a validated body from a world using an id.
r3Body* r3GetBodyFullId( r3World* world, r3BodyId bodyId )
{
	R3_ASSERT( r3Body_IsValid( bodyId ) );

	// id index starts at one so that zero can represent null
	// id index starts at one so that zero can represent null
	return r3Array_Get( world->bodies, bodyId.index1 - 1 );
}

r3WorldTransform r3GetBodyTransformQuick( r3World* world, r3Body* body )
{
	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	r3BodySim* bodySim = r3Array_Get( set->bodySims, body->localIndex );
	return bodySim->transform;
}

r3WorldTransform r3GetBodyTransform( r3World* world, int bodyId )
{
	r3Body* body = r3Array_Get( world->bodies, bodyId );
	return r3GetBodyTransformQuick( world, body );
}

// Create a r3BodyId from a raw id.
r3BodyId r3MakeBodyId( r3World* world, int bodyId )
{
	r3Body* body = r3Array_Get( world->bodies, bodyId );
	return (r3BodyId){ bodyId + 1, world->worldId, body->generation };
}

r3BodySim* r3GetBodySim( r3World* world, r3Body* body )
{
	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	r3BodySim* bodySim = r3Array_Get( set->bodySims, body->localIndex );
	return bodySim;
}

r3BodyState* r3GetBodyState( r3World* world, r3Body* body )
{
	if ( body->setIndex == r3_awakeSet )
	{
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
		return r3Array_Get( set->bodyStates, body->localIndex );
	}

	return NULL;
}

static void r3SetRelativisticVelocity( r3World* world, const r3Body* body, r3BodySim* sim,
									   r3BodyState* state, r3Vec3d velocity )
{
	velocity = r3ApplyLinearMotionLocks( body->flags, velocity );
	sim->momentum =
		r3MomentumFromVelocity( velocity, r3BodyMomentumMass( body, sim, world->speedOfLight ),
								world->speedOfLight, world->maxGamma, world->maxLinearSpeed );
	if ( state != NULL )
	{
		state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
	}
}

static void r3SetBodyVelocity( r3World* world, r3Body* body, r3BodyState* state, r3Vec3 velocity )
{
	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3SetRelativisticVelocity( world, body, r3GetBodySim( world, body ), state,
								   r3ToVec3d( velocity ) );
	}
	else
	{
		state->linearVelocity = velocity;
	}
}

void r3WorldSyncRelativityState( r3World* world, double oldSpeedOfLight )
{
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return;
	}

	for ( int i = 0; i < world->bodies.count; ++i )
	{
		r3Body* body = world->bodies.data + i;
		if ( body->id == R3_NULL_INDEX )
		{
			continue;
		}

		r3BodySim* sim = r3GetBodySim( world, body );
		if ( oldSpeedOfLight == 0.0 )
		{
			r3RefreshBodyQueryBounds( world, body, sim );
		}
		if ( sim->internalEnergy != 0.0 && oldSpeedOfLight != world->speedOfLight )
		{
			r3RefreshBodyEffectiveMass( world, body, sim );
		}
		r3BodyState* state = r3GetBodyState( world, body );
		if ( state != NULL )
		{
			state->angularVelocity = r3ApplyAngularMotionLocks( body->flags, state->angularVelocity );
		}
		if ( oldSpeedOfLight == world->speedOfLight )
		{
			sim->momentum = r3ClampMomentum(
				sim->momentum, r3BodyMomentumMass( body, sim, world->speedOfLight ),
				world->speedOfLight, world->maxGamma, world->maxLinearSpeed );
			if ( state != NULL )
			{
				state->linearVelocity =
					r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
			}
		}
		else
		{
			r3Vec3d velocity = { 0 };
			if ( state != NULL )
			{
				velocity = oldSpeedOfLight > 0.0
							   ? r3VelocityFromMomentum( sim->momentum, oldSpeedOfLight )
							   : r3ToVec3d( state->linearVelocity );
			}
			r3SetRelativisticVelocity( world, body, sim, state, velocity );
		}
	}
}

void r3RefreshBodyContactIndices( r3World* world, r3Body* body )
{
	int encodedBodySimIndex = r3EncodeBodySimIndex( body );

	int contactKey = body->headContactKey;
	while ( contactKey != R3_NULL_INDEX )
	{
		int edgeIndex = contactKey & 1;
		int contactId = contactKey >> 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contactKey = contact->edges[edgeIndex].nextKey;

		if ( edgeIndex == 0 )
		{
			contact->encodedBodySimA = encodedBodySimIndex;
		}
		else
		{
			contact->encodedBodySimB = encodedBodySimIndex;
		}
	}
}

void r3SyncBodyFlags( r3World* world, r3Body* body )
{
	r3BodySim* bodySim = r3GetBodySim( world, body );

	// Preserve the sim only flags: fast for contact recycling, time of impact for debug draw.
	bodySim->flags = ( bodySim->flags & ( r3_isFast | r3_hadTimeOfImpact ) ) | ( body->flags & ~r3_bodyTransientFlags );

	r3BodyState* bodyState = r3GetBodyState( world, body );
	if ( bodyState != NULL )
	{
		bodyState->flags = body->flags & ~r3_bodyTransientFlags;
	}
}

static void r3CreateIslandForBody( r3World* world, int setIndex, r3Body* body )
{
	R3_ASSERT( body->islandId == R3_NULL_INDEX );
	R3_ASSERT( setIndex != r3_disabledSet );

	r3Island* island = r3CreateIsland( world, setIndex );
	r3Array_Push( island->bodies, body->id );
	body->islandId = island->islandId;
	body->islandIndex = 0;

	r3ValidateIsland( world, island->islandId );
}

static void r3RemoveBodyFromIsland( r3World* world, r3Body* body )
{
	if ( body->islandId == R3_NULL_INDEX )
	{
		R3_ASSERT( body->islandIndex == R3_NULL_INDEX );
		return;
	}

	int islandId = body->islandId;
	r3Island* island = r3Array_Get( world->islands, islandId );
	{
		int localIndex = body->islandIndex;
		int movedBodyId = island->bodies.data[island->bodies.count - 1];
		island->bodies.data[localIndex] = movedBodyId;
		R3_VALIDATE( world->bodies.data[movedBodyId].islandIndex == island->bodies.count - 1 );
		world->bodies.data[movedBodyId].islandIndex = localIndex;
		island->bodies.count -= 1;
	}

	if ( island->bodies.count == 0 )
	{
		// Destroy empty island
		R3_ASSERT( island->contacts.count == 0 );
		R3_ASSERT( island->joints.count == 0 );

		// Free the island
		r3DestroyIsland( world, island->islandId );
	}
	else
	{
		r3ValidateIsland( world, islandId );
	}

	body->islandId = R3_NULL_INDEX;
	body->islandIndex = R3_NULL_INDEX;
}

static void r3DestroyBodyContacts( r3World* world, r3Body* body, bool wakeBodies )
{
	// Destroy the attached contacts
	int edgeKey = body->headContactKey;
	while ( edgeKey != R3_NULL_INDEX )
	{
		int contactId = edgeKey >> 1;
		int edgeIndex = edgeKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		edgeKey = contact->edges[edgeIndex].nextKey;
		r3DestroyContact( world, contact, wakeBodies );
	}

	r3ValidateSolverSets( world );
}

r3BodyId r3CreateBody( r3WorldId worldId, const r3BodyDef* def )
{
	R3_CHECK_DEF( def );
	R3_ASSERT( r3IsValidPosition( def->position ) );
	R3_ASSERT( r3IsValidQuat( def->rotation ) );
	R3_ASSERT( r3IsValidVec3( def->linearVelocity ) );
	R3_ASSERT( r3IsValidVec3( def->angularVelocity ) );
	R3_ASSERT( r3IsValidFloat( def->linearDamping ) && def->linearDamping >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->angularDamping ) && def->angularDamping >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->sleepThreshold ) && def->sleepThreshold >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->safetyFactor ) && def->safetyFactor >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->gravityScale ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );

	if ( world == NULL || r3WorldHasCausalSolver( world ) )
	{
		return r3_nullBodyId;
	}

	world->locked = true;

	bool isAwake = ( def->isAwake || def->enableSleep == false ) && def->isEnabled;

	// determine the solver set
	int setId;
	if ( def->isEnabled == false )
	{
		// any body type can be disabled
		setId = r3_disabledSet;
	}
	else if ( def->type == r3_staticBody )
	{
		setId = r3_staticSet;
	}
	else if ( isAwake == true )
	{
		setId = r3_awakeSet;
	}
	else
	{
		// new set for a sleeping body in its own island
		setId = r3AllocId( &world->solverSetIdPool );
		if ( setId == world->solverSets.count )
		{
			// Create a zero initialized solver set. All sub-arrays are also zero initialized.
			r3Array_Push( world->solverSets, (r3SolverSet){ 0 } );
		}
		else
		{
			R3_ASSERT( world->solverSets.data[setId].setIndex == R3_NULL_INDEX );
		}

		world->solverSets.data[setId].setIndex = setId;
	}

	R3_ASSERT( 0 <= setId && setId < world->solverSets.count );

	int bodyId = r3AllocId( &world->bodyIdPool );

	uint32_t lockFlags = 0;
	lockFlags |= def->motionLocks.linearX ? r3_lockLinearX : 0;
	lockFlags |= def->motionLocks.linearY ? r3_lockLinearY : 0;
	lockFlags |= def->motionLocks.linearZ ? r3_lockLinearZ : 0;
	lockFlags |= def->motionLocks.angularX ? r3_lockAngularX : 0;
	lockFlags |= def->motionLocks.angularY ? r3_lockAngularY : 0;
	lockFlags |= def->motionLocks.angularZ ? r3_lockAngularZ : 0;

	r3SolverSet* set = r3Array_Get( world->solverSets, setId );
	r3BodySim* bodySim = r3Array_Emplace( set->bodySims );
	*bodySim = (r3BodySim){ 0 };
	bodySim->transform.p = def->position;
	bodySim->transform.q = def->rotation;
	bodySim->center = def->position;
	bodySim->rotation0 = bodySim->transform.q;
	bodySim->center0 = bodySim->center;
	bodySim->localCenter = r3Vec3_zero;
	bodySim->force = r3Vec3_zero;
	bodySim->torque = r3Vec3_zero;
	bodySim->invMass = 0.0f;
	bodySim->inertia = r3Mat3_zero;
	bodySim->invInertiaLocal = r3Mat3_zero;
	bodySim->minExtent = R3_HUGE;
	bodySim->maxExtent = r3Vec3_zero;
	bodySim->linearDamping = def->linearDamping;
	bodySim->angularDamping = def->angularDamping;
	bodySim->gravityScale = def->gravityScale;
	bodySim->momentum = (r3Vec4d){ 0.0, 0.0, 0.0, 0.0 };
	bodySim->properTime = 0.0;
	bodySim->internalEnergy = 0.0;
	bodySim->bodyId = bodyId;
	bodySim->flags = lockFlags;
	bodySim->flags |= def->isBullet ? r3_isBullet : 0;
	bodySim->flags |= def->allowFastRotation ? r3_allowFastRotation : 0;
	bodySim->flags |= def->type == r3_dynamicBody ? r3_dynamicFlag : 0;
	bodySim->flags |= def->enableSleep ? r3_enableSleep : 0;
	bodySim->flags |= def->enableContactRecycling ? r3_enableContactRecycling : 0;

	if ( setId == r3_awakeSet )
	{
		r3BodyState* bodyState = r3Array_Emplace( set->bodyStates );

		*bodyState = (r3BodyState){ 0 };
		bodyState->linearVelocity = def->linearVelocity;
		bodyState->angularVelocity = world->relativityMode == r3_relativitySpecial
										 ? r3ApplyAngularMotionLocks( lockFlags, def->angularVelocity )
										 : def->angularVelocity;
		bodyState->deltaRotation = r3Quat_identity;
		bodyState->flags = bodySim->flags;
	}

	if ( bodyId == world->bodies.count )
	{
		r3Array_Push( world->bodies, (r3Body){ 0 } );
	}
	else
	{
		R3_ASSERT( world->bodies.data[bodyId].id == R3_NULL_INDEX );
	}

	r3Body* body = r3Array_Get( world->bodies, bodyId );
	body->userData = def->userData;
	body->setIndex = setId;
	body->localIndex = set->bodySims.count - 1;
	body->generation += 1;
	body->headShapeId = R3_NULL_INDEX;
	body->shapeCount = 0;
	body->headChainId = R3_NULL_INDEX;
	body->headContactKey = R3_NULL_INDEX;
	body->contactCount = 0;
	body->headJointKey = R3_NULL_INDEX;
	body->jointCount = 0;
	body->islandId = R3_NULL_INDEX;
	body->islandIndex = R3_NULL_INDEX;
	body->bodyMoveIndex = R3_NULL_INDEX;
	body->id = bodyId;
	body->sleepThreshold = def->sleepThreshold;
	body->sleepTime = 0.0f;
	body->sleepVelocity = 0.0f;
	body->safetyFactor = def->safetyFactor;
	body->mass = 0.0f;
	body->nameId = r3AddName( &world->names, def->name );
	body->type = def->type;
	body->flags = bodySim->flags;

	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3BodyState* state = r3GetBodyState( world, body );
		r3Vec3d velocity = state != NULL ? r3ToVec3d( state->linearVelocity ) : (r3Vec3d){ 0 };
		r3SetRelativisticVelocity( world, body, bodySim, state, velocity );
	}

	// dynamic and kinematic bodies that are enabled need a island
	if ( setId >= r3_awakeSet )
	{
		r3CreateIslandForBody( world, setId, body );
	}

	r3ValidateSolverSets( world );

	r3BodyId id = { bodyId + 1, world->worldId, body->generation };

	world->locked = false;

	R3_REC_CREATE( world, CreateBody, id, worldId, *def );

	return id;
}

bool r3IsBodyAwake( r3World* world, r3Body* body )
{
	R3_UNUSED( world );
	return body->setIndex == r3_awakeSet;
}

bool r3WakeBody( r3World* world, r3Body* body )
{
	if ( body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeSolverSet( world, body->setIndex );
		r3ValidateSolverSets( world );
		return true;
	}

	return false;
}

bool r3WakeBodyWithLock( r3World* world, r3Body* body )
{
	R3_ASSERT( world->locked == false );
	world->locked = true;
	bool woke = r3WakeBody( world, body );
	world->locked = false;
	return woke;
}

void r3DestroyBody( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, DestroyBody, bodyId );

	world->locked = true;

	r3Body* body = r3GetBodyFullId( world, bodyId );

	// Wake bodies attached to this body, even if this body is static.
	bool wakeBodies = true;

	// Destroy the attached joints
	int edgeKey = body->headJointKey;
	while ( edgeKey != R3_NULL_INDEX )
	{
		int jointId = edgeKey >> 1;
		int edgeIndex = edgeKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		edgeKey = joint->edges[edgeIndex].nextKey;

		// Careful because this modifies the list being traversed
		r3DestroyJointInternal( world, joint, wakeBodies );
	}

	// Destroy all contacts attached to this body.
	r3DestroyBodyContacts( world, body, wakeBodies );

	// Destroy the attached shapes and their broad-phase proxies.
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );

		if ( shape->type == r3_compoundShape )
		{
			R3_ASSERT( world->compoundShapeCount > 0 );
			world->compoundShapeCount -= 1;
		}

		if ( shape->sensorIndex != R3_NULL_INDEX )
		{
			r3DestroySensor( world, shape );
		}

		r3DestroyShapeProxy( shape, &world->broadPhase );

		r3DestroyShapeAllocations( world, shape );

		// Return shape to free list.
		r3FreeId( &world->shapeIdPool, shapeId );
		shape->id = R3_NULL_INDEX;

		shapeId = shape->nextShapeId;
	}

	r3RemoveBodyFromIsland( world, body );

	// Remove body sim from solver set that owns it
	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	int movedIndex = r3Array_RemoveSwap( set->bodySims, body->localIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fix moved body index
		r3BodySim* movedSim = set->bodySims.data + body->localIndex;
		int movedId = movedSim->bodyId;
		r3Body* movedBody = r3Array_Get( world->bodies, movedId );
		R3_ASSERT( movedBody->localIndex == movedIndex );
		movedBody->localIndex = body->localIndex;
		r3RefreshBodyContactIndices( world, movedBody );
	}

	// Remove body state from awake set
	if ( body->setIndex == r3_awakeSet )
	{
		int result = r3Array_RemoveSwap( set->bodyStates, body->localIndex );
		R3_UNUSED( result );
		R3_ASSERT( result == movedIndex );
	}
	else if ( set->setIndex >= r3_firstSleepingSet && set->bodySims.count == 0 )
	{
		// Remove solver set if it's now an orphan.
		r3DestroySolverSet( world, set->setIndex );
	}

	// Free body and id (preserve body revision)
	r3FreeId( &world->bodyIdPool, body->id );

	body->setIndex = R3_NULL_INDEX;
	body->localIndex = R3_NULL_INDEX;
	body->id = R3_NULL_INDEX;

	r3ValidateSolverSets( world );

	world->locked = false;
}

int r3Body_GetContactCapacity( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );

	// Conservative and fast
	return body->contactCount;
}

int r3Body_GetContactData( r3BodyId bodyId, r3ContactData* contactData, int capacity )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );

	int contactKey = body->headContactKey;
	int index = 0;
	while ( contactKey != R3_NULL_INDEX && index < capacity )
	{
		int contactId = contactKey >> 1;
		int edgeIndex = contactKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );

		// Is contact touching?
		if ( contact->flags & r3_contactTouchingFlag )
		{
			r3Shape* shapeA = r3Array_Get( world->shapes, contact->shapeIdA );
			r3Shape* shapeB = r3Array_Get( world->shapes, contact->shapeIdB );

			contactData[index].contactId = (r3ContactId){ contact->contactId + 1, bodyId.world0, 0, contact->generation };
			contactData[index].shapeIdA = (r3ShapeId){ shapeA->id + 1, bodyId.world0, shapeA->generation };
			contactData[index].shapeIdB = (r3ShapeId){ shapeB->id + 1, bodyId.world0, shapeB->generation };
			contactData[index].manifolds = contact->manifolds;
			contactData[index].manifoldCount = contact->manifoldCount;
			index += 1;
		}

		contactKey = contact->edges[edgeIndex].nextKey;
	}

	R3_ASSERT( index <= capacity );

	return index;
}

r3AABB r3Body_ComputeAABB( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return (r3AABB){ 0 };
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->headShapeId == R3_NULL_INDEX )
	{
		r3WorldTransform transform = r3GetBodyTransform( world, body->id );
		r3Vec3 p = r3ToVec3( transform.p );
		return (r3AABB){ p, p };
	}

	const r3BodySim* sim = r3GetBodySim( world, body );
	r3Shape* shape = r3Array_Get( world->shapes, body->headShapeId );
	r3AABB aabb = r3ComputeShapeQueryAABB( world, body, sim, shape );
	while ( shape->nextShapeId != R3_NULL_INDEX )
	{
		shape = r3Array_Get( world->shapes, shape->nextShapeId );
		aabb = r3AABB_Union( aabb, r3ComputeShapeQueryAABB( world, body, sim, shape ) );
	}

	return aabb;
}

float r3Body_GetClosestPoint( r3BodyId bodyId, r3Vec3* result, r3Vec3 target )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		*result = (r3Vec3){ 0 };
		return 0.0f;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );
	r3Transform transform = r3ToRelativeTransform( sim->transform, r3Pos_zero );

	float closestDistance = FLT_MAX;
	r3Vec3 closestPoint = transform.p;

	r3DistanceInput input = { 0 };
	input.proxyA = (r3ShapeProxy){ &target, 1, 0.0f };

	// Target rides in frame A at the origin, so the relative pose of the shape in A is the body transform
	input.transform = transform;
	input.useRadii = false;

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		r3ShapeType type = shape->type;
		if ( type != r3_sphereShape && type != r3_capsuleShape && type != r3_hullShape )
		{
			continue;
		}

		r3Vec3 point;
		float distance;
		if ( !r3ClosestPointOnContractedShape( world, body, sim, shape, target, false, &point,
											   &distance ) )
		{
			input.proxyB = r3MakeShapeProxy( shape );
			r3SimplexCache cache = { 0 };
			r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );
			point = output.pointB;
			distance = output.distance;
		}
		if ( distance < closestDistance )
		{
			closestDistance = distance;
			closestPoint = point;
		}
	}

	*result = closestPoint;
	return closestDistance;
}

r3BodyCastResult r3Body_CastRay( r3BodyId bodyId, r3Pos origin, r3Vec3 translation, r3QueryFilter filter, float maxFraction,
								 r3WorldTransform bodyTransform )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return (r3BodyCastResult){ 0 };
	}

	r3BodyCastResult result = { 0 };
	r3Body* body = r3GetBodyFullId( world, bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		if ( r3ShouldQueryCollide( &shape->filter, &filter ) == false )
		{
			continue;
		}

		r3WorldCastOutput shapeOutput = r3RayCastBodyShape( world, body, sim, shape, &bodyTransform,
															origin, translation, maxFraction );

		if ( shapeOutput.hit == false )
		{
			continue;
		}

		if ( shapeOutput.fraction > maxFraction )
		{
			continue;
		}

		// Careful with id, shapeId is the next shape.
		r3ShapeId id = { shape->id + 1, bodyId.world0, shape->generation };

		int materialIndex = r3ClampInt( shapeOutput.materialIndex, 0, shape->materialCount - 1 );
		uint64_t userMaterialId = r3GetShapeMaterials( shape )[materialIndex].userMaterialId;

		result = (r3BodyCastResult){
			.shapeId = id,
			.point = shapeOutput.point,
			.normal = shapeOutput.normal,
			.fraction = shapeOutput.fraction,
			.triangleIndex = shapeOutput.triangleIndex,
			.userMaterialId = userMaterialId,
			.iterations = shapeOutput.iterations,
			.hit = true,
		};

		maxFraction = shapeOutput.fraction;
	}

	return result;
}

r3BodyCastResult r3Body_CastShape( r3BodyId bodyId, r3Pos origin, const r3ShapeProxy* proxy, r3Vec3 translation,
								   r3QueryFilter filter, float maxFraction, bool canEncroach, r3WorldTransform bodyTransform )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return (r3BodyCastResult){ 0 };
	}

	r3BodyCastResult result = { 0 };
	r3Body* body = r3GetBodyFullId( world, bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	r3ShapeCastInput shapeInput = { 0 };
	shapeInput.proxy = *proxy;
	shapeInput.translation = translation;
	shapeInput.maxFraction = maxFraction;
	shapeInput.canEncroach = canEncroach;

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		if ( r3ShouldQueryCollide( &shape->filter, &filter ) == false )
		{
			continue;
		}

		r3WorldCastOutput shapeOutput =
			r3CastBodyShape( world, body, sim, shape, &bodyTransform, origin, &shapeInput );

		if ( shapeOutput.hit == false )
		{
			continue;
		}

		if ( shapeOutput.fraction > shapeInput.maxFraction )
		{
			continue;
		}

		// Careful with id, shapeId is the next shape.
		r3ShapeId id = { shape->id + 1, bodyId.world0, shape->generation };
		int materialIndex = r3ClampInt( shapeOutput.materialIndex, 0, shape->materialCount - 1 );
		uint64_t userMaterialId = r3GetShapeMaterials( shape )[materialIndex].userMaterialId;

		result = (r3BodyCastResult){
			.shapeId = id,
			.point = shapeOutput.point,
			.normal = shapeOutput.normal,
			.fraction = shapeOutput.fraction,
			.triangleIndex = shapeOutput.triangleIndex,
			.userMaterialId = userMaterialId,
			.iterations = shapeOutput.iterations,
			.hit = true,
		};

		shapeInput.maxFraction = shapeOutput.fraction;
	}

	return result;
}

bool r3Body_OverlapShape( r3BodyId bodyId, r3Pos origin, const r3ShapeProxy* proxy, r3QueryFilter filter,
						  r3WorldTransform bodyTransform )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return false;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		if ( r3ShouldQueryCollide( &shape->filter, &filter ) == false )
		{
			continue;
		}

		bool overlaps =
			r3OverlapBodyShape( world, body, sim, shape, &bodyTransform, origin, proxy );
		if ( overlaps )
		{
			return true;
		}
	}

	return false;
}

int r3Body_CollideMover( r3BodyId bodyId, r3BodyPlaneResult* bodyPlanes, int planeCapacity, r3Pos origin, const r3Capsule* mover,
						 r3QueryFilter filter, r3WorldTransform bodyTransform )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0;
	}

	if ( planeCapacity == 0 )
	{
		return 0;
	}

	int resultCount = 0;
	r3Body* body = r3GetBodyFullId( world, bodyId );

	const r3BodySim* sim = r3GetBodySim( world, body );

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		if ( r3ShouldQueryCollide( &shape->filter, &filter ) == false )
		{
			continue;
		}

		r3ShapeType type = shape->type;
		if ( type != r3_sphereShape && type != r3_capsuleShape && type != r3_hullShape )
		{
			continue;
		}

		r3PlaneResult plane;
		int count = r3CollideMoverBodyShape( &plane, 1, world, body, sim, shape, &bodyTransform,
											 origin, mover );

		if ( count > 0 )
		{
			r3ShapeId id = { shape->id + 1, bodyId.world0, shape->generation };
			bodyPlanes[resultCount] = (r3BodyPlaneResult){ .shapeId = id, .result = plane };
			resultCount += 1;
			if ( resultCount == planeCapacity )
			{
				return resultCount;
			}
		}
	}

	return resultCount;
}

r3BodyTOIResult r3Body_TimeOfImpactMover( r3BodyId bodyId, r3Pos origin, const r3Capsule* mover, r3Vec3 moverTranslation,
										  r3QueryFilter filter, r3WorldTransform bodyTransform1, r3WorldTransform bodyTransform2 )
{
	r3BodyTOIResult result = { 0 };
	result.fraction = 1.0f;

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return result;
	}

	r3Transform xf1 = r3ToRelativeTransform( bodyTransform1, origin );
	r3Transform xf2 = r3ToRelativeTransform( bodyTransform2, origin );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	r3Vec3 localCenter = bodySim->localCenter;

	r3Vec3 capsulePoints[2] = { mover->center1, mover->center2 };
	r3TOIInput input = { 0 };
	input.proxyB = (r3ShapeProxy){
		.points = capsulePoints,
		.count = 2,
		.radius = mover->radius,
	};
	input.sweepA.c1 = r3TransformPoint( xf1, localCenter );
	input.sweepA.c2 = r3TransformPoint( xf2, localCenter );
	input.sweepA.q1 = bodyTransform1.q;
	input.sweepA.q2 = bodyTransform2.q;
	input.sweepA.localCenter = localCenter;

	input.sweepB.c1 = r3Vec3_zero;
	input.sweepB.c2 = moverTranslation;
	input.sweepB.q1 = r3Quat_identity;
	input.sweepB.q2 = r3Quat_identity;
	input.sweepB.localCenter = r3Vec3_zero;

	input.maxFraction = 1.0f;
	bool useContractedSweep = r3GetBodyContraction( world, body, bodySim ).inverseGamma != 1.0;
	bool rotating = fabsf( r3DotQuat( bodyTransform1.q, bodyTransform2.q ) ) < 1.0f - FLT_EPSILON;
	r3Vec3d bodyTranslation = { (double)bodyTransform2.p.x - bodyTransform1.p.x,
								(double)bodyTransform2.p.y - bodyTransform1.p.y,
								(double)bodyTransform2.p.z - bodyTransform1.p.z };
	if ( useContractedSweep && rotating )
	{
		bodyTranslation = r3Sub3d( r3ToVec3d( input.sweepA.c2 ), r3ToVec3d( input.sweepA.c1 ) );
	}

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		if ( r3ShouldQueryCollide( &shape->filter, &filter ) == false )
		{
			continue;
		}

		r3ShapeType type = shape->type;
		if ( type != r3_sphereShape && type != r3_capsuleShape && type != r3_hullShape )
		{
			continue;
		}

		r3TOIOutput output;
		if ( useContractedSweep )
		{
			r3LabConvex target = r3MakeLabConvex( world, body, bodySim, shape, bodyTransform1.q );
			r3LabConvex capsule = { .proxy = input.proxyB,
									.contraction = { .inverseGamma = 1.0 },
									.rotation = r3Mat3_identity };
			r3Vec3d start = r3ToVec3d( input.sweepA.c1 );
			r3Vec3d relative = r3Sub3d( r3ToVec3d( moverTranslation ), bodyTranslation );
			r3LabConvexCast cast;
			if ( rotating )
			{
				double radius = r3Length3d( r3ToVec3d( r3ComputeShapeExtent( shape, localCenter ).maxExtent ) );
				r3LabSweepRotation rotation = { input.sweepA.q1, input.sweepA.q2, radius };
				cast = r3SweepRotatingLabConvex( target, &capsule, rotation, r3Scale3d( -1.0, start ), relative, input.maxFraction );
			}
			else
			{
				cast = r3SweepLabConvexPair( &target, &capsule, r3Scale3d( -1.0, start ), relative, input.maxFraction );
			}
			r3Vec3d point =
				r3Add3d( r3Add3d( start, r3Scale3d( cast.time, bodyTranslation ) ), cast.point );
			output = (r3TOIOutput){ .fraction = cast.hit ? (float)cast.time : 1.0f,
									.normal = r3Vec3From3d( cast.normal ),
									.point = r3Vec3From3d( point ) };
		}
		else
		{
			input.proxyA = r3MakeShapeProxy( shape );
			output = r3TimeOfImpact( &input );
			R3_VALIDATE( output.state != r3_toiStateUnknown );
		}

		// Mimic behavior in r3ContinuousQueryCallback. Ignore shapes that initially overlap.
		if (0.0f < output.fraction && output.fraction < result.fraction)
		{
			input.maxFraction = output.fraction;

			result.point = r3OffsetPos( origin, output.point );
			result.normal = output.normal;
			result.fraction = output.fraction;
			result.shapeId = (r3ShapeId){
				.index1 = shape->id + 1,
				.world0 = world->worldId,
				.generation = shape->generation,
			};
		}
	}

	return result;
}

// This computes the deviation of the principal inertia values without computing eigenvalues.
// It computes:
// ((I1 - I2)^2 + (I1 - I3)^2 + (I2 - I3)^2) / (I1^2 + I2^2 + I3^2)
// https://en.wikipedia.org/wiki/Cauchy_stress_tensor#Stress_deviator_tensor
static void r3UpdateIsotropicInertia( r3World* world, r3Body* body, r3BodySim* bodySim )
{
	r3Matrix3 inertia = bodySim->inertia;
	float mean = ( inertia.cx.x + inertia.cy.y + inertia.cz.z ) / 3.0f;
	float dx = inertia.cx.x - mean;
	float dy = inertia.cy.y - mean;
	float dz = inertia.cz.z - mean;
	float offDiagonal = inertia.cy.x * inertia.cy.x + inertia.cz.x * inertia.cz.x + inertia.cz.y * inertia.cz.y;

	// This is the square of the Frobenius matrix norm.
	// https://en.wikipedia.org/wiki/Matrix_norm
	float deviation = dx * dx + dy * dy + dz * dz + 2.0f * offDiagonal;

	float tolerance = world->isotropicInertiaTolerance;

	if ( 2.0f * deviation > 3.0f * tolerance * tolerance * mean * mean )
	{
		body->flags |= r3_enableGyroscopicTorque;
	}
	else
	{
		body->flags &= ~r3_enableGyroscopicTorque;
	}

	r3SyncBodyFlags( world, body );
}

static void r3UpdateCenterVelocity( r3World* world, r3Body* body, r3BodySim* sim,
									double previousMomentumMass, r3Pos oldCenter )
{
	r3BodyState* state = r3GetBodyState( world, body );
	r3Vec3 deltaLinear = state != NULL
							 ? r3Cross( state->angularVelocity, r3SubPos( sim->center, oldCenter ) )
							 : r3Vec3_zero;
	if ( world->relativityMode == r3_relativitySpecial )
	{
		if ( state == NULL )
		{
			r3SetRelativisticVelocity( world, body, sim, NULL, (r3Vec3d){ 0 } );
		}
		else if ( deltaLinear.x == 0.0f && deltaLinear.y == 0.0f && deltaLinear.z == 0.0f )
		{
			// A mass edit at a fixed center keeps the same proper velocity.
			double mass = r3BodyMomentumMass( body, sim, world->speedOfLight );
			r3Vec3d p =
				r3Scale3d( mass / previousMomentumMass, r3SpatialMomentum( sim->momentum ) );
			sim->momentum = r3MomentumFromSpatial( p, mass, world->speedOfLight );
			state->linearVelocity =
				r3SolverVelocityFromMomentum( sim->momentum, world->speedOfLight );
		}
		else
		{
			r3Vec3d velocity =
				r3Add3d( r3VelocityFromMomentum( sim->momentum, world->speedOfLight ),
						 r3ToVec3d( deltaLinear ) );
			r3SetRelativisticVelocity( world, body, sim, state, velocity );
		}
	}
	else if ( state != NULL )
	{
		state->linearVelocity = r3Add( state->linearVelocity, deltaLinear );
	}
}

static double r3GetBodyMassScale( const r3World* world, const r3Body* body, const r3BodySim* sim )
{
	if ( world->relativityMode == r3_relativitySpecial && body->type == r3_dynamicBody &&
		 body->mass > 0.0f && sim->internalEnergy != 0.0 )
	{
		return r3BodyMomentumMass( body, sim, world->speedOfLight ) / body->mass;
	}
	return 1.0;
}

void r3RefreshBodyEffectiveMass( const r3World* world, const r3Body* body, r3BodySim* sim )
{
	double massScale = r3GetBodyMassScale( world, body, sim );
	sim->invMass = body->mass > 0.0f ? (float)( 1.0 / ( massScale * body->mass ) ) : 0.0f;

	// The rest geometry is fixed and heat is uniformly distributed in that geometry.
	// Keep the cold inertia for mass-data round trips and scale the solver's inverse tensor.
	float det = r3Det( sim->inertia );
	R3_ASSERT( det >= 0.0f );
	sim->invInertiaLocal =
		det > 0.0f ? r3MulSM( (float)( 1.0 / massScale ), r3InvertT( sim->inertia ) ) : r3Mat3_zero;
	r3Matrix3 rotation = r3MakeMatrixFromQuat( sim->transform.q );
	sim->invInertiaWorld =
		r3MulMM( r3MulMM( rotation, sim->invInertiaLocal ), r3Transpose( rotation ) );
}

static void r3RecomputeBodyMassData( r3World* world, r3Body* body, double previousMomentumMass )
{
	r3BodySim* bodySim = r3GetBodySim( world, body );
	r3Pos oldCenter = bodySim->center;

	// Mass is no longer dirty
	body->flags &= ~r3_dirtyMass;
	body->flags &= ~r3_enableGyroscopicTorque;
	r3SyncBodyFlags( world, body );

	// Compute mass data from shapes. Each shape has its own density.
	body->mass = 0.0f;
	bodySim->inertia = r3Mat3_zero;
	bodySim->invMass = 0.0f;
	bodySim->invInertiaLocal = r3Mat3_zero;
	bodySim->invInertiaWorld = r3Mat3_zero;
	bodySim->localCenter = r3Vec3_zero;
	bodySim->minExtent = R3_HUGE;
	bodySim->maxExtent = r3Vec3_zero;

	if ( body->headShapeId == R3_NULL_INDEX )
	{
		if ( world->relativityMode == r3_relativitySpecial )
		{
			bodySim->center = bodySim->transform.p;
			bodySim->center0 = bodySim->center;
			r3UpdateCenterVelocity( world, body, bodySim, previousMomentumMass, oldCenter );
		}
		return;
	}

	// Static and kinematic sims have zero mass.
	if ( body->type != r3_dynamicBody )
	{
		bodySim->center = bodySim->transform.p;
		bodySim->center0 = bodySim->center;

		// Need extents for kinematic bodies for sleeping to work correctly.
		if ( body->type == r3_kinematicBody )
		{
			int shapeId = body->headShapeId;
			while ( shapeId != R3_NULL_INDEX )
			{
				const r3Shape* s = r3Array_Get( world->shapes, shapeId );

				r3ShapeExtent extent = r3ComputeShapeExtent( s, r3Vec3_zero );
				bodySim->minExtent = r3MinFloat( bodySim->minExtent, extent.minExtent );
				bodySim->maxExtent = r3Max( bodySim->maxExtent, extent.maxExtent );

				shapeId = s->nextShapeId;
			}
		}

		if ( world->relativityMode == r3_relativitySpecial )
		{
			r3UpdateCenterVelocity( world, body, bodySim, previousMomentumMass, oldCenter );
		}
		return;
	}

	int shapeCount = body->shapeCount;
	r3MassData* masses = r3StackAlloc( &world->stack, shapeCount * sizeof( r3MassData ), "mass data" );

	// Accumulate mass over all shapes.
	r3Vec3 localCenter = r3Vec3_zero;
	int shapeId = body->headShapeId;
	int shapeIndex = 0;
	while ( shapeId != R3_NULL_INDEX )
	{
		const r3Shape* s = r3Array_Get( world->shapes, shapeId );
		shapeId = s->nextShapeId;

		if ( s->density == 0.0f )
		{
			masses[shapeIndex] = (r3MassData){ 0 };
			shapeIndex += 1;
			continue;
		}

		r3MassData massData = r3ComputeShapeMass( s );
		body->mass += massData.mass;
		localCenter = r3MulAdd( localCenter, massData.mass, massData.center );

		masses[shapeIndex] = massData;
		shapeIndex += 1;
	}

	// Compute center of mass.
	if ( body->mass > 0.0f )
	{
		bodySim->invMass = 1.0f / body->mass;
		localCenter = r3MulSV( bodySim->invMass, localCenter );
	}

	// Second loop to accumulate the rotational inertia about the center of mass
	for ( shapeIndex = 0; shapeIndex < shapeCount; ++shapeIndex )
	{
		r3MassData massData = masses[shapeIndex];
		if ( massData.mass == 0.0f )
		{
			continue;
		}

		// Shift to center of mass. This is safe because it can only increase.
		r3Vec3 offset = r3Sub( localCenter, massData.center );
		r3Matrix3 inertia = r3AddMM( massData.inertia, r3Steiner( massData.mass, offset ) );
		bodySim->inertia = r3AddMM( bodySim->inertia, inertia );
	}

	r3StackFree( &world->stack, masses );
	masses = NULL;

	r3RefreshBodyEffectiveMass( world, body, bodySim );

	// Move center of mass.
	bodySim->localCenter = localCenter;
	bodySim->center = r3TransformWorldPoint( bodySim->transform, bodySim->localCenter );
	bodySim->center0 = bodySim->center;

	r3UpdateCenterVelocity( world, body, bodySim, previousMomentumMass, oldCenter );
	r3RefreshBodyQueryBounds( world, body, bodySim );

	// Compute body extents relative to center of mass
	shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* s = r3Array_Get( world->shapes, shapeId );

		r3ShapeExtent extent = r3ComputeShapeExtent( s, localCenter );
		bodySim->minExtent = r3MinFloat( bodySim->minExtent, extent.minExtent );
		bodySim->maxExtent = r3Max( bodySim->maxExtent, extent.maxExtent );

		shapeId = s->nextShapeId;
	}

	// When the center of mass changes, any cached contact manifold becomes invalid.
	int edgeKey = body->headContactKey;
	while ( edgeKey != R3_NULL_INDEX )
	{
		int contactId = edgeKey >> 1;
		int edgeIndex = edgeKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contact->flags &= ~r3_relativeTransformValid;

		edgeKey = contact->edges[edgeIndex].nextKey;
	}

	// Apply fixed rotation
	if ( ( bodySim->flags & r3_fixedRotation ) == r3_fixedRotation )
	{
		bodySim->inertia = r3Mat3_zero;
		bodySim->invInertiaLocal = r3Mat3_zero;
		bodySim->invInertiaWorld = r3Mat3_zero;
	}

	r3UpdateIsotropicInertia( world, body, bodySim );
}

void r3UpdateBodyMassData( r3World* world, r3Body* body )
{
	r3RecomputeBodyMassData(
		world, body, r3BodyMomentumMass( body, r3GetBodySim( world, body ), world->speedOfLight ) );
}

r3Pos r3Body_GetPosition( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return transform.p;
}

r3Quat r3Body_GetRotation( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return transform.q;
}

r3WorldTransform r3Body_GetTransform( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return r3GetBodyTransformQuick( world, body );
}

r3AffineTransform r3Body_GetAffineTransform( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return r3AffineTransform_identity;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	r3Matrix3 R = r3MakeMatrixFromQuat( sim->transform.q );

	r3Contraction contraction = r3GetBodyContraction( world, body, sim );
	if ( contraction.inverseGamma != 1.0 )
	{
		r3Matrix3 linear = {
			r3Vec3From3d( r3ApplyContraction( contraction, r3ToVec3d( R.cx ) ) ),
			r3Vec3From3d( r3ApplyContraction( contraction, r3ToVec3d( R.cy ) ) ),
			r3Vec3From3d( r3ApplyContraction( contraction, r3ToVec3d( R.cz ) ) ),
		};
		r3Pos translation = r3OffsetPos( sim->center, r3Neg( r3MulMV( linear, sim->localCenter ) ) );
		return r3MakeAffineTransform( linear, translation );
	}

	return r3MakeAffineTransform( R, sim->transform.p );
}

r3Vec3 r3Body_GetLocalPoint( r3BodyId bodyId, r3Pos worldPoint )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return r3InvTransformWorldPoint( transform, worldPoint );
}

r3Pos r3Body_GetWorldPoint( r3BodyId bodyId, r3Vec3 localPoint )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return r3TransformWorldPoint( transform, localPoint );
}

r3Vec3 r3Body_GetLocalVector( r3BodyId bodyId, r3Vec3 worldVector )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return r3InvRotateVector( transform.q, worldVector );
}

r3Vec3 r3Body_GetWorldVector( r3BodyId bodyId, r3Vec3 localVector )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	return r3RotateVector( transform.q, localVector );
}

void r3Body_SetTransform( r3BodyId bodyId, r3Pos position, r3Quat rotation )
{
	R3_ASSERT( r3IsValidPosition( position ) );
	R3_ASSERT( r3IsValidQuat( rotation ) );
	R3_ASSERT( r3Body_IsValid( bodyId ) );
	r3World* world = r3GetWorld( bodyId.world0 );
	R3_ASSERT( world->locked == false );

	R3_REC( world, BodySetTransform, bodyId, position, rotation );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );

	bodySim->transform.p = position;
	bodySim->transform.q = rotation;
	bodySim->center = r3TransformWorldPoint( bodySim->transform, bodySim->localCenter );

	r3Matrix3 rotationMatrix = r3MakeMatrixFromQuat( bodySim->transform.q );
	bodySim->invInertiaWorld = r3MulMM( r3MulMM( rotationMatrix, bodySim->invInertiaLocal ), r3Transpose( rotationMatrix ) );

	bodySim->rotation0 = bodySim->transform.q;
	bodySim->center0 = bodySim->center;

	r3BroadPhase* broadPhase = &world->broadPhase;

	r3WorldTransform transform = bodySim->transform;
	const float speculativeDistance = R3_SPECULATIVE_DISTANCE;

	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		r3AABB aabb = r3ComputeFatShapeAABB( shape, transform, speculativeDistance );
		shape->aabb = aabb;
		aabb = r3ExpandShapeQueryBounds( world, body, bodySim, shape, aabb );

		r3AABB* shapeFatAABB = world->fatAABBs.data + shapeId;
		if ( r3AABB_Contains( *shapeFatAABB, aabb ) == false )
		{
			r3AABB fatAABB = r3AABB_Inflate( aabb, shape->aabbMargin );
			*shapeFatAABB = fatAABB;

			// The body could be disabled
			if ( shape->proxyKey != R3_NULL_INDEX )
			{
				r3BroadPhase_MoveProxy( broadPhase, shape->proxyKey, fatAABB );
			}
		}

		shapeId = shape->nextShapeId;
	}
}

r3Vec3 r3Body_GetLinearVelocity( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodyState* state = r3GetBodyState( world, body );
	if ( state != NULL )
	{
		return state->linearVelocity;
	}
	return r3Vec3_zero;
}

r3Vec3 r3Body_GetAngularVelocity( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodyState* state = r3GetBodyState( world, body );
	if ( state != NULL )
	{
		return state->angularVelocity;
	}
	return r3Vec3_zero;
}

void r3Body_SetLinearVelocity( r3BodyId bodyId, r3Vec3 linearVelocity )
{
	R3_ASSERT( r3IsValidVec3( linearVelocity ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodySetLinearVelocity, bodyId, linearVelocity );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( body->type == r3_staticBody )
	{
		return;
	}

	if ( r3LengthSquared( linearVelocity ) > 0.0f )
	{
		r3WakeBodyWithLock( world, body );
	}

	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return;
	}

	r3SetBodyVelocity( world, body, state, linearVelocity );
}

void r3Body_SetAngularVelocity( r3BodyId bodyId, r3Vec3 angularVelocity )
{
	R3_ASSERT( r3IsValidVec3( angularVelocity ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodySetAngularVelocity, bodyId, angularVelocity );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( body->type == r3_staticBody )
	{
		return;
	}

	// Apply locks to avoid waking
	r3Vec3 w = r3ApplyAngularMotionLocks( body->flags, angularVelocity );

	if ( r3LengthSquared( w ) != 0.0f )
	{
		r3WakeBodyWithLock( world, body );
	}

	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return;
	}

	state->angularVelocity = w;
}

void r3Body_SetTargetTransform( r3BodyId bodyId, r3WorldTransform target, float timeStep, bool wake )
{
	R3_ASSERT( r3IsValidWorldTransform( target ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodySetTargetTransform, bodyId, target, timeStep, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( body->setIndex == r3_disabledSet )
	{
		return;
	}

	if ( body->type == r3_staticBody || timeStep <= 0.0f )
	{
		return;
	}

	if ( body->setIndex != r3_awakeSet && wake == false )
	{
		return;
	}

	r3BodySim* sim = r3GetBodySim( world, body );

	// Compute linear velocity. The center difference is taken in world precision then demoted.
	r3Pos center1 = sim->center;
	r3Pos center2 = r3TransformWorldPoint( target, sim->localCenter );
	float invTimeStep = 1.0f / timeStep;
	r3Vec3 linearVelocity = r3MulSV( invTimeStep, r3SubPos( center2, center1 ) );

	// Compute angular velocity:
	// q' = 0.5 * w * q
	// <~> ( q2 - q1 ) / dt =  0.5 * w * q1
	// <=> w = 2 * ( q2 - q1 ) * Conjugate( q1 ) / dt
	r3Quat q1 = sim->transform.q;
	r3Quat q2 = target.q;

	// Use the shortest arc quaternion
	if ( r3DotQuat( q1, q2 ) < 0.0f )
	{
		q2 = r3NegateQuat( q2 );
	}

	r3Quat dq = { r3Sub( q2.v, q1.v ), q2.s - q1.s };
	r3Quat omega = r3MulQuat( dq, r3Conjugate( q1 ) );
	r3Vec3 angularVelocity = r3MulSV( 2.0f * invTimeStep, omega.v );

	// Early out if the body is asleep already and the desired movement is small
	if ( body->setIndex != r3_awakeSet )
	{
		float maxVelocity = r3Length( linearVelocity ) + r3Length( r3Mul( angularVelocity, sim->maxExtent ) );

		// Return if velocity would be sleepy
		if ( maxVelocity < body->sleepThreshold )
		{
			return;
		}

		// Must wake for state to exist
		r3WakeBodyWithLock( world, body );
	}

	R3_ASSERT( body->setIndex == r3_awakeSet );

	r3BodyState* state = r3GetBodyState( world, body );
	r3SetBodyVelocity( world, body, state, linearVelocity );
	if ( world->relativityMode == r3_relativitySpecial && body->type == r3_dynamicBody )
	{
		sim = r3GetBodySim( world, body );
		double c = world->speedOfLight;
		double gamma = r3GammaFromMomentum( sim->momentum, r3BodyMomentumMass( body, sim, c ), c );
		float sinHalfAngle = r3Length( omega.v );
		if ( sinHalfAngle > 0.0f )
		{
			double halfAngle = atan2( sinHalfAngle, r3DotQuat( q1, q2 ) );
			angularVelocity =
				r3MulSV( (float)( 2.0 * gamma * halfAngle * invTimeStep / sinHalfAngle ), omega.v );
		}
	}
	state->angularVelocity = world->relativityMode == r3_relativitySpecial
								 ? r3ApplyAngularMotionLocks( state->flags, angularVelocity )
								 : angularVelocity;
}

// Differentiate the equal-lab-time pose with the boost held fixed.
static r3Vec3 r3GetRelativisticPointVelocity( const r3World* world, const r3Body* body,
											  const r3BodySim* sim, const r3BodyState* state,
											  r3Contraction contraction, r3Vec3d restArm )
{
	double c = world->speedOfLight;
	double clockRate =
		body->type == r3_dynamicBody
			? 1.0 / r3GammaFromMomentum( sim->momentum, r3BodyMomentumMass( body, sim, c ), c )
			: 1.0;
	r3Vec3d speed =
		r3LabSpinVelocity( contraction, clockRate, r3ToVec3d( state->angularVelocity ), restArm );
	return r3Add( state->linearVelocity, r3Vec3From3d( speed ) );
}

r3Vec3 r3Body_GetLocalPointVelocity( r3BodyId bodyId, r3Vec3 localPoint )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return r3Vec3_zero;
	}

	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	r3BodySim* bodySim = r3Array_Get( set->bodySims, body->localIndex );

	r3Vec3 r = r3RotateVector( bodySim->transform.q, r3Sub( localPoint, bodySim->localCenter ) );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3Contraction contraction = r3GetBodyContraction( world, body, bodySim );
		return r3GetRelativisticPointVelocity( world, body, bodySim, state, contraction,
											   r3ToVec3d( r ) );
	}
	r3Vec3 v = r3Add( state->linearVelocity, r3Cross( state->angularVelocity, r ) );
	return v;
}

r3Vec3 r3Body_GetWorldPointVelocity( r3BodyId bodyId, r3Pos worldPoint )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return r3Vec3_zero;
	}

	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );
	r3BodySim* bodySim = r3Array_Get( set->bodySims, body->localIndex );

	r3Vec3 r = r3SubPos( worldPoint, bodySim->center );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3Contraction contraction = r3GetBodyContraction( world, body, bodySim );
		r3Vec3d labArm = r3ToVec3d( r );
		r3Vec3d restArm = r3RemoveContraction( contraction, labArm );
		return r3GetRelativisticPointVelocity( world, body, bodySim, state, contraction, restArm );
	}
	r3Vec3 v = r3Add( state->linearVelocity, r3Cross( state->angularVelocity, r ) );
	return v;
}

void r3Body_ApplyForce( r3BodyId bodyId, r3Vec3 force, r3Pos point, bool wake )
{
	R3_ASSERT( r3IsValidVec3( force ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyForce, bodyId, force, point, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		r3BodySim* bodySim = r3GetBodySim( world, body );
		bodySim->force = r3Add( bodySim->force, force );
		r3Vec3 arm = r3SubPos( point, bodySim->center );
		r3Vec3 torque;
		if ( world->relativityMode == r3_relativitySpecial && body->type == r3_dynamicBody && body->mass > 0.0f )
		{
			r3Contraction contraction = r3GetBodyContraction( world, body, bodySim );
			r3Vec3d spinRate = r3RestSpinImpulse( contraction, r3ToVec3d( arm ), r3ToVec3d( force ) );
			double c = world->speedOfLight;
			double gamma = r3GammaFromMomentum( bodySim->momentum, r3BodyMomentumMass( body, bodySim, c ), c );
			// The lab force supplies impulse per lab second. Euler integration uses proper time.
			torque = r3Vec3From3d( r3Scale3d( gamma, spinRate ) );
		}
		else
		{
			torque = r3Cross( arm, force );
		}
		bodySim->torque = r3Add( bodySim->torque, torque );
	}
}

void r3Body_ApplyForceToCenter( r3BodyId bodyId, r3Vec3 force, bool wake )
{
	R3_ASSERT( r3IsValidVec3( force ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyForceToCenter, bodyId, force, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		r3BodySim* bodySim = r3GetBodySim( world, body );
		bodySim->force = r3Add( bodySim->force, force );
	}
}

void r3Body_ApplyTorque( r3BodyId bodyId, r3Vec3 torque, bool wake )
{
	R3_ASSERT( r3IsValidVec3( torque ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyTorque, bodyId, torque, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		r3BodySim* bodySim = r3GetBodySim( world, body );
		bodySim->torque = r3Add( bodySim->torque, torque );
	}
}

void r3ApplyRelativisticBodyImpulse( const r3World* world, const r3Body* body, r3BodySim* sim,
									 r3BodyState* state, r3Vec3 impulse )
{
	double c = world->speedOfLight;
	double mass = r3BodyMomentumMass( body, sim, c );
	r3Vec3d linearImpulse = r3ApplyLinearMotionLocks( state->flags, r3ToVec3d( impulse ) );
	r3Vec4d momentum = r3AddImpulseToMomentum( sim->momentum, linearImpulse, mass, c );
	sim->momentum = r3ClampMomentum( momentum, mass, c, world->maxGamma, world->maxLinearSpeed );
	state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, c );
}

void r3Body_ApplyLinearImpulse( r3BodyId bodyId, r3Vec3 impulse, r3Pos point, bool wake )
{
	R3_ASSERT( r3IsValidVec3( impulse ) );
	R3_ASSERT( r3IsValidPosition( point ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyLinearImpulse, bodyId, impulse, point, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		int localIndex = body->localIndex;
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
		r3BodyState* state = r3Array_Get( set->bodyStates, localIndex );
		r3BodySim* bodySim = r3Array_Get( set->bodySims, localIndex );

		r3Vec3 arm = r3SubPos( point, bodySim->center );
		if ( world->relativityMode == r3_relativitySpecial && bodySim->invMass > 0.0f )
		{
			r3Contraction contraction = r3GetBodyContraction( world, body, bodySim );
			r3Vec3 spinImpulse = r3Vec3From3d( r3RestSpinImpulse( contraction, r3ToVec3d( arm ), r3ToVec3d( impulse ) ) );
			r3ApplyRelativisticSpinImpulse( bodySim, state, spinImpulse );
			r3ApplyRelativisticBodyImpulse( world, body, bodySim, state, impulse );
		}
		else
		{
			state->linearVelocity = r3MulAdd( state->linearVelocity, bodySim->invMass, impulse );

			float maxLinearSpeed = world->maxLinearSpeed;
			if ( r3LengthSquared( state->linearVelocity ) > maxLinearSpeed * maxLinearSpeed )
			{
				state->linearVelocity = r3MulSV( maxLinearSpeed, r3Normalize( state->linearVelocity ) );
			}
			state->angularVelocity = r3Add( state->angularVelocity, r3MulMV( bodySim->invInertiaWorld, r3Cross( arm, impulse ) ) );
		}
	}
}

void r3Body_ApplyLinearImpulseToCenter( r3BodyId bodyId, r3Vec3 impulse, bool wake )
{
	R3_ASSERT( r3IsValidVec3( impulse ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyLinearImpulseToCenter, bodyId, impulse, wake );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		int localIndex = body->localIndex;
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
		r3BodyState* state = r3Array_Get( set->bodyStates, localIndex );
		r3BodySim* bodySim = r3Array_Get( set->bodySims, localIndex );

		if ( world->relativityMode == r3_relativitySpecial && bodySim->invMass > 0.0f )
		{
			r3ApplyRelativisticBodyImpulse( world, body, bodySim, state, impulse );
		}
		else
		{
			state->linearVelocity = r3MulAdd( state->linearVelocity, bodySim->invMass, impulse );

			float maxLinearSpeed = world->maxLinearSpeed;
			if ( r3LengthSquared( state->linearVelocity ) > maxLinearSpeed * maxLinearSpeed )
			{
				state->linearVelocity = r3MulSV( maxLinearSpeed, r3Normalize( state->linearVelocity ) );
			}
		}
	}
}

void r3Body_ApplyAngularImpulse( r3BodyId bodyId, r3Vec3 impulse, bool wake )
{
	R3_ASSERT( r3IsValidVec3( impulse ) );
	R3_ASSERT( r3Body_IsValid( bodyId ) );

	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyApplyAngularImpulse, bodyId, impulse, wake );

	int id = bodyId.index1 - 1;
	r3Body* body = r3Array_Get( world->bodies, id );
	R3_ASSERT( body->generation == bodyId.generation );

	if ( wake && body->setIndex >= r3_firstSleepingSet )
	{
		// this will not invalidate body pointer
		r3WakeBodyWithLock( world, body );
	}

	if ( body->setIndex == r3_awakeSet )
	{
		int localIndex = body->localIndex;
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_awakeSet );
		r3BodyState* state = r3Array_Get( set->bodyStates, localIndex );
		r3BodySim* bodySim = r3Array_Get( set->bodySims, localIndex );

		if ( world->relativityMode == r3_relativitySpecial )
		{
			r3ApplyRelativisticSpinImpulse( bodySim, state, impulse );
			return;
		}
		r3Vec3 localImpulse = r3InvRotateVector( bodySim->transform.q, impulse );
		r3Vec3 localAngularVelocityDelta = r3MulMV( bodySim->invInertiaLocal, localImpulse );
		state->angularVelocity =
			r3Add( state->angularVelocity, r3RotateVector( bodySim->transform.q, localAngularVelocityDelta ) );
	}
}

r3BodyType r3Body_GetType( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->type;
}

// This should follow similar steps as you would get destroying and recreating the body, shapes, and joints.
// Contacts are difficult to preserve because the broad-phase pairs change, so I just destroy them.
// todo with a bit more effort I could support an option to let the body sleep
//
// Revised steps:
// 1 Skip disabled bodies
// 2 Destroy all contacts on the body
// 3 Wake the body
// 4 For all joints attached to the body
//  - wake attached bodies
//  - remove from island
//  - move to static set temporarily
// 5 Change the body type and transfer the body
// 6 If the body was static
//   - create an island for the body
//   Else if the body is becoming static
//   - remove it from the island
// 7 For all joints
//  - if either body is non-static
//    - link into island
//    - transfer to constraint graph
// 8 For all shapes
//  - Destroy proxy in old tree
//  - Create proxy in new tree
// Notes:
// - the implementation below tries to minimize the number of predicates, so some
//   operations may have no effect, such as transferring a joint to the same set
void r3Body_SetType( r3BodyId bodyId, r3BodyType type )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetType, bodyId, (int32_t)type );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	r3BodyType originalType = body->type;
	if ( originalType == type )
	{
		return;
	}

	if ( type != r3_staticBody )
	{
		int shapeId = body->headShapeId;
		while ( shapeId != R3_NULL_INDEX )
		{
			r3Shape* shape = r3Array_Get( world->shapes, shapeId );
			if ( shape->type == r3_compoundShape || shape->type == r3_heightShape )
			{
				// Setting the body type is not supported for bodies with compound shapes
				return;
			}

			shapeId = shape->nextShapeId;
		}
	}

	world->locked = true;
	double previousMomentumMass =
		r3BodyMomentumMass( body, r3GetBodySim( world, body ), world->speedOfLight );

	// Stage 1: skip disabled bodies
	if ( body->setIndex == r3_disabledSet )
	{
		// Disabled bodies don't change solver sets or islands when they change type.
		body->type = type;

		if ( type == r3_dynamicBody )
		{
			body->flags |= r3_dynamicFlag;
		}
		else
		{
			body->flags &= ~r3_dynamicFlag;
		}

		r3SyncBodyFlags( world, body );

		// Body type affects the mass properties
		r3RecomputeBodyMassData( world, body, previousMomentumMass );
		world->locked = false;
		return;
	}

	// Stage 2: destroy all contacts but don't wake bodies (because we don't need to)
	bool wakeBodies = false;
	r3DestroyBodyContacts( world, body, wakeBodies );

	// Stage 3: wake this body (does nothing if body is static), otherwise it will also wake
	// all bodies in the same sleeping solver set.
	r3WakeBody( world, body );

	// Stage 4: move joints to temporary storage
	r3SolverSet* staticSet = r3Array_Get( world->solverSets, r3_staticSet );

	int jointKey = body->headJointKey;
	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		jointKey = joint->edges[edgeIndex].nextKey;

		// Joint may be disabled by other body
		if ( joint->setIndex == r3_disabledSet )
		{
			continue;
		}

		// Wake attached bodies. The r3WakeBody call above does not wake bodies
		// attached to a static body. But it is necessary because the body may have
		// no joints.
		r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
		r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );
		r3WakeBody( world, bodyA );
		r3WakeBody( world, bodyB );

		// Remove joint from island
		r3UnlinkJoint( world, joint );

		// It is necessary to transfer all joints to the static set
		// so they can be added to the constraint graph below and acquire consistent colors.
		r3SolverSet* jointSourceSet = r3Array_Get( world->solverSets, joint->setIndex );
		r3TransferJoint( world, staticSet, jointSourceSet, joint );
	}

	// Stage 5: change the body type and transfer body
	body->type = type;

	if ( type == r3_dynamicBody )
	{
		body->flags |= r3_dynamicFlag;
	}
	else
	{
		body->flags &= ~r3_dynamicFlag;
	}

	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	r3SolverSet* sourceSet = r3Array_Get( world->solverSets, body->setIndex );
	r3SolverSet* targetSet = type == r3_staticBody ? staticSet : awakeSet;

	// Transfer body
	r3TransferBody( world, targetSet, sourceSet, body );

	// Stage 6: update island participation for the body
	if ( originalType == r3_staticBody )
	{
		// Create island for body
		r3CreateIslandForBody( world, r3_awakeSet, body );
	}
	else if ( type == r3_staticBody )
	{
		// Remove body from island.
		r3RemoveBodyFromIsland( world, body );
	}

	// Stage 7: Transfer joints to the target set
	jointKey = body->headJointKey;
	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );

		jointKey = joint->edges[edgeIndex].nextKey;

		// Joint may be disabled by other body
		if ( joint->setIndex == r3_disabledSet )
		{
			continue;
		}

		// All joints were transferred to the static set in an earlier stage
		R3_ASSERT( joint->setIndex == r3_staticSet );

		r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
		r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );
		R3_ASSERT( bodyA->setIndex == r3_staticSet || bodyA->setIndex == r3_awakeSet );
		R3_ASSERT( bodyB->setIndex == r3_staticSet || bodyB->setIndex == r3_awakeSet );

		if ( bodyA->type == r3_dynamicBody || bodyB->type == r3_dynamicBody )
		{
			r3TransferJoint( world, awakeSet, staticSet, joint );
		}
	}

	// Recreate shape proxies in broadphase
	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );

		// Setting the body type is not supported for bodies with compound shapes
		R3_ASSERT( shape->type != r3_compoundShape );

		shapeId = shape->nextShapeId;
		r3DestroyShapeProxy( shape, &world->broadPhase );
		bool forcePairCreation = true;
		r3CreateShapeProxy( world, shape, type, transform, forcePairCreation );
	}

	// Relink all joints
	jointKey = body->headJointKey;
	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		jointKey = joint->edges[edgeIndex].nextKey;

		int otherEdgeIndex = edgeIndex ^ 1;
		int otherBodyId = joint->edges[otherEdgeIndex].bodyId;
		r3Body* otherBody = r3Array_Get( world->bodies, otherBodyId );

		if ( otherBody->setIndex == r3_disabledSet )
		{
			continue;
		}

		if ( body->type != r3_dynamicBody && otherBody->type != r3_dynamicBody )
		{
			continue;
		}

		r3LinkJoint( world, joint );
	}

	r3SyncBodyFlags( world, body );

	// Body type affects the mass
	r3RecomputeBodyMassData( world, body, previousMomentumMass );

	r3ValidateSolverSets( world );
	r3ValidateIsland( world, body->islandId );

	world->locked = false;
}

void r3Body_SetName( r3BodyId bodyId, const char* name )
{
	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodySetName, bodyId, name );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	body->nameId = r3AddName( &world->names, name );
}

const char* r3Body_GetName( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return r3FindNameWithDefault( &world->names, body->nameId, "" );
}

void r3Body_SetUserData( r3BodyId bodyId, void* userData )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	body->userData = userData;
}

void* r3Body_GetUserData( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->userData;
}

float r3Body_GetMass( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		return (float)( body->mass * r3GetBodyMassScale( world, body, r3GetBodySim( world, body ) ) );
	}
	return body->mass;
}

float r3Body_GetRestMass( r3BodyId bodyId )
{
	return r3Body_GetMass( bodyId );
}

double r3Body_GetRelativisticMass( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_dynamicBody || world->relativityMode != r3_relativitySpecial )
	{
		return (double)body->mass;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	return body->mass > 0.0f ? sim->momentum.w / world->speedOfLight : 0.0;
}

double r3Body_GetGamma( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 1.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return 1.0;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	return r3GammaFromMomentum( sim->momentum, r3BodyMomentumMass( body, sim, world->speedOfLight ),
								world->speedOfLight );
}

double r3Body_GetSpeed( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return 0.0;
	}

	if ( world->relativityMode == r3_relativitySpecial )
	{
		r3BodySim* sim = r3GetBodySim( world, body );
		return r3Length3d( r3VelocityFromMomentum( sim->momentum, world->speedOfLight ) );
	}

	double vx = (double)state->linearVelocity.x;
	double vy = (double)state->linearVelocity.y;
	double vz = (double)state->linearVelocity.z;
	return sqrt( vx * vx + vy * vy + vz * vz );
}

r3Vec3 r3Body_GetMomentum( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return r3Vec3_zero;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_dynamicBody || body->mass <= 0.0f )
	{
		return r3Vec3_zero;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		return (r3Vec3){ (float)sim->momentum.x, (float)sim->momentum.y, (float)sim->momentum.z };
	}

	r3BodyState* state = r3GetBodyState( world, body );
	if ( state == NULL )
	{
		return r3Vec3_zero;
	}

	return r3MulSV( body->mass, state->linearVelocity );
}

static double r3ClassicalTranslationalEnergy( const r3Body* body, const r3BodyState* state )
{
	if ( state == NULL )
	{
		return 0.0;
	}

	double speed = r3Length( state->linearVelocity );
	return 0.5 * body->mass * speed * speed;
}

double r3Body_GetTotalEnergy( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_dynamicBody || body->mass <= 0.0f )
	{
		return 0.0;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		return r3TotalEnergy( sim->momentum, world->speedOfLight );
	}

	return r3ClassicalTranslationalEnergy( body, r3GetBodyState( world, body ) );
}

double r3Body_GetKineticEnergy( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_dynamicBody || body->mass <= 0.0f )
	{
		return 0.0;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	if ( world->relativityMode == r3_relativitySpecial )
	{
		return r3KineticEnergy( sim->momentum, r3BodyMomentumMass( body, sim, world->speedOfLight ),
								world->speedOfLight );
	}

	return r3ClassicalTranslationalEnergy( body, r3GetBodyState( world, body ) );
}

r3BodyEnergyBreakdown r3Body_GetEnergyBreakdown( r3BodyId bodyId )
{
	r3BodyEnergyBreakdown energy = { 0 };
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return energy;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	const r3BodySim* sim = r3GetBodySim( world, body );
	energy.restFrameHeat = sim->internalEnergy;
	if ( body->type != r3_dynamicBody || body->mass <= 0.0f )
	{
		return energy;
	}

	const r3BodyState* state = r3GetBodyState( world, body );
	if ( state != NULL )
	{
		energy.restFrameSpinEnergy =
			r3RestSpinEnergy( sim->inertia, r3GetBodyMassScale( world, body, sim ),
							  sim->transform.q, state->angularVelocity );
	}

	if ( world->relativityMode == r3_relativitySpecial )
	{
		double c = world->speedOfLight;
		double restMass = r3BodyMomentumMass( body, sim, c );
		energy.coldRestEnergy = ( body->mass * c ) * c;
		energy.labTranslationalKineticEnergy = r3KineticEnergy( sim->momentum, restMass, c );
		energy.labMassShellEnergy = r3TotalEnergy( sim->momentum, c );
		energy.labSpinInclusiveEnergy =
			c * r3EnergyOverCWithSpin( sim->momentum, restMass * c, energy.restFrameSpinEnergy, c );
	}
	else
	{
		energy.labTranslationalKineticEnergy = r3ClassicalTranslationalEnergy( body, state );
		energy.labMassShellEnergy = energy.labTranslationalKineticEnergy;
		energy.labSpinInclusiveEnergy = energy.labMassShellEnergy + energy.restFrameSpinEnergy;
	}

	return energy;
}

r3BodyEnergySample r3SampleBodyEnergy( const r3Body* body, const r3BodySim* sim,
									   const r3BodyState* state, r3Quat pose, double c )
{
	double spin =
		state != NULL ? r3MeasureBodySpin( body, sim, pose, state->angularVelocity, c ) : 0.0;
	double mass = r3BodyMomentumMass( body, sim, c );
	r3Vec4d momentum = r3MomentumWithSpin( sim->momentum, mass * c, spin, c );
	double kinetic = r3KineticEnergy( momentum, mass + ( spin / c ) / c, c );
	return (r3BodyEnergySample){ momentum, kinetic, spin };
}

r3EnergyMomentumV1 r3Body_GetEnergyMomentumV1( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL || world->relativityMode != r3_relativitySpecial )
	{
		return (r3EnergyMomentumV1){ 0 };
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->type != r3_dynamicBody || body->mass <= 0.0f )
	{
		return (r3EnergyMomentumV1){ 0 };
	}

	const r3BodySim* sim = r3GetBodySim( world, body );
	r3BodyEnergySample sample = r3SampleBodyEnergy( body, sim, r3GetBodyState( world, body ),
													sim->transform.q, world->speedOfLight );
	r3Vec4d p = sample.momentum;
	return (r3EnergyMomentumV1){ p.w * world->speedOfLight, { p.x, p.y, p.z } };
}

double r3Body_GetRapidity( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return 0.0;
	}

	r3BodySim* sim = r3GetBodySim( world, body );
	return r3RapidityFromMomentum(
		sim->momentum, r3BodyMomentumMass( body, sim, world->speedOfLight ), world->speedOfLight );
}

double r3Body_GetProperTime( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	return sim->properTime;
}

double r3Body_GetInternalEnergy( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return 0.0;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	return sim->internalEnergy;
}

void r3Body_SetInternalEnergy( r3BodyId bodyId, double internalEnergy )
{
	if ( !isfinite( internalEnergy ) || internalEnergy < 0.0 )
	{
		return;
	}
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	double c = world->speedOfLight;
	double heatMass = ( internalEnergy / c ) / c;
	if ( heatMass > FLT_MAX )
	{
		return;
	}

	if ( world->relativityMode == r3_relativitySpecial && body->type == r3_dynamicBody &&
		 body->mass > 0.0f )
	{
		double previousMass = r3BodyMomentumMass( body, sim, c );
		double mass = body->mass + heatMass;
		double scale = mass / body->mass;
		if ( mass > FLT_MAX || scale > FLT_MAX ||
			 !r3IsValidMatrix3( r3MulSM( (float)scale, sim->inertia ) ) )
		{
			return;
		}

		r3Vec3d p = r3Scale3d( mass / previousMass, r3SpatialMomentum( sim->momentum ) );
		r3Vec4d momentum = r3MomentumFromSpatial( p, mass, c );
		if ( !isfinite( r3TotalEnergy( momentum, c ) ) || fabs( p.x ) > FLT_MAX ||
			 fabs( p.y ) > FLT_MAX || fabs( p.z ) > FLT_MAX )
		{
			return;
		}

		sim->internalEnergy = internalEnergy;
		sim->momentum = momentum;
		r3RefreshBodyEffectiveMass( world, body, sim );
		r3BodyState* state = r3GetBodyState( world, body );
		if ( state != NULL )
		{
			state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, c );
		}
	}
	else
	{
		sim->internalEnergy = internalEnergy;
	}

	R3_REC( world, BodySetInternalEnergy, bodyId, internalEnergy );
}

r3Matrix3 r3Body_GetRestRotationalInertia( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return r3MulSM( (float)r3GetBodyMassScale( world, body, bodySim ), bodySim->inertia );
}

r3Matrix3 r3Body_GetLocalRotationalInertia( r3BodyId bodyId )
{
	return r3Body_GetRestRotationalInertia( bodyId );
}

float r3Body_GetInverseMass( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	return sim->invMass;
}

r3Matrix3 r3Body_GetWorldInverseRotationalInertia( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* sim = r3GetBodySim( world, body );
	return sim->invInertiaWorld;
}

r3Vec3 r3Body_GetLocalCenter( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->localCenter;
}

r3Pos r3Body_GetWorldCenter( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->center;
}

void r3Body_SetMassData( r3BodyId bodyId, r3MassData massData )
{
	R3_ASSERT( r3IsValidFloat( massData.mass ) && massData.mass >= 0.0f );
	R3_ASSERT( r3IsValidMatrix3( massData.inertia ) );
	R3_ASSERT( r3IsValidVec3( massData.center ) );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetMassData, bodyId, massData );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );

	// Mass is no longer dirty
	body->flags &= ~r3_dirtyMass;
	r3SyncBodyFlags( world, body );

	double previousMomentumMass = r3BodyMomentumMass( body, bodySim, world->speedOfLight );
	body->mass = massData.mass;
	bodySim->localCenter = massData.center;

	r3Pos oldCenter = bodySim->center;
	r3Pos center = r3TransformWorldPoint( bodySim->transform, massData.center );
	bodySim->center = center;
	bodySim->center0 = center;
	bodySim->inertia = massData.inertia;

	r3UpdateCenterVelocity( world, body, bodySim, previousMomentumMass, oldCenter );
	r3RefreshBodyQueryBounds( world, body, bodySim );

	r3RefreshBodyEffectiveMass( world, body, bodySim );

	// Apply fixed rotation
	if ( ( bodySim->flags & r3_fixedRotation ) == r3_fixedRotation )
	{
		bodySim->inertia = r3Mat3_zero;
		bodySim->invInertiaLocal = r3Mat3_zero;
		bodySim->invInertiaWorld = r3Mat3_zero;
	}

	r3UpdateIsotropicInertia( world, body, bodySim );

	// Update extents using supplied mass center.
	bodySim->minExtent = R3_HUGE;
	bodySim->maxExtent = r3Vec3_zero;
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		const r3Shape* s = r3Array_Get( world->shapes, shapeId );
		r3ShapeExtent extent = r3ComputeShapeExtent( s, massData.center );
		bodySim->minExtent = r3MinFloat( bodySim->minExtent, extent.minExtent );
		bodySim->maxExtent = r3Max( bodySim->maxExtent, extent.maxExtent );
		shapeId = s->nextShapeId;
	}

	// When the center of mass changes, any cached contact manifold becomes invalid.
	int edgeKey = body->headContactKey;
	while ( edgeKey != R3_NULL_INDEX )
	{
		int contactId = edgeKey >> 1;
		int edgeIndex = edgeKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contact->flags &= ~r3_relativeTransformValid;

		edgeKey = contact->edges[edgeIndex].nextKey;
	}
}

r3MassData r3Body_GetMassData( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	r3MassData massData = { body->mass, bodySim->localCenter, bodySim->inertia };
	return massData;
}

void r3Body_ApplyMassFromShapes( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyApplyMassFromShapes, bodyId );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3UpdateBodyMassData( world, body );
}

void r3Body_SetLinearDamping( r3BodyId bodyId, float linearDamping )
{
	R3_ASSERT( r3IsValidFloat( linearDamping ) && linearDamping >= 0.0f );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetLinearDamping, bodyId, linearDamping );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	bodySim->linearDamping = linearDamping;
}

float r3Body_GetLinearDamping( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->linearDamping;
}

void r3Body_SetAngularDamping( r3BodyId bodyId, float angularDamping )
{
	R3_ASSERT( r3IsValidFloat( angularDamping ) && angularDamping >= 0.0f );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetAngularDamping, bodyId, angularDamping );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	bodySim->angularDamping = angularDamping;
}

float r3Body_GetAngularDamping( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->angularDamping;
}

void r3Body_SetGravityScale( r3BodyId bodyId, float gravityScale )
{
	R3_ASSERT( r3Body_IsValid( bodyId ) );
	R3_ASSERT( r3IsValidFloat( gravityScale ) );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetGravityScale, bodyId, gravityScale );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	bodySim->gravityScale = gravityScale;
}

float r3Body_GetGravityScale( r3BodyId bodyId )
{
	R3_ASSERT( r3Body_IsValid( bodyId ) );
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->gravityScale;
}

bool r3Body_IsAwake( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->setIndex == r3_awakeSet;
}

void r3Body_SetAwake( r3BodyId bodyId, bool awake )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetAwake, bodyId, awake );

	world->locked = true;

	r3Body* body = r3GetBodyFullId( world, bodyId );

	if ( awake && body->setIndex >= r3_firstSleepingSet )
	{
		r3WakeBody( world, body );
	}
	else if ( awake == false && body->setIndex == r3_awakeSet )
	{
		r3Island* island = r3Array_Get( world->islands, body->islandId );
		if ( island->constraintRemoveCount > 0 )
		{
			// Must split the island before sleeping. This is expensive.
			r3SplitIsland( world, body->islandId );
		}

		r3TrySleepIsland( world, body->islandId );
	}

	world->locked = false;
}

bool r3Body_IsEnabled( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->setIndex != r3_disabledSet;
}

bool r3Body_IsSleepEnabled( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return ( body->flags & r3_enableSleep ) == r3_enableSleep;
}

void r3Body_SetSleepThreshold( r3BodyId bodyId, float sleepThreshold )
{
	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodySetSleepThreshold, bodyId, sleepThreshold );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	body->sleepThreshold = sleepThreshold;
}

float r3Body_GetSleepThreshold( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->sleepThreshold;
}

void r3Body_SetSafetyFactor( r3BodyId bodyId, float safetyFactor )
{
	R3_ASSERT( r3IsValidFloat( safetyFactor ) && safetyFactor >= 0.0f );

	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetSafetyFactor, bodyId, safetyFactor );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	body->safetyFactor = safetyFactor;
}

float r3Body_GetSafetyFactor( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->safetyFactor;
}

void r3Body_EnableSleep( r3BodyId bodyId, bool enableSleep )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyEnableSleep, bodyId, enableSleep );

	r3Body* body = r3GetBodyFullId( world, bodyId );

	bool flag = ( body->flags & r3_enableSleep ) == r3_enableSleep;
	if ( enableSleep == flag )
	{
		return;
	}

	world->locked = true;

	body->flags = enableSleep ? body->flags | r3_enableSleep : body->flags & ~r3_enableSleep;
	r3SyncBodyFlags( world, body );

	if ( enableSleep == false )
	{
		r3WakeBody( world, body );
	}

	world->locked = false;
}

// Disabling a body requires a lot of detailed bookkeeping, but it is a valuable feature.
// The most challenging aspect that joints may connect to bodies that are not disabled.
void r3Body_Disable( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyDisable, bodyId );

	world->locked = true;

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->setIndex == r3_disabledSet )
	{
		world->locked = false;
		return;
	}

	// Destroy contacts and wake bodies touching this body. This avoid floating bodies.
	// This is necessary even for static bodies.
	bool wakeBodies = true;
	r3DestroyBodyContacts( world, body, wakeBodies );

	// The current solver set of the body
	r3SolverSet* set = r3Array_Get( world->solverSets, body->setIndex );

	// Disabled bodies and connected joints are moved to the disabled set
	r3SolverSet* disabledSet = r3Array_Get( world->solverSets, r3_disabledSet );

	// Unlink joints and transfer them to the disabled set
	int jointKey = body->headJointKey;
	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		jointKey = joint->edges[edgeIndex].nextKey;

		// joint may already be disabled by other body
		if ( joint->setIndex == r3_disabledSet )
		{
			continue;
		}

		R3_ASSERT( joint->setIndex == set->setIndex || set->setIndex == r3_staticSet || joint->setIndex == r3_staticSet );

		// Remove joint from island
		r3UnlinkJoint( world, joint );

		// Transfer joint to disabled set
		r3SolverSet* jointSet = r3Array_Get( world->solverSets, joint->setIndex );
		r3TransferJoint( world, disabledSet, jointSet, joint );
	}

	// Remove shapes from broad-phase
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;
		r3DestroyShapeProxy( shape, &world->broadPhase );
	}

	// Disabled bodies are not in an island. If the island becomes empty it will be destroyed.
	r3RemoveBodyFromIsland( world, body );

	// Transfer body sim
	r3TransferBody( world, disabledSet, set, body );

	r3ValidateConnectivity( world );
	r3ValidateSolverSets( world );

	world->locked = false;
}

void r3Body_Enable( r3BodyId bodyId )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyEnable, bodyId );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( body->setIndex != r3_disabledSet )
	{
		return;
	}

	r3SolverSet* disabledSet = r3Array_Get( world->solverSets, r3_disabledSet );
	int setId = body->type == r3_staticBody ? r3_staticSet : r3_awakeSet;
	r3SolverSet* targetSet = r3Array_Get( world->solverSets, setId );

	r3TransferBody( world, targetSet, disabledSet, body );

	r3WorldTransform transform = r3GetBodyTransformQuick( world, body );

	// Add shapes to broad-phase
	r3BodyType proxyType = body->type;
	bool forcePairCreation = true;
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;

		r3CreateShapeProxy( world, shape, proxyType, transform, forcePairCreation );
	}

	if ( setId != r3_staticSet )
	{
		r3CreateIslandForBody( world, setId, body );
	}

	// Transfer joints. If the other body is disabled, don't transfer.
	// If the other body is sleeping, wake it.
	int jointKey = body->headJointKey;
	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		R3_ASSERT( joint->setIndex == r3_disabledSet );
		R3_ASSERT( joint->islandId == R3_NULL_INDEX );

		jointKey = joint->edges[edgeIndex].nextKey;

		r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
		r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );

		if ( bodyA->setIndex == r3_disabledSet || bodyB->setIndex == r3_disabledSet )
		{
			// one body is still disabled
			continue;
		}

		// Transfer joint first
		int jointSetId;
		if ( bodyA->type != r3_dynamicBody && bodyB->type != r3_dynamicBody )
		{
			jointSetId = r3_staticSet;
		}
		else if ( bodyA->setIndex == r3_staticSet )
		{
			jointSetId = bodyB->setIndex;
		}
		else
		{
			jointSetId = bodyA->setIndex;
		}

		r3SolverSet* jointSet = r3Array_Get( world->solverSets, jointSetId );
		r3TransferJoint( world, jointSet, disabledSet, joint );

		// Now that the joint is in the correct set, I can link the joint in the island.
		if ( jointSetId != r3_staticSet )
		{
			r3LinkJoint( world, joint );
		}
	}

	r3ValidateSolverSets( world );
}

void r3Body_SetMotionLocks( r3BodyId bodyId, r3MotionLocks locks )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetMotionLocks, bodyId, locks );

	uint32_t newLocks = 0;
	newLocks |= locks.linearX ? r3_lockLinearX : 0;
	newLocks |= locks.linearY ? r3_lockLinearY : 0;
	newLocks |= locks.linearZ ? r3_lockLinearZ : 0;
	newLocks |= locks.angularX ? r3_lockAngularX : 0;
	newLocks |= locks.angularY ? r3_lockAngularY : 0;
	newLocks |= locks.angularZ ? r3_lockAngularZ : 0;

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( ( body->flags & r3_allLocks ) == newLocks )
	{
		return;
	}

	bool fixedRotation1 = ( body->flags & r3_fixedRotation ) == r3_fixedRotation;
	bool fixedRotation2 = ( newLocks & r3_fixedRotation ) == r3_fixedRotation;

	body->flags &= ~r3_allLocks;
	body->flags |= newLocks;

	r3SyncBodyFlags( world, body );

	r3BodyState* state = r3GetBodyState( world, body );

	if ( state != NULL )
	{
		if ( locks.linearX )
		{
			state->linearVelocity.x = 0.0f;
		}

		if ( locks.linearY )
		{
			state->linearVelocity.y = 0.0f;
		}

		if ( locks.linearZ )
		{
			state->linearVelocity.z = 0.0f;
		}

		state->angularVelocity = r3ApplyAngularMotionLocks( body->flags, state->angularVelocity );
	}

	if ( world->relativityMode == r3_relativitySpecial && body->type != r3_staticBody )
	{
		r3BodySim* sim = r3GetBodySim( world, body );
		r3Vec3d before = r3SpatialMomentum( sim->momentum );
		r3Vec3d after = r3ApplyLinearMotionLocks( body->flags, before );
		if ( after.x != before.x || after.y != before.y || after.z != before.z )
		{
			// A newly installed stationary guide removes only the component
			// along the locked axis. Publish the new canonical state immediately.
			double c = world->speedOfLight;
			sim->momentum = r3MomentumFromSpatial( after, r3BodyMomentumMass( body, sim, c ), c );
			if ( state != NULL )
			{
				state->linearVelocity = r3SolverVelocityFromMomentum( sim->momentum, c );
			}
			r3RefreshBodyQueryBounds( world, body, sim );
		}
	}

	if ( fixedRotation1 != fixedRotation2 )
	{
		r3UpdateBodyMassData( world, body );
	}
}

r3MotionLocks r3Body_GetMotionLocks( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );

	r3MotionLocks locks;
	locks.linearX = ( body->flags & r3_lockLinearX );
	locks.linearY = ( body->flags & r3_lockLinearY );
	locks.linearZ = ( body->flags & r3_lockLinearZ );
	locks.angularX = ( body->flags & r3_lockAngularX );
	locks.angularY = ( body->flags & r3_lockAngularY );
	locks.angularZ = ( body->flags & r3_lockAngularZ );
	return locks;
}

void r3Body_SetBullet( r3BodyId bodyId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodySetBullet, bodyId, flag );

	uint32_t newFlag = flag ? r3_isBullet : 0;

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( ( body->flags & r3_isBullet ) == newFlag )
	{
		return;
	}

	body->flags &= ~r3_isBullet;
	body->flags |= newFlag;

	r3SyncBodyFlags( world, body );
}

bool r3Body_IsBullet( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return ( body->flags & r3_isBullet ) != 0;
}

void r3Body_AllowFastRotation( r3BodyId bodyId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyAllowFastRotation, bodyId, flag );

	uint32_t newFlag = flag ? r3_allowFastRotation : 0;

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( ( body->flags & r3_allowFastRotation ) == newFlag )
	{
		return;
	}

	body->flags &= ~r3_allowFastRotation;
	body->flags |= newFlag;

	r3SyncBodyFlags( world, body );
}

bool r3Body_IsFastRotationAllowed( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return ( body->flags & r3_allowFastRotation ) != 0;
}

void r3Body_EnableContactRecycling( r3BodyId bodyId, bool flag )
{
	r3World* world = r3GetUnlockedWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, BodyEnableContactRecycling, bodyId, flag );

	uint32_t newFlag = flag ? r3_enableContactRecycling : 0;

	r3Body* body = r3GetBodyFullId( world, bodyId );
	if ( ( body->flags & r3_enableContactRecycling ) == newFlag )
	{
		return;
	}

	body->flags &= ~r3_enableContactRecycling;
	body->flags |= newFlag;

	r3SyncBodyFlags( world, body );
}

bool r3Body_IsContactRecyclingEnabled( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return ( body->flags & r3_enableContactRecycling ) != 0;
}

void r3Body_EnableHitEvents( r3BodyId bodyId, bool flag )
{
	r3World* world = r3GetWorld( bodyId.world0 );

	R3_REC( world, BodyEnableHitEvents, bodyId, flag );

	r3Body* body = r3GetBodyFullId( world, bodyId );
	int shapeId = body->headShapeId;
	while ( shapeId != R3_NULL_INDEX )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		shape->flags = flag ? shape->flags | r3_enableHitEvents : shape->flags & ~r3_enableHitEvents;
		shapeId = shape->nextShapeId;
	}
}

r3WorldId r3Body_GetWorld( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	return (r3WorldId){ (uint16_t)( bodyId.world0 + 1 ), world->generation };
}

int r3Body_GetShapeCount( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->shapeCount;
}

int r3Body_GetShapes( r3BodyId bodyId, r3ShapeId* shapeArray, int capacity )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	int shapeId = body->headShapeId;
	int shapeCount = 0;
	while ( shapeId != R3_NULL_INDEX && shapeCount < capacity )
	{
		r3Shape* shape = r3Array_Get( world->shapes, shapeId );
		r3ShapeId id = { shape->id + 1, bodyId.world0, shape->generation };
		shapeArray[shapeCount] = id;
		shapeCount += 1;

		shapeId = shape->nextShapeId;
	}

	return shapeCount;
}

int r3Body_GetJointCount( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	return body->jointCount;
}

int r3Body_GetJoints( r3BodyId bodyId, r3JointId* jointArray, int capacity )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	int jointKey = body->headJointKey;

	int jointCount = 0;
	while ( jointKey != R3_NULL_INDEX && jointCount < capacity )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );

		r3JointId id = { jointId + 1, bodyId.world0, joint->generation };
		jointArray[jointCount] = id;
		jointCount += 1;

		jointKey = joint->edges[edgeIndex].nextKey;
	}

	return jointCount;
}

bool r3BodyHasMechanicalJoint( const r3World* world, const r3Body* body )
{
	for ( int key = body->headJointKey; key != R3_NULL_INDEX; )
	{
		const r3Joint* joint = world->joints.data + ( key >> 1 );
		if ( joint->type != r3_filterJoint && joint->setIndex != r3_disabledSet )
		{
			return true;
		}
		key = joint->edges[key & 1].nextKey;
	}
	return false;
}

bool r3ShouldBodiesCollide( r3World* world, r3Body* bodyA, r3Body* bodyB )
{
	if ( bodyA->type != r3_dynamicBody && bodyB->type != r3_dynamicBody )
	{
		return false;
	}

	int jointKey;
	int otherBodyId;
	if ( bodyA->jointCount < bodyB->jointCount )
	{
		jointKey = bodyA->headJointKey;
		otherBodyId = bodyB->id;
	}
	else
	{
		jointKey = bodyB->headJointKey;
		otherBodyId = bodyA->id;
	}

	while ( jointKey != R3_NULL_INDEX )
	{
		int jointId = jointKey >> 1;
		int edgeIndex = jointKey & 1;
		int otherEdgeIndex = edgeIndex ^ 1;

		r3Joint* joint = r3Array_Get( world->joints, jointId );
		if ( joint->collideConnected == false && joint->edges[otherEdgeIndex].bodyId == otherBodyId )
		{
			return false;
		}

		jointKey = joint->edges[edgeIndex].nextKey;
	}

	return true;
}

float r3Body_GetMinExtent( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->minExtent;
}

r3Vec3 r3Body_GetMaxExtent( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return bodySim->maxExtent;
}

r3Vec3 r3Body_GetMaxExtentOrigin( r3BodyId bodyId )
{
	r3World* world = r3GetWorld( bodyId.world0 );
	r3Body* body = r3GetBodyFullId( world, bodyId );
	r3BodySim* bodySim = r3GetBodySim( world, body );
	return r3Add( bodySim->maxExtent, r3Abs( bodySim->localCenter ) );
}
