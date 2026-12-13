// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "joint.h"

#include "body.h"
#include "contact.h"
#include "core.h"
#include "island.h"
#include "physics_world.h"
#include "recording.h"
#include "relativistic_constraint.h"
#include "shape.h"
#include "solver.h"
#include "solver_set.h"

// needed for dll export
#include "rebox3d/rebox3d.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static r3JointDef r3DefaultJointDef( void )
{
	r3JointDef def = { 0 };
	def.localFrameA.q = r3Quat_identity;
	def.localFrameB.q = r3Quat_identity;
	def.forceThreshold = FLT_MAX;
	def.torqueThreshold = FLT_MAX;
	def.constraintHertz = 60.0f;
	def.constraintDampingRatio = 2.0f;
	def.drawScale = r3GetLengthUnitsPerMeter();
	def.internalValue = R3_SECRET_COOKIE;
	return def;
}

r3ParallelJointDef r3DefaultParallelJointDef( void )
{
	r3ParallelJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	def.hertz = 1.0f;
	def.dampingRatio = 1.0f;
	def.maxTorque = FLT_MAX;
	return def;
}

r3DistanceJointDef r3DefaultDistanceJointDef( void )
{
	r3DistanceJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	def.lowerSpringForce = -FLT_MAX;
	def.upperSpringForce = FLT_MAX;
	def.length = 1.0f;
	def.maxLength = R3_HUGE;
	return def;
}

r3MotorJointDef r3DefaultMotorJointDef( void )
{
	r3MotorJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3MoverJointDef r3DefaultMoverJointDef( void )
{
	r3MoverJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3PogoJointDef r3DefaultPogoJointDef( void )
{
	r3PogoJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	def.normal = r3Vec3_axisY;
	return def;
}

r3FilterJointDef r3DefaultFilterJointDef( void )
{
	r3FilterJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3PrismaticJointDef r3DefaultPrismaticJointDef( void )
{
	r3PrismaticJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3RevoluteJointDef r3DefaultRevoluteJointDef( void )
{
	r3RevoluteJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3SphericalJointDef r3DefaultSphericalJointDef( void )
{
	r3SphericalJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	def.targetRotation = r3Quat_identity;
	return def;
}

r3WeldJointDef r3DefaultWeldJointDef( void )
{
	r3WeldJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	return def;
}

r3WheelJointDef r3DefaultWheelJointDef( void )
{
	r3WheelJointDef def = { 0 };
	def.base = r3DefaultJointDef();
	def.enableSuspensionSpring = true;
	def.suspensionHertz = 1.0f;
	def.suspensionDampingRatio = 0.7f;
	def.steeringHertz = 1.0f;
	def.steeringDampingRatio = 0.7f;
	return def;
}

r3ExplosionDef r3DefaultExplosionDef( void )
{
	r3ExplosionDef def = { 0 };
	def.maskBits = R3_DEFAULT_MASK_BITS;
	return def;
}

r3Joint* r3GetJointFullId( r3World* world, r3JointId jointId )
{
	int id = jointId.index1 - 1;
	r3Joint* joint = r3Array_Get( world->joints, id );
	R3_ASSERT( joint->jointId == id && joint->generation == jointId.generation );
	return joint;
}

r3JointSim* r3GetJointSim( r3World* world, r3Joint* joint )
{
	if ( joint->setIndex == r3_awakeSet )
	{
		R3_ASSERT( 0 <= joint->colorIndex && joint->colorIndex < R3_GRAPH_COLOR_COUNT );
		r3GraphColor* color = world->constraintGraph.colors + joint->colorIndex;
		return r3Array_Get( color->jointSims, joint->localIndex );
	}

	r3SolverSet* set = r3Array_Get( world->solverSets, joint->setIndex );
	return r3Array_Get( set->jointSims, joint->localIndex );
}

r3JointSim* r3GetJointSimCheckType( r3JointId jointId, r3JointType type )
{
	R3_UNUSED( type );
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	R3_ASSERT( joint->type == type );
	r3JointSim* jointSim = r3GetJointSim( world, joint );
	R3_ASSERT( jointSim->type == type );
	return jointSim;
}

static void r3DestroyContactsBetweenBodies( r3World* world, r3Body* bodyA, r3Body* bodyB )
{
	int contactKey;
	int otherBodyId;

	// use the smaller of the two contact lists
	if ( bodyA->contactCount < bodyB->contactCount )
	{
		contactKey = bodyA->headContactKey;
		otherBodyId = bodyB->id;
	}
	else
	{
		contactKey = bodyB->headContactKey;
		otherBodyId = bodyA->id;
	}

	// no need to wake bodies when a joint removes collision between them
	bool wakeBodies = false;

	// destroy the contacts
	while ( contactKey != R3_NULL_INDEX )
	{
		int contactId = contactKey >> 1;
		int edgeIndex = contactKey & 1;

		r3Contact* contact = r3Array_Get( world->contacts, contactId );
		contactKey = contact->edges[edgeIndex].nextKey;

		int otherEdgeIndex = edgeIndex ^ 1;
		if ( contact->edges[otherEdgeIndex].bodyId == otherBodyId )
		{
			// Careful, this removes the contact from the current doubly linked list
			r3DestroyContact( world, contact, wakeBodies );
		}
	}

	r3ValidateSolverSets( world );
}

typedef struct r3JointPair
{
	r3Joint* joint;
	r3JointSim* jointSim;
} r3JointPair;

static r3JointPair r3CreateJoint( r3World* world, const r3JointDef* def, r3JointType type )
{
	R3_ASSERT( r3IsValidTransform( def->localFrameA ) );
	R3_ASSERT( r3IsValidTransform( def->localFrameB ) );
	R3_ASSERT( world->worldId == def->bodyIdA.world0 );
	R3_ASSERT( world->worldId == def->bodyIdB.world0 );
	R3_ASSERT( R3_ID_EQUALS( def->bodyIdA, def->bodyIdB ) == false );

	r3Body* bodyA = r3GetBodyFullId( world, def->bodyIdA );
	r3Body* bodyB = r3GetBodyFullId( world, def->bodyIdB );

	// If the joint prevents collisions, then destroy all contacts between attached bodies.
	// Do this first so world arrays are not disturbed in the following code.
	if ( def->collideConnected == false )
	{
		r3DestroyContactsBetweenBodies( world, bodyA, bodyB );
	}

	int bodyIdA = bodyA->id;
	int bodyIdB = bodyB->id;
	int maxSetIndex = r3MaxInt( bodyA->setIndex, bodyB->setIndex );

	// Create joint id and joint
	int jointId = r3AllocId( &world->jointIdPool );
	if ( jointId == world->joints.count )
	{
		r3Array_Push( world->joints, (r3Joint){ 0 } );
	}

	r3Joint* joint = r3Array_Get( world->joints, jointId );
	joint->jointId = jointId;
	joint->userData = def->userData;
	joint->generation += 1;
	joint->setIndex = R3_NULL_INDEX;
	joint->colorIndex = R3_NULL_INDEX;
	joint->localIndex = R3_NULL_INDEX;
	joint->islandId = R3_NULL_INDEX;
	joint->islandIndex = R3_NULL_INDEX;
	joint->drawScale = def->drawScale;
	joint->type = type;
	joint->collideConnected = def->collideConnected;

	// Doubly linked list on bodyA
	joint->edges[0].bodyId = bodyIdA;
	joint->edges[0].prevKey = R3_NULL_INDEX;
	joint->edges[0].nextKey = bodyA->headJointKey;

	int keyA = ( jointId << 1 ) | 0;
	if ( bodyA->headJointKey != R3_NULL_INDEX )
	{
		r3Joint* jointA = r3Array_Get( world->joints, bodyA->headJointKey >> 1 );
		r3JointEdge* edgeA = jointA->edges + ( bodyA->headJointKey & 1 );
		edgeA->prevKey = keyA;
	}
	bodyA->headJointKey = keyA;
	bodyA->jointCount += 1;

	// Doubly linked list on bodyB
	joint->edges[1].bodyId = bodyIdB;
	joint->edges[1].prevKey = R3_NULL_INDEX;
	joint->edges[1].nextKey = bodyB->headJointKey;

	int keyB = ( jointId << 1 ) | 1;
	if ( bodyB->headJointKey != R3_NULL_INDEX )
	{
		r3Joint* jointB = r3Array_Get( world->joints, bodyB->headJointKey >> 1 );
		r3JointEdge* edgeB = jointB->edges + ( bodyB->headJointKey & 1 );
		edgeB->prevKey = keyB;
	}
	bodyB->headJointKey = keyB;
	bodyB->jointCount += 1;

	r3JointSim* jointSim;

	if ( bodyA->setIndex == r3_disabledSet || bodyB->setIndex == r3_disabledSet )
	{
		// if either body is disabled, create in disabled set
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_disabledSet );
		joint->setIndex = r3_disabledSet;
		joint->localIndex = set->jointSims.count;

		jointSim = r3Array_Emplace( set->jointSims );
		memset( jointSim, 0, sizeof( r3JointSim ) );

		jointSim->jointId = jointId;
		jointSim->bodyIdA = bodyIdA;
		jointSim->bodyIdB = bodyIdB;
	}
	else if ( bodyA->type != r3_dynamicBody && bodyB->type != r3_dynamicBody )
	{
		// joint is not attached to a dynamic body
		r3SolverSet* set = r3Array_Get( world->solverSets, r3_staticSet );
		joint->setIndex = r3_staticSet;
		joint->localIndex = set->jointSims.count;

		jointSim = r3Array_Emplace( set->jointSims );
		memset( jointSim, 0, sizeof( r3JointSim ) );

		jointSim->jointId = jointId;
		jointSim->bodyIdA = bodyIdA;
		jointSim->bodyIdB = bodyIdB;
	}
	else if ( bodyA->setIndex == r3_awakeSet || bodyB->setIndex == r3_awakeSet )
	{
		// if either body is sleeping, wake it
		if ( maxSetIndex >= r3_firstSleepingSet )
		{
			r3WakeSolverSet( world, maxSetIndex );
		}

		joint->setIndex = r3_awakeSet;

		jointSim = r3CreateJointInGraph( world, joint );
		jointSim->jointId = jointId;
		jointSim->bodyIdA = bodyIdA;
		jointSim->bodyIdB = bodyIdB;
	}
	else
	{
		// joint connected between sleeping and/or static bodies
		R3_ASSERT( bodyA->setIndex >= r3_firstSleepingSet ||
				   bodyB->setIndex >= r3_firstSleepingSet );
		R3_ASSERT( bodyA->setIndex != r3_staticSet || bodyB->setIndex != r3_staticSet );

		// joint should go into the sleeping set (not static set)
		int setIndex = maxSetIndex;

		r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );
		joint->setIndex = setIndex;
		joint->localIndex = set->jointSims.count;

		jointSim = r3Array_Emplace( set->jointSims );
		memset( jointSim, 0, sizeof( r3JointSim ) );

		jointSim->jointId = jointId;
		jointSim->bodyIdA = bodyIdA;
		jointSim->bodyIdB = bodyIdB;

		if ( bodyA->setIndex != bodyB->setIndex && bodyA->setIndex >= r3_firstSleepingSet &&
			 bodyB->setIndex >= r3_firstSleepingSet )
		{
			// merge sleeping sets
			r3MergeSolverSets( world, bodyA->setIndex, bodyB->setIndex );
			R3_ASSERT( bodyA->setIndex == bodyB->setIndex );

			// fix potentially invalid set index
			setIndex = bodyA->setIndex;

			r3SolverSet* mergedSet = r3Array_Get( world->solverSets, setIndex );

			// Careful! The joint sim pointer was orphaned by the set merge.
			jointSim = r3Array_Get( mergedSet->jointSims, joint->localIndex );
		}

		R3_ASSERT( joint->setIndex == setIndex );
	}

	jointSim->localFrameA = def->localFrameA;
	jointSim->localFrameB = def->localFrameB;
	jointSim->type = type;
	jointSim->constraintHertz = def->constraintHertz;
	jointSim->constraintDampingRatio = def->constraintDampingRatio;
	jointSim->constraintSoftness = (r3Softness){
		.biasRate = 0.0f,
		.massScale = 1.0f,
		.impulseScale = 0.0f,
	};

	R3_ASSERT( r3IsValidFloat( def->forceThreshold ) && def->forceThreshold >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->torqueThreshold ) && def->torqueThreshold >= 0.0f );

	jointSim->forceThreshold = def->forceThreshold;
	jointSim->torqueThreshold = def->torqueThreshold;

	R3_ASSERT( jointSim->jointId == jointId );
	R3_ASSERT( jointSim->bodyIdA == bodyIdA );
	R3_ASSERT( jointSim->bodyIdB == bodyIdB );

	if ( joint->setIndex > r3_disabledSet )
	{
		// Add edge to island graph
		r3LinkJoint( world, joint );
	}

	r3ValidateSolverSets( world );

	return (r3JointPair){ joint, jointSim };
}

void r3Joint_SetConstraintTuning( r3JointId jointId, float hertz, float dampingRatio )
{
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz >= 0.0f );
	R3_ASSERT( r3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f );

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, JointSetConstraintTuning, jointId, hertz, dampingRatio );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	base->constraintHertz = hertz;
	base->constraintDampingRatio = dampingRatio;
}

void r3Joint_GetConstraintTuning( r3JointId jointId, float* hertz, float* dampingRatio )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	*hertz = base->constraintHertz;
	*dampingRatio = base->constraintDampingRatio;
}

void r3Joint_SetForceThreshold( r3JointId jointId, float threshold )
{
	R3_ASSERT( r3IsValidFloat( threshold ) && threshold >= 0.0f );

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, JointSetForceThreshold, jointId, threshold );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	base->forceThreshold = threshold;
}

float r3Joint_GetForceThreshold( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	return base->forceThreshold;
}

void r3Joint_SetTorqueThreshold( r3JointId jointId, float threshold )
{
	R3_ASSERT( r3IsValidFloat( threshold ) && threshold >= 0.0f );

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, JointSetTorqueThreshold, jointId, threshold );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	base->torqueThreshold = threshold;
}

float r3Joint_GetTorqueThreshold( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );
	return base->torqueThreshold;
}

r3JointId r3CreateDistanceJoint( r3WorldId worldId, const r3DistanceJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	R3_ASSERT( r3IsValidFloat( def->length ) && def->length > 0.0f );
	R3_ASSERT( def->lowerSpringForce <= def->upperSpringForce );

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_distanceJoint );

	r3JointSim* joint = pair.jointSim;

	joint->distanceJoint = (r3DistanceJoint){ 0 };
	joint->distanceJoint.length = r3MaxFloat( def->length, R3_LINEAR_SLOP );
	joint->distanceJoint.hertz = def->hertz;
	joint->distanceJoint.dampingRatio = def->dampingRatio;
	joint->distanceJoint.lowerSpringForce = def->lowerSpringForce;
	joint->distanceJoint.upperSpringForce = def->upperSpringForce;
	joint->distanceJoint.minLength = r3MaxFloat( def->minLength, R3_LINEAR_SLOP );
	joint->distanceJoint.maxLength = r3MaxFloat( def->minLength, def->maxLength );
	joint->distanceJoint.maxMotorForce = def->maxMotorForce;
	joint->distanceJoint.motorSpeed = def->motorSpeed;
	joint->distanceJoint.enableSpring = def->enableSpring;
	joint->distanceJoint.enableLimit = def->enableLimit;
	joint->distanceJoint.enableMotor = def->enableMotor;
	joint->distanceJoint.impulse = 0.0f;
	joint->distanceJoint.lowerImpulse = 0.0f;
	joint->distanceJoint.upperImpulse = 0.0f;
	joint->distanceJoint.motorImpulse = 0.0f;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateDistanceJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateMotorJoint( r3WorldId worldId, const r3MotorJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_motorJoint );
	r3JointSim* joint = pair.jointSim;

	joint->motorJoint = (r3MotorJoint){ 0 };
	joint->motorJoint.linearVelocity = def->linearVelocity;
	joint->motorJoint.maxVelocityForce = def->maxVelocityForce;
	joint->motorJoint.angularVelocity = def->angularVelocity;
	joint->motorJoint.maxVelocityTorque = def->maxVelocityTorque;
	joint->motorJoint.linearHertz = def->linearHertz;
	joint->motorJoint.linearDampingRatio = def->linearDampingRatio;
	joint->motorJoint.maxSpringForce = def->maxSpringForce;
	joint->motorJoint.angularHertz = def->angularHertz;
	joint->motorJoint.angularDampingRatio = def->angularDampingRatio;
	joint->motorJoint.maxSpringTorque = def->maxSpringTorque;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateMotorJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateMoverJoint( r3WorldId worldId, const r3MoverJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( r3IsValidVec3( def->linearVelocity ) );
	R3_ASSERT( r3IsValidFloat( def->maxForce ) && def->maxForce >= 0.0f );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_moverJoint );
	r3JointSim* joint = pair.jointSim;

	joint->moverJoint = (r3MoverJoint){ 0 };
	joint->moverJoint.linearVelocity = def->linearVelocity;
	joint->moverJoint.maxForce = def->maxForce;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateMoverJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreatePogoJoint( r3WorldId worldId, const r3PogoJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( r3IsValidVec3( def->normal ) && r3IsNormalized( def->normal ) );
	R3_ASSERT( r3IsValidFloat( def->restLength ) && def->restLength >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->hertz ) && def->hertz >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->dampingRatio ) && def->dampingRatio >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->maxTensionForce ) && def->maxTensionForce >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->maxCompressionForce ) && def->maxCompressionForce >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->impulse ) );
	R3_ASSERT( r3IsValidFloat( def->velocity ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_pogoJoint );
	r3JointSim* joint = pair.jointSim;

	joint->pogoJoint = (r3PogoJoint){ 0 };
	joint->pogoJoint.normal = def->normal;
	joint->pogoJoint.restLength = def->restLength;
	joint->pogoJoint.hertz = def->hertz;
	joint->pogoJoint.dampingRatio = def->dampingRatio;
	joint->pogoJoint.maxTensionForce = def->maxTensionForce;
	joint->pogoJoint.maxCompressionForce = def->maxCompressionForce;
	joint->pogoJoint.impulse = def->impulse;
	joint->pogoJoint.velocity = def->velocity;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreatePogoJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateFilterJoint( r3WorldId worldId, const r3FilterJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_filterJoint );

	r3JointSim* joint = pair.jointSim;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateFilterJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateParallelJoint( r3WorldId worldId, const r3ParallelJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	R3_ASSERT( r3IsValidFloat( def->hertz ) && def->hertz >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->dampingRatio ) && def->dampingRatio >= 0.0f );
	R3_ASSERT( r3IsValidFloat( def->maxTorque ) && def->maxTorque >= 0.0f );

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_parallelJoint );

	r3JointSim* joint = pair.jointSim;

	joint->parallelJoint = (r3ParallelJoint){ 0 };
	joint->parallelJoint.hertz = def->hertz;
	joint->parallelJoint.dampingRatio = def->dampingRatio;
	joint->parallelJoint.maxTorque = def->maxTorque;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateParallelJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreatePrismaticJoint( r3WorldId worldId, const r3PrismaticJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( def->lowerTranslation <= def->upperTranslation );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_prismaticJoint );

	r3JointSim* joint = pair.jointSim;

	joint->prismaticJoint = (r3PrismaticJoint){ 0 };
	joint->prismaticJoint.hertz = def->hertz;
	joint->prismaticJoint.dampingRatio = def->dampingRatio;
	joint->prismaticJoint.targetTranslation = def->targetTranslation;
	joint->prismaticJoint.lowerTranslation = def->lowerTranslation;
	joint->prismaticJoint.upperTranslation = def->upperTranslation;
	joint->prismaticJoint.maxMotorForce = def->maxMotorForce;
	joint->prismaticJoint.motorSpeed = def->motorSpeed;
	joint->prismaticJoint.enableSpring = def->enableSpring;
	joint->prismaticJoint.enableLimit = def->enableLimit;
	joint->prismaticJoint.enableMotor = def->enableMotor;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreatePrismaticJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateRevoluteJoint( r3WorldId worldId, const r3RevoluteJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_revoluteJoint );

	r3JointSim* joint = pair.jointSim;

	joint->revoluteJoint = (r3RevoluteJoint){ 0 };
	joint->revoluteJoint.hertz = def->hertz;
	joint->revoluteJoint.dampingRatio = def->dampingRatio;
	joint->revoluteJoint.targetAngle = r3ClampFloat( def->targetAngle, -R3_PI, R3_PI );

	float lowerAngle = r3MinFloat( def->lowerAngle, def->upperAngle );
	float upperAngle = r3MaxFloat( def->lowerAngle, def->upperAngle );
	joint->revoluteJoint.lowerAngle = r3ClampFloat( lowerAngle, -0.99f * R3_PI, 0.99f * R3_PI );
	joint->revoluteJoint.upperAngle = r3ClampFloat( upperAngle, -0.99f * R3_PI, 0.99f * R3_PI );

	joint->revoluteJoint.maxMotorTorque = def->maxMotorTorque;
	joint->revoluteJoint.motorSpeed = def->motorSpeed;
	joint->revoluteJoint.enableSpring = def->enableSpring;
	joint->revoluteJoint.enableLimit = def->enableLimit;
	joint->revoluteJoint.enableMotor = def->enableMotor;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateRevoluteJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateSphericalJoint( r3WorldId worldId, const r3SphericalJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( 0.0f <= def->coneAngle && def->coneAngle <= 0.99f * R3_PI );
	R3_ASSERT( r3IsValidQuat( def->targetRotation ) );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_sphericalJoint );

	r3JointSim* joint = pair.jointSim;

	joint->sphericalJoint = (r3SphericalJoint){ 0 };
	joint->sphericalJoint.hertz = def->hertz;
	joint->sphericalJoint.dampingRatio = def->dampingRatio;
	joint->sphericalJoint.targetRotation = def->targetRotation;
	joint->sphericalJoint.coneAngle = r3ClampFloat( def->coneAngle, 0.0f, 0.5f * R3_PI );

	float lowerAngle = r3MinFloat( def->lowerTwistAngle, def->upperTwistAngle );
	float upperAngle = r3MaxFloat( def->lowerTwistAngle, def->upperTwistAngle );
	joint->sphericalJoint.lowerTwistAngle =
		r3ClampFloat( lowerAngle, -0.99f * R3_PI, 0.99f * R3_PI );
	joint->sphericalJoint.upperTwistAngle =
		r3ClampFloat( upperAngle, -0.99f * R3_PI, 0.99f * R3_PI );

	joint->sphericalJoint.maxMotorTorque = def->maxMotorTorque;
	joint->sphericalJoint.motorVelocity = def->motorVelocity;
	joint->sphericalJoint.enableSpring = def->enableSpring;
	joint->sphericalJoint.enableConeLimit = def->enableConeLimit;
	joint->sphericalJoint.enableTwistLimit = def->enableTwistLimit;
	joint->sphericalJoint.enableMotor = def->enableMotor;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateSphericalJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateWeldJoint( r3WorldId worldId, const r3WeldJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( 0.0f <= def->angularHertz );
	R3_ASSERT( 0.0f <= def->angularDampingRatio );
	R3_ASSERT( 0.0f <= def->linearHertz );
	R3_ASSERT( 0.0f <= def->linearDampingRatio );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_weldJoint );

	r3JointSim* joint = pair.jointSim;

	joint->weldJoint = (r3WeldJoint){ 0 };
	joint->weldJoint.linearHertz = def->linearHertz;
	joint->weldJoint.linearDampingRatio = def->linearDampingRatio;
	joint->weldJoint.angularHertz = def->angularHertz;
	joint->weldJoint.angularDampingRatio = def->angularDampingRatio;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateWeldJoint, jointId, worldId, *def );
	return jointId;
}

r3JointId r3CreateWheelJoint( r3WorldId worldId, const r3WheelJointDef* def )
{
	R3_CHECK_JOINT_DEF( def );
	R3_ASSERT( def->lowerSuspensionLimit <= def->upperSuspensionLimit );

	r3World* world = r3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return (r3JointId){ 0 };
	}

	r3JointPair pair = r3CreateJoint( world, &def->base, r3_wheelJoint );

	r3JointSim* joint = pair.jointSim;

	joint->wheelJoint = (r3WheelJoint){ 0 };
	joint->wheelJoint.enableSuspensionSpring = def->enableSuspensionSpring;
	joint->wheelJoint.suspensionHertz = def->suspensionHertz;
	joint->wheelJoint.suspensionDampingRatio = def->suspensionDampingRatio;
	joint->wheelJoint.enableSuspensionLimit = def->enableSuspensionLimit;
	joint->wheelJoint.lowerSuspensionLimit = def->lowerSuspensionLimit;
	joint->wheelJoint.upperSuspensionLimit = def->upperSuspensionLimit;
	joint->wheelJoint.enableSpinMotor = def->enableSpinMotor;
	joint->wheelJoint.maxSpinTorque = def->maxSpinTorque;
	joint->wheelJoint.spinSpeed = def->spinSpeed;

	joint->wheelJoint.enableSteering = def->enableSteering;
	joint->wheelJoint.steeringHertz = def->steeringHertz;
	joint->wheelJoint.steeringDampingRatio = def->steeringDampingRatio;
	joint->wheelJoint.targetSteeringAngle = def->targetSteeringAngle;
	joint->wheelJoint.maxSteeringTorque = def->maxSteeringTorque;
	joint->wheelJoint.enableSteeringLimit = def->enableSteeringLimit;
	joint->wheelJoint.lowerSteeringLimit = def->lowerSteeringLimit;
	joint->wheelJoint.upperSteeringLimit = def->upperSteeringLimit;

	r3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
	R3_REC_CREATE( world, CreateWheelJoint, jointId, worldId, *def );
	return jointId;
}

void r3DestroyJointInternal( r3World* world, r3Joint* joint, bool wakeBodies )
{
	int jointId = joint->jointId;

	r3JointEdge* edgeA = joint->edges + 0;
	r3JointEdge* edgeB = joint->edges + 1;

	int idA = edgeA->bodyId;
	int idB = edgeB->bodyId;
	r3Body* bodyA = r3Array_Get( world->bodies, idA );
	r3Body* bodyB = r3Array_Get( world->bodies, idB );

	// Remove from body A
	if ( edgeA->prevKey != R3_NULL_INDEX )
	{
		r3Joint* prevJoint = r3Array_Get( world->joints, edgeA->prevKey >> 1 );
		r3JointEdge* prevEdge = prevJoint->edges + ( edgeA->prevKey & 1 );
		prevEdge->nextKey = edgeA->nextKey;
	}

	if ( edgeA->nextKey != R3_NULL_INDEX )
	{
		r3Joint* nextJoint = r3Array_Get( world->joints, edgeA->nextKey >> 1 );
		r3JointEdge* nextEdge = nextJoint->edges + ( edgeA->nextKey & 1 );
		nextEdge->prevKey = edgeA->prevKey;
	}

	int edgeKeyA = ( jointId << 1 ) | 0;
	if ( bodyA->headJointKey == edgeKeyA )
	{
		bodyA->headJointKey = edgeA->nextKey;
	}

	bodyA->jointCount -= 1;

	// Remove from body B
	if ( edgeB->prevKey != R3_NULL_INDEX )
	{
		r3Joint* prevJoint = r3Array_Get( world->joints, edgeB->prevKey >> 1 );
		r3JointEdge* prevEdge = prevJoint->edges + ( edgeB->prevKey & 1 );
		prevEdge->nextKey = edgeB->nextKey;
	}

	if ( edgeB->nextKey != R3_NULL_INDEX )
	{
		r3Joint* nextJoint = r3Array_Get( world->joints, edgeB->nextKey >> 1 );
		r3JointEdge* nextEdge = nextJoint->edges + ( edgeB->nextKey & 1 );
		nextEdge->prevKey = edgeB->prevKey;
	}

	int edgeKeyB = ( jointId << 1 ) | 1;
	if ( bodyB->headJointKey == edgeKeyB )
	{
		bodyB->headJointKey = edgeB->nextKey;
	}

	bodyB->jointCount -= 1;

	if ( joint->islandId != R3_NULL_INDEX )
	{
		R3_ASSERT( joint->setIndex > r3_disabledSet );
		r3UnlinkJoint( world, joint );
	}
	else
	{
		R3_ASSERT( joint->setIndex <= r3_disabledSet );
	}

	// Remove joint from solver set that owns it
	int setIndex = joint->setIndex;
	int localIndex = joint->localIndex;

	if ( setIndex == r3_awakeSet )
	{
		r3RemoveJointFromGraph( world, joint->edges[0].bodyId, joint->edges[1].bodyId,
								joint->colorIndex, localIndex );
	}
	else
	{
		r3SolverSet* set = r3Array_Get( world->solverSets, setIndex );
		int movedIndex = r3Array_RemoveSwap( set->jointSims, localIndex );
		if ( movedIndex != R3_NULL_INDEX )
		{
			// Fix moved joint
			r3JointSim* movedJointSim = set->jointSims.data + localIndex;
			int movedId = movedJointSim->jointId;
			r3Joint* movedJoint = r3Array_Get( world->joints, movedId );
			R3_ASSERT( movedJoint->localIndex == movedIndex );
			movedJoint->localIndex = localIndex;
		}
	}

	// Free joint and id (preserve joint revision)
	joint->setIndex = R3_NULL_INDEX;
	joint->localIndex = R3_NULL_INDEX;
	joint->colorIndex = R3_NULL_INDEX;
	joint->jointId = R3_NULL_INDEX;
	r3FreeId( &world->jointIdPool, jointId );

	if ( wakeBodies )
	{
		r3WakeBody( world, bodyA );
		r3WakeBody( world, bodyB );
	}

	r3ValidateSolverSets( world );
}

void r3DestroyJoint( r3JointId jointId, bool wakeAttached )
{
	r3World* world = r3GetWorld( jointId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, DestroyJoint, jointId, wakeAttached );

	r3Joint* joint = r3GetJointFullId( world, jointId );

	r3DestroyJointInternal( world, joint, wakeAttached );
}

r3JointType r3Joint_GetType( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return joint->type;
}

r3BodyId r3Joint_GetBodyA( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return r3MakeBodyId( world, joint->edges[0].bodyId );
}

r3BodyId r3Joint_GetBodyB( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return r3MakeBodyId( world, joint->edges[1].bodyId );
}

r3WorldId r3Joint_GetWorld( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	return (r3WorldId){ (uint16_t)( jointId.world0 + 1 ), world->generation };
}

void r3Joint_SetLocalFrameA( r3JointId jointId, r3Transform localFrame )
{
	R3_ASSERT( r3IsValidTransform( localFrame ) );

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, JointSetLocalFrameA, jointId, localFrame );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* jointSim = r3GetJointSim( world, joint );
	jointSim->localFrameA = localFrame;
}

r3Transform r3Joint_GetLocalFrameA( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* jointSim = r3GetJointSim( world, joint );
	return jointSim->localFrameA;
}

void r3Joint_SetLocalFrameB( r3JointId jointId, r3Transform localFrame )
{
	R3_ASSERT( r3IsValidTransform( localFrame ) );

	r3World* world = r3GetWorld( jointId.world0 );
	R3_REC( world, JointSetLocalFrameB, jointId, localFrame );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* jointSim = r3GetJointSim( world, joint );
	jointSim->localFrameB = localFrame;
}

r3Transform r3Joint_GetLocalFrameB( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* jointSim = r3GetJointSim( world, joint );
	return jointSim->localFrameB;
}

void r3Joint_SetCollideConnected( r3JointId jointId, bool shouldCollide )
{
	r3World* world = r3GetUnlockedWorld( jointId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, JointSetCollideConnected, jointId, shouldCollide );

	r3Joint* joint = r3GetJointFullId( world, jointId );
	if ( joint->collideConnected == shouldCollide )
	{
		return;
	}

	joint->collideConnected = shouldCollide;

	r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
	r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );

	if ( shouldCollide )
	{
		// need to tell the broad-phase to look for new pairs for one of the
		// two bodies. Pick the one with the fewest shapes.
		int shapeCountA = bodyA->shapeCount;
		int shapeCountB = bodyB->shapeCount;

		int shapeId = shapeCountA < shapeCountB ? bodyA->headShapeId : bodyB->headShapeId;
		while ( shapeId != R3_NULL_INDEX )
		{
			r3Shape* shape = r3Array_Get( world->shapes, shapeId );

			if ( shape->proxyKey != R3_NULL_INDEX )
			{
				r3BroadPhase_MarkProxyMovedSerial( &world->broadPhase, shape->proxyKey );
			}

			shapeId = shape->nextShapeId;
		}
	}
	else
	{
		r3DestroyContactsBetweenBodies( world, bodyA, bodyB );
	}
}

bool r3Joint_GetCollideConnected( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return joint->collideConnected;
}

void r3Joint_SetUserData( r3JointId jointId, void* userData )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	joint->userData = userData;
}

void* r3Joint_GetUserData( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return joint->userData;
}

void r3Joint_WakeBodies( r3JointId jointId )
{
	r3World* world = r3GetUnlockedWorld( jointId.world0 );
	if ( world == NULL )
	{
		return;
	}

	R3_REC( world, JointWakeBodies, jointId );

	world->locked = true;

	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
	r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );

	r3WakeBody( world, bodyA );
	r3WakeBody( world, bodyB );

	world->locked = false;
}

bool r3Joint_IsAwake( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );

	// Cheaper than checking if the bodies are awake.
	return joint->setIndex == r3_awakeSet;
}

void r3GetJointReaction( r3World* world, r3JointSim* sim, float invTimeStep, float* force,
						 float* torque )
{
	if ( !r3JointSolverAuthorized( sim, world->relativityMode ) )
	{
		*force = 0.0f;
		*torque = 0.0f;
		return;
	}

	float linearImpulse = 0.0f;
	float angularImpulse = 0.0f;

	switch ( sim->type )
	{
		case r3_parallelJoint:
		{
			r3ParallelJoint* joint = &sim->parallelJoint;
			r3Vec3 impulse = {
				.x = joint->perpImpulse.x,
				.y = joint->perpImpulse.y,
				.z = 0.0f,
			};
			angularImpulse = r3Length( impulse );
		}
		break;

		case r3_distanceJoint:
		{
			r3DistanceJoint* joint = &sim->distanceJoint;
			linearImpulse = r3AbsFloat( joint->impulse + joint->lowerImpulse - joint->upperImpulse +
										joint->motorImpulse );
		}
		break;

		case r3_motorJoint:
		{
			r3MotorJoint* joint = &sim->motorJoint;
			linearImpulse =
				r3Length( r3Add( joint->linearVelocityImpulse, joint->linearSpringImpulse ) );
			angularImpulse =
				r3Length( r3Add( joint->angularVelocityImpulse, joint->angularSpringImpulse ) );
		}
		break;

		case r3_prismaticJoint:
		{
			r3PrismaticJoint* joint = &sim->prismaticJoint;
			r3Vec3 impulse = {
				.x = joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse,
				.y = joint->perpImpulse.x,
				.z = joint->perpImpulse.y,
			};
			linearImpulse = r3Length( impulse );
			angularImpulse = r3Length( joint->angularImpulse );
		}
		break;

		case r3_revoluteJoint:
		{
			r3RevoluteJoint* joint = &sim->revoluteJoint;
			linearImpulse = r3Length( joint->linearImpulse );
			r3Vec3 impulse = {
				.x = joint->perpImpulse.x,
				.y = joint->perpImpulse.y,
				.z = joint->motorImpulse + joint->lowerImpulse - joint->upperImpulse,
			};
			angularImpulse = r3Length( impulse );
		}
		break;

		case r3_sphericalJoint:
		{
			// todo improve performance
			r3SphericalJoint* joint = &sim->sphericalJoint;
			linearImpulse = r3Length( joint->linearImpulse );

			r3WorldTransform xfA = r3GetBodyTransform( world, sim->bodyIdA );
			r3WorldTransform xfB = r3GetBodyTransform( world, sim->bodyIdB );
			r3Quat qA = r3MulQuat( xfA.q, sim->localFrameA.q );
			r3Quat qB = r3MulQuat( xfB.q, sim->localFrameB.q );

			// Cone axis is the z-axis of body A.
			r3Vec3 coneAxis = r3RotateVector( qA, r3Vec3_axisZ );
			r3Vec3 twistAxis = r3RotateVector( qB, r3Vec3_axisZ );
			r3Vec3 swingAxis = r3Normalize( r3Cross( coneAxis, twistAxis ) );

			r3Vec3 impulse = r3Add( joint->springImpulse, joint->motorImpulse );
			impulse =
				r3MulAdd( impulse, joint->lowerTwistImpulse - joint->upperTwistImpulse, twistAxis );
			impulse = r3MulAdd( impulse, joint->swingImpulse, swingAxis );

			angularImpulse = r3Length( impulse );
		}
		break;

		case r3_weldJoint:
		{
			r3WeldJoint* joint = &sim->weldJoint;
			linearImpulse = r3Length( joint->linearImpulse );
			angularImpulse = r3Length( joint->angularImpulse );
		}
		break;

		case r3_wheelJoint:
		{
			// todo probably wrong
			r3WheelJoint* joint = &sim->wheelJoint;
			r3Vec2 perpImpulse = joint->linearImpulse;
			float axialImpulse = joint->suspensionSpringImpulse + joint->lowerSuspensionImpulse -
								 joint->upperSuspensionImpulse;
			linearImpulse = sqrtf( perpImpulse.x * perpImpulse.x + perpImpulse.y * perpImpulse.y +
								   axialImpulse * axialImpulse );
			angularImpulse = r3AbsFloat( joint->spinImpulse );
		}
		break;

		case r3_moverJoint:
		{
			r3MoverJoint* joint = &sim->moverJoint;
			linearImpulse = r3Length2( joint->impulse );
		}
		break;

		case r3_pogoJoint:
		{
			r3PogoJoint* joint = &sim->pogoJoint;
			linearImpulse = r3AbsFloat( joint->impulse );
		}
		break;

		default:
			break;
	}

	*force = linearImpulse * invTimeStep;
	*torque = angularImpulse * invTimeStep;
}

static r3Vec3 r3GetJointConstraintForce( r3World* world, r3Joint* joint )
{
	r3JointSim* base = r3GetJointSim( world, joint );

	if ( world->relativityMode == r3_relativitySpecial &&
		 world->relativityFallbackPolicy == r3_relativityFallbackStrict &&
		 !r3UsesMomentumJoint( world, base ) )
	{
		return r3Vec3_zero;
	}

	switch ( joint->type )
	{
		case r3_parallelJoint:
			return r3Vec3_zero;

		case r3_distanceJoint:
			return r3GetDistanceJointForce( world, base );

		case r3_filterJoint:
			return r3Vec3_zero;

		case r3_motorJoint:
			return r3GetMotorJointForce( world, base );

		case r3_prismaticJoint:
			return r3GetPrismaticJointForce( world, base );

		case r3_revoluteJoint:
			return r3GetRevoluteJointForce( world, base );

		case r3_sphericalJoint:
			return r3GetSphericalJointForce( world, base );

		case r3_weldJoint:
			return r3GetWeldJointForce( world, base );

		case r3_wheelJoint:
			return r3GetWheelJointForce( world, base );

		case r3_moverJoint:
			return r3GetMoverJointForce( world, base );

		case r3_pogoJoint:
			return r3GetPogoJointForce( world, base );

		default:
			R3_ASSERT( false );
			return r3Vec3_zero;
	}
}

static r3Vec3 r3GetJointConstraintTorque( r3World* world, r3Joint* joint )
{
	r3JointSim* base = r3GetJointSim( world, joint );

	if ( world->relativityMode == r3_relativitySpecial &&
		 world->relativityFallbackPolicy == r3_relativityFallbackStrict &&
		 !r3UsesMomentumJoint( world, base ) )
	{
		return r3Vec3_zero;
	}

	switch ( joint->type )
	{
		case r3_parallelJoint:
			return r3GetParallelJointTorque( world, base );

		case r3_distanceJoint:
			return r3Vec3_zero;

		case r3_filterJoint:
			return r3Vec3_zero;

		case r3_motorJoint:
			return r3GetMotorJointTorque( world, base );

		case r3_prismaticJoint:
			return r3GetPrismaticJointTorque( world, base );

		case r3_revoluteJoint:
			return r3GetRevoluteJointTorque( world, base );

		case r3_sphericalJoint:
			return r3GetSphericalJointTorque( world, base );

		case r3_weldJoint:
			return r3GetWeldJointTorque( world, base );

		case r3_wheelJoint:
			return r3GetWheelJointTorque( world, base );

		case r3_moverJoint:
		case r3_pogoJoint:
			return r3Vec3_zero;

		default:
			R3_ASSERT( false );
			return r3Vec3_zero;
	}
}

r3Vec3 r3Joint_GetConstraintForce( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return r3GetJointConstraintForce( world, joint );
}

r3Vec3 r3Joint_GetConstraintTorque( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	return r3GetJointConstraintTorque( world, joint );
}

float r3Joint_GetLinearSeparation( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );

	r3WorldTransform xfA = r3GetBodyTransform( world, joint->edges[0].bodyId );
	r3WorldTransform xfB = r3GetBodyTransform( world, joint->edges[1].bodyId );

	r3Pos pA = r3TransformWorldPoint( xfA, base->localFrameA.p );
	r3Pos pB = r3TransformWorldPoint( xfB, base->localFrameB.p );
	r3Vec3 dp = r3SubPos( pB, pA );

	switch ( joint->type )
	{
		case r3_parallelJoint:
			return 0.0f;

		case r3_distanceJoint:
		{
			r3DistanceJoint* distanceJoint = &base->distanceJoint;
			float length = r3Length( dp );
			if ( distanceJoint->enableSpring )
			{
				if ( distanceJoint->enableLimit )
				{
					if ( length < distanceJoint->minLength )
					{
						return distanceJoint->minLength - length;
					}

					if ( length > distanceJoint->maxLength )
					{
						return length - distanceJoint->maxLength;
					}

					return 0.0f;
				}

				return 0.0f;
			}

			return r3AbsFloat( length - distanceJoint->length );
		}

		case r3_motorJoint:
			return 0.0f;

		case r3_moverJoint:
			return 0.0f;

		case r3_pogoJoint:
			return 0.0f;

		case r3_filterJoint:
			return 0.0f;

		case r3_prismaticJoint:
		{
			r3PrismaticJoint* prismaticJoint = &base->prismaticJoint;
			r3Vec3 axisA = r3RotateVector( xfA.q, r3Vec3_axisX );
			r3Vec3 perpA = r3Perp( axisA );
			float perpendicularSeparation = r3AbsFloat( r3Dot( perpA, dp ) );
			float limitSeparation = 0.0f;

			if ( prismaticJoint->enableLimit )
			{
				float translation = r3Dot( axisA, dp );
				if ( translation < prismaticJoint->lowerTranslation )
				{
					limitSeparation = prismaticJoint->lowerTranslation - translation;
				}

				if ( prismaticJoint->upperTranslation < translation )
				{
					limitSeparation = translation - prismaticJoint->upperTranslation;
				}
			}

			return sqrtf( perpendicularSeparation * perpendicularSeparation +
						  limitSeparation * limitSeparation );
		}

		case r3_revoluteJoint:
			return r3Length( dp );

		case r3_sphericalJoint:
			return r3Length( dp );

		case r3_weldJoint:
		{
			r3WeldJoint* weldJoint = &base->weldJoint;
			if ( weldJoint->linearHertz == 0.0f )
			{
				return r3Length( dp );
			}

			return 0.0f;
		}

		case r3_wheelJoint:
		{
			r3WheelJoint* wheelJoint = &base->wheelJoint;
			r3Vec3 axisA = r3RotateVector( xfA.q, r3Vec3_axisX );
			r3Vec3 perpA = r3Perp( axisA );
			float perpendicularSeparation = r3AbsFloat( r3Dot( perpA, dp ) );
			float limitSeparation = 0.0f;

			if ( wheelJoint->enableSuspensionLimit )
			{
				float translation = r3Dot( axisA, dp );
				if ( translation < wheelJoint->lowerSuspensionLimit )
				{
					limitSeparation = wheelJoint->lowerSuspensionLimit - translation;
				}

				if ( wheelJoint->upperSuspensionLimit < translation )
				{
					limitSeparation = translation - wheelJoint->upperSuspensionLimit;
				}
			}

			return sqrtf( perpendicularSeparation * perpendicularSeparation +
						  limitSeparation * limitSeparation );
		}

		default:
			R3_ASSERT( false );
			return 0.0f;
	}
}

float r3Joint_GetAngularSeparation( r3JointId jointId )
{
	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );

	r3WorldTransform xfA = r3GetBodyTransform( world, joint->edges[0].bodyId );
	r3WorldTransform xfB = r3GetBodyTransform( world, joint->edges[1].bodyId );

	r3Quat relQ = r3InvMulQuat( xfA.q, xfB.q );

	switch ( joint->type )
	{
		case r3_parallelJoint:
		{
			// Remove hinge angle
			relQ.v.z = 0.0f;
			return r3GetQuatAngle( relQ );
		}

		case r3_distanceJoint:
			return 0.0f;

		case r3_motorJoint:
			return 0.0f;

		case r3_moverJoint:
			return 0.0f;

		case r3_pogoJoint:
			return 0.0f;

		case r3_filterJoint:
			return 0.0f;

		case r3_prismaticJoint:
			return r3GetQuatAngle( relQ );

		case r3_revoluteJoint:
		{
			r3RevoluteJoint* revoluteJoint = &base->revoluteJoint;
			if ( revoluteJoint->enableLimit )
			{
				float angle = r3GetTwistAngle( relQ );
				if ( angle < revoluteJoint->lowerAngle )
				{
					return r3GetQuatAngle( relQ );
				}

				if ( revoluteJoint->upperAngle < angle )
				{
					return r3GetQuatAngle( relQ );
				}
			}

			// Remove hinge angle
			relQ.v.z = 0.0f;
			return r3GetQuatAngle( relQ );
		}

		case r3_sphericalJoint:
		{
			r3SphericalJoint* sphericalJoint = &base->sphericalJoint;
			float sum = 0.0f;
			if ( sphericalJoint->enableConeLimit )
			{
				float swingAngle = r3GetSwingAngle( relQ );
				sum += r3MaxFloat( 0.0f, swingAngle - sphericalJoint->coneAngle );
			}

			if ( sphericalJoint->enableTwistLimit )
			{
				float twistAngle = r3GetTwistAngle( relQ );
				sum += r3MaxFloat( 0.0f, sphericalJoint->lowerTwistAngle - twistAngle );
				sum += r3MaxFloat( 0.0f, twistAngle - sphericalJoint->upperTwistAngle );
			}

			return sum;
		}

		case r3_weldJoint:
		{
			r3WeldJoint* weldJoint = &base->weldJoint;
			if ( weldJoint->angularHertz == 0.0f )
			{
				return r3GetQuatAngle( relQ );
			}

			return 0.0f;
		}

		case r3_wheelJoint:
			// todo
			R3_ASSERT( false );
			return 0.0f;

		default:
			R3_ASSERT( false );
			return 0.0f;
	}
}

#if 0
void r3Joint_SetSpringRotationTarget( r3JointId jointId, r3Quat relativeBodyRotation, float hertz )
{
	R3_ASSERT( r3IsValidQuat( relativeBodyRotation ) );
	R3_ASSERT( r3IsValidFloat( hertz ) && hertz > 0.0f );

	r3World* world = r3GetWorld( jointId.world0 );
	r3Joint* joint = r3GetJointFullId( world, jointId );
	r3JointSim* base = r3GetJointSim( world, joint );

	r3Quat qA = base->localFrameA.q;
	r3Quat qB = r3MulQuat( relativeBodyRotation, base->localFrameB.q );

	// This keeps the twist angle in the range [-pi, pi]
	if ( r3DotQuat( qA, qB ) < 0.0f )
	{
		qA = -qA;
	}

	r3Quat relQ = r3InvMulQuat( qA, qB );

	switch ( joint->type )
	{
		case r3_revoluteJoint:
			base->revoluteJoint.targetAngle = r3GetTwistAngle( relQ );
			base->revoluteJoint.hertz = hertz;
			break;

		case r3_sphericalJoint:
			base->sphericalJoint.targetRotation = relQ;
			base->sphericalJoint.hertz = hertz;
			break;

		default:
			break;
	}
}
#endif

void r3PrepareJoint( r3JointSim* joint, r3StepContext* context )
{
	if ( !r3JointSolverAuthorized( joint, context->world->relativityMode ) )
	{
		return;
	}

	// Clamp joint hertz based on the time step to reduce jitter.
	float hertz = r3MinFloat( joint->constraintHertz, 0.25f * context->inv_h );
	joint->constraintSoftness = r3MakeSoft( hertz, joint->constraintDampingRatio, context->h );

	switch ( joint->type )
	{
		case r3_parallelJoint:
			r3PrepareParallelJoint( joint, context );
			break;

		case r3_distanceJoint:
			r3PrepareDistanceJoint( joint, context );
			break;

		case r3_filterJoint:
			break;

		case r3_motorJoint:
			r3PrepareMotorJoint( joint, context );
			break;

		case r3_prismaticJoint:
			r3PreparePrismaticJoint( joint, context );
			break;

		case r3_revoluteJoint:
			r3PrepareRevoluteJoint( joint, context );
			break;

		case r3_sphericalJoint:
			r3PrepareSphericalJoint( joint, context );
			break;

		case r3_weldJoint:
			r3PrepareWeldJoint( joint, context );
			break;

		case r3_wheelJoint:
			r3PrepareWheelJoint( joint, context );
			break;

		case r3_moverJoint:
			r3PrepareMoverJoint( joint, context );
			break;

		case r3_pogoJoint:
			r3PreparePogoJoint( joint, context );
			break;

		default:
			R3_ASSERT( false );
	}

	joint->resetImpulses = false;
}

static bool r3AuditsJointEnergy( const r3JointSim* joint, const r3StepContext* context )
{
	return context->energyBudgets != NULL && joint->solverPath == r3_jointSolverMomentum &&
		   joint->type != r3_filterJoint;
}

static void r3ReadJointEnergy( const r3JointSim* joint, r3StepContext* context,
							   r3BodyEnergySample energy[2], bool accumulate )
{
	const int ids[] = { joint->bodyIdA, joint->bodyIdB };
	double c = context->world->speedOfLight;
	for ( int i = 0; i < 2; ++i )
	{
		const r3Body* body = context->world->bodies.data + ids[i];
		if ( body->setIndex != r3_awakeSet || body->type != r3_dynamicBody || body->mass <= 0.0f )
		{
			continue;
		}

		const r3BodySim* sim = context->sims + body->localIndex;
		const r3BodyState* state = context->states + body->localIndex;
		r3Quat pose = r3MulQuat( state->deltaRotation, sim->transform.q );
		r3BodyEnergySample sample = r3SampleBodyEnergy( body, sim, state, pose, c );
		if ( accumulate )
		{
			double mC = r3BodyMomentumMass( body, sim, c ) * c;
			double spin = energy[i].restSpinEnergy;
			r3Vec4d afterLinear = r3MomentumWithSpin( sample.momentum, mC, spin, c );
			double linear = r3EnergyChangeAtFixedMass( energy[i].momentum, afterLinear, c );
			double angular =
				r3EnergyChangeFromSpin( sample.momentum, mC, spin, sample.restSpinEnergy, c );
			context->energyBudgets[body->localIndex].jointWork += linear + angular;
		}
		else
		{
			energy[i] = sample;
		}
	}
}

void r3WarmStartJoint( r3JointSim* joint, r3StepContext* context )
{
	if ( !r3JointSolverAuthorized( joint, context->world->relativityMode ) )
	{
		return;
	}

	bool audit = r3AuditsJointEnergy( joint, context );
	r3BodyEnergySample energy[2] = { 0 };
	if ( audit )
	{
		r3ReadJointEnergy( joint, context, energy, false );
	}

	switch ( joint->type )
	{
		case r3_parallelJoint:
			r3WarmStartParallelJoint( joint, context );
			break;

		case r3_distanceJoint:
			r3WarmStartDistanceJoint( joint, context );
			break;

		case r3_filterJoint:
			break;

		case r3_motorJoint:
			r3WarmStartMotorJoint( joint, context );
			break;

		case r3_prismaticJoint:
			r3WarmStartPrismaticJoint( joint, context );
			break;

		case r3_revoluteJoint:
			r3WarmStartRevoluteJoint( joint, context );
			break;

		case r3_sphericalJoint:
			r3WarmStartSphericalJoint( joint, context );
			break;

		case r3_weldJoint:
			r3WarmStartWeldJoint( joint, context );
			break;

		case r3_wheelJoint:
			r3WarmStartWheelJoint( joint, context );
			break;

		case r3_moverJoint:
			r3WarmStartMoverJoint( joint, context );
			break;

		case r3_pogoJoint:
			r3WarmStartPogoJoint( joint, context );
			break;

		default:
			R3_ASSERT( false );
	}

	if ( audit )
	{
		r3ReadJointEnergy( joint, context, energy, true );
	}
}

void r3SolveJoint( r3JointSim* joint, r3StepContext* context, bool useBias )
{
	if ( !r3JointSolverAuthorized( joint, context->world->relativityMode ) )
	{
		return;
	}

	R3_UNUSED( useBias );

	bool audit = r3AuditsJointEnergy( joint, context );
	r3BodyEnergySample energy[2] = { 0 };
	if ( audit )
	{
		r3ReadJointEnergy( joint, context, energy, false );
	}

	switch ( joint->type )
	{
		case r3_parallelJoint:
			r3SolveParallelJoint( joint, context );
			break;

		case r3_distanceJoint:
			r3SolveDistanceJoint( joint, context, useBias );
			break;

		case r3_filterJoint:
			break;

		case r3_motorJoint:
			r3SolveMotorJoint( joint, context );
			break;

		case r3_prismaticJoint:
			r3SolvePrismaticJoint( joint, context, useBias );
			break;

		case r3_revoluteJoint:
			r3SolveRevoluteJoint( joint, context, useBias );
			break;

		case r3_sphericalJoint:
			r3SolveSphericalJoint( joint, context, useBias );
			break;

		case r3_weldJoint:
			r3SolveWeldJoint( joint, context, useBias );
			break;

		case r3_wheelJoint:
			r3SolveWheelJoint( joint, context, useBias );
			break;

		case r3_moverJoint:
			r3SolveMoverJoint( joint, context );
			break;

		case r3_pogoJoint:
			r3SolvePogoJoint( joint, context, useBias );
			break;

		default:
			R3_ASSERT( false );
	}

	if ( audit )
	{
		r3ReadJointEnergy( joint, context, energy, true );
	}
}

void r3SolveGraphJoint( r3JointSim* joint, r3StepContext* context, bool useBias )
{
	// Mixed SR islands relax their contacts and joints together after drift.
	if ( useBias || context->coupledSrJointMask == NULL ||
		 !context->coupledSrJointMask[joint->jointId] )
	{
		r3SolveJoint( joint, context, useBias );
	}
}

void r3PrepareJoints_Overflow( r3StepContext* context )
{
	r3TracyCZoneNC( prepare_joints, "PrepJoints", r3_colorOldLace, true );

	r3ConstraintGraph* graph = context->graph;
	r3JointSim* joints = graph->colors[R3_OVERFLOW_INDEX].jointSims.data;
	int jointCount = graph->colors[R3_OVERFLOW_INDEX].jointSims.count;

	for ( int i = 0; i < jointCount; ++i )
	{
		r3JointSim* joint = joints + i;
		r3PrepareJoint( joint, context );
	}

	r3TracyCZoneEnd( prepare_joints );
}

void r3WarmStartJoints_Overflow( r3StepContext* context )
{
	r3TracyCZoneNC( prepare_joints, "PrepJoints", r3_colorOldLace, true );

	r3ConstraintGraph* graph = context->graph;
	r3JointSim* joints = graph->colors[R3_OVERFLOW_INDEX].jointSims.data;
	int jointCount = graph->colors[R3_OVERFLOW_INDEX].jointSims.count;

	for ( int i = 0; i < jointCount; ++i )
	{
		r3JointSim* joint = joints + i;
		r3WarmStartJoint( joint, context );
	}

	r3TracyCZoneEnd( prepare_joints );
}

void r3SolveJoints_Overflow( r3StepContext* context, bool useBias )
{
	r3TracyCZoneNC( solve_joints, "SolveJoints", r3_colorLemonChiffon, true );

	r3ConstraintGraph* graph = context->graph;
	r3JointSim* joints = graph->colors[R3_OVERFLOW_INDEX].jointSims.data;
	int jointCount = graph->colors[R3_OVERFLOW_INDEX].jointSims.count;

	for ( int i = 0; i < jointCount; ++i )
	{
		r3JointSim* joint = joints + i;
		r3SolveGraphJoint( joint, context, useBias );
	}

	r3TracyCZoneEnd( solve_joints );
}

void r3DrawJoint( r3DebugDraw* draw, r3World* world, r3Joint* joint )
{
	r3Body* bodyA = r3Array_Get( world->bodies, joint->edges[0].bodyId );
	r3Body* bodyB = r3Array_Get( world->bodies, joint->edges[1].bodyId );
	if ( bodyA->setIndex == r3_disabledSet || bodyB->setIndex == r3_disabledSet )
	{
		return;
	}

	r3JointSim* jointSim = r3GetJointSim( world, joint );

	r3WorldTransform transformA = r3GetBodyTransformQuick( world, bodyA );
	r3WorldTransform transformB = r3GetBodyTransformQuick( world, bodyB );
	r3Pos pA = r3TransformWorldPoint( transformA, jointSim->localFrameA.p );
	r3Pos pB = r3TransformWorldPoint( transformB, jointSim->localFrameB.p );

	r3HexColor color = r3_colorDarkSeaGreen;

	float scale = r3MaxFloat( 0.0001f, draw->jointScale * joint->drawScale );

	switch ( joint->type )
	{
		case r3_parallelJoint:
			r3DrawParallelJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_distanceJoint:
			r3DrawDistanceJoint( draw, jointSim, transformA, transformB );
			break;

		case r3_filterJoint:
			draw->DrawSegmentFcn( pA, pB, r3_colorGold, draw->context );
			break;

		case r3_motorJoint:
			draw->DrawSegmentFcn( pA, pB, r3_colorPlum, draw->context );
			draw->DrawPointFcn( pA, 8.0f, r3_colorYellowGreen, draw->context );
			draw->DrawPointFcn( pB, 8.0f, r3_colorPlum, draw->context );
			break;

		case r3_prismaticJoint:
			r3DrawPrismaticJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_revoluteJoint:
			r3DrawRevoluteJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_sphericalJoint:
			r3DrawSphericalJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_weldJoint:
			r3DrawWeldJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_wheelJoint:
			r3DrawWheelJoint( draw, jointSim, transformA, transformB, scale );
			break;

		case r3_moverJoint:
			r3DrawMoverJoint( draw, world, jointSim, transformA, transformB );
			break;

		case r3_pogoJoint:
			r3DrawPogoJoint( draw, world, jointSim, transformA, transformB, scale );
			break;

		default:
			draw->DrawSegmentFcn( transformA.p, pA, color, draw->context );
			draw->DrawSegmentFcn( pA, pB, color, draw->context );
			draw->DrawSegmentFcn( transformB.p, pB, color, draw->context );
			break;
	}

	if ( draw->drawGraphColors )
	{
		r3HexColor graphColors[R3_GRAPH_COLOR_COUNT] = {
			r3_colorRed,	   r3_colorOrange,	  r3_colorYellow,	r3_colorGreen,
			r3_colorCyan,	   r3_colorBlue,	  r3_colorViolet,	r3_colorPink,
			r3_colorChocolate, r3_colorGoldenRod, r3_colorCoral,	r3_colorRosyBrown,
			r3_colorAqua,	   r3_colorPeru,	  r3_colorLime,		r3_colorGold,
			r3_colorPlum,	   r3_colorSnow,	  r3_colorTeal,		r3_colorKhaki,
			r3_colorSalmon,	   r3_colorPeachPuff, r3_colorHoneyDew, r3_colorBlack,
		};

		int colorIndex = joint->colorIndex;
		if ( colorIndex != R3_NULL_INDEX )
		{
			r3Pos p = r3LerpPosition( pA, pB, 0.5f );
			draw->DrawPointFcn( p, 5.0f, graphColors[colorIndex], draw->context );
		}
	}

	if ( draw->drawJointExtras && joint->type != r3_moverJoint && joint->type != r3_pogoJoint )
	{
		r3Vec3 force = r3GetJointConstraintForce( world, joint );
		r3Vec3 torque = r3GetJointConstraintTorque( world, joint );
		r3Pos p = r3LerpPosition( pA, pB, 0.5f );

		draw->DrawSegmentFcn( p, r3OffsetPos( p, r3MulSV( draw->forceScale, force ) ),
							  r3_colorAzure, draw->context );

		char buffer[64];
		snprintf( buffer, 64, "f = %g, t = %g", r3Length( force ), r3Length( torque ) );
		draw->DrawStringFcn( p, buffer, r3_colorAzure, draw->context );
	}
}
