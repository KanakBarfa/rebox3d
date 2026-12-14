// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "physics_world.h"
#include "relativity.h"

#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"
#include "rebox3d/types.h"

typedef struct r3World r3World;

enum r3BodyFlags
{
	// This body has fixed translation along the x-axis
	r3_lockLinearX = 0x00000001,

	// This body has fixed translation along the y-axis
	r3_lockLinearY = 0x00000002,

	// This body has fixed translation along the z-axis
	r3_lockLinearZ = 0x00000004,

	// This body has fixed rotation around the x-axis
	r3_lockAngularX = 0x00000008,

	// This body has fixed rotation around the y-axis
	r3_lockAngularY = 0x00000010,

	// This body has fixed rotation around the z-axis
	r3_lockAngularZ = 0x00000020,

	// This flag is used for debug draw and contact recycling. Only lives on r3BodySim.
	r3_isFast = 0x00000040,

	// This dynamic body does a final CCD pass against all body types, but not other bullets
	r3_isBullet = 0x00000080,

	// This body was speed capped in the current time step
	r3_isSpeedCapped = 0x00000100,

	// This body had a time of impact event in the current time step (body sim only)
	r3_hadTimeOfImpact = 0x00000200,

	// This body has no limit on angular velocity
	r3_allowFastRotation = 0x00000400,

	// This bullet body needs to have its AABB increased. Needed because bullets don't follow
	// the standard broad-phase update.
	r3_enlargeBulletBounds = 0x00000800,

	// This body is dynamic so the solver should write to it.
	// This prevents writing to kinematic bodies that causes a multithreaded sharing
	// cache coherence problem even when the values are not changing.
	// Used for r3BodyState flags.
	r3_dynamicFlag = 0x00001000,

	r3_enableSleep = 0x00002000,

	r3_enableContactRecycling = 0x00004000,

	// The user deferred mass computation via the updateBodyMass shape option and mass
	// data still hasn't been set.
	r3_dirtyMass = 0x00008000,

	r3_enableGyroscopicTorque = 0x00010000,

	// All lock flags
	r3_allLocks = r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ | r3_lockAngularX | r3_lockAngularY | r3_lockAngularZ,

	// If all these flags are set then the body has fixed rotation
	r3_fixedRotation = r3_lockAngularX | r3_lockAngularY | r3_lockAngularZ,

	// These flags are transient per time step. These may be different across r3Body, r3BodySim, and r3BodyState.
	r3_bodyTransientFlags = r3_isSpeedCapped | r3_hadTimeOfImpact,
};

// Body organizational details that are not used in the solver.
typedef struct r3Body
{
	void* userData;

	// index of solver set stored in r3World
	// may be R3_NULL_INDEX
	int setIndex;

	// body sim and state index within set
	// may be R3_NULL_INDEX
	int localIndex;

	// [31 : contactId | 1 : edgeIndex]
	int headContactKey;
	int contactCount;

	// todo maybe move this to the body sim
	int headShapeId;
	int shapeCount;

	int headChainId;

	// [31 : jointId | 1 : edgeIndex]
	int headJointKey;
	int jointCount;

	// All enabled dynamic and kinematic bodies are in an island.
	int islandId;

	// Index into the island's bodies array for O(1) swap-removal.
	// R3_NULL_INDEX when not in an island.
	int islandIndex;

	float sleepThreshold;
	float sleepTime;
	float sleepVelocity;
	float safetyFactor;
	float mass;

	// this is used to adjust the fellAsleep flag in the body move array
	int bodyMoveIndex;

	int id;

	// r3BodyFlags
	uint32_t flags;
	uint32_t nameId;

	r3BodyType type;

	// This is monotonically advanced when a body is allocated in this slot
	// Used to check for invalid r3BodyId
	uint16_t generation;
} r3Body;

// Body State
// The body state is designed for fast conversion to and from SIMD via scatter-gather.
// Only awake dynamic and kinematic bodies have a body state.
// This is used in the performance critical constraint solver
//
// The solver operates on the body state. The body state array does not hold static bodies. Static bodies are shared
// across worker threads. It would be okay to read their states, but writing to them would cause cache thrashing across
// workers, even if the values don't change.
// This causes some trouble when computing anchors. I rotate joint anchors using the body rotation every sub-step. For static
// bodies the anchor doesn't rotate. Body A or B could be static and this can lead to lots of branching. This branching
// should be minimized.
//
// Solution 1:
// Use delta rotations. This means anchors need to be prepared in world space. The delta rotation for static bodies will be
// identity using a dummy state. Base separation and angles need to be computed. Manifolds will be behind a frame, but that
// is probably best if bodies move fast.
//
// Solution 2:
// Use full rotation. The anchors for static bodies will be in world space while the anchors for dynamic bodies will be in local
// space. Potentially confusing and bug prone.
//
// Note:
// I rotate joint anchors each sub-step but not contact anchors. Joint stability improves a lot by rotating joint anchors
// according to substep progress. Contacts have reduced stability when anchors are rotated during substeps, especially for
// round shapes.
//
// 64 bytes
typedef struct r3BodyState
{
	r3Vec3 linearVelocity; // 12
	float padding1;

	r3Vec3 angularVelocity; // 12
	float padding2;

	// Using delta position reduces round-off error far from the origin
	r3Vec3 deltaPosition; // 12

	// r3BodyFlags
	// Important flags: locking, dynamic
	uint32_t flags; // 4

	// Using delta rotation because I cannot access the full rotation on static bodies in
	// the solver and must use zero delta rotation for static bodies (c,s) = (1,0)
	r3Quat deltaRotation; // 16
} r3BodyState;

// Identity body state, notice the deltaRotation is identity
static const r3BodyState r3_identityBodyState = {
	{ 0.0f, 0.0f, 0.0f }, 0.0f, { 0.0f, 0.0f, 0.0f }, 0.0f, { 0.0f, 0.0f, 0.0f }, 0, { { 0.0f, 0.0f, 0.0f }, 1.0f },
};

// Body simulation data used for integration of position and velocity
// Transform data used for collision and solver preparation.
typedef struct r3BodySim
{
	// transform for body origin, double translation in large world mode
	r3WorldTransform transform;

	// center of mass position in world space
	r3Pos center;

	// r3BodyFlags
	uint32_t flags;

	float minExtent;
	r3Vec3 maxExtent;

	// previous rotation and COM for TOI
	r3Quat rotation0;
	r3Pos center0;

	// location of center of mass relative to the body origin
	r3Vec3 localCenter;

	r3Vec3 force;
	r3Vec3 torque;

	float invMass;

	// Local space inertia
	r3Matrix3 inertia;

	// Rotational inertia about the center of mass. The world space inverse inertia tensor
	// must be updated whenever the body rotation is modified.
	r3Matrix3 invInertiaLocal;
	r3Matrix3 invInertiaWorld;

	float linearDamping;
	float angularDamping;
	float gravityScale;

	// Canonical lab 4-momentum in special relativity mode. The w component stores E/c.
	// For prescribed motion with no dynamic mass, this is normalized to unit mass.
	r3Vec4d momentum;

	// Proper time accumulated while enabled in special relativity mode.
	double properTime;

	// Rest-frame heat added to the cold mass and inertia in special relativity mode.
	double internalEnergy;

	// Index of r3Body
	int bodyId;
} r3BodySim;

// Get a validated body from a world using an id.
r3Body* r3GetBodyFullId( r3World* world, r3BodyId bodyId );

r3WorldTransform r3GetBodyTransformQuick( r3World* world, r3Body* body );
r3WorldTransform r3GetBodyTransform( r3World* world, int bodyId );

// Create a r3BodyId from a raw id.
r3BodyId r3MakeBodyId( r3World* world, int bodyId );

bool r3ShouldBodiesCollide( r3World* world, r3Body* bodyA, r3Body* bodyB );
bool r3BodyHasMechanicalJoint( const r3World* world, const r3Body* body );
void r3ApplyRelativisticBodyImpulse( const r3World* world, const r3Body* body, r3BodySim* sim,
									 r3BodyState* state, r3Vec3 impulse );
bool r3IsBodyAwake( r3World* world, r3Body* body );

r3BodySim* r3GetBodySim( r3World* world, r3Body* body );
r3BodyState* r3GetBodyState( r3World* world, r3Body* body );

// careful calling this because it can invalidate body, state, joint, and contact pointers
bool r3WakeBody( r3World* world, r3Body* body );
bool r3WakeBodyWithLock( r3World* world, r3Body* body );

void r3UpdateBodyMassData( r3World* world, r3Body* body );
void r3SyncBodyFlags( r3World* world, r3Body* body );
void r3WorldSyncRelativityState( r3World* world, double oldSpeedOfLight );

static inline r3Vec3d r3ApplyLinearMotionLocks( uint32_t flags, r3Vec3d vector )
{
	vector.x = ( flags & r3_lockLinearX ) ? 0.0 : vector.x;
	vector.y = ( flags & r3_lockLinearY ) ? 0.0 : vector.y;
	vector.z = ( flags & r3_lockLinearZ ) ? 0.0 : vector.z;
	return vector;
}

static inline r3Vec3 r3ApplyAngularMotionLocks( uint32_t flags, r3Vec3 vector )
{
	vector.x = ( flags & r3_lockAngularX ) ? 0.0f : vector.x;
	vector.y = ( flags & r3_lockAngularY ) ? 0.0f : vector.y;
	vector.z = ( flags & r3_lockAngularZ ) ? 0.0f : vector.z;
	return vector;
}

static inline void r3ApplyRelativisticSpinImpulse( const r3BodySim* sim, r3BodyState* state, r3Vec3 impulse )
{
	impulse = r3ApplyAngularMotionLocks( state->flags, impulse );
	r3Vec3 spin = r3Add( state->angularVelocity, r3MulMV( sim->invInertiaWorld, impulse ) );
	state->angularVelocity = r3ApplyAngularMotionLocks( state->flags, spin );
}

static inline double r3BodyMomentumMass( const r3Body* body, const r3BodySim* sim,
										 double speedOfLight )
{
	return body->type == r3_dynamicBody && body->mass > 0.0f
			   ? (double)body->mass + ( sim->internalEnergy / speedOfLight ) / speedOfLight
			   : 1.0;
}

typedef struct r3BodyEnergySample
{
	r3Vec4d momentum;
	double kineticEnergy;
	double restSpinEnergy;
} r3BodyEnergySample;

static inline double r3MeasureBodySpin( const r3Body* body, const r3BodySim* sim, r3Quat pose,
										r3Vec3 angularVelocity, double c )
{
	double massScale = r3BodyMomentumMass( body, sim, c ) / body->mass;
	return r3RestSpinEnergy( sim->inertia, massScale, pose, angularVelocity );
}

// Only massive dynamic bodies participate in this energy convention.
r3BodyEnergySample r3SampleBodyEnergy( const r3Body* body, const r3BodySim* sim,
									   const r3BodyState* state, r3Quat pose, double c );

void r3RefreshBodyEffectiveMass( const r3World* world, const r3Body* body, r3BodySim* sim );
void r3RefreshBodyContactIndices( r3World* world, r3Body* body );

// Encode the body sim index for storage in the contact.
static inline int r3EncodeBodySimIndex( const r3Body* body )
{
	if ( body->setIndex == r3_awakeSet )
	{
		return body->localIndex;
	}

	if ( body->setIndex == r3_staticSet )
	{
		return -( body->localIndex + 2 );
	}

	return R3_NULL_INDEX;
}

static inline bool r3IsStaticSimIndex( int encodedBodySimIndex )
{
	return encodedBodySimIndex < R3_NULL_INDEX;
}

static inline int r3DecodeAwakeIndex( int encodedBodySimIndex )
{
	return encodedBodySimIndex >= 0 ? encodedBodySimIndex : R3_NULL_INDEX;
}

static inline int r3SleepBodySimIndex( int encodedBodySimIndex )
{
	return encodedBodySimIndex >= 0 ? R3_NULL_INDEX : encodedBodySimIndex;
}

// Make a sweep relative to a base position to keep TOI in float precision far from the origin.
static inline r3Sweep r3MakeRelativeSweep( const r3BodySim* bodySim, r3Pos base )
{
	r3Sweep s;
	s.c1 = r3SubPos( bodySim->center0, base );
	s.c2 = r3SubPos( bodySim->center, base );
	s.q1 = bodySim->rotation0;
	s.q2 = bodySim->transform.q;
	s.localCenter = bodySim->localCenter;
	return s;
}

