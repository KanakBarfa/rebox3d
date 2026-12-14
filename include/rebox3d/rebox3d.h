// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"
#include "causal.h"
#include "collision.h"
#include "id.h"
#include "math_functions.h"
#include "types.h"

#include <stdbool.h>

/**
 * @defgroup world World
 * These functions allow you to create a simulation world.
 *
 * You can add rigid bodies and joint constraints to the world and run the simulation. You can get
 * contact information to get contact points and normals as well as events. You can query the world,
 * checking for overlaps and casting rays or shapes. There is also debugging information such as
 * debug draw, timing information, and counters. You can find documentation here: https://box2d.org/
 * @{
 */

#if defined( RBOX3D_DOUBLE_PRECISION )
// Force a link error if the application and library disagree on precision. A float app linking
// a double precision library, or the reverse, gets one unresolved external on the first call
// every program makes. CMake consumers inherit the define and cannot mismatch.
#define r3CreateWorld r3CreateWorldDoublePrecision
#endif

/// Create a world for rigid body simulation. A world contains bodies, shapes, and constraints. You
/// may create up to 128 worlds. Each world is completely independent and may be simulated in
/// parallel.
/// @return the world id.
R3_API r3WorldId r3CreateWorld( const r3WorldDef* def );

/// Create an engine-owned causal prism simulation. Body definitions are
/// copied. This world supports aligned deformable prisms and face attachments,
/// with rigid body creation and recording unavailable. The light speed
/// converts r3World_Step's seconds to the prism solver's ct units.
R3_API r3WorldId r3CreateWorldWithPrisms( const r3PrismBodyDef* bodies, int bodyCount, double width, double height,
										double speedOfLight, int eventLimit );

/// Borrow the prism state for read-only queries until the engine world is destroyed.
R3_API const r3PrismWorld* r3World_GetPrismWorld( r3WorldId worldId );

/// Status of the last r3World_Step in a prism world. After an event-limit
/// result, a zero-duration step continues toward the outstanding target.
R3_API r3PrismStepResult r3World_GetPrismStepResult( r3WorldId worldId );

/// Create an engine world that owns a prepared numerical block pair. On
/// failure, ownership stays with the caller. An engine step accumulates
/// seconds until it can run a whole material step.
R3_API r3WorldId r3CreateWorldWithElasticBlocks( r3ElasticBlockPair* pair, double speedOfLight, int stepLimit );

/// Borrow the numerical contact state for read-only queries.
R3_API const r3ElasticBlockPair* r3World_GetElasticBlocks( r3WorldId worldId );

/// A zero-duration step resumes when the previous step reached the step limit.
R3_API r3ElasticAdvanceResult r3World_GetElasticAdvanceResult( r3WorldId worldId );

/// Create an engine world that owns a prepared elastic scene. The caller
/// retains ownership on failure. The scene advances in fixed material steps.
R3_API r3WorldId r3CreateWorldWithElasticScene( r3ElasticScene* scene, double speedOfLight, int stepLimit );
R3_API const r3ElasticScene* r3World_GetElasticScene( r3WorldId worldId );

/// Destroy a world
R3_API void r3DestroyWorld( r3WorldId worldId );

/// Get the current number of worlds
R3_API int r3GetWorldCount( void );

/// Get the maximum number of simultaneous worlds that have been created
R3_API int r3GetMaxWorldCount( void );

/// World id validation. Provides validation for up to 64K allocations.
R3_API bool r3World_IsValid( r3WorldId id );

/// Simulate a world for one time step. This performs collision detection, integration, and
/// constraint solution. A time step of zero runs the broad-phase and collision, but skips the
/// solver. So you can still get contact and sensor events.
/// @param worldId The world to simulate
/// @param timeStep The amount of time to simulate, this should be a fixed number. Usually 1/60.
/// @param subStepCount The number of sub-steps, increasing the sub-step count can increase
/// accuracy. Usually 4.
R3_API void r3World_Step( r3WorldId worldId, float timeStep, int subStepCount );

/// Call this to draw shapes and other debug draw data
R3_API void r3World_Draw( r3WorldId worldId, r3DebugDraw* draw, uint64_t maskBits );

/// Get the world's bounds. This is the bounding box that covers the current simulation. May have a
/// small amount of padding.
R3_API r3AABB r3World_GetBounds( r3WorldId worldId );

/// Get the body events for the current time step. The event data is transient. Do not store a
/// reference to this data.
R3_API r3BodyEvents r3World_GetBodyEvents( r3WorldId worldId );

/// Get sensor events for the current time step. The event data is transient. Do not store a
/// reference to this data.
R3_API r3SensorEvents r3World_GetSensorEvents( r3WorldId worldId );

/// Get contact events for this current time step. The event data is transient. Do not store a
/// reference to this data.
R3_API r3ContactEvents r3World_GetContactEvents( r3WorldId worldId );

/// Get the joint events for the current time step. The event data is transient. Do not store a
/// reference to this data.
R3_API r3JointEvents r3World_GetJointEvents( r3WorldId worldId );

/// Overlap test for all shapes that *potentially* overlap the provided AABB
R3_API r3TreeStats r3World_OverlapAABB( r3WorldId worldId, r3AABB aabb, r3QueryFilter filter,
										r3OverlapResultFcn* fcn, void* context );

/// Overlap test for all shapes that overlap the provided shape proxy. The proxy points are relative
/// to the supplied origin, which lets the query stay precise far from the world origin.
/// In special relativity mode, the target uses its current lab-time contraction.
R3_API r3TreeStats r3World_OverlapShape( r3WorldId worldId, r3Pos origin, const r3ShapeProxy* proxy,
										 r3QueryFilter filter, r3OverlapResultFcn* fcn,
										 void* context );

/// Cast a ray into the world to collect shapes in the path of the ray.
/// Your callback function controls whether you get the closest point, any point, or n-points.
/// Ignores back-side collision on meshes and height-fields.
/// In special relativity mode, uses the current lab-time contraction of moving convex shapes.
/// @note The callback function may receive shapes in any order
/// @param worldId The world to cast the ray against
/// @param origin The start point of the ray
/// @param translation The translation of the ray from the start point to the end point
/// @param filter Contains bit flags to filter unwanted shapes from the results
/// @param fcn A user implemented callback function
/// @param context A user context that is passed along to the callback function
///	@return traversal performance counters
R3_API r3TreeStats r3World_CastRay( r3WorldId worldId, r3Pos origin, r3Vec3 translation,
									r3QueryFilter filter, r3CastResultFcn* fcn, void* context );

/// Cast a ray into the world to collect the closest hit. This is a convenience function. Ignores
/// initial overlap. This is less general than r3World_CastRay() and does not allow for custom
/// filtering. Ignores back-side collision on meshes and height-fields.
R3_API r3RayResult r3World_CastRayClosest( r3WorldId worldId, r3Pos origin, r3Vec3 translation,
										   r3QueryFilter filter );

/// Cast a shape through the world. Similar to a cast ray except that a shape is cast instead of a
/// point. The proxy points are relative to the origin and the hit points come back as world
/// positions, so the cast stays precise far from the world origin. Ignores back-side collision on
/// meshes and height-fields.
/// In special relativity mode, the target uses its current lab-time contraction.
///	@see r3World_CastRay
R3_API r3TreeStats r3World_CastShape( r3WorldId worldId, r3Pos origin, const r3ShapeProxy* proxy,
									  r3Vec3 translation, r3QueryFilter filter,
									  r3CastResultFcn* fcn, void* context );

/// Cast a capsule mover through the world. This is a special shape cast that handles sliding along
/// other shapes while reducing clipping. This is not a good source of information about what the
/// mover is touching. Instead use the planes returned by r3World_CollideMover. Ignores back-side
/// collision on meshes and height-fields.
/// @param worldId World to cast the mover against
/// @param origin World position the mover capsule is relative to
/// @param mover Capsule mover, relative to the origin
/// @param translation Desired mover translation
/// @param filter Contains bit flags to filter unwanted shapes from the results
/// @param fcn Optional callback for custom shape filtering
/// @param context A user context that is passed along to the callback function
/// @return the translation fraction
R3_API float r3World_CastMover( r3WorldId worldId, r3Pos origin, const r3Capsule* mover,
								r3Vec3 translation, r3QueryFilter filter, r3MoverFilterFcn* fcn,
								void* context );

/// Collide a capsule mover with the world, gathering collision planes that can be fed to
/// r3SolvePlanes. Useful for kinematic character movement. The mover and the returned planes are
/// relative to the origin. Ignores back-side collision on meshes and height-fields.
R3_API void r3World_CollideMover( r3WorldId worldId, r3Pos origin, const r3Capsule* mover,
								  r3QueryFilter filter, r3PlaneResultFcn* fcn, void* context );

/// Enable/disable sleep. If your application does not need sleeping, you can gain some performance
/// by disabling sleep completely at the world level.
/// @see r3WorldDef
R3_API void r3World_EnableSleeping( r3WorldId worldId, bool flag );

/// Is body sleeping enabled?
R3_API bool r3World_IsSleepingEnabled( r3WorldId worldId );

/// Enable/disable continuous collision between dynamic and static bodies. Generally you should keep
/// continuous collision enabled to prevent fast moving objects from going through static objects.
/// The performance gain from disabling continuous collision is minor.
/// @see r3WorldDef
R3_API void r3World_EnableContinuous( r3WorldId worldId, bool flag );

/// Is continuous collision enabled?
R3_API bool r3World_IsContinuousEnabled( r3WorldId worldId );

/// Adjust the restitution threshold. It is recommended not to make this value very small
/// because it will prevent bodies from sleeping. Usually in meters per second.
/// @see r3WorldDef
R3_API void r3World_SetRestitutionThreshold( r3WorldId worldId, float value );

/// Get the restitution speed threshold. Usually in meters per second.
R3_API float r3World_GetRestitutionThreshold( r3WorldId worldId );

/// Set the number of iterations used by the restitution solver.
/// @see R3_MAX_RESTITUTION_ITERATIONS
R3_API void r3World_SetRestitutionIterations( r3WorldId worldId, int iterations );

/// Get the number of iterations used by the restitution solver.
R3_API int r3World_GetRestitutionIterations( r3WorldId worldId );

/// Enable restitution propagation.
R3_API void r3World_EnableRestitutionPropagation( r3WorldId worldId, bool flag );

/// Is restitution propagation enabled?
R3_API bool r3World_IsRestitutionPropagationEnabled( r3WorldId worldId );

/// Adjust the hit event threshold. This controls the collision speed needed to generate a
/// r3ContactHitEvent. Usually in meters per second.
/// @see r3WorldDef::hitEventThreshold
R3_API void r3World_SetHitEventThreshold( r3WorldId worldId, float value );

/// Get the hit event speed threshold. Usually in meters per second.
R3_API float r3World_GetHitEventThreshold( r3WorldId worldId );

/// Register the custom filter callback. This is optional.
R3_API void r3World_SetCustomFilterCallback( r3WorldId worldId, r3CustomFilterFcn* fcn,
											 void* context );

/// Register the pre-solve callback. This is optional.
R3_API void r3World_SetPreSolveCallback( r3WorldId worldId, r3PreSolveFcn* fcn, void* context );

/// Set the gravity vector for the entire world. ReBox3d has no concept of an up direction and this
/// is left as a decision for the application. Usually in m/s^2.
/// @see r3WorldDef
R3_API void r3World_SetGravity( r3WorldId worldId, r3Vec3 gravity );

/// Get the gravity vector
R3_API r3Vec3 r3World_GetGravity( r3WorldId worldId );

/// Apply a radial explosion
/// Uses a prescribed lab-slice impulse distribution based on rest-shape projected area.
/// In special relativity mode the impulse changes canonical lab momentum.
/// @param worldId The world id
/// @param explosionDef The explosion definition
R3_API void r3World_Explode( r3WorldId worldId, const r3ExplosionDef* explosionDef );

/// Adjust contact tuning parameters
/// @param worldId The world id
/// @param hertz The contact stiffness (cycles per second)
/// @param dampingRatio The contact bounciness with 1 being critical damping (non-dimensional)
/// @param contactSpeed The maximum contact constraint push out speed (meters per second)
/// @note Advanced feature
R3_API void r3World_SetContactTuning( r3WorldId worldId, float hertz, float dampingRatio,
									  float contactSpeed );

/// Set the contact point recycling distance. Setting this to zero disables contact point recycling.
/// Usually in meters.
R3_API void r3World_SetContactRecycleDistance( r3WorldId worldId, float recycleDistance );

/// Get the contact point recycling distance. Usually in meters.
R3_API float r3World_GetContactRecycleDistance( r3WorldId worldId );

/// Set the maximum linear speed. Usually in m/s.
R3_API void r3World_SetMaximumLinearSpeed( r3WorldId worldId, float maximumLinearSpeed );

/// Get the maximum linear speed. Usually in m/s.
R3_API float r3World_GetMaximumLinearSpeed( r3WorldId worldId );

/// Set the relativity mode. This is only supported before the first world step.
R3_API void r3World_SetRelativityMode( r3WorldId worldId, r3RelativityMode mode );

/// Get the relativity mode.
R3_API r3RelativityMode r3World_GetRelativityMode( r3WorldId worldId );

/// Get the unsupported solver interactions observed in the most recent world step.
R3_API r3RelativityFallbackReport r3World_GetRelativityFallbackReport( r3WorldId worldId );

/// Set the gravity model.
R3_API void r3World_SetGravityModel( r3WorldId worldId, r3GravityModel model );

/// Get the gravity model.
R3_API r3GravityModel r3World_GetGravityModel( r3WorldId worldId );

/// Set the speed of light in length units per second. This is only supported before the first
/// world step.
R3_API void r3World_SetSpeedOfLight( r3WorldId worldId, double speedOfLight );

/// Get the speed of light in length units per second.
R3_API double r3World_GetSpeedOfLight( r3WorldId worldId );

/// Set the maximum Lorentz factor for translating bodies in special relativity mode.
R3_API void r3World_SetMaxGamma( r3WorldId worldId, double maxGamma );

/// Get the maximum Lorentz factor for translating bodies in special relativity mode.
R3_API double r3World_GetMaxGamma( r3WorldId worldId );

/// Enable or disable lab-time contraction in r3Body_GetAffineTransform, ray casts, and scalar
/// sphere collisions.
R3_API void r3World_SetContractShapes( r3WorldId worldId, bool flag );

/// Is lab-time shape contraction enabled?
R3_API bool r3World_GetContractShapes( r3WorldId worldId );

/// Enable or disable heating for supported inelastic impacts and sliding contacts, and per-step
/// energy accounting.
R3_API void r3World_SetEnergyAccounting( r3WorldId worldId, bool flag );

/// Is internal energy accounting enabled?
R3_API bool r3World_GetEnergyAccounting( r3WorldId worldId );

/// Return the measured energy changes from the latest world step.
/// Includes work from applied forces and supported moving-surface interactions.
R3_API r3EnergyBudget r3World_GetEnergyBudget( r3WorldId worldId );

/// Get the audit for the latest advancing special-relativity step with energy accounting enabled.
R3_API r3EnergyAuditV1 r3World_GetEnergyAuditV1( r3WorldId worldId );

/// Set the tolerance for gyroscopic torque. [0, 1]
/// @note modifying this only affects new bodies or bodies that get their mass updated.
R3_API void r3World_SetIsotropicInertiaTolerance( r3WorldId worldId, float tolerance );

/// Get the tolerance for gyroscopic torque. [0, 1]
R3_API float r3World_GetIsotropicInertiaTolerance( r3WorldId worldId );

/// Enable/disable constraint warm starting. Advanced feature for testing. Disabling
/// warm starting greatly reduces stability and provides no performance gain.
R3_API void r3World_EnableWarmStarting( r3WorldId worldId, bool flag );

/// Is constraint warm starting enabled?
R3_API bool r3World_IsWarmStartingEnabled( r3WorldId worldId );

/// Enable the SSE2 fallback even when AVX2 is present. This is for testing.
/// Normally you should use the CMake build settings to disable AVX2.
R3_API void r3World_EnableSSE2Fallback( r3WorldId worldId, bool flag );

/// Get the number of awake bodies
R3_API int r3World_GetAwakeBodyCount( r3WorldId worldId );

/// Get the current world performance profile
R3_API r3Profile r3World_GetProfile( r3WorldId worldId );

/// Get world counters and sizes
R3_API r3Counters r3World_GetCounters( r3WorldId worldId );

/// Get max capacity. This can be used with r3WorldDef to avoid run-time allocations and copies
R3_API r3Capacity r3World_GetMaxCapacity( r3WorldId worldId );

/// Set the user data pointer.
R3_API void r3World_SetUserData( r3WorldId worldId, void* userData );

/// Get the user data pointer.
R3_API void* r3World_GetUserData( r3WorldId worldId );

/// Set the friction callback. Passing NULL resets to default.
R3_API void r3World_SetFrictionCallback( r3WorldId worldId, r3FrictionCallback* callback );

/// Set the restitution callback. Passing NULL resets to default.
R3_API void r3World_SetRestitutionCallback( r3WorldId worldId, r3RestitutionCallback* callback );

/// Set the worker count. Must be in the range [1, R3_MAX_WORKERS]
R3_API void r3World_SetWorkerCount( r3WorldId worldId, int count );

/// Get the worker count.
R3_API int r3World_GetWorkerCount( r3WorldId worldId );

/// Dump memory stats to log.
R3_API void r3World_DumpMemoryStats( r3WorldId worldId );

/// Dump shape bounds to rebox3d_bounds.txt
R3_API void r3World_DumpShapeBounds( r3WorldId worldId, r3BodyType type );

/// This is for internal testing
R3_API void r3World_EnableSpeculative( r3WorldId worldId, bool flag );

/**
 * @defgroup recording Recording
 * @brief Record and replay world state for debugging.
 * @{
 */

/// Opaque recording handle. Create with r3CreateRecording, destroy with r3DestroyRecording.
typedef struct r3Recording r3Recording;

/// Create a recording buffer with an optional initial byte capacity.
/// Pass 0 to use the default (64 KiB). The buffer grows on demand.
/// @return a new recording, owned by the caller
R3_API r3Recording* r3CreateRecording( int byteCapacity );

/// Destroy a recording and free its buffer.
/// @param recording may be NULL
R3_API void r3DestroyRecording( r3Recording* recording );

/// Get a pointer to the raw recording bytes.
/// Valid until the recording buffer is modified or destroyed.
/// @param recording the recording handle
/// @return pointer to the byte buffer, or NULL if no bytes have been written
R3_API const uint8_t* r3Recording_GetData( const r3Recording* recording );

/// Get the number of bytes currently in the recording buffer.
/// @param recording the recording handle
R3_API int r3Recording_GetSize( const r3Recording* recording );

/// Begin recording world mutations into the provided buffer.
/// The buffer is reset on each call so a single r3Recording can be reused for multiple sessions.
/// @param worldId the world to record
/// @param recording the recording handle to write into
R3_API void r3World_StartRecording( r3WorldId worldId, r3Recording* recording );

/// End the current recording session. Writes the trailing geometry registry and
/// backpatches the header. The buffer remains valid until the recording is destroyed.
/// @param worldId the world currently being recorded
R3_API void r3World_StopRecording( r3WorldId worldId );

/// Save the recording buffer to a file. Returns true on success.
/// @param recording the recording to save
/// @param path file path to write
R3_API bool r3SaveRecordingToFile( const r3Recording* recording, const char* path );

/// Load a recording from a file. Returns NULL on failure (file not found, wrong magic).
/// The caller owns the returned recording and must destroy it with r3DestroyRecording.
/// @param path file path to read
R3_API r3Recording* r3LoadRecordingFromFile( const char* path );

/// Replay a recording from memory and verify it reproduces the same world-state hashes.
/// Stands up a fresh world, restores the seed snapshot, replays every op, and checks each embedded
/// StateHash record. Returns true if replay completed without id mismatches or hash divergences.
/// @param data pointer to recording bytes
/// @param size byte count of the recording
/// @param workerCount worker count for the replay world; pass 1 for serial replay
R3_API bool r3ValidateReplay( const void* data, int size, int workerCount );

/// Opaque incremental replay player with a keyframe ring for O(interval) backward seek.
typedef struct r3RecPlayer r3RecPlayer;

/// Summary of a recording, read once at open so a viewer can frame and label it.
typedef struct r3RecPlayerInfo
{
	int frameCount;	   // total recorded steps
	int workerCount;   // worker count requested for the replay world
	float timeStep;	   // dt of the recorded steps
	int subStepCount;  // recorded sub-steps
	float lengthScale; // length units per meter in effect when recorded
	r3AABB bounds;	   // accumulated world bounds over the recording, zero-extent if unavailable
} r3RecPlayerInfo;

/// Create a player over a recording. Owns a private copy of the bytes.
/// @param data pointer to recording bytes
/// @param size byte count of the recording
/// @param workerCount worker count for the replay world; pass 1 to match a serial recording.
/// Replaying at a different count re-partitions the constraint graph, so the StateHash check
/// becomes a cross-thread determinism test. Adjustable later with r3RecPlayer_SetWorkerCount.
/// @return a new player, or NULL on bad header or deserialization failure
R3_API r3RecPlayer* r3CreatePlayer( const void* data, int size, int workerCount );

/// Destroy the player and free all memory. Restores the previous global length scale.
R3_API void r3DestroyPlayer( r3RecPlayer* player );

/// Advance one frame. dispatch ops until the next Step completes.
/// @return true when a frame was stepped, false at end-of-recording
R3_API bool r3RecPlayer_StepFrame( r3RecPlayer* player );

/// Sub-step one frame. This will sub-step and return immediately after body creation.
/// The next call will execute the time step. This allows bodies to be rendered
/// at the creation pose.
R3_API void r3RecPlayer_SubStepFrame( r3RecPlayer* player );

/// Rewind to frame 0 (in-place restore so the world id stays stable).
R3_API void r3RecPlayer_Restart( r3RecPlayer* player );

/// Seek to a specific frame. Forward seek steps op-by-op; backward seek restores
/// the nearest keyframe then re-steps the remaining gap.
R3_API void r3RecPlayer_SeekFrame( r3RecPlayer* player, int targetFrame );

/// @return the world currently driven by this player
R3_API r3WorldId r3RecPlayer_GetWorldId( const r3RecPlayer* player );

/// @return the last fully-stepped frame index (0 before any step)
R3_API int r3RecPlayer_GetFrame( const r3RecPlayer* player );

/// @return total number of recorded frames
R3_API int r3RecPlayer_GetFrameCount( const r3RecPlayer* player );

/// @return true when the op stream is exhausted
R3_API bool r3RecPlayer_IsAtEnd( const r3RecPlayer* player );

/// @return true when the op stream is paused between body creation and world step.
R3_API bool r3RecPlayer_IsAtPreStep( const r3RecPlayer* player );

/// @return true when any StateHash mismatch has been detected
R3_API bool r3RecPlayer_HasDiverged( const r3RecPlayer* player );

/// @return a summary of the recording read at open: frame count, recorded tuning, and bounds
R3_API r3RecPlayerInfo r3RecPlayer_GetInfo( const r3RecPlayer* player );

/// @return the first frame at which replay diverged, or -1 if it has not diverged
R3_API int r3RecPlayer_GetDivergeFrame( const r3RecPlayer* player );

/// Set the worker count of the replay world. Clamped to [1, R3_MAX_WORKERS]. Applied to the live
/// world at once and reused whenever the player rebuilds its world on Restart or a backward seek.
/// Replaying at a different count than recorded re-partitions the constraint graph, so the
/// StateHash check becomes a cross-thread determinism test.
R3_API void r3RecPlayer_SetWorkerCount( r3RecPlayer* player, int count );

/// Tune the keyframe ring used to speed up backward seeking. A keyframe is a periodic snapshot the
/// player restores from instead of replaying from the start, trading memory for seek speed.
/// @param player the recording player
/// @param budgetBytes memory cap for the kept snapshots; the spacing widens to stay under it
/// @param minIntervalFrames finest spacing between keyframes, in frames
/// A zero budget or a non-positive interval keeps that value. Clears the existing ring, so call
/// r3RecPlayer_Restart afterward to repopulate it under the new policy.
R3_API void r3RecPlayer_SetKeyframePolicy( r3RecPlayer* player, size_t budgetBytes,
										   int minIntervalFrames );

/// @return the keyframe memory budget in bytes
R3_API size_t r3RecPlayer_GetKeyframeBudget( const r3RecPlayer* player );

/// @return the finest keyframe spacing in frames
R3_API int r3RecPlayer_GetKeyframeMinInterval( const r3RecPlayer* player );

/// @return the current keyframe spacing in frames; starts at the min interval and doubles as the
/// ring evicts to stay under budget, so it reflects the effective backward-seek granularity now
R3_API int r3RecPlayer_GetKeyframeInterval( const r3RecPlayer* player );

/// @return the memory currently held by keyframe snapshots, in bytes
R3_API size_t r3RecPlayer_GetKeyframeBytes( const r3RecPlayer* player );

/// @return the number of bodies tracked in creation order (including holes for destroyed bodies)
R3_API int r3RecPlayer_GetBodyCount( const r3RecPlayer* player );

/// Resolve a creation ordinal to the live body id at the current frame.
/// @return the body id, or a null id if that ordinal is out of range or its body is destroyed
R3_API r3BodyId r3RecPlayer_GetBodyId( const r3RecPlayer* player, int index );

/// Wire host debug-shape callbacks into the player's replay world so a renderer can build
/// per-shape draw resources (the 3D sample needs this or the replay world draws nothing).
/// Rebuilds the current world under the new callbacks and rewinds to frame 0, so call it
/// once right after r3CreatePlayer and re-read the world id afterward. The callbacks
/// persist across Restart and backward seeks, which recreate the world internally.
/// @param player the player to configure
/// @param createDebugShape called when a replayed shape is added; returns a user draw handle
/// @param destroyDebugShape called when a replayed shape is removed; may be NULL
/// @param context user context passed to both callbacks
R3_API void r3RecPlayer_SetDebugShapeCallbacks( r3RecPlayer* player,
												r3CreateDebugShapeCallback* createDebugShape,
												r3DestroyDebugShapeCallback* destroyDebugShape,
												void* context );

/// Draw the spatial queries recorded during the most recently replayed frame, layered on top of the
/// world. Call after r3World_Draw. NULL draw function pointers are skipped.
/// @param player a valid player handle
/// @param draw debug draw callbacks
/// @param queryIndex index of the frame query to draw, or -1 to draw all of them
/// @param selectedIndex index of the query to emphasize (reserved color plus a label), or -1 for
/// none
R3_API void r3RecPlayer_DrawFrameQueries( r3RecPlayer* player, r3DebugDraw* draw, int queryIndex,
										  int selectedIndex );

/// The kind of a recorded spatial query, matching the public query and cast functions.
typedef enum r3RecQueryType
{
	r3_recQueryOverlapAABB,
	r3_recQueryOverlapShape,
	r3_recQueryCastRay,
	r3_recQueryCastShape,
	r3_recQueryCastRayClosest,
	r3_recQueryCastMover,
	r3_recQueryCollideMover,
} r3RecQueryType;

/// A spatial query recorded during a replayed frame, exposed for inspection.
typedef struct r3RecQueryInfo
{
	r3RecQueryType type;
	r3QueryFilter filter;
	r3AABB aabb;		// world-space bounds of the query, swept for casts
	r3Pos origin;		// query origin (zero for overlap AABB)
	r3Vec3 translation; // ray and cast translation
	int hitCount;		// number of recorded results
	uint64_t key;		// identity key, the hash of (id, name), 0 if untagged
	uint64_t id;		// query id, 0 if none
	const char* name;	// query label, NULL if none
} r3RecQueryInfo;

/// One result of a recorded spatial query.
typedef struct r3RecQueryHit
{
	r3ShapeId shape;
	r3Pos point;
	r3Vec3 normal;
	float fraction;
} r3RecQueryHit;

/// @return the number of spatial queries recorded for the most recently replayed frame
R3_API int r3RecPlayer_GetFrameQueryCount( const r3RecPlayer* player );

/// Get a recorded query from the most recently replayed frame by index.
R3_API r3RecQueryInfo r3RecPlayer_GetFrameQuery( const r3RecPlayer* player, int index );

/// Get one result of a recorded query from the most recently replayed frame.
R3_API r3RecQueryHit r3RecPlayer_GetFrameQueryHit( const r3RecPlayer* player, int queryIndex,
												   int hitIndex );

/**@}*/ // recording

/** @} */ // world

/**
 * @defgroup body Body
 * This is the body API.
 * @{
 */

/// Create a rigid body given a definition. No reference to the definition is retained. So you can
/// create the definition on the stack and pass it as a pointer.
/// @code{.c}
/// r3BodyDef bodyDef = r3DefaultBodyDef();
/// r3BodyId myBodyId = r3CreateBody(myWorldId, &bodyDef);
/// @endcode
/// @warning This function is locked during callbacks.
R3_API r3BodyId r3CreateBody( r3WorldId worldId, const r3BodyDef* def );

/// Destroy a rigid body given an id. This destroys all shapes and joints attached to the body.
/// Do not keep references to the associated shapes and joints.
R3_API void r3DestroyBody( r3BodyId bodyId );

/// Body identifier validation. A valid body exists in a world and is non-null.
/// This can be used to detect orphaned ids. Provides validation for up to 64K allocations.
R3_API bool r3Body_IsValid( r3BodyId id );

/// Get the body type: static, kinematic, or dynamic
R3_API r3BodyType r3Body_GetType( r3BodyId bodyId );

/// Change the body type. This is an expensive operation. This automatically updates the mass
/// properties regardless of the automatic mass setting.
R3_API void r3Body_SetType( r3BodyId bodyId, r3BodyType type );

/// Set the body name.
R3_API void r3Body_SetName( r3BodyId bodyId, const char* name );

/// Get the body name. Returns an empty string if the name isn't set.
R3_API const char* r3Body_GetName( r3BodyId bodyId );

/// Set the user data for a body
R3_API void r3Body_SetUserData( r3BodyId bodyId, void* userData );

/// Get the user data stored in a body
R3_API void* r3Body_GetUserData( r3BodyId bodyId );

/// Get the world position of a body. This is the location of the body origin.
R3_API r3Pos r3Body_GetPosition( r3BodyId bodyId );

/// Get the world rotation of a body as a quaternion
R3_API r3Quat r3Body_GetRotation( r3BodyId bodyId );

/// Get the world transform of a body.
R3_API r3WorldTransform r3Body_GetTransform( r3BodyId bodyId );

/// Get the lab-time affine transform. In special relativity mode with contraction enabled this
/// includes Lorentz contraction of the body's rest shape for use by rendering or custom queries.
/// Built-in ray casts and convex shape queries use the same contraction on supported targets.
R3_API r3AffineTransform r3Body_GetAffineTransform( r3BodyId bodyId );

/// Set the world transform of a body. This acts as a teleport and is fairly expensive.
/// @note Generally you should create a body with the intended transform.
/// @see r3BodyDef::position and r3BodyDef::rotation.
R3_API void r3Body_SetTransform( r3BodyId bodyId, r3Pos position, r3Quat rotation );

/// Get a local point on a body given a world point.
R3_API r3Vec3 r3Body_GetLocalPoint( r3BodyId bodyId, r3Pos worldPoint );

/// Get a world point on a body given a local point.
R3_API r3Pos r3Body_GetWorldPoint( r3BodyId bodyId, r3Vec3 localPoint );

/// Get a local vector on a body given a world vector.
R3_API r3Vec3 r3Body_GetLocalVector( r3BodyId bodyId, r3Vec3 worldVector );

/// Get a world vector on a body given a local vector.
R3_API r3Vec3 r3Body_GetWorldVector( r3BodyId bodyId, r3Vec3 localVector );

/// Get the linear velocity of a body's center of mass. Usually in meters per second.
/// In special relativity mode use r3Body_GetSpeed or r3Body_GetGamma for measurements near c.
R3_API r3Vec3 r3Body_GetLinearVelocity( r3BodyId bodyId );

/// Get the angular velocity of a body in radians per second.
/// In special relativity mode, dynamic body spin uses proper time and the pure-boost rest-frame
/// axes.
R3_API r3Vec3 r3Body_GetAngularVelocity( r3BodyId bodyId );

/// Set the linear velocity of a body at the center of mass. Usually in meters per second.
/// In special relativity mode the requested velocity is subject to the world's speed limits.
R3_API void r3Body_SetLinearVelocity( r3BodyId bodyId, r3Vec3 linearVelocity );

/// Set the angular velocity of a body in radians per second.
/// In special relativity mode, dynamic body spin uses proper time and the pure-boost rest-frame
/// axes.
R3_API void r3Body_SetAngularVelocity( r3BodyId bodyId, r3Vec3 angularVelocity );

/// Set the velocity to reach the given transform after a given time step.
/// The result will be close but maybe not exact. This is meant for kinematic bodies.
/// The target is not applied if the velocity would be below the sleep threshold.
/// This will optionally wake the body if asleep, but only if the movement is significant.
/// In special relativity mode speed limits can prevent the body from reaching the target.
R3_API void r3Body_SetTargetTransform( r3BodyId bodyId, r3WorldTransform target, float timeStep,
									   bool wake );

/// Get the linear velocity of a local point attached to a body. Usually in meters per second.
/// In special relativity mode, point velocity holds the instantaneous boost fixed.
R3_API r3Vec3 r3Body_GetLocalPointVelocity( r3BodyId bodyId, r3Vec3 localPoint );

/// Get the linear velocity of a world point attached to a body. Usually in meters per second.
/// In special relativity mode, give the point on the equal-lab-time slice.
/// The point velocity holds the instantaneous boost fixed.
R3_API r3Vec3 r3Body_GetWorldPointVelocity( r3BodyId bodyId, r3Pos worldPoint );

/// Apply a force at a world point. If the force is not applied at the center of mass,
/// it will generate a torque and affect the angular velocity. This optionally wakes up the body.
/// The force is ignored if the body is not awake.
/// In special relativity mode, the spin contribution uses the boost at application.
/// @param bodyId The body id
/// @param force The lab-frame three-force vector, usually in newtons (N)
/// @param point The world position of the point of application
/// @param wake Option to wake up the body
R3_API void r3Body_ApplyForce( r3BodyId bodyId, r3Vec3 force, r3Pos point, bool wake );

/// Apply a force to the center of mass. This optionally wakes up the body.
/// The force is ignored if the body is not awake.
/// @param bodyId The body id
/// @param force The lab-frame three-force vector, usually in newtons (N).
/// @param wake also wake up the body
R3_API void r3Body_ApplyForceToCenter( r3BodyId bodyId, r3Vec3 force, bool wake );

/// Apply a torque. This affects the angular velocity without affecting the linear velocity.
/// This optionally wakes the body. The torque is ignored if the body is not awake.
/// @param bodyId The body id
/// @param torque the world torque vector, usually in N*m.
/// @param wake also wake up the body
R3_API void r3Body_ApplyTorque( r3BodyId bodyId, r3Vec3 torque, bool wake );

/// Apply an impulse at a point. This immediately modifies the velocity.
/// It also modifies the angular velocity if the point of application
/// is not at the center of mass. This optionally wakes the body.
/// The impulse is ignored if the body is not awake.
/// In special relativity mode, the spin contribution uses the incoming boost.
/// @param bodyId The body id
/// @param impulse The change in lab-frame three-momentum, usually in N*s or kg*m/s.
/// @param point the world position of the point of application.
/// @param wake also wake up the body
/// @warning This should be used for one-shot impulses. If you need a steady force,
/// use a force instead, which will work better with the sub-stepping solver.
R3_API void r3Body_ApplyLinearImpulse( r3BodyId bodyId, r3Vec3 impulse, r3Pos point, bool wake );

/// Apply an impulse to the center of mass. This immediately modifies the velocity.
/// The impulse is ignored if the body is not awake. This optionally wakes the body.
/// @param bodyId The body id
/// @param impulse The change in lab-frame three-momentum, usually in N*s or kg*m/s.
/// @param wake also wake up the body
/// @warning This should be used for one-shot impulses. If you need a steady force,
/// use a force instead, which will work better with the sub-stepping solver.
R3_API void r3Body_ApplyLinearImpulseToCenter( r3BodyId bodyId, r3Vec3 impulse, bool wake );

/// Apply an angular impulse in world space. The impulse is ignored if the body is not awake.
/// This optionally wakes the body.
/// @param bodyId The body id
/// @param impulse the world angular impulse vector, usually in units of kg*m*m/s
/// @param wake also wake up the body
/// @warning This should be used for one-shot impulses. If you need a steady torque,
/// use a torque instead, which will work better with the sub-stepping solver.
R3_API void r3Body_ApplyAngularImpulse( r3BodyId bodyId, r3Vec3 impulse, bool wake );

/// Get the rest mass of the body, usually in kilograms. This is the same value returned by
/// r3Body_GetMass.
R3_API float r3Body_GetRestMass( r3BodyId bodyId );

/// Get the mass of the body, usually in kilograms. In special relativity mode this is the
/// rest mass, including stored internal energy divided by the squared speed of light.
R3_API float r3Body_GetMass( r3BodyId bodyId );

/// Get the relativistic mass gamma * restMass. Returns the rest mass when relativity is off.
R3_API double r3Body_GetRelativisticMass( r3BodyId bodyId );

/// Get the translational Lorentz factor, including for prescribed motion. Returns 1 in classical
/// mode.
R3_API double r3Body_GetGamma( r3BodyId bodyId );

/// Get the lab-frame speed of the body's center of mass. Usually in meters per second.
R3_API double r3Body_GetSpeed( r3BodyId bodyId );

/// Get the lab-frame linear momentum as a float vector. Usually in kg*m/s.
R3_API r3Vec3 r3Body_GetMomentum( r3BodyId bodyId );

/// Get the lab-frame translational energy, including rest energy in special relativity mode.
R3_API double r3Body_GetTotalEnergy( r3BodyId bodyId );

/// Get the lab-frame translational kinetic energy.
R3_API double r3Body_GetKineticEnergy( r3BodyId bodyId );

/// Get the mass-shell and spin-inclusive energy diagnostics for a body. For bodies without
/// dynamic mass, only the stored internal energy is reported.
R3_API r3BodyEnergyBreakdown r3Body_GetEnergyBreakdown( r3BodyId bodyId );

/// Get spin-inclusive lab energy and canonical spatial momentum in double precision.
/// Returns zero outside special relativity mode and for bodies without dynamic mass.
R3_API r3EnergyMomentumV1 r3Body_GetEnergyMomentumV1( r3BodyId bodyId );

/// Get the translational rapidity magnitude. Returns 0 in classical mode.
R3_API double r3Body_GetRapidity( r3BodyId bodyId );

/// Get the translational proper time accumulated while enabled in special relativity mode.
/// Static and sleeping bodies accumulate lab time. Disabled bodies pause their clocks.
R3_API double r3Body_GetProperTime( r3BodyId bodyId );

/// Get the internal energy tracked for dissipative interactions.
R3_API double r3Body_GetInternalEnergy( r3BodyId bodyId );

/// Set nonnegative finite rest-frame internal energy. In special relativity mode this edits
/// the mass shell of a massive dynamic body at fixed velocity.
/// An edit outside the representable mass, momentum, or inertia range is ignored.
R3_API void r3Body_SetInternalEnergy( r3BodyId bodyId, double internalEnergy );

/// Get the rotational inertia of the body in local space, usually in kg*m^2. In special
/// relativity mode this is the rest-frame inertia.
R3_API r3Matrix3 r3Body_GetLocalRotationalInertia( r3BodyId bodyId );

/// Get the rest-frame rotational inertia of the body in local space, including stored heat.
R3_API r3Matrix3 r3Body_GetRestRotationalInertia( r3BodyId bodyId );

/// Get the inverse mass of the body, usually in 1/kilograms
R3_API float r3Body_GetInverseMass( r3BodyId bodyId );

/// Get the inverse rotational inertia of the body in world space, usually in 1/kg*m^2
R3_API r3Matrix3 r3Body_GetWorldInverseRotationalInertia( r3BodyId bodyId );

/// Get the center of mass position of the body in local space
R3_API r3Vec3 r3Body_GetLocalCenter( r3BodyId bodyId );

/// Get the center of mass position of the body in world space
R3_API r3Pos r3Body_GetWorldCenter( r3BodyId bodyId );

/// Override the body's heat-free mass properties. Normally this is computed automatically using the
/// shape geometry and density. This information is lost if a shape is added or removed or if the
/// body type changes.
R3_API void r3Body_SetMassData( r3BodyId bodyId, r3MassData massData );

/// Get the body's mass data before including stored heat.
R3_API r3MassData r3Body_GetMassData( r3BodyId bodyId );

/// This updates the mass properties to the sum of the mass properties of the shapes.
/// This normally does not need to be called unless you called SetMassData to override
/// the mass and you later want to reset the mass.
/// You may also use this when automatic mass computation has been disabled.
/// You should call this regardless of body type.
R3_API void r3Body_ApplyMassFromShapes( r3BodyId bodyId );

/// Adjust the linear damping. Normally this is set in r3BodyDef before creation.
R3_API void r3Body_SetLinearDamping( r3BodyId bodyId, float linearDamping );

/// Get the current linear damping.
R3_API float r3Body_GetLinearDamping( r3BodyId bodyId );

/// Adjust the angular damping. Normally this is set in r3BodyDef before creation.
R3_API void r3Body_SetAngularDamping( r3BodyId bodyId, float angularDamping );

/// Get the current angular damping.
R3_API float r3Body_GetAngularDamping( r3BodyId bodyId );

/// Adjust the gravity scale. Normally this is set in r3BodyDef before creation.
/// @see r3BodyDef::gravityScale
R3_API void r3Body_SetGravityScale( r3BodyId bodyId, float gravityScale );

/// Get the current gravity scale
R3_API float r3Body_GetGravityScale( r3BodyId bodyId );

/// @return true if this body is awake
R3_API bool r3Body_IsAwake( r3BodyId bodyId );

/// Wake a body from sleep. This wakes the entire island the body is touching.
/// @warning Putting a body to sleep will put the entire island of bodies touching this body to
/// sleep, which can be expensive and possibly unintuitive.
R3_API void r3Body_SetAwake( r3BodyId bodyId, bool awake );

/// Enable or disable sleeping for this body. If sleeping is disabled the body will wake.
R3_API void r3Body_EnableSleep( r3BodyId bodyId, bool enableSleep );

/// Returns true if sleeping is enabled for this body
R3_API bool r3Body_IsSleepEnabled( r3BodyId bodyId );

/// Set the sleep threshold, usually in meters per second
R3_API void r3Body_SetSleepThreshold( r3BodyId bodyId, float sleepThreshold );

/// Get the sleep threshold, usually in meters per second.
R3_API float r3Body_GetSleepThreshold( r3BodyId bodyId );

/// Set the continuous collision safety factor. Smaller is safer but can lead to hitching.
/// Recommended range [0.01, 0.5]. Non-dimensional.
R3_API void r3Body_SetSafetyFactor( r3BodyId bodyId, float safetyFactor );

/// Get the continuous collision safety factor. Non-dimensional.
R3_API float r3Body_GetSafetyFactor( r3BodyId bodyId );

/// Returns true if this body is enabled
R3_API bool r3Body_IsEnabled( r3BodyId bodyId );

/// Disable a body by removing it completely from the simulation. This is expensive.
R3_API void r3Body_Disable( r3BodyId bodyId );

/// Enable a body by adding it to the simulation. This is expensive.
R3_API void r3Body_Enable( r3BodyId bodyId );

/// Set the motion locks on this body.
R3_API void r3Body_SetMotionLocks( r3BodyId bodyId, r3MotionLocks locks );

/// Get the motion locks for this body.
R3_API r3MotionLocks r3Body_GetMotionLocks( r3BodyId bodyId );

/// Set this body to be a bullet. A bullet does continuous collision detection
/// against dynamic bodies (but not other bullets).
R3_API void r3Body_SetBullet( r3BodyId bodyId, bool flag );

/// Is this body a bullet?
R3_API bool r3Body_IsBullet( r3BodyId bodyId );

/// Allow this body to rotate fast. Useful for axially symmetric bodies, such as vehicle wheels.
/// Normally rotation speed is clamped to improve CCD. However, this clamping is unnecessary for
/// bodies that only rotate fast around an axis of symmetry.
R3_API void r3Body_AllowFastRotation( r3BodyId bodyId, bool flag );

/// Is this body allowed to rotate fast?
R3_API bool r3Body_IsFastRotationAllowed( r3BodyId bodyId );

/// Enable or disable contact recycling for this body. Contact recycling is a performance
/// optimization that reuses contact manifolds when bodies move slightly. Disabling it can avoid
/// ghost collisions on characters at the cost of higher per-step work. Existing contacts retain
/// their prior setting; only contacts created after this call see the new value.
/// @see r3BodyDef::enableContactRecycling
R3_API void r3Body_EnableContactRecycling( r3BodyId bodyId, bool flag );

/// Is contact recycling enabled on this body?
R3_API bool r3Body_IsContactRecyclingEnabled( r3BodyId bodyId );

/// Enable/disable hit events on all shapes
/// @see r3ShapeDef::enableHitEvents
R3_API void r3Body_EnableHitEvents( r3BodyId bodyId, bool flag );

/// Get the world that owns this body
R3_API r3WorldId r3Body_GetWorld( r3BodyId bodyId );

/// Get the number of shapes on this body
R3_API int r3Body_GetShapeCount( r3BodyId bodyId );

/// Get the shape ids for all shapes on this body, up to the provided capacity.
/// @returns the number of shape ids stored in the user array
R3_API int r3Body_GetShapes( r3BodyId bodyId, r3ShapeId* shapeArray, int capacity );

/// Get the number of joints on this body
R3_API int r3Body_GetJointCount( r3BodyId bodyId );

/// Get the joint ids for all joints on this body, up to the provided capacity
/// @returns the number of joint ids stored in the user array
R3_API int r3Body_GetJoints( r3BodyId bodyId, r3JointId* jointArray, int capacity );

/// Get the maximum capacity required for retrieving all the touching contacts on a body
R3_API int r3Body_GetContactCapacity( r3BodyId bodyId );

/// Get the touching contact data for a body
R3_API int r3Body_GetContactData( r3BodyId bodyId, r3ContactData* contactData, int capacity );

/// Get the current world AABB that contains all the attached shapes. Note that this may not
/// encompass the body origin. If there are no shapes attached then the returned AABB is empty and
/// centered on the body origin.
R3_API r3AABB r3Body_ComputeAABB( r3BodyId bodyId );

/// The minimum distance from any shape to the shape centroid.
R3_API float r3Body_GetMinExtent( r3BodyId bodyId );

/// The maximum extent vector from any point on the body shapes to the center of mass.
R3_API r3Vec3 r3Body_GetMaxExtent( r3BodyId bodyId );

/// The maximum extent vector from any point on the body shapes to the body origin. Conservative.
R3_API r3Vec3 r3Body_GetMaxExtentOrigin( r3BodyId bodyId );

/// Get the closest point and distance to the body's convex shape cores in world coordinates.
/// In special relativity mode, moving cores use the body's current lab-time contraction.
R3_API float r3Body_GetClosestPoint( r3BodyId bodyId, r3Vec3* result, r3Vec3 target );

/// Cast a ray at a specific body using a specified body transform.
/// Ignores back-side collision on meshes and height-fields.
/// For a moving SR body, the supplied pose uses the body's current lab contraction.
R3_API r3BodyCastResult r3Body_CastRay( r3BodyId bodyId, r3Pos origin, r3Vec3 translation,
										r3QueryFilter filter, float maxFraction,
										r3WorldTransform bodyTransform );

/// Cast a shape at a specific body using a specified body transform.
/// Ignores back-side collision on meshes and height-fields.
/// For a moving SR body, the supplied pose uses the body's current lab-time contraction.
R3_API r3BodyCastResult r3Body_CastShape( r3BodyId bodyId, r3Pos origin, const r3ShapeProxy* proxy,
										  r3Vec3 translation, r3QueryFilter filter,
										  float maxFraction, bool canEncroach,
										  r3WorldTransform bodyTransform );

/// Overlap a shape with a specific body using a specified body transform.
/// For a moving SR body, the supplied pose uses the body's current lab-time contraction.
R3_API bool r3Body_OverlapShape( r3BodyId bodyId, r3Pos origin, const r3ShapeProxy* proxy,
								 r3QueryFilter filter, r3WorldTransform bodyTransform );

/// Collide a character mover with a specific body using a specified body transform.
/// Only considers convex shapes on the body.
R3_API int r3Body_CollideMover( r3BodyId bodyId, r3BodyPlaneResult* bodyPlanes, int planeCapacity,
								r3Pos origin, const r3Capsule* mover, r3QueryFilter filter,
								r3WorldTransform bodyTransform );

/// Perform a time of impact between a character mover and a body using specified sweep transforms.
/// Initial overlap of any shape on the body is ignored. A non-overlapped shape can still be hit.
/// Only considers convex shapes on the body.
R3_API r3BodyTOIResult r3Body_TimeOfImpactMover( r3BodyId bodyId, r3Pos origin,
												 const r3Capsule* mover, r3Vec3 moverTranslation,
												 r3QueryFilter filter,
												 r3WorldTransform bodyTransform1,
												 r3WorldTransform bodyTransform2 );

/** @} */ // body

/**
 * @defgroup shape Shape
 * Functions to create, destroy, and access.
 * Shapes bind raw geometry to bodies and hold material properties including friction and
 * restitution. You may add multiple shapes to a single body. There are no hard limits on shape
 * count per body.
 *
 * When you create a shape on a body the center of mass moves. This can lead to the body linear
 * velocity changing if the angular velocity is non-zero.
 * @{
 */

/// Create a circle shape and attach it to a body. The shape definition and geometry are fully
/// cloned. Contacts are not created until the next time step.
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateSphereShape( r3BodyId bodyId, const r3ShapeDef* def,
									  const r3Sphere* sphere );

/// Create a capsule shape and attach it to a body. The shape definition and geometry are fully
/// cloned. Contacts are not created until the next time step.
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateCapsuleShape( r3BodyId bodyId, const r3ShapeDef* def,
									   const r3Capsule* capsule );

/// Create a convex hull shape and attach it to a body. The shape definition is fully cloned.
/// Contacts are not created until the next time step.
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateHullShape( r3BodyId bodyId, const r3ShapeDef* def,
									const r3HullData* hull );

/// Create a convex hull shape and attach it to a body. The hull is cloned then transformed with
/// scale applied first. Use this for non-uniform or mirrored scale or a baked local transform. The
/// baked result is shared through the world hull database. The shape definition and geometry are
/// fully cloned. Contacts are not created until the next time step.
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateTransformedHullShape( r3BodyId bodyId, const r3ShapeDef* def,
											   const r3HullData* hull, r3Transform transform,
											   r3Vec3 scale );

/// Create a mesh hull shape and attach it to a body. The shape definition is fully cloned but the
/// mesh is not. Contacts are not created until the next time step. Mesh collision only creates
/// contacts on static bodies.
/// @warning this holds reference to the input mesh data which must remain valid for the lifetime of
/// this shape
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateMeshShape( r3BodyId bodyId, const r3ShapeDef* def, const r3MeshData* mesh,
									r3Vec3 scale );

/// Create a height-field shape and attach it to a body. The shape definition is fully cloned but
/// the height field is not. Contacts are not created until the next time step. Height field is only
/// allowed on static bodies.
/// @warning this holds reference to the input height field which must remain valid for the lifetime
/// of this shape
/// @return the shape id for accessing the shape
R3_API r3ShapeId r3CreateHeightFieldShape( r3BodyId bodyId, const r3ShapeDef* def,
										   const r3HeightFieldData* heightField );

/// Baked compound shapes are only allowed on static bodies.
/// Note: runtime compounds are achieved by adding multiple shapes to a body.
/// Runtime compounds can be dynamic and/or kinematic.
R3_API r3ShapeId r3CreateBakedCompoundShape( r3BodyId bodyId, r3ShapeDef* def,
											 const r3CompoundData* compound );

/// Destroy a shape. You may defer the body mass update which can improve performance if several
/// shapes on a
///	body are destroyed at once.
///	@see r3Body_ApplyMassFromShapes
R3_API void r3DestroyShape( r3ShapeId shapeId, bool updateBodyMass );

/// Shape identifier validation. Provides validation for up to 64K allocations.
R3_API bool r3Shape_IsValid( r3ShapeId id );

/// Get the type of a shape
R3_API r3ShapeType r3Shape_GetType( r3ShapeId shapeId );

/// Get the id of the body that a shape is attached to
R3_API r3BodyId r3Shape_GetBody( r3ShapeId shapeId );

/// Get the world that owns this shape
R3_API r3WorldId r3Shape_GetWorld( r3ShapeId shapeId );

/// Returns true if the shape is a sensor
R3_API bool r3Shape_IsSensor( r3ShapeId shapeId );

/// Set the shape name.
R3_API void r3Shape_SetName( r3ShapeId shapeId, const char* name );

/// Get the shape name. Returns an empty string if the name isn't set.
R3_API const char* r3Shape_GetName( r3ShapeId shapeId );

/// Set the user data for a shape
R3_API void r3Shape_SetUserData( r3ShapeId shapeId, void* userData );

/// Get the user data for a shape. This is useful when you get a shape id
/// from an event or query.
R3_API void* r3Shape_GetUserData( r3ShapeId shapeId );

/// Set the mass density of a shape, usually in kg/m^3.
/// This will optionally update the mass properties on the parent body.
/// @see r3ShapeDef::density, r3Body_ApplyMassFromShapes
R3_API void r3Shape_SetDensity( r3ShapeId shapeId, float density, bool updateBodyMass );

/// Get the density of a shape, usually in kg/m^3
R3_API float r3Shape_GetDensity( r3ShapeId shapeId );

/// Set the friction on a shape
R3_API void r3Shape_SetFriction( r3ShapeId shapeId, float friction );

/// Get the friction of a shape
R3_API float r3Shape_GetFriction( r3ShapeId shapeId );

/// Set the shape restitution (bounciness)
R3_API void r3Shape_SetRestitution( r3ShapeId shapeId, float restitution );

/// Get the shape restitution
R3_API float r3Shape_GetRestitution( r3ShapeId shapeId );

/// Set the shape base surface material. Does not change per triangle materials.
R3_API void r3Shape_SetSurfaceMaterial( r3ShapeId shapeId, r3SurfaceMaterial surfaceMaterial );

/// Get the base shape surface material.
R3_API r3SurfaceMaterial r3Shape_GetSurfaceMaterial( r3ShapeId shapeId );

/// Get the number of mesh surface materials.
R3_API int r3Shape_GetMeshMaterialCount( r3ShapeId shapeId );

/// Set a surface material for a mesh shape.
R3_API void r3Shape_SetMeshMaterial( r3ShapeId shapeId, r3SurfaceMaterial surfaceMaterial,
									 int index );

/// Get a surface material for a mesh shape
R3_API r3SurfaceMaterial r3Shape_GetMeshSurfaceMaterial( r3ShapeId shapeId, int index );

/// Get the shape filter
R3_API r3Filter r3Shape_GetFilter( r3ShapeId shapeId );

/// Set the current filter. This is almost as expensive as recreating the shape.
/// @see r3ShapeDef::filter
/// @param shapeId the shape
/// @param filter the new filter
/// @param invokeContacts if true then the shape will have all contacts recomputed the next time
/// step (expensive)
R3_API void r3Shape_SetFilter( r3ShapeId shapeId, r3Filter filter, bool invokeContacts );

/// Enable sensor events for this shape. Only applies to kinematic and dynamic bodies. Ignored for
/// sensors.
/// @see r3ShapeDef::isSensor
R3_API void r3Shape_EnableSensorEvents( r3ShapeId shapeId, bool flag );

/// Returns true if sensor events are enabled
R3_API bool r3Shape_AreSensorEventsEnabled( r3ShapeId shapeId );

/// Enable contact events for this shape. Only applies to kinematic and dynamic bodies. Ignored for
/// sensors.
/// @see r3ShapeDef::enableContactEvents
R3_API void r3Shape_EnableContactEvents( r3ShapeId shapeId, bool flag );

/// Returns true if contact events are enabled
R3_API bool r3Shape_AreContactEventsEnabled( r3ShapeId shapeId );

/// Enable pre-solve contact events for this shape. Only applies to dynamic bodies. These are
/// expensive and must be carefully handled due to multithreading. Ignored for sensors.
/// @see r3PreSolveFcn
R3_API void r3Shape_EnablePreSolveEvents( r3ShapeId shapeId, bool flag );

/// Returns true if pre-solve events are enabled
R3_API bool r3Shape_ArePreSolveEventsEnabled( r3ShapeId shapeId );

/// Enable contact hit events for this shape. Ignored for sensors.
/// @see r3WorldDef.hitEventThreshold
R3_API void r3Shape_EnableHitEvents( r3ShapeId shapeId, bool flag );

/// Returns true if hit events are enabled
R3_API bool r3Shape_AreHitEventsEnabled( r3ShapeId shapeId );

/// Ray cast a shape directly. The ray runs from origin to origin + translation and the hit point
/// comes back as a world position, so the cast stays precise far from the world origin.
/// In special relativity mode, uses the current lab-time contraction of moving convex shapes.
R3_API r3WorldCastOutput r3Shape_RayCast( r3ShapeId shapeId, r3Pos origin, r3Vec3 translation );

/// Get a copy of the shape's sphere. Asserts the type is correct.
R3_API r3Sphere r3Shape_GetSphere( r3ShapeId shapeId );

/// Get a copy of the shape's capsule. Asserts the type is correct.
R3_API r3Capsule r3Shape_GetCapsule( r3ShapeId shapeId );

/// Get the shape's convex hull. Asserts the type is correct.
R3_API const r3HullData* r3Shape_GetHull( r3ShapeId shapeId );

/// Get the shape's mesh. Asserts the type is correct.
R3_API r3Mesh r3Shape_GetMesh( r3ShapeId shapeId );

/// Get the shape's height field. Asserts the type is correct.
R3_API const r3HeightFieldData* r3Shape_GetHeightField( r3ShapeId shapeId );

/// Get the shape's compound. Asserts the type is correct.
R3_API const r3CompoundData* r3Shape_GetCompound( r3ShapeId shapeId );

/// Allows you to change a shape to be a sphere or update the current sphere.
/// This does not modify the mass properties.
/// @see r3Body_ApplyMassFromShapes
R3_API void r3Shape_SetSphere( r3ShapeId shapeId, const r3Sphere* sphere );

/// Allows you to change a shape to be a capsule or update the current capsule.
/// This does not modify the mass properties.
/// @see r3Body_ApplyMassFromShapes
R3_API void r3Shape_SetCapsule( r3ShapeId shapeId, const r3Capsule* capsule );

/// Allows you to change a shape to be a hull or update the current hull.
/// This does not modify the mass properties.
/// @see r3Body_ApplyMassFromShapes
R3_API void r3Shape_SetHull( r3ShapeId shapeId, const r3HullData* hull );

/// Allows you to change a shape to be a mesh or update the current mesh.
/// This does not modify the mass properties.
/// @see r3Body_ApplyMassFromShapes
R3_API void r3Shape_SetMesh( r3ShapeId shapeId, const r3MeshData* meshData, r3Vec3 scale );

/// Get the maximum capacity required for retrieving all the touching contacts on a shape
R3_API int r3Shape_GetContactCapacity( r3ShapeId shapeId );

/// Get the touching contact data for a shape. The provided shapeId will be either shapeIdA or
/// shapeIdB on the contact data.
/// @note ReBox3d uses speculative collision so some contact points may be separated.
/// @returns the number of elements filled in the provided array
/// @warning do not ignore the return value, it specifies the valid number of elements
R3_API int r3Shape_GetContactData( r3ShapeId shapeId, r3ContactData* contactData, int capacity );

/// Get the maximum capacity required for retrieving all the overlapped shapes on a sensor shape.
/// This returns 0 if the provided shape is not a sensor.
/// @param shapeId the id of a sensor shape
/// @returns the required capacity to get all the overlaps in r3Shape_GetSensorOverlaps
R3_API int r3Shape_GetSensorCapacity( r3ShapeId shapeId );

/// Get the overlap data for a sensor shape.
/// @param shapeId the id of a sensor shape
/// @param visitorIds a user allocated array that is filled with the overlapping shapes (visitors)
/// @param capacity the capacity of overlappedShapes
/// @returns the number of elements filled in the provided array
/// @warning do not ignore the return value, it specifies the valid number of elements
/// @warning overlaps may contain destroyed shapes so use r3Shape_IsValid to confirm each overlap
R3_API int r3Shape_GetSensorData( r3ShapeId shapeId, r3ShapeId* visitorIds, int capacity );

/// Get the current world AABB
R3_API r3AABB r3Shape_GetAABB( r3ShapeId shapeId );

/// Compute the mass data for a shape
R3_API r3MassData r3Shape_ComputeMassData( r3ShapeId shapeId );

/// Get the closest point on a shape to a target point. Target and result are in world space.
/// In special relativity mode, moving convex shapes use the body's current lab-time contraction.
R3_API r3Vec3 r3Shape_GetClosestPoint( r3ShapeId shapeId, r3Vec3 target );

/// Apply a wind force to the body for this shape using the density of air. This considers
/// the projected area of the shape in the wind direction. This also considers
/// the relative velocity of the shape.
/// This is a prescribed lab-frame load using the same aerodynamic formula in every rigid-body mode.
/// @param shapeId the shape id
/// @param wind the wind velocity in world space
/// @param drag the drag coefficient, the force that opposes the relative velocity
/// @param lift the lift coefficient, the force that is perpendicular to the relative velocity
/// @param maxSpeed the maximum relative speed. Speed cap is necessary for stability. Typically
/// 10m/s or less.
/// @param wake should this wake the body
R3_API void r3Shape_ApplyWind( r3ShapeId shapeId, r3Vec3 wind, float drag, float lift,
							   float maxSpeed, bool wake );

/** @} */ // shape

/**
 * @defgroup joint Joint
 * @brief Joints allow you to connect rigid bodies together while allowing various forms of relative
 * motions.
 * @{
 */

/// Destroy a joint
R3_API void r3DestroyJoint( r3JointId jointId, bool wakeAttached );

/// Joint identifier validation. Provides validation for up to 64K allocations.
R3_API bool r3Joint_IsValid( r3JointId id );

/// Get the joint type
R3_API r3JointType r3Joint_GetType( r3JointId jointId );

/// Get body A id on a joint
R3_API r3BodyId r3Joint_GetBodyA( r3JointId jointId );

/// Get body B id on a joint
R3_API r3BodyId r3Joint_GetBodyB( r3JointId jointId );

/// Get the world that owns this joint
R3_API r3WorldId r3Joint_GetWorld( r3JointId jointId );

/// Set the local frame on bodyA
R3_API void r3Joint_SetLocalFrameA( r3JointId jointId, r3Transform localFrame );

/// Get the local frame on bodyA
R3_API r3Transform r3Joint_GetLocalFrameA( r3JointId jointId );

/// Set the local frame on bodyB
R3_API void r3Joint_SetLocalFrameB( r3JointId jointId, r3Transform localFrame );

/// Get the local frame on bodyB
R3_API r3Transform r3Joint_GetLocalFrameB( r3JointId jointId );

/// Toggle collision between connected bodies
R3_API void r3Joint_SetCollideConnected( r3JointId jointId, bool shouldCollide );

/// Is collision allowed between connected bodies?
R3_API bool r3Joint_GetCollideConnected( r3JointId jointId );

/// Set the user data on a joint
R3_API void r3Joint_SetUserData( r3JointId jointId, void* userData );

/// Get the user data on a joint
R3_API void* r3Joint_GetUserData( r3JointId jointId );

/// Wake the bodies connect to this joint
R3_API void r3Joint_WakeBodies( r3JointId jointId );

/// Is the joint awake? If true then an attached body is awake.
R3_API bool r3Joint_IsAwake( r3JointId jointId );

/// Get the current constraint force for this joint
R3_API r3Vec3 r3Joint_GetConstraintForce( r3JointId jointId );

/// Get the current constraint torque for this joint
R3_API r3Vec3 r3Joint_GetConstraintTorque( r3JointId jointId );

/// Get the current linear separation error for this joint. Does not consider admissible movement.
/// Usually in meters.
R3_API float r3Joint_GetLinearSeparation( r3JointId jointId );

/// Get the current angular separation error for this joint. Does not consider admissible movement.
/// Usually in radians.
R3_API float r3Joint_GetAngularSeparation( r3JointId jointId );

/// Set the joint constraint tuning. Advanced feature.
/// @param jointId the joint
/// @param hertz the stiffness in Hertz (cycles per second)
/// @param dampingRatio the non-dimensional damping ratio (one for critical damping)
R3_API void r3Joint_SetConstraintTuning( r3JointId jointId, float hertz, float dampingRatio );

/// Get the joint constraint tuning. Advanced feature.
R3_API void r3Joint_GetConstraintTuning( r3JointId jointId, float* hertz, float* dampingRatio );

/// Set the force threshold for joint events (Newtons)
R3_API void r3Joint_SetForceThreshold( r3JointId jointId, float threshold );

/// Get the force threshold for joint events (Newtons)
R3_API float r3Joint_GetForceThreshold( r3JointId jointId );

/// Set the torque threshold for joint events (N-m)
R3_API void r3Joint_SetTorqueThreshold( r3JointId jointId, float threshold );

/// Get the torque threshold for joint events (N-m)
R3_API float r3Joint_GetTorqueThreshold( r3JointId jointId );

/**
 * @defgroup parallel_joint Parallel Joint
 * @brief Functions for the parallel joint.
 * @{
 */

/// Create a parallel joint
/// @see r3ParallelJointDef for details
R3_API r3JointId r3CreateParallelJoint( r3WorldId worldId, const r3ParallelJointDef* def );

/// Set the spring stiffness in Hertz
R3_API void r3ParallelJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Set the spring damping ratio, non-dimensional
R3_API void r3ParallelJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the spring Hertz
R3_API float r3ParallelJoint_GetSpringHertz( r3JointId jointId );

/// Get the spring damping ratio
R3_API float r3ParallelJoint_GetSpringDampingRatio( r3JointId jointId );

/// Set the maximum spring torque, usually in newton-meters
R3_API void r3ParallelJoint_SetMaxTorque( r3JointId jointId, float force );

/// Get the maximum spring torque, usually in newton-meters
R3_API float r3ParallelJoint_GetMaxTorque( r3JointId jointId );

/** @} */ // parallel_joint

/**
 * @defgroup distance_joint Distance Joint
 * @brief Functions for the distance joint.
 * @{
 */

/// Create a distance joint
/// @see r3DistanceJointDef for details
R3_API r3JointId r3CreateDistanceJoint( r3WorldId worldId, const r3DistanceJointDef* def );

/// Set the rest length of a distance joint
/// @param jointId The id for a distance joint
/// @param length The new distance joint length
R3_API void r3DistanceJoint_SetLength( r3JointId jointId, float length );

/// Get the rest length of a distance joint
R3_API float r3DistanceJoint_GetLength( r3JointId jointId );

/// Enable/disable the distance joint spring. When disabled the distance joint is rigid.
R3_API void r3DistanceJoint_EnableSpring( r3JointId jointId, bool enableSpring );

/// Is the distance joint spring enabled?
R3_API bool r3DistanceJoint_IsSpringEnabled( r3JointId jointId );

/// Set the force range for the spring.
R3_API void r3DistanceJoint_SetSpringForceRange( r3JointId jointId, float lowerForce,
												 float upperForce );

/// Get the force range for the spring.
R3_API void r3DistanceJoint_GetSpringForceRange( r3JointId jointId, float* lowerForce,
												 float* upperForce );

/// Set the spring stiffness in Hertz
R3_API void r3DistanceJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Set the spring damping ratio, non-dimensional
R3_API void r3DistanceJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the spring Hertz
R3_API float r3DistanceJoint_GetSpringHertz( r3JointId jointId );

/// Get the spring damping ratio
R3_API float r3DistanceJoint_GetSpringDampingRatio( r3JointId jointId );

/// Enable joint limit. The limit only works if the joint spring is enabled. Otherwise the joint is
/// rigid and the limit has no effect.
R3_API void r3DistanceJoint_EnableLimit( r3JointId jointId, bool enableLimit );

/// Is the distance joint limit enabled?
R3_API bool r3DistanceJoint_IsLimitEnabled( r3JointId jointId );

/// Set the minimum and maximum length parameters of a distance joint
R3_API void r3DistanceJoint_SetLengthRange( r3JointId jointId, float minLength, float maxLength );

/// Get the distance joint minimum length
R3_API float r3DistanceJoint_GetMinLength( r3JointId jointId );

/// Get the distance joint maximum length
R3_API float r3DistanceJoint_GetMaxLength( r3JointId jointId );

/// Get the current length of a distance joint
R3_API float r3DistanceJoint_GetCurrentLength( r3JointId jointId );

/// Enable/disable the distance joint motor
R3_API void r3DistanceJoint_EnableMotor( r3JointId jointId, bool enableMotor );

/// Is the distance joint motor enabled?
R3_API bool r3DistanceJoint_IsMotorEnabled( r3JointId jointId );

/// Set the distance joint motor speed, usually in meters per second
R3_API void r3DistanceJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed );

/// Get the distance joint motor speed, usually in meters per second
R3_API float r3DistanceJoint_GetMotorSpeed( r3JointId jointId );

/// Set the distance joint maximum motor force, usually in newtons
R3_API void r3DistanceJoint_SetMaxMotorForce( r3JointId jointId, float force );

/// Get the distance joint maximum motor force, usually in newtons
R3_API float r3DistanceJoint_GetMaxMotorForce( r3JointId jointId );

/// Get the distance joint current motor force, usually in newtons
R3_API float r3DistanceJoint_GetMotorForce( r3JointId jointId );

/** @} */ // distance_joint

/**
 * @defgroup motor_joint Motor Joint
 * @brief Functions for the motor joint.
 *
 * The motor joint is designed to control the movement of a body while still being
 * responsive to collisions. A spring controls the position and rotation. A velocity motor
 * can be used to control velocity and allows for friction in top-down games. Both types
 * of control can be combined. For example, you can have a spring with friction.
 * Position and velocity control have force and torque limits.
 * @{
 */

/// Create a motor joint
/// @see r3MotorJointDef for details
R3_API r3JointId r3CreateMotorJoint( r3WorldId worldId, const r3MotorJointDef* def );

/// Set the desired relative linear velocity in meters per second
R3_API void r3MotorJoint_SetLinearVelocity( r3JointId jointId, r3Vec3 velocity );

/// Get the desired relative linear velocity in meters per second
R3_API r3Vec3 r3MotorJoint_GetLinearVelocity( r3JointId jointId );

/// Set the desired relative angular velocity in radians per second
R3_API void r3MotorJoint_SetAngularVelocity( r3JointId jointId, r3Vec3 velocity );

/// Get the desired relative angular velocity in radians per second
R3_API r3Vec3 r3MotorJoint_GetAngularVelocity( r3JointId jointId );

/// Set the motor joint maximum force, usually in newtons
R3_API void r3MotorJoint_SetMaxVelocityForce( r3JointId jointId, float maxForce );

/// Get the motor joint maximum force, usually in newtons
R3_API float r3MotorJoint_GetMaxVelocityForce( r3JointId jointId );

/// Set the motor joint maximum torque, usually in newton-meters
R3_API void r3MotorJoint_SetMaxVelocityTorque( r3JointId jointId, float maxTorque );

/// Get the motor joint maximum torque, usually in newton-meters
R3_API float r3MotorJoint_GetMaxVelocityTorque( r3JointId jointId );

/// Set the spring linear hertz stiffness
R3_API void r3MotorJoint_SetLinearHertz( r3JointId jointId, float hertz );

/// Get the spring linear hertz stiffness
R3_API float r3MotorJoint_GetLinearHertz( r3JointId jointId );

/// Set the spring linear damping ratio. Use 1.0 for critical damping.
R3_API void r3MotorJoint_SetLinearDampingRatio( r3JointId jointId, float damping );

/// Get the spring linear damping ratio.
R3_API float r3MotorJoint_GetLinearDampingRatio( r3JointId jointId );

/// Set the spring angular hertz stiffness
R3_API void r3MotorJoint_SetAngularHertz( r3JointId jointId, float hertz );

/// Get the spring angular hertz stiffness
R3_API float r3MotorJoint_GetAngularHertz( r3JointId jointId );

/// Set the spring angular damping ratio. Use 1.0 for critical damping.
R3_API void r3MotorJoint_SetAngularDampingRatio( r3JointId jointId, float damping );

/// Get the spring angular damping ratio.
R3_API float r3MotorJoint_GetAngularDampingRatio( r3JointId jointId );

/// Set the maximum spring force in newtons.
R3_API void r3MotorJoint_SetMaxSpringForce( r3JointId jointId, float maxForce );

/// Get the maximum spring force in newtons.
R3_API float r3MotorJoint_GetMaxSpringForce( r3JointId jointId );

/// Set the maximum spring torque in newtons * meters
R3_API void r3MotorJoint_SetMaxSpringTorque( r3JointId jointId, float maxTorque );

/// Get the maximum spring torque in newtons * meters
R3_API float r3MotorJoint_GetMaxSpringTorque( r3JointId jointId );

/**@}*/ // motor_joint

/**
 * @defgroup mover_joint Mover Joint
 * @brief Functions for the mover joint.
 *
 * The mover joint is designed for a dynamic character mover.
 *
 * @warning Experimental. The mover joint may change in future versions.
 * @{
 */

/// Create a mover joint.
/// @see r3MoverJointDef for details
R3_API r3JointId r3CreateMoverJoint( r3WorldId worldId, const r3MoverJointDef* def );

/// Set the desired relative linear velocity, usually in meters per second.
R3_API void r3MoverJoint_SetLinearVelocity( r3JointId jointId, r3Vec3 velocity );

/// Get the desired relative linear velocity, usually in meters per second.
R3_API r3Vec3 r3MoverJoint_GetLinearVelocity( r3JointId jointId );

/// Set the joint maximum force, usually in newtons.
R3_API void r3MoverJoint_SetMaxVelocityForce( r3JointId jointId, float maxForce );

/// Get the joint maximum force, usually in newtons.
R3_API float r3MoverJoint_GetMaxVelocityForce( r3JointId jointId );

/**@}*/ // mover_joint

/**
 * @defgroup pogo_joint Pogo Joint
 * @brief Functions for the pogo joint. Used for dynamic character movers.
 *
 * @warning Experimental. The pogo joint may change in future versions.
 * @{
 */

/// Create a pogo joint
/// @see r3PogoJointDef for details
R3_API r3JointId r3CreatePogoJoint( r3WorldId worldId, const r3PogoJointDef* def );

/// Set the rest length of a pogo joint
/// @param jointId The id for a pogo joint
/// @param length The new pogo joint length
R3_API void r3PogoJoint_SetRestLength( r3JointId jointId, float length );

/// Get the rest length of a pogo joint
R3_API float r3PogoJoint_GetRestLength( r3JointId jointId );

/// Set the spring stiffness in Hertz
R3_API void r3PogoJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Get the spring Hertz
R3_API float r3PogoJoint_GetSpringHertz( r3JointId jointId );

/// Set the spring damping ratio, non-dimensional
R3_API void r3PogoJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the spring damping ratio
R3_API float r3PogoJoint_GetSpringDampingRatio( r3JointId jointId );

/// Set the max tension force, usually in Newtons.
R3_API void r3PogoJoint_SetMaxTensionForce( r3JointId jointId, float force );

/// Get the max tension force, usually in Newtons.
R3_API float r3PogoJoint_GetMaxTensionForce( r3JointId jointId );

/// Set the max compression force, usually in Newtons.
R3_API void r3PogoJoint_SetMaxCompressionForce( r3JointId jointId, float force );

/// Get the max compression force, usually in Newtons.
R3_API float r3PogoJoint_GetMaxCompressionForce( r3JointId jointId );

// Set the unit ground normal.
R3_API void r3PogoJoint_SetNormal( r3JointId jointId, r3Vec3 normal );

// Get the unit ground normal.
R3_API r3Vec3 r3PogoJoint_GetNormal( r3JointId jointId );

/// Get the current length of the pogo.
R3_API float r3PogoJoint_GetCurrentLength( r3JointId jointId );

/// Get the internal pogo velocity.
R3_API float r3PogoJoint_GetCurrentSpeed( r3JointId jointId );

/// Get the internal pogo impulse.
R3_API float r3PogoJoint_GetImpulse( r3JointId jointId );

/**@}*/ // pogo_joint

/**
 * @defgroup filter_joint Filter Joint
 * @brief Functions for the filter joint.
 *
 * The filter joint is used to disable collision between two bodies. As a side effect of being a
 * joint, it also keeps the two bodies in the same simulation island.
 * @{
 */

/// Create a filter joint.
/// @see r3FilterJointDef for details
R3_API r3JointId r3CreateFilterJoint( r3WorldId worldId, const r3FilterJointDef* def );

/**@}*/ // filter_joint

/**
 * @defgroup prismatic_joint Prismatic Joint
 * @brief A prismatic joint allows for translation along a single axis with no rotation.
 *
 * The prismatic joint is useful for things like pistons and moving platforms, where you want a body
 * to translate along an axis and have no rotation. Also called a *slider* joint.
 * @{
 */

/// Create a prismatic (slider) joint.
/// @see r3PrismaticJointDef for details
R3_API r3JointId r3CreatePrismaticJoint( r3WorldId worldId, const r3PrismaticJointDef* def );

/// Enable/disable the joint spring.
R3_API void r3PrismaticJoint_EnableSpring( r3JointId jointId, bool enableSpring );

/// Is the prismatic joint spring enabled or not?
R3_API bool r3PrismaticJoint_IsSpringEnabled( r3JointId jointId );

/// Set the prismatic joint stiffness in Hertz.
/// This should usually be less than a quarter of the simulation rate. For example, if the
/// simulation runs at 60Hz then the joint stiffness should be 15Hz or less.
R3_API void r3PrismaticJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Get the prismatic joint stiffness in Hertz
R3_API float r3PrismaticJoint_GetSpringHertz( r3JointId jointId );

/// Set the prismatic joint damping ratio (non-dimensional)
R3_API void r3PrismaticJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the prismatic spring damping ratio (non-dimensional)
R3_API float r3PrismaticJoint_GetSpringDampingRatio( r3JointId jointId );

/// Set the prismatic joint target translation. Usually in meters.
R3_API void r3PrismaticJoint_SetTargetTranslation( r3JointId jointId, float targetTranslation );

/// Get the prismatic joint target translation. Usually in meters.
R3_API float r3PrismaticJoint_GetTargetTranslation( r3JointId jointId );

/// Enable/disable a prismatic joint limit
R3_API void r3PrismaticJoint_EnableLimit( r3JointId jointId, bool enableLimit );

/// Is the prismatic joint limit enabled?
R3_API bool r3PrismaticJoint_IsLimitEnabled( r3JointId jointId );

/// Get the prismatic joint lower limit
R3_API float r3PrismaticJoint_GetLowerLimit( r3JointId jointId );

/// Get the prismatic joint upper limit
R3_API float r3PrismaticJoint_GetUpperLimit( r3JointId jointId );

/// Set the prismatic joint limits
R3_API void r3PrismaticJoint_SetLimits( r3JointId jointId, float lower, float upper );

/// Enable/disable a prismatic joint motor
R3_API void r3PrismaticJoint_EnableMotor( r3JointId jointId, bool enableMotor );

/// Is the prismatic joint motor enabled?
R3_API bool r3PrismaticJoint_IsMotorEnabled( r3JointId jointId );

/// Set the prismatic joint motor speed, usually in meters per second
R3_API void r3PrismaticJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed );

/// Get the prismatic joint motor speed, usually in meters per second
R3_API float r3PrismaticJoint_GetMotorSpeed( r3JointId jointId );

/// Set the prismatic joint maximum motor force, usually in newtons
R3_API void r3PrismaticJoint_SetMaxMotorForce( r3JointId jointId, float force );

/// Get the prismatic joint maximum motor force, usually in newtons
R3_API float r3PrismaticJoint_GetMaxMotorForce( r3JointId jointId );

/// Get the prismatic joint current motor force, usually in newtons
R3_API float r3PrismaticJoint_GetMotorForce( r3JointId jointId );

/// Get the current joint translation, usually in meters.
R3_API float r3PrismaticJoint_GetTranslation( r3JointId jointId );

/// Get the current joint translation speed, usually in meters per second.
R3_API float r3PrismaticJoint_GetSpeed( r3JointId jointId );

/**@}*/ // prismatic_joint

/**
 * @defgroup revolute_joint Revolute Joint
 * @brief A revolute joint allows for relative rotation about a single axis with no relative
 * translation.
 *
 * Also called a *hinge* or *pin* joint.
 * @{
 */

/// Create a revolute joint
/// @see r3RevoluteJointDef for details
R3_API r3JointId r3CreateRevoluteJoint( r3WorldId worldId, const r3RevoluteJointDef* def );

/// Enable/disable the revolute joint spring
R3_API void r3RevoluteJoint_EnableSpring( r3JointId jointId, bool enableSpring );

/// Is the revolute angular spring enabled?
R3_API bool r3RevoluteJoint_IsSpringEnabled( r3JointId jointId );

/// Set the revolute joint spring stiffness in Hertz
R3_API void r3RevoluteJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Get the revolute joint spring stiffness in Hertz
R3_API float r3RevoluteJoint_GetSpringHertz( r3JointId jointId );

/// Set the revolute joint spring damping ratio, non-dimensional
R3_API void r3RevoluteJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the revolute joint spring damping ratio, non-dimensional
R3_API float r3RevoluteJoint_GetSpringDampingRatio( r3JointId jointId );

/// Set the revolute joint target angle in radians
R3_API void r3RevoluteJoint_SetTargetAngle( r3JointId jointId, float targetRadians );

/// Get the revolute joint target angle in radians
R3_API float r3RevoluteJoint_GetTargetAngle( r3JointId jointId );

/// Get the revolute joint current angle in radians relative to the reference angle
/// @see r3RevoluteJointDef::referenceAngle
R3_API float r3RevoluteJoint_GetAngle( r3JointId jointId );

/// Enable/disable the revolute joint limit
R3_API void r3RevoluteJoint_EnableLimit( r3JointId jointId, bool enableLimit );

/// Is the revolute joint limit enabled?
R3_API bool r3RevoluteJoint_IsLimitEnabled( r3JointId jointId );

/// Get the revolute joint lower limit in radians
R3_API float r3RevoluteJoint_GetLowerLimit( r3JointId jointId );

/// Get the revolute joint upper limit in radians
R3_API float r3RevoluteJoint_GetUpperLimit( r3JointId jointId );

/// Set the revolute joint limits in radians
R3_API void r3RevoluteJoint_SetLimits( r3JointId jointId, float lowerLimitRadians,
									   float upperLimitRadians );

/// Enable/disable a revolute joint motor
R3_API void r3RevoluteJoint_EnableMotor( r3JointId jointId, bool enableMotor );

/// Is the revolute joint motor enabled?
R3_API bool r3RevoluteJoint_IsMotorEnabled( r3JointId jointId );

/// Set the revolute joint motor speed in radians per second
R3_API void r3RevoluteJoint_SetMotorSpeed( r3JointId jointId, float motorSpeed );

/// Get the revolute joint motor speed in radians per second
R3_API float r3RevoluteJoint_GetMotorSpeed( r3JointId jointId );

/// Get the revolute joint current motor torque, usually in newton-meters
R3_API float r3RevoluteJoint_GetMotorTorque( r3JointId jointId );

/// Set the revolute joint maximum motor torque, usually in newton-meters
R3_API void r3RevoluteJoint_SetMaxMotorTorque( r3JointId jointId, float torque );

/// Get the revolute joint maximum motor torque, usually in newton-meters
R3_API float r3RevoluteJoint_GetMaxMotorTorque( r3JointId jointId );

/**@}*/ // revolute_joint

/**
 * @defgroup spherical_joint Spherical Joint
 * @brief A spherical joint allows for relative rotation in the 3D space with no relative
 * translation.
 *
 * Also called a *ball-in-socket* or *point-to-point* joint.
 * @{
 */

/// Create a spherical joint
/// @see r3SphericalJointDef for details
R3_API r3JointId r3CreateSphericalJoint( r3WorldId worldId, const r3SphericalJointDef* def );

/// Enable/disable the spherical joint cone limit
R3_API void r3SphericalJoint_EnableConeLimit( r3JointId jointId, bool enableLimit );

/// Is the spherical joint cone limit enabled?
R3_API bool r3SphericalJoint_IsConeLimitEnabled( r3JointId jointId );

/// Get the spherical joint cone limit in radians
R3_API float r3SphericalJoint_GetConeLimit( r3JointId jointId );

/// Set the spherical joint limits in radians
R3_API void r3SphericalJoint_SetConeLimit( r3JointId jointId, float angleRadians );

/// Get the spherical joint current cone angle in radians.
R3_API float r3SphericalJoint_GetConeAngle( r3JointId jointId );

/// Enable/disable the spherical joint limit
R3_API void r3SphericalJoint_EnableTwistLimit( r3JointId jointId, bool enableLimit );

/// Is the spherical joint limit enabled?
R3_API bool r3SphericalJoint_IsTwistLimitEnabled( r3JointId jointId );

/// Get the spherical joint lower limit in radians
R3_API float r3SphericalJoint_GetLowerTwistLimit( r3JointId jointId );

/// Get the spherical joint upper limit in radians
R3_API float r3SphericalJoint_GetUpperTwistLimit( r3JointId jointId );

/// Set the spherical joint limits in radians
R3_API void r3SphericalJoint_SetTwistLimits( r3JointId jointId, float lowerLimitRadians,
											 float upperLimitRadians );

/// Get the spherical joint current twist angle in radians.
R3_API float r3SphericalJoint_GetTwistAngle( r3JointId jointId );

/// Enable/disable the spherical joint spring
R3_API void r3SphericalJoint_EnableSpring( r3JointId jointId, bool enableSpring );

/// Is the spherical angular spring enabled?
R3_API bool r3SphericalJoint_IsSpringEnabled( r3JointId jointId );

/// Set the spherical joint spring stiffness in Hertz
R3_API void r3SphericalJoint_SetSpringHertz( r3JointId jointId, float hertz );

/// Get the spherical joint spring stiffness in Hertz
R3_API float r3SphericalJoint_GetSpringHertz( r3JointId jointId );

/// Set the spherical joint spring damping ratio, non-dimensional
R3_API void r3SphericalJoint_SetSpringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the spherical joint spring damping ratio, non-dimensional
R3_API float r3SphericalJoint_GetSpringDampingRatio( r3JointId jointId );

/// Set the spherical joint spring target rotation
R3_API void r3SphericalJoint_SetTargetRotation( r3JointId jointId, r3Quat targetRotation );

/// Get the spherical joint spring target rotation
R3_API r3Quat r3SphericalJoint_GetTargetRotation( r3JointId jointId );

/// Enable/disable a spherical joint motor
R3_API void r3SphericalJoint_EnableMotor( r3JointId jointId, bool enableMotor );

/// Is the spherical joint motor enabled?
R3_API bool r3SphericalJoint_IsMotorEnabled( r3JointId jointId );

/// Set the spherical joint motor velocity in radians per second. This is the relative angular
/// velocity between the two bodies in world space.
/// motorVelocity = angularVelocityB - angularVelocityA
R3_API void r3SphericalJoint_SetMotorVelocity( r3JointId jointId, r3Vec3 motorVelocity );

/// Get the spherical joint motor velocity in radians per second
R3_API r3Vec3 r3SphericalJoint_GetMotorVelocity( r3JointId jointId );

/// Get the spherical joint current motor torque, usually in newton-meters
R3_API r3Vec3 r3SphericalJoint_GetMotorTorque( r3JointId jointId );

/// Set the spherical joint maximum motor torque, usually in newton-meters
R3_API void r3SphericalJoint_SetMaxMotorTorque( r3JointId jointId, float torque );

/// Get the spherical joint maximum motor torque, usually in newton-meters
R3_API float r3SphericalJoint_GetMaxMotorTorque( r3JointId jointId );

/**@}*/ // spherical_joint

/**
 * @defgroup weld_joint Weld Joint
 * @brief A weld joint fully constrains the relative transform between two bodies while allowing for
 * springiness
 *
 * A weld joint constrains the relative rotation and translation between two bodies. Both rotation
 * and translation can have damped springs.
 *
 * @note The accuracy of weld joint is limited by the accuracy of the solver. Long chains of weld
 * joints may flex.
 * @{
 */

/// Create a weld joint
/// @see r3WeldJointDef for details
R3_API r3JointId r3CreateWeldJoint( r3WorldId worldId, const r3WeldJointDef* def );

/// Set the weld joint linear stiffness in Hertz. 0 is rigid.
R3_API void r3WeldJoint_SetLinearHertz( r3JointId jointId, float hertz );

/// Get the weld joint linear stiffness in Hertz
R3_API float r3WeldJoint_GetLinearHertz( r3JointId jointId );

/// Set the weld joint linear damping ratio (non-dimensional)
R3_API void r3WeldJoint_SetLinearDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the weld joint linear damping ratio (non-dimensional)
R3_API float r3WeldJoint_GetLinearDampingRatio( r3JointId jointId );

/// Set the weld joint angular stiffness in Hertz. 0 is rigid.
R3_API void r3WeldJoint_SetAngularHertz( r3JointId jointId, float hertz );

/// Get the weld joint angular stiffness in Hertz
R3_API float r3WeldJoint_GetAngularHertz( r3JointId jointId );

/// Set weld joint angular damping ratio, non-dimensional
R3_API void r3WeldJoint_SetAngularDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the weld joint angular damping ratio, non-dimensional
R3_API float r3WeldJoint_GetAngularDampingRatio( r3JointId jointId );

/**@}*/ // weld_joint

/**
 * @defgroup wheel_joint Wheel Joint
 * The wheel joint can be used to simulate wheels on vehicles.
 *
 * The wheel joint restricts body B to move along a local axis in body A. Body B is free to
 * rotate. Supports a linear spring, linear limits, and a rotational motor.
 *
 * @{
 */

/// Create a wheel joint.
/// @see r3WheelJointDef for details.
R3_API r3JointId r3CreateWheelJoint( r3WorldId worldId, const r3WheelJointDef* def );

/// Enable/disable the wheel joint spring.
R3_API void r3WheelJoint_EnableSuspension( r3JointId jointId, bool flag );

/// Is the wheel joint spring enabled?
R3_API bool r3WheelJoint_IsSuspensionEnabled( r3JointId jointId );

/// Set the wheel joint stiffness in Hertz.
R3_API void r3WheelJoint_SetSuspensionHertz( r3JointId jointId, float hertz );

/// Get the wheel joint stiffness in Hertz.
R3_API float r3WheelJoint_GetSuspensionHertz( r3JointId jointId );

/// Set the wheel joint damping ratio, non-dimensional.
R3_API void r3WheelJoint_SetSuspensionDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the wheel joint damping ratio, non-dimensional.
R3_API float r3WheelJoint_GetSuspensionDampingRatio( r3JointId jointId );

/// Enable/disable the wheel joint limit.
R3_API void r3WheelJoint_EnableSuspensionLimit( r3JointId jointId, bool flag );

/// Is the wheel joint limit enabled?
R3_API bool r3WheelJoint_IsSuspensionLimitEnabled( r3JointId jointId );

/// Get the wheel joint lower limit.
R3_API float r3WheelJoint_GetLowerSuspensionLimit( r3JointId jointId );

/// Get the wheel joint upper limit.
R3_API float r3WheelJoint_GetUpperSuspensionLimit( r3JointId jointId );

/// Set the wheel joint limits.
R3_API void r3WheelJoint_SetSuspensionLimits( r3JointId jointId, float lower, float upper );

/// Enable/disable the wheel joint motor.
R3_API void r3WheelJoint_EnableSpinMotor( r3JointId jointId, bool flag );

/// Is the wheel joint motor enabled?
R3_API bool r3WheelJoint_IsSpinMotorEnabled( r3JointId jointId );

/// Set the wheel joint motor speed in radians per second.
R3_API void r3WheelJoint_SetSpinMotorSpeed( r3JointId jointId, float speed );

/// Get the wheel joint motor speed in radians per second.
R3_API float r3WheelJoint_GetSpinMotorSpeed( r3JointId jointId );

/// Set the wheel joint maximum motor torque, usually in newton-meters.
R3_API void r3WheelJoint_SetMaxSpinTorque( r3JointId jointId, float torque );

/// Get the wheel joint maximum motor torque, usually in newton-meters.
R3_API float r3WheelJoint_GetMaxSpinTorque( r3JointId jointId );

/// Get the current spin speed in radians per second.
R3_API float r3WheelJoint_GetSpinSpeed( r3JointId jointId );

/// Get the wheel joint current motor torque, usually in newton-meters.
R3_API float r3WheelJoint_GetSpinTorque( r3JointId jointId );

/// Enable/disable wheel steering. Steering allows the wheel to rotate about the suspension axis.
R3_API void r3WheelJoint_EnableSteering( r3JointId jointId, bool flag );

/// Can the wheel steer?
R3_API bool r3WheelJoint_IsSteeringEnabled( r3JointId jointId );

/// Set the wheel joint steering stiffness in Hertz.
R3_API void r3WheelJoint_SetSteeringHertz( r3JointId jointId, float hertz );

/// Get the wheel joint steering stiffness in Hertz.
R3_API float r3WheelJoint_GetSteeringHertz( r3JointId jointId );

/// Set the wheel joint steering damping ratio, non-dimensional.
R3_API void r3WheelJoint_SetSteeringDampingRatio( r3JointId jointId, float dampingRatio );

/// Get the wheel joint steering damping ratio, non-dimensional.
R3_API float r3WheelJoint_GetSteeringDampingRatio( r3JointId jointId );

/// Set the wheel joint maximum steering torque in N*m.
R3_API void r3WheelJoint_SetMaxSteeringTorque( r3JointId jointId, float torque );

/// Get the wheel joint maximum steering torque in N*m.
R3_API float r3WheelJoint_GetMaxSteeringTorque( r3JointId jointId );

/// Enable/disable the wheel joint steering limit.
R3_API void r3WheelJoint_EnableSteeringLimit( r3JointId jointId, bool flag );

/// Is the wheel joint steering limit enabled?
R3_API bool r3WheelJoint_IsSteeringLimitEnabled( r3JointId jointId );

/// Get the wheel joint lower steering limit in radians.
R3_API float r3WheelJoint_GetLowerSteeringLimit( r3JointId jointId );

/// Get the wheel joint upper steering limit in radians.
R3_API float r3WheelJoint_GetUpperSteeringLimit( r3JointId jointId );

/// Set the wheel joint steering limits in radians.
R3_API void r3WheelJoint_SetSteeringLimits( r3JointId jointId, float lowerRadians,
											float upperRadians );

/// Set the wheel joint target steering angle in radians.
R3_API void r3WheelJoint_SetTargetSteeringAngle( r3JointId jointId, float radians );

/// Get the wheel joint target steering angle in radians.
R3_API float r3WheelJoint_GetTargetSteeringAngle( r3JointId jointId );

/// Get the current steering angle in radians.
R3_API float r3WheelJoint_GetSteeringAngle( r3JointId jointId );

/// Get the current steering torque in N*m.
R3_API float r3WheelJoint_GetSteeringTorque( r3JointId jointId );

/**@}*/ // wheel_joint

/**@}*/ // joint

/**
 * @defgroup contact Contact
 * Access to contacts
 * @{
 */

/// Contact identifier validation. Provides validation for up to 2^32 allocations.
R3_API bool r3Contact_IsValid( r3ContactId id );

/// Get the manifolds for a contact. The manifold may have no points if the contact is not touching.
R3_API r3ContactData r3Contact_GetData( r3ContactId contactId );

/**@}*/ // contact
