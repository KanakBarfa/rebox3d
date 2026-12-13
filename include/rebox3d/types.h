// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"
#include "constants.h"
#include "id.h"
#include "math_functions.h"

#include <stddef.h>
#include <stdint.h>

#define R3_DEFAULT_CATEGORY_BITS UINT64_MAX
#define R3_DEFAULT_MASK_BITS UINT64_MAX

/// Task interface
/// This is the prototype for a ReBox3d task. Your task system is expected to run this callback on a
/// worker thread, exactly once per enqueue, passing back the same taskContext pointer supplied to
/// r3EnqueueTaskCallback.
/// @ingroup world
typedef void r3TaskCallback( void* taskContext );

/// These functions can be provided to ReBox3d to invoke a task system.
/// Returns a pointer to the user's task object. May be nullptr. A nullptr indicates to ReBox3d that
/// the work was executed serially within the callback and there is no need to call
/// r3FinishTaskCallback. Otherwise the returned value must be non-null will be passed to
/// r3FinishTaskCallback as the userTask.
/// @param task the ReBox3d task to be called by the scheduler
/// @param taskContext the ReBox3d context object that the scheduler must pass to the task
/// @param userContext the scheduler context object that is opaque to ReBox3d
/// @param taskName the ReBox3d task name that the scheduler can use for diagnostics
/// @ingroup world
typedef void* r3EnqueueTaskCallback( r3TaskCallback* task, void* taskContext, void* userContext,
									 const char* taskName );

/// Finishes a user task object that wraps a ReBox3d task. This must block until the task has
/// completed. The step blocks here on the tasks it spawned, so r3World_Step holds its stack across
/// every fork/join. Drive it from a thread you can dedicate to the step, or from a fiber this
/// callback can park to free the underlying thread. In a job system that cannot park a job's stack,
/// do not call r3World_Step from inside a job: a job that blocks on its own sub-jobs without
/// yielding its thread can deadlock. The in-tree scheduler instead runs other pending tasks on the
/// waiting thread.
/// @ingroup world
typedef void r3FinishTaskCallback( void* userTask, void* userContext );

typedef struct r3DebugShape r3DebugShape;

/// The user needs to be able to create debug draw shapes for multi-pass rendering to work
/// efficiently. These user shapes are created and destroyed via callback so they can be bound to
/// shape lifetime and scaling updates.
/// @ingroup debug_draw
typedef void* r3CreateDebugShapeCallback( const r3DebugShape* debugShape, void* userContext );
typedef void r3DestroyDebugShapeCallback( void* userShape, void* userContext );

/// Optional friction mixing callback. This intentionally provides no context objects because this
/// is called from a worker thread.
/// @warning This function should not attempt to modify ReBox3d state or user application state.
/// @ingroup world
typedef float r3FrictionCallback( float frictionA, uint64_t userMaterialIdA, float frictionB,
								  uint64_t userMaterialIdB );

/// Optional restitution mixing callback. This intentionally provides no context objects because
/// this is called from a worker thread.
/// @warning This function should not attempt to modify ReBox3d state or user application state.
/// @ingroup world
typedef float r3RestitutionCallback( float restitutionA, uint64_t userMaterialIdA,
									 float restitutionB, uint64_t userMaterialIdB );

/// Prototype for a contact filter callback.
/// This is called when a contact pair is considered for collision. This allows you to
/// perform custom logic to prevent collision between shapes. This is only called if
/// one of the two shapes has custom filtering enabled. @see r3ShapeDef.
/// Notes:
/// - this function must be thread-safe
/// - this is only called if one of the two shapes has enabled custom filtering
/// - this is called only for awake dynamic bodies
/// Return false if you want to disable the collision
/// @warning Do not attempt to modify the world inside this callback
/// @ingroup world
typedef bool r3CustomFilterFcn( r3ShapeId shapeIdA, r3ShapeId shapeIdB, void* context );

/// Prototype for a pre-solve callback.
/// This is called after a contact is updated. This allows you to inspect a
/// collision before it goes to the solver.
/// Notes:
/// - this function must be thread-safe
/// - this is only called if the shape has enabled pre-solve events
/// - this may be called for awake dynamic bodies and sensors
/// - this is not called for sensors
/// Return false if you want to disable the contact this step
/// This has limited information because it is used during CCD which does not have the
/// full contact manifold.
/// @warning Do not attempt to modify the world inside this callback
/// @ingroup world
typedef bool r3PreSolveFcn( r3ShapeId shapeIdA, r3ShapeId shapeIdB, r3Pos point, r3Vec3 normal,
							void* context );

/// Prototype callback for overlap queries.
/// Called for each shape found in the query.
/// @see r3World_OverlapAABB
/// @return false to terminate the query.
/// @ingroup world
typedef bool r3OverlapResultFcn( r3ShapeId shapeId, void* context );

/// Prototype callback for ray casts.
/// Called for each shape found in the query. You control how the ray cast
/// proceeds by returning a float:
/// return -1: ignore this shape and continue
/// return 0: terminate the ray cast
/// return fraction: clip the ray to this point
/// return 1: don't clip the ray and continue
/// @param shapeId the shape hit by the ray
/// @param point the point of initial intersection
/// @param normal the normal vector at the point of intersection
/// @param fraction the fraction along the ray at the point of intersection
/// @param userMaterialId the shape or triangle surface type
/// @param triangleIndex the triangle index for mesh or height field shapes or -1 for other shape
/// types
/// @param childIndex the child shape index for compound shapes
/// @param context the user context
/// @return -1 to filter, 0 to terminate, fraction to clip the ray for closest hit, 1 to continue
/// @see r3World_CastRay
/// @ingroup world
typedef float r3CastResultFcn( r3ShapeId shapeId, r3Pos point, r3Vec3 normal, float fraction,
							   uint64_t userMaterialId, int triangleIndex, int childIndex,
							   void* context );

/// Optional world capacities that can be use to avoid run-time allocations
/// @ingroup world
typedef struct r3Capacity
{
	/// Number of expected static shapes.
	int staticShapeCount;

	/// Number of expected dynamic and kinematic shapes.
	int dynamicShapeCount;

	/// Number of expected static bodies.
	int staticBodyCount;

	/// Number of expected dynamic and kinematic bodies.
	int dynamicBodyCount;

	/// Number of expected contacts.
	int contactCount;
} r3Capacity;

/// Relativity model used by a world.
/// @ingroup world
typedef enum r3RelativityMode
{
	/// Classical Newtonian mechanics. This is the compatibility default while the relativistic
	/// stages are under construction.
	r3_relativityOff = 0,

	/// Special relativity in a single lab frame.
	r3_relativitySpecial = 1,
} r3RelativityMode;

/// Solver policy for unsupported interactions in special relativity mode.
typedef enum r3RelativityFallbackPolicy
{
	/// Run the inherited solver path and report its use.
	r3_relativityFallbackCompatibility = 0,

	/// Skip the unsupported solver response and report it. The rest of the world step advances.
	r3_relativityFallbackStrict = 1,
} r3RelativityFallbackPolicy;

/// Gravity model used by a world.
/// @ingroup world
typedef enum r3GravityModel
{
	/// Resolve to classical gravity when relativity is off and uniform force gravity when special
	/// relativity is on.
	r3_gravityModelDefault = 0,

	/// Legacy acceleration gravity: a = gravityScale * gravity.
	r3_gravityModelClassical = 1,

	/// Uniform lab-frame force gravity: F = restMass * gravityScale * gravity.
	r3_gravityModelUniformForce = 2,

	/// No gravity.
	r3_gravityModelOff = 3,
} r3GravityModel;

/// World definition used to create a simulation world. Must be initialized using r3DefaultWorldDef.
/// @ingroup world
typedef struct r3WorldDef
{
	/// Gravity vector. ReBox3d has no up-vector defined.
	r3Vec3 gravity;

	/// Relativity model. Default is r3_relativityOff for compatibility while the relativistic
	/// stages are under construction.
	r3RelativityMode relativityMode;

	/// Policy for unsupported solver interactions. Defaults to compatibility.
	r3RelativityFallbackPolicy relativityFallbackPolicy;

	/// Gravity model. Default resolves from the relativity mode.
	r3GravityModel gravityModel;

	/// Speed of light in the world's length units per second. This defaults to
	/// 299792458 * r3GetLengthUnitsPerMeter().
	double speedOfLight;

	/// Maximum Lorentz factor for translating bodies. Must be at least 1. A value of 1
	/// holds their lab-frame linear speed at zero.
	double maxGamma;

	/// Include lab-frame contraction in r3Body_GetAffineTransform, ray casts, and scalar sphere
	/// collisions. Shape casts and overlaps still use rigid transforms.
	bool contractShapes;

	/// Enable heating for supported impacts and sliding contacts, and the special relativity energy budget.
	bool enableEnergyAccounting;

	/// Restitution speed threshold, usually in m/s. Collisions above this
	/// speed have restitution applied (will bounce).
	float restitutionThreshold;

	/// Number of iterations of the restitution solver. More iterations can lead to less box
	/// spinning.
	/// @see R3_MAX_RESTITUTION_ITERATIONS
	int restitutionIterations;

	/// Enable full contact propagation in the restitution solver. Expensive.
	bool enableRestitutionPropagation;

	/// Hit event speed threshold, usually in m/s. Collisions above this
	/// speed can generate hit events if the shape also enables hit events.
	float hitEventThreshold;

	/// Contact stiffness. Cycles per second. Increasing this increases the speed of overlap
	/// recovery, but can introduce jitter.
	float contactHertz;

	/// Contact bounciness. Non-dimensional. You can speed up overlap recovery by decreasing this
	/// with the trade-off that overlap resolution becomes more energetic.
	float contactDampingRatio;

	/// This parameter controls how fast overlap is resolved and usually has units of meters per
	/// second. This only puts a cap on the resolution speed. The resolution speed is increased by
	/// increasing the hertz and/or decreasing the damping ratio.
	float contactSpeed;

	/// Maximum linear speed. Usually meters per second. The default in special relativity mode
	/// lets maxGamma set the ceiling. An explicit cap can be set with
	/// r3World_SetMaximumLinearSpeed.
	float maximumLinearSpeed;

	/// Use this to disable gyroscopic torque on sphere-like objects automatically.
	/// Range is [0, 1]. A sphere is 0 and a 1x1x2 box is 0.5.
	float isotropicInertiaTolerance;

	/// Optional mixing callback for friction. The default uses sqrt(frictionA * frictionB).
	r3FrictionCallback* frictionCallback;

	/// Optional mixing callback for restitution. The default uses max(restitutionA, restitutionB).
	r3RestitutionCallback* restitutionCallback;

	/// Can bodies go to sleep to improve performance
	bool enableSleep;

	/// Enable continuous collision
	bool enableContinuous;

	/// Number of workers to use with the provided task system. ReBox3d performs best when using only
	/// performance cores and accessing a single L2 cache. Efficiency cores and hyper-threading
	/// provide little benefit and may even harm performance. This is clamped to the range [1,
	/// R3_MAX_WORKERS]. Using a value above 1 will turn on multithreading. If task callbacks are
	/// provided then ReBox3d will use the user provided task system. Otherwise ReBox3d will create
	/// threads and use an internal scheduler.
	uint32_t workerCount;

	/// function to spawn task
	r3EnqueueTaskCallback* enqueueTask;

	/// function to finish a task
	r3FinishTaskCallback* finishTask;

	/// User context that is provided to enqueueTask and finishTask
	void* userTaskContext;

	/// User data associated with a world
	void* userData;

	/// Used to create debug draw shapes. This is called when a shape is
	/// first drawn using r3DebugDraw.
	r3CreateDebugShapeCallback* createDebugShape;

	/// Used to destroy debug draw shapes. This is called when a shape is modified or destroyed.
	r3DestroyDebugShapeCallback* destroyDebugShape;

	/// This is passed to the debug shape callbacks to provide a user context.
	void* userDebugShapeContext;

	/// Optional initial capacities
	r3Capacity capacity;

	/// Used internally to detect a valid definition. DO NOT SET.
	int internalValue;
} r3WorldDef;

/// Use this to initialize your world definition
/// @ingroup world
R3_API r3WorldDef r3DefaultWorldDef( void );

/// The body simulation type.
/// Each body is one of these three types. The type determines how the body behaves in the
/// simulation.
/// @ingroup body
typedef enum r3BodyType
{
	/// zero mass, zero velocity, may be manually moved
	r3_staticBody = 0,

	/// zero mass, velocity set by user, moved by solver
	r3_kinematicBody = 1,

	/// positive mass, velocity determined by forces, moved by solver
	r3_dynamicBody = 2,

	/// number of body types
	r3_bodyTypeCount,
} r3BodyType;

/// Motion locks to restrict the body movement
/// @ingroup body
typedef struct r3MotionLocks
{
	/// Prevent translation along the x-axis
	bool linearX;

	/// Prevent translation along the y-axis
	bool linearY;

	/// Prevent translation along the z-axis
	bool linearZ;

	/// Prevent rotation around the x-axis
	bool angularX;

	/// Prevent rotation around the y-axis
	bool angularY;

	/// Prevent rotation around the z-axis
	bool angularZ;
} r3MotionLocks;

/// A body definition holds all the data needed to construct a rigid body.
/// You can safely re-use body definitions. Shapes are added to a body after construction.
/// Body definitions are temporary objects used to bundle creation parameters.
/// Must be initialized using r3DefaultBodyDef().
/// @ingroup body
typedef struct r3BodyDef
{
	/// The body type: static, kinematic, or dynamic.
	r3BodyType type;

	/// The initial world position of the body. Bodies should be created with the desired position.
	/// @note Creating bodies at the origin and then moving them nearly doubles the cost of body
	/// creation, especially if the body is moved after shapes have been added.
	r3Pos position;

	/// The initial world rotation of the body.
	r3Quat rotation;

	/// The initial linear velocity of the body's origin. Usually in meters per second.
	r3Vec3 linearVelocity;

	/// The initial angular velocity of the body. Radians per second.
	/// In special relativity mode, dynamic body spin uses proper time and the pure-boost rest-frame
	/// axes.
	r3Vec3 angularVelocity;

	/// Linear damping is used to reduce the linear velocity. The damping parameter
	/// can be larger than 1 but the damping effect becomes sensitive to the
	/// time step when the damping parameter is large.
	/// Generally linear damping is undesirable because it makes objects move slowly
	/// as if they are floating.
	float linearDamping;

	/// Angular damping is used to reduce the angular velocity. The damping parameter
	/// can be larger than 1.0f but the damping effect becomes sensitive to the
	/// time step when the damping parameter is large.
	/// Angular damping can be used to slow down rotating bodies.
	float angularDamping;

	/// Scale the gravity applied to this body. Non-dimensional.
	float gravityScale;

	/// Sleep speed threshold, default is 0.05 meters per second
	float sleepThreshold;

	/// Continuous collision safety factor. The solver only uses continuous collision if there is a
	/// risk of tunneling. If the body is moving fast enough to risk tunneling then it is considered
	/// a "fast body". This improves performance and prevents movement hitches. If a body moving N
	/// meter risks tunneling, then the body will be considered fast if it moves more than a
	/// safetyFactor times N meters over one full time step. Non-dimensional. Recommended range
	/// [0.01, 0.5]. Default is 0.5 for high performance with low tunneling risk.
	float safetyFactor;

	/// Optional body name for debugging.
	const char* name;

	/// Use this to store application specific body data.
	void* userData;

	/// Motions locks to restrict linear and angular movement
	r3MotionLocks motionLocks;

	/// Set this flag to false if this body should never fall asleep.
	bool enableSleep;

	/// Is this body initially awake or sleeping?
	bool isAwake;

	/// Treat this body as a high speed object that performs continuous collision detection
	/// against dynamic and kinematic bodies, but not other bullet bodies.
	/// @warning Bullets should be used sparingly. They are not a solution for general
	/// dynamic-versus-dynamic continuous collision. They do not guarantee accurate collision if
	/// both bodies are fast moving because the bullet does a continuous check after all non-bullet
	/// bodies have moved. You could get unlucky and have the bullet body end a time step very close
	/// to a non-bullet body and the non-bullet body then moves over the bullet body. In continuous
	/// collision, initial overlap is ignored to avoid freezing bodies in place. I do not recommend
	/// using them for game projectiles if precise collision timing is needed. Instead consider
	/// using a ray or shape cast. You can use a marching ray or shape cast for projectile that
	/// moves over time. If you want a fast moving projectile to collide with a fast moving target,
	/// you need to consider the relative movement in your ray or shape cast. This is out of the
	/// scope of ReBox3d. So what are good use cases for bullets? Pinball games or games with dynamic
	/// containers that hold other objects. It should be a use case where it doesn't break the game
	/// if there is a collision missed, but having them captured improves the quality of the game.
	bool isBullet;

	/// Used to disable a body. A disabled body does not move or collide.
	bool isEnabled;

	/// This allows this body to bypass rotational speed limits. Should only be used
	/// for circular objects, like wheels.
	bool allowFastRotation;

	/// Enable contact recycling. True by default. Leaving this enabled improves performance
	/// but may lead to ghost collision that should be avoided on characters.
	bool enableContactRecycling;

	/// Used internally to detect a valid definition. DO NOT SET.
	int internalValue;
} r3BodyDef;

/// Use this to initialize your body definition
/// @ingroup body
R3_API r3BodyDef r3DefaultBodyDef( void );

/// This is used to filter collision on shapes. It affects shape-vs-shape collision
/// and shape-versus-query collision (such as r3World_CastRay).
/// @ingroup shape
typedef struct r3Filter
{
	/// The collision category bits. Normally you would just set one bit. The category bits should
	/// represent your application object types. For example:
	/// @code{.cpp}
	/// enum MyCategories
	/// {
	///    Static  = 0x00000001,
	///    Dynamic = 0x00000002,
	///    Debris  = 0x00000004,
	///    Player  = 0x00000008,
	///    // etc
	/// };
	/// @endcode
	uint64_t categoryBits;

	/// The collision mask bits. This states the categories that this
	/// shape would accept for collision.
	/// For example, you may want your player to only collide with static objects
	/// and other players.
	/// @code{.c}
	/// maskBits = Static | Player;
	/// @endcode
	uint64_t maskBits;

	/// Collision groups allow a certain group of objects to never collide (negative)
	/// or always collide (positive). A group index of zero has no effect. Non-zero group filtering
	/// always wins against the mask bits.
	/// For example, you may want ragdolls to collide with other ragdolls but you don't want
	/// ragdoll self-collision. In this case you would give each ragdoll a unique negative group
	/// index and apply that group index to all shapes on the ragdoll.
	int groupIndex;
} r3Filter;

/// Use this to initialize your filter
/// @ingroup shape
R3_API r3Filter r3DefaultFilter( void );

/// Material properties supported per triangle on meshes and height fields
/// @ingroup shape
typedef struct r3SurfaceMaterial
{
	/// The Coulomb (dry) friction coefficient, usually in the range [0,1].
	float friction;

	/// The coefficient of restitution (bounce) usually in the range [0,1].
	/// https://en.wikipedia.org/wiki/Coefficient_of_restitution
	float restitution;

	/// The rolling resistance usually in the range [0,1]. This is only used for spheres and
	/// capsules.
	float rollingResistance;

	/// The tangent velocity for conveyor belts. This is local to the shape and will be projected
	/// onto the contact surface.
	r3Vec3 tangentVelocity;

	/// User material identifier. This is passed with query results and to friction and restitution
	/// combining functions. It is not used internally.
	uint64_t userMaterialId;

	/// Custom debug draw color. Ignored if 0. The low 24 bits are RGB. The high byte may
	/// carry a r3DebugMaterial preset, see r3MakeDebugColor.
	/// @see r3HexColor
	uint32_t customColor;

	/// Explicit padding. Must be zero.
	uint32_t padding;
} r3SurfaceMaterial;

/// Use this to initialize your surface material
/// @ingroup shape
R3_API r3SurfaceMaterial r3DefaultSurfaceMaterial( void );

/// Shape type
/// @ingroup shape
typedef enum r3ShapeType
{
	/// A capsule is an extruded sphere
	r3_capsuleShape,

	/// A baked compound shape composed of spheres, capsules, hulls, and meshes
	r3_compoundShape,

	/// A height field useful for terrain
	r3_heightShape,

	/// A convex hull
	r3_hullShape,

	/// A triangle soup
	r3_meshShape,

	/// A sphere with an offset
	r3_sphereShape,

	/// The number of shape types
	r3_shapeTypeCount
} r3ShapeType;

/// Used to create a shape
/// @ingroup shape
typedef struct r3ShapeDef
{
	/// Optional shape name for debugging
	const char* name;

	/// Use this to store application specific shape data.
	void* userData;

	/// Surface material used on mesh shapes per triangle. Ignored for convex shapes. Ignored for
	/// compound shapes.
	r3SurfaceMaterial* materials;

	/// Surface material count.
	int materialCount;

	/// The base surface material. Ignored for compound shapes.
	r3SurfaceMaterial baseMaterial;

	/// The density, usually in kg/m^3.
	float density;

	/// Explosion scale for r3World_Explode. non-dimensional
	float explosionScale;

	/// Contact filtering data.
	r3Filter filter;

	/// Enable custom filtering. Only one of the two shapes needs to enable custom filtering. See
	/// r3WorldDef.
	bool enableCustomFiltering;

	/// A sensor shape generates overlap events but never generates a collision response.
	/// Sensors do not have continuous collision. Instead, use a ray or shape cast for those
	/// scenarios. Sensors still contribute to the body mass if they have non-zero density.
	/// @note Sensor events are disabled by default.
	/// @see enableSensorEvents
	bool isSensor;

	/// Enable sensor events for this shape. This applies to sensors and non-sensors. False by
	/// default, even for sensors. Only convex shapes may act as sensor visitors.
	bool enableSensorEvents;

	/// Enable contact events for this shape. Only applies to kinematic and dynamic bodies. Ignored
	/// for sensors. False by default.
	bool enableContactEvents;

	/// Enable hit events for this shape. Only applies to kinematic and dynamic bodies. Ignored for
	/// sensors. False by default.
	bool enableHitEvents;

	/// Enable pre-solve contact events for this shape. Only applies to dynamic bodies. These are
	/// expensive
	///	and must be carefully handled due to multithreading. Ignored for sensors.
	bool enablePreSolveEvents;

	/// When shapes are created they will scan the environment for collision the next time step.
	/// This can significantly slow down static body creation when there are many static shapes.
	/// This is flag is ignored for dynamic and kinematic shapes which always invoke contact
	/// creation.
	bool invokeContactCreation;

	/// Should the body update the mass properties when this shape is created. Default is true.
	/// Warning: if this is false, you MUST call r3Body_ApplyMassFromShapes or r3Body_SetMassData
	/// before simulating the world.
	bool updateBodyMass;

	/// Enable speculative collision. Leave this true unless you care about reducing ghost collision
	/// more than continuous collision under rotation.
	/// Experimental: this can only disable speculative contact between hulls and triangles (meshes
	/// and height fields).
	bool enableSpeculativeContact;

	/// Used internally to detect a valid definition. DO NOT SET.
	int internalValue;

} r3ShapeDef;

/// Use this to initialize your shape definition
/// @ingroup shape
R3_API r3ShapeDef r3DefaultShapeDef( void );

/// Energy components of a body, in the world's energy units (mass times squared speed).
/// @ingroup body
typedef struct r3BodyEnergyBreakdown
{
	/// Cold rest energy in special relativity mode. Zero in classical mode.
	double coldRestEnergy;

	/// Stored internal energy measured in the body's rest frame.
	double restFrameHeat;

	/// Rotational kinetic energy using rest-frame inertia and angular velocity.
	/// In classical mode this is the Newtonian rotational energy.
	double restFrameSpinEnergy;

	/// Center-of-mass kinetic energy in the lab, including translation of stored heat in SR.
	double labTranslationalKineticEnergy;

	/// The legacy total energy. The SR value includes cold rest energy and stored heat.
	double labMassShellEnergy;

	/// Energy used by the SR friction audit. Includes spin in the invariant energy at fixed
	/// canonical spatial momentum. In classical mode this sums translation and spin.
	double labSpinInclusiveEnergy;
} r3BodyEnergyBreakdown;

/// Version 1 lab-frame energy and spatial momentum, in world units.
/// Divide energy by c to express all four components in momentum units.
typedef struct r3EnergyMomentumV1
{
	double energy;
	double momentum[3];
} r3EnergyMomentumV1;

/// Version 1 balance of enabled, massive dynamic bodies over an SR step.
/// The energy convention includes stored heat and spin at fixed spatial momentum.
typedef struct r3EnergyAuditV1
{
	r3EnergyMomentumV1 before, after;
	/// Energy change evaluated with cold rest energy removed to preserve precision.
	double energyChange;
	/// Signed work from force, torque, and supported prescribed-surface interactions.
	double externalWork;
	/// Positive energy removed by the audited linear and angular damping operators.
	double dampingLoss;
	/// Positive energy removed by audited translational speed caps and swept angular caps.
	double speedCapLoss;
	/// Net signed energy change during SR joint responses, including warm starts and bias.
	double jointWork;
	/// Rest-frame heat generated during the step. Already included in body energy.
	double heatAdded;
	/// Change left over after the measured work, damping, and caps are applied.
	double unresolvedEnergy;
	/// True after an advancing SR step with energy accounting enabled.
	bool valid;
} r3EnergyAuditV1;

/// Energy changes measured during the latest special-relativity world step.
/// All values use the world's energy units (mass times squared speed).
/// @ingroup world
typedef struct r3EnergyBudget
{
	/// Signed lab-frame work of applied forces and supported impacts or friction with moving
	/// surfaces.
	double externalWork;
	/// Lab-frame energy removed by linear momentum damping.
	double dampingLoss;
	/// Lab-frame energy removed by speed caps after integration or relativistic contacts.
	double speedCapLoss;
	/// Sum of rest-frame heat from supported swept impacts and persistent friction responses.
	double heatAdded;
} r3EnergyBudget;

/// Reasons an interaction could use the inherited solver in special relativity mode.
typedef enum r3RelativityFallbackReason
{
	r3_fallbackContactJointedBody,
	r3_fallbackContactLinearLock,
	r3_fallbackContactMasslessBody,
	r3_fallbackContactRollingResistance,
	r3_fallbackContactTangentVelocity,
	r3_fallbackContactUnsupportedPair,
	r3_fallbackJointLinearLock,
	r3_fallbackJointMasslessBody,
	r3_fallbackJointUnsupportedType,
	r3_fallbackContinuousPoseClamp,
	/// A moving kinematic sweep required a blocked or superluminal velocity along the unlocked
	/// axes. Both policies skip this overconstrained swept response.
	r3_fallbackContinuousConstrainedKinematic,
	r3_relativityFallbackReasonCount,
} r3RelativityFallbackReason;

/// A per-reason count and representative interaction from the most recent step.
/// A contact or joint with multiple reasons contributes once to each applicable reason.
/// Continuous responses are counted once per dynamic body and reason.
typedef struct r3RelativityFallbackEntry
{
	int classicalCount;
	int skippedCount;

	/// Shape pair for contact and continuous collision reasons. Null for joint reasons.
	r3ShapeId shapeIdA;
	r3ShapeId shapeIdB;

	/// Joint for joint reasons. Null for contact and continuous collision reasons.
	r3JointId jointId;
} r3RelativityFallbackEntry;

/// Step diagnostics indexed by r3RelativityFallbackReason. IDs can become invalid.
typedef struct r3RelativityFallbackReport
{
	r3RelativityFallbackEntry entries[r3_relativityFallbackReasonCount];
} r3RelativityFallbackReport;

/// Profiling data. Times are in milliseconds.
/// @ingroup world
typedef struct r3Profile
{
	float step;				   //
	float pairs;			   //
	float collide;			   //
	float solve;			   //
	float solverSetup;		   //
	float constraints;		   //
	float prepareConstraints;  //
	float integrateVelocities; //
	float warmStart;		   //
	float solveImpulses;	   //
	float integratePositions;  //
	float relaxImpulses;	   //
	float restitution;		   //
	float storeImpulses;	   //
	float splitIslands;		   //
	float transforms;		   //
	float sensorHits;		   //
	float jointEvents;		   //
	float hitEvents;		   //
	float refit;			   //
	float bullets;			   //
	float sleepIslands;		   //
	float sensors;			   //
} r3Profile;

/// Counters that give details of the simulation size.
/// @ingroup world
typedef struct r3Counters
{
	int64_t byteCount;									   //
	int bodyCount;										   //
	int shapeCount;										   //
	int contactCount;									   //
	int jointCount;										   //
	int islandCount;									   //
	int stackUsed;										   //
	int arenaCapacity;									   //
	int staticTreeHeight;								   //
	int treeHeight;										   //
	int satCallCount;									   //
	int satCacheHitCount;								   //
	int taskCount;										   //
	int colorCounts[24];								   //
	int manifoldCounts[R3_CONTACT_MANIFOLD_COUNT_BUCKETS]; //

	/// Number of contacts touched by the collide pass
	/// graph contacts + awake-set non-touching
	int awakeContactCount; //

	/// Number of contacts recycled in the most recent step.
	int recycledContactCount;

	/// Maximum number of time of impact outer iterations
	int distanceIterations;

	/// Maximum TOI push backs.
	int pushBackIterations;

	/// Maximum TOI root solver iterations.
	int rootIterations;
} r3Counters;

/// Joint type enumeration. This is useful because all joint types use r3JointId and sometimes you
/// want to get the type of a joint.
/// @ingroup joint
typedef enum r3JointType
{
	r3_parallelJoint,
	r3_distanceJoint,
	r3_filterJoint,
	r3_motorJoint,
	r3_prismaticJoint,
	r3_revoluteJoint,
	r3_sphericalJoint,
	r3_weldJoint,
	r3_wheelJoint,
	r3_moverJoint,
	r3_pogoJoint,
} r3JointType;

/// Base joint definition used by all joint types. The local frames are measured from the
/// body's origin rather than the center of mass because:
/// 1. You might not know where the center of mass will be.
/// 2. If you add/remove shapes from a body and recompute the mass, the joints will be broken.
/// @ingroup joint
typedef struct r3JointDef
{
	/// User data pointer
	void* userData;

	/// The first attached body
	r3BodyId bodyIdA;

	/// The second attached body
	r3BodyId bodyIdB;

	/// The first local joint frame
	r3Transform localFrameA;

	/// The second local joint frame
	r3Transform localFrameB;

	/// Force threshold for joint events
	float forceThreshold;

	/// Torque threshold for joint events
	float torqueThreshold;

	/// Constraint hertz (advanced feature)
	float constraintHertz;

	/// Constraint damping ratio (advanced feature)
	float constraintDampingRatio;

	/// Debug draw scale
	float drawScale;

	/// Set this flag to true if the attached bodies should collide
	bool collideConnected;

	/// Used internally to detect a valid definition. DO NOT SET.
	int internalValue;
} r3JointDef;

/// Distance joint definition.
/// Connects a point on body A with a point on body B by a segment.
/// Useful for ropes and springs.
/// @ingroup distance_joint
typedef struct r3DistanceJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// The rest length of this joint. Clamped to a stable minimum value.
	float length;

	/// Enable the distance constraint to behave like a spring. If false
	/// then the distance joint will be rigid, overriding the limit and motor.
	bool enableSpring;

	/// The lower spring force controls how much tension it can sustain
	float lowerSpringForce;

	/// The upper spring force controls how much compression it can sustain
	float upperSpringForce;

	/// The spring linear stiffness Hertz, cycles per second
	float hertz;

	/// The spring linear damping ratio, non-dimensional
	float dampingRatio;

	/// Enable/disable the joint limit
	bool enableLimit;

	/// Minimum length. Clamped to a stable minimum value.
	float minLength;

	/// Maximum length. Must be greater than or equal to the minimum length.
	float maxLength;

	/// Enable/disable the joint motor
	bool enableMotor;

	/// The maximum motor force, usually in newtons
	float maxMotorForce;

	/// The desired motor speed, usually in meters per second
	float motorSpeed;
} r3DistanceJointDef;

/// Use this to initialize your joint definition
/// @ingroup distance_joint
R3_API r3DistanceJointDef r3DefaultDistanceJointDef( void );

/// A motor joint is used to control the relative position and velocity between two bodies.
/// @ingroup motor_joint
typedef struct r3MotorJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// The desired linear velocity
	r3Vec3 linearVelocity;

	/// The maximum motor force in newtons
	float maxVelocityForce;

	/// The desired angular velocity
	r3Vec3 angularVelocity;

	/// The maximum motor torque in newton-meters
	float maxVelocityTorque;

	/// Linear spring hertz for position control
	float linearHertz;

	/// Linear spring damping ratio
	float linearDampingRatio;

	/// Maximum spring force in newtons
	float maxSpringForce;

	/// Angular spring hertz for position control
	float angularHertz;

	/// Angular spring damping ratio
	float angularDampingRatio;

	/// Maximum spring torque in newton-meters
	float maxSpringTorque;
} r3MotorJointDef;

/// Use this to initialize your joint definition
/// @ingroup motor_joint
R3_API r3MotorJointDef r3DefaultMotorJointDef( void );

/// A mover joint is used to move a dynamic character mover through velocity commands. Force is only
/// applied in the xz plane of joint frame B. Does not affect rotation.
/// @ingroup mover_joint
typedef struct r3MoverJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// The desired linear velocity
	r3Vec3 linearVelocity;

	/// The maximum motor force in newtons.
	float maxForce;
} r3MoverJointDef;

/// Use this to initialize your joint definition
/// @ingroup mover_joint
R3_API r3MoverJointDef r3DefaultMoverJointDef( void );

/// The pogo joint is used for the dynamic character mover. The pogo axis is along the frame B
/// y-axis.
/// @ingroup pogo_joint
typedef struct r3PogoJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// Normal vector at the contact
	r3Vec3 normal;

	/// The spring stiffness Hertz, cycles per second
	float hertz;

	/// The spring damping ratio, non-dimensional
	float dampingRatio;

	/// Spring length.
	float restLength;

	/// Maximum tension force. Controls how sticky the mover is to ground.
	float maxTensionForce;

	/// Maximum compression force. How hard the pogo pushes the mover up from the ground.
	float maxCompressionForce;

	/// The initial pogo internal impulse. The pogo is typically recreated every frame. This gives a
	/// way to move the internal state forward for smoother spring behavior.
	float impulse;

	/// The initial pogo internal velocity. The pogo is typically recreated every frame. This gives
	/// a way to move the internal state forward for smoother spring behavior.
	float velocity;
} r3PogoJointDef;

/// Use this to initialize your joint definition
/// @ingroup pogo_joint
R3_API r3PogoJointDef r3DefaultPogoJointDef( void );

/// A filter joint is used to disable collision between two specific bodies.
/// @ingroup filter_joint
typedef struct r3FilterJointDef
{
	/// Base joint definition
	r3JointDef base;
} r3FilterJointDef;

/// Use this to initialize your joint definition
/// @ingroup filter_joint
R3_API r3FilterJointDef r3DefaultFilterJointDef( void );

/// Parallel joint definition. Constrains the angle between axis z in body A and axis z in body B
/// using a spring. Useful to keep a body upright.
/// @ingroup parallel_joint
typedef struct r3ParallelJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// The spring stiffness Hertz, cycles per second
	float hertz;

	/// The spring damping ratio, non-dimensional
	float dampingRatio;

	/// The maximum spring torque, typically in newton-meters.
	float maxTorque;

} r3ParallelJointDef;

/// Use this to initialize your joint definition
/// @ingroup parallel_joint
R3_API r3ParallelJointDef r3DefaultParallelJointDef( void );

/// Prismatic joint definition. Body B may slide along the x-axis in local frame A.
/// Body B cannot rotate relative to body A. The joint translation is zero when the
/// local frame origins coincide in world space.
/// @ingroup prismatic_joint
typedef struct r3PrismaticJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// Enable a linear spring along the prismatic joint axis
	bool enableSpring;

	/// The spring stiffness Hertz, cycles per second
	float hertz;

	/// The spring damping ratio, non-dimensional
	float dampingRatio;

	/// The target translation for the joint in meters. The spring-damper will drive
	/// to this translation.
	float targetTranslation;

	/// Enable/disable the joint limit
	bool enableLimit;

	/// The lower translation limit
	float lowerTranslation;

	/// The upper translation limit
	float upperTranslation;

	/// Enable/disable the joint motor
	bool enableMotor;

	/// The maximum motor force, typically in newtons
	float maxMotorForce;

	/// The desired motor speed, typically in meters per second
	float motorSpeed;
} r3PrismaticJointDef;

/// Use this to initialize your joint definition
/// @ingroup prismatic_joint
R3_API r3PrismaticJointDef r3DefaultPrismaticJointDef( void );

/// Revolute joint definition. A point on body B is fixed to a point on body A.
/// Allows relative rotation about the z-axis.
/// @ingroup revolute_joint
typedef struct r3RevoluteJointDef
{
	/// Base joint definition.
	r3JointDef base;

	/// The bodyB angle minus bodyA angle in the reference state (radians).
	/// This defines the zero angle for the joint limit.
	float targetAngle;

	/// Enable a rotational spring on the revolute hinge axis.
	bool enableSpring;

	/// The spring stiffness Hertz, cycles per second.
	float hertz;

	/// The spring damping ratio, non-dimensional.
	float dampingRatio;

	/// A flag to enable joint limits.
	bool enableLimit;

	/// The lower angle for the joint limit in radians. Minimum of -0.99*pi radians.
	float lowerAngle;

	/// The upper angle for the joint limit in radians. Maximum of 0.99*pi radians.
	float upperAngle;

	/// A flag to enable the joint motor.
	bool enableMotor;

	/// The maximum motor torque, typically in newton-meters.
	float maxMotorTorque;

	/// The desired motor speed in radians per second.
	float motorSpeed;
} r3RevoluteJointDef;

/// Use this to initialize your joint definition.
/// @ingroup revolute_joint
R3_API r3RevoluteJointDef r3DefaultRevoluteJointDef( void );

/// Spherical joint definition. A point on body B is fixed to a point on body A.
/// Allows rotation about the shared point.
/// @ingroup spherical_joint
typedef struct r3SphericalJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// Enable a rotational spring that attempts to align the two joint frames.
	bool enableSpring;

	/// The spring stiffness Hertz, cycles per second. This may be clamped internally
	/// according to the time step to maintain stability. Non-negative number.
	float hertz;

	/// The spring damping ratio, non-dimensional. Non-negative number.
	float dampingRatio;

	/// Target spring rotation, joint frame B relative to joint frame A.
	r3Quat targetRotation;

	/// A flag to enable the cone limit. The cone is centered on the frameA z-axis.
	bool enableConeLimit;

	/// The angle for the cone limit in radians. Valid range is [0, pi]
	float coneAngle;

	/// A flag to enable the twist limit. The twist is centered on the frameB z-axis.
	bool enableTwistLimit;

	/// The angle for the lower twist limit in radians. Minimum of -0.99*pi radians.
	float lowerTwistAngle;

	/// The angle for the upper twist limit in radians. Maximum of 0.99*pi radians.
	float upperTwistAngle;

	/// A flag to enable the joint motor
	bool enableMotor;

	/// The maximum motor torque, typically in newton-meters. Non-negative number.
	float maxMotorTorque;

	/// The desired motor angular velocity in radians per second. This is the relative angular
	/// velocity between the two bodies in world space.
	/// motorVelocity = angularVelocityB - angularVelocityA
	r3Vec3 motorVelocity;
} r3SphericalJointDef;

/// Use this to initialize your joint definition.
/// @ingroup spherical_joint
R3_API r3SphericalJointDef r3DefaultSphericalJointDef( void );

/// Weld joint definition
/// Connects two bodies together rigidly. This constraint provides springs to mimic
/// soft-body simulation.
/// @note The approximate solver in ReBox3d cannot hold many bodies together rigidly
/// @ingroup weld_joint
typedef struct r3WeldJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// Linear stiffness expressed as Hertz (cycles per second). Use zero for maximum stiffness.
	float linearHertz;

	/// Angular stiffness as Hertz (cycles per second). Use zero for maximum stiffness.
	float angularHertz;

	/// Linear damping ratio, non-dimensional. Use 1 for critical damping.
	float linearDampingRatio;

	/// Linear damping ratio, non-dimensional. Use 1 for critical damping.
	float angularDampingRatio;
} r3WeldJointDef;

/// Use this to initialize your joint definition
/// @ingroup weld_joint
R3_API r3WeldJointDef r3DefaultWeldJointDef( void );

/// Wheel joint definition
/// Body A is the chassis and body B is the wheel.
/// The wheel rotates around the local z-axis in frame B.
/// The wheel translates along the local x-axis in frame A.
/// The wheel can optionally steer along the x-axis in frame A.
/// @ingroup wheel_joint
typedef struct r3WheelJointDef
{
	/// Base joint definition
	r3JointDef base;

	/// Enable a linear spring along the local axis
	bool enableSuspensionSpring;

	/// Spring stiffness in Hertz
	float suspensionHertz;

	/// Spring damping ratio, non-dimensional
	float suspensionDampingRatio;

	/// Enable/disable the joint linear limit
	bool enableSuspensionLimit;

	/// The lower suspension translation limit
	float lowerSuspensionLimit;

	/// The upper translation limit
	float upperSuspensionLimit;

	/// Enable/disable the joint rotational motor
	bool enableSpinMotor;

	/// The maximum motor torque, typically in newton-meters
	float maxSpinTorque;

	/// The desired motor speed in radians per second
	float spinSpeed;

	/// Enable steering, otherwise the steering is fixed forward
	bool enableSteering;

	/// Steering stiffness in Hertz
	float steeringHertz;

	/// Spring damping ratio, non-dimensional
	float steeringDampingRatio;

	/// The target steering angle in radians
	float targetSteeringAngle;

	/// The maximum steering torque in N*m
	float maxSteeringTorque;

	/// Enable/disable the steering angular limit
	bool enableSteeringLimit;

	/// The lower steering angle in radians
	float lowerSteeringLimit;

	/// The upper steering angle in radians
	float upperSteeringLimit;
} r3WheelJointDef;

/// Use this to initialize your joint definition
/// @ingroup wheel_joint
R3_API r3WheelJointDef r3DefaultWheelJointDef( void );

/// The explosion definition is used to configure options for explosions. Explosions
/// consider shape geometry when computing the impulse.
/// @ingroup world
typedef struct r3ExplosionDef
{
	/// Mask bits to filter shapes
	uint64_t maskBits;

	/// The center of the explosion in world space
	r3Pos position;

	/// The radius of the explosion
	float radius;

	/// The falloff distance beyond the radius. Impulse is reduced to zero at this distance.
	float falloff;

	/// Impulse per unit area. This applies an impulse according to the shape area that
	/// is facing the explosion. Explosions only apply to spheres, capsules, and hulls. This
	/// may be negative for implosions.
	float impulsePerArea;
} r3ExplosionDef;

/// Use this to initialize your explosion definition
/// @ingroup world
R3_API r3ExplosionDef r3DefaultExplosionDef( void );

/**
 * @defgroup event Events
 * World event types.
 *
 * Events are used to collect events that occur during the world time step. These events
 * are then available to query after the time step is complete. This is preferable to callbacks
 * because ReBox3d uses multithreaded simulation.
 *
 * Also when events occur in the simulation step it may be problematic to modify the world, which is
 * often what applications want to do when events occur.
 *
 * With event arrays, you can scan the events in a loop and modify the world. However, you need to
 * be careful that some event data may become invalid. There are several samples that show how to do
 * this safely.
 *
 * @{
 */

/// A begin-touch event is generated when a shape starts to overlap a sensor shape.
typedef struct r3SensorBeginTouchEvent
{
	/// The id of the sensor shape
	r3ShapeId sensorShapeId;

	/// The id of the shape that began touching the sensor shape
	r3ShapeId visitorShapeId;
} r3SensorBeginTouchEvent;

/// An end touch event is generated when a shape stops overlapping a sensor shape.
///	These include things like setting the transform, destroying a body or shape, or changing
///	a filter. You will also get an end event if the sensor or visitor are destroyed.
///	Therefore you should always confirm the shape id is valid using r3Shape_IsValid.
typedef struct r3SensorEndTouchEvent
{
	/// The id of the sensor shape
	///	@warning this shape may have been destroyed
	///	@see r3Shape_IsValid
	r3ShapeId sensorShapeId;

	/// The id of the shape that stopped touching the sensor shape
	///	@warning this shape may have been destroyed
	///	@see r3Shape_IsValid
	r3ShapeId visitorShapeId;
} r3SensorEndTouchEvent;

/// Sensor events are buffered in the world and are available
///	as begin/end overlap event arrays after the time step is complete.
///	Note: these may become invalid if bodies and/or shapes are destroyed
typedef struct r3SensorEvents
{
	/// Array of sensor begin touch events
	r3SensorBeginTouchEvent* beginEvents;

	/// Array of sensor end touch events
	r3SensorEndTouchEvent* endEvents;

	/// The number of begin touch events
	int beginCount;

	/// The number of end touch events
	int endCount;
} r3SensorEvents;

/// A begin-touch event is generated when two shapes begin touching.
typedef struct r3ContactBeginTouchEvent
{
	/// Id of the first shape
	r3ShapeId shapeIdA;

	/// Id of the second shape
	r3ShapeId shapeIdB;

	/// The transient contact id. This contact may be destroyed automatically when the world is
	/// modified or simulated. Use r3Contact_IsValid before using this id.
	r3ContactId contactId;
} r3ContactBeginTouchEvent;

/// An end touch event is generated when two shapes stop touching.
///	You will get an end event if you do anything that destroys contacts previous to the last
///	world step. These include things like setting the transform, destroying a body
///	or shape, or changing a filter or body type.
typedef struct r3ContactEndTouchEvent
{
	/// Id of the first shape
	///	@warning this shape may have been destroyed
	///	@see r3Shape_IsValid
	r3ShapeId shapeIdA;

	/// Id of the first shape
	///	@warning this shape may have been destroyed
	///	@see r3Shape_IsValid
	r3ShapeId shapeIdB;

	/// Id of the contact.
	///	@warning this contact may have been destroyed
	///	@see r3Contact_IsValid
	r3ContactId contactId;
} r3ContactEndTouchEvent;

/// A hit touch event is generated when two shapes collide with a speed faster than the hit speed
/// threshold. This may be reported for speculative contacts that have a confirmed impulse.
typedef struct r3ContactHitEvent
{
	/// Id of the first shape
	r3ShapeId shapeIdA;

	/// Id of the second shape
	r3ShapeId shapeIdB;

	/// Id of the contact. Transient relativistic impacts have a null contact id.
	///	@warning this contact may have been destroyed
	///	@see r3Contact_IsValid
	r3ContactId contactId;

	/// Contact point in world coordinates. Relativistic swept hits report the point at impact.
	/// This is a mid-point between the two surfaces. It could be at speculative
	/// point where the two shapes were not touching at the beginning of the time step.
	r3Pos point;

	/// Normal vector pointing from shape A to shape B
	r3Vec3 normal;

	/// The speed the shapes are approaching. Always positive. Typically in meters per second.
	float approachSpeed;

	/// User material on shape A
	uint64_t userMaterialIdA;

	/// User material on shape B
	uint64_t userMaterialIdB;

	/// A swept impact has a measured time in seconds from the start of the world step.
	/// Persistent and speculative hit events leave hasImpactTime false.
	double impactTime;
	bool hasImpactTime;

} r3ContactHitEvent;

/// Contact events are buffered in the world and are available
///	as event arrays after the time step is complete.
///	Note: these may become invalid if bodies and/or shapes are destroyed
typedef struct r3ContactEvents
{
	/// Array of begin touch events
	r3ContactBeginTouchEvent* beginEvents;

	/// Array of end touch events
	r3ContactEndTouchEvent* endEvents;

	/// Array of hit events
	r3ContactHitEvent* hitEvents;

	/// Number of begin touch events
	int beginCount;

	/// Number of end touch events
	int endCount;

	/// Number of hit events
	int hitCount;
} r3ContactEvents;

/// Body move events triggered when a body moves.
/// Triggered when a body moves due to simulation. Not reported for bodies moved by the user.
/// This also has a flag to indicate that the body went to sleep so the application can also
/// sleep that actor/entity/object associated with the body.
/// On the other hand if the flag does not indicate the body went to sleep then the application
/// can treat the actor/entity/object associated with the body as awake.
/// This is an efficient way for an application to update game object transforms rather than
/// calling functions such as r3Body_GetTransform() because this data is delivered as a contiguous
/// array and it is only populated with bodies that have moved.
/// @note If sleeping is disabled all dynamic and kinematic bodies will trigger move events.
typedef struct r3BodyMoveEvent
{
	/// The body user data.
	void* userData;

	/// The body transform.
	r3WorldTransform transform;

	/// The body id.
	r3BodyId bodyId;

	/// Did the body fall asleep this time step?
	bool fellAsleep;
} r3BodyMoveEvent;

/// Body events are buffered in the world and are available
///	as event arrays after the time step is complete.
///	Note: this data becomes invalid if bodies are destroyed
typedef struct r3BodyEvents
{
	/// Array of move events
	r3BodyMoveEvent* moveEvents;

	/// Number of move events
	int moveCount;
} r3BodyEvents;

/// Joint events report joints that are awake and have a force and/or torque exceeding the threshold
/// The observed forces and torques are not returned for efficiency reasons.
typedef struct r3JointEvent
{
	/// The joint id
	r3JointId jointId;

	/// The user data from the joint for convenience
	void* userData;
} r3JointEvent;

/// Joint events are buffered in the world and are available
/// as event arrays after the time step is complete.
/// Note: this data becomes invalid if joints are destroyed
typedef struct r3JointEvents
{
	/// Array of events
	r3JointEvent* jointEvents;

	/// Number of events
	int count;
} r3JointEvents;

/// The contact data for two shapes. By convention the manifold normal points
/// from shape A to shape B.
/// @see r3Shape_GetContactData() and r3Body_GetContactData()
typedef struct r3ContactData
{
	/// The contact id. You may hold onto this to track a contact across time steps.
	/// This id may become orphaned. Use r3Contact_IsValid before using it for other functions.
	r3ContactId contactId;

	/// The first shape id.
	r3ShapeId shapeIdA;

	/// The second shape id.
	r3ShapeId shapeIdB;

	/// The contact manifold. This points to internal data and may become invalid. Do not store
	/// this pointer.
	const struct r3Manifold* manifolds;

	/// The number of contact manifolds. For mesh and height-field collision there can be multiple
	/// manifolds.
	int manifoldCount;
} r3ContactData;

/**@}*/ // event

/**
 * @defgroup query Query
 * @brief Query types and functions
 *
 * Queries include ray casts, shapes casts, overlap, distance, and time of impact.
 * @{
 */

/// The query filter is used to filter collisions between queries and shapes. For example,
/// you may want a ray-cast representing a projectile to hit players and the static environment
/// but not debris.
typedef struct r3QueryFilter
{
	/// The collision category bits of this query. Normally you would just set one bit.
	uint64_t categoryBits;

	/// The collision mask bits. This states the shape categories that this
	/// query would accept for collision.
	uint64_t maskBits;

	/// Optional id combined with @ref name to identify this query in a recording, e.g. an entity
	/// id. Need not be unique on its own. 0 with a null name means untagged. Ignored when not
	/// recording.
	uint64_t id;

	/// Optional label combined with @ref id to identify this query, e.g. "bullet". Need not be
	/// unique on its own. The recorder hashes (id, name) into one stable key the viewer tracks the
	/// query by, so the same id and name pair identifies the same query across frames. NULL means
	/// none. Ignored when not recording.
	const char* name;
} r3QueryFilter;

/// Use this to initialize your query filter
R3_API r3QueryFilter r3DefaultQueryFilter( void );

/// Low level ray cast input data.
typedef struct r3RayCastInput
{
	/// Start point of the ray cast.
	r3Vec3 origin;

	/// Translation of the ray cast.
	/// end = start + translation.
	r3Vec3 translation;

	/// The maximum fraction of the translation to consider, typically 1
	float maxFraction;
} r3RayCastInput;

/// Result from r3World_RayCastClosest.
typedef struct r3RayResult
{
	/// The shape hit.
	r3ShapeId shapeId;

	/// The world point of the hit.
	r3Pos point;

	/// The world normal of the shape surface at the hit point.
	r3Vec3 normal;

	/// The user material id at the hit point. This can be per triangle
	/// if the shape is a mesh, height-field, or compound with child mesh.
	uint64_t userMaterialId;

	/// The fraction of the input ray.
	float fraction;

	/// The triangle index if the shape is a mesh, height-field, or compound with
	/// child mesh.
	int triangleIndex;

	/// The child index if the shape is a compound.
	int childIndex;

	/// The number of BVH nodes visited. Diagnostic.
	int nodeVisits;

	/// The number of BVH leaves visited. Diagnostic.
	int leafVisits;

	/// Did the ray hit? If false, all other data is invalid.
	bool hit;
} r3RayResult;

/// A shape proxy is used by the GJK algorithm. It can represent a convex shape.
typedef struct r3ShapeProxy
{
	/// The point cloud.
	const r3Vec3* points;

	/// The number of points. Do not exceed R3_MAX_SHAPE_CAST_POINTS.
	int count;

	/// The external radius of the point cloud.
	float radius;
} r3ShapeProxy;

/// Low level shape cast input in generic form. This allows casting an arbitrary point
/// cloud wrap with a radius. For example, a sphere is a single point with a non-zero radius.
/// A capsule is two points with a non-zero radius. A box is four points with a zero radius.
typedef struct r3ShapeCastInput
{
	/// A generic query shape.
	r3ShapeProxy proxy;

	/// The translation of the shape cast.
	r3Vec3 translation;

	/// The maximum fraction of the translation to consider, typically 1.
	float maxFraction;

	/// Allow shape cast to encroach when initially touching. This only works if the radius is
	/// greater than zero.
	bool canEncroach;
} r3ShapeCastInput;

/// Input for sweeping an AABB through a dynamic tree. The box is in the tree's world float frame.
/// The caller folds the cast shape radius and any world origin into the box, so the tree traversal
/// stays a conservative box sweep and the precise narrow phase happens per shape in the callback.
typedef struct r3BoxCastInput
{
	/// The AABB to cast, in the tree's frame.
	r3AABB box;

	/// The sweep translation.
	r3Vec3 translation;

	/// The maximum fraction of the translation to consider, typically 1.
	float maxFraction;
} r3BoxCastInput;

/// Low level ray cast or shape-cast output data.
typedef struct r3CastOutput
{
	/// The surface normal at the hit point.
	r3Vec3 normal;

	/// The surface hit point.
	r3Vec3 point;

	/// The fraction of the input translation at collision.
	float fraction;

	/// The number of iterations used.
	int iterations;

	/// The index of the mesh or height field triangle hit.
	int triangleIndex;

	/// The index of the compound child shape.
	int childIndex;

	/// The material index. May be -1 for null.
	int materialIndex;

	/// Did the cast hit?
	bool hit;
} r3CastOutput;

#if defined( RBOX3D_DOUBLE_PRECISION )

/// Ray cast or shape-cast output in world space. The hit point is a world position so the result
/// stays precise far from the world origin. Mirrors r3CastOutput with a double precision point.
typedef struct r3WorldCastOutput
{
	/// The surface normal at the hit point.
	r3Vec3 normal;

	/// The surface hit point in world space.
	r3Pos point;

	/// The fraction of the input translation at collision.
	float fraction;

	/// The number of iterations used.
	int iterations;

	/// The index of the mesh or height field triangle hit.
	int triangleIndex;

	/// The index of the compound child shape.
	int childIndex;

	/// The material index. May be -1 for null.
	int materialIndex;

	/// Did the cast hit?
	bool hit;
} r3WorldCastOutput;

#else

/// Same type in single precision.
typedef r3CastOutput r3WorldCastOutput;

#endif

/// Body cast result for ray and shape casts.
typedef struct r3BodyCastResult
{
	/// The shape hit.
	r3ShapeId shapeId;

	/// The world point on the shape surface.
	r3Pos point;

	/// The world normal vector on the shape surface.
	r3Vec3 normal;

	/// The fraction along the ray hit.
	/// hit point = origin + fraction * translation
	float fraction;

	/// The triangle index if the shape is a mesh or height-field.
	int triangleIndex;

	/// The user material id at the hit point. This can be per triangle
	/// if the shape is a mesh, height-field, or compound with child mesh.
	uint64_t userMaterialId;

	/// The number of iterations used. Diagnostic.
	int iterations;

	/// Did the cast hit? If false, all other fields are invalid.
	bool hit;
} r3BodyCastResult;

/// Used to warm start the GJK simplex. If you call this function multiple times with nearby
/// transforms this might improve performance. Otherwise you can zero initialize this.
/// The distance cache must be initialized to zero on the first call.
/// Users should generally just zero initialize this structure for each call.
typedef struct r3SimplexCache
{
	/// Value use to compare length, area, volume of two simplexes.
	float metric;

	// todo use an index of 0xFF as a sentinel and remove the count
	/// The number of stored simplex points
	uint16_t count;

	/// The cached simplex indices on shape A
	uint8_t indexA[4];

	/// The cached simplex indices on shape B
	uint8_t indexB[4];

} r3SimplexCache;

static const r3SimplexCache r3_emptyDistanceCache = R3_ZERO_INIT;

/// Input parameters for r3ShapeCast
typedef struct r3ShapeCastPairInput
{
	r3ShapeProxy proxyA;   ///< The proxy for shape A
	r3ShapeProxy proxyB;   ///< The proxy for shape B
	r3Transform transform; ///< Transform of shape B in shape A's frame, the relative pose B in A
	r3Vec3 translationB;   ///< The translation of shape B, in A's frame
	float maxFraction;	   ///< The fraction of the translation to consider, typically 1
	bool canEncroach; ///< Allows shapes with a radius to move slightly closer if already touching
} r3ShapeCastPairInput;

/// Input for r3ShapeDistance
typedef struct r3DistanceInput
{
	/// The proxy for shape A
	r3ShapeProxy proxyA;

	/// The proxy for shape B
	r3ShapeProxy proxyB;

	/// Transform of shape B in shape A's frame, the relative pose B in A
	/// (r3InvMulWorldTransforms( worldA, worldB )). The query is origin independent and runs in
	/// frame A.
	r3Transform transform;

	/// Should the proxy radius be considered?
	bool useRadii;
} r3DistanceInput;

/// Output for r3ShapeDistance
typedef struct r3DistanceOutput
{
	r3Vec3 pointA;	  ///< Closest point on shapeA, in shape A's frame
	r3Vec3 pointB;	  ///< Closest point on shapeB, in shape A's frame
	r3Vec3 normal;	  ///< A to B normal in shape A's frame. Invalid if distance is zero.
	float distance;	  ///< The final distance, zero if overlapped
	int iterations;	  ///< Number of GJK iterations used
	int simplexCount; ///< The number of simplexes stored in the simplex array
} r3DistanceOutput;

/// Simplex vertex for debugging the GJK algorithm
typedef struct r3SimplexVertex
{
	r3Vec3 wA;	///< support point in proxyA
	r3Vec3 wB;	///< support point in proxyB
	r3Vec3 w;	///< wB - wA
	float a;	///< barycentric coordinates
	int indexA; ///< wA index
	int indexB; ///< wB index
} r3SimplexVertex;

/// Simplex from the GJK algorithm
typedef struct r3Simplex
{
	r3SimplexVertex vertices[4]; ///< vertices
	int count;					 ///< number of valid vertices
} r3Simplex;

/// This describes the motion of a body/shape for TOI computation. Shapes are defined with respect
/// to the body origin, which may not coincide with the center of mass. However, to support dynamics
/// we must interpolate the center of mass position.
typedef struct r3Sweep
{
	r3Vec3 localCenter; ///< Local center of mass position
	r3Vec3 c1;			///< Starting center of mass world position
	r3Vec3 c2;			///< Ending center of mass world position
	r3Quat q1;			///< Starting world rotation
	r3Quat q2;			///< Ending world rotation
} r3Sweep;

/// Time of impact input
typedef struct r3TOIInput
{
	r3ShapeProxy proxyA; ///< The proxy for shape A
	r3ShapeProxy proxyB; ///< The proxy for shape B
	r3Sweep sweepA;		 ///< The movement of shape A
	r3Sweep sweepB;		 ///< The movement of shape B
	float maxFraction;	 ///< Defines the sweep interval [0, tMax]
} r3TOIInput;

/// Describes the TOI output
typedef enum r3TOIState
{
	r3_toiStateUnknown,
	r3_toiStateFailed,
	r3_toiStateOverlapped,
	r3_toiStateHit,
	r3_toiStateSeparated
} r3TOIState;

/// Time of impact output.
typedef struct r3TOIOutput
{
	/// The type of result.
	r3TOIState state;

	/// The hit point. A shared point if overlapped.
	r3Vec3 point;

	/// The hit normal. Zero if overlapped.
	r3Vec3 normal;

	/// The sweep time of the collision. 0 if overlapped.
	float fraction;

	/// The final distance. 0 if overlapped.
	float distance;

	/// Number of outer iterations.
	int distanceIterations;

	/// Total number of push back iterations.
	int pushBackIterations;

	/// Total number of root iterations.
	int rootIterations;

	/// Indicates that the time of impact detected initial
	/// overlap and used a fallback sphere as a last ditch effort
	/// to prevent tunneling.
	bool usedFallback;
} r3TOIOutput;

/**@}*/ // query

/**
 * @defgroup tree Dynamic Tree
 * The dynamic tree is a binary AABB tree to organize and query large numbers of geometric objects
 *
 * ReBox3d uses the dynamic tree internally to sort collision shapes into a binary bounding volume
 * hierarchy. This data structure may have uses in games for organizing other geometry data and may
 * be used independently of ReBox3d rigid body simulation.
 *
 * A dynamic AABB tree broad-phase, inspired by Nathanael Presson's btDbvt.
 * A dynamic tree arranges data in a binary tree to accelerate
 * queries such as AABB queries and ray casts. Leaf nodes are proxies
 * with an AABB. These are used to hold a user collision object.
 * Nodes are pooled and relocatable, so I use node indices rather than pointers.
 * The dynamic tree is made available for advanced users that would like to use it to organize
 * spatial game data besides rigid bodies.
 * @{
 */

/// A node in the dynamic tree. Siblings sit together at an even index so two nodes fit in
/// a 64 byte cache line. The root is at index zero and index one always empty.
typedef struct r3TreeNode
{
	/// The node bounding box
	r3AABB aabb; // 24

	/// bit 31 : 1 for leaf node
	/// bit 30 : 1 for moved flag
	/// bits 0-29 : index of the sibling pair node or the proxy id for a leaf
	uint32_t flagIndex; // 4

	union
	{
		/// The height of an internal node. A leaf has zero height.
		int32_t height;

		/// The shape index for a leaf. Truncated from proxy user data.
		int32_t shapeIndex;
	}; // 4
} r3TreeNode;

/// Separate storage for tree leaves.
typedef struct r3TreeProxy
{
	/// User data is an index instead of void* because it is used internally as a shape index.
	uint64_t userData;

	/// Category bits for collision filtering.
	uint64_t categoryBits;

	/// The leaf node. R3_NULL_INDEX for a free proxy.
	int32_t node;

	/// Next free proxy.
	int32_t next;
} r3TreeProxy;

/// Dynamic tree version for compatibility testing.
#define R3_DYNAMIC_TREE_VERSION 0x1D6F4C2A73B80E91ull

/// The dynamic tree structure. This should be considered private data.
/// It is placed here for performance reasons.
typedef struct r3DynamicTree
{
	/// The dynamic tree version. Always the first field. Useful
	/// if the tree is serialized.
	uint64_t version;

	/// Array of nodes. The root is at index zero and index 1 is empty.
	/// Otherwise siblings are paired at even indices. Has holes for free node pairs.
	r3TreeNode* nodes;

	/// Parent index per node. The free list is interweaved.
	int32_t* parents;

	/// Proxy data split from node array as cold data.
	r3TreeProxy* proxies;

	/// Every allocated node has a lower index than this.
	int32_t nodeEnd;

	/// The allocated node space
	int32_t nodeCapacity;

	/// Free pairs below nodeEnd
	int32_t pairFreeList;

	/// Number of proxies created
	int32_t proxyCount;

	/// The allocated proxy space
	int32_t proxyCapacity;

	/// Proxy free list
	int32_t proxyFreeList;

	/// Array of nodes for rebuild.
	r3TreeNode* swapNodes;

	/// Leaf indices for rebuild
	int32_t* leafIndices;

	/// Leaves for the rebuild. May represent a proxy or a retained subtree.
	r3TreeNode* leafNodes;

	/// Leaf bounding boxes for rebuild
	r3AABB* leafBoxes;

	/// Leaf bounding box centers for rebuild
	r3Vec3* leafCenters;

	/// Bins for sorting during rebuild
	int32_t* binIndices;

	/// Allocated space for rebuilding
	int32_t rebuildCapacity;

	/// Rebuild orders the nodes so the children follow parents. Cache friendly for queries
	/// and refitting. The order can be disrupted by proxy creation.
	bool dfsOrdered;
} r3DynamicTree;

/// These are performance results returned by dynamic tree queries.
typedef struct r3TreeStats
{
	/// Number of internal nodes visited during the query
	int nodeVisits;

	/// Number of leaf nodes visited during the query
	int leafVisits;
} r3TreeStats;

/// This function receives proxies found in the AABB query.
/// @return true if the query should continue
typedef bool r3TreeQueryCallbackFcn( int proxyId, uint64_t userData, void* context );

/// This function receives the minimum distance squared so far and proxy to check in the closest
/// query.
/// @return minimum distance squared to user objects in the proxy
typedef float r3TreeQueryClosestCallbackFcn( float distanceSqrMin, int proxyId, uint64_t userData,
											 void* context );

/// This function receives clipped AABB cast input for a proxy. The function returns the new cast
/// fraction.
/// - return a value of 0 to terminate the cast
/// - return a value less than input->maxFraction to clip the cast
/// - return a value of input->maxFraction to continue the cast without clipping
typedef float r3TreeBoxCastCallbackFcn( const r3BoxCastInput* input, int proxyId, uint64_t userData,
										void* context );

/// This function receives clipped ray cast input for a proxy. The function
/// returns the new ray fraction.
/// - return a value of 0 to terminate the ray cast
/// - return a value less than input->maxFraction to clip the ray
/// - return a value of input->maxFraction to continue the ray cast without clipping
typedef float r3TreeRayCastCallbackFcn( const r3RayCastInput* input, int proxyId, uint64_t userData,
										void* context );

/**@}*/ // tree

/**
 * @defgroup character Character Mover
 * Character movement solver
 * @{
 */

/// The plane between a character mover and a shape
typedef struct r3PlaneResult
{
	/// Outward pointing plane.
	r3Plane plane;

	/// Closest point on the shape. May not be unique.
	r3Vec3 point;

	/// The index of the mesh or height field triangle hit.
	int triangleIndex;

	/// The index of the compound child shape.
	int childIndex;

	/// The material index.
	int materialIndex;

} r3PlaneResult;

/// These are collision planes that can be fed to r3SolvePlanes. Normally
/// this is assembled by the user from plane results in r3PlaneResult.
typedef struct r3CollisionPlane
{
	/// The collision plane between the mover and some shape.
	r3Plane plane;

	/// Setting this to FLT_MAX makes the plane as rigid as possible. Lower values can
	/// make the plane collision soft. Usually in meters.
	float pushLimit;

	/// The push on the mover determined by r3SolvePlanes. Usually in meters.
	float push;

	/// Indicates if r3ClipVector should clip against this plane. Should be false for soft
	/// collision.
	bool clipVelocity;
} r3CollisionPlane;

/// Result returned by r3SolvePlanes.
typedef struct r3PlaneSolverResult
{
	/// The final relative translation.
	r3Vec3 delta;

	/// The number of iterations used by the plane solver. For diagnostics.
	int iterationCount;
} r3PlaneSolverResult;

/// Body plane result for movers.
typedef struct r3BodyPlaneResult
{
	/// The shape id on the body.
	r3ShapeId shapeId;

	/// The plane result.
	r3PlaneResult result;
} r3BodyPlaneResult;

/// Body time of impact result for movers.
typedef struct r3BodyTOIResult
{
	/// The hit point in world space.
	r3Pos point;

	/// The hit normal. Points from the body to the mover.
	r3Vec3 normal;

	/// The sweep time of the collision.
	float fraction;

	/// The hit shape.
	r3ShapeId shapeId;
} r3BodyTOIResult;

/// Used to collect collision planes for character movers.
/// Return true to continue gathering planes.
typedef bool r3PlaneResultFcn( r3ShapeId shapeId, const r3PlaneResult* plane, int planeCount,
							   void* context );

/// Used to filter shapes for shape casting character movers.
/// Return true to accept the collision
typedef bool r3MoverFilterFcn( r3ShapeId shapeId, void* context );

/**@}*/ // mover

/**
 * @defgroup geometry Geometry
 * @brief Geometry types and algorithms
 *
 * Definitions of spheres, capsules, hulls, meshes, height fields, and compounds.
 * @{
 */

/// This holds the mass data computed for a shape.
typedef struct r3MassData
{
	/// The shape mass
	float mass;

	/// The local center of mass position.
	r3Vec3 center;

	/// The inertia tensor about the shape center of mass.
	r3Matrix3 inertia;
} r3MassData;

/**
 * @defgroup sphere Sphere
 * @brief Sphere primitive
 * @{
 */

/// A solid sphere
typedef struct r3Sphere
{
	/// The local center
	r3Vec3 center;

	/// The radius
	float radius;
} r3Sphere;

/**@}*/ // sphere

/**
 * @defgroup capsule Capsule
 * @brief Capsule primitive
 * @{
 */

/// A solid capsule can be viewed as two hemispheres connected by a cylinder.
typedef struct r3Capsule
{
	/// Local center of the first hemisphere
	r3Vec3 center1;

	/// Local center of the second hemisphere
	r3Vec3 center2;

	/// The radius of the hemispheres
	float radius;
} r3Capsule;

/**@}*/ // capsule

/**
 * @defgroup hull Convex Hull
 * @brief Convex hull primitive
 * @{
 */

/// A hull vertex. Identified by a half-edge with this vertex as its tail.
typedef struct r3HullVertex
{
	/// A half-edge that has this vertex as the origin
	/// Can be used along with edge twins and winding order
	/// to traverse all the edges connected to this vertex.
	uint8_t edge;
} r3HullVertex;

/// Half-edge for hull data structure
typedef struct r3HullHalfEdge
{
	/// Next edge index CCW
	uint8_t next;

	/// Twin edge index
	uint8_t twin;

	/// index of origin vertex and point
	uint8_t origin;

	/// Face to the left of this edge
	uint8_t face;
} r3HullHalfEdge;

/// A hull face. Hulls use a half-edge data structure, so a face
/// can be determined from a single half-edge index.
typedef struct r3HullFace
{
	/// An arbitrary half-edge on this face
	uint8_t edge;
} r3HullFace;

/// 64-bit hull version. Useful for validating serialized data.
#define R3_HULL_VERSION 0x6B1E39D4A87C25F3ull

/// A convex hull.
/// @note This data structure has data hanging off the end and cannot be directly copied.
typedef struct r3HullData
{
	/// Version must be first and match R3_HULL_VERSION
	uint64_t version;

	/// Hash of this hull (this field is zero when the hash is computed).
	uint64_t hash;

	/// Axis-aligned box in local space.
	r3AABB aabb;

	/// Surface area, typically in squared meters.
	float surfaceArea;

	/// Volume, typically in m^3.
	float volume;

	/// The radius of the largest sphere at the center.
	float innerRadius;

	/// The local centroid.
	r3Vec3 center;

	/// The inertia tensor about the centroid.
	r3Matrix3 centralInertia;

	/// The vertex count.
	int32_t vertexCount;

	/// Offset of the vertex array in bytes from the struct address.
	int32_t vertexOffset;

	/// Offset of the point array in bytes from the struct address.
	int32_t pointOffset;

	/// This is the half-edge count (double the edge count).
	int32_t edgeCount;

	/// Offset of the edge array in bytes from the struct address.
	int32_t edgeOffset;

	/// The face count. Hulls faces are convex polygons.
	int32_t faceCount;

	/// Offset of the face plane array in bytes from the struct address.
	int32_t planeOffset;

	/// Offset of the face array in bytes from the struct address.
	int32_t faceOffset;

	/// Offset of structure of array (SOA) vertices.
	int32_t soaVertexOffset;

	/// Offset of structure of array (SOA) unit normal vectors.
	int32_t soaNormalOffset;

	/// Offset of dot(n1, n2) for each full edge.
	int32_t edgeCosineOffset;

	/// The total number of bytes for this hull.
	int32_t byteCount;

	/// Explicit padding for determinism.
	int32_t padding;

	/// Any padding must be explicit.
} r3HullData;

/// Efficient box hull
typedef struct r3BoxHull
{
	/// The embedded hull. So the offsets index into the arrays that follow.
	r3HullData base;
	r3HullVertex boxVertices[8]; ///< Box vertices.
	r3Vec3 boxPoints[8];		 ///< Box points.
	r3HullHalfEdge boxEdges[24]; ///< Box half-edges.
	r3Plane boxPlanes[6];		 ///< Box face planes.
	r3HullFace boxFaces[6];		 ///< Box faces.
	uint8_t padding[2];			 ///< Explicit padding.
	float vx[8];				 ///< vertex x
	float vy[8];				 ///< vertex y
	float vz[8];				 ///< vertex z
	float nx[8];				 ///< normal x, padded to multiple of 8
	float ny[8];				 ///< normal y, padded to multiple of 8
	float nz[8];				 ///< normal z, padded to multiple of 8
	float edgeCosines[12];		 ///< dot(n1, n2) for each full edge.
} r3BoxHull;

/**@}*/ // hull

/**
 * @defgroup mesh Triangle Mesh
 * @brief Triangle mesh collision shape
 * @{
 */

/// This is used to create a re-usable collision mesh. No pointers
/// are held to this data in r3MeshData. So all this data can be temporary.
typedef struct r3MeshDef
{
	/// Triangle vertices.
	r3Vec3* vertices;

	/// Stride between vertices. Use 0 for contiguous vertices.
	size_t stride;

	/// Triangle vertex indices. 3 for each triangle. CCW winding unless CW is indicated below.
	int32_t* indices;

	/// Triangle material index. 1 per triangle. Indexes into r3ShapeDef::materials.
	/// This allows different run-time material data to be associated with different
	/// instances of this mesh.
	uint8_t* materialIndices;

	/// Tolerance for vertex welding in length units.
	float weldTolerance;

	/// The vertex count. Must be 3 or more.
	int vertexCount;

	/// The triangle count. Must be 1 or more.
	int triangleCount;

	/// Optionally weld nearby vertices.
	bool weldVertices;

	/// Use the median split instead of SAH to speed up mesh creation. Good
	/// for meshes that are structured like a grid.
	bool useMedianSplit;

	/// Compute triangle adjacency information using shared edges
	bool identifyEdges;

	/// Input indices have clockWise winding order.
	bool clockWiseWinding;
} r3MeshDef;

/// 64-bit mesh version. Useful for validating serialized data.
#define R3_MESH_VERSION 0xAAAB9A00F1A8AAF7ull

/// Triangle mesh edge flags.
typedef enum r3MeshEdgeFlags
{
	r3_concaveEdge1 = 0x01,
	r3_concaveEdge2 = 0x02,
	r3_concaveEdge3 = 0x04,

	r3_inverseConcaveEdge1 = 0x10,
	r3_inverseConcaveEdge2 = 0x20,
	r3_inverseConcaveEdge3 = 0x40,

	r3_allConcaveEdges = r3_concaveEdge1 | r3_concaveEdge2 | r3_concaveEdge3,

	r3_flatEdge1 = r3_concaveEdge1 | r3_inverseConcaveEdge1,
	r3_flatEdge2 = r3_concaveEdge2 | r3_inverseConcaveEdge2,
	r3_flatEdge3 = r3_concaveEdge3 | r3_inverseConcaveEdge3,

	r3_allFlatEdges = r3_flatEdge1 | r3_flatEdge2 | r3_flatEdge3,

} r3MeshEdgeFlags;

/// A mesh triangle.
typedef struct r3MeshTriangle
{
	int32_t index1; ///< Index of vertex 1.
	int32_t index2; ///< Index of vertex 2.
	int32_t index3; ///< Index of vertex 3.
} r3MeshTriangle;

/// A mesh BVH node.
typedef struct r3MeshNode
{
	/// The lower bound of the node AABB. Strategic placement for SIMD.
	r3Vec3 lowerBound;

	/// Anonymous union.
	union
	{
		/// Internal node
		struct
		{
			/// Split axis. 0, 1, or 2.
			uint32_t axis : 2;
			/// Offset of the second child node.
			uint32_t childOffset : 30;
		} asNode;

		/// Leaf node
		struct
		{
			/// Aligned with axis above and has value of 3 if this is a leaf.
			uint32_t type : 2;

			/// The number of triangles for this leaf node.
			uint32_t triangleCount : 30;
		} asLeaf;
	} data;

	/// The upper bound of the node AABB.  Strategic placement for SIMD.
	r3Vec3 upperBound;

	/// The index of the leaf triangles.
	uint32_t triangleOffset;
} r3MeshNode;

/// This is a sorted triangle collision bounding volume hierarchy.
/// @note This struct has data hanging off the end and cannot be directly copied.
typedef struct r3MeshData
{
	/// Version must be first.
	uint64_t version;

	/// Hash of this mesh (this field is zero when the hash is computed)
	uint64_t hash;

	/// The total number of bytes for this mesh.
	int32_t byteCount;

	/// Local axis-aligned box.
	r3AABB bounds;

	/// Combined surface area of all triangles. Single-sided.
	float surfaceArea;

	/// The height of the bounding volume hierarchy.
	int32_t treeHeight;

	/// The number of degenerate triangles. Diagnostic.
	int32_t degenerateCount;

	/// Offset of the node array in bytes from the struct address.
	int32_t nodeOffset;

	/// The number of BVH nodes.
	int32_t nodeCount;

	/// Offset of the vertex array in bytes from the struct address.
	int32_t vertexOffset;

	/// The number of vertices.
	int32_t vertexCount;

	/// Offset of the triangle array in bytes from the struct address.
	int32_t triangleOffset;

	/// The number of triangles.
	int32_t triangleCount;

	/// Offset of the material array in bytes from the struct address.
	int32_t materialOffset;

	/// The number of materials.
	int32_t materialCount;

	/// Offset of the triangle flag array in bytes from the struct address.
	int32_t flagsOffset;

	/// Explicit padding.
	int32_t padding;
} r3MeshData;

/// This allows mesh data to be re-used with different scales.
typedef struct r3Mesh
{
	/// Immutable pointer to the mesh data.
	const r3MeshData* data;

	/// This scale may be non-uniform and have negative components. However,
	/// no component may be very small in magnitude.
	r3Vec3 scale;
} r3Mesh;

/**@}*/ // mesh

/**
 * @defgroup height_field Height Field
 * @brief Height field collision shape
 * @{
 */

/// Data used to create a height field. No pointers are held to this data.
typedef struct r3HeightFieldDef
{
	/// Grid point heights
	/// count = countX * countZ
	float* heights;

	/// Grid cell material
	/// A value of 0xFF is reserved for holes
	/// count = (countX - 1) * (countZ - 1)
	uint8_t* materialIndices;

	/// The height field scale. All components must be positive values.
	r3Vec3 scale;

	/// The number of grid lines along the x-axis.
	int countX;

	/// The number of grid lines along the z-axis.
	int countZ;

	/// Global minimum and maximum heights used for quantization. This is important
	/// if you want height fields to be placed next to each other and line up exactly.
	/// In that case, both height fields should use the same minimum and maximum heights.
	/// All height values are clamped to this range.
	/// These values are in unscaled space.
	float globalMinimumHeight;

	/// The maximum.
	float globalMaximumHeight;

	/// Use clock-wise winding. This effectively inverts the height-field along the y-axis.
	bool clockwiseWinding;
} r3HeightFieldDef;

/// This material index is used to designate holes in a height field.
#define R3_HEIGHT_FIELD_HOLE 0xFF

/// 64-bit height-field version. Useful for validating serialized data.
#define R3_HEIGHT_FIELD_VERSION 0x8E41E5FB084848F8ull

/// A height field with compressed storage.
/// @note This data structure has data hanging off the end and cannot be directly copied.
typedef struct r3HeightFieldData
{
	/// Version must be first and match R3_HEIGHT_FIELD_VERSION
	uint64_t version;

	/// Hash of this height field (this field is zero when the hash is computed).
	uint64_t hash;

	/// The total number of bytes for this height field.
	int byteCount;

	/// The local axis-aligned bounding box.
	r3AABB aabb;

	/// The minimum y value.
	float minHeight;

	/// The maximum y value
	float maxHeight;

	/// The quantization scale.
	float heightScale;

	/// The overall scale.
	r3Vec3 scale;

	/// The number of grid columns along the local x-axis.
	int32_t columnCount;

	/// The number of grid rows along the local z-axis.
	int32_t rowCount;

	/// Offset of the compressed height array in bytes from the struct address.
	/// uint16_t, one per grid point.
	int32_t heightsOffset;

	/// Offset of the material index array in bytes from the struct address.
	/// uint8_t, one per cell.
	int32_t materialOffset;

	/// Offset of the flag array in bytes from the struct address.
	/// uint8_t, one per triangle.
	int32_t flagsOffset;

	/// Triangle winding.
	uint8_t clockwise;

	/// Explicit padding.
	uint8_t padding[7];
} r3HeightFieldData;

/**@}*/ // height_field

/**
 * @defgroup compound Compound
 * @brief Compound collision shape
 * @{
 */

/// Definition for a capsule in a compound shape.
typedef struct r3CompoundCapsuleDef
{
	/// Local capsule.
	r3Capsule capsule;

	/// Material properties.
	r3SurfaceMaterial material;
} r3CompoundCapsuleDef;

/// Definition for a convex hull in a compound shape.
typedef struct r3CompoundHullDef
{
	/// Shared hull.
	const r3HullData* hull;

	/// Transform of the shared hull into compound local space.
	r3Transform transform;

	/// Material properties.
	r3SurfaceMaterial material;
} r3CompoundHullDef;

/// Definition for a triangle mesh in a compound shape.
typedef struct r3CompoundMeshDef
{
	/// Shared mesh.
	const r3MeshData* meshData;

	/// Transform of the shared mesh into compound local space.
	r3Transform transform;

	/// Local space non-uniform mesh scale. May have negative components.
	r3Vec3 scale;

	/// Material properties.
	/// This array must line up with the material indices on the triangles.
	const r3SurfaceMaterial* materials;

	/// Number of materials.
	int materialCount;
} r3CompoundMeshDef;

/// Definition for a sphere in a compound shape.
typedef struct r3CompoundSphereDef
{
	/// Local sphere.
	r3Sphere sphere;

	/// Material properties.
	r3SurfaceMaterial material;
} r3CompoundSphereDef;

/// Definition for creating a compound shape. All this data is fully cloned
/// into the run-time compound shape.
typedef struct r3CompoundDef
{
	/// Capsule instances.
	r3CompoundCapsuleDef* capsules;

	/// Number of capsules.
	int capsuleCount;

	/// Hulls instances.
	r3CompoundHullDef* hulls;

	/// Number of hull instances.
	int hullCount;

	/// Mesh instances.
	r3CompoundMeshDef* meshes;

	/// Number of mesh instances.
	int meshCount;

	/// Sphere instances.
	r3CompoundSphereDef* spheres;

	/// Number of spheres.
	int sphereCount;
} r3CompoundDef;

/// The baked compound version depends on the mesh and hull versions.
#define R3_COMPOUND_VERSION ( 0x9E4B17D3A25C68F1ull ^ R3_MESH_VERSION ^ R3_HULL_VERSION )

/// The data for a baked compound shape. This is a potentially large yet highly optimized
/// data structure. It can contain thousands of child shapes, yet at runtime it populates
/// into the world as a single shape in the runtime broad-phase.
/// This data structure has data living off the end and must be accessed using offsets.
/// Accessors are provided for user relevant data.
/// Note: you don't need to use this to create runtime compounds. For runtime compounds you can
/// add multiple shapes to a body using the regular shape creation functions.
typedef struct r3CompoundData
{
	/// The compound version is always first.
	uint64_t version;

	/// The total number of bytes for this compound.
	int byteCount;

	// Bounds of the tree.
	r3AABB bounds;

	// Tree height for diagnostics.
	int treeHeight;

	/// Offset of the tree node array in bytes from the struct address.
	int nodeOffset;

	// The number of tree nodes.
	int nodeCount;

	/// Offset of the material array in bytes from the struct address.
	int materialOffset;

	/// The number of materials.
	int materialCount;

	/// Offset of the capsule array in bytes from the struct address.
	int capsuleOffset;

	/// The number of capsules.
	int capsuleCount;

	/// Offset of the hull instance array in bytes from the struct address.
	int hullOffset;

	/// The number of hull instances.
	int hullCount;

	/// The number of unique hulls. Diagnostic.
	int sharedHullCount;

	/// Offset of the mesh instance array in bytes from the struct address.
	int meshOffset;

	/// The number of mesh instances.
	int meshCount;

	/// The number of unique meshes. Diagnostic.
	int sharedMeshCount;

	/// Offset of the sphere array in bytes from the struct address.
	int sphereOffset;

	/// The number of spheres.
	int sphereCount;
} r3CompoundData;

/// A capsule that lives in a compound.
typedef struct r3CompoundCapsule
{
	/// Local capsule.
	r3Capsule capsule;

	/// Index to a shared material.
	uint16_t materialIndex;

	/// Padding for determinism.
	uint16_t padding;
} r3CompoundCapsule;

/// A hull that lives in a compound.
typedef struct r3CompoundHull
{
	/// Pointer to the unique shared hull.
	const r3HullData* hull;

	/// The transform of this hull instance.
	r3Transform transform;

	/// Index to a shared material.
	uint16_t materialIndex;

	/// Padding for determinism.
	uint16_t padding;
} r3CompoundHull;

/// A mesh with non-uniform scale that lives in a compound.
typedef struct r3CompoundMesh
{
	/// Pointer to the unique shared mesh.
	const r3MeshData* meshData;

	/// The transform of this mesh instance.
	r3Transform transform;

	/// Non-uniform scale of this mesh instance.
	r3Vec3 scale;

	/// This is used to access the surface material from r3GetCompoundMaterials.
	/// Requires an extra level of indirection.
	/// materialIndex = materialIndices[triangle->materialIndex]
	const uint16_t* materialIndices;

	/// The number of materials. 1 for convex hapes.
	int materialCount;
} r3CompoundMesh;

/// A sphere that lives in a compound.
typedef struct r3CompoundSphere
{
	/// Local sphere.
	r3Sphere sphere;

	/// Index to a shared material.
	uint16_t materialIndex;

	/// Padding for determinism.
	uint16_t padding;
} r3CompoundSphere;

/// Child shape of a compound
typedef struct r3ChildShape
{
	/// Tagged union.
	union
	{
		r3Capsule capsule;		///< Capsule.
		const r3HullData* hull; ///< Hull.
		r3Mesh mesh;			///< Mesh.
		r3Sphere sphere;		///< Sphere.
	};

	/// Transform of the shape into compound local space.
	r3Transform transform;

	/// Material indices. Index 0 is used for convex shapes.
	const uint16_t* materialIndices;

	/// The number of materials. This is one for convex shapes. For
	/// meshes it is determined by the maximum triangle material index.
	int materialCount;

	/// The shape type (union tag).
	r3ShapeType type;
} r3ChildShape;

/// Callback for compound overlap queries.
typedef bool r3CompoundQueryFcn( const r3CompoundData* compound, int childIndex, void* context );

/**@}*/ // compound

/**@}*/ // geometry

/**
 * @defgroup collision Shape Collision
 * Collide pairs of shapes.
 * @{
 */

/// A manifold point is a contact point belonging to a contact manifold.
/// It holds details related to the geometry and dynamics of the contact points.
/// ReBox3d uses speculative collision so some contact points may be separated.
/// You may use the maxNormalImpulse to determine if there was an interaction during
/// the time step.
typedef struct r3ManifoldPoint
{
	/// Location of the contact point relative to the bodyA center of mass in world space.
	r3Vec3 anchorA;

	/// Location of the contact point relative to the bodyB center of mass in world space.
	r3Vec3 anchorB;

	/// The separation of the contact point, negative if penetrating
	float separation;

	/// The impulse along the manifold normal vector. Since ReBox3d uses sub-stepping, this is
	/// result from the final sub-step.
	float normalImpulse;

	/// The total normal impulse applied across sub-stepping and restitution. This is important
	/// to identify speculative contact points that had an interaction in the time step.
	/// This includes the warm starting impulse, the sub-step delta impulse, and the restitution
	/// impulse.
	float totalNormalImpulse;

	/// Relative normal velocity pre-solve. Negative when approaching. This is only
	/// computed if hit events are enabled.
	float normalVelocity;

	/// Cached separation used for contact recycling
	float baseSeparation;

	/// Local point for matching
	/// Uniquely identifies a contact point between two shapes
	uint32_t featureId;

	/// Triangle index if one of the shapes is a mesh or height field
	int triangleIndex;

	/// Did this contact point exist in the previous step?
	bool persisted;
} r3ManifoldPoint;

/// A contact manifold describes the contact points between colliding shapes.
/// @note ReBox3d uses speculative collision so some contact points may be separated.
typedef struct r3Manifold
{
	/// The manifold points. There may be 1 to 4 valid points.
	r3ManifoldPoint points[R3_MAX_MANIFOLD_POINTS];

	/// The unit normal vector in world space, points from shape A to shape B
	r3Vec3 normal;

	/// Central friction angular impulse (applied about the normal)
	float twistImpulse;

	/// Central friction linear impulse
	r3Vec3 frictionImpulse;

	/// Rolling resistance angular impulse
	r3Vec3 rollingImpulse;

	/// The number of contact points, will be 0 to 4
	int pointCount;

} r3Manifold;

/// Cached separating axis feature.
typedef enum
{
	r3_invalidAxis = 0,
	r3_backsideAxis,
	r3_faceAxisA,
	r3_faceAxisB,
	r3_edgePairAxis,
	r3_closestPointsAxis,

	/// These are for testing
	r3_manualFaceAxisA,
	r3_manualFaceAxisB,
	r3_manualEdgePairAxis,
} r3SeparatingFeature;

/// Cached triangle feature.
typedef enum
{
	r3_featureNone = 0,
	r3_featureTriangleFace,
	r3_featureHullFace,
	/// v1-v2
	r3_featureEdge1,
	/// v2-v3
	r3_featureEdge2,
	/// v3-v1
	r3_featureEdge3,
	r3_featureVertex1,
	r3_featureVertex2,
	r3_featureVertex3
} r3TriangleFeature;

/// Separating axis test cache. Provides temporal acceleration of collision routines.
typedef struct
{
	/// The separation when the cache is populated. Negative for overlap.
	float separation;

	/// r3SeparatingFeature.
	uint8_t type;

	/// Index of the feature on shape A.
	uint8_t indexA;

	/// Index of the feature on shape B.
	uint8_t indexB;

	/// Was the cache re-used?
	uint8_t hit;
} r3SATCache;

/// Contact points are always the result of two edges intersecting.
/// It can be two edges of the same shape, which is just a shape vertex.
/// Or a contact point can be the result of two edges crossing from different shapes.
/// This is designed to support hull versus hull, but it is adapted to work
/// with all shape types. The feature pair is used to identify contact points
/// for temporal coherence and warm starting.
typedef struct r3FeaturePair
{
	/// Incoming type (either edge on shape A or shape B)
	uint8_t owner1;
	/// Incoming edge index (into associated shape array)
	uint8_t index1;
	/// Outgoing type (either edge on shape A or shape B)
	uint8_t owner2;
	/// Outgoing edge index (into associated shape array)
	uint8_t index2;
} r3FeaturePair;

/// A local manifold point and normal in frame A.
typedef struct r3LocalManifoldPoint
{
	/// Local point in frame A.
	r3Vec3 point;

	/// The contact point separation. Negative for overlap.
	float separation;

	/// The feature pair for this point.
	r3FeaturePair pair;

	/// The triangle index when collide with a mesh or height-field.
	int triangleIndex;
} r3LocalManifoldPoint;

/// A local manifold with no dynamic information. Used by r3Collide functions.
typedef struct r3LocalManifold
{
	/// Local normal in frame A.
	r3Vec3 normal;

	/// The triangle normal.
	r3Vec3 triangleNormal;

	/// The manifold points. From a point buffer.
	r3LocalManifoldPoint* points;

	/// The number of manifold points. Only bounded by the buffer capacity.
	int pointCount;

	/// The index of the triangle.
	int triangleIndex;

	int i1; ///< Vertex 1 index.
	int i2; ///< Vertex 2 index.
	int i3; ///< Vertex 3 index.

	/// The squared distance of a sphere from a triangle. For ghost collision reduction.
	float squaredDistance;

	/// The triangle feature involved.
	r3TriangleFeature feature;

	/// r3MeshEdgeFlags.
	int triangleFlags;
} r3LocalManifold;

/**@}*/ // collision

/**
 * @defgroup debug_draw Debug Draw
 * @{
 */

/// These colors are used for debug draw and mostly match the named SVG colors.
/// See https://www.rapidtables.com/web/color/index.html
/// https://johndecember.com/html/spec/colorsvg.html
/// https://upload.wikimedia.org/wikipedia/commons/2/2b/SVG_Recognized_color_keyword_names.svg
typedef enum r3HexColor
{
	r3_colorAliceBlue = 0xF0F8FF,
	r3_colorAntiqueWhite = 0xFAEBD7,
	r3_colorAqua = 0x00FFFF,
	r3_colorAquamarine = 0x7FFFD4,
	r3_colorAzure = 0xF0FFFF,
	r3_colorBeige = 0xF5F5DC,
	r3_colorBisque = 0xFFE4C4,
	r3_colorBlack = 0x000000,
	r3_colorBlanchedAlmond = 0xFFEBCD,
	r3_colorBlue = 0x0000FF,
	r3_colorBlueViolet = 0x8A2BE2,
	r3_colorBrown = 0xA52A2A,
	r3_colorBurlywood = 0xDEB887,
	r3_colorCadetBlue = 0x5F9EA0,
	r3_colorChartreuse = 0x7FFF00,
	r3_colorChocolate = 0xD2691E,
	r3_colorCoral = 0xFF7F50,
	r3_colorCornflowerBlue = 0x6495ED,
	r3_colorCornsilk = 0xFFF8DC,
	r3_colorCrimson = 0xDC143C,
	r3_colorCyan = 0x00FFFF,
	r3_colorDarkBlue = 0x00008B,
	r3_colorDarkCyan = 0x008B8B,
	r3_colorDarkGoldenRod = 0xB8860B,
	r3_colorDarkGray = 0xA9A9A9,
	r3_colorDarkGreen = 0x006400,
	r3_colorDarkKhaki = 0xBDB76B,
	r3_colorDarkMagenta = 0x8B008B,
	r3_colorDarkOliveGreen = 0x556B2F,
	r3_colorDarkOrange = 0xFF8C00,
	r3_colorDarkOrchid = 0x9932CC,
	r3_colorDarkRed = 0x8B0000,
	r3_colorDarkSalmon = 0xE9967A,
	r3_colorDarkSeaGreen = 0x8FBC8F,
	r3_colorDarkSlateBlue = 0x483D8B,
	r3_colorDarkSlateGray = 0x2F4F4F,
	r3_colorDarkTurquoise = 0x00CED1,
	r3_colorDarkViolet = 0x9400D3,
	r3_colorDeepPink = 0xFF1493,
	r3_colorDeepSkyBlue = 0x00BFFF,
	r3_colorDimGray = 0x696969,
	r3_colorDodgerBlue = 0x1E90FF,
	r3_colorFireBrick = 0xB22222,
	r3_colorFloralWhite = 0xFFFAF0,
	r3_colorForestGreen = 0x228B22,
	r3_colorFuchsia = 0xFF00FF,
	r3_colorGainsboro = 0xDCDCDC,
	r3_colorGhostWhite = 0xF8F8FF,
	r3_colorGold = 0xFFD700,
	r3_colorGoldenRod = 0xDAA520,
	r3_colorGray = 0x808080,
	r3_colorGreen = 0x008000,
	r3_colorGreenYellow = 0xADFF2F,
	r3_colorHoneyDew = 0xF0FFF0,
	r3_colorHotPink = 0xFF69B4,
	r3_colorIndianRed = 0xCD5C5C,
	r3_colorIndigo = 0x4B0082,
	r3_colorIvory = 0xFFFFF0,
	r3_colorKhaki = 0xF0E68C,
	r3_colorLavender = 0xE6E6FA,
	r3_colorLavenderBlush = 0xFFF0F5,
	r3_colorLawnGreen = 0x7CFC00,
	r3_colorLemonChiffon = 0xFFFACD,
	r3_colorLightBlue = 0xADD8E6,
	r3_colorLightCoral = 0xF08080,
	r3_colorLightCyan = 0xE0FFFF,
	r3_colorLightGoldenRodYellow = 0xFAFAD2,
	r3_colorLightGray = 0xD3D3D3,
	r3_colorLightGreen = 0x90EE90,
	r3_colorLightPink = 0xFFB6C1,
	r3_colorLightSalmon = 0xFFA07A,
	r3_colorLightSeaGreen = 0x20B2AA,
	r3_colorLightSkyBlue = 0x87CEFA,
	r3_colorLightSlateGray = 0x778899,
	r3_colorLightSteelBlue = 0xB0C4DE,
	r3_colorLightYellow = 0xFFFFE0,
	r3_colorLime = 0x00FF00,
	r3_colorLimeGreen = 0x32CD32,
	r3_colorLinen = 0xFAF0E6,
	r3_colorMagenta = 0xFF00FF,
	r3_colorMaroon = 0x800000,
	r3_colorMediumAquaMarine = 0x66CDAA,
	r3_colorMediumBlue = 0x0000CD,
	r3_colorMediumOrchid = 0xBA55D3,
	r3_colorMediumPurple = 0x9370DB,
	r3_colorMediumSeaGreen = 0x3CB371,
	r3_colorMediumSlateBlue = 0x7B68EE,
	r3_colorMediumSpringGreen = 0x00FA9A,
	r3_colorMediumTurquoise = 0x48D1CC,
	r3_colorMediumVioletRed = 0xC71585,
	r3_colorMidnightBlue = 0x191970,
	r3_colorMintCream = 0xF5FFFA,
	r3_colorMistyRose = 0xFFE4E1,
	r3_colorMoccasin = 0xFFE4B5,
	r3_colorNavajoWhite = 0xFFDEAD,
	r3_colorNavy = 0x000080,
	r3_colorOldLace = 0xFDF5E6,
	r3_colorOlive = 0x808000,
	r3_colorOliveDrab = 0x6B8E23,
	r3_colorOrange = 0xFFA500,
	r3_colorOrangeRed = 0xFF4500,
	r3_colorOrchid = 0xDA70D6,
	r3_colorPaleGoldenRod = 0xEEE8AA,
	r3_colorPaleGreen = 0x98FB98,
	r3_colorPaleTurquoise = 0xAFEEEE,
	r3_colorPaleVioletRed = 0xDB7093,
	r3_colorPapayaWhip = 0xFFEFD5,
	r3_colorPeachPuff = 0xFFDAB9,
	r3_colorPeru = 0xCD853F,
	r3_colorPink = 0xFFC0CB,
	r3_colorPlum = 0xDDA0DD,
	r3_colorPowderBlue = 0xB0E0E6,
	r3_colorPurple = 0x800080,
	r3_colorRebeccaPurple = 0x663399,
	r3_colorRed = 0xFF0000,
	r3_colorRosyBrown = 0xBC8F8F,
	r3_colorRoyalBlue = 0x4169E1,
	r3_colorSaddleBrown = 0x8B4513,
	r3_colorSalmon = 0xFA8072,
	r3_colorSandyBrown = 0xF4A460,
	r3_colorSeaGreen = 0x2E8B57,
	r3_colorSeaShell = 0xFFF5EE,
	r3_colorSienna = 0xA0522D,
	r3_colorSilver = 0xC0C0C0,
	r3_colorSkyBlue = 0x87CEEB,
	r3_colorSlateBlue = 0x6A5ACD,
	r3_colorSlateGray = 0x708090,
	r3_colorSnow = 0xFFFAFA,
	r3_colorSpringGreen = 0x00FF7F,
	r3_colorSteelBlue = 0x4682B4,
	r3_colorTan = 0xD2B48C,
	r3_colorTeal = 0x008080,
	r3_colorThistle = 0xD8BFD8,
	r3_colorTomato = 0xFF6347,
	r3_colorTurquoise = 0x40E0D0,
	r3_colorViolet = 0xEE82EE,
	r3_colorWheat = 0xF5DEB3,
	r3_colorWhite = 0xFFFFFF,
	r3_colorWhiteSmoke = 0xF5F5F5,
	r3_colorYellow = 0xFFFF00,
	r3_colorYellowGreen = 0x9ACD32,

	r3_colorBox2DRed = 0xDC3132,
	r3_colorBox2DBlue = 0x30AEBF,
	r3_colorBox2DGreen = 0x8CC924,
	r3_colorBox2DYellow = 0xFFEE8C
} r3HexColor;

/// Debug draw material preset. Optionally packed into the unused high byte of a
/// r3HexColor (or r3SurfaceMaterial::customColor) to drive the renderer's PBR
/// roughness and metalness. The low 24 bits stay RGB, so a plain 0xRRGGBB color
/// reads as r3_debugMaterialDefault and keeps the renderer's per-body-type look.
typedef enum r3DebugMaterial
{
	r3_debugMaterialDefault = 0,
	r3_debugMaterialMatte,
	r3_debugMaterialSoft,
	r3_debugMaterialDead,
	r3_debugMaterialGlossy,
	r3_debugMaterialMetallic
} r3DebugMaterial;

/// Pack an RGB color with a material preset for debug draw. The preset rides in
/// the high byte where the color converters ignore it.
R3_INLINE uint32_t r3MakeDebugColor( r3HexColor rgb, r3DebugMaterial material )
{
	return ( (uint32_t)rgb & 0x00FFFFFFu ) | ( (uint32_t)material << 24 );
}

/// Get the visualization color assigned to a constraint graph color slot. The last index
/// (R3_GRAPH_COLOR_COUNT - 1) is the overflow color.
R3_API r3HexColor r3GetGraphColor( int index );

/// This is sent to the user for debug shape creation. The user should know the type in case they
/// have custom sphere or capsule rendering.
typedef struct r3DebugShape
{
	/// Shape id.
	r3ShapeId shapeId;

	/// Shape type.
	r3ShapeType type;

	/// Tagged union.
	union
	{
		const r3Capsule* capsule;			  ///< Capsule shape.
		const r3CompoundData* compound;		  ///< Compound shape.
		const r3HeightFieldData* heightField; ///< Height-field shape.
		const r3HullData* hull;				  ///< Convex hull shape.
		const r3Mesh* mesh;					  ///< Mesh shape with scale.
		const r3Sphere* sphere;				  ///< Sphere shape.
	};
} r3DebugShape;

/// This struct is passed to r3World_Draw to draw a debug view of the simulation world.
/// Callbacks receive world coordinates. In large world mode the translation is double precision so
/// it stays accurate far from the origin. Shift into your own camera frame inside the callbacks.
typedef struct r3DebugDraw
{
	/// Draws a user shape. The userShape pointer is owned by the application and is known to ReBox3d
	/// as an opaque pointer returned from r3CreateDebugShapeCallback. When this is called the drawn
	/// shape has passed a culling test against drawingBounds below.
	void ( *DrawShapeFcn )( void* userShape, r3WorldTransform transform, r3HexColor color,
							void* context );

	/// Draw a line segment.
	void ( *DrawSegmentFcn )( r3Pos p1, r3Pos p2, r3HexColor color, void* context );

	/// Draw a transform. Choose your own length scale.
	void ( *DrawTransformFcn )( r3WorldTransform transform, void* context );

	/// Draw a point.
	void ( *DrawPointFcn )( r3Pos p, float size, r3HexColor color, void* context );

	/// Draw a sphere.
	void ( *DrawSphereFcn )( r3Pos p, float radius, r3HexColor color, float alpha, void* context );

	/// Draw a capsule.
	void ( *DrawCapsuleFcn )( r3Pos p1, r3Pos p2, float radius, r3HexColor color, float alpha,
							  void* context );

	/// Draw a bounding box.
	void ( *DrawBoundsFcn )( r3AABB aabb, r3HexColor color, void* context );

	/// Draw an oriented box.
	void ( *DrawBoxFcn )( r3Vec3 extents, r3WorldTransform transform, r3HexColor color,
						  void* context );

	/// Draw a string in world space
	void ( *DrawStringFcn )( r3Pos p, const char* s, r3HexColor color, void* context );

	/// World bounds to use for debug draw
	r3AABB drawingBounds;

	/// Scale to use when drawing forces
	float forceScale;

	/// Global scaling for joint drawing
	float jointScale;

	/// Option to draw shapes
	bool drawShapes;

	/// Option to draw joints
	bool drawJoints;

	/// Option to draw additional information for joints
	bool drawJointExtras;

	/// Option to draw the bounding boxes for shapes
	bool drawBounds;

	/// Option to draw the mass and center of mass of dynamic bodies
	bool drawMass;

	/// Option to draw the sleep information for dynamic and kinematic bodies
	bool drawSleep;

	/// Option to draw body names
	bool drawBodyNames;

	/// Option to draw contact points
	bool drawContacts;

	/// Draw contact anchor A or B
	bool drawAnchorA;

	/// Option to visualize the graph coloring used for contacts and joints
	bool drawGraphColors;

	/// Option to draw contact features
	bool drawContactFeatures;

	/// Option to draw contact normals
	bool drawContactNormals;

	/// Option to draw contact normal forces
	bool drawContactForces;

	/// Option to draw islands as bounding boxes
	bool drawIslands;

	/// User context that is passed as an argument to drawing callback functions
	void* context;
} r3DebugDraw;

/// Create a debug draw struct with default values.
R3_API r3DebugDraw r3DefaultDebugDraw( void );

/**@}*/ // debug_draw
