// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "recording.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct r3RecPlayer r3RecPlayer;

// A single recorded callback hit, used both as reader scratch during a query replay and as the
// per-frame draw store. For collide-mover, one hit is one plane, with planeCount and userReturnB
// replicated across a shape's planes so the replay walker can re-group and compare per shape.
typedef struct r3RecRecordedHit
{
	r3ShapeId id;
	r3Pos point;
	r3Vec3 normal;
	float fraction;
	uint64_t userMaterialId;
	int triangleIndex;
	int childIndex;
	r3PlaneResult plane; // collide-mover: this plane
	int planeCount;		 // collide-mover: planes in this hit's shape group (replicated)
	float userReturnF;	 // cast queries
	bool userReturnB;	 // overlap / collide-mover (per shape, replicated)
} r3RecRecordedHit;

// Recorded query kind, matching the public r3RecQueryType order.
typedef enum r3RecQueryKind
{
	R3_RECQ_OVERLAP_AABB,
	R3_RECQ_OVERLAP_SHAPE,
	R3_RECQ_CAST_RAY,
	R3_RECQ_CAST_SHAPE,
	R3_RECQ_CAST_RAY_CLOSEST,
	R3_RECQ_CAST_MOVER,
	R3_RECQ_COLLIDE_MOVER,
} r3RecQueryKind;

// Per-frame draw record for one query call. Self-contained (no aliased pointers) so the player's
// frameQueries array can grow with a plain memcpy. Geometry is origin relative except the overlap
// AABB, which is world space in 3D.
typedef struct r3RecDrawQuery
{
	int kind;
	uint64_t key; // identity key (hash of caller id+name), 0 = untagged
	r3QueryFilter filter;
	r3AABB aabb;								  // world-space bounds of the query, swept for casts
	r3Vec3 proxyPoints[R3_MAX_SHAPE_CAST_POINTS]; // overlap/cast shape proxy, origin relative
	int proxyCount;
	float proxyRadius;
	r3Capsule mover; // cast/collide mover, origin relative
	r3Pos origin;
	r3Vec3 translation;
	float castFraction;	   // cast-mover result fraction
	r3RayResult rayResult; // cast-ray-closest result
	r3ShapeId shape;
	int hitStart; // first hit in the player's frameHits store
	int hitCount;
} r3RecDrawQuery;

// One slot in the preloaded geometry registry. Loaded from the trailing block before any
// ops run.
typedef struct r3RegistrySlot
{
	r3GeometryKind kind;
	int byteCount;
	uint8_t* bytes; // raw bytes from the file (always freed at teardown)
} r3RegistrySlot;

// This is used to simplify the scratch buffer lifetime. Names longer than this probably
// indicate a bug.
#define R3_MAX_NAME_LENGTH 256

// Reader state threaded through the replay loop and all dispatch functions
typedef struct r3RecReader
{
	const uint8_t* data;
	int size;
	int cursor;
	r3WorldId replayWorldId;
	float lengthScale;
	bool ok;	   // false on read overrun or id mismatch, fatal stop
	bool diverged; // a StateHash failed, non-fatal
	bool legacyQueryTermination;

	// Player that owns this reader, or NULL during a headless r3ValidateReplay. Body
	// create/destroy and the bounds record fold back into it for the outliner and camera framing.
	r3RecPlayer* owner;

	// Scratch for per-triangle materials in shape defs (grown on demand, freed at teardown)
	r3SurfaceMaterial* matScratch;
	int matScratchCap;

	// Scratch for string reads. Used by r3RecR_STR to pass names to r3BodyDef and r3ShapeDef.
	char stringBuffers[4][R3_MAX_NAME_LENGTH + 1];
	int nextString;

	// Preloaded geometry registry
	r3RegistrySlot* slots;
	int slotCount;

	// Preloaded query-tag table (key -> id, name), loaded with the registry. Resolves the caller id and
	// label for the viewer. tagMap maps a key to its tag index for O(1) lookup; opaque, owned by the player.
	r3RecTag* tags;
	int tagCount;	 // tags that loaded; a truncated tail loads fewer
	int tagCapacity; // tags allocated, used to free the array
	void* tagMap;

	// Key from the QueryTag op preceding the next query, consumed by the next stash. 0 = untagged.
	uint64_t pendingQueryKey;

	// Scratch for recorded query hits; grown on demand, freed with the player.
	r3RecRecordedHit* hits;
	int hitCap;

	// Scratch for a shape-proxy point cloud read from the stream. r3ShapeProxy holds the points
	// behind a pointer, so a decoded proxy borrows this until the next proxy read or teardown.
	r3Vec3* proxyScratch;
	int proxyScratchCap;
} r3RecReader;

// Stored snapshot for fast backward seek.
typedef struct r3RecKeyframe
{
	uint8_t* image; // serialized world image at the end of this frame
	int imageSize;
	int imageCapacity; // allocation size (may exceed imageSize)
	int frame;		   // frame index this restores to
	int cursor;		   // op-stream cursor for the frame AFTER this one
	int divergeFrame;  // divergeFrame state at capture
	bool diverged;	   // rdr.diverged state at capture

	// Outliner body list as it stood at this frame, restored verbatim so ordinals are stable.
	r3BodyId* bodyIds;
	int bodyIdCount;
} r3RecKeyframe;

typedef struct r3RecPlayer
{
	uint8_t* data; // owned copy of recording bytes
	int size;
	int headerEnd;	 // first byte of op stream (past header + snapshot blob)
	int registryEnd; // end of op stream = start of registry block (or size)
	float lengthScale;
	int frame;
	int frameCount;
	float recordedDt;
	int recordedSubStepCount;
	int recordedWorkerCount; // worker count requested for the replay world
	r3AABB bounds;			 // accumulated world bounds, decoded from the trailing record
	bool atEnd;
	// Indicates all ops for the step have been consumed up to the world step op. The next sub-step
	// will clear this and perform the world step.
	bool atPreStep;
	int divergeFrame; // first frame that diverged, -1 until then

	// Outliner body list, indexed by creation ordinal. Holes (null ids) mark destroyed bodies so
	// later ordinals never shift. Snapshotted into each keyframe and the frame-0 copy, not rebuilt
	// from the world, so a stored selection survives backward seeks.
	r3BodyId* bodyIds;
	int bodyIdCount;
	int bodyIdCap;
	r3BodyId* frame0BodyIds;
	int frame0BodyIdCount;

	// Per-frame query store, reset at the top of each StepFrame and filled by the query dispatchers.
	// Drawn by r3RecPlayer_DrawFrameQueries and inspected via the public GetFrameQuery API.
	r3RecDrawQuery* frameQueries;
	int frameQueryCount;
	int frameQueryCap;
	r3RecRecordedHit* frameHits;
	int frameHitCount;
	int frameHitCap;

	// Host debug-shape callbacks applied to every world the player creates. The 3D
	// sample renderer builds GPU meshes here, so a replay world without them draws
	// nothing. Set once via r3RecPlayer_SetDebugShapeCallbacks; persisted so a world
	// rebuilt under new callbacks keeps drawing.
	r3CreateDebugShapeCallback* createDebugShape;
	r3DestroyDebugShapeCallback* destroyDebugShape;
	void* debugShapeContext;

	r3RecReader rdr;

	// Frame-0 restore image, points into the owned data copy. Restart and backward seek
	// deserialize this in place so the replay world id stays stable.
	const uint8_t* frame0Image;
	int frame0Size;

	// Keyframe ring
	r3RecKeyframe* keyframes;
	int keyframeCount;
	int keyframeCapacity;
	size_t keyframeBudget;
	size_t keyframeBytes;
	int keyframeMinInterval;
	int keyframeInterval;
	int lastKeyframeFrame;

	// Pre-populated recording used by r3SerializeWorld during keyframe capture.
	// Its registry mirrors rdr.slots so geometry ids stay stable.
	r3Recording* keyframeRec;
} r3RecPlayer;

// Read primitives
uint8_t r3RecR_U8( r3RecReader* rdr );
uint16_t r3RecR_U16( r3RecReader* rdr );
uint32_t r3RecR_U24( r3RecReader* rdr );
uint32_t r3RecR_U32( r3RecReader* rdr );
uint64_t r3RecR_U64( r3RecReader* rdr );
int32_t r3RecR_I32( r3RecReader* rdr );
float r3RecR_F32( r3RecReader* rdr );
double r3RecR_F64( r3RecReader* rdr );
bool r3RecR_BOOL( r3RecReader* rdr );
r3Vec3 r3RecR_VEC3( r3RecReader* rdr );
r3Quat r3RecR_QUAT( r3RecReader* rdr );
r3Transform r3RecR_TRANSFORM( r3RecReader* rdr );
r3Pos r3RecR_POSITION( r3RecReader* rdr );
r3WorldTransform r3RecR_WORLDXF( r3RecReader* rdr );
r3Matrix3 r3RecR_MATRIX3( r3RecReader* rdr );
r3AABB r3RecR_AABB( r3RecReader* rdr );
r3WorldId r3RecR_WORLDID( r3RecReader* rdr );
r3BodyId r3RecR_BODYID( r3RecReader* rdr );
r3ShapeId r3RecR_SHAPEID( r3RecReader* rdr );
r3JointId r3RecR_JOINTID( r3RecReader* rdr );
r3Sphere r3RecR_SPHERE( r3RecReader* rdr );
r3Capsule r3RecR_CAPSULE( r3RecReader* rdr );
uint32_t r3RecR_GEOMID( r3RecReader* rdr );
r3Filter r3RecR_FILTER( r3RecReader* rdr );
r3SurfaceMaterial r3RecR_MATERIAL( r3RecReader* rdr );
r3MassData r3RecR_MASSDATA( r3RecReader* rdr );
r3MotionLocks r3RecR_LOCKS( r3RecReader* rdr );
const char* r3RecR_STR( r3RecReader* rdr );
r3ExplosionDef r3RecR_EXPLOSIONDEF( r3RecReader* rdr );
r3BodyDef r3RecR_BODYDEF( r3RecReader* rdr );
r3ShapeDef r3RecR_SHAPEDEF( r3RecReader* rdr );
r3ParallelJointDef r3RecR_PARALLELJOINTDEF( r3RecReader* rdr );
r3DistanceJointDef r3RecR_DISTANCEJOINTDEF( r3RecReader* rdr );
r3FilterJointDef r3RecR_FILTERJOINTDEF( r3RecReader* rdr );
r3MotorJointDef r3RecR_MOTORJOINTDEF( r3RecReader* rdr );
r3PrismaticJointDef r3RecR_PRISMATICJOINTDEF( r3RecReader* rdr );
r3RevoluteJointDef r3RecR_REVOLUTEJOINTDEF( r3RecReader* rdr );
r3SphericalJointDef r3RecR_SPHERICALJOINTDEF( r3RecReader* rdr );
r3WeldJointDef r3RecR_WELDJOINTDEF( r3RecReader* rdr );
r3WheelJointDef r3RecR_WHEELJOINTDEF( r3RecReader* rdr );
r3MoverJointDef r3RecR_MOVERJOINTDEF( r3RecReader* rdr );
r3PogoJointDef r3RecR_POGOJOINTDEF( r3RecReader* rdr );
r3QueryFilter r3RecR_QUERYFILTER( r3RecReader* rdr );
r3ShapeProxy r3RecR_SHAPEPROXY( r3RecReader* rdr );
r3TreeStats r3RecR_TREESTATS( r3RecReader* rdr );
r3RayResult r3RecR_RAYRESULT( r3RecReader* rdr );
r3PlaneResult r3RecR_PLANERESULT( r3RecReader* rdr );

// Grow the reader's hit scratch to at least n entries, preserving contents. n is bounded by the
// file size since every recorded hit consumes at least one byte.
void r3RecEnsureHits( r3RecReader* rdr, int n );

// Get a geometry slot with kind validation.
r3RegistrySlot* r3RecGetSlot( r3RecReader* rdr, uint32_t id, r3GeometryKind kind );
