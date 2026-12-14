// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "container.h"
#include "core.h"

#include "rebox3d/id.h"
#include "rebox3d/math_functions.h"
#include "rebox3d/types.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// FNV-1a 64-bit constants
#define R3_SNAP_FNV_INIT 14695981039346656037ull
#define R3_SNAP_FNV_PRIME 1099511628211ull

// Mix a world position at full width so the determinism gate validates past float precision
// when the body is far from the origin.
static inline uint64_t r3FnvMixPosition( uint64_t hash, r3Pos p )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	uint64_t bx, by, bz;
	memcpy( &bx, &p.x, 8 );
	memcpy( &by, &p.y, 8 );
	memcpy( &bz, &p.z, 8 );
#else
	uint32_t fx, fy, fz;
	memcpy( &fx, &p.x, 4 );
	memcpy( &fy, &p.y, 4 );
	memcpy( &fz, &p.z, 4 );
	uint64_t bx = fx, by = fy, bz = fz;
#endif
	hash = ( hash ^ bx ) * R3_SNAP_FNV_PRIME;
	hash = ( hash ^ by ) * R3_SNAP_FNV_PRIME;
	hash = ( hash ^ bz ) * R3_SNAP_FNV_PRIME;
	return hash;
}

typedef struct r3World r3World;

// Magic 'R3RC' in little-endian: bytes B(0x42) 3(0x33) R(0x52) C(0x43)
#define R3_REC_MAGIC 0x43523342u

// Major recording version is bumped when writers change.
// Major version 6 widened the body def with the safety factor.
#define R3_REC_VERSION_MAJOR 6

// Minor tracks op-stream additions that keep the 48 byte header shape.
// Minor version 11 adds SR world and body mutators and snapshot v12.
// Minor version 12 terminates overlap and mover-plane queries across all body trees and adds snapshot v13.
#define R3_REC_QUERY_TERMINATION_VERSION 12
#define R3_REC_VERSION_MINOR R3_REC_QUERY_TERMINATION_VERSION

// File header, fixed 48 bytes. Contains the registry locator so the player
// can load geometry before replaying any ops.
typedef struct r3RecHeader
{
	uint32_t magic;			   // 'R3RC' = 0x43523342
	uint16_t versionMajor;	   // R3_REC_VERSION_MAJOR
	uint16_t versionMinor;	   // R3_REC_VERSION_MINOR
	uint8_t pointerWidth;	   // sizeof(void*), gates POD-def struct layout
	uint8_t bigEndian;		   // 0 on all supported targets
	uint8_t validationEnabled; // 1 if built with RBOX3D_VALIDATE, diagnostic only
	uint8_t reserved;
	float lengthScale; // r3GetLengthUnitsPerMeter()
	uint32_t reserved2;
	uint32_t reserved3;			// explicit pad so the 64-bit fields align with no implicit gap
	uint64_t snapshotSize;		// bytes of snapshot blob after the header (0 in Phase 1)
	uint64_t registryOffset;	// absolute offset to trailing registry block, backpatched at stop
	uint64_t registryByteCount; // size of the registry block
} r3RecHeader;

_Static_assert( sizeof( r3RecHeader ) == 48, "recording header must be 48 bytes" );

// Growable append-only byte buffer. Doubles on demand. countOnly mode tallies size without
// allocating, used to size a buffer cheaply before a second filling pass.
typedef struct r3RecBuffer
{
	uint8_t* data;
	int capacity;
	int size;
	bool countOnly;
} r3RecBuffer;

// Geometry kinds for the trailing registry section
typedef enum r3GeometryKind
{
	r3_geometryHull,
	r3_geometryMesh,
	r3_geometryHeightField,
	r3_geometryCompound,
} r3GeometryKind;

// One entry per unique geometry blob. id == index in the entries array.
// hashNext chains entries that share a content hash so dedup stays exact under a hash collision,
// which the keyframe registry depends on to never grow during capture. R3_NULL_INDEX ends the chain.
typedef struct r3GeometryEntry
{
	uint64_t contentHash;
	uint32_t id;
	r3GeometryKind kind;
	int byteCount;
	uint8_t* bytes;
	int hashNext;
} r3GeometryEntry;

r3DeclareArray( r3GeometryEntry );

// Growable array of geometry entries. Ids are array indices, so the array is serialized in order.
// dedupMap maps content hash to entry id for O(1) dedup; it is opaque here and owned by recording.c.
typedef struct r3GeometryRegistry
{
	r3Array( r3GeometryEntry ) entries;
	void* dedupMap;
} r3GeometryRegistry;

// Limit the maximum query name length to make recording simpler. Query names longer than this
// probably indicate a bug in user code.
#define R3_MAX_QUERY_NAME_LENGTH 64

// Query tag from r3QueryFilter.
// Stored once per key in the trailing block so a tagged query carries only the 8 byte key on the wire.
// Shared by the recorder (accumulate) and the player (load).
typedef struct r3RecTag
{
	// hash of (id, queryName)
	uint64_t key;
	uint64_t id;
	char queryName[R3_MAX_QUERY_NAME_LENGTH + 1];
} r3RecTag;

// User-owned recording buffer. The world appends into it while active; the host saves and
// destroys it. Opaque across the public API.
typedef struct r3Recording
{
	r3RecBuffer buffer;
	int recordStart; // offset of the 3-byte size field for u24 backpatch
	r3Mutex* lock;	 // serializes record writes from concurrent threads
	r3GeometryRegistry registry;

	// Interned query tags accumulated during capture, written to the tail of the registry block at stop.
	// tagMap maps a tag key to its index for O(1) dedup.
	r3RecTag* tags;
	int tagCount;
	int tagCapacity;
	void* tagMap;

	// Union of world bounds over every recorded step, written at stop.
	r3AABB accumulatedBounds;
	bool haveBounds;
} r3Recording;

// C type aliases per TAG, used in the X-macro codegen arg structs
typedef bool r3RecCType_BOOL;
typedef int32_t r3RecCType_I32;
typedef uint8_t r3RecCType_U8;
typedef uint16_t r3RecCType_U16;
typedef uint32_t r3RecCType_U32;
typedef uint64_t r3RecCType_U64;
typedef float r3RecCType_F32;
typedef double r3RecCType_F64;
typedef r3Vec3 r3RecCType_VEC3;
typedef r3Quat r3RecCType_QUAT;
typedef r3Transform r3RecCType_TRANSFORM;
typedef r3Pos r3RecCType_POSITION;
typedef r3WorldTransform r3RecCType_WORLDXF;
typedef r3Matrix3 r3RecCType_MATRIX3;
typedef r3AABB r3RecCType_AABB;
typedef r3Sphere r3RecCType_SPHERE;
typedef r3Capsule r3RecCType_CAPSULE;
typedef r3QueryFilter r3RecCType_QUERYFILTER;
typedef r3ShapeProxy r3RecCType_SHAPEPROXY;
// Geometry reference: a plain u32 id into the trailing registry
typedef uint32_t r3RecCType_GEOMID;
typedef r3Filter r3RecCType_FILTER;
typedef r3SurfaceMaterial r3RecCType_MATERIAL;
typedef r3MassData r3RecCType_MASSDATA;
typedef r3MotionLocks r3RecCType_LOCKS;
typedef const char* r3RecCType_STR;
typedef r3WorldId r3RecCType_WORLDID;
typedef r3BodyId r3RecCType_BODYID;
typedef r3ShapeId r3RecCType_SHAPEID;
typedef r3JointId r3RecCType_JOINTID;
typedef r3BodyDef r3RecCType_BODYDEF;
typedef r3ShapeDef r3RecCType_SHAPEDEF;
typedef r3ExplosionDef r3RecCType_EXPLOSIONDEF;
typedef r3ParallelJointDef r3RecCType_PARALLELJOINTDEF;
typedef r3DistanceJointDef r3RecCType_DISTANCEJOINTDEF;
typedef r3FilterJointDef r3RecCType_FILTERJOINTDEF;
typedef r3MotorJointDef r3RecCType_MOTORJOINTDEF;
typedef r3PrismaticJointDef r3RecCType_PRISMATICJOINTDEF;
typedef r3RevoluteJointDef r3RecCType_REVOLUTEJOINTDEF;
typedef r3SphericalJointDef r3RecCType_SPHERICALJOINTDEF;
typedef r3WeldJointDef r3RecCType_WELDJOINTDEF;
typedef r3WheelJointDef r3RecCType_WHEELJOINTDEF;
typedef r3MoverJointDef r3RecCType_MOVERJOINTDEF;
typedef r3PogoJointDef r3RecCType_POGOJOINTDEF;

// Codegen pass 1a: arg structs. Generated here so call sites (body.c, shape.c, etc.) can see them.
#define ARG( TAG, field ) r3RecCType_##TAG field;
#define R3_REC_OP( op, Name, RET, ... )                                                                                          \
	typedef struct                                                                                                               \
	{                                                                                                                            \
		__VA_ARGS__                                                                                                              \
	} r3RecArgs_##Name;
#include "recording_ops.inl"
#undef R3_REC_OP
#undef ARG

// Opcode constants generated from the manifest, so call sites name an op instead of a raw byte and
// can't drift from the manifest if an op is renumbered.
enum
{
#define R3_REC_OP( op, Name, RET, ... ) r3_recOp##Name = ( op ),
#include "recording_ops.inl"
#undef R3_REC_OP
};

// Low-level buffer helpers
void r3RecBufAppend( r3RecBuffer* buf, const void* data, int size );
void r3RecBufFree( r3RecBuffer* buf );

// Write primitives
void r3RecW_U8( r3RecBuffer* buf, uint8_t v );
void r3RecW_U16( r3RecBuffer* buf, uint16_t v );
void r3RecW_U32( r3RecBuffer* buf, uint32_t v );
void r3RecW_U64( r3RecBuffer* buf, uint64_t v );
void r3RecW_I32( r3RecBuffer* buf, int32_t v );
void r3RecW_F32( r3RecBuffer* buf, float v );
void r3RecW_F64( r3RecBuffer* buf, double v );
void r3RecW_BOOL( r3RecBuffer* buf, bool v );
void r3RecW_VEC3( r3RecBuffer* buf, r3Vec3 v );
void r3RecW_QUAT( r3RecBuffer* buf, r3Quat v );
void r3RecW_TRANSFORM( r3RecBuffer* buf, r3Transform v );
// World position: doubles in large-world mode, floats otherwise (wire-identical to VEC3 in float build)
void r3RecW_POSITION( r3RecBuffer* buf, r3Pos v );
void r3RecW_WORLDXF( r3RecBuffer* buf, r3WorldTransform v );
void r3RecW_MATRIX3( r3RecBuffer* buf, r3Matrix3 v );
void r3RecW_AABB( r3RecBuffer* buf, r3AABB v );
void r3RecW_QUERYFILTER( r3RecBuffer* buf, r3QueryFilter v );
void r3RecW_SHAPEPROXY( r3RecBuffer* buf, r3ShapeProxy v );
void r3RecW_TREESTATS( r3RecBuffer* buf, r3TreeStats v );
void r3RecW_RAYRESULT( r3RecBuffer* buf, r3RayResult v );
void r3RecW_PLANERESULT( r3RecBuffer* buf, r3PlaneResult v );
void r3RecW_WORLDID( r3RecBuffer* buf, r3WorldId v );
void r3RecW_BODYID( r3RecBuffer* buf, r3BodyId v );
void r3RecW_SHAPEID( r3RecBuffer* buf, r3ShapeId v );
void r3RecW_JOINTID( r3RecBuffer* buf, r3JointId v );
void r3RecW_SPHERE( r3RecBuffer* buf, r3Sphere v );
void r3RecW_CAPSULE( r3RecBuffer* buf, r3Capsule v );
void r3RecW_GEOMID( r3RecBuffer* buf, uint32_t v );
void r3RecW_FILTER( r3RecBuffer* buf, r3Filter v );
void r3RecW_MATERIAL( r3RecBuffer* buf, r3SurfaceMaterial v );
void r3RecW_MASSDATA( r3RecBuffer* buf, r3MassData v );
void r3RecW_LOCKS( r3RecBuffer* buf, r3MotionLocks v );
void r3RecW_EXPLOSIONDEF( r3RecBuffer* buf, r3ExplosionDef v );
void r3RecW_BODYDEF( r3RecBuffer* buf, r3BodyDef v );
void r3RecW_SHAPEDEF( r3RecBuffer* buf, r3ShapeDef v );
void r3RecW_PARALLELJOINTDEF( r3RecBuffer* buf, r3ParallelJointDef v );
void r3RecW_DISTANCEJOINTDEF( r3RecBuffer* buf, r3DistanceJointDef v );
void r3RecW_FILTERJOINTDEF( r3RecBuffer* buf, r3FilterJointDef v );
void r3RecW_MOTORJOINTDEF( r3RecBuffer* buf, r3MotorJointDef v );
void r3RecW_PRISMATICJOINTDEF( r3RecBuffer* buf, r3PrismaticJointDef v );
void r3RecW_REVOLUTEJOINTDEF( r3RecBuffer* buf, r3RevoluteJointDef v );
void r3RecW_SPHERICALJOINTDEF( r3RecBuffer* buf, r3SphericalJointDef v );
void r3RecW_WELDJOINTDEF( r3RecBuffer* buf, r3WeldJointDef v );
void r3RecW_WHEELJOINTDEF( r3RecBuffer* buf, r3WheelJointDef v );
void r3RecW_MOVERJOINTDEF( r3RecBuffer* buf, r3MoverJointDef v );
void r3RecW_POGOJOINTDEF( r3RecBuffer* buf, r3PogoJointDef v );

// Record framing
void r3RecBeginRecord( r3Recording* rec, uint8_t opcode );
void r3RecEndRecord( r3Recording* rec );

// Per-op arg writers (no framing) and full writers (framing + args), generated from the manifest.
#define R3_REC_OP( op, Name, RET, ... )                                                                                          \
	void r3RecWriteArgs_##Name( r3Recording* rec, const r3RecArgs_##Name* a );                                                   \
	void r3RecWrite_##Name( r3Recording* rec, const r3RecArgs_##Name* a );
#include "recording_ops.inl"
#undef R3_REC_OP

// Create ops: declare writers that also append the returned id inside the record.
#define R3_REC_RETDECL_RET_NONE( Name )
#define R3_REC_RETDECL_RET_BODYID( Name ) void r3RecWriteRet_##Name( r3Recording* rec, const r3RecArgs_##Name* a, r3BodyId id );
#define R3_REC_RETDECL_RET_SHAPEID( Name ) void r3RecWriteRet_##Name( r3Recording* rec, const r3RecArgs_##Name* a, r3ShapeId id );
#define R3_REC_RETDECL_RET_JOINTID( Name ) void r3RecWriteRet_##Name( r3Recording* rec, const r3RecArgs_##Name* a, r3JointId id );
#define R3_REC_OP( op, Name, RET, ... ) R3_REC_RETDECL_##RET( Name )
#include "recording_ops.inl"
#undef R3_REC_OP
#undef R3_REC_RETDECL_RET_NONE
#undef R3_REC_RETDECL_RET_BODYID
#undef R3_REC_RETDECL_RET_SHAPEID
#undef R3_REC_RETDECL_RET_JOINTID

// Record a void op. The branch is free when recording is off.
#define R3_REC( world, Name, ... )                                                                                               \
	do                                                                                                                           \
	{                                                                                                                            \
		if ( ( world )->recording != NULL )                                                                                      \
		{                                                                                                                        \
			r3RecArgs_##Name recArgs = { __VA_ARGS__ };                                                                          \
			r3RecWrite_##Name( ( world )->recording, &recArgs );                                                                 \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( 0 )

// Record a create op and its returned id in one framed record. Place after the real create call.
#define R3_REC_CREATE( world, Name, id, ... )                                                                                    \
	do                                                                                                                           \
	{                                                                                                                            \
		if ( ( world )->recording != NULL )                                                                                      \
		{                                                                                                                        \
			r3RecArgs_##Name recCreateArgs = { __VA_ARGS__ };                                                                    \
			r3RecWriteRet_##Name( ( world )->recording, &recCreateArgs, id );                                                    \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( 0 )

// Patch helpers for the query hit-count backfill
int r3RecReserveU32( r3RecBuffer* buf );
void r3RecPatchU32( r3RecBuffer* buf, int offset, uint32_t v );

// Commit a finished query record under the lock. The payload buffer stays owned by the caller.
void r3RecCommitRecord( r3Recording* rec, uint8_t opcode, const uint8_t* payload, int payloadSize );

// Per-query writer context: holds the user fcn+ctx, the local payload buffer, and the hit counter
typedef struct r3RecQueryWriter
{
	union
	{
		r3OverlapResultFcn* overlapFcn;
		r3CastResultFcn* castFcn;
		r3PlaneResultFcn* planeFcn;
		r3MoverFilterFcn* moverFilterFcn;
	} userFcn;
	void* userContext;
	r3RecBuffer buf; // per-call local payload, heap-backed
	int countOffset; // offset of the reserved u32 hit-count slot
	uint32_t hitCount;
	uint64_t tagId;		 // caller query id, 0 = untagged. Emitted as a QueryTag before the record.
	const char* tagName; // caller query name, interned by id. NULL = none.
} r3RecQueryWriter;

void r3RecQueryBegin( r3RecQueryWriter* w, void* context, uint64_t tagId, const char* tagName );
void r3RecQueryCommit( r3Recording* rec, uint8_t opcode, r3RecQueryWriter* w );

// Recording trampolines: replace the user fcn so hits are captured before dispatch. The overlap
// trampoline doubles for the mover filter, which has the same bool(shapeId, ctx) shape.
bool r3RecOverlapTrampoline( r3ShapeId id, void* ctx );
float r3RecCastTrampoline( r3ShapeId id, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId, int triangleIndex,
						   int childIndex, void* ctx );
bool r3RecPlaneTrampoline( r3ShapeId id, const r3PlaneResult* planes, int planeCount, void* ctx );

// Geometry registry
uint32_t r3InternGeometry( r3GeometryRegistry* reg, r3GeometryKind kind, uint64_t contentHash, const uint8_t* bytes, int byteCount );
// Append an entry unconditionally and return its id, which equals its array index. Unlike
// r3InternGeometry it never deduplicates, so the keyframe seed can mirror slots 1:1 even when an
// already-recorded file carries byte-identical duplicate slots (a hash collision wrote them apart).
uint32_t r3AppendGeometry( r3GeometryRegistry* reg, r3GeometryKind kind, uint64_t contentHash, const uint8_t* bytes, int byteCount );
void r3FreeRegistry( r3GeometryRegistry* reg );
void r3RecWriteRegistry( r3Recording* rec );

// Hash a query (id, name) pair into the stable key the viewer tracks the query by. Never returns 0,
// so the key doubles as a tagged/untagged flag.
uint64_t r3HashQueryTag( uint64_t id, const char* name );

// Record a key->(id, name) mapping once, deduped by key (a repeated key keeps its first id/name).
void r3RecInternTag( r3Recording* rec, uint64_t key, uint64_t id, const char* name );

// Intern each large geometry kind and return a stable u32 id for use in create ops.
uint32_t r3RecInternHull( r3Recording* rec, const r3HullData* hull );
uint32_t r3RecInternMesh( r3Recording* rec, const r3MeshData* mesh );
uint32_t r3RecInternHeightField( r3Recording* rec, const r3HeightFieldData* hf );
uint32_t r3RecInternCompound( r3Recording* rec, const r3CompoundData* compound );

// Lifecycle engine-side hooks
void r3StartRecordingIntoBuffer( r3World* world, r3Recording* recording );
void r3StopRecordingInternal( r3World* world );

// Fold one step's world bounds into the running union.
void r3RecAccumulateBounds( r3Recording* rec, r3AABB bounds );

// Deterministic hash over all body transforms and velocities.
// Called by both recorder and replayer to verify simulation reproduces exactly.
uint64_t r3HashWorldState( r3World* world );
