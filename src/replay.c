// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "replay.h"

#include "body.h"
#include "physics_world.h"
#include "world_snapshot.h"

#include "rebox3d/rebox3d.h"

#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Read primitives

static void r3RecRdrCheck( r3RecReader* rdr, int size )
{
	if ( size < 0 || (int64_t)rdr->cursor + (int64_t)size > (int64_t)rdr->size )
	{
		rdr->ok = false;
	}
}

static void r3RecRdrBlob( r3RecReader* rdr, void* out, int size )
{
	r3RecRdrCheck( rdr, size );
	if ( !rdr->ok )
	{
		memset( out, 0, (size_t)size );
		return;
	}
	memcpy( out, rdr->data + rdr->cursor, (size_t)size );
	rdr->cursor += size;
}

uint8_t r3RecR_U8( r3RecReader* rdr )
{
	r3RecRdrCheck( rdr, 1 );
	if ( !rdr->ok )
	{
		return 0;
	}
	return rdr->data[rdr->cursor++];
}

uint16_t r3RecR_U16( r3RecReader* rdr )
{
	r3RecRdrCheck( rdr, 2 );
	if ( !rdr->ok )
	{
		return 0;
	}
	uint16_t v = (uint16_t)rdr->data[rdr->cursor] | ( (uint16_t)rdr->data[rdr->cursor + 1] << 8 );
	rdr->cursor += 2;
	return v;
}

uint32_t r3RecR_U24( r3RecReader* rdr )
{
	r3RecRdrCheck( rdr, 3 );
	if ( !rdr->ok )
	{
		return 0;
	}
	uint32_t v = (uint32_t)rdr->data[rdr->cursor] | ( (uint32_t)rdr->data[rdr->cursor + 1] << 8 ) |
				 ( (uint32_t)rdr->data[rdr->cursor + 2] << 16 );
	rdr->cursor += 3;
	return v;
}

uint32_t r3RecR_U32( r3RecReader* rdr )
{
	r3RecRdrCheck( rdr, 4 );
	if ( !rdr->ok )
	{
		return 0;
	}
	uint32_t v = (uint32_t)rdr->data[rdr->cursor] | ( (uint32_t)rdr->data[rdr->cursor + 1] << 8 ) |
				 ( (uint32_t)rdr->data[rdr->cursor + 2] << 16 ) | ( (uint32_t)rdr->data[rdr->cursor + 3] << 24 );
	rdr->cursor += 4;
	return v;
}

uint64_t r3RecR_U64( r3RecReader* rdr )
{
	r3RecRdrCheck( rdr, 8 );
	if ( !rdr->ok )
	{
		return 0;
	}
	uint64_t v = (uint64_t)rdr->data[rdr->cursor] | ( (uint64_t)rdr->data[rdr->cursor + 1] << 8 ) |
				 ( (uint64_t)rdr->data[rdr->cursor + 2] << 16 ) | ( (uint64_t)rdr->data[rdr->cursor + 3] << 24 ) |
				 ( (uint64_t)rdr->data[rdr->cursor + 4] << 32 ) | ( (uint64_t)rdr->data[rdr->cursor + 5] << 40 ) |
				 ( (uint64_t)rdr->data[rdr->cursor + 6] << 48 ) | ( (uint64_t)rdr->data[rdr->cursor + 7] << 56 );
	rdr->cursor += 8;
	return v;
}

int32_t r3RecR_I32( r3RecReader* rdr )
{
	return (int32_t)r3RecR_U32( rdr );
}

float r3RecR_F32( r3RecReader* rdr )
{
	uint32_t bits = r3RecR_U32( rdr );
	float v;
	memcpy( &v, &bits, 4 );
	return v;
}

double r3RecR_F64( r3RecReader* rdr )
{
	uint64_t bits = r3RecR_U64( rdr );
	double v;
	memcpy( &v, &bits, 8 );
	return v;
}

bool r3RecR_BOOL( r3RecReader* rdr )
{
	return r3RecR_U8( rdr ) != 0u;
}

r3Vec3 r3RecR_VEC3( r3RecReader* rdr )
{
	r3Vec3 v;
	v.x = r3RecR_F32( rdr );
	v.y = r3RecR_F32( rdr );
	v.z = r3RecR_F32( rdr );
	return v;
}

r3Quat r3RecR_QUAT( r3RecReader* rdr )
{
	r3Quat q;
	q.v.x = r3RecR_F32( rdr );
	q.v.y = r3RecR_F32( rdr );
	q.v.z = r3RecR_F32( rdr );
	q.s = r3RecR_F32( rdr );
	return q;
}

r3Transform r3RecR_TRANSFORM( r3RecReader* rdr )
{
	r3Transform t;
	t.p = r3RecR_VEC3( rdr );
	t.q = r3RecR_QUAT( rdr );
	return t;
}

r3Pos r3RecR_POSITION( r3RecReader* rdr )
{
	r3Pos p;
#if defined( RBOX3D_DOUBLE_PRECISION )
	p.x = r3RecR_F64( rdr );
	p.y = r3RecR_F64( rdr );
	p.z = r3RecR_F64( rdr );
#else
	p.x = r3RecR_F32( rdr );
	p.y = r3RecR_F32( rdr );
	p.z = r3RecR_F32( rdr );
#endif
	return p;
}

r3WorldTransform r3RecR_WORLDXF( r3RecReader* rdr )
{
	r3WorldTransform t;
	t.p = r3RecR_POSITION( rdr );
	t.q = r3RecR_QUAT( rdr );
	return t;
}

r3Matrix3 r3RecR_MATRIX3( r3RecReader* rdr )
{
	r3Matrix3 m;
	m.cx = r3RecR_VEC3( rdr );
	m.cy = r3RecR_VEC3( rdr );
	m.cz = r3RecR_VEC3( rdr );
	return m;
}

r3AABB r3RecR_AABB( r3RecReader* rdr )
{
	r3AABB v;
	v.lowerBound = r3RecR_VEC3( rdr );
	v.upperBound = r3RecR_VEC3( rdr );
	return v;
}

r3QueryFilter r3RecR_QUERYFILTER( r3RecReader* rdr )
{
	// id and name are not on the wire here, they ride the separate QueryTag op. Start from the default
	// so they keep the untagged sentinel instead of garbage.
	r3QueryFilter f = r3DefaultQueryFilter();
	f.categoryBits = r3RecR_U64( rdr );
	f.maskBits = r3RecR_U64( rdr );
	return f;
}

// Reserve reader scratch for a count taken from an untrusted file. Every recorded element
// consumes at least one byte, so a valid count can never exceed the bytes left in the file.
// Reject anything larger (or negative, or that would overflow the byte size) by failing the read
// rather than allocating wildly. A grow keeps the old contents so callers can accumulate across
// reserves, as the collide-mover dispatcher does one shape group at a time.
static bool r3RecReserveScratch( r3RecReader* rdr, void** data, int* cap, int need, int elemSize )
{
	int remaining = rdr->size - rdr->cursor;
	if ( need < 0 || remaining < 0 || need > remaining || need > INT_MAX / elemSize )
	{
		rdr->ok = false;
		return false;
	}
	if ( need <= *cap )
	{
		return true;
	}
	int newCap = need <= INT_MAX / elemSize - 8 ? need + 8 : need;
	void* grown = r3Alloc( (size_t)newCap * (size_t)elemSize );
	if ( *data != NULL )
	{
		memcpy( grown, *data, (size_t)*cap * (size_t)elemSize );
		r3Free( *data, (size_t)*cap * (size_t)elemSize );
	}
	*data = grown;
	*cap = newCap;
	return true;
}

// Variable length, mirrors r3RecW_SHAPEPROXY: count, count points, radius. The decoded proxy borrows
// the reader's scratch for its point cloud, valid until the next proxy read.
r3ShapeProxy r3RecR_SHAPEPROXY( r3RecReader* rdr )
{
	r3ShapeProxy p = { 0 };
	int count = r3RecR_I32( rdr );
	if ( count < 0 )
		count = 0;
	if ( count > R3_MAX_SHAPE_CAST_POINTS )
		count = R3_MAX_SHAPE_CAST_POINTS;
	if ( count > 0 &&
		 r3RecReserveScratch( rdr, (void**)&rdr->proxyScratch, &rdr->proxyScratchCap, count, (int)sizeof( r3Vec3 ) ) )
	{
		for ( int i = 0; i < count; ++i )
		{
			rdr->proxyScratch[i] = r3RecR_VEC3( rdr );
		}
		p.points = rdr->proxyScratch;
		p.count = count;
	}
	p.radius = r3RecR_F32( rdr );
	return p;
}

r3TreeStats r3RecR_TREESTATS( r3RecReader* rdr )
{
	r3TreeStats v;
	v.nodeVisits = r3RecR_I32( rdr );
	v.leafVisits = r3RecR_I32( rdr );
	return v;
}

r3RayResult r3RecR_RAYRESULT( r3RecReader* rdr )
{
	r3RayResult v = { 0 };
	// shapeId keeps the recorded world0; r3RecMakeShapeId is applied at compare time
	v.shapeId = r3RecR_SHAPEID( rdr );
	v.point = r3RecR_POSITION( rdr );
	v.normal = r3RecR_VEC3( rdr );
	v.userMaterialId = r3RecR_U64( rdr );
	v.fraction = r3RecR_F32( rdr );
	v.triangleIndex = r3RecR_I32( rdr );
	v.childIndex = r3RecR_I32( rdr );
	v.hit = r3RecR_BOOL( rdr );
	return v;
}

r3PlaneResult r3RecR_PLANERESULT( r3RecReader* rdr )
{
	r3PlaneResult v;
	v.plane.normal = r3RecR_VEC3( rdr );
	v.plane.offset = r3RecR_F32( rdr );
	v.point = r3RecR_VEC3( rdr );
	v.triangleIndex = r3RecR_I32( rdr );
	v.childIndex = r3RecR_I32( rdr );
	v.materialIndex = r3RecR_I32( rdr );
	return v;
}

r3WorldId r3RecR_WORLDID( r3RecReader* rdr )
{
	return r3LoadWorldId( r3RecR_U32( rdr ) );
}

r3BodyId r3RecR_BODYID( r3RecReader* rdr )
{
	return r3LoadBodyId( r3RecR_U64( rdr ) );
}

r3ShapeId r3RecR_SHAPEID( r3RecReader* rdr )
{
	return r3LoadShapeId( r3RecR_U64( rdr ) );
}

r3JointId r3RecR_JOINTID( r3RecReader* rdr )
{
	return r3LoadJointId( r3RecR_U64( rdr ) );
}

r3Sphere r3RecR_SPHERE( r3RecReader* rdr )
{
	r3Sphere s;
	r3RecRdrBlob( rdr, &s, (int)sizeof( s ) );
	return s;
}

r3Capsule r3RecR_CAPSULE( r3RecReader* rdr )
{
	r3Capsule c;
	r3RecRdrBlob( rdr, &c, (int)sizeof( c ) );
	return c;
}

uint32_t r3RecR_GEOMID( r3RecReader* rdr )
{
	return r3RecR_U32( rdr );
}

r3Filter r3RecR_FILTER( r3RecReader* rdr )
{
	r3Filter f;
	f.categoryBits = r3RecR_U64( rdr );
	f.maskBits = r3RecR_U64( rdr );
	f.groupIndex = r3RecR_I32( rdr );
	return f;
}

r3SurfaceMaterial r3RecR_MATERIAL( r3RecReader* rdr )
{
	r3SurfaceMaterial m = r3DefaultSurfaceMaterial();
	m.friction = r3RecR_F32( rdr );
	m.restitution = r3RecR_F32( rdr );
	m.rollingResistance = r3RecR_F32( rdr );
	m.tangentVelocity = r3RecR_VEC3( rdr );
	m.userMaterialId = r3RecR_U64( rdr );
	m.customColor = r3RecR_U32( rdr );
	return m;
}

r3MassData r3RecR_MASSDATA( r3RecReader* rdr )
{
	r3MassData md;
	md.mass = r3RecR_F32( rdr );
	md.center = r3RecR_VEC3( rdr );
	md.inertia = r3RecR_MATRIX3( rdr );
	return md;
}

r3MotionLocks r3RecR_LOCKS( r3RecReader* rdr )
{
	r3MotionLocks locks;
	locks.linearX = r3RecR_BOOL( rdr );
	locks.linearY = r3RecR_BOOL( rdr );
	locks.linearZ = r3RecR_BOOL( rdr );
	locks.angularX = r3RecR_BOOL( rdr );
	locks.angularY = r3RecR_BOOL( rdr );
	locks.angularZ = r3RecR_BOOL( rdr );
	return locks;
}

// Rotating set of static string buffers, valid until the next 4 STR reads.
const char* r3RecR_STR( r3RecReader* rdr )
{
	char* buf = rdr->stringBuffers[rdr->nextString];
	rdr->nextString = ( rdr->nextString + 1 ) & 3;

	uint16_t len = r3RecR_U16( rdr );
	if ( len == 0xFFFFu )
	{
		return NULL;
	}

	int n = (int)len;
	if ( n > R3_MAX_NAME_LENGTH )
	{
		n = R3_MAX_NAME_LENGTH;
	}
	r3RecRdrCheck( rdr, (int)len );
	if ( rdr->ok && n > 0 )
	{
		memcpy( buf, rdr->data + rdr->cursor, (size_t)n );
	}
	rdr->cursor += (int)len;
	buf[n] = '\0';
	return buf;
}

// Def readers: start from r3Default*Def() then overlay each serialized field
// in the exact order the writer produced them.

r3ExplosionDef r3RecR_EXPLOSIONDEF( r3RecReader* rdr )
{
	r3ExplosionDef def = r3DefaultExplosionDef();
	def.maskBits = r3RecR_U64( rdr );
	def.position = r3RecR_POSITION( rdr );
	def.radius = r3RecR_F32( rdr );
	def.falloff = r3RecR_F32( rdr );
	def.impulsePerArea = r3RecR_F32( rdr );
	return def;
}

r3BodyDef r3RecR_BODYDEF( r3RecReader* rdr )
{
	r3BodyDef def = r3DefaultBodyDef();
	def.type = (r3BodyType)r3RecR_I32( rdr );
	def.position = r3RecR_POSITION( rdr );
	def.rotation = r3RecR_QUAT( rdr );
	def.linearVelocity = r3RecR_VEC3( rdr );
	def.angularVelocity = r3RecR_VEC3( rdr );
	def.linearDamping = r3RecR_F32( rdr );
	def.angularDamping = r3RecR_F32( rdr );
	def.gravityScale = r3RecR_F32( rdr );
	def.sleepThreshold = r3RecR_F32( rdr );
	def.safetyFactor = r3RecR_F32( rdr );
	def.name = r3RecR_STR( rdr );
	(void)r3RecR_U64( rdr ); // userData placeholder
	def.motionLocks = r3RecR_LOCKS( rdr );
	def.enableSleep = r3RecR_BOOL( rdr );
	def.isAwake = r3RecR_BOOL( rdr );
	def.isBullet = r3RecR_BOOL( rdr );
	def.isEnabled = r3RecR_BOOL( rdr );
	def.allowFastRotation = r3RecR_BOOL( rdr );
	def.enableContactRecycling = r3RecR_BOOL( rdr );
	def.userData = NULL;
	return def;
}

r3ShapeDef r3RecR_SHAPEDEF( r3RecReader* rdr )
{
	r3ShapeDef def = r3DefaultShapeDef();

	def.name = r3RecR_STR( rdr );
	(void)r3RecR_U64( rdr ); // userData placeholder

	int matCount = r3RecR_I32( rdr );
	if ( matCount < 0 )
	{
		matCount = 0;
	}
	if ( matCount > 0 &&
		 r3RecReserveScratch( rdr, (void**)&rdr->matScratch, &rdr->matScratchCap, matCount, (int)sizeof( r3SurfaceMaterial ) ) )
	{
		for ( int i = 0; i < matCount; ++i )
		{
			rdr->matScratch[i] = r3RecR_MATERIAL( rdr );
		}
		def.materials = rdr->matScratch;
		def.materialCount = matCount;
	}
	else
	{
		for ( int i = 0; i < matCount; ++i )
		{
			(void)r3RecR_MATERIAL( rdr );
		}
		def.materials = NULL;
		def.materialCount = 0;
	}

	def.baseMaterial = r3RecR_MATERIAL( rdr );
	def.density = r3RecR_F32( rdr );
	def.explosionScale = r3RecR_F32( rdr );
	def.filter = r3RecR_FILTER( rdr );
	def.enableCustomFiltering = r3RecR_BOOL( rdr );
	def.isSensor = r3RecR_BOOL( rdr );
	def.enableSensorEvents = r3RecR_BOOL( rdr );
	def.enableContactEvents = r3RecR_BOOL( rdr );
	def.enableHitEvents = r3RecR_BOOL( rdr );
	def.enablePreSolveEvents = r3RecR_BOOL( rdr );
	def.invokeContactCreation = r3RecR_BOOL( rdr );
	def.updateBodyMass = r3RecR_BOOL( rdr );
	def.enableSpeculativeContact = r3RecR_BOOL( rdr );
	def.userData = NULL;
	return def;
}

// Shared base for all joint defs. Body ids come in with recorded world0; callers remap them.
static void r3RecR_JointBase( r3RecReader* rdr, r3JointDef* base )
{
	(void)r3RecR_U64( rdr ); // userData
	base->bodyIdA = r3RecR_BODYID( rdr );
	base->bodyIdB = r3RecR_BODYID( rdr );
	base->localFrameA = r3RecR_TRANSFORM( rdr );
	base->localFrameB = r3RecR_TRANSFORM( rdr );
	base->forceThreshold = r3RecR_F32( rdr );
	base->torqueThreshold = r3RecR_F32( rdr );
	base->constraintHertz = r3RecR_F32( rdr );
	base->constraintDampingRatio = r3RecR_F32( rdr );
	base->drawScale = r3RecR_F32( rdr );
	base->collideConnected = r3RecR_BOOL( rdr );
	base->userData = NULL;
}

r3ParallelJointDef r3RecR_PARALLELJOINTDEF( r3RecReader* rdr )
{
	r3ParallelJointDef def = r3DefaultParallelJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.maxTorque = r3RecR_F32( rdr );
	return def;
}

r3DistanceJointDef r3RecR_DISTANCEJOINTDEF( r3RecReader* rdr )
{
	r3DistanceJointDef def = r3DefaultDistanceJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.length = r3RecR_F32( rdr );
	def.enableSpring = r3RecR_BOOL( rdr );
	def.lowerSpringForce = r3RecR_F32( rdr );
	def.upperSpringForce = r3RecR_F32( rdr );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.enableLimit = r3RecR_BOOL( rdr );
	def.minLength = r3RecR_F32( rdr );
	def.maxLength = r3RecR_F32( rdr );
	def.enableMotor = r3RecR_BOOL( rdr );
	def.maxMotorForce = r3RecR_F32( rdr );
	def.motorSpeed = r3RecR_F32( rdr );
	return def;
}

r3FilterJointDef r3RecR_FILTERJOINTDEF( r3RecReader* rdr )
{
	r3FilterJointDef def = r3DefaultFilterJointDef();
	r3RecR_JointBase( rdr, &def.base );
	return def;
}

r3MotorJointDef r3RecR_MOTORJOINTDEF( r3RecReader* rdr )
{
	r3MotorJointDef def = r3DefaultMotorJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.linearVelocity = r3RecR_VEC3( rdr );
	def.maxVelocityForce = r3RecR_F32( rdr );
	def.angularVelocity = r3RecR_VEC3( rdr );
	def.maxVelocityTorque = r3RecR_F32( rdr );
	def.linearHertz = r3RecR_F32( rdr );
	def.linearDampingRatio = r3RecR_F32( rdr );
	def.maxSpringForce = r3RecR_F32( rdr );
	def.angularHertz = r3RecR_F32( rdr );
	def.angularDampingRatio = r3RecR_F32( rdr );
	def.maxSpringTorque = r3RecR_F32( rdr );
	return def;
}

r3PrismaticJointDef r3RecR_PRISMATICJOINTDEF( r3RecReader* rdr )
{
	r3PrismaticJointDef def = r3DefaultPrismaticJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.enableSpring = r3RecR_BOOL( rdr );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.targetTranslation = r3RecR_F32( rdr );
	def.enableLimit = r3RecR_BOOL( rdr );
	def.lowerTranslation = r3RecR_F32( rdr );
	def.upperTranslation = r3RecR_F32( rdr );
	def.enableMotor = r3RecR_BOOL( rdr );
	def.maxMotorForce = r3RecR_F32( rdr );
	def.motorSpeed = r3RecR_F32( rdr );
	return def;
}

r3RevoluteJointDef r3RecR_REVOLUTEJOINTDEF( r3RecReader* rdr )
{
	r3RevoluteJointDef def = r3DefaultRevoluteJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.targetAngle = r3RecR_F32( rdr );
	def.enableSpring = r3RecR_BOOL( rdr );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.enableLimit = r3RecR_BOOL( rdr );
	def.lowerAngle = r3RecR_F32( rdr );
	def.upperAngle = r3RecR_F32( rdr );
	def.enableMotor = r3RecR_BOOL( rdr );
	def.maxMotorTorque = r3RecR_F32( rdr );
	def.motorSpeed = r3RecR_F32( rdr );
	return def;
}

r3SphericalJointDef r3RecR_SPHERICALJOINTDEF( r3RecReader* rdr )
{
	r3SphericalJointDef def = r3DefaultSphericalJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.enableSpring = r3RecR_BOOL( rdr );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.targetRotation = r3RecR_QUAT( rdr );
	def.enableConeLimit = r3RecR_BOOL( rdr );
	def.coneAngle = r3RecR_F32( rdr );
	def.enableTwistLimit = r3RecR_BOOL( rdr );
	def.lowerTwistAngle = r3RecR_F32( rdr );
	def.upperTwistAngle = r3RecR_F32( rdr );
	def.enableMotor = r3RecR_BOOL( rdr );
	def.maxMotorTorque = r3RecR_F32( rdr );
	def.motorVelocity = r3RecR_VEC3( rdr );
	return def;
}

r3WeldJointDef r3RecR_WELDJOINTDEF( r3RecReader* rdr )
{
	r3WeldJointDef def = r3DefaultWeldJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.linearHertz = r3RecR_F32( rdr );
	def.angularHertz = r3RecR_F32( rdr );
	def.linearDampingRatio = r3RecR_F32( rdr );
	def.angularDampingRatio = r3RecR_F32( rdr );
	return def;
}

r3WheelJointDef r3RecR_WHEELJOINTDEF( r3RecReader* rdr )
{
	r3WheelJointDef def = r3DefaultWheelJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.enableSuspensionSpring = r3RecR_BOOL( rdr );
	def.suspensionHertz = r3RecR_F32( rdr );
	def.suspensionDampingRatio = r3RecR_F32( rdr );
	def.enableSuspensionLimit = r3RecR_BOOL( rdr );
	def.lowerSuspensionLimit = r3RecR_F32( rdr );
	def.upperSuspensionLimit = r3RecR_F32( rdr );
	def.enableSpinMotor = r3RecR_BOOL( rdr );
	def.maxSpinTorque = r3RecR_F32( rdr );
	def.spinSpeed = r3RecR_F32( rdr );
	def.enableSteering = r3RecR_BOOL( rdr );
	def.steeringHertz = r3RecR_F32( rdr );
	def.steeringDampingRatio = r3RecR_F32( rdr );
	def.targetSteeringAngle = r3RecR_F32( rdr );
	def.maxSteeringTorque = r3RecR_F32( rdr );
	def.enableSteeringLimit = r3RecR_BOOL( rdr );
	def.lowerSteeringLimit = r3RecR_F32( rdr );
	def.upperSteeringLimit = r3RecR_F32( rdr );
	return def;
}

r3MoverJointDef r3RecR_MOVERJOINTDEF( r3RecReader* rdr )
{
	r3MoverJointDef def = r3DefaultMoverJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.linearVelocity = r3RecR_VEC3( rdr );
	def.maxForce = r3RecR_F32( rdr );
	return def;
}

r3PogoJointDef r3RecR_POGOJOINTDEF( r3RecReader* rdr )
{
	r3PogoJointDef def = r3DefaultPogoJointDef();
	r3RecR_JointBase( rdr, &def.base );
	def.normal = r3RecR_VEC3( rdr );
	def.hertz = r3RecR_F32( rdr );
	def.dampingRatio = r3RecR_F32( rdr );
	def.restLength = r3RecR_F32( rdr );
	def.maxTensionForce = r3RecR_F32( rdr );
	def.maxCompressionForce = r3RecR_F32( rdr );
	def.impulse = r3RecR_F32( rdr );
	def.velocity = r3RecR_F32( rdr );
	return def;
}

// Outliner body tracking. Defined after the player struct; forward declared here because the
// create/destroy dispatch sits above that struct.
static void r3RecTrackBodyCreate( r3RecPlayer* player, r3BodyId id );
static void r3RecTrackBodyDestroy( r3RecPlayer* player, r3BodyId id );

// Id retargeting: replace world0 with the replay world's slot index.

static r3BodyId r3RecMakeBodyId( r3RecReader* rdr, r3BodyId recorded )
{
	r3BodyId id;
	id.index1 = recorded.index1;
	id.world0 = (uint16_t)( rdr->replayWorldId.index1 - 1u );
	id.generation = recorded.generation;
	return id;
}

static r3ShapeId r3RecMakeShapeId( r3RecReader* rdr, r3ShapeId recorded )
{
	r3ShapeId id;
	id.index1 = recorded.index1;
	id.world0 = (uint16_t)( rdr->replayWorldId.index1 - 1u );
	id.generation = recorded.generation;
	return id;
}

static r3JointId r3RecMakeJointId( r3RecReader* rdr, r3JointId recorded )
{
	r3JointId id;
	id.index1 = recorded.index1;
	id.world0 = (uint16_t)( rdr->replayWorldId.index1 - 1u );
	id.generation = recorded.generation;
	return id;
}

// A create op appends the returned id after args. index1 and generation must match;
// world0 always differs so we ignore it.
static void r3RecCheckId( r3RecReader* rdr, const char* kind, int gotIndex, unsigned gotGen, int recIndex, unsigned recGen )
{
	if ( gotIndex != recIndex || gotGen != recGen )
	{
		printf( "r3ReplayFile: %s id mismatch (rec index1=%d gen=%u, got index1=%d gen=%u)\n", kind, recIndex, recGen, gotIndex,
				gotGen );
		rdr->ok = false;
	}
}

static void r3RecCheckBodyId( r3RecReader* rdr, r3BodyId got, r3BodyId rec )
{
	r3RecCheckId( rdr, "body", got.index1, got.generation, rec.index1, rec.generation );
}

static void r3RecCheckShapeId( r3RecReader* rdr, r3ShapeId got, r3ShapeId rec )
{
	r3RecCheckId( rdr, "shape", got.index1, got.generation, rec.index1, rec.generation );
}

static void r3RecCheckJointId( r3RecReader* rdr, r3JointId got, r3JointId rec )
{
	r3RecCheckId( rdr, "joint", got.index1, got.generation, rec.index1, rec.generation );
}

r3RegistrySlot* r3RecGetSlot( r3RecReader* rdr, uint32_t id, r3GeometryKind kind )
{
	if ( rdr == NULL || id >= (uint32_t)rdr->slotCount || rdr->slots[id].kind != kind )
	{
		return NULL;
	}
	return rdr->slots + id;
}

// Dispatch functions, one per op

static void r3RecDispatch_DestroyWorld( const r3RecArgs_DestroyWorld* a, r3RecReader* rdr )
{
	(void)a;
	(void)rdr;
	// End-of-session marker. The replay world is torn down in r3ValidateReplay, not here.
}

static void r3RecDispatch_Step( const r3RecArgs_Step* a, r3RecReader* rdr )
{
	(void)a;
	r3World_Step( rdr->replayWorldId, a->dt, a->subStepCount );
}

static void r3RecDispatch_WorldEnableSleeping( const r3RecArgs_WorldEnableSleeping* a, r3RecReader* rdr )
{
	r3World_EnableSleeping( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldEnableContinuous( const r3RecArgs_WorldEnableContinuous* a, r3RecReader* rdr )
{
	r3World_EnableContinuous( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldSetRestitutionThreshold( const r3RecArgs_WorldSetRestitutionThreshold* a, r3RecReader* rdr )
{
	r3World_SetRestitutionThreshold( rdr->replayWorldId, a->value );
}

static void r3RecDispatch_WorldSetHitEventThreshold( const r3RecArgs_WorldSetHitEventThreshold* a, r3RecReader* rdr )
{
	r3World_SetHitEventThreshold( rdr->replayWorldId, a->value );
}

static void r3RecDispatch_WorldSetGravity( const r3RecArgs_WorldSetGravity* a, r3RecReader* rdr )
{
	r3World_SetGravity( rdr->replayWorldId, a->gravity );
}

static void r3RecDispatch_WorldExplode( const r3RecArgs_WorldExplode* a, r3RecReader* rdr )
{
	r3World_Explode( rdr->replayWorldId, &a->def );
}

static void r3RecDispatch_WorldSetContactTuning( const r3RecArgs_WorldSetContactTuning* a, r3RecReader* rdr )
{
	r3World_SetContactTuning( rdr->replayWorldId, a->hertz, a->dampingRatio, a->contactSpeed );
}

static void r3RecDispatch_WorldSetContactRecycleDistance( const r3RecArgs_WorldSetContactRecycleDistance* a, r3RecReader* rdr )
{
	r3World_SetContactRecycleDistance( rdr->replayWorldId, a->recycleDistance );
}

static void r3RecDispatch_WorldSetMaximumLinearSpeed( const r3RecArgs_WorldSetMaximumLinearSpeed* a, r3RecReader* rdr )
{
	r3World_SetMaximumLinearSpeed( rdr->replayWorldId, a->maximumLinearSpeed );
}

static void r3RecDispatch_WorldEnableWarmStarting( const r3RecArgs_WorldEnableWarmStarting* a, r3RecReader* rdr )
{
	r3World_EnableWarmStarting( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldRebuildStaticTree( const r3RecArgs_WorldRebuildStaticTree* a, r3RecReader* rdr )
{
	(void)a;
	r3World_RebuildStaticTree( rdr->replayWorldId );
}

static void r3RecDispatch_WorldEnableSpeculative( const r3RecArgs_WorldEnableSpeculative* a, r3RecReader* rdr )
{
	r3World_EnableSpeculative( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldSetRestitutionIterations( const r3RecArgs_WorldSetRestitutionIterations* a, r3RecReader* rdr )
{
	r3World_SetRestitutionIterations( rdr->replayWorldId, a->iterations );
}

static void r3RecDispatch_WorldEnableRestitutionPropagation( const r3RecArgs_WorldEnableRestitutionPropagation* a,
															 r3RecReader* rdr )
{
	r3World_EnableRestitutionPropagation( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldSetIsotropicInertiaTolerance( const r3RecArgs_WorldSetIsotropicInertiaTolerance* a,
															 r3RecReader* rdr )
{
	r3World_SetIsotropicInertiaTolerance( rdr->replayWorldId, a->tolerance );
}

static void r3RecDispatch_WorldSetRelativityMode( const r3RecArgs_WorldSetRelativityMode* a, r3RecReader* rdr )
{
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	if ( world->stepIndex != 0 || ( a->mode != r3_relativityOff && a->mode != r3_relativitySpecial ) )
	{
		rdr->ok = false;
		return;
	}
	r3World_SetRelativityMode( rdr->replayWorldId, (r3RelativityMode)a->mode );
}

static void r3RecDispatch_WorldSetGravityModel( const r3RecArgs_WorldSetGravityModel* a, r3RecReader* rdr )
{
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	if ( a->model < r3_gravityModelDefault || a->model > r3_gravityModelOff ||
		 ( a->model == r3_gravityModelClassical && world->relativityMode == r3_relativitySpecial ) )
	{
		rdr->ok = false;
		return;
	}
	r3World_SetGravityModel( rdr->replayWorldId, (r3GravityModel)a->model );
}

static void r3RecDispatch_WorldSetSpeedOfLight( const r3RecArgs_WorldSetSpeedOfLight* a, r3RecReader* rdr )
{
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	if ( world->stepIndex != 0 || !( a->speedOfLight > 0.0 ) )
	{
		rdr->ok = false;
		return;
	}
	r3World_SetSpeedOfLight( rdr->replayWorldId, a->speedOfLight );
}

static void r3RecDispatch_WorldSetMaxGamma( const r3RecArgs_WorldSetMaxGamma* a, r3RecReader* rdr )
{
	if ( !( a->maxGamma >= 1.0 ) )
	{
		rdr->ok = false;
		return;
	}
	r3World_SetMaxGamma( rdr->replayWorldId, a->maxGamma );
}

static void r3RecDispatch_WorldSetContractShapes( const r3RecArgs_WorldSetContractShapes* a, r3RecReader* rdr )
{
	r3World_SetContractShapes( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_WorldSetEnergyAccounting( const r3RecArgs_WorldSetEnergyAccounting* a, r3RecReader* rdr )
{
	r3World_SetEnergyAccounting( rdr->replayWorldId, a->flag );
}

static void r3RecDispatch_BodySetInternalEnergy( const r3RecArgs_BodySetInternalEnergy* a, r3RecReader* rdr )
{
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	if ( !r3Body_IsValid( bodyId ) || !isfinite( a->internalEnergy ) || a->internalEnergy < 0.0 )
	{
		rdr->ok = false;
		return;
	}
	r3Body_SetInternalEnergy( bodyId, a->internalEnergy );
}

static void r3RecDispatch_CreateBody( const r3RecArgs_CreateBody* a, r3RecReader* rdr )
{
	r3BodyId recId = r3RecR_BODYID( rdr );
	r3BodyId gotId = r3CreateBody( rdr->replayWorldId, &a->def );
	r3RecCheckBodyId( rdr, gotId, recId );
	if ( rdr->owner != NULL )
	{
		r3RecTrackBodyCreate( rdr->owner, gotId );
	}
}

static void r3RecDispatch_DestroyBody( const r3RecArgs_DestroyBody* a, r3RecReader* rdr )
{
	r3BodyId id = r3RecMakeBodyId( rdr, a->body );
	if ( rdr->owner != NULL )
	{
		r3RecTrackBodyDestroy( rdr->owner, id );
	}
	r3DestroyBody( id );
}

static void r3RecDispatch_BodySetTransform( const r3RecArgs_BodySetTransform* a, r3RecReader* rdr )
{
	r3Body_SetTransform( r3RecMakeBodyId( rdr, a->body ), a->position, a->rotation );
}

static void r3RecDispatch_BodySetLinearVelocity( const r3RecArgs_BodySetLinearVelocity* a, r3RecReader* rdr )
{
	r3Body_SetLinearVelocity( r3RecMakeBodyId( rdr, a->body ), a->v );
}

static void r3RecDispatch_BodySetType( const r3RecArgs_BodySetType* a, r3RecReader* rdr )
{
	r3Body_SetType( r3RecMakeBodyId( rdr, a->body ), (r3BodyType)a->type );
}

static void r3RecDispatch_BodySetName( const r3RecArgs_BodySetName* a, r3RecReader* rdr )
{
	r3Body_SetName( r3RecMakeBodyId( rdr, a->body ), a->name );
}

static void r3RecDispatch_BodySetAngularVelocity( const r3RecArgs_BodySetAngularVelocity* a, r3RecReader* rdr )
{
	r3Body_SetAngularVelocity( r3RecMakeBodyId( rdr, a->body ), a->w );
}

static void r3RecDispatch_BodySetTargetTransform( const r3RecArgs_BodySetTargetTransform* a, r3RecReader* rdr )
{
	r3Body_SetTargetTransform( r3RecMakeBodyId( rdr, a->body ), a->target, a->timeStep, a->wake );
}

static void r3RecDispatch_BodyApplyForce( const r3RecArgs_BodyApplyForce* a, r3RecReader* rdr )
{
	r3Body_ApplyForce( r3RecMakeBodyId( rdr, a->body ), a->force, a->point, a->wake );
}

static void r3RecDispatch_BodyApplyForceToCenter( const r3RecArgs_BodyApplyForceToCenter* a, r3RecReader* rdr )
{
	r3Body_ApplyForceToCenter( r3RecMakeBodyId( rdr, a->body ), a->force, a->wake );
}

static void r3RecDispatch_BodyApplyTorque( const r3RecArgs_BodyApplyTorque* a, r3RecReader* rdr )
{
	r3Body_ApplyTorque( r3RecMakeBodyId( rdr, a->body ), a->torque, a->wake );
}

static void r3RecDispatch_BodyApplyLinearImpulse( const r3RecArgs_BodyApplyLinearImpulse* a, r3RecReader* rdr )
{
	r3Body_ApplyLinearImpulse( r3RecMakeBodyId( rdr, a->body ), a->impulse, a->point, a->wake );
}

static void r3RecDispatch_BodyApplyLinearImpulseToCenter( const r3RecArgs_BodyApplyLinearImpulseToCenter* a, r3RecReader* rdr )
{
	r3Body_ApplyLinearImpulseToCenter( r3RecMakeBodyId( rdr, a->body ), a->impulse, a->wake );
}

static void r3RecDispatch_BodyApplyAngularImpulse( const r3RecArgs_BodyApplyAngularImpulse* a, r3RecReader* rdr )
{
	r3Body_ApplyAngularImpulse( r3RecMakeBodyId( rdr, a->body ), a->impulse, a->wake );
}

static void r3RecDispatch_BodySetMassData( const r3RecArgs_BodySetMassData* a, r3RecReader* rdr )
{
	r3Body_SetMassData( r3RecMakeBodyId( rdr, a->body ), a->massData );
}

static void r3RecDispatch_BodyApplyMassFromShapes( const r3RecArgs_BodyApplyMassFromShapes* a, r3RecReader* rdr )
{
	r3Body_ApplyMassFromShapes( r3RecMakeBodyId( rdr, a->body ) );
}

static void r3RecDispatch_BodySetLinearDamping( const r3RecArgs_BodySetLinearDamping* a, r3RecReader* rdr )
{
	r3Body_SetLinearDamping( r3RecMakeBodyId( rdr, a->body ), a->damping );
}

static void r3RecDispatch_BodySetAngularDamping( const r3RecArgs_BodySetAngularDamping* a, r3RecReader* rdr )
{
	r3Body_SetAngularDamping( r3RecMakeBodyId( rdr, a->body ), a->damping );
}

static void r3RecDispatch_BodySetGravityScale( const r3RecArgs_BodySetGravityScale* a, r3RecReader* rdr )
{
	r3Body_SetGravityScale( r3RecMakeBodyId( rdr, a->body ), a->scale );
}

static void r3RecDispatch_BodySetAwake( const r3RecArgs_BodySetAwake* a, r3RecReader* rdr )
{
	r3Body_SetAwake( r3RecMakeBodyId( rdr, a->body ), a->awake );
}

static void r3RecDispatch_BodyEnableSleep( const r3RecArgs_BodyEnableSleep* a, r3RecReader* rdr )
{
	r3Body_EnableSleep( r3RecMakeBodyId( rdr, a->body ), a->flag );
}

static void r3RecDispatch_BodySetSleepThreshold( const r3RecArgs_BodySetSleepThreshold* a, r3RecReader* rdr )
{
	r3Body_SetSleepThreshold( r3RecMakeBodyId( rdr, a->body ), a->threshold );
}

static void r3RecDispatch_BodySetSafetyFactor( const r3RecArgs_BodySetSafetyFactor* a, r3RecReader* rdr )
{
	r3Body_SetSafetyFactor( r3RecMakeBodyId( rdr, a->body ), a->value );
}

static void r3RecDispatch_BodyDisable( const r3RecArgs_BodyDisable* a, r3RecReader* rdr )
{
	r3Body_Disable( r3RecMakeBodyId( rdr, a->body ) );
}

static void r3RecDispatch_BodyEnable( const r3RecArgs_BodyEnable* a, r3RecReader* rdr )
{
	r3Body_Enable( r3RecMakeBodyId( rdr, a->body ) );
}

static void r3RecDispatch_BodySetMotionLocks( const r3RecArgs_BodySetMotionLocks* a, r3RecReader* rdr )
{
	r3Body_SetMotionLocks( r3RecMakeBodyId( rdr, a->body ), a->locks );
}

static void r3RecDispatch_BodySetBullet( const r3RecArgs_BodySetBullet* a, r3RecReader* rdr )
{
	r3Body_SetBullet( r3RecMakeBodyId( rdr, a->body ), a->flag );
}

static void r3RecDispatch_BodyAllowFastRotation( const r3RecArgs_BodyAllowFastRotation* a, r3RecReader* rdr )
{
	r3Body_AllowFastRotation( r3RecMakeBodyId( rdr, a->body ), a->flag );
}

static void r3RecDispatch_BodyEnableContactRecycling( const r3RecArgs_BodyEnableContactRecycling* a, r3RecReader* rdr )
{
	r3Body_EnableContactRecycling( r3RecMakeBodyId( rdr, a->body ), a->flag );
}

static void r3RecDispatch_BodyEnableHitEvents( const r3RecArgs_BodyEnableHitEvents* a, r3RecReader* rdr )
{
	r3Body_EnableHitEvents( r3RecMakeBodyId( rdr, a->body ), a->flag );
}

static void r3RecDispatch_CreateSphereShape( const r3RecArgs_CreateSphereShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	r3ShapeId gotId = r3CreateSphereShape( bodyId, &a->def, &a->sphere );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_CreateCapsuleShape( const r3RecArgs_CreateCapsuleShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	r3ShapeId gotId = r3CreateCapsuleShape( bodyId, &a->def, &a->capsule );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_CreateHullShape( const r3RecArgs_CreateHullShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	if ( !rdr->ok )
	{
		return;
	}
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryHull );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: hull geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	// Hull is cloned by r3CreateHullShape into the world DB; no caching needed.
	r3ShapeId gotId = r3CreateHullShape( bodyId, &a->def, (const r3HullData*)slot->bytes );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_CreateMeshShape( const r3RecArgs_CreateMeshShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	if ( !rdr->ok )
	{
		return;
	}
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryMesh );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: mesh geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	const r3MeshData* mesh = (const r3MeshData*)slot->bytes;
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	r3ShapeId gotId = r3CreateMeshShape( bodyId, &a->def, mesh, a->scale );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_CreateHeightFieldShape( const r3RecArgs_CreateHeightFieldShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	if ( !rdr->ok )
	{
		return;
	}
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryHeightField );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: heightfield geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	const r3HeightFieldData* hf = (const r3HeightFieldData*)slot->bytes;
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	r3ShapeId gotId = r3CreateHeightFieldShape( bodyId, &a->def, hf );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_CreateCompoundShape( const r3RecArgs_CreateCompoundShape* a, r3RecReader* rdr )
{
	r3ShapeId recId = r3RecR_SHAPEID( rdr );
	if ( !rdr->ok )
	{
		return;
	}
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryCompound );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: compound geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	const r3CompoundData* compound = (const r3CompoundData*)slot->bytes;
	r3BodyId bodyId = r3RecMakeBodyId( rdr, a->body );
	// r3CreateCompoundShape takes a non-const def pointer; cast away const for the scratch def
	r3ShapeDef shapeDef = a->def;
	r3ShapeId gotId = r3CreateBakedCompoundShape( bodyId, &shapeDef, compound );
	r3RecCheckShapeId( rdr, gotId, recId );
}

static void r3RecDispatch_DestroyShape( const r3RecArgs_DestroyShape* a, r3RecReader* rdr )
{
	r3DestroyShape( r3RecMakeShapeId( rdr, a->shape ), a->updateBodyMass );
}

static void r3RecDispatch_ShapeSetName( const r3RecArgs_ShapeSetName* a, r3RecReader* rdr )
{
	r3Shape_SetName( r3RecMakeShapeId( rdr, a->shape ), a->name );
}

static void r3RecDispatch_ShapeSetDensity( const r3RecArgs_ShapeSetDensity* a, r3RecReader* rdr )
{
	r3Shape_SetDensity( r3RecMakeShapeId( rdr, a->shape ), a->density, a->updateBodyMass );
}

static void r3RecDispatch_ShapeSetFriction( const r3RecArgs_ShapeSetFriction* a, r3RecReader* rdr )
{
	r3Shape_SetFriction( r3RecMakeShapeId( rdr, a->shape ), a->friction );
}

static void r3RecDispatch_ShapeSetRestitution( const r3RecArgs_ShapeSetRestitution* a, r3RecReader* rdr )
{
	r3Shape_SetRestitution( r3RecMakeShapeId( rdr, a->shape ), a->restitution );
}

static void r3RecDispatch_ShapeSetSurfaceMaterial( const r3RecArgs_ShapeSetSurfaceMaterial* a, r3RecReader* rdr )
{
	r3Shape_SetSurfaceMaterial( r3RecMakeShapeId( rdr, a->shape ), a->material );
}

static void r3RecDispatch_ShapeSetMeshMaterial( const r3RecArgs_ShapeSetMeshMaterial* a, r3RecReader* rdr )
{
	r3Shape_SetMeshMaterial( r3RecMakeShapeId( rdr, a->shape ), a->material, a->index );
}

static void r3RecDispatch_ShapeSetFilter( const r3RecArgs_ShapeSetFilter* a, r3RecReader* rdr )
{
	r3Shape_SetFilter( r3RecMakeShapeId( rdr, a->shape ), a->filter, a->invokeContacts );
}

static void r3RecDispatch_ShapeEnableSensorEvents( const r3RecArgs_ShapeEnableSensorEvents* a, r3RecReader* rdr )
{
	r3Shape_EnableSensorEvents( r3RecMakeShapeId( rdr, a->shape ), a->flag );
}

static void r3RecDispatch_ShapeEnableContactEvents( const r3RecArgs_ShapeEnableContactEvents* a, r3RecReader* rdr )
{
	r3Shape_EnableContactEvents( r3RecMakeShapeId( rdr, a->shape ), a->flag );
}

static void r3RecDispatch_ShapeEnablePreSolveEvents( const r3RecArgs_ShapeEnablePreSolveEvents* a, r3RecReader* rdr )
{
	r3Shape_EnablePreSolveEvents( r3RecMakeShapeId( rdr, a->shape ), a->flag );
}

static void r3RecDispatch_ShapeEnableHitEvents( const r3RecArgs_ShapeEnableHitEvents* a, r3RecReader* rdr )
{
	r3Shape_EnableHitEvents( r3RecMakeShapeId( rdr, a->shape ), a->flag );
}

static void r3RecDispatch_ShapeSetSphere( const r3RecArgs_ShapeSetSphere* a, r3RecReader* rdr )
{
	r3Shape_SetSphere( r3RecMakeShapeId( rdr, a->shape ), &a->sphere );
}

static void r3RecDispatch_ShapeSetCapsule( const r3RecArgs_ShapeSetCapsule* a, r3RecReader* rdr )
{
	r3Shape_SetCapsule( r3RecMakeShapeId( rdr, a->shape ), &a->capsule );
}

static void r3RecDispatch_ShapeSetHull( const r3RecArgs_ShapeSetHull* a, r3RecReader* rdr )
{
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryHull );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: hull geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	r3ShapeId shapeId = r3RecMakeShapeId( rdr, a->shape );
	r3Shape_SetHull( shapeId, (const r3HullData*)slot->bytes );
}

static void r3RecDispatch_ShapeSetMesh( const r3RecArgs_ShapeSetMesh* a, r3RecReader* rdr )
{
	uint32_t id = a->geometryId;
	r3RegistrySlot* slot = r3RecGetSlot( rdr, id, r3_geometryMesh );
	if ( slot == NULL )
	{
		printf( "r3ReplayFile: mesh geometryId %u is invalid\n", id );
		rdr->ok = false;
		return;
	}
	r3ShapeId shapeId = r3RecMakeShapeId( rdr, a->shape );
	const r3MeshData* mesh = (const r3MeshData*)slot->bytes;
	r3Shape_SetMesh( shapeId, mesh, a->scale );
}

static void r3RecDispatch_ShapeApplyWind( const r3RecArgs_ShapeApplyWind* a, r3RecReader* rdr )
{
	r3Shape_ApplyWind( r3RecMakeShapeId( rdr, a->shape ), a->wind, a->drag, a->lift, a->maxSpeed, a->wake );
}

// Joint creates: remap body ids in the def before calling the API.

static void r3RecDispatch_CreateParallelJoint( const r3RecArgs_CreateParallelJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3ParallelJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateParallelJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateDistanceJoint( const r3RecArgs_CreateDistanceJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3DistanceJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateDistanceJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateFilterJoint( const r3RecArgs_CreateFilterJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3FilterJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateFilterJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateMotorJoint( const r3RecArgs_CreateMotorJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3MotorJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateMotorJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreatePrismaticJoint( const r3RecArgs_CreatePrismaticJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3PrismaticJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreatePrismaticJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateRevoluteJoint( const r3RecArgs_CreateRevoluteJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3RevoluteJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateRevoluteJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateSphericalJoint( const r3RecArgs_CreateSphericalJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3SphericalJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateSphericalJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateWeldJoint( const r3RecArgs_CreateWeldJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3WeldJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateWeldJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateWheelJoint( const r3RecArgs_CreateWheelJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3WheelJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateWheelJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreateMoverJoint( const r3RecArgs_CreateMoverJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3MoverJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreateMoverJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_CreatePogoJoint( const r3RecArgs_CreatePogoJoint* a, r3RecReader* rdr )
{
	r3JointId recId = r3RecR_JOINTID( rdr );
	r3PogoJointDef def = a->def;
	def.base.bodyIdA = r3RecMakeBodyId( rdr, def.base.bodyIdA );
	def.base.bodyIdB = r3RecMakeBodyId( rdr, def.base.bodyIdB );
	r3RecCheckJointId( rdr, r3CreatePogoJoint( rdr->replayWorldId, &def ), recId );
}

static void r3RecDispatch_DestroyJoint( const r3RecArgs_DestroyJoint* a, r3RecReader* rdr )
{
	r3DestroyJoint( r3RecMakeJointId( rdr, a->joint ), a->wakeAttached );
}

static void r3RecDispatch_JointSetLocalFrameA( const r3RecArgs_JointSetLocalFrameA* a, r3RecReader* rdr )
{
	r3Joint_SetLocalFrameA( r3RecMakeJointId( rdr, a->joint ), a->localFrame );
}

static void r3RecDispatch_JointSetLocalFrameB( const r3RecArgs_JointSetLocalFrameB* a, r3RecReader* rdr )
{
	r3Joint_SetLocalFrameB( r3RecMakeJointId( rdr, a->joint ), a->localFrame );
}

static void r3RecDispatch_JointSetCollideConnected( const r3RecArgs_JointSetCollideConnected* a, r3RecReader* rdr )
{
	r3Joint_SetCollideConnected( r3RecMakeJointId( rdr, a->joint ), a->shouldCollide );
}

static void r3RecDispatch_JointWakeBodies( const r3RecArgs_JointWakeBodies* a, r3RecReader* rdr )
{
	r3Joint_WakeBodies( r3RecMakeJointId( rdr, a->joint ) );
}

static void r3RecDispatch_JointSetConstraintTuning( const r3RecArgs_JointSetConstraintTuning* a, r3RecReader* rdr )
{
	r3Joint_SetConstraintTuning( r3RecMakeJointId( rdr, a->joint ), a->hertz, a->dampingRatio );
}

static void r3RecDispatch_JointSetForceThreshold( const r3RecArgs_JointSetForceThreshold* a, r3RecReader* rdr )
{
	r3Joint_SetForceThreshold( r3RecMakeJointId( rdr, a->joint ), a->threshold );
}

static void r3RecDispatch_JointSetTorqueThreshold( const r3RecArgs_JointSetTorqueThreshold* a, r3RecReader* rdr )
{
	r3Joint_SetTorqueThreshold( r3RecMakeJointId( rdr, a->joint ), a->threshold );
}

static void r3RecDispatch_ParallelJointSetSpringHertz( const r3RecArgs_ParallelJointSetSpringHertz* a, r3RecReader* rdr )
{
	r3ParallelJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_ParallelJointSetSpringDampingRatio( const r3RecArgs_ParallelJointSetSpringDampingRatio* a,
															  r3RecReader* rdr )
{
	r3ParallelJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_ParallelJointSetMaxTorque( const r3RecArgs_ParallelJointSetMaxTorque* a, r3RecReader* rdr )
{
	r3ParallelJoint_SetMaxTorque( r3RecMakeJointId( rdr, a->joint ), a->maxTorque );
}

static void r3RecDispatch_DistanceJointSetLength( const r3RecArgs_DistanceJointSetLength* a, r3RecReader* rdr )
{
	r3DistanceJoint_SetLength( r3RecMakeJointId( rdr, a->joint ), a->length );
}

static void r3RecDispatch_DistanceJointEnableSpring( const r3RecArgs_DistanceJointEnableSpring* a, r3RecReader* rdr )
{
	r3DistanceJoint_EnableSpring( r3RecMakeJointId( rdr, a->joint ), a->enableSpring );
}

static void r3RecDispatch_DistanceJointSetSpringForceRange( const r3RecArgs_DistanceJointSetSpringForceRange* a,
															r3RecReader* rdr )
{
	r3DistanceJoint_SetSpringForceRange( r3RecMakeJointId( rdr, a->joint ), a->lowerForce, a->upperForce );
}

static void r3RecDispatch_DistanceJointSetSpringHertz( const r3RecArgs_DistanceJointSetSpringHertz* a, r3RecReader* rdr )
{
	r3DistanceJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_DistanceJointSetSpringDampingRatio( const r3RecArgs_DistanceJointSetSpringDampingRatio* a,
															  r3RecReader* rdr )
{
	r3DistanceJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_DistanceJointEnableLimit( const r3RecArgs_DistanceJointEnableLimit* a, r3RecReader* rdr )
{
	r3DistanceJoint_EnableLimit( r3RecMakeJointId( rdr, a->joint ), a->enableLimit );
}

static void r3RecDispatch_DistanceJointSetLengthRange( const r3RecArgs_DistanceJointSetLengthRange* a, r3RecReader* rdr )
{
	r3DistanceJoint_SetLengthRange( r3RecMakeJointId( rdr, a->joint ), a->minLength, a->maxLength );
}

static void r3RecDispatch_DistanceJointEnableMotor( const r3RecArgs_DistanceJointEnableMotor* a, r3RecReader* rdr )
{
	r3DistanceJoint_EnableMotor( r3RecMakeJointId( rdr, a->joint ), a->enableMotor );
}

static void r3RecDispatch_DistanceJointSetMotorSpeed( const r3RecArgs_DistanceJointSetMotorSpeed* a, r3RecReader* rdr )
{
	r3DistanceJoint_SetMotorSpeed( r3RecMakeJointId( rdr, a->joint ), a->motorSpeed );
}

static void r3RecDispatch_DistanceJointSetMaxMotorForce( const r3RecArgs_DistanceJointSetMaxMotorForce* a, r3RecReader* rdr )
{
	r3DistanceJoint_SetMaxMotorForce( r3RecMakeJointId( rdr, a->joint ), a->force );
}

static void r3RecDispatch_MotorJointSetLinearVelocity( const r3RecArgs_MotorJointSetLinearVelocity* a, r3RecReader* rdr )
{
	r3MotorJoint_SetLinearVelocity( r3RecMakeJointId( rdr, a->joint ), a->velocity );
}

static void r3RecDispatch_MotorJointSetAngularVelocity( const r3RecArgs_MotorJointSetAngularVelocity* a, r3RecReader* rdr )
{
	r3MotorJoint_SetAngularVelocity( r3RecMakeJointId( rdr, a->joint ), a->velocity );
}

static void r3RecDispatch_MotorJointSetMaxVelocityForce( const r3RecArgs_MotorJointSetMaxVelocityForce* a, r3RecReader* rdr )
{
	r3MotorJoint_SetMaxVelocityForce( r3RecMakeJointId( rdr, a->joint ), a->maxForce );
}

static void r3RecDispatch_MotorJointSetMaxVelocityTorque( const r3RecArgs_MotorJointSetMaxVelocityTorque* a, r3RecReader* rdr )
{
	r3MotorJoint_SetMaxVelocityTorque( r3RecMakeJointId( rdr, a->joint ), a->maxTorque );
}

static void r3RecDispatch_MotorJointSetLinearHertz( const r3RecArgs_MotorJointSetLinearHertz* a, r3RecReader* rdr )
{
	r3MotorJoint_SetLinearHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_MotorJointSetLinearDampingRatio( const r3RecArgs_MotorJointSetLinearDampingRatio* a, r3RecReader* rdr )
{
	r3MotorJoint_SetLinearDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->damping );
}

static void r3RecDispatch_MotorJointSetAngularHertz( const r3RecArgs_MotorJointSetAngularHertz* a, r3RecReader* rdr )
{
	r3MotorJoint_SetAngularHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_MotorJointSetAngularDampingRatio( const r3RecArgs_MotorJointSetAngularDampingRatio* a,
															r3RecReader* rdr )
{
	r3MotorJoint_SetAngularDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->damping );
}

static void r3RecDispatch_MotorJointSetMaxSpringForce( const r3RecArgs_MotorJointSetMaxSpringForce* a, r3RecReader* rdr )
{
	r3MotorJoint_SetMaxSpringForce( r3RecMakeJointId( rdr, a->joint ), a->maxForce );
}

static void r3RecDispatch_MotorJointSetMaxSpringTorque( const r3RecArgs_MotorJointSetMaxSpringTorque* a, r3RecReader* rdr )
{
	r3MotorJoint_SetMaxSpringTorque( r3RecMakeJointId( rdr, a->joint ), a->maxTorque );
}

static void r3RecDispatch_PrismaticJointEnableSpring( const r3RecArgs_PrismaticJointEnableSpring* a, r3RecReader* rdr )
{
	r3PrismaticJoint_EnableSpring( r3RecMakeJointId( rdr, a->joint ), a->enableSpring );
}

static void r3RecDispatch_PrismaticJointSetSpringHertz( const r3RecArgs_PrismaticJointSetSpringHertz* a, r3RecReader* rdr )
{
	r3PrismaticJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_PrismaticJointSetSpringDampingRatio( const r3RecArgs_PrismaticJointSetSpringDampingRatio* a,
															   r3RecReader* rdr )
{
	r3PrismaticJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_PrismaticJointSetTargetTranslation( const r3RecArgs_PrismaticJointSetTargetTranslation* a,
															  r3RecReader* rdr )
{
	r3PrismaticJoint_SetTargetTranslation( r3RecMakeJointId( rdr, a->joint ), a->translation );
}

static void r3RecDispatch_PrismaticJointEnableLimit( const r3RecArgs_PrismaticJointEnableLimit* a, r3RecReader* rdr )
{
	r3PrismaticJoint_EnableLimit( r3RecMakeJointId( rdr, a->joint ), a->enableLimit );
}

static void r3RecDispatch_PrismaticJointSetLimits( const r3RecArgs_PrismaticJointSetLimits* a, r3RecReader* rdr )
{
	r3PrismaticJoint_SetLimits( r3RecMakeJointId( rdr, a->joint ), a->lower, a->upper );
}

static void r3RecDispatch_PrismaticJointEnableMotor( const r3RecArgs_PrismaticJointEnableMotor* a, r3RecReader* rdr )
{
	r3PrismaticJoint_EnableMotor( r3RecMakeJointId( rdr, a->joint ), a->enableMotor );
}

static void r3RecDispatch_PrismaticJointSetMotorSpeed( const r3RecArgs_PrismaticJointSetMotorSpeed* a, r3RecReader* rdr )
{
	r3PrismaticJoint_SetMotorSpeed( r3RecMakeJointId( rdr, a->joint ), a->motorSpeed );
}

static void r3RecDispatch_PrismaticJointSetMaxMotorForce( const r3RecArgs_PrismaticJointSetMaxMotorForce* a, r3RecReader* rdr )
{
	r3PrismaticJoint_SetMaxMotorForce( r3RecMakeJointId( rdr, a->joint ), a->force );
}

static void r3RecDispatch_RevoluteJointEnableSpring( const r3RecArgs_RevoluteJointEnableSpring* a, r3RecReader* rdr )
{
	r3RevoluteJoint_EnableSpring( r3RecMakeJointId( rdr, a->joint ), a->enableSpring );
}

static void r3RecDispatch_RevoluteJointSetSpringHertz( const r3RecArgs_RevoluteJointSetSpringHertz* a, r3RecReader* rdr )
{
	r3RevoluteJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_RevoluteJointSetSpringDampingRatio( const r3RecArgs_RevoluteJointSetSpringDampingRatio* a,
															  r3RecReader* rdr )
{
	r3RevoluteJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_RevoluteJointSetTargetAngle( const r3RecArgs_RevoluteJointSetTargetAngle* a, r3RecReader* rdr )
{
	r3RevoluteJoint_SetTargetAngle( r3RecMakeJointId( rdr, a->joint ), a->angle );
}

static void r3RecDispatch_RevoluteJointEnableLimit( const r3RecArgs_RevoluteJointEnableLimit* a, r3RecReader* rdr )
{
	r3RevoluteJoint_EnableLimit( r3RecMakeJointId( rdr, a->joint ), a->enableLimit );
}

static void r3RecDispatch_RevoluteJointSetLimits( const r3RecArgs_RevoluteJointSetLimits* a, r3RecReader* rdr )
{
	r3RevoluteJoint_SetLimits( r3RecMakeJointId( rdr, a->joint ), a->lower, a->upper );
}

static void r3RecDispatch_RevoluteJointEnableMotor( const r3RecArgs_RevoluteJointEnableMotor* a, r3RecReader* rdr )
{
	r3RevoluteJoint_EnableMotor( r3RecMakeJointId( rdr, a->joint ), a->enableMotor );
}

static void r3RecDispatch_RevoluteJointSetMotorSpeed( const r3RecArgs_RevoluteJointSetMotorSpeed* a, r3RecReader* rdr )
{
	r3RevoluteJoint_SetMotorSpeed( r3RecMakeJointId( rdr, a->joint ), a->motorSpeed );
}

static void r3RecDispatch_RevoluteJointSetMaxMotorTorque( const r3RecArgs_RevoluteJointSetMaxMotorTorque* a, r3RecReader* rdr )
{
	r3RevoluteJoint_SetMaxMotorTorque( r3RecMakeJointId( rdr, a->joint ), a->torque );
}

static void r3RecDispatch_SphericalJointEnableConeLimit( const r3RecArgs_SphericalJointEnableConeLimit* a, r3RecReader* rdr )
{
	r3SphericalJoint_EnableConeLimit( r3RecMakeJointId( rdr, a->joint ), a->enableLimit );
}

static void r3RecDispatch_SphericalJointSetConeLimit( const r3RecArgs_SphericalJointSetConeLimit* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetConeLimit( r3RecMakeJointId( rdr, a->joint ), a->angleRadians );
}

static void r3RecDispatch_SphericalJointEnableTwistLimit( const r3RecArgs_SphericalJointEnableTwistLimit* a, r3RecReader* rdr )
{
	r3SphericalJoint_EnableTwistLimit( r3RecMakeJointId( rdr, a->joint ), a->enableLimit );
}

static void r3RecDispatch_SphericalJointSetTwistLimits( const r3RecArgs_SphericalJointSetTwistLimits* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetTwistLimits( r3RecMakeJointId( rdr, a->joint ), a->lower, a->upper );
}

static void r3RecDispatch_SphericalJointEnableSpring( const r3RecArgs_SphericalJointEnableSpring* a, r3RecReader* rdr )
{
	r3SphericalJoint_EnableSpring( r3RecMakeJointId( rdr, a->joint ), a->enableSpring );
}

static void r3RecDispatch_SphericalJointSetSpringHertz( const r3RecArgs_SphericalJointSetSpringHertz* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_SphericalJointSetSpringDampingRatio( const r3RecArgs_SphericalJointSetSpringDampingRatio* a,
															   r3RecReader* rdr )
{
	r3SphericalJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_SphericalJointSetTargetRotation( const r3RecArgs_SphericalJointSetTargetRotation* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetTargetRotation( r3RecMakeJointId( rdr, a->joint ), a->targetRotation );
}

static void r3RecDispatch_SphericalJointEnableMotor( const r3RecArgs_SphericalJointEnableMotor* a, r3RecReader* rdr )
{
	r3SphericalJoint_EnableMotor( r3RecMakeJointId( rdr, a->joint ), a->enableMotor );
}

static void r3RecDispatch_SphericalJointSetMotorVelocity( const r3RecArgs_SphericalJointSetMotorVelocity* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetMotorVelocity( r3RecMakeJointId( rdr, a->joint ), a->motorVelocity );
}

static void r3RecDispatch_SphericalJointSetMaxMotorTorque( const r3RecArgs_SphericalJointSetMaxMotorTorque* a, r3RecReader* rdr )
{
	r3SphericalJoint_SetMaxMotorTorque( r3RecMakeJointId( rdr, a->joint ), a->torque );
}

static void r3RecDispatch_WeldJointSetLinearHertz( const r3RecArgs_WeldJointSetLinearHertz* a, r3RecReader* rdr )
{
	r3WeldJoint_SetLinearHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_WeldJointSetLinearDampingRatio( const r3RecArgs_WeldJointSetLinearDampingRatio* a, r3RecReader* rdr )
{
	r3WeldJoint_SetLinearDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_WeldJointSetAngularHertz( const r3RecArgs_WeldJointSetAngularHertz* a, r3RecReader* rdr )
{
	r3WeldJoint_SetAngularHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_WeldJointSetAngularDampingRatio( const r3RecArgs_WeldJointSetAngularDampingRatio* a, r3RecReader* rdr )
{
	r3WeldJoint_SetAngularDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_WheelJointEnableSuspension( const r3RecArgs_WheelJointEnableSuspension* a, r3RecReader* rdr )
{
	r3WheelJoint_EnableSuspension( r3RecMakeJointId( rdr, a->joint ), a->flag );
}

static void r3RecDispatch_WheelJointSetSuspensionHertz( const r3RecArgs_WheelJointSetSuspensionHertz* a, r3RecReader* rdr )
{
	r3WheelJoint_SetSuspensionHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_WheelJointSetSuspensionDampingRatio( const r3RecArgs_WheelJointSetSuspensionDampingRatio* a,
															   r3RecReader* rdr )
{
	r3WheelJoint_SetSuspensionDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_WheelJointEnableSuspensionLimit( const r3RecArgs_WheelJointEnableSuspensionLimit* a, r3RecReader* rdr )
{
	r3WheelJoint_EnableSuspensionLimit( r3RecMakeJointId( rdr, a->joint ), a->flag );
}

static void r3RecDispatch_WheelJointSetSuspensionLimits( const r3RecArgs_WheelJointSetSuspensionLimits* a, r3RecReader* rdr )
{
	r3WheelJoint_SetSuspensionLimits( r3RecMakeJointId( rdr, a->joint ), a->lower, a->upper );
}

static void r3RecDispatch_WheelJointEnableSpinMotor( const r3RecArgs_WheelJointEnableSpinMotor* a, r3RecReader* rdr )
{
	r3WheelJoint_EnableSpinMotor( r3RecMakeJointId( rdr, a->joint ), a->flag );
}

static void r3RecDispatch_WheelJointSetSpinMotorSpeed( const r3RecArgs_WheelJointSetSpinMotorSpeed* a, r3RecReader* rdr )
{
	r3WheelJoint_SetSpinMotorSpeed( r3RecMakeJointId( rdr, a->joint ), a->speed );
}

static void r3RecDispatch_WheelJointSetMaxSpinTorque( const r3RecArgs_WheelJointSetMaxSpinTorque* a, r3RecReader* rdr )
{
	r3WheelJoint_SetMaxSpinTorque( r3RecMakeJointId( rdr, a->joint ), a->torque );
}

static void r3RecDispatch_WheelJointEnableSteering( const r3RecArgs_WheelJointEnableSteering* a, r3RecReader* rdr )
{
	r3WheelJoint_EnableSteering( r3RecMakeJointId( rdr, a->joint ), a->flag );
}

static void r3RecDispatch_WheelJointSetSteeringHertz( const r3RecArgs_WheelJointSetSteeringHertz* a, r3RecReader* rdr )
{
	r3WheelJoint_SetSteeringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_WheelJointSetSteeringDampingRatio( const r3RecArgs_WheelJointSetSteeringDampingRatio* a,
															 r3RecReader* rdr )
{
	r3WheelJoint_SetSteeringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_WheelJointSetMaxSteeringTorque( const r3RecArgs_WheelJointSetMaxSteeringTorque* a, r3RecReader* rdr )
{
	r3WheelJoint_SetMaxSteeringTorque( r3RecMakeJointId( rdr, a->joint ), a->torque );
}

static void r3RecDispatch_WheelJointEnableSteeringLimit( const r3RecArgs_WheelJointEnableSteeringLimit* a, r3RecReader* rdr )
{
	r3WheelJoint_EnableSteeringLimit( r3RecMakeJointId( rdr, a->joint ), a->flag );
}

static void r3RecDispatch_WheelJointSetSteeringLimits( const r3RecArgs_WheelJointSetSteeringLimits* a, r3RecReader* rdr )
{
	r3WheelJoint_SetSteeringLimits( r3RecMakeJointId( rdr, a->joint ), a->lower, a->upper );
}

static void r3RecDispatch_WheelJointSetTargetSteeringAngle( const r3RecArgs_WheelJointSetTargetSteeringAngle* a,
															r3RecReader* rdr )
{
	r3WheelJoint_SetTargetSteeringAngle( r3RecMakeJointId( rdr, a->joint ), a->radians );
}

static void r3RecDispatch_MoverJointSetLinearVelocity(
	const r3RecArgs_MoverJointSetLinearVelocity* a, r3RecReader* rdr )
{
	r3MoverJoint_SetLinearVelocity( r3RecMakeJointId( rdr, a->joint ), a->velocity );
}

static void r3RecDispatch_MoverJointSetMaxVelocityForce(
	const r3RecArgs_MoverJointSetMaxVelocityForce* a, r3RecReader* rdr )
{
	r3MoverJoint_SetMaxVelocityForce( r3RecMakeJointId( rdr, a->joint ), a->maxForce );
}

static void r3RecDispatch_PogoJointSetRestLength( const r3RecArgs_PogoJointSetRestLength* a,
												  r3RecReader* rdr )
{
	r3PogoJoint_SetRestLength( r3RecMakeJointId( rdr, a->joint ), a->length );
}

static void r3RecDispatch_PogoJointSetSpringHertz( const r3RecArgs_PogoJointSetSpringHertz* a,
												   r3RecReader* rdr )
{
	r3PogoJoint_SetSpringHertz( r3RecMakeJointId( rdr, a->joint ), a->hertz );
}

static void r3RecDispatch_PogoJointSetSpringDampingRatio(
	const r3RecArgs_PogoJointSetSpringDampingRatio* a, r3RecReader* rdr )
{
	r3PogoJoint_SetSpringDampingRatio( r3RecMakeJointId( rdr, a->joint ), a->dampingRatio );
}

static void r3RecDispatch_PogoJointSetMaxTensionForce(
	const r3RecArgs_PogoJointSetMaxTensionForce* a, r3RecReader* rdr )
{
	r3PogoJoint_SetMaxTensionForce( r3RecMakeJointId( rdr, a->joint ), a->force );
}

static void r3RecDispatch_PogoJointSetMaxCompressionForce(
	const r3RecArgs_PogoJointSetMaxCompressionForce* a, r3RecReader* rdr )
{
	r3PogoJoint_SetMaxCompressionForce( r3RecMakeJointId( rdr, a->joint ), a->force );
}

static void r3RecDispatch_PogoJointSetNormal( const r3RecArgs_PogoJointSetNormal* a, r3RecReader* rdr )
{
	r3PogoJoint_SetNormal( r3RecMakeJointId( rdr, a->joint ), a->normal );
}

static void r3RecDispatch_StateHash( const r3RecArgs_StateHash* a, r3RecReader* rdr )
{
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	uint64_t computed = r3HashWorldState( world );
	if ( computed != a->hash )
	{
		printf( "r3ReplayFile: StateHash mismatch (recorded=0x%" PRIx64 ", computed=0x%" PRIx64 ")\n", a->hash, computed );
		rdr->diverged = true;
	}
}

static void r3RecDispatch_RecordingBounds( const r3RecArgs_RecordingBounds* a, r3RecReader* rdr )
{
	// Primary resolve is the open-time scan, this keeps the value right if it ever moves earlier
	if ( rdr->owner != NULL )
	{
		rdr->owner->bounds = a->bounds;
	}
}

// Spatial query replay. The recorded inputs come through the manifest; here the variable-length hit
// tail is read back, the query re-issued against the replay world, and each callback hit compared to
// what was recorded. Any mismatch latches rdr->diverged. When a player owns the reader the hits are
// also stashed for the viewer overlay. The stash helpers dereference the player struct, defined later
// in this file, so they are forward declared and implemented in Block B below.

static void r3RecGrow( void** data, int* capacity, int need, int keep, int elemSize );
static r3RecDrawQuery* r3RecStashQueryBegin( r3RecPlayer* player, int kind, const r3RecRecordedHit* hits, int hitCount );

// Grow the reader's hit scratch to at least n entries, preserving contents. n is bounded by the file
// size since every recorded hit consumes at least one byte, so a corrupt count fails the read.
void r3RecEnsureHits( r3RecReader* rdr, int n )
{
	r3RecReserveScratch( rdr, (void**)&rdr->hits, &rdr->hitCap, n, (int)sizeof( r3RecRecordedHit ) );
}

// Bitwise float compare so the determinism check is exact, not within a tolerance.
static bool r3RecF32Differs( float a, float b )
{
	uint32_t ua, ub;
	memcpy( &ua, &a, 4 );
	memcpy( &ub, &b, 4 );
	return ua != ub;
}

static bool r3RecVec3Differs( r3Vec3 a, r3Vec3 b )
{
	return r3RecF32Differs( a.x, b.x ) || r3RecF32Differs( a.y, b.y ) || r3RecF32Differs( a.z, b.z );
}

// Shared context for the replay trampolines: walks recorded hits in order, flagging any divergence
// from the re-issued query.
typedef struct r3RecReplayQueryCtx
{
	r3RecReader* rdr;
	const r3RecRecordedHit* hits;
	int count;
	int cursor;
} r3RecReplayQueryCtx;

static bool r3RecReplayOverlapTrampoline( r3ShapeId id, void* ctx )
{
	r3RecReplayQueryCtx* rc = ctx;
	if ( rc->cursor >= rc->count )
	{
		rc->rdr->diverged = true;
		return false;
	}
	const r3RecRecordedHit* h = &rc->hits[rc->cursor++];
	if ( id.index1 != h->id.index1 || id.generation != h->id.generation )
	{
		rc->rdr->diverged = true;
	}
	return h->userReturnB;
}

// The mover filter has the same bool(shapeId, ctx) shape as an overlap callback, so it replays the
// same way. A distinct typed wrapper keeps the function-pointer types clean.
static bool r3RecReplayMoverFilterTrampoline( r3ShapeId id, void* ctx )
{
	return r3RecReplayOverlapTrampoline( id, ctx );
}

static float r3RecReplayCastTrampoline( r3ShapeId id, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId,
										int triangleIndex, int childIndex, void* ctx )
{
	r3RecReplayQueryCtx* rc = ctx;
	if ( rc->cursor >= rc->count )
	{
		rc->rdr->diverged = true;
		return 0.0f;
	}
	const r3RecRecordedHit* h = &rc->hits[rc->cursor++];
	// Positions compared through a full-width delta, truncating both sides would pass vacuously far
	// from the origin.
	if ( id.index1 != h->id.index1 || id.generation != h->id.generation ||
		 r3RecVec3Differs( r3SubPos( point, h->point ), r3Vec3_zero ) || r3RecVec3Differs( normal, h->normal ) ||
		 r3RecF32Differs( fraction, h->fraction ) || userMaterialId != h->userMaterialId || triangleIndex != h->triangleIndex ||
		 childIndex != h->childIndex )
	{
		rc->rdr->diverged = true;
	}
	return h->userReturnF;
}

// 3D delivers a whole shape's planes in one call. The recorded group starts at the cursor with its
// plane count and user return replicated on each hit, so compare the batch and advance by the
// recorded count to stay aligned with the stream even when the count itself diverged.
static bool r3RecReplayPlaneTrampoline( r3ShapeId id, const r3PlaneResult* planes, int planeCount, void* ctx )
{
	r3RecReplayQueryCtx* rc = ctx;
	if ( rc->cursor >= rc->count )
	{
		rc->rdr->diverged = true;
		return true;
	}
	const r3RecRecordedHit* head = &rc->hits[rc->cursor];
	int recordedCount = head->planeCount;
	bool ret = head->userReturnB;
	if ( id.index1 != head->id.index1 || id.generation != head->id.generation || recordedCount != planeCount )
	{
		rc->rdr->diverged = true;
	}
	int n = recordedCount < planeCount ? recordedCount : planeCount;
	for ( int i = 0; i < n; ++i )
	{
		const r3RecRecordedHit* h = &rc->hits[rc->cursor + i];
		if ( r3RecVec3Differs( h->plane.plane.normal, planes[i].plane.normal ) ||
			 r3RecF32Differs( h->plane.plane.offset, planes[i].plane.offset ) ||
			 r3RecVec3Differs( h->plane.point, planes[i].point ) || h->plane.triangleIndex != planes[i].triangleIndex ||
			 h->plane.childIndex != planes[i].childIndex || h->plane.materialIndex != planes[i].materialIndex )
		{
			rc->rdr->diverged = true;
		}
	}
	rc->cursor += recordedCount;
	return ret;
}

// Copy a decoded proxy's points into a draw record so the overlay does not depend on reader scratch.
static void r3RecStashProxy( r3RecDrawQuery* q, const r3ShapeProxy* proxy )
{
	int count = proxy->count;
	if ( count > R3_MAX_SHAPE_CAST_POINTS )
		count = R3_MAX_SHAPE_CAST_POINTS;
	q->proxyCount = count;
	q->proxyRadius = proxy->radius;
	for ( int i = 0; i < count; ++i )
	{
		q->proxyPoints[i] = proxy->points[i];
	}
}

// Tight world-space bounds of a query's swept geometry, so the viewer can frame any query and not
// just the overlap AABB. Mover and proxy points are origin relative. A cast sweeps the shape from the
// origin to origin plus translation. The overlap AABB is already a world-space box.
static void r3RecComputeQueryBounds( r3RecDrawQuery* q )
{
	if ( q->kind == R3_RECQ_OVERLAP_AABB )
	{
		return;
	}

	// Shape points relative to the origin, plus the fattening radius. A ray has no shape, so it falls
	// through to a single point at the origin.
	r3Vec3 local[R3_MAX_SHAPE_CAST_POINTS];
	int count = 0;
	float radius = 0.0f;
	switch ( q->kind )
	{
		case R3_RECQ_CAST_MOVER:
		case R3_RECQ_COLLIDE_MOVER:
			local[0] = q->mover.center1;
			local[1] = q->mover.center2;
			count = 2;
			radius = q->mover.radius;
			break;

		case R3_RECQ_OVERLAP_SHAPE:
		case R3_RECQ_CAST_SHAPE:
			count = q->proxyCount;
			for ( int i = 0; i < count; ++i )
			{
				local[i] = q->proxyPoints[i];
			}
			radius = q->proxyRadius;
			break;

		default:
			break;
	}
	if ( count == 0 )
	{
		local[0] = r3Vec3_zero;
		count = 1;
	}

	// Sweep each point across the translation. A non-cast query has zero translation, so both ends
	// coincide and the duplicates fold away.
	r3Pos end = r3OffsetPos( q->origin, q->translation );
	r3Vec3 world[2 * R3_MAX_SHAPE_CAST_POINTS] = { 0 };
	int n = 0;
	for ( int i = 0; i < count; ++i )
	{
		world[n++] = r3ToVec3( r3OffsetPos( q->origin, local[i] ) );
		world[n++] = r3ToVec3( r3OffsetPos( end, local[i] ) );
	}
	q->aabb = r3MakeAABB( world, n, radius );
}

static void r3RecDispatch_QueryOverlapAABB( const r3RecArgs_QueryOverlapAABB* a, r3RecReader* rdr )
{
	uint32_t n = r3RecR_U32( rdr );
	r3RecEnsureHits( rdr, (int)n );
	if ( !rdr->ok )
		return;
	for ( uint32_t i = 0; i < n; ++i )
	{
		rdr->hits[i].id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		rdr->hits[i].userReturnB = r3RecR_BOOL( rdr );
	}
	(void)r3RecR_TREESTATS( rdr );
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, (int)n, 0 };
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	world->replayLegacyQueryTermination = rdr->legacyQueryTermination;
	r3World_OverlapAABB( rdr->replayWorldId, a->aabb, a->filter, r3RecReplayOverlapTrampoline, &rc );
	world->replayLegacyQueryTermination = false;
	if ( rc.cursor != (int)n )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_OVERLAP_AABB, rdr->hits, (int)n );
		q->filter = a->filter;
		q->aabb = a->aabb;
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryOverlapShape( const r3RecArgs_QueryOverlapShape* a, r3RecReader* rdr )
{
	uint32_t n = r3RecR_U32( rdr );
	r3RecEnsureHits( rdr, (int)n );
	if ( !rdr->ok )
		return;
	for ( uint32_t i = 0; i < n; ++i )
	{
		rdr->hits[i].id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		rdr->hits[i].userReturnB = r3RecR_BOOL( rdr );
	}
	(void)r3RecR_TREESTATS( rdr );
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, (int)n, 0 };
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	world->replayLegacyQueryTermination = rdr->legacyQueryTermination;
	r3World_OverlapShape( rdr->replayWorldId, a->origin, &a->proxy, a->filter, r3RecReplayOverlapTrampoline, &rc );
	world->replayLegacyQueryTermination = false;
	if ( rc.cursor != (int)n )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_OVERLAP_SHAPE, rdr->hits, (int)n );
		q->filter = a->filter;
		q->origin = a->origin;
		r3RecStashProxy( q, &a->proxy );
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryCastRay( const r3RecArgs_QueryCastRay* a, r3RecReader* rdr )
{
	uint32_t n = r3RecR_U32( rdr );
	r3RecEnsureHits( rdr, (int)n );
	if ( !rdr->ok )
		return;
	for ( uint32_t i = 0; i < n; ++i )
	{
		rdr->hits[i].id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		rdr->hits[i].point = r3RecR_POSITION( rdr );
		rdr->hits[i].normal = r3RecR_VEC3( rdr );
		rdr->hits[i].fraction = r3RecR_F32( rdr );
		rdr->hits[i].userMaterialId = r3RecR_U64( rdr );
		rdr->hits[i].triangleIndex = r3RecR_I32( rdr );
		rdr->hits[i].childIndex = r3RecR_I32( rdr );
		rdr->hits[i].userReturnF = r3RecR_F32( rdr );
	}
	(void)r3RecR_TREESTATS( rdr );
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, (int)n, 0 };
	r3World_CastRay( rdr->replayWorldId, a->origin, a->translation, a->filter, r3RecReplayCastTrampoline, &rc );
	if ( rc.cursor != (int)n )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_CAST_RAY, rdr->hits, (int)n );
		q->filter = a->filter;
		q->origin = a->origin;
		q->translation = a->translation;
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryCastShape( const r3RecArgs_QueryCastShape* a, r3RecReader* rdr )
{
	uint32_t n = r3RecR_U32( rdr );
	r3RecEnsureHits( rdr, (int)n );
	if ( !rdr->ok )
		return;
	for ( uint32_t i = 0; i < n; ++i )
	{
		rdr->hits[i].id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		rdr->hits[i].point = r3RecR_POSITION( rdr );
		rdr->hits[i].normal = r3RecR_VEC3( rdr );
		rdr->hits[i].fraction = r3RecR_F32( rdr );
		rdr->hits[i].userMaterialId = r3RecR_U64( rdr );
		rdr->hits[i].triangleIndex = r3RecR_I32( rdr );
		rdr->hits[i].childIndex = r3RecR_I32( rdr );
		rdr->hits[i].userReturnF = r3RecR_F32( rdr );
	}
	(void)r3RecR_TREESTATS( rdr );
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, (int)n, 0 };
	r3World_CastShape( rdr->replayWorldId, a->origin, &a->proxy, a->translation, a->filter, r3RecReplayCastTrampoline, &rc );
	if ( rc.cursor != (int)n )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_CAST_SHAPE, rdr->hits, (int)n );
		q->filter = a->filter;
		q->origin = a->origin;
		q->translation = a->translation;
		r3RecStashProxy( q, &a->proxy );
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryCastRayClosest( const r3RecArgs_QueryCastRayClosest* a, r3RecReader* rdr )
{
	r3RayResult rec = r3RecR_RAYRESULT( rdr );
	if ( !rdr->ok )
		return;
	r3RayResult got = r3World_CastRayClosest( rdr->replayWorldId, a->origin, a->translation, a->filter );
	r3ShapeId recId = r3RecMakeShapeId( rdr, rec.shapeId );
	if ( got.hit != rec.hit ||
		 ( got.hit &&
		   ( got.shapeId.index1 != recId.index1 || got.shapeId.generation != recId.generation ||
			 r3RecVec3Differs( r3SubPos( got.point, rec.point ), r3Vec3_zero ) || r3RecVec3Differs( got.normal, rec.normal ) ||
			 r3RecF32Differs( got.fraction, rec.fraction ) || got.userMaterialId != rec.userMaterialId ) ) )
	{
		rdr->diverged = true;
	}
	if ( rdr->owner )
	{
		// Stash the closest result as a single pooled hit so the shared draw loop renders its point.
		r3RecRecordedHit h = { 0 };
		h.id = recId;
		h.point = rec.point;
		h.normal = rec.normal;
		h.fraction = rec.fraction;
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_CAST_RAY_CLOSEST, &h, rec.hit ? 1 : 0 );
		q->filter = a->filter;
		q->origin = a->origin;
		q->translation = a->translation;
		q->rayResult = rec;
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryCastMover( const r3RecArgs_QueryCastMover* a, r3RecReader* rdr )
{
	uint32_t n = r3RecR_U32( rdr );
	r3RecEnsureHits( rdr, (int)n );
	if ( !rdr->ok )
		return;
	for ( uint32_t i = 0; i < n; ++i )
	{
		rdr->hits[i].id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		rdr->hits[i].userReturnB = r3RecR_BOOL( rdr );
	}
	float recFraction = r3RecR_F32( rdr );
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, (int)n, 0 };
	float got = r3World_CastMover( rdr->replayWorldId, a->origin, &a->mover, a->translation, a->filter,
								   r3RecReplayMoverFilterTrampoline, &rc );
	if ( rc.cursor != (int)n || r3RecF32Differs( got, recFraction ) )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_CAST_MOVER, NULL, 0 );
		q->filter = a->filter;
		q->origin = a->origin;
		q->mover = a->mover;
		q->translation = a->translation;
		q->castFraction = recFraction;
		r3RecComputeQueryBounds( q );
	}
}

static void r3RecDispatch_QueryCollideMover( const r3RecArgs_QueryCollideMover* a, r3RecReader* rdr )
{
	// Recorded as shapeCount groups, each: shapeId, planeCount, planeCount planes, user return. Flatten
	// into one hit per plane with the group's count and return replicated, so the replay walker can
	// re-group per shape.
	uint32_t shapeCount = r3RecR_U32( rdr );
	int total = 0;
	for ( uint32_t s = 0; s < shapeCount; ++s )
	{
		r3ShapeId id = r3RecMakeShapeId( rdr, r3RecR_SHAPEID( rdr ) );
		int planeCount = r3RecR_I32( rdr );
		if ( planeCount < 0 )
			planeCount = 0;
		r3RecEnsureHits( rdr, total + planeCount );
		if ( !rdr->ok )
			return;
		for ( int i = 0; i < planeCount; ++i )
		{
			rdr->hits[total + i].plane = r3RecR_PLANERESULT( rdr );
		}
		bool ret = r3RecR_BOOL( rdr );
		for ( int i = 0; i < planeCount; ++i )
		{
			rdr->hits[total + i].id = id;
			rdr->hits[total + i].planeCount = planeCount;
			rdr->hits[total + i].userReturnB = ret;
		}
		total += planeCount;
	}
	if ( !rdr->ok )
		return;
	r3RecReplayQueryCtx rc = { rdr, rdr->hits, total, 0 };
	r3World* world = r3GetWorldFromId( rdr->replayWorldId );
	world->replayLegacyQueryTermination = rdr->legacyQueryTermination;
	r3World_CollideMover( rdr->replayWorldId, a->origin, &a->mover, a->filter, r3RecReplayPlaneTrampoline, &rc );
	world->replayLegacyQueryTermination = false;
	if ( rc.cursor != total )
		rdr->diverged = true;
	if ( rdr->owner )
	{
		r3RecDrawQuery* q = r3RecStashQueryBegin( rdr->owner, R3_RECQ_COLLIDE_MOVER, rdr->hits, total );
		q->filter = a->filter;
		q->origin = a->origin;
		q->mover = a->mover;
		r3RecComputeQueryBounds( q );
	}
}

// Stash the identity key of the query that immediately follows. Consumed by the next stash.
static void r3RecDispatch_QueryTag( const r3RecArgs_QueryTag* a, r3RecReader* rdr )
{
	rdr->pendingQueryKey = a->key;
}

// X-macro dispatch switch: read opcode+u24 payloadSize, dispatch, skip unknown ops.
// Returns the opcode dispatched, or -1 when the stream is exhausted or broken.

static int r3RecDispatchOne( r3RecReader* rdr )
{
	if ( rdr->cursor >= rdr->size || !rdr->ok )
	{
		return -1;
	}
	uint8_t opcode = r3RecR_U8( rdr );
	uint32_t payloadSize = r3RecR_U24( rdr );
	if ( !rdr->ok )
	{
		return -1;
	}

	int payloadStart = rdr->cursor;
	float previousScale = r3SetLengthUnitsOverride( rdr->lengthScale );

	switch ( opcode )
	{
#define ARG( TAG, field ) a.field = r3RecR_##TAG( rdr );
#define R3_REC_OP( op, Name, RET, ... )                                                                                          \
	case op:                                                                                                                     \
	{                                                                                                                            \
		r3RecArgs_##Name a;                                                                                                      \
		memset( &a, 0, sizeof( a ) );                                                                                            \
		__VA_ARGS__                                                                                                              \
		if ( rdr->ok )                                                                                                           \
		{                                                                                                                        \
			r3RecDispatch_##Name( &a, rdr );                                                                                     \
		}                                                                                                                        \
		break;                                                                                                                   \
	}
#include "recording_ops.inl"
#undef R3_REC_OP
#undef ARG
		default:
			printf( "r3ReplayFile: unknown opcode 0x%02X, skipping %u bytes\n", opcode, payloadSize );
			// payloadStart is in bounds, so size - payloadStart is the bytes left to skip over
			if ( payloadSize > (uint32_t)( rdr->size - payloadStart ) )
			{
				rdr->ok = false;
			}
			else
			{
				rdr->cursor = payloadStart + (int)payloadSize;
			}
			break;
	}
	r3SetLengthUnitsOverride( previousScale );
	return (int)(unsigned)opcode;
}

// Public entry point

bool r3ValidateReplay( const void* data, int size, int workerCount )
{
	r3RecPlayer* player = r3CreatePlayer( data, size, workerCount );
	if ( player == NULL )
	{
		return false;
	}

	while ( r3RecPlayer_StepFrame( player ) )
	{
		if ( player->rdr.diverged )
		{
			break;
		}
	}
	// Validate trailing inputs without publishing them as a player frame.
	while ( player->rdr.ok && !player->rdr.diverged && player->rdr.cursor < player->registryEnd )
	{
		int op = r3RecDispatchOne( &player->rdr );
		if ( op < 0 || op == r3_recOpDestroyWorld )
		{
			break;
		}
	}

	bool ok = player->rdr.ok && player->rdr.diverged == false;
	r3DestroyPlayer( player );
	return ok;
}

// r3RecPlayer implementation

#define R3_REC_KEYFRAME_INTERVAL_DEFAULT 16
#define R3_REC_KEYFRAME_BUDGET_DEFAULT ( (size_t)512 * 1024 * 1024 )

// Overflow-safe growth for the player's accumulating arrays. Counts come from the replay itself,
// not the file, so this only guards the byte-size multiply. Preserves keep elements.
static void r3RecGrow( void** data, int* capacity, int need, int keep, int elemSize )
{
	if ( need <= *capacity )
	{
		return;
	}
	int newCap = *capacity == 0 ? 8 : 2 * *capacity;
	if ( newCap < need )
	{
		newCap = need;
	}
	void* grown = r3Alloc( (size_t)newCap * (size_t)elemSize );
	if ( *data != NULL )
	{
		if ( keep > 0 )
		{
			memcpy( grown, *data, (size_t)keep * (size_t)elemSize );
		}
		r3Free( *data, (size_t)*capacity * (size_t)elemSize );
	}
	*data = grown;
	*capacity = newCap;
}

// Block B: per-frame query store helpers. Forward declared above the query dispatchers, which run
// before the player struct is defined, so the player-dereferencing code lives here.

static void r3RecGrowFrameQueries( r3RecPlayer* player )
{
	r3RecGrow( (void**)&player->frameQueries, &player->frameQueryCap, player->frameQueryCount + 1, player->frameQueryCount,
			   (int)sizeof( r3RecDrawQuery ) );
}

static void r3RecGrowFrameHits( r3RecPlayer* player, int need )
{
	r3RecGrow( (void**)&player->frameHits, &player->frameHitCap, player->frameHitCount + need, player->frameHitCount,
			   (int)sizeof( r3RecRecordedHit ) );
}

// Push a draw record for one query and copy its hits into the per-frame store. Ids in hits[] are
// already remapped to the replay world by the dispatcher.
static r3RecDrawQuery* r3RecStashQueryBegin( r3RecPlayer* player, int kind, const r3RecRecordedHit* hits, int hitCount )
{
	r3RecGrowFrameQueries( player );
	r3RecDrawQuery* q = &player->frameQueries[player->frameQueryCount];
	memset( q, 0, sizeof( *q ) );
	q->kind = kind;
	// Pair the query with the key from its preceding QueryTag op, if any, then clear it so the next
	// untagged query reads 0.
	q->key = player->rdr.pendingQueryKey;
	player->rdr.pendingQueryKey = 0;
	q->hitStart = player->frameHitCount;
	q->hitCount = hitCount;
	r3RecGrowFrameHits( player, hitCount );
	for ( int i = 0; i < hitCount; ++i )
	{
		player->frameHits[player->frameHitCount + i] = hits[i];
	}
	player->frameHitCount += hitCount;
	player->frameQueryCount++;
	return q;
}

// Append a created body to the outliner list. Ordinals are creation order and never reused.
static void r3RecTrackBodyCreate( r3RecPlayer* player, r3BodyId id )
{
	r3RecGrow( (void**)&player->bodyIds, &player->bodyIdCap, player->bodyIdCount + 1, player->bodyIdCount,
			   (int)sizeof( r3BodyId ) );
	player->bodyIds[player->bodyIdCount] = id;
	player->bodyIdCount += 1;
}

// Leave a hole so later ordinals do not shift, keeping a stored selection stable.
static void r3RecTrackBodyDestroy( r3RecPlayer* player, r3BodyId id )
{
	for ( int i = 0; i < player->bodyIdCount; ++i )
	{
		if ( R3_ID_EQUALS( player->bodyIds[i], id ) )
		{
			player->bodyIds[i] = r3_nullBodyId;
			return;
		}
	}
}

// Snapshot bodies are restored as a struct image and never hit the CreateBody hook the tracker keys
// on, so the seed world must be walked once to populate the outliner list. Slot order is stable.
static void r3RecSeedBodyIds( r3RecPlayer* player )
{
	r3World* world = r3GetWorldFromId( player->rdr.replayWorldId );
	player->bodyIdCount = 0;
	int count = world->bodies.count;
	for ( int i = 0; i < count; ++i )
	{
		if ( world->bodies.data[i].id != i )
		{
			continue; // free slot
		}
		r3RecTrackBodyCreate( player, r3MakeBodyId( world, i ) );
	}
}

// Seed the outliner list from the current world and save it as the frame-0 restore copy.
static void r3RecSeedFrame0BodyIds( r3RecPlayer* player )
{
	r3RecSeedBodyIds( player );
	if ( player->frame0BodyIds != NULL )
	{
		r3Free( player->frame0BodyIds, (size_t)player->frame0BodyIdCount * sizeof( r3BodyId ) );
		player->frame0BodyIds = NULL;
	}
	player->frame0BodyIdCount = player->bodyIdCount;
	if ( player->bodyIdCount > 0 )
	{
		player->frame0BodyIds = (r3BodyId*)r3Alloc( (size_t)player->bodyIdCount * sizeof( r3BodyId ) );
		memcpy( player->frame0BodyIds, player->bodyIds, (size_t)player->bodyIdCount * sizeof( r3BodyId ) );
	}
}

// Tag key to tag index, so the viewer resolves a query's caller id and label in O(1) instead of a
// linear scan over the tag table.
#define NAME r3RecTagLookup
#define KEY_TY uint64_t
#define VAL_TY uint32_t
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

// Read the optional query-tag table trailing the geometry entries: u32 tagCount then per tag
// { u64 key, u64 id, u16 len, name bytes }. A recording written before the tag table leaves rp at
// dataEnd, so nothing loads. Bounds-checked; tagCount reflects only the tags that fully fit, so a
// truncated tail loads what it can and reports the real count.
static void r3RecLoadTags( r3RecReader* rdr, const uint8_t* rp, const uint8_t* dataEnd )
{
	r3RecReader sub = { 0 };
	sub.data = rp;
	sub.size = (int)( dataEnd - rp );
	sub.ok = true;

	uint32_t count = r3RecR_U32( &sub );
	if ( sub.ok == false || count == 0 )
	{
		return;
	}

	// Each tag is at least 18 bytes (8 key + 8 id + 2 length). Reject a count that cannot fit the
	// remaining bytes so a corrupt table cannot request a wild allocation.
	if ( (size_t)count > (size_t)( sub.size - sub.cursor ) / 18 )
	{
		return;
	}

	r3RecTag* tags = (r3RecTag*)r3Alloc( (size_t)count * sizeof( r3RecTag ) );
	memset( tags, 0, (size_t)count * sizeof( r3RecTag ) );

	r3RecTagLookup* map = (r3RecTagLookup*)r3Alloc( sizeof( r3RecTagLookup ) );
	r3RecTagLookup_init( map );

	uint32_t loaded = 0;
	for ( uint32_t i = 0; i < count; ++i )
	{
		uint64_t key = r3RecR_U64( &sub );
		uint64_t id = r3RecR_U64( &sub );
		uint16_t len = r3RecR_U16( &sub );
		if ( sub.ok == false )
		{
			break;
		}
		if ( len == 0xFFFFu )
		{
			len = 0; // a null name is written as 0xFFFF
		}
		if ( (int64_t)sub.cursor + (int64_t)len > (int64_t)sub.size )
		{
			break;
		}
		int n = len > R3_MAX_QUERY_NAME_LENGTH ? R3_MAX_QUERY_NAME_LENGTH : (int)len;
		tags[loaded].key = key;
		tags[loaded].id = id;
		if ( n > 0 )
		{
			memcpy( tags[loaded].queryName, sub.data + sub.cursor, (size_t)n );
		}
		tags[loaded].queryName[n] = '\0';
		sub.cursor += len;
		r3RecTagLookup_insert( map, key, loaded );
		loaded += 1;
	}

	rdr->tags = tags;
	rdr->tagCount = (int)loaded;
	rdr->tagCapacity = (int)count;
	rdr->tagMap = map;
}

// Free slots loaded by r3RecLoadSlots.
static void r3RecFreeSlots( r3RegistrySlot* slots, int slotCount )
{
	if ( slots == NULL )
	{
		return;
	}
	for ( int i = 0; i < slotCount; ++i )
	{
		r3RegistrySlot* slot = slots + i;
		if ( slot->bytes != NULL )
		{
			r3Free( slot->bytes, (size_t)slot->byteCount );
		}
	}
	r3Free( slots, (size_t)slotCount * sizeof( r3RegistrySlot ) );
}

// Load the trailing registry block and fill rdr->slots/slotCount, then the optional tag table.
// Returns true on success. On failure sets rdr->ok = false and returns false.
static bool r3RecLoadSlots( r3RecReader* rdr, const void* data, int size, uint64_t registryOffset, uint64_t registryByteCount )
{
	if ( registryOffset == 0 || registryByteCount == 0 )
	{
		rdr->slots = NULL;
		rdr->slotCount = 0;
		return true;
	}

	int regStart = (int)registryOffset;
	int regEnd = regStart + (int)registryByteCount;
	if ( regEnd > size )
	{
		printf( "r3ReplayFile: registry block out of bounds\n" );
		return false;
	}
	if ( regStart + 4 > size )
	{
		printf( "r3ReplayFile: registry too small\n" );
		return false;
	}

	const uint8_t* dataEnd = (const uint8_t*)data + regEnd;
	const uint8_t* rp = (const uint8_t*)data + regStart;
	uint32_t count = (uint32_t)rp[0] | ( (uint32_t)rp[1] << 8 ) | ( (uint32_t)rp[2] << 16 ) | ( (uint32_t)rp[3] << 24 );
	rp += 4;

	if ( count == 0 )
	{
		rdr->slots = NULL;
		rdr->slotCount = 0;
		r3RecLoadTags( rdr, rp, dataEnd );
		return true;
	}

	// Each entry is at least 5 bytes (kind + 4-byte length). A count that cannot fit the remaining
	// registry bytes is a corrupt header, so reject it before allocating.
	if ( rp > dataEnd || (size_t)count > (size_t)( dataEnd - rp ) / 5 )
	{
		printf( "r3ReplayFile: registry count out of range\n" );
		return false;
	}

	r3RegistrySlot* slots = (r3RegistrySlot*)r3Alloc( (size_t)count * sizeof( r3RegistrySlot ) );
	memset( slots, 0, (size_t)count * sizeof( r3RegistrySlot ) );

	for ( uint32_t i = 0; i < count; ++i )
	{
		if ( rp + 5 > dataEnd )
		{
			printf( "r3ReplayFile: registry truncated at entry %u\n", i );
			r3RecFreeSlots( slots, (int)count );
			return false;
		}
		uint8_t kind = rp[0];
		uint32_t byteCount = (uint32_t)rp[1] | ( (uint32_t)rp[2] << 8 ) | ( (uint32_t)rp[3] << 16 ) | ( (uint32_t)rp[4] << 24 );
		rp += 5;
		const char* error = NULL;
		if ( byteCount == 0 || byteCount > INT32_MAX )
		{
			error = "has an invalid byte count";
		}
		else if ( (size_t)byteCount > (size_t)( dataEnd - rp ) )
		{
			error = "bytes out of bounds";
		}
		else
		{
			uint8_t* bytes = (uint8_t*)r3Alloc( (size_t)byteCount );
			memcpy( bytes, rp, (size_t)byteCount );
			slots[i].kind = (r3GeometryKind)kind;
			slots[i].byteCount = (int)byteCount;
			slots[i].bytes = bytes;

			// Validate the compound.
			// todo validate other types?
			if ( kind == r3_geometryCompound && r3ValidateCompound( bytes, (int)byteCount ) == NULL )
			{
				error = "is not a valid compound";
			}
		}
		if ( error != NULL )
		{
			printf( "r3ReplayFile: registry entry %u %s\n", i, error );
			r3RecFreeSlots( slots, (int)count );
			return false;
		}
		rp += byteCount;
	}

	rdr->slots = slots;
	rdr->slotCount = (int)count;
	r3RecLoadTags( rdr, rp, dataEnd );
	return true;
}

// Walk the op stream once without dispatching: count Step ops and grab the first step's tuning.
static void r3RecScanFile( r3RecPlayer* player )
{
	const uint8_t* data = player->data;
	int size = player->registryEnd;
	int cursor = player->headerEnd;
	int frameCount = 0;
	bool gotStep = false;

	while ( cursor + 4 <= size )
	{
		uint8_t opcode = data[cursor];
		uint32_t payloadSize =
			(uint32_t)data[cursor + 1] | ( (uint32_t)data[cursor + 2] << 8 ) | ( (uint32_t)data[cursor + 3] << 16 );
		int payloadStart = cursor + 4;
		if ( payloadStart + (int)payloadSize > size )
		{
			break;
		}
		if ( opcode == r3_recOpStep )
		{
			frameCount += 1;
			if ( !gotStep && payloadSize >= 12 )
			{
				uint32_t dtBits = (uint32_t)data[payloadStart + 4] | ( (uint32_t)data[payloadStart + 5] << 8 ) |
								  ( (uint32_t)data[payloadStart + 6] << 16 ) | ( (uint32_t)data[payloadStart + 7] << 24 );
				memcpy( &player->recordedDt, &dtBits, 4 );
				player->recordedSubStepCount =
					(int)( (uint32_t)data[payloadStart + 8] | ( (uint32_t)data[payloadStart + 9] << 8 ) |
						   ( (uint32_t)data[payloadStart + 10] << 16 ) | ( (uint32_t)data[payloadStart + 11] << 24 ) );
				gotStep = true;
			}
		}
		else if ( opcode == 0xF2 && payloadSize >= (uint32_t)sizeof( r3AABB ) ) // RecordingBounds
		{
			// Payload is a single r3AABB (lower xyz, upper xyz as f32), written at stop so the
			// viewer can frame the whole recorded motion without playing to the end.
			memcpy( &player->bounds, data + payloadStart, sizeof( r3AABB ) );
		}
		cursor = payloadStart + (int)payloadSize;
	}
	player->frameCount = frameCount;
}

// Free one keyframe's heap.
static void r3FreeKeyframe( r3RecKeyframe* kf )
{
	if ( kf->image != NULL )
	{
		r3Free( kf->image, (size_t)kf->imageCapacity );
	}
	if ( kf->bodyIds != NULL )
	{
		r3Free( kf->bodyIds, (size_t)kf->bodyIdCount * sizeof( r3BodyId ) );
	}
}

// Pre-populate keyframeRec's registry to mirror rdr.slots so geometry ids stay stable during
// r3SerializeWorld. Each slot becomes one entry with id == slot index, even byte-identical slots that
// a hash collision left undeduplicated in an already-recorded file. r3SerializeWorld then resolves a
// live blob back to a valid slot index via the registry's exact dedup, so capture never grows it.
static void r3RecSeedKeyframeRegistry( r3RecPlayer* player )
{
	r3GeometryRegistry* reg = &player->keyframeRec->registry;
	for ( int i = 0; i < player->rdr.slotCount; ++i )
	{
		r3RegistrySlot* slot = player->rdr.slots + i;
		uint64_t h = r3Hash64NonZero( slot->bytes, slot->byteCount );
		uint32_t id = r3AppendGeometry( reg, slot->kind, h, slot->bytes, slot->byteCount );
		// Seeding in order without dedup keeps id == slot index.
		R3_ASSERT( id == (uint32_t)i );
		(void)id;
	}
}

// Capture a restore-point keyframe for the just-completed frame. rdr.cursor already points to
// the next frame's Step op.
static void r3RecCaptureKeyframe( r3RecPlayer* player )
{
	r3World* world = r3GetWorldFromId( player->rdr.replayWorldId );
	r3RecBuffer buf = { 0 };

	int regCountBefore = player->keyframeRec->registry.entries.count;
	R3_UNUSED( regCountBefore );

	r3SerializeWorld( world, &buf, player->keyframeRec );
	// Registry must not grow: all geometry was pre-seeded and the registry dedups exactly.
	R3_ASSERT( player->keyframeRec->registry.entries.count == regCountBefore );

	size_t bodyBytes = (size_t)player->bodyIdCount * sizeof( r3BodyId );
	size_t newBytes = (size_t)buf.capacity + bodyBytes;
	if ( newBytes > player->keyframeBudget )
	{
		r3RecBufFree( &buf );
		return;
	}

	// Make room under the budget by doubling the spacing and evicting off-grid keyframes.
	while ( newBytes > player->keyframeBudget - player->keyframeBytes )
	{
		if ( player->keyframeInterval == INT_MAX )
		{
			r3RecBufFree( &buf );
			return;
		}
		player->keyframeInterval = player->keyframeInterval > INT_MAX / 2 ? INT_MAX : 2 * player->keyframeInterval;
		int kept = 0;
		size_t keptBytes = 0;
		for ( int i = 0; i < player->keyframeCount; ++i )
		{
			r3RecKeyframe* kf = player->keyframes + i;
			if ( kf->frame % player->keyframeInterval == 0 )
			{
				player->keyframes[kept] = *kf;
				keptBytes += (size_t)kf->imageCapacity + (size_t)kf->bodyIdCount * sizeof( r3BodyId );
				kept += 1;
			}
			else
			{
				r3FreeKeyframe( kf );
			}
		}
		player->keyframeCount = kept;
		player->keyframeBytes = keptBytes;
	}

	// Grow the keyframe ring if needed.
	if ( player->keyframeCount >= player->keyframeCapacity )
	{
		int newCap = player->keyframeCapacity < 8 ? 8 : player->keyframeCapacity * 2;
		player->keyframes = (r3RecKeyframe*)r3GrowAlloc(
			player->keyframes, player->keyframeCapacity * (int)sizeof( r3RecKeyframe ), newCap * (int)sizeof( r3RecKeyframe ) );
		player->keyframeCapacity = newCap;
	}

	r3RecKeyframe* kf = player->keyframes + player->keyframeCount;
	kf->image = buf.data;
	kf->imageSize = buf.size;
	kf->imageCapacity = buf.capacity;
	kf->frame = player->frame;
	kf->cursor = player->rdr.cursor;
	kf->divergeFrame = player->divergeFrame;
	kf->diverged = player->rdr.diverged;
	kf->bodyIdCount = player->bodyIdCount;
	kf->bodyIds = NULL;
	if ( bodyBytes > 0 )
	{
		kf->bodyIds = (r3BodyId*)r3Alloc( bodyBytes );
		memcpy( kf->bodyIds, player->bodyIds, bodyBytes );
	}

	player->keyframeBytes += newBytes;
	player->keyframeCount += 1;
	player->lastKeyframeFrame = player->frame;
}

// Restore the world in-place from a keyframe image.
static bool r3RestoreReplaySnapshot( const uint8_t* image, int size, r3World* world, r3RecReader* reader )
{
	float previousScale = r3SetLengthUnitsOverride( reader->lengthScale );
	bool ok = r3DeserializeIntoShell( image, size, world, reader );
	r3SetLengthUnitsOverride( previousScale );
	return ok;
}

static void r3RecPlayerRestoreKeyframe( r3RecPlayer* player, const r3RecKeyframe* kf )
{
	r3World* world = r3GetWorldFromId( player->rdr.replayWorldId );
	if ( r3RestoreReplaySnapshot( kf->image, kf->imageSize, world, &player->rdr ) == false )
	{
		player->rdr.ok = false;
		return;
	}
	player->rdr.cursor = kf->cursor;
	player->rdr.ok = true;
	player->rdr.diverged = kf->diverged;
	player->frame = kf->frame;
	player->divergeFrame = kf->divergeFrame;
	player->atEnd = false;
	player->atPreStep = false;

	// Restore the outliner list verbatim so ordinals match this frame.
	r3RecGrow( (void**)&player->bodyIds, &player->bodyIdCap, kf->bodyIdCount, 0, (int)sizeof( r3BodyId ) );
	player->bodyIdCount = kf->bodyIdCount;
	if ( kf->bodyIdCount > 0 )
	{
		memcpy( player->bodyIds, kf->bodyIds, (size_t)kf->bodyIdCount * sizeof( r3BodyId ) );
		for ( int i = 0; i < player->bodyIdCount; ++i )
		{
			if ( R3_IS_NON_NULL( player->bodyIds[i] ) )
			{
				player->bodyIds[i].world0 = world->worldId;
			}
		}
	}
}

// Create a replay world carrying the host debug-shape callbacks. Every world the player
// stands up funnels through here so the sample renderer can draw replayed shapes.
static r3WorldId r3RecPlayerCreateWorld( const r3RecPlayer* player )
{
	float previousScale = r3SetLengthUnitsOverride( player->lengthScale );
	r3WorldDef worldDef = r3DefaultWorldDef();
	// Legacy streams start from a classical shell. The seed restores recorded settings.
	worldDef.relativityMode = r3_relativityOff;
	worldDef.relativityFallbackPolicy = r3_relativityFallbackCompatibility;
	worldDef.createDebugShape = player->createDebugShape;
	worldDef.destroyDebugShape = player->destroyDebugShape;
	worldDef.userDebugShapeContext = player->debugShapeContext;
	// Carry the requested worker count so a rebuild on Restart or backward seek keeps the same
	// graph partitioning. Replaying at a different count than recorded is a determinism check.
	worldDef.workerCount = r3MaxInt( 1, player->recordedWorkerCount );
	r3WorldId worldId = r3CreateWorld( &worldDef );
	r3SetLengthUnitsOverride( previousScale );
	if ( R3_IS_NON_NULL( worldId ) )
	{
		r3GetWorldFromId( worldId )->replayLengthScale = player->lengthScale;
	}
	return worldId;
}

static void r3RecPlayerDestroyWorld( const r3RecPlayer* player )
{
	float previousScale = r3SetLengthUnitsOverride( player->lengthScale );
	r3DestroyWorld( player->rdr.replayWorldId );
	r3SetLengthUnitsOverride( previousScale );
}

r3RecPlayer* r3CreatePlayer( const void* data, int size, int workerCount )
{
	if ( data == NULL || size < (int)sizeof( r3RecHeader ) )
	{
		printf( "r3RecPlayer_Create: recording too small\n" );
		return NULL;
	}

	r3RecHeader hdr;
	memcpy( &hdr, data, sizeof( hdr ) );

	if ( hdr.magic != R3_REC_MAGIC )
	{
		printf( "r3RecPlayer_Create: bad magic 0x%08X\n", hdr.magic );
		return NULL;
	}
	// Only the major version is breaking. Minor bumps are additive op-stream changes that keep the
	// header shape, and the dispatcher skips opcodes it doesn't know, so a minor mismatch still loads.
	if ( hdr.versionMajor != R3_REC_VERSION_MAJOR )
	{
		printf( "r3RecPlayer_Create: version mismatch %u.%u vs %u.%u\n", hdr.versionMajor, hdr.versionMinor, R3_REC_VERSION_MAJOR,
				R3_REC_VERSION_MINOR );
		return NULL;
	}
	if ( hdr.pointerWidth != (uint8_t)sizeof( void* ) )
	{
		printf( "r3RecPlayer_Create: pointer width mismatch %u vs %u\n", hdr.pointerWidth, (unsigned)sizeof( void* ) );
		return NULL;
	}
	if ( hdr.bigEndian != 0 )
	{
		printf( "r3RecPlayer_Create: big-endian recording not supported\n" );
		return NULL;
	}

	// Every recording is snapshot-seeded: the seed blob sits between the header and the op stream.
	if ( hdr.snapshotSize == 0 )
	{
		printf( "r3RecPlayer_Create: missing snapshot seed\n" );
		return NULL;
	}

	// snapshotSize and registryOffset are 64-bit and come from the file. Validate in 64-bit so a
	// hostile value can't wrap when narrowed to int, then narrow once the bounds are known good.
	uint64_t headerEnd64 = (uint64_t)sizeof( r3RecHeader ) + hdr.snapshotSize;
	uint64_t registryEnd64 = ( hdr.registryOffset != 0 ) ? hdr.registryOffset : (uint64_t)size;

	if ( headerEnd64 < sizeof( r3RecHeader ) || headerEnd64 > registryEnd64 || registryEnd64 > (uint64_t)size )
	{
		printf( "r3RecPlayer_Create: corrupt offsets\n" );
		return NULL;
	}

	int headerEnd = (int)headerEnd64;
	int registryEnd = (int)registryEnd64;

	// Own a private copy so the caller can free their buffer right away.
	uint8_t* copy = r3Alloc( (size_t)size );
	memcpy( copy, data, (size_t)size );

	r3RecPlayer* player = r3Alloc( sizeof( r3RecPlayer ) );
	memset( player, 0, sizeof( r3RecPlayer ) );

	player->data = copy;
	player->size = size;
	player->headerEnd = headerEnd;
	player->registryEnd = registryEnd;
	player->lengthScale = isfinite( hdr.lengthScale ) && hdr.lengthScale > 0.0f ? hdr.lengthScale : r3GetLengthUnitsPerMeter();
	player->frame = 0;
	player->frameCount = 0;
	player->recordedDt = 0.0f;
	player->recordedSubStepCount = 0;
	player->recordedWorkerCount = workerCount;
	player->atEnd = false;
	player->atPreStep = false;
	player->divergeFrame = -1;
	player->keyframeMinInterval = R3_REC_KEYFRAME_INTERVAL_DEFAULT;
	player->keyframeInterval = R3_REC_KEYFRAME_INTERVAL_DEFAULT;
	player->keyframeBudget = R3_REC_KEYFRAME_BUDGET_DEFAULT;
	player->lastKeyframeFrame = 0;

	// Count frames and read first step's dt so the viewer can show hz up front.
	r3RecScanFile( player );

	// Create the replay world. Debug-shape callbacks are NULL here; the sample wires
	// them right after Create via r3RecPlayer_SetDebugShapeCallbacks, which rebuilds.
	r3WorldId worldId = r3RecPlayerCreateWorld( player );
	if ( R3_IS_NULL( worldId ) )
	{
		r3Free( copy, (size_t)size );
		r3Free( player, sizeof( r3RecPlayer ) );
		return NULL;
	}

	// Initialize the reader.
	player->rdr.data = copy;
	player->rdr.size = size;
	player->rdr.cursor = headerEnd;
	player->rdr.replayWorldId = worldId;
	player->rdr.lengthScale = player->lengthScale;
	player->rdr.ok = true;
	player->rdr.diverged = false;
	player->rdr.legacyQueryTermination = hdr.versionMinor < R3_REC_QUERY_TERMINATION_VERSION;
	player->rdr.owner = player;

	// Load the trailing geometry registry.
	if ( !r3RecLoadSlots( &player->rdr, copy, size, hdr.registryOffset, hdr.registryByteCount ) )
	{
		r3RecPlayerDestroyWorld( player );
		r3Free( copy, (size_t)size );
		r3Free( player, sizeof( r3RecPlayer ) );
		return NULL;
	}

	// Restore the seed snapshot to stand up the replay world. The blob doubles as the frame-0
	// restore image, owned by the copy held above.
	{
		int snapStart = (int)sizeof( r3RecHeader );
		int snapSize = (int)hdr.snapshotSize;
		r3World* replayWorld = r3GetWorldFromId( worldId );
		if ( r3RestoreReplaySnapshot( copy + snapStart, snapSize, replayWorld, &player->rdr ) == false )
		{
			printf( "r3RecPlayer_Create: snapshot deserialization failed\n" );
			r3RecPlayerDestroyWorld( player );
			r3RecFreeSlots( player->rdr.slots, player->rdr.slotCount );
			if ( player->rdr.tags != NULL )
			{
				r3Free( player->rdr.tags, (size_t)player->rdr.tagCapacity * sizeof( r3RecTag ) );
			}
			if ( player->rdr.tagMap != NULL )
			{
				r3RecTagLookup_cleanup( (r3RecTagLookup*)player->rdr.tagMap );
				r3Free( player->rdr.tagMap, sizeof( r3RecTagLookup ) );
			}
			r3Free( copy, (size_t)size );
			r3Free( player, sizeof( r3RecPlayer ) );
			return NULL;
		}
		player->rdr.cursor = headerEnd;
		player->frame0Image = copy + snapStart;
		player->frame0Size = snapSize;
	}

	// Seed the outliner from the restored world (snapshot bodies bypass the create hook) and save
	// the frame-0 restore copy.
	r3RecSeedFrame0BodyIds( player );

	// Build the keyframe recording with a pre-seeded registry that mirrors rdr.slots,
	// so r3SerializeWorld geometry ids stay stable across captures.
	player->keyframeRec = r3CreateRecording( 0 );
	r3RecSeedKeyframeRegistry( player );

	return player;
}

void r3DestroyPlayer( r3RecPlayer* player )
{
	if ( player == NULL )
	{
		return;
	}

	if ( r3World_IsValid( player->rdr.replayWorldId ) )
	{
		r3RecPlayerDestroyWorld( player );
	}

	// Free shape data.
	r3RecFreeSlots( player->rdr.slots, player->rdr.slotCount );

	// Free reader scratch.
	if ( player->rdr.matScratch != NULL )
	{
		r3Free( player->rdr.matScratch, (size_t)player->rdr.matScratchCap * sizeof( r3SurfaceMaterial ) );
	}
	if ( player->rdr.proxyScratch != NULL )
	{
		r3Free( player->rdr.proxyScratch, (size_t)player->rdr.proxyScratchCap * sizeof( r3Vec3 ) );
	}
	if ( player->rdr.hits != NULL )
	{
		r3Free( player->rdr.hits, (size_t)player->rdr.hitCap * sizeof( r3RecRecordedHit ) );
	}
	if ( player->rdr.tags != NULL )
	{
		r3Free( player->rdr.tags, (size_t)player->rdr.tagCapacity * sizeof( r3RecTag ) );
	}
	if ( player->rdr.tagMap != NULL )
	{
		r3RecTagLookup_cleanup( (r3RecTagLookup*)player->rdr.tagMap );
		r3Free( player->rdr.tagMap, sizeof( r3RecTagLookup ) );
	}

	// Free the per-frame query store.
	if ( player->frameQueries != NULL )
	{
		r3Free( player->frameQueries, (size_t)player->frameQueryCap * sizeof( r3RecDrawQuery ) );
	}
	if ( player->frameHits != NULL )
	{
		r3Free( player->frameHits, (size_t)player->frameHitCap * sizeof( r3RecRecordedHit ) );
	}

	// Free keyframe ring.
	for ( int i = 0; i < player->keyframeCount; ++i )
	{
		r3FreeKeyframe( player->keyframes + i );
	}
	if ( player->keyframes != NULL )
	{
		r3Free( player->keyframes, (size_t)player->keyframeCapacity * sizeof( r3RecKeyframe ) );
	}

	// The keyframe recording owns only its buffer and registry; r3DestroyRecording frees both.
	if ( player->keyframeRec != NULL )
	{
		r3DestroyRecording( player->keyframeRec );
	}

	// Free the outliner body lists.
	if ( player->bodyIds != NULL )
	{
		r3Free( player->bodyIds, (size_t)player->bodyIdCap * sizeof( r3BodyId ) );
	}
	if ( player->frame0BodyIds != NULL )
	{
		r3Free( player->frame0BodyIds, (size_t)player->frame0BodyIdCount * sizeof( r3BodyId ) );
	}

	// frame0Image points into the owned data copy, not separately allocated.

	r3Free( player->data, (size_t)player->size );

	r3Free( player, sizeof( r3RecPlayer ) );
}

bool r3RecPlayer_StepFrame( r3RecPlayer* player )
{
	if ( player->atEnd || player->frame >= player->frameCount )
	{
		player->atEnd = true;
		return false;
	}

	// A paused pre-step has already dispatched this frame's input queries.
	if ( !player->atPreStep )
	{
		player->frameQueryCount = 0;
		player->frameHitCount = 0;
	}
	player->atPreStep = false;

	// A frame is its leading inputs (queries and between-step mutators), one Step, and the Step's
	// trailing StateHash. Queries are recorded before the Step they belong to, so they stash here
	// against the world state they were computed for.
	bool stepped = false;
	for ( ;; )
	{
		if ( player->rdr.cursor >= player->registryEnd || !player->rdr.ok )
		{
			player->atEnd = true;
			return stepped;
		}

		// Once stepped, the StateHash is the only record still belonging to this frame. Anything else
		// begins the next frame, so stop and let the next StepFrame consume it. Capture a keyframe at
		// the boundary.
		if ( stepped && player->rdr.data[player->rdr.cursor] != r3_recOpStateHash )
		{
			if ( player->frame > player->lastKeyframeFrame && player->frame % player->keyframeInterval == 0 )
			{
				r3RecCaptureKeyframe( player );
			}
			return true;
		}

		int op = r3RecDispatchOne( &player->rdr );
		if ( op < 0 )
		{
			player->atEnd = true;
			return stepped;
		}
		if ( op == r3_recOpDestroyWorld ) // end of recording
		{
			player->atEnd = true;
			return stepped;
		}
		if ( op == r3_recOpStep )
		{
			player->frame += 1;
			stepped = true;
		}
		else if ( op == r3_recOpStateHash ) // trailing record of the frame just stepped
		{
			// Latch the first frame whose state hash diverged. The hash belongs to the frame Step just
			// advanced, so latch against the current frame, not the next Step which would be one late.
			if ( player->divergeFrame < 0 && player->rdr.diverged )
			{
				player->divergeFrame = player->frame;
			}
		}
	}
}

void r3RecPlayer_SubStepFrame( r3RecPlayer* player )
{
	if ( player->atEnd || player->frame >= player->frameCount )
	{
		player->atEnd = true;
		return;
	}

	// Reset the per-frame query store before this frame's records are dispatched.
	if ( player->atPreStep == false )
	{
		player->frameQueryCount = 0;
		player->frameHitCount = 0;
	}

	// A frame is its leading inputs (queries and between-step mutators), one Step, and the Step's
	// trailing StateHash. Queries are recorded before the Step they belong to, so they stash here
	// against the world state they were computed for.
	bool stepped = false;
	bool haveCreateBodyOp = false;
	for ( ;; )
	{
		if ( player->rdr.cursor >= player->registryEnd || !player->rdr.ok )
		{
			player->atEnd = true;
			player->atPreStep = false;
			return;
		}

		// Once stepped, the StateHash is the only record still belonging to this frame. Anything else
		// begins the next frame, so stop and let the next StepFrame consume it. Capture a keyframe at
		// the boundary.
		uint8_t currentOpCode = player->rdr.data[player->rdr.cursor];
		if ( stepped && currentOpCode != r3_recOpStateHash )
		{
			if ( player->frame > player->lastKeyframeFrame && player->frame % player->keyframeInterval == 0 )
			{
				r3RecCaptureKeyframe( player );
			}
			return;
		}

		if ( player->atPreStep == false && haveCreateBodyOp == true && currentOpCode == r3_recOpStep )
		{
			player->atPreStep = true;
			return;
		}

		int op = r3RecDispatchOne( &player->rdr );
		if ( op < 0 )
		{
			player->atEnd = true;
			player->atPreStep = false;
			return;
		}
		if ( op == r3_recOpDestroyWorld ) // end of recording
		{
			player->atEnd = true;
			player->atPreStep = false;
			return;
		}

		if ( op == r3_recOpCreateBody )
		{
			R3_ASSERT( player->atPreStep == false );
			haveCreateBodyOp = true;
		}

		if ( op == r3_recOpStep )
		{
			player->atPreStep = false;
			player->frame += 1;
			stepped = true;
		}
		else if ( op == r3_recOpStateHash ) // trailing record of the frame just stepped
		{
			// Latch the first frame whose state hash diverged. The hash belongs to the frame Step just
			// advanced, so latch against the current frame, not the next Step which would be one late.
			if ( player->divergeFrame < 0 && player->rdr.diverged )
			{
				player->divergeFrame = player->frame;
			}
		}
	}
}

void r3RecPlayer_Restart( r3RecPlayer* player )
{
	// Restore the frame-0 image in place so the replay world id stays stable across a restart or
	// backward scrub. Stepping resumes at the first Step, which rebuilds the body list deterministically.
	r3World* world = r3GetWorldFromId( player->rdr.replayWorldId );
	if ( r3RestoreReplaySnapshot( player->frame0Image, player->frame0Size, world, &player->rdr ) == false )
	{
		player->rdr.ok = false;
		return;
	}
	player->rdr.cursor = player->headerEnd;
	player->rdr.ok = true;
	player->rdr.diverged = false;
	player->frame = 0;
	player->divergeFrame = -1;
	player->atEnd = false;
	player->atPreStep = false;

	// Frame 0 is the pre-step snapshot with no recorded queries, so clear the per-frame store. This
	// keeps the last stepped frame's queries from lingering on a restart or a backward scrub to 0.
	player->frameQueryCount = 0;
	player->frameHitCount = 0;

	// Roll the outliner body list back to its frame-0 contents.
	r3RecGrow( (void**)&player->bodyIds, &player->bodyIdCap, player->frame0BodyIdCount, 0, (int)sizeof( r3BodyId ) );
	player->bodyIdCount = player->frame0BodyIdCount;
	if ( player->frame0BodyIdCount > 0 )
	{
		memcpy( player->bodyIds, player->frame0BodyIds, (size_t)player->frame0BodyIdCount * sizeof( r3BodyId ) );
	}
}

void r3RecPlayer_SeekFrame( r3RecPlayer* player, int targetFrame )
{
	if ( player == NULL )
	{
		return;
	}

	if ( targetFrame < 0 )
	{
		targetFrame = 0;
	}

	// Find the best keyframe strictly before the target.
	const r3RecKeyframe* best = NULL;
	for ( int i = 0; i < player->keyframeCount; ++i )
	{
		const r3RecKeyframe* kf = player->keyframes + i;
		if ( kf->frame < targetFrame && ( best == NULL || kf->frame > best->frame ) )
		{
			best = kf;
		}
	}

	if ( targetFrame < player->frame || ( targetFrame == player->frame && player->atPreStep ) )
	{
		// Restore the committed state, discarding any input staged after it.
		if ( best != NULL )
		{
			r3RecPlayerRestoreKeyframe( player, best );
		}
		else
		{
			r3RecPlayer_Restart( player );
		}
	}
	else if ( best != NULL && best->frame > player->frame )
	{
		// Forward seek that can skip ahead via a keyframe.
		r3RecPlayerRestoreKeyframe( player, best );
	}

	while ( player->frame < targetFrame && r3RecPlayer_StepFrame( player ) )
	{
	}
}

r3WorldId r3RecPlayer_GetWorldId( const r3RecPlayer* player )
{
	return player != NULL ? player->rdr.replayWorldId : r3_nullWorldId;
}

int r3RecPlayer_GetFrame( const r3RecPlayer* player )
{
	return player != NULL ? player->frame : 0;
}

int r3RecPlayer_GetFrameCount( const r3RecPlayer* player )
{
	return player != NULL ? player->frameCount : 0;
}

bool r3RecPlayer_IsAtEnd( const r3RecPlayer* player )
{
	return player != NULL ? player->atEnd : true;
}

bool r3RecPlayer_IsAtPreStep( const r3RecPlayer* player )
{
	return player != NULL ? player->atPreStep : false;
}

bool r3RecPlayer_HasDiverged( const r3RecPlayer* player )
{
	return player != NULL ? player->rdr.diverged : false;
}

r3RecPlayerInfo r3RecPlayer_GetInfo( const r3RecPlayer* player )
{
	r3RecPlayerInfo info = { 0 };
	if ( player != NULL )
	{
		info.frameCount = player->frameCount;
		info.workerCount = player->recordedWorkerCount;
		info.timeStep = player->recordedDt;
		info.subStepCount = player->recordedSubStepCount;
		info.lengthScale = player->lengthScale;
		info.bounds = player->bounds;
	}
	return info;
}

int r3RecPlayer_GetDivergeFrame( const r3RecPlayer* player )
{
	return player != NULL ? player->divergeFrame : -1;
}

void r3RecPlayer_SetWorkerCount( r3RecPlayer* player, int count )
{
	if ( player == NULL )
	{
		return;
	}

	player->recordedWorkerCount = r3ClampInt( count, 1, R3_MAX_WORKERS );

	// Apply to the live world now so the next steps re-partition without a rebuild. Worker count is
	// host state, not part of a keyframe image, so it survives an in-place restore. A rebuild on
	// Restart or deep backward seek picks the count back up through r3RecPlayerCreateWorld.
	if ( r3World_IsValid( player->rdr.replayWorldId ) )
	{
		r3World_SetWorkerCount( player->rdr.replayWorldId, player->recordedWorkerCount );
	}
}

void r3RecPlayer_SetKeyframePolicy( r3RecPlayer* player, size_t budgetBytes, int minIntervalFrames )
{
	if ( player == NULL )
	{
		return;
	}
	if ( budgetBytes > 0 )
	{
		player->keyframeBudget = budgetBytes;
	}
	if ( minIntervalFrames > 0 )
	{
		player->keyframeMinInterval = minIntervalFrames;
	}

	// Drop the ring so it repopulates under the new policy on the next replay.
	for ( int i = 0; i < player->keyframeCount; ++i )
	{
		r3FreeKeyframe( player->keyframes + i );
	}
	player->keyframeCount = 0;
	player->keyframeBytes = 0;
	player->keyframeInterval = player->keyframeMinInterval;
	player->lastKeyframeFrame = 0;
}

size_t r3RecPlayer_GetKeyframeBudget( const r3RecPlayer* player )
{
	return player != NULL ? player->keyframeBudget : 0;
}

int r3RecPlayer_GetKeyframeMinInterval( const r3RecPlayer* player )
{
	return player != NULL ? player->keyframeMinInterval : 0;
}

int r3RecPlayer_GetKeyframeInterval( const r3RecPlayer* player )
{
	return player != NULL ? player->keyframeInterval : 0;
}

size_t r3RecPlayer_GetKeyframeBytes( const r3RecPlayer* player )
{
	return player != NULL ? player->keyframeBytes : 0;
}

int r3RecPlayer_GetBodyCount( const r3RecPlayer* player )
{
	return player != NULL ? player->bodyIdCount : 0;
}

r3BodyId r3RecPlayer_GetBodyId( const r3RecPlayer* player, int index )
{
	if ( player == NULL || index < 0 || index >= player->bodyIdCount )
	{
		return r3_nullBodyId;
	}
	return player->bodyIds[index];
}

// A selected query draws in one reserved color so it stands out when every query is drawn at once.
static r3HexColor r3RecQuerySelColor( bool selected, r3HexColor base )
{
	return selected ? r3_colorPlum : base;
}

// Highlight each reported overlap shape by its AABB. Skip any destroyed since the query, per the
// r3Shape_GetAABB contract that overlap results may contain stale shapes.
static void r3RecDrawHitBounds( const r3RecPlayer* player, const r3RecDrawQuery* q, r3DebugDraw* draw, r3HexColor color )
{
	if ( draw->DrawBoundsFcn == NULL )
	{
		return;
	}
	for ( int hi = q->hitStart; hi < q->hitStart + q->hitCount; ++hi )
	{
		r3ShapeId id = player->frameHits[hi].id;
		if ( r3Shape_IsValid( id ) == false )
		{
			continue;
		}
		draw->DrawBoundsFcn( r3Shape_GetAABB( id ), color, draw->context );
	}
}

// Draw a recorded shape proxy at basePos. A lone point with no radius draws a fat point, a lone point
// with a radius draws a translucent sphere, and a multi-point cloud draws its points. Capsule and hull
// proxies are rare and fall through to the point cloud for now.
static void r3RecDrawProxy( r3DebugDraw* draw, r3Pos basePos, const r3RecDrawQuery* q, r3HexColor color )
{
	if ( q->proxyCount == 1 )
	{
		r3Pos p = r3OffsetPos( basePos, q->proxyPoints[0] );
		if ( q->proxyRadius > 0.0f )
		{
			if ( draw->DrawSphereFcn )
			{
				draw->DrawSphereFcn( p, q->proxyRadius, color, 0.5f, draw->context );
			}
		}
		else if ( draw->DrawPointFcn )
		{
			draw->DrawPointFcn( p, 10.0f, color, draw->context );
		}
	}
	else if ( q->proxyCount == 2 && q->proxyRadius > 0.0f )
	{
		if ( draw->DrawCapsuleFcn )
		{
			r3Pos p1 = r3OffsetPos( basePos, q->proxyPoints[0] );
			r3Pos p2 = r3OffsetPos( basePos, q->proxyPoints[1] );
			draw->DrawCapsuleFcn( p1, p2, q->proxyRadius, color, 0.5f, draw->context );
		}
	}
	else if ( q->proxyCount >= 2 && draw->DrawPointFcn )
	{
		for ( int i = 0; i < q->proxyCount; ++i )
		{
			draw->DrawPointFcn( r3OffsetPos( basePos, q->proxyPoints[i] ), 6.0f, color, draw->context );
		}
	}
}

void r3RecPlayer_DrawFrameQueries( r3RecPlayer* player, r3DebugDraw* draw, int queryIndex, int selectedIndex )
{
	if ( player == NULL || draw == NULL )
	{
		return;
	}

	// queryIndex < 0 draws every query, otherwise just the one selected in the viewer. The query at
	// selectedIndex draws in one reserved color and is labeled, so it stands out among the rest.
	for ( int qi = 0; qi < player->frameQueryCount; ++qi )
	{
		if ( queryIndex >= 0 && qi != queryIndex )
		{
			continue;
		}

		const r3RecDrawQuery* q = &player->frameQueries[qi];
		bool selected = ( qi == selectedIndex );

		switch ( q->kind )
		{
			case R3_RECQ_CAST_RAY:
			case R3_RECQ_CAST_RAY_CLOSEST:
			{
				r3Pos origin = q->origin;
				r3Pos end = r3OffsetPos( origin, q->translation );
				if ( draw->DrawSegmentFcn )
				{
					draw->DrawSegmentFcn( origin, end, r3RecQuerySelColor( selected, r3_colorYellow ), draw->context );
				}
				for ( int hi = q->hitStart; hi < q->hitStart + q->hitCount; ++hi )
				{
					const r3RecRecordedHit* h = &player->frameHits[hi];
					if ( draw->DrawPointFcn )
					{
						draw->DrawPointFcn( h->point, 4.0f, r3RecQuerySelColor( selected, r3_colorYellow ), draw->context );
					}
					if ( draw->DrawSegmentFcn )
					{
						draw->DrawSegmentFcn( h->point, r3OffsetPos( h->point, r3MulSV( 0.2f, h->normal ) ),
											  r3RecQuerySelColor( selected, r3_colorYellowGreen ), draw->context );
					}
				}
				break;
			}
			case R3_RECQ_CAST_SHAPE:
			{
				// Draw the cast line and the proxy at its start, then each hit point and normal.
				if ( draw->DrawSegmentFcn )
				{
					draw->DrawSegmentFcn( q->origin, r3OffsetPos( q->origin, q->translation ),
										  r3RecQuerySelColor( selected, r3_colorSkyBlue ), draw->context );
				}
				r3RecDrawProxy( draw, q->origin, q, r3RecQuerySelColor( selected, r3_colorLightGreen ) );
				for ( int hi = q->hitStart; hi < q->hitStart + q->hitCount; ++hi )
				{
					const r3RecRecordedHit* h = &player->frameHits[hi];
					if ( draw->DrawPointFcn )
					{
						draw->DrawPointFcn( h->point, 4.0f, r3RecQuerySelColor( selected, r3_colorSkyBlue ), draw->context );
					}
					if ( draw->DrawSegmentFcn )
					{
						draw->DrawSegmentFcn( h->point, r3OffsetPos( h->point, r3MulSV( 0.2f, h->normal ) ),
											  r3RecQuerySelColor( selected, r3_colorLightSkyBlue ), draw->context );
					}
					if ( draw->DrawSphereFcn )
					{
						r3Pos p = r3OffsetPos( q->origin, r3MulSV( h->fraction, q->translation ) );
						r3RecDrawProxy( draw, p, q, r3RecQuerySelColor( selected, r3_colorSkyBlue ) );
					}
				}
				break;
			}
			case R3_RECQ_CAST_MOVER:
			{
				r3Pos c1 = r3OffsetPos( q->origin, q->mover.center1 );
				r3Pos c2 = r3OffsetPos( q->origin, q->mover.center2 );
				r3HexColor c = r3_colorLightSkyBlue;
				if ( draw->DrawCapsuleFcn )
				{
					draw->DrawCapsuleFcn( c1, c2, q->mover.radius, r3RecQuerySelColor( selected, c ), 0.6f, draw->context );

					if ( q->castFraction > 0.01f )
					{
						r3Vec3 d = r3MulSV( q->castFraction, q->translation );
						c1 = r3OffsetPos( c1, d );
						c2 = r3OffsetPos( c2, d );
						draw->DrawCapsuleFcn( c1, c2, q->mover.radius, c, 0.3f, draw->context );
					}
				}
				break;
			}

			case R3_RECQ_COLLIDE_MOVER:
			{
				r3Pos c1 = r3OffsetPos( q->origin, q->mover.center1 );
				r3Pos c2 = r3OffsetPos( q->origin, q->mover.center2 );
				r3HexColor c = r3_colorTan;
				if ( draw->DrawCapsuleFcn )
				{
					draw->DrawCapsuleFcn( c1, c2, q->mover.radius, r3RecQuerySelColor( selected, c ), 0.6f, draw->context );
				}

				for ( int hi = q->hitStart; hi < q->hitStart + q->hitCount; ++hi )
				{
					const r3RecRecordedHit* h = &player->frameHits[hi];
					r3Pos point = r3OffsetPos( q->origin, h->plane.point );
					if ( draw->DrawSegmentFcn )
					{
						draw->DrawSegmentFcn( point, r3OffsetPos( point, r3MulSV( 0.2f, h->plane.plane.normal ) ),
											  r3RecQuerySelColor( selected, r3_colorOrange ), draw->context );
					}
				}
				break;
			}

			case R3_RECQ_OVERLAP_AABB:
			{
				if ( draw->DrawBoundsFcn )
				{
					draw->DrawBoundsFcn( q->aabb, r3RecQuerySelColor( selected, r3_colorLimeGreen ), draw->context );
				}
				r3RecDrawHitBounds( player, q, draw, r3RecQuerySelColor( selected, r3_colorMagenta ) );
				break;
			}
			case R3_RECQ_OVERLAP_SHAPE:
			{
				// The overlap proxy sits at the origin; draw it, then the overlapping shape bounds.
				r3RecDrawProxy( draw, q->origin, q, r3RecQuerySelColor( selected, r3_colorLimeGreen ) );
				r3RecDrawHitBounds( player, q, draw, r3RecQuerySelColor( selected, r3_colorMagenta ) );
				break;
			}
			default:
				break;
		}

		// Label the selected query at its origin so it reads by name among the others. The overlap AABB
		// has no origin, so anchor at the box center. Untagged queries (no key) rely on the color alone.
		if ( selected && q->key != 0 && draw->DrawStringFcn != NULL )
		{
			const char* name = NULL;
			uint64_t id = 0;
			if ( player->rdr.tagMap != NULL )
			{
				r3RecTagLookup_itr it = r3RecTagLookup_get( (r3RecTagLookup*)player->rdr.tagMap, q->key );
				if ( r3RecTagLookup_is_end( it ) == false )
				{
					const r3RecTag* tag = &player->rdr.tags[it.data->val];
					name = tag->queryName;
					id = tag->id;
				}
			}
			char label[64];
			if ( name != NULL && name[0] != '\0' && id != 0 )
			{
				snprintf( label, sizeof( label ), "%.40s (%" PRIu64 ")", name, id );
			}
			else if ( name != NULL && name[0] != '\0' )
			{
				snprintf( label, sizeof( label ), "%.40s", name );
			}
			else
			{
				snprintf( label, sizeof( label ), "#%" PRIu64, id );
			}
			r3Pos labelPos = q->origin;
			if ( q->kind == R3_RECQ_OVERLAP_AABB )
			{
				labelPos = r3ToPos( r3AABB_Center( q->aabb ) );
			}
			else if ( q->kind == R3_RECQ_CAST_MOVER || q->kind == R3_RECQ_COLLIDE_MOVER )
			{
				// Sit the label just past the center2 end cap, which for an upright mover is above it.
				r3Pos c1 = r3OffsetPos( q->origin, q->mover.center1 );
				r3Pos c2 = r3OffsetPos( q->origin, q->mover.center2 );
				r3Vec3 dir = r3Normalize( r3SubPos( c2, c1 ) );
				labelPos = r3OffsetPos( c2, r3MulSV( 1.25f * q->mover.radius, dir ) );
			}
			draw->DrawStringFcn( labelPos, label, r3_colorWhite, draw->context );
		}
	}
}

// The internal r3RecQueryKind values match the public r3RecQueryType, so the kind copies across as a
// plain cast. Pin the first and last kinds to catch enum drift.
_Static_assert( r3_recQueryOverlapAABB == 0 && R3_RECQ_OVERLAP_AABB == 0, "query type enum drift" );
_Static_assert( r3_recQueryCollideMover == 6 && R3_RECQ_COLLIDE_MOVER == 6, "query type enum drift" );

int r3RecPlayer_GetFrameQueryCount( const r3RecPlayer* player )
{
	return player != NULL ? player->frameQueryCount : 0;
}

r3RecQueryInfo r3RecPlayer_GetFrameQuery( const r3RecPlayer* player, int index )
{
	r3RecQueryInfo info = { 0 };
	if ( player == NULL || index < 0 || index >= player->frameQueryCount )
	{
		return info;
	}

	const r3RecDrawQuery* q = &player->frameQueries[index];
	info.type = (r3RecQueryType)q->kind;
	info.filter = q->filter;
	info.aabb = q->aabb;
	info.origin = q->origin;
	info.translation = q->translation;
	info.hitCount = q->hitCount;
	info.key = q->key;
	info.id = 0;
	info.name = NULL;
	if ( q->key != 0 && player->rdr.tagMap != NULL )
	{
		r3RecTagLookup_itr it = r3RecTagLookup_get( (r3RecTagLookup*)player->rdr.tagMap, q->key );
		if ( r3RecTagLookup_is_end( it ) == false )
		{
			const r3RecTag* tag = &player->rdr.tags[it.data->val];
			info.id = tag->id;
			// An id-only tag interns an empty name; report it as none so the viewer shows the id alone.
			info.name = tag->queryName[0] != '\0' ? tag->queryName : NULL;
		}
	}
	return info;
}

r3RecQueryHit r3RecPlayer_GetFrameQueryHit( const r3RecPlayer* player, int queryIndex, int hitIndex )
{
	r3RecQueryHit hit = { 0 };
	if ( player == NULL || queryIndex < 0 || queryIndex >= player->frameQueryCount )
	{
		return hit;
	}

	const r3RecDrawQuery* q = &player->frameQueries[queryIndex];
	if ( hitIndex < 0 || hitIndex >= q->hitCount )
	{
		return hit;
	}

	const r3RecRecordedHit* h = &player->frameHits[q->hitStart + hitIndex];
	hit.shape = h->id;
	hit.point = h->point;
	hit.normal = h->normal;
	hit.fraction = h->fraction;
	return hit;
}

void r3RecPlayer_SetDebugShapeCallbacks( r3RecPlayer* player, r3CreateDebugShapeCallback* createDebugShape,
										 r3DestroyDebugShapeCallback* destroyDebugShape, void* context )
{
	if ( player == NULL )
	{
		return;
	}

	player->createDebugShape = createDebugShape;
	player->destroyDebugShape = destroyDebugShape;
	player->debugShapeContext = context;

	// A world fixes its debug-shape callbacks at creation, so rebuild frame 0 under the new
	// wiring. The old world held no adapter shapes (its callbacks were NULL), so the tear-down
	// is balanced. Geometry slots are byte blobs reused as-is, the same path Restart relies on.
	if ( r3World_IsValid( player->rdr.replayWorldId ) )
	{
		r3RecPlayerDestroyWorld( player );
	}
	player->rdr.replayWorldId = r3RecPlayerCreateWorld( player );
	player->rdr.cursor = player->headerEnd;
	player->rdr.ok = true;
	player->rdr.diverged = false;
	player->frame = 0;
	player->divergeFrame = -1;
	player->atEnd = false;

	// Re-seed the world so its shapes are recreated through the new callbacks.
	player->atPreStep = false;
	player->frameQueryCount = 0;
	player->frameHitCount = 0;
	r3World* world = r3GetWorldFromId( player->rdr.replayWorldId );
	if ( r3RestoreReplaySnapshot( player->frame0Image, player->frame0Size, world, &player->rdr ) == false )
	{
		player->rdr.ok = false;
		return;
	}
	player->rdr.cursor = player->headerEnd;

	// Rebuild the outliner from the frame-0 world that was just stood up under the new callbacks.
	r3RecSeedFrame0BodyIds( player );
}
