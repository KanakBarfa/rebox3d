// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#if defined( _MSC_VER ) && !defined( _CRT_SECURE_NO_WARNINGS )
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "recording.h"

#include "body.h"
#include "compound.h"
#include "physics_world.h"
#include "world_snapshot.h"

#include "rebox3d/rebox3d.h"
#include "rebox3d/constants.h"

#include <limits.h>
#include <stddef.h>

// Buffer helpers

void r3RecBufAppend( r3RecBuffer* buf, const void* data, int size )
{
	if ( size <= 0 )
	{
		return;
	}

	if ( buf->countOnly )
	{
		buf->size += size;
		return;
	}

	if ( buf->size + size > buf->capacity )
	{
		int newCap = buf->capacity * 2;
		if ( newCap < buf->size + size + 64 )
		{
			newCap = buf->size + size + 64;
		}
		if ( buf->data == NULL )
		{
			buf->data = r3Alloc( (size_t)newCap );
		}
		else
		{
			buf->data = r3GrowAlloc( buf->data, buf->capacity, newCap );
		}
		buf->capacity = newCap;
	}

	memcpy( buf->data + buf->size, data, (size_t)size );
	buf->size += size;
}

void r3RecBufFree( r3RecBuffer* buf )
{
	if ( buf->data != NULL )
	{
		r3Free( buf->data, (size_t)buf->capacity );
		buf->data = NULL;
		buf->capacity = 0;
		buf->size = 0;
	}
}

// Write primitives

void r3RecW_U8( r3RecBuffer* buf, uint8_t v )
{
	r3RecBufAppend( buf, &v, 1 );
}

void r3RecW_U16( r3RecBuffer* buf, uint16_t v )
{
	uint8_t b[2] = { (uint8_t)v, (uint8_t)( v >> 8 ) };
	r3RecBufAppend( buf, b, 2 );
}

void r3RecW_U32( r3RecBuffer* buf, uint32_t v )
{
	uint8_t b[4] = { (uint8_t)v, (uint8_t)( v >> 8 ), (uint8_t)( v >> 16 ), (uint8_t)( v >> 24 ) };
	r3RecBufAppend( buf, b, 4 );
}

void r3RecW_U64( r3RecBuffer* buf, uint64_t v )
{
	uint8_t b[8] = { (uint8_t)v,		   (uint8_t)( v >> 8 ),	 (uint8_t)( v >> 16 ), (uint8_t)( v >> 24 ),
					 (uint8_t)( v >> 32 ), (uint8_t)( v >> 40 ), (uint8_t)( v >> 48 ), (uint8_t)( v >> 56 ) };
	r3RecBufAppend( buf, b, 8 );
}

void r3RecW_I32( r3RecBuffer* buf, int32_t v )
{
	r3RecW_U32( buf, (uint32_t)v );
}

void r3RecW_F32( r3RecBuffer* buf, float v )
{
	uint32_t bits;
	memcpy( &bits, &v, 4 );
	r3RecW_U32( buf, bits );
}

void r3RecW_F64( r3RecBuffer* buf, double v )
{
	uint64_t bits;
	memcpy( &bits, &v, 8 );
	r3RecW_U64( buf, bits );
}

void r3RecW_BOOL( r3RecBuffer* buf, bool v )
{
	r3RecW_U8( buf, v ? 1u : 0u );
}

void r3RecW_VEC3( r3RecBuffer* buf, r3Vec3 v )
{
	r3RecW_F32( buf, v.x );
	r3RecW_F32( buf, v.y );
	r3RecW_F32( buf, v.z );
}

void r3RecW_QUAT( r3RecBuffer* buf, r3Quat v )
{
	r3RecW_F32( buf, v.v.x );
	r3RecW_F32( buf, v.v.y );
	r3RecW_F32( buf, v.v.z );
	r3RecW_F32( buf, v.s );
}

void r3RecW_TRANSFORM( r3RecBuffer* buf, r3Transform v )
{
	r3RecW_VEC3( buf, v.p );
	r3RecW_QUAT( buf, v.q );
}

// World position at full precision so recordings reproduce the simulation far from the origin.
// In the float build this is three floats, wire-identical to VEC3.
void r3RecW_POSITION( r3RecBuffer* buf, r3Pos v )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	r3RecW_F64( buf, v.x );
	r3RecW_F64( buf, v.y );
	r3RecW_F64( buf, v.z );
#else
	r3RecW_F32( buf, v.x );
	r3RecW_F32( buf, v.y );
	r3RecW_F32( buf, v.z );
#endif
}

void r3RecW_WORLDXF( r3RecBuffer* buf, r3WorldTransform v )
{
	r3RecW_POSITION( buf, v.p );
	r3RecW_QUAT( buf, v.q );
}

void r3RecW_MATRIX3( r3RecBuffer* buf, r3Matrix3 v )
{
	r3RecW_VEC3( buf, v.cx );
	r3RecW_VEC3( buf, v.cy );
	r3RecW_VEC3( buf, v.cz );
}

void r3RecW_AABB( r3RecBuffer* buf, r3AABB v )
{
	r3RecW_VEC3( buf, v.lowerBound );
	r3RecW_VEC3( buf, v.upperBound );
}

void r3RecW_QUERYFILTER( r3RecBuffer* buf, r3QueryFilter v )
{
	r3RecW_U64( buf, v.categoryBits );
	r3RecW_U64( buf, v.maskBits );
}

// Variable length: count, then count points, then radius. The point cloud lives behind a pointer so
// it cannot ride along as POD.
void r3RecW_SHAPEPROXY( r3RecBuffer* buf, r3ShapeProxy v )
{
	int count = v.count;
	if ( count < 0 )
		count = 0;
	if ( count > R3_MAX_SHAPE_CAST_POINTS )
		count = R3_MAX_SHAPE_CAST_POINTS;
	r3RecW_I32( buf, count );
	for ( int i = 0; i < count; ++i )
	{
		r3RecW_VEC3( buf, v.points[i] );
	}
	r3RecW_F32( buf, v.radius );
}

void r3RecW_TREESTATS( r3RecBuffer* buf, r3TreeStats v )
{
	r3RecW_I32( buf, v.nodeVisits );
	r3RecW_I32( buf, v.leafVisits );
}

void r3RecW_RAYRESULT( r3RecBuffer* buf, r3RayResult v )
{
	r3RecW_SHAPEID( buf, v.shapeId );
	r3RecW_POSITION( buf, v.point );
	r3RecW_VEC3( buf, v.normal );
	r3RecW_U64( buf, v.userMaterialId );
	r3RecW_F32( buf, v.fraction );
	r3RecW_I32( buf, v.triangleIndex );
	r3RecW_I32( buf, v.childIndex );
	r3RecW_BOOL( buf, v.hit );
}

void r3RecW_PLANERESULT( r3RecBuffer* buf, r3PlaneResult v )
{
	r3RecW_VEC3( buf, v.plane.normal );
	r3RecW_F32( buf, v.plane.offset );
	r3RecW_VEC3( buf, v.point );
	r3RecW_I32( buf, v.triangleIndex );
	r3RecW_I32( buf, v.childIndex );
	r3RecW_I32( buf, v.materialIndex );
}

void r3RecW_WORLDID( r3RecBuffer* buf, r3WorldId v )
{
	r3RecW_U32( buf, r3StoreWorldId( v ) );
}

void r3RecW_BODYID( r3RecBuffer* buf, r3BodyId v )
{
	r3RecW_U64( buf, r3StoreBodyId( v ) );
}

void r3RecW_SHAPEID( r3RecBuffer* buf, r3ShapeId v )
{
	r3RecW_U64( buf, r3StoreShapeId( v ) );
}

void r3RecW_JOINTID( r3RecBuffer* buf, r3JointId v )
{
	r3RecW_U64( buf, r3StoreJointId( v ) );
}

// Pointer-free POD; pointerWidth in the header gates the layout on replay
void r3RecW_SPHERE( r3RecBuffer* buf, r3Sphere v )
{
	r3RecBufAppend( buf, &v, (int)sizeof( r3Sphere ) );
}

void r3RecW_CAPSULE( r3RecBuffer* buf, r3Capsule v )
{
	r3RecBufAppend( buf, &v, (int)sizeof( r3Capsule ) );
}

void r3RecW_GEOMID( r3RecBuffer* buf, uint32_t v )
{
	r3RecW_U32( buf, v );
}

void r3RecW_FILTER( r3RecBuffer* buf, r3Filter v )
{
	r3RecW_U64( buf, v.categoryBits );
	r3RecW_U64( buf, v.maskBits );
	r3RecW_I32( buf, v.groupIndex );
}

void r3RecW_MATERIAL( r3RecBuffer* buf, r3SurfaceMaterial v )
{
	r3RecW_F32( buf, v.friction );
	r3RecW_F32( buf, v.restitution );
	r3RecW_F32( buf, v.rollingResistance );
	r3RecW_VEC3( buf, v.tangentVelocity );
	r3RecW_U64( buf, v.userMaterialId );
	r3RecW_U32( buf, v.customColor );
}

void r3RecW_MASSDATA( r3RecBuffer* buf, r3MassData v )
{
	r3RecW_F32( buf, v.mass );
	r3RecW_VEC3( buf, v.center );
	r3RecW_MATRIX3( buf, v.inertia );
}

void r3RecW_LOCKS( r3RecBuffer* buf, r3MotionLocks v )
{
	r3RecW_BOOL( buf, v.linearX );
	r3RecW_BOOL( buf, v.linearY );
	r3RecW_BOOL( buf, v.linearZ );
	r3RecW_BOOL( buf, v.angularX );
	r3RecW_BOOL( buf, v.angularY );
	r3RecW_BOOL( buf, v.angularZ );
}

static void r3RecW_STR( r3RecBuffer* buf, const char* s )
{
	if ( s == NULL )
	{
		r3RecW_U16( buf, 0xFFFFu );
		return;
	}
	int len = 0;
	while ( s[len] != '\0' && len < 65534 )
	{
		len++;
	}
	r3RecW_U16( buf, (uint16_t)len );
	if ( len > 0 )
	{
		r3RecBufAppend( buf, s, len );
	}
}

// Hand-written def helpers. Zero pointer and cookie fields before serializing.
// Readers call r3Default*Def() first to get the cookie, then overwrite fields.

// Tripwire: each def serializer below is paired with a reader in recording_replay.c, and the two must
// stay field-for-field in sync. Add a field to a def and the size changes, firing the matching assert
// so the writer and reader both get updated. Only enforced on the 64-bit target; each def lists the
// single-precision and double-precision sizes (equal for most), so either build configuration passes.
_Static_assert( sizeof( void* ) != 8 || sizeof( r3ExplosionDef ) == 32 || sizeof( r3ExplosionDef ) == 48,
				"r3ExplosionDef changed: update r3RecW_EXPLOSIONDEF and r3RecR_EXPLOSIONDEF together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3BodyDef ) == 112 || sizeof( r3BodyDef ) == 128,
				"r3BodyDef changed: update r3RecW_BODYDEF and r3RecR_BODYDEF together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3ShapeDef ) == 120,
				"r3ShapeDef changed: update r3RecW_SHAPEDEF and r3RecR_SHAPEDEF together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3ParallelJointDef ) == 128,
				"r3ParallelJointDef changed: update r3RecW_PARALLELJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3DistanceJointDef ) == 160,
				"r3DistanceJointDef changed: update r3RecW_DISTANCEJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3FilterJointDef ) == 112,
				"r3FilterJointDef changed: update r3RecW_FILTERJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3MotorJointDef ) == 168,
				"r3MotorJointDef changed: update r3RecW_MOTORJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3PrismaticJointDef ) == 152,
				"r3PrismaticJointDef changed: update r3RecW_PRISMATICJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3RevoluteJointDef ) == 152,
				"r3RevoluteJointDef changed: update r3RecW_REVOLUTEJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3SphericalJointDef ) == 184,
				"r3SphericalJointDef changed: update r3RecW_SPHERICALJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3WeldJointDef ) == 128,
				"r3WeldJointDef changed: update r3RecW_WELDJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3WheelJointDef ) == 184,
				"r3WheelJointDef changed: update r3RecW_WHEELJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3MoverJointDef ) == 128,
				"r3MoverJointDef changed: update r3RecW_MOVERJOINTDEF and its reader together" );
_Static_assert( sizeof( void* ) != 8 || sizeof( r3PogoJointDef ) == 152,
				"r3PogoJointDef changed: update r3RecW_POGOJOINTDEF and its reader together" );

void r3RecW_EXPLOSIONDEF( r3RecBuffer* buf, r3ExplosionDef v )
{
	r3RecW_U64( buf, v.maskBits );
	r3RecW_POSITION( buf, v.position );
	r3RecW_F32( buf, v.radius );
	r3RecW_F32( buf, v.falloff );
	r3RecW_F32( buf, v.impulsePerArea );
}

void r3RecW_BODYDEF( r3RecBuffer* buf, r3BodyDef v )
{
	r3RecW_I32( buf, (int32_t)v.type );
	r3RecW_POSITION( buf, v.position );
	r3RecW_QUAT( buf, v.rotation );
	r3RecW_VEC3( buf, v.linearVelocity );
	r3RecW_VEC3( buf, v.angularVelocity );
	r3RecW_F32( buf, v.linearDamping );
	r3RecW_F32( buf, v.angularDamping );
	r3RecW_F32( buf, v.gravityScale );
	r3RecW_F32( buf, v.sleepThreshold );
	r3RecW_F32( buf, v.safetyFactor );
	r3RecW_STR( buf, v.name );
	// userData: not preserved
	r3RecW_U64( buf, 0u );
	r3RecW_LOCKS( buf, v.motionLocks );
	r3RecW_BOOL( buf, v.enableSleep );
	r3RecW_BOOL( buf, v.isAwake );
	r3RecW_BOOL( buf, v.isBullet );
	r3RecW_BOOL( buf, v.isEnabled );
	r3RecW_BOOL( buf, v.allowFastRotation );
	r3RecW_BOOL( buf, v.enableContactRecycling );
	// internalValue omitted
}

void r3RecW_SHAPEDEF( r3RecBuffer* buf, r3ShapeDef v )
{
	r3RecW_STR( buf, v.name );

	// userData: not preserved
	r3RecW_U64( buf, 0u );
	// Per-triangle materials: length-prefixed so the reader can rebuild the array.
	// Guard NULL so a default def (materialCount=0, materials=NULL) round-trips cleanly.
	int matCount = ( v.materials != NULL ) ? v.materialCount : 0;
	r3RecW_I32( buf, matCount );
	for ( int i = 0; i < matCount; ++i )
	{
		r3RecW_MATERIAL( buf, v.materials[i] );
	}
	r3RecW_MATERIAL( buf, v.baseMaterial );
	r3RecW_F32( buf, v.density );
	r3RecW_F32( buf, v.explosionScale );
	r3RecW_FILTER( buf, v.filter );
	r3RecW_BOOL( buf, v.enableCustomFiltering );
	r3RecW_BOOL( buf, v.isSensor );
	r3RecW_BOOL( buf, v.enableSensorEvents );
	r3RecW_BOOL( buf, v.enableContactEvents );
	r3RecW_BOOL( buf, v.enableHitEvents );
	r3RecW_BOOL( buf, v.enablePreSolveEvents );
	r3RecW_BOOL( buf, v.invokeContactCreation );
	r3RecW_BOOL( buf, v.updateBodyMass );
	r3RecW_BOOL( buf, v.enableSpeculativeContact );
	// internalValue omitted
}

// Joint defs share a base. Body ids are written as packed ids for replay remapping.
static void r3RecW_JointBase( r3RecBuffer* buf, const r3JointDef* base )
{
	// userData: not preserved
	r3RecW_U64( buf, 0u );
	r3RecW_BODYID( buf, base->bodyIdA );
	r3RecW_BODYID( buf, base->bodyIdB );
	r3RecW_TRANSFORM( buf, base->localFrameA );
	r3RecW_TRANSFORM( buf, base->localFrameB );
	r3RecW_F32( buf, base->forceThreshold );
	r3RecW_F32( buf, base->torqueThreshold );
	r3RecW_F32( buf, base->constraintHertz );
	r3RecW_F32( buf, base->constraintDampingRatio );
	r3RecW_F32( buf, base->drawScale );
	r3RecW_BOOL( buf, base->collideConnected );
	// internalValue omitted
}

void r3RecW_PARALLELJOINTDEF( r3RecBuffer* buf, r3ParallelJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_F32( buf, v.maxTorque );
}

void r3RecW_DISTANCEJOINTDEF( r3RecBuffer* buf, r3DistanceJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_F32( buf, v.length );
	r3RecW_BOOL( buf, v.enableSpring );
	r3RecW_F32( buf, v.lowerSpringForce );
	r3RecW_F32( buf, v.upperSpringForce );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_BOOL( buf, v.enableLimit );
	r3RecW_F32( buf, v.minLength );
	r3RecW_F32( buf, v.maxLength );
	r3RecW_BOOL( buf, v.enableMotor );
	r3RecW_F32( buf, v.maxMotorForce );
	r3RecW_F32( buf, v.motorSpeed );
}

void r3RecW_FILTERJOINTDEF( r3RecBuffer* buf, r3FilterJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
}

void r3RecW_MOTORJOINTDEF( r3RecBuffer* buf, r3MotorJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_VEC3( buf, v.linearVelocity );
	r3RecW_F32( buf, v.maxVelocityForce );
	r3RecW_VEC3( buf, v.angularVelocity );
	r3RecW_F32( buf, v.maxVelocityTorque );
	r3RecW_F32( buf, v.linearHertz );
	r3RecW_F32( buf, v.linearDampingRatio );
	r3RecW_F32( buf, v.maxSpringForce );
	r3RecW_F32( buf, v.angularHertz );
	r3RecW_F32( buf, v.angularDampingRatio );
	r3RecW_F32( buf, v.maxSpringTorque );
}

void r3RecW_PRISMATICJOINTDEF( r3RecBuffer* buf, r3PrismaticJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_BOOL( buf, v.enableSpring );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_F32( buf, v.targetTranslation );
	r3RecW_BOOL( buf, v.enableLimit );
	r3RecW_F32( buf, v.lowerTranslation );
	r3RecW_F32( buf, v.upperTranslation );
	r3RecW_BOOL( buf, v.enableMotor );
	r3RecW_F32( buf, v.maxMotorForce );
	r3RecW_F32( buf, v.motorSpeed );
}

void r3RecW_REVOLUTEJOINTDEF( r3RecBuffer* buf, r3RevoluteJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_F32( buf, v.targetAngle );
	r3RecW_BOOL( buf, v.enableSpring );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_BOOL( buf, v.enableLimit );
	r3RecW_F32( buf, v.lowerAngle );
	r3RecW_F32( buf, v.upperAngle );
	r3RecW_BOOL( buf, v.enableMotor );
	r3RecW_F32( buf, v.maxMotorTorque );
	r3RecW_F32( buf, v.motorSpeed );
}

void r3RecW_SPHERICALJOINTDEF( r3RecBuffer* buf, r3SphericalJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_BOOL( buf, v.enableSpring );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_QUAT( buf, v.targetRotation );
	r3RecW_BOOL( buf, v.enableConeLimit );
	r3RecW_F32( buf, v.coneAngle );
	r3RecW_BOOL( buf, v.enableTwistLimit );
	r3RecW_F32( buf, v.lowerTwistAngle );
	r3RecW_F32( buf, v.upperTwistAngle );
	r3RecW_BOOL( buf, v.enableMotor );
	r3RecW_F32( buf, v.maxMotorTorque );
	r3RecW_VEC3( buf, v.motorVelocity );
}

void r3RecW_WELDJOINTDEF( r3RecBuffer* buf, r3WeldJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_F32( buf, v.linearHertz );
	r3RecW_F32( buf, v.angularHertz );
	r3RecW_F32( buf, v.linearDampingRatio );
	r3RecW_F32( buf, v.angularDampingRatio );
}

void r3RecW_WHEELJOINTDEF( r3RecBuffer* buf, r3WheelJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_BOOL( buf, v.enableSuspensionSpring );
	r3RecW_F32( buf, v.suspensionHertz );
	r3RecW_F32( buf, v.suspensionDampingRatio );
	r3RecW_BOOL( buf, v.enableSuspensionLimit );
	r3RecW_F32( buf, v.lowerSuspensionLimit );
	r3RecW_F32( buf, v.upperSuspensionLimit );
	r3RecW_BOOL( buf, v.enableSpinMotor );
	r3RecW_F32( buf, v.maxSpinTorque );
	r3RecW_F32( buf, v.spinSpeed );
	r3RecW_BOOL( buf, v.enableSteering );
	r3RecW_F32( buf, v.steeringHertz );
	r3RecW_F32( buf, v.steeringDampingRatio );
	r3RecW_F32( buf, v.targetSteeringAngle );
	r3RecW_F32( buf, v.maxSteeringTorque );
	r3RecW_BOOL( buf, v.enableSteeringLimit );
	r3RecW_F32( buf, v.lowerSteeringLimit );
	r3RecW_F32( buf, v.upperSteeringLimit );
}

void r3RecW_MOVERJOINTDEF( r3RecBuffer* buf, r3MoverJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_VEC3( buf, v.linearVelocity );
	r3RecW_F32( buf, v.maxForce );
}

void r3RecW_POGOJOINTDEF( r3RecBuffer* buf, r3PogoJointDef v )
{
	r3RecW_JointBase( buf, &v.base );
	r3RecW_VEC3( buf, v.normal );
	r3RecW_F32( buf, v.hertz );
	r3RecW_F32( buf, v.dampingRatio );
	r3RecW_F32( buf, v.restLength );
	r3RecW_F32( buf, v.maxTensionForce );
	r3RecW_F32( buf, v.maxCompressionForce );
	r3RecW_F32( buf, v.impulse );
	r3RecW_F32( buf, v.velocity );
}

// Query recording. A query collects a variable number of hits through a user callback, so the count
// is not known until the callback stops firing. The record is built in a local buffer with a
// reserved hit-count slot, then committed whole under the lock so concurrent query threads never
// interleave records in the shared buffer.

int r3RecReserveU32( r3RecBuffer* buf )
{
	int offset = buf->size;
	uint8_t zero[4] = { 0, 0, 0, 0 };
	r3RecBufAppend( buf, zero, 4 );
	return offset;
}

void r3RecPatchU32( r3RecBuffer* buf, int offset, uint32_t v )
{
	R3_ASSERT( offset >= 0 && offset + 4 <= buf->size );
	uint8_t* p = buf->data + offset;
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)( v >> 8 );
	p[2] = (uint8_t)( v >> 16 );
	p[3] = (uint8_t)( v >> 24 );
}

// Frame and append one record into the buffer. Caller holds rec->lock.
static void r3RecCommitRecordLocked( r3Recording* rec, uint8_t opcode, const uint8_t* payload, int payloadSize )
{
	R3_ASSERT( payloadSize >= 0 && payloadSize < ( 1 << 24 ) );
	r3RecW_U8( &rec->buffer, opcode );
	uint8_t sz[3] = { (uint8_t)payloadSize, (uint8_t)( payloadSize >> 8 ), (uint8_t)( payloadSize >> 16 ) };
	r3RecBufAppend( &rec->buffer, sz, 3 );
	r3RecBufAppend( &rec->buffer, payload, payloadSize );
}

void r3RecCommitRecord( r3Recording* rec, uint8_t opcode, const uint8_t* payload, int payloadSize )
{
	r3LockMutex( rec->lock );
	r3RecCommitRecordLocked( rec, opcode, payload, payloadSize );
	r3UnlockMutex( rec->lock );
}

void r3RecQueryBegin( r3RecQueryWriter* w, void* context, uint64_t tagId, const char* tagName )
{
	w->buf = (r3RecBuffer){ 0 };
	w->userFcn.overlapFcn = NULL;
	w->userContext = context;
	w->hitCount = 0;
	w->countOffset = 0;
	w->tagId = tagId;
	w->tagName = tagName;
}

void r3RecQueryCommit( r3Recording* rec, uint8_t opcode, r3RecQueryWriter* w )
{
	r3LockMutex( rec->lock );
	// A tagged query writes its identity key right before the query record, under one lock so the pair
	// stays adjacent even with concurrent queries. The key is the hash of the caller (id, name), which
	// are interned once into the trailing tag table so the viewer can show them.
	bool tagged = w->tagId != 0 || ( w->tagName != NULL && w->tagName[0] != '\0' );
	if ( tagged )
	{
		uint64_t key = r3HashQueryTag( w->tagId, w->tagName );
		r3RecInternTag( rec, key, w->tagId, w->tagName );
		r3RecBuffer tagBuf = { 0 };
		r3RecW_U64( &tagBuf, key );
		r3RecCommitRecordLocked( rec, r3_recOpQueryTag, tagBuf.data, tagBuf.size );
		r3RecBufFree( &tagBuf );
	}
	r3RecCommitRecordLocked( rec, opcode, w->buf.data, w->buf.size );
	r3UnlockMutex( rec->lock );
	r3RecBufFree( &w->buf );
}

bool r3RecOverlapTrampoline( r3ShapeId id, void* ctx )
{
	r3RecQueryWriter* w = (r3RecQueryWriter*)ctx;
	// The user fcn is NULL for an unfiltered mover cast: accept all, still record the decision so
	// replay reproduces the same per-shape accept stream.
	bool ret = w->userFcn.overlapFcn != NULL ? w->userFcn.overlapFcn( id, w->userContext ) : true;
	r3RecW_SHAPEID( &w->buf, id );
	r3RecW_BOOL( &w->buf, ret );
	w->hitCount++;
	return ret;
}

float r3RecCastTrampoline( r3ShapeId id, r3Pos point, r3Vec3 normal, float fraction, uint64_t userMaterialId, int triangleIndex,
						   int childIndex, void* ctx )
{
	r3RecQueryWriter* w = (r3RecQueryWriter*)ctx;
	float ret = w->userFcn.castFcn( id, point, normal, fraction, userMaterialId, triangleIndex, childIndex, w->userContext );
	r3RecW_SHAPEID( &w->buf, id );
	r3RecW_POSITION( &w->buf, point );
	r3RecW_VEC3( &w->buf, normal );
	r3RecW_F32( &w->buf, fraction );
	r3RecW_U64( &w->buf, userMaterialId );
	r3RecW_I32( &w->buf, triangleIndex );
	r3RecW_I32( &w->buf, childIndex );
	r3RecW_F32( &w->buf, ret );
	w->hitCount++;
	return ret;
}

// 3D delivers every plane for one shape in a single call. Record the shape, its plane count, each
// plane, then the user return so replay reproduces the same per-shape batch. One hit per shape.
bool r3RecPlaneTrampoline( r3ShapeId id, const r3PlaneResult* planes, int planeCount, void* ctx )
{
	r3RecQueryWriter* w = (r3RecQueryWriter*)ctx;
	bool ret = w->userFcn.planeFcn( id, planes, planeCount, w->userContext );
	r3RecW_SHAPEID( &w->buf, id );
	r3RecW_I32( &w->buf, planeCount );
	for ( int i = 0; i < planeCount; ++i )
	{
		r3RecW_PLANERESULT( &w->buf, planes[i] );
	}
	r3RecW_BOOL( &w->buf, ret );
	w->hitCount++;
	return ret;
}

// Record framing

void r3RecBeginRecord( r3Recording* rec, uint8_t opcode )
{
	r3RecW_U8( &rec->buffer, opcode );
	rec->recordStart = rec->buffer.size;
	// Reserve 3 bytes for the u24 payload size, backpatched in r3RecEndRecord.
	uint8_t zero[3] = { 0, 0, 0 };
	r3RecBufAppend( &rec->buffer, zero, 3 );
}

void r3RecEndRecord( r3Recording* rec )
{
	int payloadSize = rec->buffer.size - rec->recordStart - 3;
	R3_ASSERT( payloadSize >= 0 && payloadSize < ( 1 << 24 ) );
	uint8_t* p = rec->buffer.data + rec->recordStart;
	p[0] = (uint8_t)payloadSize;
	p[1] = (uint8_t)( payloadSize >> 8 );
	p[2] = (uint8_t)( payloadSize >> 16 );
}

// Codegen pass 1b: arg writers
#define ARG( TAG, field ) r3RecW_##TAG( &rec->buffer, a->field );
#define R3_REC_OP( op, Name, RET, ... )                                                                                          \
	void r3RecWriteArgs_##Name( r3Recording* rec, const r3RecArgs_##Name* a )                                                    \
	{                                                                                                                            \
		__VA_ARGS__                                                                                                              \
	}
#include "recording_ops.inl"
#undef R3_REC_OP
#undef ARG

// Codegen: full writers. Setters may run on threads that each own a distinct object,
// so hold the lock across the whole record. Without it a concurrent writer splices its bytes between
// our begin and end and the record desyncs replay. Same lock the query commit path takes.
#define R3_REC_OP( op, Name, RET, ... )                                                                                          \
	void r3RecWrite_##Name( r3Recording* rec, const r3RecArgs_##Name* a )                                                        \
	{                                                                                                                            \
		r3LockMutex( rec->lock );                                                                                                \
		r3RecBeginRecord( rec, (uint8_t)( op ) );                                                                                \
		r3RecWriteArgs_##Name( rec, a );                                                                                         \
		r3RecEndRecord( rec );                                                                                                   \
		r3UnlockMutex( rec->lock );                                                                                              \
	}
#include "recording_ops.inl"
#undef R3_REC_OP

// Codegen: create-op writers that append the returned id inside the record
#define R3_REC_RETWRITE( op, Name, idType, idW )                                                                                 \
	void r3RecWriteRet_##Name( r3Recording* rec, const r3RecArgs_##Name* a, idType id )                                          \
	{                                                                                                                            \
		r3LockMutex( rec->lock );                                                                                                \
		r3RecBeginRecord( rec, (uint8_t)( op ) );                                                                                \
		r3RecWriteArgs_##Name( rec, a );                                                                                         \
		idW( &rec->buffer, id );                                                                                                 \
		r3RecEndRecord( rec );                                                                                                   \
		r3UnlockMutex( rec->lock );                                                                                              \
	}
#define R3_REC_RETWRITE_RET_NONE( op, Name )
#define R3_REC_RETWRITE_RET_BODYID( op, Name ) R3_REC_RETWRITE( op, Name, r3BodyId, r3RecW_BODYID )
#define R3_REC_RETWRITE_RET_SHAPEID( op, Name ) R3_REC_RETWRITE( op, Name, r3ShapeId, r3RecW_SHAPEID )
#define R3_REC_RETWRITE_RET_JOINTID( op, Name ) R3_REC_RETWRITE( op, Name, r3JointId, r3RecW_JOINTID )
#define R3_REC_OP( op, Name, RET, ... ) R3_REC_RETWRITE_##RET( op, Name )
#include "recording_ops.inl"
#undef R3_REC_OP
#undef R3_REC_RETWRITE_RET_NONE
#undef R3_REC_RETWRITE_RET_BODYID
#undef R3_REC_RETWRITE_RET_SHAPEID
#undef R3_REC_RETWRITE_RET_JOINTID
#undef R3_REC_RETWRITE

// Geometry registry

// Content hash to chain head, so dedup is near O(1). Colliding hashes share a head and are walked
// through r3GeometryEntry::hashNext, so the byteCount + memcmp check always finds an existing blob.
#define NAME r3GeometryHashMap
#define KEY_TY uint64_t
#define VAL_TY uint32_t
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

// Tag key to tag index, so interning a query tag is O(1) rather than a linear scan over the tag table.
#define NAME r3RecTagMap
#define KEY_TY uint64_t
#define VAL_TY uint32_t
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN r3Alloc
#define FREE_FN r3Free
#include "verstable.h"

// Append a fresh entry and splice it onto the front of its hash chain. The map value is the chain head.
static uint32_t r3RegistryPush( r3GeometryRegistry* reg, r3GeometryHashMap* map, r3GeometryHashMap_itr itr, bool hashPresent,
								r3GeometryKind kind, uint64_t contentHash, const uint8_t* bytes, int byteCount )
{
	R3_ASSERT( byteCount > 0 );
	uint8_t* copy = r3Alloc( (size_t)byteCount );
	memcpy( copy, bytes, (size_t)byteCount );

	uint32_t id = (uint32_t)reg->entries.count;
	r3GeometryEntry* entry = r3Array_Emplace( reg->entries );
	entry->contentHash = contentHash;
	entry->id = id;
	entry->kind = kind;
	entry->byteCount = byteCount;
	entry->bytes = copy;
	entry->hashNext = hashPresent ? (int)itr.data->val : R3_NULL_INDEX;

	if ( hashPresent )
	{
		itr.data->val = id;
	}
	else
	{
		r3GeometryHashMap_insert( map, contentHash, id );
	}
	return id;
}

static r3GeometryHashMap* r3RegistryMap( r3GeometryRegistry* reg )
{
	if ( reg->dedupMap == NULL )
	{
		r3GeometryHashMap* fresh = r3Alloc( sizeof( r3GeometryHashMap ) );
		r3GeometryHashMap_init( fresh );
		reg->dedupMap = fresh;
	}
	return reg->dedupMap;
}

uint32_t r3InternGeometry( r3GeometryRegistry* reg, r3GeometryKind kind, uint64_t contentHash, const uint8_t* bytes, int byteCount )
{
	r3GeometryHashMap* map = r3RegistryMap( reg );

	r3GeometryHashMap_itr itr = r3GeometryHashMap_get( map, contentHash );
	bool hashPresent = r3GeometryHashMap_is_end( itr ) == false;
	if ( hashPresent )
	{
		// Walk every entry sharing this hash so a collision still finds the identical blob.
		for ( int index = (int)itr.data->val; index != R3_NULL_INDEX; index = reg->entries.data[index].hashNext )
		{
			r3GeometryEntry* e = reg->entries.data + index;
			if ( e->byteCount == byteCount && memcmp( e->bytes, bytes, (size_t)byteCount ) == 0 )
			{
				return e->id;
			}
		}
	}

	return r3RegistryPush( reg, map, itr, hashPresent, kind, contentHash, bytes, byteCount );
}

uint32_t r3AppendGeometry( r3GeometryRegistry* reg, r3GeometryKind kind, uint64_t contentHash, const uint8_t* bytes, int byteCount )
{
	r3GeometryHashMap* map = r3RegistryMap( reg );
	r3GeometryHashMap_itr itr = r3GeometryHashMap_get( map, contentHash );
	bool hashPresent = r3GeometryHashMap_is_end( itr ) == false;
	return r3RegistryPush( reg, map, itr, hashPresent, kind, contentHash, bytes, byteCount );
}

void r3FreeRegistry( r3GeometryRegistry* reg )
{
	for ( int i = 0; i < reg->entries.count; ++i )
	{
		r3Free( reg->entries.data[i].bytes, (size_t)reg->entries.data[i].byteCount );
	}

	r3Array_Destroy( reg->entries );

	if ( reg->dedupMap != NULL )
	{
		r3GeometryHashMap_cleanup( (r3GeometryHashMap*)reg->dedupMap );
		r3Free( reg->dedupMap, sizeof( r3GeometryHashMap ) );
	}
	reg->dedupMap = NULL;
}

uint64_t r3HashQueryTag( uint64_t id, const char* name )
{
	uint64_t h = R3_SNAP_FNV_INIT;
	for ( int i = 0; i < 8; ++i )
	{
		h = ( h ^ ( ( id >> ( 8 * i ) ) & 0xFFu ) ) * R3_SNAP_FNV_PRIME;
	}
	if ( name != NULL )
	{
		for ( int i = 0; name[i] != '\0'; ++i )
		{
			h = ( h ^ (uint8_t)name[i] ) * R3_SNAP_FNV_PRIME;
		}
	}
	// Never 0 so the key doubles as the tagged flag.
	return h != 0 ? h : 1;
}

static r3RecTagMap* r3RecTags( r3Recording* rec )
{
	if ( rec->tagMap == NULL )
	{
		r3RecTagMap* fresh = r3Alloc( sizeof( r3RecTagMap ) );
		r3RecTagMap_init( fresh );
		rec->tagMap = fresh;
	}
	return rec->tagMap;
}

void r3RecInternTag( r3Recording* rec, uint64_t key, uint64_t id, const char* name )
{
	r3RecTagMap* map = r3RecTags( rec );
	if ( r3RecTagMap_is_end( r3RecTagMap_get( map, key ) ) == false )
	{
		return; // first id/name for a key wins
	}

	if ( rec->tagCount == rec->tagCapacity )
	{
		int newCap = rec->tagCapacity == 0 ? 8 : 2 * rec->tagCapacity;
		rec->tags = r3GrowAlloc( rec->tags, rec->tagCapacity * (int)sizeof( r3RecTag ), newCap * (int)sizeof( r3RecTag ) );
		rec->tagCapacity = newCap;
	}

	uint32_t index = (uint32_t)rec->tagCount;
	r3RecTag* tag = &rec->tags[rec->tagCount++];
	tag->key = key;
	tag->id = id;
	int n = 0;
	while ( name != NULL && name[n] != '\0' && n < R3_MAX_QUERY_NAME_LENGTH )
	{
		tag->queryName[n] = name[n];
		n++;
	}
	tag->queryName[n] = '\0';
	r3RecTagMap_insert( map, key, index );
}

// Write the trailing registry block: u32 entryCount then per-entry { u8 kind, u32 byteCount, bytes },
// followed by the query-tag table { u32 tagCount, per-tag uu64 id, STR name }. A reader built before
// the tag table stops after the geometry entries and ignores the trailing tag bytes.
void r3RecWriteRegistry( r3Recording* rec )
{
	r3RecW_U32( &rec->buffer, (uint32_t)rec->registry.entries.count );
	for ( int i = 0; i < rec->registry.entries.count; ++i )
	{
		r3GeometryEntry* e = rec->registry.entries.data + i;
		r3RecW_U8( &rec->buffer, (uint8_t)e->kind );
		r3RecW_U32( &rec->buffer, (uint32_t)e->byteCount );
		r3RecBufAppend( &rec->buffer, e->bytes, e->byteCount );
	}

	r3RecW_U32( &rec->buffer, (uint32_t)rec->tagCount );
	for ( int i = 0; i < rec->tagCount; ++i )
	{
		r3RecW_U64( &rec->buffer, rec->tags[i].key );
		r3RecW_U64( &rec->buffer, rec->tags[i].id );
		r3RecW_STR( &rec->buffer, rec->tags[i].queryName );
	}
}

// Lifecycle

r3Recording* r3CreateRecording( int byteCapacity )
{
	r3Recording* rec = r3Alloc( sizeof( r3Recording ) );
	*rec = (r3Recording){ 0 };

	int initCap = byteCapacity > 0 ? byteCapacity : 65536;
	rec->buffer.data = (uint8_t*)r3Alloc( (size_t)initCap );
	rec->buffer.capacity = initCap;
	rec->buffer.size = 0;
	rec->lock = r3CreateMutex();
	return rec;
}

void r3DestroyRecording( r3Recording* recording )
{
	if ( recording == NULL )
	{
		return;
	}

	r3RecBufFree( &recording->buffer );
	r3FreeRegistry( &recording->registry );
	if ( recording->tags != NULL )
	{
		r3Free( recording->tags, (size_t)recording->tagCapacity * sizeof( r3RecTag ) );
	}
	if ( recording->tagMap != NULL )
	{
		r3RecTagMap_cleanup( (r3RecTagMap*)recording->tagMap );
		r3Free( recording->tagMap, sizeof( r3RecTagMap ) );
	}
	r3DestroyMutex( recording->lock );
	r3Free( recording, sizeof( r3Recording ) );
}

const uint8_t* r3Recording_GetData( const r3Recording* recording )
{
	return recording->buffer.data;
}

int r3Recording_GetSize( const r3Recording* recording )
{
	return recording->buffer.size;
}

void r3RecAccumulateBounds( r3Recording* rec, r3AABB bounds )
{
	rec->accumulatedBounds = rec->haveBounds ? r3AABB_Union( rec->accumulatedBounds, bounds ) : bounds;
	rec->haveBounds = true;
}

void r3StartRecordingIntoBuffer( r3World* world, r3Recording* recording )
{
	// Reset so a recording handle can be reused for a fresh session
	recording->buffer.size = 0;
	recording->recordStart = 0;
	recording->haveBounds = false;
	r3FreeRegistry( &recording->registry );
	if ( recording->tags != NULL )
	{
		r3Free( recording->tags, (size_t)recording->tagCapacity * sizeof( r3RecTag ) );
		recording->tags = NULL;
	}
	if ( recording->tagMap != NULL )
	{
		r3RecTagMap_cleanup( (r3RecTagMap*)recording->tagMap );
		r3Free( recording->tagMap, sizeof( r3RecTagMap ) );
		recording->tagMap = NULL;
	}
	recording->tagCount = 0;
	recording->tagCapacity = 0;

	r3RecHeader hdr = { 0 };
	hdr.magic = R3_REC_MAGIC;
	hdr.versionMajor = R3_REC_VERSION_MAJOR;
	hdr.versionMinor = R3_REC_VERSION_MINOR;
	hdr.pointerWidth = (uint8_t)sizeof( void* );
	hdr.bigEndian = 0;
	hdr.validationEnabled = R3_ENABLE_VALIDATION ? 1u : 0u;
	hdr.lengthScale = r3GetLengthUnitsPerMeter();
	hdr.registryOffset = 0; // backpatched in r3StopRecordingInternal
	hdr.registryByteCount = 0;

	world->recording = recording;

	// Every recording is snapshot-seeded. The seed blob follows the header so replay restores in
	// place and the world id stays stable across a restart or backward scrub. An empty world still
	// serializes a valid blob, so there is no from-creation special case.
	r3RecBuffer snapBuf = { 0 };
	r3SerializeWorld( world, &snapBuf, recording );
	hdr.snapshotSize = (uint64_t)snapBuf.size;

	r3RecBufAppend( &recording->buffer, &hdr, (int)sizeof( hdr ) );
	r3RecBufAppend( &recording->buffer, snapBuf.data, snapBuf.size );
	r3RecBufFree( &snapBuf );

	// Anchor the recording with the current world state hash so replay can assert
	// determinism from the very first step.
	r3WorldId worldId = { (uint16_t)( world->worldId + 1 ), world->generation };
	r3RecArgs_StateHash stateHash = { worldId, r3HashWorldState( world ) };
	r3RecWrite_StateHash( recording, &stateHash );
}

void r3StopRecordingInternal( r3World* world )
{
	if ( world->recording == NULL )
	{
		return;
	}

	r3Recording* rec = world->recording;
	world->recording = NULL;

	// Write accumulated bounds so a viewer can frame the whole recorded motion
	r3RecArgs_RecordingBounds rb = { 0 };
	if ( rec->haveBounds )
	{
		rb.bounds = rec->accumulatedBounds;
	}
	r3RecWrite_RecordingBounds( rec, &rb );

	// End-of-stream marker; the buffer is now self-contained
	r3WorldId wid = { (uint16_t)( world->worldId + 1 ), world->generation };
	r3RecArgs_DestroyWorld a = { wid };
	r3RecWrite_DestroyWorld( rec, &a );

	// Write the trailing registry block
	int registryOffset = rec->buffer.size;
	r3RecWriteRegistry( rec );
	int registryByteCount = rec->buffer.size - registryOffset;

	// Backpatch registryOffset and registryByteCount into the header
	uint8_t* hdrBytes = rec->buffer.data;
	uint64_t regOff = (uint64_t)registryOffset;
	uint64_t regSz = (uint64_t)registryByteCount;
	// Little-endian backpatch in place; offsetof keeps this correct if the header layout shifts
	uint8_t* pOff = hdrBytes + offsetof( r3RecHeader, registryOffset );
	uint8_t* pSz = hdrBytes + offsetof( r3RecHeader, registryByteCount );
	for ( int i = 0; i < 8; ++i )
	{
		pOff[i] = (uint8_t)( regOff >> ( 8 * i ) );
		pSz[i] = (uint8_t)( regSz >> ( 8 * i ) );
	}
}

// Convenience file I/O

bool r3SaveRecordingToFile( const r3Recording* recording, const char* path )
{
	if ( recording == NULL || path == NULL )
	{
		return false;
	}

	FILE* f = fopen( path, "wb" );
	if ( f == NULL )
	{
		return false;
	}

	size_t written = fwrite( recording->buffer.data, 1, (size_t)recording->buffer.size, f );
	fclose( f );
	return (int)written == recording->buffer.size;
}

r3Recording* r3LoadRecordingFromFile( const char* path )
{
	if ( path == NULL )
	{
		return NULL;
	}

	FILE* f = fopen( path, "rb" );
	if ( f == NULL )
	{
		return NULL;
	}

	if ( fseek( f, 0, SEEK_END ) != 0 )
	{
		fclose( f );
		return NULL;
	}

	long fileSize = ftell( f );
	// Anything smaller than the fixed header can't be a recording
	if ( fileSize < (long)sizeof( r3RecHeader ) || fileSize > INT_MAX )
	{
		fclose( f );
		return NULL;
	}
	fseek( f, 0, SEEK_SET );

	r3Recording* rec = r3CreateRecording( (int)fileSize );
	size_t readSize = fread( rec->buffer.data, 1, (size_t)fileSize, f );
	fclose( f );

	if ( (long)readSize != fileSize )
	{
		r3DestroyRecording( rec );
		return NULL;
	}

	// Validate magic so a wrong file fails at load rather than deep in the player
	r3RecHeader hdr;
	memcpy( &hdr, rec->buffer.data, sizeof( hdr ) );
	if ( hdr.magic != R3_REC_MAGIC )
	{
		r3DestroyRecording( rec );
		return NULL;
	}

	rec->buffer.size = (int)fileSize;
	return rec;
}

// Geometry interning helpers

static uint32_t r3RecInternBlob( r3Recording* rec, r3GeometryKind kind, const void* blob, int byteCount )
{
	const uint8_t* bytes = (const uint8_t*)blob;
	uint64_t h = r3Hash64NonZero( bytes, byteCount );
	return r3InternGeometry( &rec->registry, kind, h, bytes, byteCount );
}

uint32_t r3RecInternHull( r3Recording* rec, const r3HullData* hull )
{
	return r3RecInternBlob( rec, r3_geometryHull, hull, hull->byteCount );
}

uint32_t r3RecInternMesh( r3Recording* rec, const r3MeshData* mesh )
{
	return r3RecInternBlob( rec, r3_geometryMesh, mesh, mesh->byteCount );
}

uint32_t r3RecInternHeightField( r3Recording* rec, const r3HeightFieldData* hf )
{
	return r3RecInternBlob( rec, r3_geometryHeightField, hf, hf->byteCount );
}

uint32_t r3RecInternCompound( r3Recording* rec, const r3CompoundData* compound )
{
	return r3RecInternBlob( rec, r3_geometryCompound, compound, compound->byteCount );
}

static uint64_t r3HashStateDouble( uint64_t hash, double value )
{
	uint64_t bits;
	memcpy( &bits, &value, sizeof( bits ) );
	return ( hash ^ bits ) * R3_SNAP_FNV_PRIME;
}

uint64_t r3HashWorldState( r3World* world )
{
	uint64_t hash = R3_SNAP_FNV_INIT;
	const uint64_t prime = R3_SNAP_FNV_PRIME;
	bool sr = world->relativityMode == r3_relativitySpecial;

#define R3_HASH_VALUE( value ) hash = ( hash ^ (uint64_t)( value ) ) * prime;
#define R3_HASH_DOUBLE( value ) hash = r3HashStateDouble( hash, value );

	// Keep the historical pose/velocity hash for classical recordings. Tag the SR hash even
	// when the world is empty so a replay in the wrong mode cannot match its seed.
	if ( sr )
	{
		R3_HASH_VALUE( r3_relativitySpecial )
		R3_HASH_VALUE( world->stepIndex )
		R3_HASH_VALUE( world->gravityModel )
		R3_HASH_VALUE( world->relativityFallbackPolicy )
		R3_HASH_VALUE( world->contractShapes )
		R3_HASH_VALUE( world->enableEnergyAccounting )
		R3_HASH_VALUE( world->automaticLinearSpeedLimit )
		R3_HASH_DOUBLE( world->speedOfLight )
		R3_HASH_DOUBLE( world->maxGamma )
		R3_HASH_DOUBLE( world->maxLinearSpeed )
		R3_HASH_DOUBLE( world->gravity.x )
		R3_HASH_DOUBLE( world->gravity.y )
		R3_HASH_DOUBLE( world->gravity.z )
	}

	int bodyCount = world->bodies.count;
	for ( int i = 0; i < bodyCount; ++i )
	{
		r3Body* body = world->bodies.data + i;
		if ( body->id != i )
		{
			// Free or never-used slot
			continue;
		}

		r3BodySim* sim = r3GetBodySim( world, body );

		uint32_t bits;

#define R3_HASH_FLOAT( f )                                                                                                       \
	memcpy( &bits, &( f ), 4 );                                                                                                  \
	hash = ( hash ^ (uint64_t)bits ) * prime;

		hash = r3FnvMixPosition( hash, sim->transform.p );
		R3_HASH_FLOAT( sim->transform.q.v.x )
		R3_HASH_FLOAT( sim->transform.q.v.y )
		R3_HASH_FLOAT( sim->transform.q.v.z )
		R3_HASH_FLOAT( sim->transform.q.s )

		r3BodyState* state = r3GetBodyState( world, body );
		if ( state != NULL )
		{
			R3_HASH_FLOAT( state->linearVelocity.x )
			R3_HASH_FLOAT( state->linearVelocity.y )
			R3_HASH_FLOAT( state->linearVelocity.z )
			R3_HASH_FLOAT( state->angularVelocity.x )
			R3_HASH_FLOAT( state->angularVelocity.y )
			R3_HASH_FLOAT( state->angularVelocity.z )
		}

		if ( sr )
		{
			R3_HASH_VALUE( body->id )
			R3_HASH_VALUE( body->type )
			R3_HASH_VALUE( state != NULL )
			R3_HASH_FLOAT( body->mass )
			R3_HASH_DOUBLE( sim->momentum.x )
			R3_HASH_DOUBLE( sim->momentum.y )
			R3_HASH_DOUBLE( sim->momentum.z )
			R3_HASH_DOUBLE( sim->momentum.w )
			R3_HASH_DOUBLE( sim->properTime )
			R3_HASH_DOUBLE( sim->internalEnergy )
			// Pose, rest-frame angular velocity, symmetric cold inertia, and heat define spin state.
			R3_HASH_FLOAT( sim->inertia.cx.x )
			R3_HASH_FLOAT( sim->inertia.cy.y )
			R3_HASH_FLOAT( sim->inertia.cz.z )
			R3_HASH_FLOAT( sim->inertia.cy.x )
			R3_HASH_FLOAT( sim->inertia.cz.x )
			R3_HASH_FLOAT( sim->inertia.cz.y )
		}

#undef R3_HASH_FLOAT
	}

#undef R3_HASH_DOUBLE
#undef R3_HASH_VALUE
	return hash;
}
