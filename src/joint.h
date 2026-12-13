// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "math_internal.h"
#include "solver.h"

#include "rebox3d/types.h"

typedef struct r3DebugDraw r3DebugDraw;
typedef struct r3StepContext r3StepContext;
typedef struct r3World r3World;

/// A joint edge is used to connect bodies and joints together
/// in a joint graph where each body is a node and each joint
/// is an edge. A joint edge belongs to a doubly linked list
/// maintained in each attached body. Each joint has two joint
/// nodes, one for each attached body.
typedef struct r3JointEdge
{
	int bodyId;
	int prevKey;
	int nextKey;
} r3JointEdge;

// Map from r3JointId to r3Joint in the solver sets
typedef struct r3Joint
{
	void* userData;

	// index of simulation set stored in r3World
	// R3_NULL_INDEX when slot is free
	int setIndex;

	// index into the constraint graph color array, may be R3_NULL_INDEX for sleeping/disabled joints
	// R3_NULL_INDEX when slot is free
	int colorIndex;

	// joint index within set or graph color
	// R3_NULL_INDEX when slot is free
	int localIndex;

	r3JointEdge edges[2];

	int jointId;
	int islandId;

	// Index into the island's joints array for O(1) swap-removal.
	// R3_NULL_INDEX when not in an island.
	int islandIndex;

	float drawScale;

	r3JointType type;

	// This is monotonically advanced when a body is allocated in this slot
	// Used to check for invalid r3JointId
	uint16_t generation;

	bool collideConnected;
} r3Joint;

typedef struct r3DistanceJoint
{
	float length;
	float hertz;
	float dampingRatio;
	float lowerSpringForce;
	float upperSpringForce;
	float minLength;
	float maxLength;

	float maxMotorForce;
	float motorSpeed;

	float impulse;
	float lowerImpulse;
	float upperImpulse;
	float motorImpulse;

	int indexA;
	int indexB;
	r3Vec3 anchorA;
	r3Vec3 anchorB;
	r3Vec3 deltaCenter;
	r3Softness distanceSoftness;
	float axialMass;

	bool enableSpring;
	bool enableLimit;
	bool enableMotor;
} r3DistanceJoint;

typedef struct r3MotorJoint
{
	r3Vec3 linearVelocity;
	r3Vec3 angularVelocity;
	float maxVelocityForce;
	float maxVelocityTorque;
	float linearHertz;
	float linearDampingRatio;
	float maxSpringForce;
	float angularHertz;
	float angularDampingRatio;
	float maxSpringTorque;

	r3Vec3 linearVelocityImpulse;
	r3Vec3 angularVelocityImpulse;
	r3Vec3 linearSpringImpulse;
	r3Vec3 angularSpringImpulse;

	r3Softness linearSpring;
	r3Softness angularSpring;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 deltaCenter;
	r3Matrix3 angularMass;
} r3MotorJoint;

typedef struct r3MoverJoint
{
	r3Vec3 linearVelocity;
	float maxForce;

	r3Vec3 axisX;
	r3Vec3 axisZ;
	r3Vec2 impulse;

	int indexA;
	int indexB;
	float linearMass;
} r3MoverJoint;

typedef struct r3PogoJoint
{
	r3Vec3 normal;
	float restLength;
	float hertz;
	float dampingRatio;
	float maxTensionForce;
	float maxCompressionForce;

	float impulse;
	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 deltaCenter;
	float linearMass;
	float velocity;
} r3PogoJoint;

typedef struct r3ParallelJoint
{
	float hertz;
	float dampingRatio;
	float maxTorque;

	r3Vec2 perpImpulse;
	r3Vec3 perpAxisX;
	r3Vec3 perpAxisY;

	r3Quat quatA;
	r3Quat quatB;
	int indexA;
	int indexB;
	r3Softness softness;
} r3ParallelJoint;

typedef struct r3PrismaticJoint
{
	r3Vec2 perpImpulse;
	r3Vec3 angularImpulse;
	float springImpulse;
	float motorImpulse;
	float lowerImpulse;
	float upperImpulse;
	float hertz;
	float dampingRatio;
	float maxMotorForce;
	float motorSpeed;
	float targetTranslation;
	float lowerTranslation;
	float upperTranslation;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 jointAxis;
	r3Vec3 perpAxisY;
	r3Vec3 perpAxisZ;
	r3Vec3 deltaCenter;
	float deltaAngle;
	r3Matrix3 rotationMass;
	r3Softness springSoftness;

	bool enableSpring;
	bool enableLimit;
	bool enableMotor;
} r3PrismaticJoint;

typedef struct r3RevoluteJoint
{
	r3Vec3 linearImpulse;
	r3Vec2 perpImpulse;
	float springImpulse;
	float motorImpulse;
	float lowerImpulse;
	float upperImpulse;
	float hertz;
	float dampingRatio;
	float maxMotorTorque;
	float motorSpeed;
	float targetAngle;
	float lowerAngle;
	float upperAngle;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 rotationAxisZ;
	r3Vec3 perpAxisX;
	r3Vec3 perpAxisY;
	r3Vec3 deltaCenter;
	float deltaAngle;
	float axialMass;
	r3Softness springSoftness;

	bool enableSpring;
	bool enableMotor;
	bool enableLimit;
} r3RevoluteJoint;

typedef struct r3SphericalJoint
{
	r3Vec3 linearImpulse;
	r3Vec3 springImpulse;
	r3Vec3 motorImpulse;
	float lowerTwistImpulse;
	float upperTwistImpulse;
	float swingImpulse;
	float hertz;
	float dampingRatio;
	float maxMotorTorque;
	r3Vec3 motorVelocity;
	float lowerTwistAngle;
	float upperTwistAngle;
	float coneAngle;
	r3Quat targetRotation;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 deltaCenter;
	r3Vec3 swingAxis;
	r3Vec3 twistJacobian;

	r3Matrix3 rotationMass;
	float swingMass;
	float twistMass;
	r3Softness springSoftness;

	bool enableSpring;
	bool enableMotor;
	bool enableConeLimit;
	bool enableTwistLimit;
} r3SphericalJoint;

typedef struct r3WeldJoint
{
	float linearHertz;
	float linearDampingRatio;
	float angularHertz;
	float angularDampingRatio;

	r3Softness linearSpring;
	r3Softness angularSpring;
	r3Vec3 linearImpulse;
	r3Vec3 angularImpulse;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 deltaCenter;

	r3Matrix3 angularMass;
} r3WeldJoint;

typedef struct r3WheelJoint
{
	r3Vec2 linearImpulse;
	r3Vec2 angularImpulse;
	float spinImpulse;
	float maxSpinTorque;
	float spinSpeed;
	float suspensionSpringImpulse;
	float lowerSuspensionImpulse;
	float upperSuspensionImpulse;
	float lowerSuspensionLimit;
	float upperSuspensionLimit;
	float suspensionHertz;
	float suspensionDampingRatio;
	float steeringSpringImpulse;
	float lowerSteeringImpulse;
	float upperSteeringImpulse;
	float lowerSteeringLimit;
	float upperSteeringLimit;
	float targetSteeringAngle;
	float maxSteeringTorque;
	float steeringHertz;
	float steeringDampingRatio;

	int indexA;
	int indexB;
	r3Transform frameA;
	r3Transform frameB;
	r3Vec3 deltaCenter;
	float spinMass;
	float suspensionMass;
	float steeringMass;
	r3Softness suspensionSoftness;
	r3Softness steeringSoftness;

	bool enableSpinMotor;
	bool enableSuspensionSpring;
	bool enableSuspensionLimit;
	bool enableSteering;
	bool enableSteeringLimit;
	bool enableSteeringMotor;
} r3WheelJoint;

typedef enum r3JointSolverPath
{
	r3_jointSolverUnclassified = 0,
	r3_jointSolverMomentum,
	r3_jointSolverClassical,
	r3_jointSolverSkipped,
} r3JointSolverPath;

/// The base joint class. Joints are used to constraint two bodies together in
/// various fashions. Some joints also feature limits and motors.
typedef struct r3JointSim
{
	int jointId;
	uint8_t solverPath;
	bool resetImpulses;

	int bodyIdA;
	int bodyIdB;

	r3JointType type;

	// Joint frames local to body origin
	r3Transform localFrameA;
	r3Transform localFrameB;

	float invMassA, invMassB;
	r3Matrix3 invIA, invIB;

	float constraintHertz;
	float constraintDampingRatio;

	r3Softness constraintSoftness;

	float forceThreshold;
	float torqueThreshold;

	bool fixedRotation;

	union
	{
		r3DistanceJoint distanceJoint;
		r3MotorJoint motorJoint;
		r3MoverJoint moverJoint;
		r3ParallelJoint parallelJoint;
		r3PogoJoint pogoJoint;
		r3RevoluteJoint revoluteJoint;
		r3SphericalJoint sphericalJoint;
		r3PrismaticJoint prismaticJoint;
		r3WeldJoint weldJoint;
		r3WheelJoint wheelJoint;
	};
} r3JointSim;

void r3DestroyJointInternal( r3World* world, r3Joint* joint, bool wakeBodies );

r3Joint* r3GetJointFullId( r3World* world, r3JointId jointId );
r3JointSim* r3GetJointSim( r3World* world, r3Joint* joint );
r3JointSim* r3GetJointSimCheckType( r3JointId jointId, r3JointType type );

static inline bool r3JointSolverAuthorized( const r3JointSim* joint, r3RelativityMode mode )
{
	return mode == r3_relativityOff || joint->solverPath == r3_jointSolverMomentum ||
		   joint->solverPath == r3_jointSolverClassical;
}

void r3PrepareJoint( r3JointSim* joint, r3StepContext* context );
void r3WarmStartJoint( r3JointSim* joint, r3StepContext* context );
void r3SolveJoint( r3JointSim* joint, r3StepContext* context, bool useBias );
void r3SolveGraphJoint( r3JointSim* joint, r3StepContext* context, bool useBias );

void r3PrepareJoints_Overflow( r3StepContext* context );
void r3WarmStartJoints_Overflow( r3StepContext* context );
void r3SolveJoints_Overflow( r3StepContext* context, bool useBias );

void r3GetJointReaction( r3World* world, r3JointSim* sim, float invTimeStep, float* force, float* torque );

void r3DrawJoint( r3DebugDraw* draw, r3World* world, r3Joint* joint );

r3Vec3 r3GetDistanceJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetMotorJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetMoverJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetPogoJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetPrismaticJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetRevoluteJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetSphericalJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetWeldJointForce( r3World* world, r3JointSim* base );
r3Vec3 r3GetWheelJointForce( r3World* world, r3JointSim* base );

r3Vec3 r3GetMotorJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetParallelJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetPrismaticJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetRevoluteJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetSphericalJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetWeldJointTorque( r3World* world, r3JointSim* base );
r3Vec3 r3GetWheelJointTorque( r3World* world, r3JointSim* base );

void r3PrepareDistanceJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareMotorJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareMoverJoint( r3JointSim* base, r3StepContext* context );
void r3PreparePogoJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareParallelJoint( r3JointSim* base, r3StepContext* context );
void r3PreparePrismaticJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareRevoluteJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareSphericalJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareWeldJoint( r3JointSim* base, r3StepContext* context );
void r3PrepareWheelJoint( r3JointSim* base, r3StepContext* context );

void r3WarmStartDistanceJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartMotorJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartMoverJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartPogoJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartParallelJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartPrismaticJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartRevoluteJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartSphericalJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartWeldJoint( r3JointSim* base, r3StepContext* context );
void r3WarmStartWheelJoint( r3JointSim* base, r3StepContext* context );

void r3SolveDistanceJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveMotorJoint( r3JointSim* base, r3StepContext* context );
void r3SolveMoverJoint( r3JointSim* base, r3StepContext* context );
void r3SolvePogoJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveParallelJoint( r3JointSim* base, r3StepContext* context );
void r3SolvePrismaticJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveRevoluteJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveSphericalJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveWeldJoint( r3JointSim* base, r3StepContext* context, bool useBias );
void r3SolveWheelJoint( r3JointSim* base, r3StepContext* context, bool useBias );

void r3DrawDistanceJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB );
void r3DrawMoverJoint( r3DebugDraw* draw, r3World* world, r3JointSim* base, r3WorldTransform transformA,
					   r3WorldTransform transformB );
void r3DrawPogoJoint( r3DebugDraw* draw, r3World* world, r3JointSim* base, r3WorldTransform transformA,
					  r3WorldTransform transformB, float scale );
void r3DrawParallelJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );
void r3DrawPrismaticJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );
void r3DrawRevoluteJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );
void r3DrawSphericalJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );
void r3DrawWeldJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );
void r3DrawWheelJoint( r3DebugDraw* draw, r3JointSim* base, r3WorldTransform transformA, r3WorldTransform transformB, float scale );

// K = [(1/m1 + 1/m2) * eye(2) - skew(r1) * invI1 * skew(r1) - skew(r2) * invI2 * skew(r2)]
static inline r3Vec3 r3SolvePointConstraint( float mA, float mB, r3Matrix3 iA, r3Matrix3 iB, r3Vec3 rA, r3Vec3 rB, r3Vec3 rhs )
{
	float axy = rA.z * iA.cy.y - rA.y * iA.cz.y;
	float axz = rA.z * iA.cy.z - rA.y * iA.cz.z;
	r3Vec3 ay = r3Sub( r3MulSV( rA.x, iA.cz ), r3MulSV( rA.z, iA.cx ) );
	r3Vec3 az = r3Sub( r3MulSV( rA.y, iA.cx ), r3MulSV( rA.x, iA.cy ) );

	float bxy = rB.z * iB.cy.y - rB.y * iB.cz.y;
	float bxz = rB.z * iB.cy.z - rB.y * iB.cz.z;
	r3Vec3 by = r3Sub( r3MulSV( rB.x, iB.cz ), r3MulSV( rB.z, iB.cx ) );
	r3Vec3 bz = r3Sub( r3MulSV( rB.y, iB.cx ), r3MulSV( rB.x, iB.cy ) );

	float m = mA + mB;
	float kxx = ( axy * rA.z - axz * rA.y ) + ( bxy * rB.z - bxz * rB.y ) + m;
	float kyy = ( ay.z * rA.x - ay.x * rA.z ) + ( by.z * rB.x - by.x * rB.z ) + m;
	float kzz = ( az.x * rA.y - az.y * rA.x ) + ( bz.x * rB.y - bz.y * rB.x ) + m;
	float kxy = ( ay.y * rA.z - ay.z * rA.y ) + ( by.y * rB.z - by.z * rB.y );
	float kxz = ( az.y * rA.z - az.z * rA.y ) + ( bz.y * rB.z - bz.z * rB.y );
	float kyz = ( az.z * rA.x - az.x * rA.z ) + ( bz.z * rB.x - bz.x * rB.z );

	float cxx = kyy * kzz - kyz * kyz;
	float cyy = kxx * kzz - kxz * kxz;
	float czz = kxx * kyy - kxy * kxy;
	float cxy = kxz * kyz - kxy * kzz;
	float cxz = kxy * kyz - kyy * kxz;
	float cyz = kxy * kxz - kxx * kyz;

	float det = kxx * cxx + kxy * cxy + kxz * cxz;
	if ( r3AbsFloat( det ) > 1000.0f * FLT_MIN )
	{
		float invDet = 1.0f / det;
		r3Vec3 b = {
			invDet * ( cxx * rhs.x + cxy * rhs.y + cxz * rhs.z ),
			invDet * ( cxy * rhs.x + cyy * rhs.y + cyz * rhs.z ),
			invDet * ( cxz * rhs.x + cyz * rhs.y + czz * rhs.z ),
		};
		return b;
	}

	return r3Vec3_zero;
}
