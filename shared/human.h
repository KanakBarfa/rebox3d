// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/types.h"

typedef enum BoneId
{
	bone_pelvis,
	bone_spine_01,
	bone_spine_03,
	bone_neck,
	bone_thigh_l,
	bone_calf_l,
	bone_thigh_r,
	bone_calf_r,
	bone_upper_arm_l,
	bone_lower_arm_l,
	bone_upper_arm_r,
	bone_lower_arm_r,
	bone_count,
} BoneId;

typedef struct Bone
{
	r3BodyId bodyId;
	r3JointId jointId;
	r3BodyId anchorId;
	r3JointId anchorJointId;
	r3Transform localFrameA;
	r3Transform localFrameB;
	r3Transform referenceFrame;
	r3JointType jointType;
	float swingLimit;
	r3Vec2 twistLimit;
	float jointFriction;
	int parentIndex;
} Bone;

#define FILTER_JOINT_COUNT 9

// This must be zero initialized
typedef struct Human
{
	Bone bones[bone_count];
	r3JointId filterJoints[FILTER_JOINT_COUNT];
	int filterJointCount;
	float frictionTorque;
	bool isSpawned;
} Human;

#ifdef __cplusplus
extern "C"
{
#endif

void CreateHuman( Human* human, r3WorldId worldId, r3Pos position, float frictionTorque, float hertz, float dampingRatio,
				  int groupIndex, void* userData, bool colorize );

// There are no allocations so this does not need to be called when the world is destroyed.
void DestroyHuman( Human* human );

void Human_SetVelocity( Human* human, r3Vec3 velocity );
void Human_ApplyRandomAngularImpulse( Human* human, float magnitude );
void Human_SetJointFrictionTorque( Human* human, float torque );
void Human_SetJointSpringHertz( Human* human, float hertz );
void Human_SetJointDampingRatio( Human* human, float dampingRatio );

void Human_AlignSpring( Human* human, r3WorldId worldId, r3BodyId groundId, float hertz, float dampingRatio );
void Human_CreateMotorAnchors( Human* human, r3WorldId worldId );
void Human_CreateParallelAnchors( Human* human, r3WorldId worldId );

void Human_SetBullet( Human* human, bool flag );

// void Human_EnablePoseControl( Human* human, float springHertz, bool enablePoseControl );
// void Human_AdjustPoseControl( Human* human, float springHertz );
// void Human_DriveBase( Human* human, r3Transform transform, float timeStep );

#ifdef __cplusplus
}
#endif
