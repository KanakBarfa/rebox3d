// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "bitset.h"
#include "container.h"

typedef struct r3Shape r3Shape;
typedef struct r3World r3World;
typedef struct r3SensorPose r3SensorPose;

// Used to track shapes that hit sensors using time of impact
typedef struct r3SensorHit
{
	int sensorId;
	int visitorId;
} r3SensorHit;

typedef struct r3Visitor
{
	int shapeId;
	uint16_t generation;
} r3Visitor;

r3DeclareArray( r3Visitor );

typedef struct r3Sensor
{
	r3Array( r3Visitor ) hits;
	r3Array( r3Visitor ) overlaps1;
	r3Array( r3Visitor ) overlaps2;
	int shapeId;
} r3Sensor;

typedef struct r3SensorTaskContext
{
	r3BitSet eventBits;
} r3SensorTaskContext;

bool r3SensorPreviouslyOverlapped( const r3Sensor* sensor, r3Visitor visitor );
void r3OverlapSensors( r3World* world );
r3SensorPose* r3CaptureSensorPoses( r3World* world );
void r3SweepMovingSensors( r3World* world, const r3SensorPose* poses );
void r3DestroySensor( r3World* world, r3Shape* sensorShape );
