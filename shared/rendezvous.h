// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT
#pragma once

#include "rebox3d/id.h"
#include "rebox3d/math_functions.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/// Direction of a radio pulse between station and traveler.
typedef enum RendezvousDirection
{
	Rendezvous_StationToTraveler = 0,
	Rendezvous_TravelerToStation = 1,
} RendezvousDirection;

/// Piecewise phase of the round-trip traveler trajectory.
typedef enum RendezvousPhase
{
	RendezvousPhase_PreLaunch = 0,
	RendezvousPhase_OutboundAccel = 1,
	RendezvousPhase_OutboundCruise = 2,
	RendezvousPhase_OutboundDecel = 3,
	RendezvousPhase_ApogeeHold = 4,
	RendezvousPhase_InboundAccel = 5,
	RendezvousPhase_InboundCruise = 6,
	RendezvousPhase_InboundDecel = 7,
	RendezvousPhase_PostReunion = 8,
} RendezvousPhase;

/// Input parameters defining a clock and radio rendezvous scenario.
typedef struct RendezvousParams
{
	r3Pos stationPosition;
	r3Vec3 travelAxis;
	double speedOfLight;
	double cruiseBeta;
	double preLaunchDuration;
	double accelDuration;
	double cruiseDuration;
	double apogeeHoldDuration;
	double postReunionDuration;
	double pulseProperInterval;
	bool emitStationPulses;
	bool emitTravelerPulses;
	bool useTargetTransform;

	/// Use special relativity for clocks, contraction, and momentum.
	bool specialRelativity;
} RendezvousParams;

/// Precomputed phase boundaries and relativistic constants for the scenario.
typedef struct RendezvousSchedule
{
	RendezvousParams params;
	r3Vec3 unitAxis;
	double gammaCruise;
	double properSpeedCruise;
	double properAccel;
	double accelDistance;
	double accelProperDuration;
	double maxDistance;
	double phaseLabTimes[10];
	double phaseProperTimes[10];
} RendezvousSchedule;

/// Analytic traveler state at a given lab time.
typedef struct RendezvousAnalyticState
{
	double distance;
	double velocity;
	double gamma;
	double properTime;
	RendezvousPhase phase;
} RendezvousAnalyticState;

/// Recorded clock and position sample along a body worldline.
typedef struct RendezvousSample
{
	double labTime;
	r3Pos position;
	double properTime;
} RendezvousSample;

/// Emission and null-ray reception record for a single radio pulse.
typedef struct RendezvousPulse
{
	RendezvousDirection direction;
	int sequence;
	bool isManual;

	double emitLabTime;
	double emitProperTime;
	r3Pos emitPosition;
	RendezvousPhase emitPhase;

	bool received;
	int nextSearchSegment;
	double receiveLabTime;
	double receiveProperTime;
	r3Pos receivePosition;
	RendezvousPhase receivePhase;
	double lightTravelTime;
	double lightDistance;

	double analyticReceiveLabTime;
	double analyticReceiveProperTime;
	double analyticLightTravelTime;
} RendezvousPulse;

/// Runtime state for a simulated clock and radio rendezvous world.
typedef struct RendezvousData
{
	RendezvousSchedule schedule;
	r3BodyId stationId;
	r3BodyId travelerId;
	double labTime;
	int stepCount;

	RendezvousSample* stationWorldline;
	int stationCount;
	int stationCapacity;

	RendezvousSample* travelerWorldline;
	int travelerCount;
	int travelerCapacity;

	RendezvousPulse* pulses;
	int pulseCount;
	int pulseCapacity;

	int nextStationPulseIndex;
	int nextTravelerPulseIndex;
	int stationPulseSeq;
	int travelerPulseSeq;
} RendezvousData;

/// Return default parameters for the Stage 2 rendezvous scenario.
RendezvousParams RendezvousDefaultParams( void );

/// Build derived phase times and constants from scenario parameters.
RendezvousSchedule RendezvousBuildSchedule( const RendezvousParams* params );

/// Evaluate the exact analytic traveler state at a given lab time.
RendezvousAnalyticState RendezvousEvalAnalytic( const RendezvousSchedule* schedule,
												double labTime );

/// Evaluate the exact analytic traveler world position at a given lab time.
r3Pos RendezvousAnalyticPosition( const RendezvousSchedule* schedule, double labTime );

/// Solve the analytic null-ray reception lab time and receiver proper time.
void RendezvousSolveAnalyticReception( const RendezvousSchedule* schedule,
									   RendezvousDirection direction, double emitLabTime,
									   r3Pos emitPosition, double* outReceiveLabTime,
									   double* outReceiveProperTime );

/// Configure the world for special relativity and spawn station and traveler bodies.
RendezvousData CreateRendezvous( r3WorldId worldId, const RendezvousParams* params );

/// Body clock used by the scenario: proper time in SR mode, lab time otherwise.
double RendezvousClock( const RendezvousData* data, r3BodyId bodyId );

/// Free worldline and pulse buffers owned by the rendezvous state.
void DestroyRendezvous( RendezvousData* data );

/// Apply prescribed motion to the traveler for the upcoming step.
void PrepareRendezvousStep( RendezvousData* data, float timeStep );

/// Record worldline samples, emit scheduled pulses, and solve pending radio receptions.
void RecordRendezvousStep( RendezvousData* data, float timeStep );

/// Advance the rendezvous world by one step and update worldlines and radio pulses.
void StepRendezvous( r3WorldId worldId, RendezvousData* data, float timeStep, int subStepCount );

/// Emit a manual radio pulse from the current recorded state of the chosen sender.
void EmitManualRendezvousPulse( RendezvousData* data, RendezvousDirection direction );

/// Return a short display name for a trajectory phase.
const char* RendezvousPhaseName( RendezvousPhase phase );

#ifdef __cplusplus
}
#endif
