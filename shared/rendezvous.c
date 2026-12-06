// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "rendezvous.h"

#include "rebox3d/rebox3d.h"

#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct RendezvousVec3d
{
	double x, y, z;
} RendezvousVec3d;

static inline RendezvousVec3d RendezvousSubPos( r3Pos a, r3Pos b )
{
	return (RendezvousVec3d){ (double)a.x - (double)b.x, (double)a.y - (double)b.y,
							  (double)a.z - (double)b.z };
}

static inline r3Pos RendezvousOffsetPos( r3Pos base, RendezvousVec3d delta )
{
#if defined( RBOX3D_DOUBLE_PRECISION )
	return (r3Pos){ base.x + delta.x, base.y + delta.y, base.z + delta.z };
#else
	return (r3Pos){ (float)( (double)base.x + delta.x ), (float)( (double)base.y + delta.y ),
					(float)( (double)base.z + delta.z ) };
#endif
}

static inline r3Pos RendezvousLerpPos( r3Pos a, r3Pos b, double alpha )
{
	RendezvousVec3d d = RendezvousSubPos( b, a );
	return RendezvousOffsetPos( a, (RendezvousVec3d){ alpha * d.x, alpha * d.y, alpha * d.z } );
}

static inline double RendezvousDot3d( RendezvousVec3d a, RendezvousVec3d b )
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline double RendezvousLength3d( RendezvousVec3d a )
{
	return sqrt( RendezvousDot3d( a, a ) );
}

static void RendezvousEvalHyperbolicLeg( double c, double alpha, double w0, double s0, double tau0,
										 double signAccel, double dt, double* outS, double* outV,
										 double* outGamma, double* outTau )
{
	if ( alpha <= 0.0 )
	{
		*outS = s0;
		*outV = 0.0;
		*outGamma = 1.0;
		*outTau = tau0 + dt;
		return;
	}

	double w = w0 + signAccel * ( alpha * dt / c );
	double gamma0 = hypot( 1.0, w0 );
	double gamma = hypot( 1.0, w );
	*outS = s0 + signAccel * ( c * c / alpha ) * ( gamma - gamma0 );
	*outV = c * w / gamma;
	*outGamma = gamma;
	*outTau = tau0 + signAccel * ( c / alpha ) * ( asinh( w ) - asinh( w0 ) );
}

static void RendezvousPushSample( RendezvousSample** items, int* count, int* capacity,
								  RendezvousSample sample )
{
	if ( *count >= *capacity )
	{
		int nextCap = *capacity > 0 ? *capacity * 2 : 256;
		RendezvousSample* next =
			(RendezvousSample*)realloc( *items, (size_t)nextCap * sizeof( RendezvousSample ) );
		assert( next != NULL );
		*items = next;
		*capacity = nextCap;
	}
	( *items )[( *count )++] = sample;
}

static int RendezvousPushPulse( RendezvousData* data, RendezvousPulse pulse )
{
	if ( data->pulseCount >= data->pulseCapacity )
	{
		int nextCap = data->pulseCapacity > 0 ? data->pulseCapacity * 2 : 128;
		RendezvousPulse* next =
			(RendezvousPulse*)realloc( data->pulses, (size_t)nextCap * sizeof( RendezvousPulse ) );
		assert( next != NULL );
		data->pulses = next;
		data->pulseCapacity = nextCap;
	}
	int index = data->pulseCount++;
	data->pulses[index] = pulse;
	return index;
}

RendezvousParams RendezvousDefaultParams( void )
{
	RendezvousParams params = {
		.stationPosition = { 0.0f, 1.5f, 0.0f },
		.travelAxis = { 1.0f, 0.0f, 0.0f },
		.speedOfLight = 20.0,
		.cruiseBeta = 0.8,
		.preLaunchDuration = 1.0,
		.accelDuration = 1.0,
		.cruiseDuration = 4.0,
		.apogeeHoldDuration = 0.5,
		.postReunionDuration = 1.0,
		.pulseProperInterval = 0.2,
		.emitStationPulses = true,
		.emitTravelerPulses = true,
		.useTargetTransform = false,
		.specialRelativity = true,
	};
	return params;
}

RendezvousSchedule RendezvousBuildSchedule( const RendezvousParams* params )
{
	RendezvousSchedule s;
	memset( &s, 0, sizeof( s ) );
	s.params = params != NULL ? *params : RendezvousDefaultParams();

	assert( s.params.speedOfLight > 0.0 );
	assert( s.params.cruiseBeta > 0.0 && s.params.cruiseBeta < 1.0 );
	assert( s.params.preLaunchDuration >= 0.0 );
	assert( s.params.accelDuration >= 0.0 );
	assert( s.params.cruiseDuration >= 0.0 );
	assert( s.params.apogeeHoldDuration >= 0.0 );
	assert( s.params.postReunionDuration >= 0.0 );

	double ax = (double)s.params.travelAxis.x;
	double ay = (double)s.params.travelAxis.y;
	double az = (double)s.params.travelAxis.z;
	double len = sqrt( ax * ax + ay * ay + az * az );
	if ( len > 0.0 )
	{
		s.unitAxis = (r3Vec3){ (float)( ax / len ), (float)( ay / len ), (float)( az / len ) };
	}
	else
	{
		s.unitAxis = (r3Vec3){ 1.0f, 0.0f, 0.0f };
	}

	double c = s.params.speedOfLight;
	double beta = s.params.cruiseBeta;
	s.gammaCruise = 1.0 / sqrt( ( 1.0 - beta ) * ( 1.0 + beta ) );
	s.properSpeedCruise = beta * s.gammaCruise;
	if ( s.params.accelDuration > 0.0 )
	{
		s.properAccel = c * s.properSpeedCruise / s.params.accelDuration;
		s.accelDistance = ( c * c / s.properAccel ) * ( s.gammaCruise - 1.0 );
		s.accelProperDuration = ( c / s.properAccel ) * asinh( s.properSpeedCruise );
	}
	else
	{
		s.properAccel = 0.0;
		s.accelDistance = 0.0;
		s.accelProperDuration = 0.0;
	}

	s.maxDistance = 2.0 * s.accelDistance + c * beta * s.params.cruiseDuration;

	double* t = s.phaseLabTimes;
	t[0] = 0.0;
	t[1] = t[0] + s.params.preLaunchDuration;
	t[2] = t[1] + s.params.accelDuration;
	t[3] = t[2] + s.params.cruiseDuration;
	t[4] = t[3] + s.params.accelDuration;
	t[5] = t[4] + s.params.apogeeHoldDuration;
	t[6] = t[5] + s.params.accelDuration;
	t[7] = t[6] + s.params.cruiseDuration;
	t[8] = t[7] + s.params.accelDuration;
	t[9] = t[8] + s.params.postReunionDuration;

	double* tau = s.phaseProperTimes;
	tau[0] = 0.0;
	tau[1] = tau[0] + s.params.preLaunchDuration;
	tau[2] = tau[1] + s.accelProperDuration;
	tau[3] = tau[2] + s.params.cruiseDuration / s.gammaCruise;
	tau[4] = tau[3] + s.accelProperDuration;
	tau[5] = tau[4] + s.params.apogeeHoldDuration;
	tau[6] = tau[5] + s.accelProperDuration;
	tau[7] = tau[6] + s.params.cruiseDuration / s.gammaCruise;
	tau[8] = tau[7] + s.accelProperDuration;
	tau[9] = tau[8] + s.params.postReunionDuration;

	return s;
}

static RendezvousAnalyticState RendezvousEvalAnalyticInternal( const RendezvousSchedule* schedule,
															   double labTime )
{
	RendezvousAnalyticState state = { 0 };
	const double* t = schedule->phaseLabTimes;
	const double* tau = schedule->phaseProperTimes;
	double c = schedule->params.speedOfLight;
	double beta = schedule->params.cruiseBeta;
	double alpha = schedule->properAccel;
	double wMax = schedule->properSpeedCruise;
	double dAcc = schedule->accelDistance;

	if ( labTime <= t[0] )
	{
		state.gamma = 1.0;
		state.phase = RendezvousPhase_PreLaunch;
		return state;
	}

	if ( labTime <= t[1] )
	{
		state.gamma = 1.0;
		state.properTime = labTime;
		state.phase = RendezvousPhase_PreLaunch;
		return state;
	}

	if ( labTime <= t[2] )
	{
		RendezvousEvalHyperbolicLeg( c, alpha, 0.0, 0.0, tau[1], 1.0, labTime - t[1],
									 &state.distance, &state.velocity, &state.gamma,
									 &state.properTime );
		state.phase = RendezvousPhase_OutboundAccel;
		return state;
	}

	if ( labTime <= t[3] )
	{
		double dt = labTime - t[2];
		state.distance = dAcc + c * beta * dt;
		state.velocity = c * beta;
		state.gamma = schedule->gammaCruise;
		state.properTime = tau[2] + dt / schedule->gammaCruise;
		state.phase = RendezvousPhase_OutboundCruise;
		return state;
	}

	if ( labTime <= t[4] )
	{
		double s3 = dAcc + c * beta * schedule->params.cruiseDuration;
		RendezvousEvalHyperbolicLeg( c, alpha, wMax, s3, tau[3], -1.0, labTime - t[3],
									 &state.distance, &state.velocity, &state.gamma,
									 &state.properTime );
		state.phase = RendezvousPhase_OutboundDecel;
		return state;
	}

	if ( labTime <= t[5] )
	{
		state.distance = schedule->maxDistance;
		state.velocity = 0.0;
		state.gamma = 1.0;
		state.properTime = tau[4] + ( labTime - t[4] );
		state.phase = RendezvousPhase_ApogeeHold;
		return state;
	}

	if ( labTime <= t[6] )
	{
		RendezvousEvalHyperbolicLeg( c, alpha, 0.0, schedule->maxDistance, tau[5], -1.0,
									 labTime - t[5], &state.distance, &state.velocity, &state.gamma,
									 &state.properTime );
		state.phase = RendezvousPhase_InboundAccel;
		return state;
	}

	if ( labTime <= t[7] )
	{
		double dt = labTime - t[6];
		double s6 = schedule->maxDistance - dAcc;
		state.distance = s6 - c * beta * dt;
		state.velocity = -c * beta;
		state.gamma = schedule->gammaCruise;
		state.properTime = tau[6] + dt / schedule->gammaCruise;
		state.phase = RendezvousPhase_InboundCruise;
		return state;
	}

	if ( labTime <= t[8] )
	{
		RendezvousEvalHyperbolicLeg( c, alpha, -wMax, dAcc, tau[7], 1.0, labTime - t[7],
									 &state.distance, &state.velocity, &state.gamma,
									 &state.properTime );
		state.phase = RendezvousPhase_InboundDecel;
		return state;
	}

	state.distance = 0.0;
	state.velocity = 0.0;
	state.gamma = 1.0;
	state.properTime = tau[8] + ( labTime - t[8] );
	state.phase = RendezvousPhase_PostReunion;
	return state;
}

RendezvousAnalyticState RendezvousEvalAnalytic( const RendezvousSchedule* schedule, double labTime )
{
	RendezvousAnalyticState state = RendezvousEvalAnalyticInternal( schedule, labTime );
	if ( schedule->params.specialRelativity == false )
	{
		state.properTime = labTime > 0.0 ? labTime : 0.0;
	}
	return state;
}

r3Pos RendezvousAnalyticPosition( const RendezvousSchedule* schedule, double labTime )
{
	RendezvousAnalyticState state = RendezvousEvalAnalytic( schedule, labTime );
	RendezvousVec3d offset = {
		state.distance * (double)schedule->unitAxis.x,
		state.distance * (double)schedule->unitAxis.y,
		state.distance * (double)schedule->unitAxis.z,
	};
	return RendezvousOffsetPos( schedule->params.stationPosition, offset );
}

static double RendezvousNullResidualAnalytic( const RendezvousSchedule* schedule,
											  RendezvousDirection direction, double emitLabTime,
											  r3Pos emitPosition, double candidateTime )
{
	r3Pos receiverPos = direction == Rendezvous_TravelerToStation
							? schedule->params.stationPosition
							: RendezvousAnalyticPosition( schedule, candidateTime );
	double dist = RendezvousLength3d( RendezvousSubPos( receiverPos, emitPosition ) );
	return dist - schedule->params.speedOfLight * ( candidateTime - emitLabTime );
}

void RendezvousSolveAnalyticReception( const RendezvousSchedule* schedule,
									   RendezvousDirection direction, double emitLabTime,
									   r3Pos emitPosition, double* outReceiveLabTime,
									   double* outReceiveProperTime )
{
	double c = schedule->params.speedOfLight;
	if ( direction == Rendezvous_TravelerToStation )
	{
		double dist = RendezvousLength3d(
			RendezvousSubPos( schedule->params.stationPosition, emitPosition ) );
		double tRecv = emitLabTime + dist / c;
		if ( outReceiveLabTime != NULL )
		{
			*outReceiveLabTime = tRecv;
		}
		if ( outReceiveProperTime != NULL )
		{
			*outReceiveProperTime = tRecv;
		}
		return;
	}

	double lo = emitLabTime;
	double hi = emitLabTime + ( schedule->maxDistance / c ) + 0.1;
	while ( RendezvousNullResidualAnalytic( schedule, direction, emitLabTime, emitPosition, hi ) >
			0.0 )
	{
		hi = emitLabTime + 2.0 * ( hi - emitLabTime );
	}

	for ( int iter = 0; iter < 90; ++iter )
	{
		double mid = 0.5 * ( lo + hi );
		if ( RendezvousNullResidualAnalytic( schedule, direction, emitLabTime, emitPosition, mid ) >
			 0.0 )
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}

	double tRecv = 0.5 * ( lo + hi );
	RendezvousAnalyticState recvState = RendezvousEvalAnalytic( schedule, tRecv );
	if ( outReceiveLabTime != NULL )
	{
		*outReceiveLabTime = tRecv;
	}
	if ( outReceiveProperTime != NULL )
	{
		*outReceiveProperTime = recvState.properTime;
	}
}

static bool RendezvousIntersectNullSegment( const RendezvousSample* a, const RendezvousSample* b,
											double c, double emitLabTime, r3Pos emitPosition,
											RendezvousSample* outHit )
{
	double dtSeg = b->labTime - a->labTime;
	if ( dtSeg <= 0.0 || b->labTime < emitLabTime )
	{
		return false;
	}

	double fEnd = RendezvousLength3d( RendezvousSubPos( b->position, emitPosition ) ) -
				  c * ( b->labTime - emitLabTime );
	if ( fEnd > 0.0 )
	{
		return false;
	}

	double uStart = emitLabTime > a->labTime ? ( emitLabTime - a->labTime ) / dtSeg : 0.0;
	double t0 = a->labTime + uStart * dtSeg;
	r3Pos pos0 = uStart > 0.0 ? RendezvousLerpPos( a->position, b->position, uStart ) : a->position;

	RendezvousVec3d p0 = RendezvousSubPos( pos0, emitPosition );
	double T0 = t0 - emitLabTime;
	double f0 = RendezvousLength3d( p0 ) - c * T0;

	double deltaT = 0.0;
	if ( f0 > 0.0 )
	{
		RendezvousVec3d segDisp = RendezvousSubPos( b->position, a->position );
		RendezvousVec3d vSeg = { segDisp.x / dtSeg, segDisp.y / dtSeg, segDisp.z / dtSeg };
		double A = c * c - RendezvousDot3d( vSeg, vSeg );
		double B = c * c * T0 - RendezvousDot3d( p0, vSeg );
		double C = c * c * T0 * T0 - RendezvousDot3d( p0, p0 );

		if ( A > 0.0 )
		{
			double disc = fmax( 0.0, B * B - A * C );
			double sqrtDisc = sqrt( disc );
			if ( B >= 0.0 )
			{
				double denom = B + sqrtDisc;
				deltaT = denom > 0.0 ? -C / denom : 0.0;
			}
			else
			{
				deltaT = ( -B + sqrtDisc ) / A;
			}
		}

		double maxDt = b->labTime - t0;
		if ( deltaT < 0.0 )
		{
			deltaT = 0.0;
		}
		else if ( deltaT > maxDt )
		{
			deltaT = maxDt;
		}
	}

	double tRecv = t0 + deltaT;
	double frac = ( tRecv - a->labTime ) / dtSeg;
	if ( frac < 0.0 )
	{
		frac = 0.0;
	}
	else if ( frac > 1.0 )
	{
		frac = 1.0;
	}

	outHit->labTime = tRecv;
	outHit->position = RendezvousLerpPos( a->position, b->position, frac );
	outHit->properTime = a->properTime + frac * ( b->properTime - a->properTime );
	return true;
}

static void RendezvousResolvePendingPulses( RendezvousData* data )
{
	double c = data->schedule.params.speedOfLight;
	for ( int i = 0; i < data->pulseCount; ++i )
	{
		RendezvousPulse* pulse = &data->pulses[i];
		if ( pulse->received )
		{
			continue;
		}

		const RendezvousSample* samples = pulse->direction == Rendezvous_StationToTraveler
											  ? data->travelerWorldline
											  : data->stationWorldline;
		int count = pulse->direction == Rendezvous_StationToTraveler ? data->travelerCount
																	 : data->stationCount;
		int segCount = count - 1;
		while ( pulse->nextSearchSegment < segCount )
		{
			int seg = pulse->nextSearchSegment;
			RendezvousSample hit;
			if ( RendezvousIntersectNullSegment( &samples[seg], &samples[seg + 1], c,
												 pulse->emitLabTime, pulse->emitPosition, &hit ) )
			{
				pulse->received = true;
				pulse->receiveLabTime = hit.labTime;
				pulse->receiveProperTime = hit.properTime;
				pulse->receivePosition = hit.position;
				pulse->receivePhase = RendezvousEvalAnalytic( &data->schedule, hit.labTime ).phase;
				pulse->lightTravelTime = hit.labTime - pulse->emitLabTime;
				pulse->lightDistance =
					RendezvousLength3d( RendezvousSubPos( hit.position, pulse->emitPosition ) );
				break;
			}
			pulse->nextSearchSegment = seg + 1;
		}
	}
}

static void RendezvousQueuePulse( RendezvousData* data, RendezvousDirection direction, int sequence,
								  bool isManual, double emitLabTime, double emitProperTime,
								  r3Pos emitPosition )
{
	RendezvousPulse pulse;
	memset( &pulse, 0, sizeof( pulse ) );
	pulse.direction = direction;
	pulse.sequence = sequence;
	pulse.isManual = isManual;
	pulse.emitLabTime = emitLabTime;
	pulse.emitProperTime = emitProperTime;
	pulse.emitPosition = emitPosition;
	pulse.emitPhase = RendezvousEvalAnalytic( &data->schedule, emitLabTime ).phase;

	RendezvousSolveAnalyticReception( &data->schedule, direction, emitLabTime, emitPosition,
									  &pulse.analyticReceiveLabTime,
									  &pulse.analyticReceiveProperTime );
	pulse.analyticLightTravelTime = pulse.analyticReceiveLabTime - emitLabTime;

	int receiverCount =
		direction == Rendezvous_StationToTraveler ? data->travelerCount : data->stationCount;
	pulse.nextSearchSegment = receiverCount >= 2 ? receiverCount - 2 : 0;
	if ( pulse.nextSearchSegment > 0 )
	{
		const RendezvousSample* samples = direction == Rendezvous_StationToTraveler
											  ? data->travelerWorldline
											  : data->stationWorldline;
		while ( pulse.nextSearchSegment > 0 &&
				samples[pulse.nextSearchSegment].labTime > emitLabTime )
		{
			pulse.nextSearchSegment -= 1;
		}
	}

	RendezvousPushPulse( data, pulse );
}

double RendezvousClock( const RendezvousData* data, r3BodyId bodyId )
{
	if ( data->schedule.params.specialRelativity )
	{
		return r3Body_GetProperTime( bodyId );
	}
	return data->labTime;
}

RendezvousData CreateRendezvous( r3WorldId worldId, const RendezvousParams* params )
{
	RendezvousData data;
	memset( &data, 0, sizeof( data ) );
	data.schedule = RendezvousBuildSchedule( params );

	bool specialRelativity = data.schedule.params.specialRelativity;
	r3RelativityMode mode = specialRelativity ? r3_relativitySpecial : r3_relativityOff;
	r3World_SetRelativityMode( worldId, mode );
	r3World_SetSpeedOfLight( worldId, data.schedule.params.speedOfLight );
	r3World_SetGravityModel( worldId, r3_gravityModelOff );
	r3World_SetContractShapes( worldId, specialRelativity );

	r3BodyDef stationDef = r3DefaultBodyDef();
	stationDef.type = r3_staticBody;
	stationDef.position = data.schedule.params.stationPosition;
	stationDef.name = "station";
	data.stationId = r3CreateBody( worldId, &stationDef );

	r3BoxHull stationBox = r3MakeBoxHull( 0.7f, 1.2f, 0.7f );
	r3ShapeDef shapeDef = r3DefaultShapeDef();
	r3CreateHullShape( data.stationId, &shapeDef, &stationBox.base );

	r3BodyDef travelerDef = r3DefaultBodyDef();
	travelerDef.type = r3_kinematicBody;
	travelerDef.enableSleep = false;
	travelerDef.position = data.schedule.params.stationPosition;
	travelerDef.name = "traveler";
	data.travelerId = r3CreateBody( worldId, &travelerDef );

	r3BoxHull travelerBox = r3MakeBoxHull( 0.9f, 0.55f, 0.55f );
	r3CreateHullShape( data.travelerId, &shapeDef, &travelerBox.base );

	RendezvousSample initialStation = {
		.labTime = 0.0,
		.position = r3Body_GetPosition( data.stationId ),
		.properTime = RendezvousClock( &data, data.stationId ),
	};
	RendezvousSample initialTraveler = {
		.labTime = 0.0,
		.position = r3Body_GetPosition( data.travelerId ),
		.properTime = RendezvousClock( &data, data.travelerId ),
	};
	RendezvousPushSample( &data.stationWorldline, &data.stationCount, &data.stationCapacity,
						  initialStation );
	RendezvousPushSample( &data.travelerWorldline, &data.travelerCount, &data.travelerCapacity,
						  initialTraveler );

	data.nextStationPulseIndex = 1;
	data.nextTravelerPulseIndex = 1;
	return data;
}

void DestroyRendezvous( RendezvousData* data )
{
	if ( data == NULL )
	{
		return;
	}
	free( data->stationWorldline );
	free( data->travelerWorldline );
	free( data->pulses );
	memset( data, 0, sizeof( *data ) );
}

void PrepareRendezvousStep( RendezvousData* data, float timeStep )
{
	if ( timeStep <= 0.0f )
	{
		return;
	}

	double dt = (double)timeStep;
	if ( data->schedule.params.useTargetTransform )
	{
		r3Pos targetPos = RendezvousAnalyticPosition( &data->schedule, data->labTime + dt );
		r3WorldTransform target = { targetPos, r3Quat_identity };
		r3Body_SetTargetTransform( data->travelerId, target, timeStep, true );
	}
	else
	{
		RendezvousAnalyticState mid =
			RendezvousEvalAnalytic( &data->schedule, data->labTime + 0.5 * dt );
		r3Vec3 velocity = r3MulSV( (float)mid.velocity, data->schedule.unitAxis );
		r3Body_SetLinearVelocity( data->travelerId, velocity );
	}
}

static void RendezvousEmitScheduledPulses( RendezvousData* data, RendezvousDirection direction,
										   const RendezvousSample* samples, int sampleCount,
										   double cadence, bool enabled, int* nextPulseIndex, int* sequence )
{
	if ( sampleCount < 2 )
	{
		return;
	}

	const RendezvousSample* prev = &samples[sampleCount - 2];
	const RendezvousSample* curr = &samples[sampleCount - 1];
	double dTau = curr->properTime - prev->properTime;
	while ( dTau > 0.0 )
	{
		double targetTau = (double)( *nextPulseIndex ) * cadence;
		if ( targetTau > curr->properTime + 1e-12 )
		{
			break;
		}
		// Consume each scheduled tick even while the transmitter is off.
		*nextPulseIndex += 1;
		if ( !enabled )
		{
			continue;
		}

		double u = ( targetTau - prev->properTime ) / dTau;
		u = u < 0.0 ? 0.0 : ( u > 1.0 ? 1.0 : u );
		double emitT = prev->labTime + u * ( curr->labTime - prev->labTime );
		r3Pos emitP = RendezvousLerpPos( prev->position, curr->position, u );
		RendezvousQueuePulse( data, direction, ( *sequence )++, false, emitT, targetTau, emitP );
	}
}

void RecordRendezvousStep( RendezvousData* data, float timeStep )
{
	if ( timeStep <= 0.0f )
	{
		return;
	}

	data->labTime += (double)timeStep;
	data->stepCount += 1;

	RendezvousSample stationSample = {
		.labTime = data->labTime,
		.position = r3Body_GetPosition( data->stationId ),
		.properTime = RendezvousClock( data, data->stationId ),
	};
	RendezvousSample travelerSample = {
		.labTime = data->labTime,
		.position = r3Body_GetPosition( data->travelerId ),
		.properTime = RendezvousClock( data, data->travelerId ),
	};

	RendezvousPushSample( &data->stationWorldline, &data->stationCount, &data->stationCapacity,
						  stationSample );
	RendezvousPushSample( &data->travelerWorldline, &data->travelerCount, &data->travelerCapacity,
						  travelerSample );

	double cadence = data->schedule.params.pulseProperInterval;
	if ( cadence > 0.0 )
	{
		RendezvousEmitScheduledPulses( data, Rendezvous_StationToTraveler,
									   data->stationWorldline, data->stationCount, cadence,
									   data->schedule.params.emitStationPulses,
									   &data->nextStationPulseIndex, &data->stationPulseSeq );
		RendezvousEmitScheduledPulses( data, Rendezvous_TravelerToStation,
									   data->travelerWorldline, data->travelerCount, cadence,
									   data->schedule.params.emitTravelerPulses,
									   &data->nextTravelerPulseIndex, &data->travelerPulseSeq );
	}

	RendezvousResolvePendingPulses( data );
}

void StepRendezvous( r3WorldId worldId, RendezvousData* data, float timeStep, int subStepCount )
{
	PrepareRendezvousStep( data, timeStep );
	r3World_Step( worldId, timeStep, subStepCount );
	RecordRendezvousStep( data, timeStep );
}

void EmitManualRendezvousPulse( RendezvousData* data, RendezvousDirection direction )
{
	if ( direction == Rendezvous_StationToTraveler )
	{
		r3Pos pos = r3Body_GetPosition( data->stationId );
		double tau = RendezvousClock( data, data->stationId );
		RendezvousQueuePulse( data, direction, data->stationPulseSeq++, true, data->labTime, tau,
							  pos );
	}
	else
	{
		r3Pos pos = r3Body_GetPosition( data->travelerId );
		double tau = RendezvousClock( data, data->travelerId );
		RendezvousQueuePulse( data, direction, data->travelerPulseSeq++, true, data->labTime, tau,
							  pos );
	}
	RendezvousResolvePendingPulses( data );
}

const char* RendezvousPhaseName( RendezvousPhase phase )
{
	switch ( phase )
	{
		case RendezvousPhase_PreLaunch:
			return "Pre-launch hold";
		case RendezvousPhase_OutboundAccel:
			return "Outbound accel";
		case RendezvousPhase_OutboundCruise:
			return "Outbound cruise (receding)";
		case RendezvousPhase_OutboundDecel:
			return "Outbound decel";
		case RendezvousPhase_ApogeeHold:
			return "Apogee hold";
		case RendezvousPhase_InboundAccel:
			return "Inbound accel";
		case RendezvousPhase_InboundCruise:
			return "Inbound cruise (approaching)";
		case RendezvousPhase_InboundDecel:
			return "Inbound decel";
		case RendezvousPhase_PostReunion:
			return "Post-reunion hold";
		default:
			return "Unknown";
	}
}
