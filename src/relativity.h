// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/math_functions.h"

#include <float.h>
#include <math.h>

// Double precision internal helpers for special relativity. Momenta use the convention
// (p.x, p.y, p.z, E/c) so all four components share units of momentum.
typedef struct r3Vec3d
{
	double x, y, z;
} r3Vec3d;

typedef struct r3Vec4d
{
	double x, y, z, w;
} r3Vec4d;

typedef struct r3RestFrameSample
{
	r3Vec4d momentum;
	double restMomentum;
} r3RestFrameSample;

static inline r3Vec3d r3ToVec3d( r3Vec3 v )
{
	return (r3Vec3d){ (double)v.x, (double)v.y, (double)v.z };
}

static inline r3Vec3 r3Vec3From3d( r3Vec3d v )
{
	return (r3Vec3){ (float)v.x, (float)v.y, (float)v.z };
}

static inline r3Vec3d r3Add3d( r3Vec3d a, r3Vec3d b )
{
	return (r3Vec3d){ a.x + b.x, a.y + b.y, a.z + b.z };
}

static inline r3Vec3d r3Sub3d( r3Vec3d a, r3Vec3d b )
{
	return (r3Vec3d){ a.x - b.x, a.y - b.y, a.z - b.z };
}

static inline r3Vec3d r3Scale3d( double s, r3Vec3d a )
{
	return (r3Vec3d){ s * a.x, s * a.y, s * a.z };
}

static inline double r3Dot3d( r3Vec3d a, r3Vec3d b )
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline r3Vec3d r3Cross3d( r3Vec3d a, r3Vec3d b )
{
	return (r3Vec3d){ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

static inline double r3Length3d( r3Vec3d a )
{
	return sqrt( r3Dot3d( a, a ) );
}

static inline r3Vec3d r3SpatialMomentum( r3Vec4d momentum )
{
	return (r3Vec3d){ momentum.x, momentum.y, momentum.z };
}

// Timelike deficit w - p_parallel. Use the mass shell to avoid
// cancellation in a fast forward boost.
static inline double r3MomentumDeficit( double w, double parallel, r3Vec3d transverse,
										double restMomentum )
{
	if ( parallel <= 0.0 )
	{
		return w - parallel;
	}
	return ( restMomentum * restMomentum + r3Dot3d( transverse, transverse ) ) / ( w + parallel );
}

static inline double r3GammaFromBeta( double beta )
{
	return 1.0 / sqrt( ( 1.0 - beta ) * ( 1.0 + beta ) );
}

static inline double r3GammaFromMomentum( r3Vec4d momentum, double restMass, double speedOfLight )
{
	if ( restMass <= 0.0 || momentum.w <= 0.0 )
	{
		return 1.0;
	}

	return momentum.w / ( restMass * speedOfLight );
}

// Rebuild the energy component from the mass shell given the spatial momentum.
static inline r3Vec4d r3MomentumFromSpatial( r3Vec3d p, double restMass, double speedOfLight )
{
	r3Vec4d momentum = { p.x, p.y, p.z, 0.0 };
	if ( restMass <= 0.0 || speedOfLight <= 0.0 )
	{
		return momentum;
	}

	momentum.w = hypot( r3Length3d( p ), restMass * speedOfLight );
	return momentum;
}

// Limit gamma * beta directly so converting a superluminal request never rounds through c.
static inline double r3ProperSpeedLimit( double speedOfLight, double maxGamma,
										 double maxLinearSpeed )
{
	double invGamma = 1.0 / maxGamma;
	double limit = maxGamma * sqrt( ( ( maxGamma - 1.0 ) / maxGamma ) * ( 1.0 + invGamma ) );
	double beta = maxLinearSpeed / speedOfLight;
	if ( beta < 1.0 )
	{
		limit = fmin( limit, beta * r3GammaFromBeta( beta ) );
	}
	return limit;
}

static inline r3Vec4d r3MomentumFromVelocity( r3Vec3d velocity, double restMass,
											  double speedOfLight, double maxGamma,
											  double maxLinearSpeed )
{
	double speed = r3Length3d( velocity );
	if ( speed == 0.0 )
	{
		return (r3Vec4d){ 0.0, 0.0, 0.0, restMass * speedOfLight };
	}

	double beta = speed / speedOfLight;
	double properSpeed = r3ProperSpeedLimit( speedOfLight, maxGamma, maxLinearSpeed );
	if ( beta < 1.0 )
	{
		properSpeed = fmin( properSpeed, beta * r3GammaFromBeta( beta ) );
	}
	r3Vec3d p = r3Scale3d( restMass * speedOfLight * properSpeed / speed, velocity );
	return r3MomentumFromSpatial( p, restMass, speedOfLight );
}

static inline r3Vec3d r3VelocityFromMomentum( r3Vec4d momentum, double speedOfLight )
{
	if ( momentum.w == 0.0 )
	{
		return (r3Vec3d){ 0.0, 0.0, 0.0 };
	}

	r3Vec3d beta = r3Scale3d( 1.0 / momentum.w, r3SpatialMomentum( momentum ) );
	r3Vec3d velocity = r3Scale3d( speedOfLight, beta );
	double speed = r3Length3d( velocity );
	if ( speed >= speedOfLight )
	{
		velocity = r3Scale3d( ( 1.0 - 2.0 * DBL_EPSILON ) * ( speedOfLight / speed ), velocity );
	}
	return velocity;
}

// The classical solver and velocity API use floats. Round their view inward if it reaches c.
static inline r3Vec3 r3SolverVelocityFromMomentum( r3Vec4d momentum, double speedOfLight )
{
	r3Vec3d velocity = r3VelocityFromMomentum( momentum, speedOfLight );
	r3Vec3 result = r3Vec3From3d( velocity );
	double speed = r3Length3d( r3ToVec3d( result ) );
	if ( speed >= speedOfLight )
	{
		double scale = ( 1.0 - FLT_EPSILON ) * ( speedOfLight / speed );
		result = r3Vec3From3d( r3Scale3d( scale, r3ToVec3d( result ) ) );
	}
	return result;
}

static inline double r3RestSpinEnergy( r3Matrix3 coldInertia, double massScale, r3Quat pose,
									   r3Vec3 spin )
{
	r3Vec3 localSpin = r3InvRotateVector( pose, spin );
	return 0.5 * massScale * r3Dot( localSpin, r3MulMV( coldInertia, localSpin ) );
}

// Diagnostic mass shell at fixed spatial momentum. Spin does not change the
// canonical mass shell used for translation.
static inline double r3EnergyOverCWithSpin( r3Vec4d momentum, double restMomentum,
											double spinEnergy, double c )
{
	return hypot( r3Length3d( r3SpatialMomentum( momentum ) ), restMomentum + spinEnergy / c );
}

static inline double r3TotalEnergy( r3Vec4d momentum, double speedOfLight )
{
	return momentum.w * speedOfLight;
}

// Same mass shell on both sides. Evaluate E_after - E_before without subtracting rest energies.
static inline double r3EnergyChangeAtFixedMass( r3Vec4d before, r3Vec4d after, double speedOfLight )
{
	r3Vec3d a = r3SpatialMomentum( before );
	r3Vec3d b = r3SpatialMomentum( after );
	return ( speedOfLight / ( before.w + after.w ) ) * r3Dot3d( r3Sub3d( b, a ), r3Add3d( b, a ) );
}

// Keep the spatial components and apply the energy convention used by the audit.
static inline r3Vec4d r3MomentumWithSpin( r3Vec4d momentum, double restMomentum, double spinEnergy,
										  double c )
{
	momentum.w = r3EnergyOverCWithSpin( momentum, restMomentum, spinEnergy, c );
	return momentum;
}

// Spin changes the invariant energy. Taking the difference of squares avoids
// subtracting two large cold rest energies when measuring small angular work.
static inline double r3EnergyChangeFromSpin( r3Vec4d momentum, double restMomentum, double from,
											 double to, double c )
{
	double a = r3EnergyOverCWithSpin( momentum, restMomentum, from, c );
	double b = r3EnergyOverCWithSpin( momentum, restMomentum, to, c );
	return ( to - from ) * ( 2.0 * restMomentum + ( from + to ) / c ) / ( a + b );
}

// Heating scales inertia with mass. At fixed angular momentum the spin
// energy falls by the inverse mass ratio. Solve for the required heat.
static inline double r3HeatAtFixedSpinMomentum( double restEnergy, double spinEnergy,
												double growth )
{
	double d = growth / restEnergy;
	double b = 1.0 - spinEnergy / restEnergy - d;
	double discriminant = hypot( b, 2.0 * sqrt( d ) );
	double fraction = b >= 0.0 ? 2.0 * d / ( discriminant + b ) : 0.5 * ( discriminant - b );
	return fraction * restEnergy;
}

static inline double r3KineticEnergy( r3Vec4d momentum, double restMass, double speedOfLight )
{
	if ( restMass <= 0.0 || speedOfLight <= 0.0 )
	{
		return 0.0;
	}

	double pSquared = momentum.x * momentum.x + momentum.y * momentum.y + momentum.z * momentum.z;
	double mC = restMass * speedOfLight;
	return ( speedOfLight * pSquared ) / ( momentum.w + mC );
}

static inline double r3RapidityFromMomentum( r3Vec4d momentum, double restMass,
											 double speedOfLight )
{
	if ( restMass <= 0.0 || speedOfLight <= 0.0 )
	{
		return 0.0;
	}

	double p = sqrt( momentum.x * momentum.x + momentum.y * momentum.y + momentum.z * momentum.z );
	return asinh( p / ( restMass * speedOfLight ) );
}

static inline r3Vec4d r3ClampMomentum( r3Vec4d momentum, double restMass, double speedOfLight,
									   double maxGamma, double maxLinearSpeed )
{
	double maxMomentum =
		restMass * speedOfLight * r3ProperSpeedLimit( speedOfLight, maxGamma, maxLinearSpeed );
	r3Vec3d p = r3SpatialMomentum( momentum );
	double magnitude = r3Length3d( p );
	if ( magnitude <= maxMomentum )
	{
		return momentum;
	}

	p = r3Scale3d( maxMomentum / magnitude, p );
	return r3MomentumFromSpatial( p, restMass, speedOfLight );
}

static inline r3Vec4d r3AddImpulseToMomentum( r3Vec4d momentum, r3Vec3d impulse, double restMass,
											  double speedOfLight )
{
	r3Vec3d p = { momentum.x + impulse.x, momentum.y + impulse.y, momentum.z + impulse.z };
	return r3MomentumFromSpatial( p, restMass, speedOfLight );
}
