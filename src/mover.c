// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "math_internal.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"

r3PlaneSolverResult r3SolvePlanes( r3Vec3 targetDelta, r3CollisionPlane* planes, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		planes[i].push = 0.0f;
	}

	r3Vec3 delta = targetDelta;
	float tolerance = R3_LINEAR_SLOP;

	int iteration;
	for ( iteration = 0; iteration < 20; ++iteration )
	{
		float totalPush = 0.0f;
		for ( int planeIndex = 0; planeIndex < count; ++planeIndex )
		{
			r3CollisionPlane* plane = planes + planeIndex;

			// Add slop to prevent jitter
			float separation = r3PlaneSeparation( plane->plane, delta ) + R3_LINEAR_SLOP;

			float push = -separation;

			// Clamp accumulated push
			float accumulatedPush = plane->push;
			plane->push = r3ClampFloat( plane->push + push, 0.0f, plane->pushLimit );
			push = plane->push - accumulatedPush;
			delta = r3MulAdd( delta, push, plane->plane.normal );

			// Track maximum push for convergence
			totalPush += r3AbsFloat( push );
		}

		if ( totalPush < tolerance )
		{
			break;
		}
	}

	return (r3PlaneSolverResult){
		.delta = delta,
		.iterationCount = iteration,
	};
}

r3Vec3 r3ClipVector( r3Vec3 vector, const r3CollisionPlane* planes, int count )
{
	r3Vec3 v = vector;

	for ( int planeIndex = 0; planeIndex < count; ++planeIndex )
	{
		const r3CollisionPlane* plane = planes + planeIndex;
		if ( plane->push == 0.0f || plane->clipVelocity == false )
		{
			continue;
		}

		v = r3MulSub( v, r3MinFloat( 0.0f, r3Dot( v, plane->plane.normal ) ), plane->plane.normal );
	}

	return v;
}
