// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativity.h"

typedef struct r3SupportPair
{
	r3Vec3d a;
	r3Vec3d b;
} r3SupportPair;

// A is supported along -axis and B along axis. The axis is normalized.
typedef r3SupportPair r3SupportPairFcn( const void* context, r3Vec3d axis );

typedef struct r3SupportDistanceResult
{
	r3SupportPair witness;
	r3Vec3d normal;
	double distance;
	// Lower bound on distance along the returned A-to-B normal.
	double separation;
} r3SupportDistanceResult;

r3SupportDistanceResult r3SupportDistance( r3SupportPairFcn* support, const void* context,
										   r3Vec3d initialAxis, double tolerance );

// Refine the boundary of the Minkowski difference around the origin. Returns
// a signed separation and an A-to-B normal for an intersecting pair.
bool r3SupportPenetration( r3SupportPairFcn* support, const void* context, double tolerance,
						   r3SupportDistanceResult* result );
