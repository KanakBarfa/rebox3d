// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "relativity.h"

typedef struct r3RelativisticSphere
{
	r3Vec3d axis;
	double radius;
	double inverseGamma;
} r3RelativisticSphere;

typedef enum r3RelativisticSphereContactType
{
	r3_sphereSeparated,
	r3_sphereTouching,
	r3_sphereOverlapping,
} r3RelativisticSphereContactType;

typedef struct r3RelativisticSphereContact
{
	r3Vec3d normal;
	double scaleSquared;
	r3RelativisticSphereContactType type;
} r3RelativisticSphereContact;

// Velocity supplies the contraction axis. Use 1 / gamma from the canonical momentum
// state to preserve the longitudinal radius when the velocity rounds close to c.
r3RelativisticSphere r3MakeRelativisticSphere( double radius, r3Vec3d velocity,
											   double inverseGamma );

// Support point relative to the center. The direction need not be a unit vector.
r3Vec3d r3RelativisticSphereSupport( r3RelativisticSphere sphere, r3Vec3d direction );
r3AABB r3ComputeRelativisticSphereAABB( r3RelativisticSphere sphere, r3Pos center );

// Equal-lab-time geometry. The squared common scale applied to both radii to achieve
// external tangency is one at contact, less than one for overlap, and greater than one
// for separation. Classification treats values within 64 * DBL_EPSILON of one as touching.
// The normal is the unit A-to-B common normal of the scaled shapes, zero at coincident centers.
// For two points the scale is zero if coincident (touching) and infinity otherwise (separated).
r3RelativisticSphereContact r3ComputeRelativisticSphereContact( r3RelativisticSphere a,
																r3RelativisticSphere b,
																r3Vec3d centerBMinusA );

// A fixed contracted shape with a linearly moving center. The sphere axis and inverseGamma
// must come from the same velocity used for the motion.
typedef struct r3RelativisticSphereMotion
{
	r3RelativisticSphere sphere;
	r3Vec3d center;
	r3Vec3d velocity;
} r3RelativisticSphereMotion;

typedef struct r3RelativisticSphereSweep
{
	bool hit;
	bool grazing;
	double time;
	double initialScaleSquared;
	r3Vec3d normal;
} r3RelativisticSphereSweep;

// Earliest contact in [0, maxTime] for constant lab velocities. Time is in lab seconds.
// The normal is the unit A-to-B common normal at contact, zero for coincident centers.
// An initial contact records its squared scale. A grazing sweep reaches tangency
// without a resolved crossing, within the contact tolerance.
r3RelativisticSphereSweep r3ComputeRelativisticSphereSweep( r3RelativisticSphereMotion a,
															r3RelativisticSphereMotion b,
															double maxTime );

// Reverse and scale the normal COM momentum by restitution in [0, 1], preserving
// transverse COM momentum. Split the released COM energy equally and return the
// resulting rest-frame heat for each body. The input momenta are on shell.
// The output momenta include that heat in their masses. Pass NULL to discard the
// released energy in the COM frame and keep the input masses.
bool r3ResolveRelativisticSphereImpact( r3Vec4d* a, double massA, r3Vec4d* b, double massB,
										double speedOfLight, r3Vec3d labNormal, double restitution,
										double heat[2] );
