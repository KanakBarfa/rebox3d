// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

#define R3_MAX_CLIP_POINTS 64

typedef struct r3SeparatingAxis
{
	r3Vec3 normal;
	float separation;
	int indexA;
	int indexB;
	r3SeparatingFeature type;
} r3SeparatingAxis;

typedef struct r3AxisQuery
{
	r3SeparatingAxis faceA;
	r3SeparatingAxis faceB;
	r3SeparatingAxis edge;
	r3SeparatingFeature separatedFeature;
} r3AxisQuery;

typedef struct r3ClipVertex
{
	r3Vec3 position;
	float separation;
	r3FeaturePair pair;
} r3ClipVertex;

typedef enum r3FeatureOwner
{
	r3_featureShapeA = 0,
	r3_featureShapeB = 1
} r3FeatureOwner;

int r3FindIncidentFace( const r3HullData* hull, r3Vec3 refNormal, int vertexIndex );
r3FeaturePair r3MakeFeaturePair( r3FeatureOwner owner1, int index1, r3FeatureOwner owner2, int index2 );

r3FeaturePair r3FlipPair( r3FeaturePair pair );

int r3ClipPolygon( r3ClipVertex* out, r3ClipVertex* polygon, int count, r3Plane clipPlane, int edge, r3Plane refPlane );

r3AxisQuery r3ComputeSeparatingAxis( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn );
r3AxisQuery r3ComputeSeparatingAxisAtWidth( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn,
											int simdWidth );
void r3CollideHullsAtWidth( r3LocalManifold* manifold, int capacity, const r3HullData* hullA, const r3HullData* hullB,
							r3Transform transformBtoA, r3SATCache* cache, int simdWidth );

r3AxisQuery r3ComputeSeparatingAxisW4( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn );
r3AxisQuery r3ComputeSeparatingAxisW8( const r3HullData* hullA, const r3HullData* hullB, r3Transform xfB, bool earlyReturn );

#if R3_ENABLE_VALIDATION
bool r3ValidatePolygon( r3ClipVertex* polygon, int count );
#endif

// For single point contact, such as sphere-sphere, sphere-capsule, sphere-triangle
static const r3FeaturePair r3FeaturePair_single = { 0 };

static inline uint32_t r3MakeFeatureId( r3FeaturePair pair )
{
	return ( (uint32_t)pair.owner1 << 24 ) | ( (uint32_t)pair.index1 << 16 ) | ( (uint32_t)pair.owner2 << 8 ) |
		   (uint32_t)pair.index2;
}

static inline r3SeparatingAxis r3GetBestAxis( const r3AxisQuery* query )
{
	R3_VALIDATE( query->faceA.type == r3_faceAxisA );
	R3_VALIDATE( query->edge.type == r3_edgePairAxis );
	R3_VALIDATE( query->faceB.type == r3_faceAxisB );

	if ( query->faceA.separation > query->faceB.separation )
	{
		if ( query->edge.separation > query->faceA.separation )
		{
			return query->edge;
		}

		return query->faceA;
	}

	if ( query->edge.separation > query->faceB.separation )
	{
		return query->edge;
	}

	return query->faceB;
}
