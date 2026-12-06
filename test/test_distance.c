// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "math_internal.h"
#include "test_macros.h"

#include "rebox3d/collision.h"
#include "rebox3d/math_functions.h"

#include <float.h>

static int SegmentDistanceTest( void )
{
	r3Vec3 p1 = { -1.0f, -1.0f };
	r3Vec3 q1 = { -1.0f, 1.0f };
	r3Vec3 p2 = { 2.0f, 0.0f };
	r3Vec3 q2 = { 1.0f, 0.0f };

	r3SegmentDistanceResult result = r3SegmentDistance( p1, q1, p2, q2 );

	ENSURE_SMALL( result.fraction1 - 0.5f, FLT_EPSILON );
	ENSURE_SMALL( result.fraction2 - 1.0f, FLT_EPSILON );
	ENSURE_SMALL( result.point1.x + 1.0f, FLT_EPSILON );
	ENSURE_SMALL( result.point1.y, FLT_EPSILON );
	ENSURE_SMALL( result.point1.z, FLT_EPSILON );
	ENSURE_SMALL( result.point2.x - 1.0f, FLT_EPSILON );
	ENSURE_SMALL( result.point2.y, FLT_EPSILON );
	ENSURE_SMALL( result.point2.z, FLT_EPSILON );

	return 0;
}

static int ShapeDistanceTest( void )
{
	r3Vec3 vas[] = { (r3Vec3){ -1.0f, -1.0f }, (r3Vec3){ 1.0f, -1.0f }, (r3Vec3){ 1.0f, 1.0f }, (r3Vec3){ -1.0f, 1.0f } };

	r3Vec3 vbs[] = {
		(r3Vec3){ 2.0f, -1.0f },
		(r3Vec3){ 2.0f, 1.0f },
	};

	r3DistanceInput input;
	input.proxyA = (r3ShapeProxy){ vas, ARRAY_COUNT( vas ), 0.0f };
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	input.transform = r3Transform_identity;
	input.useRadii = false;

	r3SimplexCache cache = { 0 };
	r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

	ENSURE_SMALL( output.distance - 1.0f, FLT_EPSILON );

	return 0;
}

static int ShapeCastTest( void )
{
	r3Vec3 vas[] = { (r3Vec3){ -1.0f, -1.0f, 0.0f }, (r3Vec3){ 1.0f, -1.0f, 0.0f }, (r3Vec3){ 1.0f, 1.0f, 0.0f },
					 (r3Vec3){ -1.0f, 1.0f } };

	r3Vec3 vbs[] = {
		(r3Vec3){ 2.0f, -1.0f, 0.0f },
		(r3Vec3){ 2.0f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input;
	input.proxyA = (r3ShapeProxy){ vas, ARRAY_COUNT( vas ), 0.0f };
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	input.transform = r3Transform_identity;
	input.translationB = (r3Vec3){ -2.0f, 0.0f };
	input.maxFraction = 1.0f;
	input.canEncroach = false;

	r3CastOutput output = r3ShapeCast( &input );

	ENSURE( output.hit );
	ENSURE_SMALL( output.fraction - 0.5f, 0.005f );

	return 0;
}

// unit box with a segment resting 2mm from its +x face: inside the cast
// target distance, not overlapped
static r3ShapeCastPairInput EncroachCastInput( r3Vec3 translationB )
{
	static const r3Vec3 vas[] = { { -1.0f, -1.0f, 0.0f }, { 1.0f, -1.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { -1.0f, 1.0f, 0.0f } };
	static const r3Vec3 vbs[] = {
		{ 1.002f, -1.0f, 0.0f },
		{ 1.002f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input;
	input.proxyA = (r3ShapeProxy){ vas, ARRAY_COUNT( vas ), 0.0f };
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	input.transform = r3Transform_identity;
	input.translationB = translationB;
	input.maxFraction = 1.0f;
	input.canEncroach = true;
	return input;
}

static int ShapeCastEncroachRecedeTest( void )
{
	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ 1.0f, 0.0f, 0.0f } );
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit == false );

	return 0;
}

static int ShapeCastEncroachSlideTest( void )
{
	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ 0.0f, 2.0f, 0.0f } );
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit == false );

	return 0;
}

static int ShapeCastEncroachClosingTest( void )
{
	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ -1.0f, 0.0f, 0.0f } );
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit );
	ENSURE_SMALL( output.fraction, FLT_EPSILON );
	ENSURE_SMALL( output.normal.x - 1.0f, 0.001f );

	return 0;
}

static int ShapeCastEncroachGradedTest( void )
{
	// 5mm gap: closing consumes the gap down to the retained rest separation
	static const r3Vec3 vbs[] = {
		{ 1.005f, -1.0f, 0.0f },
		{ 1.005f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ -1.0f, 0.0f, 0.0f } );
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit );
	ENSURE_SMALL( output.fraction - 0.0025f, 0.0005f );
	ENSURE_SMALL( output.normal.x - 1.0f, 0.001f );

	return 0;
}

static int ShapeCastEncroachMaxFractionTest( void )
{
	// 5mm gap closes at fraction 0.0025
	static const r3Vec3 vbs[] = {
		{ 1.005f, -1.0f, 0.0f },
		{ 1.005f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ -1.0f, 0.0f, 0.0f } );
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	input.maxFraction = 0.002f;
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit == false );

	input.maxFraction = 0.003f;
	output = r3ShapeCast( &input );
	ENSURE( output.hit );
	ENSURE_SMALL( output.fraction - 0.0025f, 0.0005f );

	return 0;
}

static int ShapeCastEncroachGrazeTest( void )
{
	// mostly tangential slide with a slight closing component: free
	static const r3Vec3 vbs[] = {
		{ 1.005f, -1.0f, 0.0f },
		{ 1.005f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ -0.001f, 2.0f, 0.0f } );
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit == false );

	return 0;
}

static int ShapeCastStartTouchingDefaultTest( void )
{
	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ 1.0f, 0.0f, 0.0f } );
	input.canEncroach = false;
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit );

	return 0;
}

static int ShapeCastEncroachOverlapTest( void )
{
	static const r3Vec3 vcs[] = {
		{ 0.5f, -1.0f, 0.0f },
		{ 0.5f, 1.0f, 0.0f },
	};

	r3ShapeCastPairInput input = EncroachCastInput( (r3Vec3){ 1.0f, 0.0f, 0.0f } );
	input.proxyB = (r3ShapeProxy){ vcs, ARRAY_COUNT( vcs ), 0.0f };
	r3CastOutput output = r3ShapeCast( &input );
	ENSURE( output.hit );

	return 0;
}

static int TimeOfImpactTest( void )
{
	r3Vec3 vas[] = { { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f } };

	r3Vec3 vbs[] = {
		{ 2.0f, -1.0f },
		{ 2.0f, 1.0f },
	};

	r3TOIInput input;
	input.proxyA = (r3ShapeProxy){ vas, ARRAY_COUNT( vas ), 0.0f };
	input.proxyB = (r3ShapeProxy){ vbs, ARRAY_COUNT( vbs ), 0.0f };
	input.sweepA = (r3Sweep){ r3Vec3_zero, r3Vec3_zero, r3Vec3_zero, r3Quat_identity, r3Quat_identity };
	input.sweepB = (r3Sweep){ r3Vec3_zero, r3Vec3_zero, (r3Vec3){ -2.0f, 0.0f, 0.0f }, r3Quat_identity, r3Quat_identity };
	input.maxFraction = 1.0f;

	r3TOIOutput output = r3TimeOfImpact( &input );

	ENSURE( output.state == r3_toiStateHit );
	ENSURE_SMALL( output.fraction - 0.5f, 0.005f );

	return 0;
}

int DistanceTest( void )
{
	RUN_SUBTEST( SegmentDistanceTest );
	RUN_SUBTEST( ShapeDistanceTest );
	RUN_SUBTEST( ShapeCastTest );
	RUN_SUBTEST( ShapeCastEncroachRecedeTest );
	RUN_SUBTEST( ShapeCastEncroachSlideTest );
	RUN_SUBTEST( ShapeCastEncroachClosingTest );
	RUN_SUBTEST( ShapeCastEncroachGradedTest );
	RUN_SUBTEST( ShapeCastEncroachMaxFractionTest );
	RUN_SUBTEST( ShapeCastEncroachGrazeTest );
	RUN_SUBTEST( ShapeCastStartTouchingDefaultTest );
	RUN_SUBTEST( ShapeCastEncroachOverlapTest );
	RUN_SUBTEST( TimeOfImpactTest );

	return 0;
}
