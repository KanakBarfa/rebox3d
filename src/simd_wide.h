// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "simd.h"

// Macros to avoid name clashes between W4 and W8 functions existing in the same code base.
// At the same time this helps to avoid code duplication.

// Help Intellisense from being confused.
#if defined( __INTELLISENSE__ ) && !defined( R3_SIMD_WIDTH )
#define R3_SIMD_WIDTH 8
#endif

#if R3_SIMD_WIDTH == 8
#define R3_WIDE( name ) name##W8
#elif R3_SIMD_WIDTH == 4
#define R3_WIDE( name ) name##W4
#else
#error "R3_SIMD_WIDTH must be 4 or 8"
#endif

#define R3_WIDE_ALIGNMENT ( 4 * R3_SIMD_WIDTH )

typedef R3_WIDE( r3Float ) r3FloatW;
typedef R3_WIDE( r3Vec3 ) r3Vec3W;

#define r3ZeroW R3_WIDE( r3Zero )
#define r3SplatW R3_WIDE( r3Splat )
#define r3SetW R3_WIDE( r3Set )
#define r3LoadW R3_WIDE( r3Load )
#define r3StoreW R3_WIDE( r3Store )
#define r3NegW R3_WIDE( r3Neg )
#define r3AbsW R3_WIDE( r3Abs )
#define r3AddW R3_WIDE( r3Add )
#define r3SubW R3_WIDE( r3Sub )
#define r3MulW R3_WIDE( r3Mul )
#define r3DivW R3_WIDE( r3Div )
#define r3SqrtW R3_WIDE( r3Sqrt )
#define r3MulAddW R3_WIDE( r3MulAdd )
#define r3MinW R3_WIDE( r3Min )
#define r3MaxW R3_WIDE( r3Max )
#define r3AndW R3_WIDE( r3And )
#define r3OrW R3_WIDE( r3Or )
#define r3AndNotW R3_WIDE( r3AndNot )
#define r3SoftMaskW R3_WIDE( r3SoftMask )
#define r3GreaterThanW R3_WIDE( r3GreaterThan )
#define r3LessThanW R3_WIDE( r3LessThan )
#define r3EqualsW R3_WIDE( r3Equals )
#define r3AllZeroW R3_WIDE( r3AllZero )
#define r3AnyTrueW R3_WIDE( r3AnyTrue )
#define r3BlendW R3_WIDE( r3Blend )
#define r3EmbedIndexW R3_WIDE( r3EmbedIndex )
#define r3MinIndexW R3_WIDE( r3MinIndex )
#define r3TransposeW R3_WIDE( r3Transpose )
#define r3LoadVW R3_WIDE( r3LoadV )
#define r3StoreVW R3_WIDE( r3StoreV )
#define r3SplatVW R3_WIDE( r3SplatV )
#define r3NegVW R3_WIDE( r3NegV )
#define r3MulSVW R3_WIDE( r3MulSV )
#define r3MulSubSVW R3_WIDE( r3MulSubSV )
#define r3MulAddSVW R3_WIDE( r3MulAddSV )
#define r3SubVW R3_WIDE( r3SubV )
#define r3AddVW R3_WIDE( r3AddV )
#define r3DotW R3_WIDE( r3Dot )
#define r3CrossW R3_WIDE( r3Cross )
