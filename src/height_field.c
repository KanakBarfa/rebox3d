// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "aabb.h"
#include "algorithm.h"
#include "body.h"
#include "core.h"
#include "shape.h"
#include "simd.h"

#include "rebox3d/collision.h"
#include "rebox3d/constants.h"
#include "rebox3d/math_functions.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

/*
	Convention

	index = row * columnCount + column
	height = minHeight + heightScale * compressedHeights[index];

	column = index % columnCount;
	row = index / columnCount;

	x-axis : columns
	z-axis : rows

	00 --- 01 --- 02 --- 03 X
	|  0   |  1   |  2   |
	04 --- 05 --- 06 --- 07
	|  3   |  4   |  5   |
	08 --- 09 --- 10 --- 11
	|  6   |  7   |  8   |
	12 --- 13 --- 14 --- 15
	Z

	The quads exist before the column and row ends: row < rowCount - 1 and column < columnCount - 1
	quadIndex = row * (columnCount - 1) + column

	Quad origin index from quad index (needs row):
	index = quadIndex + row * columnCount

	Triangle index is related to the quad index
	triangleIndex = 2 * quadIndex + (0/1)
	quadIndex = triangleIndex / 2

	Row and column from quad index:
	row = quadIndex / (columnCount - 1)
	column = quadIndex - row * (columnCount - 1)

	The triangle diagonal is fixed.

	triangle0 = {00, 04, 01} -> {11, 21, 12}
	triangle1 = {04, 05, 01} -> {22, 12, 21}

	11      12
	00 ---- 01
	|     / |
	| 0 / 1 | 1
	| /     |
	04 ---- 05
	21     22

	For adjacency we have

	   NA
	   00 ---- 01 ---- 02
	   |     / |     / |
	NA | 0 / 1 | 2 / 3 |
	   | /     | /     |
	   04 ---- 05 ---- 06
	   |     / |     / |
	NA | 6 / 7 | 8 / 9 |
	   | /     | /     |
	   08 ---- 09 ---- 10

	   0: NA, NA, 1
	   1: 0, 6, 2

	Triangle layouts

	   11  3  12
	   1 ----  3
	   |     /
	 1 | 0 / 2
	   | /
	   2
	   21

			  12
			  2
			/ |
		2 / 1 | 1
		/     |
	   3 ---- 1
	   21  3  22
 */

r3HeightFieldData* r3CreateHeightField( const r3HeightFieldDef* data )
{
	int columnCount = data->countX;
	int rowCount = data->countZ;

	int heightCount = columnCount * rowCount;
	R3_ASSERT( heightCount >= 4 );

	int cellCount = ( columnCount - 1 ) * ( rowCount - 1 );
	int triangleCount = 2 * cellCount;

	// Single blob: struct followed by the height, material, and flag arrays. Layout
	// mirrors r3HullData/r3MeshData so the recording path can copy it with one memcpy.
	size_t byteCount = r3AlignUp8( sizeof( r3HeightFieldData ) );
	int heightsOffset = (int)byteCount;
	byteCount += r3AlignUp8( heightCount * sizeof( uint16_t ) );
	int materialOffset = (int)byteCount;
	byteCount += r3AlignUp8( cellCount * sizeof( uint8_t ) );
	int flagsOffset = (int)byteCount;
	byteCount += r3AlignUp8( triangleCount * sizeof( uint8_t ) );

	// Zero the whole blob so alignment padding is defined. The construction-time hash
	// sweeps raw bytes and would otherwise pick up uninitialized padding.
	r3HeightFieldData* hf = (r3HeightFieldData*)r3Alloc( byteCount );
	memset( hf, 0, byteCount );

	hf->version = R3_HEIGHT_FIELD_VERSION;
	hf->byteCount = (int)byteCount;
	hf->scale = data->scale;
	hf->columnCount = columnCount;
	hf->rowCount = rowCount;
	hf->heightsOffset = heightsOffset;
	hf->materialOffset = materialOffset;
	hf->flagsOffset = flagsOffset;
	hf->clockwise = data->clockwiseWinding;

	uint16_t* compressedHeights = (uint16_t*)( (intptr_t)hf + heightsOffset );
	uint8_t* materialIndices = (uint8_t*)( (intptr_t)hf + materialOffset );
	uint8_t* flags = (uint8_t*)( (intptr_t)hf + flagsOffset );

	const float* heights = data->heights;

	R3_ASSERT( data->globalMinimumHeight <= data->globalMaximumHeight );
	hf->minHeight = data->globalMinimumHeight;
	hf->maxHeight = data->globalMaximumHeight;

	float height = r3MaxFloat( hf->maxHeight - hf->minHeight, R3_LINEAR_SLOP );
	hf->heightScale = height / UINT16_MAX;

	float lowerHeightBound = hf->maxHeight;
	float upperHeightBound = hf->minHeight;

	float invHeightScale = 1.0f / hf->heightScale;
	for ( int i = 0; i < heightCount; ++i )
	{
		float clampedHeight = r3ClampFloat( heights[i], hf->minHeight, hf->maxHeight );
		float scaledHeight = ( clampedHeight - hf->minHeight ) * invHeightScale;
		compressedHeights[i] = (uint16_t)( r3MinFloat( scaledHeight, (float)UINT16_MAX ) );

		lowerHeightBound = r3MinFloat( lowerHeightBound, clampedHeight );
		upperHeightBound = r3MaxFloat( upperHeightBound, clampedHeight );
	}

	// Use decompressed heights for accurate convexity metrics.
	float* decompressedHeights = (float*)r3Alloc( heightCount * sizeof( float ) );
	for ( int i = 0; i < heightCount; ++i )
	{
		decompressedHeights[i] = hf->minHeight + hf->heightScale * compressedHeights[i];
	}
	heights = decompressedHeights;

	if ( data->materialIndices != NULL )
	{
		for ( int i = 0; i < cellCount; ++i )
		{
			materialIndices[i] = data->materialIndices[i];
		}
	}
	else
	{
		for ( int i = 0; i < cellCount; ++i )
		{
			materialIndices[i] = 0;
		}
	}

	hf->aabb.lowerBound = (r3Vec3){ 0.0f, hf->scale.y * lowerHeightBound, 0.0f };
	hf->aabb.upperBound =
		(r3Vec3){ hf->scale.x * ( hf->columnCount - 1 ), hf->scale.y * upperHeightBound, hf->scale.z * ( hf->rowCount - 1 ) };

	float cos5Deg = 0.9962f;
	r3Vec3 scale = hf->scale;

	int triangleIndex = 0;
	for ( int row = 0; row < rowCount - 1; ++row )
	{
		for ( int column = 0; column < columnCount - 1; ++column )
		{
			// todo compute convexity flags
			// This requires a couple things
			// - determine all 3 adjacent triangles for each triangle
			// - consider clockwise winding
			// - consider borders where there is no adjacent triangle

			int triangleIndex1 = triangleIndex;
			int triangleIndex2 = triangleIndex + 1;
			triangleIndex += 2;

			int cellIndex = row * ( columnCount - 1 ) + column;

			if ( materialIndices[cellIndex] == R3_HEIGHT_FIELD_HOLE )
			{
				continue;
			}

			int flags1 = 0;
			int flags2 = 0;

			r3Plane plane1, plane2;
			r3Vec3 center1, center2;

			int index11 = row * columnCount + column;
			int index12 = index11 + 1;
			int index21 = ( row + 1 ) * columnCount + column;
			int index22 = index21 + 1;

			{
				float height11 = heights[index11];
				float height12 = heights[index12];
				float height21 = heights[index21];
				float height22 = heights[index22];

				float x1 = (float)( column );
				float x2 = (float)( column + 1 );
				float z1 = (float)( row );
				float z2 = (float)( row + 1 );

				// triangle 0 : 11, 21, 12
				r3Vec3 vs0[3];
				vs0[0] = r3Mul( scale, (r3Vec3){ x1, height11, z1 } );
				vs0[1] = r3Mul( scale, (r3Vec3){ x1, height21, z2 } );
				vs0[2] = r3Mul( scale, (r3Vec3){ x2, height12, z1 } );
				plane1 = r3MakePlaneFromPoints( vs0[0], vs0[1], vs0[2] );

				center1 = r3MulSV( 1.0f / 3.0f, r3Add( r3Add( vs0[0], vs0[1] ), vs0[2] ) );

				// triangle 1 : 22, 12, 21
				r3Vec3 vs1[3];
				vs1[0] = r3Mul( scale, (r3Vec3){ x2, height22, z2 } );
				vs1[1] = r3Mul( scale, (r3Vec3){ x2, height12, z1 } );
				vs1[2] = r3Mul( scale, (r3Vec3){ x1, height21, z2 } );
				plane2 = r3MakePlaneFromPoints( vs1[0], vs1[1], vs1[2] );

				center2 = r3MulSV( 1.0f / 3.0f, r3Add( r3Add( vs1[0], vs1[1] ), vs1[2] ) );

				float separation = r3PlaneSeparation( plane1, vs1[0] );
				float cosAngle = r3Dot( plane1.normal, plane2.normal );
				if ( separation > 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_concaveEdge2;
					flags2 |= r3_concaveEdge2;
				}
				if ( separation < 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_inverseConcaveEdge2;
					flags2 |= r3_inverseConcaveEdge2;
				}
			}

			R3_UNUSED( center1 );
			R3_UNUSED( center2 );

			// top
			int topCellIndex = ( row - 1 ) * ( columnCount - 1 ) + column;
			if ( row > 0 && materialIndices[topCellIndex] != R3_HEIGHT_FIELD_HOLE )
			{
				R3_ASSERT( 0 <= topCellIndex && topCellIndex < cellCount );

				int r = row - 1;
				int c = column;

				int i11 = r * columnCount + c;
				int i12 = i11 + 1;
				int i21 = ( r + 1 ) * columnCount + c;
				int i22 = i21 + 1;

				R3_ASSERT( i21 == index11 );
				R3_ASSERT( i22 == index12 );

				// float h11 = heights[i11];
				float h12 = heights[i12];
				float h21 = heights[i21];
				float h22 = heights[i22];

				float x1 = (float)( c );
				float x2 = (float)( c + 1 );
				float z1 = (float)( r );
				float z2 = (float)( r + 1 );

				// triangle 1
				r3Vec3 vs[3];
				vs[0] = r3Mul( scale, (r3Vec3){ x2, h22, z2 } );
				vs[1] = r3Mul( scale, (r3Vec3){ x2, h12, z1 } );
				vs[2] = r3Mul( scale, (r3Vec3){ x1, h21, z2 } );

				r3Vec3 n = r3Normalize( r3Cross( r3Sub( vs[1], vs[0] ), r3Sub( vs[2], vs[0] ) ) );

				float separation = r3PlaneSeparation( plane1, vs[1] );
				float cosAngle = r3Dot( plane1.normal, n );
				if ( separation > 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_concaveEdge3;
				}
				if ( separation < 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_inverseConcaveEdge3;
				}
			}

			int bottomCellIndex = ( row + 1 ) * ( columnCount - 1 ) + column;
			if ( row + 1 < rowCount - 1 && materialIndices[bottomCellIndex] != R3_HEIGHT_FIELD_HOLE )
			{
				R3_ASSERT( 0 <= bottomCellIndex && bottomCellIndex < cellCount );

				int r = row + 1;
				int c = column;

				int i11 = r * columnCount + c;
				int i12 = i11 + 1;
				int i21 = ( r + 1 ) * columnCount + c;
				// int i22 = i21 + 1;

				R3_ASSERT( i11 == index21 );
				R3_ASSERT( i12 == index22 );

				float h11 = heights[i11];
				float h12 = heights[i12];
				float h21 = heights[i21];
				// float h22 = heights[i22];

				float x1 = (float)( c );
				float x2 = (float)( c + 1 );
				float z1 = (float)( r );
				float z2 = (float)( r + 1 );

				// triangle 0
				r3Vec3 vs[3];
				vs[0] = r3Mul( scale, (r3Vec3){ x1, h11, z1 } );
				vs[1] = r3Mul( scale, (r3Vec3){ x1, h21, z2 } );
				vs[2] = r3Mul( scale, (r3Vec3){ x2, h12, z1 } );

				r3Vec3 n = r3Normalize( r3Cross( r3Sub( vs[1], vs[0] ), r3Sub( vs[2], vs[0] ) ) );

				float separation = r3PlaneSeparation( plane2, vs[1] );
				float cosAngle = r3Dot( plane2.normal, n );
				if ( separation > 0.0f || cosAngle > cos5Deg )
				{
					flags2 |= r3_concaveEdge3;
				}
				if ( separation < 0.0f || cosAngle > cos5Deg )
				{
					flags2 |= r3_inverseConcaveEdge3;
				}
			}

			int leftCellIndex = row * ( columnCount - 1 ) + column - 1;
			if ( column - 1 >= 0 && materialIndices[leftCellIndex] != R3_HEIGHT_FIELD_HOLE )
			{
				R3_ASSERT( 0 <= leftCellIndex && leftCellIndex < cellCount );

				int r = row;
				int c = column - 1;

				int i11 = r * columnCount + c;
				int i12 = i11 + 1;
				int i21 = ( r + 1 ) * columnCount + c;
				int i22 = i21 + 1;

				R3_ASSERT( i12 == index11 );
				R3_ASSERT( i22 == index21 );

				// float h11 = heights[i11];
				float h12 = heights[i12];
				float h21 = heights[i21];
				float h22 = heights[i22];

				float x1 = (float)( c );
				float x2 = (float)( c + 1 );
				float z1 = (float)( r );
				float z2 = (float)( r + 1 );

				// triangle 1
				r3Vec3 vs[3];
				vs[0] = r3Mul( scale, (r3Vec3){ x2, h22, z2 } );
				vs[1] = r3Mul( scale, (r3Vec3){ x2, h12, z1 } );
				vs[2] = r3Mul( scale, (r3Vec3){ x1, h21, z2 } );

				r3Vec3 n = r3Normalize( r3Cross( r3Sub( vs[1], vs[0] ), r3Sub( vs[2], vs[0] ) ) );

				float separation = r3PlaneSeparation( plane1, vs[2] );
				float cosAngle = r3Dot( plane1.normal, n );
				if ( separation > 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_concaveEdge1;
				}
				if ( separation < 0.0f || cosAngle > cos5Deg )
				{
					flags1 |= r3_inverseConcaveEdge1;
				}
			}

			int rightCellIndex = row * ( columnCount - 1 ) + column + 1;
			if ( column + 1 < columnCount - 1 && materialIndices[rightCellIndex] != R3_HEIGHT_FIELD_HOLE )
			{
				R3_ASSERT( 0 <= rightCellIndex && rightCellIndex < cellCount );

				int r = row;
				int c = column + 1;

				int i11 = r * columnCount + c;
				int i12 = i11 + 1;
				int i21 = ( r + 1 ) * columnCount + c;
				// int i22 = i21 + 1;

				R3_ASSERT( i11 == index12 );
				R3_ASSERT( i21 == index22 );

				float h11 = heights[i11];
				float h12 = heights[i12];
				float h21 = heights[i21];
				// float h22 = heights[i22];

				float x1 = (float)( c );
				float x2 = (float)( c + 1 );
				float z1 = (float)( r );
				float z2 = (float)( r + 1 );

				// triangle 0
				r3Vec3 vs[3];
				vs[0] = r3Mul( scale, (r3Vec3){ x1, h11, z1 } );
				vs[1] = r3Mul( scale, (r3Vec3){ x1, h21, z2 } );
				vs[2] = r3Mul( scale, (r3Vec3){ x2, h12, z1 } );

				r3Vec3 n = r3Normalize( r3Cross( r3Sub( vs[1], vs[0] ), r3Sub( vs[2], vs[0] ) ) );

				float separation = r3PlaneSeparation( plane2, vs[2] );
				float cosAngle = r3Dot( plane2.normal, n );
				if ( separation > 0.0f || cosAngle > cos5Deg )
				{
					flags2 |= r3_concaveEdge1;
				}
				if ( separation < 0.0f || cosAngle > cos5Deg )
				{
					flags2 |= r3_inverseConcaveEdge1;
				}
			}

			R3_ASSERT( 0 <= flags1 && flags1 <= UINT8_MAX );
			R3_ASSERT( 0 <= flags2 && flags2 <= UINT8_MAX );

			flags[triangleIndex1] = (uint8_t)flags1;
			flags[triangleIndex2] = (uint8_t)flags2;
		}
	}

	R3_ASSERT( triangleIndex == triangleCount );

	r3Free( decompressedHeights, heightCount * sizeof( float ) );

	hf->hash = 0;
	hf->hash = r3Hash64NonZero( (const uint8_t*)hf, hf->byteCount );

	return hf;
}

_Static_assert( r3_concaveEdge3 == 4 * r3_concaveEdge1, "bit math" );
_Static_assert( r3_inverseConcaveEdge3 == 4 * r3_inverseConcaveEdge1, "bit math" );

// Decode the four corner vertices of a height field cell into local space.
// Output order matches the index naming used throughout this file:
// corners[0] = (column, row), corners[1] = (column + 1, row),
// corners[2] = (column, row + 1), corners[3] = (column + 1, row + 1).
static inline void r3GetHeightFieldCellCorners( const r3HeightFieldData* hf, int row, int column, r3Vec3 corners[4] )
{
	R3_ASSERT( 0 <= row && row < hf->rowCount - 1 && 0 <= column && column < hf->columnCount - 1 );

	int columnCount = hf->columnCount;
	int index11 = row * columnCount + column;
	int index12 = index11 + 1;
	int index21 = ( row + 1 ) * columnCount + column;
	int index22 = index21 + 1;

	float minHeight = hf->minHeight;
	float heightScale = hf->heightScale;
	const uint16_t* heights = r3GetHeightFieldCompressedHeights( hf );

	float height11 = minHeight + heightScale * heights[index11];
	float height12 = minHeight + heightScale * heights[index12];
	float height21 = minHeight + heightScale * heights[index21];
	float height22 = minHeight + heightScale * heights[index22];

	float x1 = (float)( column );
	float x2 = (float)( column + 1 );
	float z1 = (float)( row );
	float z2 = (float)( row + 1 );

	r3Vec3 scale = hf->scale;
	corners[0] = r3Mul( scale, (r3Vec3){ x1, height11, z1 } );
	corners[1] = r3Mul( scale, (r3Vec3){ x2, height12, z1 } );
	corners[2] = r3Mul( scale, (r3Vec3){ x1, height21, z2 } );
	corners[3] = r3Mul( scale, (r3Vec3){ x2, height22, z2 } );
}

r3Triangle r3GetHeightFieldTriangle( const r3HeightFieldData* heightField, int triangleIndex )
{
	R3_ASSERT( 0 <= triangleIndex );
	R3_ASSERT( triangleIndex < 2 * ( heightField->columnCount - 1 ) * ( heightField->rowCount - 1 ) );

	r3Triangle triangle;
	triangle.flags = r3GetHeightFieldFlags( heightField )[triangleIndex];

	int columnCount = heightField->columnCount;
	int quadIndex = triangleIndex >> 1;
	int row = quadIndex / ( columnCount - 1 );
	int column = quadIndex - row * ( columnCount - 1 );

	int index11 = row * columnCount + column;
	int index12 = index11 + 1;
	int index21 = ( row + 1 ) * columnCount + column;
	int index22 = index21 + 1;

	int cellIndex = row * ( columnCount - 1 ) + column;

	R3_ASSERT( quadIndex == cellIndex );
	R3_ASSERT( r3GetHeightFieldMaterialIndices( heightField )[cellIndex] != R3_HEIGHT_FIELD_HOLE );
	R3_UNUSED( cellIndex );

	r3Vec3 corners[4];
	r3GetHeightFieldCellCorners( heightField, row, column, corners );

	if ( ( triangleIndex & 1 ) == 0 )
	{
		triangle.vertices[0] = corners[0];
		triangle.vertices[1] = corners[2];
		triangle.vertices[2] = corners[1];
		triangle.i1 = index11;
		triangle.i2 = index21;
		triangle.i3 = index12;
	}
	else
	{
		triangle.vertices[0] = corners[3];
		triangle.vertices[1] = corners[1];
		triangle.vertices[2] = corners[2];
		triangle.i1 = index22;
		triangle.i2 = index12;
		triangle.i3 = index21;
	}

	if ( heightField->clockwise )
	{
		R3_SWAP( triangle.vertices[1], triangle.vertices[2] );
		R3_SWAP( triangle.i2, triangle.i3 );

		// Reversing winding swaps edge1 and edge3; edge2 (the diagonal) is preserved.
		int flags = triangle.flags;
		int edge1Bits = flags & ( r3_concaveEdge1 | r3_inverseConcaveEdge1 );
		int edge3Bits = flags & ( r3_concaveEdge3 | r3_inverseConcaveEdge3 );
		flags &= ~( r3_concaveEdge1 | r3_concaveEdge3 | r3_inverseConcaveEdge1 | r3_inverseConcaveEdge3 );
		flags |= edge1Bits << 2;
		flags |= edge3Bits >> 2;
		triangle.flags = flags;
	}

	return triangle;
}

int r3GetHeightFieldMaterial( const r3HeightFieldData* heightField, int triangleIndex )
{
	R3_ASSERT( 0 <= triangleIndex );
	R3_ASSERT( triangleIndex < 2 * ( heightField->columnCount - 1 ) * ( heightField->rowCount - 1 ) );

	int cellIndex = triangleIndex >> 1;
	return r3GetHeightFieldMaterialIndices( heightField )[cellIndex];
}

r3AABB r3ComputeHeightFieldAABB( const r3HeightFieldData* shape, r3Transform transform )
{
	return r3AABB_Transform( transform, shape->aabb );
}

r3CastOutput r3RayCastHeightField( const r3HeightFieldData* heightField, const r3RayCastInput* input )
{
	r3ShapeCastInput shapeCastInput = { 0 };
	shapeCastInput.proxy = (r3ShapeProxy){ &input->origin, 1, 0.0f };
	shapeCastInput.translation = input->translation;
	shapeCastInput.maxFraction = input->maxFraction;

	return r3ShapeCastHeightField( heightField, &shapeCastInput );
}

// todo advance cast to the grid border immediately if it starts outside the row/column range
// todo terminate the cast immediately if it leaves the row/column range
r3CastOutput r3ShapeCastHeightField( const r3HeightFieldData* heightField, const r3ShapeCastInput* input )
{
	r3AABB shapeBounds = r3MakeAABB( input->proxy.points, input->proxy.count, input->proxy.radius );
	r3Vec3 shapeTranslation = input->translation;
	r3Vec3 scale = heightField->scale;

	// The shape start is the center of the proxy.
	r3Vec3 shapeStart = r3AABB_Center( shapeBounds );
	r3Vec3 shapeDelta = r3MulSV( input->maxFraction, shapeTranslation );
	r3Vec3 shapeEnd = r3Add( shapeStart, shapeDelta );

	r3CastOutput result = { 0 };

	r3Vec3 shapeExtents = r3AABB_Extents( shapeBounds );
	r3Vec3 margin = { R3_MAX_AABB_MARGIN, R3_MAX_AABB_MARGIN, R3_MAX_AABB_MARGIN };
	r3AABB combinedBounds = { r3Sub( r3Sub( heightField->aabb.lowerBound, shapeExtents ), margin ),
							  r3Add( r3Add( heightField->aabb.upperBound, shapeExtents ), margin ) };

	float minFraction, maxFraction;
	bool intersects = r3RayCastAABB( combinedBounds, shapeStart, shapeEnd, &minFraction, &maxFraction );
	if ( intersects == false )
	{
		return result;
	}

	// These are for walking the grid, not the triangle cast.
	// The triangle cast uses the unclamped ray and fraction.
	r3Vec3 clampedStart = r3MulAdd( shapeStart, minFraction, shapeDelta );
	r3Vec3 clampedDelta = r3MulSV( maxFraction - minFraction, shapeDelta );
	r3Vec3 clampedEnd = r3Add( clampedStart, clampedDelta );

	// Preserve the un-shifted center sweep. clampedStart/clampedEnd get pushed out to the
	// leading box corner below to drive the grid DDA, but the swept-volume AABB used to
	// cull cells must stay centered on the actual shape path.
	r3Vec3 centerStart = clampedStart;
	r3Vec3 centerEnd = clampedEnd;

	// The grid traversal starts from the leading shape bounds corner
	float signX, signZ;
	if ( shapeTranslation.x >= 0.0f )
	{
		clampedStart.x += shapeExtents.x;
		signX = 1.0f;
	}
	else
	{
		clampedStart.x -= shapeExtents.x;
		signX = -1.0f;
	}

	if ( shapeTranslation.z >= 0.0f )
	{
		clampedStart.z += shapeExtents.z;
		signZ = 1.0f;
	}
	else
	{
		clampedStart.z -= shapeExtents.z;
		signZ = -1.0f;
	}

	// Shift the end as well
	clampedEnd = r3Add( clampedStart, clampedDelta );

	// Row and column range for the shape cast
	int columnStart = (int)floorf( clampedStart.x / scale.x );
	int columnEnd = (int)floorf( clampedEnd.x / scale.x );
	int rowStart = (int)floorf( clampedStart.z / scale.z );
	int rowEnd = (int)floorf( clampedEnd.z / scale.z );

	r3Vec3 absClampedDelta = r3Abs( clampedDelta );

	// Precompute increments for row and column traversal.
	// The ray can be slightly tilted yet remain within a single row or column
	// once rasterized.
	float deltaAlphaX;
	float nextFractionX;
	int deltaColumn;

	if ( columnStart < columnEnd )
	{
		R3_ASSERT( absClampedDelta.x > 0.0f );

		// Going forward on x columns
		deltaAlphaX = scale.x / absClampedDelta.x;
		nextFractionX = ( scale.x * ( columnStart + 1 ) - clampedStart.x ) / absClampedDelta.x;
		deltaColumn = 1;
	}
	else if ( columnEnd < columnStart )
	{
		R3_ASSERT( absClampedDelta.x > 0.0f );

		// Going backwards on x columns
		deltaAlphaX = scale.x / absClampedDelta.x;
		nextFractionX = ( clampedStart.x - scale.x * columnStart ) / absClampedDelta.x;
		deltaColumn = -1;
	}
	else
	{
		// Cast stays in a single column
		deltaAlphaX = 0.0f;
		nextFractionX = FLT_MAX;
		deltaColumn = 0;
	}

	float deltaAlphaZ;
	float nextFractionZ;
	int deltaRow;

	if ( rowStart < rowEnd )
	{
		R3_ASSERT( absClampedDelta.z > 0.0f );

		// Going forward on z rows
		deltaAlphaZ = scale.z / absClampedDelta.z;
		nextFractionZ = ( scale.z * ( rowStart + 1 ) - clampedStart.z ) / absClampedDelta.z;
		deltaRow = 1;
	}
	else if ( rowEnd < rowStart )
	{
		R3_ASSERT( absClampedDelta.z > 0.0f );

		// Going backwards on z rows
		deltaAlphaZ = scale.z / absClampedDelta.z;
		nextFractionZ = ( clampedStart.z - scale.z * rowStart ) / absClampedDelta.z;
		deltaRow = -1;
	}
	else
	{
		// Cast stays in a single row
		deltaAlphaZ = 0.0f;
		nextFractionZ = FLT_MAX;
		deltaRow = 0;
	}

	// Column and row range for 2D projected initial shape bounds
	int boxColumnHead = columnStart;
	int boxRowHead = rowStart;

	int boxColumnTail = (int)floorf( ( clampedStart.x - 2.0f * signX * shapeExtents.x ) / scale.x );
	int boxRowTail = (int)floorf( ( clampedStart.z - 2.0f * signZ * shapeExtents.z ) / scale.z );

	float bestFraction = input->maxFraction;

	// nextFractionX / nextFractionZ advance in units of the clamped sweep
	// [minFraction, maxFraction], but bestFraction is a fraction of the full input
	// translation. Precompute the affine map from clamped space to input space so
	// the loop termination test compares like with like. Otherwise it can exit
	// early and miss a closer hit in a later cell.
	float gridFractionScale = input->maxFraction * ( maxFraction - minFraction );
	float gridFractionOffset = input->maxFraction * minFraction;

	int rowCount = heightField->rowCount;
	int columnCount = heightField->columnCount;
	int cellCount = ( heightField->rowCount - 1 ) * ( heightField->columnCount - 1 );
	R3_UNUSED( cellCount );

	r3ShapeCastPairInput pairInput = { 0 };
	pairInput.proxyB = input->proxy;
	pairInput.transform = r3Transform_identity;
	pairInput.translationB = input->translation;
	pairInput.canEncroach = input->canEncroach;

	r3AABB castBounds;
	castBounds.lowerBound = r3Sub( r3Min( centerStart, centerEnd ), shapeExtents );
	castBounds.upperBound = r3Add( r3Max( centerStart, centerEnd ), shapeExtents );

	// The ray origin is the center of the shape.
	r3V32 rayOrigin = r3LoadV( &shapeStart.x );
	r3V32 rayTranslation = r3LoadV( &shapeTranslation.x );

	bool clockwise = heightField->clockwise;

	while ( true )
	{
		int column1, column2;
		if ( boxColumnTail < boxColumnHead )
		{
			column1 = boxColumnTail;
			column2 = boxColumnHead;
		}
		else
		{
			column1 = boxColumnHead;
			column2 = boxColumnTail;
		}

		int row1, row2;
		if ( boxRowTail < boxRowHead )
		{
			row1 = boxRowTail;
			row2 = boxRowHead;
		}
		else
		{
			row1 = boxRowHead;
			row2 = boxRowTail;
		}

		for ( int row = row1; row <= row2; ++row )
		{
			if ( row < 0 || rowCount - 1 <= row )
			{
				continue;
			}

			for ( int column = column1; column <= column2; ++column )
			{
				if ( column < 0 || columnCount - 1 <= column )
				{
					continue;
				}

				int cellIndex = row * ( columnCount - 1 ) + column;
				R3_ASSERT( cellIndex < cellCount );

				uint8_t materialIndex = r3GetHeightFieldMaterialIndices( heightField )[cellIndex];
				if ( materialIndex == R3_HEIGHT_FIELD_HOLE )
				{
					continue;
				}

				r3Vec3 corners[4];
				r3GetHeightFieldCellCorners( heightField, row, column, corners );
				r3Vec3 point11 = corners[0];
				r3Vec3 point12 = corners[1];
				r3Vec3 point21 = corners[2];
				r3Vec3 point22 = corners[3];

				if ( clockwise )
				{
					R3_SWAP( point12, point21 );
				}

				// I know the min/max x and z values, but not the min/max heights.
				r3AABB bounds;
				bounds.lowerBound = r3Min( r3Min( point11, point12 ), r3Min( point21, point22 ) );
				bounds.upperBound = r3Max( r3Max( point11, point12 ), r3Max( point21, point22 ) );

				if ( r3AABB_Overlaps( castBounds, bounds ) == false )
				{
					continue;
				}

				int quadIndex = row * ( columnCount - 1 ) + column;
				int triangleIndex1 = 2 * quadIndex;
				int triangleIndex2 = triangleIndex1 + 1;

				if ( input->proxy.count == 1 && input->proxy.radius == 0.0f )
				{
					// Ray cast
					{
						r3V32 vertex1 = r3LoadV( &point11.x );
						r3V32 vertex2 = r3LoadV( &point21.x );
						r3V32 vertex3 = r3LoadV( &point12.x );

						float alpha = r3IntersectRayTriangle( rayOrigin, rayTranslation, vertex1, vertex2, vertex3 );
						R3_ASSERT( 0 <= alpha && alpha <= 1.0f );

						if ( alpha < bestFraction )
						{
							r3Vec3 edge1 = r3Sub( point21, point11 );
							r3Vec3 edge2 = r3Sub( point12, point11 );
							r3Vec3 normal = r3Cross( edge1, edge2 );

							result.point = r3MulAdd( shapeStart, alpha, shapeTranslation );
							result.normal = r3Normalize( normal );
							result.fraction = alpha;
							result.triangleIndex = triangleIndex1;
							result.materialIndex = materialIndex;
							result.hit = true;
							bestFraction = alpha;
						}
					}

					{
						r3V32 vertex1 = r3LoadV( &point22.x );
						r3V32 vertex2 = r3LoadV( &point12.x );
						r3V32 vertex3 = r3LoadV( &point21.x );

						float alpha = r3IntersectRayTriangle( rayOrigin, rayTranslation, vertex1, vertex2, vertex3 );
						R3_ASSERT( 0 <= alpha && alpha <= 1.0f );

						if ( alpha < bestFraction )
						{
							r3Vec3 edge1 = r3Sub( point22, point21 );
							r3Vec3 edge2 = r3Sub( point12, point21 );
							r3Vec3 normal = r3Cross( edge1, edge2 );

							result.point = r3MulAdd( shapeStart, alpha, shapeTranslation );
							result.normal = r3Normalize( normal );
							result.fraction = alpha;
							result.triangleIndex = triangleIndex2;
							result.materialIndex = materialIndex;
							result.hit = true;
							bestFraction = alpha;
						}
					}
				}
				else
				{
					// Shape cast
					{
						// shapeStart is the center of the proxy.
						float signedVolume = r3SignedVolume( point11, point21, point12, shapeStart );

						if ( signedVolume >= 0.0f )
						{
							// Shift origin to first vertex
							r3Vec3 origin = point11;
							r3Vec3 triangleVertices[] = { r3Vec3_zero, r3Sub( point21, origin ), r3Sub( point12, origin ) };
							pairInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };
							pairInput.maxFraction = bestFraction;
							pairInput.transform.p = r3Neg( origin );

							r3CastOutput pairOutput = r3ShapeCast( &pairInput );

							if ( pairOutput.hit )
							{
								bestFraction = pairOutput.fraction;
								result = pairOutput;
								result.point = r3Add( result.point, origin );
								result.triangleIndex = triangleIndex1;
								result.materialIndex = materialIndex;
							}
						}
					}

					{
						// shapeStart is the center of the proxy.
						float signedVolume = r3SignedVolume( point21, point22, point12, shapeStart );

						if ( signedVolume >= 0.0f )
						{
							// Shift origin to first vertex
							r3Vec3 origin = point21;
							r3Vec3 triangleVertices[] = { r3Vec3_zero, r3Sub( point22, origin ), r3Sub( point12, origin ) };
							pairInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };
							pairInput.maxFraction = bestFraction;
							pairInput.transform.p = r3Neg( origin );

							r3CastOutput pairOutput = r3ShapeCast( &pairInput );

							if ( pairOutput.hit )
							{
								bestFraction = pairOutput.fraction;
								result = pairOutput;
								result.point = r3Add( result.point, origin );
								result.triangleIndex = triangleIndex2;
								result.materialIndex = materialIndex;
							}
						}
					}
				}
			}
		}

		// These fractions always increase to guarantee the loop eventually exits.
		// Map them from clamped-sweep space into input-translation space before
		// comparing against bestFraction.
		float inputFractionX = nextFractionX == FLT_MAX ? FLT_MAX : gridFractionOffset + nextFractionX * gridFractionScale;
		float inputFractionZ = nextFractionZ == FLT_MAX ? FLT_MAX : gridFractionOffset + nextFractionZ * gridFractionScale;
		if ( inputFractionX > bestFraction && inputFractionZ > bestFraction )
		{
			break;
		}

		// Advance the cast to the next column or row
		if ( nextFractionX <= nextFractionZ )
		{
			if ( boxColumnHead == columnEnd )
			{
				// Hit the end already
				break;
			}

			// Advance to next column
			boxColumnHead += deltaColumn;

			// Build a single column to cast
			boxColumnTail = boxColumnHead;

			if ( shapeExtents.z == 0.0f )
			{
				// Single row
				boxRowTail = boxRowHead;
			}
			else
			{
				// Rasterize shape row
				float rowIntercept = clampedStart.z + nextFractionX * clampedDelta.z;
				boxRowTail = (int)floorf( ( rowIntercept - 2.0f * signZ * shapeExtents.z ) / scale.z );
			}

			nextFractionX += deltaAlphaX;
		}
		else
		{
			if ( boxRowHead == rowEnd )
			{
				// Hit the end already
				break;
			}

			// Advance to next row
			boxRowHead += deltaRow;

			// Build a single row to cast
			boxRowTail = boxRowHead;

			if ( shapeExtents.x == 0.0f )
			{
				// Single column
				boxColumnTail = boxColumnHead;
			}
			else
			{
				// Rasterize shape column
				float columnIntercept = clampedStart.x + nextFractionZ * clampedDelta.x;
				boxColumnTail = (int)floorf( ( columnIntercept - 2.0f * signX * shapeExtents.x ) / scale.x );
			}

			nextFractionZ += deltaAlphaZ;
		}
	}

	return result;
}

bool r3OverlapHeightField( const r3HeightFieldData* shape, r3Transform shapeTransform, const r3ShapeProxy* proxy )
{
	r3Vec3 buffer[R3_MAX_SHAPE_CAST_POINTS];
	r3ShapeProxy localProxy = r3MakeLocalProxy( proxy, shapeTransform, buffer );
	r3AABB aabb = r3ComputeProxyAABB( &localProxy );

	r3Vec3 scale = shape->scale;
	int minRow = (int)floorf( aabb.lowerBound.z / scale.z );
	int maxRow = (int)floorf( aabb.upperBound.z / scale.z );
	int minCol = (int)floorf( aabb.lowerBound.x / scale.x );
	int maxCol = (int)floorf( aabb.upperBound.x / scale.x );

	r3V32 boundsMin = r3LoadV( &aabb.lowerBound.x );
	r3V32 boundsMax = r3LoadV( &aabb.upperBound.x );
	r3V32 boundsCenter = r3MulV( r3_halfV, r3AddV( boundsMin, boundsMax ) );
	r3V32 boundsExtent = r3SubV( boundsMax, boundsCenter );

	r3DistanceInput input;
	input.proxyB = localProxy;
	input.transform = r3Transform_identity;
	input.useRadii = true;

	r3SimplexCache cache = { 0 };

	// Outer loop on rows and inner loop on columns so that triangle indices increase monotonically.
	for ( int row = minRow; row <= maxRow; ++row )
	{
		if ( row < 0 || shape->rowCount - 1 <= row )
		{
			continue;
		}

		for ( int column = minCol; column <= maxCol; ++column )
		{
			if ( column < 0 || shape->columnCount - 1 <= column )
			{
				continue;
			}

			int cellIndex = row * ( shape->columnCount - 1 ) + column;
			R3_ASSERT( cellIndex < ( shape->rowCount - 1 ) * ( shape->columnCount - 1 ) );
			uint8_t material = r3GetHeightFieldMaterialIndices( shape )[cellIndex];
			if ( material == R3_HEIGHT_FIELD_HOLE )
			{
				continue;
			}

			r3Vec3 corners[4];
			r3GetHeightFieldCellCorners( shape, row, column, corners );
			r3Vec3 point11 = corners[0];
			r3Vec3 point12 = corners[1];
			r3Vec3 point21 = corners[2];
			r3Vec3 point22 = corners[3];

			r3V32 v11 = r3LoadV( &point11.x );
			r3V32 v12 = r3LoadV( &point12.x );
			r3V32 v21 = r3LoadV( &point21.x );
			r3V32 v22 = r3LoadV( &point22.x );

			if ( r3TestBoundsTriangleOverlap( boundsCenter, boundsExtent, v11, v21, v12 ) )
			{
				r3Vec3 triangleVertices[] = { point11, point21, point12 };
				input.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

				// reset the cache
				cache.count = 0;

				// get distance between triangle and query shape
				r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

				float tolerance = 0.1f * R3_LINEAR_SLOP;
				if ( output.distance < tolerance )
				{
					// overlap detected
					return true;
				}
			}

			if ( r3TestBoundsTriangleOverlap( boundsCenter, boundsExtent, v21, v22, v12 ) )
			{
				r3Vec3 triangleVertices[] = { point22, point12, point21 };
				input.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

				// reset the cache
				cache.count = 0;

				// get distance between triangle and query shape
				r3DistanceOutput output = r3ShapeDistance( &input, &cache, NULL, 0 );

				float tolerance = 0.1f * R3_LINEAR_SLOP;
				if ( output.distance < tolerance )
				{
					// overlap detected
					return true;
				}
			}
		}
	}

	return false;
}

void r3QueryHeightField( const r3HeightFieldData* heightField, r3AABB bounds, r3MeshQueryFcn* fcn, void* context )
{
	r3Vec3 scale = heightField->scale;

	int minRow = (int)floorf( bounds.lowerBound.z / scale.z );
	int maxRow = (int)floorf( bounds.upperBound.z / scale.z );
	int minCol = (int)floorf( bounds.lowerBound.x / scale.x );
	int maxCol = (int)floorf( bounds.upperBound.x / scale.x );

	// Outer loop on rows and inner loop on columns so that triangle indices
	// increase monotonically.
	for ( int row = minRow; row <= maxRow; ++row )
	{
		if ( row < 0 || heightField->rowCount - 1 <= row )
		{
			continue;
		}

		for ( int column = minCol; column <= maxCol; ++column )
		{
			if ( column < 0 || heightField->columnCount - 1 <= column )
			{
				continue;
			}

			int cellIndex = row * ( heightField->columnCount - 1 ) + column;
			R3_ASSERT( cellIndex < ( heightField->rowCount - 1 ) * ( heightField->columnCount - 1 ) );
			uint8_t material = r3GetHeightFieldMaterialIndices( heightField )[cellIndex];
			if ( material == R3_HEIGHT_FIELD_HOLE )
			{
				continue;
			}

			r3Vec3 corners[4];
			r3GetHeightFieldCellCorners( heightField, row, column, corners );
			r3Vec3 point11 = corners[0];
			r3Vec3 point12 = corners[1];
			r3Vec3 point21 = corners[2];
			r3Vec3 point22 = corners[3];

			// I know the min/max x and z values, but not the min/max heights.
			// This could be done with no branching in SIMD.
			r3AABB cellBound;
			cellBound.lowerBound = r3Min( r3Min( point11, point12 ), r3Min( point21, point22 ) );
			cellBound.upperBound = r3Max( r3Max( point11, point12 ), r3Max( point21, point22 ) );

			if ( r3AABB_Overlaps( bounds, cellBound ) )
			{
				int quadIndex = row * ( heightField->columnCount - 1 ) + column;
				int triangleIndex = 2 * quadIndex;

				if ( heightField->clockwise )
				{
					fcn( point11, point12, point21, triangleIndex, context );
					fcn( point22, point21, point12, triangleIndex + 1, context );
				}
				else
				{
					fcn( point11, point21, point12, triangleIndex, context );
					fcn( point22, point12, point21, triangleIndex + 1, context );
				}
			}
		}
	}
}

int r3CollideMoverAndHeightField( r3PlaneResult* planes, int capacity, const r3HeightFieldData* shape, const r3Capsule* mover )
{
	r3DistanceInput distanceInput = { 0 };
	distanceInput.proxyB = (r3ShapeProxy){ &mover->center1, 2, 0.0f };
	distanceInput.transform = r3Transform_identity;
	distanceInput.useRadii = false;

	r3SimplexCache cache = { 0 };

	float radius = mover->radius;
	r3Vec3 center = r3Lerp( mover->center1, mover->center2, 0.5f );
	r3V32 center1 = r3LoadV( &mover->center1.x );
	r3V32 center2 = r3LoadV( &mover->center2.x );
	r3V32 r = r3SplatV( radius );
	r3V32 boundsMin = r3SubV( r3MinV( center1, center2 ), r );
	r3V32 boundsMax = r3AddV( r3MaxV( center1, center2 ), r );
	r3V32 boundsCenter = r3MulV( r3_halfV, r3AddV( boundsMin, boundsMax ) );
	r3V32 boundsExtent = r3SubV( boundsMax, boundsCenter );

	float localMinX = r3GetXV( boundsMin );
	float localMinZ = r3GetZV( boundsMin );
	float localMaxX = r3GetXV( boundsMax );
	float localMaxZ = r3GetZV( boundsMax );

	r3Vec3 scale = shape->scale;
	int minRow = (int)floorf( localMinZ / scale.z );
	int maxRow = (int)floorf( localMaxZ / scale.z );
	int minCol = (int)floorf( localMinX / scale.x );
	int maxCol = (int)floorf( localMaxX / scale.x );

	bool clockWise = shape->clockwise;

	int planeCount = 0;

	// Outer loop on rows and inner loop on columns so that triangle indices
	// increase monotonically.
	for ( int row = minRow; row <= maxRow; ++row )
	{
		if ( row < 0 || shape->rowCount - 1 <= row )
		{
			continue;
		}

		for ( int column = minCol; column <= maxCol; ++column )
		{
			if ( column < 0 || shape->columnCount - 1 <= column )
			{
				continue;
			}

			int cellIndex = row * ( shape->columnCount - 1 ) + column;
			R3_ASSERT( cellIndex < ( shape->rowCount - 1 ) * ( shape->columnCount - 1 ) );
			uint8_t material = r3GetHeightFieldMaterialIndices( shape )[cellIndex];
			if ( material == R3_HEIGHT_FIELD_HOLE )
			{
				continue;
			}

			r3Vec3 corners[4];
			r3GetHeightFieldCellCorners( shape, row, column, corners );
			r3Vec3 point11 = corners[0];
			r3Vec3 point12 = corners[1];
			r3Vec3 point21 = corners[2];
			r3Vec3 point22 = corners[3];

			if ( clockWise )
			{
				R3_SWAP( point12, point21 );
			}

			r3V32 v11 = r3LoadV( &point11.x );
			r3V32 v12 = r3LoadV( &point12.x );
			r3V32 v21 = r3LoadV( &point21.x );
			r3V32 v22 = r3LoadV( &point22.x );

			bool overlap1 = r3TestBoundsTriangleOverlap( boundsCenter, boundsExtent, v11, v21, v12 );
			if ( overlap1 )
			{
				float signedVolume = r3SignedVolume( point11, point21, point12, center );

				// Front side?
				if ( signedVolume >= 0.0f )
				{
					r3Vec3 triangleVertices[] = { point11, point21, point12 };
					distanceInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

					// reset the cache
					cache.count = 0;

					// get distance between triangle and mover
					r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );

					if ( distanceOutput.distance == 0.0f )
					{
						// deep overlap
					}
					else if ( distanceOutput.distance <= mover->radius )
					{
						int triangleIndex = 2 * cellIndex;
						r3Plane plane = { distanceOutput.normal, mover->radius - distanceOutput.distance };
						planes[planeCount] = (r3PlaneResult){ plane, distanceOutput.pointA, triangleIndex, 0, material };
						planeCount += 1;

						if ( planeCount == capacity )
						{
							return planeCount;
						}
					}
				}
			}

			bool overlap2 = r3TestBoundsTriangleOverlap( boundsCenter, boundsExtent, v21, v22, v12 );
			if ( overlap2 )
			{
				float signedVolume = r3SignedVolume( point22, point12, point21, center );

				// Front side?
				if ( signedVolume >= 0.0f )
				{
					r3Vec3 triangleVertices[] = { point22, point12, point21 };
					distanceInput.proxyA = (r3ShapeProxy){ triangleVertices, 3, 0.0f };

					// reset the cache
					cache.count = 0;

					// get distance between triangle and mover
					r3DistanceOutput distanceOutput = r3ShapeDistance( &distanceInput, &cache, NULL, 0 );

					if ( distanceOutput.distance == 0.0f )
					{
						// deep overlap
					}
					else if ( distanceOutput.distance <= mover->radius )
					{
						int triangleIndex = 2 * cellIndex + 1;
						r3Plane plane = { distanceOutput.normal, mover->radius - distanceOutput.distance };
						planes[planeCount] = (r3PlaneResult){ plane, distanceOutput.pointA, triangleIndex, 0, material };
						planeCount += 1;

						if ( planeCount == capacity )
						{
							return planeCount;
						}
					}
				}
			}
		}
	}

	return planeCount;
}

r3HeightFieldData* r3CreateGrid( int rowCount, int columnCount, r3Vec3 scale, bool makeHoles )
{
	int heightCount = rowCount * columnCount;
	float* heights = (float*)r3Alloc( heightCount * sizeof( float ) );

	for ( int i = 0; i < rowCount; ++i )
	{
		for ( int j = 0; j < columnCount; ++j )
		{
			int k = i * columnCount + j;
			heights[k] = 0.0f;
		}
	}

	int cellCount = ( rowCount - 1 ) * ( columnCount - 1 );
	uint8_t* materialIndices = (uint8_t*)r3Alloc( cellCount * sizeof( uint8_t ) );

	for ( int i = 0; i < rowCount - 1; ++i )
	{
		for ( int j = 0; j < columnCount - 1; ++j )
		{
			int k = i * ( columnCount - 1 ) + j;

			if ( makeHoles && k > 0 && k % 16 == 0 )
			{
				materialIndices[k] = R3_HEIGHT_FIELD_HOLE;
			}
			else
			{
				materialIndices[k] = 0;
			}
		}
	}

	r3HeightFieldDef data = { 0 };
	data.heights = heights;
	data.materialIndices = materialIndices;
	data.scale = scale;
	data.countX = columnCount;
	data.countZ = rowCount;
	data.globalMinimumHeight = -256.0f;
	data.globalMaximumHeight = 256.0f;
	data.clockwiseWinding = false;

	r3HeightFieldData* heightField = r3CreateHeightField( &data );

	r3Free( heights, heightCount * sizeof( float ) );
	r3Free( materialIndices, cellCount * sizeof( uint8_t ) );

	return heightField;
}

r3HeightFieldData* r3CreateWave( int rowCount, int columnCount, r3Vec3 scale, float rowFrequency, float columnFrequency,
								 bool makeHoles )
{
	int heightCount = rowCount * columnCount;
	float* heights = (float*)r3Alloc( heightCount * sizeof( float ) );

	float omegaZ = 2.0f * R3_PI * rowFrequency;
	float omegaX = 2.0f * R3_PI * columnFrequency;

	r3CosSin cs = { 0 };

	for ( int i = 0; i < rowCount; ++i )
	{
		cs = r3ComputeCosSin( omegaZ * i );
		float rowHeight = cs.sine;

		for ( int j = 0; j < columnCount; ++j )
		{
			int k = i * columnCount + j;
			cs = r3ComputeCosSin( omegaX * j );
			float columnHeight = cs.sine;
			heights[k] = rowHeight * columnHeight;
		}
	}

	int cellCount = ( rowCount - 1 ) * ( columnCount - 1 );
	uint8_t* materialIndices = (uint8_t*)r3Alloc( cellCount * sizeof( uint8_t ) );

	for ( int i = 0; i < rowCount - 1; ++i )
	{
		for ( int j = 0; j < columnCount - 1; ++j )
		{
			int k = i * ( columnCount - 1 ) + j;

			if ( makeHoles && k > 0 && k % 16 == 0 )
			{
				materialIndices[k] = R3_HEIGHT_FIELD_HOLE;
			}
			else
			{
				materialIndices[k] = 0;
			}
		}
	}

	r3HeightFieldDef data = { 0 };
	data.heights = heights;
	data.materialIndices = materialIndices;
	data.scale = scale;
	data.countX = columnCount;
	data.countZ = rowCount;
	data.globalMinimumHeight = -256.0f;
	data.globalMaximumHeight = 256.0f;
	data.clockwiseWinding = false;

	r3HeightFieldData* heightField = r3CreateHeightField( &data );

	r3Free( heights, heightCount * sizeof( float ) );
	r3Free( materialIndices, cellCount * sizeof( uint8_t ) );

	return heightField;
}

void r3DestroyHeightField( r3HeightFieldData* heightField )
{
	r3Free( heightField, heightField->byteCount );
}

void r3DumpHeightData( const r3HeightFieldDef* data, const char* fileName )
{
	FILE* file = NULL;

#if defined( _MSC_VER )
	errno_t e = fopen_s( &file, fileName, "w" );
	if ( e != 0 )
	{
		return;
	}
#else
	file = fopen( fileName, "w" );
	if ( file == NULL )
	{
		return;
	}
#endif

	fprintf( file, "%d %d\n", data->countX, data->countZ );
	fprintf( file, "%.9f %.9f %.9f\n", data->scale.x, data->scale.y, data->scale.z );
	fprintf( file, "%.9f %.9f\n", data->globalMinimumHeight, data->globalMaximumHeight );
	fprintf( file, "%d\n", data->clockwiseWinding );

	int heightCount = data->countX * data->countZ;
	for ( int i = 0; i < heightCount; ++i )
	{
		fprintf( file, "%.9f\n", data->heights[i] );
	}

	int materialCount = ( data->countX - 1 ) * ( data->countZ - 1 );
	for ( int i = 0; i < materialCount; ++i )
	{
		fprintf( file, "%d\n", data->materialIndices[i] );
	}

	fclose( file );
}

#if defined( _MSC_VER )
#define R3_FILE_SCAN fscanf_s
#else
#define R3_FILE_SCAN fscanf
#endif

r3HeightFieldData* r3LoadHeightField( const char* fileName )
{
	FILE* file = NULL;

#if defined( _MSC_VER )
	errno_t e = fopen_s( &file, fileName, "r" );
	if ( e != 0 )
	{
		return NULL;
	}
#else
	file = fopen( fileName, "r" );
	if ( file == NULL )
	{
		return NULL;
	}
#endif

	r3HeightFieldDef data = { 0 };

	// Read dimensions
	if ( R3_FILE_SCAN( file, "%d %d", &data.countX, &data.countZ ) != 2 )
	{
		fclose( file );
		return NULL;
	}

	// Read scale
	if ( R3_FILE_SCAN( file, "%f %f %f", &data.scale.x, &data.scale.y, &data.scale.z ) != 3 )
	{
		fclose( file );
		return NULL;
	}

	// Read global height bounds
	if ( R3_FILE_SCAN( file, "%f %f", &data.globalMinimumHeight, &data.globalMaximumHeight ) != 2 )
	{
		fclose( file );
		return NULL;
	}

	// Read clockwise winding
	int clockwise;
	if ( R3_FILE_SCAN( file, "%d", &clockwise ) != 1 )
	{
		fclose( file );
		return NULL;
	}
	data.clockwiseWinding = clockwise != 0;

	// Allocate and read height data
	int heightCount = data.countX * data.countZ;
	data.heights = (float*)r3Alloc( heightCount * sizeof( float ) );

	for ( int i = 0; i < heightCount; ++i )
	{
		if ( R3_FILE_SCAN( file, "%f", &data.heights[i] ) != 1 )
		{
			r3Free( data.heights, heightCount * sizeof( float ) );
			fclose( file );
			return NULL;
		}
	}

	// Allocate and read material indices
	int materialCount = ( data.countX - 1 ) * ( data.countZ - 1 );
	data.materialIndices = (uint8_t*)r3Alloc( materialCount * sizeof( uint8_t ) );

	for ( int i = 0; i < materialCount; ++i )
	{
		int materialIndex;
		if ( R3_FILE_SCAN( file, "%d", &materialIndex ) != 1 )
		{
			r3Free( data.heights, heightCount * sizeof( float ) );
			r3Free( data.materialIndices, materialCount * sizeof( uint8_t ) );
			fclose( file );
			return NULL;
		}
		data.materialIndices[i] = (uint8_t)materialIndex;
	}

	fclose( file );

	// Create height field from loaded data
	r3HeightFieldData* heightField = r3CreateHeightField( &data );

	// Clean up temporary allocations
	r3Free( data.heights, heightCount * sizeof( float ) );
	r3Free( data.materialIndices, materialCount * sizeof( uint8_t ) );

	return heightField;
}
