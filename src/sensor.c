// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "sensor.h"

#include "body.h"
#include "contact.h"
#include "ctz.h"
#include "physics_world.h"
#include "relativistic_geometry.h"
#include "shape.h"

#include "rebox3d/collision.h"

// for qsort
#include "parallel_for.h"

#include <stdlib.h>

typedef struct r3SensorQueryContext
{
	r3World* world;
	r3SensorTaskContext* taskContext;
	r3Sensor* sensor;
	r3Shape* sensorShape;
	r3Transform transform;
	const r3BodySim* sensorSim;
	r3LabConvex labSensor;
} r3SensorQueryContext;

static bool r3OverlapSensor( r3Shape* sensorShape, r3Transform sensorTransform, r3Shape* visitorShape,
							 r3Transform visitorTransform )
{
	r3ShapeType type = sensorShape->type;

	r3ShapeProxy proxy = r3MakeShapeProxy( visitorShape );

	// Get the visitor shape in the frame of the sensor
	r3Transform relativeTransform = r3InvMulTransforms( sensorTransform, visitorTransform );

	r3Vec3 localPoints[R3_MAX_SHAPE_CAST_POINTS];
	r3ShapeProxy localProxy;

	localProxy.count = r3MinInt( proxy.count, R3_MAX_SHAPE_CAST_POINTS );
	for ( int i = 0; i < localProxy.count; ++i )
	{
		localPoints[i] = r3TransformPoint( relativeTransform, proxy.points[i] );
	}

	localProxy.points = localPoints;
	localProxy.radius = proxy.radius;

	switch ( type )
	{
		case r3_capsuleShape:
			return r3OverlapCapsule( &sensorShape->capsule, r3Transform_identity, &localProxy );

		case r3_compoundShape:
			return r3OverlapCompound( sensorShape->compound, r3Transform_identity, &localProxy );

		case r3_heightShape:
			return r3OverlapHeightField( sensorShape->heightField, r3Transform_identity, &localProxy );

		case r3_hullShape:
			return r3OverlapHull( sensorShape->hull, r3Transform_identity, &localProxy );

		case r3_meshShape:
			return r3OverlapMesh( &sensorShape->mesh, r3Transform_identity, &localProxy );

		case r3_sphereShape:
			return r3OverlapSphere( &sensorShape->sphere, r3Transform_identity, &localProxy );

		default:
			R3_ASSERT( false );
			return false;
	}
}

// Sensor shapes need to
// - detect begin and end overlap events
// - events must be reported in deterministic order
// - maintain an active list of overlaps for query

// Assumption
// - sensors don't detect shapes on the same body

// Algorithm
// Query all sensors for overlaps
// Check against previous overlaps

// Data structures
// Each sensor has an double buffered array of overlaps
// These overlaps use a shape reference with index and generation

static bool r3SensorQueryCallback( int proxyId, uint64_t userData, void* context )
{
	R3_UNUSED( proxyId );

	int shapeId = (int)userData;

	r3SensorQueryContext* queryContext = (r3SensorQueryContext*)context;
	r3Shape* sensorShape = queryContext->sensorShape;
	int sensorShapeId = sensorShape->id;

	if ( shapeId == sensorShapeId )
	{
		return true;
	}

	r3World* world = queryContext->world;
	r3Shape* otherShape = r3Array_Get( world->shapes, shapeId );

	// Visitors must be convex.
	if ( r3IsConvex( otherShape->type ) == false )
	{
		return true;
	}

	// Are sensor events enabled on the other shape?
	if ( ( otherShape->flags & r3_enableSensorEvents ) == 0 )
	{
		return true;
	}

	// Skip shapes on the same body
	if ( otherShape->bodyId == sensorShape->bodyId )
	{
		return true;
	}

	// Check filter
	if ( r3ShouldShapesCollide( sensorShape->filter, otherShape->filter ) == false )
	{
		return true;
	}

	// Custom user filter
	if ( ( sensorShape->flags & r3_enableCustomFiltering ) || ( otherShape->flags & r3_enableCustomFiltering ) )
	{
		r3CustomFilterFcn* customFilterFcn = queryContext->world->customFilterFcn;
		if ( customFilterFcn != NULL )
		{
			r3ShapeId idA = { sensorShapeId + 1, world->worldId, sensorShape->generation };
			r3ShapeId idB = { shapeId + 1, world->worldId, otherShape->generation };
			bool shouldCollide = customFilterFcn( idA, idB, queryContext->world->customFilterContext );
			if ( shouldCollide == false )
			{
				return true;
			}
		}
	}

	bool overlap;
	if ( queryContext->labSensor.proxy.count > 0 )
	{
		r3Body* visitorBody = world->bodies.data + otherShape->bodyId;
		const r3BodySim* visitorSim = r3GetBodySim( world, visitorBody );
		const r3BodySim* sensorSim = queryContext->sensorSim;
		r3LabConvex visitor =
			r3MakeLabConvex( world, visitorBody, visitorSim, otherShape, visitorSim->transform.q );
		r3Vec3d offset = { (double)visitorSim->center.x - sensorSim->center.x,
						   (double)visitorSim->center.y - sensorSim->center.y,
						   (double)visitorSim->center.z - sensorSim->center.z };
		overlap = r3OverlapLabConvexPair( &queryContext->labSensor, &visitor, offset );
	}
	else if ( world->relativityMode == r3_relativitySpecial && world->contractShapes &&
			  !r3IsConvex( sensorShape->type ) )
	{
		r3Body* visitorBody = world->bodies.data + otherShape->bodyId;
		const r3BodySim* visitorSim = r3GetBodySim( world, visitorBody );
		r3LabConvex visitor =
			r3MakeLabConvex( world, visitorBody, visitorSim, otherShape, visitorSim->transform.q );
		if ( visitor.contraction.inverseGamma != 1.0 )
		{
			r3WorldTransform sensorPose = r3GetBodyTransform( world, sensorShape->bodyId );
			overlap = r3OverlapLabConvexWithSurface( sensorShape, sensorPose, &visitor,
													 visitorSim->center );
		}
		else
		{
			r3Transform visitorTransform =
				r3ToRelativeTransform( visitorSim->transform, r3Pos_zero );
			overlap = r3OverlapSensor( sensorShape, queryContext->transform, otherShape,
									   visitorTransform );
		}
	}
	else
	{
		r3Transform otherTransform =
			r3ToRelativeTransform( r3GetBodyTransform( world, otherShape->bodyId ), r3Pos_zero );
		overlap =
			r3OverlapSensor( sensorShape, queryContext->transform, otherShape, otherTransform );
	}
	if ( overlap == false )
	{
		return true;
	}

	// Record the overlap
	r3Sensor* sensor = queryContext->sensor;
	r3Visitor* shapeRef = r3Array_Emplace( sensor->overlaps2 );
	shapeRef->shapeId = shapeId;
	shapeRef->generation = otherShape->generation;

	return true;
}

struct r3SensorPose
{
	r3Pos center;
	r3Quat rotation;
	r3Contraction contraction;
};

r3SensorPose* r3CaptureSensorPoses( r3World* world )
{
	if ( world->relativityMode != r3_relativitySpecial || !world->enableContinuous ||
		 world->sensors.count == 0 )
	{
		return NULL;
	}

	r3SensorPose* poses = r3StackAlloc( &world->stack, world->bodies.count * sizeof( r3SensorPose ),
										"sensor sweep poses" );
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		r3Body* body = world->bodies.data + i;
		if ( body->id != R3_NULL_INDEX && body->setIndex != r3_disabledSet )
		{
			const r3BodySim* sim = r3GetBodySim( world, body );
			poses[i] = (r3SensorPose){ sim->center, sim->transform.q,
									   r3GetBodyContraction( world, body, sim ) };
		}
	}
	return poses;
}

static r3Vec3d r3SensorPositionDelta( r3Pos a, r3Pos b )
{
	return (r3Vec3d){ (double)b.x - a.x, (double)b.y - a.y, (double)b.z - a.z };
}

static r3LabConvex r3MakeSensorSweepConvex( const r3Shape* shape, const r3BodySim* sim,
											const r3SensorPose* pose )
{
	return (r3LabConvex){ r3MakeShapeProxy( shape ), pose->contraction,
						  r3MakeMatrixFromQuat( pose->rotation ), r3ToVec3d( sim->localCenter ) };
}

static r3AABB r3SensorSweepBounds( const r3LabConvex* convex, r3Pos start, r3Pos end )
{
	r3AABB swept = r3AABB_Union( r3ComputeLabConvexAABB( convex, start ),
								 r3ComputeLabConvexAABB( convex, end ) );
	return r3AABB_Inflate( swept, R3_OVERLAP_SLOP );
}

typedef struct r3MovingSensorQuery
{
	r3World* world;
	r3Sensor* sensor;
	const r3Shape* sensorShape;
	const r3SensorPose* poses;
	r3LabConvex convex;
	r3Vec3d translation;
} r3MovingSensorQuery;

static int r3CompareVisitors( const void* a, const void* b )
{
	const r3Visitor* sa = a;
	const r3Visitor* sb = b;
	return ( sa->shapeId > sb->shapeId ) - ( sa->shapeId < sb->shapeId );
}

bool r3SensorPreviouslyOverlapped( const r3Sensor* sensor, r3Visitor visitor )
{
	if ( sensor->overlaps2.count == 0 )
	{
		return false;
	}
	const r3Visitor* previous = bsearch( &visitor, sensor->overlaps2.data, sensor->overlaps2.count,
										 sizeof( r3Visitor ), r3CompareVisitors );
	return previous != NULL && previous->generation == visitor.generation;
}

static bool r3SweepSensorVisitor( int proxyId, uint64_t shapeId, void* data )
{
	R3_UNUSED( proxyId );
	r3MovingSensorQuery* query = data;
	r3World* world = query->world;
	const r3Shape* visitorShape = world->shapes.data + shapeId;
	const r3Shape* sensorShape = query->sensorShape;
	if ( visitorShape->bodyId == sensorShape->bodyId ||
		 !r3ShouldShapesCollide( sensorShape->filter, visitorShape->filter ) )
	{
		return true;
	}

	r3Body* visitorBody = world->bodies.data + visitorShape->bodyId;
	const r3BodySim* sim = r3GetBodySim( world, visitorBody );
	const r3SensorPose* visitorPose = query->poses + visitorShape->bodyId;
	const r3SensorPose* sensorPose = query->poses + sensorShape->bodyId;
	r3Vec3d offset = r3SensorPositionDelta( sensorPose->center, visitorPose->center );
	r3Vec3d translation =
		r3Sub3d( r3SensorPositionDelta( visitorPose->center, sim->center ), query->translation );
	if ( r3Dot3d( translation, translation ) == 0.0 )
	{
		return true;
	}
	r3LabConvex visitor = r3MakeSensorSweepConvex( visitorShape, sim, visitorPose );
	r3LabConvexCast sweep;
	if ( r3IsConvex( sensorShape->type ) )
	{
		sweep = r3OverlapLabConvexPair( &query->convex, &visitor, offset )
					? (r3LabConvexCast){ .hit = true }
					: r3SweepLabConvexPair( &query->convex, &visitor, offset, translation, 1.0 );
	}
	else
	{
		sweep = r3SweepLabSurface( sensorShape, sensorPose->rotation, &visitor, offset, translation,
								   visitorShape->localCentroid, 1.0, true, NULL, NULL )
					.cast;
	}
	if ( !sweep.hit )
	{
		return true;
	}
	r3Visitor hit = { visitorShape->id, visitorShape->generation };
	// An overlap reported on the previous step can end on this step.
	if ( sweep.time == 0.0 && r3SensorPreviouslyOverlapped( query->sensor, hit ) )
	{
		return true;
	}

	if ( world->customFilterFcn != NULL &&
		 ( ( visitorShape->flags | sensorShape->flags ) & r3_enableCustomFiltering ) != 0 )
	{
		r3ShapeId sensorId = { sensorShape->id + 1, world->worldId, sensorShape->generation };
		r3ShapeId visitorId = { visitorShape->id + 1, world->worldId, visitorShape->generation };
		if ( !world->customFilterFcn( sensorId, visitorId, world->customFilterContext ) )
		{
			return true;
		}
	}

	r3Array_Push( query->sensor->hits, hit );
	return true;
}

void r3SweepMovingSensors( r3World* world, const r3SensorPose* poses )
{
	// End-of-step proxies cannot find two bodies that cross and end far apart.
	// Index the swept visitor bounds separately from the simulation trees.
	r3DynamicTree visitors =
		r3DynamicTree_Create( r3MaxInt( 16, r3GetIdCount( &world->shapeIdPool ) ) );
	for ( int i = 0; i < world->shapes.count; ++i )
	{
		const r3Shape* shape = world->shapes.data + i;
		if ( shape->id == R3_NULL_INDEX || shape->proxyKey == R3_NULL_INDEX ||
			 ( shape->flags & r3_enableSensorEvents ) == 0 || !r3IsConvex( shape->type ) )
		{
			continue;
		}

		r3Body* body = world->bodies.data + shape->bodyId;
		const r3BodySim* sim = r3GetBodySim( world, body );
		const r3SensorPose* pose = poses + shape->bodyId;
		r3LabConvex convex = r3MakeSensorSweepConvex( shape, sim, pose );
		r3AABB bounds = r3SensorSweepBounds( &convex, pose->center, sim->center );
		r3DynamicTree_CreateProxy( &visitors, bounds, shape->filter.categoryBits, (uint64_t)i );
	}

	for ( int i = 0; i < world->sensors.count; ++i )
	{
		r3Sensor* sensor = world->sensors.data + i;
		const r3Shape* shape = world->shapes.data + sensor->shapeId;
		if ( shape->proxyKey == R3_NULL_INDEX || ( shape->flags & r3_enableSensorEvents ) == 0 )
		{
			continue;
		}

		r3Body* body = world->bodies.data + shape->bodyId;
		const r3BodySim* sim = r3GetBodySim( world, body );
		const r3SensorPose* pose = poses + shape->bodyId;
		r3MovingSensorQuery query = {
			.world = world,
			.sensor = sensor,
			.sensorShape = shape,
			.poses = poses,
			.translation = r3SensorPositionDelta( pose->center, sim->center ),
		};
		r3AABB bounds = shape->aabb;
		if ( r3IsConvex( shape->type ) )
		{
			query.convex = r3MakeSensorSweepConvex( shape, sim, pose );
			bounds = r3SensorSweepBounds( &query.convex, pose->center, sim->center );
		}
		bool groupOverride = shape->filter.groupIndex > 0;
		uint64_t mask = groupOverride ? 0 : shape->filter.maskBits;
		r3DynamicTree_Query( &visitors, bounds, mask, groupOverride, r3SweepSensorVisitor, &query );
	}
	r3DynamicTree_Destroy( &visitors );
}

static void r3SensorTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	r3TracyCZoneNC( sensor_task, "Overlap", r3_colorBrown, true );

	r3World* world = (r3World*)context;
	R3_ASSERT( (int)workerIndex < world->workerCount );
	r3SensorTaskContext* taskContext = world->sensorTaskContexts.data + workerIndex;

	R3_ASSERT( startIndex < endIndex );

	r3DynamicTree* trees = world->broadPhase.trees;
	for ( int sensorIndex = startIndex; sensorIndex < endIndex; ++sensorIndex )
	{
		r3Sensor* sensor = r3Array_Get( world->sensors, sensorIndex );
		r3Shape* sensorShape = r3Array_Get( world->shapes, sensor->shapeId );

		// Swap overlap arrays
		r3Array( r3Visitor ) temp = sensor->overlaps1;
		sensor->overlaps1 = sensor->overlaps2;
		sensor->overlaps2 = temp;
		r3Array_Clear( sensor->overlaps2 );

		// Append sensor hits
		r3Array_Append( sensor->overlaps2, sensor->hits.data, sensor->hits.count );

		// Clear the hits
		r3Array_Clear( sensor->hits );

		r3Body* body = r3Array_Get( world->bodies, sensorShape->bodyId );
		if ( body->setIndex == r3_disabledSet || ( sensorShape->flags & r3_enableSensorEvents ) == 0 )
		{
			if ( sensor->overlaps1.count != 0 )
			{
				// This sensor is dropping all overlaps because it has been disabled.
				r3SetBit( &taskContext->eventBits, sensorIndex );
			}
			continue;
		}

		r3Transform transform = r3ToRelativeTransform( r3GetBodyTransformQuick( world, body ), r3Pos_zero );

		r3SensorQueryContext queryContext = {
			.world = world,
			.taskContext = taskContext,
			.sensor = sensor,
			.sensorShape = sensorShape,
			.transform = transform,
		};

		R3_ASSERT( sensorShape->sensorIndex == sensorIndex );
		r3AABB queryBounds = sensorShape->aabb;
		if ( world->relativityMode == r3_relativitySpecial && world->contractShapes &&
			 r3IsConvex( sensorShape->type ) )
		{
			const r3BodySim* sensorSim = r3GetBodySim( world, body );
			queryContext.sensorSim = sensorSim;
			queryContext.labSensor =
				r3MakeLabConvex( world, body, sensorSim, sensorShape, sensorSim->transform.q );
			queryBounds = r3AABB_Inflate(
				r3ComputeLabConvexAABB( &queryContext.labSensor, sensorSim->center ),
				R3_OVERLAP_SLOP );
		}

		// A positive group can match any category. The callback filters candidates.
		bool groupOverride = sensorShape->filter.groupIndex > 0;
		uint64_t mask = groupOverride ? 0 : sensorShape->filter.maskBits;
		for ( int tree = 0; tree < r3_bodyTypeCount; ++tree )
		{
			r3DynamicTree_Query( trees + tree, queryBounds, mask, groupOverride,
								 r3SensorQueryCallback, &queryContext );
		}

		// Sort the overlaps to enable finding begin and end events.
		qsort( sensor->overlaps2.data, sensor->overlaps2.count, sizeof( r3Visitor ), r3CompareVisitors );

		// Remove duplicates from overlaps2 (sorted). Duplicates are possible due to the hit events appended earlier.
		int uniqueCount = 0;
		int overlapCount = sensor->overlaps2.count;
		r3Visitor* overlapData = sensor->overlaps2.data;
		for ( int i = 0; i < overlapCount; ++i )
		{
			if ( uniqueCount == 0 || overlapData[i].shapeId != overlapData[uniqueCount - 1].shapeId )
			{
				overlapData[uniqueCount] = overlapData[i];
				uniqueCount += 1;
			}
		}
		sensor->overlaps2.count = uniqueCount;

		int count1 = sensor->overlaps1.count;
		int count2 = sensor->overlaps2.count;
		if ( count1 != count2 )
		{
			// something changed
			r3SetBit( &taskContext->eventBits, sensorIndex );
		}
		else
		{
			for ( int i = 0; i < count1; ++i )
			{
				r3Visitor* s1 = sensor->overlaps1.data + i;
				r3Visitor* s2 = sensor->overlaps2.data + i;

				if ( s1->shapeId != s2->shapeId || s1->generation != s2->generation )
				{
					// something changed
					r3SetBit( &taskContext->eventBits, sensorIndex );
					break;
				}
			}
		}
	}

	r3TracyCZoneEnd( sensor_task );
}

void r3OverlapSensors( r3World* world )
{
	int sensorCount = world->sensors.count;
	if ( sensorCount == 0 )
	{
		return;
	}

	R3_ASSERT( world->workerCount > 0 );

	r3TracyCZoneNC( overlap_sensors, "Sensors", r3_colorMediumPurple, true );

	for ( int i = 0; i < world->workerCount; ++i )
	{
		r3SetBitCountAndClear( &world->sensorTaskContexts.data[i].eventBits, sensorCount );
	}

	// Parallel-for sensors overlaps
	int minRange = 16;
	r3ParallelFor( world, r3SensorTask, sensorCount, minRange, world, "sensors" );

	r3TracyCZoneNC( sensor_state, "Events", r3_colorLightSlateGray, true );

	r3BitSet* bitSet = &world->sensorTaskContexts.data[0].eventBits;
	for ( int i = 1; i < world->workerCount; ++i )
	{
		r3InPlaceUnion( bitSet, &world->sensorTaskContexts.data[i].eventBits );
	}

	// Iterate sensors bits and publish events
	// Process sensor state changes. Iterate over set bits
	uint64_t* bits = bitSet->bits;
	uint32_t blockCount = bitSet->blockCount;

	for ( uint32_t k = 0; k < blockCount; ++k )
	{
		uint64_t word = bits[k];
		while ( word != 0 )
		{
			uint32_t ctz = r3CTZ64( word );
			int sensorIndex = (int)( 64 * k + ctz );

			r3Sensor* sensor = r3Array_Get( world->sensors, sensorIndex );
			r3Shape* sensorShape = r3Array_Get( world->shapes, sensor->shapeId );
			r3ShapeId sensorId = { sensor->shapeId + 1, world->worldId, sensorShape->generation };

			int count1 = sensor->overlaps1.count;
			int count2 = sensor->overlaps2.count;
			const r3Visitor* refs1 = sensor->overlaps1.data;
			const r3Visitor* refs2 = sensor->overlaps2.data;

			// overlaps1 can have overlaps that end
			// overlaps2 can have overlaps that begin
			int index1 = 0, index2 = 0;
			while ( index1 < count1 && index2 < count2 )
			{
				const r3Visitor* r1 = refs1 + index1;
				const r3Visitor* r2 = refs2 + index2;
				if ( r1->shapeId == r2->shapeId )
				{
					if ( r1->generation < r2->generation )
					{
						// end
						r3ShapeId visitorId = { r1->shapeId + 1, world->worldId, r1->generation };
						r3SensorEndTouchEvent event = {
							.sensorShapeId = sensorId,
							.visitorShapeId = visitorId,
						};
						r3Array_Push( world->sensorEndEvents[world->endEventArrayIndex], event );
						index1 += 1;
					}
					else if ( r1->generation > r2->generation )
					{
						// begin
						r3ShapeId visitorId = { r2->shapeId + 1, world->worldId, r2->generation };
						r3SensorBeginTouchEvent event = { sensorId, visitorId };
						r3Array_Push( world->sensorBeginEvents, event );
						index2 += 1;
					}
					else
					{
						// persisted
						index1 += 1;
						index2 += 1;
					}
				}
				else if ( r1->shapeId < r2->shapeId )
				{
					// end
					r3ShapeId visitorId = { r1->shapeId + 1, world->worldId, r1->generation };
					r3SensorEndTouchEvent event = { sensorId, visitorId };
					r3Array_Push( world->sensorEndEvents[world->endEventArrayIndex], event );
					index1 += 1;
				}
				else
				{
					// begin
					r3ShapeId visitorId = { r2->shapeId + 1, world->worldId, r2->generation };
					r3SensorBeginTouchEvent event = { sensorId, visitorId };
					r3Array_Push( world->sensorBeginEvents, event );
					index2 += 1;
				}
			}

			while ( index1 < count1 )
			{
				// end
				const r3Visitor* r1 = refs1 + index1;
				r3ShapeId visitorId = { r1->shapeId + 1, world->worldId, r1->generation };
				r3SensorEndTouchEvent event = { sensorId, visitorId };
				r3Array_Push( world->sensorEndEvents[world->endEventArrayIndex], event );
				index1 += 1;
			}

			while ( index2 < count2 )
			{
				// begin
				const r3Visitor* r2 = refs2 + index2;
				r3ShapeId visitorId = { r2->shapeId + 1, world->worldId, r2->generation };
				r3SensorBeginTouchEvent event = { sensorId, visitorId };
				r3Array_Push( world->sensorBeginEvents, event );
				index2 += 1;
			}

			// Clear the smallest set bit
			word = word & ( word - 1 );
		}
	}

	r3TracyCZoneEnd( sensor_state );
	r3TracyCZoneEnd( overlap_sensors );
}

void r3DestroySensor( r3World* world, r3Shape* sensorShape )
{
	r3Sensor* sensor = r3Array_Get( world->sensors, sensorShape->sensorIndex );
	for ( int i = 0; i < sensor->overlaps2.count; ++i )
	{
		r3Visitor* ref = sensor->overlaps2.data + i;
		r3SensorEndTouchEvent event = {
			.sensorShapeId =
				{
					.index1 = sensorShape->id + 1,
					.world0 = world->worldId,
					.generation = sensorShape->generation,
				},
			.visitorShapeId =
				{
					.index1 = ref->shapeId + 1,
					.world0 = world->worldId,
					.generation = ref->generation,
				},
		};

		r3Array_Push( world->sensorEndEvents[world->endEventArrayIndex], event );
	}

	// Destroy sensor
	r3Array_Destroy( sensor->hits );
	r3Array_Destroy( sensor->overlaps1 );
	r3Array_Destroy( sensor->overlaps2 );

	int movedIndex = r3Array_RemoveSwap( world->sensors, sensorShape->sensorIndex );
	if ( movedIndex != R3_NULL_INDEX )
	{
		// Fixup moved sensor
		r3Sensor* movedSensor = r3Array_Get( world->sensors, sensorShape->sensorIndex );
		r3Shape* otherSensorShape = r3Array_Get( world->shapes, movedSensor->shapeId );
		otherSensorShape->sensorIndex = sensorShape->sensorIndex;
	}
}
