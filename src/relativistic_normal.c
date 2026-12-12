// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "body.h"
#include "contact.h"
#include "physics_world.h"
#include "relativistic_solver.h"
#include "solver.h"

typedef struct r3NormalBody
{
	r3Body* body;
	r3BodySim* sim;
	r3BodyState* state;
	double restMomentum;
} r3NormalBody;

typedef struct r3RelativisticNormalConstraint
{
	r3Contact* contact;
	r3ManifoldPoint* point;
	r3NormalBody a, b;
	r3Vec3d normal;
	double impulse;
	double lastImpulse;
	double totalImpulse;
	double incoming;
	double target;
	bool sweptWall;
	bool skip;
} r3RelativisticNormalConstraint;

static bool r3NormalBodySupported( const r3Body* body )
{
	if ( body->type == r3_staticBody )
	{
		return true;
	}

	return body->setIndex == r3_awakeSet && body->jointCount == 0 &&
		   ( body->type == r3_kinematicBody ||
			 ( body->mass > 0.0f &&
			   ( body->flags & ( r3_lockLinearX | r3_lockLinearY | r3_lockLinearZ ) ) == 0 ) );
}

static r3NormalBody r3MakeNormalBody( r3StepContext* context, int bodyId )
{
	r3Body* body = context->world->bodies.data + bodyId;
	r3NormalBody result = { .body = body };
	if ( body->type != r3_staticBody )
	{
		result.sim = context->sims + body->localIndex;
		result.state = context->states + body->localIndex;
	}

	return result;
}

void r3PrepareRelativisticNormals( r3StepContext* context )
{
	r3World* world = context->world;
	if ( world->relativityMode != r3_relativitySpecial )
	{
		return;
	}

	int rowCount = 0;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		r3Contact* contact = world->contacts.data + i;
		if ( contact->setIndex != r3_awakeSet || contact->colorIndex == R3_NULL_INDEX ||
			 contact->manifoldCount == 0 || contact->friction != 0.0f ||
			 contact->rollingResistance != 0.0f ||
			 r3LengthSquared( contact->tangentVelocity ) != 0.0f ||
			 !r3NormalBodySupported( world->bodies.data + contact->edges[0].bodyId ) ||
			 !r3NormalBodySupported( world->bodies.data + contact->edges[1].bodyId ) )
		{
			continue;
		}

		int pointCount = 0;
		for ( int j = 0; j < contact->manifoldCount; ++j )
		{
			pointCount += contact->manifolds[j].pointCount;
		}
		if ( pointCount > 0 )
		{
			contact->flags |= r3_simRelativisticNormal;
			rowCount += pointCount;
		}
	}

	if ( rowCount == 0 )
	{
		return;
	}

	r3RelativisticNormalConstraint* rows =
		r3StackAlloc( &world->stack, rowCount * sizeof( r3RelativisticNormalConstraint ),
					  "relativistic contact normals" );
	context->relativisticNormals = rows;
	context->relativisticNormalCount = rowCount;
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		r3Contact* contact = world->contacts.data + i;
		if ( ( contact->flags & r3_simRelativisticNormal ) == 0 )
		{
			continue;
		}

		r3NormalBody a = r3MakeNormalBody( context, contact->edges[0].bodyId );
		r3NormalBody b = r3MakeNormalBody( context, contact->edges[1].bodyId );
		for ( int j = 0; j < contact->manifoldCount; ++j )
		{
			r3Manifold* manifold = contact->manifolds + j;
			r3Vec3d normal = r3ToVec3d( manifold->normal );
			normal = r3Scale3d( 1.0 / r3Length3d( normal ), normal );
			for ( int k = 0; k < manifold->pointCount; ++k )
			{
				r3ManifoldPoint* point = manifold->points + k;
				double impulse = world->enableWarmStarting && point->persisted
									 ? fmax( 0.0, point->normalImpulse )
									 : 0.0;
				*rows++ = (r3RelativisticNormalConstraint){
					.contact = contact,
					.point = point,
					.a = a,
					.b = b,
					.normal = normal,
					.impulse = impulse,
					.sweptWall = r3ContactUsesSweptWall( world, contact, point->triangleIndex ),
				};
			}
		}
	}
	R3_ASSERT( rows == context->relativisticNormals + rowCount );
}

static void r3SyncNormalBody( r3World* world, r3NormalBody* side )
{
	if ( side->body->type == r3_dynamicBody )
	{
		r3SyncRelativisticSolverVelocity( world, side->body, side->sim, side->state );
		side->restMomentum =
			r3BodyMomentumMass( side->body, side->sim, world->speedOfLight ) * world->speedOfLight;
	}
}

static r3Vec4d r3NormalBodyMomentum( const r3NormalBody* side, r3Vec3d delta )
{
	if ( side->sim == NULL )
	{
		return (r3Vec4d){ 0 };
	}

	r3Vec4d old = side->sim->momentum;
	if ( side->restMomentum == 0.0 )
	{
		return old;
	}

	r3Vec3d p = r3Add3d( r3SpatialMomentum( old ), delta );
	return (r3Vec4d){ p.x, p.y, p.z, hypot( r3Length3d( p ), side->restMomentum ) };
}

static double r3NormalSpeed( r3Vec4d p, r3Vec3d normal, double c )
{
	return p.w > 0.0 ? c * r3Dot3d( r3SpatialMomentum( p ), normal ) / p.w : 0.0;
}

static double r3NormalDerivative( r3Vec4d p, double speed, double restMomentum, double c )
{
	double beta = speed / c;
	return restMomentum > 0.0 ? ( c / p.w ) * ( 1.0 - beta ) * ( 1.0 + beta ) : 0.0;
}

static double r3RelativeNormalSpeed( const r3RelativisticNormalConstraint* row, double impulse,
									 double c, double* derivative )
{
	r3Vec3d p = r3Scale3d( impulse, row->normal );
	r3Vec4d a = r3NormalBodyMomentum( &row->a, r3Scale3d( -1.0, p ) );
	r3Vec4d b = r3NormalBodyMomentum( &row->b, p );
	double va = r3NormalSpeed( a, row->normal, c );
	double vb = r3NormalSpeed( b, row->normal, c );
	*derivative = r3NormalDerivative( a, va, row->a.restMomentum, c ) +
				  r3NormalDerivative( b, vb, row->b.restMomentum, c );
	return vb - va;
}

static void r3ApplyNormalImpulse( r3RelativisticNormalConstraint* row, double impulse, double c )
{
	if ( impulse == 0.0 )
	{
		return;
	}

	r3Vec3d p = r3Scale3d( impulse, row->normal );
	if ( row->a.restMomentum > 0.0 )
	{
		row->a.sim->momentum = r3NormalBodyMomentum( &row->a, r3Scale3d( -1.0, p ) );
		row->a.state->linearVelocity = r3SolverVelocityFromMomentum( row->a.sim->momentum, c );
	}
	if ( row->b.restMomentum > 0.0 )
	{
		row->b.sim->momentum = r3NormalBodyMomentum( &row->b, p );
		row->b.state->linearVelocity = r3SolverVelocityFromMomentum( row->b.sim->momentum, c );
	}
}

static double r3SolveNormalImpulse( const r3RelativisticNormalConstraint* row, double target,
									double c )
{
	double derivative;
	double lower = -row->impulse;
	double lowerSpeed = r3RelativeNormalSpeed( row, lower, c, &derivative );
	if ( lowerSpeed >= target )
	{
		return lower;
	}

	double speed = r3RelativeNormalSpeed( row, 0.0, c, &derivative );
	double tolerance = 1.0e-10 * ( 1.0 + fabs( target ) );
	if ( fabs( speed - target ) <= tolerance || derivative <= 0.0 )
	{
		return 0.0;
	}

	// Equal and opposite impulses make the relative normal speed monotone.
	// Bracket the root before taking Newton steps so high-gamma inertia is
	// evaluated along the impulse and the accumulated impulse stays unilateral.
	double guess = ( target - speed ) / derivative;
	double upper = 0.0;
	if ( guess > 0.0 )
	{
		lower = 0.0;
		upper = guess;
		for ( int i = 0; r3RelativeNormalSpeed( row, upper, c, &derivative ) < target; ++i )
		{
			if ( i == 24 )
			{
				// A prescribed surface can ask for a speed outside the
				// range of this contact. Leave it to positional recovery.
				return 0.0;
			}
			lower = upper;
			upper *= 2.0;
		}
	}

	double impulse = fmin( upper, fmax( lower, guess ) );
	for ( int i = 0; i < 20; ++i )
	{
		double error = r3RelativeNormalSpeed( row, impulse, c, &derivative ) - target;
		if ( fabs( error ) <= tolerance )
		{
			break;
		}
		if ( error > 0.0 )
		{
			upper = impulse;
		}
		else
		{
			lower = impulse;
		}
		double next = derivative > 0.0 ? impulse - error / derivative : lower;
		impulse = lower < next && next < upper ? next : 0.5 * ( lower + upper );
	}
	return impulse;
}

static double r3NormalSeparation( const r3RelativisticNormalConstraint* row )
{
	r3Vec3 a = row->a.state != NULL ? row->a.state->deltaPosition : r3Vec3_zero;
	r3Vec3 b = row->b.state != NULL ? row->b.state->deltaPosition : r3Vec3_zero;
	return row->point->separation + r3Dot3d( r3ToVec3d( r3Sub( b, a ) ), row->normal );
}

static void r3RecoverNormalPenetration( r3RelativisticNormalConstraint* row, double limit )
{
	double depth = -r3NormalSeparation( row ) - 0.25 * R3_LINEAR_SLOP;
	if ( depth <= 0.0 )
	{
		return;
	}

	// Split positional correction from physical impulses. Use the lab
	// energies as inertial weights without changing either body's momentum.
	double ia = row->a.restMomentum > 0.0 ? 1.0 / row->a.sim->momentum.w : 0.0;
	double ib = row->b.restMomentum > 0.0 ? 1.0 / row->b.sim->momentum.w : 0.0;
	r3Vec3d correction = r3Scale3d( fmin( 0.25 * depth, limit ) / ( ia + ib ), row->normal );
	if ( ia > 0.0 )
	{
		row->a.state->deltaPosition =
			r3Sub( row->a.state->deltaPosition, r3Vec3From3d( r3Scale3d( ia, correction ) ) );
	}
	if ( ib > 0.0 )
	{
		row->b.state->deltaPosition =
			r3Add( row->b.state->deltaPosition, r3Vec3From3d( r3Scale3d( ib, correction ) ) );
	}
}

static void r3CapNormalBody( r3StepContext* context, const r3NormalBody* side )
{
	if ( side->restMomentum == 0.0 )
	{
		return;
	}

	r3World* world = context->world;
	r3Vec4d before = side->sim->momentum;
	double c = world->speedOfLight;
	r3Vec4d after = r3ClampMomentum( before, side->restMomentum / c, c, world->maxGamma,
									 world->maxLinearSpeed );
	if ( after.w != before.w )
	{
		side->sim->momentum = after;
		side->state->linearVelocity = r3SolverVelocityFromMomentum( after, c );
		side->state->flags |= r3_isSpeedCapped;
		if ( context->energyBudgets != NULL )
		{
			context->energyBudgets[side->body->localIndex].speedCapLoss +=
				r3EnergyChangeAtFixedMass( after, before, c );
		}
	}
}

void r3SolveRelativisticNormals( r3StepContext* context, bool firstSubstep )
{
	r3World* world = context->world;
	double c = world->speedOfLight;
	int count = context->relativisticNormalCount;
	r3RelativisticNormalConstraint* rows = context->relativisticNormals;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		r3SyncNormalBody( world, &row->a );
		r3SyncNormalBody( world, &row->b );
		double derivative;
		double speed = r3RelativeNormalSpeed( row, 0.0, c, &derivative );
		double separation = r3NormalSeparation( row );
		// Leave entry into a swept wall to CCD. Its wall-frame response
		// accounts for heat and external work.
		double tolerance = 8.0e-8 * r3GetLengthUnitsPerMeter();
		row->skip = row->sweptWall && separation >= -tolerance &&
					( separation > tolerance || speed < -world->restitutionThreshold );
		if ( row->skip )
		{
			row->impulse = 0.0;
			continue;
		}
		row->target = -fmax( 0.0, separation ) / context->h;
		bool newTouch = !row->point->persisted || row->point->normalImpulse == 0.0f;
		bool reachingContact = separation <= 0.25 * R3_LINEAR_SLOP ||
							   ( !world->enableContinuous &&
								 separation + context->h * speed <= 0.25 * R3_LINEAR_SLOP );
		if ( firstSubstep && newTouch && world->restitutionIterations > 0 && reachingContact &&
			 speed < -world->restitutionThreshold )
		{
			row->target = -speed * row->contact->restitution;
		}
		row->incoming = fmin( row->incoming, speed );
	}

	for ( int i = 0; i < count; ++i )
	{
		r3ApplyNormalImpulse( rows + i, rows[i].impulse, c );
	}

	// Solve the whole awake contact set in deterministic contact/point order.
	// Revisit both directions so resting stacks do not depend on creation order.
	for ( int iteration = 0; iteration < 48; ++iteration )
	{
		bool changed = false;
		for ( int j = 0; j < count; ++j )
		{
			int i = ( iteration & 1 ) == 0 ? j : count - 1 - j;
			r3RelativisticNormalConstraint* row = rows + i;
			if ( row->skip )
			{
				continue;
			}
			double impulse = r3SolveNormalImpulse( row, row->target, c );
			changed = changed || impulse != 0.0;
			row->impulse += impulse;
			r3ApplyNormalImpulse( row, impulse, c );
		}
		if ( !changed )
		{
			break;
		}
	}

	double correctionLimit = 0.25 * world->contactSpeed * context->h;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		row->totalImpulse += row->impulse;
		row->lastImpulse = row->impulse;
		r3CapNormalBody( context, &row->a );
		r3CapNormalBody( context, &row->b );
		r3RecoverNormalPenetration( row, correctionLimit );
		if ( !world->enableWarmStarting )
		{
			row->impulse = 0.0;
		}
	}
}

void r3FinishRelativisticNormals( r3StepContext* context )
{
	int count = context->relativisticNormalCount;
	if ( count == 0 )
	{
		return;
	}

	r3World* world = context->world;
	r3TaskContext* task = world->taskContexts.data;
	r3RelativisticNormalConstraint* rows = context->relativisticNormals;
	for ( int i = 0; i < count; ++i )
	{
		r3RelativisticNormalConstraint* row = rows + i;
		row->point->normalImpulse = (float)row->lastImpulse;
		row->point->totalNormalImpulse = (float)row->totalImpulse;
		row->point->normalVelocity = (float)row->incoming;
		if ( ( row->contact->flags & r3_simEnableHitEvent ) != 0 && row->totalImpulse > 0.0 &&
			 -row->incoming > world->hitEventThreshold )
		{
			r3SetBit( &task->hitEventBitSet, row->contact->contactId );
			task->hasHitEvents = true;
		}
		row->contact->flags &= ~r3_simRelativisticNormal;
	}

	r3StackFree( &world->stack, context->relativisticNormals );
	context->relativisticNormals = NULL;
	context->relativisticNormalCount = 0;
}

typedef struct r3GroupMomentum
{
	r3NormalBody body;
	r3Vec4d incoming;
	r3Vec3d delta;
} r3GroupMomentum;

static r3Vec4d r3GroupRestitutionMomentum( const r3GroupMomentum* body, double scale )
{
	r3Vec3d p = r3Add3d( r3SpatialMomentum( body->incoming ), r3Scale3d( scale, body->delta ) );
	return (r3Vec4d){ p.x, p.y, p.z, hypot( r3Length3d( p ), body->body.restMomentum ) };
}

static double r3GroupEnergyChange( const r3GroupMomentum* bodies, int count, double scale,
								   double c )
{
	double change = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		r3Vec4d after = r3GroupRestitutionMomentum( bodies + i, scale );
		change += r3EnergyChangeAtFixedMass( bodies[i].incoming, after, c );
	}
	return change;
}

bool r3SolveElasticImpactGroup( r3StepContext* context, const r3ImpactNormal* normals,
								int normalCount, const int* indices, int bodyCount,
								r3Vec4d* outgoing )
{
	r3World* world = context->world;
	double c = world->speedOfLight;
	r3GroupMomentum* bodies = r3StackAlloc( &world->stack, bodyCount * sizeof( r3GroupMomentum ),
											"impact group momenta" );
	r3RelativisticNormalConstraint* rows =
		r3StackAlloc( &world->stack, normalCount * sizeof( r3RelativisticNormalConstraint ),
					  "impact group normals" );
	for ( int i = 0; i < bodyCount; ++i )
	{
		int index = indices[i];
		r3BodySim* sim = r3ImpactSim( context, index );
		r3NormalBody body = { .body = world->bodies.data + sim->bodyId,
							  .sim = sim,
							  .state = r3ImpactState( context, index ) };
		body.restMomentum = r3BodyMomentumMass( body.body, body.sim, c ) * c;
		bodies[i] = (r3GroupMomentum){ .body = body, .incoming = body.sim->momentum };
	}

	for ( int i = 0; i < normalCount; ++i )
	{
		const r3ImpactNormal* normal = normals + i;
		rows[i] = (r3RelativisticNormalConstraint){
			.a = bodies[normal->indexA].body,
			.b = bodies[normal->indexB].body,
			.normal = normal->normal,
		};
	}

	// Compress the entire contact group by solving for nonnegative impulses
	// that stop closure along all active normals.
	for ( int iteration = 0; iteration < 64; ++iteration )
	{
		bool changed = false;
		for ( int j = 0; j < normalCount; ++j )
		{
			int i = ( iteration & 1 ) == 0 ? j : normalCount - 1 - j;
			double impulse = r3SolveNormalImpulse( rows + i, 0.0, c );
			changed = changed || impulse != 0.0;
			rows[i].impulse += impulse;
			r3ApplyNormalImpulse( rows + i, impulse, c );
		}
		if ( !changed )
		{
			break;
		}
	}

	for ( int i = 0; i < bodyCount; ++i )
	{
		r3GroupMomentum* body = bodies + i;
		body->delta = r3Sub3d( r3SpatialMomentum( body->body.sim->momentum ),
							   r3SpatialMomentum( body->incoming ) );
		body->body.sim->momentum = body->incoming;
		body->body.state->linearVelocity = r3SolverVelocityFromMomentum( body->incoming, c );
	}

	// The sum of on-shell energies is convex along the compression
	// impulses. Find the rebound that restores the incoming energy while
	// applying only scaled, equal-and-opposite normal impulses.
	bool success = r3GroupEnergyChange( bodies, bodyCount, 1.0, c ) < 0.0;
	if ( success )
	{
		double lo = 1.0;
		double hi = 2.0;
		for ( int i = 0; i < 12 && r3GroupEnergyChange( bodies, bodyCount, hi, c ) < 0.0; ++i )
		{
			hi *= 2.0;
		}
		success = r3GroupEnergyChange( bodies, bodyCount, hi, c ) >= 0.0;
		for ( int i = 0; success && i < 55; ++i )
		{
			double scale = 0.5 * ( lo + hi );
			if ( r3GroupEnergyChange( bodies, bodyCount, scale, c ) < 0.0 )
			{
				lo = scale;
			}
			else
			{
				hi = scale;
			}
		}
		for ( int i = 0; success && i < bodyCount; ++i )
		{
			outgoing[i] = r3GroupRestitutionMomentum( bodies + i, 0.5 * ( lo + hi ) );
		}
		for ( int i = 0; success && i < normalCount; ++i )
		{
			const r3ImpactNormal* normal = normals + i;
			double va = r3NormalSpeed( outgoing[normal->indexA], normal->normal, c );
			double vb = r3NormalSpeed( outgoing[normal->indexB], normal->normal, c );
			success = vb - va >= -1.0e-9 * c;
		}
	}
	r3StackFree( &world->stack, rows );
	r3StackFree( &world->stack, bodies );
	return success;
}
