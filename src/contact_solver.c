// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT

#include "contact_solver.h"

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "core.h"
#include "math_internal.h"
#include "physics_world.h"
#include "platform.h"
#include "simd.h"
#include "solver_set.h"

#if R3_ENABLE_VALIDATION
#include "shape.h"
#endif

// todo clean this file up because it is only used for overflow now

// contact separation for sub-stepping
// s = s0 + dot(cB + rB - cA - rA, normal)
// normal is held constant
// body positions c can translation and anchors r can rotate
// s(t) = s0 + dot(cB(t) + rB(t) - cA(t) - rA(t), normal)
// s(t) = s0 + dot(cB0 + dpB + rot(dqB, rB0) - cA0 - dpA - rot(dqA, rA0), normal)
// s(t) = s0 + dot(cB0 - cA0, normal) + dot(dpB - dpA + rot(dqB, rB0) - rot(dqA, rA0), normal)
// s_base = s0 + dot(cB0 - cA0, normal)

// Prepare overflow constraints
void r3PrepareContacts_Mesh( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( prepare_contact, "Prepare Contact", r3_colorYellow, true );

	r3World* world = context->world;
	r3BodySim* bodySims = context->sims;
	r3BodyState* states = context->states;

	float warmStartScale = world->enableWarmStarting ? 1.0f : 0.0f;
	bool anyRestitution = false;

	// Used for friction center weighting.
	float invTau = 1.0f / R3_SPECULATIVE_DISTANCE;

	R3_ASSERT( block.blockType == r3_overflowBlock );
	r3GraphColor* overflow = world->constraintGraph.colors + R3_OVERFLOW_INDEX;
	r3ContactPrepareSpan* spans = context->overflowSpans;
	r3ManifoldConstraint* manifoldBase = overflow->manifoldConstraints;
	r3ContactConstraint* base = overflow->contactConstraints;

	int index = block.startIndex;
	int endIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= index )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( index < endIndex )
	{
		int colorStart = spans[colorIndex].start;
		int colorEndIndex = r3MinInt( spans[colorIndex + 1].start, endIndex );
		r3ContactSpec* specs = spans[colorIndex].contacts;

		// Loop over color
		for ( ; index < colorEndIndex; ++index )
		{
			r3ContactConstraint* contactConstraint = base + index;

			int localIndex = index - colorStart;
			R3_ASSERT( 0 <= localIndex && localIndex < spans[colorIndex].count );
			int contactId = specs[localIndex].contactId;
			r3Contact* contact = r3Array_Get( world->contacts, contactId );
			R3_ASSERT( contact->contactId == contactId );
			if ( !r3UsesClassicalContact( contact, world->relativityMode,
										  world->relativityFallbackPolicy ) )
			{
				*contactConstraint = (r3ContactConstraint){
					.contact = contact, .indexA = R3_NULL_INDEX, .indexB = R3_NULL_INDEX };
				continue;
			}

			int indexA = r3DecodeAwakeIndex( contact->encodedBodySimA );
			int indexB = r3DecodeAwakeIndex( contact->encodedBodySimB );

#if R3_ENABLE_VALIDATION
			{
				r3Body* bodyA = r3Array_Get( world->bodies, contact->edges[0].bodyId );
				r3Body* bodyB = r3Array_Get( world->bodies, contact->edges[1].bodyId );
				R3_ASSERT( contact->encodedBodySimA == r3EncodeBodySimIndex( bodyA ) );
				R3_ASSERT( contact->encodedBodySimB == r3EncodeBodySimIndex( bodyB ) );
			}
#endif

			// Body A data
			float mA;
			r3Matrix3 iA;

			if ( indexA == R3_NULL_INDEX )
			{
				mA = 0.0f;
				iA = r3Mat3_zero;
			}
			else
			{
				r3BodySim* simA = bodySims + indexA;
				mA = simA->invMass;
				iA = simA->invInertiaWorld;
			}

			// Body B data
			float mB;
			r3Matrix3 iB;

			if ( indexB == R3_NULL_INDEX )
			{
				mB = 0.0f;
				iB = r3Mat3_zero;
			}
			else
			{
				r3BodySim* simB = bodySims + indexB;
				mB = simB->invMass;
				iB = simB->invInertiaWorld;
			}

			int manifoldCount = contact->manifoldCount;
			contactConstraint->contact = contact;
			contactConstraint->manifoldCount = manifoldCount;
			contactConstraint->indexA = indexA;
			contactConstraint->indexB = indexB;
			contactConstraint->invIA = iA;
			contactConstraint->invMassA = mA;
			contactConstraint->invIB = iB;
			contactConstraint->invMassB = mB;
			contactConstraint->rollingMass = r3InvertMatrix( r3AddMM( iA, iB ) );
			contactConstraint->softness =
				( contact->flags & r3_contactStaticFlag ) != 0 ? context->staticSoftness : context->contactSoftness;
			contactConstraint->friction = contact->friction;
			contactConstraint->restitution = contact->restitution;
			contactConstraint->rollingResistance = contact->rollingResistance;

			// Only sample contact point normal velocity if needed.
			bool haveRestitution = contact->restitution > 0.0f;
			bool hitEvents = ( contact->flags & r3_simEnableHitEvent ) != 0;
			bool sampleVelocity = haveRestitution || hitEvents;
			anyRestitution = anyRestitution || haveRestitution;

			r3Vec3 vA = r3Vec3_zero;
			r3Vec3 wA = r3Vec3_zero;
			r3Vec3 vB = r3Vec3_zero;
			r3Vec3 wB = r3Vec3_zero;

			if ( sampleVelocity )
			{
				if ( indexA != R3_NULL_INDEX )
				{
					vA = states[indexA].linearVelocity;
					wA = states[indexA].angularVelocity;
				}

				if ( indexB != R3_NULL_INDEX )
				{
					vB = states[indexB].linearVelocity;
					wB = states[indexB].angularVelocity;
				}
			}

			r3ManifoldConstraint* manifoldConstraints = manifoldBase + specs[localIndex].manifoldStart;
			contactConstraint->constraints = manifoldConstraints;

			for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
			{
				r3Manifold* manifold = contact->manifolds + manifoldIndex;
				r3ManifoldConstraint* constraint = manifoldConstraints + manifoldIndex;
				int pointCount = manifold->pointCount;
				r3Vec3 normal = manifold->normal;
				r3Vec3 tangent1 = r3Perp( normal );
				r3Vec3 tangent2 = r3Cross( tangent1, normal );

				constraint->pointCount = pointCount;
				constraint->normal = normal;
				constraint->tangent1 = tangent1;
				constraint->tangent2 = tangent2;

				// Stiffer for static contacts to avoid bodies getting pushed through the ground
				constraint->tangentVelocity1 = r3Dot( contact->tangentVelocity, constraint->tangent1 );
				constraint->tangentVelocity2 = r3Dot( contact->tangentVelocity, constraint->tangent2 );

				r3Vec3 centerA = r3Vec3_zero;
				r3Vec3 centerB = r3Vec3_zero;
				float totalFrictionWeight = 0.0f;

				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

					// Copy data from manifold point
					r3ManifoldPoint* mp = manifold->points + pointIndex;
					cp->rA = mp->anchorA;
					cp->rB = mp->anchorB;

					float s = mp->separation;
					cp->baseSeparation = s - r3Dot( r3Sub( cp->rB, cp->rA ), normal );
					cp->normalImpulse = warmStartScale * mp->normalImpulse;
					cp->totalNormalImpulse = 0.0f;
					cp->restitutionImpulse = 0.0f;

					r3Vec3 rA = cp->rA;
					r3Vec3 rB = cp->rB;

					r3Vec3 rnA = r3Cross( rA, normal );
					r3Vec3 rnB = r3Cross( rB, normal );
					float kNormal = mA + mB + r3Dot( rnA, r3MulMV( iA, rnA ) ) + r3Dot( rnB, r3MulMV( iB, rnB ) );
					cp->normalMass = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;

					// Only compute the normal velocity terms if needed.
					if ( sampleVelocity )
					{
						r3Vec3 vrA = r3Add( vA, r3Cross( wA, rA ) );
						r3Vec3 vrB = r3Add( vB, r3Cross( wB, rB ) );
						float vn = r3Dot( normal, r3Sub( vrB, vrA ) );

						cp->relativeVelocity = vn;
						mp->normalVelocity = hitEvents ? vn : 0.0f;
					}
					else
					{
						cp->relativeVelocity = 0.0f;
						mp->normalVelocity = 0.0f;
					}

					// C0 friction center decay. Needed to prevent spinning top drift (GyroscopicPrecession sample).
					// Contacts with separation greater than twice the speculative distance only matter for CCD and
					// should not contribute to the friction center. They are not important for jitter reduction. Closer
					// points may begin to touch on and off, so the friction center needs to move smoothly.
					// Epsilon to avoid a branch below (or divide by zero). Small enough to get washed out normally.
					// 
					// Dirk suggested to weight the points by their normal impulse. This would use the total impulse from
					// the previous time step. I suspect this could jump around if the active point set jitters, leading
					// to a limit cycle.
					float weight = r3ClampFloat( 2.0f - s * invTau, R3_MIN_FRICTION_WEIGHT, 1.0f );
					centerA = r3MulAdd( centerA, weight, rA );
					centerB = r3MulAdd( centerB, weight, rB );
					totalFrictionWeight += weight;
				}

				float invWeight = 1.0f / totalFrictionWeight;
				centerA = r3MulSV( invWeight, centerA );
				centerB = r3MulSV( invWeight, centerB );
				constraint->centerA = centerA;
				constraint->centerB = centerB;

				for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
				{
					r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
					cp->leverArm = r3Distance( cp->rA, centerA );
				}

				r3Vec3 rtA1 = r3Cross( centerA, tangent1 );
				r3Vec3 rtA2 = r3Cross( centerA, tangent2 );
				r3Vec3 rtB1 = r3Cross( centerB, tangent1 );
				r3Vec3 rtB2 = r3Cross( centerB, tangent2 );

				{
					r3Matrix2 k;
					k.cx.x = mA + mB + r3Dot( rtA1, r3MulMV( iA, rtA1 ) ) + r3Dot( rtB1, r3MulMV( iB, rtB1 ) );
					k.cy.y = mA + mB + r3Dot( rtA2, r3MulMV( iA, rtA2 ) ) + r3Dot( rtB2, r3MulMV( iB, rtB2 ) );
					k.cx.y = k.cy.x = r3Dot( rtA1, r3MulMV( iA, rtA2 ) ) + r3Dot( rtB1, r3MulMV( iB, rtB2 ) );

					constraint->tangentMass = r3Invert2( k );
					constraint->frictionImpulse.x = warmStartScale * r3Dot( manifold->frictionImpulse, tangent1 );
					constraint->frictionImpulse.y = warmStartScale * r3Dot( manifold->frictionImpulse, tangent2 );
				}

				{
					float k = r3Dot( normal, r3MulMV( r3AddMM( iA, iB ), normal ) );
					constraint->twistMass = k > 0.0f ? 1.0f / k : 0.0f;
					constraint->twistImpulse = warmStartScale * manifold->twistImpulse;
				}

				{
					constraint->rollingImpulse = r3MulSV( warmStartScale, manifold->rollingImpulse );
				}
			}
		}

		// Advance to next color
		colorIndex += 1;
	}

	if ( anyRestitution )
	{
		r3AtomicStoreInt( &context->anyRestitution, 1 );
	}

	r3TracyCZoneEnd( prepare_contact );
}

void r3WarmStartContacts_Mesh( r3SolverBlock block, r3StepContext* context )
{
	r3World* world = context->world;
	r3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	r3SolverSet* awakeSet = r3Array_Get( world->solverSets, r3_awakeSet );
	r3BodyState* states = awakeSet->bodyStates.data;
	r3ContactConstraint* constraints = color->contactConstraints;

	// This is a dummy state to represent a static body because static bodies don't have a solver body.
	r3BodyState dummyState = r3_identityBodyState;

	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	for ( int constraintIndex = startIndex; constraintIndex < endIndex; ++constraintIndex )
	{
		const r3ContactConstraint* contactConstraint = constraints + constraintIndex;

		r3Vec3 linearImpulse = r3Vec3_zero;
		r3Vec3 angularImpulseA = r3Vec3_zero;
		r3Vec3 angularImpulseB = r3Vec3_zero;

		int manifoldCount = contactConstraint->manifoldCount;
		for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
		{
			r3ManifoldConstraint* constraint = contactConstraint->constraints + manifoldIndex;

			// Normal impulses
			r3Vec3 normal = constraint->normal;
			float totalNormalImpulse = 0.0f;
			r3Vec3 momentA = r3Vec3_zero;
			r3Vec3 momentB = r3Vec3_zero;

			int pointCount = constraint->pointCount;
			for ( int j = 0; j < pointCount; ++j )
			{
				const r3ManifoldConstraintPoint* cp = constraint->points + j;

				// fixed anchors
				totalNormalImpulse += cp->normalImpulse;
				momentA = r3MulAdd( momentA, cp->normalImpulse, cp->rA );
				momentB = r3MulAdd( momentB, cp->normalImpulse, cp->rB );
			}

			// Central friction
			r3Vec3 frictionImpulse = r3MulSV( constraint->frictionImpulse.x, constraint->tangent1 );
			frictionImpulse = r3MulAdd( frictionImpulse, constraint->frictionImpulse.y, constraint->tangent2 );

			linearImpulse = r3Add( linearImpulse, r3MulAdd( frictionImpulse, totalNormalImpulse, normal ) );

			// Central twist friction
			r3Vec3 twistImpulse = r3MulSV( constraint->twistImpulse, normal );

			r3Vec3 angularA =
				r3Add( r3Add( r3Cross( momentA, normal ), r3Cross( constraint->centerA, frictionImpulse ) ), twistImpulse );
			r3Vec3 angularB =
				r3Add( r3Add( r3Cross( momentB, normal ), r3Cross( constraint->centerB, frictionImpulse ) ), twistImpulse );

			// Rolling resistance
			angularImpulseA = r3Add( angularImpulseA, r3Add( angularA, constraint->rollingImpulse ) );
			angularImpulseB = r3Add( angularImpulseB, r3Add( angularB, constraint->rollingImpulse ) );
		}

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		r3BodyState* stateA = indexA == R3_NULL_INDEX ? &dummyState : states + indexA;
		r3BodyState* stateB = indexB == R3_NULL_INDEX ? &dummyState : states + indexB;

		if ( stateA->flags & r3_dynamicFlag )
		{
			stateA->linearVelocity = r3MulSub( stateA->linearVelocity, contactConstraint->invMassA, linearImpulse );
			stateA->angularVelocity = r3Sub( stateA->angularVelocity, r3MulMV( contactConstraint->invIA, angularImpulseA ) );
		}

		if ( stateB->flags & r3_dynamicFlag )
		{
			stateB->linearVelocity = r3MulAdd( stateB->linearVelocity, contactConstraint->invMassB, linearImpulse );
			stateB->angularVelocity = r3Add( stateB->angularVelocity, r3MulMV( contactConstraint->invIB, angularImpulseB ) );
		}
	}
}

// Merged normal and friction loops. This is much more stable for the Jenga stack.
// Solve the non-penetration constraints with the soft bias. No friction and no restitution.
void r3PushContacts_Mesh( r3SolverBlock block, r3StepContext* context )
{
	r3World* world = context->world;
	r3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	r3ContactConstraint* contactConstraints = color->contactConstraints;
	r3BodyState* states = context->states;

	// This is a dummy state to represent a static body because static bodies have no solver body.
	r3BodyState dummyState = r3_identityBodyState;

	// The last block might not be full
	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	float inv_h = context->inv_h;
	const float contactSpeed = context->world->contactSpeed;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		r3ContactConstraint* contactConstraint = contactConstraints + i;
		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		r3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		r3Matrix3 iB = contactConstraint->invIB;

		r3BodyState* stateA = indexA == R3_NULL_INDEX ? &dummyState : states + indexA;
		r3Vec3 vA = stateA->linearVelocity;
		r3Vec3 wA = stateA->angularVelocity;
		r3Quat dqA = stateA->deltaRotation;

		r3BodyState* stateB = indexB == R3_NULL_INDEX ? &dummyState : states + indexB;
		r3Vec3 vB = stateB->linearVelocity;
		r3Vec3 wB = stateB->angularVelocity;
		r3Quat dqB = stateB->deltaRotation;

		r3Vec3 dp = r3Sub( stateB->deltaPosition, stateA->deltaPosition );
		r3Softness softness = contactConstraint->softness;

		for ( int j = 0; j < manifoldCount; ++j )
		{
			r3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			r3Vec3 normal = constraint->normal;

			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				// Fixed anchor points for applying impulses
				r3Vec3 rA = cp->rA;
				r3Vec3 rB = cp->rB;

				// compute current separation
				// this is subject to round-off error if the anchor is far from the body center of mass
				r3Vec3 ds = r3Add( dp, r3Sub( r3RotateVector( dqB, rB ), r3RotateVector( dqA, rA ) ) );
				float s = r3Dot( ds, normal ) + cp->baseSeparation;

				float velocityBias;
				float massScale;
				float impulseScale;
				if ( s > 0.0f )
				{
					// speculative bias is positive
					velocityBias = s * inv_h;
					massScale = 1.0f;
					impulseScale = 0.0f;
				}
				else
				{
					// overlap bias is negative
					velocityBias = r3MaxFloat( softness.massScale * softness.biasRate * s, -contactSpeed );
					massScale = softness.massScale;
					impulseScale = softness.impulseScale;
				}

				// relative normal velocity at contact
				r3Vec3 vrA = r3Add( vA, r3Cross( wA, rA ) );
				r3Vec3 vrB = r3Add( vB, r3Cross( wB, rB ) );
				float vn = r3Dot( r3Sub( vrB, vrA ), normal );

				// incremental normal impulse
				float deltaImpulse = -cp->normalMass * ( massScale * vn + velocityBias ) - impulseScale * cp->normalImpulse;

				// clamp the accumulated impulse
				float newImpulse = r3MaxFloat( cp->normalImpulse + deltaImpulse, 0.0f );
				deltaImpulse = newImpulse - cp->normalImpulse;
				cp->normalImpulse = newImpulse;

				// apply normal impulse
				r3Vec3 P = r3MulSV( deltaImpulse, normal );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );

				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & r3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & r3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}
}

// Solve contacts: normal, friction and rolling resistance.
void r3SolveContacts_Mesh( r3SolverBlock block, r3StepContext* context )
{
	r3World* world = context->world;
	r3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	r3ContactConstraint* contactConstraints = color->contactConstraints;
	r3BodyState* states = context->states;

	// This is a dummy state to represent a static body because static bodies have no solver body.
	r3BodyState dummyState = r3_identityBodyState;

	// The last block might not be full
	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	float inv_h = context->inv_h;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		r3ContactConstraint* contactConstraint = contactConstraints + i;
		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		r3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		r3Matrix3 iB = contactConstraint->invIB;

		r3BodyState* stateA = indexA == R3_NULL_INDEX ? &dummyState : states + indexA;
		r3Vec3 vA = stateA->linearVelocity;
		r3Vec3 wA = stateA->angularVelocity;
		r3Quat dqA = stateA->deltaRotation;

		r3BodyState* stateB = indexB == R3_NULL_INDEX ? &dummyState : states + indexB;
		r3Vec3 vB = stateB->linearVelocity;
		r3Vec3 wB = stateB->angularVelocity;
		r3Quat dqB = stateB->deltaRotation;

		r3Vec3 dp = r3Sub( stateB->deltaPosition, stateA->deltaPosition );
		float friction = contactConstraint->friction;
		float rollingResistance = contactConstraint->rollingResistance;

		for ( int j = 0; j < manifoldCount; ++j )
		{
			r3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			r3Vec3 normal = constraint->normal;

			float totalNormalImpulse = 0.0f;
			float totalTwistLimit = 0.0f;

			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				// Fixed anchor points for applying impulses
				r3Vec3 rA = cp->rA;
				r3Vec3 rB = cp->rB;

				// compute current separation
				// this is subject to round-off error if the anchor is far from the body center of mass
				r3Vec3 ds = r3Add( dp, r3Sub( r3RotateVector( dqB, rB ), r3RotateVector( dqA, rA ) ) );
				float s = r3Dot( ds, normal ) + cp->baseSeparation;

				// speculative bias, zero when overlapped
				float velocityBias = s > 0.0f ? s * inv_h : 0.0f;

				// relative normal velocity at contact
				r3Vec3 vrA = r3Add( vA, r3Cross( wA, rA ) );
				r3Vec3 vrB = r3Add( vB, r3Cross( wB, rB ) );
				float vn = r3Dot( r3Sub( vrB, vrA ), normal );

				// incremental normal impulse
				float deltaImpulse = -cp->normalMass * ( vn + velocityBias );

				// clamp the accumulated impulse
				float newImpulse = r3MaxFloat( cp->normalImpulse + deltaImpulse, 0.0f );
				deltaImpulse = newImpulse - cp->normalImpulse;
				cp->normalImpulse = newImpulse;
				cp->totalNormalImpulse += newImpulse;
				totalNormalImpulse += newImpulse;
				totalTwistLimit += cp->leverArm * newImpulse;

				// apply normal impulse
				r3Vec3 P = r3MulSV( deltaImpulse, normal );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );

				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}

			// Central twist friction
			{
				float twistSpeed = r3Dot( constraint->normal, r3Sub( wB, wA ) );
				float maxImpulse = friction * totalTwistLimit;
				float deltaImpulse = -constraint->twistMass * twistSpeed;
				float oldImpulse = constraint->twistImpulse;
				constraint->twistImpulse = r3ClampFloat( oldImpulse + deltaImpulse, -maxImpulse, maxImpulse );
				deltaImpulse = constraint->twistImpulse - oldImpulse;

				wA = r3Sub( wA, r3MulMV( iA, r3MulSV( deltaImpulse, constraint->normal ) ) );
				wB = r3Add( wB, r3MulMV( iB, r3MulSV( deltaImpulse, constraint->normal ) ) );
			}

			// Rolling resistance
			if ( rollingResistance > 0.0f )
			{
				r3Vec3 deltaImpulse = r3Neg( r3MulMV( contactConstraint->rollingMass, r3Sub( wB, wA ) ) );
				r3Vec3 oldImpulse = constraint->rollingImpulse;
				constraint->rollingImpulse = r3Add( oldImpulse, deltaImpulse );

				float maxImpulse = rollingResistance * totalNormalImpulse;
				float magSqr = r3Dot( constraint->rollingImpulse, constraint->rollingImpulse );
				if ( magSqr > maxImpulse * maxImpulse + FLT_EPSILON )
				{
					constraint->rollingImpulse = r3MulSV( maxImpulse / sqrtf( magSqr ), constraint->rollingImpulse );
				}

				deltaImpulse = r3Sub( constraint->rollingImpulse, oldImpulse );

				wA = r3Sub( wA, r3MulMV( iA, deltaImpulse ) );
				wB = r3Add( wB, r3MulMV( iB, deltaImpulse ) );
			}

			// Central friction
			{
				r3Vec3 tangent1 = constraint->tangent1;
				r3Vec3 tangent2 = constraint->tangent2;

				// Fixed anchor points for applying impulses
				r3Vec3 rA = constraint->centerA;
				r3Vec3 rB = constraint->centerB;

				// Relative tangent velocity at contact
				r3Vec3 vrA = r3Add( vA, r3Cross( wA, rA ) );
				r3Vec3 vrB = r3Add( vB, r3Cross( wB, rB ) );
				r3Vec3 vr = r3Sub( vrB, vrA );
				r3Vec2 vt = {
					r3Dot( vr, tangent1 ) - constraint->tangentVelocity1,
					r3Dot( vr, tangent2 ) - constraint->tangentVelocity2,
				};

				// Incremental tangent impulse
				r3Vec2 tm = r3MulMV2( constraint->tangentMass, vt );
				r3Vec2 deltaImpulse = { -tm.x, -tm.y };
				r3Vec2 newImpulse = {
					constraint->frictionImpulse.x + deltaImpulse.x,
					constraint->frictionImpulse.y + deltaImpulse.y,
				};

				float maxImpulse = friction * totalNormalImpulse;

				// Clamp the accumulated impulse
				float lengthSquared = r3Dot2( newImpulse, newImpulse );
				if ( lengthSquared > maxImpulse * maxImpulse )
				{
					float scale = maxImpulse / sqrtf( lengthSquared );
					newImpulse.x *= scale;
					newImpulse.y *= scale;
				}
				deltaImpulse = r3Sub2( newImpulse, constraint->frictionImpulse );
				constraint->frictionImpulse = newImpulse;

				// Apply delta impulse
				r3Vec3 P = r3Blend2( deltaImpulse.x, tangent1, deltaImpulse.y, tangent2 );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );
				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & r3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & r3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}
}

void r3ApplyRestitution_Mesh( r3SolverBlock block, r3StepContext* context )
{
	r3TracyCZoneNC( restitution_mesh, "Restitution Mesh", r3_colorViolet, true );

	r3World* world = context->world;
	r3GraphColor* color = world->constraintGraph.colors + block.colorIndex;
	r3ContactConstraint* contactConstraints = color->contactConstraints;
	r3BodyState* states = context->states;

	float threshold = world->restitutionThreshold;
	float inv_h = context->inv_h;
	bool propagate = world->enableRestitutionPropagation;

	r3BodyState dummyState = r3_identityBodyState;

	int startIndex = block.startIndex;
	int endIndex = startIndex + block.count;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		r3ContactConstraint* contactConstraint = contactConstraints + i;
		float restitution = contactConstraint->restitution;
		if ( propagate == false && restitution == 0.0f )
		{
			continue;
		}

		int manifoldCount = contactConstraint->manifoldCount;

		int indexA = contactConstraint->indexA;
		int indexB = contactConstraint->indexB;

		float mA = contactConstraint->invMassA;
		r3Matrix3 iA = contactConstraint->invIA;
		float mB = contactConstraint->invMassB;
		r3Matrix3 iB = contactConstraint->invIB;

		r3BodyState* stateA = indexA == R3_NULL_INDEX ? &dummyState : states + indexA;
		r3Vec3 vA = stateA->linearVelocity;
		r3Vec3 wA = stateA->angularVelocity;
		r3Quat dqA = stateA->deltaRotation;

		r3BodyState* stateB = indexB == R3_NULL_INDEX ? &dummyState : states + indexB;
		r3Vec3 vB = stateB->linearVelocity;
		r3Vec3 wB = stateB->angularVelocity;
		r3Quat dqB = stateB->deltaRotation;

		r3Vec3 dp = r3Sub( stateB->deltaPosition, stateA->deltaPosition );

		for ( int j = 0; j < manifoldCount; ++j )
		{
			r3ManifoldConstraint* constraint = contactConstraint->constraints + j;

			int pointCount = constraint->pointCount;
			r3Vec3 normal = constraint->normal;

			for ( int pointIndex = 0; pointIndex < pointCount; ++pointIndex )
			{
				r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;

				r3Vec3 rA = cp->rA;
				r3Vec3 rB = cp->rB;

				// The total normal impulse is 0 for speculative points.
				float compressionImpulse = cp->totalNormalImpulse - cp->restitutionImpulse;
				bool armed = restitution > 0.0f && cp->relativeVelocity < -threshold && compressionImpulse > 0.0f;

				float velocityBias;
				if ( armed )
				{
					velocityBias = restitution * cp->relativeVelocity;
				}
				else
				{
					r3Vec3 ds = r3Add( dp, r3Sub( r3RotateVector( dqB, rB ), r3RotateVector( dqA, rA ) ) );
					float s = r3Dot( ds, normal ) + cp->baseSeparation;

					velocityBias = s > 0.0f ? s * inv_h : 0.0f;
				}

				r3Vec3 vrA = r3Add( vA, r3Cross( wA, rA ) );
				r3Vec3 vrB = r3Add( vB, r3Cross( wB, rB ) );
				float vn = r3Dot( r3Sub( vrB, vrA ), normal );

				float impulse = -cp->normalMass * ( vn + velocityBias );

				float newImpulse = r3MaxFloat( cp->normalImpulse + impulse, 0.0f );
				impulse = newImpulse - cp->normalImpulse;

				float approachImpulse = r3MinFloat( r3MaxFloat( -cp->normalMass * vn, 0.0f ), r3MaxFloat( impulse, 0.0f ) );

				if ( armed )
				{
					// Poisson kinetic restitution guarantees no energy gain.
					float allowance = restitution * ( compressionImpulse + approachImpulse ) - cp->restitutionImpulse;
					impulse = r3MinFloat( impulse, approachImpulse + r3MaxFloat( allowance, 0.0f ) );
				}

				cp->normalImpulse += impulse;
				cp->restitutionImpulse += impulse - approachImpulse;
				cp->totalNormalImpulse += impulse;

				r3Vec3 P = r3MulSV( impulse, normal );
				vA = r3MulSub( vA, mA, P );
				wA = r3Sub( wA, r3MulMV( iA, r3Cross( rA, P ) ) );

				vB = r3MulAdd( vB, mB, P );
				wB = r3Add( wB, r3MulMV( iB, r3Cross( rB, P ) ) );
			}
		}

		if ( stateA->flags & r3_dynamicFlag )
		{
			stateA->linearVelocity = vA;
			stateA->angularVelocity = wA;
		}

		if ( stateB->flags & r3_dynamicFlag )
		{
			stateB->linearVelocity = vB;
			stateB->angularVelocity = wB;
		}
	}

	r3TracyCZoneEnd( restitution_mesh );
}

// Don't need to use spans for colors for this because the constraint to contact association
// is already linked by pointer.
void r3StoreImpulses_Mesh( r3SolverBlock block, r3StepContext* context, int workerIndex )
{
	r3World* world = context->world;

	R3_ASSERT( block.blockType == r3_overflowBlock );
	r3GraphColor* overflow = world->constraintGraph.colors + R3_OVERFLOW_INDEX;
	r3ContactPrepareSpan* spans = context->overflowSpans;
	r3ContactConstraint* base = overflow->contactConstraints;

	r3TaskContext* taskContext = world->taskContexts.data + workerIndex;
	r3BitSet* hitEventBitSet = &taskContext->hitEventBitSet;
	bool hasHitEvents = taskContext->hasHitEvents;
	float negHitThreshold = -world->hitEventThreshold;

	int index = block.startIndex;
	int endIndex = block.startIndex + block.count;

	// Find color for start index. Linear search but fast.
	int colorIndex = 0;
	while ( spans[colorIndex + 1].start <= index )
	{
		colorIndex += 1;
	}

	// Loop over block
	while ( index < endIndex )
	{
		int colorStart = spans[colorIndex].start;
		int colorEndIndex = r3MinInt( spans[colorIndex + 1].start, endIndex );

		// Loop over color
		for ( ; index < colorEndIndex; ++index )
		{
			r3ContactConstraint* contactConstraint = base + index;

			int localIndex = index - colorStart;
			R3_UNUSED( localIndex );
			R3_ASSERT( 0 <= localIndex && localIndex < spans[colorIndex].count );

			// Having this contact pointer simplifies impulse storage
			r3Contact* contact = contactConstraint->contact;
			R3_ASSERT( contact != NULL );
			if ( !r3UsesClassicalContact( contact, world->relativityMode,
										  world->relativityFallbackPolicy ) )
			{
				continue;
			}

			// Catches the wrong-(base, spans) pairing: the contact pointer stashed by
			// r3PrepareContacts_Mesh at this flat slot must reference the same contact
			// the span at this slot describes.
			R3_VALIDATE( contact->contactId == spans[colorIndex].contacts[localIndex].contactId );

			int manifoldCount = contactConstraint->manifoldCount;
			R3_ASSERT( manifoldCount == contact->manifoldCount );

			bool checkHitEvents = ( contact->flags & r3_simEnableHitEvent ) != 0;
			bool flagged = false;

			for ( int manifoldIndex = 0; manifoldIndex < manifoldCount; ++manifoldIndex )
			{
				r3Manifold* manifold = contact->manifolds + manifoldIndex;
				r3ManifoldConstraint* constraint = contactConstraint->constraints + manifoldIndex;
				manifold->twistImpulse = constraint->twistImpulse;
				manifold->frictionImpulse = r3Blend2( constraint->frictionImpulse.x, constraint->tangent1,
													  constraint->frictionImpulse.y, constraint->tangent2 );
				manifold->rollingImpulse = constraint->rollingImpulse;

				int count = constraint->pointCount;
				R3_ASSERT( count == manifold->pointCount );
				for ( int pointIndex = 0; pointIndex < count; ++pointIndex )
				{
					r3ManifoldConstraintPoint* cp = constraint->points + pointIndex;
					r3ManifoldPoint* mp = manifold->points + pointIndex;
					mp->normalImpulse = cp->normalImpulse;
					mp->totalNormalImpulse = cp->totalNormalImpulse;

					if ( checkHitEvents && flagged == false && mp->normalVelocity < negHitThreshold &&
						 mp->totalNormalImpulse > 0.0f )
					{
						r3SetBit( hitEventBitSet, contact->contactId );
						hasHitEvents = true;
						flagged = true;
					}
				}
			}
		}

		// Advance to next color
		colorIndex += 1;
	}

	taskContext->hasHitEvents = hasHitEvents;
}

void r3PrepareContacts_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	R3_ASSERT( color->contacts.count <= UINT16_MAX );
	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3PrepareContacts_Mesh( block, context );
}

void r3WarmStartContacts_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3WarmStartContacts_Mesh( block, context );
}

void r3PushContacts_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3PushContacts_Mesh( block, context );
}

void r3SolveContacts_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3SolveContacts_Mesh( block, context );
}

void r3ApplyRestitution_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3ApplyRestitution_Mesh( block, context );
}

void r3StoreImpulses_Overflow( r3StepContext* context )
{
	r3ConstraintGraph* graph = context->graph;
	r3GraphColor* color = graph->colors + R3_OVERFLOW_INDEX;

	uint16_t count = (uint16_t)color->contacts.count;
	if ( count == 0 )
	{
		return;
	}

	r3SolverBlock block = {
		.startIndex = 0,
		.count = count,
		.blockType = r3_overflowBlock,
		.colorIndex = R3_OVERFLOW_INDEX,
	};

	r3StoreImpulses_Mesh( block, context, 0 );
}

void r3PrepareContacts_Convex( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3PrepareContacts_ConvexW8( block, context );
		return;
	}
#endif

	r3PrepareContacts_ConvexW4( block, context );
}

void r3WarmStartContacts_Convex( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3WarmStartContacts_ConvexW8( block, context );
		return;
	}
#endif

	r3WarmStartContacts_ConvexW4( block, context );
}

void r3PushContacts_Convex( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3PushContacts_ConvexW8( block, context );
		return;
	}
#endif

	r3PushContacts_ConvexW4( block, context );
}

void r3SolveContacts_Convex( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3SolveContacts_ConvexW8( block, context );
		return;
	}
#endif

	r3SolveContacts_ConvexW4( block, context );
}

void r3ApplyRestitution_Convex( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3ApplyRestitution_ConvexW8( block, context );
		return;
	}
#endif

	r3ApplyRestitution_ConvexW4( block, context );
}

void r3StoreImpulses_Convex( r3SolverBlock block, r3StepContext* context, int workerIndex )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3StoreImpulses_ConvexW8( block, context, workerIndex );
		return;
	}
#endif

	r3StoreImpulses_ConvexW4( block, context, workerIndex );
}

int r3GetWideContactConstraintByteCount( int simdWidth )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return r3GetWideContactConstraintByteCountW8();
	}
#else
	R3_UNUSED( simdWidth );
#endif

	return r3GetWideContactConstraintByteCountW4();
}

void r3PrepareContacts_MeshWide( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3PrepareContacts_MeshWideW8( block, context );
		return;
	}
#endif

	r3PrepareContacts_MeshWideW4( block, context );
}

void r3WarmStartContacts_MeshWide( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3WarmStartContacts_MeshWideW8( block, context );
		return;
	}
#endif

	r3WarmStartContacts_MeshWideW4( block, context );
}

void r3PushContacts_MeshWide( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3PushContacts_MeshWideW8( block, context );
		return;
	}
#endif

	r3PushContacts_MeshWideW4( block, context );
}

void r3SolveContacts_MeshWide( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3SolveContacts_MeshWideW8( block, context );
		return;
	}
#endif

	r3SolveContacts_MeshWideW4( block, context );
}

void r3ApplyRestitution_MeshWide( r3SolverBlock block, r3StepContext* context )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3ApplyRestitution_MeshWideW8( block, context );
		return;
	}
#endif

	r3ApplyRestitution_MeshWideW4( block, context );
}

void r3StoreImpulses_MeshWide( r3SolverBlock block, r3StepContext* context, int workerIndex )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( context->world->simdWidth == 8 )
	{
		r3StoreImpulses_MeshWideW8( block, context, workerIndex );
		return;
	}
#endif

	r3StoreImpulses_MeshWideW4( block, context, workerIndex );
}

int r3GetWideMeshConstraintByteCount( int simdWidth )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return r3GetWideMeshConstraintByteCountW8();
	}
#else
	R3_UNUSED( simdWidth );
#endif

	return r3GetWideMeshConstraintByteCountW4();
}

int r3GetWideMeshManifoldByteCount( int simdWidth )
{
#if defined( R3_SIMD_HAS_WIDTH_8 )
	if ( simdWidth == 8 )
	{
		return r3GetWideMeshManifoldByteCountW8();
	}
#else
	R3_UNUSED( simdWidth );
#endif

	return r3GetWideMeshManifoldByteCountW4();
}
