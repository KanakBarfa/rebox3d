// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "relativistic_sphere.h"

r3RelativisticSphere r3MakeRelativisticSphere( double radius, r3Vec3d velocity,
											   double inverseGamma )
{
	double speed = r3Length3d( velocity );
	if ( speed == 0.0 || inverseGamma == 1.0 )
	{
		return (r3RelativisticSphere){ { 1.0, 0.0, 0.0 }, radius, 1.0 };
	}

	return (r3RelativisticSphere){ r3Scale3d( 1.0 / speed, velocity ), radius, inverseGamma };
}

static r3Vec3d r3Cross3d( r3Vec3d a, r3Vec3d b )
{
	return (r3Vec3d){ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

r3Vec3d r3RelativisticSphereSupport( r3RelativisticSphere sphere, r3Vec3d direction )
{
	// For the symmetric contraction C, the support of C applied to a rest sphere is
	// radius * C^2 * direction / |C * direction|. Keep the two projections separate to
	// preserve the small axial term at high gamma.
	r3Vec3d axis = sphere.axis;
	r3Vec3d transverse = r3Cross3d( axis, r3Cross3d( direction, axis ) );
	double axial = sphere.inverseGamma * r3Dot3d( direction, axis );
	double length = sqrt( r3Dot3d( transverse, transverse ) + axial * axial );
	if ( length == 0.0 )
	{
		return (r3Vec3d){ 0.0, 0.0, 0.0 };
	}

	r3Vec3d transformed = r3Add3d( transverse, r3Scale3d( sphere.inverseGamma * axial, axis ) );
	return r3Scale3d( sphere.radius / length, transformed );
}

static float r3SphereBound( double center, double offset, bool upper )
{
	double sum = center + offset;
	float bound = (float)sum;
	// Recover the addition error when the sum equals a float exactly. This keeps an
	// extent smaller than a double world-position ULP from disappearing.
	double added = sum - center;
	double error = ( center - ( sum - added ) ) + ( offset - added );
	double difference = bound == sum ? -error : (double)bound - sum;
	if ( upper ? difference < 0.0 : difference > 0.0 )
	{
		return nextafterf( bound, upper ? INFINITY : -INFINITY );
	}
	return bound;
}

r3AABB r3ComputeRelativisticSphereAABB( r3RelativisticSphere sphere, r3Pos center )
{
	r3Vec3d axis = sphere.axis;
	r3Vec3d contractedAxis = r3Scale3d( sphere.inverseGamma, axis );
	// Each extent is radius * |C * e_i|. Express the transverse part without subtracting
	// nearly equal squares, so a high gamma cannot erase a small axial extent.
	double xx = axis.x * axis.x;
	double yy = axis.y * axis.y;
	double zz = axis.z * axis.z;
	double x = sphere.radius * sqrt( yy + zz + contractedAxis.x * contractedAxis.x );
	double y = sphere.radius * sqrt( xx + zz + contractedAxis.y * contractedAxis.y );
	double z = sphere.radius * sqrt( xx + yy + contractedAxis.z * contractedAxis.z );
	return (r3AABB){
		{ r3SphereBound( center.x, -x, false ), r3SphereBound( center.y, -y, false ),
		  r3SphereBound( center.z, -z, false ) },
		{ r3SphereBound( center.x, x, true ), r3SphereBound( center.y, y, true ),
		  r3SphereBound( center.z, z, true ) },
	};
}

typedef struct r3SphereContactPlane
{
	double aLongitudinalSquared;
	double bLongitudinalSquared;
	double bxx, bxy, byy;
} r3SphereContactPlane;

typedef struct r3SphereContactMetric
{
	r3Vec3d gradient;
	double distanceSquared;
} r3SphereContactMetric;

static double r3DifferenceOfProducts( double a, double b, double c, double d )
{
	double product = c * d;
	return fma( a, b, -product ) + fma( -c, d, product );
}

static r3Vec3d r3SphereCrossAxes( r3Vec3d a, r3Vec3d b )
{
	// Retain the angle between nearly parallel axes despite cancellation in the cross product.
	return (r3Vec3d){
		r3DifferenceOfProducts( a.y, b.z, a.z, b.y ),
		r3DifferenceOfProducts( a.z, b.x, a.x, b.z ),
		r3DifferenceOfProducts( a.x, b.y, a.y, b.x ),
	};
}

static r3SphereContactMetric r3EvaluateSphereContactMetric( r3SphereContactPlane plane, r3Vec3d d,
															double weightA, double weightB )
{
	// In this basis the 2-by-2 block acts on the axes' plane and the perpendicular eigenvalue
	// is weightA + weightB. Expand the determinant into positive terms so the small longitudinal
	// axes survive even when Qxx * Qyy - Qxy^2 would cancel.
	double qyy = weightA + weightB * plane.byy;
	double ratio = ( weightB * plane.bxy ) / qyy;
	double determinant =
		weightA * weightA * plane.aLongitudinalSquared +
		weightA * weightB * ( plane.aLongitudinalSquared * plane.byy + plane.bxx ) +
		weightB * weightB * plane.bLongitudinalSquared;
	double residual = fma( -ratio, d.y, d.x );
	double x = residual / ( determinant / qyy );
	double y = fma( -ratio, x, d.y / qyy );
	double z = d.z / ( weightA + weightB );
	double distanceSquared = residual * x + d.y * ( d.y / qyy ) + d.z * z;
	return (r3SphereContactMetric){ { x, y, z }, distanceSquared };
}

static r3RelativisticSphereContact r3ClassifySphereContact( double scaleSquared, r3Vec3d gradient )
{
	const double tolerance = 64.0 * DBL_EPSILON;
	r3RelativisticSphereContactType type = r3_sphereTouching;
	if ( scaleSquared > 1.0 + tolerance )
	{
		type = r3_sphereSeparated;
	}
	else if ( scaleSquared < 1.0 - tolerance )
	{
		type = r3_sphereOverlapping;
	}

	r3Vec3d normal = { 0.0, 0.0, 0.0 };
	double length = hypot( hypot( gradient.x, gradient.y ), gradient.z );
	if ( length > 0.0 )
	{
		normal = (r3Vec3d){ gradient.x / length, gradient.y / length, gradient.z / length };
	}
	return (r3RelativisticSphereContact){ normal, scaleSquared, type };
}

r3RelativisticSphereContact r3ComputeRelativisticSphereContact( r3RelativisticSphere a,
																r3RelativisticSphere b,
																r3Vec3d centerBMinusA )
{
	r3Vec3d displacement = centerBMinusA;
	bool coincident = displacement.x == 0.0 && displacement.y == 0.0 && displacement.z == 0.0;
	double totalRadius = a.radius + b.radius;
	if ( totalRadius == 0.0 )
	{
		if ( coincident )
		{
			return (r3RelativisticSphereContact){ { 0.0, 0.0, 0.0 }, 0.0, r3_sphereTouching };
		}
		return r3ClassifySphereContact( INFINITY, displacement );
	}
	if ( coincident || ( a.inverseGamma == 1.0 && b.inverseGamma == 1.0 ) )
	{
		r3Vec3d scaledDisplacement = r3Scale3d( 1.0 / totalRadius, displacement );
		return r3ClassifySphereContact( r3Dot3d( scaledDisplacement, scaledDisplacement ),
										displacement );
	}

	// Anchor the basis at the more contracted finite sphere. A point's axis is immaterial.
	if ( a.radius == 0.0 || ( b.radius > 0.0 && b.inverseGamma < a.inverseGamma ) )
	{
		r3RelativisticSphere swap = a;
		a = b;
		b = swap;
	}

	r3Vec3d basisX = a.axis;
	r3Vec3d cross = r3SphereCrossAxes( basisX, b.axis );
	double sine = r3Length3d( cross );
	double cosine = 1.0;
	if ( sine == 0.0 || b.radius == 0.0 || b.inverseGamma == 1.0 )
	{
		r3Vec3d reference = fabs( basisX.x ) <= fabs( basisX.y ) ? (r3Vec3d){ 1.0, 0.0, 0.0 }
																 : (r3Vec3d){ 0.0, 1.0, 0.0 };
		cross = r3Cross3d( basisX, reference );
		sine = 0.0;
	}
	else
	{
		cosine = r3Dot3d( basisX, b.axis );
	}
	r3Vec3d basisZ = r3Scale3d( 1.0 / r3Length3d( cross ), cross );
	r3Vec3d basisY = r3Cross3d( basisZ, basisX );
	r3Vec3d d = { r3Dot3d( displacement, basisX ), r3Dot3d( displacement, basisY ),
				  r3Dot3d( displacement, basisZ ) };

	double aLongitudinalSquared = a.inverseGamma * a.inverseGamma;
	double bLongitudinalSquared = b.inverseGamma * b.inverseGamma;
	r3SphereContactPlane plane = {
		aLongitudinalSquared,
		bLongitudinalSquared,
		sine * sine + bLongitudinalSquared * cosine * cosine,
		( bLongitudinalSquared - 1.0 ) * sine * cosine,
		cosine * cosine + bLongitudinalSquared * sine * sine,
	};
	double aRadiusSquared = a.radius * a.radius;
	double bRadiusSquared = b.radius * b.radius;
	r3SphereContactMetric metric;
	double scaleSquared;

	if ( b.radius == 0.0 )
	{
		metric = r3EvaluateSphereContactMetric( plane, d, aRadiusSquared, 0.0 );
		scaleSquared = metric.distanceSquared;
	}
	else
	{
		// Perram–Wertheim contact function (doi:10.1016/0021-9991(85)90171-8).
		// Maximize lambda * (1 - lambda) * d^T * Q^-1 * d for Q the weighted sum of the
		// two ellipsoid forms. Search in the radius-scaled odds t = (rB/rA)*lambda/(1-lambda).
		// The derivative changes sign at t = |C_A Q^-1 d| / |C_B Q^-1 d|, so the extreme
		// contraction factors bound t. Geometric bisection resolves even very unequal radii.
		double lo = a.inverseGamma;
		double hi = 1.0 / b.inverseGamma;
		for ( int i = 0;; ++i )
		{
			double t = sqrt( lo ) * sqrt( hi );
			double sum = b.radius + t * a.radius;
			double lambda = t * a.radius / sum;
			double complement = b.radius / sum;
			metric = r3EvaluateSphereContactMetric( plane, d, complement * aRadiusSquared,
													lambda * bRadiusSquared );
			scaleSquared = lambda * complement * metric.distanceSquared;
			if ( i == 59 || t <= lo || t >= hi )
			{
				break;
			}

			r3Vec3d u = metric.gradient;
			double aAxial = a.inverseGamma * u.x;
			double bAxial = b.inverseGamma * fma( cosine, u.x, sine * u.y );
			double bTransverse = fma( -sine, u.x, cosine * u.y );
			double widthA = aAxial * aAxial + u.y * u.y + u.z * u.z;
			double widthB = bAxial * bAxial + bTransverse * bTransverse + u.z * u.z;
			if ( widthA > ( t * t ) * widthB )
			{
				lo = t;
			}
			else
			{
				hi = t;
			}
		}
	}

	r3Vec3d gradient =
		r3Add3d( r3Scale3d( metric.gradient.x, basisX ), r3Scale3d( metric.gradient.y, basisY ) );
	gradient = r3Add3d( gradient, r3Scale3d( metric.gradient.z, basisZ ) );
	return r3ClassifySphereContact( scaleSquared, gradient );
}

static r3RelativisticSphereContact r3EvaluateSphereSweepContact( r3RelativisticSphereMotion a,
																 r3RelativisticSphereMotion b,
																 r3Vec3d relativeDisplacement,
																 r3Vec3d relativeVelocity,
																 double time )
{
	r3Vec3d centerBMinusA = r3Add3d( relativeDisplacement, r3Scale3d( time, relativeVelocity ) );
	return r3ComputeRelativisticSphereContact( a.sphere, b.sphere, centerBMinusA );
}

static double r3MinimizeSphereSweepScale( r3RelativisticSphereMotion a,
										  r3RelativisticSphereMotion b,
										  r3Vec3d relativeDisplacement, r3Vec3d relativeVelocity,
										  double maxTime, double* minimumValue )
{
	// The contact scale is quasiconvex in the center displacement because its sublevel sets
	// are scaled copies of the convex Minkowski difference. Along a line it is therefore
	// unimodal, and golden-section search brackets the global minimum even for a grazing pass.
	const double inversePhi = 0.61803398874989484820;
	double lo = 0.0;
	double hi = maxTime;
	double c = hi - inversePhi * ( hi - lo );
	double d = lo + inversePhi * ( hi - lo );
	double fc = r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, c )
					.scaleSquared;
	double fd = r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, d )
					.scaleSquared;
	for ( int i = 0; i < 128; ++i )
	{
		if ( fc <= fd )
		{
			hi = d;
			d = c;
			fd = fc;
			c = hi - inversePhi * ( hi - lo );
			fc = r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, c )
					 .scaleSquared;
		}
		else
		{
			lo = c;
			c = d;
			fc = fd;
			d = lo + inversePhi * ( hi - lo );
			fd = r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, d )
					 .scaleSquared;
		}
		if ( hi - lo <= 8.0 * DBL_EPSILON * ( fabs( lo ) + fabs( hi ) ) )
		{
			break;
		}
	}

	double bestTime = c;
	double bestValue = fc;
	if ( fd < bestValue )
	{
		bestTime = d;
		bestValue = fd;
	}
	double candidate =
		r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, lo )
			.scaleSquared;
	if ( candidate < bestValue )
	{
		bestTime = lo;
		bestValue = candidate;
	}
	candidate = r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, hi )
					.scaleSquared;
	if ( candidate < bestValue )
	{
		bestTime = hi;
		bestValue = candidate;
	}
	candidate =
		r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, maxTime )
			.scaleSquared;
	if ( candidate < bestValue )
	{
		bestTime = maxTime;
		bestValue = candidate;
	}
	*minimumValue = bestValue;
	return bestTime;
}

static double r3FindSphereSweepEntry( r3RelativisticSphereMotion a, r3RelativisticSphereMotion b,
									  r3Vec3d relativeDisplacement, r3Vec3d relativeVelocity,
									  double insideTime, double tolerance )
{
	// The initial time is outside and insideTime is inside, so bisection converges to the
	// first crossing even when the overlap interval is extremely short.
	double outsideTime = 0.0;
	for ( int i = 0; i < 128; ++i )
	{
		double midTime = 0.5 * ( outsideTime + insideTime );
		if ( midTime <= outsideTime || midTime >= insideTime )
		{
			break;
		}
		double scaleSquared =
			r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, midTime )
				.scaleSquared;
		if ( scaleSquared <= 1.0 + tolerance )
		{
			insideTime = midTime;
		}
		else
		{
			outsideTime = midTime;
		}
	}
	return 0.5 * ( outsideTime + insideTime );
}

r3RelativisticSphereSweep r3ComputeRelativisticSphereSweep( r3RelativisticSphereMotion a,
															r3RelativisticSphereMotion b,
															double maxTime )
{
	r3RelativisticSphereSweep result = { 0 };
	if ( !( maxTime >= 0.0 ) )
	{
		return result;
	}

	const double tolerance = 64.0 * DBL_EPSILON;
	r3Vec3d relativeDisplacement = r3Sub3d( b.center, a.center );
	r3Vec3d relativeVelocity = r3Sub3d( b.velocity, a.velocity );
	double speedSquared = r3Dot3d( relativeVelocity, relativeVelocity );
	// Reject by the uncontracted bounding spheres before evaluating the contact metric.
	double closestTime = speedSquared > 0.0
							 ? -r3Dot3d( relativeDisplacement, relativeVelocity ) / speedSquared
							 : 0.0;
	closestTime = fmax( 0.0, fmin( maxTime, closestTime ) );
	r3Vec3d closestDisplacement =
		r3Add3d( relativeDisplacement, r3Scale3d( closestTime, relativeVelocity ) );
	double boundingRadius = a.sphere.radius + b.sphere.radius;
	if ( boundingRadius > 0.0 &&
		 r3Length3d( closestDisplacement ) > boundingRadius * ( 1.0 + tolerance ) )
	{
		return result;
	}

	r3RelativisticSphereContact initial =
		r3ComputeRelativisticSphereContact( a.sphere, b.sphere, relativeDisplacement );
	if ( initial.scaleSquared <= 1.0 + tolerance )
	{
		result.hit = true;
		result.initialScaleSquared = initial.scaleSquared;
		result.normal = initial.normal;
		return result;
	}
	if ( maxTime == 0.0 )
	{
		return result;
	}

	if ( a.sphere.radius == 0.0 && b.sphere.radius == 0.0 )
	{
		// Zero-radius pairs only touch when the centers coincide. Treat a line that passes
		// within rounding of the origin as contact and report the closest-approach time.
		if ( speedSquared == 0.0 )
		{
			return result;
		}
		double time = -r3Dot3d( relativeDisplacement, relativeVelocity ) / speedSquared;
		if ( time < 0.0 || time > maxTime )
		{
			return result;
		}
		r3Vec3d residual = r3Add3d( relativeDisplacement, r3Scale3d( time, relativeVelocity ) );
		double travel =
			r3Length3d( relativeDisplacement ) + r3Length3d( relativeVelocity ) * maxTime;
		if ( r3Length3d( residual ) <= tolerance * travel )
		{
			result.hit = true;
			result.time = time;
		}
		return result;
	}

	if ( speedSquared == 0.0 )
	{
		return result;
	}

	double minimumScaleSquared;
	double minimumTime = r3MinimizeSphereSweepScale( a, b, relativeDisplacement, relativeVelocity,
													 maxTime, &minimumScaleSquared );
	if ( !( minimumScaleSquared <= 1.0 + tolerance ) )
	{
		return result;
	}

	// If the minimum just touches, distinguish grazing from a crossing clipped at the
	// horizon. Use the terminal slope because nearly equal scale samples can put the
	// numerical minimum slightly inside the interval even for an endpoint impact.
	if ( minimumScaleSquared >= 1.0 - tolerance )
	{
		r3Vec3d terminalNormal =
			r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, maxTime )
				.normal;
		result.grazing =
			r3Dot3d( relativeVelocity, terminalNormal ) >= -sqrt( tolerance * speedSquared );
	}
	double entryTime = result.grazing
						   ? minimumTime
						   : r3FindSphereSweepEntry( a, b, relativeDisplacement, relativeVelocity,
													 minimumTime, tolerance );
	result.hit = true;
	result.time = entryTime;
	result.normal =
		r3EvaluateSphereSweepContact( a, b, relativeDisplacement, relativeVelocity, entryTime )
			.normal;
	return result;
}

// Timelike deficit w - p_parallel. Use the mass shell to avoid cancellation in a fast
// forward boost. The opposite sign is already well conditioned.
static double r3MomentumDeficit( double w, double parallel, r3Vec3d transverse,
								 double restMomentum )
{
	if ( parallel <= 0.0 )
	{
		return w - parallel;
	}

	return ( restMomentum * restMomentum + r3Dot3d( transverse, transverse ) ) / ( w + parallel );
}

static double r3RestHeatFromCOMShare( double share, double coldW, double restMomentum, double c )
{
	// Delta(m c)^2 = (coldW + share)^2 - coldW^2, at fixed outgoing COM momentum.
	double deltaSquared = share * ( 2.0 * coldW + share );
	double hotRestMomentum = sqrt( restMomentum * restMomentum + deltaSquared );
	return c * ( deltaSquared / ( hotRestMomentum + restMomentum ) );
}

bool r3ResolveRelativisticSphereImpact( r3Vec4d* a, double massA, r3Vec4d* b, double massB,
										double speedOfLight, r3Vec3d labNormal, double restitution,
										double heat[2] )
{
	r3Vec3d pA = r3SpatialMomentum( *a );
	r3Vec3d pB = r3SpatialMomentum( *b );
	r3Vec3d total = r3Add3d( pA, pB );
	double totalW = a->w + b->w;
	double totalLength = r3Length3d( total );
	r3Vec3d axis = { 0.0, 0.0, 0.0 };
	if ( totalLength > 0.0 )
	{
		axis = r3Scale3d( 1.0 / totalLength, total );
	}

	double parallelA = r3Dot3d( pA, axis );
	double parallelB = r3Dot3d( pB, axis );
	r3Vec3d transverseA = r3Sub3d( pA, r3Scale3d( parallelA, axis ) );
	r3Vec3d transverseB = r3Sub3d( pB, r3Scale3d( parallelB, axis ) );
	double restA = massA * speedOfLight;
	double restB = massB * speedOfLight;
	double deficitA = r3MomentumDeficit( a->w, parallelA, transverseA, restA );
	double deficitB = r3MomentumDeficit( b->w, parallelB, transverseB, restB );
	double deficitFraction = ( deficitA + deficitB ) / totalW;
	double inverseGamma = sqrt( deficitFraction * ( 2.0 - deficitFraction ) );

	// A lab impulse (n, betaCOM · n) has zero time component in the COM frame.
	// Its spatial part retains the transverse component and scales the parallel one by 1/gamma.
	double normalParallel = r3Dot3d( labNormal, axis );
	r3Vec3d normalAxial = r3Scale3d( normalParallel, axis );
	r3Vec3d normalCOM =
		r3Add3d( r3Sub3d( labNormal, normalAxial ), r3Scale3d( inverseGamma, normalAxial ) );
	double normalLength = r3Length3d( normalCOM );
	if ( normalLength == 0.0 )
	{
		return false;
	}
	normalCOM = r3Scale3d( 1.0 / normalLength, normalCOM );

	// p*_A = -p*_B. For fast boosts, compute the parallel numerator from the deficits.
	double fractionA = a->w / totalW;
	double fractionB = b->w / totalW;
	double parallelNumerator = fractionB * parallelA - fractionA * parallelB;
	if ( inverseGamma < 0.5 )
	{
		parallelNumerator = fractionA * deficitB - fractionB * deficitA;
	}
	r3Vec3d pCOM = r3Add3d(
		r3Sub3d( r3Scale3d( fractionB, transverseA ), r3Scale3d( fractionA, transverseB ) ),
		r3Scale3d( parallelNumerator / inverseGamma, axis ) );
	double normalMomentum = r3Dot3d( pCOM, normalCOM );
	if ( normalMomentum <= 64.0 * DBL_EPSILON * ( r3Length3d( pCOM ) + totalLength ) )
	{
		return false;
	}

	heat[0] = 0.0;
	heat[1] = 0.0;
	double impulseCOM = ( 1.0 + restitution ) * normalMomentum;
	r3Vec3d impulse = r3Scale3d( impulseCOM / normalLength, labNormal );
	if ( restitution < 1.0 )
	{
		r3Vec3d tangent = r3Sub3d( pCOM, r3Scale3d( normalMomentum, normalCOM ) );
		double outgoingCOMMomentum =
			r3Length3d( r3Sub3d( tangent, r3Scale3d( restitution * normalMomentum, normalCOM ) ) );
		double coldA = hypot( outgoingCOMMomentum, restA );
		double coldB = hypot( outgoingCOMMomentum, restB );
		double lostSquared =
			( 1.0 - restitution ) * ( 1.0 + restitution ) * normalMomentum * normalMomentum;
		double incomingCOMMomentum = r3Length3d( pCOM );
		double lostA = lostSquared / ( hypot( incomingCOMMomentum, restA ) + coldA );
		double lostB = lostSquared / ( hypot( incomingCOMMomentum, restB ) + coldB );
		double share = 0.5 * ( lostA + lostB );
		heat[0] = r3RestHeatFromCOMShare( share, coldA, restA, speedOfLight );
		heat[1] = r3RestHeatFromCOMShare( share, coldB, restB, speedOfLight );
		massA += ( heat[0] / speedOfLight ) / speedOfLight;
		massB += ( heat[1] / speedOfLight ) / speedOfLight;

		// B gains (share - lostB) in scaled COM energy. Its boosted spatial
		// transfer includes this time component in addition to the normal impulse.
		double beta = totalLength / totalW;
		impulse = r3Add3d( impulse, r3Scale3d( beta * ( share - lostB ) / inverseGamma, axis ) );
	}

	// B's spatial transfer is A's loss. Rebuild both lab energies on the hot mass shells.
	*a = r3MomentumFromSpatial( r3Sub3d( pA, impulse ), massA, speedOfLight );
	*b = r3MomentumFromSpatial( r3Add3d( pB, impulse ), massB, speedOfLight );
	return true;
}
