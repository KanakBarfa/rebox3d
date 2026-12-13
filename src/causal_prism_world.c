// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#include "causal_material.h"
#include "core.h"

#include "rebox3d/causal.h"

#include <float.h>
#include <limits.h>
#include <math.h>

typedef struct r3PrismWave
{
	double nullTime;
	double invariant;
} r3PrismWave;

typedef struct r3PrismFaceKnot
{
	double ct, x, beta;
	int incoming, outgoing;
} r3PrismFaceKnot;

typedef struct r3PrismFace
{
	r3PrismWave* waves; // Outgoing characteristic data, in increasing null time.
	int waveCount;
	int capacity;
	int arrived; // Index into the opposite face's wave list.
	double x;
	double ct;
	double beta;
	double rho;
	r3PrismFaceKnot* history;
	int historyCount, historyCapacity;
	bool connected;
	bool welded;
} r3PrismFace;

struct r3PrismWorld
{
	r3PrismFace* faces;
	int faceCount;
	double ct;
	double width, height;
};

static int r3PrismOutgoingDirection( int face )
{
	return face % 2 == 0 ? 1 : -1;
}

static double r3PrismFacePosition( const r3PrismFace* face, double ct )
{
	return fma( face->beta, ct - face->ct, face->x );
}

static void r3AppendPrismWave( r3PrismFace* face, double nullTime, double invariant )
{
	r3PrismWave* previous = face->waves + face->waveCount - 1;
	if ( previous->nullTime == nullTime )
	{
		previous->invariant = invariant;
		return;
	}
	if ( previous->invariant == invariant )
	{
		return;
	}
	if ( face->waveCount == face->capacity )
	{
		int nextCapacity = 2 * face->capacity;
		face->waves = R3_GROW( face->waves, (size_t)face->capacity, (size_t)nextCapacity );
		face->capacity = nextCapacity;
	}
	face->waves[face->waveCount++] = (r3PrismWave){ nullTime, invariant };
}

static void r3RecordPrismFace( r3PrismFace* face )
{
	r3PrismFaceKnot knot = { face->ct, face->x, face->beta, face->arrived, face->waveCount - 1 };
	if ( face->historyCount > 0 && face->history[face->historyCount - 1].ct == knot.ct )
	{
		face->history[face->historyCount - 1] = knot;
		return;
	}
	if ( face->historyCount == face->historyCapacity )
	{
		int capacity = 2 * face->historyCapacity;
		face->history = R3_GROW( face->history, (size_t)face->historyCapacity, (size_t)capacity );
		face->historyCapacity = capacity;
	}
	face->history[face->historyCount++] = knot;
}

r3PrismWorld* r3CreatePrismWorld( const r3PrismBodyDef* bodies, int bodyCount, double width,
								  double height )
{
	if ( bodies == NULL || bodyCount <= 0 ||
		 bodyCount > INT_MAX / ( 2 * (int)sizeof( r3PrismFace ) ) ||
		 !( isfinite( width ) && width > 0.0 && isfinite( height ) && height > 0.0 &&
			isfinite( width * height ) ) )
	{
		return NULL;
	}

	double previousRight = -INFINITY;
	for ( int i = 0; i < bodyCount; ++i )
	{
		const r3PrismBodyDef* def = bodies + i;
		double right =
			def->left + def->properLength * sqrt( ( 1.0 - def->beta ) * ( 1.0 + def->beta ) );
		if ( !( isfinite( def->left ) && fabs( def->beta ) < 1.0 && isfinite( right ) &&
				right > def->left && def->left >= previousRight &&
				isfinite( def->relaxedEnergyDensity ) && def->relaxedEnergyDensity > 0.0 ) )
		{
			return NULL;
		}
		if ( def->attachRight && ( i + 1 == bodyCount || right != bodies[i + 1].left ||
								   def->beta != bodies[i + 1].beta ) )
		{
			return NULL;
		}
		previousRight = right;
	}

	r3PrismWorld* world = r3Alloc( sizeof( *world ) );
	int count = 2 * bodyCount;
	r3PrismFace* faces = r3Alloc( (size_t)count * sizeof( *faces ) );
	*world = (r3PrismWorld){ .faces = faces, .faceCount = count, .width = width, .height = height };
	for ( int i = 0; i < bodyCount; ++i )
	{
		const r3PrismBodyDef* def = bodies + i;
		double eta = atanh( def->beta );
		double right =
			def->left + def->properLength * sqrt( ( 1.0 - def->beta ) * ( 1.0 + def->beta ) );
		for ( int j = 0; j < 2; ++j )
		{
			int index = 2 * i + j;
			r3PrismFace* face = world->faces + index;
			bool attached = j == 0 ? ( i > 0 && bodies[i - 1].attachRight ) : def->attachRight;
			r3PrismWave* waves = r3Alloc( 8 * sizeof( *waves ) );
			*face = (r3PrismFace){
				.waves = waves,
				.waveCount = 1,
				.capacity = 8,
				.x = j == 0 ? def->left : right,
				.beta = def->beta,
				.rho = def->relaxedEnergyDensity,
				.history = r3Alloc( 8 * sizeof( r3PrismFaceKnot ) ),
				.historyCapacity = 8,
				.connected = attached,
				.welded = attached,
			};
			face->waves[0] = (r3PrismWave){ -INFINITY, r3PrismOutgoingDirection( index ) * eta };
			r3RecordPrismFace( face );
		}
	}

	return world;
}

void r3DestroyPrismWorld( r3PrismWorld* world )
{
	if ( world == NULL )
	{
		return;
	}
	for ( int i = 0; i < world->faceCount; ++i )
	{
		r3Free( world->faces[i].waves, (size_t)world->faces[i].capacity * sizeof( r3PrismWave ) );
		r3Free( world->faces[i].history,
				(size_t)world->faces[i].historyCapacity * sizeof( r3PrismFaceKnot ) );
	}
	r3Free( world->faces, (size_t)world->faceCount * sizeof( *world->faces ) );
	r3Free( world, sizeof( *world ) );
}

double r3PrismWorld_GetTime( const r3PrismWorld* world )
{
	return world == NULL ? NAN : world->ct;
}

typedef struct r3PrismEvent
{
	double ct;
	int face;
	bool collision;
} r3PrismEvent;

static r3PrismEvent r3FindPrismEvent( const r3PrismWorld* world )
{
	r3PrismEvent event = { INFINITY, -1, false };
	for ( int i = 0; i < world->faceCount; ++i )
	{
		const r3PrismFace* face = world->faces + i;
		const r3PrismFace* source = world->faces + ( i ^ 1 );
		int next = face->arrived + 1;
		if ( next < source->waveCount )
		{
			int direction = r3PrismOutgoingDirection( i );
			double dt = ( source->waves[next].nullTime - ( face->ct + direction * face->x ) ) /
						( 1.0 + direction * face->beta );
			double ct = fmax( world->ct, face->ct + dt );
			if ( ct < event.ct )
			{
				event = (r3PrismEvent){ ct, i, false };
			}
		}
	}

	// Only the two faces forming a gap can collide. A welded or compressed
	// contact follows a shared trajectory and its next event is wave arrival.
	for ( int i = 1; i + 1 < world->faceCount; i += 2 )
	{
		const r3PrismFace* left = world->faces + i;
		const r3PrismFace* right = left + 1;
		if ( left->connected || left->beta <= right->beta )
		{
			continue;
		}
		double anchor = fmax( left->ct, right->ct );
		double gap = r3PrismFacePosition( right, anchor ) - r3PrismFacePosition( left, anchor );
		double ct = fmax( world->ct, anchor + gap / ( left->beta - right->beta ) );
		if ( ct < event.ct )
		{
			event = (r3PrismEvent){ ct, i, true };
		}
	}
	return event;
}

static double r3IncomingPrismInvariant( const r3PrismWorld* world, int face, r3PrismEvent event )
{
	int arrived = world->faces[face].arrived;
	arrived += event.face == face && !event.collision;
	return world->faces[face ^ 1].waves[arrived].invariant;
}

static bool r3CanUpdatePrismFace( const r3PrismFace* face, double outgoing, double beta,
								  double nullTime )
{
	const r3PrismWave* previous = face->waves + face->waveCount - 1;
	return fabs( outgoing ) < 0.5 * log( DBL_MAX ) && fabs( beta ) < 1.0 &&
		   face->historyCount < INT_MAX / ( 2 * (int)sizeof( r3PrismFaceKnot ) ) &&
		   isfinite( nullTime ) && nullTime >= previous->nullTime &&
		   ( face->waveCount < INT_MAX / ( 2 * (int)sizeof( r3PrismWave ) ) ||
			 outgoing == previous->invariant );
}

static bool r3ProcessPrismEvent( r3PrismWorld* world, r3PrismEvent event )
{
	int first = event.face;
	int last = first;
	r3PrismFace* hit = world->faces + event.face;
	if ( event.collision || hit->connected )
	{
		first = event.face - ( event.face % 2 == 0 );
		last = first + 1;
	}

	double x = r3PrismFacePosition( world->faces + first, event.ct );
	double eta[2];
	double incoming[2];
	for ( int i = first; i <= last; ++i )
	{
		int slot = i - first;
		incoming[slot] = r3IncomingPrismInvariant( world, i, event );
		eta[slot] = -r3PrismOutgoingDirection( i ) * incoming[slot];
	}
	bool connected = false;
	if ( first != last )
	{
		connected = world->faces[first].welded || eta[0] > eta[1];
		if ( connected )
		{
			eta[0] = r3MatchElasticTraction( eta[0], eta[1], world->faces[first].rho,
											 world->faces[last].rho );
			eta[1] = eta[0];
		}
	}

	double beta[2], outgoing[2], nullTime[2];
	for ( int i = first; i <= last; ++i )
	{
		int slot = i - first;
		int direction = r3PrismOutgoingDirection( i );
		beta[slot] = tanh( eta[slot] );
		outgoing[slot] = 2.0 * direction * eta[slot] + incoming[slot];
		nullTime[slot] = event.ct - direction * x;
		double otherFace = r3PrismFacePosition( world->faces + ( i ^ 1 ), event.ct );
		if ( !( direction * ( otherFace - x ) > 0.0 ) ||
			 !r3CanUpdatePrismFace( world->faces + i, outgoing[slot], beta[slot], nullTime[slot] ) )
		{
			return false;
		}
	}

	hit->arrived += !event.collision;
	for ( int i = first; i <= last; ++i )
	{
		int slot = i - first;
		r3PrismFace* face = world->faces + i;
		r3AppendPrismWave( face, nullTime[slot], outgoing[slot] );
		face->x = x;
		face->ct = event.ct;
		face->beta = beta[slot];
		face->connected = connected;
		r3RecordPrismFace( face );
	}
	world->ct = event.ct;
	return true;
}

r3PrismStepResult r3PrismWorld_StepTo( r3PrismWorld* world, double targetCT, int eventLimit )
{
	if ( world == NULL || !( isfinite( targetCT ) && targetCT >= world->ct ) || eventLimit <= 0 )
	{
		return r3_prismStepInvalid;
	}
	for ( int count = 0;; ++count )
	{
		r3PrismEvent event = r3FindPrismEvent( world );
		if ( event.ct > targetCT )
		{
			for ( int i = 0; i < world->faceCount; ++i )
			{
				if ( !isfinite( r3PrismFacePosition( world->faces + i, targetCT ) ) )
				{
					return r3_prismStepInvalid;
				}
			}
			world->ct = targetCT;
			return r3_prismStepComplete;
		}
		if ( count == eventLimit )
		{
			return r3_prismStepEventLimit;
		}
		if ( !r3ProcessPrismEvent( world, event ) )
		{
			return r3_prismStepInvalid;
		}
	}
}

bool r3PrismWorld_GetBounds( const r3PrismWorld* world, int bodyIndex, r3PrismBodyBounds* bounds )
{
	if ( world == NULL || bounds == NULL || bodyIndex < 0 || bodyIndex >= world->faceCount / 2 )
	{
		return false;
	}
	const r3PrismFace* left = world->faces + 2 * bodyIndex;
	const r3PrismFace* right = left + 1;
	*bounds = (r3PrismBodyBounds){
		.left = r3PrismFacePosition( left, world->ct ),
		.right = r3PrismFacePosition( right, world->ct ),
		.leftBeta = left->beta,
		.rightBeta = right->beta,
		.rightInContact = right->connected,
	};
	return true;
}

static int r3PrismWaveAt( const r3PrismFace* face, double nullTime )
{
	int low = 0;
	int high = face->waveCount;
	while ( high - low > 1 )
	{
		int mid = low + ( high - low ) / 2;
		if ( face->waves[mid].nullTime <= nullTime )
		{
			low = mid;
		}
		else
		{
			high = mid;
		}
	}
	return low;
}

static bool r3PrismFields( const r3PrismFace* left, const r3PrismFace* right, int plusIndex,
						   int minusIndex, const r3CausalBoost* frame, r3ElasticState* state )
{
	double a = exp( left->waves[plusIndex].invariant );
	double b = exp( right->waves[minusIndex].invariant );
	double gradients[3][4] = { { 0.5 * ( b - a ), 0.5 * ( a + b ) }, { 0, 0, 1 }, { 0, 0, 0, 1 } };
	if ( frame != NULL )
	{
		r3BoostLabelGradients( frame, gradients );
	}
	return r3EvaluateElasticState( left->rho, (const double ( * )[4])gradients, state );
}

bool r3PrismWorld_Sample( const r3PrismWorld* world, int bodyIndex, const double position[3],
						  r3ElasticState* state )
{
	r3PrismBodyBounds bounds;
	if ( position == NULL || !r3PrismWorld_GetBounds( world, bodyIndex, &bounds ) ||
		 !( bounds.left <= position[0] && position[0] <= bounds.right &&
			fabs( position[1] ) <= 0.5 * world->width &&
			fabs( position[2] ) <= 0.5 * world->height ) )
	{
		return false;
	}

	const r3PrismFace* left = world->faces + 2 * bodyIndex;
	const r3PrismFace* right = left + 1;
	int plusIndex = r3PrismWaveAt( left, world->ct - position[0] );
	int minusIndex = r3PrismWaveAt( right, world->ct + position[0] );
	if ( position[0] == bounds.left )
	{
		plusIndex = left->waveCount - 1;
		minusIndex = left->arrived;
	}
	else if ( position[0] == bounds.right )
	{
		plusIndex = right->arrived;
		minusIndex = right->waveCount - 1;
	}
	return r3PrismFields( left, right, plusIndex, minusIndex, NULL, state );
}

static const r3PrismFaceKnot* r3PrismFaceAt( const r3PrismFace* face, double ct )
{
	int low = 0;
	int high = face->historyCount;
	while ( high - low > 1 )
	{
		int mid = low + ( high - low ) / 2;
		if ( face->history[mid].ct <= ct )
		{
			low = mid;
		}
		else
		{
			high = mid;
		}
	}
	return face->history + low;
}

bool r3PrismWorld_SampleEvent( const r3PrismWorld* world, int bodyIndex, const double labEvent[4],
							   const double boost[3], r3ElasticState* state )
{
	r3CausalBoost frame;
	double event[4];
	if ( world == NULL || bodyIndex < 0 || bodyIndex >= world->faceCount / 2 ||
		 !r3MakeCausalBoost( boost, &frame ) ||
		 !r3GetCausalReferenceEvent( &frame, labEvent, event ) )
	{
		return false;
	}
	// Only the inverse boost needs a tolerance. For an unboosted event
	// the face segments are evaluated with the same arithmetic as GetBounds.
	double tolerance[4] = { 0 };
	if ( frame.beta[0] != 0.0 || frame.beta[1] != 0.0 || frame.beta[2] != 0.0 )
	{
		double epsilon = 8.0 * DBL_EPSILON;
		double projection = 0.0;
		for ( int i = 0; i < 3; ++i )
		{
			projection += epsilon * fabs( frame.beta[i] * labEvent[i + 1] );
		}
		double temporal = epsilon * frame.gamma * fabs( labEvent[0] );
		tolerance[0] = temporal + frame.gamma * projection;
		for ( int i = 0; i < 3; ++i )
		{
			tolerance[i + 1] =
				epsilon * fabs( labEvent[i + 1] ) +
				fabs( frame.beta[i] ) * ( temporal + frame.longitudinalFactor * projection );
		}
	}

	double ct = event[0];
	if ( ct < -tolerance[0] || ct - world->ct > tolerance[0] ||
		 fabs( event[2] ) - 0.5 * world->width > tolerance[2] ||
		 fabs( event[3] ) - 0.5 * world->height > tolerance[3] )
	{
		return false;
	}

	ct = fmax( 0.0, fmin( ct, world->ct ) );
	const r3PrismFace* left = world->faces + 2 * bodyIndex;
	const r3PrismFace* right = left + 1;
	const r3PrismFaceKnot* leftKnot = r3PrismFaceAt( left, ct );
	const r3PrismFaceKnot* rightKnot = r3PrismFaceAt( right, ct );
	double x = event[1];
	double leftX = fma( leftKnot->beta, ct - leftKnot->ct, leftKnot->x );
	double rightX = fma( rightKnot->beta, ct - rightKnot->ct, rightKnot->x );
	double boundaryTolerance = tolerance[1] + tolerance[0];
	if ( leftX - x > boundaryTolerance || x - rightX > boundaryTolerance )
	{
		return false;
	}

	int plus, minus;
	double leftDistance = fabs( x - leftX );
	double rightDistance = fabs( x - rightX );
	if ( leftDistance <= boundaryTolerance && leftDistance <= rightDistance )
	{
		plus = leftKnot->outgoing;
		minus = leftKnot->incoming;
	}
	else if ( rightDistance <= boundaryTolerance )
	{
		plus = rightKnot->incoming;
		minus = rightKnot->outgoing;
	}
	else
	{
		plus = r3PrismWaveAt( left, ct - x );
		minus = r3PrismWaveAt( right, ct + x );
	}
	return r3PrismFields( left, right, plus, minus, &frame, state );
}

void r3PrismWorld_GetEnergyMomentum( const r3PrismWorld* world, double* energy,
									 double* momentumTimesC )
{
	*energy = 0.0;
	*momentumTimesC = 0.0;
	for ( int i = 0; i < world->faceCount; i += 2 )
	{
		const r3PrismFace* left = world->faces + i;
		const r3PrismFace* right = left + 1;
		double x = r3PrismFacePosition( left, world->ct );
		double end = r3PrismFacePosition( right, world->ct );
		int plus = r3PrismWaveAt( left, world->ct - x );
		int minus = r3PrismWaveAt( right, world->ct + x );
		while ( x < end )
		{
			// A right-going front is located at x = ct - its null time.
			// As x increases the right-going indices decrease.
			double rightGoing = plus > 0 ? world->ct - left->waves[plus].nullTime : INFINITY;
			double leftGoing = minus + 1 < right->waveCount
								   ? right->waves[minus + 1].nullTime - world->ct
								   : INFINITY;
			double next = fmin( end, fmin( rightGoing, leftGoing ) );
			if ( next > x )
			{
				double a2 = exp( 2.0 * left->waves[plus].invariant );
				double b2 = exp( 2.0 * right->waves[minus].invariant );
				double factor = 0.25 * left->rho * world->width * world->height * ( next - x );
				*energy += factor * ( a2 + b2 + 2.0 );
				*momentumTimesC += factor * ( a2 - b2 );
				x = next;
			}
			plus -= rightGoing <= next;
			minus += leftGoing <= next;
		}
	}
}
