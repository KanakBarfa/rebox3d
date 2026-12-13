// SPDX-FileCopyrightText: 2026 ReBox3d contributors
// SPDX-License-Identifier: MIT

#pragma once

#include "base.h"

/// Minkowski coordinates are (ct, x, y, z), signature (-,+,+,+).
/// T00 is energy density, T0i is momentum density times c, and Tij is stress.
typedef struct r3ElasticState
{
	double properEnergyDensity;
	double properMaterialDensityRatio;
	double stressEnergy[4][4];
} r3ElasticState;

/// Evaluate Brotas elastic material from the gradients of three material labels.
/// labelGradient[A][mu] is the derivative of label A with respect to coordinate mu.
/// Labels have units of length and coincide with Euclidean coordinates in
/// relaxed material. Returns false for invalid or degenerate material states.
R3_API bool r3EvaluateElasticState( double relaxedEnergyDensity, const double labelGradient[3][4],
									r3ElasticState* state );

/// Two relaxed, coextensive rectangular faces first meet at x=ct=0 in this
/// reference frame. Incoming motion is along x. The cross section is centered
/// on y=z=0. The material and lengths may differ by side (left=0, right=1).
typedef struct r3PrismImpactDef
{
	double length[2];
	double relaxedEnergyDensity[2];
	double incomingBeta[2];
	double width;
	double height;
} r3PrismImpactDef;

/// End of the supported reference-time interval in ct units. This is
/// the first reflected wave's return to the contact, or infinity if both
/// returns are simultaneous and the prisms separate. False for invalid data.
R3_API bool r3GetPrismImpactHorizon( const r3PrismImpactDef* def, double* horizon );

typedef enum r3PrismRegion
{
	r3_prismVacuum,
	r3_prismRelaxed,
	r3_prismCompressed,
	r3_prismReleased,
} r3PrismRegion;

typedef struct r3PrismSample
{
	r3PrismRegion region;
	int side; ///< -1 in vacuum, 0 for left material, 1 for right material.
	r3ElasticState material;
} r3PrismSample;

/// Sample an event in an inertial lab. The lab is related to the reference by
/// a positive active boost with the given 3-vector v/c and a common origin.
/// Values at internal discontinuities are taken on the incoming side of a
/// front. At the shared contact, the value from the left material is returned.
/// Returns false for invalid inputs or events outside the supported interval.
R3_API bool r3SamplePrismImpact( const r3PrismImpactDef* def, const double labEvent[4],
								 const double boost[3], r3PrismSample* sample );

/// An event-driven world of coextensive rectangular elastic prisms, ordered
/// along the x axis. Positions, velocities, and material samples use the
/// world's reference frame and the same units as r3PrismImpactDef.
typedef struct r3PrismWorld r3PrismWorld;

typedef struct r3PrismBodyDef
{
	double left; ///< Left face x coordinate at ct=0.
	double properLength;
	double beta; ///< Initial axial velocity v/c.
	double relaxedEnergyDensity;
	bool attachRight; ///< Permanently weld to the next initially touching prism.
} r3PrismBodyDef;

/// Copy the initial bodies. All bodies have the same centered cross section.
/// Input prisms must be relaxed, sorted, and disjoint except at touching faces.
/// Welded neighbors must initially touch and have the same velocity.
R3_API r3PrismWorld* r3CreatePrismWorld( const r3PrismBodyDef* bodies, int bodyCount, double width,
										 double height );
R3_API void r3DestroyPrismWorld( r3PrismWorld* world );

typedef enum r3PrismStepResult
{
	r3_prismStepComplete,
	r3_prismStepEventLimit,
	r3_prismStepInvalid,
} r3PrismStepResult;

/// Advance to an absolute ct. A positive eventLimit bounds the number of
/// face interactions per call. Event-limit results can be resumed directly.
/// Invalid inputs leave the world at its last valid event or step time.
R3_API r3PrismStepResult r3PrismWorld_StepTo( r3PrismWorld* world, double targetCT,
											  int eventLimit );
R3_API double r3PrismWorld_GetTime( const r3PrismWorld* world );

typedef struct r3PrismBodyBounds
{
	double left, right;
	double leftBeta, rightBeta;
	bool rightInContact; ///< Includes permanent attachments.
} r3PrismBodyBounds;

R3_API bool r3PrismWorld_GetBounds( const r3PrismWorld* world, int bodyIndex,
									r3PrismBodyBounds* bounds );

/// Sample the indicated body on the current slice. Interfaces may be sampled
/// independently from each incident body. Returns false outside the body.
R3_API bool r3PrismWorld_Sample( const r3PrismWorld* world, int bodyIndex, const double position[3],
								 r3ElasticState* state );

/// Sample a body on a boosted spacetime event in the computed history.
/// The boost convention matches r3SamplePrismImpact. The reference time of
/// the event must be between initialization and the world's current time.
R3_API bool r3PrismWorld_SampleEvent( const r3PrismWorld* world, int bodyIndex,
									  const double labEvent[4], const double boost[3],
									  r3ElasticState* state );

/// Total energy and axial momentum times c on the current reference slice.
R3_API void r3PrismWorld_GetEnergyMomentum( const r3PrismWorld* world, double* energy,
											double* momentumTimesC );

/// Periodic three-dimensional grid for smooth, near-relaxed relativistic
/// elastic material. Each step has duration spacing in ct units.
typedef struct r3ElasticGrid r3ElasticGrid;

typedef struct r3ElasticGridCell
{
	/// Spatial derivative of material label A with respect to coordinate x_i.
	double labelGradient[3][3];
	double beta[3];
} r3ElasticGridCell;

/// The grid uses a mixture of Brotas solid and pressureless material. At
/// rest, the longitudinal and transverse wave speeds are c/8 and c/(8 sqrt(2)).
R3_API r3ElasticGrid* r3CreateElasticGrid( int nx, int ny, int nz, double spacing,
										   double relaxedEnergyDensity );
R3_API void r3DestroyElasticGrid( r3ElasticGrid* grid );

/// Set initial data before the first step. The caller supplies compatible
/// material gradients. Conditions must remain close to relaxed: each
/// entry must be within 1/8 of the identity and |v/c| <= 1/8.
R3_API bool r3ElasticGrid_SetCell( r3ElasticGrid* grid, int x, int y, int z,
								   const r3ElasticGridCell* cell );
R3_API bool r3ElasticGrid_GetCell( const r3ElasticGrid* grid, int x, int y, int z,
								   r3ElasticGridCell* cell, r3ElasticState* material );

/// Advances one grid spacing in ct. If a candidate state leaves the
/// supported numerical range, returns false and keeps the previous slice.
R3_API bool r3ElasticGrid_Step( r3ElasticGrid* grid );
R3_API double r3ElasticGrid_GetTime( const r3ElasticGrid* grid );

/// A finite 3D cuboid of near-relaxed elastic material with moving, traction-free
/// faces. The grid follows the material. Mass, energy, and momentum densities
/// use the same material law and ct units as the periodic elastic grid.
typedef struct r3ElasticBlock r3ElasticBlock;

/// Cell centers start at h*(i+1/2,j+1/2,k+1/2). All geometry uses double precision.
R3_API r3ElasticBlock* r3CreateElasticBlock( int nx, int ny, int nz, double h,
											 double relaxedEnergyDensity );
R3_API void r3DestroyElasticBlock( r3ElasticBlock* block );

/// Set an initial velocity before the first successful step.
R3_API bool r3ElasticBlock_SetVelocity( r3ElasticBlock* block, int i, int j, int k,
										const double beta[3] );

/// Advance by 1.25h in ct. Check physical light-cone dependencies as the
/// grid moves. Failure leaves the previous slice available.
R3_API bool r3ElasticBlock_Step( r3ElasticBlock* block );
R3_API double r3ElasticBlock_GetTime( const r3ElasticBlock* block );

/// Query a material cell's current center and state.
R3_API bool r3ElasticBlock_GetCell( const r3ElasticBlock* block, int i, int j, int k,
									double center[3], r3ElasticGridCell* cell );

/// Piecewise-affine reconstruction of one material surface patch.
typedef struct r3ElasticFacePatch
{
	double corners[4][3]; ///< Outward-facing winding.
	double normal[3];
	double area;
} r3ElasticFacePatch;

/// axis is 0, 1, or 2. highFace selects its positive side. The tangential
/// indices u, v run along axes (axis+1)%3 and (axis+2)%3 respectively.
/// On a paired block's facing side, the reconstructed plane passes through
/// the contact trace used by r3ElasticBlockPair_GetGap.
R3_API bool r3ElasticBlock_GetFacePatch( const r3ElasticBlock* block, int axis, bool highFace,
										 int u, int v, r3ElasticFacePatch* patch );

/// Integrate energy and momentum times c over the whole material block.
R3_API void r3ElasticBlock_GetEnergyMomentum( const r3ElasticBlock* block,
											  double energyMomentum[4] );

/// Two finite elastic blocks with matching y-z face grids and independent
/// densities and lengths. The facing cells exchange frictionless contact
/// traction using an acoustic boundary flux in the near-relaxed regime.
typedef struct r3ElasticBlockPair r3ElasticBlockPair;

R3_API r3ElasticBlockPair* r3CreateElasticBlockPair( int leftNx, int rightNx, int ny, int nz,
													 double h, double leftDensity,
													 double rightDensity, double initialGap );
R3_API void r3DestroyElasticBlockPair( r3ElasticBlockPair* pair );
R3_API bool r3ElasticBlockPair_SetVelocity( r3ElasticBlockPair* pair, int side, int i, int j, int k,
											const double beta[3] );
R3_API const r3ElasticBlock* r3ElasticBlockPair_GetBlock( const r3ElasticBlockPair* pair,
														  int side );

/// Reset both initially relaxed blocks to uniform axial motion. Their
/// initial lab lengths are contracted according to their velocities.
R3_API bool r3ElasticBlockPair_SetIncomingMotion( r3ElasticBlockPair* pair, double leftBeta,
												  double rightBeta );

/// Attach two initially coincident patches in their common normal direction.
/// An attached patch can transmit tension. Tangential motion stays frictionless.
R3_API bool r3ElasticBlockPair_AttachPatch( r3ElasticBlockPair* pair, int j, int k );

/// Advance both blocks and their face traces atomically. The contact faces
/// must retain correspondence between their opposing y-z patches.
R3_API bool r3ElasticBlockPair_Step( r3ElasticBlockPair* pair );
R3_API bool r3ElasticBlockPair_GetGap( const r3ElasticBlockPair* pair, int j, int k, double* gap );

typedef enum r3ElasticAdvanceResult
{
	r3_elasticAdvanceComplete,
	r3_elasticAdvanceStepLimit,
	r3_elasticAdvanceInvalid,
} r3ElasticAdvanceResult;

/// Advance all complete material steps through the given ct target.
R3_API r3ElasticAdvanceResult r3ElasticBlockPair_AdvanceTo( r3ElasticBlockPair* pair,
															double targetCT, int stepLimit );

/// Free-boundary elastic blocks with independent initial orientations,
/// contact search, and per-overlap conservative frictionless traction.
typedef struct r3ElasticScene r3ElasticScene;

typedef struct r3ElasticSceneBodyDef
{
	int cellCount[3];
	double relaxedEnergyDensity;
	double origin[3];  ///< Lab position of the material reference origin.
	double axes[3][3]; ///< Orthonormal right-handed basis vectors in lab coordinates.
	double beta[3];	   ///< Uniform initial lab velocity divided by c.
} r3ElasticSceneBodyDef;

typedef struct r3ElasticFaceId
{
	int bodyIndex;
	int axis;
	bool highFace;
	int u, v;
} r3ElasticFaceId;

R3_API r3ElasticSceneBodyDef r3DefaultElasticSceneBodyDef( void );
R3_API r3ElasticScene* r3CreateElasticScene( const r3ElasticSceneBodyDef* bodies, int bodyCount,
											 double spacing );
R3_API void r3DestroyElasticScene( r3ElasticScene* scene );

/// Connect an initially coincident face overlap in its normal direction.
/// A connected face can transmit tension as well as compression.
R3_API bool r3ElasticScene_Attach( r3ElasticScene* scene, r3ElasticFaceId a, r3ElasticFaceId b );

/// Advance by one material step (2h in ct units). A rejected step retains
/// the prior slice. This solver supports near-relaxed material and shallow
/// contact, with no tangential traction.
R3_API bool r3ElasticScene_Step( r3ElasticScene* scene );
R3_API r3ElasticAdvanceResult r3ElasticScene_AdvanceTo( r3ElasticScene* scene, double targetCT,
														int stepLimit );
R3_API double r3ElasticScene_GetTime( const r3ElasticScene* scene );

/// Set the initial velocity of a single material cell in lab coordinates.
R3_API bool r3ElasticScene_SetCellVelocity( r3ElasticScene* scene, int bodyIndex, int i, int j,
											int k, const double beta[3] );

/// Current center and velocity in lab coordinates.
R3_API bool r3ElasticScene_GetCell( const r3ElasticScene* scene, int bodyIndex, int i, int j, int k,
									double position[3], double beta[3] );
R3_API bool r3ElasticScene_GetFace( const r3ElasticScene* scene, r3ElasticFaceId face,
									r3ElasticFacePatch* patch );

/// Integrate over the selected body, or the whole scene when bodyIndex is -1.
R3_API bool r3ElasticScene_GetEnergyMomentum( const r3ElasticScene* scene, int bodyIndex,
											  double energyMomentum[4] );
