# ReBox3d roadmap

ReBox3d is a 3D physics engine with a Box3D-style C API. The release goal is special relativity (SR) by default in one inertial lab frame, with classical mode retained for compatibility and regression testing. The current public default is classical. Use `r3_relativitySpecial` for relativistic rigid-body mechanics or `r3CreateWorldWithElasticScene` for causal elastic scenes.

## Current status

| Area | Evidence | Remaining work |
| --- | --- | --- |
| Stage 0 · Classical fork | The C17 fork preserves MIT attribution and ships `compat_box3d.h`. The local Box3D reference and ReBox3d produce the same classical determinism hash and sleep tick. | Make the comparison reproducible from a fresh checkout. |
| Stage 1 · SR translation | Complete. Analytic free flight and constant-force convergence, high-gamma state, body lifecycle, and the classical limit pass the validation suite. The simulation guide documents the opt-in API. | |
| Stage 2 · Clock and radio rendezvous | Complete. The shared rendezvous driver (`rendezvous.h`), analytic clock/convergence and null-ray Doppler tests, and the runnable `Clock & Radio Rendezvous` sample pass in standard and double-precision builds. | |
| Stage 3 · Elastic sphere impacts | Complete. The scalar world solver advances smooth sphere pairs to swept contact and resolves their elastic response. Head-on and oblique solutions, boosted four-momentum, and accelerated impact convergence pass. | Wider contact coverage in Stage 5. |
| Stage 4 · Inelastic sphere impacts | Complete. The scalar sphere solver stores dissipated energy as heat, updates invariant mass and inertia, and passes four-momentum audits in the COM and boosted lab frames. | Dissipative friction and spin in Stage 6. |
| Stage 5 · Shapes, queries, and contact coverage | Complete. Contracted convex queries and sweeps, frictionless persistent normal constraints, multipoint hull manifolds, connected elastic swept impacts, and moving sensor sweeps have regression coverage. | Spin, friction, and joints in Stage 6. |
| Stage 6 · Spin, friction, and joints | Complete for the documented scalar model. Proper-time spin, spin-aware persistent contacts, contact-frame friction and heat, and every velocity-solving joint type have regression coverage. | |
| Pre–Stage 7 · SR model validation | Cross-frame tests, explicit solver dispatch, energy and momentum V1, and the opt-in 3D causal elastic scene are complete within their documented scope. | Carry the results into Stage 7 release validation and the default solver decision. |
| Geometry and constraints | Solid queries, contacts, and joint anchors use lab-time contraction in supported configurations. Scalar contact, swept collision, and joint impulses work in canonical momentum. | Release compatibility and performance validation. |
| Energy and replay | Body getters expose heat and translational energy. The SR step budget reports applied-force and moving-support work, linear damping, speed-cap losses, swept impact heat, and persistent sliding heat. The classical recording path and tests exist. | Preserve SR configuration and state through replay and checkpoints. |

Keep the local `box3d/` reference untouched. Record the upstream revision and build settings for comparisons. Commit each roadmap stage when its exit criteria pass. Keep the remaining criteria visible for stages still in progress.

## Stage 0 · Classical baseline

The fork, renamed API, and compatibility header are in place. Keep the classical suite, samples, and benchmarks in the regression loop. Record the local upstream revision and build flags and make the shared determinism comparison runnable from a clean checkout.

## Stage 1 · Translational dynamics and clocks

A world advances in lab time. Massive dynamic bodies carry spatial momentum `p` and derive energy and velocity from the mass shell:

```text
E/c = sqrt(|p|² + (m c)²)
v = p c² / E
dτ = dt / γ
```

The force and impulse APIs use lab-frame three-force and changes in lab three-momentum. Uniform gravity applies `F = m g` with the configured gravity scale. Momentum damping uses the lab frame. Kinematic bodies follow prescribed translation subject to the same speed limits. Enabled static and sleeping bodies accumulate lab time. Disabling a body pauses its clock.

The rest shape is projected onto the equal-lab-time slice. Its linear transform is `C(v) R(q)`, where `C(v) = I - (1 - 1/γ) n nᵀ` and `n` is the direction of translation. Current rotation uses the inherited solver. The classical constraint solver consumes a float velocity projection. Its velocity edits can be reflected in body state, with collision physics scheduled separately.

**Verified exit criteria**

- Free flight, proper time, and constant-force hyperbolic motion agree with analytic predictions across multiple masses, directions, and time steps. Across three constant-force cases, every fourfold reduction in substep size took position and clock errors below 35 percent of the previous level.
- Scaled and physical values of `c` pass finite momentum and energy, positive proper-time increments, and subluminal speed checks at gamma near 24,000. Requests at and above `c` and the `maxGamma = 1` case pass.
- Mass and type changes, prescribed target transforms, automatic and manual sleep, wake, and disable and enable pass. The low-speed test agrees with classical motion. The full suite passes with standard and double-precision world positions.
- The public guide documents units, center-of-mass clocks, float velocity and momentum output, and the scope of the affine transform. SR remains opt-in. [Simulation guide](docs/simulation.md)

## Stage 2 · Clock and radio rendezvous

Build an end-to-end SR scenario before extending the collision system. Use a lab station and an outbound and returning traveler with an analytic turnaround or an explicitly defined acceleration profile. Solve radio reception as the intersection of a null ray and a receiver worldline. An analytic test can drive the sample implementation.

**Verified exit criteria**

- Launch, apogee hold, reunion, and post-reunion stationary intervals match analytic station and traveler clock predictions, and halving step size from `0.25 s` to `0.03125 s` reduces reunion clock and max position discretization errors below 30 percent at each step (including `r3Body_SetTargetTransform`).
- Bidirectional null-ray intersections (`Station -> Traveler` and `Traveler -> Station`) match analytic light travel times and reception timestamps within `2e-4 s`, and consecutive pulses in stationary, receding cruise, and approaching cruise legs reproduce the exact relativistic Doppler ratios.
- `Relativity : Clock & Radio Rendezvous` in `samples/sample_relativity.cpp` exercises the static station and prescribed-motion traveler in 3D with live lab time, proper times, expanding wavefronts, send/receive event log, and spacetime diagram.

## Stage 3 · Contracted spheres and elastic impacts

Start with two smooth, non-spinning spheres and a scalar solver. Build the elastic solution in the center-of-momentum frame and transform the incoming and outgoing four-momenta into the lab. First validate one-dimensional impacts, then off-axis collisions. For the boosted tests, construct initial positions from trajectories evaluated at a common lab time for each run.

Implement contracted sphere support and AABBs, then a swept sphere time-of-impact path. Use the resulting contact geometry and elastic oracle to validate the actual impulse solver with scaled `c`. Define the impact normal and response frame from the model and derive the effective mass from the change in relative motion. Establish the scalar behavior before reusing the wide solver.

Contracted-sphere contact uses the Perram-Wertheim scale. Its sublevel sets are scaled copies of the convex Minkowski difference, so the scale is quasiconvex along a constant-velocity line. The sweep brackets the minimum with golden-section search and bisects to the first crossing. Each sphere holds the contraction axis of its current lab velocity, and the reported contact is at equal lab time. Each drift segment holds velocity and contraction fixed. The impact solver updates both at contact and the force integrator updates them at substep boundaries.

The Perram–Wertheim common normal `n` points from A to B in the lab. The
transfer to B has a spatial component along `n`. The center-of-momentum
velocity is `betaCM * c`, and the transfer's scaled lab energy component is
`deltaE / c = dot(betaCM, deltaP)`. The inverse boost then gives zero COM
energy transfer and scales the parallel component of `n` by `1 / gammaCM`.
Its perpendicular component is unchanged. Normalize the result to get `n*`.

Incoming COM spatial momenta are `p*` and `-p*`. The relative normal velocity
is `g* = -dot(p*, n*) * c * (1/wA* + 1/wB*)`, where `w = E/c`. Reflection
fixes both COM energies, so the change in `g*` per unit impulse is
`c * (1/wA* + 1/wB*)`. The effective mass is its reciprocal and the elastic
impulse is `-2 * effectiveMass * g*`. The solver boosts the transfer back to
the lab and follows both outgoing trajectories for the rest of the substep.
[Lorentz transformations and two-body kinematics](https://pdg.lbl.gov/2025/reviews/rpp2025-rev-kinematics.pdf)

**Verified exit criteria**

- Equal- and unequal-mass head-on impacts match independent COM solutions, including longitudinal and transverse boosts initialized on common lab-time slices. World tests bound outgoing velocity error by `2e-6 c`, relative total energy error by `2e-12`, and total momentum error from the float API by `2e-7 E_total/c`. The oblique world test computes its normal from the analytic ellipsoid surface. A separate scalar oblique test reaches COM gamma near 24,000.
- Contracted support, bounds, and contact distances match analytic aligned and transverse cases. The tests cover the classical limit, exact grazing, and a transverse miss one float increment from grazing.
- Swept world impacts split translation and proper time at contact, including a `0.99c` pair that crosses in one step with continuous collision disabled. Under equal and opposite constant forces, measured impact-time errors for steps of 1/16, 1/32, 1/64, and 1/128 s are 0.01347, 0.00676, 0.00336, and 0.00170 s. The transverse boosted case reaches the modeled surface about 0.99 ms before the transformed COM contact time. [Simulation guide](docs/simulation.md#elastic-sphere-impacts)

## Stage 4 · Inelastic impacts and energy accounting

In the COM frame, the scalar sphere solver maps the incoming normal momentum
`p_n` to `-e * p_n` and keeps the tangential component. Here `e` is the mixed
restitution in `[0, 1]`. Let `wCold_i` be the scaled energy required by the
outgoing COM momentum at body `i`'s incoming mass. Each body receives half
the difference between incoming total COM energy and the two cold outgoing
energies. The hot outgoing energy and momentum determine a larger invariant
mass through the mass shell. Boosting both hot momenta back to the lab
preserves their total four-momentum.

The increase in each body's rest energy is stored as heat. The model fixes
the rest geometry and scales rest inertia by the ratio of hot to cold mass.
Subsequent forces, impulses, contraction, and proper-time integration use
the hot mass. The world step budget measures lab work, damping loss, and
speed-cap loss separately. Heat is reported as rest-frame increments and
already contributes to each body's total lab energy. [Simulation guide](docs/simulation.md#elastic-and-inelastic-sphere-impacts)

**Verified exit criteria**

- Fully inelastic unequal-mass head-on impacts reproduce the common outgoing COM velocity and total invariant mass. Partial rebound tests verify outgoing momenta and heat for head-on and oblique impacts, including preheated bodies. The physical-speed-of-light test verifies heat in the classical limit.
- Closed-system world tests at rest in the COM and in longitudinally boosted labs verify relative total energy error below `2e-12` and momentum error from the float API below `2e-7 E_total/c`. The oblique scalar audit includes COM gamma near 24,000.
- For force, linear damping, and speed capping, the step budget matches the independent mass-shell energy changes. A capped impact accounts for its speed-cap loss separately. The simulation guide describes the supported materials and the boundaries of the budget.

## Stage 5 · Shapes, queries, and contact coverage

Extend the validated sphere path to capsules, hulls, and runtime compounds. Reuse convex support tests and lab-time affine maps for distance, casts, manifolds, and conservative advancement. Add interaction with lab-static meshes and height fields. Make collision recycling sensitive to contraction changes. Port sensors, mover queries, hit events, and robust multi-contact behavior.

**First increment**

- Shape, body, and world rays agree with analytic contracted sphere hits at rest, at `0.8c`, and near the configured maximum gamma. Tests verify lab-space hit points and normals, user material IDs, and initial-overlap conventions.
- Contracted hull and runtime compound rays find hits beyond the old rigid bounds. Tests cover immediate velocity and mass-center edits, moving proxies, and caller-supplied poses.
- Double-precision traversal reproduces the shape hit for an oblique ray at a billion-unit offset where narrowing the ray origin to float previously skipped the leaf.

**Second increment**

- Body and world shape casts and overlaps use double-precision convex support with rest-space rounding on the contracted target. The query proxy remains lab-space geometry. Convex closest-point queries use the same support mapping.
- Analytic tests cover a rounded probe against a contracted sphere, the bounds of an obliquely contracted hull, and capsule and runtime compound queries. Additional cases cover initial overlap, encroachment, and the gamma ceiling.
- A separate world origin and local sweep bounds preserve oblique shape casts at billion-unit offsets in double-precision builds.

**Collision and event increment**

- Smooth, initially separated dynamic convex pairs use contracted linear time of impact and canonical momentum response, including pairs between child shapes of runtime compounds. Tests audit impact time, energy, and hit events at low speed, moderate speed, and the gamma ceiling.
- Contracted convex pairs and static mesh or height-field triangle contacts generate support-based manifolds. Moving contraction invalidates rigid-pose recycling. Convex warm starting checks that the normal and anchor still agree.
- General convex sweeps find static mesh and height-field contact at the contracted surface. Smooth, perfectly elastic walls can reflect normal momentum in the same step. Tests also exercise the clip-and-handoff path and per-triangle hit materials.
- Convex sensors and lab-static mesh and height-field sensors use contracted visitor overlaps and supported linear sweeps. Character mover sweeps, planes, and translation-only body mover time of impact use contracted convex targets. Isolated swept impacts emit hit events with no persistent contact ID.

**Verified exit criteria**

- Analytic support, ray, shape cast, overlap, and CCD cases cover rest, moderate speed, and the configured gamma ceiling. Capsule, hull, runtime compound, baked static compound, mesh, and height-field fixtures check swept contact, normals, materials, and hit timing. Grazing, oblique, and large-world cases exercise the same paths.
- Persistent smooth contacts apply lab momentum impulses. A boosted stack rests on four-point hull manifolds with warm starting enabled and disabled. A separate initially penetrating hull case recovers without changing momentum. Restitution tests cover three bodies starting in contact and three bodies meeting during their sweeps.
- A moving kinematic wall test verifies analytic outgoing velocity, heat, and external work. The isolated convex and connected elastic impact tests audit total energy and momentum. Classical suites exercise the original contact, query, and mover paths.
- Sensor regressions cover relative crossings with disjoint endpoints and passage through convex, mesh, and height-field sensors. The broad-phase regression checks a tighter proxy and an immediate oblique contraction query after a velocity edit.

The [simulation guide](docs/simulation.md#contracted-contacts-and-sweeps) describes the translational model and its limits.

## Stage 6 · Spin, friction, and joints

The [simulation guide](docs/simulation.md#rest-frame-spin) specifies the body tetrad, spin, equal-time geometry, contact-frame friction, and joint conventions.

**Verified exit criteria**

- Circular-orbit Thomas precession and torque-free symmetric-top spin match analytic references. Boosted point velocity and swept impact tests exercise the proper-time rate before and after a momentum change.
- Spin-aware persistent constraints apply off-center torque. Sliding fixtures verify the Coulomb bound, rolling transition, heat, prescribed support work, and the difference between the lab and contact frames. Two-body contact tests check equal-and-opposite impulses and the spin-inclusive energy audit at rest and under boosts.
- Distance and weld tests measure contracted anchor errors under acceleration. Revolute, spherical, parallel, prismatic, motor, wheel, mover, and pogo fixtures cover their axes, limits, springs, or torque and force bounds. Filter joints retain collision-pair control.
- The classical compatibility suite and the scalar SR regressions pass in default, SIMD-disabled, and double-precision builds, with ASan/UBSan coverage. Stage 7 tracks wide-path performance and release parity.

## Before Stage 7 · Validate the SR model

Use the cross-frame harness and fallback report to evaluate supported responses. The energy and momentum V1 contract covers the quasi-rigid engine, with the 1D rod providing a reference for the stress-energy of deforming material.

- **B · Cross-frame consistency.** `RelativisticFramesTest` transforms timestamped swept events, proper times, and outgoing four-momenta to a shared frame. It covers transverse-boosted oblique collisions, an accelerating compound, boosted spin, multi-body impacts, moving-body friction, and an accelerating distance joint. Three timestep resolutions measure refinement and persistent discrepancies. Opposite boosts reverse the order of a pair of spatially separated contacts. [Cross-frame results](docs/simulation.md#cross-frame-validation)
- **C · Energy and momentum.** `r3Body_GetEnergyMomentumV1` and `r3World_GetEnergyAuditV1` use a shared spin-inclusive energy convention with heat and double-precision momentum. The balance measures force, torque, contact heat, damping, caps, and joint work. Tests exercise isolated impacts, forces, and joints. The 1D prototype validates the local stress-energy convention for material strain. [Energy and momentum V1](docs/simulation.md#per-body-energy-diagnostics)
- **D · Explicit solver fallback.** Compatibility reports the reason and a representative interaction when using an inherited contact, joint, or CCD response. Strict SR dispatch requires support and reports rejected responses while the world advances. Keep using these diagnostics to track conversions of unsupported configurations. [Solver policy](docs/simulation.md#unsupported-solver-responses)

## Finite-speed force propagation

The quasi-rigid solver can transfer load across a connected island on one lab-time slice. The center-of-mass speed cap bounds body motion. A three-body distance-joint fixture with two units of separation and `c = 10` transfers momentum to the far body within one `1/1024 s` step, while light takes `0.2 s` to cross the initial separation.

The **A · 1D prototype** covers a prescribed piston, free-end reflection, local contact and separation of identical rods, and a smooth subluminal pulse before shock formation. `CausalRodTest` compares events and conservation across boosted slices. The pulse inversion stays inside the past light cone and uses no stencil or remap. [Prototype and test scope](docs/simulation.md#one-dimensional-causal-rod-prototype)

The **A · 3D elastic bar** establishes a discrete causality test in the material rest frame with a localized off-axis load. `CausalBarTest` checks axial and diagonal dependencies at their staggered update times, the far face's response across three meshes, longitudinal and shear dispersion, and the work and momentum balance. [3D prototype and test scope](docs/simulation.md#three-dimensional-causal-bar-prototype)

The **A · relativistic prism contact reference** provides a full material stress-energy evaluator and exact face contact between finite coextensive rectangular prisms. `CausalPrismTest` checks local traction and front flux, reflected release, transformed material states, and conservation on tilted inertial slices. [Prism contact scope](docs/simulation.md#relativistic-prism-contact)

The **A · event-driven prism world** advances deformable prisms through repeated face collisions, reflections, and local attachments. The engine-owned mode runs through `r3World_Step`. It checks conserved four-momentum and independently evolved material events under a longitudinal boost. [Event-driven prism world](docs/simulation.md#event-driven-prism-world)

The **A · numerical 3D material update** advances an elastic medium with conservative energy and momentum fluxes and a causal spatial stencil. It checks oblique compression and shear, light-cone support, and small-amplitude convergence in moving frames. [Numerical 3D material](docs/simulation.md#numerical-three-dimensional-elastic-material)

The **A · moving elastic blocks** milestone supports finite traction-free surfaces, initial gaps, local frictionless contact, and normal attachments between matching face patches. Deformed patches provide the evolving contact normal and the projected overlap area. An engine-owned pair runs through `r3World_Step`. Tests check conservative exchange, contact and attachment light cones, and a boosted numerical collision. [Moving elastic blocks](docs/simulation.md#moving-elastic-blocks-and-local-contact)

The **A · causal elastic scene** supports separately oriented cuboids, discovers contact on nonmatching and sliding faces, and checks each overlap's numerical light cone. The scene handles compression and release, conserves four-momentum, and carries loads through finite connectors with local attachments. The engine steps the supported scene through `r3World_Step`. Tests cover tilted contact, sliding and separation, attachment chains, and independently simulated longitudinal and transverse boosts. The shipped mode's scope is near-relaxed cuboidal material, shallow frictionless contact, and normal attachments. The Stage 7 default decision tracks release parity and validation for the configurations offered by that default. [Causal elastic scene](docs/simulation.md#causal-scenes-with-independently-oriented-bodies)

## Stage 7 · SR release and default transition

The [Stage 7 feature and release audit](docs/stage7-audit.md) covers the public API across classical, quasi-rigid SR, and causal modes. It records the candidate default scope, reproduced release blockers, remaining validation, and the order for clearing the release gates.

[Versioned quasi-rigid SR replay](docs/recording.md#special-relativity-recordings) restores world configuration, canonical state, clocks, and internal energy across restart and checkpoints. The SR hash checks those fields. The [worker-count matrix](docs/simulation.md#special-relativity-worker-determinism) compares state, event order, queries, and diagnostics at 1, 2, 4, and 5 workers. Benchmark scalar and wide paths, document feature and precision limits, and finish migration guidance and representative samples.

Complete the Box3D feature parity checklist for supported bodies, shapes, compounds, joints, queries, events, replay, and multithreading. Specify SR semantics wherever a compatible API name has different units or frame conventions.

The solver parity work includes native moving-wall materials, jointed and locked persistent contacts, and rolling and conveyor responses. The supported swept paths use projected wall reflection or hand off to the coupled contact solver. Massless endpoints and overconstrained kinematic sweeps have explicit diagnostics. [Solver parity and scope](docs/stage7-audit.md#solver-parity-follow-up)

The SR normal solver reuses momentum terms across impulse trials and runs independent contact islands on the solver workers. Use the matched scalar and AVX2 results to set the release performance gate for representative workloads. [Performance measurements](docs/stage7-audit.md#performance-baseline)

Replay and determinism development for the documented quasi-rigid mode can proceed alongside the causal mechanics track. Use the verified SR dispatch behavior and energy and momentum V1 contract when versioning the replay format.

Decide the default's scope from that evidence. The supported collision, joint, query, and replay paths must meet their exit criteria. Require zero classical responses across the supported SR default configurations. A causal default requires completed 3D causality validation across all features it supports. Keep an explicit classical option and run the Box3D compatibility suite in that mode. Tag the release after documentation, samples, and performance checks pass.

## After the SR release

- **Stage 8 · Rindler.** Add an accelerated coordinate chart in flat spacetime. Validate observer proper time, radar timing, redshift, and horizon behavior.
- **Stage 9 · Fixed-background GR.** Add metric and local-frame interfaces and integrate massive and null geodesics in Schwarzschild and Kerr backgrounds. Validate redshift, bending, travel-time delay, horizon behavior, and Kerr frame dragging against reference trajectories.
- **Stage 10 · Interacting-body GR.** Treat interacting matter and spacetime as a research project. Scope it after fixed-background local-frame mechanics has been validated.

The SR model uses quasi-rigid rest shapes and a discrete lab-time step. Rotating and accelerating bodies need an explicit modeling approximation, and a solver comparison across inertial frames needs a convergence tolerance. Uniform-force gravity, Rindler coordinates, and spacetime curvature are separate models. Causal radio and later optical effects require light propagation in addition to the rigid-body solver.
