# ReBox3d roadmap

ReBox3d is a 3D physics engine with a Box3D-style C API. The release goal is special relativity (SR) by default in one inertial lab frame, with classical mode retained for compatibility and regression testing. The current public default is classical. Use `r3_relativitySpecial` to opt into relativistic translation.

## Current status

| Area | Evidence | Remaining work |
| --- | --- | --- |
| Stage 0 · Classical fork | The C17 fork preserves MIT attribution and ships `compat_box3d.h`. The local Box3D reference and ReBox3d produce the same classical determinism hash and sleep tick. | Make the comparison reproducible from a fresh checkout. |
| Stage 1 · SR translation | Complete. Analytic free flight and constant-force convergence, high-gamma state, body lifecycle, and the classical limit pass the validation suite. The simulation guide documents the opt-in API. | |
| Stage 2 · Clock and radio rendezvous | Complete. The shared rendezvous driver (`rendezvous.h`), analytic clock/convergence and null-ray Doppler tests, and the runnable `Clock & Radio Rendezvous` sample pass in standard and double-precision builds. | |
| Stage 3 · Elastic sphere impacts | Complete. The scalar world solver advances smooth sphere pairs to swept contact and resolves their elastic response. Head-on and oblique solutions, boosted four-momentum, and accelerated impact convergence pass. | Wider contact coverage in Stage 5. |
| Stage 4 · Inelastic sphere impacts | Complete. The scalar sphere solver stores dissipated energy as heat, updates invariant mass and inertia, and passes four-momentum audits in the COM and boosted lab frames. | Dissipative friction and spin in Stage 6. |
| Stage 5 · Shapes, queries, and contact coverage | In progress. Contracted queries, convex and triangle contact geometry, isolated swept convex impacts, smooth lab-static reflections, and convex sensor and mover paths have regression coverage. | Coupled relativistic constraints and stable multi-contact manifolds, wider swept sensor and geometry coverage, tighter broad-phase proxies, and the remaining validation cases. |
| Geometry and constraints | The scalar sphere solver uses contracted contact geometry and CCD. Ray casts share the rendering contraction. | Tighter contracted proxies, other contact pairs, and joints. |
| Energy and replay | Body getters expose heat and translational energy. The SR step budget reports force work, linear damping and speed-cap losses. The classical recording path and tests exist. | Preserve SR configuration and state through replay and checkpoints. |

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

**Remaining work**

- Solve persistent and simultaneous contacts with relativistic constraints, including resting support, coupled restitution, and stable multi-contact warm starting. Contracted convex manifolds currently supply one point per pair, and persistent constraints still update the legacy velocity view.
- Complete moving and complex sensor sweeps, kinematic and compound-static continuous response, and coverage for bodies that start a step already penetrating. The centered-sphere static sweep retains its original clip-and-handoff path.
- Tighten all-axis broad-phase proxies while preserving immediate query correctness after velocity and mass-center changes. Validate grazing and oblique contacts, multi-contact resting and energy budgets, and large-world and classical regressions across the remaining cases.

**Exit criteria**

- Analytic shape-pair and query cases cover support, ray and shape casts, overlaps, manifold normals, and CCD. Test at rest, at moderate gamma, and near the supported speed ceiling.
- Resting contacts, restitution, and warm starting are stable under the documented model. Friction and rotational contact response ship with their corresponding Stage 6 validation.
- Energy and momentum audits apply to the isolated interactions supported by the model. Classical regression scenes remain reproducible.

## Stage 6 · Spin, friction, and joints

Specify rest-frame spin, local frames, and the equal-time geometry approximation for rotating bodies. Implement tetrad and Fermi–Walker transport, torque-free rotation, and spin-aware contact-point velocities. Define friction in the contact frame and connect its dissipation to Stage 4. Port joints progressively using representative distance, revolute, and motor constraints before the rest of the Box3D surface.

**Exit criteria**

- Thomas precession and torque-free spin match analytic or independently integrated references. Contact friction exercises tangential impulses and the internal-energy audit.
- Joint anchors, limits, springs, and motors use their documented frames and respect the supported speed bounds. Accelerating distance and weld scenarios make the rigid-body approximation measurable.
- Verify scalar behavior before enabling wide paths and validate remaining joint types against the compatibility checklist.

## Stage 7 · SR release and default transition

Finish versioned recording and replay for the SR world configuration, canonical state, clocks, and internal energy. Add state hashes that include SR fields, exercise checkpoints, and run determinism across worker counts. Benchmark scalar and wide paths, document feature and precision limits, and finish migration guidance and representative samples.

Complete the Box3D feature parity checklist for supported bodies, shapes, compounds, joints, queries, events, replay, and multithreading. Specify SR semantics wherever a compatible API name has different units or frame conventions.

Switch the public default to SR only after the supported collision, joint, query, and replay paths have met their exit criteria. Keep an explicit classical option and run the Box3D compatibility suite in that mode. Tag the release after documentation, samples, and performance checks pass.

## After the SR release

- **Stage 8 · Rindler.** Add an accelerated coordinate chart in flat spacetime. Validate observer proper time, radar timing, redshift, and horizon behavior.
- **Stage 9 · Fixed-background GR.** Add metric and local-frame interfaces and integrate massive and null geodesics in Schwarzschild and Kerr backgrounds. Validate redshift, bending, travel-time delay, horizon behavior, and Kerr frame dragging against reference trajectories.
- **Stage 10 · Interacting-body GR.** Treat interacting matter and spacetime as a research project. Scope it after fixed-background local-frame mechanics has been validated.

The SR model uses quasi-rigid rest shapes and a discrete lab-time step. Rotating and accelerating bodies need an explicit modeling approximation, and a solver comparison across inertial frames needs a convergence tolerance. Uniform-force gravity, Rindler coordinates, and spacetime curvature are separate models. Causal radio and later optical effects require light propagation in addition to the rigid-body solver.
