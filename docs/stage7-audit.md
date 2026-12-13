# Stage 7 feature and release audit

This audit covers the public API at baseline commit `755d570`. The three execution paths are the classical rigid-body solver, the quasi-rigid special-relativistic (SR) solver, and dedicated causal material worlds. Compatibility policy runs an inherited response when its SR dispatch check reports an unsupported pair. Strict policy skips the response and advances the rest of the step.

[SR recording and checkpoints](recording.md#special-relativity-recordings) subsequently resolved the replay blocker in this baseline. The [worker-count matrix](simulation.md#special-relativity-worker-determinism) compares state, event order, query results, and fallback reports across representative supported and fallback scenes. The feature matrix records that baseline, with current support and open release gates tracked in the solver parity follow-up.

New worlds default to strict quasi-rigid SR. The release scope covers the supported rigid-body configurations summarized below. Classical mode is available explicitly. The causal prism, elastic block pair, and elastic scene use opt-in factories with their own feature contracts. [Migration and solver conventions](simulation.md#special-relativity)

## Feature matrix

Test names refer to entry points in [the unit test runner](../test/main.c). Listed tests provide representative evidence. Each open action spells out the rest of the release decision for that family.

| Public feature | Classical path and existing evidence | Quasi-rigid SR path and existing evidence | Causal path and Stage 7 action |
| --- | --- | --- | --- |
| World creation, stepping, configuration and units | Classical default with world tuning, sleeping, continuous collision, and worker selection. `WorldTest`, `LargeWorldTest`. | Configurable light speed, gamma, shape contraction, energy accounting, and uniform external force or no gravity. Test free motion, speed limits, force, the classical limit, and step refinement in `RelativityTest`. Mode and light speed are configured before stepping. | Dedicated world factories and step results. World time advances in seconds at the engine API and the material APIs use `ct`. Check invalid or inapplicable settings and document world tuning by mode. Preserve the configuration in SR replay. |
| Body lifecycle, mass, sleep and locks | Static, dynamic, and kinematic bodies, including lifecycle changes, mass edits, and sleep. `BodyTest`, `WorldTest`. | Massive dynamic bodies use canonical momentum, and prescribed kinematics and dormant clocks have dedicated cases. There are mass-lifecycle and free-motion lock tests. Translational locks and massless endpoints still affect contact and joint eligibility. | Material cells and body indices are separate from rigid handles. Verify SR endpoint and lock combinations with collisions, joints, type changes, sleep/wake and post-creation edits. |
| Forces, impulses, rotation, clocks and energy | Velocity-based integration and Box3D point forces. `BodyTest`, `WorldTest`. | Lab three-force and momentum impulse, dynamic rest-frame spin, Thomas precession, proper time, and spin/heat energy accounting. `RelativityTest`, `RelativisticImpactTest`, `RelativisticFramesTest`. Clock and radio behavior also has rendezvous fixtures. | Material initialization and local traction, cell/face samples and material four-momentum; no rigid force or clock API. Verify SR spin/inertia and force/state edits through replay, including sleeping and accumulating heat. Document the V1 energy and frame conventions. |
| Explosion and wind convenience APIs | Inherited projected-area effects. | Explosion writes the cached velocities directly using inverse mass/inertia. Wind uses inherited projected-area and relative-speed formulas with the rigid transform. Neither is covered by D. | No corresponding material calls. Resolve explosion momentum semantics before enabling a drop-in SR default. Define wind as an explicit prescribed gameplay law with a documented frame or add an SR model and tests. |
| Convex shapes and runtime compounds | Sphere, capsule, hull, transformed hull, and multiple shapes on one body. `ShapeTest`, `CompoundTest`, `CollisionTest`. | Convex targets contract about the body COM. Child shapes on a compound share that transform. Query, ray, impact and mass-center tests cover representatives. | Near-relaxed cuboids use a separate deforming geometry. Add default-mode cases for transformed/asymmetric children, mass and geometry edits, and mixed contact/CCD pairs. |
| Mesh, height field, baked compound, materials | Static terrain, mesh material tables and baked compounds, with other body types subject to each shape's restrictions. `MeshTest`, `HeightFieldTest`, `CompoundTest`. | Persistent terrain contacts and swept smooth static triangle/compound response have coverage. Kinematic convex CCD and kinematic mesh handoff have distinct dispatch. Material edits can change eligibility. | Elastic faces and overlap patches replace triangles and materials from rigid shapes. Verify moving mesh paths where permitted, per-triangle material changes, and friction/CCD handoffs for mesh, height field and baked compound. |
| Persistent contact, friction, restitution, stacking | Scalar/wide manifold response, restitution, sliding and rolling resistance, conveyor tangent speeds and joints in the same solver. `RestitutionTest`, `ManifoldTest`, `DeterminismTest`. | Massive free-translation joint-free dynamics support normal and sliding impulses and heat. Resting stacks, initial overlap, moving/rotating supports and boosted friction have tests. D covers the conditions below. | The elastic scene exchanges shallow, frictionless normal traction and allows sliding and separation. Release gates include jointed and locked rigid contacts, material options and persistent/CCD transitions. |
| Continuous collision and bullets | Classical TOI clamps pose. Bullets also check dynamic and kinematic targets. | Smooth eligible convex impacts can resolve by momentum during drift. Static surfaces can hand off to persistent contacts. Other eligible legacy clamps report through D. `RelativisticImpactTest`, `RelativisticFallbackTest`, `RelativisticFramesTest`. | Swept face patches test arrival times and light cones; no rigid bullet mode. Test non-bullet crossings as well as bullet fallbacks, rotating or accelerating geometry, friction, kinematics and callbacks. |
| Joints and character constraints | Distance, revolute, prismatic, spherical, weld, motor, parallel, wheel, mover, pogo, and filter. `JointTest`, `MoverTest`. | Each velocity-solving type has SR rows with restricted endpoints and targeted fixtures. Filter joints control pairs but their presence currently disqualifies otherwise eligible contacts and swept impacts. Quasi-rigid joint rows can transmit an impulse through an island in one step. | Local normal attachments can carry tension through a finite material connector. Rigid motor, hinge, lock and character-joint APIs have no causal equivalent. Gate SR on joint/contact combinations, motors/limits, locking, endpoint changes and reactions. |
| World, body and shape queries, mover geometry and transforms | World/body rays, overlaps and casts, mover casts and planes, shape rays/closest point, transforms and broad-phase AABBs. `BodyQueryTest`, `ShapeTest`, `MoverTest`, `WorldTest`, `LargeWorldTest`. | World-aware geometric queries can use contracted targets. Legacy local/world point and direction transforms remain rigid. Use the body affine transform for the contracted geometry. Body capsule casts with a supplied rotation change use the inherited noncontracted sweep. AABB overlap uses broad-phase bounds. `RelativisticRayTest`, `RelativisticQueryTest`. | Dedicated prism/cell/face samplers. The ordinary spatial query APIs search the rigid broad phase. Resolve or document the rotating-cast approximation and verify mover planes, filters, large coordinates, point transforms and query bounds. |
| Low-level geometry, construction and host utilities | Geometry builders, shape distance, TOI and manifold functions take shape data and transforms. Allocator, IDs, logging, math, timing and version queries are shared. | Low-level geometry has no world or velocity input. The calling code selects world-aware contraction. Standalone collision functions operate on their supplied geometry. | Causal material evaluation and local sampling are in `causal.h`. Verify this distinction in API migration guidance. |
| Sensors, collision/query filtering and callbacks | Masks, groups, filter joints, custom filter, preSolve and material mixers. Overlap/sweep sensor handling and begin/end events. | Sensor tests cover contracted overlap, casts through terrain, relative translation, filtering and lifecycle. CCD callback eligibility varies by path. Custom filter has a swept-pair test. Callback veto, mixer effects and persistence need a combined matrix. | No rigid sensor or callback API. Treat callback decisions and callback recording as different contracts. Sensor sweeps approximate curved or bounce-and-return motion. |
| Contact, hit, joint and move events, debug drawing | Ordinary event buffers and rigid debug drawing. Existing tests cover lifecycle, hit tracking and replay. | Swept hits have `impactTime` in lab seconds since the start of the world step and can have null contact IDs. Persistent hits have no swept timestamp. `RelativisticImpactTest` and `RelativisticFramesTest` exercise timing, ordering, materials and boosted events. | Dedicated solver statuses and samples. Add SR mixed event tests across fallback/response handoffs, rejected pairs, sleepers, joint events and worker counts. Check observer rendering separately from physics determinism. |
| Recording, replay, queries and checkpoints | Versioned operation stream, layout-gated seed, keyframes, query checking, worker selection and replay viewer. `RecordingTest`. | SR world config is missing from snapshot world settings and SR mutators are missing from the stream. The current frame hash uses poses and velocities. Body data in a raw snapshot does not establish a versioned SR contract. The fixture below can pass replay validation in a classical world. | Starting a recording on a causal world is refused. Stage 7 replay covers quasi-rigid SR. Define explicit behavior for unsupported host callbacks and mode transitions, and test legacy recordings against an explicit classical replay shell. |
| Multithreading, precision and performance | `DeterminismTest` compares several worker counts and available SIMD widths. The benchmark runner provides a classical baseline. | Existing tests exercise several worker counts, but they do not compare complete SR state and event order across workers for the same scene. Scalar/SIMD and float/double builds passing is a separate check. | Causal worlds use a separate step path. Measure SR scalar and wide paths separately and record precision, platform and step-size limits. Require a per-step SR determinism comparison before switching defaults. |
| Samples and Box3D compatibility | `compat_box3d.h` aliases the API and `CompatTest` smoke-tests classical world/body creation via aliases. The complete inherited suite exercises more of the classical engine. | Stage 5 demos, clock/radio and both Gauntlet variants illustrate existing behavior. A compatibility alias to `r3DefaultWorldDef` inherits any change of default. | Existing causal validation is numerical and test-driven. Verify release samples, document explicit classical migration and keep classical suites selecting that mode explicitly. |

Sources for dispatch and semantics include [rigid-world configuration, queries and stepping](../src/physics_world.c), [body coordinate and impulse APIs](../src/body.c), [joint eligibility](../src/relativistic_constraint.c), [the SR impact solver](../src/relativistic_solver.c), [the material API](../include/rebox3d/causal.h), and [the simulation guide](simulation.md#special-relativity).

## D response inventory

| Reasons in `r3RelativityFallbackReason` | Trigger | Verification and release disposition |
| --- | --- | --- |
| `ContactRollingResistance`, `ContactTangentVelocity`, `ContactLinearLock`, `ContactJointedBody`, `JointLinearLock` | Retained reason IDs from earlier SR checkpoints. The current persistent solver handles these interactions for massive bodies. | Lock and joint response, rolling and conveyor behavior, and energy accounting are covered in `RelativisticImpactTest`. |
| `ContactMasslessBody`, `ContactUnsupportedPair` | A dynamic endpoint has nonpositive mass, or the active pair lacks an eligible awake/dynamic endpoint. | `PersistentContactFallbackTest` and `OverflowFallbackTest` exercise massless contact dispatch. |
| `JointMasslessBody` | A velocity-solving joint has a massless dynamic endpoint. | `JointFallbackTest` checks both policies. |
| `JointUnsupportedType` | A joint type outside today's SR switch. Every current public joint type has a branch. | Keep the SR dispatch exhaustive as joint types are added. |
| `ContinuousPoseClamp` | A legacy fast-body sweep finds a solid hit eligible for a classical pose clamp. | Unsupported legacy paths report a classical clamp or skip according to policy. |
| `ContinuousConstrainedKinematic` | A convex moving wall requires a velocity blocked by a linear lock or above the speed cap along the unlocked axes. | Both policies report a skipped response. `ContinuousFallbackTest` tests orthogonal and oblique guide cases. |

The table abbreviates the common `r3_fallback` prefix. Counts are per reason and per latest step. An empty report only describes the response dispatches that ran. It cannot certify that CCD found a pair, that queries agreed with contact geometry, or that external APIs used canonical momentum. [Contact dispatch](../src/relativistic_normal.c), [CCD dispatch](../src/solver.c), [fallback tests](../test/test_relativistic_fallback.c)

## Reproduced release blockers

These are public-API probes on the standard Debug build. Use one worker, zero gravity, and `c = 100` in the SR cases. Keep the usual defaults unless specified.

1. **Replay validates an SR recording in classical mode.** Create a strict SR world and a free dynamic sphere with `vx = 40`. Start recording with the sphere already in the seed, step by `0.125 s` with one substep and stop recording. `r3ValidateReplay` returns true. The replay world reports mode `r3_relativityOff` and `c = 299792458`. The seed omits the SR world config and the frame hash accepts matching pose and velocity. Add configuration and canonical-state validation before relying on replay as an SR regression gate. [Snapshot world fields](../src/world_snapshot.c#L488), [frame hash](../src/recording.c#L1201)
2. **CCD can skip a crossing with an empty report.** Use two radius-`0.5` spheres at `x = -4` and `0`. Give the first `vx = 40`, restitution `1` on both, and step by `0.2 s` with four substeps. An accepting preSolve callback on both shapes plus a kinematic target, or friction `0.5` on both plus a dynamic target, disables the relevant SR sweep. For a bullet, compatibility clamps near `x = -0.995` and reports one classical clamp. Strict finishes near `x = 4` and reports one skipped clamp. With a non-bullet, both SR policies reach `x = 4` with zero clamps and zero hits. A smooth static control reflects to about `x = -5.917` with one hit. An accepting preSolve callback on the static control still runs and reflects. Fix or expose the omitted CCD cases and test hits, callback decisions, final pose and momentum. [Swept eligibility](../src/relativistic_solver.c), [legacy sweep tree selection](../src/solver.c)
3. **A filter-only joint rejects an unrelated rigid contact.** In strict SR, put a radius-`0.5` dynamic sphere at `x = -0.8` moving at `vx = 1` toward an overlapping static sphere at the origin. Add a filter joint between the dynamic sphere and an unrelated static sphere at `y = 10`. Step `1/60 s` with four substeps. The report counts one skipped `r3_fallbackContactJointedBody`. Exclude pure pair filters from the mechanical joint eligibility check and cover the same setup through CCD. [Contact eligibility](../src/relativistic_normal.c#L52), [swept eligibility](../src/relativistic_solver.c#L22)
4. **Explosion splits velocity from canonical momentum.** In strict SR, create a radius-`0.5` sphere with default density at `x = 1` moving with `vx = 40`. Call `r3World_Explode` with the default definition changed to radius `3` and impulse per area `8`. The velocity getter changes from `40` to about `40.012`. The momentum getter is unchanged until the next step. The raw velocity update also bypasses the SR impulse's spin and speed handling. Route this API through canonical momentum or explicitly gate it under SR. [Explosion response](../src/physics_world.c#L4030)

## Exit gates and order

1. **Replay and checkpoints.** Record the SR mode, speed and gamma limits, gravity model, geometry and energy switches, fallback policy, and supported setting changes. Restore the body and world state on restart and seek. Compare canonical spatial and spin momentum, proper time, internal energy and relevant caches as well as pose and velocity. Prove that a deliberately altered SR field is detected and old classical recordings still use their classical semantics.
2. **Worker determinism.** Run repeatable SR fixtures with one and several workers. Compare per-step state, event order and fallback reports. Include sleep/wake, a mixed terrain/compound scene, several impact paths, joints, sensors, and geometry and material edits. Specify same-build and cross-build expectations separately.
3. **Solver and API parity.** Fix the reproduced solver/force gaps and the reachable unsupported combinations in the matrix. Where an intentional limit remains, document and enforce it at the public boundary. For every supported default fixture require zero classical and skipped counts and positive evidence of the expected response, event or query result.
4. **Release validation.** Verify the supported default configurations, replay and worker parity, migration, representative samples, and the inherited suite with explicit classical mode before tagging. Matched scalar and wide measurements are reference data. Performance targets are deferred for this release.

## Solver parity follow-up

- The explosion regression now checks immediate canonical momentum, the speed cap, and momentum after the next step. Explosion geometry and wind remain prescribed gameplay loads. The public header documents their lab-frame meaning.
- Filter-only joints enforce collision pair exclusions. An unrelated filter joint leaves both persistent SR mesh contact and swept convex response eligible.
- Eligible dynamic and kinematic sweeps run the preSolve callback at the hit. Tests accept and veto the same setup. Dynamic frictional sweeps preserve the contact boundary for the persistent SR solver, including bullet and sleeper cases. Fast kinematic crossings that require the legacy path now report a classical or skipped clamp for ordinary fast bodies as well as bullets.
- Rotating body capsule casts advance against the contracted target throughout the supplied rotation. A test covers a contracted hit and an uncontracted-only hit at high speed.
- Swept convex kinematic walls apply sliding friction, conveyor drive, and rolling resistance in strict SR. Tests cover bullets, non-bullets, sleepers, inelastic impacts, persistent contact after TOI, preSolve vetoes, and work and heat accounting. The worker matrix compares these hits across 1, 2, 4, and 5 workers.
- Persistent contact and joint rows support lab-fixed linear locks and solve together in mixed awake islands. Dynamic pairs and prescribed supports have native rolling resistance and conveyor drive, with work and heat checks. Sweeps against smooth walls use the projected normal for locked bodies. Dynamic sweeps that meet a constrained body hand off to the coupled persistent solver, holding dynamic joint partners at the same time.
- The default rigid SR scope includes massive dynamic bodies and prescribed supports. It keeps massless dynamic endpoints and overconstrained kinematic sweeps behind explicit diagnostics. Swept kinematic impacts transfer load to joint partners during the post-drift solve.

## Performance baseline

The benchmark runner selects explicit classical or strict SR physics through `--solver=classical` and `--solver=sr`. Its SR output reports classical and skipped counts summed across reasons. Reported simulation time sums the engine's step timings after the initial step, excluding the runner's fallback counting.

The table compares checkpoint `ece9480` with the optimized solver. Each time is the median of three Release runs on an Intel Core i5-7500T, with one worker pinned to CPU 0 or four workers pinned to CPUs 0–3. The SR runs used `c = 100` world units per second and reported zero classical or skipped responses.

| Workload | Build and workers | Before | After |
| --- | --- | ---: | ---: |
| `sr_contact_stacks`, 96 moving bodies, 120 steps | AVX2, 1 | 2,093 ms | 1,262 ms |
| `sr_contact_stacks` | AVX2, 4 | 2,058 ms | 608 ms |
| `sr_contact_stacks` | SIMD disabled, 1 | 1,989 ms | 1,260 ms |
| `sr_impact_lanes`, 48 moving bodies, 90 steps | AVX2, 1 | 133.1 ms | 125.7 ms |
| `sr_impact_lanes` | SIMD disabled, 1 | 122.7 ms | 122.4 ms |

The matched classical AVX2 stack run took 7.34 ms with one worker. These timings measure the workloads produced by each solver, including differences in resulting trajectories.

The baseline Callgrind profile attributed 62% of instructions to momentum-axis speed, constraint momentum, and the normal derivative. The normal root solver now reuses the transverse mass-shell term and angular terms across trial impulses. Normal-only sweeps update canonical momentum directly and publish cached velocities once after the sweeps. Contact-only islands run in parallel worker blocks while preserving contact order within each island. Mixed contact and joint islands retain their coupled schedule. The full one-worker AVX2 stack profile went from 15.69 billion to 10.29 billion instructions, a 34% reduction. The host denied hardware performance events, so these are Callgrind's instruction counts for the whole benchmark process, including setup and the first step.

```sh
cmake -S . -B build/perf -DCMAKE_BUILD_TYPE=Release -DRBOX3D_SAMPLES=OFF -DRBOX3D_UNIT_TESTS=OFF -DRBOX3D_BENCHMARKS=ON
cmake --build build/perf --target benchmark
cd build/perf
./bin/benchmark --benchmark=sr_contact_stacks --workers=1 --repeats=3 --solver=classical
./bin/benchmark --benchmark=sr_contact_stacks --workers=1 --repeats=3 --solver=sr --light-speed=100
./bin/benchmark --benchmark=sr_contact_stacks --workers=4 --repeats=3 --solver=sr --light-speed=100
valgrind --tool=callgrind --callgrind-out-file=stacks.callgrind ./bin/benchmark --benchmark=sr_contact_stacks --workers=1 --repeats=1 --solver=sr --light-speed=100
callgrind_annotate --auto=no stacks.callgrind
```

Use `sr_impact_lanes` for the swept scene and configure another build with `RBOX3D_DISABLE_SIMD=ON` for scalar timings. The two Gauntlet samples also ran 45 frames each under software rendering with zero reported rendering errors.

### Follow-up normal impulse optimization

Each normal solve now starts from its endpoints' current canonical mass shells. A trial impulse updates the squared norm using the projected momentum and allowed-axis length. Trials with large cancellation or a norm outside the fast path's numeric range rebuild from spatial momentum. The row solver keeps its existing convergence tolerance, and applying the accepted impulse rebuilds the canonical momentum. The high-gamma persistent-impact fixture checks stopping along the normal while preserving tangential momentum.

Alternating three pinned runs against the preceding optimized build gave these median step totals on the same machine. All strict SR runs reported zero classical or skipped responses.

| Workload | Build and workers | Previous | Follow-up |
| --- | --- | ---: | ---: |
| `sr_contact_stacks` | AVX2, 1 | 1,259 ms | 984 ms |
| `sr_contact_stacks` | AVX2, 4 | 616 ms | 539 ms |
| `sr_contact_stacks` | SIMD disabled, 1 | 1,250 ms | 974 ms |
| `sr_impact_lanes` | AVX2, 1 | 125.9 ms | 125.9 ms |
| `sr_impact_lanes` | SIMD disabled, 1 | 120.7 ms | 121.4 ms |

Callgrind measured 7.56 billion instructions for the full AVX2 one-worker stack run, down from 10.29 billion in the preceding round and 15.69 billion at `ece9480`.

## Release benchmark runs

The Release builds at `53015fe` ran the 96-moving-body stack and 48-moving-body impact scenes in explicit classical mode and strict SR at the default light speed and at `c = 100`. Each configuration uses three fresh runs, a 60 Hz step, four substeps, and continuous collision. The Intel Core i5-7500T ran one worker pinned to CPU 0 or four workers pinned to CPUs 0–3. The AVX2 and SIMD-disabled builds used float positions.

The percentiles are pooled over the measured engine steps, with 357 stack samples or 267 impact samples per row. Each invocation records one run so the profile exporter preserves that run's individual step times. The table excludes each world's first step. Rendering and application work are outside the measurement. All 48 core strict SR runs reported zero classical and skipped responses.

| AVX2 scene | Mode | Workers | Median ms | p95 ms | p99 ms | Max ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Stacks | Classical | 1 | 0.058 | 0.075 | 0.104 | 0.108 |
| Stacks | Strict SR, default light speed | 1 | 7.10 | 9.79 | 11.51 | 18.05 |
| Stacks | Strict SR, c = 100 | 1 | 8.95 | 9.69 | 14.84 | 17.40 |
| Stacks | Classical | 4 | 0.066 | 0.076 | 0.112 | 0.121 |
| Stacks | Strict SR, default light speed | 4 | 4.31 | 5.37 | 9.59 | 13.49 |
| Stacks | Strict SR, c = 100 | 4 | 4.61 | 5.17 | 9.97 | 10.24 |
| Impact lanes | Classical | 1 | 0.019 | 0.041 | 0.065 | 0.072 |
| Impact lanes | Strict SR, default light speed | 1 | 0.30 | 1.79 | 12.57 | 12.70 |
| Impact lanes | Strict SR, c = 100 | 1 | 0.30 | 8.07 | 17.33 | 17.52 |
| Impact lanes | Classical | 4 | 0.029 | 0.057 | 0.090 | 0.116 |
| Impact lanes | Strict SR, default light speed | 4 | 0.31 | 2.11 | 12.98 | 13.08 |
| Impact lanes | Strict SR, c = 100 | 4 | 0.31 | 8.68 | 18.21 | 18.79 |

The SIMD-disabled SR build gave the same broad pattern. At the default light speed, four-worker stack and impact p95 were 5.03 ms and 1.85 ms. With `c = 100`, the four-worker impact p99 was 18.00 ms. In the AVX2 four-worker impact run at `c = 100`, 9 of 267 measured steps exceeded the full 16.67 ms frame interval. The worst of those steps spent over 99% of engine time in the constraints phase, which includes continuous collision handling.

An illustrative 8 ms physics budget leaves about half a 60 Hz frame for application work. At default light speed with four AVX2 workers, both core scenes fit that budget at p95 and exceeded it at p99. The one-worker stack exceeded the budget at p95. The reduced-light-speed impact scene exceeded the full frame interval at p99 on both worker counts.

### Scale stress runs

Each stress workload ran once per solver on four AVX2 workers with default light speed for strict SR. The timeout caps total process time at 150 seconds. The exporter writes frame samples when a run finishes, so timed-out runs have no percentiles or completed fallback report.

| Workload | Bodies | Classical p95 | Strict SR p95 | Strict SR max |
| --- | ---: | ---: | ---: | ---: |
| Joint grid, 19,800 joints | 10,000 | 8.95 ms | 223.45 ms | 261.46 ms |
| Mesh drop | 10,001 | 13.09 ms | 150 s timeout | — |
| Sleep and wake pyramids | 2,101 | 1.97 ms | 150 s timeout | — |

The strict SR joint grid reported zero classical and skipped responses. Every measured grid step exceeded the 16.67 ms frame interval.

For each repeat, run from a fresh directory and replace the benchmark executable path with the corresponding Release build. Use `taskset -c 0` for the one-worker setting, `--solver=classical` for the classical case, or add `--light-speed=100` for reduced-c SR. Compute percentiles from column one of the resulting `.dat` files after dropping each file's first row.

```sh
taskset -c 0-3 /path/to/benchmark --benchmark=sr_contact_stacks --workers=4 --repeats=1 --record-steps --solver=sr
```

## Verification

The full 43-group test runner passed in standard Release, standard SIMD Debug, SIMD-disabled Debug, double-position Debug, and ASan/UBSan Debug with leak detection disabled. The inherited classical fixtures and the `compat_box3d.h` smoke test explicitly select classical mode. The release build still emits GCC's existing `-Wmaybe-uninitialized` warnings for support simplex indices in `src/distance.c`.

`RelativisticDeterminismTest` passed under ThreadSanitizer. The supported scene uses the default strict policy, compares the simulated state, events, queries, and diagnostics at 1, 2, 4, and 5 workers, and requires zero classical or skipped counts at every step. The fallback tests verify a skipped massless contact and the compatibility response for the same configuration. These checks cover determinism across worker counts in the same build.

`RecordingTest` exercises default SR replay and checkpoints, detects tampered SR state, and restores classical recordings. A public-API drop at the default light speed produced a contact event, settled on the floor, and reported zero classical or skipped responses over 120 steps. Its recording validated at four workers. Layout-matched format 6.10 recordings with version 11 snapshots replayed, sought, and restarted in classical mode at 1 and 4 workers in standard, scalar, and double-position builds. A snapshot with a different layout hash was rejected.

Three-Lane Relativity Lab, Relativistic Gauntlet (Observer), Clock & Radio Rendezvous, Stage 5 - Contracted CCD, Stage 5 - Moving Wall, and Single Box Restitution each rendered 45 frames under Xvfb and llvmpipe with zero Sokol errors. The inherited sample worlds explicitly select classical physics, and the SR demos configure their mode before stepping.

For an existing build configured with `RBOX3D_UNIT_TESTS=ON`, run from its build directory.

```sh
cmake --build . --target test
./bin/test
./bin/test RelativisticDeterminismTest
./bin/test RelativisticFallbackTest
./bin/test RelativisticFramesTest
./bin/test RelativisticImpactTest
./bin/test CausalSceneTest
```

Use separate build directories with `RBOX3D_DISABLE_SIMD=ON` and `RBOX3D_DOUBLE_PRECISION=ON` for the other two configurations. The inherited test executable is the entry point for this project.
