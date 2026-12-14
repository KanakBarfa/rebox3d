# Simulation
Rigid body simulation is the primary feature of ReBox3d. It is the most complex part of
ReBox3d and is the part you will likely interact with the most. Simulation sits on top of
the foundation and collision layers, so you should be somewhat familiar with those by now.

Rigid body simulation contains:
- worlds
- bodies
- shapes
- contacts
- joints
- events

There are many dependencies between these objects so it is difficult to
describe one without referring to another. In the following, you
may see some references to objects that have not been described yet.
Therefore, you may want to quickly skim this section before reading it
closely.

## Ids
ReBox3d has a C interface. Typically in a C/C++ library when you create an object with a long lifetime
you will keep a pointer (or smart pointer) to the object.

ReBox3d works differently. Instead of pointers, you are given an *id* when you create an object.
This *id* acts as a [handle](https://en.wikipedia.org/wiki/Handle_(computing)) which helps avoid
problems with [dangling pointers](https://en.wikipedia.org/wiki/Dangling_pointer).

This also allows ReBox3d to use [data-oriented design](https://en.wikipedia.org/wiki/Data-oriented_design) internally.
This helps to reduce cache misses drastically and also allows for [SIMD](https://en.wikipedia.org/wiki/Single_instruction,_multiple_data) optimizations.

So you will be dealing with `r3WorldId`, `r3BodyId`, etc. These are small opaque structures that you
will pass around by value, just like pointers. ReBox3d creation functions return an id. Functions
that operate on ReBox3d objects take ids.

```c
r3BodyId myBodyId = r3CreateBody(myWorldId, &myBodyDef);
```

There are functions to check if an id is valid. ReBox3d functions will assert if you use an invalid id.
This makes debugging easier than using dangling pointers.

```c
if (r3Body_IsValid(myBodyId) == false)
{
    // oops
}
```

Null ids can be established in a couple of ways. You can use predefined constants or zero initialization.
```c
r3BodyId myNullBodyId = r3_nullBodyId;
r3BodyId otherNullBodyId = {0};
```

You can test if an id is null using some helper macros:
```c
if (R3_IS_NULL(myBodyId))
{
    // do something
}
```

```c
if (R3_IS_NON_NULL(myShapeId))
{
    // do something
}
```

## World
The ReBox3d world contains the bodies and joints. It manages all aspects
of the simulation and allows for asynchronous queries (like AABB queries
and ray-casts). Much of your interactions with ReBox3d will be with a
world object, using `r3WorldId`.

### World Definition
Worlds are created using a *definition* structure. This is a temporary structure that
you can use to configure options for world creation. You **must** initialize the world definition
using `r3DefaultWorldDef()`.

```c
r3WorldDef worldDef = r3DefaultWorldDef();
```

The world definition has lots of options, but for most you will use the defaults. You may want to set the gravity:

```c
// +Y is up; default is {0, -10, 0}
worldDef.gravity = (r3Vec3){0.0f, -10.0f, 0.0f};
```

ReBox3d has no built-in concept of an up direction. Gravity is simply a `r3Vec3` applied to every
dynamic body each step.

If your game doesn't need sleep, you can get a performance boost by completely disabling sleep:

```c
worldDef.enableSleep = false;
```

You can also configure multithreading to improve performance:

```c
worldDef.workerCount = 4;
worldDef.enqueueTask = myAddTaskFunction;
worldDef.finishTask = myFinishTaskFunction;
worldDef.userTaskContext = &myTaskSystem;
```

Multithreading is not required but it can improve performance substantially.

### World Lifetime
Creating a world is done using a world definition.

```c
r3WorldId myWorldId = r3CreateWorld(&worldDef);

// ... do stuff ...

r3DestroyWorld(myWorldId);

// Nullify id for safety
myWorldId = r3_nullWorldId;
```

You can create up to 128 worlds. These worlds do not interact and may be simulated in parallel.

When you destroy a world, every body, shape, and joint is also destroyed. This is much faster
than destroying individual objects.

### Simulation
The world is used to drive the simulation. You specify a time step
and a sub-step count. For example:

```c
float timeStep = 1.0f / 60.0f;
int subStepCount = 4;
r3World_Step(myWorldId, timeStep, subStepCount);
```

After the time step you can examine your bodies and joints for
information. Most likely you will grab the position off the bodies so
that you can update your game objects and render them. Or more optimally, you
will use `r3World_GetBodyEvents()`.

You can perform the time step anywhere in your game loop, but you should be aware of the
order of things. For example, you must create bodies before the time
step if you want to get collision results for the new bodies in that
frame.

You should use a fixed time step. By using a larger time step you can improve performance in
low frame rate scenarios. But generally you should use a time step of 1/30 seconds (30Hz) or smaller.
A time step of 1/60 seconds (60Hz) will usually deliver a high quality simulation.

The sub-step count is used to increase accuracy. By sub-stepping the solver
divides up time into small increments and the bodies move by a small amount.
This allows joints and contacts to respond with finer detail. The recommended
sub-step count is 4. However, increasing the sub-step count may improve
accuracy. For example, long joint chains will stretch less with more sub-steps.

### Special Relativity {#special-relativity}

`r3DefaultWorldDef()` selects `r3_relativitySpecial` and `r3_relativityFallbackStrict`.
The quasi-rigid solver uses a single inertial lab frame. The following definition
scales the speed of light and disables gravity.

```c
r3WorldDef worldDef = r3DefaultWorldDef();
worldDef.speedOfLight = 100.0;
worldDef.gravityModel = r3_gravityModelOff;
r3WorldId world = r3CreateWorld( &worldDef );
```

Use the same length and time units for `speedOfLight` and body velocities. The
default speed of light is 299,792,458 meters per second, scaled by the configured
length units per meter. Set the mode and speed of light before the first step
that advances time. The `timeStep` argument to `r3World_Step` is lab time in seconds.
Set `worldDef.relativityMode = r3_relativityOff` before creation for the previous
classical behavior, including classical gravity with `r3_gravityModelDefault`.
The Box3D alias `b3DefaultWorldDef()` uses the same defaults. Applications that
previously enabled SR and relied on inherited responses can explicitly select
`r3_relativityFallbackCompatibility`. Read the
[solver fallback report](#unsupported-solver-responses) after stepping.

The default supports massive dynamic rigid bodies, prescribed supports, and the
contact, joint, and query paths described below. Massless dynamic endpoints and
overconstrained kinematic sweep responses have explicit diagnostics. Equal-lab-time
geometry and quasi-rigid constraints permit impulse propagation across an island
within one step. For finite-speed material response, explicitly create a
[causal material world](#causal-scenes-with-independently-oriented-bodies).

Dynamic-body mass is rest mass, including stored internal energy divided by
the squared speed of light. The force APIs apply lab-frame three-force, with
units of mass times length divided by seconds squared. The linear impulse APIs
add lab-frame three-momentum, with units of mass times length per second. With
`r3_gravityModelUniformForce`, including the default gravity model for SR worlds,
the gravity contribution to force is `restMass * gravityScale * gravity`. Linear
damping reduces spatial momentum in the lab frame. Forces and linear impulses
respect the body's linear motion locks.

The engine integrates momentum in double precision and derives the center-of-mass
speed, Lorentz factor, and translational energy from it. Kinematic bodies follow
prescribed velocities, subject to the same speed limits. The `maxGamma` setting
and any explicit maximum linear speed also apply to velocity and target-transform
requests. A target transform can fall short if reaching it would exceed a limit.
Use `r3Body_GetSpeed` and `r3Body_GetGamma` for measurements near the speed of light.
`r3Body_GetLinearVelocity` and `r3Body_GetMomentum` return float vectors, so rounding
can hide small speed differences at high gamma.

`r3Body_GetProperTime` reports the center-of-mass clock in seconds since body
creation. The clock integrates lab time divided by the translational Lorentz
factor. Enabled static and sleeping bodies accumulate lab time, and disabled
bodies pause their clocks. The clock model covers translation. The SR rotation
solver and point-velocity queries use [rest-frame spin](#rest-frame-spin).

With `contractShapes` enabled, `r3Body_GetAffineTransform` maps the rest shape to
a contracted lab-time shape for rendering or custom queries. Ray casts, body
and world shape casts and overlaps, and convex closest-point queries use that
same contraction for moving spheres, capsules, and hulls, including the child
shapes of runtime compounds. Queries use the target's current velocity even
when given a different target pose. The target is fixed at that lab-time
configuration for the duration of the query.

The query proxy and its radius are specified in lab coordinates relative to
the supplied origin. The target's rounding is applied in rest space before
contraction. Cast fractions measure progress along the supplied translation,
and hit points and normals are reported in lab coordinates. The body
closest-point query measures distance to convex cores. The shape closest-point
query includes the shape's rounding.

Moving convex proxies conservatively enclose every contraction axis, so
queries see velocity and mass-center edits immediately. In double-precision
SR worlds, ray and shape-cast traversal retain the full world origin to avoid
dropping candidates at large coordinates. Convex sensors and lab-static mesh
and height-field sensors test contracted overlaps and observe supported linear
visitor sweeps. Character mover casts and planes use contracted convex targets.
`r3Body_TimeOfImpactMover` also accounts for contraction during a supplied body
rotation. It interpolates orientation and holds the contraction map fixed from
the body's current lab velocity throughout the query.

### Rest-frame spin

For dynamic bodies in SR mode, the angular velocity API uses intrinsic spin
in radians per second of the center's proper time. Its components use the axes
of the instantaneous rest frame obtained by a pure boost from the lab. The
rotation quaternion maps local body axes into these rest-frame axes.
Prescribed kinematic rotation uses radians per second of lab time.

Let `β` be the center velocity divided by the speed of light and let `n`
point along it. The body tetrad consists of the unit time axis
`(γβ, γ)` and three spacelike axes. A rotated body axis `a` has tetrad
components `(a + (γ - 1)(a · n)n, γ(β · a))`, with the time component last.
The solver represents this tetrad using the four-momentum and quaternion.

The rest axes follow a velocity-space geodesic through each substep's net
change in center velocity on either side of drift, including applied forces
and persistent constraints. In the continuous limit this gives Fermi–Walker transport and
Thomas precession. The circular-orbit reference angle per revolution is
`-2π(γ - 1)`. [Thomas precession derivation](https://galileoandeinstein.phys.virginia.edu/Elec_Mag/2022_Lectures/EM_68_Thomas_Precession.html)

Intrinsic spin evolves through Euler's equations using rest inertia and
elapsed proper time. Direct velocity edits prescribe the new boost with
the current orientation.
Angular locks restrict both intrinsic spin and the transport rotation.
Swept impacts update the clock rate at the event and use the translational
impulse model. The persistent scalar contact solver includes spin.

Geometry is a quasi-rigid equal-lab-time slice. Let `C` be the contraction
map at the center and `r` a local offset from the center of mass after
quaternion rotation. The modeled offset on the slice is `C r`.
The point velocity getters hold the boost fixed. They add `C (spin × r) / γ`
to the center velocity of a dynamic body, or `C (spin × r)` for prescribed
kinematic spin measured per second of lab time. The world-point getter
takes a point on the lab slice, such as a local point mapped through
`r3Body_GetAffineTransform`.
With contraction disabled, `C` is the identity. These instantaneous
estimates omit changes in the boost during acceleration.
They approximate rotation when local surface motion is small compared with
the speed of light. Linear sweeps keep orientation fixed during a flight segment.

### Elastic and inelastic sphere impacts

In an SR world, the scalar solver handles a pair of dynamic bodies when each
has one solid sphere centered at its center of mass, the mixed friction is zero,
both rolling resistances are zero, and mixed restitution is in `[0, 1]`.
Set both shapes' friction to `0.0f` to select this response with the default
material mixing. The default mix takes the higher of the two restitution
values. With CCD enabled, convex pairs involving joints or linear locks use the
geometric handoff described below. Collision filters, enabled custom
filtering, and an active preSolve callback can veto swept impacts.

With continuous collision enabled, both centers advance at their current lab
velocities until first contact. The scalar solver computes the outgoing
four-momenta in the center-of-momentum frame and advances the remaining
lab time with the outgoing lab velocities. Each clock integrates its
incoming and outgoing rates on the corresponding intervals. This works for
ordinary dynamic spheres as well as bullets. Disabling contraction uses the
rest radii with the same momentum response. Disabling continuous collision
checks the contact at the start of each substep, so a fast pair can tunnel.

The contact normal comes from the spheres on an equal-lab-time slice. Its
direction in the center-of-momentum frame is obtained by shrinking the
component parallel to the boost by the reciprocal Lorentz factor and
normalizing. The response preserves transverse COM momentum and maps the
normal component from `p_n` to `-restitution * p_n`. Restitution is a COM
momentum ratio. At one, each rest mass is preserved. At zero in a head-on
collision, both bodies leave with the common COM velocity. They retain
separate body IDs.

For restitution below one, the solver first computes the energies required
by the outgoing momenta at the incoming masses. The COM energy left over
is divided equally between the bodies in that frame. Each body's resulting
energy and outgoing momentum determine its new invariant mass, and the
increase in rest energy is stored as heat. This construction conserves total
four-momentum in the absence of external exchanges. Equal shares measured
in the COM frame can give different rest-frame heat increments.

Heat leaves rest geometry and the center of mass fixed. The rest mass is
`coldMass + internalEnergy / c²`, and the rest inertia tensor scales by
`restMass / coldMass`. `r3Body_GetMassData` and `r3Body_SetMassData` use the
heat-free mass and inertia, so callers can round-trip those properties.
`r3Body_GetRestMass`, `r3Body_GetRestRotationalInertia`, and
`r3Body_GetTotalEnergy` include stored heat. A direct
`r3Body_SetInternalEnergy` edit changes the mass shell at fixed lab velocity.
With energy accounting disabled, a supported inelastic sweep still applies
restitution. Dynamic pairs discard the released energy in the COM frame, and
wall responses discard it in the wall frame. Existing heat still contributes
to mass and inertia in SR mode.

Different labs take different equal-time slices. A transverse boost can
therefore change the predicted contact time, even in a symmetric case where
the outgoing momenta agree after transformation. Contraction is fixed along
each drift segment and updated at an impulse.

#### Per-step energy budget

`r3World_GetEnergyBudget` reports the latest step's signed lab-frame
work from applied forces (including uniform-force gravity), swept impacts
with prescribed moving walls, and sliding friction on prescribed supports.
It also reports linear damping and speed-cap
losses. Integration measures force, damping, and capping in that order before
each drift. The budget also includes capping after a relativistic contact
impulse. `heatAdded` sums each body's rest-frame heat increment.
`r3Body_GetTotalEnergy` includes the lab energy of stored heat.

For isolated swept impacts covered by the model, the change in total lab
energy equals external work minus damping and speed-cap losses. The budget
also accumulates the rest-frame heat from supported sliding contacts. Their
spin-inclusive energy audit is described below. Direct state edits, impulses
between steps, other angular work, and work by persistent normal constraints
and joints are outside this balance.

#### Per-body energy diagnostics

`r3Body_GetEnergyBreakdown` reports the cold rest energy, stored rest-frame
heat, rest-frame rotational kinetic energy, and lab-frame translational
kinetic energy alongside both lab energy measures. All fields use mass
times speed squared. For a massive dynamic body in SR mode,

- `labMassShellEnergy` is the energy used by the translational integrator,
  `hypot(c |p|, E_cold + Q)`.
- `labSpinInclusiveEnergy` is the friction audit's energy at the same
  canonical spatial momentum, `hypot(c |p|, E_cold + Q + K_spin)`.
- `labTranslationalKineticEnergy` subtracts `E_cold + Q` from the mass-shell
  energy. It includes the cost of translating the stored heat.

The rest-frame spin term uses `0.5 ω · Iω` with the heat-scaled inertia.
The existing total and kinetic energy getters use their translational
definitions. In classical mode, the spin-inclusive field sums Newtonian
translation and rotation. Stored heat is reported as a separate field.
Bodies without dynamic mass expose their stored internal energy only.

**Energy and momentum V1.** `r3Body_GetEnergyMomentumV1` returns the
spin-inclusive lab energy and canonical spatial momentum in double
precision. The quasi-rigid integrator evolves translation with its
heat-inclusive mass shell and evolves spin as a separate degree of freedom. The
accounting convention includes spin as invariant energy at fixed momentum
and is shared by the body query, friction audit, and the world balance.

`r3World_GetEnergyAuditV1` reports the before and after totals of enabled,
massive dynamic bodies when the latest advancing SR step uses energy
accounting. Its energy change is formed from compensated sums of heat,
spin, and kinetic energy, with the constant cold rest energy removed from
the difference. The balance is

```text
energyChange = externalWork - dampingLoss - speedCapLoss + jointWork + unresolvedEnergy
```

The work term includes applied force and torque, and work reported by
supported prescribed-surface responses. The damping term includes angular
damping. Joint work measures the net change across SR warm starts, velocity
solves, and bias corrections. This can include numerical loss or energy
injection by a motor. Heat is a rest-frame conversion inside the energy
balance. Keep it in the reported body energy instead of adding it again
as external work. Use a zero-duration step to clear the report.

The unresolved term exposes changes outside the audited operators. These
include persistent normal recovery and relaxation effects, speed removed at
angular motion limits, sleeping losses, compatibility responses, and the
difference between the spin-inclusive convention and swept responses that
solve the translational mass shell. Use the separate fallback report for
unsupported response dispatch. The V1 balance gives a common accounting
contract for the quasi-rigid engine. It exposes the effects of approximations that
can violate covariance or alter total energy.

For elastic material the corresponding lab energy and momentum are
integrals of `T00` and `T0i/c` over the chosen lab slice. Include heat and
constitutive strain energy in local rest energy before transforming the
stress-energy tensor. Material under stress contributes momentum flux.
The test rod implements this convention. Quasi-rigid joint bias and springs
remain measured joint work until the solver represents material strain.

#### Contracted contacts and sweeps

The translational model uses an equal-lab-time geometry slice. Each linear
sweep holds orientation and the contraction map fixed for its flight segment.
Impulses can change contraction for the next segment. The broad phase bounds
the actual rest-shape core vertices across all possible contraction axes and
includes rounding and proxy margins. This keeps immediate world queries valid
after velocity and mass-center edits. The impact drift uses a separate
swept broad phase to select potential dynamic pairs for each flight segment.

Initially separated, smooth dynamic convex pairs use contracted CCD and the
isolated momentum response described above. Runtime compound shapes participate
through their attached convex shapes. A frictional dynamic sweep can hold both
bodies at the contact boundary for the persistent solver on the next step.
The sweep preserves their momenta during the handoff. An eligible sleeping
target wakes at the boundary. When three or more dynamic bodies meet at
the same time in an elastic group, the solver first stops closure along the
group's active normals. It scales the resulting impulses to restore incoming
lab energy, checking that the outgoing bodies separate along those normals.
The impulses conserve total spatial momentum before speed caps. The drift uses
individual collision responses for other swept ties and bounds the number of
events per substep.

Continuous collision accepts small approaching sphere overlaps from roundoff
and handles force or damping kicks that expand previously separated convex
shapes into contact. CCD checks dormant bodies on each actual flight segment.
A hit activates the recipient at the time of impact, so subsequent rebounds
and transfers can reach other sleepers during the same step. The solver
updates swept bounds when an impact changes motion. Newly active bodies
participate in CCD immediately and join the persistent contact and joint
solver at the next world step.

Smooth static convex surfaces, meshes, height fields, baked static compounds,
and translating kinematic convex targets support swept normal reflection.
Restitution scales the outgoing normal momentum in the wall's normal rest
frame. With energy accounting enabled, the body stores the wall-frame energy
released by inelastic reflection as heat. Prescribed kinematic motion can
also do work on the body. Unsupported static CCD contacts clip the current
drift and hand the response to persistent contact processing. Swept hits
report the world-space impact point, struck surface material, a null contact
ID, and an `impactTime` measured in seconds from the start of the latest
`r3World_Step`. A simultaneous elastic group shares its solver event time.
Persistent and speculative hits have `hasImpactTime == false`.

For a convex kinematic wall, the swept response also applies sliding friction,
conveyor drive, and rolling resistance at the impact witness. The conveyor's
shape-local velocity is rotated to lab axes and projected onto the contact
plane. The rolling impulse opposes relative spin tangent to that plane and
is bounded by the normal load times the mixed rolling-resistance length.
An impulse can wake and spin up a sleeping target. The post-impact
translation and spin advance over the remainder of the substep. With energy
accounting enabled, the audit includes prescribed wall and conveyor work,
stored heat, and any angular speed-cap loss from the swept drift. With
accounting disabled, the kinematic sweep dissipates inelastic and frictional
losses without storing heat.

For eligible dynamic and kinematic convex sweeps, `preSolve` receives the
lab-frame witness and normal and can veto the impact. Filter-only joints apply
their pair exclusions without affecting eligibility of unrelated collisions.

A translational lock acts as a fixed lab-frame guide through the center
of mass. At a smooth wall, the sweep projects the reflection normal onto
the allowed axes and uses the wall speed along that projected plane.
If the wall requires motion along a fully blocked normal or beyond the
speed limit in the allowed subspace, the sweep reports
`r3_fallbackContinuousConstrainedKinematic` and skips the response in both
policies. Kinematic swept impacts act locally. Native joint rows transfer the
resulting load when the solver relaxes after the drift.

Swept dynamic pairs with locks or mechanical joints, and jointed arrivals
at static walls, use a geometric handoff. The sweep holds the struck bodies
and their dynamic joint partners at a common time for the rest of the world
step. The next step resolves their contact and joint impulses together.
Prescribed bodies continue their own motion.

Persistent contacts apply unilateral momentum impulses along lab-space
normals. Each solver row uses the velocity of the contact point and applies
the corresponding torque around the center of mass. Its spin response uses
the boost frozen at the start of that substep. The scalar solver
handles massive dynamic bodies, including those with translational locks
or supported mechanical joints, as well as prescribed and static supports.
Locked directions receive guide reactions through the center of mass.
The solver projects both impulse and position recovery onto permitted
directions. Contacts and joints in an awake island share deterministic
iterations before and after drift. Hull pairs can use
multipoint clipping on the affine geometry, and support-based contacts
provide a single point when clipping is unavailable. Contraction invalidates
rigid-pose recycling. Warm starting reuses contact features when their
normals and anchors still agree. Persistent restitution uses lab normal
point-speed targets at fixed rest mass. Persistent dynamic pairs and
prescribed supports both accept conveyor velocity and rolling resistance.
Massless dynamic endpoints can require the compatibility policy.

#### Sliding friction in the contact frame

For a prescribed support, the contact frame moves with the material point
at the contact. A stationary support uses the lab frame. A pair of dynamic
bodies uses the center-of-momentum frame of the two bodies, including spin
energy in that frame calculation.

At each loaded point, the solver maps the contact plane and velocities into
the frozen frame and opposes tangential slip. The Coulomb bound is the
friction coefficient times the transformed normal impulse. The solver
maps the selected tangent back to the lab, limits the impulse along it to
stop the projected slip, and restricts the impulse to the common range
allowed by the bodies' speed caps. An oblique boost can give this lab
impulse a component along the lab normal. The normal and tangential passes
hold their geometry fixed for the substep. The approximation requires
subluminal point velocities, including the effective conveyor motion.

The friction audit uses `hypot(c |p|, m c² + Kspin)`, where `m` includes
stored heat and `Kspin` is the rest-frame rotational kinetic energy.
Prescribed supports do lab work `v_contact · Δp`. For a dynamic pair, the
conveyor prescribes a lab-relative slip offset, mapped with the velocity
transform linearized at the mean contact velocity. The drive's work is
the requested impulse dotted with the relative conveyor velocity.
A dynamic pair exchanges equal and opposite requested impulses, with any
locked components taken by the lab-fixed guides. It shares dissipated
sliding and rolling energy as equal energy increments in the audit. Heat increases rest mass and
inertia while preserving the outgoing spatial and spin momenta.
`r3Body_GetTotalEnergy` reports mass-shell energy including heat.

Sensor overlaps use contracted visitor geometry. Swept tests cover relative
translation for convex sensors and linear passage through static mesh and
height-field sensors. The relative sweep uses the step's endpoint translation
and the starting pose and contraction. It approximates curved or
bounce-and-return trajectories. Swept detections participate in the normal
begin and end event lifecycle. Character mover sweeps and collision planes
use contracted convex targets.

### Relativistic joints

All velocity-solving joint types have scalar momentum rows for massive
dynamic bodies, including bodies with translational locks. Static and
prescribed kinematic endpoints are supported. Anchor positions are evaluated as
contracted offsets from each center of mass on the same lab-time slice.
Angular constraints compare the instantaneous body rotations in their
lab-aligned rest-frame axes. Motor velocity targets are relative lab-time
rates. A linear impulse is restricted to the common range that keeps both
endpoints within their translational speed limits.

| Joint | Frame and supported behavior |
| --- | --- |
| Distance | Contracted-anchor length, spring, limits, and motor along the separation. |
| Revolute | Shared anchor, alignment, twist spring and limits, and motor about frame A's z-axis. |
| Spherical | Shared anchor, relative orientation spring, cone and twist limits, and a lab-axis angular motor. |
| Weld and motor | Independent linear and angular rows for relative pose or velocity. |
| Parallel | Torque-limited alignment of the two frame z-axes. |
| Prismatic | Lab translation along frame A's x-axis with aligned orientation, spring, limits, and motor. |
| Wheel | Suspension along frame A's x-axis, spin about frame B's z-axis, and optional steering around frame A's x-axis. |
| Mover and pogo | A center-applied motor in frame B's xz plane. Pogo measures compression along frame B's y-axis and applies its impulse along the prescribed lab normal. |
| Filter | Collision pairing control. |

Distance, prismatic, and pogo getters use the contracted anchors. The
prismatic speed getter also accounts for rotation of its rail axis. Joint
configurations with massless dynamic endpoints can require the
compatibility policy.

The solver takes contraction and orientation as fixed when evaluating an
impulse. Acceleration can change the contracted anchor separation between
solves. In the accelerating distance and weld tests, the lab separation
error stays below `0.002` and `0.004` world units, respectively, for the
tested masses, boosts, forces, and substep size.


### Unsupported solver responses

In special relativity mode, set `r3WorldDef.relativityFallbackPolicy` when
creating the world. The compatibility policy runs the inherited response for
unsupported persistent contacts, joints, and legacy continuous pose clamps.
The strict policy skips those responses. Supported interactions and the
rest of the step still advance. An unsupported contact can allow penetration
and an unsupported joint can lose its constraint, so check the report after
every strict step when unsupported configurations must be surfaced.

`r3World_GetRelativityFallbackReport` returns counts for the latest step.
Each active contact or joint contributes once to each applicable reason.
A legacy continuous clamp is counted once per moving body. Its entry identifies
the pair that would have clipped the pose. The constrained kinematic reason is
counted once per dynamic body reached by an overconstrained swept impact,
including stationary and sleeping bodies. Each reason keeps one representative
pair or joint, chosen by lowest IDs, independent of worker completion order.
A zero-duration step clears the diagnostics. Classical worlds leave the report
empty.

The policy applies at velocity-constraint and legacy CCD response dispatch.
Fast non-bullets also check kinematic targets in SR mode. The compatibility
policy can apply a legacy clamp there, and strict mode reports the skipped
clamp. A fast shape with significant rotational travel can also reach the
pose-clamp policy after a contracted rotating sweep. Sensor
queries, collision filtering, and the SR sweep's geometric
handoff to persistent contact are part of collision detection and scheduling.
A handoff preserves the protected pose until persistent dispatch can evaluate
the contact policy. [SR recording and replay](recording.md#special-relativity-recordings)
restore the solver policy with the world settings.

### One-dimensional causal rod prototype

`CausalRodTest` exercises an exact characteristic model with a rod initially
at rest, a prescribed piston at its left end, and a free right end. The
piston starts at one event and launches a compression front at light speed.
The free end reflects it as a release front. The current solution covers
the approach of that reflected front back to the piston. The test compares
the unperturbed region with a relaxed control, checks both fronts in three
inertial frames, and verifies energy, momentum, and material-length balance
on equal-time slices with piston work and impulse included. The model uses
the light-speed elastic equation of state. [Relativistic elasticity of rigid rods and strings](https://arxiv.org/html/1406.0634)

For this material the proper energy density is `ρ₀(1 + n²)/2`, where
`n` is the proper material density relative to its relaxed value.
The excess energy above relaxed material is `ρ₀(n − 1)²/2` per unit of
current proper length. The prototype integrates that excess by material
element and obtains lab energy and momentum from the full stress-energy
tensor.

The identical-rod contact fixture follows two initially relaxed rods
through first contact, reflected release, and separation. Pressure and
velocity match locally at their common contact during compression.
Perturbed and quiet regions are separated by null characteristics and
the combined four-momentum agrees in three boosted frames.

The subluminal fixture uses a compact, smooth simple wave and the
constant-sound-speed equation of state. Each sample inverts its
characteristic within the backward light cone on the initial slice.
The closed-form exterior state and the bounded inversion prevent a
numerical precursor. Tests check the transformed acoustic front and
interior crest, and integrate the excess stress-energy over refined lab
slices in three frames. The solver enforces a pre-shock time bound.
This characteristic prototype uses no spatial stencil or remap. A separate
distance-joint chain test reproduces same-step momentum transmission in
the quasi-rigid solver. [Relativistic elasticity of rigid rods and strings](https://arxiv.org/html/1406.0634)

### Three-dimensional causal bar prototype

`CausalBarTest` uses a standalone linear elastic lattice in the initially
relaxed bar's rest frame. The grid coordinates stay fixed and each node
carries a three-component displacement and a lumped mass. Axial bonds and
face diagonals resist changes in length to first order. Missing bonds at
the surface give a free boundary. A prescribed impulse at one end-face
node drives both longitudinal and transverse motion.

The leapfrog kick reads every bond from the same integer-time displacement
slice and updates the velocity half a step later. The drift uses only the
new velocity at that node. For lattice spacing `h`, the longest bond spans
`sqrt(2) h`. Initialization requires that distance to fit within a light
cone over half a timestep. It also checks the explicit stability bound
`dt² (36 k/m) < 4` for bond stiffness `k` and nodal mass `m`. Since each
dependency links future-directed causal events, a path of updates also
stays in the light cone. The fixture uses `dt = 3 h/c` and checks every
sample outside the strike's light cone and the tighter stencil reach.
The timestep bounds are specific to this lattice and update scheme.

For a bar three units long with `c = 1`, light takes three time units to
reach the opposite face. On meshes with `h = 1/4, 1/8, 1/16`, the first
nonzero axial velocity there occurs at `9.375, 9.188, 9.094`. The summed
axial momentum there first exceeds 1% of the delivered axial impulse at
`16.125, 15.938, 16.406`. The first nonzero times measure stencil reach.
The 1% times describe this discrete loading and measurement. A separate
bulk test reproduces the analytical longitudinal and two shear
polarizations of the lattice and checks second-order convergence toward
the small-amplitude continuum modes.

Each bond supplies equal-and-opposite forces. The momentum balance
tracks the applied impulse, and the energy balance measures the impulse
against the average of the velocities on either side of the kick. The
conserved discrete energy uses the kinetic term at the velocity time and
the product of the two bracketing bond extensions in the elastic term.
The prototype covers small strain in one fixed rest frame. Moving-body
contact, finite deformation, a covariant material stress-energy law,
and integration with the world solver are future milestones.

### Relativistic prism contact

`rebox3d/causal.h` exposes `r3EvaluateElasticState` for the Brotas solid.
Given gradients of three material labels, it evaluates the proper material
density, proper energy density, and all components of the stress-energy
tensor. For the spacetime Gram matrix `B` of those gradients, the proper
energy density is `rho0 det(I+B)/8`. The label gradients must span a
spacelike subspace so that the material's local velocity is timelike.
Coordinates use `ct` and velocities use `v/c`.
[Rigid elastic solids in relativity](https://arxiv.org/abs/1912.08221)

`r3SamplePrismImpact` solves head-on contact between rectangular prisms
with identical cross sections and independently specified proper lengths,
rest energy densities, and incoming axial velocities. For uniaxial
strain this material has pressure `rho0 (n²-1)/2` along the axis and zero
traction on the four side faces. The local contact solution matches
pressure and normal material velocity. A compression wave propagates
from the contact into each prism at light speed, and the far face reflects
it as a release wave. For simultaneous returns the prisms separate into
relaxed states. With asymmetric returns, `r3GetPrismImpactHorizon` reports
the last supported reference time.

The collision sampler takes point events and a three-component Lorentz
boost. `CausalPrismTest` checks the energy-momentum flux across the
contact and each compression front, free lateral traction, release and
separation, and equal-time four-momentum integrals in boosted frames.
The exact solution is a reference for planar contact.

### Event-driven prism world

`r3CreatePrismWorld` creates a system of coextensive rectangular prisms
ordered along their common axis. Each starts relaxed and moves along that
axis. At each gap closure or incoming wave arrival, the solver matches
local traction and normal velocity or imposes zero traction on a free
face. An optional permanent face attachment can carry tension as well as
compression. New data travels on outgoing null characteristics. Two
fronts traveling in opposite directions pass through one another in the
interior without scheduling a global solve.

`r3PrismWorld_StepTo` advances to a target `ct` in this world's frame.
Pass an event limit to cap the work in a call. An event-limit result can
be resumed to the same target. Repeated reflection and transmission can
create many wavefronts, so long simulations may need multiple calls and
retain more characteristic history. `r3PrismWorld_GetBounds`,
`r3PrismWorld_Sample`, and `r3PrismWorld_GetEnergyMomentum` query the
current state. `r3PrismWorld_SampleEvent` can also recover material
states from past events seen by a transversely or obliquely boosted
observer. It uses the recorded face trajectories to include events on
the material boundary.

`CausalPrismWorldTest` compares collision and separation with the exact
reference, checks finite-speed transmission across two attachments and
through heterogeneous material, and compares independently advanced
worlds under a longitudinal boost after multiple face events.

Use `r3CreateWorldWithPrisms` to run this mode through `r3World_Step` and
`r3DestroyWorld`. The constructor sets the speed of light and the event
budget per call. `r3World_GetPrismStepResult` reports a partial advance
due to that budget, and a zero-duration step consumes more events toward
the outstanding target. The standard substep count has no effect. Use
the prism query functions for the bodies in this mode. The supported
geometry is full, aligned faces. Rigid body creation and recording are
disabled for prism worlds.

### Numerical three-dimensional elastic material

`r3CreateElasticGrid` advances smooth near-relaxed material in a
three-dimensional periodic domain. It evolves the material-label
gradients and all four densities `T0μ` in conservative flux form. The
constitutive law mixes Brotas elastic energy and pressureless material
with the same material labels. In the relaxed state its longitudinal
speed is `c/8` and its shear speed is `c/(8 sqrt(2))`. The pressureless
contribution is reconstructed locally from the conserved energy and
momentum, so the numerical flux's dissipation changes the material
state while preserving the total energy and momentum.

With grid spacing `h`, the fixed timestep is `h/c`. Each output
depends on the previous cell state and its six axial neighbors.
These dependencies lie in the discrete light cone, including at
periodic edges where distance uses the periodic topology. All cells
read the same previous slice. A rejected step leaves that slice
available. The supported regime limits material gradients and observed
velocities to a neighborhood of the relaxed state.

`CausalGridTest` checks three-dimensional propagation after a
localized impulse, conservation of the periodic energy-momentum
integral, and the constitutive tensor against the material formula.
It also checks convergence of oblique shear and longitudinal waves
and moving-frame longitudinal waves under mesh refinement.

### Moving elastic blocks and local contact

`r3CreateElasticBlock` evolves a finite cuboid using material
coordinates. Its boundary travels with the material and free faces carry
zero energy-momentum flux. The solver transforms the interior fluxes to
each moving reference cell and advances conserved energy and momentum
with shared face fluxes. Before publishing a step, it compares the
actual spatial displacement from each dependency to its destination
against the step's light-travel distance. The numerical timestep is
`1.25 h/c`. Excessive strain or a spacelike dependency rejects the step.

`r3ElasticBlock_GetFacePatch` returns the corners, outward normal, and
area of the local affine reconstruction of a material face. The
paired-block solver uses that deformation to follow a changing contact
normal and clips the overlap of the two corresponding patches before
applying traction. A facing patch is reconstructed through the same
contact trace used to measure the gap.

`r3CreateElasticBlockPair` steps two deformable blocks with matching
opposing face grids. Each face patch tracks its gap and resolves normal
contact locally. The acoustic flux estimates a common normal rapidity
and transmits equal-and-opposite momentum and work. When a gap closes
within a step, the solver registers the contact on the next slice and
only transmits its load in a later update. An optional normal
attachment carries tension at a selected patch. The tangential
traction is zero. This mode requires near-relaxed material and
corresponding, nearly aligned face patches. Large sliding, arbitrary
surface orientation, and changing patch correspondences require a
more general contact geometry implementation.

Pass a prepared pair to `r3CreateWorldWithElasticBlocks` to advance it
through `r3World_Step`. The engine accumulates requested time until a
whole material step is available. `r3World_GetElasticAdvanceResult`
reports the configured step limit or a rejected material update.

`CausalBlockTest` checks a local off-axis strike and a traction-free
standing wave, delayed contact across a gap, local tension, conserved
four-momentum, and the engine's stepping behavior. A small-amplitude
contact fixture runs independently in two axially boosted frames. On
meshes with `h = 1/12` and `1/24`, the mismatch in transformed axial
impulse is about `1.6e-5` and `3.5e-6` of the reference impulse. The
work mismatch with the same normalization stays below `4e-6` in
both fixtures.

### Causal scenes with independently oriented bodies

`r3CreateElasticScene` takes a set of initially disjoint elastic
cuboids with independent reference axes, dimensions, densities, and
initial velocities. The solver contracts the initial material map
according to each body's velocity. It searches all of their moving
faces on each slice. Opposing faces can have different patch grids,
and a material cell can exchange traction with several neighboring
patches as the bodies slide. Each overlap is clipped to the portion
within the contact region.

The numerical contact law matches normal traction using the acoustic
impedance and rapidity of the incident material. It applies a shared
frictionless work and momentum flux over each overlap. Swept contact
clips the moving face footprints at their predicted meeting time and
checks that the meeting events can reach the destination cells and
face traces before the next slice.
The step also checks all cell-to-cell and contact dependencies in lab
coordinates. The fixed material timestep is `2 h/c`. If the geometry,
strain, or a stencil hop exceeds the supported range, a rejected step
retains the prior slice.

The mode models near-relaxed cuboidal material meshes, free surfaces,
shallow frictionless impacts and sliding, and local normal
attachments. The material gradients and speeds must stay inside the
numerical material solver's envelope. It expects shallow contacts
with opposing face normals and rejects initial interpenetration.
Normal attachments can carry tension through a finite elastic
connector, which propagates those loads through its own material.
Rigid shape and joint APIs, tangential contact impulses, and recording
belong to other solver or release work.

Create the scene, configure any attachments, then pass it to
`r3CreateWorldWithElasticScene`. The world owns the scene on success
and advances it through `r3World_Step`. Use
`r3World_GetElasticAdvanceResult` to check the result and
`r3World_GetElasticScene` to retrieve the borrowed scene for cell,
face, and four-momentum queries.

`CausalSceneTest` covers tilted contact, nonmatching-grid sliding,
reflection and separation, scene rotation, attachment between
different face axes, and transmission through an attached three-body
chain. A transverse boost fixture compares the same material event
in independently initialized scenes. Its axial velocity mismatch
drops from about `1.23e-6 c` to `2.32e-7 c` when the spacing halves
from `1/12` to `1/24`. For the axial boost fixture, transformed
impulse mismatch on those meshes is below `6.6e-5` of the reference
impulse. The tests verify total four-momentum balance and atomic
step rejection.

### Cross-frame validation

Run the test executable with `RelativisticFramesTest`. Fixtures build
equivalent incoming worldlines on each lab's initial time slice and transform
swept impact events and four-momenta back to the reference frame. They match
impacts by shape pair and sample each center on the same reference time slice.
Proper-time comparisons account for different clock origins. The suite uses
strict dispatch and checks for zero fallback in every step.

The results below use `c = 100`, a boost of `0.6c`, and outer steps of
`1/128`, `1/256`, and `1/512` seconds with two substeps each. The suite
also prints changes within each frame as the step is refined.

| Fixture | Behavior under refinement |
| --- | --- |
| Oblique impact with two transverse boost directions | Reference-frame impact-time differences settle near 0.61 ms and 0.41 ms. The outgoing per-body four-momenta also differ. |
| Accelerating compound | The center-position difference falls from 0.0274 to 0.00683 world units. The reference trajectory follows the constant-force solution. |
| Boosted free spin | The matched proper-time rotation agrees within 2 microradians. |
| Simultaneous three-body impact | The maximum outgoing four-momentum difference stays near 19.9 momentum units in this fixture. |
| Moving-body friction | The maximum per-body heat difference stays near 0.718 energy units. |
| Accelerating distance joint | The maximum four-momentum difference approaches 1.57 momentum units over these steps, while the within-frame change approximately halves. |
| Spatially separated impacts | The reference impacts are simultaneous. The opposite boosts reverse their order and separate them by 30 ms in either moving lab. |

Here four-momentum differences are the Euclidean norm of component differences
in the reference frame, with the time component expressed as `E/c`. The
stable differences characterize the current quasi-rigid model and its response
formulations over these refinements.


## Rigid Bodies
Rigid bodies, or just *bodies*, have position and velocity. You can apply forces, torques,
and impulses to bodies. Bodies can be static, kinematic, or dynamic.

A 3D rigid body has 6 degrees of freedom: 3 translational (position along x, y, z) and
3 rotational (rotation about x, y, z axes). Orientation is represented as a quaternion
(`r3Quat`), and angular velocity and torque are both `r3Vec3` quantities.

Here are the body type definitions:

### Body Types
`r3_staticBody`:
A static body does not move under simulation and behaves as if it has infinite mass.
Internally, ReBox3d stores zero for the mass and the inverse mass. A static body has zero
velocity. Static bodies do not collide with other static or kinematic bodies.

`r3_kinematicBody`:
A kinematic body moves under simulation according to its velocity.
Kinematic bodies do not respond to forces. A kinematic body is moved by setting its
velocity. A kinematic body behaves as if it has infinite mass, however,
ReBox3d stores zero for the mass and the inverse mass. Kinematic bodies do
not collide with other kinematic or static bodies. Generally you should use
a kinematic body if you want a shape to be animated and not affected by
forces or collisions.

`r3_dynamicBody`:
A dynamic body is fully simulated and moves according to forces and torques.
A dynamic body can collide with all body types. A dynamic body always has
finite, non-zero mass.

> **Caution**:
> Generally you should not set the transform on bodies after creation.
> ReBox3d treats this as a teleport and may result in undesirable behavior and/or performance problems.

Bodies carry shapes and move them around in the world. Bodies are always
rigid bodies in ReBox3d. That means two shapes attached to the same rigid body never move
relative to each other, and shapes attached to the same body don't collide.

Shapes have collision geometry and density. Normally, bodies acquire
their mass properties from the shapes. However, you can override the
mass properties after a body is constructed.

You usually keep ids to all the bodies you create. This way you can
query the body positions to update the positions of your graphical
entities. You should also keep body ids so you can destroy them
when you are done with them.

### Body Definition
Before a body is created you must create a body definition (`r3BodyDef`).
The body definition holds the data needed to create and initialize a
body correctly.

Because ReBox3d uses a C API, a function is provided to create a default
body definition.

```c
r3BodyDef myBodyDef = r3DefaultBodyDef();
```

This ensures the body definition is valid and this initialization is **mandatory**.

ReBox3d copies the data out of the body definition; it does not keep a
pointer to the body definition. This means you can recycle a body
definition to create multiple bodies.

### Body Type
As discussed previously, there are three different
body types: static, kinematic, and dynamic. `r3_staticBody` is the default.
You should establish the body type at creation because changing the body type
later is expensive.

```c
r3BodyDef bodyDef = r3DefaultBodyDef();
bodyDef.type = r3_dynamicBody;
```

### Position and Orientation
You can initialize the body position and orientation in the body definition. This has far
better performance than creating the body at the world origin and then moving the body.

> **Caution**:
> Do not create a body at the origin and then move it. If you create
> several bodies at the origin, then performance will suffer.

A body has two main points of interest. The first point is the body's
origin. Shapes and joints are attached relative to the body's origin.
The second point of interest is the center of mass. The center of mass
is determined from the mass distribution of the attached shapes or is
explicitly set using `r3MassData`. Much of ReBox3d's internal computations
use the center of mass position. For example the body stores the linear
velocity for the center of mass, not the body origin.

![Body Origin and Center of Mass](images/center_of_mass.svg)

When you are building the body definition, you may not know where the
center of mass is located. Therefore you specify the position of the
body's origin. You may also specify the body's orientation as a `r3Quat`.
If you later change the mass properties of the body, then the center of mass may move
on the body, but the origin position and orientation do not change and the attached
shapes and joints do not move.

```c
r3BodyDef bodyDef = r3DefaultBodyDef();
bodyDef.position = (r3Vec3){0.0f, 2.0f, 0.0f};

// Rotate 45 degrees about the Y axis
r3Vec3 axis = {0.0f, 1.0f, 0.0f};
bodyDef.rotation = r3MakeQuatFromAxisAngle(axis, 0.25f * R3_PI);
```

To read the axis and angle back from a quaternion:

```c
r3Quat q = r3Body_GetRotation(myBodyId);
float radians;
r3Vec3 axis = r3GetAxisAngle(&radians, q);
```

A rigid body is a frame of reference. You can define shapes and
joints in that frame. Those shapes and joint anchors never move in the
local frame of the body.

### Damping
Damping is used to reduce the world velocity of bodies. Damping is
different than friction because friction only occurs with contact.
Damping is not a replacement for friction and the two effects are
used together.

Damping parameters are non-negative. Normally you will use a
damping value between 0 and 1. Linear damping is generally undesirable
because it makes bodies look like they are floating.

```c
bodyDef.linearDamping = 0.0f;
bodyDef.angularDamping = 0.1f;
```

Damping is approximated to improve performance. At small damping
values the damping effect is mostly independent of the time step. At
larger damping values, the damping effect will vary with the time step.
This is not an issue if you use a fixed time step (recommended).

### Gravity Scale
You can use the gravity scale to adjust the gravity on a single body. Be
careful though, a large gravity magnitude can decrease stability.

```c
// Set the gravity scale to zero so this body will float
bodyDef.gravityScale = 0.0f;
```

### Sleep Parameters
When a body comes to rest, ReBox3d can stop simulating it to save CPU time.
This is called *sleeping*. When ReBox3d determines that a body (or group of bodies)
has come to rest, the body enters a sleep state which has very little CPU overhead.
If a body is awake and collides with a sleeping body, then the sleeping body
wakes up. Bodies will also wake up if a joint or contact attached to
them is destroyed. You can also wake a body manually.

The body definition lets you specify whether a body can sleep and
whether a body is created sleeping.

```c
bodyDef.enableSleep = true;
bodyDef.isAwake = true;
```

The `isAwake` flag is ignored if `enableSleep` is false.

### Motion Locks
In 3D you sometimes want to restrict a body to a subset of its six degrees of freedom.
For example, you might want a door hinge that only rotates about the Y axis, or a
platform that only translates along X. ReBox3d provides `r3MotionLocks` for this:

```c
r3MotionLocks locks = {0};
locks.linearY  = true;   // prevent translation along Y
locks.angularX = true;   // prevent rotation about X
locks.angularZ = true;   // prevent rotation about Z
bodyDef.motionLocks = locks;
```

You can also update locks after creation:

```c
r3Body_SetMotionLocks(myBodyId, locks);
r3MotionLocks current = r3Body_GetMotionLocks(myBodyId);
```

Locking all three angular axes is equivalent to fixing the rotation entirely.

### Bullets {#bullets}
Game simulation usually generates a sequence of transforms that are played
at some frame rate. This is called discrete simulation. In discrete
simulation, rigid bodies can move by a large amount in one time step. If
a physics engine doesn't account for the large motion, you may see some
objects incorrectly pass through each other. This effect is called
*tunneling*.

![Tunneling 1](images/tunneling1.svg)

![Tunneling 2](images/tunneling2.svg)

By default, ReBox3d uses continuous collision detection (CCD) to prevent
dynamic bodies from tunneling through static bodies. This is done by
sweeping shapes from their old position to their new positions. The
engine looks for new collisions during the sweep and computes the time
of impact (TOI) for these collisions. Bodies are moved to their first
TOI at the end of the time step.

![Captured TOI](images/captured_toi.svg)

![Missed TOI](images/missed_toi.svg)

Normally CCD is not used between dynamic bodies. This is done to keep
performance reasonable. In some game scenarios you need dynamic bodies
to use CCD. For example, you may want to shoot a high speed bullet at a
stack of dynamic bricks. Without CCD, the bullet might tunnel through
the bricks.

Fast moving objects in ReBox3d can be configured as *bullets*. Bullets will
perform CCD with all body types, but **not** other bullets. You should decide what
bodies should be bullets based on your game design. If you decide a body
should be treated as a bullet, use the following setting.

```c
bodyDef.isBullet = true;
```

The bullet flag only affects dynamic bodies. Bullets should be used sparingly.

### Disabling
You may wish a body to be created but not participate in collision or
simulation. This state is similar to sleeping except the body will not be
woken by other bodies and the body's shapes will not collide with anything.
This means the body will not participate in collisions, ray
casts, etc.

You can create a body as disabled and later enable it.

```c
bodyDef.isEnabled = false;

// Later ...
r3Body_Enable(myBodyId);
```

Joints may be connected to disabled bodies. These joints will not be
simulated. You should be careful when you enable a body that its
joints are not distorted.

Note that enabling a body is almost as expensive as creating the body
from scratch. So you should not use body disabling for streaming worlds. Instead, use
creation/destruction for streaming worlds to save memory.

### User Data
User data is a void pointer. This gives you a hook to link your
application objects to bodies. You should be consistent to use the same
object type for all body user data.

```c
bodyDef.userData = &myGameObject;
```

This is useful when you receive results from a query such as a ray-cast
or event and you want to get back to your game object. You can acquire the
user data from a body using `r3Body_GetUserData()`.

### Body Lifetime
Bodies are created and destroyed using a world id. This lets the world create
the body with an efficient allocator and add the body to the world data structure.

```c
r3BodyId myBodyId = r3CreateBody(myWorldId, &bodyDef);

// ... do stuff ...

r3DestroyBody(myBodyId);

// Nullify body id for safety
myBodyId = r3_nullBodyId;
```

ReBox3d does not keep a reference to the body definition or any of the
data it holds (except user data pointers). So you can create temporary
body definitions and reuse the same body definitions.

ReBox3d allows you to avoid destroying bodies by destroying the world
directly using `r3DestroyWorld()`, which does all the cleanup work for you.
However, you should be mindful to nullify body ids that you keep in your application.

When you destroy a body, the attached shapes and joints are
automatically destroyed. This has important implications for how you
manage shape and joint ids. You should nullify these ids after destroying
a body.

### Using a Body
After creating a body, there are many operations you can perform on the
body. These include setting mass properties, accessing position and
velocity, applying forces, and transforming points and vectors.

### Mass Data
A body has mass (scalar), center of mass (`r3Vec3`), and a rotational
inertia tensor (`r3Matrix3`). For static bodies, the mass and rotational inertia are
set to zero. When all angular motion locks are active, the rotational inertia is
effectively zero.

Normally the mass properties of a body are established automatically
when shapes are added to the body. You can also adjust the mass of a
body at run-time. This is usually done when you have special game
scenarios that require altering the mass.

```c
r3MassData myMassData;
myMassData.mass = 10.0f;
myMassData.center = (r3Vec3){0.0f, 0.0f, 0.0f};
myMassData.inertia = r3Mat3_identity; // r3Matrix3 inertia tensor
r3Body_SetMassData(myBodyId, myMassData);
```

After setting a body's mass directly, you may wish to revert to the
mass determined by the shapes. You can do this with:

```c
r3Body_ApplyMassFromShapes(myBodyId);
```

The body's mass data is available through the following functions:

```c
float mass = r3Body_GetMass(myBodyId);
r3Matrix3 inertia = r3Body_GetLocalRotationalInertia(myBodyId);
r3Vec3 localCenter = r3Body_GetLocalCenter(myBodyId);
r3MassData massData = r3Body_GetMassData(myBodyId);
```

### State Information

There are many aspects to the body's state. You can access this state
data through the following functions:

```c
r3Body_SetType(myBodyId, r3_kinematicBody);
r3BodyType bodyType = r3Body_GetType(myBodyId);
r3Body_SetBullet(myBodyId, true);
bool isBullet = r3Body_IsBullet(myBodyId);
r3Body_EnableSleep(myBodyId, false);
bool isSleepEnabled = r3Body_IsSleepEnabled(myBodyId);
r3Body_SetAwake(myBodyId, true);
bool isAwake = r3Body_IsAwake(myBodyId);
r3Body_Disable(myBodyId);
r3Body_Enable(myBodyId);
bool isEnabled = r3Body_IsEnabled(myBodyId);
r3Body_SetMotionLocks(myBodyId, locks);
r3MotionLocks locks = r3Body_GetMotionLocks(myBodyId);
```

Please see the comments on these functions for more details.

### Position and Velocity
You can access the position and orientation of a body. This is common when
rendering your associated game object. You can also set the position and orientation,
although this is less common since you will normally use ReBox3d to
simulate movement.

```c
r3Body_SetTransform(myBodyId, position, rotation);
r3Transform transform = r3Body_GetTransform(myBodyId);
r3Vec3 position = r3Body_GetPosition(myBodyId);
r3Quat rotation = r3Body_GetRotation(myBodyId);
```

You can access the center of mass position in local and world
coordinates. Much of the internal simulation in ReBox3d uses the center of
mass. However, you should normally not need to access it. Instead you
will usually work with the body transform. For example, you may have a
body that is a box. The body origin might be a corner of the box,
while the center of mass is located at the center of the box.

```c
r3Pos worldCenter = r3Body_GetWorldCenter(myBodyId);
r3Vec3 localCenter = r3Body_GetLocalCenter(myBodyId);
```

You can access the linear and angular velocity. The linear velocity is
for the center of mass. The angular velocity is a `r3Vec3` whose direction
is the axis of rotation and whose magnitude is the rotation rate in radians per second.

```c
r3Vec3 linearVelocity = r3Body_GetLinearVelocity(myBodyId);
r3Vec3 angularVelocity = r3Body_GetAngularVelocity(myBodyId);
```

You can drive a body to a specific transform. This is useful for kinematic bodies.

```c
r3Pos targetPosition = {42.0f, 0.0f, -100.0f};
r3Quat targetRotation = r3MakeQuatFromAxisAngle(r3Vec3_axisY, R3_PI);
r3WorldTransform target = {targetPosition, targetRotation};
float timeStep = 1.0f / 60.0f;
r3Body_SetTargetTransform(myBodyId, target, timeStep, true);
```

### Forces and Impulses
You can apply forces, torques, and impulses to a body. When you apply a
force or an impulse, you can provide a world point where the load is
applied. This often results in a torque about the center of mass.

```c
r3Body_ApplyForce(myBodyId, force, worldPoint, wake);
r3Body_ApplyTorque(myBodyId, torque, wake);
r3Body_ApplyLinearImpulse(myBodyId, linearImpulse, worldPoint, wake);
r3Body_ApplyAngularImpulse(myBodyId, angularImpulse, wake);
```

All force, torque, and impulse values are `r3Vec3` in world space. Applying a
force, torque, or impulse optionally wakes the body. If you don't
wake the body and it is asleep, then the force or impulse will be ignored.

You can also apply a force and linear impulse to the center of mass to avoid rotation.

```c
r3Body_ApplyForceToCenter(myBodyId, force, wake);
r3Body_ApplyLinearImpulseToCenter(myBodyId, linearImpulse, wake);
```

> **Caution**:
> Since ReBox3d uses sub-stepping, you should not apply a steady impulse
> for several frames. Instead you should apply a force which ReBox3d will
> spread out evenly across the sub-steps, resulting in smoother movement.

### Coordinate Transformations
The body has some utility functions to help you transform points
and vectors between local and world space. If you don't understand
these concepts, I recommend reading "Essential Mathematics for Games and
Interactive Applications" by Jim Van Verth and Lars Bishop.

```c
r3Vec3 worldPoint = r3Body_GetWorldPoint(myBodyId, localPoint);
r3Vec3 worldVector = r3Body_GetWorldVector(myBodyId, localVector);
r3Vec3 localPoint = r3Body_GetLocalPoint(myBodyId, worldPoint);
r3Vec3 localVector = r3Body_GetLocalVector(myBodyId, worldVector);
```

### Accessing Shapes and Joints
You can access the shapes on a body. You can get the number of shapes first.

```c
int shapeCount = r3Body_GetShapeCount(myBodyId);
```

If you have bodies with many shapes, you can allocate an array or if you
know the number is limited you can use a fixed size array.

```c
r3ShapeId shapeIds[10];
int returnCount = r3Body_GetShapes(myBodyId, shapeIds, 10);

for (int i = 0; i < returnCount; ++i)
{
    r3ShapeId shapeId = shapeIds[i];

    // do something with shapeId
}
```

You can similarly get an array of the joints on a body.

### Body Events
While you can gather transforms from all your bodies after every time step, this is inefficient.
Many bodies may not have moved because they are sleeping. Also iterating across many bodies
will have lots of cache misses.

ReBox3d provides `r3BodyEvents` that you can access after every call to `r3World_Step()` to get
an array of body movement events. Since this data is contiguous, it is cache friendly.

```c
r3BodyEvents events = r3World_GetBodyEvents(myWorldId);
for (int i = 0; i < events.moveCount; ++i)
{
    const r3BodyMoveEvent* event = events.moveEvents + i;
    MyGameObject* gameObject = event->userData;
    MoveGameObject(gameObject, event->transform);
    if (event->fellAsleep)
    {
        SleepGameObject(gameObject);
    }
}
```

The body event also indicates if the body fell asleep this time step. This might be useful to
optimize your application.

## Shapes
A body may have zero or more shapes. A body with multiple shapes is sometimes
called a *compound body.*

Shapes hold the following:
- a shape primitive
- density, friction, and restitution (via `baseMaterial`)
- collision filtering flags
- parent body id
- user data
- sensor flag

These are described in the following sections.

The geometry types (sphere, capsule, hull, mesh, height field) are documented in detail in
`collision.md`. Compound shapes are documented in `compound.md`. This section covers the
shape lifecycle and material properties.

### Shape Lifetime
Shapes are created by initializing a shape definition and a shape primitive.
These are passed to a creation function specific to each shape type.

```c
r3ShapeDef shapeDef = r3DefaultShapeDef();
shapeDef.density = 10.0f;
shapeDef.baseMaterial.friction = 0.7f;

r3BoxHull box = r3MakeBoxHull(0.5f, 0.5f, 1.0f);
r3ShapeId myShapeId = r3CreateHullShape(myBodyId, &shapeDef, &box.base);
```

This creates a hull shape and attaches it to the body. You do not need to
store the shape id since the shape will automatically be
destroyed when the parent body is destroyed. However, you may wish to store the shape id if you plan
to change properties on it later.

You can create multiple shapes on a single body. They all can contribute
to the mass of the body. These shapes never collide with each other and may overlap.

You can destroy a shape on the parent body. You may do this to model a
breakable object. Otherwise you can just leave the shape alone and let
the body destruction take care of destroying the attached shapes.

```c
r3DestroyShape(myShapeId, true);
```

The second argument controls whether the parent body's mass is updated immediately.

Material properties such as density, friction, and restitution are associated with shapes
instead of bodies. Since you can attach multiple shapes to a body, this allows for more
possible setups. For example, you can make a vehicle that is heavier in the back.

### Density

The shape density is used to compute the mass properties of the parent
body. The density can be zero or positive. You should generally use
similar densities for all your shapes. This will improve stacking
stability.

You may adjust the density of an existing body. You may choose to update the body mass immediately
or defer for a later call to `r3Body_ApplyMassFromShapes()`. Generally you should establish
the shape density in `r3ShapeDef` and avoid modifying it later because this can be expensive,
especially on a body with many shapes.

```c
bool updateMass = false;
r3Shape_SetDensity(myShapeId, 5.0f, updateMass);
r3Body_ApplyMassFromShapes(myBodyId);
```

### Friction

Friction is used to make objects slide along each other realistically.
ReBox3d supports static and dynamic friction, but uses the same parameter
for both. ReBox3d attempts to simulate friction accurately and the friction
strength is proportional to the normal force. This is called [Coulomb
friction](https://en.wikipedia.org/wiki/Friction). The friction parameter
is usually set between 0 and 1, but
can be any non-negative value. A friction value of 0 turns off friction
and a value of 1 makes the friction strong. When the friction force is
computed between two shapes, ReBox3d must combine the friction parameters
of the two parent shapes. This is done with the
[geometric mean](https://en.wikipedia.org/wiki/Geometric_mean):

```c
float mixedFriction = sqrtf(r3Shape_GetFriction(shapeIdA) * r3Shape_GetFriction(shapeIdB));
```

If one shape has zero friction then the mixed friction will be zero.

Friction is stored as part of the shape's base surface material:

```c
shapeDef.baseMaterial.friction = 0.5f;
```

### Restitution

[Restitution](https://en.wikipedia.org/wiki/Coefficient_of_restitution) is used to make
objects bounce. The restitution value is
usually set to be between 0 and 1. Consider dropping a ball on a table.
A value of zero means the ball won't bounce. This is called an
*inelastic* collision. A value of one means the ball's velocity will be
exactly reflected. This is called a *perfectly elastic* collision.
Restitution is combined using the following formula.

```c
float mixedRestitution = r3MaxFloat(r3Shape_GetRestitution(shapeIdA), r3Shape_GetRestitution(shapeIdB));
```

Restitution is combined this way so that you can have a bouncy super
ball without having a bouncy floor.

When a shape develops multiple contacts, restitution is simulated
approximately. This is because ReBox3d uses a sequential solver. ReBox3d
also uses inelastic collisions when the collision velocity is small.
This is done to prevent jitter. See `r3WorldDef::restitutionThreshold`.

Restitution is stored as part of the shape's base surface material:

```c
shapeDef.baseMaterial.restitution = 0.3f;
```

### Friction and Restitution Callbacks

Advanced users can override friction and restitution mixing using `r3FrictionCallback`
and `r3RestitutionCallback`. These should be very lightweight functions because they
are called frequently. The callbacks receive the two friction (or restitution) values
and the user material ids from each shape's surface material.

```c
float MyFrictionCallback(float frictionA, uint64_t userMaterialIdA,
                         float frictionB, uint64_t userMaterialIdB)
{
    if (userMaterialIdA > userMaterialIdB)
    {
        return frictionA;
    }

    return frictionB;
}

r3WorldDef worldDef = r3DefaultWorldDef();
worldDef.frictionCallback = MyFrictionCallback;
```

### Filtering {#filtering}

Collision filtering allows you to efficiently prevent collision between shapes.
For example, say you make a character that rides a bicycle. You want the
bicycle to collide with the terrain and the character to collide with
the terrain, but you don't want the character to collide with the
bicycle (because they must overlap). ReBox3d supports such collision
filtering using categories, masks, and groups.

ReBox3d supports 64 collision categories (stored as `uint64_t`). For each shape you can specify
which category it belongs to. You can also specify what other categories
this shape can collide with. For example, you could specify in a
multiplayer game that players don't collide with each other. Rather
than identifying all the situations where things should not collide, I recommend
identifying all the situations where things should collide. This way you
don't get into situations where you are using
[double negatives](https://en.wikipedia.org/wiki/Double_negative).
You can specify which things can collide using mask bits. For example:

```c
enum MyCategories
{
    PLAYER  = 0x00000002,
    MONSTER = 0x00000004,
};

r3ShapeDef playerShapeDef  = r3DefaultShapeDef();
r3ShapeDef monsterShapeDef = r3DefaultShapeDef();
playerShapeDef.filter.categoryBits  = PLAYER;
monsterShapeDef.filter.categoryBits = MONSTER;

// Players collide with monsters, but not with other players
playerShapeDef.filter.maskBits = MONSTER;

// Monsters collide with players and other monsters
monsterShapeDef.filter.maskBits = PLAYER | MONSTER;
```

Here is the rule for a collision to occur:

```c
uint64_t catA  = shapeA.filter.categoryBits;
uint64_t maskA = shapeA.filter.maskBits;
uint64_t catB  = shapeB.filter.categoryBits;
uint64_t maskB = shapeB.filter.maskBits;

if ((catA & maskB) != 0 && (catB & maskA) != 0)
{
    // shapes can collide
}
```

Another filtering feature is *collision groups*.
Collision groups let you specify a group index. You can have
all shapes with the same group index always collide (positive index)
or never collide (negative index). Group indices are usually used for
things that are somehow related, like the parts of a vehicle. In the
following example, shape1 and shape2 always collide, but shape3
and shape4 never collide.

```c
shape1Def.filter.groupIndex =  2;
shape2Def.filter.groupIndex =  2;
shape3Def.filter.groupIndex = -8;
shape4Def.filter.groupIndex = -8;
```

Collisions between shapes of different group indices are filtered
according the category and mask bits. If two shapes have the
same non-zero group index, then this overrides the category and mask.
Collision groups have a higher priority than categories and masks.

Note that additional collision filtering occurs automatically in ReBox3d. Here is a
list:

- A shape on a static body can only collide with a dynamic body.
- A shape on a kinematic body can only collide with a dynamic body.
- Shapes on the same body never collide with each other.
- You can optionally enable/disable collision between bodies connected by a joint.

Sometimes you might need to change collision filtering after a shape
has already been created. You can get and set the `r3Filter` structure on
an existing shape using `r3Shape_GetFilter()` and
`r3Shape_SetFilter()`. Changing the filter is expensive because
it causes contacts to be destroyed.

### Sensors

Sometimes game logic needs to know when two shapes overlap yet there
should be no collision response. This is done by using sensors. A sensor
is a shape that detects overlap but does not produce a response.

You can flag any shape as being a sensor. Sensors may be static,
kinematic, or dynamic. Remember that you may have multiple shapes per
body and you can have any mix of sensors and solid shapes. Sensors can also
detect other sensors. Sensor shapes have mass like regular shapes. You can set
the density to zero if you don't want a sensor to have mass.

```c
r3ShapeDef shapeDef = r3DefaultShapeDef();
shapeDef.isSensor = true;
```

For both sensors and non-sensors, sensor events must also be enabled. There is a
performance cost to generate sensor events, so they are disabled by default.

```c
shapeDef.enableSensorEvents = true;
```

Both shapes involved must have this flag set to true. This allows a game to disable a
specific sensor using `r3Shape_EnableSensorEvents`.

Sensors are processed at the end of the world step and generate begin and end
events without delay. User operations may cause overlaps to begin or end. These
are processed the next time step. Such operations include:
- destroying a body or shape
- changing a shape filter
- disabling or enabling a body
- setting a body transform
- disabling or enabling sensor events on a shape

Sensors do not detect objects that pass through the sensor shape within
one time step. So sensors do not have continuous collision detection.
If you have a fast moving object and/or small sensors then you should use a
ray or shape cast to detect these events.

You can access the current sensor overlaps from the previous world step. Be careful because some
shape ids may be invalid due to a shape being destroyed. Use `r3Shape_IsValid` to ensure an
overlapping shape is still valid.

```c
// First determine the required array capacity to hold all the overlapping shape ids.
int capacity = r3Shape_GetSensorCapacity(sensorShapeId);
r3ShapeId overlaps[64]; // or dynamically allocate capacity items

// Now get all overlaps and record the actual count
int count = r3Shape_GetSensorData(sensorShapeId, overlaps, capacity);

for (int i = 0; i < count; ++i)
{
    r3ShapeId visitorId = overlaps[i];

    // Ensure the visitorId is valid
    if (r3Shape_IsValid(visitorId) == false)
    {
        continue;
    }

    // process overlap using game logic
}
```

Sensor overlap can also be determined using events, which are described below.

### Sensor Events
Sensor events are available after every call to `r3World_Step()`.
Sensor events are the best way to get information about sensor overlaps. There are
events for when a shape begins to overlap with a sensor.

```c
r3SensorEvents sensorEvents = r3World_GetSensorEvents(myWorldId);
for (int i = 0; i < sensorEvents.beginCount; ++i)
{
    r3SensorBeginTouchEvent* beginTouch = sensorEvents.beginEvents + i;
    void* myUserData = r3Shape_GetUserData(beginTouch->visitorShapeId);
    // process begin event
}
```

And there are events when a shape stops overlapping with a sensor. Be careful with end
touch events because they may be generated when shapes are destroyed. Test the shape
ids with `r3Shape_IsValid`.

```c
for (int i = 0; i < sensorEvents.endCount; ++i)
{
    r3SensorEndTouchEvent* endTouch = sensorEvents.endEvents + i;
    if (r3Shape_IsValid(endTouch->visitorShapeId))
    {
        void* myUserData = r3Shape_GetUserData(endTouch->visitorShapeId);
        // process end event
    }
}
```

Sensor events should be processed after the world step and before other game logic. This should
help you avoid processing stale data.

Sensor events are only enabled for shapes if `r3ShapeDef::enableSensorEvents` is set to true.

> **Note**:
> A shape cannot start or stop being a sensor. Such a feature would break
> sensor events, potentially causing bugs in game logic.

## Contacts
Contacts are internal objects created by ReBox3d to manage collision between pairs of
shapes. They are fundamental to rigid body simulation in games.

### Terminology
Contacts have a fair bit of terminology that are important to review.

#### contact point
A contact point is a point where two shapes touch. ReBox3d approximates
contact with a small number of points.

#### contact normal
A contact normal is a unit vector that points from one shape to another.
By convention, the normal points from shapeA to shapeB.

#### contact separation
Separation is the opposite of penetration. Separation is negative when
shapes overlap.

#### contact manifold
Contact between two convex shapes may generate multiple contact points.
These points share the same normal, so they are grouped into a
contact manifold, which is an approximation of a continuous region of
contact.

#### normal impulse
The normal force is the force applied at a contact point to prevent the
shapes from penetrating. For convenience, ReBox3d uses impulses. The
normal impulse is just the normal force multiplied by the time step. Since
ReBox3d uses sub-stepping, this is the sub-step time step.

#### tangent impulse
The tangent force is generated at a contact point to simulate friction.
For convenience, this is stored as an impulse.

#### contact point id
ReBox3d tries to re-use the contact impulse results from a time step as the
initial guess for the next time step. ReBox3d uses contact point ids to match
contact points across time steps. The ids contain geometric feature
indices that help to distinguish one contact point from another.

#### speculative contact
When two shapes are close together, ReBox3d will create contact
points even if the shapes are not touching. This lets ReBox3d anticipate
collision to improve behavior. Speculative contact points have positive
separation.

### Contact Lifetime
Contacts are created when two shapes' AABBs (bounding boxes) begin to overlap. Sometimes
collision filtering will prevent the creation of contacts. Contacts are
destroyed when the AABBs cease to overlap.

So you might gather that there may be contacts created for shapes that
are not touching (just their AABBs). Well, this is correct. It's a
"chicken or egg" problem. We don't know if we need a contact object
until one is created to analyze the collision. We could delete the
contact right away if the shapes are not touching, or we can just wait
until the AABBs stop overlapping. ReBox3d takes the latter approach
because it lets the system cache information to improve performance.

### Contact Data
As mentioned before, the contact is created and destroyed by
ReBox3d automatically. Contact data is not created by the user. However, you are
able to access the contact data.

You can get contact data from shapes or bodies. The contact data
on a shape is a sub-set of the contact data on a body. The contact
data is only returned for touching contacts. Contacts that are not
touching provide no meaningful information for an application.

Contact data is returned in arrays. So first you can ask a shape or
body how much space you'll need in your array. This number is conservative
and the actual number of contacts you'll receive may be less than
this number, but never more.

```c
int shapeContactCapacity = r3Shape_GetContactCapacity(myShapeId);
int bodyContactCapacity  = r3Body_GetContactCapacity(myBodyId);
```

You could allocate array space to get all the contact data in all cases, or you could use a fixed size
array and get a limited number of results.

```c
r3ContactData contactData[10];
int shapeContactCount = r3Shape_GetContactData(myShapeId, contactData, 10);
int bodyContactCount  = r3Body_GetContactData(myBodyId, contactData, 10);
```

`r3ContactData` contains the two shape ids and the manifold array.

```c
for (int i = 0; i < bodyContactCount; ++i)
{
    r3ContactData* data = contactData + i;
    printf("manifold count = %d\n", data->manifoldCount);
}
```

Getting contact data off shapes and bodies is not the most efficient
way to handle contact data. Instead you should use contact events.

### Contact Events
Contact events are available after each world step. Like sensor events these should be
retrieved and processed before performing other game logic. Otherwise
you may be accessing orphaned/invalid data.

You can access all contact events in a single data structure. This is much more efficient
than using functions like `r3Body_GetContactData()`.

```c
r3ContactEvents contactEvents = r3World_GetContactEvents(myWorldId);
```

None of this data applies to sensors because they are handled separately. All events involve
at least one dynamic body.

There are three kinds of contact events:
1. Begin touch events
2. End touch events
3. Hit events

#### Contact Touch Event
`r3ContactBeginTouchEvent` is recorded when two shapes begin touching.

```c
for (int i = 0; i < contactEvents.beginCount; ++i)
{
    r3ContactBeginTouchEvent* beginEvent = contactEvents.beginEvents + i;
    ShapesStartTouching(beginEvent->shapeIdA, beginEvent->shapeIdB);
}
```

`r3ContactEndTouchEvent` is recorded when two shapes stop touching.

```c
for (int i = 0; i < contactEvents.endCount; ++i)
{
    r3ContactEndTouchEvent* endEvent = contactEvents.endEvents + i;

    // Use r3Shape_IsValid because a shape may have been destroyed
    if (r3Shape_IsValid(endEvent->shapeIdA) && r3Shape_IsValid(endEvent->shapeIdB))
    {
        ShapesStopTouching(endEvent->shapeIdA, endEvent->shapeIdB);
    }
}
```

Similar to `r3SensorEndTouchEvent`, `r3ContactEndTouchEvent` may be generated due to a user operation,
such as destroying a body or shape. These events are included with simulation events after the next `r3World_Step`.

Shapes only generate begin and end touch events if `r3ShapeDef::enableContactEvents` is true.

#### Hit Events
Typically in games you are mainly concerned about getting contact events for when
two shapes collide at a significant speed so you can play a sound and/or particle effect. Hit
events are the answer for this.

```c
for (int i = 0; i < contactEvents.hitCount; ++i)
{
    r3ContactHitEvent* hitEvent = contactEvents.hitEvents + i;
    if (hitEvent->approachSpeed > 10.0f)
    {
        // play sound
    }
}
```

Shapes only generate hit events if `r3ShapeDef::enableHitEvents` is true.
Only enable this for shapes that need hit events because
it creates some overhead. ReBox3d also only reports hit events that have an
approach speed larger than `r3WorldDef::hitEventThreshold`.

### Contact Filtering
Often in a game you don't want all objects to collide. For example, you
may want to create a door that only certain characters can pass through.
This is called contact filtering, because some interactions are filtered
out.

Contact filtering is setup on shapes and is covered [here](#filtering).

### Advanced Contact Handling

#### Custom Filtering Callback
For the best performance, use the contact filtering provided by `r3Filter`.
However, in some cases you may need custom filtering. You can do
this by registering a custom filter callback that implements `r3CustomFilterFcn()`.

```c
bool MyCustomFilter(r3ShapeId shapeIdA, r3ShapeId shapeIdB, void* context)
{
    MyGame* myGame = context;
    return myGame->WantsCollision(shapeIdA, shapeIdB);
}

// Elsewhere
r3World_SetCustomFilterCallback(myWorldId, MyCustomFilter, myGame);
```

This function must be [thread-safe](https://en.wikipedia.org/wiki/Thread_safety) and must not read from or write to the ReBox3d world. Otherwise you will get a [race condition](https://en.wikipedia.org/wiki/Race_condition).

#### Pre-Solve Callback
This is called after collision detection, but before collision
resolution. This gives you a chance to disable the contact based on the contact geometry. For example, you can implement a one-sided platform using this callback.

The contact will be re-enabled each time through collision processing,
so you will need to disable the contact every time-step. This function must be thread-safe
and must not read from or write to the ReBox3d world.

The pre-solve callback for ReBox3d receives the two shape ids, the contact point, and the contact normal:

```c
bool MyPreSolve(r3ShapeId shapeIdA, r3ShapeId shapeIdB,
                r3Vec3 point, r3Vec3 normal, void* context)
{
    MyGame* myGame = context;

    if (myGame->ShouldDisableContact(shapeIdA, shapeIdB, point, normal))
    {
        return false;
    }

    return true;
}

// Elsewhere
r3World_SetPreSolveCallback(myWorldId, MyPreSolve, myGame);
```

Note this currently does not work with high speed collisions, so you may see a
pause in those situations.

## Joints
Joints are used to constrain bodies to the world or to each other.
Typical examples in games include ragdolls, teeters, and pulleys. Joints
can be combined in many different ways to create interesting motions.

Some joints provide limits so you can control the range of motion. Some
joints provide motors which can be used to drive the joint at a
prescribed speed until a prescribed force/torque is exceeded. And some
joints provide springs with damping.

Joint motors can be used in many ways. You can use motors to control
position by specifying a joint velocity that is proportional to the
difference between the actual and desired position. You can also use
motors to simulate joint friction: set the joint velocity to zero and
provide a small, but significant maximum motor force/torque. Then the
motor will attempt to keep the joint from moving until the load becomes
too strong.

### Joint Definition
Each joint type has an associated joint definition that embeds a `r3JointDef` base.
All joints are connected between two different bodies. One body may be static.
Joints between static and/or kinematic bodies are allowed, but have no
effect and use some processing time.

If a joint is connected to a disabled body, that joint is effectively disabled.
When both bodies on a joint become enabled, the joint will automatically
be enabled as well. In other words, you do not need to explicitly enable
or disable a joint.

You can specify user data for any joint type and you can provide a flag
to prevent the attached bodies from colliding with each other. This is
the default behavior and you must set `collideConnected` to true
to allow collision between two connected bodies.

Many joint definitions require that you provide some geometric data.
In ReBox3d joints use *local frames* (`r3Transform localFrameA` and `r3Transform localFrameB`)
rather than anchor points. The local frame specifies both the attachment point and the
orientation axes used to measure joint quantities. These frames are specified in the local
space of the attached bodies. This way the joint can be specified even when the
current body transforms violate the joint constraint.

### Joint Lifetime
Joints are created using creation functions supplied for each joint type. They are destroyed
with a shared function. All joint types share a single id type `r3JointId`.

Here's an example of the lifetime of a revolute joint:

```c
r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyA;
jointDef.base.bodyIdB = myBodyB;
// Set up local frames so the hinge aligns with the desired pivot
jointDef.base.localFrameA = r3Transform_identity;
jointDef.base.localFrameB = r3Transform_identity;

r3JointId myJointId = r3CreateRevoluteJoint(myWorldId, &jointDef);

// ... do stuff ...

r3DestroyJoint(myJointId, false);
myJointId = r3_nullJointId;
```

It is always good to nullify your ids after they are destroyed.

Joint lifetime is related to body lifetime. Joints cannot exist detached from a body.
So when a body is destroyed, all joints attached to that body are automatically destroyed.
This means you need to be careful to avoid using joint ids when the attached body was
destroyed. ReBox3d will assert if you use a dangling joint id.

> **Caution**:
> Joints are destroyed when an attached body is destroyed.

Fortunately you can check if your joint id is valid.

```c
if (r3Joint_IsValid(myJointId) == false)
{
    myJointId = r3_nullJointId;
}
```

### Using Joints
Many simulations create the joints and don't access them again until
they are destroyed. However, there is a lot of useful data contained in
joints that you can use to create a rich simulation.

First of all, you can get the type, bodies, local frames, and user data from
a joint.

```c
r3JointType jointType = r3Joint_GetType(myJointId);
r3BodyId bodyIdA = r3Joint_GetBodyA(myJointId);
r3BodyId bodyIdB = r3Joint_GetBodyB(myJointId);
r3Transform localFrameA = r3Joint_GetLocalFrameA(myJointId);
r3Transform localFrameB = r3Joint_GetLocalFrameB(myJointId);
void* myUserData = r3Joint_GetUserData(myJointId);
```

All joints have a reaction force and torque. Reaction forces are
related to the [free body diagram](https://en.wikipedia.org/wiki/Free_body_diagram).
The ReBox3d convention is that the reaction force
is applied to body B at the anchor point. You can use reaction forces to
break joints or trigger other game events. These functions may do some
computations, so don't call them if you don't need the result.

```c
r3Vec3 force  = r3Joint_GetConstraintForce(myJointId);
r3Vec3 torque = r3Joint_GetConstraintTorque(myJointId);
```

### Distance Joint
One of the simplest joints is a distance joint which says that the
distance between two anchor points on two bodies must be constant. When you
specify a distance joint the two bodies should already be in place. Then
you specify the two anchor points via local frames. These points imply the
length of the distance constraint.

<!-- TODO: 3D diagram needed -->

Here is an example of a distance joint definition:

```c
r3DistanceJointDef jointDef = r3DefaultDistanceJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;

// Place anchor A at world point anchorA, measured in body A's local frame
r3Vec3 localAnchorA = r3Body_GetLocalPoint(myBodyIdA, anchorA);
r3Vec3 localAnchorB = r3Body_GetLocalPoint(myBodyIdB, anchorB);
jointDef.base.localFrameA.p = localAnchorA;
jointDef.base.localFrameB.p = localAnchorB;
jointDef.length = r3Distance(anchorA, anchorB);
jointDef.base.collideConnected = true;

r3JointId myJointId = r3CreateDistanceJoint(myWorldId, &jointDef);
```

The distance joint can also be made soft, like a spring-damper
connection. Softness is achieved by enabling the spring and tuning two values in the definition:
Hertz and damping ratio.

```c
jointDef.enableSpring = true;
jointDef.hertz = 2.0f;
jointDef.dampingRatio = 0.5f;
```

The hertz is the frequency of a [harmonic oscillator](https://en.wikipedia.org/wiki/Harmonic_oscillator) (like a
guitar string). Typically the frequency
should be less than a half the frequency of the time step. So if you are using
a 60Hz time step, the frequency of the distance joint should be less than 30Hz.
The reason is related to the [Nyquist frequency](https://en.wikipedia.org/wiki/Nyquist_frequency).

The damping ratio controls how fast the oscillations dissipate. A damping
ratio of one is [critical damping](https://en.wikipedia.org/wiki/Damping) and prevents
oscillation.

It is also possible to define a minimum and maximum length for the distance joint.
You can even motorize the distance joint to adjust its length dynamically.
See `r3DistanceJointDef` and the `DistanceJoint` sample for details.

### Revolute Joint
A revolute joint (also called a *hinge* or *pin* joint) forces two bodies to share a
common anchor point and allows relative rotation about a single axis — the z-axis of the
local frame. It has one rotational degree of freedom.

<!-- TODO: 3D diagram needed -->

The joint angle is measured as the twist of frame B's z-axis relative to frame A's z-axis.

```c
r3RevoluteJointDef jointDef = r3DefaultRevoluteJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = r3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = r3Body_GetLocalPoint(myBodyIdB, worldPivot);

r3JointId myJointId = r3CreateRevoluteJoint(myWorldId, &jointDef);
```

In some cases you might wish to control the joint angle. For this, the
revolute joint can simulate a joint limit and/or a motor.

A joint limit forces the joint angle to remain between a lower and upper
angle. The limit will apply as much torque as needed to make this
happen. The limit range should include zero, otherwise the joint will
lurch when the simulation begins.

A joint motor allows you to specify the joint speed. The speed can be negative or
positive. A motor can have infinite torque, but this is usually not desirable. Recall the eternal
question:

> *What happens when an irresistible force meets an immovable object?*

I can tell you it's not pretty. So you can provide a maximum torque for
the joint motor. The joint motor will maintain the specified speed
unless the required torque exceeds the specified maximum. When the
maximum torque is exceeded, the joint will slow down and can even
reverse.

You can use a joint motor to simulate joint friction. Just set the joint
speed to zero, and set the maximum torque to some small, but significant
value. The motor will try to prevent the joint from rotating, but will
yield to a significant load.

Here's an example revolute joint with a limit and a motor enabled. The motor is setup to simulate
joint friction.

```c
jointDef.base.localFrameA.p = r3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = r3Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.lowerAngle  = -0.5f * R3_PI; // -90 degrees
jointDef.upperAngle  =  0.25f * R3_PI; //  45 degrees
jointDef.enableLimit = true;
jointDef.maxMotorTorque = 10.0f;
jointDef.motorSpeed  = 0.0f;
jointDef.enableMotor = true;
```

You can access a revolute joint's angle, speed, and motor torque.

```c
float angleInRadians = r3RevoluteJoint_GetAngle(myJointId);
float speed          = r3RevoluteJoint_GetMotorSpeed(myJointId);
float currentTorque  = r3RevoluteJoint_GetMotorTorque(myJointId);
```

You can also update the motor parameters each step.

```c
r3RevoluteJoint_SetMotorSpeed(myJointId, 20.0f);
r3RevoluteJoint_SetMaxMotorTorque(myJointId, 100.0f);
```

Joint motors have some interesting abilities. You can update the joint
speed every time step so you can make the joint move back-and-forth like
a sine-wave or according to whatever function you want.

```c
// ... Game Loop Begin ...
r3RevoluteJoint_SetMotorSpeed(myJointId, cosf(0.5f * time));
// ... Game Loop End ...
```

### Prismatic Joint
A prismatic joint (also called a *slider* joint) allows for relative translation of two bodies
along the x-axis of local frame A. A prismatic joint prevents relative rotation.
Therefore, a prismatic joint has a single degree of freedom.

<!-- TODO: 3D diagram needed -->

The prismatic joint definition is similar to the revolute joint
description; just substitute translation for angle and force for torque.
Using this analogy provides an example prismatic joint definition with a
joint limit and a friction motor:

```c
r3PrismaticJointDef jointDef = r3DefaultPrismaticJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.base.localFrameA.p = r3Body_GetLocalPoint(myBodyIdA, worldPivot);
jointDef.base.localFrameB.p = r3Body_GetLocalPoint(myBodyIdB, worldPivot);
jointDef.lowerTranslation = -5.0f;
jointDef.upperTranslation =  2.5f;
jointDef.enableLimit   = true;
jointDef.maxMotorForce = 1.0f;
jointDef.motorSpeed    = 0.0f;
jointDef.enableMotor   = true;

r3JointId myJointId = r3CreatePrismaticJoint(myWorldId, &jointDef);
```

The slide axis is the x-axis of local frame A.

The prismatic joint translation is zero when the frame origins coincide.

Using a prismatic joint is similar to using a revolute joint. Here are
the relevant functions:

```c
float translation    = r3PrismaticJoint_GetTranslation(myJointId);
float speed          = r3PrismaticJoint_GetSpeed(myJointId);
float motorForce     = r3PrismaticJoint_GetMotorForce(myJointId);
r3PrismaticJoint_SetMotorSpeed(myJointId, speed);
r3PrismaticJoint_SetMaxMotorForce(myJointId, force);
```

### Weld Joint
The weld joint attempts to constrain all relative motion between two
bodies. Both translation and rotation can have spring-damper softness.
See `r3WeldJointDef` and the `Cantilever` sample for details.

It is tempting to use the weld joint to define breakable structures.
However, the ReBox3d solver is approximate so the joints can be soft in some
cases regardless of the joint settings. So chains of bodies connected by weld
joints may flex.

```c
r3WeldJointDef jointDef = r3DefaultWeldJointDef();
jointDef.base.bodyIdA    = myBodyIdA;
jointDef.base.bodyIdB    = myBodyIdB;
jointDef.linearHertz     = 0.0f;   // 0 = rigid
jointDef.angularHertz    = 0.0f;   // 0 = rigid
jointDef.linearDampingRatio  = 1.0f;
jointDef.angularDampingRatio = 1.0f;

r3JointId myJointId = r3CreateWeldJoint(myWorldId, &jointDef);
```

### Motor Joint
A motor joint lets you control the motion of a body by specifying target
linear and angular velocities. You can set the maximum motor force and
torque that will be applied. If the body is blocked, it will stop and the
contact forces will be proportional to the maximum motor force and torque.

The motor joint also has an optional position spring that drives the
relative transform toward a target. See `r3MotorJointDef` and
the `MotorJoint` sample for details.

```c
r3MotorJointDef jointDef = r3DefaultMotorJointDef();
jointDef.base.bodyIdA     = myBodyIdA;
jointDef.base.bodyIdB     = myBodyIdB;
jointDef.linearVelocity   = (r3Vec3){0.0f, 0.0f, 0.0f};
jointDef.maxVelocityForce = 1000.0f;
jointDef.angularVelocity  = (r3Vec3){0.0f, 1.0f, 0.0f};
jointDef.maxVelocityTorque = 500.0f;

r3JointId myJointId = r3CreateMotorJoint(myWorldId, &jointDef);
```

### Wheel Joint
The wheel joint is designed specifically for vehicles. Body A is the chassis and
body B is the wheel. The wheel:
- translates along the x-axis of frame A (suspension direction),
- spins about the z-axis of frame B,
- optionally steers about the suspension axis.

<!-- TODO: 3D diagram needed -->

The translation has a spring and damper to simulate vehicle
suspension. The spin allows the wheel to rotate. You can specify a rotational
motor to drive the wheel and to apply braking. Steering adds a rotation about the
suspension axis. See `r3WheelJointDef` and the `Drive` sample for details.

```c
r3WheelJointDef jointDef = r3DefaultWheelJointDef();
jointDef.base.bodyIdA = chassisBodyId;
jointDef.base.bodyIdB = wheelBodyId;
jointDef.enableSuspensionSpring = true;
jointDef.suspensionHertz        = 4.0f;
jointDef.suspensionDampingRatio = 0.7f;
jointDef.enableSpinMotor        = true;
jointDef.maxSpinTorque          = 300.0f;
jointDef.spinSpeed              = 0.0f;
jointDef.enableSteering         = true;
jointDef.steeringHertz          = 5.0f;
jointDef.steeringDampingRatio   = 0.7f;

r3JointId myJointId = r3CreateWheelJoint(myWorldId, &jointDef);
```

### Spherical Joint
A spherical joint (also called a *ball-in-socket* or *point-to-point* joint) fixes a point on
body B to a point on body A and allows free rotation about all three axes. This gives 3
rotational degrees of freedom with no translation.

<!-- TODO: 3D diagram needed -->

The cone limit restricts how far the z-axis of frame B can deviate from the z-axis of frame A.
The twist limit restricts rotation about the z-axis of frame B.

```c
r3SphericalJointDef jointDef = r3DefaultSphericalJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;

// Cone limit: allows ±45 degrees of swing
jointDef.enableConeLimit = true;
jointDef.coneAngle = 0.25f * R3_PI;   // half-angle, radians

// Twist limit: ±30 degrees of twist about z
jointDef.enableTwistLimit  = true;
jointDef.lowerTwistAngle   = -R3_PI / 6.0f;
jointDef.upperTwistAngle   =  R3_PI / 6.0f;

r3JointId myJointId = r3CreateSphericalJoint(myWorldId, &jointDef);
```

At runtime you can query and adjust the limits:

```c
r3SphericalJoint_EnableConeLimit(myJointId, true);
r3SphericalJoint_SetConeLimit(myJointId, 0.3f);
float currentConeAngle = r3SphericalJoint_GetConeAngle(myJointId);

r3SphericalJoint_EnableTwistLimit(myJointId, true);
r3SphericalJoint_SetTwistLimits(myJointId, -0.5f, 0.5f);
float twistAngle = r3SphericalJoint_GetTwistAngle(myJointId);
```

The spherical joint also supports an optional alignment spring. When enabled it drives
the relative orientation toward a target quaternion using a spring-damper:

```c
jointDef.enableSpring    = true;
jointDef.hertz           = 5.0f;
jointDef.dampingRatio    = 0.7f;
jointDef.targetRotation  = r3Quat_identity;
```

And an angular velocity motor:

```c
jointDef.enableMotor      = true;
jointDef.motorVelocity    = (r3Vec3){0.0f, 1.0f, 0.0f};
jointDef.maxMotorTorque   = 100.0f;
```

### Parallel Joint
The parallel joint constrains the z-axis of body B to remain parallel to the z-axis of
body A, using a spring-damper. This is useful for keeping a body upright without fully
fixing its translation or other rotation axes.

<!-- TODO: 3D diagram needed -->

```c
r3ParallelJointDef jointDef = r3DefaultParallelJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;
jointDef.hertz        = 5.0f;
jointDef.dampingRatio = 0.7f;
jointDef.maxTorque    = 200.0f;

r3JointId myJointId = r3CreateParallelJoint(myWorldId, &jointDef);
```

You can also adjust the spring and torque limit at runtime:

```c
r3ParallelJoint_SetSpringHertz(myJointId, 8.0f);
r3ParallelJoint_SetSpringDampingRatio(myJointId, 0.5f);
r3ParallelJoint_SetMaxTorque(myJointId, 500.0f);
```

### Filter Joint
The filter (or null) joint is used to disable collision between two specific bodies.
As a side effect of being a joint, it also keeps the two bodies in the same simulation
island, which can be useful for performance.

```c
r3FilterJointDef jointDef = r3DefaultFilterJointDef();
jointDef.base.bodyIdA = myBodyIdA;
jointDef.base.bodyIdB = myBodyIdB;

r3JointId myJointId = r3CreateFilterJoint(myWorldId, &jointDef);
```

## Spatial Queries {#spatial}
Spatial queries allow you to inspect the world geometrically. There are overlap queries,
ray-casts, and shape-casts. These allow you to do things like:
- find a treasure chest near the player
- shoot a laser beam and destroy all objects in the path
- throw a grenade that is represented as a sphere moving along a parabolic path

### Overlap Queries
Sometimes you want to determine all the shapes in a region. The world has a fast
log(N) method for this using the broad-phase data structure. ReBox3d provides these
overlap tests:
- axis-aligned bounding box (AABB) overlap
- shape proxy overlap

![Overlap Test](images/overlap_test.svg)

#### Query Filtering
A basic understanding of query filtering is needed before considering the specific queries.
Shape versus shape filtering was discussed [here](#filtering). A similar setup is used
for queries. This lets your queries only consider certain categories of shapes, and also
lets your shapes ignore certain queries.

Just like shapes, queries themselves can have a category. For example, you can have a `CAMERA`
or `PROJECTILE` category.

```c
enum MyCategories
{
    STATIC     = 0x00000001,
    PLAYER     = 0x00000002,
    MONSTER    = 0x00000004,
    WINDOW     = 0x00000008,
    CAMERA     = 0x00000010,
    PROJECTILE = 0x00000020,
};

// Grenades collide with the static world, monsters, and windows but
// not players or other projectiles.
r3QueryFilter grenadeFilter;
grenadeFilter.categoryBits = PROJECTILE;
grenadeFilter.maskBits = STATIC | MONSTER | WINDOW;

// The view collides with the static world, monsters, and players.
r3QueryFilter viewFilter;
viewFilter.categoryBits = CAMERA;
viewFilter.maskBits = STATIC | PLAYER | MONSTER;
```

If you want to query everything you can use `r3DefaultQueryFilter()`.

#### AABB Overlap
You provide a `r3AABB` in world coordinates and an
implementation of `r3OverlapResultFcn()`. The world calls your function with each
shape whose AABB overlaps the query AABB. Return true to continue the
query, otherwise return false. For example, the following code finds all
the shapes that potentially intersect a specified AABB and wakes up
all of the associated bodies.

```c
bool MyOverlapCallback(r3ShapeId shapeId, void* context)
{
    r3BodyId bodyId = r3Shape_GetBody(shapeId);
    r3Body_SetAwake(bodyId, true);

    // Return true to continue the query.
    return true;
}

// Elsewhere ...
r3AABB aabb;
aabb.lowerBound = (r3Vec3){-1.0f, -1.0f, -1.0f};
aabb.upperBound = (r3Vec3){ 1.0f,  1.0f,  1.0f};
r3QueryFilter filter = r3DefaultQueryFilter();
r3World_OverlapAABB(myWorldId, aabb, filter, MyOverlapCallback, &myGame);
```

Do not make any assumptions about the order of the callback. The order shapes
are returned to your callback may seem arbitrary.

#### Shape Overlap
The AABB overlap is very fast but not very accurate because it only considers
the shape bounding box. If you want an accurate overlap test, you can use a shape
overlap query.

The overlap function uses a `r3ShapeProxy` which is an abstract shape consisting
of some points and a radius. You can think of it as a cloud of spheres that has been
*shrink wrapped*. This can represent a point, a sphere, a capsule, a convex hull,
and so on.

In this example, I'm creating a shape proxy from a sphere and then calling `r3World_OverlapShape()`.
This takes a `r3OverlapResultFcn()` to receive results and control the search progress.

```c
r3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.2f};
r3ShapeProxy proxy;
proxy.points = &sphere.center;
proxy.count  = 1;
proxy.radius = sphere.radius;
r3World_OverlapShape(myWorldId, r3Pos_zero, &proxy, grenadeFilter, MyOverlapCallback, &myGame);
```

### Ray-casts
You can use ray-casts to do line-of-sight checks, fire guns, etc. You
perform a ray-cast by implementing the `r3CastResultFcn()` callback
function and providing the
origin point and translation. The world calls your function with each shape
hit by the ray. Your callback is provided with the shape, the point of
intersection, the unit normal vector, and the fractional distance along
the ray. You cannot make any assumptions about the order of the points
sent to the callback. The callback may receive points that are further away
before receiving points that are closer.

![Ray Cast](images/raycast.svg)

You control the continuation of the ray-cast by returning a fraction.
Returning a fraction of zero indicates the ray-cast should be
terminated. A fraction of one indicates the ray-cast should continue as
if no hit occurred. If you return the fraction from the argument list,
the ray will be clipped to the current intersection point. So you can
ray-cast any shape, ray-cast all shapes, or ray-cast the closest shape
by returning the appropriate fraction.

You may also return a fraction of -1 to filter the shape. Then the
ray-cast will proceed as if the shape does not exist.

Here is an example:

```c
struct MyRayCastContext
{
    r3ShapeId shapeId;
    r3Vec3 point;
    r3Vec3 normal;
    float fraction;
};

float MyCastCallback(r3ShapeId shapeId, r3Vec3 point, r3Vec3 normal,
                     float fraction, uint64_t userMaterialId,
                     int triangleIndex, int childIndex, void* context)
{
    MyRayCastContext* myContext = context;
    myContext->shapeId  = shapeId;
    myContext->point    = point;
    myContext->normal   = normal;
    myContext->fraction = fraction;
    return fraction;
}

// Elsewhere ...
MyRayCastContext context = {0};
r3Vec3 origin      = {-1.0f, 0.0f, 0.0f};
r3Vec3 translation = { 4.0f, 1.0f, 0.0f};
r3World_CastRay(myWorldId, origin, translation, viewFilter, MyCastCallback, &context);
```

There is also a convenience function for the closest hit:

```c
r3RayResult result = r3World_CastRayClosest(myWorldId, origin, translation, filter);
if (result.hit)
{
    // result.point, result.normal, result.fraction
}
```

Ray-cast results may be delivered in an arbitrary order. When you are collecting multiple
hits along the ray, you may want to sort them according to the hit fraction.

### Shape-casts
Shape-casts are similar to ray-casts. You can view a ray-cast as tracing a point along a line.
A shape-cast allows you to trace a shape along a line. Like the shape overlap query, the shape cast
uses a `r3ShapeProxy` to represent an arbitrary shape.

```c
struct MyRayCastContext
{
    r3ShapeId shapeId;
    r3Vec3 point;
    r3Vec3 normal;
    float fraction;
};

float MyCastCallback(r3ShapeId shapeId, r3Vec3 point, r3Vec3 normal,
                     float fraction, uint64_t userMaterialId,
                     int triangleIndex, int childIndex, void* context)
{
    MyRayCastContext* myContext = context;
    myContext->shapeId  = shapeId;
    myContext->point    = point;
    myContext->normal   = normal;
    myContext->fraction = fraction;
    return fraction;
}

// Elsewhere ...
MyRayCastContext context = {0};
r3Sphere sphere = {{-1.0f, 0.0f, 0.0f}, 0.05f};
r3ShapeProxy proxy;
proxy.points = &sphere.center;
proxy.count  = 1;
proxy.radius = sphere.radius;
r3Vec3 translation = {10.0f, -5.0f, 0.0f};
r3World_CastShape(myWorldId, r3Pos_zero, &proxy, translation, grenadeFilter, MyCastCallback, &context);
```

Shape-casts are setup similarly to ray-casts. Shape-casts are generally slower
than ray-casts, so only use a shape-cast if a ray-cast won't do.

Like ray-casts, shape-cast results may be sent to the callback in any order. If you need multiple sorted results, you will need to write some code to collect and sort the results.

## Simulation Loop

![Simulation Loop](images/simulation_loop.svg)

The ReBox3d simulation loop can be useful to understand when you process results.

Multithreading is represented in the diagram.
- rectangles are parallel-for work
- rounded rectangles are single-threaded work, but may be in parallel with other work

Let's review each of these stages.

### time step
The game starts the simulation by calling `r3World_Step` supplying the time step.

### find pairs
ReBox3d maintains a record of every shape that has moved. For each of these shapes the broad-phase
(BVH) is queried for overlaps. New overlaps are recorded for processing in the next step. Existing
overlaps are tracked in a hash set of all existing shape pairs. This operation is a parallel-for.
ReBox3d maintains separate BVH trees for static, kinematic, and dynamic bodies.

### create contacts
This takes the pair results and creates the internal contact pair structure. This
structure is persistent across time steps. It is used for the island graph and holding contact
manifolds. This operation is single-threaded but most of the work is done in `find pairs`.

### rebuild BVH
After the new shape pairs are known the BVH is not considered until later in the time step. Therefore the BVH
for dynamic and kinematic shapes may be optimized. This involves identifying the part of the collision tree that
is stale from refitting and then performing a rebuild of that sub-tree. This is a single-threaded operation
that is done concurrently with other work.

### narrow phase
This is where the contact manifolds and points are computed. Each active contact pair is confirmed as touching
or non-touching. If the touching state changes then contact begin and end events are generated. This is a
parallel-for operation.

Contact points are computed at the beginning of the time step, before bodies have moved and before impulses
are known. This is necessary for obtaining good simulation results efficiently. If contacts were computed at the end
of the time step then new contact points would not be known to the constraint solver and shapes would sink into each
other.

The `r3PreSolveFcn` is called within the parallel-for so it should be efficient and thread-safe. This is only called for
shapes that have `enablePreSolveEvents == true`.

### merge islands
Simulation islands are merged when shapes begin touching. Existing islands that have shapes that stop touching
are flagged as candidates for splitting. This stage is single-threaded.

### split island
A split island task may be generated if:
- there is an island that has shapes that stopped touching
- this island has a body that is moving slow enough to sleep

Splitting an island may result in several new islands being created.
Only a single island will be split per time step because it is expensive. Delaying the split may delay some
bodies from sleeping. This is a single-threaded operation that is done concurrently with other work.

### solve constraints
This solves contact and joint constraints and applies restitution. This is a parallel-for with multiple internal stages.

### update transforms
This stage does several tasks:
- updates body transforms
- updates the body sleeping status
- generates body move events
- generates island splitting candidates
- resets forces and torques
- updates shape bounding boxes
- performs continuous collision between dynamic and static bodies

This stage is a parallel-for.

Note that continuous collision does not generate events. Instead they are generated the next time step. However, continuous collision will issue a `r3PreSolveFcn` callback.

### hit events
Active contacts are scanned for fast approach velocities and added to a buffer. This considers contact points that
have an impulse. This includes touching contacts and speculative contacts that generated an impulse (they are confirmed).
So you may get hit events for contact points that have a positive separation. This is a single-threaded operation.

### refit BVH
This updates the BVH for shapes that have moved significantly. This is done by enlarging the shapes' bounding box and all ancestor bounding boxes in the BVH. This is a single-threaded operation.

This can result in an inefficient BVH, which is why the `rebuild BVH` stage exists. Refitting is faster than rebuilding the
BVH but is necessary to ensure the BVH is valid for subsequent queries, such as ray casts.

### bullets
This is where bullets are processed. Note that this comes after hit events because continuous collision in ReBox3d does not
generate events until the next time step.

### island sleep
When an island goes to sleep the simulation data associated with that island is moved to separate storage. This keeps the active simulation data contiguous and cache friendly.

### sensors
Sensor overlaps are checked in the final stage. The overlap state reflects the final body transform. Sensors do not consider sleep so they may react to the user setting a body transform or creating a sleeping body. This is a parallel-for operation. The cost is roughly proportional to the number of sensors.

## Determinism
ReBox3d is designed to be deterministic across thread counts and platforms. This is important for debugging and game design.

Multithreaded determinism is achieved by basing simulation order on creation order. This includes bodies, shapes, and joint creation order. Determinism includes results reported to users (events). These events must be in deterministic order.

Cross-platform determinism is achieved on 64-bit platforms by using compiler flags and by avoiding non-deterministic library functions.
- Precise math is used on MSVC.
- Floating point contraction is disabled on Clang and GCC via `-ffp-contract=off`.
- ReBox3d has custom implementations of atan2, cosine, and sine.

Determinism is on by default and there is no explicit option to disable it. However, you can break determinism by choosing different compiler flags. ReBox3d was designed to provide determinism with minimal cost. So there is no advantage to attempting to disable determinism.

A unit test for determinism is run for every pull request. Determinism is easy to break, so it is important to have regular validation.

> **Caution**:
> ReBox3d determinism does not mean your application will be deterministic. Consider using similar strategies to make your
> application deterministic as have been used for ReBox3d.

### Special relativity worker determinism

`RelativisticDeterminismTest` runs the same quasi-rigid SR scenes with 1, 2, 4, and 5 workers.
It compares the SR state hash, contact and sensor events in delivery order, body and joint
events, closest-ray results, the energy audit, and fallback counts and representative IDs at
every step. The supported scene includes mesh contacts against compound bodies, swept
dynamic and static impacts, sleeping and waking, sensors, joints, and runtime geometry
and material edits. It requires both swept and persistent hits and zero classical or skipped
responses. A separate scene tests contact, joint and CCD fallback under both policies.
Independent contact-only islands run in parallel, with stable contact order within each
island. The stack fixture compares the state, events, energy audit, and fallback report
for this solver stage across the same worker counts.

Each build compares against its own serial run. Scalar, SIMD, and double-position builds
exercise the same fixtures independently. The matrix establishes worker-count agreement for
these scenarios within a build. Cross-platform and cross-precision bitwise agreement are
separate validation targets.
