# Large Worlds (Double Precision) {#large-worlds}

ReBox3d can be built with double precision world positions for large worlds: simulations that range
far from the origin, where a single precision float can no longer resolve a position. At a
coordinate of 1e7 meters a float has a step of about one meter, so bodies snap to a coarse grid and
contacts jitter. Double precision keeps full sub-millimeter resolution out to planetary distances.

Only the world position boundary is double. Velocities, forces, shapes, contact manifolds, the
contact solver, and the broad-phase tree all stay float. This is the same boundary design Jolt
Physics uses for its big-world mode: doubles carry the absolute position, everything inside one
body's frame stays float, and the per-step motion the solver integrates is small and meters-scale
where float precision is ample. The cost is a few percent, not the 2x of an all-double build.

Double precision is **off by default**. With it off every double-precision type collapses to its
float counterpart through a typedef and the boundary helpers reduce to plain float operations, so a
float build behaves exactly as ReBox3d always has, with no measurable cost.

This implementation is inspired by [Jolt](https://jrouwe.github.io/JoltPhysics/index.html#big-worlds).

## Enabling it

Set the CMake option:

```cmake
set(RBOX3D_DOUBLE_PRECISION ON)
```

The define is propagated to consumers as a `PUBLIC` compile definition, so anything that links ReBox3d
through CMake sees the same precision mode in the headers and cannot mismatch. For non-CMake
consumers there is a link-time guard: a float application linked against a double-precision library
(or the reverse) fails to link on the first ReBox3d call rather than miscompiling silently. At runtime
`r3IsDoublePrecision()` reports which mode the library was built in, for bindings and diagnostics.

## The two world-position types

Double precision adds two types and leaves the existing math types alone:

- `r3Pos` — a world position. Three doubles in large world mode, an alias for `r3Vec3`
  otherwise.
- `r3WorldTransform` — a world transform: a `r3Pos` translation and a float `r3Quat` rotation.
  An alias for `r3Transform` otherwise.

`r3Vec3`, `r3Quat`, `r3Transform`, and `r3AABB` stay float in both modes. `r3Transform` remains the
type for local and relative frames; `r3WorldTransform` is used for world space. Rotations are float
quaternions in both modes, so the trig and the cross-platform determinism properties are unchanged.

The public API uses these types wherever it accepts or returns a world position: `r3BodyDef.position`,
`r3Body_GetPosition` / `r3Body_GetTransform`, `r3Body_SetTransform`, `r3Body_GetWorldPoint` /
`r3Body_GetLocalPoint`, `r3Body_GetWorldCenter`, the explosion and ray-cast origins, contact
and ray-cast result points, and the body move event. With double precision off these are all the
float types they have always been, so existing code compiles unchanged.

With double precision **on**, `r3Pos` and `r3Vec3` are distinct structs by design. Code that
passed a `r3Vec3` where a world position is now required no longer compiles, which is the intended
cost: enabling large world mode is a deliberate source migration, and the compiler points at every
site that needs a conversion. Helpers cover the boundary:

```c
r3Pos  p = r3ToPos( v );        // float vector -> world position
r3Vec3 v = r3ToVec3( p );       // world position -> float vector (lossy far from origin)
r3Vec3 d = r3SubPos( a, b );    // a - b, demoted to float (the precision boundary)
r3Pos  q = r3OffsetPos( p, d ); // p + d
float      x = r3RoundDownFloat( p.x );  // conservative narrowing, pair with r3RoundUpFloat to
                                         // build a float box that always contains double bounds
```

## Operating range

Full simulation correctness holds everywhere `r3Pos` can represent. Body integration, the
contact solver, joints, and continuous collision all run in float relative to each body's own
moving frame, so a stack settles and a bullet is caught the same way at 1e7 as at the origin.

The practical limit comes from the broad phase, which stays float and stores conservative
(outward-rounded) float bounds. Far from the origin the float bound quantization grows: about one
meter at 1e7, sixteen meters at 1e8. Overlapping shapes always still produce a pair, so correctness
is preserved, but beyond roughly 1e7 to 1e8 meters the broad phase reports extra false pairs and
loses some margin hysteresis, which costs performance. Stay within about ±1e7 to ±1e8 meters.

## Queries far from the origin

Every spatial query takes a caller supplied `r3Pos` origin and re-differences each shape against a
nearby base at full precision, so hit points and fractions stay accurate far from the world origin.
The one shared limit is the broad phase: the tree is traversed in conservative outward rounded float,
so it never misses a pair, but a cast that grazes a shape by less than a coordinate float ULP far
from the origin can still miss at the tree level. Only the explosion is a pure float carve-out.

- `r3World_OverlapShape`, `r3World_CastShape`, `r3World_CastMover`, and `r3World_CollideMover` take a
  `r3Pos` origin. Their proxy, mover, and returned planes are relative to that origin and each shape
  is re-differenced against it in float, so a query around a mover at 1e7 is as precise as one at the
  origin. Shape cast hit points come back as `r3Pos`.
- `r3World_CastRay` / `r3World_CastRayClosest` take a `r3Pos` origin and re-difference each shape
  against its body in full precision, so hit points and fractions stay accurate far from the origin.
  The tree traversal itself is float (see the broad phase limit above). Hit points come back as
  `r3Pos`.
- `r3Shape_RayCast` takes a `r3Pos` origin and a translation and returns a `r3WorldCastOutput` whose
  hit point is a world `r3Pos`, re-centered on the origin for full precision.
- `r3World_Explode` resolves the per-shape impulse in float around the explosion position.

The character controller (`r3World_CastMover` / `r3World_CollideMover`) drives this: pass the
character's world position as the origin and the mover stays precise even at 1e7. The only remaining
float carve-out is the broad phase tree traversal, which Box2D shares.

## Debug drawing

`r3World_Draw` hands every callback world coordinates in the double-capable `r3Pos` and
`r3WorldTransform` types, so the engine stays camera agnostic. The host shifts into its own camera
frame inside the callbacks: keep a draw origin near the camera and difference against it in double
before the coordinates demote to float, and a distant scene draws crisply instead of snapping to the
coarse float grid around the absolute origin. A zero origin reproduces absolute coordinates and leaves
a near-origin scene unchanged. The sample app sets the draw origin from the camera eye each frame, and
the Large World sample uses it to render a stack at 1e7 with no jitter.

## Determinism

Both precision modes are internally deterministic and reproduce across worker counts. The numerics
differ between modes — double precision accumulates body positions in double, so a body settles and
sleeps on a slightly different step and the state hash differs — so a double-precision build is not
bit-identical to a float build. The `DeterminismTest` carries a separate set of expected values for
each mode.

## SIMD

Double precision is orthogonal to SIMD. The wide types used in the broad phase and mesh collision
stay 4-wide float, and the contact solver is untouched in both modes. There is no double-precision
SIMD path and none is needed: the hot interior never sees an absolute world coordinate.
