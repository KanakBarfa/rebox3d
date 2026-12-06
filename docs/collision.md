# Collision

ReBox3d provides geometric types and functions. These include:

- primitives: spheres, capsules, and convex hulls
- triangle meshes and height fields for static terrain
- convex hull construction from point clouds
- mass and bounding box computation
- local ray and shape casts
- contact manifolds
- shape distance (GJK)
- time of impact
- dynamic bounding volume tree

The collision interface is designed to be usable outside of rigid body simulation.
For example, you can use the dynamic tree for other aspects of your game besides physics.

The main purpose of ReBox3d is rigid body simulation, so the collision module only
contains features that are also useful in the physics engine.

## Shape Primitives

Shape primitives describe collision geometry and may be used independently of
physics simulation. At a minimum, you should understand how to create primitives
that can later be attached to rigid bodies.

ReBox3d shape primitives support several operations:

- Test a point or proxy for overlap with the primitive
- Perform a ray cast against the primitive
- Compute the primitive's bounding box
- Compute the mass properties of the primitive

### Spheres

Spheres have a center and radius. Spheres are solid.

<!-- TODO: 3D diagram needed -->

```c
r3Sphere sphere;
sphere.center = (r3Vec3){2.0f, 3.0f, 0.0f};
sphere.radius = 0.5f;
```

You can also initialize a sphere inline:

```c
r3Sphere sphere = {{2.0f, 3.0f, 0.0f}, 0.5f};
```

### Capsules

Capsules have two center points and a radius. The center points are the centers of two
hemispheres connected by a cylinder.

![Capsule](images/capsule.svg)

```c
r3Capsule capsule;
capsule.center1 = (r3Vec3){0.0f, -1.0f, 0.0f};
capsule.center2 = (r3Vec3){0.0f,  1.0f, 0.0f};
capsule.radius = 0.25f;
```

### Convex Hulls

ReBox3d convex hulls are solid convex polyhedra. The geometry lives in a heavy, immutable
`r3HullData` object. The world shares identical hull data through a reference counted
database, so many shapes built from the same data hold one copy. A shape is convex when
all line segments connecting two interior points remain inside the shape.

<!-- TODO: 3D diagram needed -->

The most common hull is a box. Use `r3MakeBoxHull` for an axis-aligned box and
`r3MakeCubeHull` for a cube. The values are half-extents (half-widths):

```c
r3BoxHull box = r3MakeBoxHull(0.5f, 1.0f, 0.5f);   // half-widths hx, hy, hz
r3BoxHull cube = r3MakeCubeHull(0.5f);              // uniform half-width
```

`r3BoxHull` stores everything inline — do not call `r3DestroyHull` on one.
Its `.base` member is the `r3HullData` that you pass to shape creation:

```c
r3CreateHullShape(bodyId, &shapeDef, &box.base);
```

For a box that is offset or rotated from the body origin:

```c
r3Transform localTransform = { offset, rotation };
r3BoxHull rotatedBox = r3MakeTransformedBoxHull(0.5f, 1.0f, 0.5f, localTransform);
```

For arbitrary convex geometry, provide a point cloud and let ReBox3d compute the hull:

```c
r3HullData* data = r3CreateHull(points, pointCount, maxVertexCount);
if (data == NULL)
{
    // degenerate input: coincident or coplanar points, or insufficient volume
}
r3CreateHullShape(bodyId, &shapeDef, data);
// The world keeps its own copy, so you may free yours immediately
r3DestroyHull(data);
```

`maxVertexCount` limits the output complexity; pass the same value as `pointCount`
to allow the full hull. `r3CreateHull` returns `NULL` on degenerate input (e.g. fewer
than four non-coplanar points, or nearly-zero volume). Always check before using it.

ReBox3d also provides helpers to create cylindrical and conical hulls:

```c
r3HullData* cylinder = r3CreateCylinder(height, radius, yOffset, sides);
r3HullData* cone     = r3CreateCone(height, radius1, radius2, slices);
r3DestroyHull(cylinder);
r3DestroyHull(cone);
```

Hulls created with `r3CreateCylinder`, `r3CreateCone`, and `r3CreateHull` are
heap-allocated and must be freed with `r3DestroyHull`. `r3BoxHull` values are
stack/struct-allocated and must not be freed.

### Triangle Meshes

Triangle meshes let you describe concave or open surfaces using a triangle soup.
They are intended for static geometry: `r3CreateMeshShape` only creates contacts
on static bodies.

The mesh is built from a `r3MeshDef` and cooked into a `r3MeshData` that contains
an internal BVH for efficient collision queries:

```c
r3MeshDef def = {0};
def.vertices      = myVerts;
def.vertexCount   = myVertCount;
def.indices       = myIndices;       // 3 per triangle
def.triangleCount = myTriCount;
def.weldVertices  = true;
def.identifyEdges = true;            // adjacency info for smooth inter-triangle normals

r3MeshData* mesh = r3CreateMesh(&def, NULL, 0);
```

Pass `identifyEdges = true` when triangles share edges so ReBox3d can suppress
internal-edge collisions between adjacent triangles (the 3D equivalent of ghost
collision handling on polygon chains).

The `r3Mesh` struct pairs a `r3MeshData` pointer with a scale vector:

```c
r3Mesh meshShape;
meshShape.data  = mesh;
meshShape.scale = (r3Vec3){1.0f, 1.0f, 1.0f};
```

Scale may be non-uniform and may have negative components, but no component may
be zero.

Per-triangle surface materials are supported. Provide a `r3SurfaceMaterial` array
in `r3ShapeDef::materials` and an index array in `r3MeshDef::materialIndices`:

```c
r3SurfaceMaterial materials[2] = { ... };
def.materialIndices = perTriangleMaterialIndex;  // uint8_t, 1 per triangle

r3ShapeDef shapeDef = r3DefaultShapeDef();
shapeDef.materials     = materials;
shapeDef.materialCount = 2;

r3ShapeId id = r3CreateMeshShape(bodyId, &shapeDef, mesh, scale);
```

Destroy the mesh data when no longer needed, after the shape referencing it has
been destroyed:

```c
r3DestroyMesh(mesh);
```

ReBox3d provides factory helpers for common mesh configurations:
`r3CreateGridMesh`, `r3CreateWaveMesh`, `r3CreateBoxMesh`, and others.

### Height Fields

Height fields describe terrain as a regular grid of sample heights. Like meshes,
they are only valid on static bodies.

```c
r3HeightFieldDef def = {0};
def.heights    = heightSamples;   // float[countX * countZ]
def.countX     = 256;
def.countZ     = 256;
def.scale      = (r3Vec3){1.0f, 1.0f, 1.0f};
def.globalMinimumHeight = -10.0f;
def.globalMaximumHeight =  50.0f;

r3HeightFieldData* hf = r3CreateHeightField(&def);
r3ShapeId id = r3CreateHeightFieldShape(bodyId, &shapeDef, hf);
```

`scale` controls cell spacing (x/z) and height scale (y). Setting a material index
to `R3_HEIGHT_FIELD_HOLE` (0xFF) punches a hole in that grid cell, useful for
cave entrances and tunnels.

When placing multiple height fields side by side, give all of them the same
`globalMinimumHeight` and `globalMaximumHeight` so compressed heights quantize
identically and the seams line up.

Destroy the height field after the shape referencing it has been destroyed:

```c
r3DestroyHeightField(hf);
```

### Compound Shapes

A compound shape aggregates spheres, capsules, hulls, and meshes into a single
static collision shape. Compounds are only allowed on static bodies. They are
designed for offline baking and open-world streaming — see the dedicated
[compound](compound.md) page for the full API and usage pattern.

## Geometric Queries

### Shape Point Test

ReBox3d does not expose standalone `r3PointInShape` functions. Point overlap is
expressed through the `r3ShapeProxy` abstraction that GJK uses. A degenerate
proxy — a single point with zero radius — serves as a point test:

```c
r3Vec3 queryPoint = {5.0f, 2.0f, 1.0f};
r3ShapeProxy proxy;
proxy.points = &queryPoint;
proxy.count  = 1;
proxy.radius = 0.0f;

r3Transform shapeTransform = r3Transform_identity;
bool hit = r3OverlapHull(&myHull, shapeTransform, &proxy);
```

The same pattern works with `r3OverlapSphere`, `r3OverlapCapsule`,
`r3OverlapMesh`, and `r3OverlapHeightField`.

### Ray Cast

Cast a ray at a shape to get the point of first intersection and the surface normal.

> **Caution**: No hit will register if the ray starts inside a convex shape such
> as a sphere or hull. Convex shapes are treated as solid.

![Ray cast](images/raycast.svg)

```c
r3RayCastInput input = {0};
input.origin      = (r3Vec3){0.0f, 10.0f, 0.0f};
input.translation = (r3Vec3){0.0f, -20.0f, 0.0f};
input.maxFraction = 1.0f;

r3CastOutput output = r3RayCastHull(&myHull, &input);
if (output.hit)
{
    // output.point, output.normal, output.fraction
}
```

Per-shape ray cast functions: `r3RayCastSphere`, `r3RayCastCapsule`,
`r3RayCastHull`, `r3RayCastMesh`, `r3RayCastHeightField`, `r3RayCastCompound`.
All operate in the shape's local space. Use `r3IsValidRay` to validate input
before calling.

To cast against the full simulation world, use `r3World_CastRay` or the
convenience function `r3World_CastRayClosest`.

### Shape Cast

A shape cast sweeps an abstract point cloud (a `r3ShapeProxy`) through space and
finds where it first contacts another shape. A sphere is a single point with
a non-zero radius; a capsule is two points with a radius; a box is eight points
with zero radius.

```c
r3Vec3 proxyPoints[] = {{-0.5f, -0.5f, -0.5f}, {0.5f, 0.5f, 0.5f}};

r3ShapeCastInput input = {0};
input.proxy.points      = proxyPoints;
input.proxy.count       = 2;
input.proxy.radius      = 0.1f;
input.translation       = (r3Vec3){0.0f, -5.0f, 0.0f};
input.maxFraction       = 1.0f;

r3CastOutput output = r3ShapeCastHull(&myHull, &input);
if (output.hit)
{
    // output.point, output.normal, output.fraction
}
```

Per-shape cast functions: `r3ShapeCastSphere`, `r3ShapeCastCapsule`,
`r3ShapeCastHull`, `r3ShapeCastMesh`, `r3ShapeCastHeightField`,
`r3ShapeCastCompound`.

For the most general form — sweeping one proxy against another — use
`r3ShapeCast` with a `r3ShapeCastPairInput`. All shape cast functions call this
internally.

### Distance

`r3ShapeDistance` computes the closest points and separation distance between two
shapes, each expressed as a `r3ShapeProxy`. It uses the GJK algorithm.

![Distance function](images/distance.svg)

```c
r3DistanceInput input = {0};
input.proxyA    = proxyA;       // r3ShapeProxy for shape A
input.proxyB    = proxyB;       // r3ShapeProxy for shape B
input.transform = r3InvMulWorldTransforms(worldA, worldB); // relative pose of B in A
input.useRadii  = true;

r3SimplexCache cache = r3_emptyDistanceCache;
r3DistanceOutput output = r3ShapeDistance(&input, &cache, NULL, 0);
// output.distance, output.pointA, output.pointB, output.normal are in shape A's frame
```

The query is origin independent and runs in frame A, so the witness points and
normal come back in shape A's frame. Lift them into world space with shape A's
transform if needed.

The simplex cache warm-starts the algorithm when shapes move by small amounts
between calls. On the first call zero-initialize the cache (or use
`r3_emptyDistanceCache`).

### Time of Impact

If two shapes move fast they may tunnel through each other in a single time step.

![Tunneling](images/tunneling2.svg)

`r3TimeOfImpact` finds the earliest time at which two swept shapes touch. ReBox3d
uses this internally to prevent dynamic bodies from tunneling through static geometry.

![Captured collision](images/captured_toi.svg)

![Missed collision](images/missed_toi.svg)

The algorithm identifies an initial separating axis and advances the shapes along
it until they touch or pass each other. It may miss collisions that only become
apparent at the final positions, but those tend to be glancing contacts that rarely
matter in practice.

```c
r3TOIInput input = {0};
input.proxyA    = proxyA;
input.proxyB    = proxyB;
input.sweepA    = sweepA;   // r3Sweep: localCenter, c1, c2, q1, q2
input.sweepB    = sweepB;
input.maxFraction = 1.0f;

r3TOIOutput output = r3TimeOfImpact(&input);
if (output.state == r3_toiStateHit)
{
    // output.fraction is the time of impact in [0, maxFraction]
    // output.point and output.normal give the contact geometry
}
```

`r3Sweep` describes a rigid body's motion as a translation of the center of mass
plus a quaternion rotation, interpolated from `(c1, q1)` to `(c2, q2)`. Use
`r3GetSweepTransform` to evaluate the transform at any fraction.

### Contact Manifolds

ReBox3d computes contact points for overlapping shapes. In 3D, hull-hull contact
can produce up to `R3_MAX_MANIFOLD_POINTS` (4) points. All points share the same
contact normal so ReBox3d groups them into a manifold. The contact solver uses
this for stable stacking.

![Contact manifold](images/manifolds.svg)

Normally you do not compute manifolds directly — you use the contact data
returned by the simulation. The `r3Manifold` struct contains:

- `normal`: unit normal from shape A toward shape B
- `points[R3_MAX_MANIFOLD_POINTS]`: contact points with separation, impulses,
  and feature ids
- `pointCount`: 0–4 valid points
- `frictionImpulse`, `twistImpulse`, `rollingImpulse`: accumulated friction state

For direct use, the low-level collide functions produce a `r3LocalManifold` in
the frame of shape A:

```c
r3LocalManifoldPoint points[R3_MAX_MANIFOLD_POINTS];
r3LocalManifold manifold;
manifold.points = points;

r3SATCache cache = {0};
r3CollideHulls(&manifold, R3_MAX_MANIFOLD_POINTS,
               &hullA, &hullB, transformBtoA, &cache);
```

Available collide functions:

- `r3CollideSpheres`
- `r3CollideCapsuleAndSphere`
- `r3CollideCapsules`
- `r3CollideHullAndSphere`
- `r3CollideHullAndCapsule`
- `r3CollideHulls`
- `r3CollideTriangleAndCapsule`
- `r3CollideTriangleAndHull`
- `r3CollideTriangleAndSphere`

The SAT cache in `r3CollideHulls` warm-starts the separating axis search between
frames, the same idea as the simplex cache for GJK distance.

ReBox3d uses speculative collision: some contact points in a `r3Manifold` may
report a positive (separated) `separation`. Check `totalNormalImpulse` to
determine whether a speculative point actually had an interaction during the step.

![Skin collision](images/skin_collision.svg)

## Dynamic Tree

`r3DynamicTree` organizes large numbers of AABBs into a hierarchical binary tree
for fast ray casts and region queries. ReBox3d uses it internally to manage the
broad phase, but it is also available for organizing spatial game data unrelated
to physics.

Each tree node stores a `r3AABB` and a 64-bit `userData` value. Internal nodes
have two children; leaf nodes are proxies you manage directly.

```c
// Create a tree with an initial proxy capacity
r3DynamicTree tree = r3DynamicTree_Create(256);

// Insert a proxy
r3AABB aabb = { lowerBound, upperBound };
int proxyId = r3DynamicTree_CreateProxy(&tree, aabb, categoryBits, userData);

// Move it
r3DynamicTree_MoveProxy(&tree, proxyId, newAabb);

// Remove it
r3DynamicTree_DestroyProxy(&tree, proxyId);

// Done
r3DynamicTree_Destroy(&tree);
```

**Category bits** allow broad-phase filtering without invoking the callback.
A proxy is only visited if `(maskBits & node->categoryBits) != 0` (or if
`requireAllBits` is set, the AND must equal `maskBits`).

### AABB Query

Find all proxies whose AABBs overlap a query box:

```c
r3TreeStats stats = r3DynamicTree_Query(
    &tree, queryAabb, maskBits, requireAllBits, myQueryCallback, context);
```

The callback receives `proxyId` and `userData` and returns `true` to continue.

### Closest Query

Find the proxy closest to a point:

```c
float minDistSqr = FLT_MAX;
r3TreeStats stats = r3DynamicTree_QueryClosest(
    &tree, point, maskBits, requireAllBits,
    myClosestCallback, context, &minDistSqr);
```

The callback receives the current minimum squared distance and returns the
squared distance to the user object inside the proxy, allowing the tree to
prune distant branches.

### Ray Cast

```c
r3TreeStats stats = r3DynamicTree_RayCast(
    &tree, &rayInput, maskBits, requireAllBits,
    myRayCastCallback, context);
```

The callback returns a new `maxFraction`. Return 0 to stop, a fraction less
than `input->maxFraction` to clip the ray (e.g. for closest-hit semantics),
or `input->maxFraction` to continue unclipped.

### Box Cast

```c
r3TreeStats stats = r3DynamicTree_BoxCast(
    &tree, &boxCastInput, maskBits, requireAllBits,
    myBoxCastCallback, context);
```

The tree sweeps the AABB in `boxCastInput`; the caller folds the cast shape's radius (and any
world origin) into that box. The callback then does the precise narrow-phase cast against each
leaf, taking only the advancing fraction from the tree.

![Ray cast](images/raycast.svg)

![Overlap test](images/overlap_test.svg)

`r3TreeStats` reports `nodeVisits` and `leafVisits` for performance profiling.
The tree can be rebuilt with `r3DynamicTree_Rebuild` to reclaim quality after
many insertions, and saved/loaded with `r3DynamicTree_Save` / `r3DynamicTree_Load`
for debugging.

Normally you will not use `r3DynamicTree` directly. For world-level ray casts and
overlap queries use `r3World_CastRay`, `r3World_OverlapAABB`, and
`r3World_OverlapShape`. See the `DynamicTree` sample for direct usage examples.
