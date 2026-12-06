# Compound Shapes

A compound is a single immutable shape that aggregates many child primitives —
spheres, capsules, convex hulls, and triangle meshes — under one internal AABB
tree. To the simulation it appears as one shape, but collision queries descend
the internal tree and test individual children, so the cost scales with what is
actually touched rather than the total child count.

## Design Intent

Compounds are **static-body only** and **immutable after creation**. They are
not a runtime mutation primitive. The intended workflow is:

1. Author geometry offline (level mesh, terrain tile, building shell).
2. Bake the compound once with `r3CreateCompound`.
3. Write the compound bytes to disk or a streaming cache.
4. At runtime, load the bytes and check them with `r3ValidateCompound`, then
   attach the compound to a static body.

This makes compounds well-suited to open-world streaming: tiles are baked
offline, kept in memory as flat byte buffers (which the engine uses directly
without copying), and attached to static bodies when a region loads, then
detached when it unloads.

Do not use a compound on dynamic or kinematic bodies — `r3CreateCompoundShape`
enforces static-only attachment.

## Building a Compound

Fill a `r3CompoundDef` with arrays of child-shape descriptors:

```c
// Child type descriptors
r3CompoundCapsuleDef capsuleDefs[N_CAPSULES];
r3CompoundHullDef    hullDefs[N_HULLS];
r3CompoundMeshDef    meshDefs[N_MESHES];
r3CompoundSphereDef  sphereDefs[N_SPHERES];

// Fill capsuleDefs[i].capsule, .material ...
// Fill hullDefs[i].hull, .transform, .material ...
// Fill meshDefs[i].meshData, .transform, .scale, .materials, .materialCount ...
// Fill sphereDefs[i].sphere, .material ...

r3CompoundDef def;
def.capsules     = capsuleDefs;   def.capsuleCount  = N_CAPSULES;
def.hulls        = hullDefs;      def.hullCount     = N_HULLS;
def.meshes       = meshDefs;      def.meshCount     = N_MESHES;
def.spheres      = sphereDefs;    def.sphereCount   = N_SPHERES;

r3Compound* compound = r3CreateCompound(&def);
```

`r3CreateCompound` clones all input data into the compound. The source arrays
can be freed immediately after the call.

Mesh children share the mesh pointer rather than cloning triangle data — the
`r3MeshData` must remain valid for the lifetime of the compound. A compound's
shared material table holds at most 64K unique materials.

## The r3Compound Structure

```c
typedef struct r3Compound {
    uint64_t version;   // versioned against the mesh/hull formats
    int      byteCount; // total size when serialized
    // tree offsets and counts, child arrays, material table
    // ... (treat as opaque)
} r3Compound;
```

`version` is a compile-time constant (`R3_COMPOUND_VERSION`) that incorporates
the mesh and hull format versions. A version mismatch at load time means the
bytes were baked with a different engine version and cannot be used.

## Serialization

A compound is a single flat blob that contains no pointers. Everything inside it
is addressed by byte offset from the start of the struct, so the bytes are
position independent. Write `compound->byteCount` bytes starting at the compound
address to disk. A plain `memcpy`, file read, or memory map of those bytes is a
valid compound, and no fixup step is needed.

Validate bytes at runtime before using them (zero-copy; bytes must remain in
scope and must not be modified while a shape uses them):

```c
const r3CompoundData* compound = r3ValidateCompound(bytes, byteCount);
if (compound == NULL)
{
    // wrong version, wrong size, or corrupt offsets
}
```

`r3ValidateCompound` never modifies the bytes. It returns `NULL` unless the
version matches, `byteCount` equals the size stored in the compound, and the tree
node array lies fully inside the buffer. On success it returns the
input address. Multiple static bodies can use the same byte buffer
simultaneously (instancing), since the compound itself holds no per-body state.

## Attaching to a Static Body

```c
r3BodyDef bodyDef = r3DefaultBodyDef();
bodyDef.type = r3_staticBody;
bodyDef.position = tileOrigin;
r3BodyId bodyId = r3CreateBody(worldId, &bodyDef);

r3ShapeDef shapeDef = r3DefaultShapeDef();
r3ShapeId shapeId = r3CreateCompoundShape(bodyId, &shapeDef, compound);
```

`r3CreateCompoundShape` asserts that the body is static.

## Querying a Compound

Compute the world AABB:

```c
r3AABB aabb = r3ComputeCompoundAABB(compound, bodyTransform);
```

Query child shapes by AABB:

```c
typedef bool r3CompoundQueryFcn(const r3Compound* compound, int childIndex, void* context);

r3QueryCompound(compound, queryAABB, MyChildCallback, ctx);
```

Access a specific child by index:

```c
r3ChildShape child = r3GetCompoundChild(compound, childIndex);
// child.type tells you capsule / hull / mesh / sphere
// child.transform is the child's local transform within the compound
```

Individual typed accessors are also available:

```c
r3CompoundCapsule cc = r3GetCompoundCapsule(compound, i);
r3CompoundHull    ch = r3GetCompoundHull(compound, i);
r3CompoundMesh    cm = r3GetCompoundMesh(compound, i);
r3CompoundSphere  cs = r3GetCompoundSphere(compound, i);
const r3SurfaceMaterial* mats = r3GetCompoundMaterials(compound);
```

## Teardown

Destroy a live compound (not needed if you are using the byte-buffer path, where
you manage the buffer lifetime yourself):

```c
r3DestroyCompound(compound);
```

Do not call `r3DestroyCompound` on a compound validated from bytes with
`r3ValidateCompound` — free the byte buffer instead.
