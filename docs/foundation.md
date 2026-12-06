# Foundations

ReBox3d provides minimal base functionality for allocation hooks and vector math. The C interface
allows most runtime data and types to be defined internally in the `src` folder.

## Assertions

ReBox3d will assert on bad input. This includes things like sending in NaN or infinity for values.
It will assert if you use negative values for things that should only be positive, such as density.

ReBox3d will also assert if an internal bug is detected. For this reason, it is advisable to build
ReBox3d from source. The library compiles in about a second.

You may wish to capture assertions in your application. In that case use `r3SetAssertFcn()`. This
lets you override the debugger break and/or perform your own error handling.

## Allocation

ReBox3d uses memory efficiently and minimizes per-frame allocations by pooling memory. The engine
quickly adapts to the simulation size. After the first step or two of simulation there should be
no further per-frame allocations.

As bodies, shapes, and joints are created and destroyed, their memory is recycled. Internally all
this data is stored in contiguous arrays. When an object is destroyed, the array element is marked
empty. When an object is created it fills an empty slot via an efficient free list.

Once the internal memory pools are initially filled, the only allocations should be for sleeping
islands, since their data is copied out of the main simulation. Those allocations are generally
infrequent.

You can provide a custom allocator using `r3SetAllocator()` and query the total bytes currently
allocated using `r3GetByteCount()`.

## Version

The `r3Version` structure holds the current version so you can query it at run-time using
`r3GetVersion()`.

```c
r3Version version = r3GetVersion();
printf("ReBox3d version %d.%d.%d\n", version.major, version.minor, version.revision);
```

## Vector Math

ReBox3d includes a vector math library covering types `r3Vec3`, `r3Quat`, `r3Transform`,
`r3Matrix3`, and `r3AABB`. The library is designed to suit the internal needs of ReBox3d
and its interface. All members are exposed, so you can use them freely in your application.

### r3Vec3

Three-component float vector with fields `x`, `y`, `z`. Useful constants and operations:

```c
r3Vec3 a = {1.0f, 0.0f, 0.0f};    // inline init
r3Vec3 z = r3Vec3_zero;            // {0,0,0}
r3Vec3 c = r3Add(a, b);            // component-wise add
r3Vec3 d = r3Sub(a, b);            // subtract
r3Vec3 e = r3MulSV(2.0f, a);       // scalar * vector
float  f = r3Dot(a, b);            // dot product
r3Vec3 g = r3Cross(a, b);          // cross product
float  h = r3Length(a);            // Euclidean length
r3Vec3 n = r3Normalize(a);         // unit vector
r3Vec3 p = r3Perp(a);              // any perpendicular unit vector
r3Vec3 q = r3Lerp(a, b, 0.5f);     // linear interpolation
```

### r3Quat

Unit quaternion representing orientation. Stored as a vector part `q.v` (x, y, z) and a
scalar part `q.s`. The identity quaternion is `r3Quat_identity`.

Useful operations:

```c
// Construct from axis (must be unit) and angle in radians
r3Quat q = r3MakeQuatFromAxisAngle(axis, radians);

// Rotate a vector
r3Vec3 r = r3RotateVector(q, v);

// Inverse-rotate a vector (equivalent to rotating by the conjugate)
r3Vec3 s = r3InvRotateVector(q, v);

// Compose two rotations: apply q2 first, then q1
r3Quat qc = r3MulQuat(q1, q2);

// Conjugate (same as inverse for a unit quaternion)
r3Quat qi = r3Conjugate(q);

// Extract axis-angle
float angle;
r3Vec3 axis = r3GetAxisAngle(&angle, q);

// Total rotation angle (ignoring axis)
float totalAngle = r3GetQuatAngle(q);

// Convert to rotation matrix
r3Matrix3 m = r3MakeMatrixFromQuat(q);

// Normalized linear interpolation
r3Quat qi = r3NLerp(q1, q2, alpha);
```

Because orientation in 3D is three-dimensional, there is no single scalar angle as there was
in 2D. Always work with the full quaternion or the derived matrix.

### r3Transform

A rigid transform: a position vector `t.p` (`r3Vec3`) combined with an orientation `t.q`
(`r3Quat`). The identity transform is `r3Transform_identity`.

```c
// Apply transform to a point in the transform's local frame -> world frame
r3Vec3 world = r3TransformPoint(t, localPoint);

// Inverse: world frame -> local frame
r3Vec3 local = r3InvTransformPoint(t, worldPoint);

// Compose: t_child expressed in t_parent's frame
r3Transform combined = r3MulTransforms(t_parent, t_child);

// Relative transform: t_b expressed in t_a's frame
r3Transform rel = r3InvMulTransforms(t_a, t_b);

// Invert a transform
r3Transform inv = r3InvertTransform(t);
```

### r3Matrix3

3×3 matrix stored as three column vectors `cx`, `cy`, `cz`. Primarily used for inertia
tensors and rotation matrices. Useful operations include `r3MulMV` (matrix-vector multiply),
`r3MulMM` (matrix-matrix multiply), `r3Transpose`, `r3InvertMatrix`, and `r3MakeMatrixFromQuat`.

### r3AABB

Axis-aligned bounding box with `lowerBound` and `upperBound` as `r3Vec3`. Helpers include
`r3AABB_Overlaps`, `r3AABB_Contains`, `r3AABB_ContainsPoint`, `r3AABB_Union`,
`r3AABB_Center`, `r3AABB_Extents`, `r3AABB_Inflate`, and `r3AABB_Transform`.

## Multithreading {#multi}

ReBox3d has been optimized for multithreading. Multithreading is not required and by default ReBox3d will run single-threaded. If performance is important for your application, you should consider using the multithreading features.

### Internal scheduler

ReBox3d has a built-in task scheduler that creates threads. You can use the built-in scheduler by setting the worker count in the world definition. This example shows how to use 4 workers. In this case ReBox3d will create 3 threads, and count the thread that calls `r3World_Step` as the fourth worker. I recommend to use the core count of the CPU as the worker count, not counting hyper-threads or efficiency cores.

```c
r3WorldDef worldDef = r3DefaultWorldDef();
worldDef.workerCount = 4;
```

### External scheduler

You can optionally connect your own task scheduler if you want more control.  Multithreading is established for each ReBox3d world you create and must be hooked up to the world definition. See `r3TaskCallback()`, `r3EnqueueTaskCallback()`, and `r3FinishTaskCallback()` for more details. Also see `r3WorldDef::workerCount`, `r3WorldDef::enqueueTask`, and `r3WorldDef::finishTask`.

```c
// Implement r3EnqueueTaskCallback
void* MyEnqueueTask(r3TaskCallback* task, void* taskContext,
                    void* userContext, const char* taskName)
{
    MyTask* t = AllocTask();
    t->task        = task;
    t->taskContext = taskContext;
    Scheduler* myScheduler = (Scheduler*)userContact;
    SubmitToThreadPool(myScheduler, t);
    return t;
}

// Implement r3FinishTaskCallback
void MyFinishTask(void* userTask, void* userContext)
{
    MyTask* t = (MyTask*)userTask;
    WaitForCompletion(t);
    FreeTask(t);
}

r3WorldDef worldDef = r3DefaultWorldDef();
worldDef.enqueueTask = MyEnqueueTask;
worldDef.finishTask = MyFinishTask;
worldDef.userTaskContext = myScheduler;
worldDef.workerCount = GetMyWorkerCount();
```

### Threading model

The multithreading design for ReBox3d is focused on [data parallelism](https://en.wikipedia.org/wiki/Data_parallelism).
The goal is to use multiple cores to finish the world simulation as fast as possible.
ReBox3d multithreading is not designed for [task parallelism](https://en.wikipedia.org/wiki/Task_parallelism).
Often in games you have a render thread or an audio thread doing work in isolation from the
main thread. Those are examples of task parallelism.

So when you design your game loop, you should let ReBox3d *go wide* and use multiple cores to
finish its work quickly, without other threads interacting with the ReBox3d world at the same time.

It is expected that the thread that calls `r3World_Step` participates in making progress. Do not call
`r3World_Step` and park that fiber. Tasks will only be enqueued on the thread that calls `r3World_Step`.
`MyFinishTask` must block until the task has completed. Ideally your scheduler is helping make progress
when `MyFinishTask` is called.

### Avoiding race conditions

In a multithreaded environment you must be careful to avoid [race conditions](https://en.wikipedia.org/wiki/Race_condition).
Modifying the world while it is simulating will lead to unpredictable behavior and is never safe.
It is also not safe to read data from a ReBox3d world while it is simulating. ReBox3d may move data
structures to improve cache performance, so you could easily read garbage.

> **Caution**:
> Do not perform read or write operations on a ReBox3d world during `r3World_Step()`.
> Do not write to the ReBox3d world from multiple threads. Any operation that wakes
> a body is not thread-safe.

It *is safe* to do ray-casts, shape-casts, and overlap tests from multiple threads outside of
`r3World_Step()`. Generally any read-only operation is safe to do multithreaded outside of
`r3World_Step()`. This can be very useful if you have multithreaded game logic.

## Multithreading Multiple Worlds

Some applications may wish to create multiple ReBox3d worlds and simulate them on different threads.
This works fine because ReBox3d has very limited use of globals.

There are a few caveats:

- You will get a race condition if you create or destroy ReBox3d worlds from multiple threads. Use a mutex to guard those operations.
- If you simulate multiple ReBox3d worlds simultaneously, they should probably not share a task system. Otherwise you risk preemption between worlds competing for the same workers.
- Any callbacks you hook up to ReBox3d must be thread-safe, including memory allocators.
- All the limitations for single-world simulation still apply.
