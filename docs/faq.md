# FAQ

## What is ReBox3d?
ReBox3d is a feature rich 3D rigid body physics engine written in C17. It is forked from
Box3D by Erin Catto and uses strict special-relativistic mechanics by default.

ReBox3d uses the [MIT license](https://en.wikipedia.org/wiki/MIT_License) and can be used free of charge. Credit
should be included if possible.

## What platforms does ReBox3d support?
ReBox3d is developed using C17. It is portable and can be compiled for any platform with a conforming C17 compiler.

The upstream C version is maintained by Erin Catto. This fork is maintained by Kanak Barfa.
Community ports and bindings for other languages are not officially supported.

## Who makes it?
ReBox3d is a fork of Box3D, created and primarily authored by Erin Catto. The fork is maintained
by Kanak Barfa. The fork accepts community feedback via
[GitHub Issues](https://github.com/KanakBarfa/rebox3d/issues) and
[GitHub Discussions](https://github.com/KanakBarfa/rebox3d/discussions).

## How do I get help?
You should read the documentation and the rest of this FAQ first. Also, you should study the examples included in the source
distribution. Then you can visit [GitHub Discussions](https://github.com/KanakBarfa/rebox3d/discussions)
to ask any remaining questions.

## Documentation

### Why isn't a feature documented?
If you grab the latest code from the git main branch you will likely find features that are not documented in the manual.
New features are added to the manual after they are mature and a new point release is imminent. However, all major features
added to ReBox3d are accompanied by example code in the samples application to test the feature and show the intended usage.

## Prerequisites

### Programming
You should have a working knowledge of C before you use ReBox3d. You should understand functions, structures, and pointers.
There are plenty of resources on the web for learning C. You should also understand your development environment:
compilation, linking, and debugging.

### Math and Physics
You should have a basic knowledge of rigid bodies, force, torque, and impulses. In 3D you will also encounter quaternions
for orientation and 3x3 inertia tensors for rotational dynamics. If you come across a math or physics concept you don't
understand, please read about it on Wikipedia. Visit this [page](https://box2d.org/publications/) if you want a deeper
knowledge of the algorithms used in ReBox3d.

### Working with Unreal

You can use ReBox3d in Unreal as a plug-in. Here is the module file I use:

[ReBox3d module](https://gist.github.com/erincatto/6f08df5f1e6e9a79fb4be6298a3e1125)

Unreal uses centimeters as units while ReBox3d has tolerances tuned for meters. You can either scale dimensions you send and recieve from ReBox3d or you can use this to set the length units:

```c
r3SetLengthUnitsPerMeter(100.0f);
```

This doesn't scale the units. Instead it scales the tolerances used internally in ReBox3d to be more appropriate for centimeters.

Another issue is that ReBox3d is right-handed while Unreal is left-handed. ReBox3d has way too much math for it to be reasonable to support a left-handed option. However, it doesn't matter. In practice you don't need to do any conversions. ReBox3d will run in a mirrored world and the outputs from ReBox3d are fully compatible with the Unreal coordinates.

I would just be careful about using ReBox3d math functions like `r3Cross` and expecting it to give the same result as the Unreal cross product.

## API

### What units does ReBox3d use?
ReBox3d is tuned for meters-kilograms-seconds (MKS). This is recommended as the unit system for your game. However, you may
use different units if you are careful. Call `r3SetLengthUnitsPerMeter()` at startup to change the length unit.

### What coordinate system does ReBox3d use?
ReBox3d has no built-in notion of up. The gravity vector in `r3WorldDef` can point in any direction. The default is
`(0, -10, 0)` (negative Y is down) but you can set it to whatever suits your application.

### Why don't you use this awesome language?
ReBox3d is designed to be portable and easy to wrap with other languages, so I decided to use C17. I used C17 to get
support for atomics.

### Can I use ReBox3d in a DLL?
Yes. See the CMake option `BUILD_SHARED_LIBS`.

### Is ReBox3d thread-safe?
No. ReBox3d will likely never be fully thread-safe from the outside. ReBox3d has a large API and trying to make such an API
thread-safe would have a large performance and complexity impact. However, you can call read-only functions from multiple
threads. For example, all the spatial query functions are read-only.

ReBox3d does use multithreading internally during `r3World_Step`. You supply your own task system via the `enqueueTask` and
`finishTask` callbacks in `r3WorldDef`.

## Build Issues

### Why doesn't my code compile and/or link?
There are many reasons why a build can go bad. Here are a few that have come up:
* Using old ReBox3d headers with new code
* Not linking the ReBox3d library with your application
* Using old project files that don't include some new source files

## Rendering

### What are ReBox3d's rendering capabilities?
ReBox3d is only a physics engine. How you draw stuff is up to you.

### But the samples application draws stuff
Visualization is very important for debugging collision and physics. The samples application helps test ReBox3d and gives
you examples of how to use ReBox3d. The samples are not part of the ReBox3d library.

### How do I draw shapes?
Fill out a `r3DebugDraw` struct with your drawing callbacks and call `r3World_Draw(worldId, &draw, maskBits)`.
The mask bits let you filter which shape categories are drawn.

## Accuracy
ReBox3d uses approximate methods for a few reasons.
* Performance
* Some differential equations don't have known solutions
* Some constraints cannot be determined uniquely

What this means is that constraints are not perfectly rigid and sometimes you will see some bounce even when the restitution
is zero. ReBox3d uses [Gauss-Seidel](https://en.wikipedia.org/wiki/Gauss%E2%80%93Seidel_method) to approximately solve
constraints. ReBox3d also uses [Semi-implicit Euler](https://en.wikipedia.org/wiki/Semi-implicit_Euler_method) to
approximately solve the differential equations. ReBox3d also does not have exact collision between dynamic shapes. Slow
moving shapes may have small overlap for a few time steps. In extreme stacking scenarios, shapes may have sustained
overlap.

## Shapes

### Why doesn't ReBox3d have a cylinder shape?

Cylinders look simple but they are one of the hardest shapes to make work well in a 3D physics engine. Other engines
that support cylinders tend to document them as their least stable shape. A cylinder combines three kinds of geometry
that each need different handling:

* flat caps, like a polytope
* a sharp circular rim, like an edge that is curved
* a curved side, like a capsule that has no rounded ends

These cause several problems:

**Collision algorithms don't fit.** The other shapes in ReBox3d fall into two families. Spheres and capsules are a point
or a segment with a radius, so their collision is closed form and exact. Convex hulls have a finite set of faces and
edges, so ReBox3d can find the separating axis directly and clip faces to build a contact manifold. A cylinder belongs to
neither family. Its side has infinitely many face normals, and the rim is a curved edge. Testing the rim against a box
edge means solving a quartic. So engines fall back on GJK with a support function, which converges slowly on smooth
shapes. They also need extra machinery such as EPA or shrunken cores with margins for overlapping shapes.

GJK only gives one contact point but a cylinder resting on the end cap needs at least 4 points. Some physics engines
just clip a predefined polygon. In this case it is not really a cylinder being simulated.

### What should I use instead of a cylinder?

It depends on what the cylinder is for:
* **Barrels, logs, and pipes that roll:** a capsule rolls perfectly smoothly on its side. The rounded ends are often not
  noticeable. ReBox3d supports rolling resistance for capsules as well.
* **Wheels:** use a sphere for the wheel collision, together with a wheel joint or revolute joint. A sphere rolls
  perfectly and is the cheapest shape to collide. ReBox3d can reject ghost collisions between spheres and internal mesh edges.
  Many vehicle setups instead skip wheel collision entirely and use ray casts or shape casts to find the ground.
* **Pillars, coins, and anything that mostly rests on its cap:** use a hull from `r3CreateCylinder()`. It makes a
  tessellated cylinder along the y-axis with between 3 and 32 sides. Use the fewest sides that looks acceptable.

## Making Games

### Tile / Voxel Based Environments
Using many boxes for terrain may not work well because box-like characters can get snagged on internal corners. ReBox3d
provides capsules and convex hulls that may work better for characters. Consider the character mover API
(`r3World_CastMover`, `r3World_CollideMover`) for smooth first/third person movement.

### Asteroid Type Coordinate Systems
ReBox3d does not have any support for coordinate frame wrapping. You would likely need to customize ReBox3d for this purpose.

## Determinism

### Is ReBox3d deterministic?
For the same input ReBox3d will reproduce any simulation. ReBox3d does not use any random numbers nor base any computation
on random events (such as timers, etc).

ReBox3d is also deterministic under multithreading. A simulation using two threads will give the same result as eight threads.

ReBox3d inherits cross-platform determinism from its design: floating-point contraction is disabled (`-ffp-contract=off`)
and IEEE 754 arithmetic is relied upon consistently.

However, ReBox3d does not have rollback determinism. There is no mechanism to set a world back to a prior state and then
resume simulation expecting identical results. ReBox3d caches a lot of internal state to improve simulation stability and
performance.

### But I really want determinism
This naturally leads to the question of fixed-point math. ReBox3d does not support fixed-point math. Fixed-point math is
slower and more tedious to develop, and I have chosen not to use it.

## What are the common mistakes made by new users?
* Using non-metric units instead of meters
* Expecting ReBox3d to give pixel-perfect results
* Testing their code in release mode (always use Debug for testing — it enables assertions and validation)
* Not learning C before using ReBox3d
* Confusing b2 (Box2D) and r3 (ReBox3d) symbols when reading documentation
