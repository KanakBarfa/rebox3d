# Overview {#mainpage}

> **Caution**:
> The written part of this manual is a work in progress.
> It will be updated as v1.0 approaches.
> The reference section should be complete and accurate.

ReBox3d is a 3D rigid body simulation library for games. Programmers can
use it in their games to make objects move in realistic ways and make
the game world more interactive. From the game engine's point of view,
a physics engine is a system for procedural animation.

ReBox3d also provides many collision routines that can be used even when
rigid body simulation is not used. There are functions for overlap and
cast queries. There is also a bounding volume hierarchy (dynamic tree)
that can be used for game specific spatial sorting needs.

ReBox3d is written in portable C17. Most of the types defined in the
engine begin with the `r3` prefix. Hopefully this is sufficient to avoid
name clashing with your application.

## Prerequisites

In this manual I'll assume you are familiar with basic physics
concepts, such as mass, force, torque, and impulses. If not, please
first consult Google search and Wikipedia.

Box2D (the 2D sibling of ReBox3d) was created as part of a physics tutorial
at the Game Developer Conference. You can get those tutorials from the
publications section of [box2d.org](https://box2d.org/publications/),
which cover the underlying algorithms shared by both engines.

Since ReBox3d is written in C, you are expected to be experienced in C
programming. ReBox3d should not be your first C programming project. You
should be comfortable with compiling, linking, and debugging.

> **Caution**:
> ReBox3d should not be your first C project. Please learn C
> programming, compiling, linking, and debugging before working with
> ReBox3d. There are many resources for this online.

## Scope

This manual covers the majority of the ReBox3d API. However, not every
aspect is covered. Please look at the Reference section and samples
application included with ReBox3d to learn more.

This manual is only updated with new releases. The latest version of
ReBox3d may be out of sync with this manual.

> **Caution**:
> This manual applies to the associated release and not necessarily the
> latest version on the main branch.

## Feedback and Bugs

Please file bugs and feature requests in the project repository.

You can help to ensure your issue gets fixed if you provide sufficient
detail. A testbed example that reproduces the problem is ideal. You can
read about the testbed later in this document.

ReBox3d support is available on
[GitHub Discussions](https://github.com/KanakBarfa/rebox3d/discussions).
Upstream Box3D support is available on the
[Box3D Discord server](https://discord.gg/NKYgCBP) and
[GitHub Discussions](https://github.com/erincatto/box3d/discussions).

## Core Concepts
ReBox3d works with several fundamental concepts and objects. I briefly
define these objects here and more details are given later in this
document.

### rigid body
A chunk of matter that is so strong that the distance between any two
bits of matter on the chunk is constant. They are hard like a diamond.
In the following discussion I use *body* interchangeably with rigid body.

### shape
A shape binds collision geometry to a body and adds material properties such as
density, friction, and restitution. A shape puts collision geometry into the
collision system (broad-phase) so that it can collide with other shapes.

### constraint
A constraint is a physical connection that removes degrees of freedom
from bodies. A 3D body has 6 degrees of freedom (three translation
coordinates and three rotation coordinates). If I take a body and pin it
to the wall (like a pendulum) I have constrained the body to the wall.
At this point the body can only rotate about the pin, so the constraint
has removed 3 translational degrees of freedom, leaving the body free
to swing in 3D about the fixed anchor.

### contact constraint
A special constraint designed to prevent penetration of rigid bodies and
to simulate friction and restitution. You do not create contact
constraints; they are created automatically by ReBox3d.

### joint constraint
This is a constraint used to hold two or more bodies together. ReBox3d
supports several joint types: revolute, prismatic, distance, spherical,
weld, wheel, motor, parallel, and filter. Joints may have limits,
motors, and/or springs.

### joint limit
A joint limit restricts the range of motion of a joint. For example, the
human elbow only allows a certain range of angles.

### joint motor
A joint motor drives the motion of the connected bodies according to the
joint's degrees of freedom. For example, you can use a motor to drive
the rotation of an elbow. Motors have a target speed and a maximum force
or torque. The simulation will apply the force or torque required to
achieve the desired speed.

### joint spring
A joint spring has a stiffness and damping. In ReBox3d spring stiffness is
expressed in terms of Hertz or cycles per second. This lets you configure how
quickly a spring reacts regardless of the body masses. Joint springs also
have a damping ratio to let you specify how quickly the spring will come to
rest.

### world
A physics world is a collection of bodies, shapes, joints, and contacts
that interact together. ReBox3d supports the creation of multiple worlds which
are completely independent.

### solver
The physics world has a solver that is used to advance time and to
resolve contact and joint constraints. The ReBox3d solver is a high
performance sequential solver that operates in order N time, where N is
the number of constraints.

### continuous collision
The solver advances bodies in time using discrete time steps. Without
intervention this can lead to tunneling.
![Tunneling Effect](images/tunneling1.svg)

ReBox3d contains specialized algorithms to deal with tunneling. First, the
collision algorithms can interpolate the motion of two bodies to find
the first time of impact (TOI). Second, speculative collision is used to create
contact constraints between bodies before they touch.

### events

World simulation leads to the creation of events that are available at the end
of the time step:

- body movement events
- contact begin and end events
- sensor begin and end events
- contact hit events

These events allow your application to react to changes in the simulation.

## Modules

ReBox3d's primary purpose is to provide rigid body simulation. However,
there are math and collision features that may be useful apart from the
rigid body simulation. These are provided in the `include` directory. Anything
in the `include` directory is considered public, while everything in the `src`
directory is considered internal.

Public features are supported and you can get help with these on the Discord
server. Using internal code directly is not supported. However, feel free to
study the code and ask questions. I'm happy to share all the details of how
ReBox3d works internally.

## Units

ReBox3d works with floating point numbers and tolerances have to be used
to make ReBox3d perform well. These tolerances have been tuned to work
well with meters-kilogram-second (MKS) units. In particular, ReBox3d has
been tuned to work well with moving shapes between 0.1 and 10 meters. So
this means objects between soup cans and buses in size should work well.

Static shapes may be up to 50 meters long without trouble. If you have a
large world, you should split it up into multiple static bodies. This will
improve precision and simulation behavior.

> **Caution**:
> ReBox3d is tuned for MKS units. Keep the size of moving objects larger than 1cm.
> You'll need to use some scaling system when you render your environment and
> actors. Do not use non-metric units unless you understand the implications.

Another limitation to consider is overall world size. If your world units
become larger than 12 kilometers or so, then the lost precision can affect
stability.

> **Caution**:
> ReBox3d works best with world sizes less than 12 kilometers. If you are
> careful with your simulation tuning, this can be pushed up to around 24
> kilometers, which is much larger than most game worlds.

ReBox3d uses radians for angles. Orientation is stored as a quaternion
(`r3Quat`), so there is no concept of a body angle clamped to a range;
the full 3D rotation is tracked continuously.

> **Caution**:
> ReBox3d uses radians, not degrees.

## Changing the length units

Advanced users may change the length unit by calling `r3SetLengthUnitsPerMeter()`
at application startup. If you keep ReBox3d in a shared library, you will need
to call this if the shared library is reloaded.

It is harder to get support for using ReBox3d if you change the unit
system, because values are harder to communicate and may become non-intuitive.
One of the benefits of using MKS units for physics simulation is that you can
use real world values to get reasonable results.

## Ids and Definitions

Fast memory management plays a central role in the design of the ReBox3d
interface. When you create a world, body, shape or joint, you will receive
a handle called an *id*. These ids are opaque and are passed to various functions
to access the underlying data.

These ids provide some safety. If you use an id after it has been freed you will
usually get an assertion. All ids support 64k generations of safety. All ids
also have a corresponding function you can call to check if it is valid.

When you create a world, body, shape, or joint, you need to provide a definition structure.
These definitions contain all the information needed to build the ReBox3d object. By using
this approach I can prevent construction errors, keep the number of function parameters
small, provide sensible defaults, and reduce the number of accessors.

Here is an example of body creation:

```c
r3BodyDef bodyDef = r3DefaultBodyDef();
bodyDef.position = (r3Vec3){10.0f, 0.0f, 5.0f};
r3BodyId myBodyId = r3CreateBody(myWorldId, &bodyDef);
```

Notice the body definition is initialized by calling `r3DefaultBodyDef()`. This is needed
because C does not have constructors and zero initialization is generally not suitable for the
definitions used in ReBox3d.

Also notice that the body definition is a temporary object that is fully copied into the internal
body data structures. Definitions should usually be created on the stack as temporaries.

This is how a body is destroyed:

```c
r3DestroyBody(myBodyId);
myBodyId = r3_nullBodyId;
```

Notice that the body id is set to null using the constant `r3_nullBodyId`. You should treat
ids as opaque data, however you may zero initialize all ReBox3d ids and they will be considered
*null*.

Shapes are created in a similar way. For example, here is how a box shape is created:

```c
r3ShapeDef shapeDef = r3DefaultShapeDef();
shapeDef.baseMaterial.friction = 0.42f;
r3BoxHull boxHull = r3MakeBoxHull(0.5f, 0.25f, 0.5f);
r3ShapeId myShapeId = r3CreateHullShape(myBodyId, &shapeDef, &boxHull.base);
```

And the shape may be destroyed as follows:

```c
r3DestroyShape(myShapeId, true);
myShapeId = r3_nullShapeId;
```

For convenience, ReBox3d will destroy all shapes on a body when the body is destroyed. You don't need to store the shape id.

There are some macros to assist using ids in logical operations.

```c
bool isNull    = R3_IS_NULL(myBodyId);
bool isNonNull = R3_IS_NON_NULL(myJointId);
bool areEqual  = R3_ID_EQUALS(myShapeIdA, myShapeIdB);
```
