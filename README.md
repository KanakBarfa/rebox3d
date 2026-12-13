# ReBox3d

ReBox3d is a 3D physics engine for games, forked from [Box3D](https://github.com/erincatto/box3d).

ReBox3d includes classical rigid-body physics, opt-in special-relativistic rigid-body mechanics, and an opt-in 3D causal solver for elastic bodies. The [roadmap](roadmap.md) tracks supported features and the Stage 7 release work.

## Features

### Collision

- Continuous collision detection
- Contact events
- Convex hulls, capsules, spheres, triangle meshes, and height fields
- Multiple shapes per body
- Collision filtering
- Ray casts, shape casts, and overlap queries
- Sensor system
- Character mover

### Physics

- Robust _Soft Step_ rigid body solver
- Continuous physics for fast translations and rotations
- Island based sleep
- Revolute, prismatic, distance, motor, weld, and wheel joints
- Joint limits, motors, springs, and friction
- Joint and contact forces
- Body movement events and sleep notification

### Relativity

Special relativity is opt-in and under active development.

- Lab-frame four-momentum integration with a speed-of-light limit
- Proper-time clocks and Lorentz-contracted rest-shape rendering
- Null-ray pulse propagation with relativistic Doppler
- Clock and radio rendezvous sample
- Swept elastic and inelastic impacts between isolated smooth convex bodies
- Invariant mass from stored heat and a versioned per-step energy–momentum audit
- Contracted ray casts, shape casts, and overlap queries for moving convex shapes and runtime compounds
- Spin-aware persistent contacts with multipoint hull manifolds and contact-frame sliding friction
- Connected elastic swept impacts and reflection from smooth static and kinematic surfaces
- Contracted sensor overlaps and sweeps, including relative motion, and character mover queries
- Proper-time spin, including Thomas precession, and scalar relativistic joint constraints
- Strict SR mode that reports and skips unsupported solver responses, and compatibility mode that reports classical fallbacks

The [simulation guide](docs/simulation.md#special-relativity) describes the rigid-body model and supported configurations.

### Causal elastic scenes

The opt-in 3D causal solver supports independently oriented, near-relaxed elastic cuboids, shallow frictionless contact and sliding, and local normal attachments. Loads travel through the material at finite speed. The solver checks that contact and material updates stay within their numerical light cones. See the [causal scene guide](docs/simulation.md#causal-scenes-with-independently-oriented-bodies).

### System

- Data-oriented design
- Written in portable C17
- Extensive multithreading and SIMD
- Optimized for large piles of bodies
- Cross platform determinism
- Recording and replay for classical worlds. SR recording and replay validation is part of [Stage 7](roadmap.md#stage-7--sr-release-and-default-transition).

### Samples

- Uses sokol to run with D3D11 on Windows, Metal on macOS, and OpenGL 4.5 on Linux.
- Graphical user interface with imgui.
- Many samples to demonstrate features and performance.
- Under **Relativity**, **Relativistic Gauntlet** compares classical and SR physics side by side. **Relativistic Gauntlet (Observer)** also renders bodies at the time their light was emitted.

## Building all platforms

- Install [CMake](https://cmake.org/)
- Install [git](https://git-scm.com/)
- Ensure these run from the command line

## Building with CMake presets (recommended)

This uses the presets in `CMakePresets.json`.

- Windows: `cmake --preset windows` then `cmake --build --preset windows-release`
- Linux: `cmake --preset linux-release` then `cmake --build --preset linux-release`
- macOS: `cmake --preset macos` then `cmake --build --preset macos-release`
- Windows MinGW: `cmake --preset mingw-release` then `cmake --build --preset mingw-release`

Run the samples app (must be in the ReBox3d directory).

- Windows: `.\build\bin\Release\samples.exe`
- Linux: `./build/bin/samples`
- macOS: `./build/bin/Release/samples`

## Building for Visual Studio

- Install [Visual Studio](https://visualstudio.microsoft.com/)
- Run `build_vs2026.bat`
- Open and build `build/rebox3d.slnx`

## Building for Linux

- Run `build.sh` from a bash shell
- Results are in the build sub-folder

## Building for Xcode

- mkdir build
- cd build
- cmake -G Xcode ..
- Open `rebox3d.xcodeproj`
- Select the samples scheme
- Build and run the samples

## Building for Web

- [Emscripten SDK](https://emscripten.org/docs/getting_started/downloads.html)
- `emcmake cmake -B build -DRBOX3D_SAMPLES=OFF`
- `cmake --build build`

ReBox3d uses SSE2 with WebAssembly. Define `RBOX3D_DISABLE_SIMD` to disable SSE2.

## Building and installing

- mkdir build
- cd build
- cmake ..
- cmake --build . --config Release
- cmake --install . (might need sudo)

## Using ReBox3d in your project

The core library has no dependencies beyond the C runtime (and `libm` on Unix). Linking it
gives you the `rebox3d::rebox3d` target.

For a vendored copy or git submodule, point `add_subdirectory` at it:

```cmake
add_subdirectory(extern/rebox3d)

target_link_libraries(my_app PRIVATE rebox3d::rebox3d)
```

To use a copy installed with `cmake --install`, find the package:

```cmake
find_package(rebox3d 0.1 REQUIRED)

target_link_libraries(my_app PRIVATE rebox3d::rebox3d)
```

See [`docs/hello.md`](docs/hello.md) for a minimal first program.

## Compatibility

The ReBox3d library and samples build and run on Windows, Linux, and Mac.

You will need a compiler that supports C17 to build the ReBox3d library.

You will need a compiler that supports C++20 to build the samples.

ReBox3d uses SSE2, AVX2, and Neon (AArch64) SIMD math to improve performance. This can be disabled by
defining `RBOX3D_DISABLE_SIMD`. SSE2 is automatically used as a fallback when the CPU doesn't support
AVX2.

## Documentation

The user manual lives in [`docs/`](docs/) and is built with Doxygen. Enable the `RBOX3D_DOCS` CMake option and build the `doc` target.

## Contributing

File issues and changes in the [project repository](https://github.com/KanakBarfa/rebox3d). Upstream Box3D is at [erincatto/box3d](https://github.com/erincatto/box3d).

## License

ReBox3d is a fork of Box3D by Erin Catto and uses the [MIT license](https://en.wikipedia.org/wiki/MIT_License).

## Sponsorship

Support upstream Box3D development through [GitHub Sponsors](https://github.com/sponsors/erincatto).

## LLM Usage

This fork is developed with LLM assistance, including implementation, tests, samples, and
documentation. All changes are reviewed and owned by the maintainer.
