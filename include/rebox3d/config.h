// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

// ReBox3d compile-time options.
//
// Normally set by the CMake RBOX3D_* options. If you build ReBox3d without its
// CMake (dropping the sources into another project), set them here so the
// library and your code agree. Edit this file, or keep your settings elsewhere
// and point ReBox3d at them from your build:
//
//   #define RBOX3D_USER_CONFIG "my_rebox3d_config.h"
//
// A define passed on the compiler command line still wins over this file.

// Large world mode. Stores world positions in double precision. Affects ABI.
//#define RBOX3D_DOUBLE_PRECISION

// Build the scalar fallback instead of SSE2/NEON.
//#define RBOX3D_DISABLE_SIMD

// Enable internal validation in debug builds.
//#define RBOX3D_VALIDATE

// Decorate the public API with your own export macro instead of ReBox3d's
// rebox3d_EXPORTS/RBOX3D_DLL scheme, for example when compiling ReBox3d into another
// shared library. A single value cannot switch between dllexport and dllimport,
// so this suits embedding more than shipping ReBox3d as its own DLL.
//#define RBOX3D_EXPORT MYENGINE_API

// Enable assertions when NDEBUG is defined
// #define R3_ENABLE_ASSERT
