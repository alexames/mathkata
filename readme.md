# MathKata

MathKata is a C++ math library for games, focused on simplicity and efficiency.
It is a modernized fork of Google's archived
[MathFu](https://github.com/google/mathfu) library.

## Features

**Core types:**

- `Vector<T, D>` - N-dimensional vector (1D through 4D, with SIMD-optimized
  specializations for `float` vectors)
- `Matrix<T, Rows, Cols>` - N x M matrix (with SIMD-optimized 4x4 `float`
  specialization)
- `Quaternion<T>` - unit quaternion for 3D rotations

**Geometry types:**

- `Rect<T>` - 2D axis-aligned rectangle
- `AABB<T, D>` - N-dimensional axis-aligned bounding box
- `Sphere<T, D>` - N-dimensional bounding sphere
- `Capsule<T, D>` - N-dimensional capsule (line segment + radius)
- `Ray<T, D>`, `Line<T, D>`, `LineSegment<T, D>` - ray, line, and line segment
- `Plane<T>` - 3D plane (normal + distance)
- `Transform<T>` - position + rotation + scale transform
- `Frustum<T>` - view frustum (6 planes)
- `Triangle<T, D>` - triangle
- `OrientedBox<T>` - 3D box with a rotation

**Utilities:**

- Intersection tests between rays, spheres, boxes, capsules, triangles and
  planes
- GLSL and HLSL type aliases (`vec2`, `mat4`, `float4x4`, etc.)
- `constexpr` support for all functions that don't require square roots or
  transcendentals, also when SIMD is enabled

## Improvements over MathFu

- **C++20** - requires a C++20-capable compiler
- **constexpr** - most constructors, operators, and pure-arithmetic functions are
  `constexpr`
- **xsimd** - SIMD backend replaced from the unmaintained vectorial library to
  [xsimd](https://github.com/xtensor-stack/xsimd), a modern header-only SIMD
  abstraction library
- **Compact Quaternion** - quaternion storage changed from separate scalar +
  `Vector<T, 3>` to a single `Vector<T, 4>`
- **Geometry types** - added Rect, AABB, Sphere, Capsule, Ray, Line,
  LineSegment, Plane, Transform, Frustum, and intersection tests
- **vcpkg** - dependencies managed via vcpkg instead of git submodules

## Requirements

- C++20 compiler (MSVC 2022, GCC 11+, Clang 14+)
- CMake 3.14+
- [vcpkg](https://vcpkg.io/) (for xsimd and googletest dependencies)

## Building

```bash
# Clone
git clone https://github.com/alexames/mathkata.git
cd mathkata

# Configure (Visual Studio - recommended on Windows). VCPKG_ROOT is the
# directory of your copy of vcpkg; in PowerShell, write $env:VCPKG_ROOT.
cmake -G "Visual Studio 17 2022" -A x64 -B Build \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"

# Configure (Ninja - requires compiler in PATH)
cmake -G Ninja -B BuildNinja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"

# Build
cmake --build Build --config Release

# Run tests
cd Build && ctest --output-on-failure -C Release
```

### CMake options

| Option | Default | Description |
|--------|---------|-------------|
| `mathkata_enable_simd` | `ON` | Use SIMD implementations when available |
| `mathkata_build_benchmarks` | `ON`* | Build benchmarks |
| `mathkata_build_tests` | `ON`* | Build unit tests |
| `mathkata_install` | `ON`* | Generate install rules |

\* `OFF` when MathKata is included with `add_subdirectory()`.

### Using MathKata from CMake

```cmake
find_package(mathkata REQUIRED)  # or add_subdirectory(path/to/mathkata)
target_link_libraries(my_game PRIVATE mathkata::mathkata)
```

## SIMD support

When `mathkata_enable_simd` is enabled, MathKata uses
[xsimd](https://github.com/xtensor-stack/xsimd) to provide SIMD-optimized
implementations for `Vector<float, 3>`, `Vector<float, 4>`, and
`Matrix<float, 4, 4>`:

- **x86/x64**: SSE2
- **ARM**: NEON (GCC and Clang; Visual Studio builds for ARM64 use scalar code)

Non-SIMD fallbacks are used automatically when SIMD is disabled or for types
that don't have SIMD specializations (e.g. `double` vectors,
`Vector<float, 2>`).

## Usage

```cpp
#include "mathkata/vector.h"
#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"

using namespace mathkata;

// Vectors
Vector<float, 3> position(1.0f, 2.0f, 3.0f);
Vector<float, 3> direction = position.normalized();
float length = position.length();

// Matrices
Matrix<float, 4> view = Matrix<float, 4>::lookAt(
    Vector<float, 3>(0, 0, 0),   // target
    Vector<float, 3>(0, 0, 5),   // eye
    Vector<float, 3>(0, 1, 0));  // up

// Quaternions
Quaternion<float> rotation =
    Quaternion<float>::fromAngleAxis(0.5f, Vector<float, 3>(0, 1, 0));
Vector<float, 3> rotated = rotation.rotate(position);
```

Angles are in radians, except in `AffineTransform2D::rotate()`, which takes
degrees; `rotateRadians()` is the equivalent in radians.

## License

MathKata is licensed under the Apache License, Version 2.0.
See [LICENSE](LICENSE) for the full license text.

Originally developed by Google Inc. Forked and maintained by
[Alex Ames](https://github.com/alexames).
