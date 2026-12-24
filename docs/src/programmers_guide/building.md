Building    {#mathkata_guide_building}
========

# Integration Options    {#mathkata_guide_building_options}

[MathKata][] is designed as a C++ header only library to simplify the process
of including the library in projects.  [MathKata] provides the following options
for using it in a project:

   * [Manually configure the compiler][] by simply include the appropriate
     headers into a project's source code.
   * Use the [CMake project][].

Before diving into using [MathKata][] in your project, we recommend you spend
some time building and running the unit tests for each platform you wish to
target by working through the following sections:

   * [Building for Android][]
   * [Building for Linux][]
   * [Building for OS X][]
   * [Building for Windows][]

# Manual Compiler Configuration   {#mathkata_guide_building_compiler_config}

The following directories need to be added to the include paths of a project
to build the default configuration:
   * `mathkata/include`
   * The include directory of [xsimd][], unless [SIMD][] is disabled.

The compiler has to support C++20. [SIMD][] is enabled when the compiler
targets SSE2 or NEON. 64-bit targets always do; 32-bit ones need a flag:

Architecture    | Compiler            | Flag
----------------|---------------------|------------
[x86][]         | GCC / Clang         | -msse2
[ARM][] 32-bit  | GCC / Clang         | -mfpu=neon
[x86][]         | Visual Studio       | /arch:SSE2

For example, to compile the following file `test.cpp`:

~~~{.cpp}
#include <stdio.h>
#include "mathkata/vector.h"

int main() {
  mathkata::Vector<float, 3> v1(1.0f, 2.0f, 3.0f), v2(3.0f, 2.5f, 0.5f);
  mathkata::Vector<float, 3> v3 = v1 + v2;
  printf("%.1f %.1f %.1f\n", v3.x, v3.y, v3.z);
  return 0;
}
~~~

requires the following command line:

~~~{.sh}
g++ -std=c++20 -Imathkata/include -Ixsimd/include test.cpp
~~~

In addition, [MathKata][] provides a set of build configuration options that
are controlled using preprocessor symbols described by [Build Configuration][].

# CMake    {#mathkata_guide_building_cmake}

[MathKata][] uses a [CMake][] project to build unit tests and benchmarks
for [Linux][], [OS X][] and [Windows][].

[CMake][] is used to generate a platform projects for each target platform:
  * [Makefiles][] ([Linux][] / [OS X][])
  * [Xcode][] projects ([OS X][])
  * [Visual Studio][] projects ([Windows][])

If you're not familiar with [CMake][], see the following sections to learn how
to build on each platform:

   * [Building for Linux][]
   * [Building for OS X][]
   * [Building for Windows][]

Projects that use [CMake][] link the `mathkata::mathkata` target, which brings
the include path, C++20, [xsimd][] and the [SIMD][] setting with it. With an
installed [MathKata][]:

~~~
find_package(mathkata REQUIRED)
target_link_libraries(mygame PRIVATE mathkata::mathkata)
~~~

or with a copy of the source, where the tests and benchmarks are off by default:

~~~
add_subdirectory(path/to/mathkata)
target_link_libraries(mygame PRIVATE mathkata::mathkata)
~~~

Set the option `mathkata_enable_simd` to `OFF` to disable [SIMD][]. Every part
of a program has to use the same setting.

A single target can use other options (see [Build Configuration][]) by calling
the `mathkata_configure_flags` function instead of linking, with the optional arguments
`enable_simd` and `force_padding`.  For example:

Function Call                               | Build Configuration
--------------------------------------------|----------------------------------
`mathkata_configure_flags(mygame)`            | Default, SIMD & padding enabled.
`mathkata_configure_flags(mygame TRUE FALSE)` | SIMD enabled & padding disabled.
`mathkata_configure_flags(mygame FALSE)`      | SIMD disabled.

See the function comment in the CMakeLists.txt file for more information.

<br>

  [Android]: http://www.android.com
  [ARM]: http://en.wikipedia.org/wiki/ARM_architecture
  [Build Configuration]: @ref mathkata_build_config
  [Building for Android]: @ref mathkata_guide_building_android
  [Building for Linux]: @ref mathkata_guide_building_linux
  [Building for OS X]: @ref mathkata_guide_building_osx
  [Building for Windows]: @ref mathkata_guide_building_windows
  [CMake project]: @ref mathkata_guide_building_cmake
  [CMake]: http://www.cmake.org/
  [Linux]: http://en.m.wikipedia.org/wiki/Linux
  [Makefiles]: http://www.gnu.org/software/make/
  [Manually configure the compiler]: @ref mathkata_guide_building_compiler_config
  [MathKata]: @ref mathkata_overview
  [OS X]: http://www.apple.com/osx/
  [SIMD]: http://en.wikipedia.org/wiki/SIMD
  [Visual Studio]: http://www.visualstudio.com/
  [Windows]: http://windows.microsoft.com/
  [Xcode]: http://developer.apple.com/xcode/
  [xsimd]: https://github.com/xtensor-stack/xsimd
  [x86]: http://en.wikipedia.org/wiki/X86
  [x86_64]: http://en.wikipedia.org/wiki/X86
