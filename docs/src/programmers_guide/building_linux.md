Building for Linux    {#mathkata_guide_building_linux}
==================

# Version Requirements    {#mathkata_guide_building_linux_version}

Following are the minimum required versions of tools and libraries you
need to build [MathKata][] for Linux:

   * [CMake][]: 3.14
   * GCC 11 or Clang 14, for C++20

# Prerequisites    {#mathkata_guide_building_linux_prerequisites}

Prior to building, install the following components using the [Linux][]
distribution's package manager:

   * [CMake][].  You can also manually install packages from
     [cmake.org](http://cmake.org).

For example, on [Ubuntu][]:

~~~{.sh}
    sudo apt-get install cmake g++
~~~

The [xsimd][] and [GoogleTest][] libraries come from [vcpkg][], which reads
`vcpkg.json` and installs them while configuring. The commands below assume that
`VCPKG_ROOT` is the directory of your copy of [vcpkg][].

# Building    {#mathkata_guide_building_linux_building}

   * Open a command line window.
   * Go to the [MathKata][] project directory.
   * Generate [Makefiles][] from the [CMake][] project.
   * Execute `make` to build the unit tests and benchmarks.

For example:

~~~{.sh}
    cd mathkata
    cmake -G'Unix Makefiles' \
        -DCMAKE_TOOLCHAIN_FILE=$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake .
    make
~~~

To perform a debug build:

~~~{.sh}
    cd mathkata
    cmake -G'Unix Makefiles' -DCMAKE_BUILD_TYPE=Debug \
        -DCMAKE_TOOLCHAIN_FILE=$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake .
    make
~~~

Build targets can be configured using options exposed in
`mathkata/CMakeLists.txt` by using [CMake]'s `-D` option.
Build configuration set using the `-D` option is sticky across subsequent
builds.

For example, if a build is performed using:

~~~{.sh}
    cd mathkata
    cmake -G"Unix Makefiles" -DCMAKE_BUILD_TYPE=Debug .
    make
~~~

to switch to a release build CMAKE_BUILD_TYPE must be explicitly specified:

~~~{.sh}
    cd mathkata
    cmake -G"Unix Makefiles" -DCMAKE_BUILD_TYPE=Release .
    make
~~~

# Running Applications    {#mathkata_guide_building_linux_running}

Each benchmark binaries are located in the `benchmarks/` directory and
unit test binaries are located in the `unit_tests/` directory.

To run all benchmarks:

   * Open a command line window.
   * Go to the [MathKata][] project directory.
   * Run each benchmark binary in the `benchmarks/` directory.

For example:

~~~{.sh}
    cd mathkata
    for binary in ./benchmarks/*_benchmarks; do ${binary}; done
~~~

To run all unit tests:

   * Open a command line window.
   * Go to the [MathKata][] project directory.
   * Run each unit test binary in the `unit_tests/` directory.

For example:

~~~{.sh}
    cd mathkata
    for binary in ./unit_tests/*_tests; do ${binary}; done
~~~

<br>

  [CMake]: http://www.cmake.org/
  [Linux]: http://en.wikipedia.org/wiki/Linux
  [Makefiles]: http://www.gnu.org/software/make/
  [MathKata]: @ref mathkata_overview
  [GoogleTest]: https://github.com/google/googletest
  [Ubuntu]: http://www.ubuntu.com
  [vcpkg]: https://vcpkg.io/
  [xsimd]: https://github.com/xtensor-stack/xsimd
