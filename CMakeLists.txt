# Copyright 2014 Google Inc. All rights reserved.
# Copyright 2026 Alexander Ames. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
cmake_minimum_required(VERSION 3.14)

# kVersion in utilities.h is the single source of the version number.
file(STRINGS ${CMAKE_CURRENT_LIST_DIR}/include/mathkata/utilities.h
  mathkata_version_line REGEX "kVersion = \"")
string(REGEX REPLACE ".*\"([0-9.]+)\".*" "\\1"
  mathkata_version "${mathkata_version_line}")

project(MathKata VERSION ${mathkata_version} LANGUAGES CXX)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

# Tests, benchmarks and install rules are for people working on MathKata, so
# they default to off when it is included with add_subdirectory().
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(mathkata_is_top_level ON)
else()
  set(mathkata_is_top_level OFF)
endif()

# Options that control the build configuration.
# To configure MathKata flags per build target, see the
# mathkata_configure_flags() function.
option(mathkata_enable_simd "Use SIMD implementations when available." ON)
option(mathkata_build_benchmarks "Build MathKata benchmarks."
  ${mathkata_is_top_level})
option(mathkata_build_tests "Build MathKata unit tests."
  ${mathkata_is_top_level})
option(mathkata_install "Generate install rules for MathKata."
  ${mathkata_is_top_level})

# Compiler flags that turn on the instruction set the SIMD code needs. 64-bit
# x86 and ARM always have SSE2 and NEON, and compilers for them may reject the
# 32-bit options, so only 32-bit targets need a flag.
set(mathkata_simd_flags "")
if(CMAKE_SIZEOF_VOID_P EQUAL 4)
  if(MSVC)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86|X86|AMD64|i[3-6]86)")
      set(mathkata_simd_flags /arch:SSE2)
    endif()
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86|AMD64|i[3-6]86)")
    set(mathkata_simd_flags -msse2)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(arm|ARM)")
    set(mathkata_simd_flags -mfpu=neon)
  endif()
endif()
# Store these in the cache so that they're globally accessible from
# mathkata_configure_flags().
set(mathkata_simd_flags ${mathkata_simd_flags}
  CACHE INTERNAL "Flags required by the mathkata SIMD code")
set(mathkata_dir ${CMAKE_CURRENT_LIST_DIR} CACHE INTERNAL "mathkata directory")

# The library. Link mathkata::mathkata to get the include path, C++20, xsimd
# and the SIMD setting; the same name works after find_package(mathkata).
add_library(mathkata INTERFACE)
add_library(mathkata::mathkata ALIAS mathkata)
target_compile_features(mathkata INTERFACE cxx_std_20)
target_include_directories(mathkata INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(mathkata_enable_simd)
  find_package(xsimd REQUIRED)
  target_link_libraries(mathkata INTERFACE xsimd)
  target_compile_options(mathkata INTERFACE ${mathkata_simd_flags})
else()
  target_compile_definitions(mathkata INTERFACE
    MATHKATA_COMPILE_WITHOUT_SIMD_SUPPORT)
endif()

if(mathkata_install)
  set(mathkata_config_dir ${CMAKE_INSTALL_LIBDIR}/cmake/mathkata)
  install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(TARGETS mathkata EXPORT mathkataTargets)
  install(EXPORT mathkataTargets
    NAMESPACE mathkata::
    DESTINATION ${mathkata_config_dir})
  configure_package_config_file(cmake/mathkataConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mathkataConfig.cmake
    INSTALL_DESTINATION ${mathkata_config_dir})
  # Header-only, so one install serves every architecture.
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/mathkataConfigVersion.cmake
    COMPATIBILITY SameMajorVersion
    ARCH_INDEPENDENT)
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/mathkataConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/mathkataConfigVersion.cmake
    DESTINATION ${mathkata_config_dir})
endif()

# Set build options for ${target} that are required to build with MathKata.
# Prefer linking mathkata::mathkata; this is for targets that need a
# configuration other than the default, such as the unit test variants.
# This takes the optional arguments "enable_simd force_padding".
#
# If enable_simd is specified it configures whether the project should be
# built with SIMD optimized functions.  If force_padding is specified and
# SIMD is enabled, some data structures are padded to work more efficiently
# with SIMD instructions.
#
# If enable_simd is not specified, the mathkata_enable_simd option is used.
# If force_padding isn't specified padding is enabled based upon the
# best general configuration for the target architecture.
function(mathkata_configure_flags target)
  set(enable_simd ${mathkata_enable_simd})

  # Require C++20 for concepts and std::numbers.
  target_compile_features(${target} PRIVATE cxx_std_20)

  # Add required includes to the target.
  target_include_directories(${target}
    PRIVATE ${mathkata_dir}/include)

  # Parse optional arguments.
  set(additional_args ${ARGN})
  list(LENGTH additional_args num_additional_args)
  if(${num_additional_args} GREATER 0)
    list(GET additional_args 0 enable_simd)
  endif()
  if(${num_additional_args} GREATER 1)
    list(GET additional_args 1 force_padding)
  endif()

  # If the SIMD build option is enabled.
  if(enable_simd)
    # Add xsimd headers (SIMD abstraction layer).
    find_package(xsimd REQUIRED)
    target_link_libraries(${target} PRIVATE xsimd)
    target_compile_options(${target} PRIVATE ${mathkata_simd_flags})
    # Conditionally enable padding.
    if(DEFINED force_padding)
      if(force_padding)
        target_compile_definitions(${target} PRIVATE
          MATHKATA_COMPILE_FORCE_PADDING=1)
      else()
        target_compile_definitions(${target} PRIVATE
          MATHKATA_COMPILE_FORCE_PADDING=0)
      endif()
    endif()
  else()
    target_compile_definitions(${target} PRIVATE
      MATHKATA_COMPILE_WITHOUT_SIMD_SUPPORT)
  endif()
endfunction()

# Enable a high warning level for the target.
function(mathkata_enable_warnings target)
  if(MSVC)
    # C4127: conditional expression is constant
    # C4577: 'noexcept' used with no exception handling mode specified.
    target_compile_options(${target} PRIVATE /W4 /WX /wd4127 /wd4577)
  elseif(CMAKE_COMPILER_IS_GNUCC OR CMAKE_COMPILER_IS_GNUCXX OR
      CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror
      -Wno-long-long -Wno-variadic-macros)
  endif()
endfunction()

file(GLOB_RECURSE MATHKATA_HEADERS ${CMAKE_CURRENT_LIST_DIR}/include/mathkata/*.h)

if(mathkata_build_benchmarks)
  add_subdirectory(benchmarks)
endif()
if(mathkata_build_tests)
  enable_testing()
  add_subdirectory(unit_tests)
endif()
