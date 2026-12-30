# A separate project that uses an installed MathKata, to test the package.
# Set MATHKATA_SOURCE_DIR to test add_subdirectory() instead.
cmake_minimum_required(VERSION 3.14)
project(MathKataPackageTest LANGUAGES CXX)

if(MATHKATA_SOURCE_DIR)
  add_subdirectory(${MATHKATA_SOURCE_DIR} mathkata)
  if(TARGET vector_tests)
    message(FATAL_ERROR "Unit tests must be off for subprojects.")
  endif()
else()
  find_package(mathkata 5 REQUIRED)
endif()

add_executable(package_test package_test.cpp)
target_link_libraries(package_test PRIVATE mathkata::mathkata)
