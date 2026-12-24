/*
 * Copyright 2026 Alexander Ames. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef MATHKATA_SPHERE_H_
#define MATHKATA_SPHERE_H_

#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <span>

#include "mathkata/vector.h"

/// @file mathkata/sphere.h Sphere
/// @brief Sphere/Circle class and functions.
/// @addtogroup mathkata_sphere

namespace mathkata {

/// @addtogroup mathkata_sphere
/// @{
/// @class Sphere "mathkata/sphere.h"
/// @brief Sphere (or Circle) of type T in N dimensions.
///
/// Sphere stores a center point as a <b>Vector<T, N></b> and a radius of type
/// <b>T</b>. When N=2, this represents a circle. When N=3, this represents a
/// sphere.
///
/// @tparam T type of Sphere elements.
/// @tparam N number of dimensions (2 for circle, 3 for sphere).
template <class T, int N>
struct Sphere {
  /// @brief The center of the sphere.
  Vector<T, N> center;
  /// @brief The radius of the sphere.
  T radius;

 private:
  /// Selects the constructor that leaves the members unassigned. Private,
  /// so uninitialized() is the only way to reach it.
  struct UninitializedTag {};

  /// @brief Create a Sphere without assigning the members.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr Sphere(UninitializedTag tag)
      : center(Vector<T, N>::uninitialized()) {
    static_cast<void>(tag);
  }

 public:
  /// @brief Deleted; give the members, or call uninitialized() to skip
  ///        assigning them on purpose.
  Sphere() = delete;

  /// @brief Create a Sphere without assigning the members.
  ///
  /// Reading any of the members before assigning it is undefined behavior.
  /// This is for code that fills every one of them immediately, where zeroing
  /// first would be a wasted store.
  ///
  /// @return A Sphere with indeterminate members.
  static constexpr Sphere<T, N> uninitialized() {
    return Sphere<T, N>(UninitializedTag{});
  }

  /// @brief Create a sphere from a center point and radius.
  ///
  /// @param center The center point of the sphere.
  /// @param radius The radius of the sphere.
  constexpr Sphere(const Vector<T, N>& center, T radius)
      : center(center), radius(radius) {}

  /// @brief Create a small sphere that contains every one of some points.
  ///
  /// This uses Ritter's method, which takes linear time. The radius is usually
  /// within a few percent of the smallest possible one.
  ///
  /// @pre There must be at least one point.
  /// @param points The points to contain.
  /// @return The bounding sphere.
  static inline Sphere<T, N> fromPoints(std::span<const Vector<T, N>> points) {
    assert(!points.empty());
    const auto farthest = [&points](const Vector<T, N>& from) {
      const Vector<T, N>* best = &points[0];
      for (const Vector<T, N>& point : points) {
        if (Vector<T, N>::distanceSquared(from, point)
            > Vector<T, N>::distanceSquared(from, *best)) {
          best = &point;
        }
      }
      return *best;
    };
    // Start with two points that are far apart, then grow the sphere just
    // enough for each point that is outside.
    const Vector<T, N> a = farthest(points[0]);
    const Vector<T, N> b = farthest(a);
    Sphere<T, N> result((a + b) / T(2), Vector<T, N>::distance(a, b) / T(2));
    for (const Vector<T, N>& point : points) {
      result = result.merge(Sphere<T, N>(point, T(0)));
    }
    // Fit the radius to the final center, rounding up so that contains() is
    // true for every point.
    const T radius_squared =
        Vector<T, N>::distanceSquared(result.center, farthest(result.center));
    result.radius = std::sqrt(radius_squared);
    while (result.radius * result.radius < radius_squared) {
      result.radius =
          std::nextafter(result.radius, std::numeric_limits<T>::infinity());
    }
    return result;
  }

  /// @brief Check whether a point is inside (or on the boundary of) the sphere.
  ///
  /// @param point The point to test.
  /// @return true if the point is inside the sphere, false otherwise.
  constexpr bool contains(const Vector<T, N>& point) const {
    return Vector<T, N>::distanceSquared(center, point) <= radius * radius;
  }

  /// @brief Check whether another sphere is fully contained within this sphere.
  ///
  /// @param other The sphere to test.
  /// @return true if the other sphere is fully inside this sphere, false
  ///     otherwise.
  inline bool contains(const Sphere<T, N>& other) const {
    T dist = Vector<T, N>::distance(center, other.center);
    return dist + other.radius <= radius;
  }

  /// @brief Check whether another sphere intersects (overlaps) this sphere.
  ///
  /// @param other The sphere to test for intersection.
  /// @return true if the spheres overlap, false otherwise.
  constexpr bool intersects(const Sphere<T, N>& other) const {
    T sum_radii = radius + other.radius;
    return Vector<T, N>::distanceSquared(center, other.center)
           <= sum_radii * sum_radii;
  }

  /// @brief Calculate the smallest sphere that contains this one and another.
  ///
  /// @param other The sphere to merge with.
  /// @return The bounding sphere of both.
  inline Sphere<T, N> merge(const Sphere<T, N>& other) const {
    if (contains(other)) return *this;
    if (other.contains(*this)) return other;
    const Vector<T, N> offset = other.center - center;
    const T distance = offset.length();
    const T merged_radius = (distance + radius + other.radius) / T(2);
    return Sphere<T, N>(center + offset * ((merged_radius - radius) / distance),
                        merged_radius);
  }

  /// @brief Calculate the area of a 2D circle (N=2).
  ///
  /// @return The area of the circle (pi * r^2).
  constexpr T area() const {
    static_assert(N == 2, "area() is only defined for 2D circles (N=2).");
    return std::numbers::pi_v<T> * radius * radius;
  }

  /// @brief Calculate the volume of a 3D sphere (N=3).
  ///
  /// @return The volume of the sphere (4/3 * pi * r^3).
  constexpr T volume() const {
    static_assert(N == 3, "volume() is only defined for 3D spheres (N=3).");
    return (static_cast<T>(4) / static_cast<T>(3)) * std::numbers::pi_v<T>
           * radius * radius * radius;
  }

  /// @brief Calculate the diameter of the sphere.
  ///
  /// @return The diameter (2 * radius).
  constexpr T diameter() const { return static_cast<T>(2) * radius; }
};
/// @}

/// @brief Check if two spheres are identical.
///
/// @param s1 Sphere to be tested.
/// @param s2 Other sphere to be tested.
template <class T, int N>
constexpr bool operator==(const Sphere<T, N>& s1, const Sphere<T, N>& s2) {
  return (s1.center == s2.center && s1.radius == s2.radius);
}

/// @brief Check if two spheres are <b>not</b> identical.
///
/// @param s1 Sphere to be tested.
/// @param s2 Other sphere to be tested.
template <class T, int N>
constexpr bool operator!=(const Sphere<T, N>& s1, const Sphere<T, N>& s2) {
  return !(s1 == s2);
}

}  // namespace mathkata

#endif  // MATHKATA_SPHERE_H_
