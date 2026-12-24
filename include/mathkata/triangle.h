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
#ifndef MATHKATA_TRIANGLE_H_
#define MATHKATA_TRIANGLE_H_

#include <cmath>

#include "mathkata/vector.h"

/// @file mathkata/triangle.h
/// @brief Triangle class and functions.
/// @addtogroup mathkata_triangle
///
/// MathKata provides a Triangle class defined by three corners.

namespace mathkata {

/// @addtogroup mathkata_triangle
/// @{
/// @class Triangle "mathkata/triangle.h"
/// @brief Triangle of type T in N dimensions.
///
/// @tparam T type of Triangle elements.
/// @tparam N number of dimensions.
template <class T, int N>
struct Triangle {
  Vector<T, N> a;
  Vector<T, N> b;
  Vector<T, N> c;

 private:
  /// Selects the constructor that leaves the members unassigned. Private,
  /// so uninitialized() is the only way to reach it.
  struct UninitializedTag {};

  /// @brief Create a Triangle without assigning the members.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr Triangle(UninitializedTag tag)
      : a(Vector<T, N>::uninitialized()),
        b(Vector<T, N>::uninitialized()),
        c(Vector<T, N>::uninitialized()) {
    static_cast<void>(tag);
  }

 public:
  /// @brief Deleted; give the members, or call uninitialized() to skip
  ///        assigning them on purpose.
  Triangle() = delete;

  /// @brief Create a Triangle without assigning the members.
  ///
  /// Reading any of the members before assigning it is undefined behavior.
  ///
  /// @return A Triangle with indeterminate members.
  static constexpr Triangle<T, N> uninitialized() {
    return Triangle<T, N>(UninitializedTag{});
  }

  /// @brief Create a triangle from its corners.
  constexpr Triangle(const Vector<T, N>& a, const Vector<T, N>& b,
                     const Vector<T, N>& c)
      : a(a), b(b), c(c) {}

  /// @brief Calculate the average of the corners.
  constexpr Vector<T, N> center() const {
    return (a + b + c) / static_cast<T>(3);
  }

  /// @brief Calculate the area.
  inline T area() const {
    const Vector<T, N> ab = b - a;
    const Vector<T, N> ac = c - a;
    const T d = dot(ab, ac);
    const T squared = ab.lengthSquared() * ac.lengthSquared() - d * d;
    return squared > T(0) ? std::sqrt(squared) / T(2) : T(0);
  }

  /// @brief Calculate the direction the triangle faces.
  ///
  /// It points at a viewer who sees the corners in counter-clockwise order.
  ///
  /// @pre The corners must not be on one line.
  /// @return Normal with a length of 1.
  inline Vector<T, N> normal() const {
    static_assert(N == 3, "normal() is only defined for 3D triangles.");
    return cross(b - a, c - a).normalized();
  }

  /// @brief Calculate how much each corner contributes to a point.
  ///
  /// @pre The corners must not be on one line.
  /// @param point A point on the plane of the triangle. Other points are
  ///        projected onto it.
  /// @return Weights of a, b and c, which add up to 1. The point is inside the
  ///         triangle when none of them is negative.
  constexpr Vector<T, 3> barycentric(const Vector<T, N>& point) const {
    const Vector<T, N> ab = b - a;
    const Vector<T, N> ac = c - a;
    const Vector<T, N> ap = point - a;
    const T ab_ab = dot(ab, ab);
    const T ab_ac = dot(ab, ac);
    const T ac_ac = dot(ac, ac);
    const T ap_ab = dot(ap, ab);
    const T ap_ac = dot(ap, ac);
    const T denominator = ab_ab * ac_ac - ab_ac * ab_ac;
    const T v = (ac_ac * ap_ab - ab_ac * ap_ac) / denominator;
    const T w = (ab_ab * ap_ac - ab_ac * ap_ab) / denominator;
    return Vector<T, 3>(T(1) - v - w, v, w);
  }

  /// @brief Find the point of the triangle that is nearest to another point.
  ///
  /// @param point The point to search from.
  /// @return The nearest point on the triangle.
  constexpr Vector<T, N> closestPoint(const Vector<T, N>& point) const {
    // Check which corner, edge or face region the point is in. See Ericson,
    // Real-Time Collision Detection, section 5.1.5.
    const Vector<T, N> ab = b - a;
    const Vector<T, N> ac = c - a;
    const Vector<T, N> ap = point - a;
    const T d1 = dot(ab, ap);
    const T d2 = dot(ac, ap);
    if (d1 <= T(0) && d2 <= T(0)) return a;

    const Vector<T, N> bp = point - b;
    const T d3 = dot(ab, bp);
    const T d4 = dot(ac, bp);
    if (d3 >= T(0) && d4 <= d3) return b;

    const Vector<T, N> cp = point - c;
    const T d5 = dot(ab, cp);
    const T d6 = dot(ac, cp);
    if (d6 >= T(0) && d5 <= d6) return c;

    const T vc = d1 * d4 - d3 * d2;
    if (vc <= T(0) && d1 >= T(0) && d3 <= T(0)) {
      return a + ab * (d1 / (d1 - d3));
    }
    const T vb = d5 * d2 - d1 * d6;
    if (vb <= T(0) && d2 >= T(0) && d6 <= T(0)) {
      return a + ac * (d2 / (d2 - d6));
    }
    const T va = d3 * d6 - d5 * d4;
    if (va <= T(0) && d4 >= d3 && d5 >= d6) {
      return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    const T sum = va + vb + vc;
    return a + ab * (vb / sum) + ac * (vc / sum);
  }
};

/// @brief Check if two Triangle values are identical.
template <class T, int N>
constexpr bool operator==(const Triangle<T, N>& lhs,
                          const Triangle<T, N>& rhs) {
  return lhs.a == rhs.a && lhs.b == rhs.b && lhs.c == rhs.c;
}

/// @brief Check if two Triangle values are <b>not</b> identical.
template <class T, int N>
constexpr bool operator!=(const Triangle<T, N>& lhs,
                          const Triangle<T, N>& rhs) {
  return !(lhs == rhs);
}
/// @}

}  // namespace mathkata

#endif  // MATHKATA_TRIANGLE_H_
