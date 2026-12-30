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
#ifndef MATHKATA_AABB_H_
#define MATHKATA_AABB_H_

#include <limits>
#include <span>

#include "mathkata/matrix.h"
#include "mathkata/vector.h"

namespace mathkata {

/// @addtogroup mathkata_aabb
/// @{
/// @class AABB "mathkata/aabb.h"
/// @brief Axis-aligned bounding box of dimension N with scalar type T.
///
/// AABB stores two N-dimensional <b>Vector</b>s of type <b>T</b> representing
/// the minimum and maximum corners of an axis-aligned bounding box.
///
/// @tparam T type of AABB elements.
/// @tparam N number of dimensions (defaults to 3).
template <class T, int N = 3>
struct AABB {
  /// Minimum corner of the bounding box.
  Vector<T, N> min;
  /// Maximum corner of the bounding box.
  Vector<T, N> max;

 private:
  /// Selects the constructor that leaves the corners unassigned. Private,
  /// so uninitialized() is the only way to reach it.
  struct UninitializedTag {};

  /// @brief Create an AABB without assigning the corners.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr AABB(UninitializedTag tag)
      : min(Vector<T, N>::uninitialized()), max(Vector<T, N>::uninitialized()) {
    static_cast<void>(tag);
  }

 public:
  /// @brief Deleted; give the corners, or call uninitialized() to skip
  ///        assigning them on purpose.
  AABB() = delete;

  /// @brief Create an AABB without assigning the corners.
  ///
  /// Reading any of the corners before assigning it is undefined behavior.
  /// This is for code that fills every one of them immediately, where zeroing
  /// first would be a wasted store.
  ///
  /// @return An AABB with indeterminate corners.
  static constexpr AABB<T, N> uninitialized() {
    return AABB<T, N>(UninitializedTag{});
  }

  /// @brief Create an AABB from min and max corner vectors.
  ///
  /// @param min Minimum corner of the bounding box.
  /// @param max Maximum corner of the bounding box.
  constexpr AABB(const Vector<T, N>& min, const Vector<T, N>& max)
      : min(min), max(max) {}

  /// @brief Create an AABB from a center point and half-extents.
  ///
  /// @param center center point of the bounding box.
  /// @param extents Half-size vector from center to max corner.
  /// @param tag Unused tag parameter to disambiguate from min/max constructor.
  struct FromCenterExtentsTag {};
  constexpr AABB(const Vector<T, N>& center, const Vector<T, N>& extents,
                 FromCenterExtentsTag)
      : min(center - extents), max(center + extents) {}

  /// @brief Create an AABB from a center point and half-extents.
  ///
  /// Factory function alternative to tagged constructor.
  /// @param center center point of the bounding box.
  /// @param extents Half-size vector from center to max corner.
  /// @return A new AABB constructed from center and extents.
  static constexpr AABB<T, N> fromCenterExtents(const Vector<T, N>& center,
                                                const Vector<T, N>& extents) {
    return AABB<T, N>(center - extents, center + extents);
  }

  /// @brief Create an AABB that contains no points.
  ///
  /// Use it as the start value when growing a box with expand() or merge().
  static constexpr AABB<T, N> empty() {
    using Limits = std::numeric_limits<T>;
    if constexpr (Limits::has_infinity) {
      return AABB<T, N>(Vector<T, N>(Limits::infinity()),
                        Vector<T, N>(-Limits::infinity()));
    } else {
      return AABB<T, N>(Vector<T, N>(Limits::max()),
                        Vector<T, N>(Limits::lowest()));
    }
  }

  /// @brief Create the smallest AABB that contains every one of some points.
  ///
  /// @param points The points to contain.
  /// @return The bounding box, which is empty() if there are no points.
  static constexpr AABB<T, N> fromPoints(std::span<const Vector<T, N>> points) {
    AABB<T, N> result = empty();
    for (const Vector<T, N>& point : points) result.expand(point);
    return result;
  }

  /// @brief Calculate the center point of the bounding box.
  ///
  /// @return The center point as a Vector.
  constexpr Vector<T, N> center() const {
    return (min + max) / static_cast<T>(2);
  }

  /// @brief Calculate the half-size (extents) of the bounding box.
  ///
  /// @return The half-size vector from center to max corner.
  constexpr Vector<T, N> extents() const {
    return (max - min) / static_cast<T>(2);
  }

  /// @brief Calculate the full size of the bounding box.
  ///
  /// @return The size vector (max - min).
  constexpr Vector<T, N> size() const { return max - min; }

  /// @brief Test whether a point is contained within the AABB.
  ///
  /// The test is inclusive on all boundaries.
  /// @param point The point to test.
  /// @return true if the point is inside or on the boundary of the AABB.
  constexpr bool contains(const Vector<T, N>& point) const {
    for (int i = 0; i < N; ++i) {
      if (point[i] < min[i] || point[i] > max[i]) {
        return false;
      }
    }
    return true;
  }

  /// @brief Test whether another AABB is fully contained within this AABB.
  ///
  /// @param other The AABB to test.
  /// @return true if other is entirely inside or on the boundary of this AABB.
  constexpr bool contains(const AABB<T, N>& other) const {
    for (int i = 0; i < N; ++i) {
      if (other.min[i] < min[i] || other.max[i] > max[i]) {
        return false;
      }
    }
    return true;
  }

  /// @brief Test whether another AABB overlaps with this AABB.
  ///
  /// @param other The AABB to test for overlap.
  /// @return true if the two AABBs overlap (including touching boundaries).
  ///         An empty AABB never does.
  constexpr bool intersects(const AABB<T, N>& other) const {
    if (isEmpty() || other.isEmpty()) return false;
    for (int i = 0; i < N; ++i) {
      if (other.max[i] < min[i] || other.min[i] > max[i]) {
        return false;
      }
    }
    return true;
  }

  /// @brief Compute the intersection of this AABB with another.
  ///
  /// If the two AABBs do not overlap, isEmpty() is true for the result (min >
  /// max in one or more dimensions).
  /// @param other The AABB to intersect with.
  /// @return The intersection AABB.
  constexpr AABB<T, N> intersection(const AABB<T, N>& other) const {
    return AABB<T, N>(Vector<T, N>::max(min, other.min),
                      Vector<T, N>::min(max, other.max));
  }

  /// @brief Whether this AABB contains no points, because min > max.
  ///
  /// This is how intersection() reports that two AABBs do not overlap.
  constexpr bool isEmpty() const {
    for (int i = 0; i < N; ++i) {
      if (min[i] > max[i]) return true;
    }
    return false;
  }

  /// @brief Find the point of this AABB that is nearest to another point.
  ///
  /// @pre The AABB must not be empty.
  /// @param point The point to search from.
  /// @return The nearest point, which is @p point itself if it is inside.
  constexpr Vector<T, N> closestPoint(const Vector<T, N>& point) const {
    return clamp(point, min, max);
  }

  /// @brief Calculate the AABB of this box after a transformation.
  ///
  /// @param m Affine matrix to transform the box with.
  /// @return The smallest AABB that contains the transformed box. An empty box
  ///         is returned unchanged.
  constexpr AABB<T, N> transformed(const Matrix<T, 4>& m) const {
    static_assert(N == 3, "transformed() is only defined for 3D boxes.");
    if (isEmpty()) return *this;
    const Vector<T, 3> half = extents();
    const Vector<T, 3> new_center = m * center();
    const Vector<T, 3> new_half = abs(m.getColumn(0).xyz()) * half.x
                                  + abs(m.getColumn(1).xyz()) * half.y
                                  + abs(m.getColumn(2).xyz()) * half.z;
    return AABB<T, N>(new_center - new_half, new_center + new_half);
  }

  /// @brief Compute the bounding union of this AABB with another.
  ///
  /// @param other The AABB to union with.
  /// @return The smallest AABB that contains both this and other. An empty AABB
  ///         adds nothing to the other one.
  constexpr AABB<T, N> merge(const AABB<T, N>& other) const {
    if (isEmpty()) return other;
    if (other.isEmpty()) return *this;
    return AABB<T, N>(Vector<T, N>::min(min, other.min),
                      Vector<T, N>::max(max, other.max));
  }

  /// @brief expand this AABB to include a point.
  ///
  /// @param point The point to include. It becomes the whole box if this AABB
  ///        is empty.
  constexpr void expand(const Vector<T, N>& point) {
    expand(AABB<T, N>(point, point));
  }

  /// @brief expand this AABB to include another AABB.
  ///
  /// @param other The AABB to include.
  constexpr void expand(const AABB<T, N>& other) { *this = merge(other); }
};
/// @}

/// @brief Check if two AABBs are identical.
///
/// @param a First AABB to compare.
/// @param b Second AABB to compare.
/// @return true if both min and max corners are equal.
template <class T, int N>
constexpr bool operator==(const AABB<T, N>& a, const AABB<T, N>& b) {
  return (a.min == b.min && a.max == b.max);
}

/// @brief Check if two AABBs are <b>not</b> identical.
///
/// @param a First AABB to compare.
/// @param b Second AABB to compare.
/// @return true if the AABBs differ.
template <class T, int N>
constexpr bool operator!=(const AABB<T, N>& a, const AABB<T, N>& b) {
  return !(a == b);
}

}  // namespace mathkata

#endif  // MATHKATA_AABB_H_
