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
#ifndef MATHKATA_ORIENTED_BOX_H_
#define MATHKATA_ORIENTED_BOX_H_

#include <limits>

#include "mathkata/aabb.h"
#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"
#include "mathkata/transform.h"
#include "mathkata/vector.h"

/// @file mathkata/oriented_box.h
/// @brief OrientedBox class and functions.
/// @addtogroup mathkata_oriented_box
///
/// MathKata provides an OrientedBox class: a box with a rotation.

namespace mathkata {

/// @addtogroup mathkata_oriented_box
/// @{
/// @class OrientedBox "mathkata/oriented_box.h"
/// @brief 3-dimensional box that can be rotated.
///
/// @tparam T type of OrientedBox elements.
template <class T>
struct OrientedBox {
  /// Center of the box.
  Vector<T, 3> center;
  /// Half of the size along each of the box's own axes. Never negative.
  Vector<T, 3> extents;
  /// Rotation of the box's axes. Must be a unit quaternion.
  Quaternion<T> rotation;

 private:
  /// Selects the constructor that leaves the members unassigned. Private,
  /// so uninitialized() is the only way to reach it.
  struct UninitializedTag {};

  /// @brief Create a OrientedBox without assigning the members.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr OrientedBox(UninitializedTag tag)
      : center(Vector<T, 3>::uninitialized()),
        extents(Vector<T, 3>::uninitialized()),
        rotation(Quaternion<T>::uninitialized()) {
    static_cast<void>(tag);
  }

 public:
  /// @brief Deleted; give the members, or call uninitialized() to skip
  ///        assigning them on purpose.
  OrientedBox() = delete;

  /// @brief Create a OrientedBox without assigning the members.
  ///
  /// Reading any of the members before assigning it is undefined behavior.
  ///
  /// @return A OrientedBox with indeterminate members.
  static constexpr OrientedBox<T> uninitialized() {
    return OrientedBox<T>(UninitializedTag{});
  }

  /// @brief Create a box from its center, half size and rotation.
  constexpr OrientedBox(const Vector<T, 3>& center, const Vector<T, 3>& extents,
                        const Quaternion<T>& rotation)
      : center(center), extents(extents), rotation(rotation) {}

  /// @brief Create a box that matches an AABB.
  explicit constexpr OrientedBox(const AABB<T, 3>& box)
      : OrientedBox(box.center(), box.extents(),
                    Quaternion<T>(T(1), T(0), T(0), T(0))) {}

  /// @brief Create the box that an AABB becomes after a transformation.
  ///
  /// @param box The box to transform.
  /// @param transform The transformation. Its scale may be non-uniform.
  constexpr OrientedBox(const AABB<T, 3>& box, const Transform<T>& transform)
      : OrientedBox(
            transform.transformPoint(box.center()),
            abs(Vector<T, 3>::hadamardProduct(box.extents(), transform.scale)),
            transform.rotation) {}

  /// @brief Convert a point from world space to the box's own axes.
  ///
  /// @param point The point in world space.
  /// @return The point relative to the center, before rotation.
  constexpr Vector<T, 3> toLocal(const Vector<T, 3>& point) const {
    return rotation.inverse().rotate(point - center);
  }

  /// @brief Get the box as an AABB in the space that toLocal() converts to.
  constexpr AABB<T, 3> localBounds() const {
    return AABB<T, 3>(-extents, extents);
  }

  /// @brief Calculate the smallest AABB that contains this box.
  constexpr AABB<T, 3> bounds() const {
    const Matrix<T, 3> axes = rotation.toMatrix();
    const Vector<T, 3> half = abs(axes.getColumn(0)) * extents.x
                              + abs(axes.getColumn(1)) * extents.y
                              + abs(axes.getColumn(2)) * extents.z;
    return AABB<T, 3>(center - half, center + half);
  }

  /// @brief Find the point of the box that is nearest to another point.
  ///
  /// @param point The point to search from.
  /// @return The nearest point, which is @p point itself if it is inside.
  constexpr Vector<T, 3> closestPoint(const Vector<T, 3>& point) const {
    return center + rotation.rotate(localBounds().closestPoint(toLocal(point)));
  }

  /// @brief Check whether a point is inside or on the surface of the box.
  constexpr bool contains(const Vector<T, 3>& point) const {
    return localBounds().contains(toLocal(point));
  }

  /// @brief Check whether another box overlaps or touches this one.
  ///
  /// @param other The box to test.
  /// @return true if the boxes overlap. Rounding can make boxes that are only
  ///         just apart count as touching.
  constexpr bool intersects(const OrientedBox<T>& other) const {
    // Two convex shapes are apart if and only if some axis separates them. For
    // boxes only the face normals and the products of their edges can do so.
    const Matrix<T, 3> a = rotation.toMatrix();
    const Matrix<T, 3> b = other.rotation.toMatrix();
    const Vector<T, 3> offset = other.center - center;
    const auto separates = [&](const Vector<T, 3>& axis) {
      T reach = T(0);
      for (int i = 0; i < 3; ++i) {
        reach += absolute(dot(a.getColumn(i), axis)) * extents[i];
        reach += absolute(dot(b.getColumn(i), axis)) * other.extents[i];
      }
      // Parallel edges give an axis that is all rounding error; the margin
      // stops it from separating boxes that overlap.
      const T margin =
          T(16) * std::numeric_limits<T>::epsilon()
          * (sumOf(extents) + sumOf(other.extents) + sumOf(abs(offset)));
      return absolute(dot(offset, axis)) > reach + margin;
    };
    for (int i = 0; i < 3; ++i) {
      if (separates(a.getColumn(i)) || separates(b.getColumn(i))) return false;
      for (int j = 0; j < 3; ++j) {
        if (separates(cross(a.getColumn(i), b.getColumn(j)))) return false;
      }
    }
    return true;
  }

 private:
  /// @brief Absolute value, usable in constant expressions.
  static constexpr T absolute(T value) { return value < T(0) ? -value : value; }

  /// @brief Sum of the elements of a vector.
  static constexpr T sumOf(const Vector<T, 3>& v) { return v.x + v.y + v.z; }
};

/// @brief Check if two OrientedBox values are identical.
template <class T>
constexpr bool operator==(const OrientedBox<T>& lhs,
                          const OrientedBox<T>& rhs) {
  return lhs.center == rhs.center && lhs.extents == rhs.extents
         && lhs.rotation == rhs.rotation;
}

/// @brief Check if two OrientedBox values are <b>not</b> identical.
template <class T>
constexpr bool operator!=(const OrientedBox<T>& lhs,
                          const OrientedBox<T>& rhs) {
  return !(lhs == rhs);
}
/// @}

}  // namespace mathkata

#endif  // MATHKATA_ORIENTED_BOX_H_
