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
#ifndef MATHKATA_TRANSFORM_H_
#define MATHKATA_TRANSFORM_H_

#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"
#include "mathkata/vector.h"

/// @file mathkata/transform.h Transform
/// @brief Transform class and functions.
/// @addtogroup mathkata_transform

namespace mathkata {

/// @addtogroup mathkata_transform
/// @{
/// @class Transform "mathkata/transform.h"
/// @brief Represents a 3D rigid body Transform as position, rotation
/// (quaternion), and scale.
///
/// Transform stores a position (Vector<T, 3>), rotation (Quaternion<T>),
/// and scale (Vector<T, 3>) and provides operations for composing,
/// inverting, and converting to a 4x4 matrix.
///
/// @tparam T type of Transform elements.
template <class T>
struct Transform {
  /// @brief Position component.
  Vector<T, 3> position;

  /// @brief Rotation component (unit quaternion).
  Quaternion<T> rotation;

  /// @brief Scale component.
  Vector<T, 3> scale;

  /// @brief Create an identity transform.
  ///
  /// Position is zero, rotation is identity, scale is one.
  constexpr Transform()
      : position(T(0), T(0), T(0)),
        rotation(T(1), T(0), T(0), T(0)),
        scale(T(1), T(1), T(1)) {}

  /// @brief Create a transform from position, rotation, and scale.
  ///
  /// @param position Position vector.
  /// @param rotation Rotation quaternion.
  /// @param scale Scale vector.
  constexpr Transform(const Vector<T, 3>& position,
                      const Quaternion<T>& rotation, const Vector<T, 3>& scale)
      : position(position), rotation(rotation), scale(scale) {}

  /// @brief Create a transform from position only.
  ///
  /// Rotation is identity and scale is one.
  ///
  /// @param position Position vector.
  explicit constexpr Transform(const Vector<T, 3>& position)
      : position(position),
        rotation(T(1), T(0), T(0), T(0)),
        scale(T(1), T(1), T(1)) {}

  /// @brief Create a transform from position and rotation.
  ///
  /// Scale is one.
  ///
  /// @param position Position vector.
  /// @param rotation Rotation quaternion.
  constexpr Transform(const Vector<T, 3>& position,
                      const Quaternion<T>& rotation)
      : position(position), rotation(rotation), scale(T(1), T(1), T(1)) {}

  /// @brief Convert this transform to a 4x4 matrix.
  ///
  /// The matrix is constructed in TRS order (scale, then rotate, then
  /// translate), which is the standard convention for 3D transforms.
  ///
  /// @return 4x4 transformation matrix.
  constexpr Matrix<T, 4> toMatrix() const {
    return Matrix<T, 4>::transform(position, rotation.toMatrix(), scale);
  }

  /// @brief Apply the full transform to a point.
  ///
  /// The point is first scaled, then rotated, then translated.
  ///
  /// @param point The point to transform.
  /// @return The transformed point.
  constexpr Vector<T, 3> transformPoint(const Vector<T, 3>& point) const {
    return rotation.rotate(Vector<T, 3>(point.x * scale.x, point.y * scale.y,
                                        point.z * scale.z))
           + position;
  }

  /// @brief Apply rotation and scale to a direction vector.
  ///
  /// Translation is not applied.
  ///
  /// @param direction The direction vector to transform.
  /// @return The transformed direction.
  constexpr Vector<T, 3> transformDirection(
      const Vector<T, 3>& direction) const {
    return rotation.rotate(Vector<T, 3>(
        direction.x * scale.x, direction.y * scale.y, direction.z * scale.z));
  }

  /// @brief Compute the inverse of this transform.
  ///
  /// For uniform scale the inverse satisfies:
  /// <code>t.inverse().transformPoint(t.transformPoint(v)) == v</code>
  ///
  /// @warning With non-uniform scale and a rotation that is not a multiple of
  /// 180 degrees about a coordinate axis, the true inverse contains shear,
  /// which a position, rotation and scale cannot represent. The result is then
  /// wrong by an amount that grows with the difference between the scale
  /// factors. Use inverseTransformPoint(), inverseTransformDirection() or
  /// toInverseMatrix(), which are exact for every transform.
  ///
  /// @return The inverse transform.
  constexpr Transform<T> inverse() const {
    Quaternion<T> inv_rotation = rotation.inverse();
    Vector<T, 3> inv_scale(T(1) / scale.x, T(1) / scale.y, T(1) / scale.z);
    // The inverse of T*R*S applied to a point:
    //   forward:  r * (s .* v) + p
    //   inverse:  (1/s) .* (r^{-1} * (v - p))
    //
    // In TRS form with r' = r^{-1} and s' = 1/s:
    //   r' * (s' .* v) + p'
    //
    // Position: p' = r' * (s' .* (-p)) = r^{-1} * ((1/s) .* (-p))
    Vector<T, 3> neg_p(-position.x, -position.y, -position.z);
    Vector<T, 3> scaled_neg_p(neg_p.x * inv_scale.x, neg_p.y * inv_scale.y,
                              neg_p.z * inv_scale.z);
    Vector<T, 3> inv_position = inv_rotation.rotate(scaled_neg_p);
    return Transform<T>(inv_position, inv_rotation, inv_scale);
  }

  /// @brief Transform a surface normal.
  ///
  /// Unlike transformDirection(), this keeps the normal perpendicular to the
  /// surface when the scale is not uniform.
  ///
  /// @pre Every scale component must be non-zero.
  /// @param normal The normal to transform.
  /// @return The transformed normal, with a length of 1.
  inline Vector<T, 3> transformNormal(const Vector<T, 3>& normal) const {
    return rotation.rotate(Vector<T, 3>::hadamardDivide(normal, scale))
        .normalized();
  }

  /// @brief Split a matrix into position, rotation and scale.
  ///
  /// This undoes toMatrix(). A matrix that mirrors gets a negative x scale. Any
  /// shear or projection in the matrix cannot be represented and is dropped.
  ///
  /// @param m Matrix to split.
  /// @param result Receives the transform. Not written on failure.
  /// @return false if a scale is zero, which leaves the rotation unknown.
  static inline bool fromMatrix(const Matrix<T, 4>& m, Transform<T>* result) {
    const Vector<T, 3> x = m.getColumn(0).xyz();
    const Vector<T, 3> y = m.getColumn(1).xyz();
    const Vector<T, 3> z = m.getColumn(2).xyz();
    Vector<T, 3> scale(x.length(), y.length(), z.length());
    if (scale.x == T(0) || scale.y == T(0) || scale.z == T(0)) {
      return false;
    }
    if (dot(cross(x, y), z) < T(0)) {
      scale.x = -scale.x;
    }
    // Gram-Schmidt removes any shear, which fromMatrix() cannot handle.
    const Vector<T, 3> axis_x = x / scale.x;
    const Vector<T, 3> axis_y =
        normalizedOr(y - axis_x * dot(axis_x, y), Vector<T, 3>(0, 0, 0));
    if (axis_y == Vector<T, 3>(0, 0, 0)) {
      return false;
    }
    const Vector<T, 3> axis_z = cross(axis_x, axis_y);
    result->position = m.getColumn(3).xyz();
    result->rotation =
        Quaternion<T>::fromMatrix(Matrix<T, 3>(axis_x.x, axis_x.y, axis_x.z,
                                               axis_y.x, axis_y.y, axis_y.z,
                                               axis_z.x, axis_z.y, axis_z.z))
            .normalized();
    result->scale = scale;
    return true;
  }

  /// @brief Undo transformPoint().
  ///
  /// This is exact for non-uniform scale, unlike inverse().
  ///
  /// @pre Every scale component must be non-zero.
  /// @param point The transformed point.
  /// @return The point that transformPoint() maps to @p point.
  constexpr Vector<T, 3> inverseTransformPoint(
      const Vector<T, 3>& point) const {
    return inverseTransformDirection(point - position);
  }

  /// @brief Undo transformDirection().
  ///
  /// This is exact for non-uniform scale, unlike inverse().
  ///
  /// @pre Every scale component must be non-zero.
  /// @param direction The transformed direction.
  /// @return The direction that transformDirection() maps to @p direction.
  constexpr Vector<T, 3> inverseTransformDirection(
      const Vector<T, 3>& direction) const {
    return Vector<T, 3>::hadamardDivide(rotation.inverse().rotate(direction),
                                        scale);
  }

  /// @brief Calculate the inverse of toMatrix().
  ///
  /// This is exact for non-uniform scale, unlike inverse().
  ///
  /// @pre Every scale component must be non-zero.
  /// @return 4x4 matrix that undoes this transform.
  constexpr Matrix<T, 4> toInverseMatrix() const {
    const Vector<T, 3> x = inverseTransformDirection(Vector<T, 3>(1, 0, 0));
    const Vector<T, 3> y = inverseTransformDirection(Vector<T, 3>(0, 1, 0));
    const Vector<T, 3> z = inverseTransformDirection(Vector<T, 3>(0, 0, 1));
    const Vector<T, 3> origin = inverseTransformPoint(Vector<T, 3>(0, 0, 0));
    return Matrix<T, 4>(Vector<T, 4>(x, T(0)), Vector<T, 4>(y, T(0)),
                        Vector<T, 4>(z, T(0)), Vector<T, 4>(origin, T(1)));
  }

  /// @brief Compose this transform with another transform.
  ///
  /// The right-hand side transform is applied first, then this transform.
  ///
  /// @warning Composition is exact when this transform has uniform scale. If it
  /// has non-uniform scale and rhs is rotated, the true result contains shear,
  /// which a position, rotation and scale cannot represent, and the result is
  /// wrong by an amount that grows with the difference between the scale
  /// factors. Multiply the matrices from toMatrix() to compose those exactly.
  ///
  /// @param rhs Transform to compose with.
  /// @return The composed transform.
  constexpr Transform<T> operator*(const Transform<T>& rhs) const {
    // Composing T1*R1*S1 with T2*R2*S2:
    //   position: r1 * (s1 .* rhs.position) + p1
    //   rotation: r1 * r2
    //   scale:    s1 .* s2
    Vector<T, 3> scaled_rhs_pos(rhs.position.x * scale.x,
                                rhs.position.y * scale.y,
                                rhs.position.z * scale.z);
    Vector<T, 3> new_position = rotation.rotate(scaled_rhs_pos) + position;
    Quaternion<T> new_rotation = rotation * rhs.rotation;
    Vector<T, 3> new_scale(scale.x * rhs.scale.x, scale.y * rhs.scale.y,
                           scale.z * rhs.scale.z);
    return Transform<T>(new_position, new_rotation, new_scale);
  }

  /// @brief Compose this transform with another transform (in-place).
  ///
  /// The right-hand side transform is applied first. See operator*().
  constexpr Transform<T>& operator*=(const Transform<T>& rhs) {
    return *this = *this * rhs;
  }

  /// @brief Interpolate between two transforms.
  ///
  /// The position and scale change linearly. The rotation takes the shortest
  /// way at a constant speed.
  ///
  /// @param a Transform for a @p percent of 0.
  /// @param b Transform for a @p percent of 1.
  /// @param percent Value between 0 and 1.
  /// @return The interpolated transform.
  static inline Transform<T> lerp(const Transform<T>& a, const Transform<T>& b,
                                  T percent) {
    return Transform<T>(Vector<T, 3>::lerp(a.position, b.position, percent),
                        Quaternion<T>::slerp(a.rotation, b.rotation, percent),
                        Vector<T, 3>::lerp(a.scale, b.scale, percent));
  }

  /// @brief Returns the identity transform.
  ///
  /// @return Transform with zero position, identity rotation, and unit scale.
  static constexpr Transform<T> identity() { return Transform<T>(); }
};

/// @brief Check if two transforms are identical.
///
/// @param t1 Transform to be tested.
/// @param t2 Other Transform to be tested.
template <class T>
constexpr bool operator==(const Transform<T>& t1, const Transform<T>& t2) {
  return t1.position == t2.position && t1.rotation == t2.rotation
         && t1.scale == t2.scale;
}

/// @brief Check if two transforms are not identical.
///
/// @param t1 Transform to be tested.
/// @param t2 Other Transform to be tested.
template <class T>
constexpr bool operator!=(const Transform<T>& t1, const Transform<T>& t2) {
  return !(t1 == t2);
}
/// @}

}  // namespace mathkata

#endif  // MATHKATA_TRANSFORM_H_
