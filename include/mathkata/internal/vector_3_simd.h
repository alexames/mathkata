/*
 * Copyright 2014 Google Inc. All rights reserved.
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
#ifndef MATHKATA_VECTOR_3_SIMD_H_
#define MATHKATA_VECTOR_3_SIMD_H_

#include <algorithm>
#include <cmath>
#include <functional>
#include <type_traits>

#include "mathkata/internal/vector_3.h"
#include "mathkata/utilities.h"

#ifdef MATHKATA_COMPILE_WITH_SIMD
#include "mathkata/internal/simd_helpers.h"
#endif

/// @file mathkata/internal/vector_3_simd.h MathKata Vector<T, 3> Specialization
/// @brief 3-dimensional specialization of mathkata::Vector for SIMD optimized
/// builds.
/// @see mathkata::Vector

/// @cond MATHKATA_INTERNAL
/// Add macros to account for both the case where the vector is stored as a
/// simd intrinsic using 4 elements or as 3 values of type T.
/// MATHKATA_VECTOR3_STORE3/MATHKATA_VECTOR3_LOAD3 are additional operations
/// used to load/store the non simd values from and to simd datatypes. If
/// intrinsics are used these amount to essentially noops.
/// MATHKATA_VECTOR3_INIT3 either creates a simd datatype if the intrinsic is
/// used or sets the T values if not.
#ifdef MATHKATA_COMPILE_WITH_PADDING
#define MATHKATA_VECTOR3_STORE3(simd_to_store, data) \
  {                                                  \
    (data).simd3 = simd4f_zero_w(simd_to_store);     \
  }
#define MATHKATA_VECTOR3_LOAD3(data) (data).simd3
#define MATHKATA_VECTOR3_INIT3(data, v1, v2, v3) \
  {                                              \
    (data).simd3 = simd4f_create(v1, v2, v3, 0); \
  }
#else
#define MATHKATA_VECTOR3_STORE3(simd_to_store, data) \
  {                                                  \
    simd4f_ustore3(simd_to_store, (data).data_);     \
  }
#define MATHKATA_VECTOR3_LOAD3(data) simd4f_uload3((data).data_)
#define MATHKATA_VECTOR3_INIT3(data, v1, v2, v3) \
  {                                              \
    (data).data_[0] = v1;                        \
    (data).data_[1] = v2;                        \
    (data).data_[2] = v3;                        \
  }
#endif  // MATHKATA_COMPILE_WITH_PADDING
/// @endcond

namespace mathkata {

#ifdef MATHKATA_COMPILE_WITH_SIMD
/// @cond MATHKATA_INTERNAL
// This class should remain plain old data.
template <>
class Vector<float, 3> {
 public:
  typedef float Scalar;
  static constexpr int kDims = 3;
  /// @brief Same as kDims, for consistency with the other vectors.
  static constexpr int Dims = 3;

 private:
  /// Selects the constructor that leaves the elements unassigned. Private,
  /// so uninitialized() is the only way to reach it.
  struct UninitializedTag {};

  /// @brief Create a Vector without assigning the elements.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr Vector(UninitializedTag tag) { static_cast<void>(tag); }

  /// @brief Combine two vectors one element at a time.
  ///
  /// Intrinsics cannot run in a constant expression, so the operators below
  /// use this there and the SIMD register everywhere else.
  ///
  /// @param a First operand.
  /// @param b Second operand.
  /// @param op Function applied to each pair of elements.
  /// @return Vector of the results.
  template <typename Op>
  static constexpr Vector<float, 3> zip(const Vector<float, 3>& a,
                                        const Vector<float, 3>& b, Op op) {
    return Vector<float, 3>(op(a.x, b.x), op(a.y, b.y), op(a.z, b.z));
  }

 public:
  /// @brief Deleted; give the elements, or call uninitialized() to skip
  ///        assigning them on purpose.
  Vector() = delete;

  /// @brief Create a Vector without assigning the elements.
  ///
  /// Reading any of the elements before assigning it is undefined behavior.
  /// This is for code that fills every one of them immediately, where zeroing
  /// first would be a wasted store.
  ///
  /// @return A Vector with indeterminate elements.
  static constexpr Vector<float, 3> uninitialized() {
    // A constant expression may not leave the union without an active member.
    if (std::is_constant_evaluated()) return Vector<float, 3>(0.0f, 0.0f, 0.0f);
    return Vector<float, 3>(UninitializedTag{});
  }

  constexpr Vector(const Vector<float, 3>& v) = default;

  constexpr Vector<float, 3>& operator=(const Vector<float, 3>& v) = default;

  template <typename U>
  explicit constexpr Vector(const Vector<U, 3>& v)
      : Vector(static_cast<float>(v[0]), static_cast<float>(v[1]),
               static_cast<float>(v[2])) {}

  explicit inline Vector(const simd4f& v) { MATHKATA_VECTOR3_STORE3(v, *this) }

  explicit constexpr Vector(const float& s) : Vector(s, s, s) {}

  constexpr Vector(const float& v1, const float& v2, const float& v3)
      : x(v1), y(v2), z(v3) {
#ifdef MATHKATA_COMPILE_WITH_PADDING
    // Writing the whole register at run time keeps the padding lane zero.
    if (!std::is_constant_evaluated()) simd3 = simd4f_create(v1, v2, v3, 0);
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  constexpr Vector(const Vector<float, 2>& v12, const float& v3)
      : Vector(v12[0], v12[1], v3) {}

  template <internal::PointerTo<float> P>
  explicit constexpr Vector(P v) : x(v[0]), y(v[1]), z(v[2]) {
#ifdef MATHKATA_COMPILE_WITH_PADDING
    if (!std::is_constant_evaluated()) simd3 = simd4f_uload3(v);
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  explicit constexpr Vector(const VectorPacked<float, 3>& vector)
      : x(vector.x), y(vector.y), z(vector.z) {
#ifdef MATHKATA_COMPILE_WITH_PADDING
    if (!std::is_constant_evaluated()) simd3 = simd4f_uload3(vector.data_);
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  constexpr float& operator()(const int i) { return (*this)[i]; }

  constexpr const float& operator()(const int i) const { return (*this)[i]; }

  constexpr float& operator[](const int i) {
    if (std::is_constant_evaluated()) {
      // Only the named members are active in a constant expression.
      if (i == 0) return x;
      if (i == 1) return y;
      return z;
    }
    return data_[i];
  }

  constexpr const float& operator[](const int i) const {
    if (std::is_constant_evaluated()) {
      // Only the named members are active in a constant expression.
      if (i == 0) return x;
      if (i == 1) return y;
      return z;
    }
    return data_[i];
  }

  /// GLSL style multi-component accessors.
  constexpr Vector<float, 3> xyz() { return Vector<float, 3>(x, y, z); }
  constexpr const Vector<float, 3> xyz() const {
    return Vector<float, 3>(x, y, z);
  }

  constexpr Vector<float, 2> xy() { return Vector<float, 2>(x, y); }
  constexpr const Vector<float, 2> xy() const { return Vector<float, 2>(x, y); }

  constexpr void pack(VectorPacked<float, 3>* const vector) const {
    if (std::is_constant_evaluated()) {
      vector->x = x;
      vector->y = y;
      vector->z = z;
      return;
    }
#ifdef MATHKATA_COMPILE_WITH_PADDING
    simd4f_ustore3(simd3, vector->data_);
#else
    vector->data_[0] = data_[0];
    vector->data_[1] = data_[1];
    vector->data_[2] = data_[2];
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  constexpr Vector<float, 3> operator-() const {
    if (std::is_constant_evaluated()) {
      return Vector<float, 3>(-x, -y, -z);
    }
    return Vector<float, 3>(simd4f_neg(MATHKATA_VECTOR3_LOAD3(*this)));
  }

  constexpr Vector<float, 3> operator+(const Vector<float, 3>& v) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, v, std::plus<>{});
    }
    return Vector<float, 3>(
        simd4f_add(MATHKATA_VECTOR3_LOAD3(*this), MATHKATA_VECTOR3_LOAD3(v)));
  }

  constexpr Vector<float, 3> operator-(const Vector<float, 3>& v) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, v, std::minus<>{});
    }
    return Vector<float, 3>(
        simd4f_sub(MATHKATA_VECTOR3_LOAD3(*this), MATHKATA_VECTOR3_LOAD3(v)));
  }

  constexpr Vector<float, 3> operator*(const float& s) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, Vector<float, 3>(s), std::multiplies<>{});
    }
    return Vector<float, 3>(
        simd4f_mul(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)));
  }

  friend constexpr Vector<float, 3> operator*(const float& s,
                                              const Vector<float, 3>& v) {
    if (std::is_constant_evaluated()) {
      return zip(Vector<float, 3>(s), v, std::multiplies<>{});
    }
    return Vector<float, 3>(
        simd4f_mul(simd4f_splat(s), MATHKATA_VECTOR3_LOAD3(v)));
  }

  constexpr Vector<float, 3> operator/(const float& s) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, Vector<float, 3>(s), std::divides<>{});
    }
    return Vector<float, 3>(
        simd4f_div(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)));
  }

  constexpr Vector<float, 3> operator+(const float& s) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, Vector<float, 3>(s), std::plus<>{});
    }
    return Vector<float, 3>(
        simd4f_add(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)));
  }

  friend constexpr Vector<float, 3> operator+(const float& s,
                                              const Vector<float, 3>& v) {
    if (std::is_constant_evaluated()) {
      return zip(Vector<float, 3>(s), v, std::plus<>{});
    }
    return Vector<float, 3>(
        simd4f_add(simd4f_splat(s), MATHKATA_VECTOR3_LOAD3(v)));
  }

  constexpr Vector<float, 3> operator-(const float& s) const {
    if (std::is_constant_evaluated()) {
      return zip(*this, Vector<float, 3>(s), std::minus<>{});
    }
    return Vector<float, 3>(
        simd4f_sub(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)));
  }

  friend constexpr Vector<float, 3> operator-(const float& s,
                                              const Vector<float, 3>& v) {
    if (std::is_constant_evaluated()) {
      return zip(Vector<float, 3>(s), v, std::minus<>{});
    }
    return Vector<float, 3>(
        simd4f_sub(simd4f_splat(s), MATHKATA_VECTOR3_LOAD3(v)));
  }

  constexpr Vector<float, 3>& operator+=(const Vector<float, 3>& v) {
    if (std::is_constant_evaluated()) {
      return *this = *this + v;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_add(MATHKATA_VECTOR3_LOAD3(*this), MATHKATA_VECTOR3_LOAD3(v)),
        *this)
    return *this;
  }

  constexpr Vector<float, 3>& operator-=(const Vector<float, 3>& v) {
    if (std::is_constant_evaluated()) {
      return *this = *this - v;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_sub(MATHKATA_VECTOR3_LOAD3(*this), MATHKATA_VECTOR3_LOAD3(v)),
        *this)
    return *this;
  }

  constexpr Vector<float, 3>& operator*=(const float& s) {
    if (std::is_constant_evaluated()) {
      return *this = *this * s;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_mul(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)), *this)
    return *this;
  }

  constexpr Vector<float, 3>& operator/=(const float& s) {
    if (std::is_constant_evaluated()) {
      return *this = *this / s;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_div(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)), *this)
    return *this;
  }

  constexpr Vector<float, 3>& operator+=(const float& s) {
    if (std::is_constant_evaluated()) {
      return *this = *this + s;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_add(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)), *this)
    return *this;
  }

  constexpr Vector<float, 3>& operator-=(const float& s) {
    if (std::is_constant_evaluated()) {
      return *this = *this - s;
    }
    MATHKATA_VECTOR3_STORE3(
        simd4f_sub(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(s)), *this)
    return *this;
  }

  constexpr bool operator==(const Vector<float, 3>& v) const {
    for (int i = 0; i < 3; ++i) {
      if ((*this)[i] != v[i]) return false;
    }
    return true;
  }

  constexpr bool operator!=(const Vector<float, 3>& v) const {
    return !operator==(v);
  }

  constexpr float lengthSquared() const {
    if (std::is_constant_evaluated()) {
      return dotProduct(*this, *this);
    }
    return simd4f_dot3_scalar(MATHKATA_VECTOR3_LOAD3(*this),
                              MATHKATA_VECTOR3_LOAD3(*this));
  }

  inline float length() const {
    return simd4f_get_x(simd4f_length3(MATHKATA_VECTOR3_LOAD3(*this)));
  }

  /// @brief normalize this vector in-place.
  ///
  /// The vector must have non-zero length. Normalizing a zero-length vector
  /// produces undefined results.
  ///
  /// @return The length of this vector.
  inline float normalize() {
    const float len = length();
    MATHKATA_VECTOR3_STORE3(
        simd4f_mul(MATHKATA_VECTOR3_LOAD3(*this), simd4f_splat(1 / len)), *this)
    return len;
  }

  /// @brief Calculate the normalized version of this vector.
  ///
  /// The vector must have non-zero length. Normalizing a zero-length vector
  /// produces undefined results.
  ///
  /// @return The normalized vector.
  inline Vector<float, 3> normalized() const {
    return Vector<float, 3>(simd4f_normalize3(MATHKATA_VECTOR3_LOAD3(*this)));
  }

  template <typename CompatibleT>
  static inline Vector<float, 3> fromType(const CompatibleT& compatible) {
    return fromTypeHelper<float, 3, CompatibleT>(compatible);
  }

  template <typename CompatibleT>
  static inline CompatibleT toType(const Vector<float, 3>& v) {
    return toTypeHelper<float, 3, CompatibleT>(v);
  }

  static constexpr float dotProduct(const Vector<float, 3>& v1,
                                    const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
    }
    return simd4f_dot3_scalar(MATHKATA_VECTOR3_LOAD3(v1),
                              MATHKATA_VECTOR3_LOAD3(v2));
  }

  static constexpr Vector<float, 3> crossProduct(const Vector<float, 3>& v1,
                                                 const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return crossProductHelper(v1, v2);
    }
    return Vector<float, 3>(
        simd4f_cross3(MATHKATA_VECTOR3_LOAD3(v1), MATHKATA_VECTOR3_LOAD3(v2)));
  }

  static constexpr Vector<float, 3> hadamardProduct(
      const Vector<float, 3>& v1, const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return zip(v1, v2, std::multiplies<>{});
    }
    return Vector<float, 3>(
        simd4f_mul(MATHKATA_VECTOR3_LOAD3(v1), MATHKATA_VECTOR3_LOAD3(v2)));
  }

  static constexpr Vector<float, 3> hadamardDivide(const Vector<float, 3>& v1,
                                                   const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return zip(v1, v2, std::divides<>{});
    }
#ifdef MATHKATA_COMPILE_WITH_PADDING
    // The padding is 0 in both, and 0 / 0 raises a floating-point exception.
    return Vector<float, 3>(simd4f_div(v1.simd3, simd4f_one_w(v2.simd3)));
#else
    return Vector<float, 3>(v1[0] / v2[0], v1[1] / v2[1], v1[2] / v2[2]);
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  static constexpr Vector<float, 3> lerp(const Vector<float, 3>& v1,
                                         const Vector<float, 3>& v2,
                                         float percent) {
    if (std::is_constant_evaluated()) {
      return v1 + (v2 - v1) * percent;
    }
    const simd4f percentv = simd4f_splat(percent);
    const simd4f v1s = MATHKATA_VECTOR3_LOAD3(v1);
    const simd4f v2s = MATHKATA_VECTOR3_LOAD3(v2);
    return Vector<float, 3>(
        simd4f_add(v1s, simd4f_mul(simd4f_sub(v2s, v1s), percentv)));
  }

  static constexpr bool inRange(const Vector<float, 3>& val,
                                const Vector<float, 3>& range_start,
                                const Vector<float, 3>& range_end) {
    return inRangeHelper(val, range_start, range_end);
  }

  static constexpr Vector<float, 3> max(const Vector<float, 3>& v1,
                                        const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return zip(v1, v2, [](float a, float b) { return std::max(a, b); });
    }
#ifdef MATHKATA_COMPILE_WITH_PADDING
    return Vector<float, 3>(
        simd4f_max(MATHKATA_VECTOR3_LOAD3(v1), MATHKATA_VECTOR3_LOAD3(v2)));
#else
    return Vector<float, 3>(std::max(v1[0], v2[0]), std::max(v1[1], v2[1]),
                            std::max(v1[2], v2[2]));
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  static constexpr Vector<float, 3> min(const Vector<float, 3>& v1,
                                        const Vector<float, 3>& v2) {
    if (std::is_constant_evaluated()) {
      return zip(v1, v2, [](float a, float b) { return std::min(a, b); });
    }
#ifdef MATHKATA_COMPILE_WITH_PADDING
    return Vector<float, 3>(
        simd4f_min(MATHKATA_VECTOR3_LOAD3(v1), MATHKATA_VECTOR3_LOAD3(v2)));
#else
    return Vector<float, 3>(std::min(v1[0], v2[0]), std::min(v1[1], v2[1]),
                            std::min(v1[2], v2[2]));
#endif  // MATHKATA_COMPILE_WITH_PADDING
  }

  static inline float distance(const Vector<float, 3>& v1,
                               const Vector<float, 3>& v2) {
    return (v1 - v2).length();
  }

  static constexpr float distanceSquared(const Vector<float, 3>& v1,
                                         const Vector<float, 3>& v2) {
    return (v1 - v2).lengthSquared();
  }

  static inline float angle(const Vector<float, 3>& v1,
                            const Vector<float, 3>& v2) {
    return angleHelper(v1, v2);
  }

  static constexpr Vector<float, 3> project(const Vector<float, 3>& v,
                                            const Vector<float, 3>& onto) {
    return projectHelper(v, onto);
  }

  static constexpr Vector<float, 3> reject(const Vector<float, 3>& v,
                                           const Vector<float, 3>& from) {
    return rejectHelper(v, from);
  }

  static constexpr Vector<float, 3> reflect(const Vector<float, 3>& incident,
                                            const Vector<float, 3>& normal) {
    return reflectHelper(incident, normal);
  }

  static inline Vector<float, 3> refract(const Vector<float, 3>& incident,
                                         const Vector<float, 3>& normal,
                                         float eta) {
    return refractHelper(incident, normal, eta);
  }

  MATHKATA_DEFINE_CLASS_SIMD_AWARE_NEW_DELETE

#include "mathkata/internal/disable_warnings_begin.h"
  union {
#ifdef MATHKATA_COMPILE_WITH_PADDING
    simd4f simd3;
    float data_[4];
#else
    float data_[3];
#endif  // MATHKATA_COMPILE_WITH_PADDING

    struct {
      float x;
      float y;
      float z;
    };
  };
#include "mathkata/internal/disable_warnings_end.h"
};
/// @endcond
#endif  // MATHKATA_COMPILE_WITH_SIMD

}  // namespace mathkata

#endif  // MATHKATA_VECTOR_3_SIMD_H_
