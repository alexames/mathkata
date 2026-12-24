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
#ifndef MATHKATA_IO_H_
#define MATHKATA_IO_H_

#include <ostream>

#include "mathkata/aabb.h"
#include "mathkata/affine_transform_2d.h"
#include "mathkata/capsule.h"
#include "mathkata/color.h"
#include "mathkata/frustum.h"
#include "mathkata/matrix.h"
#include "mathkata/oriented_box.h"
#include "mathkata/plane.h"
#include "mathkata/quaternion.h"
#include "mathkata/ray.h"
#include "mathkata/rect.h"
#include "mathkata/sphere.h"
#include "mathkata/transform.h"
#include "mathkata/triangle.h"
#include "mathkata/vector.h"

namespace mathkata {

/// @brief Print the vector contents to the output stream.
template <typename T, int d>
inline std::ostream& operator<<(std::ostream& os, const Vector<T, d>& v) {
  os << "(" << v[0];
  for (int i = 1; i < d; ++i) {
    os << ", " << v[i];
  }
  return os << ")";
}

/// @brief Print the matrix contents to the output stream.
///
/// Each column is printed as a vector, and all columns are grouped together.
/// For example, a 3x3 identity matrix is printed as:
/// ((1, 0, 0), (0, 1, 0), (0, 0, 1))
template <typename T, int rows, int columns>
inline std::ostream& operator<<(std::ostream& os,
                                const Matrix<T, rows, columns>& m) {
  os << "(" << m.getColumn(0);
  for (int i = 1; i < columns; ++i) {
    os << ", " << m.getColumn(i);
  }
  return os << ")";
}

/// @brief Print the quaternion contents to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const Quaternion<T>& q) {
  return os << "(" << q[0] << ", " << q[1] << ", " << q[2] << ", " << q[3]
            << ")";
}

/// @brief Print the color contents to the output stream.
inline std::ostream& operator<<(std::ostream& os, const Color& c) {
  return os << "(" << static_cast<int>(c.r) << ", " << static_cast<int>(c.g)
            << ", " << static_cast<int>(c.b) << ", " << static_cast<int>(c.a)
            << ")";
}

/// @brief Print the 2D affine transform contents to the output stream.
///
/// Prints the 3x3 affine portion in row-major order.
template <typename T>
inline std::ostream& operator<<(std::ostream& os,
                                const AffineTransform2D<T>& t) {
  const T* m = t.getMatrix();
  return os << "((" << m[0] << ", " << m[4] << ", " << m[12] << "), (" << m[1]
            << ", " << m[5] << ", " << m[13] << "), (" << m[3] << ", " << m[7]
            << ", " << m[15] << "))";
}

/// @brief Print the packed vector contents to the output stream.
template <typename T, int d>
inline std::ostream& operator<<(std::ostream& os, const VectorPacked<T, d>& v) {
  return os << Vector<T, d>(v);
}

/// @brief Print the members of the AABB to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const AABB<T, N>& v) {
  return os << "(" << v.min << ", " << v.max << ")";
}

/// @brief Print the members of the Sphere to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const Sphere<T, N>& v) {
  return os << "(" << v.center << ", " << v.radius << ")";
}

/// @brief Print the members of the Capsule to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const Capsule<T, N>& v) {
  return os << "(" << v.start << ", " << v.end << ", " << v.radius << ")";
}

/// @brief Print the members of the Ray to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const Ray<T, N>& v) {
  return os << "(" << v.origin << ", " << v.direction << ")";
}

/// @brief Print the members of the Line to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const Line<T, N>& v) {
  return os << "(" << v.point << ", " << v.direction << ")";
}

/// @brief Print the members of the LineSegment to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const LineSegment<T, N>& v) {
  return os << "(" << v.start << ", " << v.end << ")";
}

/// @brief Print the members of the Triangle to the output stream.
template <typename T, int N>
inline std::ostream& operator<<(std::ostream& os, const Triangle<T, N>& v) {
  return os << "(" << v.a << ", " << v.b << ", " << v.c << ")";
}

/// @brief Print the members of the Plane to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const Plane<T>& v) {
  return os << "(" << v.normal << ", " << v.distance << ")";
}

/// @brief Print the members of the Rect to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const Rect<T>& v) {
  return os << "(" << v.pos << ", " << v.size << ")";
}

/// @brief Print the members of the Transform to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const Transform<T>& v) {
  return os << "(" << v.position << ", " << v.rotation << ", " << v.scale
            << ")";
}

/// @brief Print the members of the OrientedBox to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const OrientedBox<T>& v) {
  return os << "(" << v.center << ", " << v.extents << ", " << v.rotation
            << ")";
}

/// @brief Print the planes of the Frustum to the output stream.
template <typename T>
inline std::ostream& operator<<(std::ostream& os, const Frustum<T>& f) {
  os << "(" << f.planes[0];
  for (int i = 1; i < Frustum<T>::kPlaneCount; ++i) {
    os << ", " << f.planes[i];
  }
  return os << ")";
}

}  // namespace mathkata

#endif  // MATHKATA_IO_H_
