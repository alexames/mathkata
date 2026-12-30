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
#ifndef MATHKATA_FRUSTUM_H_
#define MATHKATA_FRUSTUM_H_

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

#include "mathkata/aabb.h"
#include "mathkata/capsule.h"
#include "mathkata/matrix.h"
#include "mathkata/oriented_box.h"
#include "mathkata/plane.h"
#include "mathkata/sphere.h"

namespace mathkata {

/// @addtogroup mathkata_frustum
/// @{
/// @class Frustum "mathkata/frustum.h"
/// @brief View frustum of type T represented as 6 planes.
///
/// Frustum stores 6 planes (near, far, left, right, top, bottom) that define
/// a view frustum volume. Provides extraction from a view-projection matrix
/// using the Gribb/Hartmann method, and culling tests against points, AABBs,
/// and spheres.
///
/// @tparam T type of Frustum elements.
template <class T>
struct Frustum {
  /// @brief Indices for the six frustum planes.
  enum FrustumPlane {
    kNear = 0,
    kFar,
    kLeft,
    kRight,
    kTop,
    kBottom,
    kPlaneCount
  };

  /// @brief The six planes that define the frustum.
  Plane<T> planes[kPlaneCount];

 private:
  /// Selects the constructors that leave the planes unassigned. Private, so
  /// uninitialized() is the only way to reach them.
  struct UninitializedTag {};

  /// @brief Create a Frustum with every plane left unassigned.
  ///
  /// @param tag Unused; selects this constructor.
  /// @param sequence Unused; its pack expands the initializer once per
  ///        plane, which is what constructs each one in place.
  /// @tparam Is Index pack covering the planes.
  template <std::size_t... Is>
  explicit constexpr Frustum(UninitializedTag tag,
                             std::index_sequence<Is...> sequence)
      : planes{(static_cast<void>(Is), Plane<T>::uninitialized())...} {
    static_cast<void>(tag);
    static_cast<void>(sequence);
  }

  /// @brief Create a Frustum without assigning the planes.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr Frustum(UninitializedTag tag)
      : Frustum(tag, std::make_index_sequence<kPlaneCount>{}) {}

 public:
  /// @brief Deleted; give the planes, or call uninitialized() to skip assigning
  ///        them on purpose.
  Frustum() = delete;

  /// @brief Create a Frustum without assigning the planes.
  ///
  /// Reading any of the planes before assigning it is undefined behavior. This
  /// is for code that fills every one of them immediately, where zeroing first
  /// would be a wasted store.
  ///
  /// @return A Frustum with indeterminate planes.
  static constexpr Frustum<T> uninitialized() {
    return Frustum<T>(UninitializedTag{});
  }

  /// @brief Create a Frustum from six explicit Plane objects.
  ///
  /// @param near_plane The near clipping plane.
  /// @param far_plane The far clipping plane.
  /// @param left_plane The left clipping plane.
  /// @param right_plane The right clipping plane.
  /// @param top_plane The top clipping plane.
  /// @param bottom_plane The bottom clipping plane.
  constexpr Frustum(const Plane<T>& near_plane, const Plane<T>& far_plane,
                    const Plane<T>& left_plane, const Plane<T>& right_plane,
                    const Plane<T>& top_plane, const Plane<T>& bottom_plane)
      : planes{near_plane,  far_plane, left_plane,
               right_plane, top_plane, bottom_plane} {}

  /// @brief Extract frustum planes from a combined view-projection matrix.
  ///
  /// Uses the Gribb/Hartmann method to extract the six frustum planes from
  /// a combined view-projection matrix. Each plane is normalized so that the
  /// normal vector has unit length.
  ///
  /// @param vp The combined view-projection matrix.
  /// @param depth_range The DepthRange that the projection was created with.
  /// @return A Frustum with normalized planes extracted from the matrix.
  static inline Frustum<T> fromViewProjection(
      const Matrix<T, 4, 4>& vp, DepthRange depth_range = DepthRange::kOpenGL) {
    auto frustum = Frustum<T>::uninitialized();

    // Extract rows of the matrix. In mathkata, operator()(row, col) accesses
    // the element at the given row and column.
    // Row i = (vp(i,0), vp(i,1), vp(i,2), vp(i,3))

    // Left:   row3 + row0
    frustum.planes[kLeft] =
        normalizePlane(vp(3, 0) + vp(0, 0), vp(3, 1) + vp(0, 1),
                       vp(3, 2) + vp(0, 2), vp(3, 3) + vp(0, 3));

    // Right:  row3 - row0
    frustum.planes[kRight] =
        normalizePlane(vp(3, 0) - vp(0, 0), vp(3, 1) - vp(0, 1),
                       vp(3, 2) - vp(0, 2), vp(3, 3) - vp(0, 3));

    // Bottom: row3 + row1
    frustum.planes[kBottom] =
        normalizePlane(vp(3, 0) + vp(1, 0), vp(3, 1) + vp(1, 1),
                       vp(3, 2) + vp(1, 2), vp(3, 3) + vp(1, 3));

    // Top:    row3 - row1
    frustum.planes[kTop] =
        normalizePlane(vp(3, 0) - vp(1, 0), vp(3, 1) - vp(1, 1),
                       vp(3, 2) - vp(1, 2), vp(3, 3) - vp(1, 3));

    // Near:   row3 + row2 when z starts at -w, or just row2 when it starts at 0
    const T w = depth_range == DepthRange::kOpenGL ? T(1) : T(0);
    frustum.planes[kNear] =
        normalizePlane(w * vp(3, 0) + vp(2, 0), w * vp(3, 1) + vp(2, 1),
                       w * vp(3, 2) + vp(2, 2), w * vp(3, 3) + vp(2, 3));

    // Far:    row3 - row2
    frustum.planes[kFar] =
        normalizePlane(vp(3, 0) - vp(2, 0), vp(3, 1) - vp(2, 1),
                       vp(3, 2) - vp(2, 2), vp(3, 3) - vp(2, 3));

    return frustum;
  }

  /// @brief Test whether a point is inside the frustum.
  ///
  /// A point is considered inside if it is on the positive side of all six
  /// planes (signed distance >= 0 for all planes).
  ///
  /// @param point The point to test.
  /// @return true if the point is inside or on the boundary of the frustum.
  constexpr bool containsPoint(const Vector<T, 3>& point) const {
    for (int i = 0; i < kPlaneCount; ++i) {
      if (planes[i].signedDistance(point) < static_cast<T>(0)) {
        return false;
      }
    }
    return true;
  }

  /// @brief Test whether an AABB intersects the frustum.
  ///
  /// For each frustum plane, the AABB vertex most in the direction of the
  /// plane normal (the "positive vertex" or "p-vertex") is tested. If the
  /// positive vertex is behind the plane, the AABB is fully outside the
  /// frustum.
  ///
  /// @param aabb The axis-aligned bounding box to test.
  /// @return true if the AABB intersects or is inside the frustum.
  constexpr bool intersectsAABB(const AABB<T, 3>& aabb) const {
    if (aabb.isEmpty()) return false;
    for (int i = 0; i < kPlaneCount; ++i) {
      // Find the positive vertex: for each axis, pick the component of min
      // or max that is most in the direction of the plane normal.
      auto p_vertex = Vector<T, 3>::uninitialized();
      for (int j = 0; j < 3; ++j) {
        p_vertex[j] = (planes[i].normal[j] >= static_cast<T>(0)) ? aabb.max[j]
                                                                 : aabb.min[j];
      }
      if (planes[i].signedDistance(p_vertex) < static_cast<T>(0)) {
        return false;
      }
    }
    return true;
  }

  /// @brief Test whether a sphere intersects the frustum.
  ///
  /// For each frustum plane, if the signed distance from the sphere center
  /// to the plane is less than the negative radius, the sphere is fully
  /// outside that plane and therefore outside the frustum.
  ///
  /// @param sphere The sphere to test.
  /// @return true if the sphere intersects or is inside the frustum.
  constexpr bool intersectsSphere(const Sphere<T, 3>& sphere) const {
    for (int i = 0; i < kPlaneCount; ++i) {
      if (planes[i].signedDistance(sphere.center) < -sphere.radius) {
        return false;
      }
    }
    return true;
  }

  /// @brief Test whether an oriented box intersects the frustum.
  ///
  /// Like intersectsAABB(), this can return true for a box that is outside but
  /// not behind any single plane.
  ///
  /// @param box The box to test.
  /// @return false if the box is certainly outside of the frustum.
  constexpr bool intersectsOrientedBox(const OrientedBox<T>& box) const {
    const Matrix<T, 3> axes = box.rotation.toMatrix();
    for (int i = 0; i < kPlaneCount; ++i) {
      T reach = static_cast<T>(0);
      for (int j = 0; j < 3; ++j) {
        const T along =
            Vector<T, 3>::dotProduct(planes[i].normal, axes.getColumn(j));
        reach += (along < static_cast<T>(0) ? -along : along) * box.extents[j];
      }
      if (planes[i].signedDistance(box.center) < -reach) return false;
    }
    return true;
  }

  /// @brief Test whether a capsule intersects the frustum.
  ///
  /// Like intersectsSphere(), this can return true for a capsule that is
  /// outside but not behind any single plane.
  ///
  /// @param capsule The capsule to test.
  /// @return false if the capsule is certainly outside of the frustum.
  constexpr bool intersectsCapsule(const Capsule<T, 3>& capsule) const {
    for (int i = 0; i < kPlaneCount; ++i) {
      if (planes[i].signedDistance(capsule.start) < -capsule.radius
          && planes[i].signedDistance(capsule.end) < -capsule.radius) {
        return false;
      }
    }
    return true;
  }

  /// @brief Calculate the corners of the frustum.
  ///
  /// @pre The frustum must have a far plane. The far corners of an infinite
  ///      projection are not finite.
  /// @return The near corners, then the far corners. Both are in the order
  ///         left bottom, right bottom, right top, left top.
  constexpr std::array<Vector<T, 3>, 8> corners() const {
    const auto corner = [this](FrustumPlane depth, FrustumPlane side,
                               FrustumPlane height) {
      const Plane<T>& a = planes[depth];
      const Plane<T>& b = planes[side];
      const Plane<T>& c = planes[height];
      const Vector<T, 3> bc = cross(b.normal, c.normal);
      return (bc * a.distance + cross(c.normal, a.normal) * b.distance
              + cross(a.normal, b.normal) * c.distance)
             / -dot(a.normal, bc);
    };
    return {corner(kNear, kLeft, kBottom), corner(kNear, kRight, kBottom),
            corner(kNear, kRight, kTop),   corner(kNear, kLeft, kTop),
            corner(kFar, kLeft, kBottom),  corner(kFar, kRight, kBottom),
            corner(kFar, kRight, kTop),    corner(kFar, kLeft, kTop)};
  }

  /// @brief Get a specific frustum plane.
  ///
  /// @param p The plane index to retrieve.
  /// @return Const reference to the requested plane.
  constexpr const Plane<T>& getPlane(FrustumPlane p) const { return planes[p]; }

 private:
  /// @brief Create a normalized Plane from raw (a, b, c, d) coefficients.
  ///
  /// @param a X component of the plane normal.
  /// @param b Y component of the plane normal.
  /// @param c Z component of the plane normal.
  /// @param d distance coefficient of the plane.
  /// @return A normalized Plane.
  static inline Plane<T> normalizePlane(T a, T b, T c, T d) {
    const T length = std::sqrt(a * a + b * b + c * c);
    if (length == static_cast<T>(0)) {
      // A projection without a far plane; every point is inside of this.
      return Plane<T>(Vector<T, 3>(a, b, c), d);
    }
    return Plane<T>(Vector<T, 3>(a / length, b / length, c / length),
                    d / length);
  }
};
/// @}

/// @brief Check if two frustums are identical.
///
/// @param f1 Frustum to be tested.
/// @param f2 Other frustum to be tested.
template <class T>
constexpr bool operator==(const Frustum<T>& f1, const Frustum<T>& f2) {
  for (int i = 0; i < Frustum<T>::kPlaneCount; ++i) {
    if (f1.planes[i] != f2.planes[i]) {
      return false;
    }
  }
  return true;
}

/// @brief Check if two frustums are <b>not</b> identical.
///
/// @param f1 Frustum to be tested.
/// @param f2 Other frustum to be tested.
template <class T>
constexpr bool operator!=(const Frustum<T>& f1, const Frustum<T>& f2) {
  return !(f1 == f2);
}

}  // namespace mathkata

#endif  // MATHKATA_FRUSTUM_H_
