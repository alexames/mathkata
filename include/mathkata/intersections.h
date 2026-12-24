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
#ifndef MATHKATA_INTERSECTIONS_H_
#define MATHKATA_INTERSECTIONS_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "mathkata/aabb.h"
#include "mathkata/capsule.h"
#include "mathkata/oriented_box.h"
#include "mathkata/plane.h"
#include "mathkata/ray.h"
#include "mathkata/sphere.h"
#include "mathkata/triangle.h"
#include "mathkata/utilities.h"
#include "mathkata/vector.h"

/// @file mathkata/intersections.h Intersections
/// @brief intersection test free functions for geometric primitives.
/// @addtogroup mathkata_intersections

#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4723)  // suppress "potential divide by 0" warning
#endif

namespace mathkata {

/// @addtogroup mathkata_intersections
/// @{

/// @brief Test whether a ray intersects a sphere.
///
/// Returns true if the ray hits the surface of the sphere, and optionally sets
/// @p t_out to the nearest non-negative parameter at which it does.
///
/// @note A ray that starts inside the sphere reports where it leaves. This
/// differs from rayIntersectsAABB(), which treats the box as solid and reports
/// 0 for a ray that starts inside.
///
/// The direction does not have to be normalized. A zero direction never hits.
///
/// @param ray The ray to test.
/// @param sphere The sphere to test against.
/// @param t_out Optional pointer to receive the intersection parameter.
/// @return true if the ray intersects the sphere.
template <class T, int N>
inline bool rayIntersectsSphere(const Ray<T, N>& ray,
                                const Sphere<T, N>& sphere,
                                T* t_out = nullptr) {
  const Vector<T, N> oc = ray.origin - sphere.center;
  const T a = Vector<T, N>::dotProduct(ray.direction, ray.direction);
  if (a == static_cast<T>(0)) {
    return false;
  }
  const T half_b = Vector<T, N>::dotProduct(oc, ray.direction);
  const T radius_squared = sphere.radius * sphere.radius;
  // Measure from the point on the line nearest to the center. The usual
  // b^2 - 4ac subtracts two values that grow with the distance to the sphere,
  // which loses the radius entirely when the sphere is far away.
  const Vector<T, N> nearest = oc - ray.direction * (half_b / a);
  const T discriminant =
      radius_squared - Vector<T, N>::dotProduct(nearest, nearest);

  if (discriminant < static_cast<T>(0)) {
    return false;
  }

  // Pick the root that adds two values of the same sign, then get the other
  // one from their product, which is c / a.
  const T c = Vector<T, N>::dotProduct(oc, oc) - radius_squared;
  const T root = std::sqrt(a * discriminant);
  const T q = half_b < static_cast<T>(0) ? root - half_b : -(half_b + root);
  if (q == static_cast<T>(0)) {
    // The origin touches the sphere and the ray is tangent to it.
    if (t_out) {
      *t_out = static_cast<T>(0);
    }
    return true;
  }
  T t0 = q / a;
  T t1 = c / q;
  if (t0 > t1) {
    std::swap(t0, t1);
  }

  // Find the nearest non-negative t.
  T t;
  if (t0 >= static_cast<T>(0)) {
    t = t0;
  } else if (t1 >= static_cast<T>(0)) {
    t = t1;
  } else {
    return false;
  }

  if (t_out) {
    *t_out = t;
  }
  return true;
}

/// @brief Test whether a ray intersects an axis-aligned bounding box.
///
/// Uses the slab method. Returns true if the ray hits the AABB, and optionally
/// sets @p t_out to the nearest non-negative parameter that is on or inside
/// the box, which is 0 for a ray that starts inside.
///
/// @param ray The ray to test.
/// @param aabb The AABB to test against. An empty one is never hit.
/// @param t_out Optional pointer to receive the intersection parameter.
/// @return true if the ray intersects the AABB.
template <class T, int N>
inline bool rayIntersectsAABB(const Ray<T, N>& ray, const AABB<T, N>& aabb,
                              T* t_out = nullptr) {
  if (aabb.isEmpty()) {
    return false;
  }
  T t_min = static_cast<T>(0);
  T t_max = std::numeric_limits<T>::max();

  for (int i = 0; i < N; ++i) {
    // Smaller values than this are denormal and would overflow when inverted.
    if (std::abs(ray.direction[i]) < std::numeric_limits<T>::min()) {
      // Ray is parallel to slab. No hit if origin not within slab.
      if (ray.origin[i] < aabb.min[i] || ray.origin[i] > aabb.max[i]) {
        return false;
      }
    } else {
      const T inv_d = static_cast<T>(1) / ray.direction[i];
      T t0 = (aabb.min[i] - ray.origin[i]) * inv_d;
      T t1 = (aabb.max[i] - ray.origin[i]) * inv_d;
      if (t0 > t1) {
        std::swap(t0, t1);
      }
      t_min = std::max(t_min, t0);
      t_max = std::min(t_max, t1);
      if (t_min > t_max) {
        return false;
      }
    }
  }

  if (t_out) {
    *t_out = t_min;
  }
  return true;
}

/// @brief Test whether a ray intersects a plane.
///
/// Returns false if the ray is parallel to the plane (dot product of direction
/// and normal is near zero). Returns true if the ray intersects the plane at
/// a non-negative parameter, and optionally sets @p t_out to that parameter.
///
/// @note Plane is 3D only, so this function uses template <class T>.
///
/// @param ray The ray to test.
/// @param plane The plane to test against.
/// @param t_out Optional pointer to receive the intersection parameter.
/// @return true if the ray intersects the plane.
template <class T>
inline bool rayIntersectsPlane(const Ray<T, 3>& ray, const Plane<T>& plane,
                               T* t_out = nullptr) {
  const T denom = Vector<T, 3>::dotProduct(plane.normal, ray.direction);

  // Compare against the vector lengths, since neither has to be normalized.
  const T scale =
      std::sqrt(plane.normal.lengthSquared() * ray.direction.lengthSquared());
  if (std::abs(denom) <= std::numeric_limits<T>::epsilon() * scale) {
    return false;  // Ray is parallel to the plane.
  }

  const T numer =
      -(Vector<T, 3>::dotProduct(plane.normal, ray.origin) + plane.distance);
  // denom is guaranteed non-zero by the epsilon check above.
  const T t = numer / denom;

  if (t < static_cast<T>(0)) {
    return false;  // intersection is behind the ray origin.
  }

  if (t_out) {
    *t_out = t;
  }
  return true;
}

/// @brief Test whether two AABBs overlap.
///
/// Free function wrapper around AABB::intersects().
///
/// @param a First AABB.
/// @param b Second AABB.
/// @return true if the AABBs overlap (including touching boundaries).
template <class T, int N>
constexpr bool aabbIntersectsAABB(const AABB<T, N>& a, const AABB<T, N>& b) {
  return a.intersects(b);
}

/// @brief Test whether two spheres overlap.
///
/// Free function wrapper around Sphere::intersects().
///
/// @param a First sphere.
/// @param b Second sphere.
/// @return true if the spheres overlap.
template <class T, int N>
constexpr bool sphereIntersectsSphere(const Sphere<T, N>& a,
                                      const Sphere<T, N>& b) {
  return a.intersects(b);
}

/// @brief Test whether a sphere and an AABB overlap.
///
/// Finds the closest point on the AABB to the sphere center, then checks
/// whether the distance from that point to the center is within the radius.
///
/// @param sphere The sphere to test.
/// @param aabb The AABB to test against. An empty one overlaps nothing.
/// @return true if the sphere and AABB overlap.
template <class T, int N>
constexpr bool sphereIntersectsAABB(const Sphere<T, N>& sphere,
                                    const AABB<T, N>& aabb) {
  if (aabb.isEmpty()) {
    return false;
  }
  // Find the closest point on the AABB to the sphere center.
  auto closest = Vector<T, N>::uninitialized();
  for (int i = 0; i < N; ++i) {
    closest[i] = clamp(sphere.center[i], aabb.min[i], aabb.max[i]);
  }
  return Vector<T, N>::distanceSquared(sphere.center, closest)
         <= sphere.radius * sphere.radius;
}

/// @brief Test whether a point is inside an AABB.
///
/// Free function wrapper around AABB::contains().
///
/// @param point The point to test.
/// @param aabb The AABB to test against.
/// @return true if the point is inside or on the boundary of the AABB.
template <class T, int N>
constexpr bool pointInAABB(const Vector<T, N>& point, const AABB<T, N>& aabb) {
  return aabb.contains(point);
}

/// @brief Test whether a point is inside a sphere.
///
/// Free function wrapper around Sphere::contains().
///
/// @param point The point to test.
/// @param sphere The sphere to test against.
/// @return true if the point is inside or on the boundary of the sphere.
template <class T, int N>
constexpr bool pointInSphere(const Vector<T, N>& point,
                             const Sphere<T, N>& sphere) {
  return sphere.contains(point);
}

/// @brief Test whether a point lies on a plane within a given tolerance.
///
/// Returns true if the absolute signed distance from the point to the plane
/// is less than @p epsilon.
///
/// @note Plane is 3D only, so this function uses template <class T>.
///
/// @param point The point to test.
/// @param plane The plane to test against.
/// @param epsilon The tolerance for the distance check.
/// @return true if the point is within epsilon of the plane.
template <class T>
inline bool pointOnPlane(const Vector<T, 3>& point, const Plane<T>& plane,
                         T epsilon) {
  return std::abs(plane.signedDistance(point)) < epsilon;
}

/// @brief Test whether a ray hits a triangle, from either side.
///
/// @param ray The ray to test. Its direction does not have to be normalized.
/// @param triangle The triangle to test against.
/// @param t_out If non-null, receives the intersection parameter t where the
///        hit point is ray.origin + t * ray.direction.
/// @return true if the ray hits. A ray parallel to the triangle never does.
template <class T>
inline bool rayIntersectsTriangle(const Ray<T, 3>& ray,
                                  const Triangle<T, 3>& triangle,
                                  T* t_out = nullptr) {
  // Moller-Trumbore: solve for t and two barycentric coordinates.
  const Vector<T, 3> ab = triangle.b - triangle.a;
  const Vector<T, 3> ac = triangle.c - triangle.a;
  const Vector<T, 3> p = cross(ray.direction, ac);
  const T determinant = dot(ab, p);
  const T scale =
      std::sqrt(cross(ab, ac).lengthSquared() * ray.direction.lengthSquared());
  if (std::abs(determinant) <= std::numeric_limits<T>::epsilon() * scale) {
    return false;
  }
  const Vector<T, 3> offset = ray.origin - triangle.a;
  const T v = dot(offset, p) / determinant;
  if (v < static_cast<T>(0) || v > static_cast<T>(1)) {
    return false;
  }
  const Vector<T, 3> q = cross(offset, ab);
  const T w = dot(ray.direction, q) / determinant;
  if (w < static_cast<T>(0) || v + w > static_cast<T>(1)) {
    return false;
  }
  const T t = dot(ac, q) / determinant;
  if (t < static_cast<T>(0)) {
    return false;
  }
  if (t_out) {
    *t_out = t;
  }
  return true;
}

/// @brief Test whether a ray hits a capsule.
///
/// @param ray The ray to test. Its direction does not have to be normalized.
/// @param capsule The capsule to test against.
/// @param t_out If non-null, receives the nearest non-negative parameter that
///        is on or inside the capsule, which is 0 for a ray that starts inside.
/// @return true if the ray hits the capsule.
template <class T, int N>
inline bool rayIntersectsCapsule(const Ray<T, N>& ray,
                                 const Capsule<T, N>& capsule,
                                 T* t_out = nullptr) {
  if (capsule.contains(ray.origin)) {
    if (t_out) {
      *t_out = static_cast<T>(0);
    }
    return true;
  }
  // The surface is two spheres and the side of a cylinder. The origin is
  // outside of all of them, so the first one that is hit is the entry point.
  T nearest = std::numeric_limits<T>::infinity();
  T t = static_cast<T>(0);
  for (const Vector<T, N>& end : {capsule.start, capsule.end}) {
    if (rayIntersectsSphere(ray, Sphere<T, N>(end, capsule.radius), &t)) {
      nearest = std::min(nearest, t);
    }
  }
  const Vector<T, N> axis = capsule.end - capsule.start;
  const T axis_squared = axis.lengthSquared();
  if (axis_squared > static_cast<T>(0)) {
    // Without the part along the axis, the cylinder is a sphere.
    const Vector<T, N> offset = ray.origin - capsule.start;
    const T offset_along = dot(offset, axis) / axis_squared;
    const T direction_along = dot(ray.direction, axis) / axis_squared;
    const Ray<T, N> flat(offset - axis * offset_along,
                         ray.direction - axis * direction_along);
    const Sphere<T, N> cross_section(Vector<T, N>(static_cast<T>(0)),
                                     capsule.radius);
    if (rayIntersectsSphere(flat, cross_section, &t)) {
      const T along = offset_along + t * direction_along;
      if (along >= static_cast<T>(0) && along <= static_cast<T>(1)) {
        nearest = std::min(nearest, t);
      }
    }
  }
  if (nearest == std::numeric_limits<T>::infinity()) {
    return false;
  }
  if (t_out) {
    *t_out = nearest;
  }
  return true;
}

/// @brief Test whether a ray hits an oriented box.
///
/// @param ray The ray to test. Its direction does not have to be normalized.
/// @param box The box to test against.
/// @param t_out If non-null, receives the nearest non-negative parameter that
///        is on or inside the box, which is 0 for a ray that starts inside.
/// @return true if the ray hits the box.
template <class T>
inline bool rayIntersectsOrientedBox(const Ray<T, 3>& ray,
                                     const OrientedBox<T>& box,
                                     T* t_out = nullptr) {
  return rayIntersectsAABB(
      Ray<T, 3>(box.toLocal(ray.origin),
                box.rotation.inverse().rotate(ray.direction)),
      box.localBounds(), t_out);
}

/// @brief Calculate the squared distance between two line segments.
///
/// @param a First segment. It may have no length.
/// @param b Second segment. It may have no length.
/// @return Squared distance between their nearest points.
template <class T, int N>
constexpr T segmentDistanceSquared(const LineSegment<T, N>& a,
                                   const LineSegment<T, N>& b) {
  const T zero = static_cast<T>(0);
  const T one = static_cast<T>(1);
  const Vector<T, N> d1 = a.end - a.start;
  const Vector<T, N> d2 = b.end - b.start;
  const Vector<T, N> offset = a.start - b.start;
  const T d1_squared = dot(d1, d1);
  const T d2_squared = dot(d2, d2);
  // Start with the ends of each segment against the other one, which covers
  // parallel segments and nearest points at an end.
  const auto to = [](const LineSegment<T, N>& segment, const Vector<T, N>& p) {
    return Vector<T, N>::distanceSquared(segment.closestPoint(p), p);
  };
  T best =
      std::min({to(a, b.start), to(a, b.end), to(b, a.start), to(b, a.end)});
  // Otherwise the nearest points are inside both segments.
  const T d1_d2 = dot(d1, d2);
  const T denominator = d1_squared * d2_squared - d1_d2 * d1_d2;
  if (denominator > zero) {
    const T d1_offset = dot(d1, offset);
    const T d2_offset = dot(d2, offset);
    const T s = (d1_d2 * d2_offset - d1_offset * d2_squared) / denominator;
    const T t = (d1_squared * d2_offset - d1_d2 * d1_offset) / denominator;
    if (s >= zero && s <= one && t >= zero && t <= one) {
      best = std::min(best, (offset + d1 * s - d2 * t).lengthSquared());
    }
  }
  return best;
}

/// @brief Test whether two capsules overlap or touch.
template <class T, int N>
constexpr bool capsuleIntersectsCapsule(const Capsule<T, N>& a,
                                        const Capsule<T, N>& b) {
  const T radii = a.radius + b.radius;
  return segmentDistanceSquared(LineSegment<T, N>(a.start, a.end),
                                LineSegment<T, N>(b.start, b.end))
         <= radii * radii;
}

/// @brief Test whether a sphere and a capsule overlap or touch.
template <class T, int N>
constexpr bool sphereIntersectsCapsule(const Sphere<T, N>& sphere,
                                       const Capsule<T, N>& capsule) {
  return Capsule<T, N>(capsule.start, capsule.end,
                       capsule.radius + sphere.radius)
      .contains(sphere.center);
}

/// @brief Test whether a sphere and a triangle overlap or touch.
template <class T, int N>
constexpr bool sphereIntersectsTriangle(const Sphere<T, N>& sphere,
                                        const Triangle<T, N>& triangle) {
  return sphere.contains(triangle.closestPoint(sphere.center));
}

/// @brief Test whether a sphere and an oriented box overlap or touch.
template <class T>
constexpr bool sphereIntersectsOrientedBox(const Sphere<T, 3>& sphere,
                                           const OrientedBox<T>& box) {
  return sphereIntersectsAABB(
      Sphere<T, 3>(box.toLocal(sphere.center), sphere.radius),
      box.localBounds());
}

/// @brief Test whether two oriented boxes overlap or touch.
template <class T>
constexpr bool orientedBoxIntersectsOrientedBox(const OrientedBox<T>& a,
                                                const OrientedBox<T>& b) {
  return a.intersects(b);
}

/// @}

}  // namespace mathkata

#if defined(_MSC_VER)
#pragma warning(pop)
#endif

#endif  // MATHKATA_INTERSECTIONS_H_
