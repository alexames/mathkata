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
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

#include "gtest/gtest.h"
#include "mathkata/frustum.h"
#include "mathkata/glsl_mappings.h"
#include "mathkata/hlsl_mappings.h"
#include "mathkata/intersections.h"

// Tests for bounding volumes, geometric queries and conversions. Most compare
// against a slower method that is easy to check by eye.

using mathkata::AABB;
using mathkata::Capsule;
using mathkata::Color;
using mathkata::EulerOrder;
using mathkata::Frustum;
using mathkata::Line;
using mathkata::LineSegment;
using mathkata::Matrix;
using mathkata::OrientedBox;
using mathkata::Plane;
using mathkata::Quaternion;
using mathkata::Ray;
using mathkata::RayHit;
using mathkata::Sphere;
using mathkata::Transform;
using mathkata::Triangle;
using mathkata::Vector;

template <class T>
class QueryTests : public ::testing::Test {
 protected:
  using Vec3 = Vector<T, 3>;
  static constexpr T kTolerance = std::is_same_v<T, float> ? T(2e-4) : T(1e-9);

  T random(T low, T high) {
    return std::uniform_real_distribution<T>(low, high)(rng_);
  }
  Vec3 randomPoint(T size) {
    return Vec3(random(-size, size), random(-size, size), random(-size, size));
  }
  Quaternion<T> randomRotation() {
    return Quaternion<T>::fromAngleAxis(random(-3, 3),
                                        randomPoint(1) + Vec3(0, 0, T(1.5)));
  }
  AABB<T, 3> randomAABB() {
    return AABB<T, 3>::fromCenterExtents(randomPoint(2),
                                         abs(randomPoint(1)) + T(0.1));
  }
  OrientedBox<T> randomOrientedBox() {
    return OrientedBox<T>(randomPoint(2), abs(randomPoint(1)) + T(0.1),
                          randomRotation());
  }
  static void expectNear(const Vec3& a, const Vec3& b, T tolerance) {
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(a[i], b[i], tolerance) << i;
  }
  static void expectSameRotation(const Quaternion<T>& a,
                                 const Quaternion<T>& b) {
    EXPECT_NEAR(std::abs(Quaternion<T>::dotProduct(a, b)), T(1), kTolerance);
  }

  std::mt19937 rng_{99};
};

using ScalarTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(QueryTests, ScalarTypes);

TYPED_TEST(QueryTests, MatrixConversionAndColumns) {
  using T = TypeParam;
  const Matrix<int, 2, 3> ints(Vector<int, 2>(1, 2), Vector<int, 2>(3, 4),
                               Vector<int, 2>(5, 6));
  const Matrix<T, 2, 3> converted(ints);
  EXPECT_EQ(converted(1, 2), T(6));
  EXPECT_EQ((Matrix<int, 2, 3>(converted)), ints);
  EXPECT_EQ((Matrix<T, 2>(Vector<T, 2>(1, 2), Vector<T, 2>(3, 4))),
            (Matrix<T, 2>(1, 2, 3, 4)));
  EXPECT_EQ((Matrix<T, 3>(Vector<T, 3>(1, 2, 3), Vector<T, 3>(4, 5, 6),
                          Vector<T, 3>(7, 8, 9))),
            (Matrix<T, 3>(1, 2, 3, 4, 5, 6, 7, 8, 9)));
}

TYPED_TEST(QueryTests, AffineTransforms) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  using Mat4 = Matrix<T, 4>;
  for (int i = 0; i < 100; ++i) {
    const Mat4 a = Transform<T>(this->randomPoint(5), this->randomRotation(),
                                Vec3(1, 2, T(-0.5)))
                       .toMatrix();
    const Mat4 b =
        Transform<T>(this->randomPoint(5), this->randomRotation(), Vec3(T(3)))
            .toMatrix();
    const auto affine_a = Mat4::toAffineTransform(a);
    const auto affine_b = Mat4::toAffineTransform(b);
    const Vec3 p = this->randomPoint(3);
    this->expectNear(affineTransformPoint(affine_a, p), a * p,
                     this->kTolerance);
    this->expectNear(
        affineTransformPoint(affineMultiply(affine_a, affine_b), p),
        a * (b * p), this->kTolerance);
    auto inverse = Matrix<T, 4, 3>::uninitialized();
    ASSERT_TRUE(affineInverse(affine_a, &inverse));
    this->expectNear(affineTransformPoint(inverse, a * p), p, this->kTolerance);
  }
  auto unused = Matrix<T, 4, 3>::uninitialized();
  EXPECT_FALSE(affineInverse(Matrix<T, 4, 3>(T(0)), &unused));
}

TYPED_TEST(QueryTests, BoundsFromPoints) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  EXPECT_TRUE((AABB<T, 3>::empty().isEmpty()));
  EXPECT_TRUE((AABB<int, 2>::empty().isEmpty()));
  EXPECT_TRUE((AABB<T, 3>::fromPoints({}).isEmpty()));
  for (int i = 0; i < 200; ++i) {
    std::vector<Vec3> points;
    for (int j = 0; j <= i % 20; ++j) points.push_back(this->randomPoint(10));
    const auto box = AABB<T, 3>::fromPoints(points);
    const auto sphere = Sphere<T, 3>::fromPoints(points);
    T widest = 0;
    for (const Vec3& p : points) {
      EXPECT_TRUE(box.contains(p));
      EXPECT_TRUE(sphere.contains(p));
      for (const Vec3& q : points) widest = std::max(widest, (p - q).length());
    }
    // No sphere can be smaller than half of the widest distance.
    EXPECT_LE(sphere.radius, widest * T(0.7) + this->kTolerance);
    for (int axis = 0; axis < 3; ++axis) {
      EXPECT_TRUE(std::any_of(points.begin(), points.end(), [&](const Vec3& p) {
        return p[axis] == box.min[axis];
      }));
    }
  }
}

TYPED_TEST(QueryTests, SegmentToBoxDistance) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (int i = 0; i < 300; ++i) {
    const AABB<T, 3> box = this->randomAABB();
    const Vec3 start = this->randomPoint(4);
    const LineSegment<T, 3> segment(start,
                                    i % 10 == 0 ? start : this->randomPoint(4));
    T sampled = std::numeric_limits<T>::max();
    for (int j = 0; j <= 1000; ++j) {
      const Vec3 p =
          Vec3::lerp(segment.start, segment.end, static_cast<T>(j) / T(1000));
      sampled = std::min(sampled, Vec3::distance(p, box.closestPoint(p)));
    }
    const T distance = std::sqrt(segmentAABBDistanceSquared(segment, box));
    EXPECT_LE(distance, sampled + this->kTolerance);
    EXPECT_GE(distance, sampled - T(0.02));
    // A capsule that only just reaches, and one that only just does not.
    if (distance > T(0.01)) {
      const T near_radius = distance * T(0.99);
      const T far_radius = distance * T(1.01);
      using Cap = Capsule<T, 3>;
      EXPECT_FALSE(capsuleIntersectsAABB(
          Cap(segment.start, segment.end, near_radius), box));
      EXPECT_TRUE(capsuleIntersectsAABB(
          Cap(segment.start, segment.end, far_radius), box));
      // Moving both shapes together changes nothing.
      const Transform<T> move(this->randomPoint(3), this->randomRotation());
      const OrientedBox<T> moved(box, move);
      const Vec3 a = move.transformPoint(segment.start);
      const Vec3 b = move.transformPoint(segment.end);
      EXPECT_FALSE(capsuleIntersectsOrientedBox(Cap(a, b, near_radius), moved));
      EXPECT_TRUE(capsuleIntersectsOrientedBox(Cap(a, b, far_radius), moved));
    }
  }
}

// Cuts a triangle with each side of a box; something is left if they overlap.
template <class T>
bool clippedTriangleRemains(const Triangle<T, 3>& triangle,
                            const AABB<T, 3>& box) {
  std::vector<Vector<T, 3>> polygon = {triangle.a, triangle.b, triangle.c};
  for (int side = 0; side < 6; ++side) {
    const int axis = side / 2;
    const auto inside = [&](const Vector<T, 3>& p) {
      return side % 2 ? box.max[axis] - p[axis] : p[axis] - box.min[axis];
    };
    std::vector<Vector<T, 3>> kept;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const Vector<T, 3> p = polygon[i];
      const Vector<T, 3> q = polygon[(i + 1) % polygon.size()];
      const T dp = inside(p);
      const T dq = inside(q);
      if (dp >= 0) kept.push_back(p);
      if ((dp >= 0) != (dq >= 0))
        kept.push_back(p + (q - p) * (dp / (dp - dq)));
    }
    polygon = kept;
  }
  return !polygon.empty();
}

TYPED_TEST(QueryTests, TriangleBoxOverlap) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  int hits = 0;
  for (int i = 0; i < 3000; ++i) {
    const AABB<T, 3> box = this->randomAABB();
    const Vec3 a = this->randomPoint(4);
    const Vec3 b = this->randomPoint(4);
    // Some triangles are lines, which has to work too.
    const Triangle<T, 3> triangle(a, b, i % 10 ? this->randomPoint(4) : a);
    const bool hit = triangleIntersectsAABB(triangle, box);
    hits += hit;
    // Shapes that barely touch may go either way.
    const Vec3 margin(T(0.001));
    if (clippedTriangleRemains(
            triangle, AABB<T, 3>(box.min + margin, box.max - margin))) {
      EXPECT_TRUE(hit);
    }
    if (!clippedTriangleRemains(
            triangle, AABB<T, 3>(box.min - margin, box.max + margin))) {
      EXPECT_FALSE(hit);
      const Transform<T> move(this->randomPoint(3), this->randomRotation());
      EXPECT_FALSE(triangleIntersectsOrientedBox(
          Triangle<T, 3>(move.transformPoint(triangle.a),
                         move.transformPoint(triangle.b),
                         move.transformPoint(triangle.c)),
          OrientedBox<T>(AABB<T, 3>(box.min + margin, box.max - margin),
                         move)));
    }
  }
  EXPECT_GT(hits, 300);
  EXPECT_LT(hits, 2700);
  EXPECT_FALSE(triangleIntersectsAABB(
      Triangle<T, 3>(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0)),
      AABB<T, 3>::empty()));
}

TYPED_TEST(QueryTests, PlaneOverlap) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (int i = 0; i < 1000; ++i) {
    const Vec3 normal = this->randomPoint(3) + Vec3(0, 0, T(3.5));
    const auto plane = Plane<T>::fromPointNormal(this->randomPoint(2), normal);
    const OrientedBox<T> box = this->randomOrientedBox();
    T lowest = std::numeric_limits<T>::max();
    T highest = std::numeric_limits<T>::lowest();
    AABB<T, 3> bounds = AABB<T, 3>::empty();
    for (int corner = 0; corner < 8; ++corner) {
      const Vec3 local(box.extents.x * T(corner & 1 ? 1 : -1),
                       box.extents.y * T(corner & 2 ? 1 : -1),
                       box.extents.z * T(corner & 4 ? 1 : -1));
      const Vec3 p = box.center + box.rotation.rotate(local);
      bounds.expand(p);
      lowest = std::min(lowest, plane.signedDistance(p));
      highest = std::max(highest, plane.signedDistance(p));
    }
    if (std::abs(lowest) > T(0.01) && std::abs(highest) > T(0.01)) {
      EXPECT_EQ(planeIntersectsOrientedBox(plane, box),
                lowest < 0 && highest > 0);
    }
    EXPECT_TRUE(!planeIntersectsOrientedBox(plane, box)
                || planeIntersectsAABB(plane, bounds));
    const T distance = std::abs(plane.normalized().signedDistance(box.center));
    EXPECT_TRUE(planeIntersectsSphere(
        plane, Sphere<T, 3>(box.center, distance * T(1.01) + T(0.001))));
    EXPECT_FALSE(planeIntersectsSphere(
        plane, Sphere<T, 3>(box.center, distance * T(0.99) - T(0.001))));
  }
}

TYPED_TEST(QueryTests, SegmentHits) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  using Segment = LineSegment<T, 3>;
  const Segment through(Vec3(-4, 0, 0), Vec3(4, 0, 0));
  const Segment shorter(Vec3(-4, 0, 0), Vec3(-2, 0, 0));
  const Segment inside(Vec3(T(-0.1), 0, 0), Vec3(T(0.1), 0, 0));
  const AABB<T, 3> box(Vec3(T(-1)), Vec3(T(1)));
  const auto check = [&](auto test, bool solid) {
    T t = -1;
    EXPECT_TRUE(test(through, &t));
    EXPECT_NEAR(t, solid ? T(0.375) : T(0.5), this->kTolerance);
    t = -1;
    EXPECT_FALSE(test(shorter, &t));
    EXPECT_EQ(t, T(-1));
    EXPECT_TRUE(test(inside, &t));
    EXPECT_NEAR(t, solid ? T(0) : T(0.5), this->kTolerance);
    EXPECT_TRUE(test(inside, nullptr));
  };
  check(
      [&](const Segment& s, T* t) {
        return segmentIntersectsSphere(s, Sphere<T, 3>(Vec3(0, 0, 0), 1), t);
      },
      true);
  check(
      [&](const Segment& s, T* t) { return segmentIntersectsAABB(s, box, t); },
      true);
  check(
      [&](const Segment& s, T* t) {
        return segmentIntersectsOrientedBox(s, OrientedBox<T>(box), t);
      },
      true);
  check(
      [&](const Segment& s, T* t) {
        return segmentIntersectsCapsule(
            s, Capsule<T, 3>(Vec3(0, -2, 0), Vec3(0, 2, 0), 1), t);
      },
      true);
  check(
      [&](const Segment& s, T* t) {
        return segmentIntersectsPlane(s, Plane<T>(Vec3(1, 0, 0), 0), t);
      },
      false);
  check(
      [&](const Segment& s, T* t) {
        return segmentIntersectsTriangle(
            s, Triangle<T, 3>(Vec3(0, -1, -1), Vec3(0, 1, -1), Vec3(0, 0, 2)),
            t);
      },
      false);
}

TYPED_TEST(QueryTests, RaycastNormals) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Vec3 zero(0, 0, 0);
  int hits = 0;
  for (int i = 0; i < 3000; ++i) {
    const OrientedBox<T> box = this->randomOrientedBox();
    const Sphere<T, 3> sphere(this->randomPoint(2), this->random(T(0.5), 1));
    const Capsule<T, 3> capsule(this->randomPoint(2), this->randomPoint(2),
                                this->random(T(0.5), 1));
    // All of the shapes are near the middle, so aim there.
    const Vec3 origin = this->randomPoint(6);
    const Ray<T, 3> ray(origin, this->randomPoint(2) - origin);
    T t = 0;
    if (const auto hit = raycast(ray, box)) {
      ASSERT_TRUE(rayIntersectsOrientedBox(ray, box, &t));
      EXPECT_EQ(hit->t, t);
      if (box.contains(ray.origin)) {
        EXPECT_EQ(hit->normal, zero);
      } else {
        ++hits;
        // Stepping along the normal has to leave the box.
        EXPECT_NEAR(hit->normal.length(), T(1), this->kTolerance);
        const Vec3 p = ray.pointAt(hit->t);
        EXPECT_FALSE(box.contains(p + hit->normal * T(0.01)));
        EXPECT_NEAR(Vec3::distance(box.closestPoint(p + hit->normal), p), T(0),
                    this->kTolerance * 10);
      }
    }
    if (const auto hit = raycast(ray, sphere)) {
      this->expectNear(sphere.center + hit->normal * sphere.radius,
                       ray.pointAt(hit->t), this->kTolerance * 10);
    }
    if (const auto hit = raycast(ray, capsule)) {
      if (!capsule.contains(ray.origin)) {
        const Vec3 p = ray.pointAt(hit->t);
        EXPECT_LE(dot(hit->normal, ray.direction), this->kTolerance);
        EXPECT_FALSE(capsule.contains(p + hit->normal * T(0.01)));
      } else {
        EXPECT_EQ(hit->normal, zero);
      }
    }
  }
  EXPECT_GT(hits, 100);

  // Either side of a flat shape points back at the ray.
  const Plane<T> plane(Vec3(0, 0, 2), 0);
  const Triangle<T, 3> triangle(Vec3(-1, -1, 0), Vec3(1, -1, 0), Vec3(0, 1, 0));
  for (const T side : {T(1), T(-1)}) {
    const Ray<T, 3> ray(Vec3(0, 0, side), Vec3(0, 0, -side));
    ASSERT_TRUE(raycast(ray, plane) && raycast(ray, triangle));
    EXPECT_EQ(raycast(ray, plane)->normal, Vec3(0, 0, side));
    EXPECT_EQ(raycast(ray, triangle)->normal, Vec3(0, 0, side));
  }
  EXPECT_FALSE(raycast(Ray<T, 3>(Vec3(0, 0, 1), Vec3(0, 0, 1)), plane));
  // A ray that starts on the surface and goes in still has a normal.
  const AABB<T, 3> unit(Vec3(0, 0, 0), Vec3(1, 1, 1));
  const auto touching =
      raycast(Ray<T, 3>(Vec3(0, T(0.5), T(0.5)), Vec3(1, 0, 0)), unit);
  ASSERT_TRUE(touching);
  EXPECT_EQ(touching->normal, Vec3(-1, 0, 0));
}

TYPED_TEST(QueryTests, FrustumQueries) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  using Mat4 = Matrix<T, 4>;
  const Mat4 vp = Mat4::perspective(1, T(1.5), T(0.5), 20)
                  * Mat4::lookAt(Vec3(1, 0, 0), Vec3(5, 2, 3), Vec3(0, 1, 0));
  const auto frustum = Frustum<T>::fromViewProjection(vp);
  const auto corners = frustum.corners();
  const T tolerance = std::is_same_v<T, float> ? T(2e-3) : T(1e-9);
  for (int i = 0; i < 8; ++i) {
    const Vec3 ndc = vp * corners[static_cast<std::size_t>(i)];
    const bool right = i % 4 == 1 || i % 4 == 2;
    this->expectNear(
        ndc,
        Vec3(T(right ? 1 : -1), T(i % 4 >= 2 ? 1 : -1), T(i >= 4 ? 1 : -1)),
        tolerance);
  }
  int outside = 0;
  for (int i = 0; i < 1000; ++i) {
    OrientedBox<T> box = this->randomOrientedBox();
    box.center = this->randomPoint(12);
    const Capsule<T, 3> capsule(box.center, box.center + this->randomPoint(3),
                                T(0.5));
    // The point nearest to the middle is in the shape; if it is visible, the
    // shape must be reported.
    const Vec3 inside = box.center + this->randomPoint(T(0.05));
    if (frustum.containsPoint(inside)) {
      EXPECT_TRUE(frustum.intersectsOrientedBox(box));
      EXPECT_TRUE(frustum.intersectsCapsule(capsule));
    }
    outside += !frustum.intersectsOrientedBox(box)
               && !frustum.intersectsCapsule(capsule);
    EXPECT_EQ(frustum.intersectsOrientedBox(OrientedBox<T>(box.bounds())),
              frustum.intersectsAABB(box.bounds()));
  }
  EXPECT_GT(outside, 100);
}

TYPED_TEST(QueryTests, EulerOrders) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  using Quat = Quaternion<T>;
  struct Case {
    EulerOrder order;
    int axes[3];
  };
  const Case cases[] = {
      {EulerOrder::kXYZ, {0, 1, 2}}, {EulerOrder::kXZY, {0, 2, 1}},
      {EulerOrder::kYXZ, {1, 0, 2}}, {EulerOrder::kYZX, {1, 2, 0}},
      {EulerOrder::kZXY, {2, 0, 1}}, {EulerOrder::kZYX, {2, 1, 0}}};
  const T angle_tolerance = std::is_same_v<T, float> ? T(4e-3) : T(1e-7);
  for (const Case& c : cases) {
    for (int i = 0; i < 200; ++i) {
      Vec3 angles = this->randomPoint(3);
      // Every few rounds, lock the middle axis.
      if (i % 5 == 0) {
        angles[c.axes[1]] = std::numbers::pi_v<T> / T(i % 2 ? 2 : -2);
      }
      const Quat q = Quat::fromEulerAngles(angles, c.order);
      // Rotating about one axis after the other must do the same.
      Vec3 expected = this->randomPoint(1);
      const Vec3 rotated = q.rotate(expected);
      for (const int axis : c.axes) {
        Vec3 unit(0, 0, 0);
        unit[axis] = 1;
        expected = Quat::fromAngleAxis(angles[axis], unit).rotate(expected);
      }
      this->expectNear(rotated, expected, this->kTolerance);
      EXPECT_LT(
          Quat::angle(Quat::fromEulerAngles(q.toEulerAngles(c.order), c.order),
                      q),
          angle_tolerance);
      if (c.order == EulerOrder::kXYZ) {
        this->expectSameRotation(q, Quat::fromEulerAngles(angles));
      }
    }
  }
}

TYPED_TEST(QueryTests, QuaternionAngleAndSwingTwist) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  using Quat = Quaternion<T>;
  for (int i = 0; i < 300; ++i) {
    const Quat q = this->randomRotation().normalized();
    const Vec3 axis = (this->randomPoint(1) + Vec3(0, 0, T(1.5))).normalized();
    const T angle = this->random(0, 3);
    const Quat turned = q * Quat::fromAngleAxis(angle, axis);
    EXPECT_NEAR(Quat::angle(q, turned), angle, this->kTolerance);
    EXPECT_NEAR(Quat::angle(q, -turned), angle, this->kTolerance);
    auto swing = Quat::uninitialized();
    auto twist = Quat::uninitialized();
    q.toSwingTwist(axis, &swing, &twist);
    this->expectSameRotation(swing * twist, q);
    // The twist keeps the axis; the swing does not turn about it.
    this->expectNear(twist.rotate(axis), axis, this->kTolerance);
    EXPECT_NEAR(dot(swing.vector(), axis), T(0), this->kTolerance);
  }
  EXPECT_NEAR(
      Quat::angle(Quat::identity, Quat::fromAngleAxis(T(1e-4), Vec3(1, 0, 0))),
      T(1e-4), T(1e-6));
  auto swing = Quat::uninitialized();
  auto twist = Quat::uninitialized();
  const Quat reversed(0, 1, 0, 0);
  reversed.toSwingTwist(Vec3(0, 0, 1), &swing, &twist);
  EXPECT_EQ(twist, Quat::identity);
  EXPECT_EQ(swing, reversed);
}

TYPED_TEST(QueryTests, TransformComposeAndLerp) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Transform<T> a(Vec3(1, 2, 3), this->randomRotation(), Vec3(T(2)));
  const Transform<T> b(Vec3(3, 2, 1), this->randomRotation(), Vec3(T(4)));
  Transform<T> c = a;
  c *= b;
  EXPECT_EQ(c, a * b);
  c *= c;
  EXPECT_EQ(c, (a * b) * (a * b));
  const auto middle = Transform<T>::lerp(a, b, T(0.5));
  this->expectNear(middle.position, Vec3(2, 2, 2), this->kTolerance);
  this->expectNear(middle.scale, Vec3(T(3)), this->kTolerance);
  EXPECT_NEAR(Quaternion<T>::angle(a.rotation, middle.rotation),
              Quaternion<T>::angle(middle.rotation, b.rotation),
              this->kTolerance);
  this->expectSameRotation(Transform<T>::lerp(a, b, 1).rotation, b.rotation);
}

TYPED_TEST(QueryTests, ClosestPointOnRayAndLine) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Vec3 origin(1, 1, 1);
  const Vec3 direction(0, 3, 0);
  const Ray<T, 3> ray(origin, direction);
  const Line<T, 3> line(origin, direction);
  this->expectNear(ray.closestPoint(Vec3(4, 5, 6)), Vec3(1, 5, 1),
                   this->kTolerance);
  this->expectNear(line.closestPoint(Vec3(4, 5, 6)), Vec3(1, 5, 1),
                   this->kTolerance);
  EXPECT_EQ(ray.closestPoint(Vec3(4, -5, 6)), origin);
  this->expectNear(line.closestPoint(Vec3(4, -5, 6)), Vec3(1, -5, 1),
                   this->kTolerance);
  EXPECT_EQ((Ray<T, 3>(origin, Vec3(0, 0, 0)).closestPoint(Vec3(4, 5, 6))),
            origin);
}

TYPED_TEST(QueryTests, PlaneTransform) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (int i = 0; i < 100; ++i) {
    const Matrix<T, 4> m =
        Transform<T>(this->randomPoint(3), this->randomRotation(),
                     Vec3(1, 2, T(0.5)))
            .toMatrix();
    const Vec3 a = this->randomPoint(2);
    const Vec3 b = a + Vec3(1, 0, T(0.2));
    const Vec3 c = a + Vec3(0, 1, T(-0.3));
    const Plane<T> plane = Plane<T>::fromPoints(a, b, c);
    const Plane<T> moved = plane.transformed(m);
    EXPECT_NEAR(moved.normal.length(), T(1), this->kTolerance);
    for (const Vec3& p : {a, b, c}) {
      EXPECT_NEAR(moved.signedDistance(m * p), T(0), this->kTolerance);
    }
    // A point in front of the plane stays in front.
    EXPECT_GT(moved.signedDistance(m * (a + plane.normal)), T(0));
  }
}

class ColorQueryTests : public ::testing::Test {};

TEST_F(ColorQueryTests, LinearRoundTripAndLerp) {
  for (int i = 0; i < 256; ++i) {
    const auto v = static_cast<uint8_t>(i);
    const Color c(v, v, v, v);
    EXPECT_EQ(Color::fromLinear(c.toLinear()), c);
  }
  EXPECT_NEAR(Color(188, 0, 0).toLinear().x, 0.503f, 1e-3f);
  static_assert(lerp(Color::Black, Color::White, 0.5f) == Color(128, 128, 128));
  EXPECT_EQ(lerp(Color::Red, Color::Transparent, 1.0f), Color::Transparent);
  EXPECT_EQ(lerp(Color::Red, Color::Blue, 0.0f), Color::Red);
}

TEST_F(ColorQueryTests, Aliases) {
  static_assert(std::is_same_v<mathkata::ivec3, mathkata::int3>);
  static_assert(std::is_same_v<mathkata::uvec4, mathkata::uint4>);
  static_assert(std::is_same_v<mathkata::dvec2, mathkata::double2>);
  static_assert(std::is_same_v<mathkata::dmat4, mathkata::double4x4>);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
