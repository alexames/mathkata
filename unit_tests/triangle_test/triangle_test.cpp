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
#include "mathkata/triangle.h"

#include <cmath>
#include <cstdio>
#include <random>

#include "gtest/gtest.h"
#include "mathkata/intersections.h"

using mathkata::Capsule;
using mathkata::LineSegment;
using mathkata::Ray;
using mathkata::Sphere;
using mathkata::Triangle;
using mathkata::Vector;

template <class T>
class TriangleTests : public ::testing::Test {
 protected:
  using Vec3 = Vector<T, 3>;
  static constexpr T kTolerance = std::is_same_v<T, float> ? T(1e-4) : T(1e-10);

  Vec3 randomPoint() { return Vec3(dist_(rng_), dist_(rng_), dist_(rng_)); }

 private:
  std::mt19937 rng_{1234};
  std::uniform_real_distribution<T> dist_{T(-4), T(4)};
};

using ScalarTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(TriangleTests, ScalarTypes);

TYPED_TEST(TriangleTests, Properties) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Triangle<T, 3> t(Vec3(0, 0, 0), Vec3(3, 0, 0), Vec3(0, 6, 0));
  EXPECT_NEAR(t.area(), T(9), this->kTolerance);
  EXPECT_TRUE(approxEqual(t.normal(), Vec3(0, 0, 1), this->kTolerance));
  EXPECT_TRUE(approxEqual(t.center(), Vec3(1, 2, 0), this->kTolerance));
  EXPECT_TRUE(approxEqual(t.barycentric(Vec3(1, 2, 5)), Vec3(1, 1, 1) / T(3),
                          this->kTolerance));
  EXPECT_EQ(t, t);
  EXPECT_NE(t, (Triangle<T, 3>(t.b, t.a, t.c)));
}

// Compare with a search over the whole triangle.
TYPED_TEST(TriangleTests, ClosestPointIsNearest) {
  using T = TypeParam;
  constexpr int kSteps = 40;
  for (int n = 0; n < 200; ++n) {
    const Triangle<T, 3> t(this->randomPoint(), this->randomPoint(),
                           this->randomPoint());
    const auto point = this->randomPoint();
    const auto closest = t.closestPoint(point);
    const T distance = (closest - point).length();
    T best = T(1000);
    for (int i = 0; i <= kSteps; ++i) {
      for (int j = 0; i + j <= kSteps; ++j) {
        const auto p =
            t.a + (t.b - t.a) * (T(i) / kSteps) + (t.c - t.a) * (T(j) / kSteps);
        best = std::min(best, (p - point).length());
      }
    }
    ASSERT_LE(distance, best + this->kTolerance);
    ASSERT_GE(distance, best - T(0.3));
    const auto weights = t.barycentric(closest);
    for (int i = 0; i < 3; ++i) ASSERT_GE(weights[i], T(-0.01));
  }
}

TYPED_TEST(TriangleTests, RayHits) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  int hits = 0;
  for (int n = 0; n < 500; ++n) {
    const Triangle<T, 3> t(this->randomPoint(), this->randomPoint(),
                           this->randomPoint());
    const auto origin = this->randomPoint();
    const auto target = this->randomPoint();
    // Where the ray crosses the plane decides what the answer should be.
    const Vec3 on_plane = t.a + (t.b - t.a) * T(0.3) + (t.c - t.a) * T(0.3);
    const Vec3 off_side = t.a + (t.b - t.a) * T(0.7) + (t.c - t.a) * T(0.7);
    T distance = 0;
    ASSERT_TRUE(rayIntersectsTriangle(Ray<T, 3>(origin, on_plane - origin), t,
                                      &distance));
    ASSERT_NEAR(distance, T(1), T(0.01));
    ASSERT_FALSE(
        rayIntersectsTriangle(Ray<T, 3>(origin, off_side - origin), t));
    ASSERT_FALSE(
        rayIntersectsTriangle(Ray<T, 3>(origin, origin - on_plane), t));
    hits += rayIntersectsTriangle(Ray<T, 3>(origin, target - origin), t);
  }
  EXPECT_GT(hits, 0);
  const Triangle<T, 3> flat(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0));
  EXPECT_FALSE(rayIntersectsTriangle(
      Ray<T, 3>(Vec3(-1, T(0.2), 0), Vec3(1, 0, 0)), flat));
}

TYPED_TEST(TriangleTests, SphereOverlap) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Triangle<T, 3> t(Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(0, 4, 0));
  EXPECT_TRUE(sphereIntersectsTriangle(Sphere<T, 3>(Vec3(1, 1, 1), T(1.1)), t));
  EXPECT_FALSE(
      sphereIntersectsTriangle(Sphere<T, 3>(Vec3(1, 1, 1), T(0.9)), t));
  EXPECT_FALSE(sphereIntersectsTriangle(Sphere<T, 3>(Vec3(4, 4, 0), T(2)), t));
}

// March along the ray to find the entry point.
TYPED_TEST(TriangleTests, RayEntersCapsule) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  int hits = 0;
  for (int n = 0; n < 300; ++n) {
    const Capsule<T, 3> capsule(this->randomPoint(), this->randomPoint(), T(1));
    const Vec3 origin = this->randomPoint() * T(2);
    const Vec3 direction = (this->randomPoint() - origin).normalized();
    T t = 0;
    const bool hit =
        rayIntersectsCapsule(Ray<T, 3>(origin, direction), capsule, &t);
    T marched = T(-1);
    for (int i = 0; i < 3000 && marched < T(0); ++i) {
      if (capsule.contains(origin + direction * (T(i) * T(0.01)))) {
        marched = T(i) * T(0.01);
      }
    }
    if (marched >= T(0)) {
      ASSERT_TRUE(hit) << n;
      ASSERT_NEAR(t, marched, T(0.0101)) << n;
      ++hits;
    } else if (hit) {
      // Only a grazing hit can be missed by the steps.
      const Capsule<T, 3> smaller(capsule.start, capsule.end, T(0.99));
      ASSERT_FALSE(rayIntersectsCapsule(Ray<T, 3>(origin, direction), smaller));
    }
  }
  EXPECT_GT(hits, 50);
  EXPECT_LT(hits, 300);
}

TYPED_TEST(TriangleTests, SegmentDistance) {
  using T = TypeParam;
  using Segment = LineSegment<T, 3>;
  constexpr int kSteps = 60;
  for (int n = 0; n < 200; ++n) {
    const Segment a(this->randomPoint(), this->randomPoint());
    const Segment b(this->randomPoint(), this->randomPoint());
    const T distance = std::sqrt(segmentDistanceSquared(a, b));
    T best = T(1000);
    for (int i = 0; i <= kSteps; ++i) {
      const auto p = a.start + (a.end - a.start) * (T(i) / kSteps);
      best = std::min(best, (b.closestPoint(p) - p).length());
    }
    ASSERT_LE(distance, best + this->kTolerance);
    ASSERT_GE(distance, best - T(0.15));
  }
}

TYPED_TEST(TriangleTests, CapsuleOverlap) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Capsule<T, 3> a(Vec3(-2, 0, 0), Vec3(2, 0, 0), T(0.5));
  const Capsule<T, 3> crossing(Vec3(0, -2, T(0.9)), Vec3(0, 2, T(0.9)), T(0.5));
  const Capsule<T, 3> above(Vec3(0, -2, T(1.1)), Vec3(0, 2, T(1.1)), T(0.5));
  const Capsule<T, 3> parallel(Vec3(-1, T(0.9), 0), Vec3(5, T(0.9), 0), T(0.5));
  EXPECT_TRUE(capsuleIntersectsCapsule(a, crossing));
  EXPECT_FALSE(capsuleIntersectsCapsule(a, above));
  EXPECT_TRUE(capsuleIntersectsCapsule(a, parallel));
  EXPECT_TRUE(sphereIntersectsCapsule(Sphere<T, 3>(Vec3(3, 0, 0), T(0.6)), a));
  EXPECT_FALSE(sphereIntersectsCapsule(Sphere<T, 3>(Vec3(3, 0, 0), T(0.4)), a));
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
