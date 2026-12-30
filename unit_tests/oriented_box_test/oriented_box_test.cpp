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
#include "mathkata/oriented_box.h"

#include <cmath>
#include <cstdio>
#include <numbers>
#include <random>

#include "gtest/gtest.h"
#include "mathkata/intersections.h"

using mathkata::AABB;
using mathkata::Matrix;
using mathkata::OrientedBox;
using mathkata::Quaternion;
using mathkata::Ray;
using mathkata::Sphere;
using mathkata::Transform;
using mathkata::Vector;

template <class T>
class OrientedBoxTests : public ::testing::Test {
 protected:
  using Vec3 = Vector<T, 3>;
  static constexpr T kTolerance = std::is_same_v<T, float> ? T(1e-4) : T(1e-10);

  Vec3 randomPoint(T size) {
    std::uniform_real_distribution<T> dist(-size, size);
    return Vec3(dist(rng_), dist(rng_), dist(rng_));
  }

  OrientedBox<T> randomBox() {
    return OrientedBox<T>(
        randomPoint(T(2)), abs(randomPoint(T(1))) + T(0.2),
        Quaternion<T>::fromAngleAxis(randomPoint(T(3)).x,
                                     randomPoint(T(1)).normalized()));
  }

  std::mt19937 rng_{1234};
};

using ScalarTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(OrientedBoxTests, ScalarTypes);

TYPED_TEST(OrientedBoxTests, FromTransformedAABB) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const AABB<T, 3> box(Vec3(-1, 0, 1), Vec3(3, 1, 2));
  const Transform<T> t(
      Vec3(1, 2, 3),
      Quaternion<T>::fromAngleAxis(T(0.7), Vec3(1, 1, 0).normalized()),
      Vec3(1, -4, T(0.5)));
  const OrientedBox<T> oriented(box, t);
  const auto bounds = oriented.bounds();
  const auto transformed = box.transformed(t.toMatrix());
  EXPECT_TRUE(approxEqual(bounds.min, transformed.min, this->kTolerance));
  EXPECT_TRUE(approxEqual(bounds.max, transformed.max, this->kTolerance));

  // The bounds have to be exactly those of the transformed corners.
  Vec3 low = t.transformPoint(box.min);
  Vec3 high = low;
  for (int i = 0; i < 8; ++i) {
    const Vec3 corner((i & 1 ? box.max : box.min).x,
                      (i & 2 ? box.max : box.min).y,
                      (i & 4 ? box.max : box.min).z);
    const Vec3 p = t.transformPoint(corner);
    low = Vec3::min(low, p);
    high = Vec3::max(high, p);
    EXPECT_NEAR((oriented.closestPoint(p) - p).length(), T(0),
                this->kTolerance);
  }
  EXPECT_TRUE(approxEqual(bounds.min, low, this->kTolerance));
  EXPECT_TRUE(approxEqual(bounds.max, high, this->kTolerance));
}

// Two boxes overlap when repeatedly moving to the closest point of the other
// one ends with no distance left.
TYPED_TEST(OrientedBoxTests, IntersectsMatchesDistance) {
  using T = TypeParam;
  int overlaps = 0;
  for (int n = 0; n < 500; ++n) {
    const auto a = this->randomBox();
    const auto b = this->randomBox();
    auto p = a.center;
    T distance = T(0);
    for (int i = 0; i < 2000; ++i) {
      const auto q = b.closestPoint(p);
      p = a.closestPoint(q);
      distance = (p - q).length();
      if (distance == T(0)) break;
    }
    const bool overlap = a.intersects(b);
    ASSERT_EQ(overlap, b.intersects(a));
    if (distance > T(0.05)) {
      ASSERT_FALSE(overlap) << n;
    }
    if (distance < T(1e-6)) {
      ASSERT_TRUE(overlap) << n;
    }
    overlaps += overlap;
  }
  EXPECT_GT(overlaps, 50);
  EXPECT_LT(overlaps, 450);
}

TYPED_TEST(OrientedBoxTests, ParallelBoxes) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const auto rotation =
      Quaternion<T>::fromAngleAxis(T(0.5), Vec3(1, 2, 3).normalized());
  const OrientedBox<T> a(Vec3(0, 0, 0), Vec3(1, 1, 1), rotation);
  for (const T distance : {T(0.5), T(1.99), T(2.01), T(9)}) {
    const OrientedBox<T> b(rotation.rotate(Vec3(distance, 0, 0)), Vec3(1, 1, 1),
                           rotation);
    EXPECT_EQ(orientedBoxIntersectsOrientedBox(a, b), distance < T(2));
  }
}

TYPED_TEST(OrientedBoxTests, RayAndSphere) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  // A cube turned by 45 degrees has an edge at sqrt(2).
  const OrientedBox<T> box(
      Vec3(5, 0, 0), Vec3(1, 1, 1),
      Quaternion<T>::fromAngleAxis(std::numbers::pi_v<T> / 4, Vec3(0, 0, 1)));
  T t = 0;
  ASSERT_TRUE(rayIntersectsOrientedBox(Ray<T, 3>(Vec3(0, 0, 0), Vec3(1, 0, 0)),
                                       box, &t));
  EXPECT_NEAR(t, 5 - std::numbers::sqrt2_v<T>, this->kTolerance);
  EXPECT_FALSE(rayIntersectsOrientedBox(
      Ray<T, 3>(Vec3(0, T(1.5), 0), Vec3(1, 0, 0)), box));
  EXPECT_TRUE(
      sphereIntersectsOrientedBox(Sphere<T, 3>(Vec3(3, 0, 0), T(0.6)), box));
  EXPECT_FALSE(
      sphereIntersectsOrientedBox(Sphere<T, 3>(Vec3(3, 0, 0), T(0.5)), box));
}

TYPED_TEST(OrientedBoxTests, AABBHelpers) {
  using T = TypeParam;
  using Vec2 = Vector<T, 2>;
  const AABB<T, 2> a(Vec2(0, 0), Vec2(2, 2));
  EXPECT_TRUE(a.intersection(AABB<T, 2>(Vec2(3, 0), Vec2(4, 1))).isEmpty());
  EXPECT_FALSE(a.intersection(AABB<T, 2>(Vec2(1, 1), Vec2(4, 4))).isEmpty());
  EXPECT_EQ(a.closestPoint(Vec2(5, 1)), Vec2(2, 1));
}

TYPED_TEST(OrientedBoxTests, SphereMerge) {
  using T = TypeParam;
  using Vec2 = Vector<T, 2>;
  const Sphere<T, 2> a(Vec2(0, 0), T(1));
  const Sphere<T, 2> b(Vec2(6, 0), T(2));
  const auto merged = a.merge(b);
  EXPECT_TRUE(approxEqual(merged.center, Vec2(T(3.5), 0), this->kTolerance));
  EXPECT_NEAR(merged.radius, T(4.5), this->kTolerance);
  const Sphere<T, 2> inside(Vec2(T(0.1), 0), T(0.1));
  EXPECT_EQ(a.merge(inside), a);
  EXPECT_EQ(inside.merge(a), a);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
