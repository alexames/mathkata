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
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <new>
#include <numbers>

#include "gtest/gtest.h"
#include "mathkata/aabb.h"
#include "mathkata/affine_transform_2d.h"
#include "mathkata/frustum.h"
#include "mathkata/intersections.h"
#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"
#include "mathkata/ray.h"
#include "mathkata/transform.h"
#include "mathkata/utilities.h"
#include "mathkata/vector.h"

// Tests for bugs that gave wrong results. Each one failed before its fix.

using mathkata::AABB;
using mathkata::AffineTransform2D;
using mathkata::DepthRange;
using mathkata::Frustum;
using mathkata::Matrix;
using mathkata::Plane;
using mathkata::Quaternion;
using mathkata::Ray;
using mathkata::Sphere;
using mathkata::Transform;
using mathkata::Vector;

template <class T>
class RegressionTests : public ::testing::Test {
 protected:
  using Vec3 = Vector<T, 3>;
  using Quat = Quaternion<T>;

  static constexpr T kTolerance = std::is_same_v<T, float> ? T(2e-5) : T(1e-12);

  static void expectNear(const Vec3& a, const Vec3& b, T tolerance) {
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(a[i], b[i], tolerance) << i;
  }

  static T norm(const Quat& q) {
    return std::sqrt(q.scalar() * q.scalar() + q.vector().lengthSquared());
  }
};

using ScalarTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(RegressionTests, ScalarTypes);

TYPED_TEST(RegressionTests, RotateFromToOppositeVectors) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (const Vec3& v : {Vec3(1, 1, 0), Vec3(1, 2, 3), Vec3(T(0.1), 0, 0),
                        Vec3(0, T(0.01), 0), Vec3(0, 0, 50)}) {
    const auto q = Quaternion<T>::rotateFromTo(v, -v);
    EXPECT_NEAR(this->norm(q), T(1), this->kTolerance);
    this->expectNear(q.toMatrix() * v, -v, this->kTolerance * v.length());
  }
  const auto q = Quaternion<T>::rotateFromToWithAxis(
      Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 5, 0));
  EXPECT_NEAR(this->norm(q), T(1), this->kTolerance);
}

TYPED_TEST(RegressionTests, RotateFromToKeepsPrecision) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const T pi = std::numbers::pi_v<T>;
  for (const T angle : {T(1e-3), T(1.7e-3), T(0.1), T(3), pi - T(0.01)}) {
    const Vec3 from(1, 0, 0);
    const Vec3 to(std::cos(angle), std::sin(angle), 0);
    const auto q = Quaternion<T>::rotateFromTo(from, to);
    EXPECT_NEAR(this->norm(q), T(1), this->kTolerance);
    this->expectNear(q.rotate(from), to, this->kTolerance);
  }
}

TYPED_TEST(RegressionTests, InverseIgnoresScale) {
  using T = TypeParam;
  for (const T scale : {T(1e-4), T(1e-2), T(1), T(1e4)}) {
    const Matrix<T, 3> m3 = Matrix<T, 3>(2, 1, 0, 0, 3, 1, 1, 0, 4) * scale;
    const Matrix<T, 4> m4 =
        Matrix<T, 4>(2, 1, 0, 1, 0, 3, 1, 0, 1, 0, 4, 2, 0, 1, 0, 5) * scale;
    auto inverse3 = Matrix<T, 3>::uninitialized();
    auto inverse4 = Matrix<T, 4>::uninitialized();
    ASSERT_TRUE(m3.inverseWithDeterminantCheck(&inverse3));
    ASSERT_TRUE(m4.inverseWithDeterminantCheck(&inverse4));
    const auto product3 = m3 * inverse3;
    const auto product4 = m4 * inverse4;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        const T expected = r == c ? T(1) : T(0);
        EXPECT_NEAR(product4(r, c), expected, this->kTolerance);
        if (r < 3 && c < 3) {
          EXPECT_NEAR(product3(r, c), expected, this->kTolerance);
        }
      }
    }
  }
}

TYPED_TEST(RegressionTests, InverseRejectsSingular) {
  using T = TypeParam;
  // The rows are linearly dependent, but rounding makes the determinants
  // non-zero for some of the scales.
  for (int i = 1; i < 50; ++i) {
    const T s = T(i) / T(7);
    const Matrix<T, 3> m3 = Matrix<T, 3>(1, 2, 3, 4, 5, 6, 7, 8, 9) * s;
    const Matrix<T, 4> m4 =
        Matrix<T, 4>(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16) * s;
    auto inverse3 = Matrix<T, 3>::identity();
    auto inverse4 = Matrix<T, 4>::identity();
    EXPECT_FALSE(m3.inverseWithDeterminantCheck(&inverse3)) << s;
    EXPECT_FALSE(m4.inverseWithDeterminantCheck(&inverse4)) << s;
  }
}

TYPED_TEST(RegressionTests, TransformExactInverse) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Transform<T> t(
      Vec3(1, 2, 3),
      Quaternion<T>::fromAngleAxis(T(0.7), Vec3(1, 1, 0).normalized()),
      Vec3(1, 10, T(0.5)));
  const Vec3 point(4, -5, 6);
  const T tolerance = this->kTolerance * 20;
  this->expectNear(t.inverseTransformPoint(t.transformPoint(point)), point,
                   tolerance);
  this->expectNear(t.inverseTransformDirection(t.transformDirection(point)),
                   point, tolerance);
  this->expectNear(t.toInverseMatrix() * t.transformPoint(point), point,
                   tolerance);
}

TYPED_TEST(RegressionTests, ZeroToOneDepthRange) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (const DepthRange range : {DepthRange::kOpenGL, DepthRange::kDirectX}) {
    const auto projection =
        Matrix<T, 4>::perspective(T(1), T(1), T(1), T(100), range);
    const auto frustum = Frustum<T>::fromViewProjection(projection, range);
    EXPECT_FALSE(frustum.containsPoint(Vec3(0, 0, T(-0.9))));
    EXPECT_TRUE(frustum.containsPoint(Vec3(0, 0, T(-1.1))));
    EXPECT_TRUE(frustum.containsPoint(Vec3(0, 0, T(-99))));
    EXPECT_FALSE(frustum.containsPoint(Vec3(0, 0, T(-101))));

    auto object = Vec3::uninitialized();
    ASSERT_TRUE(
        (Matrix<T, 4>::unProject(Vec3(50, 50, 0), Matrix<T, 4>::identity(),
                                 projection, T(100), T(100), &object, range)));
    this->expectNear(object, Vec3(0, 0, -1), this->kTolerance);
  }
}

TYPED_TEST(RegressionTests, RayHitsDistantSphere) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (int i = 0; i < 1000; ++i) {
    const T a = T(i) * T(0.37);
    const Vec3 center(3000 + 300 * std::cos(a), 2000 * std::sin(a),
                      1500 + T(i) * T(0.1));
    T t = 0;
    ASSERT_TRUE(
        rayIntersectsSphere(Ray<T, 3>(Vec3(0, 0, 0), center.normalized()),
                            Sphere<T, 3>(center, T(0.5)), &t))
        << i;
    ASSERT_NEAR(t, center.length() - T(0.5), T(0.01));
  }
}

TYPED_TEST(RegressionTests, RayDirectionLengthIsIrrelevant) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Plane<T> plane(Vec3(0, 1, 0), T(-1));
  const AABB<T, 3> box(Vec3(-1, 1, -1), Vec3(1, 2, 1));
  const Sphere<T, 3> sphere(Vec3(0, 2, 0), T(1));
  for (const T length : {T(1e-8), T(1), T(1e6)}) {
    const Ray<T, 3> ray(Vec3(0, 0, 0), Vec3(0, length, 0));
    T t = 0;
    ASSERT_TRUE(rayIntersectsPlane(ray, plane, &t)) << length;
    EXPECT_NEAR(t * length, T(1), this->kTolerance);
    ASSERT_TRUE(rayIntersectsAABB(ray, box, &t)) << length;
    EXPECT_NEAR(t * length, T(1), this->kTolerance);
    ASSERT_TRUE(rayIntersectsSphere(ray, sphere, &t)) << length;
    EXPECT_NEAR(t * length, T(1), this->kTolerance);
  }
  EXPECT_FALSE(rayIntersectsSphere(Ray<T, 3>(Vec3(0, 0, 0), Vec3(0, 0, 0)),
                                   sphere, static_cast<T*>(nullptr)));
}

TYPED_TEST(RegressionTests, RoundUpToPowerOf2IsExact) {
  using T = TypeParam;
  for (int e = std::numeric_limits<T>::min_exponent;
       e < std::numeric_limits<T>::max_exponent - 1; ++e) {
    const T power = std::ldexp(T(1), e);
    ASSERT_EQ(mathkata::roundUpToPowerOf2(power), power);
    ASSERT_EQ(mathkata::roundUpToPowerOf2(std::nextafter(power, T(INFINITY))),
              2 * power);
  }
}

TYPED_TEST(RegressionTests, AffineTransform2DUsesBottomRow) {
  using T = TypeParam;
  const AffineTransform2D<T> t(2, 1, 3, 0, 4, 5, T(0.1), T(0.2), 2);
  const auto product = t * t.getInverse();
  const auto identity = AffineTransform2D<T>();
  for (int i = 0; i < 16; ++i) {
    EXPECT_NEAR(product.getMatrix()[i], identity.getMatrix()[i],
                this->kTolerance);
  }
  const Vector<T, 2> point(3, 4);
  const auto back = t.getInverse().transformPoint(t.transformPoint(point));
  EXPECT_NEAR(back.x, point.x, this->kTolerance * 10);
  EXPECT_NEAR(back.y, point.y, this->kTolerance * 10);
}

TYPED_TEST(RegressionTests, NegateFlipsSignOfZero) {
  using T = TypeParam;
  const Vector<T, 3> v3 = -Vector<T, 3>(0, 0, 0);
  const Vector<T, 4> v4 = -Vector<T, 4>(0, 0, 0, 0);
  EXPECT_TRUE(std::signbit(v3[0]));
  EXPECT_TRUE(std::signbit(v4[3]));
}

class IntegerRegressionTests : public ::testing::Test {};

TEST_F(IntegerRegressionTests, HalvingDoesNotTruncateToZero) {
  using Vec3 = Vector<int, 3>;
  const AABB<int, 3> box(Vec3(0, 2, 4), Vec3(10, 12, 14));
  EXPECT_EQ(box.center(), Vec3(5, 7, 9));
  EXPECT_EQ(box.extents(), Vec3(5, 5, 5));
  const mathkata::LineSegment<int, 3> segment(Vec3(0, 2, 4), Vec3(10, 12, 14));
  EXPECT_EQ(segment.center(), Vec3(5, 7, 9));
  Matrix<int, 2> m(2, 4, 6, 8);
  EXPECT_EQ((m / 2)(1, 1), 4);
  m /= 2;
  EXPECT_EQ(m(0, 1), 3);
}

TEST_F(IntegerRegressionTests, AllocationFailureThrows) {
  mathkata::simd_allocator<Vector<float, 4>> allocator;
  EXPECT_THROW(static_cast<void>(allocator.allocate(SIZE_MAX / 2)),
               std::bad_alloc);
  void* const odd_size = mathkata::AllocateAligned(3);
  EXPECT_NE(odd_size, nullptr);
  mathkata::FreeAligned(odd_size);
}

// Initialized before main(), possibly before anything in the library.
const Transform<float> kGlobalTransform;

TEST_F(IntegerRegressionTests, GlobalTransformIsIdentity) {
  EXPECT_EQ(kGlobalTransform.rotation.scalar(), 1.0f);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
