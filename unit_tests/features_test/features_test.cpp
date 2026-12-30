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
#include <cstdio>
#include <limits>
#include <numbers>
#include <sstream>
#include <unordered_set>

#include "gtest/gtest.h"
#include "mathkata/frustum.h"
#include "mathkata/io.h"
#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"
#include "mathkata/transform.h"
#include "mathkata/utilities.h"
#include "mathkata/vector.h"

// Tests for the vector, quaternion, matrix and transform helpers that do not
// belong to a single operation in the other test modules.

using mathkata::DepthRange;
using mathkata::Frustum;
using mathkata::Handedness;
using mathkata::Matrix;
using mathkata::Quaternion;
using mathkata::Transform;
using mathkata::Vector;

template <class T>
class FeatureTests : public ::testing::Test {
 protected:
  static constexpr T kTolerance = std::is_same_v<T, float> ? T(1e-5) : T(1e-12);
};

using ScalarTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(FeatureTests, ScalarTypes);

TYPED_TEST(FeatureTests, ElementwiseVectorFunctions) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Vec3 v(T(-1.5), T(0.25), T(2));
  EXPECT_EQ(abs(v), Vec3(T(1.5), T(0.25), T(2)));
  EXPECT_EQ(floor(v), Vec3(-2, 0, 2));
  EXPECT_EQ(ceil(v), Vec3(-1, 1, 2));
  EXPECT_EQ(smoothstep(Vec3(0, 0, 0), Vec3(1, T(0.5), 1), v),
            Vec3(0, T(0.5), 1));
  EXPECT_EQ(mathkata::toRadians(T(180)), std::numbers::pi_v<T>);
  EXPECT_NEAR(mathkata::toDegrees(std::numbers::pi_v<T>), T(180), T(1e-4));
}

TYPED_TEST(FeatureTests, ApproxEqual) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const T inf = std::numeric_limits<T>::infinity();
  const T nan = std::numeric_limits<T>::quiet_NaN();
  EXPECT_TRUE(approxEqual(Vec3(1, 2, 3), Vec3(1, 2, T(3.05)), T(0.1)));
  EXPECT_FALSE(approxEqual(Vec3(1, 2, 3), Vec3(1, 2, T(3.2)), T(0.1)));
  EXPECT_TRUE(mathkata::approxEqual(inf, inf, T(0)));
  EXPECT_FALSE(mathkata::approxEqual(nan, nan, T(1)));
}

TYPED_TEST(FeatureTests, NormalizedOr) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Vec3 up(0, 1, 0);
  EXPECT_EQ(normalizedOr(Vec3(0, 0, 0), up), up);
  // Volatile, so that the compiler does not warn about the overflow.
  volatile T huge = std::numeric_limits<T>::max();
  EXPECT_EQ(normalizedOr(Vec3(T(huge), 0, 0), up), up);
  EXPECT_TRUE(approxEqual(normalizedOr(Vec3(0, 0, 5), up), Vec3(0, 0, 1),
                          this->kTolerance));
}

TYPED_TEST(FeatureTests, Hash) {
  using T = TypeParam;
  std::unordered_set<Vector<T, 3>> set;
  set.insert(Vector<T, 3>(1, 2, 3));
  set.insert(Vector<T, 3>(1, 2, 3));
  set.insert(Vector<T, 3>(3, 2, 1));
  EXPECT_EQ(set.size(), 2u);
  // These compare equal, so the hashes have to match.
  const std::hash<Vector<T, 3>> hash;
  EXPECT_EQ(hash(Vector<T, 3>(T(0), 0, 0)), hash(Vector<T, 3>(T(-0.0), 0, 0)));
}

TYPED_TEST(FeatureTests, QuaternionOperators) {
  using T = TypeParam;
  using Quat = Quaternion<T>;
  const Quat a(1, 2, 3, 4);
  const Quat b(5, 7, 9, 11);
  EXPECT_EQ(b - a, Quat(4, 5, 6, 7));
  EXPECT_EQ(-a, Quat(-1, -2, -3, -4));
  Quat c = b;
  c -= a;
  EXPECT_EQ(c, b - a);
  c = b;
  c *= a;
  EXPECT_EQ(c, b * a);
  EXPECT_EQ(Quat(Quaternion<int>(1, 2, 3, 4)), a);
}

TYPED_TEST(FeatureTests, NlerpTakesTheShortWay) {
  using T = TypeParam;
  using Quat = Quaternion<T>;
  const Vector<T, 3> axis(0, 0, 1);
  const Quat a = Quat::fromAngleAxis(T(0.2), axis);
  const Quat b = Quat::fromAngleAxis(T(1.2), axis);
  const Quat middle = Quat::fromAngleAxis(T(0.7), axis);
  EXPECT_TRUE(approxEqual(Quat::nlerp(a, b, T(0.5)), middle, this->kTolerance));
  EXPECT_TRUE(
      approxEqual(Quat::nlerp(a, -b, T(0.5)), middle, this->kTolerance));
  EXPECT_TRUE(approxEqual(Quat::nlerp(a, b, T(0)), a, this->kTolerance));
  EXPECT_TRUE(approxEqual(Quat::nlerp(a, b, T(1)), b, this->kTolerance));
}

TYPED_TEST(FeatureTests, Determinant) {
  using T = TypeParam;
  EXPECT_EQ((Matrix<T, 2>(1, 2, 3, 4).determinant()), T(-2));
  EXPECT_EQ((Matrix<T, 3>(2, 1, 0, 0, 3, 1, 1, 0, 4).determinant()), T(25));
  const Matrix<T, 4> m(2, 1, 0, 1, 0, 3, 1, 0, 1, 0, 4, 2, 0, 1, 0, 5);
  EXPECT_NEAR(m.determinant() * m.inverse().determinant(), T(1),
              this->kTolerance);
  // Swapping two columns flips the sign.
  const Matrix<T, 4> swapped(0, 3, 1, 0, 2, 1, 0, 1, 1, 0, 4, 2, 0, 1, 0, 5);
  EXPECT_EQ(swapped.determinant(), -m.determinant());
  EXPECT_EQ(
      (Matrix<T, 4>::fromScaleVector(Vector<T, 3>(2, 3, 4)).determinant()),
      T(24));
}

TYPED_TEST(FeatureTests, NormalsStayPerpendicular) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  const Transform<T> t(
      Vec3(1, 2, 3),
      Quaternion<T>::fromAngleAxis(T(0.7), Vec3(1, 1, 0).normalized()),
      Vec3(1, 4, T(-0.5)));
  const Vec3 tangent(1, -1, 2);
  const Vec3 normal = cross(tangent, Vec3(0, 1, 0)).normalized();
  const Vec3 moved = t.transformNormal(normal);
  EXPECT_NEAR(moved.length(), T(1), this->kTolerance);
  EXPECT_NEAR(dot(moved, t.transformDirection(tangent)), T(0),
              this->kTolerance);
  EXPECT_TRUE(approxEqual((normalMatrix(t.toMatrix()) * normal).normalized(),
                          moved, this->kTolerance));
}

TYPED_TEST(FeatureTests, TransformFromMatrix) {
  using T = TypeParam;
  using Vec3 = Vector<T, 3>;
  for (const Vec3& scale : {Vec3(1, 1, 1), Vec3(2, T(0.5), 3), Vec3(-1, 2, 3),
                            Vec3(1, -2, 3), Vec3(-1, -2, -3)}) {
    const Transform<T> t(
        Vec3(1, 2, 3),
        Quaternion<T>::fromAngleAxis(T(2.5), Vec3(1, -2, 3).normalized()),
        scale);
    auto result = Transform<T>::identity();
    ASSERT_TRUE(Transform<T>::fromMatrix(t.toMatrix(), &result));
    EXPECT_TRUE(approxEqual(result.toMatrix(), t.toMatrix(), this->kTolerance))
        << result;
  }
  auto unused = Transform<T>::identity();
  EXPECT_FALSE(Transform<T>::fromMatrix(
      Matrix<T, 4>::fromScaleVector(Vec3(1, 0, 1)), &unused));
}

template <class T>
T depthAt(const Matrix<T, 4>& projection, T z) {
  const Vector<T, 4> clip = projection * Vector<T, 4>(0, 0, z, 1);
  return clip.z / clip.w;
}

TYPED_TEST(FeatureTests, Projections) {
  using T = TypeParam;
  using Mat = Matrix<T, 4>;
  const T fovy = T(1);
  const T tolerance = this->kTolerance;

  const Mat reverse = Mat::perspectiveReverseZ(fovy, T(2), T(1), T(100));
  EXPECT_NEAR(depthAt(reverse, T(-1)), T(1), tolerance);
  EXPECT_NEAR(depthAt(reverse, T(-100)), T(0), tolerance);

  const Mat infinite_gl = Mat::perspectiveInfinite(fovy, T(2), T(1));
  EXPECT_NEAR(depthAt(infinite_gl, T(-1)), T(-1), tolerance);
  EXPECT_NEAR(depthAt(infinite_gl, T(-1e7)), T(1), T(1e-6));

  const Mat infinite_dx =
      Mat::perspectiveInfinite(fovy, T(2), T(1), DepthRange::kDirectX);
  EXPECT_NEAR(depthAt(infinite_dx, T(-1)), T(0), tolerance);
  EXPECT_NEAR(depthAt(infinite_dx, T(-1e7)), T(1), T(1e-6));

  const Mat infinite_reverse =
      Mat::perspectiveInfiniteReverseZ(fovy, T(2), T(1));
  EXPECT_NEAR(depthAt(infinite_reverse, T(-1)), T(1), tolerance);
  EXPECT_NEAR(depthAt(infinite_reverse, T(-1e7)), T(0), T(1e-6));

  const Mat left_handed =
      Mat::template perspectiveInfiniteReverseZ<Handedness::kLeftHanded>(
          fovy, T(2), T(1));
  EXPECT_NEAR(depthAt(left_handed, T(1)), T(1), tolerance);

  // With a centered view, the off-center projection is the ordinary one.
  const T top = std::tan(fovy / 2);
  EXPECT_TRUE(approxEqual(
      Mat::perspectiveOffCenter(-2 * top, 2 * top, -top, top, T(1), T(100)),
      Mat::perspective(fovy, T(2), T(1), T(100)), tolerance));
  const Mat off = Mat::perspectiveOffCenter(1, 3, -2, 5, 1, 100);
  const Vector<T, 4> corner = off * Vector<T, 4>(1, 5, -1, 1);
  EXPECT_NEAR(corner.x / corner.w, T(-1), tolerance);
  EXPECT_NEAR(corner.y / corner.w, T(1), tolerance);
}

TYPED_TEST(FeatureTests, FrustumWithoutFarPlane) {
  using T = TypeParam;
  using Mat = Matrix<T, 4>;
  using Vec3 = Vector<T, 3>;
  for (const auto& frustum :
       {Frustum<T>::fromViewProjection(
            Mat::perspectiveInfinite(T(1), T(1), T(1))),
        Frustum<T>::fromViewProjection(
            Mat::perspectiveInfiniteReverseZ(T(1), T(1), T(1)),
            DepthRange::kDirectX)}) {
    EXPECT_TRUE(frustum.containsPoint(Vec3(0, 0, T(-1e6))));
    EXPECT_FALSE(frustum.containsPoint(Vec3(0, 0, T(-0.5))));
    EXPECT_FALSE(frustum.containsPoint(Vec3(0, 0, T(5))));
  }
}

TYPED_TEST(FeatureTests, ProjectUndoesUnProject) {
  using T = TypeParam;
  using Mat = Matrix<T, 4>;
  using Vec3 = Vector<T, 3>;
  const Mat view = Mat::lookAt(Vec3(0, 0, 0), Vec3(3, 4, 5), Vec3(0, 1, 0));
  for (const DepthRange range : {DepthRange::kOpenGL, DepthRange::kDirectX}) {
    const Mat projection = Mat::perspective(T(1), T(1.5), T(1), T(20), range);
    const Vec3 point(T(0.5), -1, T(0.25));
    auto window = Vec3::uninitialized();
    auto back = Vec3::uninitialized();
    ASSERT_TRUE(
        Mat::project(point, view, projection, T(1200), T(800), &window, range));
    ASSERT_TRUE(Mat::unProject(window, view, projection, T(1200), T(800), &back,
                               range));
    EXPECT_TRUE(approxEqual(back, point, this->kTolerance * 10)) << back;
    EXPECT_FALSE(Mat::project(Vec3(6, 8, 10), view, projection, T(1200), T(800),
                              &window, range));
  }
}

TYPED_TEST(FeatureTests, PrintsGeometry) {
  using T = TypeParam;
  std::ostringstream stream;
  stream << mathkata::Sphere<T, 2>(Vector<T, 2>(1, 2), T(3))
         << mathkata::VectorPacked<T, 2>(4, 5) << mathkata::Rect<T>(1, 2, 3, 4);
  EXPECT_EQ(stream.str(), "((1, 2), 3)(4, 5)((1, 2), (3, 4))");
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
