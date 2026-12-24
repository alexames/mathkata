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
#include <cstdio>
#include <functional>
#include <new>
#include <type_traits>

#include "gtest/gtest.h"
#include "mathkata/aabb.h"
#include "mathkata/affine_transform_2d.h"
#include "mathkata/constants.h"
#include "mathkata/frustum.h"
#include "mathkata/matrix.h"
#include "mathkata/quaternion.h"
#include "mathkata/ray.h"
#include "mathkata/rect.h"
#include "mathkata/transform.h"
#include "mathkata/vector.h"

// Everything here is checked by the compiler. The point is that these hold in
// every build configuration, since each one stores vectors differently.

namespace {

using mathkata::AABB;
using mathkata::Frustum;
using mathkata::Matrix;
using mathkata::Plane;
using mathkata::Quaternion;
using mathkata::Rect;
using mathkata::Transform;
using mathkata::Vector;
using mathkata::VectorPacked;

template <class T, int d>
constexpr bool vectorOperatorsWork() {
  const Vector<T, d> two(T(2));
  const Vector<T, d> three(T(3));
  Vector<T, d> v = two + three;
  if (v != Vector<T, d>(T(5))) return false;
  v -= two;
  v *= T(4);
  v /= T(2);
  v += T(1);
  v -= T(3);
  if (v != Vector<T, d>(T(4))) return false;
  v[d - 1] = T(7);
  if (v[d - 1] != T(7) || v(0) != T(4)) return false;
  if (-two != Vector<T, d>(T(-2))) return false;
  if (two * T(3) != T(3) * two || three - T(1) != two) return false;
  if (Vector<T, d>::dotProduct(two, three) != T(6 * d)) return false;
  if (two.lengthSquared() != T(4 * d)) return false;
  if (Vector<T, d>::hadamardProduct(two, three) != Vector<T, d>(T(6))) {
    return false;
  }
  if (Vector<T, d>::max(two, three) != three) return false;
  if (Vector<T, d>::min(two, three) != two) return false;
  if (Vector<T, d>::lerp(two, Vector<T, d>(T(4)), T(0.5)) != three) {
    return false;
  }
  const VectorPacked<T, d> packed = three;
  return Vector<T, d>(packed) == three;
}

template <class T>
constexpr bool matrixOperatorsWork() {
  const auto identity3 = Matrix<T, 3>::identity();
  const auto identity4 = Matrix<T, 4>::identity();
  const Vector<T, 3> v3(1, 2, 3);
  const Vector<T, 4> v4(1, 2, 3, 4);
  if (identity3 * v3 != v3 || identity4 * v4 != v4) return false;
  const auto move = Matrix<T, 4>::fromTranslationVector(v3);
  const auto twice = move * move;
  if (twice(0, 3) != T(2) || twice(2, 3) != T(6)) return false;
  return move * v3 == Vector<T, 3>(2, 4, 6) && move.transpose()(3, 1) == T(2);
}

template <class T>
constexpr bool geometryWorks() {
  const Vector<T, 3> zero(0, 0, 0);
  const Vector<T, 3> two(2, 2, 2);
  const AABB<T, 3> box(zero, two);
  if (!box.contains(Vector<T, 3>(1, 1, 1))) return false;
  if (box.center() != Vector<T, 3>(1, 1, 1)) return false;
  const Plane<T> plane(Vector<T, 3>(0, 1, 0), T(5));
  const Frustum<T> frustum(plane, plane, plane, plane, plane, plane);
  if (frustum.planes[5].distance != T(5)) return false;
  const Quaternion<T> half_turn(0, 0, 0, 1);
  if ((half_turn * half_turn).scalar() != T(-1)) return false;
  Transform<T> t;
  t.position = two;
  return t.transformPoint(two) == Vector<T, 3>(4, 4, 4)
         && t.inverseTransformPoint(two) == zero;
}

static_assert(vectorOperatorsWork<float, 2>());
static_assert(vectorOperatorsWork<float, 3>());
static_assert(vectorOperatorsWork<float, 4>());
static_assert(vectorOperatorsWork<float, 5>());
static_assert(vectorOperatorsWork<double, 2>());
static_assert(vectorOperatorsWork<double, 3>());
static_assert(vectorOperatorsWork<double, 4>());
static_assert(matrixOperatorsWork<float>());
static_assert(matrixOperatorsWork<double>());
static_assert(geometryWorks<float>());
static_assert(geometryWorks<double>());
static_assert(Vector<float, 3>::crossProduct(mathkata::kAxisX3f,
                                             mathkata::kAxisY3f)
              == mathkata::kAxisZ3f);
static_assert(Rect<int>(0, 0, 4, 4).contains(Vector<int, 2>(1, 1)));
static_assert(mathkata::inRange(Vector<int, 2>(1, 1), Vector<int, 2>(0, 0),
                                Vector<int, 2>(2, 2)));

// Uploading to a GPU, memcpy and std::bit_cast all rely on this.
static_assert(std::is_trivially_copyable_v<Vector<float, 2>>);
static_assert(std::is_trivially_copyable_v<Vector<float, 3>>);
static_assert(std::is_trivially_copyable_v<Vector<float, 4>>);
static_assert(std::is_trivially_copyable_v<Vector<float, 5>>);
static_assert(std::is_trivially_copyable_v<Vector<double, 3>>);
static_assert(std::is_trivially_copyable_v<Matrix<float, 4>>);
static_assert(std::is_trivially_copyable_v<Quaternion<float>>);
static_assert(std::is_trivially_copyable_v<Transform<float>>);

// Conversions are explicit and accept any element type.
static_assert(Vector<float, 3>(Vector<double, 3>(1, 2, 3))[2] == 3.0f);
static_assert(Vector<float, 4>(Vector<unsigned, 4>(1, 2, 3, 4))[3] == 4.0f);
static_assert(!std::is_convertible_v<Vector<double, 3>, Vector<float, 3>>);

// A literal 0 is a scalar, not a null pointer.
static_assert(Vector<float, 3>(0) == Vector<float, 3>(0, 0, 0));

// Scalars may have another arithmetic type, unless that would lose a fraction.
static_assert(Vector<float, 3>(1, 2, 3) * 2 == Vector<float, 3>(2, 4, 6));
static_assert(2.0 * Vector<float, 4>(1, 2, 3, 4)
              == Vector<float, 4>(2, 4, 6, 8));
static_assert(std::is_invocable_v<std::multiplies<>, Vector<double, 3>, int>);
static_assert(!std::is_invocable_v<std::multiplies<>, Vector<int, 3>, float>);

static_assert((2.0f * Matrix<float, 4, 3>(1.0f))(3, 2) == 2.0f);

static_assert(!std::is_assignable_v<decltype((Quaternion<float>::identity)),
                                    Quaternion<float>>);

class SimdAware {
 public:
  MATHKATA_DEFINE_CLASS_SIMD_AWARE_NEW_DELETE

  Vector<float, 4> value{1.0f, 2.0f, 3.0f, 4.0f};
};

}  // namespace

class ConstexprTests : public ::testing::Test {};

// The run-time paths use intrinsics, so check the same functions there too.
TEST_F(ConstexprTests, SameResultsAtRunTime) {
  EXPECT_TRUE((vectorOperatorsWork<float, 3>()));
  EXPECT_TRUE((vectorOperatorsWork<float, 4>()));
  EXPECT_TRUE((vectorOperatorsWork<double, 3>()));
  EXPECT_TRUE(matrixOperatorsWork<float>());
  EXPECT_TRUE(geometryWorks<float>());
}

TEST_F(ConstexprTests, PackedFromElements) {
  const VectorPacked<float, 3> packed = {3.0f, 2.0f, 1.0f};
  const Vector<float, 3> vector(packed);
  EXPECT_EQ(vector, (Vector<float, 3>(3.0f, 2.0f, 1.0f)));
}

TEST_F(ConstexprTests, ClassNewOverloads) {
  SimdAware* const a = new (std::nothrow) SimdAware;
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->value[3], 4.0f);
  delete a;
  alignas(SimdAware) unsigned char storage[sizeof(SimdAware)];
  SimdAware* const b = new (storage) SimdAware;
  EXPECT_EQ(b->value[0], 1.0f);
  b->~SimdAware();
}

// These are the same in every build configuration.
static_assert(Vector<float, 3>::Dims == 3 && Vector<float, 4>::Dims == 4);
static_assert(Vector<float, 3>::reflect(Vector<float, 3>(1, -1, 0),
                                        Vector<float, 3>(0, 1, 0))
              == Vector<float, 3>(1, 1, 0));
static_assert(project(Vector<float, 3>(1, 2, 3), Vector<float, 3>(1, 0, 0))
              == Vector<float, 3>(1, 0, 0));
static_assert(reject(Vector<float, 4>(1, 2, 3, 4), Vector<float, 4>(1, 0, 0, 0))
              == Vector<float, 4>(0, 2, 3, 4));
static_assert(Transform<float>(Vector<float, 3>(1, 2, 3)).toMatrix()
              == Matrix<float, 4>::fromTranslationVector(Vector<float, 3>(1, 2,
                                                                          3)));

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  printf("%s (%s)\n", argv[0], MATHKATA_BUILD_OPTIONS_STRING);
  return RUN_ALL_TESTS();
}
