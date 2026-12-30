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
#ifndef MATHKATA_MATRIX_H_
#define MATHKATA_MATRIX_H_

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <type_traits>
#include <utility>

#include "mathkata/utilities.h"
#include "mathkata/vector.h"

/// @file mathkata/matrix.h
/// @brief Matrix class and functions.
/// @addtogroup mathkata_matrix
///
/// MathKata provides a generic Matrix implementation which is specialized
/// for 4x4 matrices to take advantage of optimization opportunities using
/// SIMD instructions.

#ifdef _MSC_VER
#pragma warning(push)
// The following disables warnings for MATHKATA_MAT_OPERATION.
// The buffer overrun warning must be disabled as MSVC doesn't treat
// "Cols" as constant and therefore assumes that it's possible
// to overrun arrays indexed by "i".
// The conditional expression is constant warning is disabled since
// MSVC decides that "Cols" *is* constant when unrolling the operation
// loop.
#pragma warning(disable : 4127)  // conditional expression is constant
#pragma warning(disable : 4100)  // unreferenced formal parameter
#pragma warning(disable : 4789)  // buffer overrun
#pragma warning(disable : 4456)  // allow shadowing in unrolled loops
#pragma warning(disable : 4723)  // suppress "potential divide by 0" warning
#endif                           // _MSC_VER

/// @cond MATHKATA_INTERNAL
/// This will unroll loops for matrices with <= 4 Cols
#define MATHKATA_MAT_OPERATION(OP) MATHKATA_UNROLLED_LOOP(i, Cols, OP)
/// @endcond

/// @cond MATHKATA_INTERNAL
/// This will perform a given OP on each matrix column and return the result
#define MATHKATA_MAT_OPERATOR(OP)                         \
  {                                                       \
    auto result = Matrix<T, Rows, Cols>::uninitialized(); \
    MATHKATA_MAT_OPERATION(result.data_[i] = (OP));       \
    return result;                                        \
  }
/// @endcond

/// @cond MATHKATA_INTERNAL
/// This will perform a given OP on each matrix column
#define MATHKATA_MAT_SELF_OPERATOR(OP) \
  {                                    \
    MATHKATA_MAT_OPERATION(OP);        \
    return *this;                      \
  }
/// @endcond

namespace mathkata {

/// @brief Specifies the depth range convention for projection matrices.
///
/// OpenGL maps z to [-1, 1] (signed normalized device coordinates).
/// DirectX maps z to [0, 1] (unsigned normalized device coordinates).
enum class DepthRange {
  kOpenGL,  ///< z maps to [-1, 1] (OpenGL default)
  kDirectX  ///< z maps to [0, 1] (DirectX / Metal / Vulkan default)
};

/// @brief Specifies the coordinate system handedness for projection and view
/// matrices.
///
/// Right-handed is the default and matches OpenGL conventions.
/// Left-handed matches DirectX conventions.
enum class Handedness {
  kRightHanded = 1,  ///< Right-handed coordinate system (OpenGL convention)
  kLeftHanded = -1   ///< Left-handed coordinate system (DirectX convention)
};

/// @cond MATHKATA_INTERNAL
template <class T, int Rows, int Cols = Rows>
class Matrix;
template <class T, int Rows, int Cols>
constexpr Matrix<T, Rows, Cols> identityHelper();
template <class T, int Rows, int Cols>
inline bool inverseHelper(const Matrix<T, Rows, Cols>& m,
                          Matrix<T, Rows, Cols>* const inverse, T det_thresh,
                          T tolerance);
template <class T, int size1, int size2, int size3>
constexpr void timesHelper(const Matrix<T, size1, size2>& m1,
                           const Matrix<T, size2, size3>& m2,
                           Matrix<T, size1, size3>* out_m);
template <class T, int Rows, int Cols>
static constexpr Matrix<T, Rows, Cols> outerProductHelper(
    const Vector<T, Rows>& v1, const Vector<T, Cols>& v2);
template <class T, Handedness H>
inline Matrix<T, 4, 4> perspectiveHelper(T fovy, T aspect, T znear, T zfar,
                                         DepthRange depth_range);
template <class T, Handedness H>
static inline Matrix<T, 4, 4> orthoHelper(T left, T right, T bottom, T top,
                                          T znear, T zfar,
                                          DepthRange depth_range);
template <class T, Handedness H>
static inline Matrix<T, 4, 4> lookAtHelper(const Vector<T, 3>& at,
                                           const Vector<T, 3>& eye,
                                           const Vector<T, 3>& up);
template <class T>
static inline bool unProjectHelper(const Vector<T, 3>& window_coord,
                                   const Matrix<T, 4, 4>& model_view,
                                   const Matrix<T, 4, 4>& projection,
                                   const T window_width, const T window_height,
                                   Vector<T, 3>& result,
                                   DepthRange depth_range);

template <typename T, int Rows, int Cols, typename CompatibleT>
static inline Matrix<T, Rows, Cols> fromTypeHelper(
    const CompatibleT& compatible);

template <typename T, int Rows, int Cols, typename CompatibleT>
static inline CompatibleT toTypeHelper(const Matrix<T, Rows, Cols>& m);

/// @brief Relative rounding error of the determinants that are computed while
///        inverting a matrix: a small multiple of epsilon.
template <class T>
inline constexpr T kDeterminantTolerance =
    T(8) * std::numeric_limits<T>::epsilon();

/// Struct used for template specialization for functions that return constants.
template <class T>
class Constants {
 public:
  /// @brief A fixed determinant threshold to detect non-invertible matrix.
  ///
  /// @note This is only used when passed to inverseWithDeterminantCheck(). The
  /// determinant grows with the matrix scale raised to the number of
  /// dimensions, so it also rejects invertible matrices with a small scale.
  ///
  /// @returns Minimum absolute value of the determinant of an invertible
  /// <code>float</code> Matrix.
  ///
  /// @related mathkata::Matrix::inverseWithDeterminantCheck()
  static T getDeterminantThreshold() {
    // No constant defined for the general case.
    assert(false);
    return 0;
  }
};
/// @endcond

/// Functions that return constants for <code>float</code> values.
template <>
class Constants<float> {
 public:
  static float getDeterminantThreshold() { return 1e-7f; }
};

/// Functions that return constants for <code>double</code> values.
template <>
class Constants<double> {
 public:
  static double getDeterminantThreshold() { return 1e-15; }
};

/// @addtogroup mathkata_matrix
/// @{
/// @class Matrix
/// @brief Matrix stores a set of "Rows" by "Cols" elements of type T
/// and provides functions that operate on the set of elements.
///
/// @tparam T type of each element in the matrix.
/// @tparam Rows Number of Rows in the matrix.
/// @tparam Cols Number of Cols in the matrix.
template <class T, int Rows, int Cols>
class Matrix {
 private:
  /// Selects the constructors that leave the elements unassigned. Private, so
  /// uninitialized() is the only way to reach them.
  struct UninitializedTag {};

  /// @brief Create a Matrix with every column left unassigned.
  ///
  /// @param tag Unused; selects this constructor.
  /// @param sequence Unused; its pack expands the initializer once per
  ///        column, which is what constructs each one in place.
  /// @tparam Is Index pack covering the columns.
  template <std::size_t... Is>
  explicit constexpr Matrix(UninitializedTag tag,
                            std::index_sequence<Is...> sequence)
      : data_{(static_cast<void>(Is), Vector<T, Rows>::uninitialized())...} {
    static_cast<void>(tag);
    static_cast<void>(sequence);
  }

  /// @brief Create a Matrix without assigning the elements.
  ///
  /// @param tag Unused; selects this constructor.
  explicit constexpr Matrix(UninitializedTag tag)
      : Matrix(tag, std::make_index_sequence<Cols>{}) {}

 public:
  /// @brief Deleted; give the elements, or call uninitialized() to skip
  ///        assigning them on purpose.
  Matrix() = delete;

  /// @brief Create a Matrix without assigning the elements.
  ///
  /// Reading any of the elements before assigning it is undefined behavior.
  /// This is for code that fills every one of them immediately, where zeroing
  /// first would be a wasted store. It is constexpr so that constexpr functions
  /// can call it, but the result can never be a constant itself: reading an
  /// unassigned element in a constant expression is ill-formed. It does not
  /// yield the identity; identity() does.
  ///
  /// @return A Matrix with indeterminate elements.
  static constexpr Matrix<T, Rows, Cols> uninitialized() {
    return Matrix<T, Rows, Cols>(UninitializedTag{});
  }

  /// @brief Construct a Matrix from another Matrix copying each element.
  ////
  /// @param m Matrix that the data will be copied from.
  constexpr Matrix(const Matrix<T, Rows, Cols>& m) = default;

  constexpr Matrix<T, Rows, Cols>& operator=(const Matrix<T, Rows, Cols>& m) =
      default;

  /// @brief Construct a Matrix from a Matrix with another element type.
  ///
  /// @param m Matrix to convert each element of.
  template <typename U>
  explicit constexpr Matrix(const Matrix<U, Rows, Cols>& m)
      : Matrix(UninitializedTag{}) {
    MATHKATA_MAT_OPERATION((data_[i] = Vector<T, Rows>(m.getColumn(i))));
  }

  /// @brief Construct a Matrix from a single float.
  ///
  /// @param s Scalar value used to initialize each element of the matrix.
  explicit constexpr Matrix(T s) : Matrix(UninitializedTag{}) {
    MATHKATA_MAT_OPERATION((data_[i] = Vector<T, Rows>(s)));
  }

  /// @brief Construct a Matrix from four floats.
  ///
  /// @note This method only works with a 2x2 Matrix.
  ///
  /// @param s00 Value of the first row and column.
  /// @param s10 Value of the second row, first column.
  /// @param s01 Value of the first row, second column.
  /// @param s11 Value of the second row and column.
  constexpr Matrix(T s00, T s10, T s01, T s11) : Matrix(UninitializedTag{}) {
    static_assert(Rows == 2 && Cols == 2, "Rows and Cols must be 2");
    data_[0] = Vector<T, Rows>(s00, s10);
    data_[1] = Vector<T, Rows>(s01, s11);
  }

  /// @brief Create a Matrix from nine floats.
  ///
  /// @note This method only works with a 3x3 Matrix.
  ///
  /// @param s00 Value of the first row and column.
  /// @param s10 Value of the second row, first column.
  /// @param s20 Value of the third row, first column.
  /// @param s01 Value of the first row, second column.
  /// @param s11 Value of the second row and column.
  /// @param s21 Value of the third row, second column.
  /// @param s02 Value of the first row, third column.
  /// @param s12 Value of the second row, third column.
  /// @param s22 Value of the third row and column.
  constexpr Matrix(T s00, T s10, T s20, T s01, T s11, T s21, T s02, T s12,
                   T s22)
      : Matrix(UninitializedTag{}) {
    static_assert(Rows == 3 && Cols == 3, "Rows and Cols must be 3");
    data_[0] = Vector<T, Rows>(s00, s10, s20);
    data_[1] = Vector<T, Rows>(s01, s11, s21);
    data_[2] = Vector<T, Rows>(s02, s12, s22);
  }

  /// @brief Creates a Matrix from twelve floats.
  ///
  /// @note This method only works with Matrix<float, 4, 3>.
  ///
  ///
  /// @param s00 Value of the first row and column.
  /// @param s10 Value of the second row, first column.
  /// @param s20 Value of the third row, first column.
  /// @param s30 Value of the fourth row, first column.
  /// @param s01 Value of the first row, second column.
  /// @param s11 Value of the second row and column.
  /// @param s21 Value of the third row, second column.
  /// @param s31 Value of the fourth row, second column.
  /// @param s02 Value of the first row, third column.
  /// @param s12 Value of the second row, third column.
  /// @param s22 Value of the third row and column.
  /// @param s32 Value of the fourth row, third column.
  constexpr Matrix(T s00, T s10, T s20, T s30, T s01, T s11, T s21, T s31,
                   T s02, T s12, T s22, T s32)
      : Matrix(UninitializedTag{}) {
    static_assert(Rows == 4 && Cols == 3, "Rows must be 4 and Cols must be 3");
    data_[0] = Vector<T, Rows>(s00, s10, s20, s30);
    data_[1] = Vector<T, Rows>(s01, s11, s21, s31);
    data_[2] = Vector<T, Rows>(s02, s12, s22, s32);
  }

  /// @brief Create a Matrix from sixteen floats.
  ///
  /// @note This method only works with a 4x4 Matrix.
  ///
  /// @param s00 Value of the first row and column.
  /// @param s10 Value of the second row, first column.
  /// @param s20 Value of the third row, first column.
  /// @param s30 Value of the fourth row, first column.
  /// @param s01 Value of the first row, second column.
  /// @param s11 Value of the second row and column.
  /// @param s21 Value of the third row, second column.
  /// @param s31 Value of the fourth row, second column.
  /// @param s02 Value of the first row, third column.
  /// @param s12 Value of the second row, third column.
  /// @param s22 Value of the third row and column.
  /// @param s32 Value of the fourth row, third column.
  /// @param s03 Value of the first row, fourth column.
  /// @param s13 Value of the second row, fourth column.
  /// @param s23 Value of the third row, fourth column.
  /// @param s33 Value of the fourth row and column.
  constexpr Matrix(T s00, T s10, T s20, T s30, T s01, T s11, T s21, T s31,
                   T s02, T s12, T s22, T s32, T s03, T s13, T s23, T s33)
      : Matrix(UninitializedTag{}) {
    static_assert(Rows == 4 && Cols == 4, "Rows and Cols must be 4");
    data_[0] = Vector<T, Rows>(s00, s10, s20, s30);
    data_[1] = Vector<T, Rows>(s01, s11, s21, s31);
    data_[2] = Vector<T, Rows>(s02, s12, s22, s32);
    data_[3] = Vector<T, Rows>(s03, s13, s23, s33);
  }

  /// @brief Create a Matrix with 2 columns from its columns.
  constexpr Matrix(const Vector<T, Rows>& column0,
                   const Vector<T, Rows>& column1)
    requires(Cols == 2)
      : Matrix(UninitializedTag{}) {
    data_[0] = column0;
    data_[1] = column1;
  }

  /// @brief Create a Matrix with 3 columns from its columns.
  constexpr Matrix(const Vector<T, Rows>& column0,
                   const Vector<T, Rows>& column1,
                   const Vector<T, Rows>& column2)
    requires(Cols == 3)
      : Matrix(UninitializedTag{}) {
    data_[0] = column0;
    data_[1] = column1;
    data_[2] = column2;
  }

  /// @brief Create 4x4 Matrix from 4, 4 element vectors.
  ///
  /// @note This method only works with a 4x4 Matrix.
  ///
  /// @param column0 Vector used for the first column.
  /// @param column1 Vector used for the second column.
  /// @param column2 Vector used for the third column.
  /// @param column3 Vector used for the fourth column.
  constexpr Matrix(const Vector<T, 4>& column0, const Vector<T, 4>& column1,
                   const Vector<T, 4>& column2, const Vector<T, 4>& column3)
      : Matrix(UninitializedTag{}) {
    static_assert(Rows == 4 && Cols == 4, "Rows and Cols must be 4");
    data_[0] = column0;
    data_[1] = column1;
    data_[2] = column2;
    data_[3] = column3;
  }

  /// @brief Create a Matrix from the first row * column elements of an array.
  ///
  /// @param a Array of values that the matrix will be iniitlized to.
  template <internal::PointerTo<T> P>
  explicit constexpr Matrix(P a) : Matrix(UninitializedTag{}) {
    MATHKATA_MAT_OPERATION((data_[i] = Vector<T, Rows>(&a[i * Rows])));
  }

  /// @brief Create a Matrix from an array of "Cols", "Rows" element packed
  /// vectors.
  ///
  /// @param vectors Array of "Cols", "Rows" element packed vectors.
  template <internal::PointerTo<VectorPacked<T, Rows>> P>
  explicit constexpr Matrix(P vectors) : Matrix(UninitializedTag{}) {
    MATHKATA_MAT_OPERATION((data_[i] = Vector<T, Rows>(vectors[i])));
  }

  /// @brief Access an element of the matrix.
  ///
  /// @param row Index of the row to access.
  /// @param column Index of the column to access.
  /// @return Const reference to the element.
  constexpr const T& operator()(const int row, const int column) const {
    return data_[column][row];
  }

  /// @brief Access an element of the Matrix.
  ///
  /// @param row Index of the row to access.
  /// @param column Index of the column to access.
  /// @return Reference to the data that can be modified by the caller.
  constexpr T& operator()(const int row, const int column) {
    return data_[column][row];
  }

  /// @brief Access an element of the Matrix.
  ///
  /// @param i Index of the element to access in flattened memory.  Where
  /// the column accessed is i / Rows and the row is i % Rows.
  /// @return Reference to the data that can be modified by the caller.
  constexpr const T& operator()(const int i) const { return operator[](i); }

  /// @brief Access an element of the Matrix.
  ///
  /// @param i Index of the element to access in flattened memory.  Where
  /// the column accessed is i / Rows and the row is i % Rows.
  /// @return Reference to the data that can be modified by the caller.
  constexpr T& operator()(const int i) { return operator[](i); }

  /// @brief Access an element of the Matrix.
  ///
  /// @param i Index of the element to access in flattened memory.  Where
  /// the column accessed is i / Rows and the row is i % Rows.
  /// @return Const reference to the data.
  constexpr const T& operator[](const int i) const {
    const int col = i / Rows;
    const int row = i % Rows;
    return data_[col][row];
  }

  /// @brief Access an element of the Matrix.
  ///
  /// @param i Index of the element to access in flattened memory.  Where
  /// the column accessed is i / Rows and the row is i % Rows.
  /// @return Reference to the data that can be modified by the caller.
  constexpr T& operator[](const int i) {
    const int col = i / Rows;
    const int row = i % Rows;
    return data_[col][row];
  }

  /// @brief pack the matrix to an array of "Rows" element vectors,
  /// one vector per matrix column.
  ///
  /// @param vector Array of "Cols" entries to write to.
  constexpr void pack(VectorPacked<T, Rows>* const vector) const {
    MATHKATA_MAT_OPERATION(getColumn(i).pack(&vector[i]));
  }

  /// @brief Access a column vector of the Matrix.
  ///
  /// @param i Index of the column to access.
  /// @return Reference to the data that can be modified by the caller.
  constexpr Vector<T, Rows>& getColumn(const int i) { return data_[i]; }

  /// @brief Access a column vector of the Matrix.
  ///
  /// @param i Index of the column to access.
  /// @return Const reference to the data.
  constexpr const Vector<T, Rows>& getColumn(const int i) const {
    return data_[i];
  }

  /// @brief Access a row vector of the Matrix.
  ///
  /// For a column-major matrix, this gathers one element from each column
  /// to form the row vector.
  ///
  /// @param i Index of the row to access.
  /// @return Vector containing the row elements.
  constexpr Vector<T, Cols> getRow(const int i) const {
    auto result = Vector<T, Cols>::uninitialized();
    for (int j = 0; j < Cols; j++) {
      result[j] = data_[j][i];
    }
    return result;
  }

  /// @brief Negate this Matrix.
  ///
  /// @return Matrix containing the result.
  constexpr Matrix<T, Rows, Cols> operator-() const {
    MATHKATA_MAT_OPERATOR(-data_[i]);
  }

  /// @brief Add a Matrix to this Matrix.
  ///
  /// @param m Matrix to add to this Matrix.
  /// @return Matrix containing the result.
  constexpr Matrix<T, Rows, Cols> operator+(
      const Matrix<T, Rows, Cols>& m) const {
    MATHKATA_MAT_OPERATOR(data_[i] + m.data_[i]);
  }

  /// @brief Subtract a Matrix from this Matrix.
  ///
  /// @param m Matrix to subtract from this Matrix.
  /// @return Matrix containing the result.
  constexpr Matrix<T, Rows, Cols> operator-(
      const Matrix<T, Rows, Cols>& m) const {
    MATHKATA_MAT_OPERATOR(data_[i] - m.data_[i]);
  }

  /// @brief Add a scalar to each element of this Matrix.
  ///
  /// @param s Scalar to add to this Matrix.
  /// @return Matrix containing the result.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols> operator+(S s) const {
    MATHKATA_MAT_OPERATOR(data_[i] + s);
  }

  /// @brief Subtract a scalar from each element of this Matrix.
  ///
  /// @param s Scalar to subtract from this matrix.
  /// @return Matrix containing the result.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols> operator-(S s) const {
    MATHKATA_MAT_OPERATOR(data_[i] - s);
  }

  /// @brief multiply each element of this Matrix with a scalar.
  ///
  /// @param s Scalar to multiply with this Matrix.
  /// @return Matrix containing the result.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols> operator*(S s) const {
    MATHKATA_MAT_OPERATOR(data_[i] * s);
  }

  /// @brief Divide each element of this Matrix by a scalar.
  ///
  /// @param s Scalar to divide this Matrix by. Must be non-zero.
  /// @return Matrix containing the result.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols> operator/(S s) const {
    if constexpr (std::is_floating_point_v<T>) {
      return (*this) * (T(1) / static_cast<T>(s));
    } else {
      // 1 / s truncates to zero for integers.
      MATHKATA_MAT_OPERATOR(data_[i] / s);
    }
  }

  /// @brief multiply this Matrix with another Matrix.
  ///
  /// @note This operator requires square matrices (Rows == Cols).
  /// For non-square matrix multiplication, use the free function
  /// mathkata::multiply() instead.
  ///
  /// @param m Matrix to multiply with this Matrix.
  /// @return Matrix containing the result.
  constexpr Matrix<T, Rows, Cols> operator*(
      const Matrix<T, Rows, Cols>& m) const {
    static_assert(Rows == Cols,
                  "operator* requires square matrices; use multiply() for "
                  "non-square matrix multiplication");
    auto result = Matrix<T, Rows, Cols>::uninitialized();
    timesHelper(*this, m, &result);
    return result;
  }

  /// @brief Add a Matrix to this Matrix (in-place).
  ///
  /// @param m Matrix to add to this Matrix.
  /// @return Reference to this class.
  constexpr Matrix<T, Rows, Cols>& operator+=(const Matrix<T, Rows, Cols>& m) {
    MATHKATA_MAT_SELF_OPERATOR(data_[i] += m.data_[i]);
  }

  /// @brief Subtract a Matrix from this Matrix (in-place).
  ///
  /// @param m Matrix to subtract from this Matrix.
  /// @return Reference to this class.
  constexpr Matrix<T, Rows, Cols>& operator-=(const Matrix<T, Rows, Cols>& m) {
    MATHKATA_MAT_SELF_OPERATOR(data_[i] -= m.data_[i]);
  }

  /// @brief Add a scalar to each element of this Matrix (in-place).
  ///
  /// @param s Scalar to add to each element of this Matrix.
  /// @return Reference to this class.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols>& operator+=(S s) {
    MATHKATA_MAT_SELF_OPERATOR(data_[i] += s);
  }

  /// @brief Subtract a scalar from each element of this Matrix (in-place).
  ///
  /// @param s Scalar to subtract from each element of this Matrix.
  /// @return Reference to this class.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols>& operator-=(S s) {
    MATHKATA_MAT_SELF_OPERATOR(data_[i] -= s);
  }

  /// @brief multiply each element of this Matrix with a scalar (in-place).
  ///
  /// @param s Scalar to multiply with each element of this Matrix.
  /// @return Reference to this class.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols>& operator*=(S s) {
    MATHKATA_MAT_SELF_OPERATOR(data_[i] *= s);
  }

  /// @brief Divide each element of this Matrix by a scalar (in-place).
  ///
  /// @param s Scalar to divide this Matrix by. Must be non-zero.
  /// @return Reference to this class.
  template <internal::ScalarFor<T> S>
  constexpr Matrix<T, Rows, Cols>& operator/=(S s) {
    return *this = *this / s;
  }

  /// @brief multiply this Matrix with another Matrix (in-place).
  ///
  /// @note This operator requires square matrices (Rows == Cols).
  /// For non-square matrix multiplication, use the free function
  /// mathkata::multiply() instead.
  ///
  /// @param m Matrix to multiply with this Matrix.
  /// @return Reference to this class.
  constexpr Matrix<T, Rows, Cols>& operator*=(const Matrix<T, Rows, Cols>& m) {
    static_assert(Rows == Cols,
                  "operator*= requires square matrices; use multiply() for "
                  "non-square matrix multiplication");
    const Matrix<T, Rows, Cols> copy_of_this(*this);
    timesHelper(copy_of_this, m, this);
    return *this;
  }

  /// @brief Calculate the inverse of this Matrix.
  ///
  /// This calculates the inverse Matrix such that
  /// <code>m * m.inverse()</code> is the identity.
  /// @pre The matrix must be invertible. In debug builds, an assertion failure
  ///      is triggered if the determinant is zero or not finite. A matrix that
  ///      is only nearly singular is still inverted, because camera matrices
  ///      with a small near plane often are. Use inverseWithDeterminantCheck()
  ///      when invertibility is uncertain.
  /// @return Matrix containing the result. If the determinant is zero or not
  ///      finite and assertions are disabled, every element is NaN.
  inline Matrix<T, Rows, Cols> inverse() const {
    auto inverse = Matrix<T, Rows, Cols>::uninitialized();
    if (!inverseHelper(*this, &inverse, T(0), T(0))) {
      assert(false && "Matrix is not invertible");
      return Matrix<T, Rows, Cols>(std::numeric_limits<T>::quiet_NaN());
    }
    return inverse;
  }

  /// @brief Calculate the inverse of this Matrix, reporting whether it exists.
  ///
  /// The matrix is treated as singular when its determinant is no larger than
  /// the rounding error made while computing it. That test is relative to the
  /// elements, so scaling a matrix does not change whether it is invertible.
  ///
  /// @note This is stricter than inverse(). It can reject the product of a
  /// projection and a view matrix when the camera is far from the origin and
  /// the near plane is close, although the inverse is still useful.
  ///
  /// @param inverse Receives the inverse; not written if there is none.
  /// @return Whether the matrix is invertible.
  inline bool inverseWithDeterminantCheck(
      Matrix<T, Rows, Cols>* const inverse) const {
    return inverseHelper(*this, inverse, T(0), kDeterminantTolerance<T>);
  }

  /// @brief Calculate the inverse of this Matrix, treating a determinant
  ///        smaller than a fixed threshold as singular.
  ///
  /// @note The determinant grows with the matrix scale raised to the number of
  /// dimensions, so a fixed threshold also rejects matrices that are merely
  /// small. Prefer the overload without a threshold.
  ///
  /// @param inverse Receives the inverse; not written if there is none.
  /// @param det_thresh Minimum absolute value of the determinant.
  /// @return Whether the matrix is invertible.
  inline bool inverseWithDeterminantCheck(Matrix<T, Rows, Cols>* const inverse,
                                          T det_thresh) const {
    return inverseHelper(*this, inverse, det_thresh, kDeterminantTolerance<T>);
  }

  /// @brief Calculate the determinant of this Matrix.
  ///
  /// Only available for square matrices of up to 4 rows.
  constexpr T determinant() const {
    static_assert(Rows == Cols, "Only square matrices have a determinant.");
    static_assert(Rows <= 4, "determinant() supports up to 4x4 matrices.");
    const Matrix<T, Rows, Cols>& m = *this;
    if constexpr (Rows == 1) {
      return m(0, 0);
    } else if constexpr (Rows == 2) {
      return m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0);
    } else if constexpr (Rows == 3) {
      return m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1))
             - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0))
             + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
    } else {
      // Pair the 2x2 determinants of the top rows with those of the bottom.
      const auto top = [&m](int a, int b) {
        return m(0, a) * m(1, b) - m(0, b) * m(1, a);
      };
      const auto bottom = [&m](int a, int b) {
        return m(2, a) * m(3, b) - m(2, b) * m(3, a);
      };
      return top(0, 1) * bottom(2, 3) - top(0, 2) * bottom(1, 3)
             + top(0, 3) * bottom(1, 2) + top(1, 2) * bottom(0, 3)
             - top(1, 3) * bottom(0, 2) + top(2, 3) * bottom(0, 1);
    }
  }

  /// @brief Calculate the transpose of this Matrix.
  ///
  /// @return The transpose of the specified Matrix.
  constexpr Matrix<T, Cols, Rows> transpose() const {
    auto transpose = Matrix<T, Cols, Rows>::uninitialized();
    MATHKATA_UNROLLED_LOOP(
        i, Cols,
        MATHKATA_UNROLLED_LOOP(j, Rows,
                               transpose.getColumn(j)[i] = getColumn(i)[j]))
    return transpose;
  }

  /// @brief Get the 2-dimensional translation of a 2-dimensional affine
  /// transform.
  ///
  /// @note 2-dimensional affine transforms are represented by 3x3 matrices.
  /// @return Vector with the first two components of column 2 of this Matrix.
  constexpr Vector<T, 2> translationVector2D() const {
    static_assert(Rows == 3 && Cols == 3, "Rows and Cols must be 3");
    return Vector<T, 2>(data_[2][0], data_[2][1]);
  }

  /// @brief Get the 3-dimensional translation of a 3-dimensional affine
  /// transform.
  ///
  /// @note 3-dimensional affine transforms are represented by 4x4 matrices.
  /// @return Vector with the first three components of column 3.
  constexpr Vector<T, 3> translationVector3D() const {
    static_assert(Rows == 4 && Cols == 4, "Rows and Cols must be 4");
    return Vector<T, 3>(data_[3][0], data_[3][1], data_[3][2]);
  }

  /// @brief Get the 3-dimensional scale along each local axis.
  ///
  /// @return Vector with the scale along each local axis.
  inline Vector<T, 3> scaleVector3D() const {
    static_assert(Rows >= 3 && Cols >= 3, "Rows and Cols must be at least 3");
    return Vector<T, 3>(data_[0].xyz().length(), data_[1].xyz().length(),
                        data_[2].xyz().length());
  }

  /// @brief Load from any byte-wise compatible external matrix.
  ///
  /// Format should be `Cols` vectors, each holding `Rows` values of type T.
  ///
  /// Use this for safe conversion from external matrix classes.
  /// Often, external libraries will have their own matrix types that are,
  /// byte-for-byte, exactly the same as mathkata::Matrix. This function allows
  /// you to load a mathkata::Matrix from those external types, without
  /// potential aliasing bugs that are caused by casting.
  ///
  /// @note If your external type gives you access to a T*, then you can
  ///       equivalently use the Matrix(const T*) constructor.
  ///
  /// @param compatible reference to a byte-wise compatible matrix structure;
  ///                   array of Cols x Rows Ts.
  /// @returns `compatible` loaded as a mathkata::Matrix.
  template <typename CompatibleT>
  static inline Matrix<T, Rows, Cols> fromType(const CompatibleT& compatible) {
    return fromTypeHelper<T, Rows, Cols, CompatibleT>(compatible);
  }

  /// @brief Load into any byte-wise compatible external matrix.
  ///
  /// Format should be `Cols` vectors, each holding `Rows` values of type T.
  ///
  /// Use this for safe conversion to external matrix classes.
  /// Often, external libraries will have their own matrix types that are,
  /// byte-for-byte, exactly the same as mathkata::Matrix. This function allows
  /// you to load an external type from a mathkata::Matrix, without potential
  /// aliasing bugs that are caused by casting.
  ///
  /// @param m reference to mathkata::Matrix to convert.
  /// @returns CompatibleT loaded from m.
  template <typename CompatibleT>
  static inline CompatibleT toType(const Matrix<T, Rows, Cols>& m) {
    return toTypeHelper<T, Rows, Cols, CompatibleT>(m);
  }

  /// @brief Calculate the outer product of two Vectors.
  ///
  /// @return Matrix containing the result.
  static constexpr Matrix<T, Rows, Cols> outerProduct(
      const Vector<T, Rows>& v1, const Vector<T, Cols>& v2) {
    return outerProductHelper(v1, v2);
  }

  /// @brief Calculate the hadamard / component-wise product of two matrices.
  ///
  /// @param m1 First Matrix.
  /// @param m2 Second Matrix.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, Rows, Cols> hadamardProduct(
      const Matrix<T, Rows, Cols>& m1, const Matrix<T, Rows, Cols>& m2) {
    MATHKATA_MAT_OPERATOR(hadamardProductHelper(m1.data_[i], m2.data_[i]));
  }

  /// @brief Calculate the identity Matrix.
  ///
  /// @return Matrix containing the result.
  static constexpr Matrix<T, Rows, Cols> identity() {
    return identityHelper<T, Rows, Cols>();
  }

  /// @brief Create a 3x3 translation Matrix from a 2-dimensional Vector.
  ///
  /// This matrix will have an empty or zero rotation component.
  ///
  /// @param v Vector of size 2.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 3> fromTranslationVector(const Vector<T, 2>& v) {
    return Matrix<T, 3>(1, 0, 0, 0, 1, 0, v[0], v[1], 1);
  }

  /// @brief Create a 4x4 translation Matrix from a 3-dimensional Vector.
  ///
  /// This matrix will have an empty or zero rotation component.
  ///
  /// @param v The vector of size 3.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 4> fromTranslationVector(const Vector<T, 3>& v) {
    return Matrix<T, 4>(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, v[0], v[1], v[2],
                        1);
  }

  /// @brief Create a square Matrix with the diagonal component set to v.
  ///
  /// This is an affine transform matrix, so the dimension of the vector is
  /// one less than the dimension of the matrix.
  ///
  /// @param v Vector containing components for scaling.
  /// @return Matrix with v along the diagonal, and 1 in the bottom right.
  static constexpr Matrix<T, Rows> fromScaleVector(
      const Vector<T, Rows - 1>& v) {
    // TODO OPT: Use a helper function in a similar way to identity to
    // construct the matrix for the specialized cases 2, 3, 4, and only run
    // this method in the general case. This will also allow you to use the
    // helper methods from specialized classes like Matrix<T, 4, 4>.
    Matrix<T, Rows> return_matrix(identity());
    for (int i = 0; i < Rows - 1; ++i) return_matrix(i, i) = v[i];
    return return_matrix;
  }

  /// @brief Create a 4x4 Matrix from a 3x3 rotation Matrix.
  ///
  /// This Matrix will have an empty or zero translation component.
  ///
  /// @param m 3x3 rotation Matrix.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 4> fromRotationMatrix(const Matrix<T, 3>& m) {
    return Matrix<T, 4>(m[0], m[1], m[2], 0, m[3], m[4], m[5], 0, m[6], m[7],
                        m[8], 0, 0, 0, 0, 1);
  }

  /// @brief Extracts the 3x3 rotation Matrix from a 4x4 Matrix.
  ///
  /// This resulting Matrix will contain the upper-left 3x3 sub-matrix of the
  /// input Matrix.
  ///
  /// @param m 4x4 Matrix.
  /// @return rotation Matrix containing the result.
  static constexpr Matrix<T, 3> toRotationMatrix(const Matrix<T, 4>& m) {
    return Matrix<T, 3>(m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]);
  }

  /// @brief Constructs a Matrix<float, 4> from an AffineTransform.
  ///
  /// @param affine An AffineTransform reference to be used to construct
  /// a Matrix<float, 4> by adding in the 'w' row of [0, 0, 0, 1].
  static constexpr Matrix<T, 4> fromAffineTransform(
      const Matrix<T, 4, 3>& affine) {
    return Matrix<T, 4>(affine[0], affine[4], affine[8], static_cast<T>(0),
                        affine[1], affine[5], affine[9], static_cast<T>(0),
                        affine[2], affine[6], affine[10], static_cast<T>(0),
                        affine[3], affine[7], affine[11], static_cast<T>(1));
  }

  /// @brief Converts a Matrix<float, 4> into an AffineTransform.
  ///
  /// @param m A Matrix<float, 4> reference to be converted into an
  /// AffineTransform by dropping the fixed 'w' row.
  ///
  /// @return Returns an AffineTransform that contains the essential
  /// transformation data from the Matrix<float, 4>.
  static constexpr Matrix<T, 4, 3> toAffineTransform(const Matrix<T, 4>& m) {
    return Matrix<T, 4, 3>(m[0], m[4], m[8], m[12], m[1], m[5], m[9], m[13],
                           m[2], m[6], m[10], m[14]);
  }

  /// @brief Create a 3x3 rotation Matrix from a 2D normalized directional
  /// Vector around the X axis.
  ///
  /// @param v 2D normalized directional Vector.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 3> rotationX(const Vector<T, 2>& v) {
    return Matrix<T, 3>(1, 0, 0, 0, v.x, v.y, 0, -v.y, v.x);
  }

  /// @brief Create a 3x3 rotation Matrix from a 2D normalized directional
  /// Vector around the Y axis.
  ///
  /// @param v 2D normalized directional Vector.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 3> rotationY(const Vector<T, 2>& v) {
    return Matrix<T, 3>(v.x, 0, -v.y, 0, 1, 0, v.y, 0, v.x);
  }

  /// @brief Create a 3x3 rotation Matrix from a 2D normalized directional
  /// Vector around the Z axis.
  ///
  /// @param v 2D normalized directional Vector.
  /// @return Matrix containing the result.
  static constexpr Matrix<T, 3> rotationZ(const Vector<T, 2>& v) {
    return Matrix<T, 3>(v.x, v.y, 0, -v.y, v.x, 0, 0, 0, 1);
  }

  /// @brief Create a 3x3 rotation Matrix from an angle (in radians) around
  /// the X axis.
  ///
  /// @param angle angle (in radians).
  /// @return Matrix containing the result.
  static inline Matrix<T, 3> rotationX(T angle) {
    return rotationX(Vector<T, 2>(std::cos(angle), std::sin(angle)));
  }

  /// @brief Create a 3x3 rotation Matrix from an angle (in radians) around
  /// the Y axis.
  ///
  /// @param angle angle (in radians).
  /// @return Matrix containing the result.
  static inline Matrix<T, 3> rotationY(T angle) {
    return rotationY(Vector<T, 2>(std::cos(angle), std::sin(angle)));
  }

  /// @brief Create a 3x3 rotation Matrix from an angle (in radians)
  /// around the Z axis.
  ///
  /// @param angle angle (in radians).
  /// @return Matrix containing the result.
  static inline Matrix<T, 3> rotationZ(T angle) {
    return rotationZ(Vector<T, 2>(std::cos(angle), std::sin(angle)));
  }

  /// @brief Create a 4x4 perspective Matrix.
  ///
  /// @tparam H Coordinate system handedness
  ///           (Handedness::kRightHanded or Handedness::kLeftHanded).
  /// @param fovy Field of view.
  /// @param aspect Aspect ratio.
  /// @param znear Near plane location.
  /// @param zfar Far plane location.
  /// @param depth_range DepthRange::kOpenGL for z in [-1,1] (default),
  ///                    DepthRange::kDirectX for z in [0,1].
  /// @return 4x4 perspective Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> perspective(
      T fovy, T aspect, T znear, T zfar,
      DepthRange depth_range = DepthRange::kOpenGL) {
    return perspectiveHelper<T, H>(fovy, aspect, znear, zfar, depth_range);
  }

  /// @brief Create a 4x4 perspective Matrix whose view need not be centered.
  ///
  /// This is for stereo views, portals and tiled rendering.
  ///
  /// @tparam H Coordinate system handedness.
  /// @param left Left edge of the view on the near plane.
  /// @param right Right edge of the view on the near plane.
  /// @param bottom Bottom edge of the view on the near plane.
  /// @param top Top edge of the view on the near plane.
  /// @param znear Near plane location.
  /// @param zfar Far plane location.
  /// @param depth_range The range that z maps to.
  /// @return 4x4 perspective Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> perspectiveOffCenter(
      T left, T right, T bottom, T top, T znear, T zfar,
      DepthRange depth_range = DepthRange::kOpenGL) {
    const T handedness = static_cast<T>(H);
    // The depth terms do not depend on the shape of the view.
    Matrix<T, 4, 4> m =
        perspectiveHelper<T, H>(T(1), T(1), znear, zfar, depth_range);
    m(0, 0) = T(2) * znear / (right - left);
    m(1, 1) = T(2) * znear / (top - bottom);
    m(0, 2) = handedness * (right + left) / (right - left);
    m(1, 2) = handedness * (top + bottom) / (top - bottom);
    return m;
  }

  /// @brief Create a 4x4 perspective Matrix without a far plane.
  ///
  /// @tparam H Coordinate system handedness.
  /// @param fovy Field of view.
  /// @param aspect Aspect ratio.
  /// @param znear Near plane location.
  /// @param depth_range The range that z maps to.
  /// @return 4x4 perspective Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> perspectiveInfinite(
      T fovy, T aspect, T znear, DepthRange depth_range = DepthRange::kOpenGL) {
    Matrix<T, 4, 4> m =
        perspectiveHelper<T, H>(fovy, aspect, znear, T(2) * znear, depth_range);
    m(2, 2) = -static_cast<T>(H);
    m(2, 3) = depth_range == DepthRange::kOpenGL ? T(-2) * znear : -znear;
    return m;
  }

  /// @brief Create a 4x4 perspective Matrix with reversed depth.
  ///
  /// z maps to 1 at the near plane and 0 at the far plane, which spreads the
  /// precision of a floating-point depth buffer much more evenly. Use it with
  /// a depth range of [0, 1], clear depth to 0 and keep the greater depth.
  ///
  /// @note Frustum::fromViewProjection() accepts this with
  /// DepthRange::kDirectX, but its near and far planes are swapped.
  ///
  /// @tparam H Coordinate system handedness.
  /// @param fovy Field of view.
  /// @param aspect Aspect ratio.
  /// @param znear Near plane location.
  /// @param zfar Far plane location.
  /// @return 4x4 perspective Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> perspectiveReverseZ(T fovy, T aspect, T znear,
                                                    T zfar) {
    return perspectiveHelper<T, H>(fovy, aspect, zfar, znear,
                                   DepthRange::kDirectX);
  }

  /// @brief Create a 4x4 perspective Matrix with reversed depth and no far
  /// plane.
  ///
  /// See perspectiveReverseZ(). z approaches 0 with distance.
  ///
  /// @tparam H Coordinate system handedness.
  /// @param fovy Field of view.
  /// @param aspect Aspect ratio.
  /// @param znear Near plane location.
  /// @return 4x4 perspective Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> perspectiveInfiniteReverseZ(T fovy, T aspect,
                                                            T znear) {
    Matrix<T, 4, 4> m = perspectiveHelper<T, H>(
        fovy, aspect, znear, T(2) * znear, DepthRange::kDirectX);
    m(2, 2) = T(0);
    m(2, 3) = znear;
    return m;
  }

  /// @brief Create a 4x4 orthographic Matrix.
  ///
  /// @tparam H Coordinate system handedness
  ///           (Handedness::kRightHanded or Handedness::kLeftHanded).
  /// @param left Left extent.
  /// @param right Right extent.
  /// @param bottom Bottom extent.
  /// @param top Top extent.
  /// @param znear Near plane location.
  /// @param zfar Far plane location.
  /// @param depth_range DepthRange::kOpenGL for z in [-1,1] (default),
  ///                    DepthRange::kDirectX for z in [0,1].
  /// @return 4x4 orthographic Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> ortho(
      T left, T right, T bottom, T top, T znear, T zfar,
      DepthRange depth_range = DepthRange::kOpenGL) {
    return orthoHelper<T, H>(left, right, bottom, top, znear, zfar,
                             depth_range);
  }

  /// @brief Create a 3-dimensional camera Matrix.
  ///
  /// @tparam H Coordinate system handedness
  ///           (Handedness::kRightHanded or Handedness::kLeftHanded).
  /// @param at The look-at target of the camera.
  /// @param eye The position of the camera.
  /// @param up The up vector in the world, for example (0, 1, 0) if the
  /// y-axis is up.
  /// @return 3-dimensional camera Matrix.
  template <Handedness H = Handedness::kRightHanded>
  static inline Matrix<T, 4, 4> lookAt(const Vector<T, 3>& at,
                                       const Vector<T, 3>& eye,
                                       const Vector<T, 3>& up) {
    return lookAtHelper<T, H>(at, eye, up);
  }

  /// @brief Create a 3-dimensional transform Matrix.
  ///
  /// @param position The position of the object.
  /// @param rotation The rotation of the object.
  /// @param scale The scale of the object.
  /// @return 3-dimensional transform Matrix.
  static constexpr Matrix<T, 4, 4> transform(const Vector<T, 3>& position,
                                             const Matrix<T, 3, 3>& rotation,
                                             const Vector<T, 3>& scale) {
    return transformHelper(position, rotation, scale);
  }

  /// @brief Get the window coordinate of a 3D position in object space.
  ///
  /// This is the inverse of unProject().
  ///
  /// @param object_coord The position in object space.
  /// @param model_view The Model View matrix.
  /// @param projection The projection matrix.
  /// @param window_width Width of the window.
  /// @param window_height Height of the window.
  /// @param result Output: the window coordinate, with a z of 0 on the near
  /// plane and 1 on the far plane. Not written on failure.
  /// @param depth_range The DepthRange that projection was created with.
  /// @return Whether the position is in front of the camera. It can still be
  /// outside of the window.
  static inline bool project(const Vector<T, 3>& object_coord,
                             const Matrix<T, 4, 4>& model_view,
                             const Matrix<T, 4, 4>& projection,
                             const T window_width, const T window_height,
                             Vector<T, 3>* result,
                             DepthRange depth_range = DepthRange::kOpenGL) {
    const Vector<T, 4> clip =
        projection * (model_view * Vector<T, 4>(object_coord, T(1)));
    if (!(clip.w > T(0))) {
      return false;
    }
    const Vector<T, 3> ndc = clip.xyz() / clip.w;
    *result = Vector<T, 3>(
        (ndc.x + T(1)) * window_width / T(2),
        (ndc.y + T(1)) * window_height / T(2),
        depth_range == DepthRange::kOpenGL ? (ndc.z + T(1)) / T(2) : ndc.z);
    return true;
  }

  /// @brief Get the 3D position in object space from a window coordinate.
  ///
  /// @param window_coord The window coordinate. The z value is for depth.
  /// A window coordinate on the near plane will have 0 as the z value.
  /// And a window coordinate on the far plane will have 1 as the z value.
  /// z value should be with in [0, 1] here.
  /// @param model_view The Model View matrix.
  /// @param projection The projection matrix.
  /// @param window_width Width of the window.
  /// @param window_height Height of the window.
  /// @param result Output: the mapped 3D position in object space.
  /// @param depth_range The DepthRange that projection was created with.
  /// @return Whether the unprojection succeeded. This can fail if the
  /// model-view-projection matrix is singular (not invertible), or if
  /// the homogeneous coordinate w is zero, or if the window_coord z
  /// value is outside the [0, 1] range.
  static inline bool unProject(const Vector<T, 3>& window_coord,
                               const Matrix<T, 4, 4>& model_view,
                               const Matrix<T, 4, 4>& projection,
                               const T window_width, const T window_height,
                               Vector<T, 3>* result,
                               DepthRange depth_range = DepthRange::kOpenGL) {
    return unProjectHelper(window_coord, model_view, projection, window_width,
                           window_height, *result, depth_range);
  }

  /// @brief multiply a Vector by a Matrix.
  ///
  /// @param v Vector to multiply.
  /// @param m Matrix to multiply.
  /// @return Matrix containing the result.
  friend constexpr Vector<T, Cols> operator*(const Vector<T, Rows>& v,
                                             const Matrix<T, Rows, Cols>& m) {
    const int Dims = Cols;
    MATHKATA_VECTOR_OPERATOR((Vector<T, Rows>::dotProduct(m.data_[i], v)));
  }

  // Dimensions of the matrix.
  /// Number of Rows in the matrix.
  static constexpr int kRows = Rows;
  /// Number of Cols in the matrix.
  static constexpr int kColumns = Cols;
  /// Total number of elements in the matrix.
  static constexpr int kElements = Rows * Cols;

  /// @brief Access the underlying column data array.
  ///
  /// @return Pointer to the first column vector.
  constexpr const Vector<T, Rows>* data() const { return data_; }

  /// @brief Access the underlying column data array.
  ///
  /// @return Pointer to the first column vector.
  constexpr Vector<T, Rows>* data() { return data_; }

  MATHKATA_DEFINE_CLASS_SIMD_AWARE_NEW_DELETE

 private:
  Vector<T, Rows> data_[Cols];
};
/// @}

/// @addtogroup mathkata_matrix
/// @{

/// @cond MATHKATA_INTERNAL
template <int index>
struct MathKataMatrixUnroller {
  template <class T, int Rows, int Cols>
  constexpr static bool NotEqual(const Matrix<T, Rows, Cols>& lhs,
                                 const Matrix<T, Rows, Cols>& rhs) {
    return (lhs[index] != rhs[index])
           || MathKataMatrixUnroller<index - 1>::NotEqual(lhs, rhs);
  }
};
template <>
struct MathKataMatrixUnroller<0> {
  template <class T, int Rows, int Cols>
  constexpr static bool NotEqual(const Matrix<T, Rows, Cols>& lhs,
                                 const Matrix<T, Rows, Cols>& rhs) {
    return lhs[0] != rhs[0];
  }
};
/// @endcond

/// @brief Compare 2 Matrices of the same size for inequality.
///
/// @note: The likelihood of two float values being the same is very small.
///
/// @return true if the elements of 2 matrices differ, false otherwise.
template <class T, int Rows, int Cols>
constexpr bool operator!=(const Matrix<T, Rows, Cols>& lhs,
                          const Matrix<T, Rows, Cols>& rhs) {
  return MathKataMatrixUnroller<Rows * Cols - 1>::NotEqual(lhs, rhs);
}

/// @brief Compare 2 Matrices of the same size for equality.
///
/// @return true if the 2 matrices contains the same values, false otherwise.
template <class T, int Rows, int Cols>
constexpr bool operator==(const Matrix<T, Rows, Cols>& lhs,
                          const Matrix<T, Rows, Cols>& rhs) {
  return !(lhs != rhs);
}

/// @brief multiply each element of a Matrix by a scalar.
///
/// @param s Scalar to multiply by.
/// @param m Matrix to multiply.
/// @return Matrix containing the result.
/// @tparam T Type of each element in the Matrix and the scalar type.
/// @tparam Rows Number of Rows in the matrix.
/// @tparam Cols Number of Cols in the matrix.
///
/// @related mathkata::Matrix
template <class T, int Rows, int Cols, internal::ScalarFor<T> S>
constexpr Matrix<T, Rows, Cols> operator*(S s, const Matrix<T, Rows, Cols>& m) {
  return m * static_cast<T>(s);
}

/// @brief multiply a Matrix by a Vector.
///
/// @note Template specialized versions are implemented for 2x2, 3x3, and 4x4
/// matrices to increase performance.
///
/// @param m Matrix to multiply.
/// @param v Vector to multiply.
/// @return Vector containing the result.
///
/// @related mathkata::Matrix
template <class T, int Rows, int Cols>
constexpr Vector<T, Rows> operator*(const Matrix<T, Rows, Cols>& m,
                                    const Vector<T, Cols>& v) {
  Vector<T, Rows> result(static_cast<T>(0));
  int offset = 0;
  for (int column = 0; column < Cols; column++) {
    for (int row = 0; row < Rows; row++) {
      result[row] += m[offset + row] * v[column];
    }
    offset += Rows;
  }
  return result;
}

/// @cond MATHKATA_INTERNAL
template <class T>
constexpr Vector<T, 2> operator*(const Matrix<T, 2, 2>& m,
                                 const Vector<T, 2>& v) {
  return Vector<T, 2>(m[0] * v[0] + m[2] * v[1], m[1] * v[0] + m[3] * v[1]);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
constexpr Vector<T, 3> operator*(const Matrix<T, 3, 3>& m,
                                 const Vector<T, 3>& v) {
  return Vector<T, 3>(m(0, 0) * v[0] + m(0, 1) * v[1] + m(0, 2) * v[2],
                      m(1, 0) * v[0] + m(1, 1) * v[1] + m(1, 2) * v[2],
                      m(2, 0) * v[0] + m(2, 1) * v[1] + m(2, 2) * v[2]);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
constexpr Vector<T, 4> operator*(const Matrix<T, 4, 4>& m,
                                 const Vector<T, 4>& v) {
  return Vector<T, 4>(
      m(0, 0) * v[0] + m(0, 1) * v[1] + m(0, 2) * v[2] + m(0, 3) * v[3],
      m(1, 0) * v[0] + m(1, 1) * v[1] + m(1, 2) * v[2] + m(1, 3) * v[3],
      m(2, 0) * v[0] + m(2, 1) * v[1] + m(2, 2) * v[2] + m(2, 3) * v[3],
      m(3, 0) * v[0] + m(3, 1) * v[1] + m(3, 2) * v[2] + m(3, 3) * v[3]);
}
/// @endcond

/// @brief multiply a 4x4 Matrix by a 3-dimensional Vector, with perspective
/// division.
///
/// This extends the 3D vector to homogeneous coordinates (w=1), multiplies by
/// the matrix, then performs perspective division by dividing xyz by the
/// resulting w component.
///
/// @warning The resulting w component must be non-zero. If the matrix is a
/// projective transform that maps the input point to w=0 (i.e. onto the plane
/// at infinity), this operation will produce Inf or NaN. Use the 4D overload
/// (Matrix * Vector<T,4>) if you need to handle this case yourself.
///
/// @note For affine transforms (where the bottom row of the matrix is
/// [0, 0, 0, 1]), the resulting w is always 1 and the perspective division is
/// a no-op. If you know your matrix is affine, you can avoid the division by
/// using @ref operator*(const Matrix<T,4,4>&, const Vector<T,4>&) directly
/// with a 4D vector, or by using transformPoint3D().
///
/// @param m 4x4 Matrix.
/// @param v 3-dimensional Vector.
/// @return 3-dimensional Vector result after perspective division.
///
/// @related mathkata::Matrix
template <class T>
constexpr Vector<T, 3> operator*(const Matrix<T, 4, 4>& m,
                                 const Vector<T, 3>& v) {
  Vector<T, 4> v4(v[0], v[1], v[2], T(1));
  v4 = m * v4;
  assert(v4[3] != 0);
  return Vector<T, 3>(v4[0] / v4[3], v4[1] / v4[3], v4[2] / v4[3]);
}

/// @brief transform a 3D point by a 4x4 affine matrix, without perspective
/// division.
///
/// This extends the 3D vector to homogeneous coordinates (w=1), multiplies by
/// the matrix, and returns the xyz components of the result without dividing
/// by w. This is correct and more efficient for affine transforms (where the
/// bottom row of the matrix is [0, 0, 0, 1]).
///
/// @note If the matrix is a projective (non-affine) transform, use
/// @ref operator*(const Matrix<T,4,4>&, const Vector<T,3>&) instead, which
/// performs the perspective division needed to produce correct results.
///
/// @param m 4x4 Matrix (assumed to be affine).
/// @param v 3-dimensional Vector representing a point.
/// @return 3-dimensional Vector result (no perspective division).
///
/// @related mathkata::Matrix
template <class T>
constexpr Vector<T, 3> transformPoint3D(const Matrix<T, 4, 4>& m,
                                        const Vector<T, 3>& v) {
  Vector<T, 4> v4(v[0], v[1], v[2], 1);
  v4 = m * v4;
  return Vector<T, 3>(v4[0], v4[1], v4[2]);
}

/// @cond MATHKATA_INTERNAL
/// @brief multiply a Matrix with another Matrix.
///
/// @note Template specialized versions are implemented for 2x2, 3x3, and 4x4
/// matrices to improve performance. 3x3 float is also specialized because if
/// SIMD is used the vectors of this type of length 4.
///
/// @param m1 Matrix to multiply.
/// @param m2 Matrix to multiply.
/// @param out_m Pointer to a Matrix which receives the result.
///
/// @tparam T Type of each element in the returned Matrix.
/// @tparam size1 Number of Rows in the returned Matrix and Cols in m1.
/// @tparam size2 Number of Cols in the returned Matrix and Rows in m2.
/// @tparam size3 Number of Cols in m3.
template <class T, int size1, int size2, int size3>
constexpr void timesHelper(const Matrix<T, size1, size2>& m1,
                           const Matrix<T, size2, size3>& m2,
                           Matrix<T, size1, size3>* out_m) {
  for (int i = 0; i < size1; i++) {
    for (int j = 0; j < size3; j++) {
      auto row = Vector<T, size2>::uninitialized();
      for (int k = 0; k < size2; k++) {
        row[k] = m1(i, k);
      }
      (*out_m)(i, j) = Vector<T, size2>::dotProduct(m2.getColumn(j), row);
    }
  }
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
constexpr void timesHelper(const Matrix<T, 2, 2>& m1, const Matrix<T, 2, 2>& m2,
                           Matrix<T, 2, 2>* out_m) {
  Matrix<T, 2, 2>& out = *out_m;
  out[0] = m1[0] * m2[0] + m1[2] * m2[1];
  out[1] = m1[1] * m2[0] + m1[3] * m2[1];
  out[2] = m1[0] * m2[2] + m1[2] * m2[3];
  out[3] = m1[1] * m2[2] + m1[3] * m2[3];
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <typename T>
constexpr void timesHelper(const Matrix<T, 3, 3>& m1, const Matrix<T, 3, 3>& m2,
                           Matrix<T, 3, 3>* out_m) {
  Matrix<T, 3, 3>& out = *out_m;
  {
    Vector<T, 3> row(m1[0], m1[3], m1[6]);
    out[0] = Vector<T, 3>::dotProduct(m2.getColumn(0), row);
    out[3] = Vector<T, 3>::dotProduct(m2.getColumn(1), row);
    out[6] = Vector<T, 3>::dotProduct(m2.getColumn(2), row);
  }
  {
    Vector<T, 3> row(m1[1], m1[4], m1[7]);
    out[1] = Vector<T, 3>::dotProduct(m2.getColumn(0), row);
    out[4] = Vector<T, 3>::dotProduct(m2.getColumn(1), row);
    out[7] = Vector<T, 3>::dotProduct(m2.getColumn(2), row);
  }
  {
    Vector<T, 3> row(m1[2], m1[5], m1[8]);
    out[2] = Vector<T, 3>::dotProduct(m2.getColumn(0), row);
    out[5] = Vector<T, 3>::dotProduct(m2.getColumn(1), row);
    out[8] = Vector<T, 3>::dotProduct(m2.getColumn(2), row);
  }
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
constexpr void timesHelper(const Matrix<T, 4, 4>& m1, const Matrix<T, 4, 4>& m2,
                           Matrix<T, 4, 4>* out_m) {
  Matrix<T, 4, 4>& out = *out_m;
  {
    Vector<T, 4> row(m1[0], m1[4], m1[8], m1[12]);
    out[0] = Vector<T, 4>::dotProduct(m2.getColumn(0), row);
    out[4] = Vector<T, 4>::dotProduct(m2.getColumn(1), row);
    out[8] = Vector<T, 4>::dotProduct(m2.getColumn(2), row);
    out[12] = Vector<T, 4>::dotProduct(m2.getColumn(3), row);
  }
  {
    Vector<T, 4> row(m1[1], m1[5], m1[9], m1[13]);
    out[1] = Vector<T, 4>::dotProduct(m2.getColumn(0), row);
    out[5] = Vector<T, 4>::dotProduct(m2.getColumn(1), row);
    out[9] = Vector<T, 4>::dotProduct(m2.getColumn(2), row);
    out[13] = Vector<T, 4>::dotProduct(m2.getColumn(3), row);
  }
  {
    Vector<T, 4> row(m1[2], m1[6], m1[10], m1[14]);
    out[2] = Vector<T, 4>::dotProduct(m2.getColumn(0), row);
    out[6] = Vector<T, 4>::dotProduct(m2.getColumn(1), row);
    out[10] = Vector<T, 4>::dotProduct(m2.getColumn(2), row);
    out[14] = Vector<T, 4>::dotProduct(m2.getColumn(3), row);
  }
  {
    Vector<T, 4> row(m1[3], m1[7], m1[11], m1[15]);
    out[3] = Vector<T, 4>::dotProduct(m2.getColumn(0), row);
    out[7] = Vector<T, 4>::dotProduct(m2.getColumn(1), row);
    out[11] = Vector<T, 4>::dotProduct(m2.getColumn(2), row);
    out[15] = Vector<T, 4>::dotProduct(m2.getColumn(3), row);
  }
}
/// @endcond

/// @brief multiply two matrices of arbitrary compatible dimensions.
///
/// Computes the matrix product m1 * m2 where m1 is an R1 x C1 matrix and m2
/// is a C1 x C2 matrix, producing an R1 x C2 result.  This function works
/// for both square and non-square matrices, unlike operator* which requires
/// square matrices.
///
/// @param m1 Matrix with R1 rows and C1 columns.
/// @param m2 Matrix with C1 rows and C2 columns.
/// @return Matrix with R1 rows and C2 columns containing the result.
///
/// @tparam T Type of each element in the matrices.
/// @tparam R1 Number of rows in m1 and the result.
/// @tparam C1 Number of columns in m1 / rows in m2.
/// @tparam C2 Number of columns in m2 and the result.
///
/// @related mathkata::Matrix
template <class T, int R1, int C1, int C2>
constexpr Matrix<T, R1, C2> multiply(const Matrix<T, R1, C1>& m1,
                                     const Matrix<T, C1, C2>& m2) {
  auto result = Matrix<T, R1, C2>::uninitialized();
  for (int c = 0; c < C2; ++c) {
    for (int r = 0; r < R1; ++r) {
      T sum = T(0);
      for (int k = 0; k < C1; ++k) {
        sum += m1(r, k) * m2(k, c);
      }
      result(r, c) = sum;
    }
  }
  return result;
}

/// @cond MATHKATA_INTERNAL
/// @brief Compute the identity matrix.
///
/// @return identity Matrix.
/// @tparam T Type of each element in the returned Matrix.
/// @tparam Rows Number of Rows in the returned Matrix.
/// @tparam Cols Number of Cols in the returned Matrix.
template <class T, int Rows, int Cols>
constexpr Matrix<T, Rows, Cols> identityHelper() {
  Matrix<T, Rows, Cols> return_matrix(T(0));
  int min_d = Rows < Cols ? Rows : Cols;
  for (int i = 0; i < min_d; ++i) return_matrix(i, i) = T(1);
  return return_matrix;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// @brief Compute the outer product of two vectors.
///
/// @note There are template specialization for 2x2, 3x3, and 4x4 matrices to
/// increase performance.
template <class T, int Rows, int Cols>
static constexpr Matrix<T, Rows, Cols> outerProductHelper(
    const Vector<T, Rows>& v1, const Vector<T, Cols>& v2) {
  Matrix<T, Rows, Cols> result(static_cast<T>(0));
  int offset = 0;
  for (int column = 0; column < Cols; column++) {
    for (int row = 0; row < Rows; row++) {
      result[row + offset] = v1[row] * v2[column];
    }
    offset += Rows;
  }
  return result;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
static constexpr Matrix<T, 2, 2> outerProductHelper(const Vector<T, 2>& v1,
                                                    const Vector<T, 2>& v2) {
  return Matrix<T, 2, 2>(v1[0] * v2[0], v1[1] * v2[0], v1[0] * v2[1],
                         v1[1] * v2[1]);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
static constexpr Matrix<T, 3, 3> outerProductHelper(const Vector<T, 3>& v1,
                                                    const Vector<T, 3>& v2) {
  return Matrix<T, 3, 3>(v1[0] * v2[0], v1[1] * v2[0], v1[2] * v2[0],
                         v1[0] * v2[1], v1[1] * v2[1], v1[2] * v2[1],
                         v1[0] * v2[2], v1[1] * v2[2], v1[2] * v2[2]);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
static constexpr Matrix<T, 4, 4> outerProductHelper(const Vector<T, 4>& v1,
                                                    const Vector<T, 4>& v2) {
  return Matrix<T, 4, 4>(
      v1[0] * v2[0], v1[1] * v2[0], v1[2] * v2[0], v1[3] * v2[0], v1[0] * v2[1],
      v1[1] * v2[1], v1[2] * v2[1], v1[3] * v2[1], v1[0] * v2[2], v1[1] * v2[2],
      v1[2] * v2[2], v1[3] * v2[2], v1[0] * v2[3], v1[1] * v2[3], v1[2] * v2[3],
      v1[3] * v2[3]);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// @brief Whether a determinant is indistinguishable from zero.
///
/// @param determinant The computed determinant.
/// @param magnitude The same sum of products as the determinant, but with the
///        absolute value of every term. Rounding error is proportional to it.
/// @param tolerance Rounding error relative to the magnitude, or 0 to only
///        check that the determinant can be divided by.
/// @return true if the determinant is zero, not finite, or all rounding error.
template <class T>
inline bool isSingularHelper(T determinant, T magnitude, T tolerance) {
  const T size = determinant < T(0) ? -determinant : determinant;
  if (!(size > T(0)) || size > std::numeric_limits<T>::max()) return true;
  return tolerance > T(0) && !(size > tolerance * magnitude);
}

/// @brief Absolute value that also accepts integers.
template <class T>
constexpr T absHelper(T value) {
  return value < T(0) ? -value : value;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// @brief Compute the inverse of a matrix.
///
/// There is template specialization  for 2x2, 3x3, and 4x4 matrices to
/// increase performance. inverse is not implemented for dense matrices that
/// are not of size 2x2, 3x3, and 4x4.  The matrix is reported as singular if
/// isSingularHelper() says so or its determinant is below det_thresh.
template <class T, int Rows, int Cols>
inline bool inverseHelper(const Matrix<T, Rows, Cols>& m,
                          Matrix<T, Rows, Cols>* const inverse, T det_thresh,
                          T tolerance) {
  static_assert(sizeof(T) == 0,
                "Matrix::inverse() is only implemented for "
                "2x2, 3x3, and 4x4 matrices");
  (void)m;
  (void)inverse;
  (void)det_thresh;
  (void)tolerance;
  return false;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
inline bool inverseHelper(const Matrix<T, 2, 2>& m,
                          Matrix<T, 2, 2>* const inverse, T det_thresh,
                          T tolerance) {
  const T determinant = m[0] * m[3] - m[1] * m[2];
  if (isSingularHelper(determinant,
                       absHelper(m[0] * m[3]) + absHelper(m[1] * m[2]),
                       tolerance)
      || absHelper(determinant) < det_thresh) {
    return false;
  }
  *inverse = Matrix<T, 2, 2>(m[3], -m[1], -m[2], m[0]) / determinant;
  return true;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// @brief Invert a 3x3 matrix whose elements may carry rounding error.
///
/// @param m Matrix to invert.
/// @param magnitude Matrix of the magnitudes that went into each element of m,
///        which is |m| when m is exact.
/// @param inverse Receives the inverse; not written if there is none.
/// @param det_thresh Minimum absolute value of the determinant.
/// @param tolerance See isSingularHelper().
/// @return Whether the matrix is invertible.
template <class T>
inline bool inverse3x3Helper(const Matrix<T, 3, 3>& m,
                             const Matrix<T, 3, 3>& magnitude,
                             Matrix<T, 3, 3>* const inverse, T det_thresh,
                             T tolerance) {
  // Find determinant of matrix.
  const T sub11 = m[4] * m[8] - m[5] * m[7];
  const T sub12 = -m[1] * m[8] + m[2] * m[7];
  const T sub13 = m[1] * m[5] - m[2] * m[4];
  const T determinant = m[0] * sub11 + m[3] * sub12 + m[6] * sub13;
  const Matrix<T, 3, 3>& a = magnitude;
  const T determinant_magnitude = a[0] * (a[4] * a[8] + a[5] * a[7])
                                  + a[3] * (a[1] * a[8] + a[2] * a[7])
                                  + a[6] * (a[1] * a[5] + a[2] * a[4]);
  if (isSingularHelper(determinant, determinant_magnitude, tolerance)
      || absHelper(determinant) < det_thresh) {
    return false;
  }
  // Find determinants of 2x2 submatrices for the elements of the inverse.
  *inverse = Matrix<T, 3, 3>(
      sub11, sub12, sub13, m[6] * m[5] - m[3] * m[8], m[0] * m[8] - m[6] * m[2],
      m[3] * m[2] - m[0] * m[5], m[3] * m[7] - m[6] * m[4],
      m[6] * m[1] - m[0] * m[7], m[0] * m[4] - m[3] * m[1]);
  *inverse /= determinant;
  return true;
}

template <class T>
inline bool inverseHelper(const Matrix<T, 3, 3>& m,
                          Matrix<T, 3, 3>* const inverse, T det_thresh,
                          T tolerance) {
  auto magnitude = Matrix<T, 3, 3>::uninitialized();
  for (int i = 0; i < 9; ++i) magnitude[i] = absHelper(m[i]);
  return inverse3x3Helper(m, magnitude, inverse, det_thresh, tolerance);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
inline int findLargestPivotElem(const Matrix<T, 4, 4>& m) {
  Vector<T, 4> fabs_column(absHelper(m[0]), absHelper(m[1]), absHelper(m[2]),
                           absHelper(m[3]));
  if (fabs_column[0] > fabs_column[1]) {
    if (fabs_column[0] > fabs_column[2]) {
      if (fabs_column[0] > fabs_column[3]) {
        return 0;
      } else {
        return 3;
      }
    } else if (fabs_column[2] > fabs_column[3]) {
      return 2;
    } else {
      return 3;
    }
  } else if (fabs_column[1] > fabs_column[2]) {
    if (fabs_column[1] > fabs_column[3]) {
      return 1;
    } else {
      return 3;
    }
  } else if (fabs_column[2] > fabs_column[3]) {
    return 2;
  } else {
    return 3;
  }
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <class T>
bool inverseHelper(const Matrix<T, 4, 4>& m, Matrix<T, 4, 4>* const inverse,
                   T det_thresh, T tolerance) {
  // This will find the pivot element.
  int pivot_elem = findLargestPivotElem(m);
  // This will perform the pivot and find the row, column, and 3x3 submatrix
  // for this pivot.
  auto row = Vector<T, 3>::uninitialized();
  auto column = Vector<T, 3>::uninitialized();
  auto matrix = Matrix<T, 3>::uninitialized();
  if (pivot_elem == 0) {
    row = Vector<T, 3>(m[4], m[8], m[12]);
    column = Vector<T, 3>(m[1], m[2], m[3]);
    matrix =
        Matrix<T, 3>(m[5], m[6], m[7], m[9], m[10], m[11], m[13], m[14], m[15]);
  } else if (pivot_elem == 1) {
    row = Vector<T, 3>(m[5], m[9], m[13]);
    column = Vector<T, 3>(m[0], m[2], m[3]);
    matrix =
        Matrix<T, 3>(m[4], m[6], m[7], m[8], m[10], m[11], m[12], m[14], m[15]);
  } else if (pivot_elem == 2) {
    row = Vector<T, 3>(m[6], m[10], m[14]);
    column = Vector<T, 3>(m[0], m[1], m[3]);
    matrix =
        Matrix<T, 3>(m[4], m[5], m[7], m[8], m[9], m[11], m[12], m[13], m[15]);
  } else {
    row = Vector<T, 3>(m[7], m[11], m[15]);
    column = Vector<T, 3>(m[0], m[1], m[2]);
    matrix =
        Matrix<T, 3>(m[4], m[5], m[6], m[8], m[9], m[10], m[12], m[13], m[14]);
  }
  T pivot_value = m[pivot_elem];
  if (pivot_value == T(0)) {
    return false;
  }
  // This will compute the inverse using the row, column, and 3x3 submatrix.
  T inv = T(-1) / pivot_value;
  row *= inv;
  const Matrix<T, 3> update = Matrix<T, 3>::outerProduct(column, row);
  // Adding the update can cancel, leaving rounding error the size of the terms
  // rather than of the sum, so the singularity test needs the terms.
  auto magnitude = Matrix<T, 3>::uninitialized();
  for (int i = 0; i < 9; ++i) {
    magnitude[i] = absHelper(matrix[i]) + absHelper(update[i]);
  }
  matrix += update;
  auto mat_inverse = Matrix<T, 3>::uninitialized();
  // The determinant of m is the pivot times that of the 3x3 matrix.
  if (!inverse3x3Helper(matrix, magnitude, &mat_inverse,
                        det_thresh / absHelper(pivot_value), tolerance)) {
    return false;
  }
  Vector<T, 3> col_inverse = mat_inverse * (column * inv);
  Vector<T, 3> row_inverse = row * mat_inverse;
  T pivot_inverse = Vector<T, 3>::dotProduct(row, col_inverse) - inv;
  if (pivot_elem == 0) {
    *inverse = Matrix<T, 4, 4>(
        pivot_inverse, col_inverse[0], col_inverse[1], col_inverse[2],
        row_inverse[0], mat_inverse[0], mat_inverse[1], mat_inverse[2],
        row_inverse[1], mat_inverse[3], mat_inverse[4], mat_inverse[5],
        row_inverse[2], mat_inverse[6], mat_inverse[7], mat_inverse[8]);
  } else if (pivot_elem == 1) {
    *inverse = Matrix<T, 4, 4>(
        row_inverse[0], mat_inverse[0], mat_inverse[1], mat_inverse[2],
        pivot_inverse, col_inverse[0], col_inverse[1], col_inverse[2],
        row_inverse[1], mat_inverse[3], mat_inverse[4], mat_inverse[5],
        row_inverse[2], mat_inverse[6], mat_inverse[7], mat_inverse[8]);
  } else if (pivot_elem == 2) {
    *inverse = Matrix<T, 4, 4>(
        row_inverse[0], mat_inverse[0], mat_inverse[1], mat_inverse[2],
        row_inverse[1], mat_inverse[3], mat_inverse[4], mat_inverse[5],
        pivot_inverse, col_inverse[0], col_inverse[1], col_inverse[2],
        row_inverse[2], mat_inverse[6], mat_inverse[7], mat_inverse[8]);
  } else {
    *inverse = Matrix<T, 4, 4>(
        row_inverse[0], mat_inverse[0], mat_inverse[1], mat_inverse[2],
        row_inverse[1], mat_inverse[3], mat_inverse[4], mat_inverse[5],
        row_inverse[2], mat_inverse[6], mat_inverse[7], mat_inverse[8],
        pivot_inverse, col_inverse[0], col_inverse[1], col_inverse[2]);
  }
  return true;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Create a 4x4 perspective matrix.
///
/// OpenGL convention (z maps to [-1, 1]):
///   m[2][2] = (znear + zfar) / (znear - zfar)
///   m[3][2] = (2 * znear * zfar) / (znear - zfar)
///
/// DirectX convention (z maps to [0, 1]):
///   m[2][2] = zfar / (znear - zfar)
///   m[3][2] = (znear * zfar) / (znear - zfar)
template <class T, Handedness H>
inline Matrix<T, 4, 4> perspectiveHelper(T fovy, T aspect, T znear, T zfar,
                                         DepthRange depth_range) {
  const T handedness = static_cast<T>(H);
  const T y = T(1) / std::tan(fovy * T(0.5));
  const T x = y / aspect;
  const T zdist = (znear - zfar);
  T zz, zw;
  if (depth_range == DepthRange::kOpenGL) {
    // OpenGL: near plane -> z = -1, far plane -> z = 1
    zz = (znear + zfar) / zdist;
    zw = T(2) * znear * zfar / zdist;
  } else {
    // DirectX: near plane -> z = 0, far plane -> z = 1
    zz = zfar / zdist;
    zw = znear * zfar / zdist;
  }
  return Matrix<T, 4, 4>(x, 0, 0, 0, 0, y, 0, 0, 0, 0, zz * handedness,
                         T(-1) * handedness, 0, 0, zw, 0);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Create a 4x4 orthographic matrix.
///
/// OpenGL convention (z maps to [-1, 1]):
///   m[2][2] = -2 / (zfar - znear)
///   m[3][2] = -(zfar + znear) / (zfar - znear)
///
/// DirectX convention (z maps to [0, 1]):
///   m[2][2] = -1 / (zfar - znear)
///   m[3][2] = -znear / (zfar - znear)
template <class T, Handedness H>
static inline Matrix<T, 4, 4> orthoHelper(T left, T right, T bottom, T top,
                                          T znear, T zfar,
                                          DepthRange depth_range) {
  const T handedness = static_cast<T>(H);
  const T zdist = zfar - znear;
  T zz, zw;
  if (depth_range == DepthRange::kOpenGL) {
    // OpenGL: near plane -> z = -1, far plane -> z = 1
    zz = -handedness * static_cast<T>(2) / zdist;
    zw = -(zfar + znear) / zdist;
  } else {
    // DirectX: near plane -> z = 0, far plane -> z = 1
    zz = -handedness * static_cast<T>(1) / zdist;
    zw = -znear / zdist;
  }
  return Matrix<T, 4, 4>(static_cast<T>(2) / (right - left), 0, 0, 0, 0,
                         static_cast<T>(2) / (top - bottom), 0, 0, 0, 0, zz, 0,
                         -(right + left) / (right - left),
                         -(top + bottom) / (top - bottom), zw,
                         static_cast<T>(1));
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Calculate the axes required to construct a 3-dimensional camera matrix that
/// looks at "at" from eye position "eye" with the up vector "up".  The axes
/// are returned in a 4 element "axes" array.
template <class T, Handedness H>
static void lookAtHelperCalculateAxes(const Vector<T, 3>& at,
                                      const Vector<T, 3>& eye,
                                      const Vector<T, 3>& up,
                                      Vector<T, 3>* const axes) {
  const T handedness = static_cast<T>(H);
  // Notice that y-axis is always the same regardless of handedness.
  axes[2] = (at - eye).normalized();
  axes[0] = Vector<T, 3>::crossProduct(up, axes[2]).normalized();
  axes[1] = Vector<T, 3>::crossProduct(axes[2], axes[0]);
  axes[3] = Vector<T, 3>(handedness * Vector<T, 3>::dotProduct(axes[0], eye),
                         -Vector<T, 3>::dotProduct(axes[1], eye),
                         handedness * Vector<T, 3>::dotProduct(axes[2], eye));

  // Default calculation is left-handed (i.e. handedness=-1).
  // Negate x and z axes for right-handed (i.e. handedness=+1) case.
  const T neg = -handedness;
  axes[0] *= neg;
  axes[2] *= neg;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Create a 3-dimensional camera matrix.
template <class T, Handedness H>
static inline Matrix<T, 4, 4> lookAtHelper(const Vector<T, 3>& at,
                                           const Vector<T, 3>& eye,
                                           const Vector<T, 3>& up) {
  UninitializedArray<Vector<T, 3>, 4> axes;
  lookAtHelperCalculateAxes<T, H>(at, eye, up, axes.data());
  const Vector<T, 4> column0(axes[0][0], axes[1][0], axes[2][0], 0);
  const Vector<T, 4> column1(axes[0][1], axes[1][1], axes[2][1], 0);
  const Vector<T, 4> column2(axes[0][2], axes[1][2], axes[2][2], 0);
  const Vector<T, 4> column3(axes[3], 1);
  return Matrix<T, 4, 4>(column0, column1, column2, column3);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Create a 3-dimensional transform matrix.
template <class T>
static constexpr Matrix<T, 4, 4> transformHelper(
    const Vector<T, 3>& position, const Matrix<T, 3, 3>& rotation,
    const Vector<T, 3>& scale) {
  Vector<T, 4> c0(rotation(0, 0), rotation(1, 0), rotation(2, 0), 0);
  Vector<T, 4> c1(rotation(0, 1), rotation(1, 1), rotation(2, 1), 0);
  Vector<T, 4> c2(rotation(0, 2), rotation(1, 2), rotation(2, 2), 0);
  Vector<T, 4> c3(0, 0, 0, 1);
  c0 *= scale.x;
  c1 *= scale.y;
  c2 *= scale.z;
  c3[0] = position.x;
  c3[1] = position.y;
  c3[2] = position.z;
  return Matrix<T, 4, 4>(c0, c1, c2, c3);
}
/// @endcond

/// @cond MATHKATA_INTERNAL
/// Get the 3D position in object space from a window coordinate.
template <class T>
static inline bool unProjectHelper(const Vector<T, 3>& window_coord,
                                   const Matrix<T, 4, 4>& model_view,
                                   const Matrix<T, 4, 4>& projection,
                                   const T window_width, const T window_height,
                                   Vector<T, 3>& result,
                                   DepthRange depth_range) {
  if (window_coord.z < static_cast<T>(0)
      || window_coord.z > static_cast<T>(1)) {
    // window_coord.z should be with in [0, 1]
    // 0: near plane
    // 1: far plane
    return false;
  }
  Matrix<T, 4, 4> mvp = projection * model_view;
  auto matrix = Matrix<T, 4, 4>::uninitialized();
  // The strict check would reject cameras that are far from the origin.
  if (!inverseHelper(mvp, &matrix, T(0), T(0))) {
    return false;
  }
  Vector<T, 4> standardized = Vector<T, 4>(
      static_cast<T>(2) * (window_coord.x - window_width) / window_width
          + static_cast<T>(1),
      static_cast<T>(2) * (window_coord.y - window_height) / window_height
          + static_cast<T>(1),
      depth_range == DepthRange::kOpenGL
          ? static_cast<T>(2) * window_coord.z - static_cast<T>(1)
          : window_coord.z,
      static_cast<T>(1));

  Vector<T, 4> multiply = matrix * standardized;
  if (multiply.w == static_cast<T>(0)) {
    return false;
  }
  result = multiply.xyz() / multiply.w;
  return true;
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <typename T, int Rows, int Cols, typename CompatibleT>
static inline Matrix<T, Rows, Cols> fromTypeHelper(
    const CompatibleT& compatible) {
  // Use memcpy to safely reinterpret between compatible types without
  // undefined behavior. The compiler will optimize memcpy of small types
  // into simple register moves.
  UninitializedArray<VectorPacked<T, Rows>, Cols> packed;
  static_assert(sizeof(compatible) == sizeof(packed),
                "Conversion size mismatch.");
  std::memcpy(static_cast<void*>(packed.data()), &compatible, sizeof(packed));
  return Matrix<T, Rows, Cols>(packed.data());
}
/// @endcond

/// @cond MATHKATA_INTERNAL
template <typename T, int Rows, int Cols, typename CompatibleT>
static inline CompatibleT toTypeHelper(const Matrix<T, Rows, Cols>& m) {
  // Use memcpy to safely reinterpret between compatible types without
  // undefined behavior. The compiler will optimize memcpy of small types
  // into simple register moves.
  UninitializedArray<VectorPacked<T, Rows>, Cols> packed;
  static_assert(sizeof(CompatibleT) == sizeof(packed),
                "Conversion size mismatch.");
  m.pack(packed.data());
  CompatibleT compatible;
  std::memcpy(&compatible, static_cast<const void*>(packed.data()),
              sizeof(packed));
  return compatible;
}
/// @endcond

/// @brief Whether each pair of elements differs by no more than a tolerance.
template <class T, int Rows, int Cols>
constexpr bool approxEqual(const Matrix<T, Rows, Cols>& a,
                           const Matrix<T, Rows, Cols>& b,
                           std::type_identity_t<T> tolerance) {
  for (int i = 0; i < Cols; ++i) {
    if (!approxEqual(a.getColumn(i), b.getColumn(i), tolerance)) return false;
  }
  return true;
}

/// @brief Calculate the matrix that transforms surface normals.
///
/// Normals have to stay perpendicular to a surface, so they do not transform
/// like directions when the scale is not uniform. Normalize the results.
///
/// @pre The upper-left 3x3 of m must be invertible.
/// @param m Matrix that transforms the surface.
/// @return Inverse transpose of the upper-left 3x3 of m.
template <class T>
inline Matrix<T, 3> normalMatrix(const Matrix<T, 4>& m) {
  return Matrix<T, 3>(m(0, 0), m(1, 0), m(2, 0), m(0, 1), m(1, 1), m(2, 1),
                      m(0, 2), m(1, 2), m(2, 2))
      .inverse()
      .transpose();
}

/// @typedef AffineTransform
///
/// @brief A typedef representing a 4x3 float affine transformation.
/// Since the last row ('w' row) of an affine transformation is fixed,
/// this data type only includes the variable information for the transform.
typedef Matrix<float, 4, 3> AffineTransform;

/// @brief Combine two affine transforms stored like AffineTransform.
///
/// @param a Transform to apply last.
/// @param b Transform to apply first.
/// @return The same as multiplying the 4x4 matrices.
template <class T>
constexpr Matrix<T, 4, 3> affineMultiply(const Matrix<T, 4, 3>& a,
                                         const Matrix<T, 4, 3>& b) {
  return Matrix<T, 4>::toAffineTransform(
      Matrix<T, 4>::fromAffineTransform(a)
      * Matrix<T, 4>::fromAffineTransform(b));
}

/// @brief Apply an affine transform stored like AffineTransform to a point.
template <class T>
constexpr Vector<T, 3> affineTransformPoint(const Matrix<T, 4, 3>& m,
                                            const Vector<T, 3>& point) {
  // Each column holds one row of the transform.
  const Vector<T, 4> p(point, T(1));
  return Vector<T, 3>(dotProductHelper(m.getColumn(0), p),
                      dotProductHelper(m.getColumn(1), p),
                      dotProductHelper(m.getColumn(2), p));
}

/// @brief Invert an affine transform stored like AffineTransform.
///
/// @param m Transform to invert.
/// @param inverse Receives the inverse; not written if there is none.
/// @return false if the determinant is zero or not finite.
template <class T>
inline bool affineInverse(const Matrix<T, 4, 3>& m,
                          Matrix<T, 4, 3>* const inverse) {
  const Matrix<T, 3> linear = Matrix<T, 3>(
      m.getColumn(0).xyz(), m.getColumn(1).xyz(), m.getColumn(2).xyz());
  // This is the transpose of the inverse, so its columns are rows as well.
  auto rows = Matrix<T, 3>::uninitialized();
  if (!inverseHelper(linear, &rows, T(0), T(0))) return false;
  const Vector<T, 3> translation(m(3, 0), m(3, 1), m(3, 2));
  *inverse = Matrix<T, 4, 3>(
      Vector<T, 4>(rows.getColumn(0),
                   -dotProductHelper(rows.getColumn(0), translation)),
      Vector<T, 4>(rows.getColumn(1),
                   -dotProductHelper(rows.getColumn(1), translation)),
      Vector<T, 4>(rows.getColumn(2),
                   -dotProductHelper(rows.getColumn(2), translation)));
  return true;
}
/// @}

}  // namespace mathkata

#ifdef _MSC_VER
#pragma warning(pop)
#endif

// Include SIMD-optimized 4x4 matrix operations when SIMD is enabled.
// These replace the scalar timesHelper and operator* specializations above.
#include "mathkata/internal/matrix_4x4_simd.h"

#endif  // MATHKATA_MATRIX_H_
