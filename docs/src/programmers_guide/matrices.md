Matrices    {#mathkata_guide_matrices}
========

Matrices consist of a set of elements (usually floating point or integer
scalars) arranged in rows and columns.  For more information see
[this description](http://en.wikipedia.org/wiki/Matrix_(mathematics))
of matrices.

The [MathKata][] [Matrix][] class is a template declared in
[mathkata/matrix.h](@ref mathkata/matrix.h) which has been specialized and
optimized for the most regularly used case (floating point elements with
4 rows and 4 columns).
Implementing [Matrix][] as a template reduces code duplication, provides
compile time optimization opportunities through specialization and allows
users to use the class with any scalar type.

# Declaration  {#mathkata_guide_matrices_declaration}

The [Matrix][] class template takes either 2 or 3 arguments in the form:

    * Matrix<type, number_of_rows_and_columns>
    * Matrix<type, number_of_rows, number_of_columns>

For example, a floating point 4 row, 4 column (4x4) matrix can be declared
using either:

~~~{.cpp}
    auto matrix =
        mathkata::Matrix<float, 4, 4>::uninitialized();
~~~

or:

~~~{.cpp}
    auto matrix =
        mathkata::Matrix<float, 4>::uninitialized();
~~~

To eliminate the need for explicit template instantiation for common matrices,
[GLSL][] style `typedef`s are provided in
[mathkata/glsl_mappings.h](@ref mathkata/glsl_mappings.h).  Using a [GLSL][]
style `typedef` a 4x4 floating point matrix variable is declared
using the following:

~~~{.cpp}
    auto matrix =
        mathkata::mat4::uninitialized();
~~~

## Initialization  {#mathkata_guide_matrices_initialization}

[Matrix][] has no default constructor: `mathkata::mat2 m;` does not compile, so
a value cannot be left unassigned by accident, and neither can a member of an
enclosing type that forgets to initialize it. Where the values really are
about to be overwritten, `auto m = mathkata::mat2::uninitialized();` says so
explicitly and writes nothing. Constructors are provided for common matrix sizes
that allow initialization on construction. For example, to initialize a 2x2
floating point matrix:

~~~{.cpp}
    mathkata::mat2 matrix(1.0f, 2.0f,  // column 0
                        3.0f, 4.0f); // column 1
~~~

It's also possible to initialize a [Matrix][] with another instance:

~~~{.cpp}
    const mathkata::mat2 matrix1(1.0f, 2.0f,  // column 0
                               3.0f, 4.0f); // column 1
    mathkata::mat2 matrix2(matrix1);
~~~

This can also be achieved with:

~~~{.cpp}
    const mathkata::mat2 matrix1(1.0f, 2.0f,  // column 0
                               3.0f, 4.0f); // column 1
    mathkata::mat2 matrix2 = matrix1;
~~~

# Accessors    {#mathkata_guide_matrices_accessors}

[Matrix][] provides an array operator to retrieve individual elements in a
flattened array and a parenthesis operator to access an element by row and
column index.

When using the array operator, the [Matrix][] is indexed by rows then columns.
For example, a 3x3 matrix will access the following locations:

Array Index | Column | Row
------------|--------|--------
0           | 0      | 0
1           | 0      | 1
2           | 0      | 2
3           | 1      | 0
4           | 1      | 1
5           | 1      | 2
6           | 2      | 0
7           | 2      | 1
8           | 2      | 2

For example, to access column 1, row 2 of a 3x3 matrix using the array
operator, use index "5":

~~~{.cpp}
    const mathkata::mat3 matrix(1.0f, 2.0f, 3.0f,   // column 0
                              4.0f, 5.0f, 6.0f,   // column 1
                              7.0f, 8.0f, 9.0f);  // column 2
    float column1_row2 = matrix[5]; // 6.0f
~~~

The parenthesis operator allows access to an element by specifying the row
and column indices directly.  For example, to access column 1, row 2 of a
3x3 matrix:

~~~{.cpp}
    const mathkata::mat3 matrix(1.0f, 2.0f, 3.0f,   // column 0
                              4.0f, 5.0f, 6.0f,   // column 1
                              7.0f, 8.0f, 9.0f);  // column 2
    float column1_row2 = matrix(2, 1);
~~~


## Assignment    {#mathkata_guide_matrices_assignment}

[Matrix][] array and parenthesis operators return a reference to an element
which can be modified by the caller.

For example, to update column 1, row 2 of a 3x3 matrix using the array
operator:

~~~{.cpp}
    mathkata::mat3 matrix(1.0f, 2.0f, 3.0f,   // column 0
                        4.0f, 5.0f, 0.0f,   // column 1
                        7.0f, 8.0f, 9.0f);  // column 2
    matrix[5] = 6.0f;
~~~

To update column 1, row 2 of a 3x3 matrix using the parenthesis operator:

~~~{.cpp}
    mathkata::mat3 matrix(1.0f, 2.0f, 3.0f,   // column 0
                        4.0f, 5.0f, 6.0f,   // column 1
                        7.0f, 0.0f, 9.0f);  // column 2
    matrix(2, 1) = 8.0f;
~~~

# Arithmetic    {#mathkata_guide_matrices_arithmetic}

[Matrix][] supports in-place and out-of-place addition and subtraction
with other matrices and scalars.  Multiplication and division of matrix
elements is supported with scalars.

For example, two matrices can be added together using the following:

~~~{.cpp}
    const mathkata::mat2 matrix1(1.0f, 2.0f,
                               3.0f, 4.0f);
    const mathkata::mat2 matrix2(5.0f, 6.0f,
                               7.0f, 8.0f);
    mathkata::mat2 matrix3 = matrix1 + matrix2;
~~~

The above preserves the contents of `matrix1` and `matrix2` with the following
in `matrix3`:

    6.0f,  8.0f
    10.0f, 12.0f

The same can be achieved with an in-place addition which mutates `matrix1`:

~~~{.cpp}
    mathkata::mat2 matrix1(1.0f, 2.0f,
                         3.0f, 4.0f);
    const mathkata::mat2 matrix2(5.0f, 6.0f,
                               7.0f, 8.0f);
    matrix1 += matrix2;
~~~

Addition with a scalar results in the value being added to all elements.
For example:

~~~{.cpp}
    mathkata::mat2 matrix1(1.0f, 2.0f,
                         3.0f, 4.0f);
    matrix1 += 1.0f;
~~~

where `matrix1` contains the following:

    2.0f, 3.0f,
    4.0f, 5.0f

Subtraction is similar to addition:

~~~{.cpp}
    const mathkata::mat2 matrix1(1.0f, 2.0f,
                               3.0f, 4.0f);
    const mathkata::mat2 matrix2(5.0f, 6.0f,
                               7.0f, 8.0f);
    mathkata::mat2 matrix3 = matrix2 - matrix1;
~~~

where `matrix3` contains the following:

    4.0f, 4.0f,
    4.0f, 4.0f

Subtraction with a scalar:

~~~{.cpp}
    mathkata::mat2 matrix1(1.0f, 2.0f,
                         3.0f, 4.0f);
    matrix1 -= 1.0f;
~~~

where `matrix1` contains the following:

    0.0f, 1.0f
    2.0f, 3.0f

Multiplication with a scalar:

~~~{.cpp}
    mathkata::mat2 matrix1(1.0f, 2.0f,
                         3.0f, 4.0f);
    matrix1 *= 2.0f;
~~~

where `matrix1` contains the following:

    2.0f, 4.0f
    6.0f, 8.0f

Division with a scalar:

~~~{.cpp}
    mathkata::mat2 matrix1(1.0f, 2.0f,
                         3.0f, 4.0f);
    matrix1 /= 2.0f;
~~~

where `matrix1` contains the following:

    0.5f, 1.0f
    1.5f, 2.0f

# Matrix Operations    {#mathkata_guide_matrices_matrix_ops}

Identity matrices are constructed using
[Matrix::identity](@ref mathkata::Matrix::identity):

~~~{.cpp}
    mathkata::mat2 identity = mathkata::mat2::identity();
~~~

[Matrix][] supports matrix multiplication using the `* operator`.

Matrix multiplication is performed using the `* operator`:

~~~{.cpp}
    const mathkata::mat2 matrix1(1.0f, 2.0f,
                               3.0f, 4.0f);
    const mathkata::mat2 matrix2(5.0f, 6.0f,
                               7.0f, 8.0f);
    mathkata::mat2 matrix3 = matrix1 * matrix2;
~~~

which preserves `matrix1` and `matrix2` while storing the result in
`matrix3`:

    23.0f, 31.0f
    34.0f, 46.0f

The [inverse](http://en.wikipedia.org/wiki/Invertible_matrix) of a [Matrix][]
can be calculated using [Matrix::inverse](@ref mathkata::Matrix::inverse):

~~~{.cpp}
    const mathkata::mat2 matrix(1.0f, 2.0f,
                              3.0f, 4.0f);
    const mathkata::mat2 inverse = matrix.inverse();
~~~

`inverse()` requires that the matrix can be inverted. Use
`inverseWithDeterminantCheck()` when that is not certain.

A [Matrix][] multiplied with its inverse yields the identity matrix:

~~~{.cpp}
    const mathkata::mat2 matrix(1.0f, 2.0f,
                              3.0f, 4.0f);
    const mathkata::mat2 inverse = matrix.inverse();
    const mathkata::mat2 identity = matrix * inverse;
~~~

[Matrix][] provides a set of static methods that construct
[transformation matrices][]:

   * [Matrix::fromTranslationVector()](@ref mathkata::Matrix::fromTranslationVector)
   * [Matrix::fromScaleVector()](@ref mathkata::Matrix::fromScaleVector)
   * [Matrix::rotationX()](@ref mathkata::Matrix::rotationX)
   * [Matrix::rotationY()](@ref mathkata::Matrix::rotationY)
   * [Matrix::rotationZ()](@ref mathkata::Matrix::rotationZ)

Transformation matrices yielded by these operations can be multiplied with
vector to translate, scale and rotate.  For example, to rotate a 3-dimensional
vector around the X axis by PI/2 radians (90 degrees):

~~~{.cpp}
    const mathkata::vec3 vector(1.0f, 2.0f, 3.0f);
    const mathkata::mat3 rotation_around_x(mathkata::mat3::rotationX(mathkata::kPi / 2.0f));
    const mathkata::vec3 rotated_vector = rotation_around_x * vector;
~~~

To scale a vector:

~~~{.cpp}
    const mathkata::vec3 vector(1.0f, 2.0f, 3.0f);
    const mathkata::mat4 scale_by_2(
      mathkata::mat4::fromScaleVector(mathkata::vec3(2.0f)));
    const mathkata::vec3 scaled_vector = scale_by_2 * vector;
~~~

In addition, a set of static methods are provided to construct
[camera matrices][]:

   * [Matrix::perspective()](@ref mathkata::Matrix::perspective)
   * [Matrix::ortho()](@ref mathkata::Matrix::ortho)
   * [Matrix::lookAt()](@ref mathkata::Matrix::lookAt)

For example, to construct a perspective matrix:

~~~{.cpp}
  const mathkata::mat4 perspective_matrix_ = mathkata::mat4::perspective(
      1.0f, 16.0f / 9.0f, 1.0f, 100.0f);
~~~

`lookAt()` takes the target first and the position of the camera second:

~~~{.cpp}
  const mathkata::mat4 view = mathkata::mat4::lookAt(
      target, camera_position, mathkata::kAxisY3f);
~~~

The projections map z to [-1, 1] by default. Pass `DepthRange::kDirectX` for
DirectX, Metal and Vulkan, which use [0, 1], and pass the same value to
`unProject()`, `project()` and `Frustum::fromViewProjection()`.
There are also reversed-depth, infinite and off-center projections.

# Packing    {#mathkata_guide_matrices_packing}

The size of the class can change based upon the [Build Configuration][] so it
should *not* be treated like a C style array.  To serialize the class to a
flat array see [VectorPacked][].

For example, to pack (store) a [Matrix] to an array of packed vectors:

~~~{.cpp}
    mathkata::mat4 matrix(1.0f);
    mathkata::UninitializedArray<mathkata::vec4_packed, 4> packed;
    matrix.pack(packed.data());
~~~

To unpack an array of packed vectors:

~~~{.cpp}
    // Assuming "packed" is the array from above.
    mathkata::mat4 matrix(packed.data());
~~~

<br>

  [Build Configuration]: @ref mathkata_build_config
  [GLSL]: http://www.opengl.org/documentation/glsl/
  [MathKata]: @ref mathkata_overview
  [Matrix]: @ref mathkata::Matrix
  [camera matrices]: http://en.wikipedia.org/wiki/3D_projection
  [transformation matrices]: http://en.wikipedia.org/wiki/Transformation_matrix
  [transformation matrix]: http://en.wikipedia.org/wiki/Transformation_matrix
  [VectorPacked]: @ref mathkata::VectorPacked
