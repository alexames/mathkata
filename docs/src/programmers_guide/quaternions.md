Quaternions    {#mathkata_guide_quaternions}
===========

[Quaternions] provide a representation of a 3-dimensional orientation or
rotation.  [Quaternions] are especially useful when interpolating between
angles to avoid [Gimbal lock][].  For more information, see [this description].

[MathKata] implements a quaternion as the [Quaternion][] class template which is
constructed from one 3-dimensional [Vector][] and scalar component.  The
[Quaternion][] template is intended to be instanced with `float` or `double`
floating point scalar types.

# Declaration  {#mathkata_guide_quaternions_declaration}

The [Quaternions][] template takes a single argument which specifies the
floating point type of each element in the class:

~~~{.cpp}
    auto quaternion =
        mathkata::Quaternion<float>::uninitialized();
~~~

## Initialization  {#mathkata_guide_quaternions_initialization}

[Quaternion][] has no default constructor: `mathkata::quat q;` does not
compile, so a value cannot be left unassigned by accident, and neither can a
member of an enclosing type that forgets to initialize it. Where the values
really are about to be overwritten, `auto q = mathkata::quat::uninitialized();`
says so explicitly and writes nothing. Constructors are provided to initialize
the class from a set of scalars, a 3-dimensional [Vector][] and a scalar or
another [Quaternion][].

For example, to initialize a [Quaternion][] using a set of scalars:

~~~{.cpp}
    mathkata::Quaternion<float> quaternion(0.71f, 0.0f, 0.71f, 0.0f);
~~~

To initialize a [Quaternion][] from a scalar and 3-dimensional vector
component:

~~~{.cpp}
    mathkata::Quaternion<float> quaternion(
        0.50f, mathkata::vec3(0.76f, 0.38f, 0.19f));
~~~

# Accessors    {#mathkata_guide_quaternions_accessors}

[Quaternion][] provides an array operator to retrieve elements of the object.
The first index is the scalar component with the remaining 3 indices referring
to elements in the vector component.

~~~{.cpp}
    const mathkata::Quaternion<float> quaternion(
        0.50f, mathkata::vec3(0.76f, 0.38f, 0.19f));
    float s = quaternion[0];
    float x = quaternion[1];
    float y = quaternion[2];
    float z = quaternion[3];
~~~

## Assignment    {#mathkata_guide_quaternions_assignment}

The array operator returns a reference to an element in the [Quaternion][]
which can be updated:

~~~{.cpp}
    auto quaternion = mathkata::Quaternion<float>::uninitialized();
    quaternion[0] = 0.5f;
    quaternion[1] = 0.76f;
    quaternion[2] = 0.38f;
    quaternion[3] = 0.19f;
~~~

# Converting Between Representations {#mathkata_guide_quaternions_repr}

[Quaternion][] provides a number of ways to create a rotation or orientation:

   * [Quaternion::fromAngleAxis()](@ref mathkata::Quaternion::fromAngleAxis)
   * [Quaternion::fromEulerAngles()](@ref mathkata::Quaternion::fromEulerAngles)
   * [Quaternion::fromMatrix()](@ref mathkata::Quaternion::fromMatrix)

For example, to create a [Quaternion][] which rotates PI / 2 radians around
the X-axis:

~~~{.cpp}
    mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromAngleAxis(
            mathkata::kPi / 2.0f, mathkata::vec3(1.0f, 0.0f, 0.0f));
~~~

The rotation of PI / 2 radians around the X-axis can also be achieved with:

~~~{.cpp}
    mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromEulerAngles(
            mathkata::vec3(mathkata::kPi / 2.0f, 0.0f, 0.0f));
~~~

The rotation about the x axis is applied first, then y, then z. Pass a
[EulerOrder](@ref mathkata::EulerOrder) to use another order:

~~~{.cpp}
    // Angles are always given for the x, y and z axes, in that order.
    const mathkata::vec3 angles(0.1f, 0.2f, 0.3f);
    mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromEulerAngles(
            angles, mathkata::EulerOrder::kZYX);
~~~

Similarly, a quaternion can be constructed from an existing rotation matrix
using:

~~~{.cpp}
    // Assuming rotation_matrix is an existing matrix.
    mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromMatrix(rotation_matrix);
~~~

In addition, methods are provided to calculate an angle / axis pair,
Euler angles, or rotation matrix from a [Quaternion][]:

   * [Quaternion::toAngleAxis()](@ref mathkata::Quaternion::toAngleAxis)
   * [Quaternion::toEulerAngles()](@ref mathkata::Quaternion::toEulerAngles)
   * [Quaternion::toMatrix()](@ref mathkata::Quaternion::toMatrix)

For example, to calculate the angle and axis from a [Quaternion][]:

~~~{.cpp}
    // Assuming "quaternion" is an existing float quaternion.
    float angle;
    auto axis = mathkata::vec3::uninitialized();
    quaternion.toAngleAxis(&angle, &axis);
~~~

To calculate a vector of Euler angles from a [Quaternion][]

~~~{.cpp}
    // Assuming "quaternion" is an existing float quaternion.
    mathkata::vec3 euler_angles = quaternion.toEulerAngles();
~~~

Finally, to convert a [Quaternion][] to a rotation matrix:

~~~{.cpp}
    // Assuming "quaternion" is an existing float quaternion.
    mathkata::Matrix<float, 3> rotation_matrix = quaternion.toMatrix();
~~~

# Manipulation    {#mathkata_guide_quaternions_manipulation}

[Quaternion][] objects can be multiplied with each other to combine their
rotations.

For example, if a quaternion that rotates by PI / 2 radians around
the X axis is multiplied by itself it will result in a quaternion that rotates
by PI radians around the X axis:

~~~{.cpp}
    mathkata::Quaternion<float> quaternion_pi_by_2_around_x =
        mathkata::Quaternion<float>::fromAngleAxis(
            mathkata::kPi / 2.0f, mathkata::vec3(1.0f, 0.0f, 0.0f));
    mathkata::Quaternion<float> quaternion_pi_around_x =
        quaternion_pi_by_2_around_x * quaternion_pi_by_2_around_x;
~~~

The angle of a rotation is scaled with
[Quaternion::scaleAngle()](@ref mathkata::Quaternion::scaleAngle). Multiplying a
[Quaternion][] by a scalar is different: it scales each component, which does
not give a rotation.

~~~{.cpp}
    mathkata::Quaternion<float> quaternion_pi_by_2_around_x =
        mathkata::Quaternion<float>::fromAngleAxis(
            mathkata::kPi / 2.0f, mathkata::vec3(1.0f, 0.0f, 0.0f));
    mathkata::Quaternion<float> quaternion_pi_around_x =
        quaternion_pi_by_2_around_x.scaleAngle(2.0f);
~~~

In addition, [Quaternion][] provides the ability to perform
[spherical linear interpolation][] between two [Quaternion][] objects enabling
smooth transitions between rotations while avoiding [Gimbal lock][].

For example, the rotation half way between two quaternions can be calculated
by the following:

~~~{.cpp}
    // Assuming "quaternion1" and "quaternion2" represent arbitrary rotations.
    mathkata::Quaternion<float> quaternion3 =
        mathkata::Quaternion<float>::slerp(quaternion1, quaternion2, 0.5f);
~~~

Finally, the inverse (opposite rotation) of a [Quaternion][] is calculated
using [Quaternion::inverse()](@ref mathkata::Quaternion::inverse).  For example,
if a [Quaternion][] represents a rotation PI / 2 radians around the X axis
the rotation -PI / 2 radians around the X axis can be calculated by:

~~~{.cpp}
    const mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromAngleAxis(
            mathkata::kPi / 2.0f, mathkata::vec3(1.0f, 0.0f, 0.0f));
    mathkata::Quaternion<float> inverse_rotation = quaternion.inverse();
~~~

# Application    {#mathkata_guide_quaternions_application}

A rotation expressed by a [Quaternion][] is applied to a [Vector][] with
[Quaternion::rotate()](@ref mathkata::Quaternion::rotate).

For example, to rotate a [Vector][] by PI / 2 radians around the X axis:

~~~{.cpp}
    const mathkata::vec3 vector(0.0f, 1.0f, 0.0f);
    const mathkata::Quaternion<float> quaternion =
        mathkata::Quaternion<float>::fromAngleAxis(
            mathkata::kPi / 2.0f, mathkata::vec3(1.0f, 0.0f, 0.0f));
    mathkata::vec3 rotated_vector = quaternion.rotate(vector);
~~~

When  applying rotations to a large number of vectors or points
(e.g transforming a set of vertices) it is easier to use
[Quaternion::toMatrix()](@ref mathkata::Quaternion::toMatrix) to calculate
the rotation matrix and apply the same transform to the set of vectors.

<br>

  [Quaternions]: http://en.wikipedia.org/wiki/Quaternion
  [this description]: http://en.wikipedia.org/wiki/Quaternion
  [Gimbal lock]: http://en.wikipedia.org/wiki/Gimbal_lock
  [spherical linear interpolation]: http://en.wikipedia.org/wiki/Slerp
  [Quaternion]: @ref mathkata::Quaternion
  [MathKata]: @ref mathkata_overview
  [Matrix]: @ref mathkata::Matrix
  [Vector]: @ref mathkata::Vector
