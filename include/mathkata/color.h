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
#ifndef MATHKATA_COLOR_H_
#define MATHKATA_COLOR_H_

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "mathkata/vector.h"

namespace mathkata {

/// @addtogroup mathkata_color
/// @{
/// @class Color "mathkata/color.h"
/// @brief Represents an RGBA color with 8-bit components.
///
/// Color stores red, green, blue, and alpha channels as uint8_t values
/// in the range [0, 255]. Arithmetic operations are clamped to prevent
/// overflow and underflow.
struct Color {
  uint8_t r{0};
  uint8_t g{0};
  uint8_t b{0};
  uint8_t a{255};

  /// @brief Create a default color (opaque black).
  constexpr Color() = default;

  /// @brief Create a color from RGBA components.
  ///
  /// @param r Red component [0, 255].
  /// @param g Green component [0, 255].
  /// @param b Blue component [0, 255].
  /// @param a Alpha component [0, 255], defaults to 255 (fully opaque).
  constexpr Color(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255)
      : r(r), g(g), b(b), a(a) {}

  /// @brief Convert this color to a normalized float vector.
  ///
  /// Each component is divided by 255 to produce a value in [0, 1].
  ///
  /// @return A Vector<float, 4> with normalized RGBA values.
  constexpr Vector<float, 4> toNormalized() const {
    return Vector<float, 4>(
        static_cast<float>(r) / 255.0f, static_cast<float>(g) / 255.0f,
        static_cast<float>(b) / 255.0f, static_cast<float>(a) / 255.0f);
  }

  /// @brief Create a color from a normalized float vector.
  ///
  /// Each component is multiplied by 255 and clamped to [0, 255]. A component
  /// that is not a number becomes 0.
  ///
  /// @param v A Vector<float, 4> with RGBA values in [0, 1].
  /// @return The corresponding Color.
  static constexpr Color fromNormalized(const Vector<float, 4>& v) {
    return Color(toByte(v[0]), toByte(v[1]), toByte(v[2]), toByte(v[3]));
  }

  /// @brief Convert this sRGB color to linear light.
  ///
  /// Do lighting and blending with linear values.
  ///
  /// @return Red, green and blue in linear light from 0 to 1, and the alpha,
  ///         which is always linear.
  inline Vector<float, 4> toLinear() const {
    const auto decode = [](float value) {
      return value <= 0.04045f ? value / 12.92f
                               : std::pow((value + 0.055f) / 1.055f, 2.4f);
    };
    const Vector<float, 4> v = toNormalized();
    return Vector<float, 4>(decode(v[0]), decode(v[1]), decode(v[2]), v[3]);
  }

  /// @brief Create an sRGB color from linear light. This undoes toLinear().
  ///
  /// @param v Linear red, green and blue, and alpha. Values are clamped to
  ///        [0, 1].
  static inline Color fromLinear(const Vector<float, 4>& v) {
    const auto encode = [](float value) {
      return value <= 0.0031308f
                 ? value * 12.92f
                 : 1.055f * std::pow(value, 1.0f / 2.4f) - 0.055f;
    };
    return fromNormalized(
        Vector<float, 4>(encode(v[0]), encode(v[1]), encode(v[2]), v[3]));
  }

  /// @brief Add a color to this color with clamping.
  constexpr Color& operator+=(const Color& rhs) {
    r = static_cast<uint8_t>(std::min(static_cast<int>(r) + rhs.r, 255));
    g = static_cast<uint8_t>(std::min(static_cast<int>(g) + rhs.g, 255));
    b = static_cast<uint8_t>(std::min(static_cast<int>(b) + rhs.b, 255));
    a = static_cast<uint8_t>(std::min(static_cast<int>(a) + rhs.a, 255));
    return *this;
  }

  /// @brief Subtract a color from this color with clamping.
  ///
  /// The alpha of this color is kept. Otherwise the difference of two opaque
  /// colors would be invisible.
  constexpr Color& operator-=(const Color& rhs) {
    r = static_cast<uint8_t>(std::max(static_cast<int>(r) - rhs.r, 0));
    g = static_cast<uint8_t>(std::max(static_cast<int>(g) - rhs.g, 0));
    b = static_cast<uint8_t>(std::max(static_cast<int>(b) - rhs.b, 0));
    return *this;
  }

  /// @brief Modulate this color by another color.
  ///
  /// Each component is multiplied and scaled back to [0, 255] with rounding.
  constexpr Color& operator*=(const Color& rhs) {
    r = static_cast<uint8_t>((static_cast<int>(r) * rhs.r + 127) / 255);
    g = static_cast<uint8_t>((static_cast<int>(g) * rhs.g + 127) / 255);
    b = static_cast<uint8_t>((static_cast<int>(b) * rhs.b + 127) / 255);
    a = static_cast<uint8_t>((static_cast<int>(a) * rhs.a + 127) / 255);
    return *this;
  }

  /// @name Named color constants.
  /// @{
  static const Color Black;
  static const Color White;
  static const Color Red;
  static const Color Green;
  static const Color Blue;
  static const Color Yellow;
  static const Color Cyan;
  static const Color Magenta;
  static const Color Transparent;
  /// @}

 private:
  /// @brief Convert a component from [0, 1] to [0, 255] with rounding.
  static constexpr uint8_t toByte(float value) {
    // Written so that a value that is not a number fails the first test.
    if (!(value > 0.0f)) return 0;
    return static_cast<uint8_t>(std::min(value, 1.0f) * 255.0f + 0.5f);
  }
};

inline constexpr Color Color::Black{0, 0, 0};
inline constexpr Color Color::White{255, 255, 255};
inline constexpr Color Color::Red{255, 0, 0};
inline constexpr Color Color::Green{0, 255, 0};
inline constexpr Color Color::Blue{0, 0, 255};
inline constexpr Color Color::Yellow{255, 255, 0};
inline constexpr Color Color::Cyan{0, 255, 255};
inline constexpr Color Color::Magenta{255, 0, 255};
inline constexpr Color Color::Transparent{0, 0, 0, 0};
/// @}

/// @brief Add two colors with clamping.
///
/// @param lhs First color.
/// @param rhs Second color.
/// @return The clamped sum.
constexpr Color operator+(const Color& lhs, const Color& rhs) {
  Color result = lhs;
  result += rhs;
  return result;
}

/// @brief Subtract a color from another with clamping.
///
/// @param lhs Color to subtract from.
/// @param rhs Color to subtract. Its alpha is ignored.
/// @return The clamped difference, with the alpha of @p lhs.
constexpr Color operator-(const Color& lhs, const Color& rhs) {
  Color result = lhs;
  result -= rhs;
  return result;
}

/// @brief Modulate two colors together.
///
/// Each component is multiplied and scaled back to [0, 255] with rounding.
///
/// @param lhs First color.
/// @param rhs Second color.
/// @return The modulated color.
constexpr Color operator*(const Color& lhs, const Color& rhs) {
  Color result = lhs;
  result *= rhs;
  return result;
}

/// @brief Interpolate between two colors, including their alpha.
///
/// This blends the sRGB values directly. For blending that matches light, use
/// toLinear(), Vector::lerp() and fromLinear().
///
/// @param a Color for a @p percent of 0.
/// @param b Color for a @p percent of 1.
/// @param percent Value between 0 and 1.
/// @return The interpolated color.
constexpr Color lerp(const Color& a, const Color& b, float percent) {
  return Color::fromNormalized(
      Vector<float, 4>::lerp(a.toNormalized(), b.toNormalized(), percent));
}

/// @brief Check if two colors are identical.
///
/// @param lhs Color to be tested.
/// @param rhs Other color to be tested.
constexpr bool operator==(const Color& lhs, const Color& rhs) {
  return lhs.r == rhs.r && lhs.g == rhs.g && lhs.b == rhs.b && lhs.a == rhs.a;
}

/// @brief Check if two colors are <b>not</b> identical.
///
/// @param lhs Color to be tested.
/// @param rhs Other color to be tested.
constexpr bool operator!=(const Color& lhs, const Color& rhs) {
  return !(lhs == rhs);
}

}  // namespace mathkata

#endif  // MATHKATA_COLOR_H_
