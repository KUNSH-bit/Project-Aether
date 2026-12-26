#pragma once

#include "math/Vec3.hpp"

#include <array>

class Mat4 {
public:
  std::array<float, 16> data{};

  Mat4();

  static Mat4 identity();
  static Mat4 translation(const Vec3 &position);
  static Mat4 scale(const Vec3 &factors);
  static Mat4 perspective(float fovDegrees, float aspectRatio, float nearPlane,
                          float farPlane);
  static Mat4 view(const Vec3 &position, const Vec3 &right, const Vec3 &up,
                   const Vec3 &forward);
  Mat4 operator*(const Mat4 &other) const;
  const float *valuePtr() const;
};
