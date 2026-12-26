
#include "math/Mat4.hpp"

#include <cmath>

namespace {
constexpr float Pi = 3.14159265358979323846f;
}

Mat4::Mat4() = default;

Mat4 Mat4::identity() {
  Mat4 result;

  result.data[0] = 1.0f;
  result.data[5] = 1.0f;
  result.data[10] = 1.0f;
  result.data[15] = 1.0f;

  return result;
}

Mat4 Mat4::translation(const Vec3 &position) {
  Mat4 result = identity();

  result.data[12] = static_cast<float>(position.x);
  result.data[13] = static_cast<float>(position.y);
  result.data[14] = static_cast<float>(position.z);

  return result;
}

Mat4 Mat4::scale(const Vec3 &factors) {
  Mat4 result = identity();

  result.data[0] = static_cast<float>(factors.x);
  result.data[5] = static_cast<float>(factors.y);
  result.data[10] = static_cast<float>(factors.z);

  return result;
}

Mat4 Mat4::perspective(float fovDegrees, float aspectRatio, float nearPlane,
                       float farPlane) {
  Mat4 result;

  const float radians = fovDegrees * Pi / 180.0f;
  const float tangent = std::tan(radians * 0.5f);

  result.data[0] = 1.0f / (aspectRatio * tangent);
  result.data[5] = 1.0f / tangent;

  result.data[10] = -(farPlane + nearPlane) / (farPlane - nearPlane);

  result.data[11] = -1.0f;

  result.data[14] = -(2.0f * farPlane * nearPlane) / (farPlane - nearPlane);

  return result;
}

Mat4 Mat4::view(const Vec3 &position, const Vec3 &right, const Vec3 &up,
                const Vec3 &forward) {
  Mat4 result = identity();

  // Column-major matrix storage.
  result.data[0] = static_cast<float>(right.x);
  result.data[1] = static_cast<float>(up.x);
  result.data[2] = static_cast<float>(-forward.x);

  result.data[4] = static_cast<float>(right.y);
  result.data[5] = static_cast<float>(up.y);
  result.data[6] = static_cast<float>(-forward.y);

  result.data[8] = static_cast<float>(right.z);
  result.data[9] = static_cast<float>(up.z);
  result.data[10] = static_cast<float>(-forward.z);

  result.data[12] = static_cast<float>(-right.dot(position));
  result.data[13] = static_cast<float>(-up.dot(position));
  result.data[14] = static_cast<float>(forward.dot(position));

  return result;
}

Mat4 Mat4::operator*(const Mat4 &other) const {
  Mat4 result;

  for (int column = 0; column < 4; ++column) {
    for (int row = 0; row < 4; ++row) {
      for (int k = 0; k < 4; ++k) {
        result.data[column * 4 + row] +=
            data[k * 4 + row] * other.data[column * 4 + k];
      }
    }
  }

  return result;
}

const float *Mat4::valuePtr() const { return data.data(); }
