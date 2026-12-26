#include "rendering/Camera3D.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double Pi = 3.141592653589793;
}

Vec3 Camera3D::getPosition() const {
  const double cp = std::cos(pitch);
  return target + Vec3{distance * cp * std::cos(yaw),
                       distance * cp * std::sin(yaw),
                       distance * std::sin(pitch)};
}

std::optional<ProjectedPoint> Camera3D::project(const Vec3 &world,
                                                sf::Vector2u windowSize) const {
  if (windowSize.x == 0 || windowSize.y == 0) {
    return std::nullopt;
  }
  const Vec3 camera = getPosition();
  const Vec3 forward = (target - camera).normalized();
  const Vec3 right{-std::sin(yaw), std::cos(yaw), 0.0};
  const Vec3 up = right.cross(forward).normalized();
  const Vec3 relative = world - camera;
  const double x = relative.dot(right);
  const double y = relative.dot(up);
  const double z = relative.dot(forward);
  if (z <= nearPlane) {
    return std::nullopt;
  }
  const double focalLength =
      (windowSize.y * 0.5) / std::tan(fovDegrees * Pi / 360.0);
  const double scale = focalLength / z;
  return ProjectedPoint{{static_cast<float>(windowSize.x * 0.5 + x * scale),
                         static_cast<float>(windowSize.y * 0.5 - y * scale)},
                        z,
                        scale};
}

void Camera3D::orbit(double deltaYaw, double deltaPitch) {
  yaw += deltaYaw;
  pitch = std::clamp(pitch + deltaPitch, -Pi / 2.0, Pi / 2.0);
}

void Camera3D::zoom(double factor) {
  if (factor > 0.0) {
    distance = std::clamp(distance * factor, 10.0, 5000.0);
  }
}

void Camera3D::pan(double rightAmount, double upAmount) {
  const Vec3 right{-std::sin(yaw), std::cos(yaw), 0.0};
  const Vec3 forward = (target - getPosition()).normalized();
  const Vec3 up = right.cross(forward).normalized();
  target += right * rightAmount + up * upAmount;
}

void Camera3D::setTarget(const Vec3 &position) { target = position; }

void Camera3D::reset() {
  target = {0.0, 0.0, 0.0};
  distance = 240.0;
  yaw = -Pi / 2.0;
  pitch = Pi / 2.0;
}