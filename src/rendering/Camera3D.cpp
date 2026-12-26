#include "rendering/Camera3D.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double Pi = 3.14159265358979323846;
}

Vec3 Camera3D::getPosition() const {
  const double cp = std::cos(pitch);
  return target + Vec3{distance * cp * std::cos(yaw),
                       distance * cp * std::sin(yaw),
                       distance * std::sin(pitch)};
}
Vec3 Camera3D::getTarget() const { return target; }
Vec3 Camera3D::getForward() const {
  return (target - getPosition()).normalized();
}
Vec3 Camera3D::getRight() const {
  return Vec3{-std::sin(yaw), std::cos(yaw), 0.0}.normalized();
}
Vec3 Camera3D::getUp() const {
  return getRight().cross(getForward()).normalized();
}

double Camera3D::getFov() const { return fovDegrees; }
double Camera3D::getNearPlane() const { return nearPlane; }

std::optional<ProjectedPoint> Camera3D::project(const Vec3 &world,
                                                sf::Vector2u windowSize) const {
  if (windowSize.x == 0 || windowSize.y == 0)
    return std::nullopt;

  const Vec3 cameraPosition = getPosition();
  const Vec3 forward = getForward();
  const Vec3 right = getRight();
  const Vec3 up = getUp();
  const Vec3 relative = world - cameraPosition;
  const double x = relative.dot(right);
  const double y = relative.dot(up);
  const double z = relative.dot(forward);

  if (z <= nearPlane)
    return std::nullopt;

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
  pitch = std::clamp(pitch + deltaPitch, -Pi / 2.0 + 0.001, Pi / 2.0 - 0.001);
}

void Camera3D::zoom(double factor) {
  if (factor > 0.0) {
    distance = std::clamp(distance * factor, 10.0, 5000.0);
  }
}

void Camera3D::pan(double rightAmount, double upAmount) {
  target += getRight() * rightAmount;
  target += getUp() * upAmount;
}

void Camera3D::setTarget(const Vec3 &position) { target = position; }

void Camera3D::reset() {
  target = {0.0, 0.0, 0.0};
  distance = 240.0;
  yaw = -Pi / 2.0;
  pitch = Pi / 2.0;
}