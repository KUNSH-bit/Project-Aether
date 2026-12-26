#pragma once

#include "math/Vec3.hpp"

#include <SFML/Graphics.hpp>
#include <optional>

struct ProjectedPoint {
  sf::Vector2f screen;
  double depth;
  double pixelsPerUnit;
};

class Camera3D {
private:
  Vec3 target{0.0, 0.0, 0.0};

  double distance = 240.0;
  double yaw = -1.57079632679;
  double pitch = 1.57079632679;
  double fovDegrees = 60.0;
  double nearPlane = 1.0;

public:
  Vec3 getPosition() const;
  Vec3 getTarget() const;
  Vec3 getForward() const;
  Vec3 getRight() const;
  Vec3 getUp() const;
  double getFov() const;
  double getNearPlane() const;

  std::optional<ProjectedPoint> project(const Vec3 &world,
                                        sf::Vector2u windowSize) const;
  void orbit(double deltaYaw, double deltaPitch);
  void zoom(double factor);
  void pan(double rightAmount, double upAmount);
  void setTarget(const Vec3 &position);
  void reset();
};
