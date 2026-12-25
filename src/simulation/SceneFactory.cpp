#include "simulation/SceneFactory.hpp"

#include <cmath>
#include <stdexcept>

namespace SceneFactory {
std::vector<CelBody> createScene(ScenePreset preset) {
  std::vector<CelBody> bodies;
  switch (preset) {
  case ScenePreset::StarterSystem: {
    bodies.emplace_back(0, "Star", 1000.0, 5.0, Vec3(0, 0, 0), Vec3(0, 0, 0));
    bodies.emplace_back(1, "Planet A", 1.0, 1.0, Vec3(100, 0, 0),
                        Vec3(0, 3, 0));
    bodies.emplace_back(2, "Planet B", 2.0, 1.0, Vec3(0, 100, 0),
                        Vec3(-2, 0, 0));
    break;
  }

  case ScenePreset::BinaryStar: {
    constexpr double mass = 500.0;
    constexpr double orbitalRadius = 10.0;
    const double orbitalSpeed = std::sqrt(12.5);

    bodies.emplace_back(0, "Star A", mass, 3.0, Vec3(-orbitalRadius, 0, 0),
                        Vec3(0, -orbitalSpeed, 0));
    bodies.emplace_back(1, "Star B", mass, 3.0, Vec3(orbitalRadius, 0, 0),
                        Vec3(0, orbitalSpeed, 0));
    break;
  }
  default:
    throw std::invalid_argument("Unknown scene preset");
  }
  return bodies;
}
} // namespace SceneFactory