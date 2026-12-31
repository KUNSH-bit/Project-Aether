#pragma once

#include <string>

#include "math/Vec3.hpp"
#include "physics/ImpactData.hpp"

struct CollisionEvent {
  std::string bodyAName;
  std::string bodyBName;
  Vec3 position{0.0, 0.0, 0.0};
  double time = 0.0;
  double mergedMass = 0.0;
  Physics::ImpactData impact{};
};