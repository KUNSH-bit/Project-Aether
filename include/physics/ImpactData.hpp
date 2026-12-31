#pragma once

#include "math/Vec3.hpp"

namespace Physics {

struct ImpactData {
  Vec3 totalMomentumBefore{0.0, 0.0, 0.0};
  Vec3 totalMomentumAfter{0.0, 0.0, 0.0};
  double kineticEnergyBefore = 0.0;
  double kineticEnergyAfter = 0.0;
  double kineticEnergyDelta = 0.0; // after - before
  double closestApproachDistance = 0.0;
  double impactParameter = 0.0; // Normalized b_n in [0, 1]
};

} // namespace Physics