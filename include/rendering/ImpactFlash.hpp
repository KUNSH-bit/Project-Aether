#pragma once

#include "math/Vec3.hpp"

struct ImpactFlash {
  Vec3 position;
  double age = 0.0;
  double duration = 0.6;
  double initialRadius = 1.0;
};