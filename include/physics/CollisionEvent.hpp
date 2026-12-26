#pragma once

#include "math/Vec3.hpp"
#include <string>


struct CollisionEvent {
  std::string firstBodyName;
  std::string secondBodyName;
  Vec3 position;
  double simulationTime;
  double combinedMass;
};