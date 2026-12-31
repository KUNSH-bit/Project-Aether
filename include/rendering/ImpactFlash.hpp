#pragma once

#include <cstddef>

#include "math/Vec3.hpp"
#include "physics/Collision.hpp"

struct ImpactFlashConfig {
  double minDuration = 0.25;
  double maxDuration = 1.60;
  double baseDuration = 0.55;

  double baseRadius = 1.5;
  double maxRadiusCap = 12.0;
  double expansionSpeedScale = 2.4;

  double minIntensity = 0.25;
  double maxIntensity = 1.0;

  std::size_t maxActiveFlashes = 32;
};

struct ImpactFlash {
  Vec3 worldPosition{0.0, 0.0, 0.0};
  Physics::CollisionOutcome outcome = Physics::CollisionOutcome::Merge;

  double age = 0.0;
  double duration = 0.5;
  double intensity = 1.0;      // [0, 1]
  double initialRadius = 1.5;  // starting world radius
  double expansionSpeed = 1.0; // world units / sec
  double maxRadius = 2.0;      // clamped ring ceiling

  bool isExpired() const { return age >= duration; }
  double progress() const { return (duration > 0.0) ? (age / duration) : 1.0; }
};