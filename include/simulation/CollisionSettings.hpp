#pragma once

enum class CollisionResponseMode {
  Automatic,
  AlwaysMerge,
  AlwaysBounce,
  AlwaysFragment
};

struct CollisionSettings {
  bool enabled = true;
  CollisionResponseMode responseMode = CollisionResponseMode::Automatic;
  double restitution = 0.65;            // Clamped to [0.0, 1.0]
  double fragmentationThreshold = 2.50; // v_rel / v_char ratio (>= 0.0)
  int maxCollisionIterations = 8;       // Clamped to [1, 64]
};