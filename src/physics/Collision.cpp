#include "physics/Collision.hpp"

#include <cmath>

namespace Physics {
bool bodiesTouch(const CelBody &a, const CelBody &b) {
  const Vec3 separation = b.position - a.position;
  const double contactDistance = a.radius + b.radius;

  return separation.lengthSquared() <= contactDistance * contactDistance;
}

CelBody mergeBodies(const CelBody &a, const CelBody &b) {
  const double totalMass = a.mass + b.mass;

  // Keep the ID and name of the more massive body.
  CelBody merged = (a.mass >= b.mass) ? a : b;

  merged.mass = totalMass;
  merged.position =
      (a.position * a.mass + b.position * b.mass) * (1.0 / totalMass);
  merged.velocity =
      (a.velocity * a.mass + b.velocity * b.mass) * (1.0 / totalMass);
  merged.radius = std::cbrt(a.radius * a.radius * a.radius +
                            b.radius * b.radius * b.radius);
  merged.acceleration = Vec3{0.0, 0.0, 0.0};

  return merged;
}
} // namespace Physics