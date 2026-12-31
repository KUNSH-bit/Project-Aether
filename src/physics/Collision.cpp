#include "physics/Collision.hpp"

#include <cmath>
#include <optional>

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

std::optional<double> sweptCollisionFraction(const CelBody &startA,
                                             const CelBody &endA,
                                             const CelBody &startB,
                                             const CelBody &endB) {
  const Vec3 relativeStart = startB.position - startA.position;
  const Vec3 movementA = endA.position - startA.position;
  const Vec3 movementB = endB.position - startB.position;
  const Vec3 relativeMovement = movementB - movementA;

  const double radius = startA.radius + startB.radius;
  const double c = relativeStart.lengthSquared() - radius * radius;

  if (c <= 0.0) {
    return 0.0;
  }

  const double a = relativeMovement.lengthSquared();

  if (a < 1e-12) {
    return std::nullopt;
  }

  const double b = relativeStart.lengthSquared() +
                   relativeMovement.lengthSquared() -
                   (relativeStart + relativeMovement).lengthSquared();

  const double discriminant = b * b - 4.0 * a * c;

  if (discriminant < 0.0) {
    return std::nullopt;
  }

  const double fraction = (-b - std::sqrt(discriminant)) / (2.0 * a);

  if (fraction < 0.0 || fraction > 1.0) {
    return std::nullopt;
  }

  return fraction;
}
} // namespace Physics