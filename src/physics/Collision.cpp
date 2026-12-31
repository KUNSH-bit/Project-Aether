#include "physics/Collision.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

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

  if (totalMass <= 0.0) {
    merged.mass = 0.0;
    merged.acceleration = Vec3{0.0, 0.0, 0.0};
    return merged;
  }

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

  const double b = 2.0 * (relativeStart.x * relativeMovement.x +
                          relativeStart.y * relativeMovement.y +
                          relativeStart.z * relativeMovement.z);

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

std::optional<SweptCollision>
findEarliestSweptCollision(const std::vector<CelBody> &startBodies,
                           const std::vector<CelBody> &endBodies) {
  if (startBodies.size() != endBodies.size()) {
    return std::nullopt;
  }

  std::optional<SweptCollision> earliest;

  for (std::size_t i = 0; i < startBodies.size(); ++i) {
    for (std::size_t j = i + 1; j < startBodies.size(); ++j) {
      auto fraction = sweptCollisionFraction(startBodies[i], endBodies[i],
                                             startBodies[j], endBodies[j]);

      if (!fraction) {
        continue;
      }

      if (!earliest || *fraction < earliest->fraction) {
        earliest = SweptCollision{i, j, *fraction};
      }
    }
  }
  return earliest;
}

double computeClosestApproachImpactParameter(const CelBody &a, const CelBody &b,
                                             double windowDt,
                                             double *outClosestDistance) {
  const double radiusSum = a.radius + b.radius;
  const Vec3 relPos = b.position - a.position;
  const Vec3 relVel = b.velocity - a.velocity;

  const double vSq = relVel.lengthSquared();
  double tStar = 0.0;
  if (vSq > 1e-24 && windowDt > 0.0) {
    tStar = std::clamp(-(relPos.dot(relVel)) / vSq, 0.0, windowDt);
  }

  const Vec3 closestPos = relPos + relVel * tStar;
  const double dMin = closestPos.length();

  if (outClosestDistance != nullptr) {
    *outClosestDistance = dMin;
  }

  if (radiusSum <= 0.0) {
    return 0.0;
  }
  return std::clamp(dMin / radiusSum, 0.0, 1.0);
}

ImpactData calculateImpactAudit(const CelBody &a, const CelBody &b,
                                const CelBody &merged, double windowDt) {
  ImpactData audit{};

  audit.totalMomentumBefore = a.mass * a.velocity + b.mass * b.velocity;
  audit.totalMomentumAfter = merged.mass * merged.velocity;

  audit.kineticEnergyBefore = 0.5 * a.mass * a.velocity.lengthSquared() +
                              0.5 * b.mass * b.velocity.lengthSquared();
  audit.kineticEnergyAfter =
      0.5 * merged.mass * merged.velocity.lengthSquared();
  audit.kineticEnergyDelta =
      audit.kineticEnergyAfter - audit.kineticEnergyBefore;

  audit.impactParameter = computeClosestApproachImpactParameter(
      a, b, windowDt, &audit.closestApproachDistance);

  return audit;
}

CollisionOutcome
determineCollisionOutcome(const CelBody &a, const CelBody &b,
                          const ImpactData &impact,
                          const CollisionOutcomeConfig &config) {
  const double totalMass = a.mass + b.mass;
  const double radiusSum = std::max(a.radius + b.radius, 1e-9);
  const double relSpeed = (b.velocity - a.velocity).length();

  // Characteristic velocity scale tied to G = 1.0 (avoids arbitrary speed
  // cutoffs).
  const double charSpeed =
      std::sqrt(std::max(0.0, config.gravityG * totalMass / radiusSum));
  const double speedRatio = (charSpeed > 1e-12) ? (relSpeed / charSpeed) : 0.0;

  if (speedRatio >= config.fragmentSpeedRatio &&
      totalMass >= config.minCombinedMassForFrag && config.fragmentCount >= 2) {
    return CollisionOutcome::Fragment;
  }

  const bool glancing = impact.impactParameter >= config.bounceImpactParamMin;
  if (glancing && speedRatio >= config.bounceSpeedRatio) {
    return CollisionOutcome::Bounce;
  }

  return CollisionOutcome::Merge;
}

void resolveBounce(CelBody &a, CelBody &b, double restitution, double slop) {
  const Vec3 delta = b.position - a.position;
  const double dist = delta.length();
  const double radiusSum = a.radius + b.radius;

  const Vec3 normal = (dist > 1e-12) ? (delta / dist) : Vec3{1.0, 0.0, 0.0};

  // 1. Mass-weighted positional correction to clear overlap.
  const double penetration = radiusSum - dist;
  if (penetration > slop && a.mass > 0.0 && b.mass > 0.0) {
    const double invMassA = 1.0 / a.mass;
    const double invMassB = 1.0 / b.mass;
    const double totalInvMass = invMassA + invMassB;
    const double correctionMag =
        std::max(0.0, penetration - slop) / totalInvMass;

    a.position -= normal * (correctionMag * invMassA);
    b.position += normal * (correctionMag * invMassB);
  }

  // 2. Only apply impulse if bodies are approaching along the contact normal.
  const double closingSpeed = (b.velocity - a.velocity).dot(normal);
  if (closingSpeed >= 0.0 || a.mass <= 0.0 || b.mass <= 0.0) {
    return;
  }

  const double e = std::clamp(restitution, 0.0, 1.0);
  const double invMassA = 1.0 / a.mass;
  const double invMassB = 1.0 / b.mass;
  const double j = (-(1.0 + e) * closingSpeed) / (invMassA + invMassB);

  a.velocity -= normal * (j * invMassA);
  b.velocity += normal * (j * invMassB);
}

std::vector<CelBody> fragmentBodies(const CelBody &a, const CelBody &b,
                                    const CollisionOutcomeConfig &config,
                                    int baseNextId) {
  const int count = std::max(2, config.fragmentCount);
  const double totalMass = a.mass + b.mass;
  if (totalMass <= 0.0) {
    return {};
  }

  const Vec3 comPos = (a.position * a.mass + b.position * b.mass) / totalMass;
  const Vec3 comVel = (a.velocity * a.mass + b.velocity * b.mass) / totalMass;

  // Equal mass fractions conserve total mass; volume-scaled radii keep density
  // roughly consistent.
  const double fragMass = totalMass / static_cast<double>(count);
  const double totalVol =
      a.radius * a.radius * a.radius + b.radius * b.radius * b.radius;
  const double fragRadius =
      std::max(1e-4, std::cbrt(totalVol / static_cast<double>(count)));

  // Place fragments on a ring wide enough that adjacent spheres do not overlap.
  constexpr double kPi = 3.14159265358979323846;
  const double minChord = 2.2 * fragRadius;
  const double sinHalfAngle = std::sin(kPi / static_cast<double>(count));
  const double ringRadius = std::max(
      a.radius + b.radius,
      (sinHalfAngle > 1e-6) ? (minChord / (2.0 * sinHalfAngle)) : minChord);

  const Vec3 relVel = b.velocity - a.velocity;
  const double relSpeed = relVel.length();
  const Vec3 relDir =
      (relSpeed > 1e-12) ? (relVel / relSpeed) : Vec3{0.0, 0.0, 1.0};

  const Vec3 refAxis = (std::abs(relDir.dot(Vec3{0.0, 0.0, 1.0})) < 0.9)
                           ? Vec3{0.0, 0.0, 1.0}
                           : Vec3{1.0, 0.0, 0.0};
  const Vec3 tangentU = relDir.cross(refAxis).normalized();
  const Vec3 tangentV = relDir.cross(tangentU).normalized();

  const double ejectSpeed = 0.25 * relSpeed;

  std::vector<CelBody> fragments;
  fragments.reserve(static_cast<std::size_t>(count));

  Vec3 offsetMomentumSum{0.0, 0.0, 0.0};
  const CelBody &dominant = (a.mass >= b.mass) ? a : b;

  for (int k = 0; k < count; ++k) {
    const double angle =
        (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(count);
    const Vec3 dir =
        (tangentU * std::cos(angle) + tangentV * std::sin(angle)).normalized();

    CelBody frag = dominant;
    frag.id = baseNextId + k;
    frag.name = dominant.name + "_frag" + std::to_string(k);
    frag.mass = fragMass;
    frag.radius = fragRadius;
    frag.position = comPos + dir * ringRadius;

    const Vec3 dv = dir * ejectSpeed;
    frag.velocity = comVel + dv;
    frag.acceleration = Vec3{0.0, 0.0, 0.0};

    offsetMomentumSum += dv * frag.mass;
    fragments.push_back(frag);
  }

  // Subtract mean mass-weighted offset so total momentum is strictly conserved.
  const Vec3 momentumCorrection = offsetMomentumSum / totalMass;
  for (auto &frag : fragments) {
    frag.velocity -= momentumCorrection;
  }

  return fragments;
}

} // namespace Physics