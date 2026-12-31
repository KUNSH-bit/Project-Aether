#include "physics/Collision.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace {

Vec3 buildOrthogonalUnit(const Vec3 &axis) {
  const double len = axis.length();
  const Vec3 unit = (len > 1e-12) ? (axis / len) : Vec3{1.0, 0.0, 0.0};
  const Vec3 ref =
      (std::abs(unit.z) < 0.85) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  const Vec3 tangent = unit.cross(ref);
  const double tLen = tangent.length();
  return (tLen > 1e-12) ? (tangent / tLen) : Vec3{0.0, 1.0, 0.0};
}

Vec3 goldenSpiralDirection(std::size_t index, std::size_t total) {
  if (total <= 1) {
    return Vec3{1.0, 0.0, 0.0};
  }
  constexpr double kGoldenAngle = 2.39996322972865332;
  const double t =
      (static_cast<double>(index) + 0.5) / static_cast<double>(total);
  const double z = 1.0 - 2.0 * t;
  const double rXY = std::sqrt(std::max(0.0, 1.0 - z * z));
  const double theta = kGoldenAngle * static_cast<double>(index);
  return Vec3{rXY * std::cos(theta), rXY * std::sin(theta), z}.normalized();
}

} // namespace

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

bool isStarBody(const CelBody &body, double starMassThreshold) {
  return body.mass >= starMassThreshold;
}

CollisionOutcome
determineCollisionOutcome(const CelBody &a, const CelBody &b,
                          const ImpactData &impact,
                          const CollisionOutcomeConfig &config) {
  const double totalMass = a.mass + b.mass;
  if (totalMass <= 0.0) {
    return CollisionOutcome::Merge;
  }

  const double radiusSum = std::max(a.radius + b.radius, 1e-9);
  const double relSpeed = (b.velocity - a.velocity).length();

  const double charSpeed =
      std::sqrt(std::max(0.0, config.gravityG * totalMass / radiusSum));
  const double speedRatio = (charSpeed > 1e-12) ? (relSpeed / charSpeed) : 0.0;

  const bool aIsStar = isStarBody(a, config.starMassThreshold);
  const bool bIsStar = isStarBody(b, config.starMassThreshold);
  const bool anyStar = aIsStar || bIsStar;
  const bool bothStars = aIsStar && bIsStar;

  const double minMass = std::min(a.mass, b.mass);
  const double maxMass = std::max(a.mass, b.mass);
  const double massRatio = (maxMass > 0.0) ? (minMass / maxMass) : 1.0;

  // Star + planet/substellar: never bounce; allow high-energy tidal disruption.
  if (anyStar && !bothStars && massRatio < config.starCaptureMassRatio) {
    if (speedRatio >=
            config.fragmentSpeedRatio * config.starFragmentSpeedMultiplier &&
        totalMass >= config.minCombinedMassForFrag &&
        config.fragmentCount >= 2) {
      return CollisionOutcome::Fragment;
    }
    return CollisionOutcome::Merge;
  }

  // Star + star: suppress clean rigid bounce.
  if (bothStars) {
    if (speedRatio >=
            config.fragmentSpeedRatio * config.starFragmentSpeedMultiplier &&
        totalMass >= config.minCombinedMassForFrag &&
        config.fragmentCount >= 2) {
      return CollisionOutcome::Fragment;
    }
    return CollisionOutcome::Merge;
  }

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

  const bool aIsPrimary = (a.mass >= b.mass);
  const CelBody &primary = aIsPrimary ? a : b;
  const CelBody &secondary = aIsPrimary ? b : a;

  const Vec3 comPos = (a.mass * a.position + b.mass * b.position) / totalMass;
  const Vec3 comVel = (a.mass * a.velocity + b.mass * b.velocity) / totalMass;
  const Vec3 relVel = secondary.velocity - primary.velocity;
  const double relSpeed = relVel.length();

  const Vec3 normal = [&]() {
    const Vec3 delta = secondary.position - primary.position;
    const double len = delta.length();
    if (len > 1e-12) {
      return delta / len;
    }
    return (relSpeed > 1e-12) ? (relVel / relSpeed) : Vec3{1.0, 0.0, 0.0};
  }();

  const Vec3 tangent1 = buildOrthogonalUnit(normal);
  const Vec3 tangent2 = normal.cross(tangent1).normalized();

  // Mass hierarchy: preserve a dominant remnant (stronger if primary is a star
  // or if the encounter is strongly asymmetric).
  const double massRatio =
      (primary.mass > 0.0) ? (secondary.mass / primary.mass) : 1.0;
  const bool starInvolvement = isStarBody(primary, config.starMassThreshold) ||
                               isStarBody(secondary, config.starMassThreshold);

  double remnantShare = std::clamp(config.fragmentRemnantShareMin, 0.30, 0.85);
  if (starInvolvement) {
    remnantShare = std::max(remnantShare, 0.72);
  } else if (massRatio < 0.25) {
    remnantShare = std::max(remnantShare, 0.65);
  }

  const std::size_t debrisCount = static_cast<std::size_t>(count - 1);
  std::vector<double> weights(debrisCount, 1.0);
  double weightSum = 0.0;
  for (std::size_t i = 0; i < debrisCount; ++i) {
    const double rank = static_cast<double>(i + 1);
    weights[i] = 1.0 / std::pow(rank, std::max(0.25, config.fragmentMassDecay));
    weightSum += weights[i];
  }

  const double debrisPoolMass = totalMass * (1.0 - remnantShare);
  const double baseDensity =
      (primary.radius > 1e-9)
          ? (primary.mass / (primary.radius * primary.radius * primary.radius))
          : 1.0;
  const double safeDensity = std::max(baseDensity, 1e-6);

  std::vector<CelBody> fragments;
  fragments.reserve(static_cast<std::size_t>(count));

  // 0: Dominant remnant near the center of mass.
  const double remnantMass = totalMass * remnantShare;
  const double remnantRadius =
      std::max(0.25, std::cbrt(remnantMass / safeDensity));

  CelBody remnant = primary;
  remnant.id = baseNextId;
  remnant.mass = remnantMass;
  remnant.radius = remnantRadius;
  remnant.position = comPos - normal * (remnantRadius * 0.15);
  remnant.velocity = comVel;
  remnant.acceleration = Vec3{0.0, 0.0, 0.0};
  fragments.push_back(remnant);

  // 1..N-1: Mass-weighted debris along tidal/shear directions.
  const double ejectSpeed = std::max(0.5, relSpeed * config.fragmentSpeedScale);
  const double tangBias = std::clamp(config.fragmentTangentialBias, 0.0, 1.0);
  const double radialBias = 1.0 - tangBias;
  const double clearanceBase =
      std::max(primary.radius + secondary.radius, remnantRadius * 1.5) *
      std::max(1.05, config.fragmentClearanceScale);

  for (std::size_t i = 0; i < debrisCount; ++i) {
    const double fragMass =
        (weightSum > 0.0) ? (debrisPoolMass * (weights[i] / weightSum))
                          : (debrisPoolMass / static_cast<double>(debrisCount));
    const double fragRadius = std::clamp(std::cbrt(fragMass / safeDensity),
                                         0.12, remnantRadius * 0.65);

    const Vec3 dir = goldenSpiralDirection(i, debrisCount);
    // Flatten slightly into the impact/shear plane for tidal debris streams.
    const Vec3 streamDir =
        (dir + tangent1 * (tangBias * 0.75) + tangent2 * (tangBias * 0.45) +
         normal * (radialBias * 0.65))
            .normalized();

    const double tierOffset =
        clearanceBase + fragRadius * 2.4 +
        static_cast<double>(i) * (fragRadius * 1.35 + 0.35);

    CelBody frag{};
    frag.id = baseNextId + static_cast<int>(i + 1);
    frag.name = primary.name + "_debris_" + std::to_string(i + 1);
    frag.mass = fragMass;
    frag.radius = fragRadius;
    frag.position = comPos + streamDir * tierOffset;
    frag.acceleration = Vec3{0.0, 0.0, 0.0};

    // Tangential shear + outward tidal kick; slower chunks stay more bound.
    const double massFactor = std::clamp(
        0.55 + 0.75 * (1.0 - fragMass / std::max(totalMass, 1e-9)), 0.45, 1.35);
    const Vec3 shearVel = (tangent1 * std::cos(static_cast<double>(i) * 1.1) +
                           tangent2 * std::sin(static_cast<double>(i) * 1.1)) *
                          (ejectSpeed * tangBias * 0.6);
    frag.velocity = comVel + streamDir * (ejectSpeed * massFactor) + shearVel;

    fragments.push_back(frag);
  }

  // Exact momentum conservation: shift all velocities by the residual COM
  // error.
  const Vec3 targetMomentum = a.mass * a.velocity + b.mass * b.velocity;
  Vec3 actualMomentum{0.0, 0.0, 0.0};
  for (const auto &frag : fragments) {
    actualMomentum += frag.mass * frag.velocity;
  }
  const Vec3 momentumError = targetMomentum - actualMomentum;
  const Vec3 velCorrection = momentumError / totalMass;
  for (auto &frag : fragments) {
    frag.velocity += velCorrection;
  }

  return fragments;
}

} // namespace Physics