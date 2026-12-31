#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "physics/CelestialBody.hpp"
#include "physics/ImpactData.hpp"

namespace Physics {

struct SweptCollision {
  std::size_t bodyA;
  std::size_t bodyB;
  double fraction;
};

enum class CollisionOutcome { Merge, Bounce, Fragment };

struct CollisionOutcomeConfig {
  double gravityG = 1.0;
  double restitution = 0.65;          // e in [0, 1]
  double bounceSpeedRatio = 0.85;     // v_rel / v_char threshold for Bounce
  double fragmentSpeedRatio = 2.50;   // v_rel / v_char threshold for Fragment
  double bounceImpactParamMin = 0.35; // glancing b_n floor for Bounce
  double starMassThreshold = 100.0;   // matches star classification in Renderer
  double starCaptureMassRatio = 0.05; // below this ratio, no rigid bounce
  double starFragmentSpeedMultiplier = 1.35;
  double minCombinedMassForFrag = 1e-6;
  double fragmentRemnantShareMin = 0.45;
  double fragmentMassDecay = 1.65;      // power-law decay across debris chunks
  double fragmentTangentialBias = 0.65; // shear/orbital spread vs radial ejecta
  double fragmentSpeedScale = 0.35;     // fraction of relative impact speed
  double fragmentClearanceScale = 1.35;
  int fragmentCount = 4; // >= 2
};

bool isStarBody(const CelBody &body, double starMassThreshold = 100.0);

bool bodiesTouch(const CelBody &a, const CelBody &b);

CelBody mergeBodies(const CelBody &a, const CelBody &b);

std::optional<double> sweptCollisionFraction(const CelBody &startA,
                                             const CelBody &endA,
                                             const CelBody &startB,
                                             const CelBody &endB);

std::optional<SweptCollision>
findEarliestSweptCollision(const std::vector<CelBody> &startBodies,
                           const std::vector<CelBody> &endBodies);

double
computeClosestApproachImpactParameter(const CelBody &a, const CelBody &b,
                                      double windowDt,
                                      double *outClosestDistance = nullptr);

ImpactData calculateImpactAudit(const CelBody &a, const CelBody &b,
                                const CelBody &merged, double windowDt);

CollisionOutcome
determineCollisionOutcome(const CelBody &a, const CelBody &b,
                          const ImpactData &impact,
                          const CollisionOutcomeConfig &config = {});

void resolveBounce(CelBody &a, CelBody &b, double restitution,
                   double slop = 1e-4);

std::vector<CelBody> fragmentBodies(const CelBody &a, const CelBody &b,
                                    const CollisionOutcomeConfig &config,
                                    int baseNextId);

} // namespace Physics