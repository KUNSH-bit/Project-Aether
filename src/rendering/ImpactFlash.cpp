#include "rendering/ImpactFlash.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace Rendering {

ImpactFlash makeImpactFlash(const Vec3 &position,
                            Physics::CollisionOutcome outcome,
                            double relativeSpeed, double impactEnergy,
                            const ImpactFlashConfig &cfg) {
  ImpactFlash flash{};
  flash.worldPosition = position;
  flash.outcome = outcome;
  flash.age = 0.0;

  // Relative speed -> intensity (bounded).
  const double speedNorm = 1.0 - std::exp(-0.15 * std::max(0.0, relativeSpeed));
  flash.intensity = std::clamp(
      cfg.minIntensity + (cfg.maxIntensity - cfg.minIntensity) * speedNorm,
      cfg.minIntensity, cfg.maxIntensity);

  // Impact energy -> ring radius & expansion rate (bounded).
  const double energyScale = std::sqrt(std::max(0.0, impactEnergy));
  const double energyNorm = energyScale / (1.0 + energyScale);
  flash.initialRadius = std::clamp(cfg.baseRadius, 0.1, cfg.maxRadiusCap);
  flash.maxRadius = std::clamp(
      cfg.baseRadius + (cfg.maxRadiusCap - cfg.baseRadius) * energyNorm,
      flash.initialRadius, cfg.maxRadiusCap);

  double outcomeDurationMult = 1.0;
  double outcomeSpeedMult = 1.0;
  switch (outcome) {
  case Physics::CollisionOutcome::Merge:
    outcomeDurationMult = 1.0;
    outcomeSpeedMult = 0.9;
    break;
  case Physics::CollisionOutcome::Bounce:
    outcomeDurationMult = 0.7;
    outcomeSpeedMult = 1.25;
    break;
  case Physics::CollisionOutcome::Fragment:
    outcomeDurationMult = 1.35;
    outcomeSpeedMult = 1.4;
    break;
  }

  flash.duration = std::clamp(cfg.baseDuration * outcomeDurationMult,
                              cfg.minDuration, cfg.maxDuration);
  flash.expansionSpeed = std::max(
      0.1, cfg.expansionSpeedScale * outcomeSpeedMult * (0.4 + energyNorm));

  return flash;
}

void pushBoundedFlash(std::vector<ImpactFlash> &flashes,
                      const ImpactFlash &flash, const ImpactFlashConfig &cfg) {
  if (cfg.maxActiveFlashes == 0) {
    flashes.clear();
    return;
  }
  while (flashes.size() >= cfg.maxActiveFlashes) {
    flashes.erase(flashes.begin());
  }
  flashes.push_back(flash);
}

void updateFlashes(std::vector<ImpactFlash> &flashes, double dt) {
  if (dt <= 0.0) {
    return;
  }
  for (auto &flash : flashes) {
    flash.age += dt;
  }
  flashes.erase(
      std::remove_if(flashes.begin(), flashes.end(),
                     [](const ImpactFlash &f) { return f.isExpired(); }),
      flashes.end());
}

} // namespace Rendering