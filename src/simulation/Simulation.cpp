#include "simulation/Simulation.hpp"
#include "physics/Collision.hpp"
#include "physics/CollisionEvent.hpp"
#include "physics/Gravity.hpp"
#include "physics/ImpactData.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

double smoothstep01(double t) {
  const double x = std::clamp(t, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

Physics::CollisionOutcomeConfig
makeOutcomeConfig(const CollisionSettings &settings) {
  Physics::CollisionOutcomeConfig cfg{};
  cfg.restitution = std::clamp(settings.restitution, 0.0, 1.0);
  cfg.fragmentSpeedRatio = std::max(0.0, settings.fragmentationThreshold);
  return cfg;
}

Physics::CollisionOutcome
selectOutcome(const CelBody &a, const CelBody &b,
              const Physics::ImpactData &impact,
              const CollisionSettings &settings,
              const Physics::CollisionOutcomeConfig &cfg) {
  Physics::CollisionOutcome outcome =
      Physics::determineCollisionOutcome(a, b, impact, cfg);

  switch (settings.responseMode) {
  case CollisionResponseMode::AlwaysMerge:
    return Physics::CollisionOutcome::Merge;
  case CollisionResponseMode::AlwaysBounce:
    return Physics::CollisionOutcome::Bounce;
  case CollisionResponseMode::AlwaysFragment:
    if (cfg.fragmentCount >= 2 &&
        (a.mass + b.mass) >= cfg.minCombinedMassForFrag) {
      return Physics::CollisionOutcome::Fragment;
    }
    return Physics::CollisionOutcome::Merge;
  case CollisionResponseMode::Automatic:
  default:
    return outcome;
  }
}

} // namespace

void Simulation::startMergeTransition(std::size_t keepIdx, std::size_t dropIdx,
                                      double eventTime,
                                      const Physics::ImpactData &impact) {
  if (keepIdx >= bodies.size() || dropIdx >= bodies.size() ||
      keepIdx == dropIdx) {
    return;
  }

  const CelBody primary = bodies[keepIdx];
  const CelBody secondary = bodies[dropIdx];
  const CelBody merged = Physics::mergeBodies(primary, secondary);

  collisionEvents.push_back(CollisionEvent{primary.name, secondary.name,
                                           merged.position, eventTime,
                                           merged.mass, impact});

  const double relSpeed = (secondary.velocity - primary.velocity).length();
  const double duration = std::clamp(1.25 - 0.04 * relSpeed, 0.55, 2.20);

  MergeTransition transition{};
  transition.primaryBodyId = primary.id;
  transition.elapsed = 0.0;
  transition.duration = duration;
  transition.startMass = primary.mass;
  transition.targetMass = merged.mass;
  transition.startRadius = primary.radius;
  transition.targetRadius = merged.radius;
  transition.startVelocity = primary.velocity;
  transition.targetVelocity = merged.velocity;
  transition.secondaryStartPos = secondary.position;
  transition.secondaryVelocity = secondary.velocity;
  transition.secondaryMass = secondary.mass;
  transition.secondaryRadius = secondary.radius;

  // Keep primary as the active carrier; remove secondary so it cannot
  // re-collide.
  bodies[keepIdx] = primary;
  bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(dropIdx));
  mergeTransitions.push_back(transition);
}

void Simulation::updateMergeTransitions(double dt) {
  if (dt <= 0.0 || mergeTransitions.empty()) {
    return;
  }

  for (auto it = mergeTransitions.begin(); it != mergeTransitions.end();) {
    it->elapsed += dt;
    const double alpha = smoothstep01(it->elapsed / it->duration);

    auto bodyIt = std::find_if(
        bodies.begin(), bodies.end(),
        [id = it->primaryBodyId](const CelBody &b) { return b.id == id; });

    if (bodyIt == bodies.end()) {
      it = mergeTransitions.erase(it);
      continue;
    }

    bodyIt->mass = it->startMass + (it->targetMass - it->startMass) * alpha;
    bodyIt->radius =
        it->startRadius + (it->targetRadius - it->startRadius) * alpha;

    // Blend momentum smoothly toward the conserved post-merger velocity.
    const Vec3 blendedVel =
        it->startVelocity + (it->targetVelocity - it->startVelocity) * alpha;
    bodyIt->velocity = blendedVel;

    if (it->elapsed >= it->duration) {
      bodyIt->mass = it->targetMass;
      bodyIt->radius = it->targetRadius;
      bodyIt->velocity = it->targetVelocity;
      it = mergeTransitions.erase(it);
    } else {
      ++it;
    }
  }
}

Simulation::Simulation(double timeStep) { setTimeStep(timeStep); }

void Simulation::addBody(const CelBody &body) { bodies.push_back(body); }

void Simulation::setCollisionSettings(const CollisionSettings &settings) {
  collisionSettings = settings;
  collisionSettings.restitution =
      std::isfinite(settings.restitution)
          ? std::clamp(settings.restitution, 0.0, 1.0)
          : 0.65;
  collisionSettings.fragmentationThreshold =
      std::isfinite(settings.fragmentationThreshold)
          ? std::max(0.0, settings.fragmentationThreshold)
          : 2.50;
  collisionSettings.maxCollisionIterations =
      std::clamp(settings.maxCollisionIterations, 1, 64);
}

void Simulation::simulateOneStep() {
  if (!collisionSettings.enabled) {
    Physics::velocityVerletStep(bodies, timeStep);
    updateMergeTransitions(timeStep);
    elapsedTime += timeStep;
    return;
  }

  const int maxCollisionIterations =
      std::clamp(collisionSettings.maxCollisionIterations, 1, 64);
  const Physics::CollisionOutcomeConfig outcomeConfig =
      makeOutcomeConfig(collisionSettings);
  constexpr double MinFraction = 1e-9;

  double remainingDt = timeStep;
  int iterations = 0;
  bool anyChange = false;

  while (remainingDt > 0.0 && iterations < maxCollisionIterations) {
    const std::vector<CelBody> startBodies = bodies;

    std::vector<CelBody> predictedBodies = startBodies;
    Physics::velocityVerletStep(predictedBodies, remainingDt);

    auto earliest =
        Physics::findEarliestSweptCollision(startBodies, predictedBodies);

    if (!earliest.has_value() || earliest->fraction > 1.0) {
      bodies = std::move(predictedBodies);
      remainingDt = 0.0;
      break;
    }

    const double fraction = std::clamp(earliest->fraction, 0.0, 1.0);

    if (fraction <= MinFraction && iterations > 0) {
      bodies = std::move(predictedBodies);
      remainingDt = 0.0;
      break;
    }

    const double hitDt = remainingDt * fraction;
    if (hitDt > 0.0) {
      bodies = startBodies;
      Physics::velocityVerletStep(bodies, hitDt);
    }

    const std::size_t a = earliest->bodyA;
    const std::size_t b = earliest->bodyB;
    if (a < bodies.size() && b < bodies.size() && a != b) {
      const Vec3 delta = bodies[b].position - bodies[a].position;
      const double dist = delta.length();
      const double minDist = bodies[a].radius + bodies[b].radius;
      if (dist > minDist && dist > 1e-12) {
        const Vec3 normal = delta / dist;
        const double gap = dist - minDist;
        const double totalMass = bodies[a].mass + bodies[b].mass;
        const double shareA =
            (totalMass > 0.0) ? (bodies[b].mass / totalMass) : 0.5;
        bodies[a].position += normal * (gap * shareA);
        bodies[b].position -= normal * (gap * (1.0 - shareA));
      }

      const std::size_t keepIdx = std::min(a, b);
      const std::size_t dropIdx = std::max(a, b);
      const CelBody bodyA = bodies[keepIdx];
      const CelBody bodyB = bodies[dropIdx];
      const CelBody tentativeMerged = Physics::mergeBodies(bodyA, bodyB);
      const Physics::ImpactData impact =
          Physics::calculateImpactAudit(bodyA, bodyB, tentativeMerged, hitDt);
      const Physics::CollisionOutcome outcome =
          selectOutcome(bodyA, bodyB, impact, collisionSettings, outcomeConfig);

      const double eventTime = elapsedTime + (timeStep - remainingDt);

      if (outcome == Physics::CollisionOutcome::Bounce) {
        CelBody bouncedA = bodyA;
        CelBody bouncedB = bodyB;
        Physics::resolveBounce(bouncedA, bouncedB, outcomeConfig.restitution);

        Physics::ImpactData bounceAudit = impact;
        bounceAudit.totalMomentumAfter = bouncedA.mass * bouncedA.velocity +
                                         bouncedB.mass * bouncedB.velocity;
        bounceAudit.kineticEnergyAfter =
            0.5 * bouncedA.mass * bouncedA.velocity.lengthSquared() +
            0.5 * bouncedB.mass * bouncedB.velocity.lengthSquared();
        bounceAudit.kineticEnergyDelta =
            bounceAudit.kineticEnergyAfter - bounceAudit.kineticEnergyBefore;

        bodies[keepIdx] = bouncedA;
        bodies[dropIdx] = bouncedB;

        collisionEvents.push_back(
            CollisionEvent{bodyA.name, bodyB.name,
                           (bouncedA.position + bouncedB.position) * 0.5,
                           eventTime, bodyA.mass + bodyB.mass, bounceAudit});
        anyChange = true;
      } else if (outcome == Physics::CollisionOutcome::Fragment) {
        const int baseId = getNextBodyId();
        std::vector<CelBody> fragments =
            Physics::fragmentBodies(bodyA, bodyB, outcomeConfig, baseId);

        if (!fragments.empty()) {
          Physics::ImpactData fragAudit = impact;
          Vec3 fragMomentum{0.0, 0.0, 0.0};
          double fragKE = 0.0;
          for (const auto &frag : fragments) {
            fragMomentum += frag.mass * frag.velocity;
            fragKE += 0.5 * frag.mass * frag.velocity.lengthSquared();
          }
          fragAudit.totalMomentumAfter = fragMomentum;
          fragAudit.kineticEnergyAfter = fragKE;
          fragAudit.kineticEnergyDelta = fragKE - fragAudit.kineticEnergyBefore;

          collisionEvents.push_back(
              CollisionEvent{bodyA.name, bodyB.name, tentativeMerged.position,
                             eventTime, bodyA.mass + bodyB.mass, fragAudit});

          bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(dropIdx));
          bodies[keepIdx] = fragments.front();
          for (std::size_t k = 1; k < fragments.size(); ++k) {
            bodies.push_back(fragments[k]);
          }
          anyChange = true;
        } else {
          startMergeTransition(keepIdx, dropIdx, eventTime, impact);
          anyChange = true;
        }
      } else {
        startMergeTransition(keepIdx, dropIdx, eventTime, impact);
        anyChange = true;
      }
    } else if (resolveCollisions()) {
      anyChange = true;
    }

    remainingDt -= hitDt;
    ++iterations;
  }

  if (remainingDt > 0.0) {
    Physics::velocityVerletStep(bodies, remainingDt);
    if (resolveCollisions()) {
      anyChange = true;
    }
    ++droppedCollisionIterations;
    remainingDt = 0.0;
  }

  updateMergeTransitions(timeStep);

  if (anyChange) {
    ++sceneRevision;
  }

  elapsedTime += timeStep;
}

int Simulation::getNextBodyId() const {
  int nextId = 0;
  for (const auto &body : bodies) {
    if (body.id >= nextId)
      nextId = body.id + 1;
  }
  return nextId;
}

bool Simulation::removeBody(int id) {
  auto it = std::find_if(bodies.begin(), bodies.end(),
                         [id](const CelBody &body) { return body.id == id; });
  if (it == bodies.end())
    return false;
  bodies.erase(it);
  return true;
}

bool Simulation::updateBody(int id, const CelBody &replacement) {
  if (!std::isfinite(replacement.mass) || !std::isfinite(replacement.radius) ||
      replacement.mass <= 0.0 || replacement.radius <= 0.0) {
    return false;
  }

  for (auto &body : bodies) {
    if (body.id == id) {
      body = replacement;
      body.id = id;
      return true;
    }
  }

  return false;
}

void Simulation::saveInitialState() { initialBodies = bodies; }

void Simulation::reset() {
  bodies = initialBodies;
  collisionEvents.clear();
  mergeTransitions.clear();
  // impactFlashes.clear();

  elapsedTime = 0.0;
  droppedCollisionIterations = 0;
  accumulator = 0.0;
  paused = true;
}

void Simulation::stepOnce() {
  if (!paused)
    return;

  simulateOneStep();
}

void Simulation::step() {
  if (paused) {
    return;
  }

  simulateOneStep();
}

std::size_t Simulation::update(double frameDelta) {
  if (!std::isfinite(frameDelta) || frameDelta < 0.0) {
    throw std::invalid_argument("Frame delta must be finite and non-negative");
  }

  if (paused || timeScale == 0.0) {
    return 0;
  }

  const double scaledDelta = frameDelta * timeScale;

  if (!std::isfinite(scaledDelta)) {
    throw std::overflow_error("Scaled frame delta is too large");
  }

  const double acceptedDelta = std::min(scaledDelta, MaxFrameDelta);

  droppedTime += scaledDelta - acceptedDelta;
  accumulator += acceptedDelta;

  std::size_t stepsExecuted = 0;
  constexpr double epsilon = 1e-12;

  while (accumulator + epsilon >= timeStep &&
         stepsExecuted < MaxSubstepsPerFrame) {
    simulateOneStep();

    accumulator -= timeStep;

    if (accumulator < 0.0 && accumulator > -epsilon) {
      accumulator = 0.0;
    }

    ++stepsExecuted;
  }

  if (stepsExecuted == MaxSubstepsPerFrame &&
      accumulator + epsilon >= timeStep) {
    double remainder = std::fmod(accumulator, timeStep);

    droppedTime += accumulator - remainder;
    accumulator = remainder;
  }

  return stepsExecuted;
}

void Simulation::pause() {
  paused = true;
  accumulator = 0.0;
}

void Simulation::resume() { paused = false; }

void Simulation::togglePause() {
  if (paused) {
    resume();
  } else {
    pause();
  }
}

bool Simulation::isPaused() const { return paused; }

double Simulation::getElapsedTime() const { return elapsedTime; }

double Simulation::getTimeStep() const { return timeStep; }

double Simulation::getAccumulator() const { return accumulator; }

double Simulation::getDroppedTime() const { return droppedTime; }

double Simulation::getInterpolationAlpha() const {
  return std::clamp(accumulator / timeStep, 0.0, 1.0);
}

double Simulation::getTimeScale() const { return timeScale; }

const std::vector<CelBody> &Simulation::getBodies() const { return bodies; }

void Simulation::setTimeStep(double dt) {
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Time step must be finite and positive");
  }

  timeStep = dt;
  accumulator = 0.0;
}

void Simulation::setTimeScale(double scale) {
  if (!std::isfinite(scale) || scale < 0.0) {
    throw std::invalid_argument("Time scale must be finite and non-negative");
  }

  timeScale = scale;
}

SimulationSnapshot Simulation::createSnapshot() const {
  return {bodies,      elapsedTime, timeStep, accumulator,
          droppedTime, timeScale,   paused,   collisionSettings};
}

void Simulation::restoreSnapshot(const SimulationSnapshot &snapshot) {
  if (!std::isfinite(snapshot.timeStep) || snapshot.timeStep <= 0.0 ||
      !std::isfinite(snapshot.elapsedTime) || snapshot.elapsedTime < 0.0 ||
      !std::isfinite(snapshot.accumulator) || snapshot.accumulator < 0.0 ||
      snapshot.accumulator >= snapshot.timeStep ||
      !std::isfinite(snapshot.droppedTime) || snapshot.droppedTime < 0.0 ||
      !std::isfinite(snapshot.timeScale) || snapshot.timeScale < 0.0) {
    throw std::invalid_argument("Invalid simulation snapshot");
  }

  bodies = snapshot.bodies;
  mergeTransitions.clear();

  elapsedTime = snapshot.elapsedTime;
  timeStep = snapshot.timeStep;
  accumulator = snapshot.accumulator;
  droppedTime = snapshot.droppedTime;
  timeScale = snapshot.timeScale;

  paused = snapshot.paused;
  setCollisionSettings(snapshot.collisionSettings);
}

bool Simulation::resolveCollisions() {
  if (!collisionSettings.enabled) {
    return false;
  }

  bool changed = false;
  const Physics::CollisionOutcomeConfig outcomeConfig =
      makeOutcomeConfig(collisionSettings);

  for (std::size_t i = 0; i < bodies.size();) {
    bool restarted = false;

    for (std::size_t j = i + 1; j < bodies.size();) {
      if (!Physics::bodiesTouch(bodies[i], bodies[j])) {
        ++j;
        continue;
      }

      const CelBody bodyA = bodies[i];
      const CelBody bodyB = bodies[j];
      const CelBody tentativeMerged = Physics::mergeBodies(bodyA, bodyB);
      const Physics::ImpactData impact =
          Physics::calculateImpactAudit(bodyA, bodyB, tentativeMerged, 0.0);
      const Physics::CollisionOutcome outcome =
          selectOutcome(bodyA, bodyB, impact, collisionSettings, outcomeConfig);

      if (outcome == Physics::CollisionOutcome::Bounce) {
        CelBody bouncedA = bodyA;
        CelBody bouncedB = bodyB;
        Physics::resolveBounce(bouncedA, bouncedB, outcomeConfig.restitution);

        Physics::ImpactData bounceAudit = impact;
        bounceAudit.totalMomentumAfter = bouncedA.mass * bouncedA.velocity +
                                         bouncedB.mass * bouncedB.velocity;
        bounceAudit.kineticEnergyAfter =
            0.5 * bouncedA.mass * bouncedA.velocity.lengthSquared() +
            0.5 * bouncedB.mass * bouncedB.velocity.lengthSquared();
        bounceAudit.kineticEnergyDelta =
            bounceAudit.kineticEnergyAfter - bounceAudit.kineticEnergyBefore;

        bodies[i] = bouncedA;
        bodies[j] = bouncedB;

        collisionEvents.push_back(
            CollisionEvent{bodyA.name, bodyB.name,
                           (bouncedA.position + bouncedB.position) * 0.5,
                           elapsedTime, bodyA.mass + bodyB.mass, bounceAudit});

        changed = true;
        ++j;
        continue;
      }

      if (outcome == Physics::CollisionOutcome::Fragment) {
        const int baseId = getNextBodyId();
        std::vector<CelBody> fragments =
            Physics::fragmentBodies(bodyA, bodyB, outcomeConfig, baseId);

        if (!fragments.empty()) {
          Physics::ImpactData fragAudit = impact;
          Vec3 fragMomentum{0.0, 0.0, 0.0};
          double fragKE = 0.0;
          for (const auto &frag : fragments) {
            fragMomentum += frag.mass * frag.velocity;
            fragKE += 0.5 * frag.mass * frag.velocity.lengthSquared();
          }
          fragAudit.totalMomentumAfter = fragMomentum;
          fragAudit.kineticEnergyAfter = fragKE;
          fragAudit.kineticEnergyDelta = fragKE - fragAudit.kineticEnergyBefore;

          collisionEvents.push_back(
              CollisionEvent{bodyA.name, bodyB.name, tentativeMerged.position,
                             elapsedTime, bodyA.mass + bodyB.mass, fragAudit});

          const std::size_t firstIdx = std::min(i, j);
          const std::size_t secondIdx = std::max(i, j);
          bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(secondIdx));
          bodies[firstIdx] = fragments.front();
          for (std::size_t k = 1; k < fragments.size(); ++k) {
            bodies.push_back(fragments[k]);
          }

          changed = true;
          i = 0;
          restarted = true;
          break;
        }
      }

      startMergeTransition(i, j, elapsedTime, impact);
      changed = true;
      restarted = true;
      break;
    }

    if (!restarted) {
      ++i;
    }
  }

  if (changed) {
    ++sceneRevision;
  }
  return changed;
}

const std::vector<CollisionEvent> &Simulation::getCollisionEvents() const {
  return collisionEvents;
}

void Simulation::clearCollisionEvents() { collisionEvents.clear(); }