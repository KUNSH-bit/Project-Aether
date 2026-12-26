#include "simulation/Simulation.hpp"
#include "physics/Collision.hpp"
#include "physics/CollisionEvent.hpp"
#include "physics/Gravity.hpp"


#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

Simulation::Simulation(double timeStep) { setTimeStep(timeStep); }

void Simulation::addBody(const CelBody &body) { bodies.push_back(body); }

void Simulation::simulateOneStep() {
  Physics::velocityVerletStep(bodies, timeStep);
  resolveCollisions();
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
  // impactFlashes.clear();

  elapsedTime = 0.0;
  accumulator = 0.0;
  paused = true;
}

void Simulation::stepOnce() {
  if (!paused)
    return;

  Physics::velocityVerletStep(bodies, timeStep);
  elapsedTime += timeStep;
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

  // Convert real frame time into simulation time.
  const double scaledDelta = frameDelta * timeScale;

  if (!std::isfinite(scaledDelta)) {
    throw std::overflow_error("Scaled frame delta is too large");
  }

  // Limit how much time one frame can contribute.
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

  // Prevent a spiral of death if the simulation cannot catch up.
  if (stepsExecuted == MaxSubstepsPerFrame &&
      accumulator + epsilon >= timeStep) {
    double remainder = std::fmod(accumulator, timeStep);

    droppedTime += accumulator - remainder;
    accumulator = remainder;
  }

  return stepsExecuted;
}

// Pause controls.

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

// Getters.

double Simulation::getElapsedTime() const { return elapsedTime; }

double Simulation::getTimeStep() const { return timeStep; }

double Simulation::getAccumulator() const { return accumulator; }

double Simulation::getDroppedTime() const { return droppedTime; }

double Simulation::getInterpolationAlpha() const {
  return std::clamp(accumulator / timeStep, 0.0, 1.0);
}

double Simulation::getTimeScale() const { return timeScale; }

const std::vector<CelBody> &Simulation::getBodies() const { return bodies; }

// Runtime settings.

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

// Snapshot functionality.

SimulationSnapshot Simulation::createSnapshot() const {
  return {bodies,      elapsedTime, timeStep, accumulator,
          droppedTime, timeScale,   paused};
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

  elapsedTime = snapshot.elapsedTime;
  timeStep = snapshot.timeStep;
  accumulator = snapshot.accumulator;
  droppedTime = snapshot.droppedTime;
  timeScale = snapshot.timeScale;

  paused = snapshot.paused;
}

bool Simulation::resolveCollisions() {
  bool changed = false;

  for (std::size_t i = 0; i < bodies.size();) {
    bool mergedAny = false;

    for (std::size_t j = i + 1; j < bodies.size();) {
      if (!Physics::bodiesTouch(bodies[i], bodies[j])) {
        ++j;
        continue;
      }

      auto merged = Physics::mergeBodies(bodies[i], bodies[j]);

      collisionEvents.push_back(CollisionEvent{bodies[i].name, bodies[j].name,
                                               merged.position, elapsedTime,
                                               merged.mass});

      bodies[i] = merged;
      bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(j));
      changed = true;
      mergedAny = true;
    }

    if (!mergedAny) {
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