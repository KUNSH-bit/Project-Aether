#include "simulation/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "physics/Gravity.hpp"

Simulation::Simulation(double timeStep) { setTimeStep(timeStep); }

void Simulation::addBody(const CelBody &body) { bodies.push_back(body); }

void Simulation::simulateOneStep() {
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

  if (paused) {
    return 0;
  }

  // Prevent extremely large frame delays.
  const double acceptedFrameDelta = std::min(frameDelta, MaxFrameDelta);

  droppedTime += frameDelta - acceptedFrameDelta;

  // Accumulate real frame time.
  accumulator += acceptedFrameDelta;

  std::size_t stepsExecuted = 0;

  constexpr double epsilon = 1e-12;

  // Run fixed-size physics steps.
  while (accumulator + epsilon >= timeStep &&
         stepsExecuted < MaxSubstepsPerFrame) {
    simulateOneStep();

    accumulator -= timeStep;

    // Correct tiny negative floating-point errors.
    if (accumulator < 0.0 && accumulator > -epsilon) {
      accumulator = 0.0;
    }

    ++stepsExecuted;
  }

  // Drop excess whole steps if we're still overloaded.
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
  return accumulator / timeStep;
}

void Simulation::setTimeStep(double dt) {
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Time step must be finite and positive");
  }

  timeStep = dt;

  accumulator = 0.0;
}

const std::vector<CelBody> &Simulation::getBodies() const { return bodies; }