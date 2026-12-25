#include "simulation/Simulation.hpp"

#include <cmath>
#include <stdexcept>


#include "physics/Gravity.hpp"

Simulation::Simulation(double timeStep) { setTimeStep(timeStep); }

void Simulation::addBody(const CelBody &body) { bodies.push_back(body); }

void Simulation::step() {
  if (paused)
    return;

  Physics::velocityVerletStep(bodies, timeStep);
  elapsedTime += timeStep;
}

void Simulation::pause() { paused = true; }

void Simulation::resume() { paused = false; }

void Simulation::togglePause() { paused = !paused; }

bool Simulation::isPaused() const { return paused; }

double Simulation::getElapsedTime() const { return elapsedTime; }

double Simulation::getTimeStep() const { return timeStep; }

void Simulation::setTimeStep(double dt) {
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Timestep must be positive and finite");
  }
  timeStep = dt;
}

const std::vector<CelBody> &Simulation::getBodies() const { return bodies; }