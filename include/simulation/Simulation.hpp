#pragma once

#include <stdexcept>
#include <vector>

#include "physics/CelestialBody.hpp"

using namespace std;

class Simulation {
private:
  vector<CelBody> bodies;
  double elapsedTime = 0.0;
  double timeStep = 0.01;
  bool paused = false;

public:
  explicit Simulation(double timeStep = 0.01);

  void addBody(const CelBody &body);
  void step();

  void pause();
  void resume();
  void togglePause();

  bool isPaused() const;
  double getElapsedTime() const;
  double getTimeStep() const;

  void setTimeStep(double dt);
  const vector<CelBody> &getBodies() const;
};