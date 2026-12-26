#pragma once

#include <cstddef>
#include <vector>

#include "physics/CelestialBody.hpp"
#include "physics/CollisionEvent.hpp"

struct SimulationSnapshot {
  std::vector<CelBody> bodies;

  double elapsedTime;
  double timeStep;
  double accumulator;
  double droppedTime;
  double timeScale;

  bool paused;
};

class Simulation {
private:
  std::vector<CelBody> bodies;
  std::vector<CelBody> initialBodies;
  std::vector<CollisionEvent> collisionEvents;

  double elapsedTime = 0.0;
  double timeStep = 0.01;
  double accumulator = 0.0;
  double droppedTime = 0.0;
  double timeScale = 1.0;
  bool resolveCollisions();
  unsigned long long sceneRevision = 0;

  bool paused = false;

  static constexpr double MaxFrameDelta = 0.25;
  static constexpr std::size_t MaxSubstepsPerFrame = 1024;

  void simulateOneStep();

public:
  explicit Simulation(double timeStep = 0.01);

  void addBody(const CelBody &body);
  void step();
  std::size_t update(double frameDelta);

  void pause();
  void resume();
  void togglePause();

  bool isPaused() const;
  double getElapsedTime() const;
  double getTimeStep() const;
  double getAccumulator() const;
  double getDroppedTime() const;
  double getInterpolationAlpha() const;
  double getTimeScale() const;
  bool removeBody(int id);
  bool updateBody(int id, const CelBody &replacement);
  unsigned long long getSceneRevision() const { return sceneRevision; }
  int getNextBodyId() const;

  void setTimeStep(double dt);
  void setTimeScale(double scale);
  void stepOnce();
  void reset();
  void saveInitialState();
  const std::vector<CelBody> &getBodies() const;
  const std::vector<CollisionEvent> &getCollisionEvents() const;
  void clearCollisionEvents();

  SimulationSnapshot createSnapshot() const;
  void restoreSnapshot(const SimulationSnapshot &snapshot);
};