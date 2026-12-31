#pragma once

#include <cstddef>
#include <vector>

#include "physics/CelestialBody.hpp"
#include "physics/CollisionEvent.hpp"
#include "simulation/CollisionSettings.hpp"

struct SimulationSnapshot {
  std::vector<CelBody> bodies;

  double elapsedTime;
  double timeStep;
  double accumulator;
  double droppedTime;
  double timeScale;

  bool paused;
  CollisionSettings collisionSettings{};
};

class Simulation {
private:
  std::vector<CelBody> bodies;
  std::vector<CelBody> initialBodies;
  std::vector<CollisionEvent> collisionEvents;
  std::vector<MergeTransition> mergeTransitions;

  std::size_t droppedCollisionIterations = 0;

  double elapsedTime = 0.0;
  double timeStep = 0.01;
  double accumulator = 0.0;
  double droppedTime = 0.0;
  double timeScale = 1.0;
  bool resolveCollisions();
  unsigned long long sceneRevision = 0;
  CollisionSettings collisionSettings{};

  bool paused = false;

  static constexpr double MaxFrameDelta = 0.25;
  static constexpr std::size_t MaxSubstepsPerFrame = 1024;

  void simulateOneStep();
  void startMergeTransition(std::size_t keepIdx, std::size_t dropIdx,
                            double eventTime,
                            const Physics::ImpactData &impact);
  void updateMergeTransitions(double dt);

public:
  explicit Simulation(double timeStep = 0.01);

  void addBody(const CelBody &body);
  void step();
  std::size_t update(double frameDelta);

  std::size_t getDroppedCollisionIterations() const {
    return droppedCollisionIterations;
  }

  const std::vector<MergeTransition> &getMergeTransitions() const {
    return mergeTransitions;
  }

  CollisionSettings &getCollisionSettings() { return collisionSettings; }
  
  const CollisionSettings &getCollisionSettings() const {
    return collisionSettings;
  }
  
  void setCollisionSettings(const CollisionSettings &settings);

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

struct MergeTransition {
  int primaryBodyId = -1;
  double elapsed = 0.0;
  double duration = 1.2;

  double startMass = 0.0;
  double targetMass = 0.0;

  double startRadius = 0.0;
  double targetRadius = 0.0;

  Vec3 startVelocity{0.0, 0.0, 0.0};
  Vec3 targetVelocity{0.0, 0.0, 0.0};

  Vec3 secondaryStartPos{0.0, 0.0, 0.0};
  Vec3 secondaryVelocity{0.0, 0.0, 0.0};
  double secondaryMass = 0.0;
  double secondaryRadius = 0.0;
};