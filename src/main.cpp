#include <iomanip>
#include <iostream>

#include "physics/Gravity.hpp"
#include "simulation/SceneFactory.hpp"
#include "simulation/Simulation.hpp"


int main() {

  // --------------------------------
  // 1. Create a scene using a preset.
  // --------------------------------

  Simulation simulation(0.01);

  auto initialBodies = SceneFactory::createScene(ScenePreset::StarterSystem);

  for (const auto &body : initialBodies) {
    simulation.addBody(body);
  }

  std::cout << std::fixed << std::setprecision(6);

  std::cout << "----- SCENE INFORMATION -----\n";

  std::cout << "Bodies loaded: " << simulation.getBodies().size() << '\n';

  // --------------------------------
  // 2. Test fixed timestep.
  // --------------------------------

  constexpr double frameDeltas[] = {0.016, 0.017, 0.017};

  constexpr int frames = 120;

  std::size_t totalSteps = 0;

  for (int frame = 0; frame < frames; ++frame) {
    double frameDelta = frameDeltas[frame % 3];

    totalSteps += simulation.update(frameDelta);
  }

  std::cout << "\n----- FIXED TIMESTEP -----\n";

  std::cout << "Frames rendered: " << frames << '\n';

  std::cout << "Physics steps: " << totalSteps << '\n';

  std::cout << "Elapsed time: " << simulation.getElapsedTime() << '\n';

  // --------------------------------
  // 3. Test time scaling.
  // --------------------------------

  simulation.setTimeScale(2.0);

  std::size_t scaledSteps = simulation.update(0.01);

  std::cout << "\n----- TIME SCALING -----\n";

  std::cout << "Time scale: " << simulation.getTimeScale() << '\n';

  std::cout << "Physics steps: " << scaledSteps << '\n';

  std::cout << "Elapsed time: " << simulation.getElapsedTime() << '\n';

  // --------------------------------
  // 4. Save a snapshot.
  // --------------------------------

  SimulationSnapshot checkpoint = simulation.createSnapshot();

  std::cout << "\n----- SNAPSHOT -----\n";

  std::cout << "Snapshot time: " << checkpoint.elapsedTime << '\n';

  // Advance the simulation.
  simulation.update(0.02);

  std::cout << "Time after additional update: " << simulation.getElapsedTime()
            << '\n';

  // Restore the checkpoint.
  simulation.restoreSnapshot(checkpoint);

  std::cout << "Time after restoring snapshot: " << simulation.getElapsedTime()
            << '\n';

  // --------------------------------
  // 5. Test pause and resume.
  // --------------------------------

  simulation.pause();

  std::size_t pausedSteps = simulation.update(0.05);

  std::cout << "\n----- PAUSE TEST -----\n";

  std::cout << "Steps while paused: " << pausedSteps << '\n';

  std::cout << "Paused state: " << simulation.isPaused() << '\n';

  simulation.resume();

  std::size_t resumedSteps = simulation.update(0.01);

  std::cout << "Steps after resume: " << resumedSteps << '\n';

  std::cout << "Elapsed time: " << simulation.getElapsedTime() << '\n';

  // --------------------------------
  // 6. Test scene factory.
  // --------------------------------

  Simulation binarySimulation(0.01);

  auto binaryBodies = SceneFactory::createScene(ScenePreset::BinaryStar);

  for (const auto &body : binaryBodies) {
    binarySimulation.addBody(body);
  }

  std::cout << "\n----- BINARY STAR PRESET -----\n";

  std::cout << "Bodies loaded: " << binarySimulation.getBodies().size() << '\n';

  binarySimulation.update(0.01);

  for (const auto &body : binarySimulation.getBodies()) {
    std::cout << body.name << " | Position: " << body.position << '\n';
  }

  // --------------------------------
  // 7. Collision detection.
  // --------------------------------

  auto collisions = Physics::detectCollisions(simulation.getBodies());

  std::cout << "\n----- COLLISION DETECTION -----\n";

  std::cout << "Overlapping pairs: " << collisions.size() << '\n';

  return 0;
}