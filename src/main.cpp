#include <iomanip>
#include <iostream>

#include "physics/Gravity.hpp"
#include "simulation/Simulation.hpp"

int main() {
  Simulation simulation(0.01);

  // Star
  simulation.addBody(
      CelBody(0, "Star", 1000.0, 5.0, Vec3(0, 0, 0), Vec3(0, 0, 0)));

  // Planet A
  simulation.addBody(
      CelBody(1, "Planet A", 1.0, 1.0, Vec3(100, 0, 0), Vec3(0, 0, 3)));

  // Planet B
  simulation.addBody(
      CelBody(2, "Planet B", 2.0, 1.0, Vec3(0, 100, 0), Vec3(-2, 0, 0)));

  // Simulate 120 frames with varying frame durations.
  constexpr double frameDeltas[] = {0.016, 0.017, 0.017};

  constexpr int frames = 120;

  std::size_t totalSteps = 0;

  for (int frame = 0; frame < frames; ++frame) {
    double frameDelta = frameDeltas[frame % 3];

    totalSteps += simulation.update(frameDelta);
  }

  std::cout << std::fixed << std::setprecision(6);

  std::cout << "----- SIMULATION RESULTS -----\n";

  std::cout << "Frames rendered: " << frames << '\n';

  std::cout << "Physics steps executed: " << totalSteps << '\n';

  std::cout << "Elapsed simulation time: " << simulation.getElapsedTime()
            << '\n';

  std::cout << "Dropped time: " << simulation.getDroppedTime() << '\n';

  std::cout << "Interpolation alpha: " << simulation.getInterpolationAlpha()
            << '\n';

  std::cout << "\n----- BODY STATES -----\n";

  for (const auto &body : simulation.getBodies()) {
    std::cout << body.name << "\nPosition: " << body.position
              << "\nVelocity: " << body.velocity << "\n\n";
  }

  // Test pause.
  simulation.pause();

  std::size_t pausedSteps = simulation.update(0.05);

  std::cout << "Steps while paused: " << pausedSteps << '\n';

  std::cout << "Time while paused: " << simulation.getElapsedTime() << '\n';

  // Test resume.
  simulation.resume();

  std::size_t resumedSteps = simulation.update(0.01);

  std::cout << "Steps after resume: " << resumedSteps << '\n';

  std::cout << "Time after resume: " << simulation.getElapsedTime() << '\n';

  // Collision detection.
  auto collisions = Physics::detectCollisions(simulation.getBodies());

  std::cout << "Overlapping pairs: " << collisions.size() << '\n';

}