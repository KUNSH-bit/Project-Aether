#include <iomanip>
#include <iostream>

#include "physics/Gravity.hpp"
#include "simulation/Simulation.hpp"


int main() {
  Simulation simulation(0.01);

  simulation.addBody(
      CelBody(0, "Star", 1000.0, 5.0, Vec3(0, 0, 0), Vec3(0, 0, 0)));

  simulation.addBody(
      CelBody(1, "Planet A", 1.0, 1.0, Vec3(100, 0, 0), Vec3(0, 0, 3)));

  simulation.addBody(
      CelBody(2, "Planet B", 2.0, 1.0, Vec3(0, 100, 0), Vec3(-2, 0, 0)));

  constexpr int steps = 100'000;

  for (int i = 0; i < steps; ++i) {
    simulation.step();
  }

  std::cout << std::fixed << std::setprecision(6);
  std::cout << "Elapsed time: " << simulation.getElapsedTime() << '\n';

  for (const auto &body : simulation.getBodies()) {
    std::cout << body.name << " | Position: " << body.position
              << " | Velocity: " << body.velocity << '\n';
  }

  auto collisions = Physics::detectCollisions(simulation.getBodies());

  std::cout << "Overlapping pairs: " << collisions.size() << '\n';
}