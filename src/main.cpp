#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "physics/CelestialBody.hpp"
#include "physics/Gravity.hpp"

int main() {
  std::vector<CelBody> bodies;

  // Star
  bodies.emplace_back(0, "Star", 1000.0, 5.0, Vec3(0.0, 0.0, 0.0),
                      Vec3(0.0, 0.0, 0.0));

  // Planet A
  bodies.emplace_back(1, "Planet A", 1.0, 1.0, Vec3(100.0, 0.0, 0.0),
                      Vec3(0.0, 0.0, 3.0));

  // Planet B
  bodies.emplace_back(2, "Planet B", 2.0, 1.0, Vec3(0.0, 100.0, 0.0),
                      Vec3(-2.0, 0.0, 0.0));

  auto accelerations = Physics::calcAcc(bodies);

  for (std::size_t i = 0; i < bodies.size(); i++) {
    std::cout << bodies[i].name << " acceleration: " << accelerations[i]
              << '\n';
  }

  auto eulerBodies = bodies;
  auto verletBodies = bodies;

  constexpr double dt = 0.01;
  constexpr int steps = 10000;

  const double initialEnergy = Physics::totalEnergy(bodies);

  for (int step = 0; step < steps; ++step) {
    Physics::eulerStep(eulerBodies, dt);
    Physics::velocityVerletStep(verletBodies, dt);
  }

  const double eulerEnergy = Physics::totalEnergy(eulerBodies);
  const double verletEnergy = Physics::totalEnergy(verletBodies);

  std::cout << std::scientific << std::setprecision(10);

  std::cout << "Initial energy: " << initialEnergy << '\n';
  std::cout << "Euler energy:   " << eulerEnergy << '\n';
  std::cout << "Verlet energy:  " << verletEnergy << '\n';

  std::cout << "Euler relative drift: "
            << std::abs((eulerEnergy - initialEnergy) / initialEnergy) << '\n';

  std::cout << "Verlet relative drift: "
            << std::abs((verletEnergy - initialEnergy) / initialEnergy) << '\n';

  std::vector<CelBody> testBodies;

  testBodies.emplace_back(0, "Body A", 10.0, 2.0, Vec3(0, 0, 0), Vec3());

  testBodies.emplace_back(1, "Body B", 5.0, 3.0, Vec3(4, 0, 0), Vec3());

  testBodies.emplace_back(2, "Body C", 1.0, 1.0, Vec3(20, 0, 0), Vec3());

  auto collisions = Physics::detectCollisions(testBodies);

  for (const auto &[i, j] : collisions) {
    std::cout << testBodies[i].name << " collided with " << testBodies[j].name
              << '\n';
  }

}