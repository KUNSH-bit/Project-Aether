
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

  return 0;
}
