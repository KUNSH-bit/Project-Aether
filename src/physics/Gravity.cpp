#include <cmath>

#include "physics/Gravity.hpp"

namespace Physics{
    std::vector<Vec3>
    calcAcc(const std::vector<CelBody> &bodies){
        const std::size_t bodyCount = bodies.size();
        std::vector<Vec3> accelerations(bodyCount);
        for(std::size_t i=0; i<bodyCount; i++){
          for (std::size_t j = 0; j < bodyCount; j++){
            if(i==j) continue;
            Vec3 displacement = bodies[j].position - bodies[i].position;
            double distanceSquared = displacement.lengthSquared();
            double softenedDistanceSquared = distanceSquared + Softening * Softening;
            double denominator =
                softenedDistanceSquared * std::sqrt(softenedDistanceSquared);
            Vec3 contribution = (Gravitational_Constant * bodies[j].mass / denominator) * displacement;
            accelerations[i] += contribution;
          }
        }
        return accelerations;
    }

    void eulerStep(std::vector<CelBody>& bodies, double dt){
      if (dt <= 0.0) {
        throw std::invalid_argument("Timestep must be positive");
      }

      auto accelerations = calcAcc(bodies);
      for(std::size_t i=0; i<bodies.size(); i++){
        bodies[i].acceleration = accelerations[i];
        bodies[i].position += bodies[i].velocity * dt;
        bodies[i].velocity += accelerations[i] * dt;
      }
    }
}