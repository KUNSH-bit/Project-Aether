#include <cmath>

#include "Gravity.hpp"

namespace Physics{
    std::vector<Vec3>
    calculateAccelerations(const std::vector<CelBody> &bodies){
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
}