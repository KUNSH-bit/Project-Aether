#include <cmath>
#include <stdexcept>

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

    void velocityVerletStep(std::vector<CelBody> &bodies, double dt) {

      if (dt <= 0.0) {
        throw std::invalid_argument("Timestep must be positive");
      }

      auto oldAccelerations = calcAcc(bodies);

      for (std::size_t i = 0; i < bodies.size(); i++) {

        bodies[i].position +=
            bodies[i].velocity * dt + oldAccelerations[i] * (0.5 * dt * dt);
      }

      auto newAccelerations = calcAcc(bodies);

      for (std::size_t i = 0; i < bodies.size(); i++) {

        bodies[i].velocity +=
            (oldAccelerations[i] + newAccelerations[i]) * (0.5 * dt);

        bodies[i].acceleration = newAccelerations[i];
      }
    }

    double totalEnergy(const std::vector<CelBody> &bodies) {
      double kinetic = 0.0;
      double potential = 0.0;

      for (std::size_t i = 0; i < bodies.size(); ++i) {
        kinetic += 0.5 * bodies[i].mass * bodies[i].velocity.lengthSquared();

        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
          Vec3 displacement = bodies[j].position - bodies[i].position;

          double distance =
              std::sqrt(displacement.lengthSquared() + Softening * Softening);

          potential -= Gravitational_Constant * bodies[i].mass *
                       bodies[j].mass / distance;
        }
      }

      return kinetic + potential;
    }

    std::vector<Collision>
    detectCollisions(const std::vector<CelBody> &bodies) {
      std::vector<Collision> collisions;

      for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
          Vec3 displacement = bodies[j].position - bodies[i].position;

          double combinedRadius = bodies[i].radius + bodies[j].radius;

          if (displacement.lengthSquared() <= combinedRadius * combinedRadius) {
            collisions.emplace_back(i, j);
          }
        }
      }

      return collisions;
    }
}