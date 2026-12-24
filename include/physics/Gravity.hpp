#pragma once

#include <vector>
#include <stdexcept>
#include <utility>
#include <cstddef>

#include "math/Vec3.hpp"
#include "physics/CelestialBody.hpp"

namespace Physics {
    constexpr double Gravitational_Constant = 1.0;
    constexpr double Softening = 0.01;

    std::vector<Vec3> calcAcc(const std::vector<CelBody>& bodies);

    void eulerStep(std::vector<CelBody> &bodies, double dt);

    void velocityVerletStep(std::vector<CelBody> &bodies, double dt);

    double totalEnergy(const std::vector<CelBody> &bodies);

    using Collision = std::pair<std::size_t, std::size_t>;

    std::vector<Collision> detectCollisions(const std::vector<CelBody> &bodies);
}