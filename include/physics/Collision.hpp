#pragma once

#include "physics/CelestialBody.hpp"

#include <optional>

namespace Physics {

bool bodiesTouch(const CelBody &a, const CelBody &b);

CelBody mergeBodies(const CelBody &a, const CelBody &b);

std::optional<double> sweptCollisionFraction(const CelBody &startA,
                                             const CelBody &endA,
                                             const CelBody &startB,
                                             const CelBody &endB);

} // namespace Physics