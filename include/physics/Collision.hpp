#pragma once

#include "physics/CelestialBody.hpp"

namespace Physics {
bool bodiesTouch(const CelBody &a, const CelBody &b);
CelBody mergeBodies(const CelBody &a, const CelBody &b);
} // namespace Physics