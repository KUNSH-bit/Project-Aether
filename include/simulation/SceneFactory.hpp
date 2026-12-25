#pragma once

#include <vector>

#include "physics/CelestialBody.hpp"

enum class ScenePreset{
    StarterSystem,
    BinaryStar,
};

namespace SceneFactory {
    std::vector<CelBody> createScene(ScenePreset preset);
}