#pragma once

#include <string>
#include "math/Vec3.hpp"


struct CelBody{
    int id;
    std::string name;
    double mass;
    double radius;

    Vec3 position;
    Vec3 velocity;
    Vec3 acceleration;

    CelBody(int id, std::string name, double mass, double radius, Vec3 position,
            Vec3 velocity, Vec3 acceleration = {0.0, 0.0, 0.0})
        : id(id), name(name), mass(mass), radius(radius), position(position),
          velocity(velocity), acceleration(acceleration) {}
};