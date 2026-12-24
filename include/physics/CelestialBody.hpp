#pragma once

#include <iostream>
#include "Vec3.hpp"

using namespace std;

struct CelBody{
    int id;
    string name;
    double mass;
    double radius;

    Vec3 position;
    Vec3 velocity;
    Vec3 acceleration;

    CelBody(int id, string name, double mass, double radius, Vec3 position, Vec3 velocity, Vec3 acceleration)
        : id(id), name(name), mass(mass), radius(radius), position(position), velocity(velocity), acceleration(acceleration) {}
};