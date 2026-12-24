#pragma once

#include <cmath>
#include <iostream>

struct Vec3 {
  double x, y, z;

  // Constructors
  Vec3() : x(0.0), y(0.0), z(0.0) {}

  Vec3(double x, double y, double z) : x(x), y(y), z(z) {}

  // Vector addition
  Vec3 operator+(const Vec3 &other) const {
    return {x + other.x, y + other.y, z + other.z};
  }

  // Vector subtraction
  Vec3 operator-(const Vec3 &other) const {
    return {x - other.x, y - other.y, z - other.z};
  }

  // Scalar multiplication
  Vec3 operator*(double scalar) const {
    return {x * scalar, y * scalar, z * scalar};
  }

  // Scalar division
  Vec3 operator/(double scalar) const {
    return {x / scalar, y / scalar, z / scalar};
  }

  // Compound operators
  Vec3 &operator+=(const Vec3 &other) {
    x += other.x;
    y += other.y;
    z += other.z;
    return *this;
  }

  Vec3 &operator-=(const Vec3 &other) {
    x -= other.x;
    y -= other.y;
    z -= other.z;
    return *this;
  }

  Vec3 &operator*=(double scalar) {
    x *= scalar;
    y *= scalar;
    z *= scalar;
    return *this;
  }

  // Dot product
  double dot(const Vec3 &other) const {
    return x * other.x + y * other.y + z * other.z;
  }

  // Cross product
  Vec3 cross(const Vec3 &other) const {
    return {y * other.z - z * other.y, z * other.x - x * other.z,
            x * other.y - y * other.x};
  }

  // Magnitude squared
  double lengthSquared() const { return dot(*this); }

  // Magnitude
  double length() const { return std::sqrt(lengthSquared()); }

  // Normalized vector
  Vec3 normalized() const {
    double len = length();

    if (len == 0.0)
      return {};

    return *this / len;
  }
};

// Scalar multiplication from left
inline Vec3 operator*(double scalar, const Vec3 &v) { return v * scalar; }

// Output
inline std::ostream &operator<<(std::ostream &os, const Vec3 &v) {
  os << "(" << v.x << ", " << v.y << ", " << v.z << ")";

  return os;
}
