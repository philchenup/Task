#pragma once

#include <cmath>
#include <stdexcept>

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  Vec3() = default;
  Vec3(double ax, double ay, double az) : x(ax), y(ay), z(az) {}

  Vec3 operator+(Vec3 rhs) const { return {x + rhs.x, y + rhs.y, z + rhs.z}; }
  Vec3 operator-(Vec3 rhs) const { return {x - rhs.x, y - rhs.y, z - rhs.z}; }
  Vec3 operator*(double scale) const { return {x * scale, y * scale, z * scale}; }
  Vec3 operator-() const { return {-x, -y, -z}; }

  double Dot(Vec3 rhs) const { return x * rhs.x + y * rhs.y + z * rhs.z; }

  Vec3 Cross(Vec3 rhs) const {
    return {y * rhs.z - z * rhs.y, z * rhs.x - x * rhs.z, x * rhs.y - y * rhs.x};
  }

  double Norm() const { return std::sqrt(Dot(*this)); }

  Vec3 Unit() const {
    const double norm = Norm();
    if (norm < 1e-15) {
      throw std::runtime_error("direction has zero length");
    }
    return (*this) * (1.0 / norm);
  }
};

inline Vec3 operator*(double scale, Vec3 value) { return value * scale; }

inline double Distance(Vec3 a, Vec3 b) { return (a - b).Norm(); }

// Largest component positive, so a line has one direction.
inline Vec3 Canonical(Vec3 direction) {
  direction = direction.Unit();
  const double ax = std::abs(direction.x);
  const double ay = std::abs(direction.y);
  const double az = std::abs(direction.z);
  const bool flip = (ax >= ay && ax >= az && direction.x < 0.0) ||
                    (ay > ax && ay >= az && direction.y < 0.0) ||
                    (az > ax && az > ay && direction.z < 0.0);
  return flip ? -direction : direction;
}

inline double PointLineDistance(Vec3 point, Vec3 origin, Vec3 direction) {
  const Vec3 unit = direction.Unit();
  const Vec3 offset = point - origin;
  return (offset - unit * offset.Dot(unit)).Norm();
}
