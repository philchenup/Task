#include "discrete_point.h"

#include <gp_Vec.hxx>

#include <cmath>

namespace {

constexpr double kPi = 3.14159265358979323846;

gp_Dir TangentAt(const std::vector<gp_Pnt>& points, std::size_t index) {
  if (index + 1 < points.size()) {
    const gp_Vec edge(points[index], points[index + 1]);
    if (edge.SquareMagnitude() >= 1e-18) {
      return gp_Dir(edge);
    }
  }
  if (index > 0) {
    const gp_Vec edge(points[index - 1], points[index]);
    if (edge.SquareMagnitude() >= 1e-18) {
      return gp_Dir(edge);
    }
  }
  return gp_Dir(1.0, 0.0, 0.0);
}

gp_Dir DownwardNormal(const gp_Dir& xDir) {
  const gp_Vec tangent(xDir);
  gp_Vec side = gp_Vec(0.0, 0.0, 1.0).Crossed(tangent);
  if (side.SquareMagnitude() < 1e-16) {
    side = gp_Vec(1.0, 0.0, 0.0);
  } else {
    side.Normalize();
  }
  gp_Vec downward = side * std::cos(kPi / 4.0) + gp_Vec(0.0, 0.0, -1.0) * std::sin(kPi / 4.0);
  downward -= tangent * downward.Dot(tangent);
  if (downward.SquareMagnitude() < 1e-16) {
    downward = side;
  }
  return gp_Dir(downward);
}

}  // namespace

std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points) {
  std::vector<DiscretePoint> discrete;
  discrete.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    DiscretePoint sample;
    sample.position = points[index];
    sample.xDir = TangentAt(points, index);
    sample.zDir = DownwardNormal(sample.xDir);
    sample.yDir = sample.zDir.Crossed(sample.xDir);
    discrete.push_back(sample);
  }
  return discrete;
}
