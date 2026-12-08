#pragma once

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <vector>

struct DiscretePoint {
  gp_Pnt position;
  gp_Dir xDir;
  gp_Dir yDir;
  gp_Dir zDir;
};

// xDir is the tangent from this point to the next point.
// zDir is world down, projected so it stays perpendicular to xDir.
// yDir is zDir crossed with xDir.
inline const auto ToDiscretePoints = [](const std::vector<gp_Pnt>& points) {
  const auto tangentAt = [&points](std::size_t index) -> gp_Dir {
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
  };
  const auto downwardNormal = [](const gp_Dir& xDir) -> gp_Dir {
    const gp_Vec tangent(xDir);
    gp_Vec downward(0.0, 0.0, -1.0);
    downward -= tangent * downward.Dot(tangent);
    if (downward.SquareMagnitude() < 1e-16) {
      downward = gp_Vec(1.0, 0.0, 0.0);
    }
    return gp_Dir(downward);
  };

  std::vector<DiscretePoint> discrete;
  discrete.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    DiscretePoint sample;
    sample.position = points[index];
    sample.xDir = tangentAt(index);
    sample.zDir = downwardNormal(sample.xDir);
    sample.yDir = sample.zDir.Crossed(sample.xDir);
    discrete.push_back(sample);
  }
  return discrete;
};
