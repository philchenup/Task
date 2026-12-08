#include "discrete_point.h"

#include <gp_Vec.hxx>

std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points) {
  std::vector<DiscretePoint> discrete;
  discrete.reserve(points.size());

  for (std::size_t index = 0; index < points.size(); ++index) {
    gp_Dir zDir(0.0, 0.0, 1.0);
    bool has_tangent = false;
    if (index + 1 < points.size()) {
      const gp_Vec edge(points[index + 1], points[index]);
      if (edge.SquareMagnitude() >= 1e-18) {
        zDir = gp_Dir(edge);
        has_tangent = true;
      }
    }
    if (!has_tangent && index > 0) {
      const gp_Vec edge(points[index], points[index - 1]);
      if (edge.SquareMagnitude() >= 1e-18) {
        zDir = gp_Dir(edge);
      }
    }

    const gp_Vec tangent(zDir);
    gp_Vec xAxis(0.0, 0.0, 1.0);
    xAxis -= tangent * xAxis.Dot(tangent);
    if (xAxis.SquareMagnitude() < 1e-16) {
      xAxis = tangent.Crossed(gp_Vec(0.0, 1.0, 0.0));
      if (xAxis.SquareMagnitude() < 1e-16) {
        xAxis = gp_Vec(1.0, 0.0, 0.0);
      }
    }

    DiscretePoint sample;
    sample.position = points[index];
    sample.zDir = zDir;
    sample.xDir = gp_Dir(xAxis);
    sample.yDir = sample.zDir.Crossed(sample.xDir);
    discrete.push_back(sample);
  }
  return discrete;
}
