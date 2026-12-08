#pragma once

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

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
std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points);
