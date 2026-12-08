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

// zDir is the tangent from the next point back to this point.
// xDir follows the world +Z axis and stays perpendicular to zDir.
// yDir is zDir crossed with xDir.
std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points);
