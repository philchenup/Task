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

// yDir is the tangent from this point to the next point.
// xDir follows the world +X axis and stays perpendicular to yDir.
// zDir is xDir crossed with yDir.
std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points);
