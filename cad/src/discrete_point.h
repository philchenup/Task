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

// Convert centerline samples into tool frames in the world coordinate system.
// xDir is the tangent from this point to the next point.
// zDir is perpendicular to xDir and 45 degrees below the world XOY plane.
// yDir is zDir crossed with xDir, so the three axes are right-handed.
std::vector<DiscretePoint> ToDiscretePoints(const std::vector<gp_Pnt>& points);
