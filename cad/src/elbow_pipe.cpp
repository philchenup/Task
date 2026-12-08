#include "elbow_pipe.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <stdexcept>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kPad = 1.0;

TopoDS_Shape FuseAll(const std::vector<TopoDS_Shape>& parts) {
  if (parts.empty()) {
    throw std::runtime_error("nothing to fuse");
  }
  TopoDS_Shape accumulated = parts.front();
  for (std::size_t index = 1; index < parts.size(); ++index) {
    BRepAlgoAPI_Fuse fuse(accumulated, parts[index]);
    fuse.SetFuzzyValue(1.0e-7);
    fuse.Build();
    if (!fuse.IsDone()) {
      throw std::runtime_error("failed to fuse a pipe segment");
    }
    accumulated = fuse.Shape();
  }
  return accumulated;
}

TopoDS_Shape MakeLeg(gp_Pnt start, gp_Dir direction, double radius, double length) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(start, direction), radius, length).Shape();
}

// Full circular section (the small circle is complete) over a 90 degree turn.
TopoDS_Shape MakeBend(const ElbowSpec& spec, double minor_radius) {
  const gp_Pnt center(spec.leg_length, spec.bend_radius, 0.0);
  // u = 0 lies on XDirection, which is the start of the bend.
  const gp_Ax2 axes(center, gp_Dir(0.0, 0.0, 1.0), gp_Dir(0.0, -1.0, 0.0));
  return BRepPrimAPI_MakeTorus(axes, spec.bend_radius, minor_radius, kPi / 2.0).Shape();
}

}  // namespace

ElbowSpec SampleElbow() {
  return ElbowSpec{};
}

TopoDS_Shape MakeSampleElbow() {
  const ElbowSpec spec = SampleElbow();
  if (!(spec.inner_radius > 0.0 && spec.inner_radius < spec.outer_radius)) {
    throw std::runtime_error("inner radius must sit inside the outer radius");
  }
  if (!(spec.bend_radius > spec.outer_radius && spec.leg_length > 0.0)) {
    throw std::runtime_error("bend radius must clear the pipe wall");
  }

  const gp_Pnt arc_end(spec.leg_length + spec.bend_radius, spec.bend_radius, 0.0);
  const TopoDS_Shape outer = FuseAll({
      MakeLeg(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0), spec.outer_radius, spec.leg_length),
      MakeBend(spec, spec.outer_radius),
      MakeLeg(arc_end, gp_Dir(0.0, 1.0, 0.0), spec.outer_radius, spec.leg_length),
  });

  // The bore runs past both free ends so the cut leaves an open, complete tube.
  const TopoDS_Shape inner = FuseAll({
      MakeLeg(gp_Pnt(-kPad, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0), spec.inner_radius, spec.leg_length + kPad),
      MakeBend(spec, spec.inner_radius),
      MakeLeg(arc_end, gp_Dir(0.0, 1.0, 0.0), spec.inner_radius, spec.leg_length + kPad),
  });

  BRepAlgoAPI_Cut cut(outer, inner);
  cut.Build();
  if (!cut.IsDone()) {
    throw std::runtime_error("failed to cut the pipe bore");
  }
  return cut.Shape();
}
