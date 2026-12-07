#pragma once

#include <TopoDS_Shape.hxx>

// A complete circular pipe that is not straight: two full-round legs joined
// by a 90 degree bend. The wall is a full 360 degree annulus.
struct ElbowSpec {
  double outer_radius = 25.0;
  double inner_radius = 18.0;
  double bend_radius = 80.0;
  double leg_length = 180.0;
};

ElbowSpec SampleElbow();

// Solid whose bore follows SampleElbow(). The centerline is recovered later
// from the B-rep, not returned here.
TopoDS_Shape MakeSampleElbow();
