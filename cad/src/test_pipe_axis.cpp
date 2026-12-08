#include "centerline.h"
#include "discrete_point.h"
#include "elbow_pipe.h"
#include "step_io.h"

#include <gp_Pnt.hxx>

#include <Standard_Version.hxx>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

namespace {

int g_failures = 0;

void Check(bool condition, const char* text, int line) {
  if (!condition) {
    std::cerr << "FAIL " << line << ": " << text << "\n";
    ++g_failures;
  }
}

#define CHECK(cond) Check((cond), #cond, __LINE__)

bool Near(Vec3 point, Vec3 expected, double tolerance) { return Distance(point, expected) <= tolerance; }

bool EndpointsNear(Vec3 start, Vec3 end, Vec3 expected_start, Vec3 expected_end, double tolerance) {
  return (Near(start, expected_start, tolerance) && Near(end, expected_end, tolerance)) ||
         (Near(start, expected_end, tolerance) && Near(end, expected_start, tolerance));
}

}  // namespace

int main() {
  SilenceOcctMessages();
  const ElbowSpec spec = SampleElbow();
  constexpr double kPi = 3.14159265358979323846;
  const double expected_length = 2.0 * spec.leg_length + spec.bend_radius * (kPi / 2.0);
  const Vec3 expected_start{0.0, 0.0, 0.0};
  const Vec3 expected_corner{spec.leg_length, 0.0, 0.0};
  const Vec3 expected_arc_end{spec.leg_length + spec.bend_radius, spec.bend_radius, 0.0};
  const Vec3 expected_end{spec.leg_length + spec.bend_radius, spec.bend_radius + spec.leg_length, 0.0};

  std::cout << "OpenCASCADE " << OCC_VERSION_COMPLETE << "\n";
  CHECK(OCC_VERSION_MAJOR == 7);
  CHECK(OCC_VERSION_MINOR == 9);
  CHECK(OCC_VERSION_MAINTENANCE == 3);
  CHECK(std::string(OCC_VERSION_COMPLETE) == "7.9.3");

  const std::filesystem::path directory = std::filesystem::temp_directory_path() / "pipe-axis-test";
  std::filesystem::create_directories(directory);
  const std::string step = (directory / "elbow.step").string();
  const TopoDS_Shape built = MakeSampleElbow();
  WriteStep(built, step);

  const auto unit = ReadLengthUnit(step);
  CHECK(unit.first == "mm");

  const TopoDS_Shape loaded = ReadStep(step);
  const CenterlineReport report = AnalyzeShape(loaded);
  std::cout << FormatReport(report);
  CHECK(report.cylinder_faces >= 2);
  CHECK(report.torus_faces >= 2);
  CHECK(report.pipes.size() == 1);
  if (report.pipes.size() != 1) {
    std::cerr << g_failures << " checks failed\n";
    return 1;
  }

  const PipeCenterline& pipe = report.pipes.front();
  CHECK(pipe.complete_section);
  CHECK(pipe.segments.size() == 3);
  CHECK(std::abs(pipe.length - expected_length) < 1e-3);
  CHECK(EndpointsNear(pipe.start, pipe.end, expected_start, expected_end, 1e-3));
  CHECK(std::abs(pipe.inner_radius - spec.inner_radius) < 1e-6);
  CHECK(std::abs(pipe.outer_radius - spec.outer_radius) < 1e-6);

  int lines = 0;
  int arcs = 0;
  for (const CenterSegment& segment : pipe.segments) {
    if (segment.kind == SegmentKind::Line) {
      ++lines;
      CHECK(std::abs(segment.length - spec.leg_length) < 1e-3);
    } else {
      ++arcs;
      CHECK(std::abs(segment.radius - spec.bend_radius) < 1e-4);
      CHECK(std::abs(segment.angle - kPi / 2.0) < 1e-3);
      CHECK(std::abs(segment.length - spec.bend_radius * (kPi / 2.0)) < 1e-3);
      CHECK(EndpointsNear(segment.start, segment.end, expected_corner, expected_arc_end, 1e-3));
    }
  }
  CHECK(lines == 2);
  CHECK(arcs == 1);

  // The centerline is the bore, so its midpoint is outside the material.
  const Vec3 bore{spec.leg_length * 0.5, 0.0, 0.0};
  const Vec3 wall{spec.leg_length * 0.5, 0.5 * (spec.inner_radius + spec.outer_radius), 0.0};
  CHECK(!PointInSolid(loaded, bore, 1e-6));
  CHECK(PointInSolid(loaded, wall, 1e-6));

  const double mid_angle = -kPi / 4.0;
  const Vec3 bend_center{spec.leg_length, spec.bend_radius, 0.0};
  const Vec3 bend_bore = bend_center + spec.bend_radius * Vec3{std::cos(mid_angle), std::sin(mid_angle), 0.0};
  const Vec3 bend_wall =
      bend_center + (spec.bend_radius + 0.5 * (spec.inner_radius + spec.outer_radius)) *
                        Vec3{std::cos(mid_angle), std::sin(mid_angle), 0.0};
  CHECK(!PointInSolid(loaded, bend_bore, 1e-6));
  CHECK(PointInSolid(loaded, bend_wall, 1e-6));

  const std::vector<gp_Pnt> frame_points = {gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(100.0, 0.0, 0.0),
                                            gp_Pnt(100.0, 100.0, 0.0)};
  const std::vector<DiscretePoint> discrete = ToDiscretePoints(frame_points);
  CHECK(discrete.size() == 3);
  const double half = std::sqrt(0.5);
  auto near_dir = [](const gp_Dir& direction, double x, double y, double z) {
    return std::abs(direction.X() - x) < 1e-9 && std::abs(direction.Y() - y) < 1e-9 &&
           std::abs(direction.Z() - z) < 1e-9;
  };
  CHECK(near_dir(discrete[0].xDir, 1.0, 0.0, 0.0));
  CHECK(near_dir(discrete[0].zDir, 0.0, half, -half));
  CHECK(near_dir(discrete[0].yDir, discrete[0].zDir.Crossed(discrete[0].xDir).X(),
                 discrete[0].zDir.Crossed(discrete[0].xDir).Y(),
                 discrete[0].zDir.Crossed(discrete[0].xDir).Z()));
  CHECK(near_dir(discrete[1].xDir, 0.0, 1.0, 0.0));
  CHECK(near_dir(discrete[1].zDir, -half, 0.0, -half));
  CHECK(near_dir(discrete[2].xDir, 0.0, 1.0, 0.0));

  if (g_failures != 0) {
    std::cerr << g_failures << " checks failed\n";
    return 1;
  }
  std::cout << "ok\n";
  return 0;
}
