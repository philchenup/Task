#pragma once

#include "vec3.h"

#include <TopoDS_Shape.hxx>

#include <string>
#include <vector>

enum class SegmentKind { Line, Arc };

struct CenterSegment {
  SegmentKind kind = SegmentKind::Line;
  Vec3 start;
  Vec3 end;
  Vec3 center;
  Vec3 normal;
  double radius = 0.0;
  double angle = 0.0;
  double length = 0.0;
};

// One connected centerline. A bent pipe is several segments, not one line.
struct PipeCenterline {
  std::vector<CenterSegment> segments;
  double length = 0.0;
  double inner_radius = 0.0;
  double outer_radius = 0.0;
  bool complete_section = false;
  Vec3 start;
  Vec3 end;
};

struct CenterlineReport {
  std::string path;
  std::string unit;
  std::string occt_version;
  int cylinder_faces = 0;
  int torus_faces = 0;
  std::vector<PipeCenterline> pipes;
};

// Group coaxial cylinders and tori, then chain them into the full centerline.
CenterlineReport AnalyzeShape(const TopoDS_Shape& shape, double linear_tol = 1e-4, double angle_tol = 1e-6);

std::string FormatReport(const CenterlineReport& report);

bool PointInSolid(const TopoDS_Shape& shape, Vec3 point, double tolerance);
