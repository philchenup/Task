#include "centerline.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Standard_Version.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopAbs_State.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pnt.hxx>
#include <gp_Torus.hxx>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

Vec3 FromPnt(const gp_Pnt& point) { return {point.X(), point.Y(), point.Z()}; }

Vec3 FromDir(const gp_Dir& direction) { return {direction.X(), direction.Y(), direction.Z()}; }

bool Parallel(Vec3 a, Vec3 b, double angle_tol) {
  return std::abs(a.Unit().Dot(b.Unit())) >= std::cos(angle_tol);
}

std::vector<double> UniqueSorted(std::vector<double> values, double tolerance) {
  std::sort(values.begin(), values.end());
  std::vector<double> unique;
  for (double value : values) {
    if (unique.empty() || std::abs(value - unique.back()) > tolerance) {
      unique.push_back(value);
    }
  }
  return unique;
}

struct Sample {
  Vec3 point;
};

std::vector<Sample> EdgeSamples(const TopoDS_Face& face, int count) {
  std::vector<Sample> samples;
  for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next()) {
    const BRepAdaptor_Curve curve(TopoDS::Edge(explorer.Current()));
    const double first = curve.FirstParameter();
    const double last = curve.LastParameter();
    for (int step = 0; step <= count; ++step) {
      const double parameter = first + (last - first) * static_cast<double>(step) / count;
      samples.push_back(Sample{FromPnt(curve.Value(parameter))});
    }
  }
  return samples;
}

struct CylinderGroup {
  Vec3 origin;
  Vec3 direction;
  std::vector<double> radii;
  std::vector<TopoDS_Face> faces;
  double minor_span = 0.0;
};

struct TorusGroup {
  Vec3 center;
  Vec3 normal;
  double major = 0.0;
  std::vector<double> minor_radii;
  std::vector<TopoDS_Face> faces;
  double minor_span = 0.0;
};

// Smallest arc, measured CCW from start, that covers every angle.
struct ArcSpan {
  double start = 0.0;
  double sweep = 0.0;
};

double WrapTwoPi(double angle) {
  angle = std::fmod(angle, kTwoPi);
  if (angle < 0.0) {
    angle += kTwoPi;
  }
  return angle;
}

ArcSpan CoveringArc(std::vector<double> angles) {
  if (angles.empty()) {
    return {};
  }
  for (double& angle : angles) {
    angle = WrapTwoPi(angle);
  }
  std::sort(angles.begin(), angles.end());
  angles.erase(std::unique(angles.begin(), angles.end(), [](double a, double b) {
                 return std::abs(a - b) < 1e-8;
               }),
               angles.end());
  if (angles.size() == 1) {
    return {angles.front(), 0.0};
  }

  double largest_gap = 0.0;
  std::size_t after_gap = 0;
  for (std::size_t index = 0; index < angles.size(); ++index) {
    const double next = (index + 1 == angles.size()) ? angles.front() + kTwoPi : angles[index + 1];
    const double gap = next - angles[index];
    if (gap > largest_gap) {
      largest_gap = gap;
      after_gap = (index + 1) % angles.size();
    }
  }
  return {angles[after_gap], kTwoPi - largest_gap};
}

Vec3 OnCircle(Vec3 center, Vec3 x_axis, Vec3 y_axis, double radius, double angle) {
  return center + radius * (std::cos(angle) * x_axis + std::sin(angle) * y_axis);
}

void AddCylinder(std::vector<CylinderGroup>& groups, const TopoDS_Face& face, const gp_Cylinder& cylinder,
                 double angle_tol, double linear_tol) {
  const Vec3 origin = FromPnt(cylinder.Location());
  const Vec3 direction = Canonical(FromDir(cylinder.Axis().Direction()));
  const double radius = cylinder.Radius();
  const BRepAdaptor_Surface surface(face);
  const double u_span = std::abs(surface.LastUParameter() - surface.FirstUParameter());

  for (CylinderGroup& group : groups) {
    if (Parallel(group.direction, direction, angle_tol) &&
        PointLineDistance(origin, group.origin, group.direction) <= linear_tol) {
      group.radii.push_back(radius);
      group.faces.push_back(face);
      group.minor_span = std::max(group.minor_span, u_span);
      return;
    }
  }
  groups.push_back(CylinderGroup{origin, direction, {radius}, {face}, u_span});
}

void AddTorus(std::vector<TorusGroup>& groups, const TopoDS_Face& face, const gp_Torus& torus,
              double angle_tol, double linear_tol) {
  const Vec3 center = FromPnt(torus.Location());
  const Vec3 normal = Canonical(FromDir(torus.Axis().Direction()));
  const double major = torus.MajorRadius();
  const double minor = torus.MinorRadius();
  const BRepAdaptor_Surface surface(face);
  const double v_span = std::abs(surface.LastVParameter() - surface.FirstVParameter());

  for (TorusGroup& group : groups) {
    if (Distance(group.center, center) <= linear_tol && Parallel(group.normal, normal, angle_tol) &&
        std::abs(group.major - major) <= linear_tol) {
      group.minor_radii.push_back(minor);
      group.faces.push_back(face);
      group.minor_span = std::max(group.minor_span, v_span);
      return;
    }
  }
  groups.push_back(TorusGroup{center, normal, major, {minor}, {face}, v_span});
}

CenterSegment SegmentFromCylinder(const CylinderGroup& group) {
  double low = 0.0;
  double high = 0.0;
  bool any = false;
  for (const TopoDS_Face& face : group.faces) {
    for (const Sample& sample : EdgeSamples(face, 8)) {
      const double parameter = (sample.point - group.origin).Dot(group.direction);
      if (!any) {
        low = high = parameter;
        any = true;
      } else {
        low = std::min(low, parameter);
        high = std::max(high, parameter);
      }
    }
  }
  CenterSegment segment;
  segment.kind = SegmentKind::Line;
  segment.start = group.origin + group.direction * low;
  segment.end = group.origin + group.direction * high;
  segment.length = high - low;
  return segment;
}

CenterSegment SegmentFromTorus(const TorusGroup& group) {
  Vec3 reference = std::abs(group.normal.z) < 0.9 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  const Vec3 x_axis = group.normal.Cross(reference).Unit();
  const Vec3 y_axis = group.normal.Cross(x_axis);
  std::vector<double> angles;
  for (const TopoDS_Face& face : group.faces) {
    for (const Sample& sample : EdgeSamples(face, 12)) {
      const Vec3 offset = sample.point - group.center;
      angles.push_back(std::atan2(offset.Dot(y_axis), offset.Dot(x_axis)));
    }
  }
  const ArcSpan span = CoveringArc(angles);
  CenterSegment segment;
  segment.kind = SegmentKind::Arc;
  segment.center = group.center;
  segment.normal = group.normal;
  segment.radius = group.major;
  segment.angle = span.sweep;
  segment.start = OnCircle(group.center, x_axis, y_axis, group.major, span.start);
  segment.end = OnCircle(group.center, x_axis, y_axis, group.major, span.start + span.sweep);
  segment.length = group.major * span.sweep;
  // Orient the normal so a positive rotation carries start onto end.
  const Vec3 radial = segment.start - segment.center;
  const Vec3 rotated = radial * std::cos(span.sweep) + group.normal.Cross(radial) * std::sin(span.sweep);
  if ((segment.center + rotated - segment.end).Norm() > 1e-4) {
    segment.normal = -segment.normal;
  }
  return segment;
}

void Reverse(CenterSegment& segment) {
  std::swap(segment.start, segment.end);
  if (segment.kind == SegmentKind::Arc) {
    segment.normal = -segment.normal;
  }
}

std::vector<PipeCenterline> Chain(std::vector<CenterSegment> segments, double linear_tol,
                                  const std::vector<double>& radii, bool complete_section) {
  struct Used {
    CenterSegment segment;
    bool taken = false;
  };
  std::vector<Used> pool;
  pool.reserve(segments.size());
  for (CenterSegment& segment : segments) {
    if (segment.length > linear_tol) {
      pool.push_back(Used{std::move(segment), false});
    }
  }

  auto matches = [&](Vec3 point, Vec3 other) { return Distance(point, other) <= std::max(linear_tol, 1e-3); };

  std::vector<PipeCenterline> pipes;
  for (std::size_t start_index = 0; start_index < pool.size(); ++start_index) {
    if (pool[start_index].taken) {
      continue;
    }
    pool[start_index].taken = true;
    std::vector<CenterSegment> chain{pool[start_index].segment};

    bool grew = true;
    while (grew) {
      grew = false;
      for (Used& item : pool) {
        if (item.taken) {
          continue;
        }
        if (matches(chain.back().end, item.segment.start)) {
          item.taken = true;
          chain.push_back(item.segment);
          grew = true;
        } else if (matches(chain.back().end, item.segment.end)) {
          item.taken = true;
          Reverse(item.segment);
          chain.push_back(item.segment);
          grew = true;
        } else if (matches(chain.front().start, item.segment.end)) {
          item.taken = true;
          chain.insert(chain.begin(), item.segment);
          grew = true;
        } else if (matches(chain.front().start, item.segment.start)) {
          item.taken = true;
          Reverse(item.segment);
          chain.insert(chain.begin(), item.segment);
          grew = true;
        }
      }
    }

    PipeCenterline pipe;
    pipe.segments = std::move(chain);
    pipe.start = pipe.segments.front().start;
    pipe.end = pipe.segments.back().end;
    for (const CenterSegment& segment : pipe.segments) {
      pipe.length += segment.length;
    }
    const std::vector<double> unique = UniqueSorted(radii, linear_tol);
    if (!unique.empty()) {
      pipe.inner_radius = unique.front();
      pipe.outer_radius = unique.back();
      if (unique.size() == 1) {
        pipe.inner_radius = 0.0;
        pipe.outer_radius = unique.front();
      }
    }
    pipe.complete_section = complete_section;
    pipes.push_back(std::move(pipe));
  }

  std::sort(pipes.begin(), pipes.end(), [](const PipeCenterline& a, const PipeCenterline& b) {
    return a.length > b.length;
  });
  return pipes;
}

std::string FormatPoint(Vec3 point) {
  std::ostringstream text;
  text << std::fixed << std::setprecision(6) << "(" << point.x << ", " << point.y << ", " << point.z << ")";
  return text.str();
}

}  // namespace

CenterlineReport AnalyzeShape(const TopoDS_Shape& shape, double linear_tol, double angle_tol) {
  std::vector<CylinderGroup> cylinders;
  std::vector<TorusGroup> tori;
  int cylinder_faces = 0;
  int torus_faces = 0;

  for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
    const TopoDS_Face face = TopoDS::Face(explorer.Current());
    const BRepAdaptor_Surface surface(face);
    if (surface.GetType() == GeomAbs_Cylinder) {
      ++cylinder_faces;
      AddCylinder(cylinders, face, surface.Cylinder(), angle_tol, linear_tol);
    } else if (surface.GetType() == GeomAbs_Torus) {
      ++torus_faces;
      AddTorus(tori, face, surface.Torus(), angle_tol, linear_tol);
    }
  }

  std::vector<CenterSegment> segments;
  std::vector<double> radii;
  double section_span = 0.0;
  for (const CylinderGroup& group : cylinders) {
    CenterSegment segment = SegmentFromCylinder(group);
    radii.insert(radii.end(), group.radii.begin(), group.radii.end());
    section_span = std::max(section_span, group.minor_span);
    segments.push_back(segment);
  }
  for (const TorusGroup& group : tori) {
    CenterSegment segment = SegmentFromTorus(group);
    radii.insert(radii.end(), group.minor_radii.begin(), group.minor_radii.end());
    section_span = std::max(section_span, group.minor_span);
    segments.push_back(segment);
  }

  CenterlineReport report;
  report.occt_version = OCC_VERSION_COMPLETE;
  report.cylinder_faces = cylinder_faces;
  report.torus_faces = torus_faces;
  const bool complete = section_span > kTwoPi - 1e-3;
  report.pipes = Chain(std::move(segments), linear_tol, radii, complete);
  return report;
}

std::string FormatReport(const CenterlineReport& report) {
  std::ostringstream text;
  text << std::fixed << std::setprecision(6);
  text << "OpenCASCADE " << report.occt_version << "\n";
  text << "文件: " << report.path << "\n";
  text << "单位: " << report.unit << "\n";
  text << "圆柱面: " << report.cylinder_faces << "  圆环面: " << report.torus_faces << "\n";
  text << "管道数: " << report.pipes.size() << "\n";
  if (report.pipes.empty()) {
    text << "没有找到圆柱或圆环面，不能确定中轴线。\n";
    return text.str();
  }

  for (std::size_t pipe_index = 0; pipe_index < report.pipes.size(); ++pipe_index) {
    const PipeCenterline& pipe = report.pipes[pipe_index];
    text << "管道 " << (pipe_index + 1) << "\n";
    text << "  截面: " << (pipe.complete_section ? "完整圆周" : "不完整") << "\n";
    text << "  路径: 非直线，共 " << pipe.segments.size() << " 段\n";
    text << "  起点: " << FormatPoint(pipe.start) << " " << report.unit << "\n";
    text << "  终点: " << FormatPoint(pipe.end) << " " << report.unit << "\n";
    text << "  总长: " << pipe.length << " " << report.unit << "\n";
    if (pipe.inner_radius > 0.0) {
      text << "  内半径: " << pipe.inner_radius << " " << report.unit << "\n";
      text << "  外半径: " << pipe.outer_radius << " " << report.unit << "\n";
      text << "  壁厚: " << (pipe.outer_radius - pipe.inner_radius) << " " << report.unit << "\n";
    } else {
      text << "  半径: " << pipe.outer_radius << " " << report.unit << "\n";
    }
    for (std::size_t index = 0; index < pipe.segments.size(); ++index) {
      const CenterSegment& segment = pipe.segments[index];
      text << "  段 " << (index + 1) << " ";
      if (segment.kind == SegmentKind::Line) {
        text << "直线  " << FormatPoint(segment.start) << " -> " << FormatPoint(segment.end)
             << "  长度 " << segment.length << "\n";
      } else {
        text << "圆弧  " << FormatPoint(segment.start) << " -> " << FormatPoint(segment.end)
             << "  圆心 " << FormatPoint(segment.center) << "  半径 " << segment.radius
             << "  角度 " << (segment.angle * 180.0 / kPi) << " deg  长度 " << segment.length << "\n";
      }
    }
  }
  return text.str();
}

bool PointInSolid(const TopoDS_Shape& shape, Vec3 point, double tolerance) {
  BRepClass3d_SolidClassifier classifier(shape);
  classifier.Perform(gp_Pnt(point.x, point.y, point.z), tolerance);
  return classifier.State() == TopAbs_IN;
}
