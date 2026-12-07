#include "render.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <png.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace {

struct MeshPoint {
  Vec3 position;
  Vec3 normal;
};

struct Camera {
  Vec3 target;
  Vec3 forward;
  Vec3 right;
  Vec3 up;
};

Camera MakeCamera(Vec3 target) {
  const Vec3 eye_offset = Vec3{0.42, -0.55, 1.05}.Unit();
  const Vec3 forward = (-eye_offset).Unit();
  const Vec3 right = forward.Cross(Vec3{0.0, 0.0, 1.0}).Unit();
  const Vec3 up = right.Cross(forward);
  return Camera{target, forward, right, up};
}

struct Projected {
  double x = 0.0;
  double y = 0.0;
  double depth = 0.0;
};

Projected Project(const Camera& camera, Vec3 point) {
  const Vec3 offset = point - camera.target;
  return {offset.Dot(camera.right), offset.Dot(camera.up), offset.Dot(camera.forward)};
}

void WritePng(const std::string& path, const std::vector<unsigned char>& rgb, int width, int height) {
  FILE* file = std::fopen(path.c_str(), "wb");
  if (file == nullptr) {
    throw std::runtime_error("cannot write " + path);
  }
  png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  png_infop info = png_create_info_struct(png);
  if (png == nullptr || info == nullptr || setjmp(png_jmpbuf(png))) {
    std::fclose(file);
    throw std::runtime_error("png write failed: " + path);
  }
  png_init_io(png, file);
  png_set_IHDR(png, info, width, height, 8, PNG_COLOR_TYPE_RGB, PNG_INTERLACE_NONE,
               PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_write_info(png, info);
  std::vector<png_bytep> rows(static_cast<std::size_t>(height));
  for (int y = 0; y < height; ++y) {
    rows[static_cast<std::size_t>(y)] =
        const_cast<png_bytep>(&rgb[static_cast<std::size_t>(y * width * 3)]);
  }
  png_write_image(png, rows.data());
  png_write_end(png, nullptr);
  png_destroy_write_struct(&png, &info);
  std::fclose(file);
}

void Stamp(std::vector<unsigned char>& rgb, int width, int height, int x, int y, unsigned char r,
           unsigned char g, unsigned char b) {
  if (x < 0 || y < 0 || x >= width || y >= height) {
    return;
  }
  const std::size_t index = static_cast<std::size_t>((y * width + x) * 3);
  rgb[index] = r;
  rgb[index + 1] = g;
  rgb[index + 2] = b;
}

void FillDisk(std::vector<unsigned char>& rgb, int width, int height, double cx, double cy, double radius,
              unsigned char r, unsigned char g, unsigned char b) {
  const int x0 = static_cast<int>(std::floor(cx - radius));
  const int x1 = static_cast<int>(std::ceil(cx + radius));
  const int y0 = static_cast<int>(std::floor(cy - radius));
  const int y1 = static_cast<int>(std::ceil(cy + radius));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const double dx = x + 0.5 - cx;
      const double dy = y + 0.5 - cy;
      if (dx * dx + dy * dy <= radius * radius) {
        Stamp(rgb, width, height, x, y, r, g, b);
      }
    }
  }
}

void DrawThickLine(std::vector<unsigned char>& rgb, int width, int height, double x0, double y0, double x1,
                   double y1, double radius, unsigned char r, unsigned char g, unsigned char b) {
  const double length = std::hypot(x1 - x0, y1 - y0);
  const int steps = std::max(1, static_cast<int>(length));
  for (int step = 0; step <= steps; ++step) {
    const double t = static_cast<double>(step) / steps;
    FillDisk(rgb, width, height, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, radius, r, g, b);
  }
}

std::vector<Vec3> SampleSegment(const CenterSegment& segment) {
  std::vector<Vec3> points;
  if (segment.kind == SegmentKind::Line) {
    points.push_back(segment.start);
    points.push_back(segment.end);
    return points;
  }
  const int count = std::max(8, static_cast<int>(segment.angle / (2.0 * 3.14159265358979323846) * 128.0));
  const Vec3 radial = segment.start - segment.center;
  for (int step = 0; step <= count; ++step) {
    const double angle = segment.angle * static_cast<double>(step) / count;
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    const Vec3 rotated = radial * cosine + segment.normal.Cross(radial) * sine;
    points.push_back(segment.center + rotated);
  }
  return points;
}

}  // namespace

void RenderCenterline(const TopoDS_Shape& shape, const std::vector<PipeCenterline>& pipes,
                      const std::string& png_path) {
  BRepMesh_IncrementalMesh mesh(shape, 0.8);
  mesh.Perform();

  struct Triangle {
    Vec3 a;
    Vec3 b;
    Vec3 c;
    Vec3 normal;
  };
  std::vector<Triangle> triangles;
  std::vector<Vec3> cloud;

  for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
    const TopoDS_Face face = TopoDS::Face(explorer.Current());
    TopLoc_Location location;
    const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
    if (triangulation.IsNull()) {
      continue;
    }
    const gp_Trsf transform = location.Transformation();
    std::vector<Vec3> nodes(triangulation->NbNodes() + 1);
    for (int index = 1; index <= triangulation->NbNodes(); ++index) {
      const gp_Pnt point = triangulation->Node(index).Transformed(transform);
      nodes[static_cast<std::size_t>(index)] = {point.X(), point.Y(), point.Z()};
      cloud.push_back(nodes[static_cast<std::size_t>(index)]);
    }
    for (int index = 1; index <= triangulation->NbTriangles(); ++index) {
      int n1 = 0;
      int n2 = 0;
      int n3 = 0;
      triangulation->Triangle(index).Get(n1, n2, n3);
      if (face.Orientation() == TopAbs_REVERSED) {
        std::swap(n2, n3);
      }
      const Vec3 a = nodes[static_cast<std::size_t>(n1)];
      const Vec3 b = nodes[static_cast<std::size_t>(n2)];
      const Vec3 c = nodes[static_cast<std::size_t>(n3)];
      Vec3 normal = (b - a).Cross(c - a);
      if (normal.Norm() < 1e-12) {
        continue;
      }
      triangles.push_back(Triangle{a, b, c, normal.Unit()});
    }
  }
  if (cloud.empty()) {
    throw std::runtime_error("the pipe produced an empty mesh");
  }

  Vec3 low = cloud.front();
  Vec3 high = cloud.front();
  for (Vec3 point : cloud) {
    low.x = std::min(low.x, point.x);
    low.y = std::min(low.y, point.y);
    low.z = std::min(low.z, point.z);
    high.x = std::max(high.x, point.x);
    high.y = std::max(high.y, point.y);
    high.z = std::max(high.z, point.z);
  }
  const Camera camera = MakeCamera((low + high) * 0.5);

  std::vector<Projected> projected;
  projected.reserve(cloud.size());
  for (Vec3 point : cloud) {
    projected.push_back(Project(camera, point));
  }
  double min_x = projected.front().x;
  double max_x = projected.front().x;
  double min_y = projected.front().y;
  double max_y = projected.front().y;
  for (const Projected& item : projected) {
    min_x = std::min(min_x, item.x);
    max_x = std::max(max_x, item.x);
    min_y = std::min(min_y, item.y);
    max_y = std::max(max_y, item.y);
  }

  const int width = 1400;
  const int height = 780;
  const double margin = 70.0;
  const double scale = std::min((width - 2.0 * margin) / std::max(max_x - min_x, 1e-6),
                                (height - 2.0 * margin) / std::max(max_y - min_y, 1e-6));
  const double origin_x = margin - min_x * scale +
                          ((width - 2.0 * margin) - (max_x - min_x) * scale) * 0.5;
  const double origin_y = margin + max_y * scale +
                          ((height - 2.0 * margin) - (max_y - min_y) * scale) * 0.5;

  auto to_screen = [&](const Projected& item) {
    return std::pair<double, double>{origin_x + item.x * scale, origin_y - item.y * scale};
  };

  std::vector<unsigned char> rgb(static_cast<std::size_t>(width * height * 3), 255);
  std::vector<float> depth(static_cast<std::size_t>(width * height), 1.0e30f);
  const Vec3 light = -camera.forward;

  for (const Triangle& triangle : triangles) {
    const Projected pa = Project(camera, triangle.a);
    const Projected pb = Project(camera, triangle.b);
    const Projected pc = Project(camera, triangle.c);
    const auto [ax, ay] = to_screen(pa);
    const auto [bx, by] = to_screen(pb);
    const auto [cx, cy] = to_screen(pc);
    const int x0 = std::max(0, static_cast<int>(std::floor(std::min({ax, bx, cx}))));
    const int y0 = std::max(0, static_cast<int>(std::floor(std::min({ay, by, cy}))));
    const int x1 = std::min(width - 1, static_cast<int>(std::ceil(std::max({ax, bx, cx}))));
    const int y1 = std::min(height - 1, static_cast<int>(std::ceil(std::max({ay, by, cy}))));
    const double area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (std::abs(area) < 1e-8) {
      continue;
    }
    const double shade = 0.28 + 0.72 * std::abs(triangle.normal.Dot(light));
    const auto shade_channel = [&](double base) {
      return static_cast<unsigned char>(std::clamp(base * shade, 0.0, 255.0));
    };

    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double px = x + 0.5;
        const double py = y + 0.5;
        const double w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / area;
        const double w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / area;
        const double w2 = 1.0 - w0 - w1;
        if (w0 < 0.0 || w1 < 0.0 || w2 < 0.0) {
          continue;
        }
        const float z = static_cast<float>(w0 * pa.depth + w1 * pb.depth + w2 * pc.depth);
        float& slot = depth[static_cast<std::size_t>(y * width + x)];
        if (z >= slot) {
          continue;
        }
        slot = z;
        const std::size_t pixel = static_cast<std::size_t>((y * width + x) * 3);
        rgb[pixel] = shade_channel(198.0);
        rgb[pixel + 1] = shade_channel(204.0);
        rgb[pixel + 2] = shade_channel(210.0);
      }
    }
  }

  for (const PipeCenterline& pipe : pipes) {
    std::vector<Vec3> polyline;
    for (const CenterSegment& segment : pipe.segments) {
      const std::vector<Vec3> samples = SampleSegment(segment);
      if (!polyline.empty() && !samples.empty()) {
        polyline.insert(polyline.end(), samples.begin() + 1, samples.end());
      } else {
        polyline.insert(polyline.end(), samples.begin(), samples.end());
      }
    }
    for (std::size_t index = 1; index < polyline.size(); ++index) {
      const auto [x0, y0] = to_screen(Project(camera, polyline[index - 1]));
      const auto [x1, y1] = to_screen(Project(camera, polyline[index]));
      DrawThickLine(rgb, width, height, x0, y0, x1, y1, 5.5, 255, 255, 255);
      DrawThickLine(rgb, width, height, x0, y0, x1, y1, 2.6, 198, 32, 32);
    }
    if (!polyline.empty()) {
      const auto [sx, sy] = to_screen(Project(camera, polyline.front()));
      const auto [ex, ey] = to_screen(Project(camera, polyline.back()));
      FillDisk(rgb, width, height, sx, sy, 6.5, 198, 32, 32);
      FillDisk(rgb, width, height, ex, ey, 6.5, 198, 32, 32);
    }
  }

  WritePng(png_path, rgb, width, height);
}
