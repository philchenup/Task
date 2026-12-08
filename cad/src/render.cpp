#include "discrete_point.h"
#include "render.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <gp_Pnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <pcl/PolygonMesh.h>
#include <pcl/common/common.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <vtkCamera.h>
#include <vtkObject.h>
#include <vtkPNGWriter.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>
#include <vtkWindowToImageFilter.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

gp_Pnt ToPnt(Vec3 point) { return gp_Pnt(point.x, point.y, point.z); }

pcl::PointXYZ ToPoint(const gp_Pnt& point) {
  return pcl::PointXYZ(static_cast<float>(point.X()), static_cast<float>(point.Y()), static_cast<float>(point.Z()));
}

std::vector<gp_Pnt> ToAxisPoints(const std::vector<Vec3>& polyline) {
  std::vector<gp_Pnt> points;
  points.reserve(polyline.size());
  for (const Vec3& point : polyline) {
    points.push_back(ToPnt(point));
  }
  return points;
}

std::vector<Vec3> SampleSegment(const CenterSegment& segment) {
  std::vector<Vec3> points;
  if (segment.kind == SegmentKind::Line) {
    points.push_back(segment.start);
    points.push_back(segment.end);
    return points;
  }
  const int count = std::max(16, static_cast<int>(std::round(segment.angle / (2.0 * 3.14159265358979323846) * 96.0)));
  const Vec3 radial = segment.start - segment.center;
  for (int step = 0; step <= count; ++step) {
    const double angle = segment.angle * static_cast<double>(step) / count;
    const Vec3 rotated = radial * std::cos(angle) + segment.normal.Cross(radial) * std::sin(angle);
    points.push_back(segment.center + rotated);
  }
  return points;
}

std::vector<Vec3> SamplePipe(const PipeCenterline& pipe) {
  std::vector<Vec3> polyline;
  for (const CenterSegment& segment : pipe.segments) {
    const std::vector<Vec3> samples = SampleSegment(segment);
    if (!polyline.empty() && !samples.empty()) {
      polyline.insert(polyline.end(), samples.begin() + 1, samples.end());
    } else {
      polyline.insert(polyline.end(), samples.begin(), samples.end());
    }
  }
  return polyline;
}

pcl::PolygonMesh MeshFromShape(const TopoDS_Shape& shape) {
  BRepMesh_IncrementalMesh mesher(shape, 0.8);
  mesher.Perform();

  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  std::vector<pcl::Vertices> polygons;
  for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
    const TopoDS_Face face = TopoDS::Face(explorer.Current());
    TopLoc_Location location;
    const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
    if (triangulation.IsNull() || triangulation->NbNodes() == 0) {
      continue;
    }
    const gp_Trsf transform = location.Transformation();
    const auto base = static_cast<std::uint32_t>(cloud.size());
    cloud.reserve(cloud.size() + static_cast<std::size_t>(triangulation->NbNodes()));
    for (int index = 1; index <= triangulation->NbNodes(); ++index) {
      const gp_Pnt point = triangulation->Node(index).Transformed(transform);
      pcl::PointXYZRGB sample;
      sample.x = static_cast<float>(point.X());
      sample.y = static_cast<float>(point.Y());
      sample.z = static_cast<float>(point.Z());
      sample.r = 186;
      sample.g = 192;
      sample.b = 200;
      cloud.push_back(sample);
    }
    for (int index = 1; index <= triangulation->NbTriangles(); ++index) {
      int n1 = 0;
      int n2 = 0;
      int n3 = 0;
      triangulation->Triangle(index).Get(n1, n2, n3);
      if (face.Orientation() == TopAbs_REVERSED) {
        std::swap(n2, n3);
      }
      pcl::Vertices triangle;
      triangle.vertices.push_back(base + static_cast<std::uint32_t>(n1 - 1));
      triangle.vertices.push_back(base + static_cast<std::uint32_t>(n2 - 1));
      triangle.vertices.push_back(base + static_cast<std::uint32_t>(n3 - 1));
      polygons.push_back(triangle);
    }
  }
  if (cloud.empty() || polygons.empty()) {
    throw std::runtime_error("管子网格为空，无法用 PCL 显示");
  }

  pcl::PolygonMesh mesh;
  pcl::toPCLPointCloud2(cloud, mesh.cloud);
  mesh.polygons = std::move(polygons);
  return mesh;
}

void AddModels(pcl::visualization::PCLVisualizer& viewer, const pcl::PolygonMesh& mesh,
               const std::vector<PipeCenterline>& pipes) {
  constexpr const char* kPipeId = "pipe";
  if (!viewer.addPolygonMesh(mesh, kPipeId)) {
    throw std::runtime_error("PCL 未能加入管子网格");
  }
  viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_OPACITY, 0.45, kPipeId);
  viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0.73, 0.75, 0.78, kPipeId);

  int shape_index = 0;
  for (const PipeCenterline& pipe : pipes) {
    const std::vector<Vec3> polyline = SamplePipe(pipe);
    const std::vector<gp_Pnt> axis = ToAxisPoints(polyline);
    const std::vector<DiscretePoint> discrete = ToDiscretePoints(axis);
    for (std::size_t index = 1; index < discrete.size(); ++index) {
      const std::string id = "axis-" + std::to_string(shape_index++);
      viewer.addLine(ToPoint(discrete[index - 1].position), ToPoint(discrete[index].position), 0.86, 0.12, 0.12, id);
      viewer.setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 5.0, id);
    }
    if (!discrete.empty()) {
      const double radius = std::max(2.0, pipe.outer_radius * 0.12);
      const std::string start_id = "axis-end-" + std::to_string(shape_index++);
      const std::string end_id = "axis-end-" + std::to_string(shape_index++);
      viewer.addSphere(ToPoint(discrete.front().position), radius, 0.86, 0.12, 0.12, start_id);
      viewer.addSphere(ToPoint(discrete.back().position), radius, 0.86, 0.12, 0.12, end_id);
    }
  }
}

void FramePipe(pcl::visualization::PCLVisualizer& viewer, const pcl::PolygonMesh& mesh) {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromPCLPointCloud2(mesh.cloud, cloud);
  if (cloud.empty()) {
    viewer.resetCamera();
    return;
  }
  Eigen::Vector4f minimum;
  Eigen::Vector4f maximum;
  pcl::getMinMax3D(cloud, minimum, maximum);
  Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
  for (const pcl::PointXYZ& point : cloud) {
    centroid += point.getVector3fMap();
  }
  centroid /= static_cast<float>(cloud.size());
  const float span = std::max(1.0f, (maximum - minimum).head<3>().maxCoeff());
  const Eigen::Vector3f eye = centroid + Eigen::Vector3f(0.55f, -0.85f, 0.72f).normalized() * span;
  viewer.setCameraPosition(eye.x(), eye.y(), eye.z(), centroid.x(), centroid.y(), centroid.z(), 0.0, 0.0, 1.0);
  vtkRendererCollection* renderers = viewer.getRendererCollection();
  renderers->InitTraversal();
  while (vtkRenderer* renderer = renderers->GetNextItem()) {
    vtkCamera* camera = renderer->GetActiveCamera();
    camera->ParallelProjectionOn();
    renderer->ResetCamera();
    double focal[3] = {};
    double position[3] = {};
    camera->GetFocalPoint(focal);
    camera->GetPosition(position);
    const double shift[3] = {centroid.x() - focal[0], centroid.y() - focal[1], centroid.z() - focal[2]};
    camera->SetFocalPoint(centroid.x(), centroid.y(), centroid.z());
    camera->SetPosition(position[0] + shift[0], position[1] + shift[1], position[2] + shift[2]);
    camera->SetViewUp(0.0, 0.0, 1.0);
    camera->SetParallelScale(camera->GetParallelScale() * 0.72);
    renderer->ResetCameraClippingRange();
  }
}

}  // namespace

void ShowPipeAndAxis(const TopoDS_Shape& shape, const std::vector<PipeCenterline>& pipes,
                     const std::string& screenshot) {
  vtkObject::GlobalWarningDisplayOff();
  const pcl::PolygonMesh mesh = MeshFromShape(shape);
  const bool offscreen = !screenshot.empty();

  std::unique_ptr<pcl::visualization::PCLVisualizer> viewer;
  if (offscreen) {
    vtkSmartPointer<vtkRenderer> renderer = vtkSmartPointer<vtkRenderer>::New();
    vtkSmartPointer<vtkRenderWindow> window = vtkSmartPointer<vtkRenderWindow>::New();
    window->SetOffScreenRendering(1);
    window->AddRenderer(renderer);
    window->SetSize(1400, 780);
    viewer = std::make_unique<pcl::visualization::PCLVisualizer>(renderer, window, "管道与中轴线", false);
    viewer->setSize(1400, 780);
  } else {
    viewer = std::make_unique<pcl::visualization::PCLVisualizer>("管道与中轴线", true);
  }

  viewer->setBackgroundColor(1.0, 1.0, 1.0);
  viewer->setShowFPS(false);
  AddModels(*viewer, mesh, pipes);
  FramePipe(*viewer, mesh);

  if (offscreen) {
    viewer->getRenderWindow()->Render();
    vtkSmartPointer<vtkWindowToImageFilter> image = vtkSmartPointer<vtkWindowToImageFilter>::New();
    image->SetInput(viewer->getRenderWindow());
    image->SetScale(1);
    image->SetInputBufferTypeToRGB();
    image->ReadFrontBufferOff();
    image->Update();
    vtkSmartPointer<vtkPNGWriter> writer = vtkSmartPointer<vtkPNGWriter>::New();
    writer->SetFileName(screenshot.c_str());
    writer->SetInputConnection(image->GetOutputPort());
    writer->Write();
    return;
  }
  std::cout << "PCL 窗口已打开，显示管子和中轴线。关闭窗口后程序结束。\n" << std::flush;
  // PCL 1.14 spin() only calls vtkRenderWindowInteractor::Start(). On VTK 9 that
  // call returns immediately after the Render() inside spin(), so the window
  // appears and then this function destroys the viewer. spinOnce keeps
  // dispatching events until the user closes the window.
  vtkRenderWindowInteractor* interactor = viewer->getRenderWindow()->GetInteractor();
  if (interactor == nullptr) {
    throw std::runtime_error("PCL 交互器未创建，窗口无法保持打开");
  }
  interactor->SetDone(false);
  viewer->resetStoppedFlag();
  while (!viewer->wasStopped()) {
    viewer->spinOnce(100, true);
  }
}
