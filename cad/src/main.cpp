#include "centerline.h"
#include "elbow_pipe.h"
#include "render.h"
#include "step_io.h"

#include <iostream>
#include <string>

namespace {

void Usage() {
  std::cerr << "用法: pipe_axis [--make model.step] [model.step] [--render out.png]\n"
            << "  用 OpenCASCADE 从完整弯管 STEP 中提取中轴线。\n"
            << "  --make 生成一根截面为完整圆周、路径含 90 度弯头的圆管。\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string make_path;
  std::string step_path;
  std::string render_path;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    auto need_value = [&](const char* name) {
      if (index + 1 >= argc) {
        throw std::runtime_error(std::string(name) + " 缺少路径");
      }
      return std::string(argv[++index]);
    };
    try {
      if (argument == "--make") {
        make_path = need_value("--make");
      } else if (argument == "--render") {
        render_path = need_value("--render");
      } else if (argument == "--help" || argument == "-h") {
        Usage();
        return 0;
      } else if (!argument.empty() && argument[0] == '-') {
        Usage();
        return 2;
      } else {
        step_path = argument;
      }
    } catch (const std::exception& error) {
      std::cerr << error.what() << "\n";
      Usage();
      return 2;
    }
  }

  try {
    SilenceOcctMessages();
    if (!make_path.empty()) {
      WriteStep(MakeSampleElbow(), make_path);
      if (step_path.empty()) {
        step_path = make_path;
      }
      std::cout << "已写入 " << make_path << "\n";
    }
    if (step_path.empty()) {
      Usage();
      return 2;
    }

    const TopoDS_Shape shape = ReadStep(step_path);
    CenterlineReport report = AnalyzeShape(shape);
    const auto unit = ReadLengthUnit(step_path);
    report.path = step_path;
    report.unit = unit.first;
    std::cout << FormatReport(report);
    if (!render_path.empty()) {
      RenderCenterline(shape, report.pipes, render_path);
      std::cout << "已写入 " << render_path << "\n";
    }
    return report.pipes.empty() ? 2 : 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
}
