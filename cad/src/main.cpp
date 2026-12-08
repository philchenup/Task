#include "centerline.h"
#include "render.h"
#include "step_io.h"

#include <iostream>
#include <string>

namespace {

void Usage() {
  std::cerr << "用法: pipe_axis <step文件> [截图.png]\n"
            << "  直接传入 STEP 路径，用 PCL 同时显示管子和中轴线。\n"
            << "  给出截图路径时离屏保存 PNG，否则打开交互窗口。\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2) {
    const std::string argument = argv[1];
    if (argument == "--help" || argument == "-h") {
      Usage();
      return 0;
    }
  }
  if (argc < 2 || argc > 3 || argv[1][0] == '\0' || argv[1][0] == '-') {
    Usage();
    return 2;
  }

  const std::string step_path = argv[1];
  const std::string render_path = argc == 3 ? argv[2] : "";
  try {
    SilenceOcctMessages();
    const TopoDS_Shape shape = ReadStep(step_path);
    CenterlineReport report = AnalyzeShape(shape);
    const auto unit = ReadLengthUnit(step_path);
    report.path = step_path;
    report.unit = unit.first;
    std::cout << FormatReport(report);
    ShowPipeAndAxis(shape, report.pipes, render_path);
    if (!render_path.empty()) {
      std::cout << "已写入 " << render_path << "\n";
    }
    return report.pipes.empty() ? 2 : 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
}
