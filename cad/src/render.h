#pragma once

#include "centerline.h"

#include <TopoDS_Shape.hxx>

#include <string>
#include <vector>

void RenderCenterline(const TopoDS_Shape& shape,
                      const std::vector<PipeCenterline>& pipes,
                      const std::string& png_path);
