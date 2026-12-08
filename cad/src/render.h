#pragma once

#include "centerline.h"

#include <TopoDS_Shape.hxx>

#include <string>
#include <vector>

// Open a PCL window with the pipe mesh and its centerline.
// When screenshot is not empty, render off-screen and write that PNG instead.
void ShowPipeAndAxis(const TopoDS_Shape& shape,
                     const std::vector<PipeCenterline>& pipes,
                     const std::string& screenshot = {});
