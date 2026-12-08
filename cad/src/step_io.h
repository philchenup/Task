#pragma once

#include <TopoDS_Shape.hxx>

#include <string>
#include <utility>

void WriteStep(const TopoDS_Shape& shape, const std::string& path);
TopoDS_Shape ReadStep(const std::string& path);

// Unit name and millimeters per file unit. Unknown files report ("unknown", 1).
std::pair<std::string, double> ReadLengthUnit(const std::string& path);

void SilenceOcctMessages();
