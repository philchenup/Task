#include "step_io.h"

#include <IFSelect_ReturnStatus.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_PrinterOStream.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>

#include <fstream>
#include <regex>
#include <stdexcept>

void SilenceOcctMessages() {
  Message::DefaultMessenger()->RemovePrinters(STANDARD_TYPE(Message_PrinterOStream));
}

void WriteStep(const TopoDS_Shape& shape, const std::string& path) {
  Interface_Static::SetCVal("write.step.unit", "MM");
  STEPControl_Writer writer;
  if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) {
    throw std::runtime_error("STEP transfer failed: " + path);
  }
  if (writer.Write(path.c_str()) != IFSelect_RetDone) {
    throw std::runtime_error("STEP write failed: " + path);
  }
}

TopoDS_Shape ReadStep(const std::string& path) {
  STEPControl_Reader reader;
  if (reader.ReadFile(path.c_str()) != IFSelect_RetDone) {
    throw std::runtime_error("STEP read failed: " + path);
  }
  reader.TransferRoots();
  return reader.OneShape();
}

std::pair<std::string, double> ReadLengthUnit(const std::string& path) {
  std::ifstream input(path);
  if (!input) {
    return {"unknown", 1.0};
  }
  std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  std::smatch match;
  const std::regex pattern(R"(SI_UNIT\(\s*(\.\w+\.)?\s*,\s*\.METRE\.\s*\))");
  if (!std::regex_search(text, match, pattern)) {
    return {"unknown", 1.0};
  }
  const std::string prefix = match[1].matched ? match[1].str() : "";
  if (prefix.empty()) {
    return {"m", 1000.0};
  }
  if (prefix == ".MILLI.") {
    return {"mm", 1.0};
  }
  if (prefix == ".CENTI.") {
    return {"cm", 10.0};
  }
  if (prefix == ".MICRO.") {
    return {"um", 0.001};
  }
  return {prefix, 1.0};
}
