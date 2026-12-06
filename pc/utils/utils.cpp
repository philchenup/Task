#include "utils.h"

#include <fstream>
#include <stdexcept>

namespace utils {

namespace {

const char* frameName(PointFrame frame)
{
    return frame == PointFrame::Joint ? "joint" : "pose";
}

const char* typeName(WeldSeamType type)
{
    switch (type) {
    case WeldSeamType::Circle:
        return "circle";
    case WeldSeamType::Curve:
        return "curve";
    case WeldSeamType::Line:
        return "line";
    }
    return "line";
}

bool readFrame(const json& j, PointFrame& frame)
{
    const std::string text = j.get<std::string>();
    if (text == "pose") {
        frame = PointFrame::Pose;
        return true;
    }
    if (text == "joint") {
        frame = PointFrame::Joint;
        return true;
    }
    return false;
}

bool readType(const json& j, WeldSeamType& type)
{
    const std::string text = j.get<std::string>();
    if (text == "line") {
        type = WeldSeamType::Line;
        return true;
    }
    if (text == "circle") {
        type = WeldSeamType::Circle;
        return true;
    }
    if (text == "curve") {
        type = WeldSeamType::Curve;
        return true;
    }
    return false;
}

std::string seamTitle(const WeldSeamRecord& seam, size_t index)
{
    if (!seam.name.empty())
        return seam.name;
    return "焊缝" + std::to_string(index + 1);
}

bool posePoint(const RobotPoint& point, const std::string& where, std::string& error)
{
    if (!point.valid) {
        error = where + "未记录";
        return false;
    }
    if (point.frame != PointFrame::Pose) {
        error = where + "必须是位姿";
        return false;
    }
    return true;
}

bool anyPoint(const RobotPoint& point, const std::string& where, std::string& error)
{
    if (!point.valid) {
        error = where + "未记录";
        return false;
    }
    if (point.frame != PointFrame::Pose && point.frame != PointFrame::Joint) {
        error = where + "点位类型无效";
        return false;
    }
    return true;
}

bool checkList(const std::vector<RobotPoint>& points,
    const std::string& where,
    bool poseOnly,
    std::string& error)
{
    for (size_t i = 0; i < points.size(); ++i) {
        const std::string item = where + std::to_string(i + 1);
        const bool ok = poseOnly
            ? posePoint(points[i], item, error)
            : anyPoint(points[i], item, error);
        if (!ok)
            return false;
    }
    return true;
}

bool checkSeam(const WeldSeamRecord& seam, size_t index, std::string& error)
{
    const std::string title = seamTitle(seam, index);
    if (!checkList(seam.approach, title + "：开始途径点", false, error))
        return false;
    if (!posePoint(seam.start, title + "：焊接起点", error))
        return false;
    if (!posePoint(seam.end, title + "：焊接终点", error))
        return false;

    if (seam.type == WeldSeamType::Line) {
        if (!seam.middle.empty()) {
            error = title + "是直线焊缝，不能包含中间点";
            return false;
        }
        return true;
    }

    if (seam.type == WeldSeamType::Circle) {
        if (seam.middle.size() != 1) {
            error = title + "是圆形焊缝，需要一个中间点位姿";
            return false;
        }
        return posePoint(seam.middle.front(), title + "：中间点", error);
    }

    if (seam.type == WeldSeamType::Curve)
        return checkList(seam.middle, title + "中间点", true, error);

    error = title + "焊缝类型无效";
    return false;
}

}

void from_json(const json& j, PointFrame& frame)
{
    if (!readFrame(j, frame))
        throw std::runtime_error("未知点位类型");
}

void to_json(json& j, const PointFrame& frame)
{
    j = frameName(frame);
}

void from_json(const json& j, WeldSeamType& type)
{
    if (!readType(j, type))
        throw std::runtime_error("未知焊缝类型");
}

void to_json(json& j, const WeldSeamType& type)
{
    j = typeName(type);
}

void from_json(const json& j, RobotPoint& point)
{
    j.at("frame").get_to(point.frame);
    j.at("value").get_to(point.value);
    if (j.contains("ext"))
        j.at("ext").get_to(point.ext);
    else
        point.ext = {};
    point.valid = j.value("valid", true);
}

void to_json(json& j, const RobotPoint& point)
{
    j = json{
        {"frame", point.frame},
        {"value", point.value},
        {"ext", point.ext},
        {"valid", point.valid}
    };
}

void from_json(const json& j, WeldSeamRecord& seam)
{
    j.at("name").get_to(seam.name);
    j.at("type").get_to(seam.type);
    j.at("approach").get_to(seam.approach);
    j.at("start").get_to(seam.start);
    j.at("middle").get_to(seam.middle);
    j.at("end").get_to(seam.end);
    j.at("depart").get_to(seam.depart);
}

void to_json(json& j, const WeldSeamRecord& seam)
{
    j = json{
        {"name", seam.name},
        {"type", seam.type},
        {"approach", seam.approach},
        {"start", seam.start},
        {"middle", seam.middle},
        {"end", seam.end},
        {"depart", seam.depart}
    };
}

void from_json(const json& j, WeldTemplate& data)
{
    j.at("name").get_to(data.name);
    j.at("seams").get_to(data.seams);
}

void to_json(json& j, const WeldTemplate& data)
{
    j = json{
        {"name", data.name},
        {"seams", data.seams}
    };
}

bool checkWeldTemplate(const WeldTemplate& data, std::string& error)
{
    for (size_t i = 0; i < data.seams.size(); ++i) {
        if (!checkSeam(data.seams[i], i, error))
            return false;
    }
    error.clear();
    return true;
}

bool loadWeldTemplate(const std::string& path, WeldTemplate& data, std::string& error)
{
    std::ifstream file(path.c_str());
    if (!file.is_open()) {
        error = "无法打开文件";
        return false;
    }

    try {
        json tree;
        file >> tree;
        data = tree.get<WeldTemplate>();
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }

    error.clear();
    return true;
}

bool saveWeldTemplate(const std::string& path, const WeldTemplate& data, std::string& error)
{
    if (!checkWeldTemplate(data, error))
        return false;

    std::ofstream file(path.c_str());
    if (!file.is_open()) {
        error = "无法打开文件";
        return false;
    }

    file << json(data).dump(4);
    if (!file.good()) {
        error = "写入文件失败";
        return false;
    }
    error.clear();
    return true;
}

}
