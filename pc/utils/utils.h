#pragma once

#include "vtk_nlohmannjson.h"
#include VTK_NLOHMANN_JSON(json.hpp)

#include <array>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace utils {

// 批量焊接模板的点位。与 VisionConfig 分开，不包含相机和视觉字段。
// value：关节为 A1..A6，位姿为 X Y Z A B C。ext 为外部轴 E1 E2 E3。

enum class PointFrame {
    Pose = 0,
    Joint = 1
};

enum class WeldSeamType {
    Line = 0,
    Circle = 1,
    Curve = 2
};

struct RobotPoint {
    PointFrame frame = PointFrame::Pose;
    std::array<double, 6> value{};
    std::array<double, 3> ext{};
    bool valid = false;
};

// 一条焊缝：开始途径点、焊接起点、中间点、终点、结束途径点。
// 直线只使用首尾位姿。圆形使用起点、一个中间点、终点，且都是位姿。
// 曲线使用首尾位姿，中间点可有可无，有则也是位姿。
struct WeldSeamRecord {
    std::string name;
    WeldSeamType type = WeldSeamType::Line;
    std::vector<RobotPoint> approach;
    RobotPoint start;
    std::vector<RobotPoint> middle;
    RobotPoint end;
    std::vector<RobotPoint> depart;
};

struct WeldTemplate {
    std::string name;
    std::vector<WeldSeamRecord> seams;
};

void from_json(const json& j, PointFrame& frame);
void to_json(json& j, const PointFrame& frame);

void from_json(const json& j, WeldSeamType& type);
void to_json(json& j, const WeldSeamType& type);

void from_json(const json& j, RobotPoint& point);
void to_json(json& j, const RobotPoint& point);

void from_json(const json& j, WeldSeamRecord& seam);
void to_json(json& j, const WeldSeamRecord& seam);

void from_json(const json& j, WeldTemplate& data);
void to_json(json& j, const WeldTemplate& data);

// 几何不完整时返回 false，error 为原因。不修改 data。
bool checkWeldTemplate(const WeldTemplate& data, std::string& error);

bool loadWeldTemplate(const std::string& path, WeldTemplate& data, std::string& error);
bool saveWeldTemplate(const std::string& path, const WeldTemplate& data, std::string& error);

}
