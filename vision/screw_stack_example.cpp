/**
 * @file screw_stack_example.cpp
 * @brief 先按固定位姿把十六颗螺丝摆进盒子，再放坐标系 A，然后只绕螺杆 X 轴转动，让 Z 轴倾向 A。
 *
 * 点云单位是毫米。螺丝轴沿 X，头部在 +X，与常见的 PLY 螺丝模板一致。
 * 盒子里 Z 朝上，相机在上方，所以使用 DepthAxis::NegZ：Z 更大的螺丝压住下面的螺丝。
 * 螺丝整体不动：中心不动，螺杆方向不动。坐标系 A 出现在固定场景的盒心正上方，默认 200 mm。
 * 抓取角只绕局部 X 轴旋转，使局部 Z 在垂直于螺杆的平面里尽量朝向 A。
 * A 的高度变了，这个绕 X 的转角就变。显示先给出还没有 A 时的固定位姿，再给出绕 X 转过之后的位姿。
 * 未压住的螺丝涂成绿色，压住的螺丝涂成红色，盒子是灰色。
 *
 * 不传 PLY 时，程序生成一颗近似 M8×40 的圆柱头螺丝，写成二进制 PLY 再读回来。
 * 传入自己的螺丝 PLY 时，用该文件当模板。读入后默认把最长轴转到 X、头部转到 +X，
 * 再把包围盒中心移到原点，这样位姿表示的是螺丝中心。模板原点已经是匹配原点时，
 * 加上 --keep-origin。
 *
 *   cmake -S vision -B build -DCT_BASE_INCLUDE_DIR=<含有 base/cloud.h 的目录>
 *   cmake --build build --target screw_stack_example
 *   ./build/screw_stack_example
 *   ./build/screw_stack_example /path/to/screw.ply --show
 *   ./build/screw_stack_example --aim-height 400
 *
 * --show 打开可旋转的 VTK 窗口，直到关掉窗口。不加 --show 时仍会用 VTK 渲染，
 * 并把截图和着色 PLY 写到 screw-vis/（可用 --out 或 SCREW_VIS_DIR 修改）。
 */

#include "remove_overlapped_objects.h"

#undef slots
#undef signals
#undef emit
#undef foreach

#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/visualization/point_cloud_color_handlers.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iterator>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;

void expect(bool condition, const std::string& message)
{
    if (condition)
        return;
    std::cerr << "FAIL " << message << "\n";
    ++g_failures;
}

constexpr float kPi = 3.14159265f;

void finishCloud(ct::Cloud& cloud)
{
    cloud.width = static_cast<std::uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = true;
}

ct::PointXYZRGBN makePoint(float x, float y, float z, int r, int g, int b)
{
    ct::PointXYZRGBN point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.normal_x = 0.0f;
    point.normal_y = 0.0f;
    point.normal_z = 1.0f;
    point.curvature = 0.0f;
    point.r = static_cast<std::uint8_t>(r);
    point.g = static_cast<std::uint8_t>(g);
    point.b = static_cast<std::uint8_t>(b);
    point.a = 255;
    return point;
}

float hashUnit(int seed)
{
    std::uint32_t value = static_cast<std::uint32_t>(seed) * 747796405u + 2891336453u;
    value = (value ^ (value >> 16)) * 2246822519u;
    return static_cast<int>(value & 2047u) / 1023.0f - 1.0f;
}

void addSample(ct::Cloud& cloud, float x, float y, float z, int seed)
{
    const float noise = 0.08f;
    cloud.push_back(makePoint(x + noise * hashUnit(seed),
                              y + noise * hashUnit(seed + 17),
                              z + noise * hashUnit(seed + 29),
                              220, 190, 40));
}

void addRevolution(ct::Cloud& cloud, float x0, float x1, float step,
                   float (*radius_at)(float), int& seed)
{
    for (float x = x0; x <= x1 + 1.0e-3f; x += step) {
        const float radius = radius_at(x);
        const int count = std::max(8, static_cast<int>(std::ceil(2.0f * kPi * radius / step)));
        for (int i = 0; i < count; ++i) {
            const float theta = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(count);
            addSample(cloud, x, radius * std::cos(theta), radius * std::sin(theta), seed++);
        }
    }
}

void addDisk(ct::Cloud& cloud, float x, float r0, float r1, float step, int& seed)
{
    for (float y = -r1; y <= r1 + 1.0e-3f; y += step) {
        for (float z = -r1; z <= r1 + 1.0e-3f; z += step) {
            const float radius = std::hypot(y, z);
            if (radius + 1.0e-4f < r0 || radius > r1)
                continue;
            addSample(cloud, x, y, z, seed++);
        }
    }
}

float threadRadius(float x)
{
    constexpr float kPitch = 1.25f;
    constexpr float kMinor = 3.35f;
    constexpr float kMajor = 4.05f;
    float phase = std::fmod(x + 1000.0f, kPitch) / kPitch;
    if (phase < 0.0f)
        phase += 1.0f;
    const float triangle = phase < 0.5f ? phase * 2.0f : (1.0f - phase) * 2.0f;
    return kMinor + (kMajor - kMinor) * triangle;
}

float tipRadius(float x)
{
    constexpr float kTip0 = -38.0f;
    constexpr float kTip1 = -36.0f;
    const float t = std::clamp((x - kTip0) / (kTip1 - kTip0), 0.0f, 1.0f);
    return 0.4f + t * (threadRadius(kTip1) - 0.4f);
}

float headRadius(float /*x*/)
{
    return 6.5f;
}

ct::Cloud::Ptr makeCapScrew()
{
    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    int seed = 1;
    constexpr float kStep = 0.65f;
    addRevolution(*cloud, -38.0f, -36.0f, kStep, tipRadius, seed);
    addRevolution(*cloud, -36.0f, 0.0f, kStep, threadRadius, seed);
    addRevolution(*cloud, 0.0f, 8.0f, kStep, headRadius, seed);
    addDisk(*cloud, -38.0f, 0.0f, 0.45f, kStep, seed);
    addDisk(*cloud, 0.0f, threadRadius(0.0f), 6.5f, kStep, seed);
    addDisk(*cloud, 8.0f, 0.0f, 6.5f, kStep, seed);
    finishCloud(*cloud);
    cloud->setId("screw-template");
    return cloud;
}

struct PlyProperty
{
    std::string name;
    std::string type;
    int size = 0;
    int offset = 0;
};

struct PlyElement
{
    std::string name;
    int count = 0;
    std::vector<PlyProperty> properties;
    int stride = 0;
    bool has_list = false;
};

int plyTypeSize(const std::string& type)
{
    if (type == "char" || type == "uchar" || type == "int8" || type == "uint8")
        return 1;
    if (type == "short" || type == "ushort" || type == "int16" || type == "uint16")
        return 2;
    if (type == "int" || type == "uint" || type == "int32" || type == "uint32" ||
        type == "float" || type == "float32")
        return 4;
    if (type == "double" || type == "float64")
        return 8;
    throw std::runtime_error("不支持的 PLY 属性类型: " + type);
}

std::string stripCarriage(std::string line)
{
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
    return line;
}

float readFloat(const unsigned char* data, bool big_endian)
{
    unsigned char bytes[4];
    if (big_endian) {
        bytes[0] = data[3];
        bytes[1] = data[2];
        bytes[2] = data[1];
        bytes[3] = data[0];
    } else {
        std::memcpy(bytes, data, 4);
    }
    float value = 0.0f;
    std::memcpy(&value, bytes, 4);
    return value;
}

double readDouble(const unsigned char* data, bool big_endian)
{
    unsigned char bytes[8];
    if (big_endian) {
        for (int i = 0; i < 8; ++i)
            bytes[i] = data[7 - i];
    } else {
        std::memcpy(bytes, data, 8);
    }
    double value = 0.0;
    std::memcpy(&value, bytes, 8);
    return value;
}

double readScalar(const unsigned char* data, const PlyProperty& property, bool big_endian)
{
    if (property.type == "float" || property.type == "float32")
        return readFloat(data, big_endian);
    if (property.type == "double" || property.type == "float64")
        return readDouble(data, big_endian);
    std::uint32_t value = 0;
    if (!big_endian) {
        for (int i = 0; i < property.size; ++i)
            value |= static_cast<std::uint32_t>(data[i]) << (8 * i);
    } else {
        for (int i = 0; i < property.size; ++i)
            value = (value << 8) | data[i];
    }
    return static_cast<double>(value);
}

int findProperty(const PlyElement& element, const std::string& name)
{
    for (size_t i = 0; i < element.properties.size(); ++i) {
        if (element.properties[i].name == name)
            return static_cast<int>(i);
    }
    return -1;
}

int colorFromScalar(double value, const std::string& type)
{
    if (type == "float" || type == "float32" || type == "double" || type == "float64") {
        if (value <= 1.0)
            value *= 255.0;
    }
    return std::clamp(static_cast<int>(std::lround(value)), 0, 255);
}

ct::Cloud::Ptr loadPly(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("无法打开 PLY: " + path.string());

    std::string magic;
    std::getline(input, magic);
    magic = stripCarriage(magic);
    if (magic != "ply")
        throw std::runtime_error("不是 PLY 文件: " + path.string());

    std::string format;
    std::vector<PlyElement> elements;
    std::string line;
    while (std::getline(input, line)) {
        line = stripCarriage(line);
        std::istringstream tokens(line);
        std::string tag;
        tokens >> tag;
        if (tag == "end_header")
            break;
        if (tag == "format") {
            tokens >> format;
        } else if (tag == "element") {
            PlyElement element;
            tokens >> element.name >> element.count;
            elements.push_back(std::move(element));
        } else if (tag == "property") {
            if (elements.empty())
                throw std::runtime_error("PLY property 出现在 element 之前");
            std::string type;
            tokens >> type;
            if (type == "list") {
                elements.back().has_list = true;
                continue;
            }
            PlyProperty property;
            property.type = type;
            tokens >> property.name;
            property.size = plyTypeSize(type);
            property.offset = elements.back().stride;
            elements.back().stride += property.size;
            elements.back().properties.push_back(std::move(property));
        }
    }

    const bool ascii = format.rfind("ascii", 0) == 0;
    const bool little = format.rfind("binary_little_endian", 0) == 0;
    const bool big = format.rfind("binary_big_endian", 0) == 0;
    if (!ascii && !little && !big)
        throw std::runtime_error("无法识别的 PLY format: " + format);

    PlyElement* vertex = nullptr;
    for (auto& element : elements) {
        if (element.name == "vertex") {
            vertex = &element;
            break;
        }
        if (element.has_list)
            throw std::runtime_error("PLY 的 vertex 前面有 list 元素，无法跳过。请把顶点放在第一个 element");
        if (ascii) {
            double ignored = 0.0;
            const int values = element.count * static_cast<int>(element.properties.size());
            for (int n = 0; n < values; ++n) {
                if (!(input >> ignored))
                    throw std::runtime_error("跳过 PLY 元素时数据提前结束");
            }
        } else if (element.stride > 0 && element.count > 0) {
            input.ignore(static_cast<std::streamsize>(element.stride) * element.count);
        }
    }
    if (vertex != nullptr && vertex->has_list)
        throw std::runtime_error("顶点上的 list 属性暂不支持");
    if (vertex == nullptr)
        throw std::runtime_error("PLY 里没有 vertex");
    const int x_index = findProperty(*vertex, "x");
    const int y_index = findProperty(*vertex, "y");
    const int z_index = findProperty(*vertex, "z");
    if (x_index < 0 || y_index < 0 || z_index < 0)
        throw std::runtime_error("PLY 顶点缺少 x/y/z");
    const int red_index = findProperty(*vertex, "red");
    const int green_index = findProperty(*vertex, "green");
    const int blue_index = findProperty(*vertex, "blue");

    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    cloud->points.reserve(static_cast<size_t>(std::max(0, vertex->count)));
    std::vector<unsigned char> record(static_cast<size_t>(std::max(vertex->stride, 1)));
    for (int i = 0; i < vertex->count; ++i) {
        std::vector<double> values(vertex->properties.size(), 0.0);
        if (ascii) {
            for (size_t p = 0; p < vertex->properties.size(); ++p) {
                if (!(input >> values[p]))
                    throw std::runtime_error("PLY 顶点数据提前结束");
            }
        } else {
            input.read(reinterpret_cast<char*>(record.data()), vertex->stride);
            if (!input)
                throw std::runtime_error("PLY 二进制顶点数据提前结束");
            for (size_t p = 0; p < vertex->properties.size(); ++p) {
                const auto& property = vertex->properties[p];
                values[p] = readScalar(record.data() + property.offset, property, big);
            }
        }
        int red = 200;
        int green = 200;
        int blue = 200;
        if (red_index >= 0 && green_index >= 0 && blue_index >= 0) {
            red = colorFromScalar(values[static_cast<size_t>(red_index)], vertex->properties[static_cast<size_t>(red_index)].type);
            green = colorFromScalar(values[static_cast<size_t>(green_index)], vertex->properties[static_cast<size_t>(green_index)].type);
            blue = colorFromScalar(values[static_cast<size_t>(blue_index)], vertex->properties[static_cast<size_t>(blue_index)].type);
        }
        cloud->push_back(makePoint(static_cast<float>(values[static_cast<size_t>(x_index)]),
                                   static_cast<float>(values[static_cast<size_t>(y_index)]),
                                   static_cast<float>(values[static_cast<size_t>(z_index)]),
                                   red, green, blue));
    }
    if (cloud->empty())
        throw std::runtime_error("PLY 没有顶点");
    finishCloud(*cloud);
    cloud->setId(QString::fromStdString(path.filename().string()));
    return cloud;
}

void saveBinaryPly(const std::filesystem::path& path, const ct::Cloud& cloud)
{
    std::ofstream output(path, std::ios::binary);
    if (!output)
        throw std::runtime_error("无法写入 PLY: " + path.string());
    output << "ply\nformat binary_little_endian 1.0\n";
    output << "element vertex " << cloud.points.size() << "\n";
    output << "property float x\nproperty float y\nproperty float z\n";
    output << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
    output << "end_header\n";
    for (const auto& point : cloud.points) {
        const float xyz[3] = {point.x, point.y, point.z};
        const unsigned char rgb[3] = {point.r, point.g, point.b};
        output.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
        output.write(reinterpret_cast<const char*>(rgb), sizeof(rgb));
    }
}

struct Bounds
{
    Eigen::Vector3f min_pt = Eigen::Vector3f::Zero();
    Eigen::Vector3f max_pt = Eigen::Vector3f::Zero();
};

Bounds boundsOf(const ct::Cloud& cloud)
{
    Bounds bounds;
    if (cloud.empty())
        return bounds;
    bounds.min_pt = Eigen::Vector3f(cloud.points[0].x, cloud.points[0].y, cloud.points[0].z);
    bounds.max_pt = bounds.min_pt;
    for (const auto& point : cloud.points) {
        const Eigen::Vector3f value(point.x, point.y, point.z);
        bounds.min_pt = bounds.min_pt.cwiseMin(value);
        bounds.max_pt = bounds.max_pt.cwiseMax(value);
    }
    return bounds;
}

void alignScrewToX(ct::Cloud& cloud)
{
    if (cloud.size() < 3)
        throw std::runtime_error("螺丝点太少，无法对齐");

    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    for (const auto& point : cloud.points)
        mean += Eigen::Vector3f(point.x, point.y, point.z);
    mean /= static_cast<float>(cloud.size());

    Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
    for (const auto& point : cloud.points) {
        const Eigen::Vector3f delta = Eigen::Vector3f(point.x, point.y, point.z) - mean;
        covariance += delta * delta.transpose();
    }
    covariance /= static_cast<float>(cloud.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
    if (solver.info() != Eigen::Success)
        throw std::runtime_error("螺丝主轴分解失败");
    const Eigen::Vector3f major = solver.eigenvectors().col(2).normalized();
    const Eigen::Vector3f middle = solver.eigenvectors().col(1).normalized();
    Eigen::Vector3f minor = major.cross(middle);
    if (minor.norm() < 1.0e-6f)
        throw std::runtime_error("螺丝主轴退化");
    minor.normalize();
    Eigen::Matrix3f basis;
    basis.col(0) = major;
    basis.col(1) = minor.cross(major);
    basis.col(2) = minor;
    const Eigen::Matrix3f to_local = basis.transpose();
    for (auto& point : cloud.points) {
        const Eigen::Vector3f local = to_local * (Eigen::Vector3f(point.x, point.y, point.z) - mean);
        point.x = local.x();
        point.y = local.y();
        point.z = local.z();
    }

    const Bounds bounds = boundsOf(cloud);
    const float span = std::max(1.0e-3f, bounds.max_pt.x() - bounds.min_pt.x());
    const float high = bounds.max_pt.x() - 0.15f * span;
    const float low = bounds.min_pt.x() + 0.15f * span;
    double positive_radius = 0.0;
    double negative_radius = 0.0;
    int positive_count = 0;
    int negative_count = 0;
    for (const auto& point : cloud.points) {
        const float radius = std::hypot(point.y, point.z);
        if (point.x >= high) {
            positive_radius += radius;
            ++positive_count;
        } else if (point.x <= low) {
            negative_radius += radius;
            ++negative_count;
        }
    }
    if (positive_count > 0 && negative_count > 0 &&
        negative_radius / negative_count > positive_radius / positive_count * 1.08) {
        for (auto& point : cloud.points) {
            point.x = -point.x;
            point.y = -point.y;
        }
    }

    const Bounds centered = boundsOf(cloud);
    const Eigen::Vector3f origin = 0.5f * (centered.min_pt + centered.max_pt);
    for (auto& point : cloud.points) {
        point.x -= origin.x();
        point.y -= origin.y();
        point.z -= origin.z();
    }
    finishCloud(cloud);
}

struct ScrewPlacement
{
    std::string name;
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    Eigen::Vector3f fixed_origin = Eigen::Vector3f::Zero();
    Eigen::Matrix3f fixed_rotation = Eigen::Matrix3f::Identity();
    float yaw_deg = 0.0f;
    float pitch_deg = 0.0f;
    float fixed_roll_deg = 0.0f;
    float roll_deg = 0.0f;
    bool upper = false;
    bool covered = false;
};

Eigen::Matrix3f screwRotation(float yaw_deg, float pitch_deg, float roll_deg)
{
    const float rad = kPi / 180.0f;
    return (Eigen::AngleAxisf(yaw_deg * rad, Eigen::Vector3f::UnitZ())
            * Eigen::AngleAxisf(pitch_deg * rad, Eigen::Vector3f::UnitY())
            * Eigen::AngleAxisf(roll_deg * rad, Eigen::Vector3f::UnitX()))
        .toRotationMatrix();
}

void rotatedZRange(const ct::Cloud& model, const Eigen::Matrix3f& rotation, float& min_z, float& max_z)
{
    min_z = 0.0f;
    max_z = 0.0f;
    bool any = false;
    for (const auto& point : model.points) {
        const float z = (rotation * Eigen::Vector3f(point.x, point.y, point.z)).z();
        if (!any) {
            min_z = max_z = z;
            any = true;
        } else {
            min_z = std::min(min_z, z);
            max_z = std::max(max_z, z);
        }
    }
}

Eigen::Affine3f poseSeated(const ct::Cloud& model, float x, float y, float bottom_z,
                           const Eigen::Matrix3f& rotation)
{
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    pose.linear() = rotation;
    float min_z = 0.0f;
    float max_z = 0.0f;
    rotatedZRange(model, rotation, min_z, max_z);
    pose.translation() = Eigen::Vector3f(x, y, bottom_z - min_z);
    return pose;
}

// 螺丝整体不动。只绕局部 X（螺杆）旋转，让局部 Z 在垂直于螺杆的平面里尽量朝向 aim。
// roll_deg 是这次绕 X 转过的角度，单位度。A 沿螺杆方向时，绕 X 改变不了朝向，转角为 0。
Eigen::Affine3f rollAroundXToward(const Eigen::Affine3f& pose, const Eigen::Vector3f& aim, float& roll_deg)
{
    const Eigen::Vector3f origin = pose.translation();
    const Eigen::Vector3f x_axis = pose.linear().col(0);
    const Eigen::Vector3f y_axis = pose.linear().col(1);
    const Eigen::Vector3f z_axis = pose.linear().col(2);
    roll_deg = 0.0f;
    const Eigen::Vector3f perp = (aim - origin) - (aim - origin).dot(x_axis) * x_axis;
    if (perp.norm() < 1.0e-3f || x_axis.norm() < 1.0e-6f)
        return pose;

    const Eigen::Vector3f best_z = perp.normalized();
    const float theta = std::atan2(-best_z.dot(y_axis), best_z.dot(z_axis));
    Eigen::Affine3f adjusted = pose;
    adjusted.linear() = Eigen::AngleAxisf(theta, x_axis.normalized()).toRotationMatrix() * pose.linear();
    adjusted.translation() = origin;
    roll_deg = theta * 180.0f / kPi;
    return adjusted;
}

std::vector<ScrewPlacement> layoutScrews(const ct::Cloud& model)
{
    const Bounds bounds = boundsOf(model);
    const float length = std::max(bounds.max_pt.x() - bounds.min_pt.x(), 1.0f);
    // 坐标按生成螺丝约 46 mm 的长度标定，换一根模板时按长度等比放大。
    const float scale = length / 46.2f;

    // 固定场景：十六颗挤在一起。四对的水平关系各不相同：
    // 沿轴线错开、侧向错开、交叉大约三十度、掉头后再侧移。这些位姿与坐标系 A 无关。
    struct Loose
    {
        float x;
        float y;
        float yaw;
        float pitch;
        float roll;
        bool covered;
        float upper_dx;
        float upper_dy;
        float upper_yaw;
        float upper_pitch;
        float upper_roll;
    };
    const Loose screws[] = {
        {-6.0f, 8.0f, 4.0f, 1.0f, -4.0f, true, 17.0f, 1.2f, 11.0f, 12.0f, -16.0f},
        {12.0f, 44.0f, -74.0f, 8.0f, 15.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {-56.0f, 20.0f, 114.0f, -7.0f, -18.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {26.0f, -34.0f, 98.0f, -15.0f, 9.0f, true, -5.0f, 1.0f, 108.0f, 4.0f, -14.0f},
        {48.0f, 8.0f, 55.0f, 6.0f, 11.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {-34.0f, 56.0f, -146.0f, 14.0f, -23.0f, true, -1.5f, 2.0f, -112.0f, -4.0f, 12.0f},
        {-16.0f, -46.0f, -102.0f, -10.0f, 4.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {70.0f, 6.0f, 70.0f, 9.0f, -13.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {-70.0f, -24.0f, 48.0f, -5.0f, 19.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {54.0f, 58.0f, 158.0f, 11.0f, -8.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
        {86.0f, -46.0f, 174.0f, -2.0f, 26.0f, true, -4.0f, 5.0f, -8.0f, 13.0f, -5.0f},
        {-52.0f, -48.0f, 22.0f, 3.0f, -21.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    };

    std::vector<ScrewPlacement> placements;
    placements.reserve(std::size(screws) + 4);
    int lower_index = 1;
    for (const auto& screw : screws) {
        ScrewPlacement lower;
        lower.name = "L" + std::to_string(lower_index++);
        lower.yaw_deg = screw.yaw;
        lower.pitch_deg = screw.pitch;
        lower.fixed_roll_deg = screw.roll;
        lower.upper = false;
        lower.covered = screw.covered;
        lower.pose = poseSeated(model, screw.x * scale, screw.y * scale, 0.0f,
                                screwRotation(screw.yaw, screw.pitch, screw.roll));
        lower.fixed_origin = lower.pose.translation();
        placements.push_back(std::move(lower));
    }
    int upper_index = 1;
    size_t lower_slot = 0;
    for (const auto& screw : screws) {
        const ScrewPlacement& lower = placements[lower_slot++];
        if (!screw.covered)
            continue;
        float lower_min_z = 0.0f;
        float lower_max_z = 0.0f;
        rotatedZRange(model, lower.pose.linear(), lower_min_z, lower_max_z);
        const float contact_z = lower.pose.translation().z() + 0.42f * (lower_max_z - lower_min_z);
        ScrewPlacement upper;
        upper.name = "U" + std::to_string(upper_index++);
        upper.yaw_deg = screw.upper_yaw;
        upper.pitch_deg = screw.upper_pitch;
        upper.fixed_roll_deg = screw.upper_roll;
        upper.upper = true;
        upper.covered = false;
        upper.pose = poseSeated(model,
                                (screw.x + screw.upper_dx) * scale,
                                (screw.y + screw.upper_dy) * scale,
                                contact_z,
                                screwRotation(screw.upper_yaw, screw.upper_pitch, screw.upper_roll));
        upper.fixed_origin = upper.pose.translation();
        placements.push_back(std::move(upper));
    }
    return placements;
}

struct StackScene
{
    std::vector<ScrewPlacement> placements;
    ct::Cloud::Ptr box;
    ct::Cloud::Ptr fixed_box;
    Eigen::Affine3f frame_a = Eigen::Affine3f::Identity();
    Eigen::Vector3f fixed_center = Eigen::Vector3f::Zero();
    float aim_height = 200.0f;
};

ct::Cloud::Ptr makeBox(const ct::Cloud& model, const std::vector<ScrewPlacement>& placements);

// 1. 按固定位姿摆好螺丝。2. 在这个场景的盒心正上方放坐标系 A。
// 3. 只绕每颗螺丝自己的 X 轴旋转，让 Z 轴在该平面内倾向 A。中心和螺杆方向不动。
StackScene placeScrews(const ct::Cloud& model, float aim_height)
{
    StackScene scene;
    scene.aim_height = aim_height;
    scene.placements = layoutScrews(model);
    scene.fixed_box = makeBox(model, scene.placements);
    const Bounds fixed_bounds = boundsOf(*scene.fixed_box);
    scene.fixed_center = 0.5f * (fixed_bounds.min_pt + fixed_bounds.max_pt);
    scene.frame_a = Eigen::Affine3f::Identity();
    scene.frame_a.translation() = scene.fixed_center + Eigen::Vector3f(0.0f, 0.0f, aim_height);

    const Eigen::Vector3f aim = scene.frame_a.translation();
    for (auto& placement : scene.placements) {
        const Eigen::Vector3f x_before = placement.pose.linear().col(0);
        placement.fixed_rotation = placement.pose.linear();
        float roll_deg = 0.0f;
        placement.pose = rollAroundXToward(placement.pose, aim, roll_deg);
        placement.roll_deg = roll_deg;

        const Eigen::Vector3f x_after = placement.pose.linear().col(0);
        const Eigen::Vector3f z_after = placement.pose.linear().col(2);
        expect((placement.pose.translation() - placement.fixed_origin).norm() < 1.0e-4f,
               placement.name + " 绕 X 调整时中心不应移动");
        expect(x_before.normalized().dot(x_after.normalized()) > 0.9999f,
               placement.name + " 只能绕 X 轴转，螺杆方向应保持不变");
        const Eigen::Vector3f perp = (aim - placement.fixed_origin) - (aim - placement.fixed_origin).dot(x_after) * x_after;
        if (perp.norm() > 1.0f) {
            expect(z_after.normalized().dot(perp.normalized()) > 0.999f,
                   placement.name + " 的 Z 轴应在垂直于螺杆的平面内朝向 A");
        }
    }
    scene.box = makeBox(model, scene.placements);
    return scene;
}

void appendTransformed(ct::Cloud& dest, const ct::Cloud& model, const Eigen::Affine3f& pose)
{
    for (const auto& point : model.points) {
        const Eigen::Vector3f transformed = pose * Eigen::Vector3f(point.x, point.y, point.z);
        dest.push_back(makePoint(transformed.x(), transformed.y(), transformed.z(), point.r, point.g, point.b));
    }
}

void addGridFace(ct::Cloud& cloud, int fixed_axis, float fixed_value,
                 float a0, float a1, float b0, float b1, float step)
{
    const int axis_a = (fixed_axis + 1) % 3;
    const int axis_b = (fixed_axis + 2) % 3;
    for (float a = a0; a <= a1 + 1.0e-3f; a += step) {
        for (float b = b0; b <= b1 + 1.0e-3f; b += step) {
            float xyz[3] = {0.0f, 0.0f, 0.0f};
            xyz[fixed_axis] = fixed_value;
            xyz[axis_a] = a;
            xyz[axis_b] = b;
            cloud.push_back(makePoint(xyz[0], xyz[1], xyz[2], 150, 152, 158));
        }
    }
}

ct::Cloud::Ptr makeBox(const ct::Cloud& model, const std::vector<ScrewPlacement>& placements)
{
    bool any = false;
    Eigen::Vector3f min_pt = Eigen::Vector3f::Zero();
    Eigen::Vector3f max_pt = Eigen::Vector3f::Zero();
    for (const auto& placement : placements) {
        for (const auto& point : model.points) {
            const Eigen::Vector3f transformed = placement.pose * Eigen::Vector3f(point.x, point.y, point.z);
            if (!any) {
                min_pt = max_pt = transformed;
                any = true;
            } else {
                min_pt = min_pt.cwiseMin(transformed);
                max_pt = max_pt.cwiseMax(transformed);
            }
        }
    }
    constexpr float kMargin = 30.0f;
    constexpr float kStep = 3.0f;
    const float x0 = min_pt.x() - kMargin;
    const float x1 = max_pt.x() + kMargin;
    const float y0 = min_pt.y() - kMargin;
    const float y1 = max_pt.y() + kMargin;
    const float z1 = max_pt.z() + 18.0f;

    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    addGridFace(*cloud, 2, 0.0f, x0, x1, y0, y1, kStep);
    addGridFace(*cloud, 0, x0, y0, y1, 0.0f, z1, kStep);
    addGridFace(*cloud, 0, x1, y0, y1, 0.0f, z1, kStep);
    addGridFace(*cloud, 1, y0, 0.0f, z1, x0, x1, kStep);
    addGridFace(*cloud, 1, y1, 0.0f, z1, x0, x1, kStep);
    finishCloud(*cloud);
    cloud->setId("box");
    return cloud;
}

ct::Cloud::Ptr makeScene(const ct::Cloud& model, const std::vector<ScrewPlacement>& placements,
                         const ct::Cloud& box)
{
    auto scene = ct::Cloud::Ptr(new ct::Cloud(box));
    for (const auto& placement : placements)
        appendTransformed(*scene, model, placement.pose);
    finishCloud(*scene);
    scene->setId("screw-box-scene");
    return scene;
}

void paint(ct::Cloud& cloud, int r, int g, int b)
{
    for (auto& point : cloud.points) {
        point.r = static_cast<std::uint8_t>(r);
        point.g = static_cast<std::uint8_t>(g);
        point.b = static_cast<std::uint8_t>(b);
    }
}

pcl::PointCloud<ct::PointXYZRGBN>::ConstPtr asPcl(const ct::Cloud::Ptr& cloud)
{
    return pcl::PointCloud<ct::PointXYZRGBN>::ConstPtr(
        cloud, static_cast<const pcl::PointCloud<ct::PointXYZRGBN>*>(cloud.get()));
}

void addColoredCloud(pcl::visualization::PCLVisualizer& viewer, const ct::Cloud::Ptr& cloud,
                     const std::string& id, int r, int g, int b, int point_size, int viewport)
{
    pcl::visualization::PointCloudColorHandlerCustom<ct::PointXYZRGBN> color(asPcl(cloud), r, g, b);
    viewer.addPointCloud<ct::PointXYZRGBN>(asPcl(cloud), color, id, viewport);
    viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, point_size, id, viewport);
}

Eigen::Affine3f fixedPoseOf(const ScrewPlacement& placement)
{
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    pose.linear() = placement.fixed_rotation;
    pose.translation() = placement.fixed_origin;
    return pose;
}

ct::Cloud::Ptr transformedCloud(const ct::Cloud& model, const Eigen::Affine3f& pose)
{
    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    appendTransformed(*cloud, model, pose);
    finishCloud(*cloud);
    return cloud;
}

void placeCamera(pcl::visualization::PCLVisualizer& viewer, double cx, double cy, double cz,
                 const Eigen::Vector3f& look)
{
    viewer.setCameraPosition(cx, cy, cz, look.x(), look.y(), look.z(), 0.0, 0.0, 1.0);
}

void saveView(pcl::visualization::PCLVisualizer& viewer, double cx, double cy, double cz,
              const Eigen::Vector3f& look, const std::filesystem::path& path)
{
    placeCamera(viewer, cx, cy, cz, look);
    viewer.spinOnce(20, true);
    placeCamera(viewer, cx, cy, cz, look);
    viewer.spinOnce(30, true);
    viewer.saveScreenshot(path.string());
}

// 还没有坐标系 A 时的固定位姿。每颗螺丝画自己摆放时的坐标轴，不画 A，也不画指向 A 的线。
void showFixedPoses(const ct::Cloud& model, const ct::OverlapFilterResult& result,
                    const std::vector<ScrewPlacement>& placements, const ct::Cloud::Ptr& box,
                    const std::filesystem::path& directory)
{
    pcl::visualization::PCLVisualizer viewer("screw poses before A", true);
    viewer.setWindowName("screw poses before frame A");
    viewer.setShowFPS(false);
    viewer.setSize(1400, 900);
    viewer.setBackgroundColor(0.09, 0.11, 0.24);
    addColoredCloud(viewer, box, "box", 150, 152, 158, 2, 0);

    Eigen::Vector3f min_pt = placements.front().fixed_origin;
    Eigen::Vector3f max_pt = min_pt;
    for (size_t i = 0; i < placements.size(); ++i) {
        const bool covered = i < result.objects.size() && !result.objects[i].kept;
        const int red = covered ? 230 : 30;
        const int green = covered ? 40 : 210;
        const Eigen::Affine3f pose = fixedPoseOf(placements[i]);
        const ct::Cloud::Ptr cloud = transformedCloud(model, pose);
        paint(*cloud, red, green, 40);
        const std::string id = "fixed-" + std::to_string(i);
        addColoredCloud(viewer, cloud, id, red, green, 40, 4, 0);
        viewer.addCoordinateSystem(22.0, pose, id + "-pose");
        std::ostringstream label;
        label << std::fixed << std::setprecision(0) << placements[i].name
              << " y" << placements[i].yaw_deg
              << " p" << placements[i].pitch_deg
              << " r" << placements[i].fixed_roll_deg;
        const Eigen::Vector3f text_at = pose.translation() + pose.linear().col(1) * 14.0f
                                        + Eigen::Vector3f(0.0f, 0.0f, 10.0f);
        pcl::PointXYZ text_point;
        text_point.x = text_at.x();
        text_point.y = text_at.y();
        text_point.z = text_at.z();
        viewer.addText3D(label.str(), text_point, 3.4, red / 255.0, green / 255.0, 40.0 / 255.0, id + "-label");
        min_pt = min_pt.cwiseMin(pose.translation());
        max_pt = max_pt.cwiseMax(pose.translation());
    }

    const Bounds box_bounds = boundsOf(*box);
    viewer.addCube(box_bounds.min_pt.x(), box_bounds.max_pt.x(),
                   box_bounds.min_pt.y(), box_bounds.max_pt.y(),
                   box_bounds.min_pt.z(), box_bounds.max_pt.z(),
                   0.65, 0.67, 0.72, "box-wire");
    viewer.setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_REPRESENTATION,
                                       pcl::visualization::PCL_VISUALIZER_REPRESENTATION_WIREFRAME,
                                       "box-wire");
    viewer.setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_OPACITY, 0.45, "box-wire");
    viewer.addCoordinateSystem(18.0, box_bounds.min_pt.x(), box_bounds.min_pt.y(), 0.0f, "world");
    viewer.addText("fixed pose, before frame A", 16, 22, 16, 0.95, 0.82, 0.35, "legend-fixed");
    viewer.addText("y p r = yaw pitch roll", 16, 46, 16, 0.75, 0.82, 0.95, "legend-euler");

    const Eigen::Vector3f pile = 0.5f * (min_pt + max_pt);
    const float span = std::max(50.0f, (max_pt - min_pt).norm());
    const float top = pile.z() + 80.0f;
    const float bottom = -30.0f;
    const Eigen::Vector3f wide_look(pile.x(), pile.y(), 0.5f * (bottom + top));
    const float wide_distance = 0.5f * (top - bottom) / std::tan(13.0f * kPi / 180.0f);
    viewer.setCameraClipDistances(0.5, 8000.0);
    const std::filesystem::path wide = directory / "screw_stack_before_A.png";
    const std::filesystem::path close = directory / "screw_stack_before_A_poses.png";
    saveView(viewer, wide_look.x() + wide_distance * 0.35, wide_look.y() - wide_distance, wide_look.z(),
             wide_look, wide);
    saveView(viewer, pile.x() + span * 0.42, pile.y() - span * 1.05, pile.z() + span * 0.78, pile, close);
    std::cout << "固定位姿全景 " << wide << "\n";
    std::cout << "固定位姿特写 " << close << "\n";
}

void showWithVtk(const ct::OverlapFilterResult& result, const std::vector<ScrewPlacement>& placements,
                 const ct::Cloud::Ptr& box, const Eigen::Affine3f& frame_a, float aim_height,
                 const std::filesystem::path& directory, bool show)
{
    if (result.objects.empty())
        throw std::runtime_error("没有可显示的螺丝");

    struct DrawnScrew
    {
        ct::Cloud::Ptr cloud;
        int red = 0;
        int green = 0;
        int blue = 0;
        std::string label;
        Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    };
    std::vector<DrawnScrew> drawn;
    auto merged = ct::Cloud::Ptr(new ct::Cloud(*box));
    Eigen::Vector3f min_pt = result.objects.front().center;
    Eigen::Vector3f max_pt = min_pt;
    for (size_t i = 0; i < result.objects.size(); ++i) {
        const auto& object = result.objects[i];
        if (!object.cloud || object.cloud->empty())
            continue;
        DrawnScrew screw;
        screw.cloud = ct::Cloud::Ptr(new ct::Cloud(*object.cloud));
        const bool covered = !object.kept;
        screw.red = covered ? 230 : 30;
        screw.green = covered ? 40 : 210;
        screw.blue = 40;
        paint(*screw.cloud, screw.red, screw.green, screw.blue);
        for (const auto& point : screw.cloud->points)
            merged->push_back(point);
        std::ostringstream label;
        label << std::fixed << std::setprecision(2) << placements[i].name << " " << object.overlap_ratio
              << "  x" << std::setprecision(0) << placements[i].roll_deg << "deg";
        screw.label = label.str();
        screw.pose = placements[i].pose;
        drawn.push_back(std::move(screw));
        min_pt = min_pt.cwiseMin(object.center);
        max_pt = max_pt.cwiseMax(object.center);
    }

    pcl::visualization::PCLVisualizer viewer("screw stack", true);
    viewer.setWindowName("screw stack overlap");
    viewer.setShowFPS(false);
    viewer.setSize(1400, 900);
    viewer.setBackgroundColor(0.09, 0.11, 0.24);
    addColoredCloud(viewer, box, "box", 150, 152, 158, 2, 0);
    for (size_t i = 0; i < drawn.size(); ++i) {
        const DrawnScrew& screw = drawn[i];
        const std::string id = "screw-" + std::to_string(i);
        addColoredCloud(viewer, screw.cloud, id, screw.red, screw.green, screw.blue, 4, 0);
        viewer.addCoordinateSystem(22.0, screw.pose, id + "-pose");
        const Eigen::Vector3f origin = screw.pose.translation();
        pcl::PointXYZ from;
        pcl::PointXYZ to;
        from.x = origin.x();
        from.y = origin.y();
        from.z = origin.z();
        to.x = frame_a.translation().x();
        to.y = frame_a.translation().y();
        to.z = frame_a.translation().z();
        viewer.addLine(from, to, 0.35, 0.62, 0.95, id + "-aim");
        const Eigen::Vector3f text_at = origin + screw.pose.linear().col(1) * 14.0f
                                        + Eigen::Vector3f(0.0f, 0.0f, 10.0f);
        pcl::PointXYZ text_point;
        text_point.x = text_at.x();
        text_point.y = text_at.y();
        text_point.z = text_at.z();
        viewer.addText3D(screw.label, text_point, 3.4,
                         screw.red / 255.0, screw.green / 255.0, screw.blue / 255.0, id + "-label");
    }
    finishCloud(*merged);
    saveBinaryPly(directory / "screw_stack_colored.ply", *merged);

    const Bounds box_bounds = boundsOf(*box);
    viewer.addCube(box_bounds.min_pt.x(), box_bounds.max_pt.x(),
                   box_bounds.min_pt.y(), box_bounds.max_pt.y(),
                   box_bounds.min_pt.z(), box_bounds.max_pt.z(),
                   0.65, 0.67, 0.72, "box-wire");
    viewer.setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_REPRESENTATION,
                                       pcl::visualization::PCL_VISUALIZER_REPRESENTATION_WIREFRAME,
                                       "box-wire");
    viewer.setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_OPACITY, 0.45, "box-wire");
    viewer.addCoordinateSystem(18.0, box_bounds.min_pt.x(), box_bounds.min_pt.y(), 0.0f, "world");
    viewer.addCoordinateSystem(48.0, frame_a, "frame-A");
    pcl::PointXYZ frame_a_origin;
    frame_a_origin.x = frame_a.translation().x();
    frame_a_origin.y = frame_a.translation().y();
    frame_a_origin.z = frame_a.translation().z();
    viewer.addSphere(frame_a_origin, 5.0, 0.95, 0.82, 0.20, "frame-A-origin");
    pcl::PointXYZ frame_a_label = frame_a_origin;
    frame_a_label.z += 52.0f;
    std::ostringstream frame_a_text;
    frame_a_text << std::fixed << std::setprecision(0) << "A +" << aim_height << "mm";
    viewer.addText3D(frame_a_text.str(), frame_a_label, 8.0, 0.95, 0.82, 0.25, "frame-A-label");
    viewer.addText("green = not covered", 16, 70, 16, 0.25, 0.95, 0.30, "legend-green");
    viewer.addText("red = covered", 16, 46, 16, 0.95, 0.28, 0.22, "legend-red");
    viewer.addText("roll around X only, Z toward A", 16, 22, 16, 0.75, 0.82, 0.95, "legend-axes");

    const Eigen::Vector3f pile = 0.5f * (min_pt + max_pt);
    const Eigen::Vector3f aim_point = frame_a.translation();
    const float top = aim_point.z() + 70.0f;
    const float bottom = -30.0f;
    const Eigen::Vector3f wide_look(pile.x(), pile.y(), 0.5f * (bottom + top));
    const float half_height = 0.5f * (top - bottom);
    const float wide_distance = half_height / std::tan(13.0f * kPi / 180.0f);
    const float span = std::max(50.0f, (max_pt - min_pt).norm());
    viewer.setCameraClipDistances(0.5, 8000.0);

    const std::filesystem::path screenshot = directory / "screw_stack.png";
    saveView(viewer, wide_look.x() + wide_distance * 0.35, wide_look.y() - wide_distance, wide_look.z(),
             wide_look, screenshot);
    const std::filesystem::path pose_shot = directory / "screw_stack_poses.png";
    saveView(viewer, pile.x() + span * 0.42, pile.y() - span * 1.05, pile.z() + span * 0.78, pile, pose_shot);
    std::cout << "VTK 截图 " << screenshot << "\n";
    std::cout << "位姿特写 " << pose_shot << "\n";
    std::cout << "着色 PLY " << (directory / "screw_stack_colored.ply") << "\n";

    if (show) {
        std::cout << "VTK 窗口已打开，关闭窗口后程序退出。\n";
        viewer.spin();
    }
    // 不调用 close()。VTK 9 里 close() 会 Finalize 窗口，析构时 DestroyTimer 会崩溃。
}

void printUsage()
{
    std::cout
        << "用法: screw_stack_example [screw.ply] [--show] [--keep-origin] [--out 目录] [--aim-height 毫米]\n"
        << "  不传 ply 时生成一颗毫米单位的圆柱头螺丝。\n"
        << "  --show         打开 PCL VTK 窗口并可旋转。\n"
        << "  --keep-origin  不把模板对齐到 X 轴、不把包围盒中心移到原点。\n"
        << "  --aim-height   固定场景摆好后，坐标系 A 在盒心上方的高度，默认 200。只绕螺丝 X 轴转，让 Z 轴倾向 A。\n"
        << "  截图先写还没有 A 的固定位姿，再写绕 X 轴转过之后的位姿。\n";
}

} // namespace

int main(int argc, char** argv)
{
    try {
        std::filesystem::path model_path;
        std::filesystem::path output = std::getenv("SCREW_VIS_DIR") ? std::getenv("SCREW_VIS_DIR") : "screw-vis";
        bool show = false;
        bool keep_origin = false;
        float aim_height = 200.0f;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help" || arg == "-h") {
                printUsage();
                return 0;
            }
            if (arg == "--show") {
                show = true;
            } else if (arg == "--keep-origin") {
                keep_origin = true;
            } else if (arg == "--out") {
                if (i + 1 >= argc)
                    throw std::runtime_error("--out 需要目录");
                output = argv[++i];
            } else if (arg == "--aim-height") {
                if (i + 1 >= argc)
                    throw std::runtime_error("--aim-height 需要高度，单位毫米");
                aim_height = std::stof(argv[++i]);
                if (!(aim_height > 1.0f))
                    throw std::runtime_error("--aim-height 必须大于 1 mm");
            } else if (!arg.empty() && arg[0] != '-') {
                model_path = arg;
            } else {
                throw std::runtime_error("未知参数: " + arg);
            }
        }
        std::filesystem::create_directories(output);

        ct::Cloud::Ptr model;
        if (model_path.empty()) {
            const auto generated = makeCapScrew();
            const auto template_path = output / "screw_template.ply";
            saveBinaryPly(template_path, *generated);
            model = loadPly(template_path);
            expect(model->size() == generated->size(), "生成的螺丝 PLY 读回后点数不一致");
            std::cout << "使用生成的螺丝模板 " << template_path << "，" << model->size() << " 点\n";
        } else {
            model = loadPly(model_path);
            std::cout << "读取螺丝 PLY " << model_path << "，" << model->size() << " 点\n";
        }
        if (!keep_origin)
            alignScrewToX(*model);

        const Bounds model_bounds = boundsOf(*model);
        const float model_length = model_bounds.max_pt.x() - model_bounds.min_pt.x();
        std::cout << std::fixed << std::setprecision(2)
                  << "模板范围 x[" << model_bounds.min_pt.x() << ", " << model_bounds.max_pt.x()
                  << "] y[" << model_bounds.min_pt.y() << ", " << model_bounds.max_pt.y()
                  << "] z[" << model_bounds.min_pt.z() << ", " << model_bounds.max_pt.z()
                  << "] mm\n";
        expect(model_length > 5.0f, "模板最长边过短。示例按毫米放置；若点云以米存储，请先乘 1000");

        const StackScene stack = placeScrews(*model, aim_height);
        const std::vector<ScrewPlacement>& placements = stack.placements;
        const ct::Cloud::Ptr box = stack.box;
        const Eigen::Vector3f aim = stack.frame_a.translation();
        expect(placements.size() == 16, "盒子里应放十六颗螺丝");
        const ct::Cloud::Ptr scene = makeScene(*model, placements, *box);

        const Eigen::Vector3f box_center = stack.fixed_center;
        expect((aim - (box_center + Eigen::Vector3f(0.0f, 0.0f, aim_height))).norm() < 1.0e-3f,
               "坐标系 A 应出现在固定场景的盒子中心正上方");

        std::vector<Eigen::Affine3f> poses;
        poses.reserve(placements.size());
        float largest_roll_change = 0.0f;
        std::cout << std::fixed << std::setprecision(2)
                  << "坐标系 A  x=" << aim.x() << " y=" << aim.y() << " z=" << aim.z()
                  << "  在盒子中心上方 " << aim_height << " mm，Z 朝上\n";
        std::cout << "还没有坐标系 A 时的固定位姿（yaw pitch roll 是摆放角度）\n";
        for (const auto& placement : placements) {
            const Eigen::Vector3f origin = placement.fixed_origin;
            std::cout << "  " << placement.name
                      << "  x=" << origin.x() << " y=" << origin.y() << " z=" << origin.z()
                      << " yaw=" << placement.yaw_deg
                      << " pitch=" << placement.pitch_deg
                      << " roll=" << placement.fixed_roll_deg
                      << (placement.upper ? "  上层" : "  下层")
                      << (placement.covered ? "  期望压住" : "  期望未压住") << "\n";
        }
        std::cout << "加入坐标系 A 之后，只绕 X 轴转过的角度\n";
        const Eigen::Vector3f higher_aim = box_center + Eigen::Vector3f(0.0f, 0.0f, aim_height * 2.0f);
        for (const auto& placement : placements) {
            poses.push_back(placement.pose);
            const Eigen::Vector3f origin = placement.pose.translation();
            Eigen::Affine3f fixed_pose = Eigen::Affine3f::Identity();
            fixed_pose.linear() = placement.fixed_rotation;
            fixed_pose.translation() = placement.fixed_origin;
            float higher_roll = 0.0f;
            rollAroundXToward(fixed_pose, higher_aim, higher_roll);
            largest_roll_change = std::max(largest_roll_change, std::abs(higher_roll - placement.roll_deg));
            std::cout << "  " << placement.name
                      << "  x=" << origin.x() << " y=" << origin.y() << " z=" << origin.z()
                      << " yaw=" << placement.yaw_deg
                      << " pitch=" << placement.pitch_deg
                      << " fixed_roll=" << placement.fixed_roll_deg
                      << " x_roll=" << placement.roll_deg
                      << (placement.upper ? "  上层" : "  下层") << "\n";
        }
        expect(largest_roll_change > 2.0f, "坐标系 A 升高后，绕 X 轴的抓取角应发生变化");

        ct::OverlapParameters parameters = ct::RemoveOverlappedObjects::presetLite(ct::LengthUnit::Millimeter);
        parameters.depth_axis = ct::DepthAxis::NegZ;
        parameters.pixel_size = 1.0f;
        parameters.pixel_size_mode = ct::PixelSizeMode::Manual;
        parameters.overlap_ratio_threshold = 0.30f;
        parameters.depth_margin = 1.0f;
        parameters.scene_removal_radius = 3.0f;
        parameters.projection_policy = ct::ProjectionPolicy::CoveredByCloser;
        parameters.sort_mode = ct::OverlapSortMode::NearestCamera;

        const ct::OverlapFilterResult result =
            ct::RemoveOverlappedObjects(parameters).filter(model, poses, scene);

        std::cout << "压叠结果  像素 " << result.used_pixel_size << " mm，阈值 0.30\n";
        expect(result.objects.size() == placements.size(), "结果数量与螺丝数量不一致");
        for (size_t i = 0; i < result.objects.size(); ++i) {
            const auto& object = result.objects[i];
            std::cout << "  [" << object.index << "] " << placements[i].name
                      << "  ratio=" << std::setprecision(3) << object.overlap_ratio
                      << (object.kept ? "  未压住" : "  压住")
                      << "  covered_by=" << object.covered_by
                      << "  depth=" << std::setprecision(2) << object.depth << "\n";
            expect(object.valid, placements[i].name + " 无效");
            expect(object.kept != placements[i].covered, placements[i].name + " 的压叠判断与期望不一致");
            if (placements[i].covered)
                expect(object.covered_by >= 0, placements[i].name + " 应被另一颗螺丝压住，而不是被盒子压住");
            else
                expect(object.overlap_ratio < 0.30f, placements[i].name + " 未压住但比例超过阈值");
        }

        std::cout << "保留顺序（靠近相机的在前）:";
        for (int index : result.kept_order)
            std::cout << " " << placements[static_cast<size_t>(index)].name;
        std::cout << "\n去掉:";
        for (int index : result.removed)
            std::cout << " " << placements[static_cast<size_t>(index)].name;
        std::cout << "\n";

        if (!result.kept_order.empty()) {
            expect(placements[static_cast<size_t>(result.kept_order.front())].upper,
                   "靠近相机的第一颗应是上层螺丝");
        }

        showFixedPoses(*model, result, placements, stack.fixed_box, output);
        showWithVtk(result, placements, box, stack.frame_a, aim_height, output, show);
        const auto screenshot_size = std::filesystem::file_size(output / "screw_stack.png");
        const auto before_size = std::filesystem::file_size(output / "screw_stack_before_A_poses.png");
        expect(screenshot_size > 1000, "VTK 截图没有写出有效图像");
        expect(before_size > 1000, "固定位姿截图没有写出有效图像");

        if (g_failures != 0) {
            std::cerr << g_failures << " 项检查未通过\n";
            return 1;
        }
        std::cout << "螺丝堆叠检查通过。绿色是未压住的螺丝，红色是被压住的螺丝。\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
}
