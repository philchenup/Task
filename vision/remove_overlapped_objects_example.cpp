/**
 * @file remove_overlapped_objects_example.cpp
 * @brief 去除被压叠物体的调用示例，并用一组合成点云核对过滤结果。
 *
 * 点云单位是毫米，相机在原点，+Z 远离相机。模板是 40×40×20 mm 的盒子，
 * 位姿原点在盒子中心。
 *
 * 编译时把 CT_BASE_INCLUDE_DIR 指到含有 base/cloud.h 的目录：
 *   cmake -S vision -B build -DCT_BASE_INCLUDE_DIR=/path/to/include
 *   cmake --build build
 *   ./build/remove_overlapped_objects_example
 *
 * 每种算法会在 overlap-vis/ 写出 PNG 和 PLY。
 * 场景为白色，被去掉的物体为红色，保留的物体为其他颜色。
 * 斜视图和侧视图都把靠近相机的一侧画在上方。
 * 设置 OVERLAP_VIS_DIR 可以改输出目录。
 */

#include "remove_overlapped_objects.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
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

void finishCloud(ct::Cloud& cloud)
{
    cloud.width = static_cast<std::uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = true;
}

ct::PointXYZRGBN makePoint(float x, float y, float z)
{
    ct::PointXYZRGBN point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.normal_x = 0.0f;
    point.normal_y = 0.0f;
    point.normal_z = 0.0f;
    point.r = 200;
    point.g = 200;
    point.b = 200;
    return point;
}

ct::Cloud::Ptr makeBoxSurface(float half_x, float half_y, float half_z, float step)
{
    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    auto addFace = [&](int fixed_axis, float fixed_value) {
        const float ranges[3] = {half_x, half_y, half_z};
        const int a = (fixed_axis + 1) % 3;
        const int b = (fixed_axis + 2) % 3;
        for (float u = -ranges[a]; u <= ranges[a] + 1.0e-3f; u += step) {
            for (float v = -ranges[b]; v <= ranges[b] + 1.0e-3f; v += step) {
                float xyz[3] = {0.0f, 0.0f, 0.0f};
                xyz[fixed_axis] = fixed_value;
                xyz[a] = u;
                xyz[b] = v;
                cloud->push_back(makePoint(xyz[0], xyz[1], xyz[2]));
            }
        }
    };
    addFace(0, -half_x);
    addFace(0, half_x);
    addFace(1, -half_y);
    addFace(1, half_y);
    addFace(2, -half_z);
    addFace(2, half_z);
    finishCloud(*cloud);
    cloud->setId("box-surface");
    return cloud;
}

ct::Cloud::Ptr makeBoxEdges(float half_x, float half_y, float half_z, float step)
{
    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    const Eigen::Vector3f corners[8] = {
        {-half_x, -half_y, -half_z}, {half_x, -half_y, -half_z},
        {half_x, half_y, -half_z}, {-half_x, half_y, -half_z},
        {-half_x, -half_y, half_z}, {half_x, -half_y, half_z},
        {half_x, half_y, half_z}, {-half_x, half_y, half_z}
    };
    const int edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    for (const auto& edge : edges) {
        const Eigen::Vector3f delta = corners[edge[1]] - corners[edge[0]];
        const int count = std::max(1, static_cast<int>(std::ceil(delta.norm() / step)));
        for (int i = 0; i <= count; ++i) {
            const Eigen::Vector3f point = corners[edge[0]] + delta * (static_cast<float>(i) / count);
            cloud->push_back(makePoint(point.x(), point.y(), point.z()));
        }
    }
    finishCloud(*cloud);
    cloud->setId("box-edge");
    return cloud;
}

void appendCloud(ct::Cloud& dest, const ct::Cloud& src)
{
    dest.points.insert(dest.points.end(), src.points.begin(), src.points.end());
    finishCloud(dest);
}

void appendTransformed(ct::Cloud& dest, const ct::Cloud& model, const Eigen::Affine3f& pose)
{
    for (const auto& point : model.points) {
        const Eigen::Vector3f transformed = pose * Eigen::Vector3f(point.x, point.y, point.z);
        dest.push_back(makePoint(transformed.x(), transformed.y(), transformed.z()));
    }
}

ct::Cloud::Ptr makePlane(float x0, float x1, float y0, float y1, float z, float step)
{
    auto cloud = ct::Cloud::Ptr(new ct::Cloud);
    for (float x = x0; x <= x1 + 1.0e-3f; x += step) {
        for (float y = y0; y <= y1 + 1.0e-3f; y += step)
            cloud->push_back(makePoint(x, y, z));
    }
    finishCloud(*cloud);
    return cloud;
}

Eigen::Affine3f poseAt(float x, float y, float z)
{
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    pose.translation() = Eigen::Vector3f(x, y, z);
    return pose;
}

void printResult(const std::string& title, const ct::OverlapFilterResult& result)
{
    std::cout << title << "\n";
    for (const auto& object : result.objects) {
        std::cout << "  [" << object.index << "] ratio=" << object.overlap_ratio
                  << " kept=" << object.kept
                  << " depth=" << object.depth
                  << " dist=" << object.distance_to_scene_center
                  << " covered_by=" << object.covered_by << "\n";
    }
    std::cout << "  kept order:";
    for (int index : result.kept_order)
        std::cout << " " << index;
    std::cout << "\n";
}

std::filesystem::path visualizationDirectory()
{
    const char* env = std::getenv("OVERLAP_VIS_DIR");
    const std::filesystem::path dir = env && env[0] != '\0' ? env : "overlap-vis";
    std::filesystem::create_directories(dir);
    return dir;
}

void saveColoredPly(const std::filesystem::path& path, const ct::Cloud& cloud)
{
    std::ofstream out(path);
    if (!out)
        throw std::runtime_error("cannot write " + path.string());
    out << "ply\nformat ascii 1.0\n";
    out << "element vertex " << cloud.points.size() << "\n";
    out << "property float x\nproperty float y\nproperty float z\n";
    out << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    out << std::fixed << std::setprecision(4);
    for (const auto& point : cloud.points) {
        out << point.x << " " << point.y << " " << point.z << " "
            << static_cast<int>(point.r) << " " << static_cast<int>(point.g) << " "
            << static_cast<int>(point.b) << "\n";
    }
}

template <typename Project>
cv::Mat renderProjection(const ct::Cloud& cloud, int width, int height, Project project)
{
    struct Sample
    {
        float u;
        float v;
        float depth;
        cv::Vec3b bgr;
    };
    std::vector<Sample> samples;
    samples.reserve(cloud.points.size());
    for (const auto& point : cloud.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            continue;
        const std::pair<float, float> uv = project(point);
        samples.push_back(Sample{uv.first, uv.second, point.z, cv::Vec3b(point.b, point.g, point.r)});
    }

    cv::Mat image(height, width, CV_8UC3, cv::Scalar(32, 32, 32));
    if (samples.empty())
        return image;

    float umin = samples.front().u;
    float umax = umin;
    float vmin = samples.front().v;
    float vmax = vmin;
    for (const Sample& sample : samples) {
        umin = std::min(umin, sample.u);
        umax = std::max(umax, sample.u);
        vmin = std::min(vmin, sample.v);
        vmax = std::max(vmax, sample.v);
    }
    const float pad_u = std::max((umax - umin) * 0.08f, 1.0f);
    const float pad_v = std::max((vmax - vmin) * 0.08f, 1.0f);
    umin -= pad_u;
    umax += pad_u;
    vmin -= pad_v;
    vmax += pad_v;
    const float span_u = std::max(umax - umin, 1.0f);
    const float span_v = std::max(vmax - vmin, 1.0f);
    // 深度大的先画，靠近相机的点留在上面。
    std::sort(samples.begin(), samples.end(), [](const Sample& a, const Sample& b) {
        return a.depth > b.depth;
    });
    for (const Sample& sample : samples) {
        const int col = std::clamp(static_cast<int>((sample.u - umin) / span_u * static_cast<float>(width - 1)), 0, width - 1);
        const int row = std::clamp(static_cast<int>((vmax - sample.v) / span_v * static_cast<float>(height - 1)), 0, height - 1);
        cv::circle(image, cv::Point(col, row), 2, cv::Scalar(sample.bgr), cv::FILLED, cv::LINE_AA);
    }
    return image;
}

cv::Mat addCaption(const cv::Mat& image, const std::string& text)
{
    const int text_width = static_cast<int>(text.size()) * 9 + 16;
    const int width = std::max(image.cols, text_width);
    cv::Mat canvas(image.rows, width, image.type(), cv::Scalar(18, 18, 18));
    if (!image.empty())
        image.copyTo(canvas(cv::Rect(0, 0, image.cols, image.rows)));
    cv::Mat out;
    cv::copyMakeBorder(canvas, out, 0, 28, 0, 0, cv::BORDER_CONSTANT, cv::Scalar(18, 18, 18));
    cv::putText(out, text, cv::Point(8, canvas.rows + 18), cv::FONT_HERSHEY_SIMPLEX, 0.48,
                cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
    return out;
}

cv::Mat renderRatioBars(const ct::OverlapFilterResult& result, int height)
{
    const int width = 320;
    const int row_height = 28;
    const int count = static_cast<int>(result.objects.size());
    const int rows = std::max(count, 1);
    cv::Mat image(std::max(height, 36 + rows * row_height), width, CV_8UC3, cv::Scalar(32, 32, 32));
    cv::putText(image, "overlap ratio", cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
    for (int i = 0; i < count; ++i) {
        const ct::ObjectOverlap& object = result.objects[static_cast<size_t>(i)];
        const int y = 40 + i * row_height;
        const int bar = static_cast<int>(std::clamp(object.overlap_ratio, 0.0f, 1.0f) * 120.0f);
        const cv::Scalar color = object.kept ? cv::Scalar(40, 170, 40) : cv::Scalar(40, 40, 220);
        cv::rectangle(image, cv::Rect(168, y - 12, 120, 14), cv::Scalar(55, 55, 55), cv::FILLED);
        cv::rectangle(image, cv::Rect(168, y - 12, std::max(bar, 2), 14), color, cv::FILLED);
        std::ostringstream label;
        label << std::fixed << std::setprecision(2)
              << object.index << (object.kept ? " keep " : " drop ") << object.overlap_ratio;
        cv::putText(image, label.str(), cv::Point(8, y), cv::FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv::LINE_AA);
    }
    return image;
}

cv::Mat renderMasks(const ct::OverlapFilterResult& result)
{
    if (result.debug.empty())
        return {};
    std::vector<cv::Mat> tiles;
    for (const ct::ProjectionDebug& debug : result.debug) {
        if (debug.overlap_mask.empty())
            continue;
        cv::Mat color(debug.overlap_mask.size(), CV_8UC3, cv::Scalar(24, 24, 24));
        for (int row = 0; row < debug.overlap_mask.rows; ++row) {
            for (int col = 0; col < debug.overlap_mask.cols; ++col) {
                const int value = debug.overlap_mask.at<std::uint8_t>(row, col);
                if (value >= 255)
                    color.at<cv::Vec3b>(row, col) = cv::Vec3b(40, 40, 230);
                else if (value > 0)
                    color.at<cv::Vec3b>(row, col) = cv::Vec3b(70, 170, 70);
            }
        }
        const int long_side = std::max(color.cols, color.rows);
        const int scale = std::max(1, 140 / std::max(long_side, 1));
        if (scale > 1)
            cv::resize(color, color, cv::Size(), scale, scale, cv::INTER_NEAREST);
        const ct::ObjectOverlap* object = nullptr;
        if (debug.object_index >= 0 && debug.object_index < static_cast<int>(result.objects.size()))
            object = &result.objects[static_cast<size_t>(debug.object_index)];
        std::ostringstream caption;
        caption << "mask " << debug.object_index;
        if (object)
            caption << (object->kept ? " keep " : " drop ") << std::fixed << std::setprecision(2) << object->overlap_ratio;
        tiles.push_back(addCaption(color, caption.str()));
    }
    if (tiles.empty())
        return {};
    int width = 0;
    int height = 0;
    for (const cv::Mat& tile : tiles) {
        width = std::max(width, tile.cols);
        height += tile.rows + 6;
    }
    cv::Mat canvas(height, width, CV_8UC3, cv::Scalar(18, 18, 18));
    int y = 0;
    for (const cv::Mat& tile : tiles) {
        tile.copyTo(canvas(cv::Rect(0, y, tile.cols, tile.rows)));
        y += tile.rows + 6;
    }
    return canvas;
}

cv::Mat fitHeight(const cv::Mat& image, int height)
{
    if (image.empty())
        return cv::Mat(height, 12, CV_8UC3, cv::Scalar(18, 18, 18));
    if (image.rows == height)
        return image;
    if (image.rows < height) {
        cv::Mat padded;
        cv::copyMakeBorder(image, padded, 0, height - image.rows, 0, 0, cv::BORDER_CONSTANT, cv::Scalar(18, 18, 18));
        return padded;
    }
    const int width = std::max(1, static_cast<int>(std::lround(image.cols * (static_cast<double>(height) / image.rows))));
    cv::Mat scaled;
    cv::resize(image, scaled, cv::Size(width, height), 0, 0, cv::INTER_AREA);
    return scaled;
}

cv::Mat visualize(const std::string& name, const ct::OverlapFilterResult& result, const ct::Cloud::ConstPtr& scene)
{
    const ct::Cloud::Ptr colored = ct::RemoveOverlappedObjects::colorize(result, scene, true);
    const int view_width = 460;
    const int view_height = 360;
    // 斜视图把 Z 画成竖直方向，叠在一起的物体能分开。v 越大越靠上，所以用 -Z。
    cv::Mat oblique = renderProjection(*colored, view_width, view_height, [](const ct::PointXYZRGBN& point) {
        return std::pair<float, float>{point.x + 0.55f * point.y, -point.z + 0.20f * point.y};
    });
    cv::Mat side = renderProjection(*colored, view_width, view_height, [](const ct::PointXYZRGBN& point) {
        return std::pair<float, float>{point.x, -point.z};
    });
    oblique = addCaption(oblique, "oblique, near camera at top");
    side = addCaption(side, "side X-Z, near camera at top");
    cv::Mat ratios = addCaption(renderRatioBars(result, view_height), "green kept, red removed");
    cv::Mat masks = renderMasks(result);

    const int row_height = oblique.rows;
    std::vector<cv::Mat> columns = {oblique, side, fitHeight(ratios, row_height)};
    if (!masks.empty())
        columns.push_back(fitHeight(masks, row_height));
    for (size_t i = 0; i < columns.size(); ++i)
        columns[i] = fitHeight(columns[i], row_height);
    cv::Mat row;
    cv::hconcat(columns, row);

    cv::Mat title(42, row.cols, CV_8UC3, cv::Scalar(18, 18, 18));
    cv::putText(title, name, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(245, 245, 245), 1, cv::LINE_AA);
    cv::Mat legend(28, row.cols, CV_8UC3, cv::Scalar(18, 18, 18));
    cv::putText(legend, "white: scene    red: removed    other colors: kept    mask red: covered pixels",
                cv::Point(12, 18), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(190, 190, 190), 1, cv::LINE_AA);
    cv::Mat panel;
    cv::vconcat(std::vector<cv::Mat>{title, row, legend}, panel);

    const std::filesystem::path dir = visualizationDirectory();
    const std::filesystem::path png = dir / (name + ".png");
    const std::filesystem::path ply = dir / (name + ".ply");
    if (!cv::imwrite(png.string(), panel))
        throw std::runtime_error("failed to write " + png.string());
    saveColoredPly(ply, *colored);
    std::cout << "  visualization: " << png.string() << "\n";
    return panel;
}

cv::Mat contactSheet(const std::vector<cv::Mat>& panels)
{
    if (panels.empty())
        return {};
    const int columns = 2;
    const int thumb_width = 760;
    std::vector<cv::Mat> thumbs;
    thumbs.reserve(panels.size());
    int thumb_height = 0;
    for (const cv::Mat& panel : panels) {
        const int height = std::max(1, static_cast<int>(std::lround(panel.rows * (static_cast<double>(thumb_width) / panel.cols))));
        cv::Mat thumb;
        cv::resize(panel, thumb, cv::Size(thumb_width, height), 0, 0, cv::INTER_AREA);
        thumb_height = std::max(thumb_height, thumb.rows);
        thumbs.push_back(thumb);
    }
    for (cv::Mat& thumb : thumbs)
        thumb = fitHeight(thumb, thumb_height);
    const int rows = static_cast<int>((thumbs.size() + columns - 1) / columns);
    cv::Mat sheet(rows * thumb_height, columns * thumb_width, CV_8UC3, cv::Scalar(12, 12, 12));
    for (size_t i = 0; i < thumbs.size(); ++i) {
        const int row = static_cast<int>(i) / columns;
        const int col = static_cast<int>(i) % columns;
        thumbs[i].copyTo(sheet(cv::Rect(col * thumb_width, row * thumb_height, thumbs[i].cols, thumbs[i].rows)));
    }
    return sheet;
}

} // namespace

int main()
{
    // 40×40×20 mm 的面模板，采样间隔 1.25 mm，比默认像素 2.5 mm 更密。
    const ct::Cloud::Ptr model = makeBoxSurface(20.0f, 20.0f, 10.0f, 1.25f);
    const Eigen::Affine3f bottom = poseAt(0.0f, 0.0f, 80.0f);
    const Eigen::Affine3f top = poseAt(0.0f, 0.0f, 60.0f);
    const Eigen::Affine3f side = poseAt(80.0f, 0.0f, 80.0f);

    ct::Cloud::Ptr scene(new ct::Cloud);
    appendTransformed(*scene, *model, bottom);
    appendTransformed(*scene, *model, top);
    appendTransformed(*scene, *model, side);
    auto floor = makePlane(-30.0f, 110.0f, -30.0f, 30.0f, 150.0f, 5.0f);
    appendCloud(*scene, *floor);

    ct::RemoveOverlappedObjects filter;
    std::vector<cv::Mat> panels;

    // 易用版：压在上面的保留，被挡住的去掉。料框底面在更远处，不应当成压叠。
    {
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.sort_mode = ct::OverlapSortMode::NearestCamera;
        parameters.export_debug = true;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("lite projection, nearest camera", result);
        panels.push_back(visualize("01-projection-lite", result, scene));
        expect(result.objects.size() == 3, "lite object count");
        expect(!result.objects[0].kept && result.objects[0].overlap_ratio > 0.80f, "bottom is covered");
        expect(result.objects[1].kept && result.objects[1].overlap_ratio < 0.05f, "top stays");
        expect(result.objects[2].kept && result.objects[2].overlap_ratio < 0.05f, "side stays");
        expect(result.kept_order.size() == 2 && result.kept_order[0] == 1 && result.kept_order[1] == 2,
               "nearest camera puts the top object first");

        ct::Cloud::Ptr colored = ct::RemoveOverlappedObjects::colorize(result, scene);
        expect(colored && colored->size() > scene->size(), "colorize keeps scene and objects");
    }

    // 没有上位姿时，场景里一块更近的板仍然会把下面的物体判成被压。
    {
        auto plate = makePlane(-15.0f, 15.0f, -15.0f, 15.0f, 50.0f, 1.25f);
        ct::Cloud::Ptr plate_scene(new ct::Cloud);
        appendTransformed(*plate_scene, *model, bottom);
        appendCloud(*plate_scene, *plate);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.export_debug = true;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(model, {bottom}, plate_scene);
        printResult("lite, unrecognized plate above", result);
        panels.push_back(visualize("02-projection-lite-scene-plate", result, plate_scene));
        expect(!result.objects[0].kept && result.objects[0].overlap_ratio > 0.40f, "plate covers the object");
        expect(result.objects[0].covered_by == -2, "cover source is the scene");
    }

    // 左右错开 10 mm，上方物体只挡住约 1/4。阈值 0.30 保留，0.10 去掉。
    {
        const Eigen::Affine3f lower = poseAt(0.0f, 0.0f, 80.0f);
        const Eigen::Affine3f upper = poseAt(30.0f, 0.0f, 65.0f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.overlap_ratio_threshold = 0.50f;
        parameters.sort_mode = ct::OverlapSortMode::OverlapRatioAscending;
        parameters.export_debug = true;
        filter.setParameters(parameters);
        // 不传入整幅堆叠场景，避免场景里另一件完全压住的物体把比例抬到 1。
        ct::OverlapFilterResult result = filter.filter(model, {lower, upper}, nullptr);
        printResult("partial overlap, threshold 0.50", result);
        panels.push_back(visualize("03-projection-partial-keep", result, nullptr));
        expect(result.objects[0].kept && result.objects[1].kept, "partial overlap stays under 0.50");
        expect(result.objects[0].overlap_ratio > 0.20f && result.objects[0].overlap_ratio < 0.40f,
               "partial ratio is about a quarter of the footprint");
        expect(result.objects[1].overlap_ratio < 0.05f, "upper object is not covered");
        expect(result.kept_order.size() == 2 && result.kept_order[0] == 1, "smaller ratio is sorted first");

        parameters.overlap_ratio_threshold = 0.10f;
        parameters.sort_mode = ct::OverlapSortMode::None;
        filter.setParameters(parameters);
        result = filter.filter(model, {lower, upper}, nullptr);
        printResult("partial overlap, threshold 0.10", result);
        panels.push_back(visualize("04-projection-partial-remove", result, nullptr));
        expect(!result.objects[0].kept && result.objects[1].kept, "threshold 0.10 removes the lower object");
    }

    // 初版投影和 V2 正交投影同样保留上面的物体。
    {
        auto v1_parameters = ct::RemoveOverlappedObjects::presetProjectionV1();
        v1_parameters.export_debug = true;
        filter.setParameters(v1_parameters);
        const ct::OverlapFilterResult v1 = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v1", v1);
        panels.push_back(visualize("05-projection-v1", v1, scene));
        expect(!v1.objects[0].kept && v1.objects[1].kept && v1.objects[2].kept, "v1 keeps the upper object");

        auto v2 = ct::RemoveOverlappedObjects::presetProjectionV2();
        v2.projection_type = ct::ProjectionType::Orthographic;
        v2.orthographic_resolution = 400.0f;
        v2.export_debug = true;
        filter.setParameters(v2);
        const ct::OverlapFilterResult ortho = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v2 orthographic", ortho);
        panels.push_back(visualize("06-projection-v2-orthographic", ortho, scene));
        expect(!ortho.objects[0].kept && ortho.objects[1].kept && ortho.objects[2].kept, "v2 ortho keeps the upper object");

        v2.projection_type = ct::ProjectionType::Perspective;
        v2.export_debug = true;
        filter.setParameters(v2);
        const ct::OverlapFilterResult perspective = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v2 perspective", perspective);
        panels.push_back(visualize("07-projection-v2-perspective", perspective, scene));
        expect(!perspective.objects[0].kept && perspective.objects[1].kept && perspective.objects[2].kept,
               "v2 perspective keeps the upper object");
    }

    // 对称掩膜相交不区分上下，叠在一起的两件都会被去掉。
    {
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.projection_policy = ct::ProjectionPolicy::SymmetricMask;
        parameters.export_debug = true;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("symmetric mask", result);
        panels.push_back(visualize("08-projection-symmetric", result, scene));
        expect(!result.objects[0].kept && !result.objects[1].kept && result.objects[2].kept,
               "symmetric overlap removes both stacked objects");
    }

    // 边缘模板走包围盒表面，仍然能认出被压住的那一件。
    {
        const ct::Cloud::Ptr edges = makeBoxEdges(20.0f, 20.0f, 10.0f, 2.5f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.template_type = ct::TemplateType::Edge;
        parameters.export_debug = true;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(edges, {bottom, top, side}, scene);
        printResult("edge template", result);
        panels.push_back(visualize("09-projection-edge", result, scene));
        expect(!result.objects[0].kept && result.objects[1].kept && result.objects[2].kept,
               "edge template removes the covered object");
    }

    // V2 包围盒：Z 放大 3 倍后，上下两件的体积重叠约 2/3，侧面那件保留。
    {
        filter.setParameters(ct::RemoveOverlappedObjects::presetBoundingBoxV2());
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("bounding box v2", result);
        panels.push_back(visualize("10-bounding-box-v2", result, scene));

        filter.setParameters(ct::RemoveOverlappedObjects::presetBoundingBoxV1());
        const ct::OverlapFilterResult box_v1 = filter.filter(model, {bottom, top, side}, scene);
        printResult("bounding box v1", box_v1);
        panels.push_back(visualize("11-bounding-box-v1", box_v1, scene));
        expect(result.objects[0].overlap_ratio > 0.55f && result.objects[0].overlap_ratio < 0.80f, "bottom box ratio");
        expect(result.objects[1].overlap_ratio > 0.55f && result.objects[1].overlap_ratio < 0.80f, "top box ratio");
        expect(!result.objects[0].kept && !result.objects[1].kept && result.objects[2].kept,
               "expanded boxes remove both stacked objects");

        auto covered = ct::RemoveOverlappedObjects::presetBoundingBoxV2();
        covered.bounding_box_policy = ct::BoundingBoxPolicy::OnlyCovered;
        filter.setParameters(covered);
        const ct::OverlapFilterResult lower_only = filter.filter(model, {bottom, top, side}, nullptr);
        printResult("bounding box only covered", lower_only);
        panels.push_back(visualize("12-bounding-box-only-covered", lower_only, nullptr));
        expect(!lower_only.objects[0].kept && lower_only.objects[1].kept && lower_only.objects[2].kept,
               "only-covered policy keeps the upper box");

        auto specified = ct::RemoveOverlappedObjects::presetBoundingBoxV1();
        specified.height_mode = ct::HeightMode::Specified;
        specified.specified_height = 20.0f;
        specified.overlap_ratio_threshold = 0.30f;
        filter.setParameters(specified);
        const ct::OverlapFilterResult touching = filter.filter(model, {bottom, top}, nullptr);
        printResult("specified height, boxes touch", touching);
        panels.push_back(visualize("13-bounding-box-specified-height", touching, nullptr));
        expect(touching.objects[0].kept && touching.objects[1].kept, "touching boxes are not overlapped");
        expect(touching.objects[0].overlap_ratio < 0.05f, "shared face is not an overlapping volume");
    }

    // 按场景中心距离排序，近的在前。场景中心放在 (0, 0, 200)。
    {
        ct::Cloud::Ptr center_scene = makePlane(-2.0f, 2.0f, -2.0f, 2.0f, 200.0f, 2.0f);
        const Eigen::Affine3f near_center = poseAt(0.0f, 0.0f, 80.0f);
        const Eigen::Affine3f far_center = poseAt(100.0f, 0.0f, 50.0f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.sort_mode = ct::OverlapSortMode::DistanceToSceneCenter;
        filter.setParameters(parameters);
        ct::OverlapFilterResult result = filter.filter(model, {near_center, far_center}, center_scene);
        printResult("distance to scene center", result);
        expect(result.kept_order.size() == 2 && result.kept_order[0] == 0 && result.kept_order[1] == 1,
               "closer to the scene center comes first");

        ct::RemoveOverlappedObjects::sortKept(result, ct::OverlapSortMode::NearestCamera);
        expect(result.kept_order.size() == 2 && result.kept_order[0] == 1 && result.kept_order[1] == 0,
               "re-sort by camera distance without recomputing overlap");

        parameters.sort_mode = ct::OverlapSortMode::DistanceToReference;
        parameters.reference_point = Eigen::Vector3f(100.0f, 0.0f, 50.0f);
        filter.setParameters(parameters);
        result = filter.filter(model, {near_center, far_center}, center_scene);
        expect(result.kept_order.size() == 2 && result.kept_order[0] == 1, "reference point sort");
    }

    // 自动像素尺寸取采样间隔。两种差得很远的模板会拒绝自动模式。
    {
        const ct::Cloud::Ptr coarse = makeBoxSurface(20.0f, 20.0f, 10.0f, 2.5f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.pixel_size_mode = ct::PixelSizeMode::Auto;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(coarse, {side}, scene);
        printResult("auto pixel size", result);
        expect(result.used_pixel_size > 2.0f && result.used_pixel_size < 3.2f, "auto pixel follows the sample step");
        expect(result.objects[0].kept, "isolated object is kept");

        const ct::Cloud::Ptr fine = makeBoxSurface(10.0f, 10.0f, 5.0f, 1.0f);
        bool rejected = false;
        try {
            filter.filter({coarse, fine}, {bottom, side}, scene);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        expect(rejected, "mixed templates cannot use automatic pixel size");
    }

    // 每个位姿各带一块模板。
    {
        const ct::Cloud::Ptr small_model = makeBoxSurface(10.0f, 10.0f, 5.0f, 1.25f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter({model, small_model}, {side, poseAt(-80.0f, 0.0f, 80.0f)}, scene);
        expect(result.kept_order.size() == 2, "two different templates are both kept when separated");
    }

    expect(filter.filter(model, {}, scene).objects.empty(), "no poses gives an empty result");
    bool threw = false;
    try {
        const std::vector<ct::Cloud::ConstPtr> one_model{model};
        filter.filter(one_model, {bottom, top}, scene);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    expect(threw, "mismatched model and pose counts throw");

    const cv::Mat sheet = contactSheet(panels);
    const std::filesystem::path sheet_path = visualizationDirectory() / "00-all-algorithms.png";
    expect(!sheet.empty() && cv::imwrite(sheet_path.string(), sheet), "write algorithm contact sheet");
    std::cout << "  visualization: " << sheet_path.string() << "\n";

    if (g_failures != 0) {
        std::cerr << g_failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "all overlap checks passed\n";
    return 0;
}
