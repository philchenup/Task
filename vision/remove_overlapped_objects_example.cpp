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
 */

#include "remove_overlapped_objects.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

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

    // 易用版：压在上面的保留，被挡住的去掉。料框底面在更远处，不应当成压叠。
    {
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.sort_mode = ct::OverlapSortMode::NearestCamera;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("lite projection, nearest camera", result);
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
        filter.setParameters(ct::RemoveOverlappedObjects::presetLite());
        const ct::OverlapFilterResult result = filter.filter(model, {bottom}, plate_scene);
        printResult("lite, unrecognized plate above", result);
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
        filter.setParameters(parameters);
        // 不传入整幅堆叠场景，避免场景里另一件完全压住的物体把比例抬到 1。
        ct::OverlapFilterResult result = filter.filter(model, {lower, upper}, nullptr);
        printResult("partial overlap, threshold 0.50", result);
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
        expect(!result.objects[0].kept && result.objects[1].kept, "threshold 0.10 removes the lower object");
    }

    // 初版投影和 V2 正交投影同样保留上面的物体。
    {
        filter.setParameters(ct::RemoveOverlappedObjects::presetProjectionV1());
        const ct::OverlapFilterResult v1 = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v1", v1);
        expect(!v1.objects[0].kept && v1.objects[1].kept && v1.objects[2].kept, "v1 keeps the upper object");

        auto v2 = ct::RemoveOverlappedObjects::presetProjectionV2();
        v2.projection_type = ct::ProjectionType::Orthographic;
        v2.orthographic_resolution = 400.0f;
        filter.setParameters(v2);
        const ct::OverlapFilterResult ortho = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v2 orthographic", ortho);
        expect(!ortho.objects[0].kept && ortho.objects[1].kept && ortho.objects[2].kept, "v2 ortho keeps the upper object");

        v2.projection_type = ct::ProjectionType::Perspective;
        filter.setParameters(v2);
        const ct::OverlapFilterResult perspective = filter.filter(model, {bottom, top, side}, scene);
        printResult("projection v2 perspective", perspective);
        expect(!perspective.objects[0].kept && perspective.objects[1].kept && perspective.objects[2].kept,
               "v2 perspective keeps the upper object");
    }

    // 对称掩膜相交不区分上下，叠在一起的两件都会被去掉。
    {
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.projection_policy = ct::ProjectionPolicy::SymmetricMask;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("symmetric mask", result);
        expect(!result.objects[0].kept && !result.objects[1].kept && result.objects[2].kept,
               "symmetric overlap removes both stacked objects");
    }

    // 边缘模板走包围盒表面，仍然能认出被压住的那一件。
    {
        const ct::Cloud::Ptr edges = makeBoxEdges(20.0f, 20.0f, 10.0f, 2.5f);
        auto parameters = ct::RemoveOverlappedObjects::presetLite();
        parameters.template_type = ct::TemplateType::Edge;
        filter.setParameters(parameters);
        const ct::OverlapFilterResult result = filter.filter(edges, {bottom, top, side}, scene);
        printResult("edge template", result);
        expect(!result.objects[0].kept && result.objects[1].kept && result.objects[2].kept,
               "edge template removes the covered object");
    }

    // V2 包围盒：Z 放大 3 倍后，上下两件的体积重叠约 2/3，侧面那件保留。
    {
        filter.setParameters(ct::RemoveOverlappedObjects::presetBoundingBoxV2());
        const ct::OverlapFilterResult result = filter.filter(model, {bottom, top, side}, scene);
        printResult("bounding box v2", result);
        expect(result.objects[0].overlap_ratio > 0.55f && result.objects[0].overlap_ratio < 0.80f, "bottom box ratio");
        expect(result.objects[1].overlap_ratio > 0.55f && result.objects[1].overlap_ratio < 0.80f, "top box ratio");
        expect(!result.objects[0].kept && !result.objects[1].kept && result.objects[2].kept,
               "expanded boxes remove both stacked objects");

        auto covered = ct::RemoveOverlappedObjects::presetBoundingBoxV2();
        covered.bounding_box_policy = ct::BoundingBoxPolicy::OnlyCovered;
        filter.setParameters(covered);
        const ct::OverlapFilterResult lower_only = filter.filter(model, {bottom, top, side}, nullptr);
        printResult("bounding box only covered", lower_only);
        expect(!lower_only.objects[0].kept && lower_only.objects[1].kept && lower_only.objects[2].kept,
               "only-covered policy keeps the upper box");

        auto specified = ct::RemoveOverlappedObjects::presetBoundingBoxV1();
        specified.height_mode = ct::HeightMode::Specified;
        specified.specified_height = 20.0f;
        specified.overlap_ratio_threshold = 0.30f;
        filter.setParameters(specified);
        const ct::OverlapFilterResult touching = filter.filter(model, {bottom, top}, nullptr);
        printResult("specified height, boxes touch", touching);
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

    if (g_failures != 0) {
        std::cerr << g_failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "all overlap checks passed\n";
    return 0;
}
