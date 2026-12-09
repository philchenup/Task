/**
 * @file remove_overlapped_objects.h
 * @brief 去除被压叠物体。对应梅卡曼德 1.8.1 的三个步骤：
 *        去除被压叠的物体（易用版）、去除被压叠的物体 V2、去除被压叠的物体。
 *
 * 输入为 ct::Cloud 模板、每个模板的位姿，以及可选的场景点云。
 * 输出为过滤后的位姿、点云和压叠比例，并可按场景中心距离或相机距离排序。
 *
 * 长度参数与点云使用同一单位。结构体里的默认值和 preset*(Millimeter)
 * 按 1.8.1 文档的毫米默认值填写。点云若以米存储，使用 LengthUnit::Meter 的预置。
 */
#ifndef CT_VISION_REMOVE_OVERLAPPED_OBJECTS_H
#define CT_VISION_REMOVE_OVERLAPPED_OBJECTS_H

#include "base/cloud.h"

#include <opencv2/core.hpp>

#include <Eigen/Geometry>

#include <vector>

namespace ct
{

/**
 * 易用版与两个投影步骤都把点云投到垂直于相机光轴的平面上。
 * 包围盒步骤在物体位姿坐标系里把长方体切成小正方体。
 */
enum class OverlapMethod
{
    /// 易用版。正交投影。压叠比例 = 物体上方点云的投影面积 / 模板投影面积。
    ProjectionLite,
    /// V2 投影。支持正交投影和透视投影，可降采样、膨胀。
    ProjectionV2,
    /// 初版投影。正交投影，掩膜闭运算 + 深度图膨胀。
    ProjectionV1,
    /// V2 包围盒。小正方体边长 = 对角线比例 × 模板点云对角线。
    BoundingBoxV2,
    /// 初版包围盒。小正方体边长为固定分辨率。
    BoundingBoxV1
};

enum class LengthUnit
{
    Millimeter,
    Meter
};

enum class TemplateType
{
    /// 面模板，直接投影模板表面。
    Surface,
    /// 边缘模板。用模板包围盒表面参与投影，场景点云须是物体完整表面。
    Edge
};

enum class PixelSizeMode
{
    /// 用 pixel_size。不同种类物体时用这个。
    Manual,
    /// 用模板最近邻距离的中位数当作采样间隔。只适用于同一种物体。
    Auto
};

enum class ProjectionType
{
    Orthographic,
    Perspective
};

enum class HeightMode
{
    /// 半高取模板点相对位姿原点的最大绝对值。
    FromCloud,
    /// 使用 specified_height，且不再沿 Z 膨胀。
    Specified
};

/**
 * 投影法如何累计“重叠像素”。
 * 易用版的定义是物体上方的点。字面意义上的掩膜相交会把上下两件一起删掉。
 */
enum class ProjectionPolicy
{
    /// 该像素上存在更靠近相机的其他物体或场景点，才计入压叠。
    CoveredByCloser,
    /// 掩膜相交即计入，不区分上下。场景点不参与，避免料框底面把所有物体都判成重叠。
    SymmetricMask
};

/**
 * 包围盒重叠体素怎么计。
 * 文档中的体积比不区分上下；OnlyCovered 只统计被更靠近相机的包围盒盖住的体素。
 */
enum class BoundingBoxPolicy
{
    AnyIntersection,
    OnlyCovered
};

/**
 * 过滤结果的排序。数值更小的排在前面，Descending 相反。
 * 相等时保持输入顺序。
 */
enum class OverlapSortMode
{
    None,
    /// 物体位姿原点到场景点云中心的距离，近的在前。
    DistanceToSceneCenter,
    DistanceToSceneCenterDescending,
    /// 沿相机光轴的深度，距离相机近的在前。
    NearestCamera,
    FarthestCamera,
    /// 压叠比例小的在前，优先抓更干净的物体。
    OverlapRatioAscending,
    OverlapRatioDescending,
    /// 先按压叠比例从小到大，再按距离相机从近到远。
    GraspPriority,
    /// 到位姿参考点 reference_point 的距离。
    DistanceToReference,
    DistanceToReferenceDescending
};

/**
 * 相机光轴。PosZ 表示深度坐标越大离相机越远，这是相机坐标系的常用约定。
 * 机械臂世界系里 Z 朝上、相机在上方时，用 NegZ。
 */
enum class DepthAxis
{
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ
};

struct OverlapParameters
{
    OverlapMethod method = OverlapMethod::ProjectionLite;
    float overlap_ratio_threshold = 0.30f;

    TemplateType template_type = TemplateType::Surface;
    PixelSizeMode pixel_size_mode = PixelSizeMode::Manual;
    /// 一个像素对应的长度。易用版默认 2.5 mm，建议与模板采样间隔一致。
    float pixel_size = 2.5f;
    /// 物体周围该距离内的场景点先去掉，再参与压叠判断。默认 3 mm。
    float scene_removal_radius = 3.0f;
    /// 覆盖点至少比物体表面更近这么多，才算压在上面。用来压住共面噪声。默认 1 mm。
    float depth_margin = 1.0f;

    ProjectionType projection_type = ProjectionType::Orthographic;
    ProjectionPolicy projection_policy = ProjectionPolicy::CoveredByCloser;
    /// V2 投影膨胀核。1 表示不膨胀。
    int dilation_kernel_size = 1;
    /// V2 透视投影降采样。2 表示 100×100 收成 50×50。
    int downsample_factor = 2;
    /// V2 正交投影：参考长度上的像素数。默认 500 像素 / 1 m。
    float orthographic_resolution = 500.0f;
    /// 与 orthographic_resolution 配套的参考长度。毫米点云为 1000，米点云为 1。
    float resolution_reference_length = 1000.0f;
    /// 初版投影：掩膜闭运算核，默认在预置里设为 3。
    int mask_close_kernel = 1;
    /// 初版投影：深度图膨胀核，默认在预置里设为 4。
    int depth_dilate_kernel = 1;

    /// 透视投影内参。fx <= 0 时按物体深度自动取，使一个像素在物体深度处约等于 pixel_size。
    /// 手动把 fx 设得很大时，模板点之间会留下空洞，需要同时加大膨胀核。
    float fx = 0.0f;
    float fy = 0.0f;

    HeightMode height_mode = HeightMode::FromCloud;
    /// 指定物体高度。默认 100 mm。仅包围盒，且 FromCloud 时不用它。
    float specified_height = 100.0f;
    /// 沿位姿 X/Y/Z 放大包围盒。默认 1、1、3。指定高度时不使用 expand_z。
    float expand_x = 1.0f;
    float expand_y = 1.0f;
    float expand_z = 3.0f;
    /// V2 包围盒。小正方体边长 = diagonal_ratio × 点云对角线。默认 2%。
    float diagonal_ratio = 0.02f;
    /// 初版包围盒的小正方体边长。默认 3 mm。
    float leaf_size = 3.0f;
    BoundingBoxPolicy bounding_box_policy = BoundingBoxPolicy::AnyIntersection;
    int max_voxels_per_axis = 64;

    DepthAxis depth_axis = DepthAxis::PosZ;
    OverlapSortMode sort_mode = OverlapSortMode::None;
    Eigen::Vector3f reference_point = Eigen::Vector3f::Zero();

    /// 为 true 时在结果里保留每件物体的投影深度图和压叠掩膜。
    bool export_debug = false;
    int max_image_side = 2048;
};

struct ProjectionDebug
{
    int object_index = -1;
    cv::Mat object_depth;
    cv::Mat covering_depth;
    cv::Mat overlap_mask;
    float origin_u = 0.0f;
    float origin_v = 0.0f;
    float pixel_size = 0.0f;
};

struct ObjectOverlap
{
    int index = -1;
    /// 空模板或位姿不可逆时为 false，并且不会进入 kept_order。
    bool valid = false;
    /// 压叠比例未超过阈值。
    bool kept = false;
    float overlap_ratio = 0.0f;
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    /// 模板变换到场景后的点云。边缘模板这里仍是边缘点，不是包围盒采样。
    ct::Cloud::Ptr cloud;
    /// 位姿原点，包围盒和排序都用它当作物体中心。
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    /// 沿 depth_axis 的深度，越小离相机越近。
    float depth = 0.0f;
    float distance_to_scene_center = 0.0f;
    /// 投影像素边长，或包围盒小正方体边长。
    float sample_resolution = 0.0f;
    /// 贡献压叠最多的物体下标。-2 表示场景点，-1 表示没有。
    int covered_by = -1;
};

struct OverlapFilterResult
{
    /// 与输入位姿一一对应，顺序不变。
    std::vector<ObjectOverlap> objects;
    /// 保留物体在 objects 中的下标，已按 sort_mode 排序。
    std::vector<int> kept_order;
    /// valid 且被阈值去掉的下标，保持输入顺序。
    std::vector<int> removed;
    Eigen::Vector3f scene_center = Eigen::Vector3f::Zero();
    float used_pixel_size = 0.0f;
    OverlapMethod method = OverlapMethod::ProjectionLite;
    std::vector<ProjectionDebug> debug;

    std::vector<Eigen::Affine3f> keptPoses() const
    {
        std::vector<Eigen::Affine3f> poses;
        poses.reserve(kept_order.size());
        for (int index : kept_order)
            poses.push_back(objects[static_cast<size_t>(index)].pose);
        return poses;
    }

    std::vector<ct::Cloud::Ptr> keptClouds() const
    {
        std::vector<ct::Cloud::Ptr> clouds;
        clouds.reserve(kept_order.size());
        for (int index : kept_order)
            clouds.push_back(objects[static_cast<size_t>(index)].cloud);
        return clouds;
    }

    std::vector<float> keptOverlapRatios() const
    {
        std::vector<float> ratios;
        ratios.reserve(kept_order.size());
        for (int index : kept_order)
            ratios.push_back(objects[static_cast<size_t>(index)].overlap_ratio);
        return ratios;
    }
};

/**
 * 3D 精匹配之后的压叠过滤。
 *
 * 模板点在模板坐标系，位姿把模板变到场景坐标系：p_scene = pose * p_model。
 * 位姿原点应在物体中心，与梅卡曼德模板一致，包围盒以该原点为中心。
 * 场景点云可为空。空场景时只做物体和物体之间的压叠判断。
 */
class RemoveOverlappedObjects
{
public:
    RemoveOverlappedObjects() = default;
    explicit RemoveOverlappedObjects(OverlapParameters parameters)
        : parameters_(std::move(parameters))
    {}

    void setParameters(const OverlapParameters& parameters) { parameters_ = parameters; }
    const OverlapParameters& parameters() const { return parameters_; }

    static OverlapParameters presetLite(LengthUnit unit = LengthUnit::Millimeter);
    static OverlapParameters presetProjectionV2(LengthUnit unit = LengthUnit::Millimeter);
    static OverlapParameters presetProjectionV1(LengthUnit unit = LengthUnit::Millimeter);
    static OverlapParameters presetBoundingBoxV2(LengthUnit unit = LengthUnit::Millimeter);
    static OverlapParameters presetBoundingBoxV1(LengthUnit unit = LengthUnit::Millimeter);

    /// 同一个模板对应多组位姿，这是 3D 精匹配的常见输出。
    OverlapFilterResult filter(const ct::Cloud::ConstPtr& model,
                               const std::vector<Eigen::Affine3f>& poses,
                               const ct::Cloud::ConstPtr& scene = nullptr) const;

    /// 每个位姿使用自己的模板。models 与 poses 数量必须相同。
    OverlapFilterResult filter(const std::vector<ct::Cloud::ConstPtr>& models,
                               const std::vector<Eigen::Affine3f>& poses,
                               const ct::Cloud::ConstPtr& scene = nullptr) const;

    /// 按新的排序方式重排 kept_order，不重新计算压叠比例。
    static void sortKept(OverlapFilterResult& result,
                         OverlapSortMode mode,
                         const Eigen::Vector3f& reference = Eigen::Vector3f::Zero());

    /**
     * 场景点涂白，去掉的物体涂红，保留的物体按 kept_order 使用不同颜色。
     * 不修改 result 里的点云。
     */
    static ct::Cloud::Ptr colorize(const OverlapFilterResult& result,
                                   const ct::Cloud::ConstPtr& scene = nullptr,
                                   bool show_removed = true);

private:
    OverlapParameters parameters_;
};

} // namespace ct

#endif // CT_VISION_REMOVE_OVERLAPPED_OBJECTS_H
