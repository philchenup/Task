#include "remove_overlapped_objects.h"

#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace ct
{
namespace
{

constexpr float kEmptyDepth = 1.0e30f;
constexpr float kValidDepth = 1.0e29f;

struct AxisMap
{
    int u = 0;
    int v = 1;
    int d = 2;
    float farther_sign = 1.0f;
};

struct Extent
{
    Eigen::Vector3f min_pt = Eigen::Vector3f::Zero();
    Eigen::Vector3f max_pt = Eigen::Vector3f::Zero();
    Eigen::Vector3f half = Eigen::Vector3f::Zero();
    float diagonal = 0.0f;
    bool ok = false;
};

struct Obb
{
    Eigen::Affine3f pose = Eigen::Affine3f::Identity();
    Eigen::Affine3f world_to_model = Eigen::Affine3f::Identity();
    Eigen::Vector3f half = Eigen::Vector3f::Zero();
    float depth = 0.0f;
    float leaf = 0.0f;
    bool valid = false;
};

struct Grid
{
    float origin_u = 0.0f;
    float origin_v = 0.0f;
    float pixel = 1.0f;
    cv::Mat depth;
    cv::Mat owner;
};

struct RatioAcc
{
    int mask = 0;
    int hit = 0;
    std::unordered_map<int, int> votes;
};

float unitLength(LengthUnit unit, float millimeter)
{
    return unit == LengthUnit::Meter ? millimeter * 0.001f : millimeter;
}

AxisMap makeAxis(DepthAxis axis)
{
    switch (axis) {
    case DepthAxis::PosX: return {1, 2, 0, 1.0f};
    case DepthAxis::NegX: return {1, 2, 0, -1.0f};
    case DepthAxis::PosY: return {0, 2, 1, 1.0f};
    case DepthAxis::NegY: return {0, 2, 1, -1.0f};
    case DepthAxis::NegZ: return {0, 1, 2, -1.0f};
    case DepthAxis::PosZ:
    default: return {0, 1, 2, 1.0f};
    }
}

float coord(const PointXYZRGBN& point, int axis)
{
    if (axis == 0) return point.x;
    if (axis == 1) return point.y;
    return point.z;
}

float depthOf(const Eigen::Vector3f& point, const AxisMap& axis)
{
    return axis.farther_sign * point[axis.d];
}

bool finitePoint(const PointXYZRGBN& point)
{
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool poseUsable(const Eigen::Affine3f& pose)
{
    return pose.matrix().allFinite() && std::abs(pose.linear().determinant()) > 1.0e-6f;
}

void finishCloud(Cloud& cloud)
{
    cloud.width = static_cast<std::uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = true;
}

void addPoint(Cloud& cloud, float x, float y, float z)
{
    PointXYZRGBN point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.normal_x = 0.0f;
    point.normal_y = 0.0f;
    point.normal_z = 0.0f;
    point.r = 255;
    point.g = 255;
    point.b = 255;
    cloud.push_back(point);
}

Cloud::Ptr transformCloud(const Cloud& model, const Eigen::Affine3f& pose)
{
    auto out = Cloud::Ptr(new Cloud);
    if (!model.empty()) {
        const pcl::PointCloud<PointXYZRGBN>& input = model;
        pcl::PointCloud<PointXYZRGBN>& output = *out;
        pcl::transformPointCloudWithNormals(input, output, pose.matrix());
    }
    finishCloud(*out);
    if (!model.id().isEmpty())
        out->setId(model.id());
    return out;
}

Extent extentOf(const Cloud& cloud)
{
    Extent extent;
    extent.min_pt.setConstant(std::numeric_limits<float>::infinity());
    extent.max_pt.setConstant(-std::numeric_limits<float>::infinity());
    for (const auto& point : cloud.points) {
        if (!finitePoint(point))
            continue;
        const Eigen::Vector3f p(point.x, point.y, point.z);
        extent.min_pt = extent.min_pt.cwiseMin(p);
        extent.max_pt = extent.max_pt.cwiseMax(p);
        extent.ok = true;
    }
    if (!extent.ok)
        return extent;
    extent.half.x() = std::max(std::abs(extent.min_pt.x()), std::abs(extent.max_pt.x()));
    extent.half.y() = std::max(std::abs(extent.min_pt.y()), std::abs(extent.max_pt.y()));
    extent.half.z() = std::max(std::abs(extent.min_pt.z()), std::abs(extent.max_pt.z()));
    extent.diagonal = (extent.max_pt - extent.min_pt).norm();
    return extent;
}

Eigen::Vector3f expandedHalf(const Extent& extent, const OverlapParameters& parameters)
{
    Eigen::Vector3f half = extent.half;
    if (parameters.height_mode == HeightMode::Specified)
        half.z() = std::max(0.0f, parameters.specified_height) * 0.5f;
    half.x() *= std::max(0.0f, parameters.expand_x);
    half.y() *= std::max(0.0f, parameters.expand_y);
    if (parameters.height_mode == HeightMode::FromCloud)
        half.z() *= std::max(0.0f, parameters.expand_z);
    half = half.cwiseMax(Eigen::Vector3f::Constant(1.0e-6f));
    return half;
}

float estimateSampling(const Cloud& cloud)
{
    if (cloud.size() < 2)
        return 0.0f;
    pcl::KdTreeFLANN<PointXYZRGBN> tree;
    const Cloud::ConstPtr holder(const_cast<Cloud*>(&cloud), [](Cloud*) {});
    tree.setInputCloud(pcl::PointCloud<PointXYZRGBN>::ConstPtr(
        holder, static_cast<const pcl::PointCloud<PointXYZRGBN>*>(holder.get())));
    const int samples = std::min<int>(static_cast<int>(cloud.size()), 240);
    const int stride = std::max(1, static_cast<int>(cloud.size() / static_cast<size_t>(samples)));
    std::vector<float> distances;
    distances.reserve(static_cast<size_t>(samples));
    std::vector<int> indices(2);
    std::vector<float> squared(2);
    for (size_t i = 0; i < cloud.size(); i += static_cast<size_t>(stride)) {
        if (!finitePoint(cloud.points[i]))
            continue;
        if (tree.nearestKSearch(cloud.points[i], 2, indices, squared) >= 2 && squared[1] > 0.0f)
            distances.push_back(std::sqrt(squared[1]));
    }
    if (distances.empty())
        return 0.0f;
    const size_t mid = distances.size() / 2;
    std::nth_element(distances.begin(), distances.begin() + static_cast<std::ptrdiff_t>(mid), distances.end());
    return distances[mid];
}

Cloud::Ptr removeSceneNearObjects(const Cloud* scene,
                                  const std::vector<Cloud::Ptr>& objects,
                                  float radius)
{
    auto kept = Cloud::Ptr(new Cloud);
    if (scene == nullptr) {
        finishCloud(*kept);
        return kept;
    }
    if (!(radius > 0.0f)) {
        *kept = *scene;
        finishCloud(*kept);
        return kept;
    }

    auto merged = Cloud::Ptr(new Cloud);
    for (const auto& object_cloud : objects) {
        if (!object_cloud)
            continue;
        for (const auto& point : object_cloud->points) {
            if (finitePoint(point))
                merged->push_back(point);
        }
    }
    finishCloud(*merged);
    if (merged->empty()) {
        *kept = *scene;
        finishCloud(*kept);
        return kept;
    }

    pcl::KdTreeFLANN<PointXYZRGBN> tree;
    tree.setInputCloud(pcl::PointCloud<PointXYZRGBN>::ConstPtr(
        merged, static_cast<const pcl::PointCloud<PointXYZRGBN>*>(merged.get())));
    const float radius_squared = radius * radius;
    std::vector<int> indices(1);
    std::vector<float> squared(1);
    kept->points.reserve(scene->size());
    for (const auto& point : scene->points) {
        if (!finitePoint(point))
            continue;
        if (tree.nearestKSearch(point, 1, indices, squared) > 0 && squared[0] <= radius_squared)
            continue;
        kept->push_back(point);
    }
    finishCloud(*kept);
    return kept;
}

Eigen::Vector3f sceneCenterOf(const Cloud* scene, const std::vector<ObjectOverlap>& objects)
{
    if (scene != nullptr && !scene->empty()) {
        Eigen::Vector4f centroid = Eigen::Vector4f::Zero();
        const pcl::PointCloud<PointXYZRGBN>& view = *scene;
        if (pcl::compute3DCentroid(view, centroid) > 0)
            return centroid.head<3>();
    }
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    int count = 0;
    for (const auto& object : objects) {
        if (!object.cloud || object.cloud->empty())
            continue;
        center += object.center;
        ++count;
    }
    if (count > 0)
        center /= static_cast<float>(count);
    return center;
}

Cloud::Ptr boxSurfaceCloud(const Cloud& model, float step)
{
    auto out = Cloud::Ptr(new Cloud);
    const Extent extent = extentOf(model);
    if (!extent.ok)
        return out;
    step = std::max(step, 1.0e-6f);
    const Eigen::Vector3f& lo = extent.min_pt;
    const Eigen::Vector3f& hi = extent.max_pt;
    auto rangeCount = [step](float a, float b) {
        return std::max(1, static_cast<int>(std::ceil((b - a) / step - 1.0e-4f)));
    };
    const int nx = rangeCount(lo.x(), hi.x());
    const int ny = rangeCount(lo.y(), hi.y());
    const int nz = rangeCount(lo.z(), hi.z());
    auto at = [](float a, float b, int i, int n) {
        if (n <= 1)
            return 0.5f * (a + b);
        return a + (b - a) * (static_cast<float>(i) / static_cast<float>(n));
    };
    for (int ix = 0; ix <= nx; ++ix) {
        for (int iy = 0; iy <= ny; ++iy) {
            const float x = at(lo.x(), hi.x(), ix, nx);
            const float y = at(lo.y(), hi.y(), iy, ny);
            addPoint(*out, x, y, lo.z());
            if (hi.z() - lo.z() > step * 0.25f)
                addPoint(*out, x, y, hi.z());
        }
    }
    for (int ix = 0; ix <= nx; ++ix) {
        for (int iz = 0; iz <= nz; ++iz) {
            const float x = at(lo.x(), hi.x(), ix, nx);
            const float z = at(lo.z(), hi.z(), iz, nz);
            addPoint(*out, x, lo.y(), z);
            if (hi.y() - lo.y() > step * 0.25f)
                addPoint(*out, x, hi.y(), z);
        }
    }
    for (int iy = 0; iy <= ny; ++iy) {
        for (int iz = 0; iz <= nz; ++iz) {
            const float y = at(lo.y(), hi.y(), iy, ny);
            const float z = at(lo.z(), hi.z(), iz, nz);
            addPoint(*out, lo.x(), y, z);
            if (hi.x() - lo.x() > step * 0.25f)
                addPoint(*out, hi.x(), y, z);
        }
    }
    finishCloud(*out);
    return out;
}

bool occupied(float depth)
{
    return depth < kValidDepth;
}

void minFilter(cv::Mat& depth, cv::Mat* owner, int kernel)
{
    if (kernel <= 1 || depth.empty())
        return;
    const cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel, kernel));
    cv::Mat filtered;
    cv::erode(depth, filtered, element, cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(kEmptyDepth));
    if (owner == nullptr || owner->empty() || owner->size() != depth.size()) {
        depth = filtered;
        return;
    }
    cv::Mat next_owner(depth.rows, depth.cols, CV_32S, cv::Scalar(-1));
    const int radius_r = element.rows / 2;
    const int radius_c = element.cols / 2;
    for (int row = 0; row < depth.rows; ++row) {
        for (int col = 0; col < depth.cols; ++col) {
            const float best = filtered.at<float>(row, col);
            next_owner.at<int>(row, col) = -1;
            if (!occupied(best))
                continue;
            for (int kr = -radius_r; kr <= radius_r; ++kr) {
                const int rr = row + kr;
                if (rr < 0 || rr >= depth.rows)
                    continue;
                for (int kc = -radius_c; kc <= radius_c; ++kc) {
                    const int cc = col + kc;
                    if (cc < 0 || cc >= depth.cols)
                        continue;
                    if (depth.at<float>(rr, cc) == best) {
                        next_owner.at<int>(row, col) = owner->at<int>(rr, cc);
                        kr = radius_r + 1;
                        break;
                    }
                }
            }
        }
    }
    depth = filtered;
    *owner = next_owner;
}

void closeDepth(cv::Mat& depth, int kernel)
{
    if (kernel <= 1 || depth.empty())
        return;
    cv::Mat mask;
    cv::compare(depth, kValidDepth, mask, cv::CMP_LT);
    const cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel, kernel));
    cv::Mat closed;
    cv::morphologyEx(mask, closed, cv::MORPH_CLOSE, element);
    cv::Mat spread;
    cv::erode(depth, spread, element, cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(kEmptyDepth));
    for (int row = 0; row < depth.rows; ++row) {
        for (int col = 0; col < depth.cols; ++col) {
            if (closed.at<std::uint8_t>(row, col)) {
                if (!occupied(depth.at<float>(row, col)))
                    depth.at<float>(row, col) = spread.at<float>(row, col);
            } else {
                depth.at<float>(row, col) = kEmptyDepth;
            }
        }
    }
}

void downsample(cv::Mat& depth, cv::Mat* owner, int factor)
{
    if (factor <= 1 || depth.empty())
        return;
    const int rows = depth.rows / factor;
    const int cols = depth.cols / factor;
    if (rows < 1 || cols < 1)
        return;
    cv::Mat next_depth(rows, cols, CV_32F, cv::Scalar(kEmptyDepth));
    cv::Mat next_owner;
    const bool track_owner = owner != nullptr && !owner->empty() && owner->size() == depth.size();
    if (track_owner)
        next_owner = cv::Mat(rows, cols, CV_32S, cv::Scalar(-1));
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            float best = kEmptyDepth;
            int who = -1;
            for (int kr = 0; kr < factor; ++kr) {
                for (int kc = 0; kc < factor; ++kc) {
                    const int rr = row * factor + kr;
                    const int cc = col * factor + kc;
                    const float value = depth.at<float>(rr, cc);
                    if (value < best) {
                        best = value;
                        who = track_owner ? owner->at<int>(rr, cc) : -1;
                    }
                }
            }
            next_depth.at<float>(row, col) = best;
            if (track_owner)
                next_owner.at<int>(row, col) = who;
        }
    }
    depth = next_depth;
    if (track_owner)
        *owner = next_owner;
}

float fitPixel(float umin, float umax, float vmin, float vmax, float pixel, int max_side)
{
    if (!(pixel > 0.0f))
        throw std::invalid_argument("像素尺寸必须大于 0");
    const float span = std::max(umax - umin, vmax - vmin);
    if (span > 0.0f && span / pixel > static_cast<float>(max_side))
        pixel = span / static_cast<float>(max_side);
    return pixel;
}

Grid makeGrid(float umin, float umax, float vmin, float vmax, float pixel, int max_side, bool with_owner)
{
    pixel = fitPixel(umin, umax, vmin, vmax, pixel, max_side);
    Grid grid;
    grid.pixel = pixel;
    grid.origin_u = umin - pixel;
    grid.origin_v = vmin - pixel;
    int cols = static_cast<int>(std::floor((umax - grid.origin_u) / pixel)) + 2;
    int rows = static_cast<int>(std::floor((vmax - grid.origin_v) / pixel)) + 2;
    cols = std::min(std::max(cols, 1), std::max(1, max_side));
    rows = std::min(std::max(rows, 1), std::max(1, max_side));
    grid.depth = cv::Mat(rows, cols, CV_32F, cv::Scalar(kEmptyDepth));
    if (with_owner)
        grid.owner = cv::Mat(rows, cols, CV_32S, cv::Scalar(-1));
    return grid;
}

void splatMetric(const Cloud& cloud, const AxisMap& axis, Grid& grid, int owner)
{
    for (const auto& point : cloud.points) {
        if (!finitePoint(point))
            continue;
        const float u = coord(point, axis.u);
        const float v = coord(point, axis.v);
        const float depth = axis.farther_sign * coord(point, axis.d);
        if (!std::isfinite(depth))
            continue;
        const int col = static_cast<int>(std::floor((u - grid.origin_u) / grid.pixel));
        const int row = static_cast<int>(std::floor((v - grid.origin_v) / grid.pixel));
        if (row < 0 || col < 0 || row >= grid.depth.rows || col >= grid.depth.cols)
            continue;
        float& slot = grid.depth.at<float>(row, col);
        if (depth < slot) {
            slot = depth;
            if (!grid.owner.empty())
                grid.owner.at<int>(row, col) = owner;
        }
    }
}

Eigen::Vector3f cameraPoint(const PointXYZRGBN& point, const AxisMap& axis)
{
    Eigen::Vector3f camera;
    camera.x() = coord(point, axis.u);
    camera.y() = coord(point, axis.v);
    camera.z() = axis.farther_sign * coord(point, axis.d);
    return camera;
}

bool projectPerspective(const PointXYZRGBN& point, const AxisMap& axis, float fx, float fy,
                        float& u, float& v, float& depth)
{
    if (!finitePoint(point))
        return false;
    const Eigen::Vector3f camera = cameraPoint(point, axis);
    if (!(camera.z() > 1.0e-6f))
        return false;
    u = fx * camera.x() / camera.z();
    v = fy * camera.y() / camera.z();
    depth = camera.z();
    return std::isfinite(u) && std::isfinite(v) && std::isfinite(depth);
}

void splatPerspective(const Cloud& cloud, const AxisMap& axis, float fx, float fy, Grid& grid, int owner)
{
    for (const auto& point : cloud.points) {
        float u = 0.0f;
        float v = 0.0f;
        float depth = 0.0f;
        if (!projectPerspective(point, axis, fx, fy, u, v, depth))
            continue;
        const int col = static_cast<int>(std::floor(u - grid.origin_u));
        const int row = static_cast<int>(std::floor(v - grid.origin_v));
        if (row < 0 || col < 0 || row >= grid.depth.rows || col >= grid.depth.cols)
            continue;
        float& slot = grid.depth.at<float>(row, col);
        if (depth < slot) {
            slot = depth;
            if (!grid.owner.empty())
                grid.owner.at<int>(row, col) = owner;
        }
    }
}

void boundsMetric(const Cloud& cloud, const AxisMap& axis, float& umin, float& umax, float& vmin, float& vmax, bool& any)
{
    for (const auto& point : cloud.points) {
        if (!finitePoint(point))
            continue;
        const float u = coord(point, axis.u);
        const float v = coord(point, axis.v);
        if (!any) {
            umin = umax = u;
            vmin = vmax = v;
            any = true;
        } else {
            umin = std::min(umin, u);
            umax = std::max(umax, u);
            vmin = std::min(vmin, v);
            vmax = std::max(vmax, v);
        }
    }
}

void boundsPerspective(const Cloud& cloud, const AxisMap& axis, float fx, float fy,
                       float& umin, float& umax, float& vmin, float& vmax, bool& any)
{
    for (const auto& point : cloud.points) {
        float u = 0.0f;
        float v = 0.0f;
        float depth = 0.0f;
        if (!projectPerspective(point, axis, fx, fy, u, v, depth))
            continue;
        if (!any) {
            umin = umax = u;
            vmin = vmax = v;
            any = true;
        } else {
            umin = std::min(umin, u);
            umax = std::max(umax, u);
            vmin = std::min(vmin, v);
            vmax = std::max(vmax, v);
        }
    }
}

RatioAcc accumulate(const cv::Mat& object_depth, const cv::Mat& cover_depth, const cv::Mat& owner,
                    float margin, bool depth_test)
{
    RatioAcc acc;
    for (int row = 0; row < object_depth.rows; ++row) {
        for (int col = 0; col < object_depth.cols; ++col) {
            const float object_z = object_depth.at<float>(row, col);
            if (!occupied(object_z))
                continue;
            ++acc.mask;
            const float cover_z = cover_depth.at<float>(row, col);
            if (!occupied(cover_z))
                continue;
            if (depth_test && !(cover_z < object_z - margin))
                continue;
            ++acc.hit;
            const int who = owner.empty() ? -2 : owner.at<int>(row, col);
            acc.votes[who] += 1;
        }
    }
    return acc;
}

int dominant(const RatioAcc& acc)
{
    int who = -1;
    int best = 0;
    for (const auto& vote : acc.votes) {
        if (vote.second > best) {
            best = vote.second;
            who = vote.first;
        }
    }
    return who;
}

cv::Mat overlapMask(const cv::Mat& object_depth, const cv::Mat& cover_depth, float margin, bool depth_test)
{
    cv::Mat mask(object_depth.rows, object_depth.cols, CV_8U, cv::Scalar(0));
    for (int row = 0; row < object_depth.rows; ++row) {
        for (int col = 0; col < object_depth.cols; ++col) {
            const float object_z = object_depth.at<float>(row, col);
            if (!occupied(object_z))
                continue;
            mask.at<std::uint8_t>(row, col) = 128;
            const float cover_z = cover_depth.at<float>(row, col);
            if (!occupied(cover_z))
                continue;
            if (!depth_test || cover_z < object_z - margin)
                mask.at<std::uint8_t>(row, col) = 255;
        }
    }
    return mask;
}

float representativeDepth(const std::vector<Cloud::Ptr>& clouds, const AxisMap& axis)
{
    std::vector<float> depths;
    for (const auto& cloud : clouds) {
        if (!cloud || cloud->empty())
            continue;
        const size_t stride = std::max<size_t>(1, cloud->size() / 200);
        for (size_t i = 0; i < cloud->size(); i += stride) {
            const auto& point = cloud->points[i];
            if (!finitePoint(point))
                continue;
            const float depth = axis.farther_sign * coord(point, axis.d);
            if (depth > 1.0e-4f)
                depths.push_back(depth);
        }
    }
    if (depths.empty())
        throw std::invalid_argument("透视投影需要物体位于相机前方");
    const size_t mid = depths.size() / 2;
    std::nth_element(depths.begin(), depths.begin() + static_cast<std::ptrdiff_t>(mid), depths.end());
    return depths[mid];
}

void validateParameters(const OverlapParameters& parameters)
{
    if (!std::isfinite(parameters.overlap_ratio_threshold) ||
        parameters.overlap_ratio_threshold < 0.0f ||
        parameters.overlap_ratio_threshold > 1.0f) {
        throw std::invalid_argument("压叠比例阈值必须在 0 到 1 之间");
    }
    if (!std::isfinite(parameters.pixel_size) || parameters.pixel_size < 0.0f)
        throw std::invalid_argument("像素尺寸不能为负数");
    if (!std::isfinite(parameters.scene_removal_radius) || parameters.scene_removal_radius < 0.0f)
        throw std::invalid_argument("场景点移除范围不能为负数");
    if (!std::isfinite(parameters.depth_margin) || parameters.depth_margin < 0.0f)
        throw std::invalid_argument("深度裕量不能为负数");
    if (parameters.downsample_factor < 1)
        throw std::invalid_argument("降采样系数必须大于等于 1");
    if (parameters.max_image_side < 8)
        throw std::invalid_argument("投影图边长上限过小");
    if (parameters.max_voxels_per_axis < 1)
        throw std::invalid_argument("包围盒每轴体素数至少为 1");
    if (parameters.method == OverlapMethod::BoundingBoxV2 &&
        !(parameters.diagonal_ratio > 0.0f && parameters.diagonal_ratio <= 1.0f)) {
        throw std::invalid_argument("对角线长度比例必须在 (0, 1] ，2% 应写成 0.02");
    }
    if (parameters.method == OverlapMethod::BoundingBoxV1 && !(parameters.leaf_size > 0.0f))
        throw std::invalid_argument("包围盒分辨率必须大于 0");
}

float nominalPixel(const OverlapParameters& parameters)
{
    if (parameters.method == OverlapMethod::ProjectionV2 &&
        parameters.projection_type == ProjectionType::Orthographic) {
        if (!(parameters.orthographic_resolution > 0.0f) || !(parameters.resolution_reference_length > 0.0f))
            throw std::invalid_argument("正交投影分辨率和参考长度必须大于 0");
        return parameters.resolution_reference_length / parameters.orthographic_resolution;
    }
    if (!(parameters.pixel_size > 0.0f))
        throw std::invalid_argument("像素尺寸必须大于 0");
    return parameters.pixel_size;
}

bool usePerspective(const OverlapParameters& parameters)
{
    return parameters.method == OverlapMethod::ProjectionV2 &&
           parameters.projection_type == ProjectionType::Perspective;
}

void applyProjection(const std::vector<Cloud::ConstPtr>& models,
                     const Cloud* scene,
                     const OverlapParameters& parameters,
                     OverlapFilterResult& result)
{
    const AxisMap axis = makeAxis(parameters.depth_axis);
    const bool perspective = usePerspective(parameters);
    const bool depth_test = parameters.projection_policy == ProjectionPolicy::CoveredByCloser;
    const bool edge = parameters.template_type == TemplateType::Edge;

    float pixel = 0.0f;
    if (!perspective) {
        if (parameters.pixel_size_mode == PixelSizeMode::Auto &&
            parameters.method != OverlapMethod::ProjectionV2) {
            float min_step = std::numeric_limits<float>::infinity();
            float max_step = 0.0f;
            for (const auto& model : models) {
                if (!model || model->size() < 2)
                    continue;
                const float step = estimateSampling(*model);
                if (!(step > 0.0f))
                    continue;
                min_step = std::min(min_step, step);
                max_step = std::max(max_step, step);
            }
            if (!(min_step < std::numeric_limits<float>::infinity()))
                throw std::invalid_argument("自动像素尺寸需要至少一块不少于 2 个点的模板");
            if (max_step > min_step * 2.0f)
                throw std::invalid_argument("自动像素尺寸只适用于同一种物体，不同模板请改用手动像素尺寸");
            pixel = min_step;
        } else {
            pixel = nominalPixel(parameters);
        }
    }
    result.used_pixel_size = perspective
        ? (parameters.pixel_size > 0.0f ? parameters.pixel_size : 0.0f)
        : pixel;

    std::vector<Cloud::Ptr> projected(result.objects.size());
    const float edge_step = std::max(parameters.pixel_size > 0.0f ? parameters.pixel_size : pixel, 1.0e-6f) * 0.5f;
    for (size_t i = 0; i < result.objects.size(); ++i) {
        if (!result.objects[i].valid)
            continue;
        if (edge) {
            auto surface = boxSurfaceCloud(*models[i], edge_step);
            projected[i] = transformCloud(*surface, result.objects[i].pose);
        } else {
            projected[i] = result.objects[i].cloud;
        }
    }

    Cloud::Ptr background;
    if (depth_test)
        background = removeSceneNearObjects(scene, projected, parameters.scene_removal_radius);

    float fx = parameters.fx;
    float fy = parameters.fy;
    if (perspective) {
        if (!(fx > 0.0f)) {
            const float metric_pixel = parameters.pixel_size > 0.0f ? parameters.pixel_size : 1.0f;
            fx = representativeDepth(projected, axis) / metric_pixel;
        }
        if (!(fy > 0.0f))
            fy = fx;
    }

    int close_kernel = parameters.mask_close_kernel;
    int dilate_kernel = parameters.depth_dilate_kernel;
    if (parameters.method == OverlapMethod::ProjectionV2) {
        close_kernel = parameters.dilation_kernel_size;
        dilate_kernel = parameters.dilation_kernel_size;
    }
    if (edge)
        close_kernel = std::max(close_kernel, 3);
    const int factor = perspective ? std::max(1, parameters.downsample_factor) : 1;

    for (size_t i = 0; i < result.objects.size(); ++i) {
        ObjectOverlap& object = result.objects[i];
        if (!object.valid || !projected[i] || projected[i]->empty()) {
            object.valid = false;
            object.kept = false;
            continue;
        }

        float umin = 0.0f;
        float umax = 0.0f;
        float vmin = 0.0f;
        float vmax = 0.0f;
        bool any = false;
        if (perspective)
            boundsPerspective(*projected[i], axis, fx, fy, umin, umax, vmin, vmax, any);
        else
            boundsMetric(*projected[i], axis, umin, umax, vmin, vmax, any);
        if (!any) {
            object.valid = false;
            object.kept = false;
            continue;
        }

        const float grid_pixel = perspective ? 1.0f : pixel;
        Grid object_grid = makeGrid(umin, umax, vmin, vmax, grid_pixel, parameters.max_image_side, false);
        Grid cover_grid = object_grid;
        cover_grid.depth = cv::Mat(object_grid.depth.rows, object_grid.depth.cols, CV_32F, cv::Scalar(kEmptyDepth));
        cover_grid.owner = cv::Mat(object_grid.depth.rows, object_grid.depth.cols, CV_32S, cv::Scalar(-1));
        object.sample_resolution = perspective ? 0.0f : object_grid.pixel;
        if (!perspective)
            result.used_pixel_size = object_grid.pixel;

        if (perspective)
            splatPerspective(*projected[i], axis, fx, fy, object_grid, static_cast<int>(i));
        else
            splatMetric(*projected[i], axis, object_grid, static_cast<int>(i));

        if (depth_test && background) {
            if (perspective)
                splatPerspective(*background, axis, fx, fy, cover_grid, -2);
            else
                splatMetric(*background, axis, cover_grid, -2);
        }
        for (size_t j = 0; j < projected.size(); ++j) {
            if (j == i || !projected[j])
                continue;
            if (perspective)
                splatPerspective(*projected[j], axis, fx, fy, cover_grid, static_cast<int>(j));
            else
                splatMetric(*projected[j], axis, cover_grid, static_cast<int>(j));
        }

        downsample(object_grid.depth, nullptr, factor);
        downsample(cover_grid.depth, &cover_grid.owner, factor);
        closeDepth(object_grid.depth, close_kernel);
        minFilter(cover_grid.depth, &cover_grid.owner, dilate_kernel);

        const RatioAcc acc = accumulate(object_grid.depth, cover_grid.depth, cover_grid.owner,
                                        parameters.depth_margin, depth_test);
        object.overlap_ratio = acc.mask > 0
            ? std::clamp(static_cast<float>(acc.hit) / static_cast<float>(acc.mask), 0.0f, 1.0f)
            : 0.0f;
        object.covered_by = dominant(acc);
        object.kept = !(object.overlap_ratio > parameters.overlap_ratio_threshold);

        if (parameters.export_debug) {
            ProjectionDebug debug;
            debug.object_index = object.index;
            debug.object_depth = object_grid.depth;
            debug.covering_depth = cover_grid.depth;
            debug.overlap_mask = overlapMask(object_grid.depth, cover_grid.depth,
                                             parameters.depth_margin, depth_test);
            debug.origin_u = object_grid.origin_u;
            debug.origin_v = object_grid.origin_v;
            debug.pixel_size = perspective ? static_cast<float>(factor) : object_grid.pixel;
            result.debug.push_back(std::move(debug));
        }
    }
}

float leafOf(const Extent& extent, const OverlapParameters& parameters)
{
    if (parameters.method == OverlapMethod::BoundingBoxV2) {
        const float leaf = parameters.diagonal_ratio * extent.diagonal;
        if (!(leaf > 0.0f))
            throw std::invalid_argument("模板点云对角线为 0，无法按比例切分包围盒");
        return leaf;
    }
    return parameters.leaf_size;
}

void applyBoundingBox(const std::vector<Cloud::ConstPtr>& models,
                      const OverlapParameters& parameters,
                      OverlapFilterResult& result)
{
    const bool only_covered = parameters.bounding_box_policy == BoundingBoxPolicy::OnlyCovered;
    std::vector<Obb> boxes(result.objects.size());
    for (size_t i = 0; i < result.objects.size(); ++i) {
        if (!result.objects[i].valid || !models[i])
            continue;
        const Extent extent = extentOf(*models[i]);
        if (!extent.ok)
            continue;
        Obb& box = boxes[i];
        box.pose = result.objects[i].pose;
        box.world_to_model = box.pose.inverse();
        box.half = expandedHalf(extent, parameters);
        box.depth = result.objects[i].depth;
        box.leaf = leafOf(extent, parameters);
        box.valid = true;
        result.objects[i].sample_resolution = box.leaf;
    }

    for (size_t i = 0; i < boxes.size(); ++i) {
        ObjectOverlap& object = result.objects[i];
        const Obb& box = boxes[i];
        if (!object.valid || !box.valid) {
            object.valid = false;
            object.kept = false;
            continue;
        }
        auto steps = [&](float half) {
            int count = static_cast<int>(std::ceil((2.0f * half) / box.leaf - 1.0e-4f));
            count = std::max(1, count);
            return std::min(count, parameters.max_voxels_per_axis);
        };
        const int nx = steps(box.half.x());
        const int ny = steps(box.half.y());
        const int nz = steps(box.half.z());
        const float sx = (2.0f * box.half.x()) / static_cast<float>(nx);
        const float sy = (2.0f * box.half.y()) / static_cast<float>(ny);
        const float sz = (2.0f * box.half.z()) / static_cast<float>(nz);

        int total = 0;
        int hit = 0;
        std::unordered_map<int, int> votes;
        for (int ix = 0; ix < nx; ++ix) {
            const float x = -box.half.x() + (static_cast<float>(ix) + 0.5f) * sx;
            for (int iy = 0; iy < ny; ++iy) {
                const float y = -box.half.y() + (static_cast<float>(iy) + 0.5f) * sy;
                for (int iz = 0; iz < nz; ++iz) {
                    const float z = -box.half.z() + (static_cast<float>(iz) + 0.5f) * sz;
                    const Eigen::Vector3f world = box.pose * Eigen::Vector3f(x, y, z);
                    ++total;
                    for (size_t j = 0; j < boxes.size(); ++j) {
                        if (j == i || !boxes[j].valid)
                            continue;
                        if (only_covered && !(boxes[j].depth + 1.0e-6f < box.depth))
                            continue;
                        const Eigen::Vector3f local = boxes[j].world_to_model * world;
                        const float eps = std::max(1.0e-5f, 1.0e-4f * box.leaf);
                        if (std::abs(local.x()) <= boxes[j].half.x() + eps &&
                            std::abs(local.y()) <= boxes[j].half.y() + eps &&
                            std::abs(local.z()) <= boxes[j].half.z() + eps) {
                            ++hit;
                            votes[static_cast<int>(j)] += 1;
                            break;
                        }
                    }
                }
            }
        }
        object.overlap_ratio = total > 0
            ? std::clamp(static_cast<float>(hit) / static_cast<float>(total), 0.0f, 1.0f)
            : 0.0f;
        int who = -1;
        int best = 0;
        for (const auto& vote : votes) {
            if (vote.second > best) {
                best = vote.second;
                who = vote.first;
            }
        }
        object.covered_by = who;
        object.kept = !(object.overlap_ratio > parameters.overlap_ratio_threshold);
    }
}

void paint(Cloud& cloud, int red, int green, int blue)
{
    for (auto& point : cloud.points) {
        point.r = static_cast<std::uint8_t>(red);
        point.g = static_cast<std::uint8_t>(green);
        point.b = static_cast<std::uint8_t>(blue);
    }
}

void appendCloud(Cloud& dest, const Cloud& src)
{
    dest.points.insert(dest.points.end(), src.points.begin(), src.points.end());
}

} // namespace

OverlapParameters RemoveOverlappedObjects::presetLite(LengthUnit unit)
{
    OverlapParameters parameters;
    parameters.method = OverlapMethod::ProjectionLite;
    parameters.overlap_ratio_threshold = 0.30f;
    parameters.template_type = TemplateType::Surface;
    parameters.pixel_size_mode = PixelSizeMode::Manual;
    parameters.pixel_size = unitLength(unit, 2.5f);
    parameters.scene_removal_radius = unitLength(unit, 3.0f);
    parameters.depth_margin = unitLength(unit, 1.0f);
    parameters.projection_type = ProjectionType::Orthographic;
    parameters.projection_policy = ProjectionPolicy::CoveredByCloser;
    parameters.resolution_reference_length = unitLength(unit, 1000.0f);
    return parameters;
}

OverlapParameters RemoveOverlappedObjects::presetProjectionV2(LengthUnit unit)
{
    OverlapParameters parameters = presetLite(unit);
    parameters.method = OverlapMethod::ProjectionV2;
    parameters.overlap_ratio_threshold = 0.30f;
    parameters.projection_type = ProjectionType::Perspective;
    parameters.dilation_kernel_size = 1;
    parameters.downsample_factor = 2;
    parameters.orthographic_resolution = 500.0f;
    parameters.resolution_reference_length = unitLength(unit, 1000.0f);
    parameters.scene_removal_radius = unitLength(unit, 3.0f);
    return parameters;
}

OverlapParameters RemoveOverlappedObjects::presetProjectionV1(LengthUnit unit)
{
    OverlapParameters parameters = presetLite(unit);
    parameters.method = OverlapMethod::ProjectionV1;
    parameters.overlap_ratio_threshold = 0.60f;
    parameters.projection_type = ProjectionType::Orthographic;
    parameters.mask_close_kernel = 3;
    parameters.depth_dilate_kernel = 4;
    parameters.height_mode = HeightMode::FromCloud;
    parameters.specified_height = unitLength(unit, 100.0f);
    return parameters;
}

OverlapParameters RemoveOverlappedObjects::presetBoundingBoxV2(LengthUnit unit)
{
    OverlapParameters parameters;
    parameters.method = OverlapMethod::BoundingBoxV2;
    parameters.overlap_ratio_threshold = 0.30f;
    parameters.diagonal_ratio = 0.02f;
    parameters.height_mode = HeightMode::FromCloud;
    parameters.specified_height = unitLength(unit, 100.0f);
    parameters.expand_x = 1.0f;
    parameters.expand_y = 1.0f;
    parameters.expand_z = 3.0f;
    parameters.bounding_box_policy = BoundingBoxPolicy::AnyIntersection;
    parameters.depth_margin = unitLength(unit, 1.0f);
    parameters.pixel_size = unitLength(unit, 2.5f);
    parameters.scene_removal_radius = unitLength(unit, 3.0f);
    return parameters;
}

OverlapParameters RemoveOverlappedObjects::presetBoundingBoxV1(LengthUnit unit)
{
    OverlapParameters parameters = presetBoundingBoxV2(unit);
    parameters.method = OverlapMethod::BoundingBoxV1;
    parameters.overlap_ratio_threshold = 0.60f;
    parameters.leaf_size = unitLength(unit, 3.0f);
    return parameters;
}

OverlapFilterResult RemoveOverlappedObjects::filter(const Cloud::ConstPtr& model,
                                                    const std::vector<Eigen::Affine3f>& poses,
                                                    const Cloud::ConstPtr& scene) const
{
    if (!model)
        throw std::invalid_argument("模板点云为空指针");
    std::vector<Cloud::ConstPtr> models(poses.size(), model);
    return filter(models, poses, scene);
}

OverlapFilterResult RemoveOverlappedObjects::filter(const std::vector<Cloud::ConstPtr>& models,
                                                    const std::vector<Eigen::Affine3f>& poses,
                                                    const Cloud::ConstPtr& scene) const
{
    if (models.size() != poses.size())
        throw std::invalid_argument("模板数量与位姿数量不一致");
    for (const auto& model : models) {
        if (!model)
            throw std::invalid_argument("模板点云为空指针");
    }
    validateParameters(parameters_);

    OverlapFilterResult result;
    result.method = parameters_.method;
    result.objects.resize(poses.size());
    const AxisMap axis = makeAxis(parameters_.depth_axis);
    const Cloud* scene_cloud = scene ? scene.get() : nullptr;

    for (size_t i = 0; i < poses.size(); ++i) {
        ObjectOverlap& object = result.objects[i];
        object.index = static_cast<int>(i);
        object.pose = poses[i];
        object.center = poses[i].translation();
        object.depth = depthOf(object.center, axis);
        if (!poseUsable(poses[i]) || models[i]->empty()) {
            object.valid = false;
            object.kept = false;
            object.cloud = Cloud::Ptr(new Cloud);
            continue;
        }
        object.cloud = transformCloud(*models[i], poses[i]);
        object.valid = object.cloud && !object.cloud->empty();
        object.kept = false;
    }

    result.scene_center = sceneCenterOf(scene_cloud, result.objects);
    for (auto& object : result.objects)
        object.distance_to_scene_center = (object.center - result.scene_center).norm();

    const bool projection = parameters_.method == OverlapMethod::ProjectionLite ||
                            parameters_.method == OverlapMethod::ProjectionV1 ||
                            parameters_.method == OverlapMethod::ProjectionV2;
    if (projection)
        applyProjection(models, scene_cloud, parameters_, result);
    else
        applyBoundingBox(models, parameters_, result);

    result.kept_order.clear();
    result.removed.clear();
    for (const auto& object : result.objects) {
        if (!object.valid)
            continue;
        if (object.kept)
            result.kept_order.push_back(object.index);
        else
            result.removed.push_back(object.index);
    }
    sortKept(result, parameters_.sort_mode, parameters_.reference_point);
    return result;
}

void RemoveOverlappedObjects::sortKept(OverlapFilterResult& result,
                                       OverlapSortMode mode,
                                       const Eigen::Vector3f& reference)
{
    if (mode == OverlapSortMode::None)
        return;
    auto center = [&](int index) { return result.objects[static_cast<size_t>(index)].center; };
    auto depth = [&](int index) { return result.objects[static_cast<size_t>(index)].depth; };
    auto ratio = [&](int index) { return result.objects[static_cast<size_t>(index)].overlap_ratio; };
    auto scene_distance = [&](int index) {
        return result.objects[static_cast<size_t>(index)].distance_to_scene_center;
    };
    auto reference_distance = [&](int index) { return (center(index) - reference).norm(); };

    std::stable_sort(result.kept_order.begin(), result.kept_order.end(), [&](int a, int b) {
        switch (mode) {
        case OverlapSortMode::DistanceToSceneCenter:
            return scene_distance(a) < scene_distance(b);
        case OverlapSortMode::DistanceToSceneCenterDescending:
            return scene_distance(a) > scene_distance(b);
        case OverlapSortMode::NearestCamera:
            return depth(a) < depth(b);
        case OverlapSortMode::FarthestCamera:
            return depth(a) > depth(b);
        case OverlapSortMode::OverlapRatioAscending:
            return ratio(a) < ratio(b);
        case OverlapSortMode::OverlapRatioDescending:
            return ratio(a) > ratio(b);
        case OverlapSortMode::GraspPriority:
            if (ratio(a) != ratio(b))
                return ratio(a) < ratio(b);
            return depth(a) < depth(b);
        case OverlapSortMode::DistanceToReference:
            return reference_distance(a) < reference_distance(b);
        case OverlapSortMode::DistanceToReferenceDescending:
            return reference_distance(a) > reference_distance(b);
        case OverlapSortMode::None:
            return false;
        }
        return false;
    });
}

Cloud::Ptr RemoveOverlappedObjects::colorize(const OverlapFilterResult& result,
                                            const Cloud::ConstPtr& scene,
                                            bool show_removed)
{
    auto colored = Cloud::Ptr(new Cloud);
    if (scene) {
        appendCloud(*colored, *scene);
        const size_t scene_count = scene->size();
        for (size_t i = 0; i < scene_count && i < colored->points.size(); ++i) {
            colored->points[i].r = Color::White.r;
            colored->points[i].g = Color::White.g;
            colored->points[i].b = Color::White.b;
        }
    }

    const RGB palette[] = {
        {0, 200, 0},
        {0, 180, 255},
        {255, 180, 0},
        {180, 0, 255},
        {0, 220, 180},
        {255, 120, 80},
        {80, 120, 255},
        {220, 220, 0}
    };
    int color_index = 0;
    for (int index : result.kept_order) {
        const ObjectOverlap& object = result.objects[static_cast<size_t>(index)];
        if (!object.cloud)
            continue;
        Cloud copy = *object.cloud;
        const RGB& rgb = palette[color_index % 8];
        paint(copy, rgb.r, rgb.g, rgb.b);
        appendCloud(*colored, copy);
        ++color_index;
    }
    if (show_removed) {
        for (int index : result.removed) {
            const ObjectOverlap& object = result.objects[static_cast<size_t>(index)];
            if (!object.cloud)
                continue;
            Cloud copy = *object.cloud;
            paint(copy, Color::Red.r, Color::Red.g, Color::Red.b);
            appendCloud(*colored, copy);
        }
    }
    finishCloud(*colored);
    colored->setId(QStringLiteral("overlap-filtered"));
    return colored;
}

} // namespace ct
