// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_fusion_frames.cpp
 * @brief Verify camera and lidar projection into voxel layers.
 */

// Regression tests for camera and LiDAR fusion in strided and masked frames.
#include "spacemit_mapping/fusion/frames.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{

using spacemit_mapping::Backend;
using spacemit_mapping::ImageView;
using spacemit_mapping::InverseRigid;
using spacemit_mapping::kVoxelsPerBlock;
using spacemit_mapping::Lidar;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::OccupancyFrameParams;
using spacemit_mapping::OccupancyFusion;
using spacemit_mapping::OccupancyLayer;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Pixel2i;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::TransformPoint;
using spacemit_mapping::TsdfFrameParams;
using spacemit_mapping::TsdfFusion;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::VoxelCenter;
using spacemit_mapping::Weighting;

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void Near(float actual, float expected)
{
    Require(std::isnan(expected) ? std::isnan(actual)
                                : (std::isinf(expected) ? actual == expected
                                                        : std::isfinite(actual) &&
                                                std::abs(actual - expected) <= 2.0e-6F),
        "Frame values/classifications differ");
}

template <class Action> void Invalid(Action action)
{
    try
    {
        action();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("Expected invalid frame contract");
}

struct Frame
{
    static constexpr int kWidth = 40, kHeight = 30, kStride = 43;
    std::vector<float> depth = std::vector<float>(kStride * kHeight, -100);
    std::vector<Rgb8> colors = std::vector<Rgb8>(kStride * kHeight, {1, 2, 3});
    std::vector<std::uint8_t> mask = std::vector<std::uint8_t>(kStride * kHeight, 99);
    PinholeCamera camera{kWidth, kHeight, 36, 35, 20, 15};

    Frame()
    {
        for (int v = 0; v < kHeight; ++v)
            for (int u = 0; u < kWidth; ++u)
            {
                depth[v * kStride + u] = 1.25F;
                colors[v * kStride + u] = {20, 40, 80};
                mask[v * kStride + u] = 1;
            }
    }

    ImageView<float> Depths() const
    {
        return {depth.data(), depth.size(), kWidth, kHeight, kStride};
    }

    ImageView<Rgb8> Rgb() const { return {colors.data(), colors.size(), kWidth, kHeight, kStride}; }

    ImageView<std::uint8_t> IsActive() const
    {
        return {mask.data(), mask.size(), kWidth, kHeight, kStride};
    }
};

template <class Layer> void SameKeys(const Layer& a, const Layer& b)
{
    auto left = a.GetIndices(), right = b.GetIndices();
    std::sort(left.begin(), left.end());
    std::sort(right.begin(), right.end());
    Require(left == right, "Frame block keys differ");
}

void Compare(const TsdfLayer& a, const TsdfLayer& b)
{
    SameKeys(a, b);
    for (const auto& entry : a.GetBlocks())
    {
        const auto& x = entry.second;
        const auto& y = *b.Find(entry.first);
        for (int i = 0; i < 512; ++i)
        {
            Near(x.distance_m[i], y.distance_m[i]);
            Near(x.weight[i], y.weight[i]);
            Near(x.color_weight[i], y.color_weight[i]);
            Require(x.red[i] == y.red[i] && x.green[i] == y.green[i] && x.blue[i] == y.blue[i],
                "Aligned frame RGB differs");
        }
    }
}

void Compare(const OccupancyLayer& a, const OccupancyLayer& b)
{
    SameKeys(a, b);
    for (const auto& entry : a.GetBlocks())
        for (int i = 0; i < 512; ++i)
            Near(entry.second.log_odds[i], b.Find(entry.first)->log_odds[i]);
}

// Compare the hot projection loop with the public geometry API, including
// negative subpixels, a rotated camera, and padding at the end of each row.
void CheckCameraProjection()
{
    Frame frame;
    for (int row = 0; row < Frame::kHeight; ++row)
        for (int column = 0; column < Frame::kWidth; ++column)
            frame.colors[row * Frame::kStride + column] = {
                static_cast<std::uint8_t>(column), static_cast<std::uint8_t>(row), 1};
    const RigidTransform pose{{.8F, 0, .6F, 0, 1, 0, -.6F, 0, .8F}, {-.07F, .14F, .04F}};
    const auto inverse = InverseRigid(pose);
    TsdfFrameParams params;
    params.cull_blocks = false;
    TsdfFusion fusion(params);
    TsdfLayer layer(.05F);
    const auto result =
        fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, pose, frame.Rgb());
    std::size_t projected = 0, colored = 0;
    for (const auto& [index, block] : layer.GetBlocks())
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const auto point =
                TransformPoint(inverse, VoxelCenter(index, LocalIndex(i), layer.GetVoxelSize()));
            Pixel2i pixel;
            if (point.z > params.maximum_distance_m || !frame.camera.Project(point, &pixel))
                continue;
            ++projected;
            const float distance = frame.Depths().At(pixel.u, pixel.v) - point.z;
            if (std::abs(distance) > layer.GetVoxelSize())
                continue;
            ++colored;
            Require(block.red[i] == pixel.u && block.green[i] == pixel.v && block.blue[i] == 1,
                "Voxel must sample the reference RGB pixel");
            Near(block.distance_m[i], distance);
        }
    Require(projected == result.stats.candidate_voxels && colored > 0 &&
            colored == result.stats.colored_voxels,
        "Projection counts differ from camera model");
}

void GetTsdf()
{
    CheckCameraProjection();
    Frame frame;
    TsdfFrameParams params;
    params.kernel.weighting = Weighting::kConstant;
    TsdfFusion fusion(params);
    TsdfLayer layer(0.05F);
    const auto first = fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, {}, frame.Rgb());
    Require(first.stats.allocated_blocks == layer.Size() && layer.Size() > 0 &&
            first.stats.kernel.updated > 0 && first.stats.colored_voxels > 0,
        "Plane integrates geometry and RGB");
    bool positive = false, negative = false;
    for (const auto& entry : layer.GetBlocks())
        for (int i = 0; i < 512; ++i)
        {
            const auto& b = entry.second;
            if (b.weight[i] > 0)
            {
                positive |= b.distance_m[i] > 0;
                negative |= b.distance_m[i] < 0;
                Require(b.weight[i] == 1 && std::abs(b.distance_m[i]) <= params.kernel.truncation_m,
                    "First constant-weight integration has unit confidence and bounded distance");
            }
            if (b.color_weight[i] > 0)
                Require(
                    b.color_weight[i] == 1 && b.red[i] == 20 && b.green[i] == 40 && b.blue[i] == 80,
                    "First aligned RGB sample has measured channels");
        }
    Require(positive && negative, "A plane has positive and negative signed distances");
    auto saved = first.view_blocks;
    std::fill(frame.mask.begin(), frame.mask.end(), 0);
    const auto masked = fusion.IntegrateCamera(
        layer, frame.Depths(), frame.camera, {}, frame.Rgb(), frame.IsActive());
    Require(masked.stats.kernel.updated > 0 && masked.stats.colored_voxels > 0 &&
            !masked.color_blocks.empty(),
        "Masked TSDF still clears free space and reports aligned RGB changes");
    bool cleared = false;
    for (const auto& entry : layer.GetBlocks())
        for (int i = 0; i < 512; ++i)
        {
            const auto& block = entry.second;
            if (block.color_weight[i] > 0)
                Require(block.weight[i] == 1 && block.color_weight[i] == 2,
                    "Geometry mask protects the surface while aligned RGB remains active");
            cleared |= block.weight[i] == 2;
        }
    Require(cleared, "Masked geometry retains free-space integration");
    params.kernel.invalid_depth_weight_factor = 0.5F;
    fusion.SetParams(params);
    std::fill(frame.depth.begin(), frame.depth.end(), 0);
    const auto empty =
        fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, {}, {}, frame.IsActive());
    Require(empty.view_blocks.empty() && empty.stats.allocated_blocks == 0 &&
            empty.stats.kernel.invalid_decayed > 0 &&
            empty.stats.kernel.updated == empty.stats.kernel.invalid_decayed,
        "No candidate rays still decay projected resident state before masking");
    Require(first.view_blocks == saved, "Frame results own their index lists");
    const auto size = layer.Size();
    Invalid([&] { fusion.IntegrateCamera(layer, {}, frame.camera, {}); });
    RigidTransform malformed;
    malformed.translation.x = std::numeric_limits<float>::infinity();
    Invalid([&] { fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, malformed); });
    Invalid(
        [&]
        {
            auto bad = params;
            bad.ray_subsampling = 0;
            fusion.SetParams(bad);
        });
    Require(layer.Size() == size && fusion.GetParams().ray_subsampling == params.ray_subsampling,
        "Invalid frame/parameters do not mutate the map or settings");

    frame = Frame{};
    frame.camera = PinholeCamera(Frame::kWidth, Frame::kHeight, 31, 33, 18, 14);
    layer.Clear();
    TsdfLayer fresh(0.05F);
    TsdfFusion clean(params);
    fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, {}, frame.Rgb());
    clean.IntegrateCamera(fresh, frame.Depths(), frame.camera, {}, frame.Rgb());
    Compare(layer, fresh);
    TsdfLayer resolution(0.08F), reference(0.08F);
    fusion.IntegrateCamera(resolution, frame.Depths(), frame.camera, {});
    clean.IntegrateCamera(reference, frame.Depths(), frame.camera, {});
    Compare(resolution, reference);

    TsdfFrameParams scalar_params = params;
    scalar_params.backend = Backend::kScalar;
    scalar_params.cull_blocks = false;
    TsdfFusion scalar(scalar_params);
    TsdfLayer without_culling(0.05F);
    scalar.IntegrateCamera(without_culling, frame.Depths(), frame.camera, {}, frame.Rgb());
    Compare(layer, without_culling);

    const Lidar lidar(32, 8, 0.1F, 1.2F);
    std::vector<float> ranges(lidar.Size(), 1.2F);
    ranges[0] = std::numeric_limits<float>::quiet_NaN();
    ranges[1] = 0;
    ranges[2] = 100;
    const ImageView<float> scan(ranges.data(), ranges.size(), lidar.GetWidth(), lidar.GetHeight());
    layer.Clear();
    without_culling.Clear();
    const auto a = fusion.IntegrateLidar(layer, scan, lidar, {});
    const auto b = scalar.IntegrateLidar(without_culling, scan, lidar, {});
    Require(a.stats.kernel.updated > 0 && a.stats.candidate_voxels == b.stats.candidate_voxels &&
            a.view_blocks == b.view_blocks,
        "LiDAR candidates and counts agree across backends");
    Compare(layer, without_culling);
    auto moved = std::move(fusion);
    moved.IntegrateLidar(layer, scan, lidar, {});
}

void GetOccupancy()
{
    Frame frame;
    OccupancyFusion fusion;
    OccupancyLayer layer(0.05F);
    const auto first = fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, {});
    Require(first.stats.allocated_blocks == layer.Size() &&
            first.stats.visible_blocks == layer.Size() && first.stats.updated_voxels > 0,
        "Occupancy plane allocates and integrates visible blocks");
    bool free = false, occupied = false;
    for (const auto& entry : layer.GetBlocks())
        for (float value : entry.second.log_odds)
        {
            free |= value < 0;
            occupied |= value > 0;
        }
    Require(free && occupied, "Occupancy ray clears free space and marks its surface");
    const auto selected = first.updated_blocks;
    Require(
        std::is_sorted(selected.begin(), selected.end()), "Occupancy changes are sorted by index");
    const auto empty = fusion.IntegrateCameraInBlocks(layer, frame.Depths(), frame.camera, {}, {});
    Require(empty.stats.updated_voxels == 0 && empty.updated_blocks.empty() &&
            empty.stats.allocated_blocks == 0,
        "Explicit empty selection performs no allocation/update");
    std::fill(frame.mask.begin(), frame.mask.end(), 0);
    const auto saved_block = *layer.Find(selected.front());
    const auto masked = fusion.IntegrateCameraInBlocks(layer, frame.Depths(), frame.camera, {},
        {selected.front(), selected.front()}, frame.IsActive());
    Require(masked.stats.visible_blocks == 1 && masked.updated_blocks.size() == 1 &&
            layer.Find(selected.front())->log_odds == saved_block.log_odds,
        "Duplicate selections deduplicate and masks apply the neutral unknown increment");
    const auto count = layer.Size();
    Invalid([&] { fusion.IntegrateCamera(layer, {}, frame.camera, {}); });
    Invalid(
        [&]
        {
            auto p = fusion.GetParams();
            p.truncation_vox = 0;
            fusion.SetParams(p);
        });
    Require(layer.Size() == count, "Invalid occupancy input leaves map unchanged");
    std::fill(frame.depth.begin(), frame.depth.end(), std::numeric_limits<float>::quiet_NaN());
    Require(fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, {}).updated_blocks.empty(),
        "No finite occupancy measurements produce no candidates");
    Require(first.updated_blocks == selected, "Occupancy result survives later frames");

    layer.Clear();
    frame = Frame{};
    frame.camera = PinholeCamera(Frame::kWidth, Frame::kHeight, 31, 33, 18, 14);
    OccupancyFrameParams params;
    params.backend = Backend::kScalar;
    OccupancyFusion scalar(params);
    OccupancyLayer reference(0.05F);
    for (int frame_number = 0; frame_number < 3; ++frame_number)
    {
        RigidTransform pose;
        pose.translation.x = -0.12F + 0.04F * frame_number;
        const auto a = fusion.IntegrateCamera(layer, frame.Depths(), frame.camera, pose);
        const auto b = scalar.IntegrateCamera(reference, frame.Depths(), frame.camera, pose);
        Require(a.updated_blocks == b.updated_blocks &&
                a.stats.updated_voxels == b.stats.updated_voxels,
            "Occupancy moving-camera selection/counts agree across backends");
        Compare(layer, reference);
    }
    const Lidar lidar(32, 8, 0.1F, 1.2F);
    std::vector<float> ranges(lidar.Size(), 1.2F);
    ranges[0] = std::numeric_limits<float>::quiet_NaN();
    ranges[1] = 0;
    ranges[2] = 100;
    const ImageView<float> scan(ranges.data(), ranges.size(), lidar.GetWidth(), lidar.GetHeight());
    layer.Clear();
    reference.Clear();
    const auto a = fusion.IntegrateLidar(layer, scan, lidar, {});
    const auto b = scalar.IntegrateLidar(reference, scan, lidar, {});
    Require(a.stats.updated_voxels > 0 && a.updated_blocks == b.updated_blocks &&
            a.stats.updated_voxels == b.stats.updated_voxels,
        "LiDAR occupancy candidates/counts agree");
    Compare(layer, reference);
    OccupancyLayer resolution(0.08F), clean_resolution(0.08F);
    fusion.IntegrateLidar(resolution, scan, lidar, {});
    scalar.IntegrateLidar(clean_resolution, scan, lidar, {});
    Compare(resolution, clean_resolution);
}

}  // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc != 2)
            throw std::invalid_argument("Select tsdf or occupancy frame contract");
        if (std::string(argv[1]) == "tsdf")
            GetTsdf();
        else if (std::string(argv[1]) == "occupancy")
            GetOccupancy();
        else
            throw std::invalid_argument("Unknown frame contract");
        std::cout << "PASS " << argv[1] << " camera/LiDAR frames, strides, masks and state reuse\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
