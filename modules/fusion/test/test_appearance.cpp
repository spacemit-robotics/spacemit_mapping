// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_appearance.cpp
 * @brief Verify surface visibility and color integration.
 */

#include "spacemit_mapping/fusion/appearance.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{

using spacemit_mapping::AppearanceParams;
using spacemit_mapping::ColorFusion;
using spacemit_mapping::ColorLayer;
using spacemit_mapping::ImageView;
using spacemit_mapping::Index3D;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Rgb8;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::VoxelCenter;

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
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
    throw std::runtime_error("Expected appearance contract exception");
}

TsdfLayer MakePlane(bool inside = false)
{
    TsdfLayer layer(0.05F);
    for (int x = -2; x < 2; ++x)
        for (int y = -2; y < 2; ++y)
            for (int z = 0; z < 6; ++z)
            {
                const Index3D index{x, y, z};
                auto& block = layer.Allocate(index);
                for (int i = 0; i < 512; ++i)
                {
                    const float height = VoxelCenter(index, LocalIndex(i), layer.GetVoxelSize()).z;
                    block.distance_m[i] =
                        std::clamp((1.025F - height) * (inside ? -1.0F : 1.0F), -0.2F, 0.2F);
                    block.weight[i] = 1;
                }
            }
    return layer;
}

void TraceContract()
{
    const PinholeCamera camera(16, 12, 20, 20, 8, 6);
    ColorFusion fusion;
    TsdfLayer empty(0.05F);
    const auto misses = fusion.TraceDepth(empty, camera, {});
    Require(misses.width == 4 && misses.height == 3 && misses.GetView().GetRowStride() == 4,
        "Tracing returns an owning subsampled camera-depth image");
    Require(std::all_of(misses.pixels.begin(), misses.pixels.end(),
                [](float value) { return value == -1; }),
        "Unknown geometry produces the documented no-hit sentinel");
    for (bool inside : {false, true})
    {
        auto layer = MakePlane(inside);
        const auto output = fusion.TraceDepth(layer, camera, {});
        for (float value : output.pixels)
            Require(value > 0 && std::abs(value - 1.025F) < 0.08F,
                "Tracing converges from either TSDF sign to an analytic plane");
    }
    auto layer = MakePlane();
    for (auto& entry : layer.GetBlocks())
        if (entry.first.z >= 1)
            entry.second.weight.fill(0);
    const auto interrupted = fusion.TraceDepth(layer, camera, {});
    Require(std::all_of(interrupted.pixels.begin(), interrupted.pixels.end(),
                [](float value) { return value == -1; }),
        "An unknown gap after the first observed distance stops the ray");
    auto params = fusion.GetParams();
    params.trace.maximum_steps = 1;
    fusion.SetParams(params);
    const auto limited = fusion.TraceDepth(MakePlane(), camera, {});
    Require(std::all_of(limited.pixels.begin(), limited.pixels.end(),
                [](float value) { return value == -1; }),
        "Tracing obeys its step budget");
    params.trace.ray_subsampling = 3;
    fusion.SetParams(params);
    Invalid([&] { fusion.TraceDepth(layer, camera, {}); });
    params.trace.maximum_distance_m = std::numeric_limits<float>::infinity();
    Invalid([&] { fusion.SetParams(params); });
    Require(fusion.GetParams().trace.maximum_distance_m == 7,
        "Invalid parameters preserve tracing settings");
}

void AppearanceContract()
{
    auto geometry = MakePlane();
    const auto original = geometry.CopyUpdates(geometry.GetIndices());
    ColorLayer colors(geometry.GetVoxelSize());
    const PinholeCamera camera(16, 12, 20, 20, 8, 6);
    constexpr int kStride = 19;
    std::vector<float> depth(kStride * 12, 1.025F);
    std::vector<Rgb8> image(kStride * 12, {10, 20, 30});
    std::vector<std::uint8_t> mask(kStride * 12, 0);
    const ImageView<float> depths(depth.data(), depth.size(), 16, 12, kStride);
    const ImageView<Rgb8> rgb(image.data(), image.size(), 16, 12, kStride);
    const ImageView<std::uint8_t> inactive(mask.data(), mask.size(), 16, 12, kStride);
    AppearanceParams params;
    params.maximum_weight = 1.2F;
    ColorFusion fusion(params);
    const auto first = fusion.IntegrateRgbd(geometry, colors, rgb, depths, camera, {});
    Require(first.stats.candidate_blocks > 0 && first.stats.allocated_blocks == colors.Size() &&
            first.stats.updated_voxels > 0 &&
            first.stats.updated_blocks == first.updated_blocks.size(),
        "Separate color fusion selects existing geometry and reports painted blocks");
    for (const auto& entry : colors.GetBlocks())
        for (const auto& voxel : entry.second.voxels)
            if (voxel.weight > 0)
                Require(voxel.color.red == 10 && voxel.color.green == 20 &&
                        voxel.color.blue == 30 && voxel.weight == 0.8F,
                    "First constant color sample initializes appearance");
    const auto candidates = first.candidate_blocks;
    std::fill(image.begin(), image.end(), Rgb8{20, 40, 60});
    const auto second = fusion.IntegrateRgbd(geometry, colors, rgb, depths, camera, {});
    Require(second.stats.allocated_blocks == 0 &&
            second.stats.updated_voxels == first.stats.updated_voxels,
        "Repeated appearance frame reuses its sparse color blocks");
    for (const auto& entry : colors.GetBlocks())
        for (const auto& voxel : entry.second.voxels)
            if (voxel.weight > 0)
                Require(voxel.color.red == 18 && voxel.color.green == 36 &&
                        voxel.color.blue == 54 && voxel.weight == 1.2F,
                    "Appearance uses fixed blend weight and saturated confidence");
    ColorLayer masked(0.05F);
    const auto skipped = fusion.IntegrateRgbd(geometry, masked, rgb, depths, camera, {}, inactive);
    Require(skipped.stats.candidate_blocks > 0 && skipped.stats.allocated_blocks == masked.Size() &&
            skipped.stats.updated_voxels == 0 && skipped.updated_blocks.empty(),
        "Inactive appearance may allocate candidates but paints no voxels");
    for (const auto& entry : masked.GetBlocks())
        for (const auto& voxel : entry.second.voxels)
            Require(voxel.weight == 0 && voxel.color.red == 127,
                "Unpainted appearance retains its default state");
    ColorLayer traced(0.05F);
    Require(fusion.IntegrateRgb(geometry, traced, rgb, camera, {}).stats.updated_voxels > 0,
        "RGB-only fusion derives occlusion depth from CPU TSDF tracing");
    const std::vector<float> low_depth(8 * 6, 1.025F);
    Require(
        fusion.IntegrateRgbd(
                    geometry, colors, rgb, {low_depth.data(), low_depth.size(), 8, 6}, camera, {})
                .stats.updated_voxels > 0,
        "Supplied appearance depth accepts a common integer reduction");
    Require(first.candidate_blocks == candidates, "Appearance results own candidate storage");
    for (const auto& snapshot : original)
    {
        const auto* block = geometry.Find(snapshot.index);
        Require(block && block->distance_m == snapshot.block.distance_m &&
                block->weight == snapshot.block.weight &&
                block->color_weight == snapshot.block.color_weight &&
                block->red == snapshot.block.red,
            "Appearance never mutates its input geometry");
    }
    const auto count = colors.Size();
    Invalid([&] { fusion.IntegrateRgbd(geometry, colors, {}, depths, camera, {}); });
    Invalid(
        [&]
        {
            fusion.IntegrateRgbd(
                geometry, colors, rgb, {low_depth.data(), low_depth.size(), 8, 4}, camera, {});
        });
    ColorLayer wrong_resolution(0.08F);
    Invalid([&] { fusion.IntegrateRgbd(geometry, wrong_resolution, rgb, depths, camera, {}); });
    Require(colors.Size() == count && wrong_resolution.Size() == 0,
        "Invalid appearance frames allocate no blocks");
    geometry.Clear();
    Require(fusion.IntegrateRgb(geometry, colors, rgb, camera, {}).candidate_blocks.empty(),
        "Appearance observes geometry clear without stale candidates");
}

}  // namespace

int main()
{
    try
    {
        TraceContract();
        AppearanceContract();
        std::cout << "PASS separate appearance, visibility depth, masks, blending and ownership\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
