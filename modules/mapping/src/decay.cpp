// SPDX-License-Identifier: Apache-2.0
/**
 * @file decay.cpp
 * @brief Reduce confidence in stale TSDF and occupancy observations.
 */

#include "spacemit_mapping/mapping/decay.h"
#include "input_checks.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace spacemit_mapping
{
namespace
{

void ValidateExclusions(const BlockExclusions& exclusions)
{
    if (exclusions.origin_sphere)
    {
        const auto sphere = *exclusions.origin_sphere;
        if (!std::isfinite(sphere.radius) || !std::isfinite(sphere.center.x) ||
            !std::isfinite(sphere.center.y) || !std::isfinite(sphere.center.z))
            throw std::invalid_argument("Block exclusion sphere must be finite");
    }
}

bool Excluded(Index3D index, float block_size, const BlockExclusions& exclusions)
{
    if (std::find(exclusions.blocks.begin(), exclusions.blocks.end(), index) !=
        exclusions.blocks.end())
        return true;
    if (!exclusions.origin_sphere)
        return false;
    const auto sphere = *exclusions.origin_sphere;
    const float dx = index.x * block_size - sphere.center.x;
    const float dy = index.y * block_size - sphere.center.y;
    const float dz = index.z * block_size - sphere.center.z;
    return sphere.radius > 0 && dx * dx + dy * dy + dz * dz < sphere.radius * sphere.radius;
}

class PreparedView
{
public:
    PreparedView(const CameraMapView* camera, const LidarMapView* lidar)
        : camera_(camera), lidar_(lidar)
    {
        if (camera && lidar)
            throw std::invalid_argument("Decay accepts one view type");
        if (camera)
        {
            mapping_detail::CheckImage(
                camera->depth, camera->camera.GetWidth(), camera->camera.GetHeight());
            ValidateLimits(camera->maximum_distance_m, camera->truncation_m);
            sensor_from_layer_ = InverseRigid(camera->layer_from_camera);
        }
        if (lidar)
        {
            mapping_detail::CheckImage(
                lidar->ranges, lidar->lidar.GetWidth(), lidar->lidar.GetHeight());
            ValidateLimits(lidar->maximum_distance_m, lidar->truncation_m);
            sensor_from_layer_ = InverseRigid(lidar->layer_from_sensor);
        }
    }

    std::array<std::uint32_t, kVoxelsPerBlock> IsActive(Index3D index, float voxel_size) const
    {
        std::array<std::uint32_t, kVoxelsPerBlock> result;
        result.fill(1);
        if (!camera_ && !lidar_)
            return result;
        const float block_size = voxel_size * kVoxelsPerSide;
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const Vector3f center{index.x * block_size + (i / 64 + 0.5F) * voxel_size,
                index.y * block_size + (i / 8 % 8 + 0.5F) * voxel_size,
                index.z * block_size + (i % 8 + 0.5F) * voxel_size};
            const auto p = TransformPoint(sensor_from_layer_, center);
            bool observed = false;
            if (camera_)
            {
                const auto& view = *camera_;
                const float maximum =
                    view.maximum_distance_m.value_or(std::numeric_limits<float>::max());
                Pixel2i pixel;
                if (p.z > 0 && (!(maximum > 0) || p.z <= maximum) && view.camera.Project(p, &pixel))
                {
                    const float depth = view.depth.Row(pixel.v)[pixel.u];
                    observed = std::isfinite(depth) && depth > 0 &&
                        depth - p.z >=
                            -view.truncation_m.value_or(std::numeric_limits<float>::max());
                }
            }
            else
            {
                const auto& view = *lidar_;
                const float maximum =
                    view.maximum_distance_m.value_or(std::numeric_limits<float>::max());
                const float distance = view.lidar.Range(p);
                Pixel2f pixel;
                float depth = 0;
                observed = (!(maximum > 0) || distance <= maximum) &&
                    view.lidar.Project(p, &pixel) &&
                    view.lidar.SampleRange(view.ranges, pixel, p, voxel_size, &depth) &&
                    std::isfinite(depth) && depth > 0 &&
                    depth - distance >=
                        -view.truncation_m.value_or(std::numeric_limits<float>::max());
            }
            result[i] = observed ? 0 : 1;
        }
        return result;
    }

private:
    static void ValidateLimits(std::optional<float> maximum, std::optional<float> truncation)
    {
        for (auto value : {maximum, truncation})
            if (value && !std::isfinite(*value))
                throw std::invalid_argument("Decay view limits must be finite");
    }

    const CameraMapView* camera_;
    const LidarMapView* lidar_;
    RigidTransform sensor_from_layer_;
};

template <class Layer>
std::vector<Index3D> Candidates(const Layer& layer, const BlockExclusions& exclusions)
{
    std::vector<Index3D> result;
    result.reserve(layer.Size());
    for (const auto& entry : layer.GetBlocks())
        if (!Excluded(entry.first, layer.GetBlockSize(), exclusions))
            result.push_back(entry.first);
    return result;
}

DecayResult Apply(TsdfLayer& layer, const TsdfDecayOptions& options,
    const BlockExclusions& exclusions, const CameraMapView* camera, const LidarMapView* lidar)
{
    if (!(options.free_distance_vox > 0) || !std::isfinite(options.free_distance_vox))
        throw std::invalid_argument("TSDF free distance must be positive and finite");
    const TsdfDecayKernelParams kernel{options.factor, options.minimum_weight,
        options.set_free_distance, options.free_distance_vox * layer.GetVoxelSize()};
    DecayTsdf({}, kernel, options.backend);  // Validate before any layer mutation.
    ValidateExclusions(exclusions);
    const PreparedView view(camera, lidar);
    DecayResult result;
    result.candidate_blocks = Candidates(layer, exclusions);
    result.updated_blocks.reserve(result.candidate_blocks.size());
    result.removed_blocks.reserve(result.candidate_blocks.size());
    for (auto index : result.candidate_blocks)
    {
        auto& block = *layer.Find(index);
        const auto active = view.IsActive(index, layer.GetVoxelSize());
        DecayTsdf({block.distance_m.data(), block.weight.data(), active.data(), kVoxelsPerBlock},
            kernel, options.backend);
        const bool complete = std::none_of(block.weight.begin(), block.weight.end(),
            [&](float value) { return value >= options.minimum_weight + 1.0e-6F; });
        if (complete && options.erase_decayed_blocks)
        {
            layer.Erase(index);
            result.removed_blocks.push_back(index);
        }
        else
            result.updated_blocks.push_back(index);
    }
    return result;
}

DecayResult Apply(OccupancyLayer& layer, const OccupancyDecayOptions& options,
    const BlockExclusions& exclusions, const CameraMapView* camera, const LidarMapView* lidar)
{
    DecayOccupancy(nullptr, 0, options.kernel, options.backend);
    ValidateExclusions(exclusions);
    const PreparedView view(camera, lidar);
    const float target = LogOddsFromProbability(options.kernel.target_probability);
    DecayResult result;
    result.candidate_blocks = Candidates(layer, exclusions);
    std::sort(result.candidate_blocks.begin(), result.candidate_blocks.end());
    result.updated_blocks.reserve(result.candidate_blocks.size());
    result.removed_blocks.reserve(result.candidate_blocks.size());
    for (auto index : result.candidate_blocks)
    {
        auto& values = layer.Find(index)->log_odds;
        const auto active = view.IsActive(index, layer.GetVoxelSize());
        bool changed = false;
        std::size_t begin = 0;
        while (begin < kVoxelsPerBlock)
        {
            while (begin < kVoxelsPerBlock && !active[begin])
                ++begin;
            if (begin == kVoxelsPerBlock)
                break;
            std::size_t end = begin;
            while (end < kVoxelsPerBlock && active[end])
                ++end;
            changed |= std::any_of(values.begin() + begin, values.begin() + end,
                [&](float value) { return std::abs(value - target) > 1.0e-6F; });
            DecayOccupancy(values.data() + begin, end - begin, options.kernel, options.backend);
            begin = end;
        }
        const bool complete = std::none_of(values.begin(), values.end(),
            [&](float value) { return std::abs(value - target) > 1.0e-6F; });
        if (complete && options.erase_decayed_blocks)
        {
            layer.Erase(index);
            result.removed_blocks.push_back(index);
        }
        else if (changed)
            result.updated_blocks.push_back(index);
    }
    return result;
}

}  // namespace

DecayResult DecayLayer(
    TsdfLayer& layer, const TsdfDecayOptions& options, const BlockExclusions& exclusions)
{
    return Apply(layer, options, exclusions, nullptr, nullptr);
}

DecayResult DecayLayer(TsdfLayer& layer, const TsdfDecayOptions& options,
    const BlockExclusions& exclusions, const CameraMapView& view)
{
    return Apply(layer, options, exclusions, &view, nullptr);
}

DecayResult DecayLayer(TsdfLayer& layer, const TsdfDecayOptions& options,
    const BlockExclusions& exclusions, const LidarMapView& view)
{
    return Apply(layer, options, exclusions, nullptr, &view);
}

DecayResult DecayLayer(
    OccupancyLayer& layer, const OccupancyDecayOptions& options, const BlockExclusions& exclusions)
{
    return Apply(layer, options, exclusions, nullptr, nullptr);
}

DecayResult DecayLayer(OccupancyLayer& layer, const OccupancyDecayOptions& options,
    const BlockExclusions& exclusions, const CameraMapView& view)
{
    return Apply(layer, options, exclusions, &view, nullptr);
}

DecayResult DecayLayer(OccupancyLayer& layer, const OccupancyDecayOptions& options,
    const BlockExclusions& exclusions, const LidarMapView& view)
{
    return Apply(layer, options, exclusions, nullptr, &view);
}

}  // namespace spacemit_mapping
