// SPDX-License-Identifier: Apache-2.0
/**
 * @file freespace.cpp
 * @brief Track cell occupancy history to identify persistent free space.
 */

#include "spacemit_mapping/mapping/freespace.h"
#include "input_checks.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace spacemit_mapping
{
namespace
{

void Validate(FreespaceParams p)
{
    if (!(p.occupancy_distance_m > 0) || !std::isfinite(p.occupancy_distance_m) ||
        p.maximum_unobserved_interval_ms < 0 || p.minimum_free_interval_ms < 0 ||
        p.minimum_occupied_reset_ms < 0)
        throw std::invalid_argument("Invalid freespace history parameters");
}

TimestampMs SubtractTime(TimestampMs a, TimestampMs b)
{
    constexpr auto kLow = std::numeric_limits<TimestampMs>::min();
    constexpr auto kHigh = std::numeric_limits<TimestampMs>::max();
    if ((b > 0 && a < kLow + b) || (b < 0 && a > kHigh + b))
        throw std::overflow_error("Freespace timestamp difference overflows");
    return a - b;
}

TimestampMs AddTime(TimestampMs a, TimestampMs b)
{
    constexpr auto kLow = std::numeric_limits<TimestampMs>::min();
    constexpr auto kHigh = std::numeric_limits<TimestampMs>::max();
    if ((b > 0 && a > kHigh - b) || (b < 0 && a < kLow - b))
        throw std::overflow_error("Freespace occupancy duration overflows");
    return a + b;
}

bool NeighborsFree(const VoxelUpdateMask& candidates, int x, int y, int z)
{
    for (int nx = std::max(0, x - 1); nx <= std::min(7, x + 1); ++nx)
        for (int ny = std::max(0, y - 1); ny <= std::min(7, y + 1); ++ny)
            for (int nz = std::max(0, z - 1); nz <= std::min(7, z + 1); ++nz)
            {
                if (nx == x && ny == y && nz == z)
                    continue;
                if (!candidates[nx * 64 + ny * 8 + nz])
                    return false;
            }
    return true;
}

void ValidateLimits(std::optional<float> maximum, std::optional<float> truncation)
{
    for (auto value : {maximum, truncation})
        if (value && (!(*value > 0) || !std::isfinite(*value)))
            throw std::invalid_argument("Mapping view limits must be positive and finite");
}

}  // namespace

void UpdateFreespaceBlock(const TsdfBlock& input, TimestampMs previous_update_ms,
    TimestampMs current_update_ms, const FreespaceParams& params, FreespaceBlock& output,
    const VoxelUpdateMask* mask)
{
    Validate(params);
    if (current_update_ms < previous_update_ms)
        throw std::invalid_argument("Freespace timestamps must be monotonic");
    FreespaceBlock next = output;
    VoxelUpdateMask candidates{}, initialized{};
    for (int i = 0; i < kVoxelsPerBlock; ++i)
    {
        initialized[i] = next.last_occupied_timestamp_ms[i] == 0;
        if (initialized[i])
        {
            next.last_occupied_timestamp_ms[i] = current_update_ms;
            next.consecutive_occupancy_duration_ms[i] = 0;
            next.high_confidence[i] = params.initialize_free;
        }
        if (initialized[i] || (mask && !(*mask)[i]))
            continue;
        const auto age = SubtractTime(current_update_ms, next.last_occupied_timestamp_ms[i]);
        if (age <= params.maximum_unobserved_interval_ms)
            next.consecutive_occupancy_duration_ms[i] =
                AddTime(next.consecutive_occupancy_duration_ms[i],
                    SubtractTime(current_update_ms, previous_update_ms));
        else
            next.consecutive_occupancy_duration_ms[i] = 0;
        if (input.distance_m[i] <= params.occupancy_distance_m)
            next.last_occupied_timestamp_ms[i] = current_update_ms;
        candidates[i] = input.weight[i] > 1.0e-6F && next.last_occupied_timestamp_ms[i] != 0 &&
            next.last_occupied_timestamp_ms[i] <=
                SubtractTime(current_update_ms, params.minimum_free_interval_ms);
    }
    for (int i = 0; i < kVoxelsPerBlock; ++i)
    {
        if (initialized[i] || (mask && !(*mask)[i]))
            continue;
        bool free = candidates[i];
        if (free && params.check_neighborhood)
            free = NeighborsFree(candidates, i / 64, i / 8 % 8, i % 8);
        if (next.consecutive_occupancy_duration_ms[i] >= params.minimum_occupied_reset_ms)
            next.high_confidence[i] = 0;
        else
            next.high_confidence[i] = next.high_confidence[i] || free;
    }
    output = std::move(next);
}

FreespaceUpdater::FreespaceUpdater(FreespaceParams params)
{
    SetParams(params);
}

void FreespaceUpdater::SetParams(FreespaceParams params)
{
    Validate(params);
    params_ = params;
}

void FreespaceUpdater::RestoreClock(TimestampMs time)
{
    if (time < 0)
        throw std::invalid_argument("Restored history clock must be nonnegative");
    last_update_ms_ = time;
}

std::vector<Index3D> FreespaceUpdater::Update(const TsdfLayer& input,
    const std::vector<Index3D>& indices, TimestampMs time_ms, FreespaceLayer& output)
{
    return Apply(input, indices, time_ms, output, nullptr, nullptr);
}

std::vector<Index3D> FreespaceUpdater::Update(const TsdfLayer& input,
    const std::vector<Index3D>& indices, TimestampMs time_ms, FreespaceLayer& output,
    const CameraMapView& view)
{
    return Apply(input, indices, time_ms, output, &view, nullptr);
}

std::vector<Index3D> FreespaceUpdater::Update(const TsdfLayer& input,
    const std::vector<Index3D>& indices, TimestampMs time_ms, FreespaceLayer& output,
    const LidarMapView& view)
{
    return Apply(input, indices, time_ms, output, nullptr, &view);
}

std::vector<Index3D> FreespaceUpdater::Apply(const TsdfLayer& input,
    const std::vector<Index3D>& indices, TimestampMs time_ms, FreespaceLayer& output,
    const CameraMapView* camera, const LidarMapView* lidar)
{
    if (std::abs(input.GetVoxelSize() - output.GetVoxelSize()) >= 1.0e-4F)
        throw std::invalid_argument("TSDF and freespace resolutions differ");
    if (indices.empty())
        return {};
    if (time_ms < last_update_ms_)
        throw std::invalid_argument("Freespace timestamps must be monotonic");
    if (camera)
    {
        mapping_detail::CheckImage(
            camera->depth, camera->camera.GetWidth(), camera->camera.GetHeight());
        ValidateLimits(camera->maximum_distance_m, camera->truncation_m);
    }
    if (lidar)
    {
        mapping_detail::CheckImage(
            lidar->ranges, lidar->lidar.GetWidth(), lidar->lidar.GetHeight());
        ValidateLimits(lidar->maximum_distance_m, lidar->truncation_m);
    }
    for (auto index : indices)
        if (!input.Contains(index))
            throw std::invalid_argument("Freespace source block is missing");
    auto processed = indices;
    const auto camera_from_layer =
        camera ? InverseRigid(camera->layer_from_camera) : RigidTransform{};
    const auto sensor_from_layer =
        lidar ? InverseRigid(lidar->layer_from_sensor) : RigidTransform{};
    for (auto index : indices)
        output.Allocate(index);
    for (auto index : indices)
    {
        VoxelUpdateMask mask{};
        if (camera || lidar)
            for (int i = 0; i < kVoxelsPerBlock; ++i)
            {
                const Vector3f center{
                    index.x * input.GetBlockSize() + (i / 64 + 0.5F) * input.GetVoxelSize(),
                    index.y * input.GetBlockSize() + (i / 8 % 8 + 0.5F) * input.GetVoxelSize(),
                    index.z * input.GetBlockSize() + (i % 8 + 0.5F) * input.GetVoxelSize()};
                if (camera)
                {
                    const auto p = TransformPoint(camera_from_layer, center);
                    Pixel2i pixel;
                    if (!(p.z > 0) ||
                        p.z > camera->maximum_distance_m.value_or(
                                    std::numeric_limits<float>::max()) ||
                        !camera->camera.Project(p, &pixel))
                        continue;
                    const float depth = camera->depth.Row(pixel.v)[pixel.u];
                    mask[i] = std::isfinite(depth) && depth > 0 &&
                        depth - p.z >=
                            -camera->truncation_m.value_or(std::numeric_limits<float>::max());
                }
                else
                {
                    const auto p = TransformPoint(sensor_from_layer, center);
                    const float distance = lidar->lidar.Range(p);
                    Pixel2f pixel;
                    float surface = 0;
                    mask[i] = distance <=
                            lidar->maximum_distance_m.value_or(std::numeric_limits<float>::max()) &&
                        lidar->lidar.Project(p, &pixel) &&
                        lidar->lidar.SampleRange(
                            lidar->ranges, pixel, p, input.GetVoxelSize(), &surface) &&
                        surface - distance >=
                            -lidar->truncation_m.value_or(std::numeric_limits<float>::max());
                }
            }
        UpdateFreespaceBlock(*input.Find(index), last_update_ms_, time_ms, params_,
            *output.Find(index), camera || lidar ? &mask : nullptr);
    }
    last_update_ms_ = time_ms;
    return processed;
}

const FreespaceParams& FreespaceUpdater::GetParams() const noexcept
{
    return params_;
}

TimestampMs FreespaceUpdater::GetLastUpdateTime() const noexcept
{
    return last_update_ms_;
}

void FreespaceUpdater::ResetClock() noexcept
{
    last_update_ms_ = 0;
}

}  // namespace spacemit_mapping
