// SPDX-License-Identifier: Apache-2.0
/**
 * @file depth_point_map.cpp
 * @brief Accumulate timestamped depth observations in a sparse point map.
 */

#include "spacemit_mapping/mapping/depth_point_map.h"

#include "spacemit_mapping/map_storage/grid.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{

DepthPointMap::DepthPointMap(DepthPointMapOptions options) : options_(options)
{
    if (!std::isfinite(options_.voxel_size_m) || options_.voxel_size_m <= 0 ||
        !std::isfinite(options_.minimum_depth_m) || options_.minimum_depth_m < 0 ||
        !std::isfinite(options_.maximum_range_m) ||
        options_.maximum_range_m <= options_.minimum_depth_m || options_.pixel_stride < 1)
        throw std::invalid_argument("Invalid XYZ depth map limits");
}

std::size_t DepthPointMap::Integrate(
    ImageView<float> depth, const PinholeCamera& camera, const RigidTransform& map_from_camera)
{
    if (depth.GetWidth() != static_cast<std::size_t>(camera.GetWidth()) ||
        depth.GetHeight() != static_cast<std::size_t>(camera.GetHeight()))
        throw std::invalid_argument("XYZ depth dimensions do not match camera intrinsics");
    const double maximum_squared =
        static_cast<double>(options_.maximum_range_m) * options_.maximum_range_m;
    const auto stride = static_cast<std::size_t>(options_.pixel_stride);
    std::size_t observations = 0;
    for (std::size_t v = 0; v < depth.GetHeight(); v += stride)
    {
        const auto* row = depth.Row(v);
        for (std::size_t u = 0; u < depth.GetWidth(); u += stride)
        {
            const float z = row[u];
            if (!std::isfinite(z) || z <= 0 || z < options_.minimum_depth_m ||
                z > options_.maximum_range_m)
                continue;

            // Depth descriptor intrinsics are in integer-centred image coordinates.
            const auto point =
                camera.Unproject(Pixel2f{static_cast<float>(u), static_cast<float>(v)}, z);
            const double range_squared = static_cast<double>(point.x) * point.x +
                static_cast<double>(point.y) * point.y + static_cast<double>(point.z) * point.z;
            if (range_squared > maximum_squared)
                continue;

            const auto world = TransformPoint(map_from_camera, point);
            auto& cell = cells_[VoxelIndexFromPosition(world, options_.voxel_size_m)];
            if (cell.count == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("XYZ voxel observation count overflow");
            ++cell.count;
            const std::array<double, 3> coordinates{world.x, world.y, world.z};
            for (std::size_t axis = 0; axis < coordinates.size(); ++axis)
                cell.centroid[axis] += (coordinates[axis] - cell.centroid[axis]) / cell.count;
            ++observations;
        }
    }
    return observations;
}

void DepthPointMap::ForEachPoint(const std::function<void(Vector3f)>& visit) const
{
    for (const auto& entry : cells_)
    {
        const auto& centroid = entry.second.centroid;
        visit({static_cast<float>(centroid[0]), static_cast<float>(centroid[1]),
            static_cast<float>(centroid[2])});
    }
}

const DepthPointMapOptions& DepthPointMap::GetOptions() const noexcept
{
    return options_;
}

std::size_t DepthPointMap::Size() const noexcept
{
    return cells_.size();
}

}  // namespace spacemit_mapping
