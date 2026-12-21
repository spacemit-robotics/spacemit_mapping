// SPDX-License-Identifier: Apache-2.0
/**
 * @file dynamics.cpp
 * @brief Classify dynamic depth observations against free-space history.
 */

#include "spacemit_mapping/mapping/dynamics.h"
#include "spacemit_mapping/map_storage/grid.h"
#include "input_checks.h"

#include <algorithm>
#include <cmath>

namespace spacemit_mapping
{
namespace
{

template <class Unproject>
DynamicsFrame Detect(ImageView<float> depth, const RigidTransform& pose,
    const FreespaceLayer& history, Unproject unproject)
{
    DynamicsFrame result;
    result.width = depth.GetWidth();
    result.height = depth.GetHeight();
    const auto count = result.width * result.height;
    result.mask.resize(count);
    result.overlay.assign(count, Rgb8{255, 255, 255});
    result.points.reserve(count / 16);
    const float inverse_size = 1 / history.GetVoxelSize();
    for (std::size_t y = 0; y < result.height; ++y)
        for (std::size_t x = 0; x < result.width; ++x)
        {
            const auto i = y * result.width + x;
            const float distance = depth.Row(y)[x];
            if (!std::isfinite(distance) || !(distance > 0))
                continue;
            const auto p =
                TransformPoint(pose, unproject(static_cast<int>(x), static_cast<int>(y), distance));
            const auto gx = mapping_detail::FloorCoordinate(p.x * inverse_size);
            const auto gy = mapping_detail::FloorCoordinate(p.y * inverse_size);
            const auto gz = mapping_detail::FloorCoordinate(p.z * inverse_size);
            if (!gx || !gy || !gz)
                continue;
            const Index3D global{*gx, *gy, *gz};
            const auto* block = history.Find(BlockIndexFromVoxel(global));
            if (!block)
                continue;
            const bool dynamic =
                block->high_confidence[LinearIndex(LocalIndexFromVoxel(global))] != 0;
            const auto gray =
                static_cast<std::uint8_t>(std::min(distance * (255.0F / 10.0F), 255.0F));
            result.mask[i] = dynamic ? 255 : 0;
            result.overlay[i] = {static_cast<std::uint8_t>(dynamic ? 255 : 0), gray, gray};
            if (dynamic)
                result.points.push_back(p);
        }
    return result;
}

}  // namespace

DynamicsFrame DetectDynamics(ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& layer_from_camera, const FreespaceLayer& history)
{
    mapping_detail::CheckImage(depth, camera.GetWidth(), camera.GetHeight());
    return Detect(depth, layer_from_camera, history,
        [&](int x, int y, float d)
        {
            return Vector3f{(float(x) + 0.5F - camera.GetCx()) * d / camera.GetFx(),
                (float(y) + 0.5F - camera.GetCy()) * d / camera.GetFy(), d};
        });
}

DynamicsFrame DetectDynamics(ImageView<float> ranges, const Lidar& lidar,
    const RigidTransform& layer_from_sensor, const FreespaceLayer& history)
{
    mapping_detail::CheckImage(ranges, lidar.GetWidth(), lidar.GetHeight());
    return Detect(ranges, layer_from_sensor, history,
        [&](int x, int y, float d) { return lidar.Unproject(Pixel2i{x, y}, d); });
}

}  // namespace spacemit_mapping
