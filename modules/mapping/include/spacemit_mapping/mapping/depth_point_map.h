// SPDX-License-Identifier: Apache-2.0
/**
 * @file depth_point_map.h
 * @brief Accumulate timestamped depth observations in a sparse point map.
 */

#ifndef DEPTH_POINT_MAP_H
#define DEPTH_POINT_MAP_H

#include "spacemit_mapping/core/image_view.h"
#include "spacemit_mapping/geometry/camera.h"
#include "spacemit_mapping/geometry/rigid_transform.h"

#include <array>
#include <cstdint>
#include <functional>
#include <unordered_map>

namespace spacemit_mapping
{

struct DepthPointMapOptions
{
    float voxel_size_m = 0.05F;
    float minimum_depth_m = 0.0F;
    float maximum_range_m = 3.0F;
    int pixel_stride = 1;
};

// Each world voxel stores the centroid of its actual depth observations.
// Owns no input pixels. The caller serializes integration and export.
class DepthPointMap
{
public:
    explicit DepthPointMap(DepthPointMapOptions options = {});

    // Input is optical Z in metres with intrinsics for integer pixel centres.
    // The near bound is an inclusive Z
    // limit; the far bound is an inclusive Euclidean distance from the camera.
    std::size_t Integrate(
        ImageView<float> depth, const PinholeCamera& camera, const RigidTransform& map_from_camera);

    const DepthPointMapOptions& GetOptions() const noexcept;
    std::size_t Size() const noexcept;
    void ForEachPoint(const std::function<void(Vector3f)>& visit) const;

private:
    struct Cell
    {
        std::array<double, 3> centroid{};
        std::uint64_t count = 0;
    };

    DepthPointMapOptions options_;
    std::unordered_map<Index3D, Cell, Index3DHash> cells_;
};

}  // namespace spacemit_mapping

#endif  // DEPTH_POINT_MAP_H
