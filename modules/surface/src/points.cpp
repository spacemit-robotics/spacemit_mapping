// SPDX-License-Identifier: Apache-2.0
/**
 * @file points.cpp
 * @brief Extract confidence-filtered surface points from the signed distance field.
 */

#include "spacemit_mapping/surface/points.h"

#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{

std::vector<SurfacePoint> ExtractSurfacePoints(
    const TsdfLayer& input, const std::vector<Index3D>& indices, SurfacePointParams params)
{
    if (!std::isfinite(params.maximum_absolute_distance_m) ||
        !std::isfinite(params.minimum_weight) || params.minimum_weight < 0)
        throw std::invalid_argument(
            "Surface point thresholds must be finite and weight nonnegative");
    const float maximum = params.maximum_absolute_distance_m < 0
        ? input.GetVoxelSize()
        : params.maximum_absolute_distance_m;
    const float block_size = input.GetBlockSize(), voxel_size = input.GetVoxelSize();
    std::vector<SurfacePoint> result;
    for (auto index : indices)
    {
        const auto* block = input.Find(index);
        if (!block)
            continue;
        for (int x = 0; x < 8; ++x)
            for (int y = 0; y < 8; ++y)
                for (int z = 0; z < 8; ++z)
                {
                    const int i = x * 64 + y * 8 + z;
                    if (!(block->weight[i] >= params.minimum_weight &&
                            std::abs(block->distance_m[i]) <= maximum))
                        continue;
                    result.push_back({{index.x * block_size + (x + 0.5F) * voxel_size,
                                            index.y * block_size + (y + 0.5F) * voxel_size,
                                            index.z * block_size + (z + 0.5F) * voxel_size},
                        block->distance_m[i], block->weight[i],
                        {block->red[i], block->green[i], block->blue[i]}});
                }
    }
    return result;
}

std::vector<SurfacePoint> ExtractSurfacePoints(const TsdfLayer& input, SurfacePointParams params)
{
    return ExtractSurfacePoints(input, input.GetIndices(), params);
}

}  // namespace spacemit_mapping
