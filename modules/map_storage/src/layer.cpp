// SPDX-License-Identifier: Apache-2.0
/**
 * @file layer.cpp
 * @brief Manage sparse voxel blocks and copy ordered updates for replication.
 */

#include "spacemit_mapping/map_storage/layer.h"

#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{

LayerBase::LayerBase(float voxel_size_m) : voxel_size_(voxel_size_m)
{
    if (!(voxel_size_m > 0) || !std::isfinite(voxel_size_m * kVoxelsPerSide))
        throw std::invalid_argument("Voxel and block sizes must be positive and finite");
}

}  // namespace spacemit_mapping
