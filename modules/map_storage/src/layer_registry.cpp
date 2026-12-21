// SPDX-License-Identifier: Apache-2.0
/**
 * @file layer_registry.cpp
 * @brief Validate the shared layer resolution and manage registered layers.
 */

#include "spacemit_mapping/map_storage/layer_registry.h"

namespace spacemit_mapping
{

LayerRegistry::LayerRegistry(float voxel_size_m) : resolution_(voxel_size_m)
{
    // Reuse the same size validation without allocating a resident block.
    TsdfLayer validated(voxel_size_m);
}

float LayerRegistry::GetVoxelSize() const noexcept
{
    return resolution_;
}

float LayerRegistry::GetBlockSize() const noexcept
{
    return resolution_ * kVoxelsPerSide;
}

bool LayerRegistry::IsEmpty() const noexcept
{
    return layers_.empty();
}

std::size_t LayerRegistry::Size() const noexcept
{
    return layers_.size();
}

void LayerRegistry::Clear() noexcept
{
    layers_.clear();
}

}  // namespace spacemit_mapping
