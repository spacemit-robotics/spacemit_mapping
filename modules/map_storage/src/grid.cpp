// SPDX-License-Identifier: Apache-2.0
/**
 * @file grid.cpp
 * @brief Convert world coordinates to global voxel, local voxel and block indices.
 */

#include "spacemit_mapping/map_storage/grid.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

void ValidateSize(float size)
{
    if (!(size > 0) || !std::isfinite(size * kVoxelsPerSide))
        throw std::invalid_argument("Voxel and block sizes must be positive and finite");
}

std::int32_t CheckedFloor(float value)
{
    const double floor = std::floor(static_cast<double>(value));
    if (!std::isfinite(floor) || floor < std::numeric_limits<std::int32_t>::min() ||
        floor > std::numeric_limits<std::int32_t>::max())
        throw std::out_of_range("Position lies outside the integer grid");
    return static_cast<std::int32_t>(floor);
}

std::int32_t Combine(std::int32_t block, std::int32_t local)
{
    const std::int64_t value = static_cast<std::int64_t>(block) * kVoxelsPerSide + local;
    if (value < std::numeric_limits<std::int32_t>::min() ||
        value > std::numeric_limits<std::int32_t>::max())
        throw std::out_of_range("Block/local pair lies outside the integer grid");
    return static_cast<std::int32_t>(value);
}

}  // namespace

int LinearIndex(Index3D local)
{
    if (local.x < 0 || local.y < 0 || local.z < 0 || local.x >= kVoxelsPerSide ||
        local.y >= kVoxelsPerSide || local.z >= kVoxelsPerSide)
        throw std::out_of_range("Local voxel coordinate must be in [0,8)");
    return (local.x * kVoxelsPerSide + local.y) * kVoxelsPerSide + local.z;
}

Index3D LocalIndex(int linear)
{
    if (linear < 0 || linear >= kVoxelsPerBlock)
        throw std::out_of_range("Linear voxel index must be in [0,512)");
    constexpr int kVoxelsPerPlane = kVoxelsPerSide * kVoxelsPerSide;
    return {linear / kVoxelsPerPlane, (linear / kVoxelsPerSide) % kVoxelsPerSide,
        linear % kVoxelsPerSide};
}

Index3D BlockIndexFromVoxel(Index3D global)
{
    return {FloorDiv(global.x, kVoxelsPerSide), FloorDiv(global.y, kVoxelsPerSide),
        FloorDiv(global.z, kVoxelsPerSide)};
}

Index3D LocalIndexFromVoxel(Index3D global)
{
    const auto block = BlockIndexFromVoxel(global);
    return {global.x - block.x * kVoxelsPerSide, global.y - block.y * kVoxelsPerSide,
        global.z - block.z * kVoxelsPerSide};
}

Index3D GlobalVoxelIndex(Index3D block, Index3D local)
{
    (void)LinearIndex(local);
    return {Combine(block.x, local.x), Combine(block.y, local.y), Combine(block.z, local.z)};
}

Index3D VoxelIndexFromPosition(Vector3f position, float size)
{
    ValidateSize(size);
    return {CheckedFloor(position.x / size), CheckedFloor(position.y / size),
        CheckedFloor(position.z / size)};
}

Index3D BlockIndexFromPosition(Vector3f position, float size)
{
    ValidateSize(size);
    const float block_size = size * kVoxelsPerSide;
    return {CheckedFloor(position.x / block_size), CheckedFloor(position.y / block_size),
        CheckedFloor(position.z / block_size)};
}

Vector3f VoxelCenter(Index3D block, Index3D local, float size)
{
    ValidateSize(size);
    (void)LinearIndex(local);
    const float block_size = size * kVoxelsPerSide;
    return {VoxelCenterCoordinate(block.x, local.x, block_size, size),
        VoxelCenterCoordinate(block.y, local.y, block_size, size),
        VoxelCenterCoordinate(block.z, local.z, block_size, size)};
}

}  // namespace spacemit_mapping
