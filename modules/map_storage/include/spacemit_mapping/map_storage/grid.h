// SPDX-License-Identifier: Apache-2.0
/**
 * @file grid.h
 * @brief Convert world coordinates to global voxel, local voxel and block indices.
 */

#ifndef GRID_H
#define GRID_H

#include "spacemit_mapping/map_storage/blocks.h"

namespace spacemit_mapping
{

// Flatten a block-local index, with Z contiguous. Reject coordinates outside [0, 8).
int LinearIndex(Index3D local);
// Invert LinearIndex. Throw std::out_of_range for indices outside [0, 512).
Index3D LocalIndex(int linear);
// Use floor division so negative voxels belong to the block below the origin.
Index3D BlockIndexFromVoxel(Index3D global);
// Return the nonnegative coordinates of the voxel within its block.
Index3D LocalIndexFromVoxel(Index3D global);
// Combine block and local coordinates, checking that each signed index is representable.
Index3D GlobalVoxelIndex(Index3D block, Index3D local);
// Return the voxel containing position_m. The resolution must be positive and finite.
Index3D VoxelIndexFromPosition(Vector3f position_m, float voxel_size_m);
// Return the block containing position_m at the supplied voxel resolution.
Index3D BlockIndexFromPosition(Vector3f position_m, float voxel_size_m);
// Return the centre of a valid local voxel in map coordinates, in metres.
Vector3f VoxelCenter(Index3D block, Index3D local, float voxel_size_m);

namespace detail
{

inline float RoundingBarrier(float value)
{
#if defined(__has_builtin)
#if __has_builtin(__builtin_assoc_barrier)
    return __builtin_assoc_barrier(value);
#endif
#endif
    volatile float rounded = value;
    return rounded;
}

}  // namespace detail

// Hot-path form: caller validates local in [0,8) and consistent positive sizes.
// Keep products/additions rounded separately across compilers that contract FMA.
inline float VoxelCenterCoordinate(
    std::int32_t block, int local, float block_size_m, float voxel_size_m)
{
    const float half_voxel = block_size_m * (0.5F / static_cast<float>(kVoxelsPerSide));
    const float block_offset = detail::RoundingBarrier(block_size_m * static_cast<float>(block));
    const float local_offset = detail::RoundingBarrier(voxel_size_m * static_cast<float>(local));
    const float corner = detail::RoundingBarrier(block_offset + local_offset);
    return corner + half_voxel;
}

}  // namespace spacemit_mapping

#endif  // GRID_H
