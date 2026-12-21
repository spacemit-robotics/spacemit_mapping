// SPDX-License-Identifier: Apache-2.0
/**
 * @file topology.cpp
 * @brief Resolve voxel cube cases to mesh triangle edges.
 */

#include "spacemit_mapping/surface/topology.h"
#include "cube_cases.h"

namespace spacemit_mapping
{
const std::int8_t* CubeTriangleEdges(std::uint8_t configuration) noexcept
{
    return surface_detail::kTriangleEdges[configuration];
}
}  // namespace spacemit_mapping
