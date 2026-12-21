// SPDX-License-Identifier: Apache-2.0
/**
 * @file topology.h
 * @brief Resolve voxel cube cases to mesh triangle edges.
 */

#ifndef TOPOLOGY_H
#define TOPOLOGY_H

#include <cstdint>

namespace spacemit_mapping
{
// The same attributed topology used by CPU extraction and GPU geometry preparation.
// Sixteen entries, terminated by -1; storage lives for the program lifetime.
const std::int8_t* CubeTriangleEdges(std::uint8_t configuration) noexcept;
}  // namespace spacemit_mapping

#endif  // TOPOLOGY_H
