// SPDX-License-Identifier: Apache-2.0
/**
 * @file pcd.h
 * @brief Write XYZ point clouds in the PCD file format.
 */

#ifndef PCD_H
#define PCD_H

#include "spacemit_mapping/mapping/depth_point_map.h"

#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <string>

namespace spacemit_mapping
{

// Write a binary XYZ PCD in a fresh file. Publish the completed file atomically.
// The caller must keep the map unchanged for the duration of the call.
void WriteXyzPcd(
    const std::filesystem::path& path, const DepthPointMap& map, const std::string& frame_id);

}  // namespace spacemit_mapping

#endif  // PCD_H
