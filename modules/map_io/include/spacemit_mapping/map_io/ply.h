// SPDX-License-Identifier: Apache-2.0
/**
 * @file ply.h
 * @brief Export map surfaces, meshes and distance fields in PLY format.
 */

#ifndef PLY_H
#define PLY_H

#include "spacemit_mapping/distance_field/field.h"
#include "spacemit_mapping/surface/mesh.h"
#include "spacemit_mapping/surface/points.h"

#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.

namespace spacemit_mapping
{

void WriteSurfacePly(
    const std::filesystem::path& path, const TsdfLayer& layer, SurfacePointParams params = {});
void WriteMeshPly(
    const std::filesystem::path& path, const MeshLayer& layer, bool include_normals = false);
void WriteDistancePly(const std::filesystem::path& path, const EsdfLayer& layer,
    std::optional<float> output_height_m = std::nullopt);
void WriteDistancePly(
    const std::filesystem::path& path, const DistanceFieldState& state, bool slice = false);

}  // namespace spacemit_mapping

#endif  // PLY_H
