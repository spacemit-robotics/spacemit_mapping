// SPDX-License-Identifier: Apache-2.0
/**
 * @file appearance.cpp
 * @brief Apply voxel colors to vertices in extracted mesh blocks.
 */

#include "spacemit_mapping/surface/mesh.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{

void UpdateMeshColors(
    const ColorLayer& colors, const std::vector<Index3D>& indices, MeshLayer& output)
{
    if (std::abs(colors.GetBlockSize() - output.GetBlockSize()) > 1.0e-6F)
        throw std::invalid_argument("Color and mesh block sizes differ");
    const auto cell = [](float value)
    {
        if (!std::isfinite(value))
            throw std::domain_error("Mesh color lookup position must be finite");
        if (value <= 0)
            return 0;
        if (value >= 7)
            return 7;
        return static_cast<int>(value);
    };
    for (auto index : indices)
    {
        auto* mesh = output.Find(index);
        if (!mesh)
            continue;
        mesh->colors.resize(mesh->vertices.size(), Rgb8{127, 127, 127});
        const auto* source = colors.Find(index);
        if (!source)
            continue;
        const Vector3f origin{index.x * colors.GetBlockSize(), index.y * colors.GetBlockSize(),
            index.z * colors.GetBlockSize()};
        for (std::size_t i = 0; i < mesh->vertices.size(); ++i)
        {
            const auto p = mesh->vertices[i];
            const int x = cell((p.x - origin.x) / colors.GetVoxelSize());
            const int y = cell((p.y - origin.y) / colors.GetVoxelSize());
            const int z = cell((p.z - origin.z) / colors.GetVoxelSize());
            mesh->colors[i] = source->voxels[x * 64 + y * 8 + z].color;
        }
    }
}

void UpdateMeshColors(const ColorLayer& colors, MeshLayer& output)
{
    auto indices = output.GetIndices();
    std::sort(indices.begin(), indices.end());
    UpdateMeshColors(colors, indices, output);
}

}  // namespace spacemit_mapping
