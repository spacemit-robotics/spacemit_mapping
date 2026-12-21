// SPDX-License-Identifier: Apache-2.0
/**
 * @file surface_consumer.cpp
 * @brief Extract a triangle mesh from a synthetic TSDF layer.
 */

#include "spacemit_mapping/surface/mesh.h"
#include "spacemit_mapping/surface/points.h"

#include <iostream>

int main()
{
    using spacemit_mapping::ExtractSurfacePoints;
    using spacemit_mapping::MeshExtractor;
    using spacemit_mapping::MeshLayer;
    using spacemit_mapping::TsdfLayer;
    TsdfLayer input(0.1F);
    auto& block = input.Allocate({0, 0, 0});
    block.weight.fill(1);
    for (int i = 0; i < 512; ++i)
        block.distance_m[i] = (i % 8 + 0.5F) * 0.1F - 0.4F;
    MeshLayer mesh(input.GetVoxelSize());
    const auto update = MeshExtractor().UpdateAll(input, mesh);
    const auto points = ExtractSurfacePoints(input);
    const auto snapshot = mesh.CopyUpdates(update.processed_blocks);
    input.Clear();
    mesh.Clear();
    if (snapshot.size() != 1 || snapshot[0].removed || snapshot[0].block.triangles.empty() ||
        points.empty())
        return 1;
    std::cout << "surface_points=" << points.size()
                << " mesh_vertices=" << snapshot[0].block.vertices.size()
                << " mesh_triangles=" << snapshot[0].block.triangles.size() / 3 << '\n';
}
