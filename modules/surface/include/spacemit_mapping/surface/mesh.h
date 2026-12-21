// SPDX-License-Identifier: Apache-2.0
/**
 * @file mesh.h
 * @brief Extract and update triangle meshes from TSDF blocks.
 */

#ifndef MESH_H
#define MESH_H

#include "spacemit_mapping/map_storage/layer.h"

namespace spacemit_mapping
{

struct MeshBlock
{
    std::vector<Vector3f> vertices;
    std::vector<Vector3f> normals;
    std::vector<Rgb8> colors;
    std::vector<std::int32_t> triangles;
    void Clear() noexcept;
};

// Construct with voxel size (metres); blocks own their vectors and snapshots.
using MeshLayer = BlockLayer<MeshBlock>;

struct MeshParams
{
    float minimum_weight = 1.0e-4F;
    bool weld = true;
};

struct MeshUpdate
{
    // Resident input blocks in request order, including duplicates/empty output.
    std::vector<Index3D> processed_blocks;
};

class MeshExtractor
{
public:
    explicit MeshExtractor(MeshParams params = {});
    const MeshParams& GetParams() const noexcept;
    void SetParams(MeshParams params);
    MeshUpdate Update(
        const TsdfLayer& input, const std::vector<Index3D>& indices, MeshLayer& output) const;
    MeshUpdate UpdateAll(const TsdfLayer& input, MeshLayer& output) const;

private:
    MeshParams params_;
};

// Stable millimetre-hash merge; retains the first normal and complete color.
// Throws before mutation for malformed vectors/indices or unhashable positions.
void WeldVertices(MeshBlock& mesh);

void UpdateMeshColors(
    const ColorLayer& colors, const std::vector<Index3D>& indices, MeshLayer& output);
void UpdateMeshColors(const ColorLayer& colors, MeshLayer& output);

}  // namespace spacemit_mapping

#endif  // MESH_H
