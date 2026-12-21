// SPDX-License-Identifier: Apache-2.0
/**
 * @file appearance_candidates.cpp
 * @brief Collect candidate blocks for camera-based color integration.
 */

#include "appearance_internal.h"
#include "frame_workspace.h"

namespace spacemit_mapping::detail
{
namespace
{

bool HasSurface(const TsdfBlock& block, float band)
{
    for (int i = 0; i < kVoxelsPerBlock; ++i)
        if (block.weight[i] > 0 && std::abs(block.distance_m[i]) < band)
            return true;
    return false;
}

std::vector<Index3D> ProjectionCandidates(const TsdfLayer& layer, const PinholeCamera& camera,
    const RigidTransform& pose, const AppearanceParams& params, float band)
{
    const float maximum = params.maximum_distance_m + band;
    Vector3f lower{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max()};
    Vector3f upper{std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest()};
    for (float depth : {1.0e-6F, maximum})
        for (Pixel2f pixel : {Pixel2f{0, 0}, Pixel2f{static_cast<float>(camera.GetWidth()), 0},
                Pixel2f{
                    static_cast<float>(camera.GetWidth()), static_cast<float>(camera.GetHeight())},
                Pixel2f{0, static_cast<float>(camera.GetHeight())}})
        {
            const auto p = TransformPoint(pose,
                {(pixel.u - camera.GetCx()) * depth / camera.GetFx(),
                    (pixel.v - camera.GetCy()) * depth / camera.GetFy(), depth});
            lower.x = std::min(lower.x, p.x);
            lower.y = std::min(lower.y, p.y);
            lower.z = std::min(lower.z, p.z);
            upper.x = std::max(upper.x, p.x);
            upper.y = std::max(upper.y, p.y);
            upper.z = std::max(upper.z, p.z);
        }
    const auto first = BlockIndexFromPosition(lower, layer.GetVoxelSize());
    const auto last = BlockIndexFromPosition(upper, layer.GetVoxelSize());
    const auto inverse = InverseRigid(pose);
    const float size = layer.GetBlockSize(),
                margin = static_cast<float>(camera.GetHeight()) / 20.0F;
    std::vector<Index3D> selected;
    for (const auto& entry : layer.GetBlocks())
    {
        const Index3D index = entry.first;
        if (index.x < first.x || index.x > last.x || index.y < first.y || index.y > last.y ||
            index.z < first.z || index.z > last.z || !HasSurface(entry.second, band))
            continue;
        const auto center = TransformPoint(inverse,
            {(static_cast<float>(index.x) + 0.5F) * size,
                (static_cast<float>(index.y) + 0.5F) * size,
                (static_cast<float>(index.z) + 0.5F) * size});
        if (!(center.z > 1.0e-6F))
            continue;
        const float u = camera.GetFx() * center.x / center.z + camera.GetCx();
        const float v = camera.GetFy() * center.y / center.z + camera.GetCy();
        if (u > -margin && u < camera.GetWidth() + margin && v > -margin &&
            v < camera.GetHeight() + margin)
            selected.push_back(index);
    }
    return selected;
}

}  // namespace

std::vector<Index3D> AppearanceCandidates(const TsdfLayer& layer, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, const AppearanceParams& params,
    int depth_factor, bool select_by_projection)
{
    const float band = params.truncation_vox * layer.GetVoxelSize();
    if (select_by_projection)
        return ProjectionCandidates(layer, camera, pose, params, band);
    BlockSet visible;
    const auto rows = static_cast<std::int64_t>(
        std::ceil(static_cast<float>(depth.GetHeight() + 1) / params.ray_subsampling));
    const auto cols = static_cast<std::int64_t>(
        std::ceil(static_cast<float>(depth.GetWidth() + 1) / params.ray_subsampling));
    for (std::int64_t row = 0; row < rows; ++row)
    {
        const auto v = std::min(
            row * params.ray_subsampling, static_cast<std::int64_t>(depth.GetHeight() - 1));
        const float full_v = static_cast<float>(v * depth_factor);
        for (std::int64_t col = 0; col < cols; ++col)
        {
            const auto u = std::min(
                col * params.ray_subsampling, static_cast<std::int64_t>(depth.GetWidth() - 1));
            const float measured = depth.At(u, v);
            if (!std::isfinite(measured) || measured <= 0)
                continue;
            const float full_u = static_cast<float>(u * depth_factor);
            // Appearance candidates use pixel corners, unlike the TSDF half-pixel rays.
            const float x = (full_u - camera.GetCx()) / camera.GetFx(),
                        y = (full_v - camera.GetCy()) / camera.GetFy();
            const float end = std::min(
                measured + band, params.maximum_distance_m / std::sqrt(x * x + y * y + 1.0F));
            const auto endpoint = TransformPoint(pose, {x * end, y * end, end});
            TraverseBlocks(pose.translation, endpoint, layer.GetBlockSize(),
                [&](Index3D index) { visible.insert(index); });
        }
    }
    std::vector<Index3D> selected;
    selected.reserve(visible.size());
    for (Index3D index : visible)
    {
        const auto* block = layer.Find(index);
        if (block && HasSurface(*block, band))
            selected.push_back(index);
    }
    return selected;
}

}  // namespace spacemit_mapping::detail
