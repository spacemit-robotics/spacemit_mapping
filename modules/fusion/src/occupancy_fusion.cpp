// SPDX-License-Identifier: Apache-2.0
/**
 * @file occupancy_fusion.cpp
 * @brief Accumulate range measurements as occupancy log odds.
 */

#include "frame_workspace.h"

namespace spacemit_mapping
{

struct OccupancyFusion::Workspace
{
    detail::CameraRays rays;
    detail::FrameScratch scratch;
};

OccupancyFusion::OccupancyFusion(OccupancyFrameParams params)
    : workspace_(std::make_unique<Workspace>()), params_(params)
{
    SetParams(params);
}

OccupancyFusion::~OccupancyFusion() = default;
OccupancyFusion::OccupancyFusion(OccupancyFusion&&) noexcept = default;
OccupancyFusion& OccupancyFusion::operator=(OccupancyFusion&&) noexcept = default;

void OccupancyFusion::SetParams(const OccupancyFrameParams& params)
{
    detail::ValidateSampling(params.maximum_distance_m, params.ray_subsampling);
    if (!(params.truncation_vox > 0) || !std::isfinite(params.truncation_vox))
        throw std::invalid_argument("Occupancy truncation must be finite and positive");
    (void)FuseOccupancy({}, params.kernel, params.backend);
    params_ = params;
}

OccupancyFrameResult OccupancyFusion::IntegrateCamera(OccupancyLayer& layer, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    return CameraImpl(layer, depth, camera, pose, mask, nullptr);
}

OccupancyFrameResult OccupancyFusion::IntegrateCameraInBlocks(OccupancyLayer& layer,
    ImageView<float> depth, const PinholeCamera& camera, const RigidTransform& pose,
    const std::vector<Index3D>& selected, ImageView<std::uint8_t> mask)
{
    return CameraImpl(layer, depth, camera, pose, mask, &selected);
}

OccupancyFrameResult OccupancyFusion::CameraImpl(OccupancyLayer& layer, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask,
    const std::vector<Index3D>* selected)
{
    detail::ValidateFrame(camera.GetWidth(), camera.GetHeight(), depth, pose, mask);
    if (!workspace_)
        throw std::logic_error("Fusion workspace has been moved");
    auto& work = *workspace_;
    work.rays.Prepare(camera);
    detail::BlockSet visible;
    if (selected)
        visible.insert(selected->begin(), selected->end());
    else
        detail::CameraBlocks(depth, camera, pose, work.rays,
            params_.truncation_vox * layer.GetVoxelSize(), params_.maximum_distance_m,
            params_.ray_subsampling, layer.GetBlockSize(),
            [&](Index3D index) { visible.insert(index); });
    OccupancyFrameResult result;
    for (Index3D index : visible)
    {
        const auto before = layer.Size();
        layer.Allocate(index);
        result.stats.allocated_blocks += layer.Size() - before;
    }
    result.stats.visible_blocks = visible.size();
    result.updated_blocks.assign(visible.begin(), visible.end());
    std::sort(result.updated_blocks.begin(), result.updated_blocks.end());
    const auto inverse = InverseRigid(pose);
    for (Index3D index : visible)
    {
        result.stats.candidate_voxels += work.scratch.ProjectCameraBlock(index,
            layer.GetVoxelSize(), depth, camera, inverse, params_.maximum_distance_m, mask, true);
        auto& block = layer.GetBlocks().at(index);
        result.stats.updated_voxels += FuseOccupancy(
            {block.log_odds.data(), work.scratch.surface.data(), work.scratch.voxel.data(),
                work.scratch.active.data(), kVoxelsPerBlock},
            params_.kernel, params_.backend);
    }
    return result;
}

OccupancyFrameResult OccupancyFusion::IntegrateLidar(OccupancyLayer& layer, ImageView<float> ranges,
    const Lidar& lidar, const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    detail::ValidateFrame(lidar.GetWidth(), lidar.GetHeight(), ranges, pose, mask);
    if (!workspace_)
        throw std::logic_error("Fusion workspace has been moved");
    auto& work = *workspace_;
    const float step = layer.GetBlockSize() * 0.5F;
    const float inverse_size = 1.0F / layer.GetBlockSize();
    const float extension = std::max(params_.kernel.surface_half_width_m, layer.GetVoxelSize());
    detail::BlockSet visible;
    for (int v = 0; v < lidar.GetHeight(); ++v)
        for (int u = 0; u < lidar.GetWidth(); ++u)
        {
            const float range = ranges.At(u, v);
            if (!std::isfinite(range) || range <= 0 || range > params_.maximum_distance_m)
                continue;
            const auto ray = lidar.Ray(Pixel2i{u, v});
            const float end = std::min(range + extension, params_.maximum_distance_m);
            for (float distance = 0; distance <= end + 0.5F * step; distance += step)
            {
                const auto point =
                    TransformPoint(pose, {ray.x * distance, ray.y * distance, ray.z * distance});
                visible.insert(detail::ScaledBlockIndex(point, inverse_size));
            }
        }
    OccupancyFrameResult result;
    for (Index3D index : visible)
    {
        const auto before = layer.Size();
        layer.Allocate(index);
        result.stats.allocated_blocks += layer.Size() - before;
    }
    result.stats.visible_blocks = visible.size();
    result.updated_blocks.assign(visible.begin(), visible.end());
    std::sort(result.updated_blocks.begin(), result.updated_blocks.end());
    const auto inverse = InverseRigid(pose);
    for (Index3D index : visible)
    {
        result.stats.candidate_voxels += work.scratch.ProjectLidarBlock(index, layer.GetVoxelSize(),
            ranges, lidar, inverse, params_.maximum_distance_m, mask, true);
        auto& block = layer.GetBlocks().at(index);
        result.stats.updated_voxels += FuseOccupancy(
            {block.log_odds.data(), work.scratch.surface.data(), work.scratch.voxel.data(),
                work.scratch.active.data(), kVoxelsPerBlock},
            params_.kernel, params_.backend);
    }
    return result;
}

const OccupancyFrameParams& OccupancyFusion::GetParams() const noexcept
{
    return params_;
}

}  // namespace spacemit_mapping
