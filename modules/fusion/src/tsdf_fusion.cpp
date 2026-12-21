// SPDX-License-Identifier: Apache-2.0
/**
 * @file tsdf_fusion.cpp
 * @brief Project range measurements into truncated signed distance blocks.
 */

#include "frame_workspace.h"
#include "kernels_internal.h"

namespace spacemit_mapping
{

struct TsdfFusion::Workspace
{
    detail::OrderedBlockKeys keys;
    detail::CameraRays rays;
    detail::FrameScratch scratch;
};

TsdfFusion::TsdfFusion(TsdfFrameParams params)
    : workspace_(std::make_unique<Workspace>()), params_(params)
{
    SetParams(params);
}

TsdfFusion::~TsdfFusion() = default;
TsdfFusion::TsdfFusion(TsdfFusion&&) noexcept = default;
TsdfFusion& TsdfFusion::operator=(TsdfFusion&&) noexcept = default;

void TsdfFusion::SetParams(const TsdfFrameParams& params)
{
    detail::ValidateSampling(params.maximum_distance_m, params.ray_subsampling);
    (void)FuseTsdf({}, params.kernel, params.backend);
    params_ = params;
}

TsdfFrameResult TsdfFusion::IntegrateCamera(TsdfLayer& layer, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<Rgb8> rgb,
    ImageView<std::uint8_t> mask)
{
    detail::ValidateFrame(camera.GetWidth(), camera.GetHeight(), depth, pose, mask);
    if (!rgb.IsEmpty() &&
        (rgb.GetWidth() != depth.GetWidth() || rgb.GetHeight() != depth.GetHeight()))
        throw std::invalid_argument("Aligned RGB and depth dimensions must agree");
    if (!workspace_)
        throw std::logic_error("Fusion workspace has been moved");
    auto& work = *workspace_;
    work.rays.Prepare(camera);
    work.keys.Reset();
    TsdfFrameResult result;
    const auto before = layer.Size();
    detail::CameraBlocks(depth, camera, pose, work.rays, params_.kernel.truncation_m,
        params_.maximum_distance_m, params_.ray_subsampling, layer.GetBlockSize(),
        [&](Index3D index)
        {
            ++result.stats.candidate_block_keys;
            if (!work.keys.Add(index))
                layer.Allocate(index);
        });
    result.view_blocks = work.keys.GetIndices();
    result.stats.unique_block_keys = result.view_blocks.size();
    for (Index3D index : result.view_blocks)
        layer.Allocate(index);
    result.stats.allocated_blocks = layer.Size() - before;
    const auto inverse = InverseRigid(pose);
    auto& scratch = work.scratch;
    for (auto& entry : layer.GetBlocks())
    {
        const Index3D index = entry.first;
        auto& block = entry.second;
        if (params_.cull_blocks &&
            detail::OutsideCamera(
                index, layer.GetBlockSize(), inverse, camera, params_.maximum_distance_m))
        {
            ++result.stats.culled_blocks;
            continue;
        }
        result.stats.candidate_voxels += scratch.ProjectCameraBlock(index, layer.GetVoxelSize(),
            depth, camera, inverse, params_.maximum_distance_m, mask, false);
        const auto counts =
            FuseTsdf({block.distance_m.data(), block.weight.data(), scratch.surface.data(),
                        scratch.voxel.data(), scratch.projected.data(), scratch.active.data(),
                        kVoxelsPerBlock},
                params_.kernel, params_.backend);
        result.stats.kernel.updated += counts.updated;
        result.stats.kernel.reset += counts.reset;
        result.stats.kernel.invalid_decayed += counts.invalid_decayed;
        if (counts.updated)
            result.updated_blocks.push_back(index);
        if (rgb.IsEmpty())
            continue;
        std::size_t painted = 0;
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            if (!scratch.projected[i] || !std::isfinite(scratch.surface[i]) ||
                scratch.surface[i] <= 0 || std::abs(scratch.sdf[i]) > layer.GetVoxelSize())
                continue;
            const auto color = rgb.At(scratch.pixels[i].u, scratch.pixels[i].v);
            const float previous = block.color_weight[i];
            const float denominator = previous + 1.0F;
            const float old_scale = previous / denominator, new_scale = 1.0F / denominator;
            const auto blend = [old_scale, new_scale](std::uint8_t old, std::uint8_t measured)
            {
                return static_cast<std::uint8_t>(
                    std::clamp(old_scale * old + new_scale * measured, 0.0F, 255.0F));
            };
            block.red[i] = blend(block.red[i], color.red);
            block.green[i] = blend(block.green[i], color.green);
            block.blue[i] = blend(block.blue[i], color.blue);
            block.color_weight[i] = std::min(previous + 1.0F, params_.kernel.maximum_weight);
            ++painted;
        }
        if (painted)
            result.color_blocks.push_back(index);
        result.stats.colored_voxels += painted;
    }
    return result;
}

TsdfFrameResult TsdfFusion::IntegrateLidar(TsdfLayer& layer, ImageView<float> ranges,
    const Lidar& lidar, const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    detail::ValidateFrame(lidar.GetWidth(), lidar.GetHeight(), ranges, pose, mask);
    if (!workspace_)
        throw std::logic_error("Fusion workspace has been moved");
    auto& work = *workspace_;
    work.keys.Reset();
    TsdfFrameResult result;
    const auto before = layer.Size();
    for (int v = 0; v < lidar.GetHeight(); ++v)
        for (int u = 0; u < lidar.GetWidth(); ++u)
        {
            const float range = ranges.At(u, v);
            if (!std::isfinite(range) || range <= 0 || range > params_.maximum_distance_m)
                continue;
            const auto ray = lidar.Ray(Pixel2i{u, v});
            const float end =
                std::min(range + params_.kernel.truncation_m, params_.maximum_distance_m);
            const auto endpoint = TransformPoint(pose, {ray.x * end, ray.y * end, ray.z * end});
            detail::TraverseBlocks(pose.translation, endpoint, layer.GetBlockSize(),
                [&](Index3D index)
                {
                    ++result.stats.candidate_block_keys;
                    if (!work.keys.Add(index))
                        layer.Allocate(index);
                });
        }
    result.view_blocks = work.keys.GetIndices();
    result.stats.unique_block_keys = result.view_blocks.size();
    for (Index3D index : result.view_blocks)
        layer.Allocate(index);
    result.stats.allocated_blocks = layer.Size() - before;
    const auto inverse = InverseRigid(pose);
    auto kernel = params_.kernel;
    // The range-image path preserves its existing invalid-measurement policy.
    kernel.invalid_depth_weight_factor = -1;
    for (auto& entry : layer.GetBlocks())
    {
        const auto candidates = work.scratch.ProjectLidarBlock(entry.first, layer.GetVoxelSize(),
            ranges, lidar, inverse, params_.maximum_distance_m, mask, false);
        result.stats.candidate_voxels += candidates;
        auto& block = entry.second;
        const auto counts = detail::FuseLidarTsdf(
            {block.distance_m.data(), block.weight.data(), work.scratch.surface.data(),
                work.scratch.voxel.data(), work.scratch.projected.data(),
                work.scratch.active.data(), kVoxelsPerBlock},
            kernel, params_.backend);
        result.stats.kernel.updated += counts.updated;
        result.stats.kernel.reset += counts.reset;
        result.stats.kernel.invalid_decayed += counts.invalid_decayed;
        if (candidates)
            result.updated_blocks.push_back(entry.first);
    }
    return result;
}

const TsdfFrameParams& TsdfFusion::GetParams() const noexcept
{
    return params_;
}

}  // namespace spacemit_mapping
