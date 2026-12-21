// SPDX-License-Identifier: Apache-2.0
/**
 * @file appearance.cpp
 * @brief Integrate RGB measurements into mapped surfaces.
 */

#include "appearance_internal.h"
#include "frame_workspace.h"

namespace spacemit_mapping
{
namespace
{

bool SampleColor(ImageView<Rgb8> image, Pixel2f pixel, Rgb8* output)
{
    const float x = pixel.u - 0.5F, y = pixel.v - 0.5F;
    if (!(x >= 0 && y >= 0 && x < image.GetWidth() - 1 && y < image.GetHeight() - 1))
        return false;
    const int u = static_cast<int>(std::floor(x)), v = static_cast<int>(std::floor(y));
    const auto& a = image.At(u, v);
    const auto& b = image.At(u + 1, v);
    const auto& c = image.At(u, v + 1);
    const auto& d = image.At(u + 1, v + 1);
    const float dx = x - u, dy = y - v;
    const auto channel = [&](std::uint8_t Rgb8::* member)
    {
        return static_cast<std::uint8_t>(
            std::round((1.0F - dy) * ((1.0F - dx) * (a.*member) + dx * (b.*member)) +
                dy * ((1.0F - dx) * (c.*member) + dx * (d.*member))));
    };
    *output = {channel(&Rgb8::red), channel(&Rgb8::green), channel(&Rgb8::blue)};
    return true;
}

std::uint8_t Blend(std::uint8_t old, std::uint8_t measured, float weight)
{
    return static_cast<std::uint8_t>(std::round((1.0F - weight) * old + weight * measured));
}

}  // namespace

ColorFusion::ColorFusion(AppearanceParams params)
{
    SetParams(params);
}

void ColorFusion::SetParams(const AppearanceParams& params)
{
    detail::ValidateSampling(params.maximum_distance_m, params.ray_subsampling);
    for (float value : {params.truncation_vox, params.maximum_weight, params.measurement_weight,
            params.trace.maximum_distance_m, params.trace.surface_epsilon_vox})
        if (!(value > 0) || !std::isfinite(value))
            throw std::invalid_argument("Appearance parameters must be positive and finite");
    if (params.measurement_weight > 1 || params.trace.ray_subsampling <= 0 ||
        params.trace.maximum_steps <= 0)
        throw std::invalid_argument("Invalid appearance blend or tracing limits");
    params_ = params;
}

TracedDepth ColorFusion::TraceDepth(
    const TsdfLayer& geometry, const PinholeCamera& camera, const RigidTransform& pose) const
{
    return detail::TraceSurface(geometry, camera, pose, params_);
}

AppearanceResult ColorFusion::IntegrateRgbd(const TsdfLayer& geometry, ColorLayer& colors,
    ImageView<Rgb8> rgb, ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& pose, ImageView<std::uint8_t> mask) const
{
    return Integrate(geometry, colors, rgb, depth, camera, pose, mask, false);
}

AppearanceResult ColorFusion::IntegrateRgb(const TsdfLayer& geometry, ColorLayer& colors,
    ImageView<Rgb8> rgb, const PinholeCamera& camera, const RigidTransform& pose,
    ImageView<std::uint8_t> mask) const
{
    const auto traced = TraceDepth(geometry, camera, pose);
    return Integrate(geometry, colors, rgb, traced.GetView(), camera, pose, mask, true);
}

AppearanceResult ColorFusion::Integrate(const TsdfLayer& geometry, ColorLayer& colors,
    ImageView<Rgb8> rgb, ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& pose, ImageView<std::uint8_t> mask, bool select_by_projection) const
{
    detail::ValidatePose(pose);
    if (rgb.GetWidth() != static_cast<std::size_t>(camera.GetWidth()) ||
        rgb.GetHeight() != static_cast<std::size_t>(camera.GetHeight()) ||
        (!mask.IsEmpty() &&
            (mask.GetWidth() != rgb.GetWidth() || mask.GetHeight() != rgb.GetHeight())))
        throw std::invalid_argument("Appearance images and camera dimensions must agree");
    if (std::abs(colors.GetVoxelSize() - geometry.GetVoxelSize()) > 1.0e-6F)
        throw std::invalid_argument("Geometry and color resolutions must agree");
    if (depth.IsEmpty() || rgb.GetWidth() % depth.GetWidth() ||
        rgb.GetHeight() % depth.GetHeight() ||
        rgb.GetWidth() / depth.GetWidth() != rgb.GetHeight() / depth.GetHeight())
        throw std::invalid_argument(
            "Appearance depth needs a common integer reduction from the camera");
    const int factor = static_cast<int>(rgb.GetWidth() / depth.GetWidth());
    const float band = params_.truncation_vox * geometry.GetVoxelSize();
    if (!(band > 0) || !std::isfinite(band))
        throw std::invalid_argument("Appearance band must be positive and finite");
    AppearanceResult result;
    result.candidate_blocks = detail::AppearanceCandidates(
        geometry, depth, camera, pose, params_, factor, select_by_projection);
    result.stats.candidate_blocks = result.candidate_blocks.size();
    const auto inverse = InverseRigid(pose);
    for (Index3D index : result.candidate_blocks)
    {
        const auto before = colors.Size();
        auto& output = colors.Allocate(index);
        result.stats.allocated_blocks += colors.Size() - before;
        std::size_t painted = 0;
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const auto point = TransformPoint(inverse,
                {VoxelCenterCoordinate(
                    index.x, i >> 6, geometry.GetBlockSize(), geometry.GetVoxelSize()),
                    VoxelCenterCoordinate(
                        index.y, (i >> 3) & 7, geometry.GetBlockSize(), geometry.GetVoxelSize()),
                    VoxelCenterCoordinate(
                        index.z, i & 7, geometry.GetBlockSize(), geometry.GetVoxelSize())});
            Pixel2f pixel;
            if (!(point.z > 0) || point.z > params_.maximum_distance_m ||
                !camera.Project(point, &pixel, false))
                continue;
            const float u = pixel.u / factor, v = pixel.v / factor;
            if (!(u >= 0 && v >= 0 && u < depth.GetWidth() && v < depth.GetHeight()))
                continue;
            const float measured =
                depth.At(static_cast<int>(std::floor(u)), static_cast<int>(std::floor(v)));
            Rgb8 sample;
            if (!std::isfinite(measured) || measured <= 1.0e-6F ||
                std::abs(measured - point.z) > band || !SampleColor(rgb, pixel, &sample))
                continue;
            if (!mask.IsEmpty() &&
                !mask.At(
                    static_cast<int>(std::floor(pixel.u)), static_cast<int>(std::floor(pixel.v))))
                continue;
            auto& voxel = output.voxels[i];
            if (voxel.weight == 0)
                voxel.color = sample;
            else
                voxel.color = {Blend(voxel.color.red, sample.red, params_.measurement_weight),
                    Blend(voxel.color.green, sample.green, params_.measurement_weight),
                    Blend(voxel.color.blue, sample.blue, params_.measurement_weight)};
            voxel.weight =
                std::min(voxel.weight + params_.measurement_weight, params_.maximum_weight);
            ++painted;
        }
        if (painted)
            result.updated_blocks.push_back(index);
        result.stats.updated_voxels += painted;
    }
    result.stats.updated_blocks = result.updated_blocks.size();
    return result;
}

const AppearanceParams& ColorFusion::GetParams() const noexcept
{
    return params_;
}

}  // namespace spacemit_mapping
