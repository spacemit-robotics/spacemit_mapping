// SPDX-License-Identifier: Apache-2.0
/**
 * @file depth_trace.cpp
 * @brief Trace camera rays against the TSDF to find visible surface depths.
 */

#include "appearance_internal.h"
#include "frame_workspace.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{

ImageView<float> TracedDepth::GetView() const
{
    if (width < 0 || height < 0)
        throw std::invalid_argument("Negative traced image dimensions");
    return {pixels.data(), pixels.size(), static_cast<std::size_t>(width),
        static_cast<std::size_t>(height)};
}

namespace detail
{

namespace
{

const TsdfBlock* SampleVoxel(const TsdfLayer& layer, Vector3f point, int* linear)
{
    const Index3D index = BlockIndexFromPosition(point, layer.GetVoxelSize());
    const auto* block = layer.Find(index);
    if (!block)
        return nullptr;
    const float size = layer.GetBlockSize(), inverse = 1.0F / layer.GetVoxelSize();
    const auto local = [size, inverse](float value, std::int32_t coordinate)
    { return std::clamp(static_cast<int>((value - size * coordinate) * inverse), 0, 7); };
    *linear = local(point.x, index.x) * 64 + local(point.y, index.y) * 8 + local(point.z, index.z);
    return block;
}

}  // namespace

TracedDepth TraceSurface(const TsdfLayer& layer, const PinholeCamera& camera,
    const RigidTransform& pose, const AppearanceParams& params)
{
    ValidatePose(pose);
    const int factor = params.trace.ray_subsampling;
    if (camera.GetWidth() % factor || camera.GetHeight() % factor)
        throw std::invalid_argument("Camera dimensions must divide depth tracing subsampling");
    TracedDepth output;
    output.width = camera.GetWidth() / factor;
    output.height = camera.GetHeight() / factor;
    const auto count = static_cast<std::size_t>(output.width) * output.height;
    output.pixels.assign(count, -1.0F);
    const float truncation = params.truncation_vox * layer.GetVoxelSize();
    const float epsilon = params.trace.surface_epsilon_vox * layer.GetVoxelSize();
    if (!(truncation > 0) || !std::isfinite(truncation) || !(epsilon > 0) ||
        !std::isfinite(epsilon))
        throw std::invalid_argument("Traced distances must be positive and finite");
    const auto& r = pose.rotation;
    for (int row = 0; row < output.height; ++row)
        for (int col = 0; col < output.width; ++col)
        {
            const float u = static_cast<float>(col * factor) + 0.5F * factor;
            const float v = static_cast<float>(row * factor) + 0.5F * factor;
            Vector3f ray{
                (u - camera.GetCx()) / camera.GetFx(), (v - camera.GetCy()) / camera.GetFy(), 1};
            const float inverse_norm = 1.0F / std::sqrt(ray.x * ray.x + ray.y * ray.y + 1.0F);
            ray.x *= inverse_norm;
            ray.y *= inverse_norm;
            ray.z *= inverse_norm;
            const Vector3f direction{r[0] * ray.x + r[1] * ray.y + r[2] * ray.z,
                r[3] * ray.x + r[4] * ray.y + r[5] * ray.z,
                r[6] * ray.x + r[7] * ray.y + r[8] * ray.z};
            int first_sign = 0;
            float distance = 0;
            bool hit = false;
            for (int step = 0;
                step < params.trace.maximum_steps && distance < params.trace.maximum_distance_m;
                ++step)
            {
                const Vector3f point{pose.translation.x + distance * direction.x,
                    pose.translation.y + distance * direction.y,
                    pose.translation.z + distance * direction.z};
                int i = 0;
                const auto* block = SampleVoxel(layer, point, &i);
                float advance = truncation;
                if (!block || block->weight[i] <= 1.0e-4F)
                {
                    if (first_sign)
                        break;
                }
                else
                {
                    const float sdf = block->distance_m[i];
                    if (!first_sign)
                        first_sign = sdf >= 0 ? 1 : -1;
                    if (first_sign > 0 ? sdf < epsilon : sdf > -epsilon)
                    {
                        distance += first_sign > 0 ? sdf : -sdf;
                        hit = true;
                        break;
                    }
                    advance = first_sign > 0 ? sdf : -sdf;
                }
                distance += advance;
            }
            if (hit)
                output.pixels[static_cast<std::size_t>(row) * output.width + col] =
                    distance * ray.z;
        }
    return output;
}

}  // namespace detail
}  // namespace spacemit_mapping
