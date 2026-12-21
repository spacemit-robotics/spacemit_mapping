// SPDX-License-Identifier: Apache-2.0
/**
 * @file fusion_consumer.cpp
 * @brief Show how to integrate depth and color into sparse voxel layers.
 */

#include "spacemit_mapping/fusion/frames.h"
#include "spacemit_mapping/fusion/appearance.h"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

int main()
{
    using spacemit_mapping::ColorFusion;
    using spacemit_mapping::ColorLayer;
    using spacemit_mapping::FuseTsdf;
    using spacemit_mapping::ImageView;
    using spacemit_mapping::IsFusionRvvCompiled;
    using spacemit_mapping::OccupancyFusion;
    using spacemit_mapping::OccupancyLayer;
    using spacemit_mapping::PinholeCamera;
    using spacemit_mapping::Rgb8;
    using spacemit_mapping::TsdfFusion;
    using spacemit_mapping::TsdfLayer;
    float distance = 0, weight = 0;
    const float surface = 1.1F, voxel = 1;
    const std::uint32_t mask = 1;
    const auto counts = FuseTsdf({&distance, &weight, &surface, &voxel, &mask, &mask, 1});
    const PinholeCamera camera(16, 12, 15, 15, 8, 6);
    const std::vector<float> depth(16 * 12, 1.25F);
    const ImageView<float> image(depth.data(), depth.size(), 16, 12);
    TsdfLayer tsdf(0.05F);
    OccupancyLayer occupancy(0.05F);
    TsdfFusion geometry;
    OccupancyFusion probability;
    const auto tsdf_frame = geometry.IntegrateCamera(tsdf, image, camera, {});
    const auto occupancy_frame = probability.IntegrateCamera(occupancy, image, camera, {});
    const std::vector<Rgb8> rgb(16 * 12, {20, 40, 80});
    ColorLayer colors(0.05F);
    ColorFusion appearance;
    const auto painted =
        appearance.IntegrateRgbd(tsdf, colors, {rgb.data(), rgb.size(), 16, 12}, image, camera, {});
    const auto traced = appearance.TraceDepth(tsdf, camera, {});
    const bool valid = counts.updated == 1 && std::abs(distance - 0.1F) < 1.0e-6F && weight == 1 &&
        tsdf_frame.stats.kernel.updated > 0 && occupancy_frame.stats.updated_voxels > 0 &&
        painted.stats.updated_voxels > 0 && traced.width == 4 && traced.height == 3;
    std::cout << "spacemit_mapping fusion: tsdf_blocks=" << tsdf.Size()
            << " occupancy_blocks=" << occupancy.Size() << " kernel_rvv=" << IsFusionRvvCompiled()
                << '\n';
    return valid ? 0 : 1;
}
