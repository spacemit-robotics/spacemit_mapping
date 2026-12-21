// SPDX-License-Identifier: Apache-2.0
/**
 * @file points.h
 * @brief Extract confidence-filtered surface points from the signed distance field.
 */

#ifndef POINTS_H
#define POINTS_H

#include "spacemit_mapping/map_storage/layer.h"

namespace spacemit_mapping
{

struct SurfacePoint
{
    Vector3f position;
    float signed_distance_m = 0;
    float weight = 0;
    Rgb8 color;
};

struct SurfacePointParams
{
    float maximum_absolute_distance_m = -1;  // Negative means one voxel.
    float minimum_weight = 1.0F;
};

// Results own their values; input references are borrowed only for the call.
std::vector<SurfacePoint> ExtractSurfacePoints(
    const TsdfLayer& input, SurfacePointParams params = {});
std::vector<SurfacePoint> ExtractSurfacePoints(
    const TsdfLayer& input, const std::vector<Index3D>& indices, SurfacePointParams params = {});

}  // namespace spacemit_mapping

#endif  // POINTS_H
