// SPDX-License-Identifier: Apache-2.0
/**
 * @file field_internal.h
 * @brief Share checked grid arithmetic between scalar and RVV distance updates.
 */

#ifndef FIELD_INTERNAL_H
#define FIELD_INTERNAL_H

#include "spacemit_mapping/distance_field/field.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace spacemit_mapping::detail
{

using IndexSet = std::unordered_set<Index3D, Index3DHash>;
using Coordinates = std::array<int, 3>;

inline Coordinates LocalCoordinates(int i)
{
    return {i >> 6, (i >> 3) & 7, i & 7};
}

inline int Linear(Coordinates p)
{
    return p[0] * 64 + p[1] * 8 + p[2];
}

inline Coordinates Parent(const EsdfBlock& block, int i)
{
    return {block.parent_x[i], block.parent_y[i], block.parent_z[i]};
}

inline float SquaredNorm(Coordinates p)
{
    const float x = static_cast<float>(p[0]), y = static_cast<float>(p[1]),
                z = static_cast<float>(p[2]);
    return x * x + y * y + z * z;
}

inline void WriteParent(EsdfBlock& block, int i, Coordinates p, float squared)
{
    for (int value : p)
        if (value < std::numeric_limits<std::int16_t>::min() ||
            value > std::numeric_limits<std::int16_t>::max())
            throw std::overflow_error("Distance parent exceeds int16 range");
    block.parent_x[i] = static_cast<std::int16_t>(p[0]);
    block.parent_y[i] = static_cast<std::int16_t>(p[1]);
    block.parent_z[i] = static_cast<std::int16_t>(p[2]);
    block.squared_distance_vox[i] = squared;
}

inline Index3D GlobalAt(Index3D index, int i)
{
    const auto p = LocalCoordinates(i);
    return GlobalVoxelIndex(index, {p[0], p[1], p[2]});
}

inline Index3D CheckedOffset(Index3D index, Coordinates delta)
{
    const auto add = [](std::int32_t a, int b)
    {
        const std::int64_t value = static_cast<std::int64_t>(a) + b;
        if (value < std::numeric_limits<std::int32_t>::min() ||
            value > std::numeric_limits<std::int32_t>::max())
            throw std::out_of_range("Distance grid coordinate overflows");
        return static_cast<std::int32_t>(value);
    };
    return {add(index.x, delta[0]), add(index.y, delta[1]), add(index.z, delta[2])};
}

struct Classification
{
    bool observed = false, inside = false, site = false;
};

Classification TsdfClassification(bool observed, float distance, bool freespace, float voxel_size,
    const DistanceFieldParams& params);
Classification OccupancyClassification(
    bool observed, float odds, float threshold, const DistanceFieldParams& params);
void SweepScalar(EsdfBlock& block, int axis, float maximum_squared);

struct VectorMarkResult
{
    bool has_site = false, needs_clear = false, changed = false;
    std::size_t sites = 0, cleared = 0;
};

VectorMarkResult MarkTsdfRvv(const TsdfBlock& input, Index3D index,
    const DistanceFieldParams& params, float voxel_size, float maximum_squared, EsdfBlock& output,
    std::vector<Index3D>& invalidated, std::size_t count = kVoxelsPerBlock);
std::size_t ClearParentsRvv(EsdfBlock& block, Index3D index,
    const std::vector<Index3D>& invalidated, float maximum_squared,
    std::size_t count = kVoxelsPerBlock);
void SweepXRvv(EsdfBlock& block, float maximum_squared, std::size_t lines = 64);
float ValidateParams(float voxel_size, const DistanceFieldParams& params);
void ValidateResolution(const LayerBase& source, const LayerBase& output);

struct SliceRequest
{
    float lower_m, upper_m, output_m;
    const Plane* plane = nullptr;  // plane request: lower is height, upper is thickness
};

void ValidateSlice(SliceRequest request, float voxel_size);
DistanceUpdate UpdateField(const TsdfLayer& input, EsdfLayer& output,
    const std::vector<Index3D>& indices, const FreespaceLayer* freespace,
    const DistanceFieldParams& params, float maximum_squared, const SliceRequest* slice = nullptr);
DistanceUpdate UpdateField(const OccupancyLayer& input, EsdfLayer& output,
    const std::vector<Index3D>& indices, const DistanceFieldParams& params, float maximum_squared,
    const SliceRequest* slice = nullptr);

}  // namespace spacemit_mapping::detail

#endif  // FIELD_INTERNAL_H
