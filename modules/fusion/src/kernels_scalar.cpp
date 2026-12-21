// SPDX-License-Identifier: Apache-2.0
/**
 * @file kernels_scalar.cpp
 * @brief Fuse and decay batches of voxels with scalar arithmetic.
 */

#include "kernels_internal.h"

#include <algorithm>
#include <cmath>

namespace spacemit_mapping::detail
{
namespace
{

float MeasurementWeight(float surface, float voxel, const TsdfKernelParams& params)
{
    const float truncation = params.truncation_m;
    const auto inverse = [&]()
    {
        if (voxel <= 1.0e-2F)
            return 1.0F;
        return voxel - surface >= truncation ? 0.0F : 1.0F / (voxel * voxel);
    };
    const auto dropoff = [&]()
    {
        if (truncation <= 1.0e-2F)
            return 0.0F;
        if (voxel > surface)
        {
            const float behind = voxel - surface;
            return behind > truncation ? 0.0F : (truncation - behind) / truncation;
        }
        return 1.0F;
    };
    switch (params.weighting)
    {
    case Weighting::kConstant:
        return 1;
    case Weighting::kConstantDropoff:
        return dropoff();
    case Weighting::kInverseSquare:
        return inverse();
    case Weighting::kInverseSquareDropoff:
        return inverse() * dropoff();
    case Weighting::kDistancePenalty:
        return inverse() * (std::abs(surface - voxel) >= truncation ? 0.1F : 1.0F);
    case Weighting::kLinearWithMax:
        return voxel > 1 ? 1.0F / voxel : 1.0F;
    }
    return 0;
}

}  // namespace

std::size_t SdfScalar(SdfBatch batch, float truncation, float maximum)
{
    std::size_t updated = 0;
    for (std::size_t i = 0; i < batch.count; ++i)
        if (batch.valid[i] && !(batch.measured_sdf_m[i] < -truncation))
        {
            const float denominator = batch.weight[i] + 1.0F;
            const float value =
                (batch.measured_sdf_m[i] + batch.distance_m[i] * batch.weight[i]) / denominator;
            batch.distance_m[i] = std::clamp(value, -truncation, truncation);
            batch.weight[i] = std::min(denominator, maximum);
            ++updated;
        }
    return updated;
}

TsdfKernelCounts TsdfScalar(TsdfBatch batch, const TsdfKernelParams& params)
{
    TsdfKernelCounts counts;
    for (std::size_t i = 0; i < batch.count; ++i)
    {
        if (!batch.projected[i])
            continue;
        float& distance = batch.distance_m[i];
        float& weight = batch.weight[i];
        const float surface = batch.surface_depth_m[i], voxel = batch.voxel_depth_m[i];
        if (!std::isfinite(surface) || surface <= 0)
        {
            if (params.invalid_depth_weight_factor >= 0)
            {
                const float previous = weight;
                weight *= params.invalid_depth_weight_factor;
                if (weight != previous)
                {
                    ++counts.updated;
                    ++counts.invalid_decayed;
                }
            }
            continue;
        }
        const float sdf = surface - voxel;
        if (sdf < -params.truncation_m)
            continue;
        const bool reset = params.reset_discrepancy_m >= 0 &&
            weight >= params.reset_minimum_weight &&
            std::abs(std::clamp(sdf, -params.truncation_m, params.truncation_m) - distance) >
                params.reset_discrepancy_m;
        if (reset)
        {
            distance = 0;
            weight = 0;
            ++counts.reset;
        }
        if (!batch.active[i] && sdf < params.truncation_m)
        {
            counts.updated += reset;
            continue;
        }
        const float measured_weight = MeasurementWeight(surface, voxel, params);
        const float denominator = measured_weight + weight;
        if (!(denominator > 0))
        {
            counts.updated += reset;
            continue;
        }
        const float fused = (sdf * measured_weight + distance * weight) / denominator;
        distance = std::clamp(fused, -params.truncation_m, params.truncation_m);
        weight = std::min(denominator, params.maximum_weight);
        ++counts.updated;
    }
    return counts;
}

void TsdfDecayScalar(TsdfDecayBatch batch, const TsdfDecayKernelParams& params)
{
    for (std::size_t i = 0; i < batch.count; ++i)
    {
        if (!batch.active[i] || batch.weight[i] < params.weight_threshold - 1.0e-6F)
            continue;
        batch.weight[i] = std::fmax(batch.weight[i] * params.factor, params.weight_threshold);
        if (params.set_free_distance && batch.weight[i] < params.weight_threshold + 1.0e-6F)
            batch.distance_m[i] = params.free_distance_m;
    }
}

std::size_t OccupancyScalar(OccupancyBatch batch, const OccupancyKernelParams& params)
{
    const float free = LogOddsFromProbability(params.free_probability);
    const float occupied = LogOddsFromProbability(params.occupied_probability);
    const float unknown = LogOddsFromProbability(params.unobserved_probability);
    const float minimum = LogOddsFromProbability(0.01F), maximum = LogOddsFromProbability(0.99F);
    std::size_t count = 0;
    for (std::size_t i = 0; i < batch.count; ++i)
    {
        if (batch.surface_depth_m[i] <= 0)
            continue;
        float delta = free;
        if (!batch.active[i] ||
            batch.voxel_depth_m[i] > batch.surface_depth_m[i] + params.surface_half_width_m)
            delta = unknown;
        else if (batch.voxel_depth_m[i] > batch.surface_depth_m[i] - params.surface_half_width_m)
            delta = occupied;
        batch.log_odds[i] = std::clamp(batch.log_odds[i] + delta, minimum, maximum);
        ++count;
    }
    return count;
}

std::size_t OccupancyDecayScalar(
    float* data, std::size_t size, const OccupancyDecayKernelParams& params)
{
    const float free = LogOddsFromProbability(params.free_probability);
    const float occupied = LogOddsFromProbability(params.occupied_probability);
    const float target = LogOddsFromProbability(params.target_probability);
    std::size_t reached = 0;
    for (std::size_t i = 0; i < size; ++i)
    {
        const bool crosses =
            data[i] >= target ? data[i] + occupied < target : data[i] + free >= target;
        if (crosses)
        {
            data[i] = target;
            ++reached;
        }
        else
            data[i] += data[i] >= 0 ? occupied : free;
    }
    return reached;
}

}  // namespace spacemit_mapping::detail
