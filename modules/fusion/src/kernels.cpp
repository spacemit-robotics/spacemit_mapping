// SPDX-License-Identifier: Apache-2.0
/**
 * @file kernels.cpp
 * @brief Dispatch voxel fusion and decay to the selected CPU backend.
 */

#include "kernels_internal.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

template <class... Pointers> void ValidateArrays(std::size_t count, Pointers... pointers)
{
    if (count >
        static_cast<std::size_t>(std::numeric_limits<std::ptrdiff_t>::max()) / sizeof(float))
        throw std::length_error("Fusion batch extent exceeds the addressable range");
    if (count && ((!pointers) || ...))
        throw std::invalid_argument("Nonempty fusion batch requires every array");
}

void ValidateWeightLimits(float truncation, float maximum)
{
    if (!(truncation > 0) || !std::isfinite(truncation) || !(maximum >= 1) ||
        !std::isfinite(maximum))
        throw std::invalid_argument(
            "Fusion requires positive finite truncation and finite maximum weight >= 1");
}

void ValidateProbability(float value)
{
    if (!(value >= 0 && value <= 1))
        throw std::invalid_argument("Probability must lie in [0,1]");
}

Backend SelectFusionBackend(Backend backend)
{
    return ResolveBackend(backend, IsFusionRvvCompiled());
}

void ValidateTsdfBatch(TsdfBatch batch, const TsdfKernelParams& params)
{
    ValidateWeightLimits(params.truncation_m, params.maximum_weight);
    if (!std::isfinite(params.reset_discrepancy_m) || !(params.reset_minimum_weight >= 0) ||
        !std::isfinite(params.reset_minimum_weight) ||
        !std::isfinite(params.invalid_depth_weight_factor))
        throw std::invalid_argument("Invalid TSDF reset/invalid-depth parameters");
    switch (params.weighting)
    {
    case Weighting::kConstant:
    case Weighting::kConstantDropoff:
    case Weighting::kInverseSquare:
    case Weighting::kInverseSquareDropoff:
    case Weighting::kDistancePenalty:
    case Weighting::kLinearWithMax:
        break;
    default:
        throw std::invalid_argument("Unknown TSDF weighting mode");
    }
    ValidateArrays(batch.count, batch.distance_m, batch.weight, batch.surface_depth_m,
        batch.voxel_depth_m, batch.projected, batch.active);
}

}  // namespace

bool IsFusionRvvCompiled() noexcept
{
    return SPACEMIT_MAPPING_FUSION_RVV != 0;
}

float LogOddsFromProbability(float value)
{
    value = std::clamp(value, 1.0e-3F, 1.0F - 1.0e-3F);
    return std::log(value / (1.0F - value));
}

float ProbabilityFromLogOdds(float value)
{
    const float exponential = std::exp(value);
    return exponential / (1.0F + exponential);
}

std::size_t FuseSdf(SdfBatch batch, float truncation, float maximum, Backend backend)
{
    ValidateWeightLimits(truncation, maximum);
    ValidateArrays(batch.count, batch.distance_m, batch.weight, batch.measured_sdf_m, batch.valid);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
        return detail::SdfRvv(batch, truncation, maximum);
#else
    (void)choice;
#endif
    return detail::SdfScalar(batch, truncation, maximum);
}

TsdfKernelCounts FuseTsdf(TsdfBatch batch, const TsdfKernelParams& params, Backend backend)
{
    ValidateTsdfBatch(batch, params);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
        return detail::TsdfRvv(batch, params);
#else
    (void)choice;
#endif
    return detail::TsdfScalar(batch, params);
}

TsdfKernelCounts detail::FuseLidarTsdf(
    TsdfBatch batch, const TsdfKernelParams& params, Backend backend)
{
    ValidateTsdfBatch(batch, params);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
        return detail::TsdfRvv(batch, params, true);
#else
    (void)choice;
#endif
    return detail::TsdfScalar(batch, params);
}

void DecayTsdf(TsdfDecayBatch batch, const TsdfDecayKernelParams& params, Backend backend)
{
    if (!(params.factor > 0 && params.factor < 1) || !(params.weight_threshold >= 0) ||
        !std::isfinite(params.weight_threshold) || !(params.free_distance_m > 0) ||
        !std::isfinite(params.free_distance_m))
        throw std::invalid_argument("Invalid TSDF decay factor, weight threshold or free distance");
    ValidateArrays(batch.count, batch.distance_m, batch.weight, batch.active);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
    {
        detail::TsdfDecayRvv(batch, params);
        return;
    }
#else
    (void)choice;
#endif
    detail::TsdfDecayScalar(batch, params);
}

std::size_t FuseOccupancy(
    OccupancyBatch batch, const OccupancyKernelParams& params, Backend backend)
{
    ValidateProbability(params.free_probability);
    ValidateProbability(params.occupied_probability);
    ValidateProbability(params.unobserved_probability);
    if (!(params.surface_half_width_m >= 0) || !std::isfinite(params.surface_half_width_m))
        throw std::invalid_argument("Occupied surface half-width must be finite and nonnegative");
    ValidateArrays(
        batch.count, batch.log_odds, batch.surface_depth_m, batch.voxel_depth_m, batch.active);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
        return detail::OccupancyRvv(batch, params);
#else
    (void)choice;
#endif
    return detail::OccupancyScalar(batch, params);
}

std::size_t DecayOccupancy(
    float* data, std::size_t count, const OccupancyDecayKernelParams& params, Backend backend)
{
    ValidateProbability(params.free_probability);
    ValidateProbability(params.occupied_probability);
    ValidateProbability(params.target_probability);
    if (!(params.free_probability > 0.5F) || !(params.occupied_probability < 0.5F))
        throw std::invalid_argument(
            "Occupancy decay requires free probability > 0.5 and occupied probability < 0.5");
    ValidateArrays(count, data);
    const auto choice = SelectFusionBackend(backend);
#if SPACEMIT_MAPPING_FUSION_RVV
    if (choice == Backend::kRvv)
        return detail::OccupancyDecayRvv(data, count, params);
#else
    (void)choice;
#endif
    return detail::OccupancyDecayScalar(data, count, params);
}

}  // namespace spacemit_mapping
