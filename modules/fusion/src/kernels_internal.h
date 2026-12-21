// SPDX-License-Identifier: Apache-2.0
/**
 * @file kernels_internal.h
 * @brief Declare scalar and RVV implementations of the batch fusion kernels.
 */

#ifndef KERNELS_INTERNAL_H
#define KERNELS_INTERNAL_H

#include "spacemit_mapping/fusion/kernels.h"

namespace spacemit_mapping::detail
{

std::size_t SdfScalar(SdfBatch batch, float truncation, float maximum_weight);
TsdfKernelCounts TsdfScalar(TsdfBatch batch, const TsdfKernelParams& params);
// Range-image reference arithmetic uses the native scalar product-sum order.
TsdfKernelCounts FuseLidarTsdf(TsdfBatch batch, const TsdfKernelParams& params, Backend backend);
void TsdfDecayScalar(TsdfDecayBatch batch, const TsdfDecayKernelParams& params);
std::size_t OccupancyScalar(OccupancyBatch batch, const OccupancyKernelParams& params);
std::size_t OccupancyDecayScalar(
    float* data, std::size_t count, const OccupancyDecayKernelParams& params);

#if SPACEMIT_MAPPING_FUSION_RVV
std::size_t SdfRvv(SdfBatch batch, float truncation, float maximum_weight);
TsdfKernelCounts TsdfRvv(TsdfBatch batch, const TsdfKernelParams& params, bool scalar_fma = false);
void TsdfDecayRvv(TsdfDecayBatch batch, const TsdfDecayKernelParams& params);
std::size_t OccupancyRvv(OccupancyBatch batch, const OccupancyKernelParams& params);
std::size_t OccupancyDecayRvv(
    float* data, std::size_t count, const OccupancyDecayKernelParams& params);
#endif

}  // namespace spacemit_mapping::detail

#endif  // KERNELS_INTERNAL_H
