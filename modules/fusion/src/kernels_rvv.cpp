// SPDX-License-Identifier: Apache-2.0
/**
 * @file kernels_rvv.cpp
 * @brief Fuse and decay batches of voxels with RISC-V vector instructions.
 */

#include "kernels_internal.h"

#include <limits>
#include <riscv_vector.h>

namespace spacemit_mapping::detail
{
namespace
{

using Vector = vfloat32m4_t;
using Mask = vbool8_t;

inline Vector Constant(float value, std::size_t vl)
{
    return __riscv_vfmv_v_f_f32m4(value, vl);
}

inline Mask Both(Mask a, Mask b, std::size_t vl)
{
    return __riscv_vmand_mm_b8(a, b, vl);
}

inline Mask Either(Mask a, Mask b, std::size_t vl)
{
    return __riscv_vmor_mm_b8(a, b, vl);
}

inline Mask Invert(Mask a, std::size_t vl)
{
    return __riscv_vmnot_m_b8(a, vl);
}

inline Vector Choose(Vector a, Vector b, Mask select_b, std::size_t vl)
{
    return __riscv_vmerge_vvm_f32m4(a, b, select_b, vl);
}

inline Vector UpperLimit(Vector value, float maximum, std::size_t vl)
{
    return Choose(value, Constant(maximum, vl), __riscv_vmfgt_vf_f32m4_b8(value, maximum, vl), vl);
}

inline Vector OrderedClamp(Vector value, float low, float high, std::size_t vl)
{
    value = Choose(value, Constant(low, vl), __riscv_vmflt_vf_f32m4_b8(value, low, vl), vl);
    return UpperLimit(value, high, vl);
}

inline Vector InverseWeight(Vector surface, Vector voxel, float truncation, std::size_t vl)
{
    const auto one = Constant(1, vl), zero = Constant(0, vl);
    auto value = __riscv_vfdiv_vv_f32m4(one, __riscv_vfmul_vv_f32m4(voxel, voxel, vl), vl);
    const auto behind = __riscv_vfsub_vv_f32m4(voxel, surface, vl);
    value = Choose(value, zero, __riscv_vmfge_vf_f32m4_b8(behind, truncation, vl), vl);
    // The near-depth rule precedes the behind-surface rule in the scalar contract.
    return Choose(value, one, __riscv_vmfle_vf_f32m4_b8(voxel, 1.0e-2F, vl), vl);
}

inline Vector DropoffWeight(Vector surface, Vector voxel, float truncation, std::size_t vl)
{
    if (truncation <= 1.0e-2F)
        return Constant(0, vl);
    const auto behind = __riscv_vfsub_vv_f32m4(voxel, surface, vl);
    const auto slope =
        __riscv_vfdiv_vf_f32m4(__riscv_vfrsub_vf_f32m4(behind, truncation, vl), truncation, vl);
    const auto is_behind = __riscv_vmfgt_vv_f32m4_b8(voxel, surface, vl);
    auto value = Choose(Constant(1, vl), slope, is_behind, vl);
    return Choose(value, Constant(0, vl),
        Both(is_behind, __riscv_vmfgt_vf_f32m4_b8(behind, truncation, vl), vl), vl);
}

inline Vector MeasurementWeight(
    Vector surface, Vector voxel, Vector sdf, const TsdfKernelParams& params, std::size_t vl)
{
    const auto one = Constant(1, vl);
    switch (params.weighting)
    {
    case Weighting::kConstant:
        return one;
    case Weighting::kConstantDropoff:
        return DropoffWeight(surface, voxel, params.truncation_m, vl);
    case Weighting::kInverseSquare:
        return InverseWeight(surface, voxel, params.truncation_m, vl);
    case Weighting::kInverseSquareDropoff:
        return __riscv_vfmul_vv_f32m4(InverseWeight(surface, voxel, params.truncation_m, vl),
            DropoffWeight(surface, voxel, params.truncation_m, vl), vl);
    case Weighting::kDistancePenalty:
    {
        const auto penalty = Choose(one, Constant(0.1F, vl),
            __riscv_vmfge_vf_f32m4_b8(__riscv_vfabs_v_f32m4(sdf, vl), params.truncation_m, vl), vl);
        return __riscv_vfmul_vv_f32m4(
            InverseWeight(surface, voxel, params.truncation_m, vl), penalty, vl);
    }
    case Weighting::kLinearWithMax:
        return Choose(one, __riscv_vfdiv_vv_f32m4(one, voxel, vl),
            __riscv_vmfgt_vf_f32m4_b8(voxel, 1, vl), vl);
    }
    return Constant(0, vl);
}

}  // namespace

std::size_t SdfRvv(SdfBatch batch, float truncation, float maximum)
{
    std::size_t updated = 0;
    for (std::size_t offset = 0; offset < batch.count;)
    {
        const auto vl = __riscv_vsetvl_e32m4(batch.count - offset);
        const auto distance = __riscv_vle32_v_f32m4(batch.distance_m + offset, vl);
        const auto weight = __riscv_vle32_v_f32m4(batch.weight + offset, vl);
        const auto sdf = __riscv_vle32_v_f32m4(batch.measured_sdf_m + offset, vl);
        const auto valid =
            __riscv_vmsne_vx_u32m4_b8(__riscv_vle32_v_u32m4(batch.valid + offset, vl), 0, vl);
        const auto mask =
            Both(valid, Invert(__riscv_vmflt_vf_f32m4_b8(sdf, -truncation, vl), vl), vl);
        const auto denominator = __riscv_vfadd_vf_f32m4(weight, 1, vl);
        const auto numerator =
            __riscv_vfadd_vv_f32m4(sdf, __riscv_vfmul_vv_f32m4(distance, weight, vl), vl);
        const auto fused = OrderedClamp(
            __riscv_vfdiv_vv_f32m4(numerator, denominator, vl), -truncation, truncation, vl);
        __riscv_vse32_v_f32m4_m(mask, batch.distance_m + offset, fused, vl);
        __riscv_vse32_v_f32m4_m(
            mask, batch.weight + offset, UpperLimit(denominator, maximum, vl), vl);
        updated += __riscv_vcpop_m_b8(mask, vl);
        offset += vl;
    }
    return updated;
}

TsdfKernelCounts TsdfRvv(TsdfBatch batch, const TsdfKernelParams& params, bool scalar_fma)
{
    TsdfKernelCounts counts;
    for (std::size_t offset = 0; offset < batch.count;)
    {
        const auto vl = __riscv_vsetvl_e32m4(batch.count - offset);
        const auto zero = Constant(0, vl);
        const auto old_distance = __riscv_vle32_v_f32m4(batch.distance_m + offset, vl);
        const auto old_weight = __riscv_vle32_v_f32m4(batch.weight + offset, vl);
        const auto surface = __riscv_vle32_v_f32m4(batch.surface_depth_m + offset, vl);
        const auto voxel = __riscv_vle32_v_f32m4(batch.voxel_depth_m + offset, vl);
        const auto projected =
            __riscv_vmsne_vx_u32m4_b8(__riscv_vle32_v_u32m4(batch.projected + offset, vl), 0, vl);
        const auto positive_finite = Both(__riscv_vmfgt_vf_f32m4_b8(surface, 0, vl),
            __riscv_vmfle_vf_f32m4_b8(surface, std::numeric_limits<float>::max(), vl), vl);
        const auto sdf = __riscv_vfsub_vv_f32m4(surface, voxel, vl);
        if (params.invalid_depth_weight_factor >= 0)
        {
            const auto invalid = Both(projected, Invert(positive_finite, vl), vl);
            const auto decayed =
                __riscv_vfmul_vf_f32m4(old_weight, params.invalid_depth_weight_factor, vl);
            __riscv_vse32_v_f32m4_m(invalid, batch.weight + offset, decayed, vl);
            const auto changed =
                Both(invalid, __riscv_vmfne_vv_f32m4_b8(old_weight, decayed, vl), vl);
            const auto count = __riscv_vcpop_m_b8(changed, vl);
            counts.updated += count;
            counts.invalid_decayed += count;
        }
        auto eligible = Both(Both(projected, positive_finite, vl),
            Invert(__riscv_vmflt_vf_f32m4_b8(sdf, -params.truncation_m, vl), vl), vl);
        auto reset = __riscv_vmclr_m_b8(vl);
        if (params.reset_discrepancy_m >= 0)
        {
            const auto bounded = OrderedClamp(sdf, -params.truncation_m, params.truncation_m, vl);
            const auto discrepancy =
                __riscv_vfabs_v_f32m4(__riscv_vfsub_vv_f32m4(bounded, old_distance, vl), vl);
            reset = Both(eligible,
                Both(__riscv_vmfge_vf_f32m4_b8(old_weight, params.reset_minimum_weight, vl),
                    __riscv_vmfgt_vf_f32m4_b8(discrepancy, params.reset_discrepancy_m, vl), vl),
                vl);
        }
        counts.reset += __riscv_vcpop_m_b8(reset, vl);
        const auto distance = Choose(old_distance, zero, reset, vl);
        const auto weight = Choose(old_weight, zero, reset, vl);
        __riscv_vse32_v_f32m4_m(reset, batch.distance_m + offset, zero, vl);
        __riscv_vse32_v_f32m4_m(reset, batch.weight + offset, zero, vl);
        const auto active =
            __riscv_vmsne_vx_u32m4_b8(__riscv_vle32_v_u32m4(batch.active + offset, vl), 0, vl);
        const auto clears = Invert(__riscv_vmflt_vf_f32m4_b8(sdf, params.truncation_m, vl), vl);
        eligible = Both(eligible, Either(active, clears, vl), vl);
        const auto measured = MeasurementWeight(surface, voxel, sdf, params, vl);
        const auto denominator = __riscv_vfadd_vv_f32m4(measured, weight, vl);
        eligible = Both(eligible, __riscv_vmfgt_vf_f32m4_b8(denominator, 0, vl), vl);
        const auto old_product = __riscv_vfmul_vv_f32m4(distance, weight, vl);
        const auto numerator = scalar_fma
            ? __riscv_vfmacc_vv_f32m4(old_product, sdf, measured, vl)
            : __riscv_vfadd_vv_f32m4(__riscv_vfmul_vv_f32m4(sdf, measured, vl), old_product, vl);
        const auto fused = OrderedClamp(__riscv_vfdiv_vv_f32m4(numerator, denominator, vl),
            -params.truncation_m, params.truncation_m, vl);
        __riscv_vse32_v_f32m4_m(eligible, batch.distance_m + offset, fused, vl);
        __riscv_vse32_v_f32m4_m(eligible, batch.weight + offset,
            UpperLimit(denominator, params.maximum_weight, vl), vl);
        counts.updated += __riscv_vcpop_m_b8(Either(eligible, reset, vl), vl);
        offset += vl;
    }
    return counts;
}

void TsdfDecayRvv(TsdfDecayBatch batch, const TsdfDecayKernelParams& params)
{
    for (std::size_t offset = 0; offset < batch.count;)
    {
        const auto vl = __riscv_vsetvl_e32m4(batch.count - offset);
        const auto weight = __riscv_vle32_v_f32m4(batch.weight + offset, vl);
        const auto active =
            __riscv_vmsne_vx_u32m4_b8(__riscv_vle32_v_u32m4(batch.active + offset, vl), 0, vl);
        const auto eligible = Both(active,
            Invert(__riscv_vmflt_vf_f32m4_b8(weight, params.weight_threshold - 1.0e-6F, vl), vl),
            vl);
        const auto decayed = __riscv_vfmax_vf_f32m4(
            __riscv_vfmul_vf_f32m4(weight, params.factor, vl), params.weight_threshold, vl);
        __riscv_vse32_v_f32m4_m(eligible, batch.weight + offset, decayed, vl);
        if (params.set_free_distance)
        {
            const auto free = Both(eligible,
                __riscv_vmflt_vf_f32m4_b8(decayed, params.weight_threshold + 1.0e-6F, vl), vl);
            __riscv_vse32_v_f32m4_m(
                free, batch.distance_m + offset, Constant(params.free_distance_m, vl), vl);
        }
        offset += vl;
    }
}

std::size_t OccupancyRvv(OccupancyBatch batch, const OccupancyKernelParams& params)
{
    const float free = LogOddsFromProbability(params.free_probability);
    const float occupied = LogOddsFromProbability(params.occupied_probability);
    const float unknown = LogOddsFromProbability(params.unobserved_probability);
    const float low = LogOddsFromProbability(0.01F), high = LogOddsFromProbability(0.99F);
    std::size_t updated = 0;
    for (std::size_t offset = 0; offset < batch.count;)
    {
        const auto vl = __riscv_vsetvl_e32m4(batch.count - offset);
        const auto surface = __riscv_vle32_v_f32m4(batch.surface_depth_m + offset, vl);
        const auto voxel = __riscv_vle32_v_f32m4(batch.voxel_depth_m + offset, vl);
        const auto valid = Invert(__riscv_vmfle_vf_f32m4_b8(surface, 0, vl), vl);
        const auto inactive =
            __riscv_vmseq_vx_u32m4_b8(__riscv_vle32_v_u32m4(batch.active + offset, vl), 0, vl);
        const auto is_unknown = Either(inactive,
            __riscv_vmfgt_vv_f32m4_b8(
                voxel, __riscv_vfadd_vf_f32m4(surface, params.surface_half_width_m, vl), vl),
            vl);
        const auto is_occupied = Both(Invert(is_unknown, vl),
            __riscv_vmfgt_vv_f32m4_b8(
                voxel, __riscv_vfsub_vf_f32m4(surface, params.surface_half_width_m, vl), vl),
            vl);
        auto delta = Choose(Constant(free, vl), Constant(occupied, vl), is_occupied, vl);
        delta = Choose(delta, Constant(unknown, vl), is_unknown, vl);
        const auto result = OrderedClamp(
            __riscv_vfadd_vv_f32m4(__riscv_vle32_v_f32m4(batch.log_odds + offset, vl), delta, vl),
            low, high, vl);
        __riscv_vse32_v_f32m4_m(valid, batch.log_odds + offset, result, vl);
        updated += __riscv_vcpop_m_b8(valid, vl);
        offset += vl;
    }
    return updated;
}

std::size_t OccupancyDecayRvv(
    float* data, std::size_t count, const OccupancyDecayKernelParams& params)
{
    const float free = LogOddsFromProbability(params.free_probability);
    const float occupied = LogOddsFromProbability(params.occupied_probability);
    const float target = LogOddsFromProbability(params.target_probability);
    std::size_t reached = 0;
    for (std::size_t offset = 0; offset < count;)
    {
        const auto vl = __riscv_vsetvl_e32m4(count - offset);
        const auto old = __riscv_vle32_v_f32m4(data + offset, vl);
        const auto above = __riscv_vmfge_vf_f32m4_b8(old, target, vl);
        const auto positive_step = __riscv_vfadd_vf_f32m4(old, free, vl);
        const auto negative_step = __riscv_vfadd_vf_f32m4(old, occupied, vl);
        const auto cross = Either(
            Both(above, __riscv_vmflt_vf_f32m4_b8(negative_step, target, vl), vl),
            Both(Invert(above, vl), __riscv_vmfge_vf_f32m4_b8(positive_step, target, vl), vl), vl);
        auto result =
            Choose(positive_step, negative_step, __riscv_vmfge_vf_f32m4_b8(old, 0, vl), vl);
        result = Choose(result, Constant(target, vl), cross, vl);
        __riscv_vse32_v_f32m4(data + offset, result, vl);
        reached += __riscv_vcpop_m_b8(cross, vl);
        offset += vl;
    }
    return reached;
}

}  // namespace spacemit_mapping::detail
