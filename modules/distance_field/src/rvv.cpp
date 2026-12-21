// SPDX-License-Identifier: Apache-2.0
/**
 * @file rvv.cpp
 * @brief Mark sites, invalidate parents and sweep distance rows with RISC-V vectors.
 */

#include "field_internal.h"

#include <riscv_vector.h>

namespace spacemit_mapping::detail
{
namespace
{

vbool16_t Both(vbool16_t a, vbool16_t b, std::size_t vl)
{
    return __riscv_vmand_mm_b16(a, b, vl);
}

vbool16_t Either(vbool16_t a, vbool16_t b, std::size_t vl)
{
    return __riscv_vmor_mm_b16(a, b, vl);
}

vbool16_t Negate(vbool16_t a, std::size_t vl)
{
    return __riscv_vmnot_m_b16(a, vl);
}

vbool16_t Flag(const std::uint8_t* data, std::size_t vl)
{
    return __riscv_vmsne_vx_u8mf2_b16(__riscv_vle8_v_u8mf2(data, vl), 0, vl);
}

void WriteFlag(std::uint8_t* data, vbool16_t mask, std::size_t vl)
{
    __riscv_vse8_v_u8mf2(
        data, __riscv_vmerge_vxm_u8mf2(__riscv_vmv_v_x_u8mf2(0, vl), 1, mask, vl), vl);
}

void ZeroParents(EsdfBlock& output, std::size_t offset, vbool16_t mask, std::size_t vl)
{
    const auto zero = __riscv_vmv_v_x_i16m1(0, vl);
    __riscv_vse16_v_i16m1_m(mask, output.parent_x.data() + offset, zero, vl);
    __riscv_vse16_v_i16m1_m(mask, output.parent_y.data() + offset, zero, vl);
    __riscv_vse16_v_i16m1_m(mask, output.parent_z.data() + offset, zero, vl);
}

vint32m2_t ReadParent(const std::int16_t* data, std::size_t vl)
{
    return __riscv_vsext_vf2_i32m2(__riscv_vle16_v_i16m1(data, vl), vl);
}

}  // namespace

VectorMarkResult MarkTsdfRvv(const TsdfBlock& input, Index3D index, const DistanceFieldParams& p,
    float size, float maximum, EsdfBlock& output, std::vector<Index3D>& invalidated,
    std::size_t count)
{
    if (count > kVoxelsPerBlock)
        throw std::length_error("Distance marking exceeds block capacity");
    if (count)
        (void)GlobalAt(index, static_cast<int>(count - 1));
    VectorMarkResult result;
    std::array<std::uint32_t, kVoxelsPerBlock> compact{};
    for (std::size_t offset = 0; offset < count;)
    {
        const auto vl = __riscv_vsetvl_e32m2(count - offset);
        const auto distance = __riscv_vle32_v_f32m2(input.distance_m.data() + offset, vl);
        const auto input_observed = __riscv_vmfge_vf_f32m2_b16(
            __riscv_vle32_v_f32m2(input.weight.data() + offset, vl), p.minimum_tsdf_weight, vl);
        auto inside = Both(input_observed, __riscv_vmfle_vf_f32m2_b16(distance, 0, vl), vl);
        auto near = __riscv_vmfle_vf_f32m2_b16(
            __riscv_vfabs_v_f32m2(distance, vl), p.maximum_site_distance_vox * size, vl);
        if (p.negative_band_sites)
            near = Either(near,
                __riscv_vmfle_vf_f32m2_b16(
                    distance, -(p.truncation_vox - p.maximum_site_distance_vox) * size, vl),
                vl);
        auto site = Both(inside, near, vl);
        auto observed = input_observed;
        if (p.unknown != UnknownSpace::kUnknown)
        {
            observed = Either(input_observed, Negate(input_observed, vl), vl);
            if (p.unknown == UnknownSpace::kOccupied)
            {
                inside = Either(inside, Negate(input_observed, vl), vl);
                site = Either(site, Negate(input_observed, vl), vl);
            }
        }
        const auto old_observed = Flag(output.observed.data() + offset, vl);
        const auto old_inside = Flag(output.inside.data() + offset, vl);
        const auto old_site = Flag(output.site.data() + offset, vl);
        auto changed = __riscv_vmxor_mm_b16(old_observed, observed, vl);
        changed = Either(changed, __riscv_vmxor_mm_b16(old_inside, inside, vl), vl);
        changed = Either(changed, __riscv_vmxor_mm_b16(old_site, site, vl), vl);
        result.changed |= __riscv_vcpop_m_b16(changed, vl) != 0;
        const auto removed = Both(old_site, Negate(site, vl), vl);
        const auto removed_count = __riscv_vcpop_m_b16(removed, vl);
        if (removed_count)
        {
            const auto linear = __riscv_vadd_vx_u32m2(__riscv_vid_v_u32m2(vl), offset, vl);
            __riscv_vse32_v_u32m2(
                compact.data(), __riscv_vcompress_vm_u32m2(linear, removed, vl), removed_count);
            for (std::size_t i = 0; i < removed_count; ++i)
                invalidated.push_back(GlobalAt(index, compact[i]));
        }
        const auto lost_observation = Both(
            Negate(observed, vl), Either(old_observed, Either(old_inside, old_site, vl), vl), vl);
        const auto removed_or_outside = Both(Both(observed, Negate(site, vl), vl),
            Either(old_site, Both(old_inside, Negate(inside, vl), vl), vl), vl);
        const auto needs_clear = Either(lost_observation, removed_or_outside, vl);
        const auto stale = Either(Negate(old_observed, vl),
            __riscv_vmfle_vf_f32m2_b16(
                __riscv_vle32_v_f32m2(output.squared_distance_vox.data() + offset, vl), 1.0e-4F,
                vl),
            vl);
        const auto sanitize = Both(Both(observed, Negate(site, vl), vl),
            Both(Negate(removed_or_outside, vl), stale, vl), vl);
        const auto clear = Either(needs_clear, sanitize, vl);
        result.needs_clear |= __riscv_vcpop_m_b16(needs_clear, vl) != 0;
        result.cleared += __riscv_vcpop_m_b16(clear, vl);
        const auto sites = __riscv_vcpop_m_b16(site, vl);
        result.sites += sites;
        result.has_site |= sites != 0;
        WriteFlag(output.observed.data() + offset, observed, vl);
        WriteFlag(output.inside.data() + offset, inside, vl);
        WriteFlag(output.site.data() + offset, site, vl);
        ZeroParents(output, offset, Either(clear, site, vl), vl);
        __riscv_vse32_v_f32m2_m(clear, output.squared_distance_vox.data() + offset,
            __riscv_vfmv_v_f_f32m2(maximum, vl), vl);
        __riscv_vse32_v_f32m2_m(
            site, output.squared_distance_vox.data() + offset, __riscv_vfmv_v_f_f32m2(0, vl), vl);
        offset += vl;
    }
    return result;
}

std::size_t ClearParentsRvv(EsdfBlock& output, Index3D index, const std::vector<Index3D>& sites,
    float maximum, std::size_t count)
{
    if (count > kVoxelsPerBlock)
        throw std::length_error("Distance clearing exceeds block capacity");
    if (!count)
        return 0;
    const auto origin = GlobalAt(index, 0);
    for (std::int32_t coordinate : {origin.x, origin.y, origin.z})
        if (static_cast<std::int64_t>(coordinate) - 32768 <
                std::numeric_limits<std::int32_t>::min() ||
            static_cast<std::int64_t>(coordinate) + 7 + 32767 >
                std::numeric_limits<std::int32_t>::max())
            throw std::out_of_range("Vector parent coordinates exceed int32 range");
    std::size_t cleared = 0;
    for (std::size_t offset = 0; offset < count;)
    {
        const auto vl = __riscv_vsetvl_e32m2(count - offset);
        const auto linear = __riscv_vadd_vx_u32m2(__riscv_vid_v_u32m2(vl), offset, vl);
        const auto x = __riscv_vreinterpret_v_u32m2_i32m2(__riscv_vsrl_vx_u32m2(linear, 6, vl));
        const auto y = __riscv_vreinterpret_v_u32m2_i32m2(
            __riscv_vand_vx_u32m2(__riscv_vsrl_vx_u32m2(linear, 3, vl), 7, vl));
        const auto z = __riscv_vreinterpret_v_u32m2_i32m2(__riscv_vand_vx_u32m2(linear, 7, vl));
        const auto px = __riscv_vadd_vv_i32m2(__riscv_vadd_vx_i32m2(x, origin.x, vl),
            ReadParent(output.parent_x.data() + offset, vl), vl);
        const auto py = __riscv_vadd_vv_i32m2(__riscv_vadd_vx_i32m2(y, origin.y, vl),
            ReadParent(output.parent_y.data() + offset, vl), vl);
        const auto pz = __riscv_vadd_vv_i32m2(__riscv_vadd_vx_i32m2(z, origin.z, vl),
            ReadParent(output.parent_z.data() + offset, vl), vl);
        auto invalid = __riscv_vmsne_vv_i32m2_b16(px, px, vl);
        for (Index3D site : sites)
        {
            auto match = __riscv_vmseq_vx_i32m2_b16(px, site.x, vl);
            match = Both(match, __riscv_vmseq_vx_i32m2_b16(py, site.y, vl), vl);
            match = Both(match, __riscv_vmseq_vx_i32m2_b16(pz, site.z, vl), vl);
            invalid = Either(invalid, match, vl);
        }
        const auto active = Both(Flag(output.observed.data() + offset, vl),
            Negate(Flag(output.site.data() + offset, vl), vl), vl);
        invalid = Both(Both(invalid, active, vl),
            __riscv_vmflt_vf_f32m2_b16(
                __riscv_vle32_v_f32m2(output.squared_distance_vox.data() + offset, vl), maximum,
                vl),
            vl);
        cleared += __riscv_vcpop_m_b16(invalid, vl);
        ZeroParents(output, offset, invalid, vl);
        __riscv_vse32_v_f32m2_m(invalid, output.squared_distance_vox.data() + offset,
            __riscv_vfmv_v_f_f32m2(maximum, vl), vl);
        offset += vl;
    }
    return cleared;
}

void SweepXRvv(EsdfBlock& output, float maximum, std::size_t count)
{
    if (count > 64)
        throw std::length_error("Distance sweep exceeds block lines");
    for (std::size_t offset = 0; offset < count;)
    {
        const auto vl = __riscv_vsetvl_e32m2(count - offset);
        const auto lines = __riscv_vadd_vx_u32m2(__riscv_vid_v_u32m2(vl), offset, vl);
        const auto y = __riscv_vreinterpret_v_u32m2_i32m2(__riscv_vsrl_vx_u32m2(lines, 3, vl));
        const auto z = __riscv_vreinterpret_v_u32m2_i32m2(__riscv_vand_vx_u32m2(lines, 7, vl));
        const auto zero = __riscv_vmv_v_x_i32m2(0, vl);
        for (int pass = 0; pass < 2; ++pass)
        {
            auto px = zero, py = zero, pz = zero;
            auto found = __riscv_vmseq_vx_i32m2_b16(zero, 1, vl);
            for (int step = 0; step < 8; ++step)
            {
                const int x = pass == 0 ? step : 7 - step;
                const auto base = x * 64 + offset;
                const auto observed = Flag(output.observed.data() + base, vl);
                const auto site = Both(observed, Flag(output.site.data() + base, vl), vl);
                px = __riscv_vmerge_vxm_i32m2(px, x, site, vl);
                py = __riscv_vmerge_vvm_i32m2(py, y, site, vl);
                pz = __riscv_vmerge_vvm_i32m2(pz, z, site, vl);
                found = Either(found, site, vl);
                const auto dx = __riscv_vsub_vx_i32m2(px, x, vl);
                const auto dy = __riscv_vsub_vv_i32m2(py, y, vl);
                const auto dz = __riscv_vsub_vv_i32m2(pz, z, vl);
                const auto fx = __riscv_vfcvt_f_x_v_f32m2(dx, vl);
                const auto fy = __riscv_vfcvt_f_x_v_f32m2(dy, vl);
                const auto fz = __riscv_vfcvt_f_x_v_f32m2(dz, vl);
                auto squared = __riscv_vfmul_vv_f32m2(fy, fy, vl);
                squared = __riscv_vfmacc_vv_f32m2(squared, fx, fx, vl);
                squared = __riscv_vfmacc_vv_f32m2(squared, fz, fz, vl);
                const auto old =
                    __riscv_vle32_v_f32m2(output.squared_distance_vox.data() + base, vl);
                const auto active = Both(observed, Negate(site, vl), vl);
                const auto better =
                    Both(Both(active, found, vl), __riscv_vmflt_vv_f32m2_b16(squared, old, vl), vl);
                const auto stored_x = ReadParent(output.parent_x.data() + base, vl);
                const auto stored_y = ReadParent(output.parent_y.data() + base, vl);
                const auto stored_z = ReadParent(output.parent_z.data() + base, vl);
                __riscv_vse16_v_i16m1_m(
                    better, output.parent_x.data() + base, __riscv_vncvt_x_x_w_i16m1(dx, vl), vl);
                __riscv_vse16_v_i16m1_m(
                    better, output.parent_y.data() + base, __riscv_vncvt_x_x_w_i16m1(dy, vl), vl);
                __riscv_vse16_v_i16m1_m(
                    better, output.parent_z.data() + base, __riscv_vncvt_x_x_w_i16m1(dz, vl), vl);
                __riscv_vse32_v_f32m2_m(
                    better, output.squared_distance_vox.data() + base, squared, vl);
                const auto adopt = Both(Both(active, Negate(better, vl), vl),
                    __riscv_vmflt_vf_f32m2_b16(old, maximum, vl), vl);
                px =
                    __riscv_vmerge_vvm_i32m2(px, __riscv_vadd_vx_i32m2(stored_x, x, vl), adopt, vl);
                py =
                    __riscv_vmerge_vvm_i32m2(py, __riscv_vadd_vv_i32m2(stored_y, y, vl), adopt, vl);
                pz =
                    __riscv_vmerge_vvm_i32m2(pz, __riscv_vadd_vv_i32m2(stored_z, z, vl), adopt, vl);
                found = Either(found, adopt, vl);
            }
        }
        offset += vl;
    }
}

}  // namespace spacemit_mapping::detail
