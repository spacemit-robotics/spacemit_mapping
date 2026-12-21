// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_distance_backends.cpp
 * @brief Verify scalar and RVV distance propagation, including partial vector tails.
 */

#include "field_internal.h"

#include <algorithm>
#include <iostream>
#include <string>

namespace
{

using spacemit_mapping::Backend;
using spacemit_mapping::DistanceField;
using spacemit_mapping::DistanceFieldParams;
using spacemit_mapping::EsdfBlock;
using spacemit_mapping::FreespaceLayer;
using spacemit_mapping::Index3D;
using spacemit_mapping::IsDistanceFieldRvvCompiled;
using spacemit_mapping::TsdfBlock;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::UnknownSpace;
std::string context;

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void Compare(const EsdfBlock& a, const EsdfBlock& b)
{
    for (int i = 0; i < 512; ++i)
        if (a.squared_distance_vox[i] != b.squared_distance_vox[i] ||
            a.parent_x[i] != b.parent_x[i] || a.parent_y[i] != b.parent_y[i] ||
            a.parent_z[i] != b.parent_z[i] || a.observed[i] != b.observed[i] ||
            a.inside[i] != b.inside[i] || a.site[i] != b.site[i])
        {
            std::cerr << context << " i=" << i
                        << " squared=" << std::to_string(a.squared_distance_vox[i]) << ','
                        << std::to_string(b.squared_distance_vox[i]) << " parents=" << a.parent_x[i]
                        << ',' << a.parent_y[i] << ',' << a.parent_z[i] << " / " << b.parent_x[i]
                        << ',' << b.parent_y[i] << ',' << b.parent_z[i]
                        << " flags=" << int(a.observed[i]) << int(a.inside[i]) << int(a.site[i])
                    << " / " << int(b.observed[i]) << int(b.inside[i]) << int(b.site[i]) << '\n';
            throw std::runtime_error("Backend distances, parents or states differ");
        }
}
#if SPACEMIT_MAPPING_DISTANCE_RVV
void CopyVoxel(EsdfBlock& to, const EsdfBlock& from, int i)
{
    to.squared_distance_vox[i] = from.squared_distance_vox[i];
    to.parent_x[i] = from.parent_x[i];
    to.parent_y[i] = from.parent_y[i];
    to.parent_z[i] = from.parent_z[i];
    to.observed[i] = from.observed[i];
    to.inside[i] = from.inside[i];
    to.site[i] = from.site[i];
}
#endif

void States()
{
    const float nan = std::numeric_limits<float>::quiet_NaN(),
                inf = std::numeric_limits<float>::infinity();
    for (auto policy : {UnknownSpace::kUnknown, UnknownSpace::kFree, UnknownSpace::kOccupied})
        for (bool use_free : {false, true})
        {
            DistanceFieldParams params;
            params.unknown = policy;
            params.negative_band_sites = policy == UnknownSpace::kFree;
            auto scalar_params = params;
            scalar_params.backend = Backend::kScalar;
            DistanceField scalar(0.05F, scalar_params), automatic(0.05F, params);
            TsdfLayer input(0.05F);
            FreespaceLayer freespace(0.05F);
            for (int frame = 0; frame < 4; ++frame)
            {
                context = "state policy=" + std::to_string(int(policy)) +
                    " freespace=" + std::to_string(use_free) + " frame=" + std::to_string(frame);
                for (int x = -1; x <= 1; ++x)
                {
                    auto& data = input.Allocate({x, 0, 0});
                    auto& free = freespace.Allocate({x, 0, 0});
                    for (int i = 0; i < 512; ++i)
                    {
                        data.weight[i] =
                            frame == 2 ? 0.0F : (i % 11 == 0 ? nan : (i % 13 == 0 ? inf : 1.0F));
                        data.distance_m[i] = i % 7 == 0 ? -0.01F : 0.2F;
                        if (i % 17 == frame)
                            data.distance_m[i] = nan;
                        if (i % 19 == frame)
                            data.distance_m[i] = inf;
                        if (i % 23 == frame)
                            data.distance_m[i] = -inf;
                        free.high_confidence[i] = (i + frame) % 5 == 0 ? 1 : 0;
                    }
                }
                const auto a = scalar.UpdateAll(input, use_free ? &freespace : nullptr);
                const auto b = automatic.UpdateAll(input, use_free ? &freespace : nullptr);
                Require(scalar.GetLayer().Size() == automatic.GetLayer().Size(),
                    "Backend domains match");
                for (const auto& entry : scalar.GetLayer().GetBlocks())
                    Compare(entry.second, *automatic.GetLayer().Find(entry.first));
                auto ka = a.updated_blocks, kb = b.updated_blocks;
                std::sort(ka.begin(), ka.end());
                std::sort(kb.begin(), kb.end());
                Require(ka == kb && a.stats.sites == b.stats.sites &&
                        a.stats.cleared_voxels == b.stats.cleared_voxels &&
                        a.stats.invalidated_site_voxels == b.stats.invalidated_site_voxels &&
                        a.stats.clearing_candidate_blocks >= b.stats.clearing_candidate_blocks,
                    "Backend changes match while bounded clearing may inspect fewer candidates");
            }
        }
}

void CoordinateFallback()
{
    context = "remote unobserved block outside vector parent range";
    DistanceFieldParams params;
    params.backend = Backend::kScalar;
    DistanceField scalar(0.05F, params), automatic(0.05F);
    TsdfLayer input(0.05F);
    const Index3D far{std::numeric_limits<std::int32_t>::max(), 0, 0};
    input.Allocate(far);
    scalar.UpdateAll(input);
    automatic.UpdateAll(input);
    Compare(*scalar.GetLayer().Find(far), *automatic.GetLayer().Find(far));
    auto& nearby = input.Allocate({0, 0, 0});
    nearby.weight.fill(1);
    nearby.distance_m.fill(0);
    scalar.UpdateAll(input);
    automatic.UpdateAll(input);
    nearby.weight.fill(0);
    scalar.Update(input, {{0, 0, 0}});
    automatic.Update(input, {{0, 0, 0}});
    for (const auto& entry : scalar.GetLayer().GetBlocks())
        Compare(entry.second, *automatic.GetLayer().Find(entry.first));
}

#if SPACEMIT_MAPPING_DISTANCE_RVV
void TestTails()
{
    for (std::size_t count : {0U, 1U, 7U, 15U, 16U, 17U, 31U, 32U, 33U, 63U, 64U, 65U, 127U, 128U,
            129U, 255U, 256U, 257U, 511U, 512U})
    {
        context = "mark prefix=" + std::to_string(count);
        TsdfBlock input;
        input.weight.fill(1);
        input.distance_m.fill(0);
        EsdfBlock actual;
        actual.squared_distance_vox.fill(77);
        actual.parent_x.fill(123);
        actual.parent_y.fill(-99);
        actual.parent_z.fill(80);
        actual.inside.fill(1);
        auto expected = actual;
        for (std::size_t i = 0; i < count; ++i)
        {
            expected.observed[i] = expected.inside[i] = expected.site[i] = 1;
            expected.squared_distance_vox[i] = 0;
            expected.parent_x[i] = expected.parent_y[i] = expected.parent_z[i] = 0;
        }
        std::vector<Index3D> removed;
        const auto mark = spacemit_mapping::detail::MarkTsdfRvv(
            input, {-1, 2, 0}, {}, 0.05F, 1600, actual, removed, count);
        Require(mark.sites == count && mark.has_site == (count != 0) &&
                mark.changed == (count != 0) && mark.cleared == 0 && !mark.needs_clear &&
                removed.empty(),
            "Partial marking has analytic counts");
        Compare(actual, expected);

        context = "clear prefix=" + std::to_string(count);
        actual = EsdfBlock{};
        const Index3D index{-1, 2, 0}, root{-5, 19, 3};
        for (int i = 0; i < 512; ++i)
        {
            const auto p = spacemit_mapping::detail::GlobalAt(index, i);
            actual.observed[i] = i % 5 ? 1 : 0;
            actual.site[i] = i % 7 == 0 ? 1 : 0;
            actual.squared_distance_vox[i] = i % 11 ? 1 : 1600;
            actual.parent_x[i] = static_cast<std::int16_t>(root.x - p.x);
            actual.parent_y[i] = static_cast<std::int16_t>(root.y - p.y);
            actual.parent_z[i] = static_cast<std::int16_t>(root.z - p.z);
        }
        expected = actual;
        std::size_t changes = 0;
        for (std::size_t i = 0; i < count; ++i)
            if (expected.observed[i] && !expected.site[i] &&
                expected.squared_distance_vox[i] < 1600)
            {
                expected.parent_x[i] = expected.parent_y[i] = expected.parent_z[i] = 0;
                expected.squared_distance_vox[i] = 1600;
                ++changes;
            }
        Require(spacemit_mapping::detail::ClearParentsRvv(actual, index, {root}, 1600, count) ==
                changes,
            "Partial clearing count");
        Compare(actual, expected);
    }
}

void TestSweeps()
{
    for (bool large : {false, true})
        for (std::size_t count : {0U, 1U, 7U, 15U, 16U, 17U, 31U, 32U, 33U, 63U, 64U})
        {
            context = "sweep large=" + std::to_string(large) + " lines=" + std::to_string(count);
            const float maximum = large ? 32767.0F * 32767.0F : 1600;
            EsdfBlock initial;
            initial.squared_distance_vox.fill(maximum);
            initial.observed.fill(1);
            for (int line = 0; line < 64; ++line)
                if (large)
                {
                    const spacemit_mapping::detail::Coordinates p{
                        (line % 2 ? 1 : -1) * (20000 + line * 13), 15000 - line * 17,
                        17000 + line * 5};
                    spacemit_mapping::detail::WriteParent(
                        initial, line, p, spacemit_mapping::detail::SquaredNorm(p));
                }
                else
                {
                    const int i = (line % 8) * 64 + line;
                    initial.site[i] = 1;
                    initial.squared_distance_vox[i] = 0;
                    for (int x = 0; x < 8; ++x)
                        if ((x * 64 + line) % 19 == 0)
                            initial.observed[x * 64 + line] = 0;
                }
            auto scalar = initial, actual = initial, expected = initial;
            spacemit_mapping::detail::SweepScalar(scalar, 0, maximum);
            for (int x = 0; x < 8; ++x)
                for (std::size_t line = 0; line < count; ++line)
                    CopyVoxel(expected, scalar, x * 64 + line);
            spacemit_mapping::detail::SweepXRvv(actual, maximum, count);
            Compare(actual, expected);
        }
}
#endif

}  // namespace

int main()
{
    try
    {
        States();
        CoordinateFallback();
#if SPACEMIT_MAPPING_DISTANCE_RVV
        TestTails();
        TestSweeps();
#endif
        std::cout << "PASS distance backend states; raw_rvv=" << IsDistanceFieldRvvCompiled()
                    << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
