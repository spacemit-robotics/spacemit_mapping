// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_distance_state.cpp
 * @brief Verify distance field capture and restoration.
 */

#include "spacemit_mapping/distance_field/field.h"

#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using spacemit_mapping::BlockUpdate;
using spacemit_mapping::DistanceField;
using spacemit_mapping::DistanceFieldParams;
using spacemit_mapping::DistanceFieldState;
using spacemit_mapping::EsdfBlock;
using spacemit_mapping::HeightBand;
using spacemit_mapping::TsdfLayer;

void Require(bool pass, const char* message)
{
    if (!pass)
        throw std::runtime_error(message);
}

template <class T, std::size_t N> bool Bits(const std::array<T, N>& a, const std::array<T, N>& b)
{
    return std::memcmp(a.data(), b.data(), N * sizeof(T)) == 0;
}

void Equal(
    const std::vector<BlockUpdate<EsdfBlock>>& a, const std::vector<BlockUpdate<EsdfBlock>>& b)
{
    Require(a.size() == b.size(), "Distance state block domain differs");
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        const auto& p = a[i].block;
        const auto& q = b[i].block;
        Require(a[i].index == b[i].index && !a[i].removed && !b[i].removed &&
                Bits(p.squared_distance_vox, q.squared_distance_vox) &&
                Bits(p.parent_x, q.parent_x) && Bits(p.parent_y, q.parent_y) &&
                Bits(p.parent_z, q.parent_z) && Bits(p.observed, q.observed) &&
                Bits(p.inside, q.inside) && Bits(p.site, q.site),
            "Distance snapshot lost numeric bits, flags or parents");
    }
}

void Equal(const DistanceFieldState& a, const DistanceFieldState& b)
{
    Require(a.voxel_size_m == b.voxel_size_m &&
            a.params.maximum_distance_m == b.params.maximum_distance_m &&
            a.params.backend == b.params.backend && a.slice_output_m == b.slice_output_m,
        "Distance configuration or output height differs");
    Equal(a.volume, b.volume);
    Equal(a.slice, b.slice);
}
}  // namespace

int main()
{
    try
    {
        DistanceFieldParams p;
        p.maximum_distance_m = 0.7F;
        DistanceField source(0.1F, p);
        TsdfLayer empty(0.1F);
        source.UpdateSlice(empty, {}, HeightBand{-1, 1, 0.37F});
        auto& volume = source.GetLayer().Allocate({-1, 0, 0});
        volume.squared_distance_vox.fill(3.5F);
        volume.squared_distance_vox[1] = std::numeric_limits<float>::quiet_NaN();
        volume.observed[1] = 255;
        volume.parent_x.fill(-12);
        volume.parent_y.fill(3);
        volume.parent_z.fill(1);
        auto& slice = source.GetSliceLayer().Allocate({0, 0, 0});
        slice.observed[3] = 1;
        slice.squared_distance_vox[3] = 25;
        auto state = source.Snapshot();
        source.Clear();
        Require(!state.volume.empty() && state.slice_output_m == 0.37F,
            "Snapshot must own state after source clear");
        DistanceField restored(0.1F);
        restored.Restore(state);
        Equal(restored.Snapshot(), state);
        float distance = 7;
        Require(restored.SliceDistanceAt(0.05F, 0.05F, &distance) && distance == 0.5F,
            "Restored slice query must use its saved output height");
        for (int issue = 0; issue < 4; ++issue)
        {
            auto invalid = state;
            if (issue == 0)
                invalid.voxel_size_m = 0.2F;
            if (issue == 1)
                invalid.volume.push_back(invalid.volume.front());
            if (issue == 2)
                invalid.slice.front().removed = true;
            if (issue == 3)
                invalid.slice_output_m = std::numeric_limits<float>::quiet_NaN();
            bool rejected = false;
            try
            {
                restored.Restore(invalid);
            }
            catch (const std::invalid_argument&)
            {
                rejected = true;
            }
            Require(rejected, "Invalid distance state must be rejected");
            Equal(restored.Snapshot(), state);
        }
        std::cout
            << "PASS owned distance state, output query, nonfinite bits and atomic failures\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
