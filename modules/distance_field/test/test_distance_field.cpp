// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_distance_field.cpp
 * @brief Verify distance queries after site changes and removals.
 */

#include "spacemit_mapping/distance_field/field.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{

using spacemit_mapping::Backend;
using spacemit_mapping::BlockIndexFromVoxel;
using spacemit_mapping::DistanceField;
using spacemit_mapping::DistanceFieldParams;
using spacemit_mapping::FreespaceLayer;
using spacemit_mapping::GlobalVoxelIndex;
using spacemit_mapping::HeightBand;
using spacemit_mapping::Index3D;
using spacemit_mapping::IsDistanceFieldRvvCompiled;
using spacemit_mapping::LinearIndex;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::LocalIndexFromVoxel;
using spacemit_mapping::OccupancyLayer;
using spacemit_mapping::Plane;
using spacemit_mapping::PlaneBand;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::UnknownSpace;
using spacemit_mapping::VoxelCenter;

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isfinite(a) && std::abs(a - b) <= 2.0e-6F, "Distance differs from analytic value");
}

template <class Action> void Invalid(Action action)
{
    try
    {
        action();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("Expected distance parameter/input exception");
}

void SetSite(TsdfLayer& input, Index3D global, float distance)
{
    input.Allocate(BlockIndexFromVoxel(global))
        .distance_m[LinearIndex(LocalIndexFromVoxel(global))] = distance;
}

void CheckSingle(const DistanceField& field, Index3D site)
{
    for (const auto& entry : field.GetLayer().GetBlocks())
        for (int i = 0; i < 512; ++i)
        {
            const auto global = GlobalVoxelIndex(entry.first, LocalIndex(i));
            const int x = site.x - global.x, y = site.y - global.y, z = site.z - global.z;
            const auto& block = entry.second;
            Require(block.observed[i] && block.parent_x[i] == x && block.parent_y[i] == y &&
                    block.parent_z[i] == z,
                "Single-site parents point directly across negative and positive block "
                "coordinates");
            Near(block.squared_distance_vox[i], static_cast<float>(x * x + y * y + z * z));
            float result = -100;
            Require(field.DistanceAt(
                        VoxelCenter(entry.first, LocalIndex(i), field.GetVoxelSize()), &result),
                "Analytic observed voxel is queryable");
            Near(std::abs(result),
                std::sqrt(static_cast<float>(x * x + y * y + z * z)) * field.GetVoxelSize());
        }
}

void CheckRemovedSourceBlock(bool with_alternative)
{
    const Index3D removed{-1, 0, 0};
    const Index3D neighbor{0, 0, 0};
    TsdfLayer input(0.1F);
    for (const auto index : {removed, neighbor, Index3D{1, 0, 0}})
    {
        auto& block = input.Allocate(index);
        block.weight.fill(1);
        block.distance_m.fill(0.2F);
    }
    SetSite(input, {-1, 3, 3}, 0);
    if (with_alternative)
        SetSite(input, {8, 3, 3}, 0);
    DistanceField field(input.GetVoxelSize());
    field.UpdateAll(input);
    const auto position = VoxelCenter(neighbor, {0, 3, 3}, input.GetVoxelSize());
    float distance = 0;
    Require(field.DistanceAt(position, &distance), "Expected observed boundary voxel");
    Near(distance, input.GetVoxelSize());

    input.Erase(removed);
    const auto update = field.Update(input, {removed, removed});
    Require(update.stats.invalidated_site_voxels == 1, "Remove each source site exactly once");
    const auto& changed = update.updated_blocks;
    Require(std::count(changed.begin(), changed.end(), neighbor) == 1,
        "A surviving block with a removed parent must be reported");
    Require(field.GetLayer().Erase(removed), "Retire the empty distance block after propagation");
    Require(field.DistanceAt(position, &distance), "The neighbor must remain observed");
    Near(distance,
        with_alternative ? 8 * input.GetVoxelSize() : field.GetParams().maximum_distance_m);
    Require(field.Update(input, {removed}).updated_blocks.empty(),
        "A repeated deletion must not allocate a new block");
}

void Volume()
{
    CheckRemovedSourceBlock(false);
    CheckRemovedSourceBlock(true);
    TsdfLayer input(0.1F);
    for (int x = -1; x < 2; ++x)
    {
        auto& b = input.Allocate({x, 0, 0});
        b.weight.fill(1);
        b.distance_m.fill(0.2F);
    }
    SetSite(input, {0, 3, 3}, 0);
    DistanceFieldParams params;
    params.maximum_distance_m = 3.2F;
    DistanceField field(0.1F, params);
    const auto initial = field.UpdateAll(input);
    Require(initial.stats.sites == 1 && initial.stats.allocated_blocks == 3 &&
            field.GetLayer().Size() == 3,
        "3D ESDF initializes the allocated input domain and one obstacle site");
    CheckSingle(field, {0, 3, 3});
    const auto saved = initial.updated_blocks;
    SetSite(input, {0, 3, 3}, 0.2F);
    SetSite(input, {8, 3, 3}, 0);
    const auto moved = field.Update(input, {{0, 0, 0}, {1, 0, 0}});
    Require(moved.stats.invalidated_site_voxels == 1 && moved.stats.clearing_candidate_blocks == 3,
        "Moving obstacle invalidates its old dependents across the whole scalar domain");
    CheckSingle(field, {8, 3, 3});
    SetSite(input, {8, 3, 3}, 0.2F);
    const auto removed = field.Update(input, {{1, 0, 0}});
    Require(removed.stats.invalidated_site_voxels == 1 && removed.stats.cleared_voxels > 1,
        "Removing the last obstacle clears distant parent references");
    for (const auto& entry : field.GetLayer().GetBlocks())
        for (int i = 0; i < 512; ++i)
        {
            Near(entry.second.squared_distance_vox[i], 32 * 32);
            Require(!entry.second.site[i] && entry.second.parent_x[i] == 0 &&
                    entry.second.parent_y[i] == 0 && entry.second.parent_z[i] == 0,
                "No stale parents remain after obstacle removal");
        }
    Require(initial.updated_blocks == saved && field.Update(input, {}).updated_blocks.empty(),
        "Update results own their data and an empty 3D update has no notifications");
    float unchanged = 123;
    Require(!field.DistanceAt({100, 100, 100}, &unchanged) && unchanged == 123 &&
            !field.DistanceAt({0, 0, std::numeric_limits<float>::quiet_NaN()}, &unchanged) &&
            unchanged == 123,
        "Unknown and invalid queries preserve caller output");
    Invalid(
        [&]
        {
            auto bad = params;
            bad.maximum_distance_m = 3276.8F;
            field.SetParams(bad);
        });
    Invalid(
        [&]
        {
            auto bad = params;
            bad.negative_band_sites = true;
            field.SetParams(bad);
        });
    Invalid([&] { field.UpdateAll(TsdfLayer(0.2F)); });
    Near(field.GetParams().maximum_distance_m, 3.2F);
    if (!IsDistanceFieldRvvCompiled())
        Invalid(
            [&]
            {
                auto p = params;
                p.backend = Backend::kRvv;
                field.SetParams(p);
            });
    field.Clear();
    Require(field.GetLayer().Size() == 0 && field.GetSliceLayer().Size() == 0,
        "Clear resets both owned fields");
    SetSite(input, {0, 3, 3}, 0);
    field.UpdateAll(input);
    CheckSingle(field, {0, 3, 3});

    for (auto policy : {UnknownSpace::kUnknown, UnknownSpace::kFree, UnknownSpace::kOccupied})
    {
        DistanceFieldParams p;
        p.unknown = policy;
        OccupancyLayer occupancy(0.1F);
        occupancy.Allocate({0, 0, 0});
        DistanceField unknown(0.1F, p);
        const auto result = unknown.UpdateAll(occupancy);
        const auto& block = *unknown.GetLayer().Find({0, 0, 0});
        Require((block.observed[0] != 0) == (policy != UnknownSpace::kUnknown) &&
                (block.site[0] != 0) == (policy == UnknownSpace::kOccupied) &&
                result.stats.sites == (policy == UnknownSpace::kOccupied ? 512U : 0U),
            "Unknown occupancy policy is explicit");
    }
    TsdfLayer values(0.1F);
    auto& value = values.Allocate({0, 0, 0});
    value.weight.fill(1);
    value.distance_m.fill(0.2F);
    value.distance_m[0] = 0;
    value.weight[1] = std::numeric_limits<float>::quiet_NaN();
    value.distance_m[2] = std::numeric_limits<float>::quiet_NaN();
    FreespaceLayer freespace(0.1F);
    freespace.Allocate({0, 0, 0}).high_confidence[0] = 1;
    DistanceField free(0.1F);
    const auto excluded = free.UpdateAll(values, &freespace);
    Require(excluded.stats.sites == 0 && !free.GetLayer().Find({0, 0, 0})->observed[1] &&
            free.GetLayer().Find({0, 0, 0})->observed[2] &&
            !free.GetLayer().Find({0, 0, 0})->inside[2],
        "Free-space confidence and nonfinite TSDF inputs follow scalar observation rules");
}

void SameSlice(const DistanceField& a, const DistanceField& b)
{
    Require(a.GetSliceLayer().Size() == b.GetSliceLayer().Size(), "Equivalent slice domains match");
    for (const auto& entry : a.GetSliceLayer().GetBlocks())
    {
        const auto* other = b.GetSliceLayer().Find(entry.first);
        Require(other && entry.second.squared_distance_vox == other->squared_distance_vox &&
                entry.second.observed == other->observed && entry.second.inside == other->inside &&
                entry.second.site == other->site && entry.second.parent_x == other->parent_x &&
                entry.second.parent_y == other->parent_y &&
                entry.second.parent_z == other->parent_z,
            "Horizontal and fallback ground-plane slices match all fields");
    }
}

void CheckNewFreeColumn()
{
    TsdfLayer input(0.1F);
    const HeightBand band{0, 0.2F, 0.05F};
    DistanceField field(input.GetVoxelSize());
    auto& obstacle = input.Allocate({-1, 0, 0});
    obstacle.weight.fill(1);
    obstacle.distance_m.fill(0.2F);
    SetSite(input, {-1, 3, 0}, 0);
    field.UpdateSliceAll(input, band);

    const Index3D neighbor{0, 0, 0};
    auto& free_block = input.Allocate(neighbor);
    free_block.weight.fill(1);
    free_block.distance_m.fill(0.2F);
    const auto update = field.UpdateSlice(input, {neighbor}, band);
    Require(update.stats.sites == 0 && update.stats.allocated_blocks == 1,
        "Only the newly observed free block should be marked");
    float distance = 0;
    Require(field.SliceDistanceAt(0.05F, 0.35F, &distance),
        "The new boundary voxel should be observable");
    Near(distance, input.GetVoxelSize());
    DistanceField rebuilt(input.GetVoxelSize());
    rebuilt.UpdateSliceAll(input, band);
    SameSlice(field, rebuilt);
}

void Slices()
{
    CheckNewFreeColumn();
    TsdfLayer input(0.1F);
    for (int x = -1; x < 1; ++x)
        for (int z = -1; z < 2; ++z)
        {
            auto& b = input.Allocate({x, 0, z});
            b.weight.fill(1);
            b.distance_m.fill(0.2F);
        }
    SetSite(input, {0, 3, 0}, 0);
    DistanceField field(0.1F);
    const auto result = field.UpdateSliceAll(input, HeightBand{-0.2F, 0.2F, -0.15F});
    Require(result.stats.input_blocks == 6 && result.stats.allocated_blocks == 2 &&
            result.stats.sites == 1,
        "Slice deduplicates input columns into its own output plane");
    for (int x = -8; x < 8; ++x)
        for (int y = 0; y < 8; ++y)
        {
            float distance = 100;
            Require(field.SliceDistanceAt((x + 0.5F) * 0.1F, (y + 0.5F) * 0.1F, &distance),
                "Slice is queryable");
            Near(std::abs(distance),
                std::sqrt(static_cast<float>(x * x + (y - 3) * (y - 3))) * 0.1F);
        }
    Require(field.GetLayer().Size() == 0, "Slice updates leave the 3D output independent");
    DistanceField horizontal(0.1F), ground(0.1F), vertical(0.1F);
    horizontal.UpdateSliceAll(input, HeightBand{0, 0.2F, 0.5F});
    ground.UpdateSliceAll(input, PlaneBand{Plane({0, 0, 1}, 0.0F), 0, 0.2F, 0.5F});
    vertical.UpdateSliceAll(input, PlaneBand{Plane({1, 0, 0}, 0.0F), 0, 0.2F, 0.5F});
    SameSlice(horizontal, ground);
    SameSlice(horizontal, vertical);
    const auto before = field.GetSliceLayer().Size();
    field.UpdateSliceAll(input, HeightBand{-0.2F, 0.2F, 0.85F});
    Require(field.GetSliceLayer().Size() == before + 2,
        "Changing output block height retains the former plane until clear");
    Invalid([&] { field.UpdateSliceAll(input, HeightBand{1, 0, 0}); });
    Invalid([&] { field.UpdateSliceAll(input, PlaneBand{Plane({0, 0, 1}, 0.0F), -1, 0.2F, 0}); });
    OccupancyLayer occupied(0.1F);
    occupied.Allocate({0, 0, 0}).log_odds.fill(-2);
    DistanceFieldParams p;
    p.occupied_probability = 0.2F;
    DistanceField unusual(0.1F, p);
    Require(unusual.UpdateAll(occupied).stats.sites == 0 &&
            unusual.UpdateSliceAll(occupied, HeightBand{0, 0.1F, 0.3F}).stats.sites == 64,
        "Occupancy column maximum starts at zero, preserving negative-threshold behavior");
    field.Clear();
    float unchanged = 123;
    Require(!field.SliceDistanceAt(0, 0, &unchanged) && unchanged == 123,
        "Clear invalidates slice queries");
}

}  // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc != 2)
            throw std::invalid_argument("Select volume or slices contract");
        if (std::string(argv[1]) == "volume")
            Volume();
        else if (std::string(argv[1]) == "slices")
            Slices();
        else
            throw std::invalid_argument("Unknown distance field contract");
        std::cout << "PASS distance field " << argv[1]
                    << ", parents, unknown space and owned updates\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
