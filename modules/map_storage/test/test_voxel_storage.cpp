// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_voxel_storage.cpp
 * @brief Verify sparse block allocation, indexing and replication.
 */

#include "spacemit_mapping/map_storage/grid.h"
#include "spacemit_mapping/map_storage/layer.h"
#include "map_storage_test_checks.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <type_traits>

namespace
{

using spacemit_mapping::BlockIndexFromPosition;
using spacemit_mapping::BlockIndexFromVoxel;
using spacemit_mapping::ColorBlock;
using spacemit_mapping::ColorVoxel;
using spacemit_mapping::EsdfBlock;
using spacemit_mapping::FreespaceBlock;
using spacemit_mapping::GlobalVoxelIndex;
using spacemit_mapping::Index3D;
using spacemit_mapping::LinearIndex;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::LocalIndexFromVoxel;
using spacemit_mapping::OccupancyBlock;
using spacemit_mapping::Rgb8;
using spacemit_mapping::TsdfBlock;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::VoxelCenter;
using spacemit_mapping::VoxelIndexFromPosition;

void Grid()
{
    for (int i = 0; i < 512; ++i)
        Require(LinearIndex(LocalIndex(i)) == i, "All linear/local indices round trip");
    const int values[] = {std::numeric_limits<std::int32_t>::min(), -17, -9, -8, -1, 0, 1, 7, 8, 9,
        std::numeric_limits<std::int32_t>::max()};
    for (int x : values)
        for (int y : values)
            for (int z : values)
            {
                const Index3D global{x, y, z};
                const auto block = BlockIndexFromVoxel(global), local = LocalIndexFromVoxel(global);
                Require(GlobalVoxelIndex(block, local) == global,
                    "Signed/extreme grid coordinates round trip");
                Require(local.x >= 0 && local.x < 8 && local.y >= 0 && local.y < 8 &&
                        local.z >= 0 && local.z < 8,
                    "Negative coordinates yield nonnegative local coordinates");
            }
    const auto center = VoxelCenter({-1, 0, 1}, {7, 0, 0}, 0.125F);
    Require(center.x == -0.0625F && center.y == 0.0625F && center.z == 1.0625F,
        "Analytic voxel center");
    Require(
        VoxelIndexFromPosition(center, 0.125F) == Index3D{-1, 0, 8}, "Point to voxel uses floor");
    Require(
        BlockIndexFromPosition(center, 0.125F) == Index3D{-1, 0, 1}, "Point to block uses floor");
    Throws<std::out_of_range>([] { LocalIndex(512); });
    Throws<std::out_of_range>([] { LinearIndex({-1, 0, 0}); });
    Throws<std::out_of_range>(
        [] { GlobalVoxelIndex({std::numeric_limits<std::int32_t>::max(), 0, 0}, {}); });
    Throws<std::out_of_range>(
        [] { VoxelIndexFromPosition({std::numeric_limits<float>::infinity(), 0, 0}, 1); });
    Throws<std::invalid_argument>([] { VoxelCenter({}, {}, 0); });
}

void Defaults()
{
    static_assert(sizeof(TsdfBlock) == 7680 && alignof(TsdfBlock) == 128);
    static_assert(sizeof(ColorVoxel) == 8 && sizeof(ColorBlock) == 4096);
    static_assert(sizeof(OccupancyBlock) == 2048 && alignof(OccupancyBlock) == 128);
    static_assert(sizeof(EsdfBlock) == 6656 && alignof(EsdfBlock) == 128);
    static_assert(sizeof(FreespaceBlock) == 8704 && alignof(FreespaceBlock) == 128);
    static_assert(std::is_trivially_copyable_v<TsdfBlock> && std::is_standard_layout_v<TsdfBlock>);
    static_assert(
        !std::is_copy_constructible_v<TsdfLayer> && std::is_move_constructible_v<TsdfLayer>);
    const TsdfBlock tsdf;
    const ColorBlock color;
    const OccupancyBlock occupancy;
    const EsdfBlock esdf;
    const FreespaceBlock free;
    for (int i = 0; i < 512; ++i)
    {
        Require(tsdf.distance_m[i] == 0 && tsdf.weight[i] == 0 && tsdf.red[i] == 0 &&
                tsdf.green[i] == 0 && tsdf.blue[i] == 0 && tsdf.color_weight[i] == 0,
            "Initial TSDF is empty");
        Require(color.voxels[i].color == Rgb8{127, 127, 127} && color.voxels[i].weight == 0,
            "Initial appearance is gray/unobserved");
        Require(occupancy.log_odds[i] == 0 && esdf.squared_distance_vox[i] == 0 &&
                esdf.parent_x[i] == 0 && esdf.parent_y[i] == 0 && esdf.parent_z[i] == 0 &&
                esdf.observed[i] == 0 && esdf.inside[i] == 0 && esdf.site[i] == 0,
            "Initial occupancy/ESDF state");
        Require(free.last_occupied_timestamp_ms[i] == 0 &&
                free.consecutive_occupancy_duration_ms[i] == 0 && free.high_confidence[i] == 0,
            "Initial freespace state");
    }
}

void LayerAndSnapshot()
{
    TsdfLayer layer(0.1F);
    const Index3D a{-1, 0, 2}, absent{7, 0, 0};
    auto* address = &layer.Allocate(a);
    address->distance_m[511] = -0.125F;
    address->weight[17] = 2.5F;
    address->red[511] = 240;
    Require(&layer.Allocate(a) == address && address->distance_m[511] == -0.125F,
        "Allocate existing preserves data");
    Require(
        reinterpret_cast<std::uintptr_t>(address) % 128 == 0, "Resident blocks retain alignment");
    for (int i = 0; i < 800; ++i)
        layer.Allocate({i, i, i});
    Require(layer.Find(a) == address, "Rehash preserves borrowed block address");
    const auto updates = layer.CopyUpdates({a, absent, a});
    Require(
        updates.size() == 3 && updates[0].index == a && updates[1].removed && updates[2].index == a,
        "Snapshots preserve order, duplicates and missing-block tombstones");
    layer.Clear();
    Require(updates[0].block.distance_m[511] == -0.125F && updates[0].block.red[511] == 240,
        "Snapshots own full voxel payloads after source clear");
    TsdfLayer mirror(0.1F);
    mirror.Allocate(absent).weight[0] = 7;
    const auto changed = mirror.ApplyUpdates(updates);
    Require(changed == std::vector<Index3D>{a, absent, a} && mirror.Size() == 1 &&
            !mirror.Contains(absent),
        "Applying updates preserves notifications including removal");
    Require(mirror.Find(a)->weight[17] == 2.5F && mirror.Find(a)->red[511] == 240,
        "Applied block retains all fields");
    auto edit = updates;
    edit[0].block.distance_m[511] = 10;
    edit[2].block.distance_m[511] = 20;
    mirror.ApplyUpdates(edit);
    Require(mirror.Find(a)->distance_m[511] == 20, "Duplicate update is last-write-wins");
    Require(mirror.ApplyUpdates({}).empty() && mirror.Size() == 1,
        "Empty update does not clear the map");
    Require(mirror.Erase(a) && !mirror.Erase(a), "Erase reports actual presence");
    mirror.Allocate(a).distance_m[0] = 3;
    TsdfLayer moved(std::move(mirror));
    Require(moved.Find(a)->distance_m[0] == 3, "Moving transfers block ownership");
    Throws<std::invalid_argument>([] { TsdfLayer invalid(0); });
    Throws<std::invalid_argument>(
        [] { TsdfLayer invalid(std::numeric_limits<float>::quiet_NaN()); });
}

}  // namespace

int main()
{
    try
    {
        Grid();
        Defaults();
        LayerAndSnapshot();
        std::cout << "PASS storage grid, layout, block lifetime and owning updates\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
