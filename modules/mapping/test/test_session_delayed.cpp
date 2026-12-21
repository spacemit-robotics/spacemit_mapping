// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_session_delayed.cpp
 * @brief Verify deferred distance and mesh updates against full recomputation.
 */

#include "spacemit_mapping/mapping/session.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <set>

namespace
{
using spacemit_mapping::Backend;
using spacemit_mapping::BlockIndexFromVoxel;
using spacemit_mapping::DistanceField;
using spacemit_mapping::EsdfLayer;
using spacemit_mapping::FreespaceLayer;
using spacemit_mapping::GlobalVoxelIndex;
using spacemit_mapping::Index3D;
using spacemit_mapping::kVoxelsPerBlock;
using spacemit_mapping::Lidar;
using spacemit_mapping::LinearIndex;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::LocalIndexFromVoxel;
using spacemit_mapping::MapFrameUpdate;
using spacemit_mapping::MapKind;
using spacemit_mapping::MapSession;
using spacemit_mapping::MeshExtractor;
using spacemit_mapping::MeshLayer;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::UpdateMeshColors;
using spacemit_mapping::Vector3f;
using spacemit_mapping::VoxelIndexFromPosition;
std::string context;
std::size_t numeric = 0, discrete = 0, cases = 0, vertices = 0;

void Require(bool pass, const char* message)
{
    ++discrete;
    if (!pass)
        throw std::runtime_error(context + ": " + message);
}

void Near(float actual, float expected)
{
    ++numeric;
    if (!std::isfinite(actual) || std::abs(actual - expected) > 2e-6F)
        std::cerr << std::setprecision(10) << context << " actual=" << actual
                    << " expected=" << expected << '\n';
    Require(std::isfinite(actual) && std::abs(actual - expected) <= 2e-6F,
        "Delayed numeric result differs from its defined reference");
}

void Point(Vector3f a, Vector3f b)
{
    Near(a.x, b.x);
    Near(a.y, b.y);
    Near(a.z, b.z);
}

void CompareDistance(const EsdfLayer& actual, const EsdfLayer& expected, float bound)
{
    Require(actual.Size() == expected.Size(), "Delayed distance block domain differs");
    for (const auto& entry : expected.GetBlocks())
    {
        const auto* block = actual.Find(entry.first);
        Require(block, "Delayed distance block is missing");
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const auto& b = entry.second;
            Near(block->squared_distance_vox[i], b.squared_distance_vox[i]);
            Require(block->observed[i] == b.observed[i] && block->inside[i] == b.inside[i] &&
                    block->site[i] == b.site[i],
                "Delayed distance classification differs");
            if (!block->observed[i] || block->squared_distance_vox[i] >= bound)
                continue;
            const auto from = GlobalVoxelIndex(entry.first, LocalIndex(i));
            const Index3D root{from.x + block->parent_x[i], from.y + block->parent_y[i],
                from.z + block->parent_z[i]};
            const auto* owner = actual.Find(BlockIndexFromVoxel(root));
            Require(owner && owner->site[LinearIndex(LocalIndexFromVoxel(root))],
                "Delayed parent refers to a non-site");
            const float x = block->parent_x[i], y = block->parent_y[i], z = block->parent_z[i];
            Near(x * x + y * y + z * z, block->squared_distance_vox[i]);
        }
    }
}

void CompareMesh(const MeshLayer& actual, const MeshLayer& expected)
{
    for (const auto& entry : actual.GetBlocks())
        Require(expected.Find(entry.first) || entry.second.vertices.empty(),
            "Historical mesh contains stale geometry");
    for (const auto& entry : expected.GetBlocks())
    {
        const auto* block = actual.Find(entry.first);
        Require(block, "Delayed mesh owner is missing");
        const auto& b = entry.second;
        Require(block->triangles == b.triangles && block->vertices.size() == b.vertices.size() &&
                block->normals.size() == b.normals.size() &&
                block->colors.size() == b.colors.size(),
            "Delayed mesh topology differs");
        vertices += b.vertices.size();
        for (std::size_t i = 0; i < b.vertices.size(); ++i)
        {
            Point(block->vertices[i], b.vertices[i]);
            Point(block->normals[i], b.normals[i]);
            Require(block->colors[i].red == b.colors[i].red &&
                    block->colors[i].green == b.colors[i].green &&
                    block->colors[i].blue == b.colors[i].blue,
                "Delayed mesh appearance differs");
        }
    }
}

void Sequence(MapKind kind, bool slice, std::size_t capacity, Backend backend)
{
    context = std::to_string(int(kind)) + "/" + std::to_string(slice) + "/" +
        std::to_string(capacity) + "/" + std::to_string(int(backend));
    MapSession map(0.1F, kind, capacity);
    auto p = map.GetParams();
    p.tsdf.backend = backend;
    p.occupancy.backend = backend;
    p.distance.backend = backend;
    p.distance.maximum_distance_m = 0.7F;
    p.slice = {-0.7F, 1.8F, 0.5F};
    map.SetParams(p);
    const PinholeCamera camera(16, 12, 16, 16, 8, 6);
    const Lidar lidar(16, 6, 0.1F, 1.0F);
    DistanceField expected(map.GetVoxelSize(), p.distance);
    std::set<Index3D> changed_sources;
    for (int frame = 0; frame < 5; ++frame)
    {
        RigidTransform pose;
        pose.translation = {-0.1F + 0.04F * frame, 0, 0};
        MapFrameUpdate update;
        if (frame % 2 == 0)
        {
            std::vector<float> depth(192);
            for (std::size_t i = 0; i < depth.size(); ++i)
                depth[i] = 1.05F + 0.003F * (i % 16) + 0.02F * frame;
            update = map.IntegrateCamera({depth.data(), depth.size(), 16, 12}, camera, pose);
            if (kind != MapKind::kOccupancy)
            {
                std::vector<Rgb8> colors(192, Rgb8{std::uint8_t(100 + frame * 20), 21, 43});
                map.IntegrateColor({colors.data(), colors.size(), 16, 12},
                    {depth.data(), depth.size(), 16, 12}, camera, pose);
            }
        }
        else
        {
            std::vector<float> ranges(96);
            for (std::size_t i = 0; i < ranges.size(); ++i)
                ranges[i] = 1.1F + 0.004F * (i % 16) + 0.02F * frame;
            update = map.IntegrateLidar({ranges.data(), ranges.size(), 16, 6}, lidar, pose);
        }
        if (frame > 0)
            changed_sources.insert(update.updated_blocks.begin(), update.updated_blocks.end());
        if (kind == MapKind::kTsdfWithHistory)
        {
            const auto history = map.UpdateFreespace(100 + frame * 100);
            if (frame > 0)
                changed_sources.insert(history.begin(), history.end());
        }
        if (frame == 0)
        {
            if (slice)
                map.UpdateSlice();
            else
                map.UpdateDistance();
            const FreespaceLayer* history =
                kind == MapKind::kTsdfWithHistory ? &map.GetFreespace() : nullptr;
            if (kind == MapKind::kOccupancy)
            {
                if (slice)
                    expected.UpdateSliceAll(map.GetOccupancy(), p.slice);
                else
                    expected.UpdateAll(map.GetOccupancy());
            }
            else
            {
                if (slice)
                    expected.UpdateSliceAll(map.GetTsdf(), p.slice, history);
                else
                    expected.UpdateAll(map.GetTsdf(), history);
            }
            if (kind != MapKind::kOccupancy)
                map.UpdateMesh();
        }
    }
    const auto changed = slice ? map.UpdateSlice() : map.UpdateDistance();
    Require(changed.stats.input_blocks > 0,
        "Delayed distance consumer lost all four subsequent frames");
    const FreespaceLayer* history =
        kind == MapKind::kTsdfWithHistory ? &map.GetFreespace() : nullptr;
    const auto indices = capacity == 2
        ? (kind == MapKind::kOccupancy ? map.GetOccupancy().GetIndices()
                                        : map.GetTsdf().GetIndices())
        : std::vector<Index3D>(changed_sources.begin(), changed_sources.end());
    if (kind == MapKind::kOccupancy)
    {
        if (slice)
            expected.UpdateSlice(map.GetOccupancy(), indices, p.slice);
        else
            expected.Update(map.GetOccupancy(), indices);
    }
    else
    {
        if (slice)
            expected.UpdateSlice(map.GetTsdf(), indices, p.slice, history);
        else
            expected.Update(map.GetTsdf(), indices, history);
    }
    const float bound = p.distance.maximum_distance_m / map.GetVoxelSize();
    CompareDistance(
        slice ? map.GetDistanceField().GetSliceLayer() : map.GetDistanceField().GetLayer(),
        slice ? expected.GetSliceLayer() : expected.GetLayer(), bound * bound);
    Require((slice ? map.UpdateSlice() : map.UpdateDistance()).stats.input_blocks == 0,
        "Distance consumer self-notifies without new input");
    if (kind != MapKind::kOccupancy)
    {
        Require(!map.UpdateMesh().processed_blocks.empty(), "Delayed mesh consumer lost updates");
        MeshLayer mesh(map.GetVoxelSize());
        MeshExtractor(p.mesh).UpdateAll(map.GetTsdf(), mesh);
        UpdateMeshColors(map.GetColors(), mesh);
        CompareMesh(map.GetMesh(), mesh);
        Require(map.UpdateMesh().processed_blocks.empty(),
            "Mesh consumer self-notifies without new input");
    }
    ++cases;
}

void MovingSite(MapKind kind, bool slice, std::size_t capacity, Backend backend)
{
    context = "single-site/" + std::to_string(int(kind)) + "/" + std::to_string(slice) + "/" +
        std::to_string(capacity) + "/" + std::to_string(int(backend));
    MapSession map(0.1F, kind, capacity);
    auto p = map.GetParams();
    p.distance.backend = backend;
    p.distance.maximum_distance_m = 2;
    p.slice = {0, 0.8F, 0.5F};
    map.SetParams(p);
    for (int x = -1; x <= 1; ++x)
    {
        if (kind == MapKind::kOccupancy)
            map.GetOccupancy().Allocate({x, 0, 0}).log_odds.fill(-1);
        else
        {
            auto& b = map.GetTsdf().Allocate({x, 0, 0});
            b.distance_m.fill(0.4F);
            b.weight.fill(1);
        }
    }
    auto set = [&](Index3D voxel, bool site)
    {
        const auto index = BlockIndexFromVoxel(voxel);
        const int i = LinearIndex(LocalIndexFromVoxel(voxel));
        if (kind == MapKind::kOccupancy)
            map.GetOccupancy().Find(index)->log_odds[i] = site ? 1 : -1;
        else
            map.GetTsdf().Find(index)->distance_m[i] = site ? -0.05F : 0.4F;
        map.MarkChanged({index});
    };
    Index3D previous{-1, 4, 4};
    set(previous, true);
    if (slice)
        map.UpdateSlice();
    else
        map.UpdateDistance();
    for (int x = 0; x < 4; ++x)
    {
        set(previous, false);
        previous = {x, 4, 4};
        set(previous, true);
    }
    if (slice)
        map.UpdateSlice();
    else
        map.UpdateDistance();
    const auto& layer =
        slice ? map.GetDistanceField().GetSliceLayer() : map.GetDistanceField().GetLayer();
    const int output_z = VoxelIndexFromPosition({0, 0, p.slice.output_m}, map.GetVoxelSize()).z;
    for (const auto& entry : layer.GetBlocks())
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            if (!entry.second.observed[i])
                continue;
            const auto global = GlobalVoxelIndex(entry.first, LocalIndex(i));
            const float x = previous.x - global.x, y = previous.y - global.y,
                        z = (slice ? output_z : previous.z) - global.z;
            Near(entry.second.squared_distance_vox[i], std::min(400.0F, x * x + y * y + z * z));
            if (entry.second.squared_distance_vox[i] < 400)
                Require(entry.second.parent_x[i] == x && entry.second.parent_y[i] == y &&
                        entry.second.parent_z[i] == z,
                    "Delayed analytic parent does not point at the final site");
        }
    ++cases;
}
}  // namespace

int main()
{
    try
    {
        for (auto kind : {MapKind::kTsdf, MapKind::kOccupancy, MapKind::kTsdfWithHistory})
            for (bool slice : {false, true})
                for (std::size_t capacity : {2U, 100000U})
                    for (auto backend : {Backend::kScalar, Backend::kAuto})
                    {
                        Sequence(kind, slice, capacity, backend);
                        MovingSite(kind, slice, capacity, backend);
                    }
        Require(vertices > 0, "Delayed mesh comparison must contain geometry");
        std::cout << "PASS delayed cases=" << cases << " numeric=" << numeric
                    << " discrete=" << discrete << " vertices=" << vertices << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
