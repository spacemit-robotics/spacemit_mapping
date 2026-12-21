// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_mapping_session.cpp
 * @brief Verify map integration and dependent layer updates.
 */

#include "spacemit_mapping/mapping/session.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::DistanceMode;
using spacemit_mapping::Index3D;
using spacemit_mapping::MapKind;
using spacemit_mapping::MapSession;
using spacemit_mapping::MeshExtractor;
using spacemit_mapping::MeshLayer;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Rgb8;
using spacemit_mapping::UpdateMeshColors;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isfinite(a) && std::abs(a - b) <= 2e-6F,
        "Session result differs from expected geometry");
}

template <class Error = std::logic_error, class Action> void Fails(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected map session failure");
}

void Tracking()
{
    MapSession map(0.1F, MapKind::kTsdf, 2);
    auto first = map.GetPendingUpdates(16), second = map.GetPendingUpdates(17);
    Require(first.FullUpdate() && second.FullUpdate(),
        "Each external consumer starts with full replacement");
    map.Acknowledge(first);
    map.Acknowledge(second);
    map.GetTsdf().Allocate({0, 0, 0});
    map.MarkChanged({{0, 0, 0}});
    const auto captured = map.GetPendingUpdates(16);
    map.GetTsdf().Allocate({1, 0, 0});
    map.MarkChanged({{0, 0, 0}, {1, 0, 0}});
    map.Acknowledge(captured);
    const auto retained = map.GetPendingUpdates(16);
    Require(retained.GetBlocks() == std::vector<Index3D>{{0, 0, 0}, {1, 0, 0}},
        "Acknowledgement keeps later writes including to the same key");
    const auto slow = map.GetPendingUpdates(17);
    Require(slow.GetBlocks() == retained.GetBlocks(),
        "Independent consumer retains unconsumed history");
    map.Acknowledge(slow);
    Require(map.GetPendingUpdates(17).GetBlocks().empty(),
        "Acknowledging one consumer does not affect another");
    map.GetTsdf().Allocate({2, 0, 0});
    map.MarkChanged({{2, 0, 0}});
    const auto overflow = map.GetPendingUpdates(16);
    Require(overflow.FullUpdate() && map.AllBlockIndices().size() == 3,
        "Pending capacity falls back to complete current state");
    map.Clear();
    const auto cleared = map.GetPendingUpdates(16);
    Require(cleared.FullUpdate() && map.AllBlockIndices().empty(),
        "Clear tells a low-frequency consumer to replace its old state");
    Fails<std::invalid_argument>([&] { map.Acknowledge(overflow); });
    map.Acknowledge(cleared);
    map.GetTsdf().Allocate({-1, 0, 0});
    map.MarkChanged({{-1, 0, 0}});
    const auto ticket = map.GetPendingUpdates(16);
    MapSession moved = std::move(map);
    moved.Acknowledge(ticket);
    Require(moved.GetTsdf().Size() == 1 && moved.GetPendingUpdates(16).GetBlocks().empty(),
        "Move preserves owned state and valid ticket identity");
    Fails<std::invalid_argument>([&] { moved.GetPendingUpdates(0); });
}

void Pipeline()
{
    const PinholeCamera camera(40, 30, 35, 35, 20, 15);
    std::vector<float> depth(1200, 1.4F);
    MapSession map(0.1F, MapKind::kTsdfWithHistory);
    Near(map.GetParams().tsdf.kernel.truncation_m, 0.4F);
    const auto frame = map.IntegrateCamera({depth.data(), depth.size(), 40, 30}, camera, {});
    Require(frame.tsdf.kernel.updated > 0 && !frame.updated_blocks.empty() &&
            !map.GetTsdf().GetBlocks().empty(),
        "Actual camera frame creates nonempty TSDF map");
    Require(map.GetLastViewBlocks() == frame.view_blocks,
        "Retained view list and returned owning list agree");
    const auto state_before = map.GetTsdf().CopyUpdates(map.GetTsdf().GetIndices());
    map.SetParams(map.GetParams());
    Require(
        map.GetTsdf().Size() == state_before.size(), "Parameter updates preserve accumulated map");
    for (const auto& item : state_before)
        Require(map.GetTsdf().Find(item.index)->distance_m == item.block.distance_m &&
                map.GetTsdf().Find(item.index)->weight == item.block.weight,
            "Setting parameters does not overwrite TSDF values");
    const auto history = map.UpdateFreespace(100);
    Require(!history.empty() && map.GetHistoryTime() == 100,
        "History consumer remains pending after fusion and parameters");
    const auto distance = map.UpdateDistance();
    Require(distance.stats.sites > 0 && map.GetDistanceField().GetLayer().Size() > 0,
        "Distance consumer creates observed sites");
    const auto mesh = map.UpdateMesh();
    Require(!mesh.processed_blocks.empty() && map.GetMesh().Size() > 0,
        "Mesh consumer independently creates nonempty geometry");
    Require(
        map.UpdateMesh().processed_blocks.empty(), "Mesh consumes its own completed batch once");
    map.UpdateFreespace(1100, true);
    Require(map.UpdateDistance().stats.input_blocks > 0,
        "History-only changes notify distance consumer");
    Fails([&] { map.UpdateSlice(); });
    const auto preserved = frame.view_blocks;
    map.Clear();
    Require(map.GetHistoryTime() == 0 && map.GetLastViewBlocks().empty() &&
            map.GetDistanceMode() == DistanceMode::kUnset && map.AllBlockIndices().empty(),
        "Clear resets all layers, history, mode and borrowed-input caches");
    Require(
        !preserved.empty() && preserved == frame.view_blocks, "Returned frame list survives clear");
    map.IntegrateCamera({depth.data(), depth.size(), 40, 30}, camera, {});
    Require(map.UpdateSlice(true).stats.allocated_blocks > 0 &&
            map.GetDistanceMode() == DistanceMode::kSlice,
        "Cleared session supports a new slice-mode sequence");
    Fails([&] { map.UpdateDistance(); });

    MapSession empty(0.1F, MapKind::kNone);
    Require(empty.IntegrateCamera({}, camera, {}).updated_blocks.empty() &&
            empty.UpdateMesh().processed_blocks.empty(),
        "Inactive map projection and mesh are no-ops");
    Fails([&] { empty.GetTsdf(); });
    Fails([&] { empty.UpdateDistance(); });
    MapSession occupied(0.1F, MapKind::kOccupancy);
    Require(occupied.IntegrateCameraInBlocks({depth.data(), depth.size(), 40, 30}, camera, {}, {})
                .updated_blocks.empty() &&
            occupied.GetOccupancy().Size() == 0,
        "Explicit empty occupancy selection remains empty");
    Fails([&] { occupied.UpdateFreespace(1); });
    auto invalid = map.GetParams();
    invalid.tsdf.kernel.truncation_m = -1;
    const auto count = map.GetTsdf().Size();
    Fails<std::invalid_argument>([&] { map.SetParams(invalid); });
    Require(map.GetTsdf().Size() == count && map.GetParams().tsdf.kernel.truncation_m > 0,
        "Invalid parameters preserve map and configuration");
}

void MeshUpdates()
{
    MapSession map(0.1F);
    for (int x = -1; x <= 0; ++x)
    {
        auto& b = map.GetTsdf().Allocate({x, 0, 0});
        b.weight.fill(1);
        for (int i = 0; i < 512; ++i)
            b.distance_m[i] = (i % 8 + 0.5F) * 0.1F - 0.4F;
    }
    map.MarkAll();
    map.UpdateMesh();
    Require(map.GetMesh().Size() == 2, "Analytic plane spans negative and positive block owners");
    auto& changed = *map.GetTsdf().Find({0, 0, 0});
    for (int i = 0; i < 512; ++i)
        changed.distance_m[i] = (i % 8 + 0.5F) * 0.1F - 0.45F;
    map.MarkChanged({{0, 0, 0}});
    const auto update = map.UpdateMesh();
    Require(update.processed_blocks == std::vector<Index3D>{{-1, 0, 0}, {0, 0, 0}},
        "Positive block change rebuilds negative owner across corner seam");
    MeshLayer fresh(0.1F);
    MeshExtractor(map.GetParams().mesh).UpdateAll(map.GetTsdf(), fresh);
    UpdateMeshColors(map.GetColors(), fresh);
    for (const auto& entry : fresh.GetBlocks())
    {
        const auto* actual = map.GetMesh().Find(entry.first);
        Require(actual && actual->triangles == entry.second.triangles &&
                actual->vertices.size() == entry.second.vertices.size(),
            "Incremental owner closure matches fresh topology");
        for (std::size_t i = 0; i < actual->vertices.size(); ++i)
        {
            Near(actual->vertices[i].x, entry.second.vertices[i].x);
            Near(actual->vertices[i].y, entry.second.vertices[i].y);
            Near(actual->vertices[i].z, entry.second.vertices[i].z);
        }
    }
    const PinholeCamera camera(16, 16, 10, 10, 8, 8);
    std::vector<float> depth(256, 0.4F);
    std::vector<Rgb8> rgb(256, Rgb8{208, 23, 17});
    const auto paint = map.IntegrateColor(
        {rgb.data(), rgb.size(), 16, 16}, {depth.data(), depth.size(), 16, 16}, camera, {});
    Require(paint.stats.updated_voxels > 0 && !map.UpdateMesh().processed_blocks.empty(),
        "Color-only integration independently notifies the mesh");
    bool colored = false;
    for (const auto& entry : map.GetMesh().GetBlocks())
        for (auto color : entry.second.colors)
            colored |= color.red > 127;
    Require(colored, "Notified mesh contains the new separate-layer appearance");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Specify map session group");
        const std::string group = argv[1];
        if (group == "tracking")
            Tracking();
        else if (group == "pipeline")
            Pipeline();
        else if (group == "mesh")
            MeshUpdates();
        else
            throw std::invalid_argument("Unknown session test group");
        std::cout << "PASS map session " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
