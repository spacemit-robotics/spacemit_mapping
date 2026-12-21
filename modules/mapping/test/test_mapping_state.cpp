// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_mapping_state.cpp
 * @brief Verify lossless session state recovery and continued integration.
 */

#include "spacemit_mapping/mapping/state.h"

#include <algorithm>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace
{
using spacemit_mapping::Backend;
using spacemit_mapping::BlockUpdate;
using spacemit_mapping::ColorBlock;
using spacemit_mapping::DistanceMode;
using spacemit_mapping::EsdfBlock;
using spacemit_mapping::FreespaceBlock;
using spacemit_mapping::FreespaceUpdater;
using spacemit_mapping::HeightBand;
using spacemit_mapping::Lidar;
using spacemit_mapping::MapKind;
using spacemit_mapping::MappingMode;
using spacemit_mapping::MapSession;
using spacemit_mapping::MapState;
using spacemit_mapping::MeshBlock;
using spacemit_mapping::MultiMapParams;
using spacemit_mapping::MultiMapSession;
using spacemit_mapping::ObservationSource;
using spacemit_mapping::OccupancyBlock;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Plane;
using spacemit_mapping::PlaneBand;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::TsdfBlock;
using spacemit_mapping::Vector3f;
std::size_t checks = 0;

void Require(bool pass, const char* message)
{
    ++checks;
    if (!pass)
        throw std::runtime_error(message);
}

template <class T, std::size_t N> bool Bits(const std::array<T, N>& a, const std::array<T, N>& b)
{
    return std::memcmp(a.data(), b.data(), N * sizeof(T)) == 0;
}

template <class T> bool Bits(const std::vector<T>& a, const std::vector<T>& b)
{
    return a.size() == b.size() &&
        (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

void Equal(Vector3f a, Vector3f b)
{
    Require(std::memcmp(&a.x, &b.x, sizeof(float)) == 0 &&
            std::memcmp(&a.y, &b.y, sizeof(float)) == 0 &&
            std::memcmp(&a.z, &b.z, sizeof(float)) == 0,
        "State point bits differ");
}

void Equal(Rgb8 a, Rgb8 b)
{
    Require(a.red == b.red && a.green == b.green && a.blue == b.blue, "State RGB differs");
}

#define SAME_ARRAY(member) Require(Bits(a.member, b.member), "State array differs: " #member)

void Equal(const TsdfBlock& a, const TsdfBlock& b)
{
    SAME_ARRAY(distance_m);
    SAME_ARRAY(weight);
    SAME_ARRAY(red);
    SAME_ARRAY(green);
    SAME_ARRAY(blue);
    SAME_ARRAY(color_weight);
}

void Equal(const OccupancyBlock& a, const OccupancyBlock& b)
{
    SAME_ARRAY(log_odds);
}

void Equal(const FreespaceBlock& a, const FreespaceBlock& b)
{
    SAME_ARRAY(last_occupied_timestamp_ms);
    SAME_ARRAY(consecutive_occupancy_duration_ms);
    SAME_ARRAY(high_confidence);
}

void Equal(const EsdfBlock& a, const EsdfBlock& b)
{
    SAME_ARRAY(squared_distance_vox);
    SAME_ARRAY(parent_x);
    SAME_ARRAY(parent_y);
    SAME_ARRAY(parent_z);
    SAME_ARRAY(observed);
    SAME_ARRAY(inside);
    SAME_ARRAY(site);
}

void Equal(const ColorBlock& a, const ColorBlock& b)
{
    for (int i = 0; i < 512; ++i)
    {
        Equal(a.voxels[i].color, b.voxels[i].color);
        Require(a.voxels[i].weight == b.voxels[i].weight, "State color weight differs");
    }
}

void Equal(const MeshBlock& a, const MeshBlock& b)
{
    Require(a.vertices.size() == b.vertices.size() && a.normals.size() == b.normals.size() &&
            a.colors.size() == b.colors.size() && a.triangles == b.triangles,
        "State mesh shape/indices differ");
    for (std::size_t i = 0; i < a.vertices.size(); ++i)
        Equal(a.vertices[i], b.vertices[i]);
    for (std::size_t i = 0; i < a.normals.size(); ++i)
        Equal(a.normals[i], b.normals[i]);
    for (std::size_t i = 0; i < a.colors.size(); ++i)
        Equal(a.colors[i], b.colors[i]);
}

#undef SAME_ARRAY

template <class Block>
void Equal(const std::vector<BlockUpdate<Block>>& a, const std::vector<BlockUpdate<Block>>& b)
{
    Require(a.size() == b.size(), "State layer domain differs");
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        Require(a[i].index == b[i].index && !a[i].removed && !b[i].removed,
            "State keys or resident marker differ");
        Equal(a[i].block, b[i].block);
    }
}

void Equal(const RigidTransform& a, const RigidTransform& b)
{
    Require(Bits(a.rotation, b.rotation), "State rotation differs");
    Equal(a.translation, b.translation);
}

void Equal(const MapState& a, const MapState& b)
{
    Require(a.voxel_size_m == b.voxel_size_m && a.kind == b.kind &&
            a.distance_mode == b.distance_mode && a.history_time_ms == b.history_time_ms &&
            a.last_view_blocks == b.last_view_blocks &&
            a.history_full_update == b.history_full_update &&
            a.history_pending == b.history_pending,
        "Map control state differs");
    Require(a.params.tsdf.kernel.truncation_m == b.params.tsdf.kernel.truncation_m &&
            a.params.tsdf.backend == b.params.tsdf.backend &&
            a.params.occupancy.backend == b.params.occupancy.backend &&
            a.params.distance.maximum_distance_m == b.params.distance.maximum_distance_m &&
            a.params.tsdf_decay.factor == b.params.tsdf_decay.factor &&
            a.params.freespace.minimum_free_interval_ms ==
                b.params.freespace.minimum_free_interval_ms,
        "Saved map settings differ");
    Equal(a.tsdf, b.tsdf);
    Equal(a.occupancy, b.occupancy);
    Equal(a.colors, b.colors);
    Equal(a.history, b.history);
    Equal(a.mesh, b.mesh);
    Require(a.distance.has_value() == b.distance.has_value() &&
            a.camera.has_value() == b.camera.has_value() &&
            a.lidar.has_value() == b.lidar.has_value() &&
            a.slice_band.has_value() == b.slice_band.has_value(),
        "Optional owned state differs");
    if (a.distance)
    {
        Require(a.distance->params.maximum_distance_m == b.distance->params.maximum_distance_m &&
                a.distance->params.backend == b.distance->params.backend &&
                a.distance->slice_output_m == b.distance->slice_output_m,
            "Actual distance parameters/output differ");
        Equal(a.distance->volume, b.distance->volume);
        Equal(a.distance->slice, b.distance->slice);
    }
    if (a.slice_band)
    {
        Require(a.slice_band->index() == b.slice_band->index(), "Saved slice band kind differs");
        std::visit(
            [&](const auto& band)
            {
                using Band = std::decay_t<decltype(band)>;
                const auto& other = std::get<Band>(*b.slice_band);
                if constexpr (std::is_same_v<Band, HeightBand>)
                    Require(band.minimum_m == other.minimum_m &&
                            band.maximum_m == other.maximum_m && band.output_m == other.output_m,
                        "Saved height band differs");
                else
                {
                    Require(band.height_above_m == other.height_above_m &&
                            band.thickness_m == other.thickness_m &&
                            band.output_m == other.output_m &&
                            band.ground.Offset() == other.ground.Offset(),
                        "Saved plane band differs");
                    Equal(band.ground.Normal(), other.ground.Normal());
                }
            },
            *a.slice_band);
    }
    if (a.camera)
    {
        Require(Bits(a.camera->depth, b.camera->depth) &&
                a.camera->camera.GetWidth() == b.camera->camera.GetWidth() &&
                a.camera->camera.GetHeight() == b.camera->camera.GetHeight() &&
                a.camera->camera.GetFx() == b.camera->camera.GetFx() &&
                a.camera->camera.GetFy() == b.camera->camera.GetFy() &&
                a.camera->camera.GetCx() == b.camera->camera.GetCx() &&
                a.camera->camera.GetCy() == b.camera->camera.GetCy(),
            "Camera observation differs");
        Equal(a.camera->pose, b.camera->pose);
    }
    if (a.lidar)
    {
        Require(Bits(a.lidar->ranges, b.lidar->ranges) &&
                a.lidar->lidar.GetWidth() == b.lidar->lidar.GetWidth() &&
                a.lidar->lidar.GetHeight() == b.lidar->lidar.GetHeight() &&
                a.lidar->lidar.GetMinimumRange() == b.lidar->lidar.GetMinimumRange() &&
                a.lidar->lidar.GetVerticalFov() == b.lidar->lidar.GetVerticalFov() &&
                a.lidar->lidar.LinearMaxDifferenceVox() == b.lidar->lidar.LinearMaxDifferenceVox(),
            "LiDAR observation differs");
        Equal(a.lidar->pose, b.lidar->pose);
    }
}

template <class Action> void Fails(Action action)
{
    try
    {
        action();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("Invalid state was accepted");
}

MapSession Scene(MapKind kind, bool slice = false, Backend backend = Backend::kScalar)
{
    MapSession map(0.1F, kind);
    auto p = map.GetParams();
    p.tsdf.backend = p.occupancy.backend = p.distance.backend = backend;
    p.tsdf_decay.factor = 0.6F;
    p.tsdf_decay.erase_decayed_blocks = false;
    p.occupancy_decay.erase_decayed_blocks = false;
    map.SetParams(p);
    if (kind == MapKind::kNone)
        return map;
    PinholeCamera camera(20, 16, 18, 18, 10, 8);
    Lidar lidar(20, 8, 0.1F, 1);
    std::vector<float> depth(320, 1.35F), ranges(160, 1.45F);
    depth[0] = std::numeric_limits<float>::quiet_NaN();
    ranges[0] = 0;
    std::vector<Rgb8> rgb(320, Rgb8{23, 71, 149});
    map.IntegrateCamera(
        {depth.data(), depth.size(), 20, 16}, camera, {}, {rgb.data(), rgb.size(), 20, 16});
    map.IntegrateLidar({ranges.data(), ranges.size(), 20, 8}, lidar, {});
    if (kind != MapKind::kOccupancy)
        map.IntegrateColor(
            {rgb.data(), rgb.size(), 20, 16}, {depth.data(), depth.size(), 20, 16}, camera, {});
    if (kind == MapKind::kTsdfWithHistory)
    {
        map.UpdateFreespace(100);
        map.UpdateFreespace(1500, true);
    }
    auto actual = map.GetDistanceField().GetParams();
    actual.maximum_distance_m = 0.75F;
    map.GetDistanceField().SetParams(actual);
    if (slice)
    {
        map.UpdateSlice(HeightBand{-1, 2, 0.5F}, true);
        map.UpdateSlice(PlaneBand{Plane({0.1F, 0, 1}, 0), 0.2F, 1.5F, 1.5F}, true);
    }
    else
        map.UpdateDistance(true);
    if (kind != MapKind::kOccupancy)
    {
        map.UpdateMesh(true);
        auto& extra = map.GetTsdf().Allocate({10, 10, 10});
        extra.distance_m[1] = std::numeric_limits<float>::quiet_NaN();
        map.MarkChanged({{10, 10, 10}});
    }
    return map;
}

void Roundtrip()
{
    for (auto kind :
        {MapKind::kNone, MapKind::kTsdf, MapKind::kOccupancy, MapKind::kTsdfWithHistory})
        for (auto backend : {Backend::kScalar, Backend::kAuto})
            for (bool slice : {false, true})
            {
                if (kind == MapKind::kNone && (backend != Backend::kScalar || slice))
                    continue;
                auto source = Scene(kind, slice, backend);
                const auto state = source.Snapshot();
                source.Clear();
                MapSession restored(0.1F, kind, 2);
                const auto old = restored.GetPendingUpdates(16);
                restored.Restore(state);
                Equal(restored.Snapshot(), state);
                Require(restored.GetPendingCapacity() == 2,
                    "Restore must preserve destination pending capacity");
                Fails([&] { restored.Acknowledge(old); });
                Require(restored.GetPendingUpdates(16).FullUpdate(),
                    "Restored observer requires complete replacement");
                if (kind != MapKind::kNone)
                    Require(state.camera && state.lidar && state.distance &&
                            !state.last_view_blocks.empty(),
                        "Nonempty scene must capture both observations and derived state");
                if (kind == MapKind::kTsdfWithHistory)
                    Require(restored.GetHistoryTime() == 1500 && !state.history.empty(),
                        "History clock and payload must both survive");
            }
}

void Failures()
{
    auto source = Scene(MapKind::kTsdfWithHistory);
    const auto state = source.Snapshot();
    auto target = Scene(MapKind::kTsdfWithHistory, true);
    const auto original = target.Snapshot();
    const auto old = target.GetPendingUpdates(16);
    for (int issue = 0; issue < 12; ++issue)
    {
        auto invalid = state;
        if (issue == 0)
            invalid.voxel_size_m = 0.2F;
        if (issue == 1)
            invalid.kind = MapKind::kOccupancy;
        if (issue == 2)
            invalid.history_time_ms = -1;
        if (issue == 3)
            invalid.tsdf.push_back(invalid.tsdf.front());
        if (issue == 4)
            invalid.tsdf.front().removed = true;
        if (issue == 5)
        {
            invalid.mesh.front().block.vertices = {{0, 0, 0}};
            invalid.mesh.front().block.triangles = {0, 1, 0};
        }
        if (issue == 6)
            invalid.camera->depth.pop_back();
        if (issue == 7)
            invalid.camera->pose.translation.x = std::numeric_limits<float>::quiet_NaN();
        if (issue == 8)
            invalid.distance->params.maximum_distance_m = 0;
        if (issue == 9)
            invalid.distance->volume.push_back(invalid.distance->volume.front());
        if (issue == 10)
            invalid.occupancy.push_back({{0, 0, 0}, {}, false});
        if (issue == 11)
        {
            invalid.distance_mode = DistanceMode::kSlice;
            invalid.slice_band = HeightBand{2, 1, 0};
        }
        bool rejected = false;
        try
        {
            target.Restore(invalid);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        if (!rejected)
            throw std::runtime_error("Invalid state accepted at case " + std::to_string(issue));
        Equal(target.Snapshot(), original);
        const auto still = target.GetPendingUpdates(16);
        Require(still.Revision() == old.Revision() && still.FullUpdate() == old.FullUpdate(),
            "Failed restore must preserve old consumer state");
    }
    target.Acknowledge(old);
    FreespaceUpdater clock;
    clock.RestoreClock(123);
    Fails([&] { clock.RestoreClock(-1); });
    Require(clock.GetLastUpdateTime() == 123, "Failed clock restore must preserve the prior clock");
}

void Resume()
{
    auto original = Scene(MapKind::kTsdfWithHistory);
    const auto state = original.Snapshot();
    MapSession restored(0.1F, MapKind::kTsdfWithHistory);
    restored.Restore(state);
    for (auto sensor : {ObservationSource::kCamera, ObservationSource::kLidar})
    {
        original.DecayExcludingLastView(sensor);
        restored.DecayExcludingLastView(sensor);
        Equal(original.Snapshot(), restored.Snapshot());
    }
    original.UpdateFreespace(2000, true);
    restored.UpdateFreespace(2000, true);
    Equal(original.Snapshot(), restored.Snapshot());
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    std::vector<float> depth(320, 1.25F);
    original.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {});
    restored.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {});
    Equal(original.Snapshot(), restored.Snapshot());
}

void Multi()
{
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    std::vector<float> depth(320, 1.6F);
    for (auto mode : {MappingMode::kStaticTsdf, MappingMode::kStaticOccupancy,
            MappingMode::kDynamic, MappingMode::kHumanTsdf, MappingMode::kHumanOccupancy})
    {
        MultiMapSession original(0.1F, mode);
        MultiMapParams p;
        p.clean_small_components = false;
        p.minimum_mask_area = 8;
        original.SetParams(p);
        original.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {}, 100);
        original.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {}, 1500);
        original.UpdateDistance();
        original.UpdateMesh();
        const auto state = original.Snapshot();
        MultiMapSession restored(0.1F, mode);
        const auto old = restored.GetBackground().GetPendingUpdates(16);
        restored.Restore(state);
        Equal(restored.GetBackground().Snapshot(), state.background);
        Equal(restored.GetForeground().Snapshot(), state.foreground);
        Require(restored.GetLastFrame().background.updated_blocks.empty() &&
                restored.GetLastCleanedMask().empty() &&
                restored.GetParams().minimum_mask_area == 8,
            "Restore resets debug outputs and preserves route configuration");
        Fails([&] { restored.GetBackground().Acknowledge(old); });
        std::fill(depth.begin(), depth.end(), 1.1F);
        original.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {}, 2000);
        restored.IntegrateCamera({depth.data(), depth.size(), 20, 16}, camera, {}, 2000);
        Equal(original.GetBackground().Snapshot(), restored.GetBackground().Snapshot());
        Equal(original.GetForeground().Snapshot(), restored.GetForeground().Snapshot());
        if (mode == MappingMode::kDynamic)
            Require(!restored.GetLastDynamics().points.empty() &&
                    restored.GetLastDynamics().mask == original.GetLastDynamics().mask,
                "Restored dynamic history must affect the actual next frame");
        auto invalid = state;
        invalid.foreground.voxel_size_m = 0.2F;
        const auto before = restored.Snapshot();
        Fails([&] { restored.Restore(invalid); });
        Equal(restored.GetBackground().Snapshot(), before.background);
        Equal(restored.GetForeground().Snapshot(), before.foreground);
        std::fill(depth.begin(), depth.end(), 1.6F);
    }
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Choose map-state group");
        const std::string group = argv[1];
        if (group == "roundtrip")
            Roundtrip();
        else if (group == "failures")
            Failures();
        else if (group == "resume")
            Resume();
        else if (group == "multi")
            Multi();
        else
            throw std::invalid_argument("Unknown map-state group");
        std::cout << "PASS map state " << group << " checks=" << checks << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
