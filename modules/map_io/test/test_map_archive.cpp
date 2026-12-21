// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_map_archive.cpp
 * @brief Verify versioned map encoding, malformed input handling and state recovery.
 */

#include "spacemit_mapping/map_io/archive.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace
{
using spacemit_mapping::Backend;
using spacemit_mapping::CameraObservation;
using spacemit_mapping::DecodeLimits;
using spacemit_mapping::DecodeMap;
using spacemit_mapping::DistanceMode;
using spacemit_mapping::EncodeMap;
using spacemit_mapping::Lidar;
using spacemit_mapping::LidarObservation;
using spacemit_mapping::MakeMap;
using spacemit_mapping::MakeMaps;
using spacemit_mapping::MapKind;
using spacemit_mapping::MappingMode;
using spacemit_mapping::MapSession;
using spacemit_mapping::MapSessionParams;
using spacemit_mapping::MapState;
using spacemit_mapping::MeshBlock;
using spacemit_mapping::MultiMapParams;
using spacemit_mapping::MultiMapSession;
using spacemit_mapping::MultiMapState;
using spacemit_mapping::ObservationSource;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Plane;
using spacemit_mapping::PlaneBand;
using spacemit_mapping::ReadMapFile;
using spacemit_mapping::UnknownSpace;
using spacemit_mapping::Weighting;
using spacemit_mapping::WriteMapFile;

void Require(bool pass, const char* message)
{
    if (!pass)
        throw std::runtime_error(message);
}

template <class Action> void Rejects(Action action)
{
    try
    {
        action();
    }
    catch (const std::exception&)
    {
        return;
    }
    throw std::runtime_error("Malformed input was accepted");
}

template <class T> bool Same(const T& a, const T& b)
{
    return std::memcmp(&a, &b, sizeof(T)) == 0;
}

template <class T> bool Same(const std::vector<T>& a, const std::vector<T>& b)
{
    return a.size() == b.size() &&
        (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

void EqualParams(const MapSessionParams& a, const MapSessionParams& b)
{
#define CHECK_P(field) Require(a.field == b.field, "Parameter roundtrip failed: " #field)
    CHECK_P(tsdf.kernel.truncation_m);
    CHECK_P(tsdf.kernel.maximum_weight);
    CHECK_P(tsdf.kernel.weighting);
    CHECK_P(tsdf.kernel.reset_discrepancy_m);
    CHECK_P(tsdf.kernel.reset_minimum_weight);
    CHECK_P(tsdf.kernel.invalid_depth_weight_factor);
    CHECK_P(tsdf.maximum_distance_m);
    CHECK_P(tsdf.ray_subsampling);
    CHECK_P(tsdf.cull_blocks);
    CHECK_P(tsdf.backend);
    CHECK_P(occupancy.kernel.free_probability);
    CHECK_P(occupancy.kernel.occupied_probability);
    CHECK_P(occupancy.kernel.unobserved_probability);
    CHECK_P(occupancy.kernel.surface_half_width_m);
    CHECK_P(occupancy.maximum_distance_m);
    CHECK_P(occupancy.truncation_vox);
    CHECK_P(occupancy.ray_subsampling);
    CHECK_P(occupancy.backend);
    CHECK_P(appearance.truncation_vox);
    CHECK_P(appearance.maximum_distance_m);
    CHECK_P(appearance.maximum_weight);
    CHECK_P(appearance.measurement_weight);
    CHECK_P(appearance.ray_subsampling);
    CHECK_P(appearance.trace.ray_subsampling);
    CHECK_P(appearance.trace.maximum_steps);
    CHECK_P(appearance.trace.maximum_distance_m);
    CHECK_P(appearance.trace.surface_epsilon_vox);
    CHECK_P(freespace.occupancy_distance_m);
    CHECK_P(freespace.maximum_unobserved_interval_ms);
    CHECK_P(freespace.minimum_free_interval_ms);
    CHECK_P(freespace.minimum_occupied_reset_ms);
    CHECK_P(freespace.check_neighborhood);
    CHECK_P(freespace.initialize_free);
    CHECK_P(distance.maximum_distance_m);
    CHECK_P(distance.minimum_tsdf_weight);
    CHECK_P(distance.maximum_site_distance_vox);
    CHECK_P(distance.truncation_vox);
    CHECK_P(distance.occupied_probability);
    CHECK_P(distance.negative_band_sites);
    CHECK_P(distance.unknown);
    CHECK_P(distance.backend);
    CHECK_P(mesh.minimum_weight);
    CHECK_P(mesh.weld);
    CHECK_P(tsdf_decay.factor);
    CHECK_P(tsdf_decay.minimum_weight);
    CHECK_P(tsdf_decay.set_free_distance);
    CHECK_P(tsdf_decay.free_distance_vox);
    CHECK_P(tsdf_decay.erase_decayed_blocks);
    CHECK_P(tsdf_decay.backend);
    CHECK_P(occupancy_decay.kernel.free_probability);
    CHECK_P(occupancy_decay.kernel.occupied_probability);
    CHECK_P(occupancy_decay.kernel.target_probability);
    CHECK_P(occupancy_decay.erase_decayed_blocks);
    CHECK_P(occupancy_decay.backend);
    CHECK_P(slice.minimum_m);
    CHECK_P(slice.maximum_m);
    CHECK_P(slice.output_m);
    CHECK_P(slice_above_plane_m);
    CHECK_P(slice_thickness_m);
#undef CHECK_P
}

MapState Populated()
{
    MapSession map(0.125F, MapKind::kTsdfWithHistory, 17);
    auto state = map.Snapshot();
    auto& p = state.params;
    p.tsdf = {
        {0.375F, 9, Weighting::kConstantDropoff, 0.6F, 3, 0.7F}, 8, 3, false, Backend::kScalar};
    p.occupancy = {{0.2F, 0.8F, 0.4F, 0.2F}, 9, 3, 2, Backend::kScalar};
    p.appearance = {3, 8, 6, 0.9F, 3, {3, 80, 8, 0.2F}};
    p.freespace = {0.2F, 123, 456, 789, false, true};
    p.distance = {3, 0.01F, 2, 3, 0.6F, true, UnknownSpace::kFree, Backend::kScalar};
    p.mesh = {0.02F, false};
    p.tsdf_decay = {0.8F, 0.02F, true, 3, false, Backend::kScalar};
    p.occupancy_decay = {{0.6F, 0.3F, 0.4F}, false, Backend::kScalar};
    p.slice = {-1, 2, 0.75F};
    p.slice_above_plane_m = 0.3F;
    p.slice_thickness_m = 0.4F;
    state.distance_mode = DistanceMode::kSlice;
    state.history_time_ms = 1234567890123LL;
    state.history_full_update = false;
    state.history_pending = {{-2, 3, -4}};
    state.last_view_blocks = {{-2, 3, -4}, {7, 8, 9}};
    state.slice_band = PlaneBand{Plane({0.1F, 0, 1}, 0.2F), 0.2F, 0.4F, 0.75F};
    state.tsdf.push_back({{-2, 3, -4}, {}, false});
    state.colors.push_back({{-2, 3, -4}, {}, false});
    state.history.push_back({{-2, 3, -4}, {}, false});
    state.distance->params = p.distance;
    state.distance->slice_output_m = 0.75F;
    state.distance->volume.push_back({{-2, 3, -4}, {}, false});
    state.distance->slice.push_back({{-2, 3, 0}, {}, false});
    for (int i = 0; i < 512; ++i)
    {
        auto& t = state.tsdf[0].block;
        t.distance_m[i] = (i - 255) * 0.125F;
        t.weight[i] = i * 0.5F;
        t.red[i] = i % 256;
        t.green[i] = 255 - i % 256;
        t.blue[i] = (i * 7) % 256;
        t.color_weight[i] = i * 0.25F;
        auto& c = state.colors[0].block.voxels[i];
        c = {{std::uint8_t(i), 71, 93}, i * 0.125F};
        auto& h = state.history[0].block;
        h.last_occupied_timestamp_ms[i] = std::numeric_limits<std::int64_t>::min() + i;
        h.consecutive_occupancy_duration_ms[i] = std::numeric_limits<std::int64_t>::max() - i;
        h.high_confidence[i] = i % 256;
        auto& d = state.distance->volume[0].block;
        d.squared_distance_vox[i] = i * 0.25F;
        d.parent_x[i] = -i;
        d.parent_y[i] = i;
        d.parent_z[i] = -32768 + i;
        d.observed[i] = i % 256;
        d.inside[i] = i % 3;
        d.site[i] = i % 2;
    }
    const std::uint32_t payload_nan = 0x7fc12345U;
    std::memcpy(&state.tsdf[0].block.distance_m[0], &payload_nan, 4);
    state.tsdf[0].block.weight[1] = -0.0F;
    state.distance->slice[0].block = state.distance->volume[0].block;
    MeshBlock mesh;
    mesh.vertices = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
    mesh.normals = {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}};
    mesh.colors = {{1, 2, 3}, {71, 9, 255}, {0, 255, 3}};
    mesh.triangles = {0, 1, 2};
    state.mesh.push_back({{-2, 3, -4}, mesh, false});
    Lidar lidar(4, 2, 0.2F, 0.3F, 0.4F);
    lidar.SetLinearMaxDifferenceVox(1.25F);
    lidar.SetNearestMaxOffRayVox(0.75F);
    state.camera = CameraObservation{{1, 2, 3, 4}, PinholeCamera(2, 2, 3, 4, 0.5F, 0.75F), {}};
    state.lidar = LidarObservation{{1, 2, 3, 4, 5, 6, 7, 8}, lidar, {}};
    return state;
}

void Roundtrip()
{
    // Independent Python struct.pack fixture pins the complete empty version-1 layout.
    constexpr char kGolden[] = "524d41504441544101000000010000001e010000000000003a9e649a14a594ea"
                                "0000003e001100000000000000cdcc4c3e0000a04002000080bf000000400000"
                                "80bf0000e0400400000001009a99993e3333333f0000003fcdcccc3d0000e040"
                                "000080400400000000000080400000e0400000a040cdcc4c3f04000000040000"
                                "00640000000000e040cdcccc3d9a99193ec800000000000000e8030000000000"
                                "00d00700000000000001000000004017b7d1380000803f000080400000003f00"
                                "000017b7d138013333733f6f12833a00000080400100cdcc0c3fcdcccc3e0000"
                                "003f0100000000000000803f0000803f00000000cdcccc3d0000000000000000"
                                "0000000000000000000000000000000000000000000000000000000000000000"
                                "000000000000000000000000000000000000000000000000000000000000";
    std::vector<std::uint8_t> fixture;
    for (std::size_t i = 0; i < sizeof(kGolden) - 1; i += 2)
        fixture.push_back(
            static_cast<std::uint8_t>(std::stoul(std::string(kGolden + i, 2), nullptr, 16)));
    MapState empty;
    empty.voxel_size_m = 0.125F;
    empty.kind = MapKind::kNone;
    empty.pending_capacity = 17;
    Require(EncodeMap(empty) == fixture, "Independent version-1 wire fixture differs");
    Require(std::get<MapState>(DecodeMap(fixture)).kind == MapKind::kNone,
        "Independent fixture did not decode");
    const auto state = Populated();
    const auto bytes = EncodeMap(state);
    const auto restored = std::get<MapState>(DecodeMap(bytes));
    EqualParams(state.params, restored.params);
    Require(restored.voxel_size_m == 0.125F && restored.pending_capacity == 17 &&
            restored.history_time_ms == state.history_time_ms &&
            restored.history_pending == state.history_pending &&
            restored.last_view_blocks == state.last_view_blocks,
        "Map metadata lost");
    const auto& a = state.tsdf[0].block;
    const auto& b = restored.tsdf[0].block;
    Require(Same(a.distance_m, b.distance_m) && Same(a.weight, b.weight) && a.red == b.red &&
            a.green == b.green && a.blue == b.blue && Same(a.color_weight, b.color_weight),
        "TSDF bits lost");
    for (int i = 0; i < 512; ++i)
    {
        const auto& x = state.colors[0].block.voxels[i];
        const auto& y = restored.colors[0].block.voxels[i];
        Require(x.color == y.color && Same(x.weight, y.weight), "Color field lost");
    }
    const auto& h = state.history[0].block;
    const auto& j = restored.history[0].block;
    Require(h.last_occupied_timestamp_ms == j.last_occupied_timestamp_ms &&
            h.consecutive_occupancy_duration_ms == j.consecutive_occupancy_duration_ms &&
            h.high_confidence == j.high_confidence,
        "History fields lost");
    const auto& d = state.distance->volume[0].block;
    const auto& e = restored.distance->volume[0].block;
    Require(Same(d.squared_distance_vox, e.squared_distance_vox) && d.parent_x == e.parent_x &&
            d.parent_y == e.parent_y && d.parent_z == e.parent_z && d.observed == e.observed &&
            d.inside == e.inside && d.site == e.site,
        "Distance fields lost");
    Require(Same(d.squared_distance_vox, restored.distance->slice[0].block.squared_distance_vox) &&
            restored.distance->slice_output_m == 0.75F,
        "Slice state lost");
    const auto& m = restored.mesh[0].block;
    Require(Same(m.vertices, state.mesh[0].block.vertices) &&
            Same(m.normals, state.mesh[0].block.normals) &&
            m.colors == state.mesh[0].block.colors && m.triangles == state.mesh[0].block.triangles,
        "Mesh data lost");
    Require(restored.camera->depth == state.camera->depth && restored.camera->camera.GetFy() == 4 &&
            restored.lidar->ranges == state.lidar->ranges &&
            restored.lidar->lidar.AngleBelowZero() == state.lidar->lidar.AngleBelowZero() &&
            restored.lidar->lidar.NearestMaxOffRayVox() == 0.75F,
        "Observation calibration lost");
    Require(Same(std::get<PlaneBand>(*state.slice_band).ground.Normal(),
                std::get<PlaneBand>(*restored.slice_band).ground.Normal()),
        "Plane coefficients renormalized");
    Require(EncodeMap(restored) == bytes, "Stable wire representation changed after decoding");
    auto map = MakeMap(restored);
    Require(map.GetHistoryTime() == state.history_time_ms && map.GetPendingCapacity() == 17,
        "Restored actual map differs");
    MapSession occupancy(0.125F, MapKind::kOccupancy);
    occupancy.GetOccupancy().Allocate({-3, 1, 2}).log_odds[511] = -0.25F;
    const auto occupied = std::get<MapState>(DecodeMap(EncodeMap(occupancy.Snapshot())));
    Require(occupied.occupancy[0].block.log_odds[511] == -0.25F, "Occupancy source lost");
    auto explicit_rvv = occupancy.Snapshot();
    explicit_rvv.params.tsdf.backend = Backend::kRvv;
    Require(
        std::get<MapState>(DecodeMap(EncodeMap(explicit_rvv))).params.tsdf.backend == Backend::kRvv,
        "Decoding must not execute saved backend");
    Rejects([] { Plane::FromNormalized({2, 0, 0}, 0); });
}

void Resign(std::vector<std::uint8_t>& bytes)
{
    // Independent byte mutation helper; this enables parser tests past checksum validation.
    std::uint64_t h = 14695981039346656037ULL;
    for (std::size_t i = 0; i < bytes.size(); ++i)
        if (i < 24 || i >= 32)
            h = (h ^ bytes[i]) * 1099511628211ULL;
    for (int i = 0; i < 8; ++i)
        bytes[24 + i] = std::uint8_t(h >> (8 * i));
}

void Corruption()
{
    const auto original = EncodeMap(Populated());
    for (auto size :
        {std::size_t(0), std::size_t(7), std::size_t(31), std::size_t(32), original.size() - 1})
        Rejects([&] { DecodeMap({original.begin(), original.begin() + size}); });
    for (auto offset : {std::size_t(0), std::size_t(8), std::size_t(12), std::size_t(13),
            std::size_t(16), std::size_t(24), original.size() - 1})
    {
        auto bad = original;
        bad[offset] ^= 0x80;
        Rejects([&] { DecodeMap(bad); });
    }
    auto bad = original;
    bad.push_back(0);
    Rejects([&] { DecodeMap(bad); });
    bad = original;
    bad[36] = 255;
    Resign(bad);
    Rejects([&] { DecodeMap(bad); });  // MapKind after float resolution.
    bad = original;
    bad[74] = 2;
    Resign(bad);
    Rejects([&] { DecodeMap(bad); });  // Bool within fixed TSDF parameters.
    bad = original;
    std::fill(bad.begin() + 258, bad.begin() + 266, 0xff);
    Resign(bad);
    Rejects([&] { DecodeMap(bad); });  // Partial-domain count before allocation.
    bad = original;
    bad.push_back(0);
    auto length = std::uint64_t(bad.size() - 32);
    for (int i = 0; i < 8; ++i)
        bad[16 + i] = std::uint8_t(length >> (8 * i));
    Resign(bad);
    Rejects([&] { DecodeMap(bad); });  // Valid checksum/length, extra payload.
    bad = original;
    std::fill(bad.begin() + 37, bad.begin() + 45, 0xff);
    Resign(bad);
    // Capacity is a nonallocating u64 and is structurally representable on this target.
    Require(std::get<MapState>(DecodeMap(bad)).pending_capacity ==
            std::numeric_limits<std::size_t>::max(),
        "64-bit capacity must remain exact");
    DecodeLimits limits;
    limits.maximum_file_bytes = original.size() - 1;
    Rejects([&] { DecodeMap(original, limits); });
    limits = {};
    limits.maximum_blocks = 1;
    Rejects([&] { DecodeMap(original, limits); });
    limits = {};
    limits.maximum_vector_elements = 2;
    Rejects([&] { DecodeMap(original, limits); });
    limits = {};
    limits.maximum_decoded_bytes = 64;
    Rejects([&] { DecodeMap(original, limits); });
}

void Files()
{
    const auto dir = std::filesystem::temp_directory_path() /
        ("spacemit_mapping-archive-" + std::to_string(::getpid()));
    Require(std::filesystem::create_directory(dir), "Unique test directory required");
    try
    {
        const auto path = dir / "map.rmap";
        auto state = Populated();
        WriteMapFile(path, state);
        Require(EncodeMap(std::get<MapState>(ReadMapFile(path))) == EncodeMap(state),
            "File state differs");
        const auto old = std::filesystem::file_size(path);
        state.kind = static_cast<MapKind>(255);
        Rejects([&] { WriteMapFile(path, state); });
        Require(std::filesystem::file_size(path) == old &&
                std::get<MapState>(ReadMapFile(path)).kind == MapKind::kTsdfWithHistory,
            "Failed encode overwrote existing map");
        Rejects([&] { WriteMapFile(dir, Populated()); });
        Require(std::distance(std::filesystem::directory_iterator(dir),
                    std::filesystem::directory_iterator{}) == 1,
            "Failed rename leaked temporary file");
        Rejects([&] { ReadMapFile(dir / "missing"); });
        {
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            out << "bad";
        }
        Rejects([&] { ReadMapFile(path); });
        std::filesystem::remove_all(dir);
    }
    catch (...)
    {
        std::filesystem::remove_all(dir);
        throw;
    }
}

void Resume()
{
    const PinholeCamera camera(12, 8, 10, 10, 6, 4);
    std::vector<float> depth(96, 1.6F);
    for (auto mode : {MappingMode::kStaticTsdf, MappingMode::kStaticOccupancy,
            MappingMode::kDynamic, MappingMode::kHumanTsdf, MappingMode::kHumanOccupancy})
    {
        MultiMapSession original(0.1F, mode);
        MultiMapParams route;
        route.clean_small_components = false;
        route.minimum_mask_area = 1;
        route.box_proximity_m = 0.3F;
        original.SetParams(route);
        original.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {}, 100);
        original.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {}, 1500);
        original.UpdateDistance();
        original.UpdateMesh();
        const auto state = original.Snapshot();
        const auto decoded = std::get<MultiMapState>(DecodeMap(EncodeMap(state)));
        auto loaded = MakeMaps(decoded);
        Require(loaded.GetParams().box_proximity_m == 0.3F &&
                !loaded.GetParams().clean_small_components &&
                loaded.GetParams().minimum_mask_area == 1,
            "Multi-map routing parameters lost");
        auto malformed = decoded;
        malformed.foreground.voxel_size_m = 0.2F;
        const auto before = EncodeMap(loaded.Snapshot());
        Rejects([&] { loaded.Restore(malformed); });
        Require(EncodeMap(loaded.Snapshot()) == before, "Failed loaded state changed target");
        std::fill(depth.begin(), depth.end(), 1.1F);
        original.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {}, 2000);
        loaded.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {}, 2000);
        Require(EncodeMap(original.Snapshot()) == EncodeMap(loaded.Snapshot()),
            "Decoded map next-frame state differs");
        if (mode == MappingMode::kDynamic)
            Require(!loaded.GetLastDynamics().points.empty(),
                "Actual resumed dynamic foreground required");
        original.GetBackground().DecayExcludingLastView(ObservationSource::kCamera);
        loaded.GetBackground().DecayExcludingLastView(ObservationSource::kCamera);
        Require(EncodeMap(original.Snapshot()) == EncodeMap(loaded.Snapshot()),
            "Decoded map cached-view decay differs");
        std::fill(depth.begin(), depth.end(), 1.6F);
    }
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Choose archive test group");
        const std::string group = argv[1];
        if (group == "roundtrip")
            Roundtrip();
        else if (group == "corruption")
            Corruption();
        else if (group == "files")
            Files();
        else if (group == "resume")
            Resume();
        else
            throw std::invalid_argument("Unknown archive test group");
        std::cout << "PASS map archive " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
