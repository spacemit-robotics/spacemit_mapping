// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_mapping_cleanup.cpp
 * @brief Verify bounded map cleanup and removed block propagation.
 */

#include "spacemit_mapping/mapping/session.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::AxisAlignedBox;
using spacemit_mapping::Backend;
using spacemit_mapping::BoundingShape;
using spacemit_mapping::CameraMapView;
using spacemit_mapping::DecayLayer;
using spacemit_mapping::DecayResult;
using spacemit_mapping::DistanceField;
using spacemit_mapping::HeightBand;
using spacemit_mapping::Index3D;
using spacemit_mapping::Lidar;
using spacemit_mapping::LidarMapView;
using spacemit_mapping::LinearIndex;
using spacemit_mapping::MapKind;
using spacemit_mapping::MapSession;
using spacemit_mapping::ObservationSource;
using spacemit_mapping::OccupancyLayer;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Plane;
using spacemit_mapping::PlaneBand;
using spacemit_mapping::TsdfLayer;

void Require(bool pass, const char* message)
{
    if (!pass)
        throw std::runtime_error(message);
}

void Near(float actual, float expected)
{
    Require(std::isfinite(actual) && std::abs(actual - expected) <= 2e-6F,
        "Cleanup numeric field differs");
}

template <class Error = std::invalid_argument, class Action> void Fails(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected cleanup failure");
}

void Compare(const TsdfLayer& actual, const TsdfLayer& expected)
{
    Require(actual.Size() == expected.Size(), "TSDF decay domain differs");
    for (const auto& entry : expected.GetBlocks())
    {
        const auto* b = actual.Find(entry.first);
        Require(b, "TSDF decay block missing");
        for (int i = 0; i < 512; ++i)
        {
            Near(b->distance_m[i], entry.second.distance_m[i]);
            Near(b->weight[i], entry.second.weight[i]);
        }
        Require(b->red == entry.second.red && b->green == entry.second.green &&
                b->blue == entry.second.blue && b->color_weight == entry.second.color_weight,
            "Decay changed embedded appearance");
    }
}

void Compare(const OccupancyLayer& actual, const OccupancyLayer& expected)
{
    Require(actual.Size() == expected.Size(), "Occupancy decay domain differs");
    for (const auto& entry : expected.GetBlocks())
    {
        const auto* b = actual.Find(entry.first);
        Require(b, "Occupancy decay block missing");
        for (int i = 0; i < 512; ++i)
            Near(b->log_odds[i], entry.second.log_odds[i]);
    }
}

void Compare(const DecayResult& a, const DecayResult& b)
{
    Require(a.candidate_blocks == b.candidate_blocks && a.updated_blocks == b.updated_blocks &&
            a.removed_blocks == b.removed_blocks,
        "Session decay result ordering differs");
}

void Geometry()
{
    MapSession map(0.125F);
    auto& b = map.GetTsdf().Allocate({0, 0, 0});
    b.distance_m.fill(0.33F);
    b.red.fill(83);
    b.color_weight.fill(3);
    b.weight[0] = 0.001F;
    b.weight[1] = std::numeric_limits<float>::quiet_NaN();
    b.weight[2] = -1;
    auto& color = map.GetColors().Allocate({0, 0, 0});
    color.voxels[0] = {{17, 31, 43}, 2};
    const auto marked = map.MarkUnobservedFree({{0.5F, 0.5F, 0.5F}, 0.5F});
    Require(marked == std::vector<Index3D>{{0, 0, 0}},
        "Strict sphere contact must not allocate tangent positive blocks");
    Near(b.weight[0], 0.001F);
    Require(std::isnan(b.weight[1]), "NaN weight remains unmodified");
    Near(b.weight[2], 0.1F);
    Near(b.distance_m[2], 0.5F);
    Near(b.weight[511], 0.1F);
    Require(b.red[511] == 83 && b.color_weight[511] == 3 && color.voxels[0].color.red == 17,
        "Mark-free preserves appearance");
    for (int x : {-2, -1, 1, 2})
        map.GetTsdf().Allocate({x, 0, 0}).weight.fill(1);
    const auto touched =
        map.ClearInsideShapes({BoundingShape(AxisAlignedBox{{0, 0, 0}, {0.125F, 0.125F, 0.125F}})});
    Require(std::set<Index3D>(touched.begin(), touched.end()) ==
            std::set<Index3D>{{-1, 0, 0}, {0, 0, 0}},
        "Closed shape block contact remains notified");
    Near(b.weight[0], 0);
    Near(b.distance_m[0], 0);
    Near(b.weight[2], 0.1F);
    Require(b.red[0] == 83 && b.color_weight[0] == 3, "Shape clear preserves appearance");
    const auto removed = map.EraseOutsideSphere({{0.5F, 0.5F, 0.5F}, 0.5F});
    Require(removed == std::vector<Index3D>{{-2, 0, 0}, {2, 0, 0}} && map.GetTsdf().Size() == 3,
        "Sphere cleanup uses exterior AABB distance and retains contact");
    const auto size = map.GetTsdf().Size();
    Fails([&] { map.EraseOutsideSphere({{std::numeric_limits<float>::quiet_NaN(), 0, 0}, 1}); });
    Fails([&] { map.MarkUnobservedFree({{}, std::numeric_limits<float>::infinity()}); });
    Fails<std::out_of_range>(
        [&] { map.MarkUnobservedFree({{std::numeric_limits<float>::max(), 0, 0}, 1}); });
    Require(
        map.GetTsdf().Size() == size, "Invalid sphere preflight must precede allocation/deletion");
    Require(map.EraseBlocks({}).empty() && map.ClearInsideShapes({}).empty(),
        "Empty cleanup inputs do not expand to full domain");
    MapSession occupied(0.1F, MapKind::kOccupancy);
    Fails<std::logic_error>([&] { occupied.MarkUnobservedFree({{}, 1}); });
    Fails<std::logic_error>([&] { occupied.ClearInsideShapes({}); });
}

void Decay()
{
    for (bool occupancy : {false, true})
        for (auto backend : {Backend::kScalar, Backend::kAuto})
            for (auto source : {ObservationSource::kCamera, ObservationSource::kLidar})
            {
                MapSession map(0.1F, occupancy ? MapKind::kOccupancy : MapKind::kTsdf);
                auto p = map.GetParams();
                p.tsdf.backend = p.occupancy.backend = backend;
                p.tsdf_decay.backend = p.occupancy_decay.backend = backend;
                p.tsdf_decay.factor = 0.5F;
                p.tsdf_decay.erase_decayed_blocks = p.occupancy_decay.erase_decayed_blocks = false;
                p.tsdf.maximum_distance_m = occupancy ? 0.8F : 2.1F;
                p.occupancy.maximum_distance_m = occupancy ? 1.6F : 0.8F;
                p.occupancy.truncation_vox = 2;
                map.SetParams(p);
                const PinholeCamera camera(16, 12, 15, 15, 8, 6);
                const Lidar lidar(16, 6, 0.1F, 1);
                std::vector<float> depth(16 * 12, 1.2F), ranges(16 * 6, 1.3F);
                auto camera_frame = [&]
                {
                    std::vector<float> padded(19 * 12);
                    for (int y = 0; y < 12; ++y)
                        std::copy_n(depth.data() + y * 16, 16, padded.data() + y * 19);
                    map.IntegrateCamera({padded.data(), padded.size(), 16, 12, 19}, camera, {});
                };
                auto lidar_frame = [&]
                {
                    std::vector<float> padded(20 * 6);
                    for (int y = 0; y < 6; ++y)
                        std::copy_n(ranges.data() + y * 16, 16, padded.data() + y * 20);
                    map.IntegrateLidar({padded.data(), padded.size(), 16, 6, 20}, lidar, {});
                };
                if (source == ObservationSource::kCamera)
                {
                    camera_frame();
                    lidar_frame();
                }
                else
                {
                    lidar_frame();
                    camera_frame();
                }
                TsdfLayer tsdf(0.1F);
                OccupancyLayer occ(0.1F);
                if (occupancy)
                {
                    occ.GetBlocks() = map.GetOccupancy().GetBlocks();
                    Require(occ.GetIndices() == map.GetOccupancy().GetIndices(),
                        "Raw decay oracle must start with the same container traversal");
                }
                else
                {
                    tsdf.GetBlocks() = map.GetTsdf().GetBlocks();
                    Require(tsdf.GetIndices() == map.GetTsdf().GetIndices(),
                        "Raw decay oracle must start with the same container traversal");
                }
                Require(occupancy ? occ.Size() > 0 : tsdf.Size() > 0,
                    "Cached-view decay needs actual integrated source");
                const float maximum =
                    occupancy ? p.occupancy.maximum_distance_m : p.tsdf.maximum_distance_m;
                const float truncation =
                    occupancy ? p.occupancy.truncation_vox * 0.1F : p.tsdf.kernel.truncation_m;
                const CameraMapView cv{
                    {depth.data(), depth.size(), 16, 12}, camera, {}, maximum, truncation};
                const LidarMapView lv{
                    {ranges.data(), ranges.size(), 16, 6}, lidar, {}, maximum, truncation};
                DecayResult expected;
                if (occupancy)
                    expected = source == ObservationSource::kCamera
                        ? DecayLayer(occ, p.occupancy_decay, {}, cv)
                        : DecayLayer(occ, p.occupancy_decay, {}, lv);
                else
                    expected = source == ObservationSource::kCamera
                        ? DecayLayer(tsdf, p.tsdf_decay, {}, cv)
                        : DecayLayer(tsdf, p.tsdf_decay, {}, lv);
                std::fill(depth.begin(), depth.end(), 0);
                std::fill(ranges.begin(), ranges.end(), 0);
                Compare(map.DecayExcludingLastView(source), expected);
                if (occupancy)
                    Compare(map.GetOccupancy(), occ);
                else
                    Compare(map.GetTsdf(), tsdf);
                if (occupancy)
                    Compare(map.Decay(), DecayLayer(occ, p.occupancy_decay));
                else
                    Compare(map.Decay(), DecayLayer(tsdf, p.tsdf_decay));
                if (occupancy)
                    Compare(map.GetOccupancy(), occ);
                else
                    Compare(map.GetTsdf(), tsdf);
            }
    MapSession no_cache(0.1F);
    no_cache.GetTsdf().Allocate({0, 0, 0}).weight.fill(1);
    TsdfLayer expected(0.1F);
    expected.ApplyUpdates(no_cache.GetTsdf().CopyUpdates(no_cache.GetTsdf().GetIndices()));
    Compare(no_cache.DecayExcludingLastView(ObservationSource::kCamera),
        DecayLayer(expected, no_cache.GetParams().tsdf_decay));
    Compare(no_cache.GetTsdf(), expected);
    Fails([&] { no_cache.DecayExcludingLastView(static_cast<ObservationSource>(99)); });
    MapSession inactive(0.1F, MapKind::kNone);
    Fails<std::logic_error>([&] { inactive.Decay(); });
}

void Dependencies()
{
    MapSession map(0.1F, MapKind::kTsdfWithHistory);
    for (int x = -1; x <= 1; ++x)
    {
        auto& b = map.GetTsdf().Allocate({x, 0, 0});
        b.weight.fill(1);
        b.distance_m.fill(0.4F);
        map.GetColors().Allocate({x, 0, 0});
    }
    map.GetTsdf().Find({0, 0, 0})->distance_m[LinearIndex({0, 4, 4})] = -0.05F;
    map.MarkAll();
    map.UpdateFreespace(100);
    map.UpdateDistance();
    map.UpdateMesh();
    const auto* negative = map.GetMesh().Find({-1, 0, 0});
    Require(negative && !negative->vertices.empty(),
        "Deletion test needs a nonempty negative-owner seam");
    auto first = map.GetPendingUpdates(16), second = map.GetPendingUpdates(17);
    map.Acknowledge(first);
    map.Acknowledge(second);
    const auto older = map.GetPendingUpdates(16);
    const auto* field = &map.GetDistanceField();
    Require(map.EraseBlocks({{0, 0, 0}, {0, 0, 0}}) == std::vector<Index3D>{{0, 0, 0}},
        "Logical erase sorts and removes duplicate keys");
    Require(!map.GetTsdf().Contains({0, 0, 0}) && !map.GetColors().Contains({0, 0, 0}) &&
            !map.GetFreespace().Contains({0, 0, 0}) && !map.GetMesh().Find({0, 0, 0}),
        "Deletion synchronizes owned dependent layers");
    Require(&map.GetDistanceField() == field && map.GetHistoryTime() == 100,
        "Repair preserves field object identity and history clock");
    Require(map.GetMesh().Find({-1, 0, 0})->vertices.empty(),
        "Deletion immediately removes negative-owner stale triangles");
    for (const auto& entry : map.GetDistanceField().GetLayer().GetBlocks())
        for (int i = 0; i < 512; ++i)
        {
            Near(entry.second.squared_distance_vox[i], 400);
            Require(!entry.second.site[i] && entry.second.parent_x[i] == 0 &&
                    entry.second.parent_y[i] == 0 && entry.second.parent_z[i] == 0,
                "Deleted final site must not retain any neighboring parent");
        }
    map.Acknowledge(older);
    Require(map.GetPendingUpdates(16).FullUpdate() && map.GetPendingUpdates(17).FullUpdate(),
        "Old ticket cannot erase deletion replacement for either observer");
    Require(map.UpdateDistance().stats.input_blocks == 0,
        "Successful complete distance repair consumes only its own pending input");
    Require(map.UpdateMesh().processed_blocks == std::vector<Index3D>{{-1, 0, 0}},
        "Deletion schedules local owner closure without global remeshing");

    MapSession slice(0.1F);
    for (int z = 0; z < 3; ++z)
    {
        auto& b = slice.GetTsdf().Allocate({0, 0, z});
        b.weight.fill(1);
        b.distance_m.fill(0.4F);
        b.distance_m[LinearIndex({4, 4, 4})] = -0.05F;
    }
    slice.MarkAll();
    slice.UpdateSlice(HeightBand{0, 2.4F, 0.5F}, true);
    const PlaneBand band{Plane({0.2F, 0, 1}, 0), 0, 1.6F, 1.5F};
    slice.UpdateSlice(band, true);
    Require(slice.GetDistanceField().GetSliceLayer().Contains({0, 0, 0}),
        "Test begins with an old output plane");
    Fails([&] { slice.UpdateSlice(HeightBand{2, 1, 0}); });
    slice.EraseBlocks({{0, 0, 1}});
    Require(!slice.GetDistanceField().GetSliceLayer().Contains({0, 0, 0}),
        "Deletion removes old slice output plane");
    DistanceField fresh(0.1F, slice.GetParams().distance);
    fresh.UpdateSliceAll(slice.GetTsdf(), band);
    Require(slice.GetDistanceField().GetSliceLayer().Size() == fresh.GetSliceLayer().Size(),
        "Plane deletion domain matches latest successful band");
    for (const auto& entry : fresh.GetSliceLayer().GetBlocks())
    {
        const auto* b = slice.GetDistanceField().GetSliceLayer().Find(entry.first);
        Require(b, "Rebuilt plane block missing");
        Require(b->observed == entry.second.observed && b->site == entry.second.site &&
                b->inside == entry.second.inside && b->parent_x == entry.second.parent_x &&
                b->parent_y == entry.second.parent_y && b->parent_z == entry.second.parent_z,
            "Rebuilt plane parent/state differs");
        for (int i = 0; i < 512; ++i)
            Near(b->squared_distance_vox[i], entry.second.squared_distance_vox[i]);
    }

    auto p = map.GetParams();
    p.tsdf_decay.factor = 0.5F;
    p.tsdf_decay.minimum_weight = 0.6F;
    map.SetParams(p);
    const auto removed = map.Decay();
    Require(removed.removed_blocks.size() == 2 && map.GetTsdf().Size() == 0 &&
            map.GetColors().Size() == 0 && map.GetFreespace().Size() == 0 &&
            map.GetMesh().Size() == 0 && map.GetDistanceField().GetLayer().Size() == 0,
        "Decay removal uses the same dependency repair");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Choose cleanup test group");
        const std::string group = argv[1];
        if (group == "geometry")
            Geometry();
        else if (group == "decay")
            Decay();
        else if (group == "dependencies")
            Dependencies();
        else
            throw std::invalid_argument("Unknown cleanup test group");
        std::cout << "PASS map cleanup " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
