// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_multi_session.cpp
 * @brief Verify foreground and background updates for each mapping mode.
 */

#include "spacemit_mapping/mapping/multi_session.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::ColorFusion;
using spacemit_mapping::ColorLayer;
using spacemit_mapping::DetectDynamics;
using spacemit_mapping::DistanceMode;
using spacemit_mapping::ImageBox;
using spacemit_mapping::ImageView;
using spacemit_mapping::Index3D;
using spacemit_mapping::Lidar;
using spacemit_mapping::LocalIndex;
using spacemit_mapping::MapKind;
using spacemit_mapping::MappingMode;
using spacemit_mapping::MeshLayer;
using spacemit_mapping::MultiMapParams;
using spacemit_mapping::MultiMapSession;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Pixel2i;
using spacemit_mapping::Plane;
using spacemit_mapping::Pointcloud;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::ScanMotion;
using spacemit_mapping::TimestampMs;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::VoxelCenter;

void Require(bool pass, const char* message)
{
    if (!pass)
        throw std::runtime_error(message);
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
    throw std::runtime_error("Expected multi-map failure");
}

template <class Pixel> ImageView<Pixel> GetView(const std::vector<Pixel>& data, int w, int h)
{
    return {data.data(), data.size(), std::size_t(w), std::size_t(h)};
}

std::size_t Vertices(const MeshLayer& mesh)
{
    std::size_t count = 0;
    for (const auto& entry : mesh.GetBlocks())
        count += entry.second.vertices.size();
    return count;
}

void Modes()
{
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    const std::vector<float> depth(320, 1.4F);
    for (auto mode : {MappingMode::kStaticTsdf, MappingMode::kStaticOccupancy,
            MappingMode::kDynamic, MappingMode::kHumanTsdf, MappingMode::kHumanOccupancy})
    {
        MultiMapSession maps(0.1F, mode);
        const bool occupied =
            mode == MappingMode::kStaticOccupancy || mode == MappingMode::kHumanOccupancy;
        Require(maps.GetBackground().GetKind() ==
                (occupied                               ? MapKind::kOccupancy
                        : mode == MappingMode::kDynamic ? MapKind::kTsdfWithHistory
                                                        : MapKind::kTsdf),
            "Background map kind is wrong");
        const auto frame = maps.IntegrateCamera(GetView(depth, 20, 16), camera, {}, 100);
        Require(!frame.background.updated_blocks.empty(),
            "Initial unmasked frame must fuse actual background blocks");
        if (maps.GetForeground().GetKind() == MapKind::kOccupancy)
            for (const auto& entry : maps.GetForeground().GetOccupancy().GetBlocks())
                for (float odds : entry.second.log_odds)
                    Require(odds == 0,
                        "An empty initial foreground mask must not change any occupancy value");
        else
            Require(frame.foreground.updated_blocks.empty(),
                "Inactive foreground receives no frame updates");
        const auto result = maps.UpdateDistance();
        Require(result.background.stats.sites > 0, "Nonempty background produces distance sites");
        const auto mesh = maps.UpdateMesh();
        if (occupied)
            Require(mesh.processed_blocks.empty(), "Occupancy background does not mesh");
        else
            Require(Vertices(maps.GetBackground().GetMesh()) > 0,
                "TSDF background must contain actual triangles");
        Require(maps.UpdateDistance().background.stats.input_blocks == 0,
            "No-input distance update does not self-notify");
    }
    for (auto preference : {DistanceMode::kUnset, DistanceMode::kSlice})
    {
        MultiMapSession maps(0.1F, MappingMode::kStaticTsdf, preference);
        maps.IntegrateCamera(GetView(depth, 20, 16), camera, {});
        const auto result = maps.UpdateDistance(Plane({0, 0, 1}, 0));
        Require(preference == DistanceMode::kUnset
                ? result.background.stats.input_blocks == 0
                : maps.GetBackground().GetDistanceField().GetSliceLayer().Size() > 0,
            "Distance preference does not select disabled/slice behavior");
        Require(maps.GetForeground().GetKind() == MapKind::kNone &&
                result.foreground.stats.input_blocks == 0,
            "Static foreground remains inactive");
    }
    Fails([] { MultiMapSession invalid(0.1F, static_cast<MappingMode>(99)); });
    Fails(
        []
        {
            MultiMapSession invalid(0.1F, MappingMode::kStaticTsdf, static_cast<DistanceMode>(99));
        });
}

void IsDynamic()
{
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    const Lidar lidar(20, 8, 0.1F, 1);
    for (bool scan : {false, true})
    {
        MultiMapSession maps(0.1F, MappingMode::kDynamic);
        MultiMapParams parameters;
        parameters.clean_small_components = false;
        maps.SetParams(parameters);
        std::vector<float> depth(scan ? 160 : 320, 1.6F);
        if (scan)
            Fails([&] { maps.IntegrateLidar(GetView(depth, 20, 8), lidar, {}); });
        else
            Fails([&] { maps.IntegrateCamera(GetView(depth, 20, 16), camera, {}); });
        Require(maps.GetBackground().GetTsdf().Size() == 0 &&
                maps.GetForeground().GetOccupancy().Size() == 0,
            "Missing timestamp fails before fusion");
        const auto frame = [&](TimestampMs time)
        {
            return scan ? maps.IntegrateLidar(GetView(depth, 20, 8), lidar, {}, time)
                        : maps.IntegrateCamera(GetView(depth, 20, 16), camera, {}, time);
        };
        frame(100);
        frame(1500);
        std::fill(depth.begin(), depth.end(), 1.1F);
        const auto expected = scan
            ? DetectDynamics(GetView(depth, 20, 8), lidar, {}, maps.GetBackground().GetFreespace())
            : DetectDynamics(
                    GetView(depth, 20, 16), camera, {}, maps.GetBackground().GetFreespace());
        const auto changed = frame(2000);
        Require(!expected.points.empty() && expected.mask == maps.GetLastDynamics().mask &&
                expected.points.size() == maps.GetLastDynamics().points.size(),
            "Dynamic detection must use previous history and classify actual moved surfaces");
        Require(maps.GetLastCleanedMask() == expected.mask &&
                changed.foreground.occupancy.updated_voxels > 0,
            "Uncleaned dynamic mask must reach foreground occupancy");
        Require(maps.GetBackground().GetHistoryTime() == 2000,
            "Background history updates after foreground fusion");
        const auto field = maps.UpdateDistance();
        Require(field.background.stats.sites > 0 && field.foreground.stats.sites > 0,
            "Both dynamic maps produce nonempty distance results");
        // Give the RGB router a complete analytic zero crossing. The previous
        // history/mask stays nonempty, including the LiDAR image's different size.
        auto& source = maps.GetBackground().GetTsdf();
        source.Clear();
        maps.GetBackground().GetColors().Clear();
        for (int x = -1; x <= 0; ++x)
            for (int y = -1; y <= 0; ++y)
            {
                const Index3D index{x, y, 1};
                auto& b = source.Allocate(index);
                b.weight.fill(1);
                for (int i = 0; i < 512; ++i)
                    b.distance_m[i] = 1.2F - VoxelCenter(index, LocalIndex(i), 0.1F).z;
            }
        maps.GetBackground().MarkAll();
        TsdfLayer expected_source(0.1F);
        expected_source.GetBlocks() = source.GetBlocks();
        ColorLayer expected_color(0.1F);
        std::vector<Rgb8> rgb(320, Rgb8{180, 21, 43});
        const auto expected_paint =
            ColorFusion(maps.GetBackground().GetParams().appearance)
                .IntegrateRgb(expected_source, expected_color, GetView(rgb, 20, 16), camera, {});
        const auto paint = maps.IntegrateColor(GetView(rgb, 20, 16), camera, {});
        Require(paint.stats.updated_voxels > 0 &&
                paint.stats.updated_voxels == expected_paint.stats.updated_voxels &&
                maps.GetBackground().GetColors().Size() == expected_color.Size(),
            "Dynamic RGB integrates the complete background frame independently of its depth mask");
        for (const auto& entry : expected_color.GetBlocks())
        {
            const auto* b = maps.GetBackground().GetColors().Find(entry.first);
            Require(b, "Unmasked RGB color block missing");
            for (int i = 0; i < 512; ++i)
                Require(b->voxels[i].color.red == entry.second.voxels[i].color.red &&
                        b->voxels[i].color.green == entry.second.voxels[i].color.green &&
                        b->voxels[i].color.blue == entry.second.voxels[i].color.blue &&
                        b->voxels[i].weight == entry.second.voxels[i].weight,
                    "Dynamic RGB changed an unmasked color field");
        }
    }
    MultiMapSession cloud(0.1F, MappingMode::kStaticTsdf);
    Pointcloud points(lidar.Size(), true);
    std::vector<TimestampMs> timestamps(lidar.Size());
    for (int y = 0; y < lidar.GetHeight(); ++y)
        for (int x = 0; x < lidar.GetWidth(); ++x)
        {
            const auto i = std::size_t(y * lidar.GetWidth() + x);
            points.Point(i) = lidar.Unproject(Pixel2i{x, y}, 1.3F);
            timestamps[i] = i % 11;
        }
    points.SetTimestamps(timestamps);
    ScanMotion motion;
    motion.end_pose.translation = {0.1F, 0, 0};
    motion.duration_ms = 10;
    Require(!cloud.IntegratePointcloud(points, lidar, {}, motion).background.updated_blocks.empty(),
        "Pointcloud scan motion reaches the LiDAR fusion route");
}

void Human()
{
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    const std::vector<float> depth(320, 1.2F);
    std::vector<std::uint8_t> mask(320);
    for (int y = 0; y < 16; ++y)
        for (int x = 0; x < 20; ++x)
            mask[y * 20 + x] = (x / 4 + y / 4) % 2 ? 0 : 7;
    for (auto mode : {MappingMode::kHumanTsdf, MappingMode::kHumanOccupancy})
    {
        MultiMapSession maps(0.1F, mode);
        MultiMapParams parameters;
        parameters.clean_small_components = false;
        maps.SetParams(parameters);
        const auto frame =
            maps.IntegrateMaskedCamera(GetView(depth, 20, 16), camera, {}, GetView(mask, 20, 16));
        Require(!frame.background.updated_blocks.empty() &&
                frame.foreground.occupancy.updated_voxels > 0,
            "Human partition requires actual background and foreground fusion");
        bool occupied = false;
        for (const auto& entry : maps.GetForeground().GetOccupancy().GetBlocks())
            for (float odds : entry.second.log_odds)
                occupied |= odds > 0;
        Require(
            occupied, "Human foreground must contain occupied voxels, not merely allocated blocks");
        Require(
            maps.GetLastCleanedMask() == mask, "Disabled mask cleanup preserves original bytes");
        Require(std::count_if(maps.GetLastDepthSplit().foreground.begin(),
                    maps.GetLastDepthSplit().foreground.end(), [](float d) { return d > 0; }) > 0 &&
                std::count_if(maps.GetLastDepthSplit().background.begin(),
                    maps.GetLastDepthSplit().background.end(), [](float d) { return d > 0; }) > 0,
            "Both depth partitions must contain observed data");
        if (mode == MappingMode::kHumanOccupancy)
        {
            maps.IntegrateColor({}, camera, {}, ImageView<std::uint8_t>{});
            Require(maps.GetLastCleanedMask() == mask,
                "Occupancy human color is no-op before input or mask validation");
        }
        else
        {
            std::vector<Rgb8> rgb(320, Rgb8{202, 13, 39});
            Require(maps.IntegrateColor(GetView(rgb, 20, 16), camera, {}, GetView(mask, 20, 16))
                        .stats.updated_voxels > 0,
                "Human RGB inverse mask updates background appearance");
            Require(maps.IntegrateColor(GetView(rgb, 20, 16), camera, {}, std::vector<ImageBox>{})
                        .stats.updated_voxels > 0,
                "RGB boxes preserve complete-frame behavior");
        }
        maps.IntegrateCameraBoxes(GetView(depth, 20, 16), camera, {}, {{4, 4, 12, 12}});
        Require(!maps.GetLastCleanedMask().empty(),
            "Detection boxes enter the same human partition route");
        const PinholeCamera mask_camera(24, 18, 22, 22, 12, 9);
        std::vector<std::uint8_t> other_mask(24 * 18, 0);
        for (int y = 3; y < 15; ++y)
            for (int x = 6; x < 18; ++x)
                other_mask[y * 24 + x] = 255;
        RigidTransform mask_from_depth;
        mask_from_depth.translation = {0.02F, 0, 0};
        maps.IntegrateMaskedCamera(GetView(depth, 20, 16), camera, {}, GetView(other_mask, 24, 18),
            mask_camera, mask_from_depth);
        Require(maps.GetLastDepthSplit().width == 20 && maps.GetLastCleanedMask().size() == 24 * 18,
            "Depth and mask camera shapes stay distinct");
        std::fill(mask.begin(), mask.end(), 255);
        maps.Clear();
        const auto all_foreground =
            maps.IntegrateMaskedCamera(GetView(depth, 20, 16), camera, {}, GetView(mask, 20, 16));
        Require(all_foreground.background.view_blocks.empty() &&
                all_foreground.foreground.updated_blocks.empty() &&
                maps.GetForeground().GetOccupancy().Size() == 0,
            "Empty background view remains an explicit empty foreground selection");
        for (int y = 0; y < 16; ++y)
            for (int x = 0; x < 20; ++x)
                mask[y * 20 + x] = (x / 4 + y / 4) % 2 ? 0 : 7;
    }
    MultiMapSession ordinary(0.1F, MappingMode::kStaticTsdf);
    Fails<std::logic_error>(
        [&]
        {
            ordinary.IntegrateMaskedCamera(
                GetView(depth, 20, 16), camera, {}, GetView(mask, 20, 16));
        });
    Fails<std::logic_error>(
        [&] { ordinary.IntegrateCameraBoxes(GetView(depth, 20, 16), camera, {}, {}); });
}

void TestState()
{
    const PinholeCamera camera(20, 16, 18, 18, 10, 8);
    const std::vector<float> depth(320, 1.3F);
    MultiMapSession original(0.1F, MappingMode::kStaticTsdf, DistanceMode::kVolume, 2);
    const auto frame = original.IntegrateCamera(GetView(depth, 20, 16), camera, {});
    const auto ticket = original.GetBackground().GetPendingUpdates(16);
    MultiMapSession moved = std::move(original);
    moved.GetBackground().Acknowledge(ticket);
    Require(moved.GetBackground().GetPendingUpdates(16).GetBlocks().empty(),
        "Multi-map move keeps inner tracker identity");
    const auto count = moved.GetBackground().GetTsdf().Size();
    const auto p = moved.GetBackground().GetParams();
    moved.SetMapParams(p);
    Require(moved.GetBackground().GetTsdf().Size() == count,
        "Map parameter changes retain source state");
    auto invalid = moved.GetParams();
    invalid.box_proximity_m = std::numeric_limits<float>::quiet_NaN();
    Fails([&] { moved.SetParams(invalid); });
    Require(moved.GetParams().box_proximity_m == 0.2F,
        "Invalid route parameters preserve configuration");
    moved.Clear();
    Require(moved.GetBackground().AllBlockIndices().empty() &&
            moved.GetForeground().AllBlockIndices().empty() && moved.GetLastCleanedMask().empty() &&
            moved.GetLastDynamics().points.empty() &&
            moved.GetLastFrame().background.updated_blocks.empty(),
        "Clear resets both maps and debug outputs");
    Fails([&] { moved.GetBackground().Acknowledge(ticket); });
    Require(!frame.background.updated_blocks.empty(), "Owned old frame survives clear and move");
    Require(!moved.IntegrateCamera(GetView(depth, 20, 16), camera, {})
                .background.updated_blocks.empty(),
        "Cleared multi-map supports reuse");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Choose multi-map test group");
        const std::string group = argv[1];
        if (group == "modes")
            Modes();
        else if (group == "dynamic")
            IsDynamic();
        else if (group == "human")
            Human();
        else if (group == "state")
            TestState();
        else
            throw std::invalid_argument("Unknown multi-map test group");
        std::cout << "PASS multi-map " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
