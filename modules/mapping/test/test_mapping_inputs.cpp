// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_mapping_inputs.cpp
 * @brief Verify observation validation, masks and dynamic classification.
 */

#include "spacemit_mapping/mapping/dynamics.h"
#include "spacemit_mapping/mapping/freespace.h"
#include "spacemit_mapping/mapping/masks.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::CameraMapView;
using spacemit_mapping::CleanMask;
using spacemit_mapping::DepthSplitParams;
using spacemit_mapping::DetectDynamics;
using spacemit_mapping::FreespaceBlock;
using spacemit_mapping::FreespaceLayer;
using spacemit_mapping::FreespaceParams;
using spacemit_mapping::FreespaceUpdater;
using spacemit_mapping::ImageView;
using spacemit_mapping::Lidar;
using spacemit_mapping::MaskFromBoxes;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::SplitColor;
using spacemit_mapping::SplitDepth;
using spacemit_mapping::TimestampMs;
using spacemit_mapping::TsdfBlock;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::UpdateFreespaceBlock;
using spacemit_mapping::VoxelUpdateMask;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isfinite(a) && std::abs(a - b) <= 2e-6F, "Mapping analytic coordinate differs");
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
    throw std::runtime_error("Expected mapping input/state failure");
}

template <class T>
ImageView<T> Image(const std::vector<T>& values, std::size_t width, std::size_t height)
{
    return {values.data(), values.size(), width, height};
}

void GetFreespace()
{
    TsdfBlock input;
    input.distance_m.fill(1);
    input.weight.fill(1);
    FreespaceBlock history;
    FreespaceParams params;
    params.check_neighborhood = false;
    VoxelUpdateMask none{};
    UpdateFreespaceBlock(input, 0, 0, params, history, &none);
    UpdateFreespaceBlock(input, 0, 100, params, history, &none);
    Require(history.last_occupied_timestamp_ms[0] == 100 && !history.high_confidence[0],
        "Zero sentinel and masked initialization preserve first-observation state");
    UpdateFreespaceBlock(input, 100, 1100, params, history);
    Require(history.high_confidence[0] && history.consecutive_occupancy_duration_ms[0] == 0,
        "Free interval equality accepts observed unoccupied voxel");
    input.distance_m.fill(0);
    input.weight.fill(0);
    UpdateFreespaceBlock(input, 1100, 1200, params, history);
    Require(history.last_occupied_timestamp_ms[0] == 1200 && history.high_confidence[0],
        "Occupancy timestamp ignores weight and high confidence is sticky before reset");
    for (int time = 1300; time <= 3200; time += 100)
        UpdateFreespaceBlock(input, time - 100, time, params, history);
    Require(!history.high_confidence[0] && history.consecutive_occupancy_duration_ms[0] == 2000,
        "Continuous occupancy resets confidence at the inclusive threshold");

    input.distance_m.fill(1);
    input.weight.fill(1);
    history = {};
    params.check_neighborhood = true;
    params.minimum_free_interval_ms = 0;
    UpdateFreespaceBlock(input, 0, 1, params, history);
    VoxelUpdateMask single{};
    single[3 * 64 + 3 * 8 + 3] = 1;
    UpdateFreespaceBlock(input, 1, 1001, params, history, &single);
    Require(!history.high_confidence[3 * 64 + 3 * 8 + 3],
        "Unselected neighbors block this frame's free candidate");
    UpdateFreespaceBlock(input, 1001, 1001, params, history);
    Require(std::all_of(history.high_confidence.begin(), history.high_confidence.end(),
                [](auto x) { return x == 1; }),
        "Block boundaries ignore nonexistent external neighbors and equal time is valid");

    TsdfLayer source(0.1F);
    source.Allocate({0, 0, 0}) = input;
    source.Find({0, 0, 0})->distance_m.fill(0);
    FreespaceLayer output(0.1F);
    FreespaceUpdater updater;
    Fails([&] { updater.Update(source, {{0, 0, 0}, {1, 0, 0}}, 100, output); });
    Require(output.Size() == 0 && updater.GetLastUpdateTime() == 0,
        "Missing source preflight writes and allocates nothing");
    updater.Update(source, {{0, 0, 0}}, 100, output);
    auto processed = updater.Update(source, {{0, 0, 0}, {0, 0, 0}}, 200, output);
    Require(processed.size() == 2 &&
            output.Find({0, 0, 0})->consecutive_occupancy_duration_ms[0] == 200,
        "Duplicate blocks preserve sequential state updates using the same global delta");
    Require(updater.Update(source, {}, -1, output).empty() && updater.GetLastUpdateTime() == 200,
        "Empty update does not validate or advance time");
    Fails([&] { updater.Update(source, {{0, 0, 0}}, 199, output); });
    output.Clear();
    updater.ResetClock();
    updater.Update(source, {{0, 0, 0}}, 1, output);
    Require(output.Find({0, 0, 0})->last_occupied_timestamp_ms[0] == 1,
        "Clock reset plus layer clear supports reuse");
    Fails(
        []
        {
            FreespaceParams p;
            p.minimum_free_interval_ms = -1;
            FreespaceUpdater updater(p);
        });
    history = {};
    history.last_occupied_timestamp_ms.fill(1);
    history.consecutive_occupancy_duration_ms.fill(std::numeric_limits<TimestampMs>::max());
    const auto saved = history;
    params.maximum_unobserved_interval_ms = std::numeric_limits<TimestampMs>::max();
    Fails<std::overflow_error>(
        [&]
        {
            UpdateFreespaceBlock(
                input, 1, std::numeric_limits<TimestampMs>::max(), params, history);
        });
    Require(saved.last_occupied_timestamp_ms == history.last_occupied_timestamp_ms &&
            saved.consecutive_occupancy_duration_ms == history.consecutive_occupancy_duration_ms,
        "Overflow leaves the block unchanged");
}

void Views()
{
    TsdfLayer input(0.1F);
    auto& block = input.Allocate({0, 0, 1});
    block.distance_m.fill(1);
    block.weight.fill(1);
    FreespaceLayer output(0.1F);
    FreespaceParams p;
    p.check_neighborhood = false;
    FreespaceUpdater updater(p);
    const PinholeCamera camera(8, 8, 4, 4, 0, 0);
    std::vector<float> depth(8 * 10, 10);
    CameraMapView view{{depth.data(), depth.size(), 8, 8, 10}, camera, {}, 1.0F, 0.2F};
    updater.Update(input, {{0, 0, 1}}, 1, output, view);
    Require(output.Find({0, 0, 1})->last_occupied_timestamp_ms[7] == 1,
        "Out-of-view voxels still initialize");
    updater.Update(input, {{0, 0, 1}}, 1001, output, view);
    const auto& b = *output.Find({0, 0, 1});
    Require(std::count(b.high_confidence.begin(), b.high_confidence.end(), 1) == 128,
        "Camera view cap selects two Z planes with padded rows");
    CameraMapView invalid_view{{}, camera, {}, {}, {}};
    Require(updater.Update(input, {}, -1, output, invalid_view).empty(),
        "Empty request skips malformed view");
    Fails([&] { updater.Update(input, {{0, 0, 1}}, 1002, output, invalid_view); });
    FreespaceLayer wrong(0.2F);
    Fails([&] { updater.Update(input, {}, 0, wrong); });
}

void Dynamics()
{
    const float nan = std::numeric_limits<float>::quiet_NaN(),
                inf = std::numeric_limits<float>::infinity();
    const PinholeCamera camera(3, 2, 2, 2, 1.5F, 1);
    const std::vector<float> depth{1, -1, nan, 0, inf, 0.5F};
    FreespaceLayer history(0.1F);
    history.Allocate({-1, -1, 1}).high_confidence[2 * 64 + 5 * 8 + 2] = 255;
    history.Allocate({0, 0, 0});
    RigidTransform pose;
    pose.translation.x = -0.1F;
    const auto result = DetectDynamics(Image(depth, 3, 2), camera, pose, history);
    Require(
        result.mask == std::vector<std::uint8_t>{255, 0, 0, 0, 0, 0} && result.points.size() == 1,
        "Dynamic sample uses prior high confidence with negative block addressing");
    Near(result.points[0].x, -0.6F);
    Near(result.points[0].y, -0.25F);
    Near(result.points[0].z, 1);
    Require(result.overlay[0] == Rgb8{255, 25, 25} && result.overlay[5] == Rgb8{0, 12, 12} &&
            result.overlay[2] == Rgb8{255, 255, 255},
        "Dynamic, classified static and unknown overlays preserve their separate colors");
    history.Clear();
    Require(result.points.size() == 1, "Dynamic result owns points after map clear");
    pose.translation.x = std::numeric_limits<float>::max();
    Require(DetectDynamics(Image(depth, 3, 2), camera, pose, history).points.empty(),
        "Unrepresentable coordinates remain unclassified");
    const Lidar lidar(8, 4, 1, 0.6F);
    const std::vector<float> ranges(32, 0.2F);
    for (int x = -1; x <= 0; ++x)
        for (int y = -1; y <= 0; ++y)
            for (int z = -1; z <= 0; ++z)
                history.Allocate({x, y, z}).high_confidence.fill(1);
    const auto scan = DetectDynamics(Image(ranges, 8, 4), lidar, {}, history);
    Require(scan.points.size() == 32,
        "Positive LiDAR samples below integration minimum still classify");
}

void Masks()
{
    std::vector<std::uint8_t> mask(36);
    mask[0] = 7;
    mask[2] = 3;
    mask[4 * 6 + 4] = 1;
    mask[1 * 6 + 1] = 255;
    const auto clean = CleanMask(Image(mask, 6, 6), 8);
    Require(std::count(clean.begin(), clean.end(), 255) == 8,
        "Four-connected reduced component threshold and top-left sampling");
    Require(clean == CleanMask(Image(mask, 6, 6), 9),
        "Area threshold divides by four before comparison");
    const auto removed = CleanMask(Image(mask, 6, 6), 12);
    Require(std::count(removed.begin(), removed.end(), 255) == 0,
        "Larger area removes both components");
    const std::vector<std::uint8_t> odd{1, 2, 3};
    Require(CleanMask(Image(odd, 3, 1), 0) == odd,
        "Disabled cleanup copies original bytes and odd size");
    Fails([&] { CleanMask(Image(odd, 3, 1), 1); });
    const std::vector<float> depths{1.2F, 2.2F, 1, 10};
    Require(MaskFromBoxes(Image(depths, 4, 1), {{-1, -1, 5, 2}}, 0.05F) ==
            std::vector<std::uint8_t>{0, 255, 0, 0},
        "Histogram mode tie chooses larger bin, excludes histogram endpoints and clips box");
    Require(MaskFromBoxes(Image(depths, 4, 1), {{0, 0, 3, 0}}, 0) == std::vector<std::uint8_t>(4),
        "Strict proximity excludes exact match when threshold is zero");
    const std::vector<Rgb8> rgb{{1, 2, 3}, {4, 5, 6}};
    const std::vector<std::uint8_t> selection{0, 7};
    const auto colors = SplitColor(Image(rgb, 2, 1), Image(selection, 2, 1));
    Require(colors.foreground[0] == Rgb8{} && colors.background[1] == Rgb8{} &&
            colors.overlay[1] == Rgb8{255, 5, 6},
        "Color split uses any nonzero mask and replaces only overlay red");

    const PinholeCamera camera(3, 1, 1, 1, 0, 0.5F);
    const std::vector<float> depth{1, 2, 2};
    const std::vector<std::uint8_t> full(3, 255);
    const auto split = SplitDepth(Image(depth, 3, 1), camera, Image(full, 3, 1), camera, {});
    Require(split.foreground == std::vector<float>{1, -1, -1} &&
            split.background == std::vector<float>{-1, 2, 2},
        "Five-pixel patch suppresses occluded foreground samples");
    const auto equality = SplitDepth(
        Image(depth, 3, 1), camera, Image(full, 3, 1), camera, {}, DepthSplitParams{1, 0, 9});
    Require(equality.foreground == depth && equality.background == std::vector<float>(3, 0),
        "Occlusion equality remains foreground with caller sentinels");
    const std::vector<float> invalid{std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    const auto invalid_split =
        SplitDepth(Image(invalid, 3, 1), camera, Image(full, 3, 1), camera, {});
    Require(invalid_split.overlay[0] == Rgb8{} && invalid_split.overlay[1] == Rgb8{255, 255, 255} &&
            invalid_split.overlay[2] == Rgb8{},
        "NaN grayscale is defined and infinity grayscale saturates");
    Require(std::isnan(invalid_split.background[0]) &&
            invalid_split.foreground == std::vector<float>(3, -1),
        "Nonfinite depths stay in background without invalid integer conversion");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Specify mapping test group");
        const std::string group = argv[1];
        if (group == "freespace")
            GetFreespace();
        else if (group == "views")
            Views();
        else if (group == "dynamics")
            Dynamics();
        else if (group == "masks")
            Masks();
        else
            throw std::invalid_argument("Unknown mapping test group");
        std::cout << "PASS mapping " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
