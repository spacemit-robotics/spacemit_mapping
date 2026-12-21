// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_mapping_decay.cpp
 * @brief Verify TSDF and occupancy decay with visibility exclusions.
 */

#include "spacemit_mapping/mapping/decay.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::Backend;
using spacemit_mapping::BlockExclusions;
using spacemit_mapping::BoundingSphere;
using spacemit_mapping::CameraMapView;
using spacemit_mapping::DecayLayer;
using spacemit_mapping::Index3D;
using spacemit_mapping::OccupancyDecayOptions;
using spacemit_mapping::OccupancyLayer;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::TsdfDecayOptions;
using spacemit_mapping::TsdfLayer;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isfinite(a) && std::abs(a - b) <= 2e-6F,
        "Decay value differs from analytic expectation");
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
    throw std::runtime_error("Expected invalid decay input");
}

void GetTsdf()
{
    for (auto backend : {Backend::kScalar, Backend::kAuto})
    {
        TsdfLayer layer(0.1F);
        auto& block = layer.Allocate({0, 0, 0});
        block.distance_m.fill(-0.05F);
        block.weight.fill(1);
        block.red.fill(17);
        block.color_weight.fill(2);
        TsdfDecayOptions options;
        options.factor = 0.5F;
        options.minimum_weight = 0.25F;
        options.free_distance_vox = 3;
        options.set_free_distance = true;
        options.erase_decayed_blocks = false;
        options.backend = backend;
        const auto first = DecayLayer(layer, options);
        Require(first.candidate_blocks == std::vector<Index3D>{{0, 0, 0}} &&
                first.updated_blocks == first.candidate_blocks,
            "TSDF candidate notifications include retained blocks");
        Near(block.weight[0], 0.5F);
        Near(block.distance_m[0], -0.05F);
        DecayLayer(layer, options);
        Near(block.weight[0], 0.25F);
        Near(block.distance_m[0], 0.3F);
        Require(block.red[0] == 17 && block.color_weight[0] == 2,
            "TSDF decay preserves embedded appearance");
        options.erase_decayed_blocks = true;
        const auto final = DecayLayer(layer, options);
        Require(layer.Size() == 0 && final.removed_blocks == first.candidate_blocks &&
                final.updated_blocks.empty(),
            "Threshold equality removes completely decayed block and excludes it from updated "
            "list");
    }
    TsdfLayer layer(0.1F);
    for (int x = 0; x < 3; ++x)
        layer.Allocate({x, 0, 0}).weight.fill(1);
    BlockExclusions exclusions;
    exclusions.blocks = {{2, 0, 0}};
    exclusions.origin_sphere = BoundingSphere{{0, 0, 0}, 0.8F};
    TsdfDecayOptions options;
    options.factor = 0.5F;
    const auto selected = DecayLayer(layer, options, exclusions);
    Require(selected.candidate_blocks == std::vector<Index3D>{{1, 0, 0}},
        "Exclusion uses strict block-origin sphere and explicit indices");
    Near(layer.Find({0, 0, 0})->weight[0], 1);
    Near(layer.Find({1, 0, 0})->weight[0], 0.5F);

    TsdfLayer visible(0.1F);
    visible.Allocate({0, 0, 1}).weight.fill(1);
    PinholeCamera camera(8, 8, 4, 4, 0, 0);
    std::vector<float> depth(64, 10);
    CameraMapView view{{depth.data(), depth.size(), 8, 8}, camera, {}, 0, 0};
    const auto result = DecayLayer(visible, options, {}, view);
    Near(visible.Find({0, 0, 1})->weight[0], 1);
    Require(result.updated_blocks.size() == 1,
        "Whole-view retention still produces conservative TSDF update");
    options.factor = 1;
    Invalid([&] { DecayLayer(visible, options); });
    Near(visible.Find({0, 0, 1})->weight[0], 1);
}

void GetOccupancy()
{
    for (auto backend : {Backend::kScalar, Backend::kAuto})
    {
        OccupancyLayer layer(0.1F);
        auto& block = layer.Allocate({0, 0, 0});
        for (int i = 0; i < 512; ++i)
            block.log_odds[i] = i % 2 ? 1 : -1;
        OccupancyDecayOptions options;
        options.kernel.free_probability = 0.75F;
        options.kernel.occupied_probability = 0.25F;
        options.erase_decayed_blocks = false;
        options.backend = backend;
        const auto changed = DecayLayer(layer, options);
        Require(changed.updated_blocks == std::vector<Index3D>{{0, 0, 0}},
            "Occupancy pre-update non-target values notify retained block");
        for (auto value : block.log_odds)
            Near(value, 0);
        options.erase_decayed_blocks = true;
        const auto removed = DecayLayer(layer, options);
        Require(layer.Size() == 0 && removed.removed_blocks == changed.updated_blocks &&
                removed.updated_blocks.empty(),
            "Already-at-target occupancy removes without retained update");
    }
    OccupancyLayer layer(0.1F);
    layer.Allocate({0, 0, 0});
    OccupancyDecayOptions options;
    options.erase_decayed_blocks = false;
    options.kernel.free_probability = 0.6F;
    options.kernel.occupied_probability = 0.4F;
    options.kernel.target_probability = 0.7F;
    DecayLayer(layer, options);
    Near(layer.Find({0, 0, 0})->log_odds[0], std::log(2.0F / 3.0F));

    OccupancyLayer visible(0.1F);
    visible.Allocate({0, 0, 1}).log_odds.fill(1);
    PinholeCamera camera(8, 8, 4, 4, 0, 0);
    std::vector<float> depth(64, 10);
    CameraMapView view{{depth.data(), depth.size(), 8, 8}, camera, {}, 0, 0};
    const auto result = DecayLayer(visible, OccupancyDecayOptions{}, {}, view);
    Require(result.candidate_blocks.size() == 1 && result.updated_blocks.empty() &&
            result.removed_blocks.empty(),
        "Whole-view occupancy remains selected but does not notify change");
    Near(visible.Find({0, 0, 1})->log_odds[0], 1);
    options.kernel.free_probability = 0.5F;
    Invalid([&] { DecayLayer(visible, options); });
    Near(visible.Find({0, 0, 1})->log_odds[0], 1);
    OccupancyLayer nan_layer(0.1F);
    nan_layer.Allocate({0, 0, 0}).log_odds.fill(std::numeric_limits<float>::quiet_NaN());
    Require(DecayLayer(nan_layer).removed_blocks.size() == 1 && nan_layer.Size() == 0,
        "NaN does not pass the strict non-target predicate and retains historical deallocation "
        "semantics");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Specify decay test group");
        const std::string group = argv[1];
        if (group == "tsdf")
            GetTsdf();
        else if (group == "occupancy")
            GetOccupancy();
        else
            throw std::invalid_argument("Unknown decay group");
        std::cout << "PASS mapping decay " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
