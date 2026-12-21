// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_fusion_kernels.cpp
 * @brief Verify scalar and RVV fusion across weighting modes and invalid inputs.
 */

#include "spacemit_mapping/fusion/kernels.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{

using spacemit_mapping::Backend;
using spacemit_mapping::DecayOccupancy;
using spacemit_mapping::DecayTsdf;
using spacemit_mapping::FuseOccupancy;
using spacemit_mapping::FuseSdf;
using spacemit_mapping::FuseTsdf;
using spacemit_mapping::IsFusionRvvCompiled;
using spacemit_mapping::LogOddsFromProbability;
using spacemit_mapping::OccupancyDecayKernelParams;
using spacemit_mapping::OccupancyKernelParams;
using spacemit_mapping::TsdfBatch;
using spacemit_mapping::TsdfDecayKernelParams;
using spacemit_mapping::TsdfKernelParams;
using spacemit_mapping::Weighting;
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isnan(b)
            ? std::isnan(a)
            : (std::isinf(b) ? a == b : std::isfinite(a) && std::abs(a - b) <= 2.0e-6F),
        "Kernel values/classifications differ");
}

template <class Error = std::invalid_argument, class Action> void Throws(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected fusion contract exception");
}

void Analytic()
{
    float distance = 0.1F, weight = 2, surface = 1.05F, voxel = 1;
    std::uint32_t projected = 1, active = 1;
    TsdfKernelParams params;
    params.weighting = Weighting::kConstant;
    const TsdfBatch batch{&distance, &weight, &surface, &voxel, &projected, &active, 1};
    auto result = FuseTsdf(batch, params);
    Require(result.updated == 1 && result.reset == 0, "Weighted TSDF update count");
    Near(distance, 0.25F / 3);
    Near(weight, 3);
    surface = 0;
    active = 0;
    params.invalid_depth_weight_factor = 0.5F;
    result = FuseTsdf(batch, params);
    Require(result.updated == 1 && result.invalid_decayed == 1,
        "Invalid-depth decay precedes active mask");
    Near(weight, 1.5F);
    projected = 0;
    Require(FuseTsdf(batch, params).updated == 0 && weight == 1.5F,
        "Unprojected voxels remain unchanged");
    projected = 1;
    surface = 1.1F;
    distance = -0.2F;
    weight = 2;
    params.reset_discrepancy_m = 0.01F;
    result = FuseTsdf(batch, params);
    Require(result.reset == 1 && result.updated == 1 && weight == 0 && distance == 0,
        "Masked dynamic reset is still a map change");
    active = 1;
    params.truncation_m = 0.001F;
    params.weighting = Weighting::kConstantDropoff;
    params.reset_discrepancy_m = -1;
    surface = 1.0005F;
    weight = 0;
    distance = 0.0005F;
    Require(FuseTsdf(batch, params).updated == 0 && weight == 0,
        "Tiny-band dropoff measurement is zero");
    const std::uint32_t yes = 1;
    const float measured = kNan;
    distance = 0;
    weight = 1;
    Require(FuseSdf({&distance, &weight, &measured, &yes, 1}, 0.2F, 5) == 1,
        "Signed-distance NaN follows the scalar rejection predicate");
    Require(std::isnan(distance) && weight == 2, "Signed-distance NaN classification and weight");
    float odds = 0;
    surface = kNan;
    Require(FuseOccupancy({&odds, &surface, &voxel, &yes, 1}) == 1,
        "Raw occupancy NaN uses scalar inverse model");
    Near(odds, LogOddsFromProbability(0.3F));
    float values[] = {0, 0.01F, -0.01F, 10, -10};
    Require(DecayOccupancy(values, 5) == 3 && values[0] == 0 && values[1] == 0 && values[2] == 0,
        "Occupancy decay includes states already at the target");
    float distances[] = {2, 2, 2, 2, 2}, weights[] = {kNan, 0.01F, 0.1F, 2, kNan};
    const std::uint32_t masks[] = {1, 1, 0, 1, 0};
    TsdfDecayKernelParams decay;
    decay.factor = 0.5F;
    decay.weight_threshold = 0.01F;
    decay.set_free_distance = true;
    decay.free_distance_m = 0.8F;
    DecayTsdf({distances, weights, masks, 5}, decay);
    Require(
        weights[0] == 0.01F && distances[0] == 0.8F && weights[1] == 0.01F && distances[1] == 0.8F,
        "Active decay repairs NaN and reaches free-space threshold");
    Require(weights[2] == 0.1F && weights[3] == 1 && std::isnan(weights[4]) && distances[4] == 2,
        "Decay masks preserve inactive state");
    Require(
        FuseTsdf({}).updated == 0 && FuseSdf({}, 0.2F, 5) == 0 && DecayOccupancy(nullptr, 0) == 0,
        "Empty batches need no arrays");
    Throws([&] { FuseTsdf({nullptr, &weight, &surface, &voxel, &yes, &yes, 1}); });
    Throws(
        [&]
        {
            auto invalid = params;
            invalid.weighting = static_cast<Weighting>(77);
            FuseTsdf({}, invalid);
        });
    Throws([&] { FuseSdf({}, 0, 5); });
    Throws<std::length_error>(
        [&]
        {
            FuseSdf({&distance, &weight, &measured, &yes, std::numeric_limits<std::size_t>::max()},
                0.2F, 5);
        });
    if (!IsFusionRvvCompiled())
        Throws([&] { FuseTsdf({}, {}, Backend::kRvv); });
}

void CompareVectors(const std::vector<float>& a, const std::vector<float>& b)
{
    Require(a.size() == b.size(), "Equal kernel output extents");
    for (std::size_t i = 0; i < a.size(); ++i)
        Near(a[i], b[i]);
}

void ScalarBackendMatrix()
{
    for (std::size_t size : {0U, 1U, 7U, 31U, 32U, 33U, 63U, 64U, 65U, 127U, 128U, 129U, 255U, 256U,
            257U, 511U, 512U, 513U, 1025U})
    {
        std::vector<float> initial(size + 2, 1234), initial_weight(size + 2, 1234);
        std::vector<float> surface(size), voxel(size), sdf(size);
        std::vector<std::uint32_t> projected(size), active(size);
        for (std::size_t i = 0; i < size; ++i)
        {
            initial[i + 1] =
                i % 29 == 0 ? kNan : static_cast<float>(static_cast<int>(i % 13) - 6) * 0.03F;
            initial_weight[i + 1] = i % 31 == 0 ? kNan : static_cast<float>(i % 7);
            surface[i] = 1.0F + static_cast<float>(i % 8) * 0.05F;
            if (i % 19 == 0)
                surface[i] = 0;
            if (i % 19 == 1)
                surface[i] = kNan;
            if (i % 19 == 2)
                surface[i] = kInfinity;
            if (i % 19 == 3)
                surface[i] = -1;
            voxel[i] = 1.0F + static_cast<float>(static_cast<int>(i % 13) - 6) * 0.03F;
            if (i % 23 == 0)
                voxel[i] = kNan;
            if (i % 23 == 1)
                voxel[i] = 0.005F;
            if (i % 23 == 2)
                voxel[i] = kInfinity;
            if (i % 23 == 3)
                voxel[i] = -kInfinity;
            sdf[i] = surface[i] - voxel[i];
            active[i] = i % 3 == 0 ? 0 : 7;
            projected[i] = i % 4 == 0 ? 0 : 3;
        }
        auto a = initial, b = initial, wa = initial_weight, wb = initial_weight;
        const auto ca = FuseSdf({a.data() + 1, wa.data() + 1, sdf.data(), projected.data(), size},
            0.2F, 5, Backend::kScalar);
        const auto cb =
            FuseSdf({b.data() + 1, wb.data() + 1, sdf.data(), projected.data(), size}, 0.2F, 5);
        Require(ca == cb, "SDF update counts match scalar");
        CompareVectors(a, b);
        CompareVectors(wa, wb);
        for (int mode = 0; mode < 6; ++mode)
            for (float truncation : {0.001F, 0.01F, 0.2F})
                for (float reset : {-1.0F, 0.03F})
                    for (float invalid : {-1.0F, 0.5F, 1.5F})
                    {
                        a = initial;
                        b = initial;
                        wa = initial_weight;
                        wb = initial_weight;
                        TsdfKernelParams params;
                        params.weighting = static_cast<Weighting>(mode);
                        params.truncation_m = truncation;
                        params.reset_discrepancy_m = reset;
                        params.invalid_depth_weight_factor = invalid;
                        const auto x =
                            FuseTsdf({a.data() + 1, wa.data() + 1, surface.data(), voxel.data(),
                                        projected.data(), active.data(), size},
                                params, Backend::kScalar);
                        const auto y =
                            FuseTsdf({b.data() + 1, wb.data() + 1, surface.data(), voxel.data(),
                                        projected.data(), active.data(), size},
                                params);
                        Require(x.updated == y.updated && x.reset == y.reset &&
                                x.invalid_decayed == y.invalid_decayed,
                            "TSDF counters match scalar for all modes/flags/tails");
                        CompareVectors(a, b);
                        CompareVectors(wa, wb);
                        Require(a.front() == 1234 && a.back() == 1234 && wa.front() == 1234 &&
                                wa.back() == 1234,
                            "TSDF kernels respect guard elements");
                    }
        for (float target : {0.2F, 0.5F, 0.75F})
        {
            a = initial;
            b = initial;
            OccupancyDecayKernelParams params;
            params.target_probability = target;
            Require(DecayOccupancy(a.data() + 1, size, params, Backend::kScalar) ==
                    DecayOccupancy(b.data() + 1, size, params),
                "Occupancy decay crossing counts match scalar");
            CompareVectors(a, b);
        }
        for (float unknown : {0.2F, 0.5F, 0.8F})
        {
            a = initial;
            b = initial;
            OccupancyKernelParams params;
            params.unobserved_probability = unknown;
            Require(FuseOccupancy({a.data() + 1, surface.data(), voxel.data(), active.data(), size},
                        params, Backend::kScalar) ==
                    FuseOccupancy(
                        {b.data() + 1, surface.data(), voxel.data(), active.data(), size}, params),
                "Occupancy update counts match scalar");
            CompareVectors(a, b);
        }
        for (bool free : {false, true})
        {
            a = initial;
            b = initial;
            wa = initial_weight;
            wb = initial_weight;
            TsdfDecayKernelParams params;
            params.set_free_distance = free;
            DecayTsdf({a.data() + 1, wa.data() + 1, active.data(), size}, params, Backend::kScalar);
            DecayTsdf({b.data() + 1, wb.data() + 1, active.data(), size}, params);
            CompareVectors(a, b);
            CompareVectors(wa, wb);
        }
    }
}

}  // namespace

int main()
{
    try
    {
        Analytic();
        ScalarBackendMatrix();
        std::cout << "PASS five fusion kernels, six weightings, masks, nonfinite state and tails; "
                    "kernel_rvv="
                    << IsFusionRvvCompiled() << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
