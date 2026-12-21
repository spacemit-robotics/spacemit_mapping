// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_lidar_arithmetic.cpp
 * @brief Verify lidar fusion arithmetic and range sampling.
 */

#include "kernels_internal.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
using spacemit_mapping::Backend;
using spacemit_mapping::FuseTsdf;
using spacemit_mapping::IsFusionRvvCompiled;
using spacemit_mapping::TsdfKernelParams;
using spacemit_mapping::Weighting;
std::size_t checks = 0;
float maximum = 0;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Close(float actual, float expected)
{
    ++checks;
    if (std::isnan(expected))
    {
        Require(std::isnan(actual), "LiDAR NaN category differs");
        return;
    }
    if (std::isinf(expected))
    {
        Require(actual == expected, "LiDAR infinity category differs");
        return;
    }
    maximum = std::max(maximum, std::abs(actual - expected));
    Require(std::isfinite(actual) && std::abs(actual - expected) <= 2e-6F,
        "LiDAR arithmetic exceeds scalar tolerance");
}

void ExactInverse()
{
    constexpr std::size_t kCount = 4093;
    std::vector<float> distance(kCount), weight(kCount), surface(kCount), voxel(kCount);
    std::vector<std::uint32_t> valid(kCount, 1);
    for (std::size_t i = 0; i < kCount; ++i)
    {
        distance[i] = (int(i % 97) - 48) * 0.006F;
        weight[i] = 0.1F + (i % 43) * 0.09F;
        voxel[i] = 0.35F + (i % 137) * 0.009F;
        surface[i] = voxel[i] + (int(i % 61) - 30) * 0.009F;
    }
    auto expected = distance, expected_weight = weight;
    TsdfKernelParams params;
    params.truncation_m = 0.4F;
    const auto scalar = FuseTsdf({expected.data(), expected_weight.data(), surface.data(),
                                    voxel.data(), valid.data(), valid.data(), kCount},
        params, Backend::kScalar);
    const auto vector = spacemit_mapping::detail::FuseLidarTsdf(
        {distance.data(), weight.data(), surface.data(), voxel.data(), valid.data(), valid.data(),
            kCount},
        params, Backend::kAuto);
    Require(scalar.updated == kCount && vector.updated == kCount,
        "Inverse-weight fixture is completely observed");
    for (std::size_t i = 0; i < kCount; ++i)
    {
        Require(std::memcmp(&distance[i], &expected[i], sizeof(float)) == 0,
            "Native LiDAR weighted sum must match scalar bits");
        Require(std::memcmp(&weight[i], &expected_weight[i], sizeof(float)) == 0,
            "Native LiDAR weight must match scalar bits");
    }
}

void Boundaries()
{
    const float nan = std::numeric_limits<float>::quiet_NaN(),
                inf = std::numeric_limits<float>::infinity();
    const float values[] = {-inf, -1, 0, 0.005F, 0.01F, 0.02F, 0.3F, 0.8F, 2, inf, nan};
    for (std::size_t count :
        {0U, 1U, 7U, 8U, 9U, 15U, 16U, 17U, 31U, 32U, 33U, 511U, 512U, 513U, 4093U})
        for (int mode = 0; mode < 6; ++mode)
            for (bool reset : {false, true})
            {
                constexpr float kGuard = 92.125F;
                std::vector<float> distance(count + 2, kGuard), weight(count + 2, kGuard),
                    surface(count + 2, kGuard), voxel(count + 2, kGuard);
                std::vector<std::uint32_t> projected(count + 2), active(count + 2);
                for (std::size_t i = 1; i <= count; ++i)
                {
                    distance[i] = values[(i + 4) % 11];
                    weight[i] = values[(i + 6) % 11];
                    surface[i] = values[i % 11];
                    voxel[i] = values[(i / 11 + 3) % 11];
                    projected[i] = i % 5 ? 3 : 0;
                    active[i] = i % 3 ? 255 : 0;
                }
                auto expected = distance, expected_weight = weight;
                TsdfKernelParams p;
                p.truncation_m = reset ? 0.009F : 0.4F;
                p.weighting = static_cast<Weighting>(mode);
                p.reset_discrepancy_m = reset ? 0.05F : -1;
                p.reset_minimum_weight = 0.2F;
                p.invalid_depth_weight_factor = 0.5F;
                const auto scalar =
                    FuseTsdf({expected.data() + 1, expected_weight.data() + 1, surface.data() + 1,
                                voxel.data() + 1, projected.data() + 1, active.data() + 1, count},
                        p, Backend::kScalar);
                const auto vector = spacemit_mapping::detail::FuseLidarTsdf(
                    {distance.data() + 1, weight.data() + 1, surface.data() + 1, voxel.data() + 1,
                        projected.data() + 1, active.data() + 1, count},
                    p, Backend::kAuto);
                Require(scalar.updated == vector.updated && scalar.reset == vector.reset &&
                        scalar.invalid_decayed == vector.invalid_decayed,
                    "LiDAR vector state counts differ from scalar");
                for (std::size_t i = 0; i < count + 2; ++i)
                {
                    Close(distance[i], expected[i]);
                    Close(weight[i], expected_weight[i]);
                }
                Require(distance.front() == kGuard && distance.back() == kGuard &&
                        weight.front() == kGuard && weight.back() == kGuard,
                    "LiDAR prefix or tail overwrote its guards");
            }
}
}  // namespace

int main()
{
    try
    {
        ExactInverse();
        Boundaries();
        std::cout << "PASS lidar inverse_exact=4093 broad_checks=" << checks
                    << " maximum=" << maximum << " kernel_rvv=" << IsFusionRvvCompiled() << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
