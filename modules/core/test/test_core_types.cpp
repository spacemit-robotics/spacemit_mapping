// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_core_types.cpp
 * @brief Verify grid keys, colors and backend selection.
 */

#include "spacemit_mapping/core/types.h"

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace
{

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

template <class Action> void RequireInvalid(Action action)
{
    try
    {
        action();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("Expected invalid_argument");
}

}  // namespace

int main()
{
    try
    {
        using spacemit_mapping::Backend;
        using spacemit_mapping::FloorDiv;
        using spacemit_mapping::Index3D;
        using spacemit_mapping::Index3DHash;
        using spacemit_mapping::IsRvvCompiled;
        using spacemit_mapping::ResolveBackend;
        using spacemit_mapping::Rgb8;
        using spacemit_mapping::TimestampMs;
        using spacemit_mapping::Vector3f;
        static_assert(sizeof(Rgb8) == 3);
        static_assert(sizeof(TimestampMs) == 8);
        static_assert(std::is_standard_layout_v<Index3D>);
        static_assert(std::is_trivially_copyable_v<Rgb8>);
        static_assert(std::is_trivially_copyable_v<Vector3f>);

        const std::int32_t boundary_values[] = {std::numeric_limits<std::int32_t>::min(), -17, -9,
            -8, -1, 0, 1, 7, 8, 9, std::numeric_limits<std::int32_t>::max()};
        for (auto divisor : {1, 2, 8, 17, std::numeric_limits<std::int32_t>::max()})
            for (auto value : boundary_values)
            {
                const std::int64_t q = FloorDiv(value, divisor);
                const std::int64_t remainder = static_cast<std::int64_t>(value) - q * divisor;
                Require(
                    remainder >= 0 && remainder < divisor, "Negative-coordinate floor invariant");
            }
        RequireInvalid([] { FloorDiv(1, 0); });
        RequireInvalid([] { FloorDiv(1, -1); });

        std::unordered_map<Index3D, int, Index3DHash> map;
        for (int x = -20; x <= 20; ++x)
            for (int y = -2; y <= 2; ++y)
                map[{x, y, -x}] = x * 100 + y;
        Require(map.size() == 205, "Distinct signed indices remain distinct keys");
        for (int x = -20; x <= 20; ++x)
            for (int y = -2; y <= 2; ++y)
                Require(map.at({x, y, -x}) == x * 100 + y, "Signed index lookup");
        std::vector<Index3D> indices = {{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}};
        std::sort(indices.begin(), indices.end());
        Require(indices.front() == Index3D{-1, 0, 0} && indices[1] == Index3D{0, 0, -1},
            "Canonical ordering is lexicographic xyz");

        Require(ResolveBackend(Backend::kAuto, false) == Backend::kScalar, "Auto scalar fallback");
        Require(ResolveBackend(Backend::kAuto, true) == Backend::kRvv, "Auto RVV selection");
        Require(ResolveBackend(Backend::kScalar, true) == Backend::kScalar,
            "Explicit scalar reference");
        Require(ResolveBackend(Backend::kRvv, true) == Backend::kRvv, "Explicit RVV selection");
        RequireInvalid([] { ResolveBackend(Backend::kRvv, false); });
        RequireInvalid([] { ResolveBackend(static_cast<Backend>(77), true); });
        std::cout << "PASS core contracts; compiler RVV=" << IsRvvCompiled() << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
