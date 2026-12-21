// SPDX-License-Identifier: Apache-2.0
/**
 * @file types.cpp
 * @brief Hash block indices and resolve the available CPU backend.
 */

#include "spacemit_mapping/core/types.h"

#include <functional>
#include <stdexcept>

namespace spacemit_mapping
{

std::size_t Index3DHash::operator()(const Index3D& index) const noexcept
{
    std::size_t result = 0;
    const std::int32_t components[] = {index.x, index.y, index.z};
    for (std::int32_t component : components)
    {
        const std::size_t value = std::hash<std::int32_t>{}(component);
        result ^= value + 0x9e3779b97f4a7c15ULL + (result << 6U) + (result >> 2U);
    }
    return result;
}

bool IsRvvCompiled() noexcept
{
    return SPACEMIT_MAPPING_COMPILED_RVV != 0;
}

Backend ResolveBackend(Backend requested, bool rvv_available)
{
    switch (requested)
    {
    case Backend::kAuto:
        return rvv_available ? Backend::kRvv : Backend::kScalar;
    case Backend::kScalar:
        return Backend::kScalar;
    case Backend::kRvv:
        if (rvv_available)
            return Backend::kRvv;
        throw std::invalid_argument("RVV backend is unavailable for this build");
    }
    throw std::invalid_argument("Unknown mapping backend");
}

std::int32_t FloorDiv(std::int32_t value, std::int32_t divisor)
{
    if (divisor <= 0)
        throw std::invalid_argument("Divisor must be positive");
    const std::int32_t quotient = value / divisor;
    return quotient - (value % divisor < 0 ? 1 : 0);
}

}  // namespace spacemit_mapping
