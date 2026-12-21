// SPDX-License-Identifier: Apache-2.0
/**
 * @file core_consumer.cpp
 * @brief Demonstrate checked image views and basic mapping types.
 */

#include "spacemit_mapping/core/image_view.h"
#include "spacemit_mapping/core/types.h"

#include <iostream>
#include <unordered_map>

int main()
{
    const float depth_m[] = {1.0F, 1.5F, 2.0F, 2.5F};
    const spacemit_mapping::ImageView<float> depth(depth_m, 4, 2, 2);
    std::unordered_map<spacemit_mapping::Index3D, float, spacemit_mapping::Index3DHash> values;
    values[{spacemit_mapping::FloorDiv(-1, 8), 0, 0}] = depth.At(1, 1);
    const bool valid = values.at({-1, 0, 0}) == 2.5F;
    std::cout << "spacemit_mapping core: depth_m=" << values.at({-1, 0, 0})
                << " compiler_rvv=" << spacemit_mapping::IsRvvCompiled() << '\n';
    return valid ? 0 : 1;
}
