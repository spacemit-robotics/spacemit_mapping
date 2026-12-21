// SPDX-License-Identifier: Apache-2.0
/**
 * @file distance_consumer.cpp
 * @brief Update a distance field from a small TSDF layer.
 */

#include "spacemit_mapping/distance_field/field.h"

#include <cmath>
#include <iostream>

int main()
{
    using spacemit_mapping::DistanceField;
    using spacemit_mapping::HeightBand;
    using spacemit_mapping::IsDistanceFieldRvvCompiled;
    using spacemit_mapping::TsdfLayer;
    TsdfLayer input(0.1F);
    auto& block = input.Allocate({0, 0, 0});
    block.weight.fill(1);
    block.distance_m.fill(0.2F);
    block.distance_m[3 * 64 + 3 * 8 + 3] = 0;
    DistanceField field(input.GetVoxelSize());
    const auto result = field.UpdateAll(input);
    float distance = -1;
    const bool found = field.DistanceAt({0.45F, 0.35F, 0.35F}, &distance);
    const auto slice = field.UpdateSliceAll(input, HeightBand{0.3F, 0.4F, 0.5F});
    std::cout << "spacemit_mapping distance: sites=" << result.stats.sites
                << " distance=" << distance << " slice_blocks=" << slice.updated_blocks.size()
                << " field_rvv=" << IsDistanceFieldRvvCompiled() << '\n';
    return found && std::abs(distance - 0.1F) <= 1.0e-6F && result.stats.sites == 1 &&
            !slice.updated_blocks.empty()
        ? 0
        : 1;
}
