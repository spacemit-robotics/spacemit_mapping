// SPDX-License-Identifier: Apache-2.0
/**
 * @file sweep_scalar.cpp
 * @brief Propagate nearest sites along one axis of a voxel block.
 */

#include "field_internal.h"

namespace spacemit_mapping::detail
{

void SweepScalar(EsdfBlock& block, int axis, float maximum_squared)
{
    const int first = axis == 0 ? 1 : 0, second = axis == 2 ? 1 : 2;
    for (int a = 0; a < 8; ++a)
        for (int b = 0; b < 8; ++b)
            for (int pass = 0; pass < 2; ++pass)
            {
                Coordinates p{}, site{};
                p[first] = a;
                p[second] = b;
                bool found = false;
                const int direction = pass == 0 ? 1 : -1;
                for (int c = pass == 0 ? 0 : 7; c >= 0 && c < 8; c += direction)
                {
                    p[axis] = c;
                    const int i = Linear(p);
                    if (!block.observed[i])
                        continue;
                    if (block.site[i])
                    {
                        site = p;
                        found = true;
                        continue;
                    }
                    if (found)
                    {
                        const Coordinates delta{site[0] - p[0], site[1] - p[1], site[2] - p[2]};
                        const float candidate = SquaredNorm(delta);
                        if (candidate < block.squared_distance_vox[i])
                        {
                            WriteParent(block, i, delta, candidate);
                            continue;
                        }
                    }
                    if (block.squared_distance_vox[i] < maximum_squared)
                    {
                        const auto offset = Parent(block, i);
                        site = {p[0] + offset[0], p[1] + offset[1], p[2] + offset[2]};
                        found = true;
                    }
                }
            }
}

}  // namespace spacemit_mapping::detail
