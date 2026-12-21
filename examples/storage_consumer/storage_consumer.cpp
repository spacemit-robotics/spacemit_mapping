// SPDX-License-Identifier: Apache-2.0
/**
 * @file storage_consumer.cpp
 * @brief Allocate sparse layers and replicate their block changes.
 */

#include "spacemit_mapping/map_storage/grid.h"
#include "spacemit_mapping/map_storage/layer_registry.h"

#include <iostream>

int main()
{
    using spacemit_mapping::BlockIndexFromVoxel;
    using spacemit_mapping::GlobalVoxelIndex;
    using spacemit_mapping::Index3D;
    using spacemit_mapping::LayerRegistry;
    using spacemit_mapping::LocalIndexFromVoxel;
    using spacemit_mapping::TsdfLayer;
    LayerRegistry registry(0.05F);
    auto* source = registry.Add<TsdfLayer>();
    source->Allocate({-1, 0, 0}).distance_m[17] = -0.125F;
    const auto snapshot = source->CopyUpdates({{-1, 0, 0}, {1, 0, 0}});
    source->Clear();
    TsdfLayer mirror(0.05F);
    const auto applied = mirror.ApplyUpdates(snapshot);
    const bool valid = mirror.Size() == 1 && applied.size() == 2 &&
        mirror.Find({-1, 0, 0})->distance_m[17] == -0.125F &&
        GlobalVoxelIndex(BlockIndexFromVoxel({-1, 0, 0}), LocalIndexFromVoxel({-1, 0, 0})) ==
            Index3D{-1, 0, 0};
    std::cout << "spacemit_mapping storage: blocks=" << mirror.Size()
                << " updates=" << applied.size() << '\n';
    return valid ? 0 : 1;
}
