// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_layer_registry.cpp
 * @brief Verify typed layer ownership and lookup.
 */

#include "spacemit_mapping/map_storage/layer_registry.h"
#include "map_storage_test_checks.h"

#include <iostream>
#include <type_traits>

int main()
{
    try
    {
        using spacemit_mapping::ColorLayer;
        using spacemit_mapping::EsdfLayer;
        using spacemit_mapping::FreespaceLayer;
        using spacemit_mapping::LayerRegistry;
        using spacemit_mapping::OccupancyLayer;
        using spacemit_mapping::TsdfLayer;
        static_assert(!std::is_copy_constructible_v<LayerRegistry>);
        static_assert(
            std::is_same_v<decltype(std::declval<const LayerRegistry>().Shared<TsdfLayer>()),
                std::shared_ptr<const TsdfLayer>>);
        LayerRegistry registry(0.1F);
        Require(registry.IsEmpty() && !registry.Get<TsdfLayer>() && !registry.Shared<ColorLayer>(),
            "Missing registry type");
        auto* tsdf = registry.Add<TsdfLayer>();
        Require(tsdf && !registry.Add<TsdfLayer>(), "Registry types are unique");
        tsdf->Allocate({1, 2, 3}).distance_m[0] = -0.25F;
        auto owner = registry.Shared<TsdfLayer>();
        Require(owner.get() == tsdf, "Shared layer is the same instance, not a copy");
        owner->Allocate({1, 2, 3}).weight[0] = 2;
        Require(tsdf->Find({1, 2, 3})->weight[0] == 2, "Shared owner observes live writes");
        auto occupancy = std::make_shared<OccupancyLayer>(0.1F);
        Require(registry.Insert(occupancy) && !registry.Insert(occupancy),
            "Typed insertion never replaces duplicates");
        Throws<std::invalid_argument>([&] { registry.Insert(std::make_shared<ColorLayer>(0.2F)); });
        Throws<std::invalid_argument>([&] { registry.Insert(std::shared_ptr<ColorLayer>{}); });
        Require(registry.Size() == 2, "Rejected insert leaves registry unchanged");
        std::weak_ptr<TsdfLayer> weak = owner;
        registry.Clear();
        Require(!weak.expired() && owner->Find({1, 2, 3})->distance_m[0] == -0.25F,
            "External owner survives registry clear");
        owner.reset();
        Require(weak.expired(), "Last owner releases resident layer");
        registry.Add<EsdfLayer>();
        registry.Add<FreespaceLayer>();
        registry.Add<ColorLayer>();
        LayerRegistry moved(std::move(registry));
        Require(moved.Size() == 3 && moved.Get<EsdfLayer>() && moved.Get<FreespaceLayer>(),
            "Registry move transfers all types");
        const auto& immutable = moved;
        Require(immutable.Get<ColorLayer>() && immutable.Shared<ColorLayer>(),
            "Const queries preserve shared lifetime");
        Throws<std::invalid_argument>([] { LayerRegistry invalid(-1); });
        std::cout << "PASS typed layer registry, resolution checks and shared lifetimes\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
