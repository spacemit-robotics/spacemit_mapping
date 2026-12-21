// SPDX-License-Identifier: Apache-2.0
/**
 * @file layer_registry.h
 * @brief Own and retrieve typed layers at a common map resolution.
 */

#ifndef LAYER_REGISTRY_H
#define LAYER_REGISTRY_H

#include "spacemit_mapping/map_storage/layer.h"

#include <memory>
#include <stdexcept>
#include <typeindex>
#include <type_traits>

namespace spacemit_mapping
{

// A typed owner of shared layers; sharing a layer does not copy its blocks.
class LayerRegistry
{
public:
    // Require a positive finite resolution shared by every registered layer.
    explicit LayerRegistry(float voxel_size_m);
    LayerRegistry(const LayerRegistry&) = delete;
    LayerRegistry& operator=(const LayerRegistry&) = delete;
    LayerRegistry(LayerRegistry&&) = default;
    LayerRegistry& operator=(LayerRegistry&&) = default;
    float GetVoxelSize() const noexcept;
    float GetBlockSize() const noexcept;
    bool IsEmpty() const noexcept;
    std::size_t Size() const noexcept;
    void Clear() noexcept;

    // Create a layer with this resolution. Return nullptr if that type is already registered.
    template <class Layer> Layer* Add()
    {
        static_assert(std::is_base_of_v<LayerBase, Layer>);
        if (Get<Layer>())
            return nullptr;
        auto layer = std::make_shared<Layer>(resolution_);
        auto* result = layer.get();
        layers_.emplace(std::type_index(typeid(Layer)), std::move(layer));
        return result;
    }

    // Require a non-null layer with matching resolution. Return false if the type already exists.
    template <class Layer> bool Insert(const std::shared_ptr<Layer>& layer)
    {
        static_assert(std::is_base_of_v<LayerBase, Layer>);
        if (!layer || layer->GetVoxelSize() != resolution_)
            throw std::invalid_argument("Inserted layer must exist and have matching resolution");
        return layers_.emplace(std::type_index(typeid(Layer)), layer).second;
    }

    // Borrow the stored layer or return nullptr if its type is absent.
    template <class Layer> Layer* Get()
    {
        const auto found = layers_.find(std::type_index(typeid(Layer)));
        return found == layers_.end() ? nullptr : dynamic_cast<Layer*>(found->second.get());
    }

    template <class Layer> const Layer* Get() const
    {
        const auto found = layers_.find(std::type_index(typeid(Layer)));
        return found == layers_.end() ? nullptr : dynamic_cast<const Layer*>(found->second.get());
    }

    // Share ownership of a registered layer, or return an empty pointer if absent.
    template <class Layer> std::shared_ptr<Layer> Shared()
    {
        const auto found = layers_.find(std::type_index(typeid(Layer)));
        return found == layers_.end() ? nullptr : std::dynamic_pointer_cast<Layer>(found->second);
    }

    template <class Layer> std::shared_ptr<const Layer> Shared() const
    {
        const auto found = layers_.find(std::type_index(typeid(Layer)));
        return found == layers_.end() ? nullptr
                                        : std::dynamic_pointer_cast<const Layer>(found->second);
    }

private:
    float resolution_;
    std::unordered_map<std::type_index, std::shared_ptr<LayerBase>> layers_;
};

}  // namespace spacemit_mapping

#endif  // LAYER_REGISTRY_H
