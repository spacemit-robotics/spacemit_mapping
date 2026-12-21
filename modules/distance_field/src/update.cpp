// SPDX-License-Identifier: Apache-2.0
/**
 * @file update.cpp
 * @brief Propagate changed obstacle sites and invalidate stale distance estimates.
 */

#include "field_internal.h"

#include <algorithm>
#include <type_traits>
#include <utility>

namespace spacemit_mapping::detail
{

Classification TsdfClassification(
    bool observed, float distance, bool freespace, float size, const DistanceFieldParams& p)
{
    Classification result{observed, false, false};
    if (observed && !freespace)
    {
        result.inside = distance <= 0;
        result.site = result.inside &&
            (std::abs(distance) <= p.maximum_site_distance_vox * size ||
                (p.negative_band_sites &&
                    distance <= -(p.truncation_vox - p.maximum_site_distance_vox) * size));
    }
    else if (p.unknown == UnknownSpace::kFree)
        result.observed = true;
    else if (p.unknown == UnknownSpace::kOccupied)
        result = {true, true, true};
    return result;
}

Classification OccupancyClassification(
    bool observed, float odds, float threshold, const DistanceFieldParams& p)
{
    Classification result{observed, observed && odds > threshold, observed && odds > threshold};
    if (!observed && p.unknown == UnknownSpace::kFree)
        result.observed = true;
    else if (!observed && p.unknown == UnknownSpace::kOccupied)
        result = {true, true, true};
    return result;
}

namespace
{

struct TsdfSource
{
    const TsdfLayer& layer;
    const FreespaceLayer* freespace;
    const DistanceFieldParams& params;

    struct Block
    {
        const TsdfBlock* data;
        const FreespaceBlock* free;

        explicit operator bool() const { return data != nullptr; }
    };

    struct Column
    {
        bool observed = false;
        float distance = std::numeric_limits<float>::infinity();
    };

    Block GetBlock(Index3D index) const
    {
        return {layer.Find(index), freespace ? freespace->Find(index) : nullptr};
    }

    Classification Classify(Block input, int i) const
    {
        return TsdfClassification(input.data->weight[i] >= params.minimum_tsdf_weight,
            input.data->distance_m[i], input.free && input.free->high_confidence[i],
            layer.GetVoxelSize(), params);
    }

    void Accumulate(Column& column, Block input, int i) const
    {
        if (input.data->weight[i] >= params.minimum_tsdf_weight)
        {
            column.observed = true;
            if (!input.free || !input.free->high_confidence[i])
                column.distance = std::min(column.distance, input.data->distance_m[i]);
        }
    }

    Classification Classify(Column column) const
    {
        return TsdfClassification(column.observed, column.distance, !std::isfinite(column.distance),
            layer.GetVoxelSize(), params);
    }
};

struct OccupancySource
{
    const OccupancyLayer& layer;
    const DistanceFieldParams& params;
    float threshold;
    using Block = const OccupancyBlock*;

    struct Column
    {
        bool observed = false;
        float odds = 0;
    };

    Block GetBlock(Index3D index) const { return layer.Find(index); }

    Classification Classify(Block input, int i) const
    {
        return OccupancyClassification(
            std::abs(input->log_odds[i]) > 1.0e-4F, input->log_odds[i], threshold, params);
    }

    void Accumulate(Column& column, Block input, int i) const
    {
        if (std::abs(input->log_odds[i]) > 1.0e-4F)
        {
            column.observed = true;
            column.odds = std::max(column.odds, input->log_odds[i]);
        }
    }

    Classification Classify(Column column) const
    {
        return OccupancyClassification(column.observed, column.odds, threshold, params);
    }
};

struct MarkFlags
{
    bool site = false, clear = false, changed = false;
};

// One operation owns all temporary notifications. No views of these escape.
class Operation
{
public:
    Operation(EsdfLayer& output, const DistanceFieldParams& params, float maximum)
        : output_(output), params_(params), maximum_(maximum),
            backend_(ResolveBackend(params.backend, IsDistanceFieldRvvCompiled()))
    {
    }

    template <class Source>
    DistanceUpdate PropagateDistances(
        const Source& source, const std::vector<Index3D>& indices, const SliceRequest* slice)
    {
        result_.stats.input_blocks = indices.size();
        if (slice)
            MarkSlice(source, indices, *slice);
        else
            for (Index3D index : indices)
            {
                const auto input = source.GetBlock(index);
                if (!input)
                {
                    InvalidateMissingBlock(index);
                    continue;
                }
                Notify(index);
                auto& output = Allocate(index);
                MarkFlags flags;
                bool marked = false;
#if SPACEMIT_MAPPING_DISTANCE_RVV
                if constexpr (std::is_same_v<Source, TsdfSource>)
                    if (backend_ == Backend::kRvv && !input.free &&
                        AreVectorParentCoordinatesSafe(index))
                    {
                        const auto vector = MarkTsdfRvv(*input.data, index, params_,
                            output_.GetVoxelSize(), maximum_, output, removed_sites_);
                        flags = {vector.has_site, vector.needs_clear, vector.changed};
                        result_.stats.sites += vector.sites;
                        result_.stats.cleared_voxels += vector.cleared;
                        marked = true;
                    }
#endif
                if (!marked)
                    for (int i = 0; i < kVoxelsPerBlock; ++i)
                        Mark(output, index, i, source.Classify(input, i), flags);
                Append(index, flags, false);
            }
        std::vector<Index3D> cleared;
        Invalidate(cleared);
        Propagate(seeds_);
        Propagate(cleared);
        return std::move(result_);
    }

private:
    void Notify(Index3D index)
    {
        if (notified_.insert(index).second)
            result_.updated_blocks.push_back(index);
    }

    EsdfBlock& Allocate(Index3D index)
    {
        const bool fresh = !output_.Contains(index);
        auto& block = output_.Allocate(index);
        if (fresh)
        {
            block.squared_distance_vox.fill(maximum_);
            ++result_.stats.allocated_blocks;
        }
        return block;
    }

    void Reset(EsdfBlock& block, int i)
    {
        WriteParent(block, i, {0, 0, 0}, maximum_);
        block.site[i] = 0;
        ++result_.stats.cleared_voxels;
    }

    void Mark(EsdfBlock& output, Index3D index, int i, Classification state, MarkFlags& flags)
    {
        const bool old_observed = output.observed[i] != 0, old_inside = output.inside[i] != 0,
                    old_site = output.site[i] != 0;
        flags.changed |=
            old_observed != state.observed || old_inside != state.inside || old_site != state.site;
        if (old_site && !state.site)
            removed_sites_.push_back(GlobalAt(index, i));
        if (!state.observed)
        {
            if (old_observed || old_inside || old_site)
            {
                Reset(output, i);
                flags.clear = true;
            }
            output.observed[i] = 0;
            output.inside[i] = 0;
            return;
        }
        output.observed[i] = 1;
        output.inside[i] = state.inside ? 1 : 0;
        if (state.site)
        {
            output.site[i] = 1;
            WriteParent(output, i, {0, 0, 0}, 0);
            flags.site = true;
            ++result_.stats.sites;
        }
        else
        {
            if (old_site || (old_inside && !state.inside))
            {
                Reset(output, i);
                flags.clear = true;
            }
            else if (!old_observed || output.squared_distance_vox[i] <= 1.0e-4F)
                Reset(output, i);
            output.site[i] = 0;
        }
    }

    void InvalidateMissingBlock(Index3D index)
    {
        auto* block = output_.Find(index);
        if (!block)
            return;

        // Missing input is outside the map, regardless of the unknown-space policy.
        // Keep the slot for explicit retirement, which publishes the removal.
        const auto previous_count = removed_sites_.size();
        MarkFlags flags;
        for (int i = 0; i < kVoxelsPerBlock; ++i)
            Mark(*block, index, i, {}, flags);
        if (removed_sites_.size() != previous_count)
            clear_seeds_.push_back(index);
    }

    void Append(Index3D index, MarkFlags flags, bool slice)
    {
        if (flags.site)
            ++result_.stats.site_blocks;
        // Newly observed free columns also need incoming distances from adjacent blocks.
        if (flags.changed || (slice && flags.site))
            seeds_.push_back(index);
        if (flags.clear)
            clear_seeds_.push_back(index);
    }

    template <class Source>
    void MarkSlice(const Source& source, const std::vector<Index3D>& indices, SliceRequest request)
    {
        const float size = output_.GetVoxelSize();
        const auto z_index = [size](float height)
        { return VoxelIndexFromPosition({0, 0, height}, size).z; };
        const int z_output = z_index(request.output_m), z_block = FloorDiv(z_output, 8),
                    z_local = z_output - z_block * 8;
        const int constant_low = z_index(request.lower_m), constant_high = z_index(request.upper_m);
        const Plane horizontal({0, 0, 1}, 0.0F);
        if (request.plane && std::abs(request.plane->Normal().z) < 1.0e-4F)
            request.plane = &horizontal;
        IndexSet columns;
        columns.reserve(indices.size());
        for (Index3D index : indices)
            columns.insert({index.x, index.y, z_block});
        for (Index3D index : columns)
        {
            Notify(index);
            auto& output = Allocate(index);
            MarkFlags flags;
            for (int x = 0; x < 8; ++x)
                for (int y = 0; y < 8; ++y)
                {
                    int low = constant_low, high = constant_high;
                    if (request.plane)
                    {
                        const auto global = GlobalVoxelIndex(index, {x, y, z_local});
                        const float height =
                            request.plane->HeightAtXy((static_cast<float>(global.x) + 0.5F) * size,
                                (static_cast<float>(global.y) + 0.5F) * size);
                        low = z_index(height + request.lower_m);
                        high = z_index(height + request.lower_m + request.upper_m);
                    }
                    typename Source::Column accumulated;
                    for (std::int64_t global_z = low; global_z <= high; ++global_z)
                    {
                        const auto z = static_cast<std::int32_t>(global_z);
                        const auto block_z = FloorDiv(z, 8);
                        const auto input = source.GetBlock({index.x, index.y, block_z});
                        if (input)
                            source.Accumulate(accumulated, input, x * 64 + y * 8 + z - block_z * 8);
                    }
                    Mark(output, index, x * 64 + y * 8 + z_local, source.Classify(accumulated),
                        flags);
                }
            Append(index, flags, true);
        }
    }

    void Invalidate(std::vector<Index3D>& cleared)
    {
        result_.stats.clearing_seed_blocks = clear_seeds_.size();
        result_.stats.invalidated_site_voxels = removed_sites_.size();
        if (clear_seeds_.empty())
            return;
#if SPACEMIT_MAPPING_DISTANCE_RVV
        if (backend_ == Backend::kRvv)
        {
            InvalidateBounded(cleared);
            return;
        }
#endif
        result_.stats.clearing_candidate_blocks = output_.Size();
        for (auto& entry : output_.GetBlocks())
        {
            bool changed = false;
            auto& block = entry.second;
            for (int i = 0; i < kVoxelsPerBlock; ++i)
            {
                if (!block.observed[i] || block.site[i] ||
                    block.squared_distance_vox[i] >= maximum_)
                    continue;
                const auto global = CheckedOffset(GlobalAt(entry.first, i), Parent(block, i));
                const auto* target = output_.Find(BlockIndexFromVoxel(global));
                if (!target || !target->site[LinearIndex(LocalIndexFromVoxel(global))])
                {
                    Reset(block, i);
                    changed = true;
                }
            }
            if (changed)
                cleared.push_back(entry.first);
        }
    }

#if SPACEMIT_MAPPING_DISTANCE_RVV
    bool IsWithinClearingRadius(Index3D index) const
    {
        const std::array<std::int64_t, 3> low{static_cast<std::int64_t>(index.x) * 8,
            static_cast<std::int64_t>(index.y) * 8, static_cast<std::int64_t>(index.z) * 8};
        for (Index3D site : removed_sites_)
        {
            const auto gap = [](std::int32_t value, std::int64_t lower)
            {
                return std::max(std::int64_t{0},
                    std::max(lower - value, static_cast<std::int64_t>(value) - lower - 7));
            };
            const auto x = gap(site.x, low[0]), y = gap(site.y, low[1]), z = gap(site.z, low[2]);
            if (x > 32767 || y > 32767 || z > 32767)
                continue;
            if (static_cast<float>(x * x + y * y + z * z) < maximum_)
                return true;
        }
        return false;
    }

    bool AreVectorParentCoordinatesSafe(Index3D index) const
    {
        for (std::int32_t coordinate : {index.x, index.y, index.z})
            if (static_cast<std::int64_t>(coordinate) * 8 - 32768 <
                    std::numeric_limits<std::int32_t>::min() ||
                static_cast<std::int64_t>(coordinate) * 8 + 7 + 32767 >
                    std::numeric_limits<std::int32_t>::max())
                return false;
        return true;
    }

    void InvalidateBounded(std::vector<Index3D>& cleared)
    {
        const bool broadcast = removed_sites_.size() <= 12;
        IndexSet invalidated;
        if (!broadcast)
            invalidated.insert(removed_sites_.begin(), removed_sites_.end());
        for (auto& entry : output_.GetBlocks())
        {
            if (!IsWithinClearingRadius(entry.first))
                continue;
            ++result_.stats.clearing_candidate_blocks;
            auto& block = entry.second;
            bool changed = false;
            if (broadcast && AreVectorParentCoordinatesSafe(entry.first))
            {
                const auto count = ClearParentsRvv(block, entry.first, removed_sites_, maximum_);
                result_.stats.cleared_voxels += count;
                changed = count != 0;
            }
            else
                for (int i = 0; i < kVoxelsPerBlock; ++i)
                {
                    if (!block.observed[i] || block.site[i] ||
                        block.squared_distance_vox[i] >= maximum_)
                        continue;
                    const auto root = CheckedOffset(GlobalAt(entry.first, i), Parent(block, i));
                    const bool invalid = broadcast
                        ? std::find(removed_sites_.begin(), removed_sites_.end(), root) !=
                            removed_sites_.end()
                        : invalidated.count(root) != 0;
                    if (invalid)
                    {
                        Reset(block, i);
                        changed = true;
                    }
                }
            if (changed)
                cleared.push_back(entry.first);
        }
    }
#endif

    bool Transfer(const EsdfBlock& source, EsdfBlock& target, int axis, int edge, int delta)
    {
        const int first = axis == 0 ? 1 : 0, second = axis == 2 ? 1 : 2;
        bool changed = false;
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
            {
                Coordinates p{};
                p[axis] = edge;
                p[first] = a;
                p[second] = b;
                const int from = Linear(p);
                p[axis] = 7 - edge;
                const int to = Linear(p);
                if (!source.observed[from] || !target.observed[to] || target.site[to] ||
                    source.squared_distance_vox[from] >= maximum_)
                    continue;
                auto candidate = Parent(source, from);
                candidate[axis] += delta;
                const float squared = SquaredNorm(candidate);
                if (squared < target.squared_distance_vox[to])
                {
                    WriteParent(target, to, candidate, squared);
                    changed = true;
                }
            }
        return changed;
    }

    void Incoming(Index3D index)
    {
        auto* target = output_.Find(index);
        if (!target)
            return;
        for (int axis = 0; axis < 3; ++axis)
            for (int direction : {-1, 1})
            {
                Coordinates delta{};
                delta[axis] = direction;
                const auto* source = output_.Find(CheckedOffset(index, delta));
                if (source)
                    (void)Transfer(*source, *target, axis, direction > 0 ? 0 : 7, direction);
            }
    }

    void Outgoing(Index3D index, std::vector<Index3D>& next)
    {
        const auto* source = output_.Find(index);
        if (!source)
            return;
        for (int axis = 0; axis < 3; ++axis)
            for (int direction : {-1, 1})
            {
                Coordinates delta{};
                delta[axis] = direction;
                const auto neighbor = CheckedOffset(index, delta);
                auto* target = output_.Find(neighbor);
                if (target && Transfer(*source, *target, axis, direction > 0 ? 7 : 0, -direction))
                    next.push_back(neighbor);
            }
    }

    void Sweep(Index3D index)
    {
        auto* block = output_.Find(index);
        if (block)
            for (int axis = 0; axis < 3; ++axis)
            {
#if SPACEMIT_MAPPING_DISTANCE_RVV
                if (axis == 0 && backend_ == Backend::kRvv)
                {
                    SweepXRvv(*block, maximum_);
                    continue;
                }
#endif
                SweepScalar(*block, axis, maximum_);
            }
    }

    void Propagate(const std::vector<Index3D>& seeds)
    {
        if (seeds.empty())
            return;
        IndexSet unique(seeds.begin(), seeds.end());
        result_.stats.propagation_seed_blocks += unique.size();
        std::vector<Index3D> work(unique.begin(), unique.end());
        for (Index3D index : work)
            Notify(index);
        for (Index3D index : work)
        {
            Incoming(index);
            Sweep(index);
        }
        while (!work.empty())
        {
            std::vector<Index3D> next;
            for (Index3D index : work)
                Outgoing(index, next);
            const IndexSet distinct(next.begin(), next.end());
            work.assign(distinct.begin(), distinct.end());
            for (Index3D index : work)
                Notify(index);
            for (Index3D index : work)
                if (output_.Contains(index))
                {
                    Sweep(index);
                    ++result_.stats.propagated_blocks;
                }
        }
    }

    EsdfLayer& output_;
    const DistanceFieldParams& params_;
    float maximum_;
    Backend backend_;
    DistanceUpdate result_;
    IndexSet notified_;
    std::vector<Index3D> seeds_, clear_seeds_, removed_sites_;
};

}  // namespace

DistanceUpdate UpdateField(const TsdfLayer& input, EsdfLayer& output,
    const std::vector<Index3D>& indices, const FreespaceLayer* freespace,
    const DistanceFieldParams& params, float maximum, const SliceRequest* slice)
{
    return Operation(output, params, maximum)
        .PropagateDistances(TsdfSource{input, freespace, params}, indices, slice);
}

DistanceUpdate UpdateField(const OccupancyLayer& input, EsdfLayer& output,
    const std::vector<Index3D>& indices, const DistanceFieldParams& params, float maximum,
    const SliceRequest* slice)
{
    const float probability = std::clamp(params.occupied_probability, 0.001F, 0.999F);
    const float threshold = std::log(probability / (1.0F - probability));
    return Operation(output, params, maximum)
        .PropagateDistances(OccupancySource{input, params, threshold}, indices, slice);
}

}  // namespace spacemit_mapping::detail
