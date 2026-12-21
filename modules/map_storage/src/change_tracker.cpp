// SPDX-License-Identifier: Apache-2.0
/**
 * @file change_tracker.cpp
 * @brief Track pending block revisions and acknowledgements for independent consumers.
 */

#include "spacemit_mapping/map_storage/change_tracker.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace spacemit_mapping
{

UpdateBatch::UpdateBatch(std::shared_ptr<const char> owner, ConsumerId consumer,
    std::uint64_t generation, std::uint64_t revision, bool full, std::vector<Index3D> blocks)
    : owner_(std::move(owner)), consumer_(consumer), generation_(generation), revision_(revision),
        full_(full), blocks_(std::move(blocks))
{
}

const std::vector<Index3D>& UpdateBatch::GetBlocks() const
{
    if (full_)
        throw std::logic_error("Full update requires enumerating the live layer");
    return blocks_;
}

ChangeTracker::ChangeTracker(std::size_t maximum_pending_blocks)
    : identity_(std::make_shared<const char>(0)), maximum_pending_(maximum_pending_blocks)
{
    if (maximum_pending_blocks == 0)
        throw std::invalid_argument("Pending capacity must be positive");
}

std::uint64_t ChangeTracker::Advance()
{
    if (revision_ == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("Change tracker revision exhausted");
    return ++revision_;
}

void ChangeTracker::Insert(State& state, const std::vector<Index3D>& blocks, std::uint64_t revision)
{
    for (Index3D index : blocks)
    {
        state.pending.insert_or_assign(index, revision);
        if (state.pending.size() > maximum_pending_)
        {
            state.full = true;
            state.full_revision = revision;
            state.pending.clear();
            break;
        }
    }
}

void ChangeTracker::MarkChanged(
    const std::vector<Index3D>& blocks, const std::vector<ConsumerId>& consumers)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (blocks.empty())
        return;
    const auto revision = Advance();
    if (consumers.empty())
    {
        for (auto& entry : states_)
            Insert(entry.second, blocks, revision);
    }
    else
    {
        for (ConsumerId consumer : consumers)
        {
            const auto entry = states_.find(consumer);
            if (entry != states_.end())
                Insert(entry->second, blocks, revision);
        }
    }
}

void ChangeTracker::MarkAll()
{
    MarkAll({});
}

void ChangeTracker::MarkAll(const std::vector<ConsumerId>& consumers)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto revision = Advance();
    for (auto& entry : states_)
    {
        if (!consumers.empty() &&
            std::find(consumers.begin(), consumers.end(), entry.first) == consumers.end())
            continue;
        entry.second.full = true;
        entry.second.full_revision = revision;
        entry.second.pending.clear();
    }
}

void ChangeTracker::Forget(const std::vector<Index3D>& blocks)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& entry : states_)
        for (Index3D index : blocks)
            entry.second.pending.erase(index);
}

UpdateBatch ChangeTracker::Snapshot(ConsumerId consumer)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto inserted = states_.try_emplace(consumer);
    auto& state = inserted.first->second;
    if (inserted.second)
        state.full_revision = revision_;
    std::vector<Index3D> blocks;
    if (!state.full)
    {
        blocks.reserve(state.pending.size());
        for (const auto& entry : state.pending)
            blocks.push_back(entry.first);
        std::sort(blocks.begin(), blocks.end());
    }
    return UpdateBatch(identity_, consumer, generation_, revision_, state.full, std::move(blocks));
}

void ChangeTracker::Acknowledge(const UpdateBatch& batch)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (batch.owner_ != identity_ || batch.generation_ != generation_)
        throw std::invalid_argument("Update ticket belongs to another tracker or reset epoch");
    const auto entry = states_.find(batch.consumer_);
    if (entry == states_.end())
        throw std::logic_error("Update consumer is not registered");
    auto& state = entry->second;
    if (state.full && state.full_revision <= batch.revision_)
        state.full = false;
    for (auto pending = state.pending.begin(); pending != state.pending.end();)
    {
        if (pending->second <= batch.revision_)
            pending = state.pending.erase(pending);
        else
            ++pending;
    }
}

void ChangeTracker::Reset()
{
    std::lock_guard<std::mutex> lock(mutex_);
    generation_ = Advance();
    states_.clear();
}

bool UpdateBatch::FullUpdate() const noexcept
{
    return full_;
}

ConsumerId UpdateBatch::Consumer() const noexcept
{
    return consumer_;
}

std::uint64_t UpdateBatch::Revision() const noexcept
{
    return revision_;
}

}  // namespace spacemit_mapping
