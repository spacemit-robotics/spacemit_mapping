// SPDX-License-Identifier: Apache-2.0
/**
 * @file change_tracker.h
 * @brief Track pending block revisions and acknowledgements for independent consumers.
 */

#ifndef CHANGE_TRACKER_H
#define CHANGE_TRACKER_H

#include "spacemit_mapping/core/types.h"

#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace spacemit_mapping
{

using ConsumerId = std::uint32_t;
class ChangeTracker;

// Owning snapshot and acknowledgement ticket for one tracker/consumer epoch.
class UpdateBatch
{
public:
    bool FullUpdate() const noexcept;
    ConsumerId Consumer() const noexcept;
    std::uint64_t Revision() const noexcept;
    const std::vector<Index3D>& GetBlocks() const;

private:
    friend class ChangeTracker;
    UpdateBatch(std::shared_ptr<const char> owner, ConsumerId consumer, std::uint64_t generation,
        std::uint64_t revision, bool full, std::vector<Index3D> blocks);
    std::shared_ptr<const char> owner_;
    ConsumerId consumer_;
    std::uint64_t generation_, revision_;
    bool full_;
    std::vector<Index3D> blocks_;
};

class ChangeTracker
{
public:
    // Keep at most maximum_pending_blocks per consumer before requiring a full update.
    explicit ChangeTracker(std::size_t maximum_pending_blocks = 100000);
    ChangeTracker(const ChangeTracker&) = delete;
    ChangeTracker& operator=(const ChangeTracker&) = delete;
    // Empty consumer list broadcasts to all initialized consumers.
    void MarkChanged(
        const std::vector<Index3D>& blocks, const std::vector<ConsumerId>& consumers = {});
    void MarkAll();
    // Empty list broadcasts; nonempty list preserves all other consumer states.
    void MarkAll(const std::vector<ConsumerId>& consumers);
    // Cancellation only. To deliver removals, MarkChanged and copy tombstones.
    void Forget(const std::vector<Index3D>& blocks);
    // Capture pending revisions for one consumer. A new consumer starts with a full update.
    UpdateBatch Snapshot(ConsumerId consumer);
    // Clear only changes at or before the batch revision; retain later writes.
    void Acknowledge(const UpdateBatch& batch);
    // Drop consumer state and invalidate outstanding acknowledgement tickets.
    void Reset();

private:
    struct State
    {
        bool full = true;
        std::uint64_t full_revision = 0;
        std::unordered_map<Index3D, std::uint64_t, Index3DHash> pending;
    };

    std::uint64_t Advance();
    void Insert(State& state, const std::vector<Index3D>& blocks, std::uint64_t revision);
    std::mutex mutex_;
    std::shared_ptr<const char> identity_;
    std::size_t maximum_pending_;
    std::uint64_t revision_ = 0;
    std::uint64_t generation_ = 0;
    std::map<ConsumerId, State> states_;
};

}  // namespace spacemit_mapping

#endif  // CHANGE_TRACKER_H
