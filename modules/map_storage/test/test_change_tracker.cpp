// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_change_tracker.cpp
 * @brief Verify consumer isolation, revisions and delayed acknowledgements.
 */

#include "spacemit_mapping/map_storage/change_tracker.h"
#include "map_storage_test_checks.h"

#include <iostream>
#include <new>
#include <thread>

namespace
{

using spacemit_mapping::ChangeTracker;
using spacemit_mapping::ConsumerId;
using spacemit_mapping::Index3D;
constexpr ConsumerId kFast = 1, kSlow = 2, kLate = 3;

void Initialize(ChangeTracker& tracker, ConsumerId consumer)
{
    const auto first = tracker.Snapshot(consumer);
    Require(first.FullUpdate(), "First read requires all live blocks");
    Throws<std::logic_error>([&] { first.GetBlocks(); });
    tracker.Acknowledge(first);
}

void PerConsumer()
{
    ChangeTracker tracker;
    tracker.MarkChanged({{0, 0, 0}});
    Initialize(tracker, kFast);
    Initialize(tracker, kSlow);
    tracker.MarkChanged({{1, 0, 0}, {-1, 0, 0}, {1, 0, 0}});
    const auto saved = tracker.Snapshot(kFast);
    Require(saved.GetBlocks() == std::vector<Index3D>{{-1, 0, 0}, {1, 0, 0}},
        "Unique updates are canonical xyz sorted");
    tracker.Acknowledge(saved);
    tracker.MarkChanged({{2, 0, 0}}, {kSlow, kLate});
    Require(tracker.Snapshot(kFast).GetBlocks().empty(),
        "Selective notification leaves other consumers unchanged");
    Require(tracker.Snapshot(kSlow).GetBlocks().size() == 3,
        "Slow consumer accumulates all its updates");
    Require(saved.GetBlocks().size() == 2, "Saved ticket owns stable data");
    Initialize(tracker, kLate);
    tracker.Forget({{-1, 0, 0}});
    Require(tracker.Snapshot(kSlow).GetBlocks().size() == 2,
        "Explicit cancellation removes pending block");
    tracker.MarkAll();
    Require(tracker.Snapshot(kFast).FullUpdate() && tracker.Snapshot(kSlow).FullUpdate(),
        "Full invalidation broadcasts");
}

void LateAcknowledgement()
{
    ChangeTracker tracker;
    Initialize(tracker, kFast);
    tracker.MarkChanged({{1, 0, 0}});
    const auto pending = tracker.Snapshot(kFast);
    // Producer runs after the consumer read, before its confirmation.
    std::thread producer([&] { tracker.MarkChanged({{1, 0, 0}, {2, 0, 0}}); });
    producer.join();
    tracker.Acknowledge(pending);
    Require(tracker.Snapshot(kFast).GetBlocks() == std::vector<Index3D>{{1, 0, 0}, {2, 0, 0}},
        "Late acknowledgement preserves new writes, including the same block");
    tracker.Acknowledge(pending);
    Require(tracker.Snapshot(kFast).GetBlocks().size() == 2,
        "Repeated old acknowledgement is idempotent");
    const auto before_all = tracker.Snapshot(kFast);
    tracker.MarkAll();
    tracker.Acknowledge(before_all);
    Require(tracker.Snapshot(kFast).FullUpdate(), "New full invalidation survives an older ticket");
    const auto full = tracker.Snapshot(kFast);
    tracker.MarkChanged({{3, 0, 0}});
    tracker.Acknowledge(full);
    const auto residual = tracker.Snapshot(kFast);
    Require(!residual.FullUpdate() && residual.GetBlocks() == std::vector<Index3D>{{3, 0, 0}},
        "Updates after a full ticket survive that ticket's confirmation");
}

void CapacityAndReset()
{
    ChangeTracker tracker(3);
    Initialize(tracker, kFast);
    tracker.MarkChanged({{1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    const auto three = tracker.Snapshot(kFast);
    Require(!three.FullUpdate() && three.GetBlocks().size() == 3, "Capacity is inclusive");
    tracker.MarkChanged({{4, 0, 0}});
    tracker.Acknowledge(three);
    Require(tracker.Snapshot(kFast).FullUpdate(),
        "Overflow requests full update instead of losing changes");
    const auto four = tracker.Snapshot(kFast);
    tracker.Acknowledge(four);
    Require(
        tracker.Snapshot(kFast).GetBlocks().empty(), "Full recovery returns to incremental mode");
    tracker.Reset();
    Throws<std::invalid_argument>([&] { tracker.Acknowledge(four); });
    Require(tracker.Snapshot(kFast).FullUpdate(), "Reset starts a new lazy epoch");
    ChangeTracker other;
    Throws<std::invalid_argument>([&] { other.Acknowledge(four); });
    Throws<std::invalid_argument>([] { ChangeTracker invalid(0); });
    // Exercise the original failure threshold as well as the small bounded case.
    ChangeTracker large;
    Initialize(large, kFast);
    std::vector<Index3D> blocks;
    for (int i = 0; i <= 100000; ++i)
        blocks.push_back({i, 0, 0});
    large.MarkChanged(blocks);
    Require(large.Snapshot(kFast).FullUpdate(), "100001 unique updates remain recoverable");
}

void SelectiveFull()
{
    ChangeTracker tracker;
    Initialize(tracker, kFast);
    Initialize(tracker, kSlow);
    tracker.MarkChanged({{1, 0, 0}});
    const auto older = tracker.Snapshot(kSlow);
    tracker.MarkAll({kSlow, kLate});
    tracker.Acknowledge(older);
    Require(tracker.Snapshot(kSlow).FullUpdate(),
        "Older ticket cannot acknowledge a targeted replacement");
    Require(tracker.Snapshot(kFast).GetBlocks() == std::vector<Index3D>{{1, 0, 0}},
        "Targeted replacement preserves another consumer's increment");
    const auto replacement = tracker.Snapshot(kSlow);
    tracker.MarkChanged({{2, 0, 0}}, {kSlow});
    tracker.Acknowledge(replacement);
    Require(tracker.Snapshot(kSlow).GetBlocks() == std::vector<Index3D>{{2, 0, 0}},
        "Write after targeted full ticket remains pending");
    tracker.MarkAll({});
    Require(tracker.Snapshot(kFast).FullUpdate() && tracker.Snapshot(kSlow).FullUpdate(),
        "Explicit empty full target list retains broadcast semantics");
}

void ReusedStorage()
{
    alignas(ChangeTracker) unsigned char storage[sizeof(ChangeTracker)];
    auto* first = new (storage) ChangeTracker;
    Initialize(*first, kFast);
    first->MarkChanged({{1, 0, 0}});
    const auto old = first->Snapshot(kFast);
    first->~ChangeTracker();
    auto* second = new (storage) ChangeTracker;
    second->Snapshot(kFast);
    second->MarkChanged({{42, 0, 0}});
    Throws<std::invalid_argument>([&] { second->Acknowledge(old); });
    Require(second->Snapshot(kFast).FullUpdate(),
        "Old same-address tracker ticket cannot cancel the replacement state");
    second->Acknowledge(second->Snapshot(kFast));
    second->MarkChanged({{43, 0, 0}});
    Require(second->Snapshot(kFast).GetBlocks() == std::vector<Index3D>{{43, 0, 0}},
        "Replacement tracker remains usable after rejecting an old identity");
    second->~ChangeTracker();
}

}  // namespace

int main()
{
    try
    {
        PerConsumer();
        LateAcknowledgement();
        CapacityAndReset();
        SelectiveFull();
        ReusedStorage();
        std::cout
            << "PASS per-consumer versions, late acknowledgements, bounded recovery and epochs\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
