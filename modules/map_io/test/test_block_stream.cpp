// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_block_stream.cpp
 * @brief Verify chunk ordering, transfer budgets and replica state.
 */

#include "spacemit_mapping/map_io/block_stream.h"
#include "spacemit_mapping/map_storage/layer_registry.h"

#include <cstring>
#include <iostream>
#include <stdexcept>

namespace
{
using spacemit_mapping::BlockLayer;
using spacemit_mapping::BlockQueue;
using spacemit_mapping::BlockUpdate;
using spacemit_mapping::CaptureAll;
using spacemit_mapping::CaptureLayer;
using spacemit_mapping::ChangeTracker;
using spacemit_mapping::ColorBlock;
using spacemit_mapping::DecodeLayerChunk;
using spacemit_mapping::DecodeLimits;
using spacemit_mapping::EncodeLayerChunk;
using spacemit_mapping::EsdfBlock;
using spacemit_mapping::FreespaceBlock;
using spacemit_mapping::Index3D;
using spacemit_mapping::IsStreamBlockExcluded;
using spacemit_mapping::kEmptyLayerChunkBytes;
using spacemit_mapping::LayerChunk;
using spacemit_mapping::LayerReceiver;
using spacemit_mapping::LayerRegistry;
using spacemit_mapping::LayerSender;
using spacemit_mapping::MeshBlock;
using spacemit_mapping::OccupancyBlock;
using spacemit_mapping::OccupancyLayer;
using spacemit_mapping::StreamFilter;
using spacemit_mapping::StreamRate;
using spacemit_mapping::TsdfBlock;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::Vector3f;

void Require(bool pass, const char* message)
{
    if (!pass)
        throw std::runtime_error(message);
}

template <class Action> void Rejects(Action action)
{
    try
    {
        action();
    }
    catch (const std::exception&)
    {
        return;
    }
    throw std::runtime_error("Invalid stream operation accepted");
}

void Queue()
{
    const std::vector<Index3D> line = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
    BlockQueue q;
    q.Add(line);
    q.Add(line);
    Require(q.Size() == 3, "Candidates must deduplicate");
    auto cost = [](Index3D) { return std::optional<std::size_t>(10); };
    Require(q.Take(100, 20, cost) == std::vector<Index3D>{{0, 0, 0}} && q.Size() == 2,
        "Strict budget equality must leave second block pending");
    Require(q.Take(100, 0, cost).empty() && q.Size() == 2, "Zero budget must preserve candidates");
    Require(q.Take(100, 21, cost).size() == 2 && q.Size() == 0,
        "Plus-one budget must drain two blocks");
    q.Add(line);
    Require(q.TakeCount(1) == std::vector<Index3D>{{0, 0, 0}}, "Oldest publication must win");
    q.ClearPending();
    q.Add({{9, 0, 0}, {0, 0, 0}});
    Require(q.TakeCount(1) == std::vector<Index3D>{{9, 0, 0}}, "Unpublished must beat published");
    q.Reset();
    q.Add(line);
    Require(q.Take(100, 100,
                [](Index3D i) -> std::optional<std::size_t>
                {
                    if (i.x == 0)
                        return {};
                    return 10;
                }).size() == 2 &&
            q.Size() == 0,
        "Missing costs must discard candidates");
    q.Add(line);
    Require(
        q.Take(100, 10, [](Index3D i) { return std::optional<std::size_t>(i.x == 0 ? 100 : 1); })
                .empty() &&
            q.Size() == 3,
        "Do not skip an oversized highest-priority block");
    q.ClearPending();
    q.Add(line);
    StreamFilter f;
    f.maximum_height_m = 1;
    Require(!IsStreamBlockExcluded({0, 0, 1}, 1, f) && IsStreamBlockExcluded({0, 0, 2}, 1, f),
        "Height uses strict block origin boundary");
    f = {};
    f.center_m = Vector3f{0.5F, 0.5F, 0.5F};
    f.radius_m = 1;
    Require(!IsStreamBlockExcluded({1, 0, 0}, 1, f) && IsStreamBlockExcluded({2, 0, 0}, 1, f),
        "Radius uses block centers and includes contact");
    Require(q.TakeCount(0, [&](Index3D i) { return IsStreamBlockExcluded(i, 1, f); }).empty() &&
            q.Size() == 2,
        "Exclusions discard permanently even at zero count");
    BlockQueue precise(1ULL << 24);
    precise.Add({{1, 0, 0}});
    precise.TakeCount(1);
    precise.Add({{0, 0, 0}});
    precise.TakeCount(1);
    precise.Add({{0, 0, 0}, {1, 0, 0}});
    Require(precise.TakeCount(1) == std::vector<Index3D>{{1, 0, 0}},
        "Publication priority must retain integer precision");
    BlockQueue overflow(std::numeric_limits<std::uint64_t>::max());
    overflow.Add(line);
    Rejects([&] { overflow.TakeCount(1); });
    Require(overflow.Size() == 3, "Overflow must fail before consuming candidates");
    StreamRate rate;
    const auto start = StreamRate::Clock::time_point{};
    Require(rate.ByteBudget("depth", 1, start) == 125000, "First rate must be one Hz");
    Require(rate.ByteBudget("depth", 1, start + std::chrono::milliseconds(100)) == 12500,
        "Ten Hz bandwidth mismatch");
    Require(rate.ByteBudget("depth", 1, start + std::chrono::milliseconds(200)) == 12500,
        "Mean interval rate mismatch");
    Require(rate.ByteBudget("other", 1, start) == 125000, "Rates must be independent by name");
    Require(rate.ByteBudget("fast", 1, start) == 125000 &&
            rate.ByteBudget("fast", 1, start + std::chrono::milliseconds(1)) == 1250,
        "Rate must clamp to one hundred Hz");
    Rejects([&] { rate.ByteBudget("depth", 1, start); });
    Require(rate.ByteBudget("zero", 0, start) == 0 &&
            rate.ByteBudget("unlimited", -1, start) == std::numeric_limits<std::size_t>::max(),
        "Zero/unlimited bandwidth mismatch");
}

template <class Block> void Fill(Block& b)
{
    if constexpr (std::is_same_v<Block, TsdfBlock>)
    {
        b.distance_m[511] = 0.125F;
        b.weight[511] = 2;
        b.red[511] = 73;
        b.color_weight[511] = 3;
    }
    else if constexpr (std::is_same_v<Block, OccupancyBlock>)
        b.log_odds[511] = 2.5F;
    else if constexpr (std::is_same_v<Block, ColorBlock>)
        b.voxels[511] = {{7, 19, 83}, 3};
    else if constexpr (std::is_same_v<Block, FreespaceBlock>)
    {
        b.last_occupied_timestamp_ms[511] = 1234567890123LL;
        b.consecutive_occupancy_duration_ms[511] = 234;
        b.high_confidence[511] = 255;
    }
    else if constexpr (std::is_same_v<Block, EsdfBlock>)
    {
        b.squared_distance_vox[511] = 2.25F;
        b.parent_x[511] = -32768;
        b.parent_y[511] = 32767;
        b.site[511] = 1;
    }
    else
    {
        b.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
        b.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
        b.colors = {{7, 9, 83}, {3, 4, 5}, {7, 8, 9}};
        b.triangles = {0, 1, 2};
    }
}

template <class Block> void EqualBlock(const Block& a, const Block& b)
{
    if constexpr (std::is_same_v<Block, ColorBlock>)
        for (int i = 0; i < 512; ++i)
            Require(
                a.voxels[i].color == b.voxels[i].color && a.voxels[i].weight == b.voxels[i].weight,
                "Streamed color fields differ");
    else if constexpr (std::is_same_v<Block, MeshBlock>)
        Require(a.vertices.size() == b.vertices.size() && a.normals.size() == b.normals.size() &&
                a.colors == b.colors && a.triangles == b.triangles &&
                std::memcmp(a.vertices.data(), b.vertices.data(),
                    a.vertices.size() * sizeof(Vector3f)) == 0 &&
                std::memcmp(
                    a.normals.data(), b.normals.data(), a.normals.size() * sizeof(Vector3f)) == 0,
            "Streamed mesh fields differ");
    else
        Require(std::memcmp(&a, &b, sizeof(Block)) == 0, "Streamed block semantic arrays differ");
}

template <class Block> void TypedRoundtrip()
{
    BlockLayer<Block> source(0.125F), destination(0.125F);
    Fill(source.Allocate({-2, 1, 3}));
    Require(std::get<std::vector<BlockUpdate<Block>>>(
                CaptureLayer(source, std::vector<Index3D>{}).blocks)
                .empty(),
        "Explicit empty selection must remain empty");
    LayerSender sender(7);
    sender.Begin(CaptureAll(source), 1);
    LayerReceiver<Block> receiver(destination, 7);
    Require(!sender.Next(0) && !sender.IsComplete() && destination.Size() == 0,
        "Zero budget must not emit full map");
    auto bytes = sender.Next(std::numeric_limits<std::size_t>::max());
    Require(bytes && sender.Next(0) == bytes, "Retry must retain exact owning packet");
    const auto chunk = DecodeLayerChunk(*bytes);
    Require(chunk.first && chunk.last && chunk.replacement, "Single full packet flags differ");
    Require(receiver.Apply(*bytes) && !receiver.Apply(*bytes),
        "Latest packet retry must be idempotent");
    EqualBlock(*source.Find({-2, 1, 3}), *destination.Find({-2, 1, 3}));
    Rejects([&] { sender.Acknowledge(1, 1); });
    sender.Acknowledge(1, 0);
    Require(sender.IsComplete(), "Last acknowledgement must finish transfer");
    source.Clear();
    sender.Begin(CaptureLayer(source, {{-2, 1, 3}}), 2);
    StreamFilter excluding;
    excluding.maximum_height_m = 0.25F;
    bytes = sender.Next(100, excluding);
    Require(bytes && bytes->size() == kEmptyLayerChunkBytes + 13,
        "Tombstone must omit its block payload and bypass exclusion");
    receiver.Apply(*bytes);
    sender.Acknowledge(2, 0);
    Require(destination.Size() == 0, "Delta deletion left stale block");
    Fill(source.Allocate({-2, 1, 3}));
    sender.Begin(CaptureLayer(source, {{-2, 1, 3}}), 3);
    bytes = sender.Next(100000);
    receiver.Apply(*bytes);
    sender.Acknowledge(3, 0);
    Require(destination.Size() == 1, "Deleted key must support reconstruction");
    sender.Begin(CaptureAll(BlockLayer<Block>(0.125F)), 4);
    bytes = sender.Next(kEmptyLayerChunkBytes + 1);
    Require(bytes && bytes->size() == kEmptyLayerChunkBytes,
        "Empty replacement must be a bounded control packet");
    receiver.Apply(*bytes);
    sender.Acknowledge(4, 0);
    Require(destination.Size() == 0, "Empty full must clear only at completed replacement");
}

void Roundtrip()
{
    TypedRoundtrip<TsdfBlock>();
    TypedRoundtrip<OccupancyBlock>();
    TypedRoundtrip<ColorBlock>();
    TypedRoundtrip<FreespaceBlock>();
    TypedRoundtrip<EsdfBlock>();
    TypedRoundtrip<MeshBlock>();
    LayerRegistry registry(0.125F);
    auto* tsdf = registry.Add<TsdfLayer>();
    auto* occupancy = registry.Add<OccupancyLayer>();
    Fill(tsdf->Allocate({1, 2, 3}));
    Fill(occupancy->Allocate({4, 5, 6}));
    LayerSender a(1), b(2);
    a.Begin(CaptureAll(*tsdf), 1);
    b.Begin(CaptureAll(*occupancy), 1);
    Require(DecodeLayerChunk(*a.Next(100000)).channel == 1 &&
            DecodeLayerChunk(*b.Next(100000)).channel == 2,
        "Registered layers must use independent channels");
}

void Delivery()
{
    OccupancyLayer source(0.125F), target(0.125F);
    source.Allocate({0, 0, 0}).log_odds[0] = 1;
    source.Allocate({1, 0, 0}).log_odds[0] = 2;
    target.Allocate({9, 9, 9});
    ChangeTracker tracker(2);
    const auto initial = tracker.Snapshot(16);
    tracker.Acknowledge(tracker.Snapshot(17));
    LayerSender sender(3);
    sender.Begin(CaptureLayer(source, initial), 1);
    LayerReceiver<OccupancyBlock> receiver(target, 3);
    constexpr std::size_t kBudget = 67 + 13 + 2048;
    Require(!sender.Next(kBudget), "Exact encoded byte budget must not send a block");
    auto first = sender.Next(kBudget + 1);
    receiver.Apply(*first);
    Require(target.Contains({9, 9, 9}) && target.Size() == 1,
        "Incomplete full must keep original target visible");
    Rejects([&] { sender.CompletedTicket(); });
    sender.Acknowledge(1, 0);
    auto second = sender.Next(kBudget + 1);
    Require(DecodeLayerChunk(*second).last, "Second full fragment must finish two-block transfer");
    source.Find({0, 0, 0})->log_odds[0] = 4;
    tracker.MarkChanged({{0, 0, 0}});
    receiver.Apply(*second);
    Require(!target.Contains({9, 9, 9}) && target.Size() == 2 &&
            target.Find({0, 0, 0})->log_odds[0] == 1,
        "Full replacement lost earlier fragment or snapshot ownership");
    sender.Acknowledge(1, 1);
    tracker.Acknowledge(sender.CompletedTicket());
    const auto pending = tracker.Snapshot(16);
    Require(!pending.FullUpdate() && pending.GetBlocks() == std::vector<Index3D>{{0, 0, 0}},
        "Old transfer acknowledgement lost a later same-key write");
    Require(tracker.Snapshot(17).GetBlocks() == pending.GetBlocks(),
        "Confirming one consumer changed another");
    sender.Begin(CaptureLayer(source, pending), 2);
    auto delta = sender.Next(100000);
    receiver.Apply(*delta);
    sender.Acknowledge(2, 0);
    tracker.Acknowledge(sender.CompletedTicket());
    Require(target.Find({0, 0, 0})->log_odds[0] == 4, "Later same-key update did not arrive");
    tracker.MarkChanged({{1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    const auto full = tracker.Snapshot(16);
    Require(full.FullUpdate(), "Capacity overflow must require full replacement");
    sender.Begin(CaptureLayer(source, full), 3);
    auto abandoned = sender.Next(kBudget + 1);
    receiver.Apply(*abandoned);
    sender.Abort();
    Rejects([&] { sender.CompletedTicket(); });
    Require(tracker.Snapshot(16).FullUpdate(), "Abort confirmed undelivered updates");
    sender.Begin(CaptureLayer(source, tracker.Snapshot(16)), 4);
    while (!sender.IsComplete())
    {
        auto packet = sender.Next(kBudget + 1);
        const auto c = DecodeLayerChunk(*packet);
        receiver.Apply(*packet);
        sender.Acknowledge(c.transfer, c.sequence);
    }
    tracker.Acknowledge(sender.CompletedTicket());
    Require(tracker.Snapshot(16).GetBlocks().empty() && receiver.IsComplete(),
        "Restarted full did not complete and confirm");
}

void Malformed()
{
    OccupancyLayer source(0.125F), target(0.125F);
    Fill(source.Allocate({0, 0, 0}));
    target.Allocate({9, 9, 9});
    LayerSender sender(1);
    sender.Begin(CaptureAll(source), 1);
    auto packet = sender.Next(100000);
    auto good = DecodeLayerChunk(*packet);
    LayerReceiver<OccupancyBlock> receiver(target, 1);
    auto bad = *packet;
    bad.back() ^= 1;
    Rejects([&] { receiver.Apply(bad); });
    Require(target.Contains({9, 9, 9}), "Corrupt packet changed target");
    auto changed = good;
    changed.channel = 2;
    Rejects([&] { receiver.Apply(EncodeLayerChunk(changed)); });
    changed = good;
    changed.voxel_size_m = 0.25F;
    Rejects([&] { receiver.Apply(EncodeLayerChunk(changed)); });
    changed = good;
    changed.first = false;
    changed.sequence = 1;
    Rejects([&] { receiver.Apply(EncodeLayerChunk(changed)); });
    DecodeLimits limits;
    limits.maximum_blocks = 0;
    Rejects([&] { DecodeLayerChunk(*packet, limits); });
    limits = {};
    limits.maximum_decoded_bytes = 1;
    Rejects([&] { DecodeLayerChunk(*packet, limits); });
    limits = {};
    limits.maximum_file_bytes = 32;
    Rejects([&] { DecodeLayerChunk(*packet, limits); });
    receiver.Apply(*packet);
    changed = good;
    std::get<std::vector<BlockUpdate<OccupancyBlock>>>(changed.blocks)[0].block.log_odds[0] = 8;
    Rejects([&] { receiver.Apply(EncodeLayerChunk(changed)); });
    Require(
        target.Find({0, 0, 0})->log_odds[0] == 0 && target.Find({0, 0, 0})->log_odds[511] == 2.5F,
        "Same-sequence changed retry overwrote target");
    LayerChunk mesh{0.125F, 1, 1, 0, true, true, true,
        std::vector<BlockUpdate<MeshBlock>>{{{0, 0, 0}, {}, false}}};
    auto& m = std::get<std::vector<BlockUpdate<MeshBlock>>>(mesh.blocks)[0].block;
    m.vertices = {{0, 0, 0}};
    m.triangles = {0, 1, 0};
    Rejects([&] { EncodeLayerChunk(mesh); });
    auto snapshot = CaptureAll(source);
    std::get<std::vector<BlockUpdate<OccupancyBlock>>>(snapshot.blocks)
        .push_back(std::get<std::vector<BlockUpdate<OccupancyBlock>>>(snapshot.blocks)[0]);
    LayerSender duplicate(1);
    Rejects([&] { duplicate.Begin(std::move(snapshot), 1); });
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Choose stream test group");
        const std::string group = argv[1];
        if (group == "queue")
            Queue();
        else if (group == "roundtrip")
            Roundtrip();
        else if (group == "delivery")
            Delivery();
        else if (group == "malformed")
            Malformed();
        else
            throw std::invalid_argument("Unknown stream test group");
        std::cout << "PASS block stream " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
