// SPDX-License-Identifier: Apache-2.0
/**
 * @file block_stream.h
 * @brief Transfer ordered layer updates in bounded chunks.
 */

#ifndef BLOCK_STREAM_H
#define BLOCK_STREAM_H

#include "spacemit_mapping/map_io/archive.h"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>

namespace spacemit_mapping
{

using BlockRecords =
    std::variant<std::vector<BlockUpdate<TsdfBlock>>, std::vector<BlockUpdate<OccupancyBlock>>,
        std::vector<BlockUpdate<ColorBlock>>, std::vector<BlockUpdate<FreespaceBlock>>,
        std::vector<BlockUpdate<EsdfBlock>>, std::vector<BlockUpdate<MeshBlock>>>;

struct LayerSnapshot
{
    float voxel_size_m = 0;
    bool replacement = false;
    BlockRecords blocks;
    std::optional<UpdateBatch> ticket;  // Process-local; never encoded.
};

template <class Block>
LayerSnapshot CaptureLayer(const BlockLayer<Block>& layer, const std::vector<Index3D>& indices)
{
    return {layer.GetVoxelSize(), false, layer.CopyUpdates(indices), std::nullopt};
}

template <class Block> LayerSnapshot CaptureAll(const BlockLayer<Block>& layer)
{
    auto indices = layer.GetIndices();
    std::sort(indices.begin(), indices.end());
    auto result = CaptureLayer(layer, indices);
    result.replacement = true;
    return result;
}

template <class Block>
LayerSnapshot CaptureLayer(const BlockLayer<Block>& layer, const UpdateBatch& ticket)
{
    auto result = ticket.FullUpdate() ? CaptureAll(layer) : CaptureLayer(layer, ticket.GetBlocks());
    result.ticket = ticket;
    return result;
}

struct StreamFilter
{
    std::optional<float> maximum_height_m;
    std::optional<Vector3f> center_m;
    std::optional<float> radius_m;
};

// Return true when the configured height or radial filter excludes this block.
bool IsStreamBlockExcluded(Index3D index, float block_size_m, const StreamFilter& filter);

class BlockQueue
{
public:
    using Cost = std::function<std::optional<std::size_t>(Index3D)>;
    using Exclude = std::function<bool(Index3D)>;
    explicit BlockQueue(std::uint64_t first_publication = 0);
    void Add(const std::vector<Index3D>& indices);
    std::size_t Size() const noexcept;
    void ClearPending() noexcept;
    void Reset() noexcept;
    // Select pending indices within the count and byte budgets. Cost returns the encoded size of
    // one block, and exclude can suppress individual indices.
    std::vector<Index3D> Take(
        std::size_t count, std::size_t bytes, const Cost& cost, const Exclude& exclude = {});
    std::vector<Index3D> TakeCount(std::size_t count, const Exclude& exclude = {});

private:
    std::set<Index3D> pending_;
    std::map<Index3D, std::uint64_t> published_;
    std::uint64_t publication_ = 0;
};

class StreamRate
{
public:
    using Clock = std::chrono::steady_clock;
    // Use elapsed time on a steady clock to estimate the byte allowance for a named stream.
    std::size_t ByteBudget(
        const std::string& name, int megabits_per_second, Clock::time_point now = Clock::now());
    void Reset() noexcept;

private:
    struct Sample
    {
        std::optional<Clock::time_point> previous;
        double seconds = 0;
        std::uint64_t intervals = 0;
    };

    std::map<std::string, Sample> rates_;
};

struct LayerChunk
{
    float voxel_size_m = 0;
    std::uint32_t channel = 0;
    std::uint64_t transfer = 0, sequence = 0;
    bool replacement = false, first = true, last = true;
    BlockRecords blocks;
};

// Versioned envelope and layer packet metadata before any block payload.
inline constexpr std::size_t kEmptyLayerChunkBytes = 67;
std::vector<std::uint8_t> EncodeLayerChunk(const LayerChunk& chunk);
LayerChunk DecodeLayerChunk(const std::vector<std::uint8_t>& bytes, DecodeLimits limits = {});

class LayerSender
{
public:
    explicit LayerSender(std::uint32_t channel);
    // Start an ordered transfer from an owning snapshot with a nonzero transfer ID.
    void Begin(LayerSnapshot snapshot, std::uint64_t transfer);
    // Return the outstanding packet again on retry. A matching acknowledgement advances the
    // sequence.
    std::shared_ptr<const std::vector<std::uint8_t>> Next(
        std::size_t maximum_bytes, const StreamFilter& filter = {});
    // Reject any transfer or sequence number that does not identify the outstanding packet.
    void Acknowledge(std::uint64_t transfer, std::uint64_t sequence);
    bool IsComplete() const noexcept;
    // Borrow the captured ticket after delivery. Throws if incomplete or captured without a
    // ticket.
    const UpdateBatch& CompletedTicket() const;
    // Discard pending delivery without acknowledging source changes.
    void Abort() noexcept;

private:
    std::uint32_t channel_;
    std::uint64_t transfer_ = 0, sequence_ = 0;
    std::optional<std::size_t> kind_;
    bool active_ = false, finished_ = false, in_flight_last_ = false;
    BlockQueue queue_;
    std::optional<LayerSnapshot> snapshot_;
    std::map<Index3D, std::size_t> lookup_;
    std::shared_ptr<const std::vector<std::uint8_t>> in_flight_;
};

template <class Block> class LayerReceiver
{
public:
    LayerReceiver(BlockLayer<Block>& destination, std::uint32_t channel)
        : destination_(destination), channel_(channel)
    {
    }

    // False means an identical retry of the latest accepted packet.
    bool Apply(const std::vector<std::uint8_t>& bytes, DecodeLimits limits = {})
    {
        auto chunk = DecodeLayerChunk(bytes, limits);
        if (chunk.channel != channel_ || chunk.voxel_size_m != destination_.GetVoxelSize() ||
            !std::holds_alternative<std::vector<BlockUpdate<Block>>>(chunk.blocks))
            throw std::invalid_argument("Layer packet channel, resolution or block type differs");
        if (bytes == last_bytes_)
            return false;
        if (chunk.transfer < transfer_ || (chunk.transfer == transfer_ && finished_))
            throw std::invalid_argument("Stale or changed completed layer packet");
        if (chunk.transfer > transfer_)
        {
            if (!chunk.first || (staged_ && !chunk.replacement))
                throw std::invalid_argument(
                    "New layer transfer must begin; incomplete replacement requires replacement");
            auto replacement = chunk.replacement
                ? std::make_unique<BlockLayer<Block>>(destination_.GetVoxelSize())
                : nullptr;
            staged_ = std::move(replacement);
            transfer_ = chunk.transfer;
            sequence_ = 0;
            replacement_ = chunk.replacement;
            finished_ = false;
        }
        if (chunk.sequence != sequence_ || chunk.first != (sequence_ == 0) ||
            chunk.replacement != replacement_ ||
            (!chunk.last && sequence_ == std::numeric_limits<std::uint64_t>::max()))
            throw std::invalid_argument("Layer packet sequence or replacement flags differ");
        auto receipt = bytes;  // Allocate before changing the destination.
        auto& target = staged_ ? *staged_ : destination_;
        target.ApplyUpdates(std::get<std::vector<BlockUpdate<Block>>>(chunk.blocks));
        if (chunk.last)
        {
            if (staged_)
            {
                destination_ = std::move(*staged_);
                staged_.reset();
            }
            finished_ = true;
        }
        else
            ++sequence_;
        last_bytes_ = std::move(receipt);
        return true;
    }

    bool IsComplete() const noexcept { return finished_; }

private:
    BlockLayer<Block>& destination_;
    std::uint32_t channel_;
    std::uint64_t transfer_ = 0, sequence_ = 0;
    bool replacement_ = false, finished_ = false;
    std::unique_ptr<BlockLayer<Block>> staged_;
    std::vector<std::uint8_t> last_bytes_;
};

}  // namespace spacemit_mapping

#endif  // BLOCK_STREAM_H
