// SPDX-License-Identifier: Apache-2.0
/**
 * @file block_stream.cpp
 * @brief Transfer ordered layer updates in bounded chunks.
 */

#include "spacemit_mapping/map_io/block_stream.h"
#include "envelope.h"

#include <cmath>

namespace spacemit_mapping
{
namespace
{
constexpr std::array<std::uint8_t, 8> kMagic = {'R', 'M', 'A', 'P', 'B', 'L', 'K', 'S'};

void ValidateMesh(const MeshBlock& block)
{
    if ((!block.normals.empty() && block.normals.size() != block.vertices.size()) ||
        (!block.colors.empty() && block.colors.size() != block.vertices.size()) ||
        block.triangles.size() % 3 != 0)
        throw std::invalid_argument("Streamed mesh attributes or triangle shape differ");
    for (auto index : block.triangles)
        if (index < 0 || static_cast<std::size_t>(index) >= block.vertices.size())
            throw std::invalid_argument("Streamed mesh references an absent vertex");
}

void ValidateChunk(const LayerChunk& chunk)
{
    TsdfLayer resolution(chunk.voxel_size_m);
    if (chunk.transfer == 0 || chunk.first != (chunk.sequence == 0))
        throw std::invalid_argument("Layer transfer must be nonzero and begin at sequence zero");
    std::visit(
        [](const auto& updates)
        {
            using Block = std::decay_t<decltype(updates.front().block)>;
            if constexpr (std::is_same_v<Block, MeshBlock>)
                for (const auto& update : updates)
                    if (!update.removed)
                        ValidateMesh(update.block);
        },
        chunk.blocks);
}

template <class Block> std::vector<BlockUpdate<Block>> ReadRecords(detail::Reader& reader)
{
    const auto count = reader.ReadObject<std::uint64_t>();
    reader.AllocateElements<BlockUpdate<Block>>(count, 13, true);
    std::vector<BlockUpdate<Block>> updates;
    updates.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i)
    {
        BlockUpdate<Block> update;
        reader(update.index, update.removed);
        if (!update.removed)
            reader(update.block);
        updates.push_back(std::move(update));
    }
    return updates;
}

std::size_t CheckedCost(std::size_t current, std::size_t count, std::size_t unit)
{
    if (count > (std::numeric_limits<std::size_t>::max() - current) / unit)
        throw std::overflow_error("Encoded stream size is not representable");
    return current + count * unit;
}

template <class Block> std::size_t RecordSize(const BlockUpdate<Block>& update)
{
    if (update.removed)
        return 13;
    if constexpr (std::is_same_v<Block, MeshBlock>)
    {
        const auto& b = update.block;
        std::size_t cost = 13 + 32;
        cost = CheckedCost(cost, b.vertices.size(), 12);
        cost = CheckedCost(cost, b.normals.size(), 12);
        cost = CheckedCost(cost, b.colors.size(), 3);
        return CheckedCost(cost, b.triangles.size(), 4);
    }
    else
        return 13 + detail::MinimumWireSize<Block>();
}
}  // namespace

bool IsStreamBlockExcluded(Index3D index, float size, const StreamFilter& filter)
{
    if (!(size > 0) || !std::isfinite(size) ||
        (filter.maximum_height_m && !std::isfinite(*filter.maximum_height_m)) ||
        (filter.radius_m && !std::isfinite(*filter.radius_m)) ||
        (filter.center_m &&
            (!std::isfinite(filter.center_m->x) || !std::isfinite(filter.center_m->y) ||
                !std::isfinite(filter.center_m->z))))
        throw std::invalid_argument(
            "Stream exclusion parameters must be finite with positive block size");
    if (filter.maximum_height_m && *filter.maximum_height_m > 0 &&
        index.z * size > *filter.maximum_height_m)
        return true;
    if (filter.center_m && filter.radius_m && *filter.radius_m > 0)
    {
        const auto c = *filter.center_m;
        const float x = (index.x + 0.5F) * size - c.x, y = (index.y + 0.5F) * size - c.y,
                    z = (index.z + 0.5F) * size - c.z;
        return x * x + y * y + z * z > (*filter.radius_m) * (*filter.radius_m);
    }
    return false;
}

void BlockQueue::Add(const std::vector<Index3D>& indices)
{
    pending_.insert(indices.begin(), indices.end());
}

std::vector<Index3D> BlockQueue::Take(
    std::size_t count, std::size_t bytes, const Cost& cost, const Exclude& exclude)
{
    if (publication_ == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("Stream publication counter exhausted");
    std::vector<Index3D> order;
    for (auto it = pending_.begin(); it != pending_.end();)
    {
        if (exclude && exclude(*it))
            it = pending_.erase(it);
        else
        {
            order.push_back(*it);
            ++it;
        }
    }
    std::sort(order.begin(), order.end(),
        [&](Index3D a, Index3D b)
        {
            const auto left = published_.find(a), right = published_.find(b);
            if ((left == published_.end()) != (right == published_.end()))
                return left == published_.end();
            if (left != published_.end() && left->second != right->second)
                return left->second < right->second;
            return a < b;
        });
    std::vector<Index3D> selected;
    std::size_t used = 0;
    for (auto index : order)
    {
        if (selected.size() == count)
            break;
        const auto size = cost(index);
        if (!size)
        {
            pending_.erase(index);
            continue;
        }
        if (used >= bytes || *size >= bytes - used)
            break;
        used += *size;
        selected.push_back(index);
        pending_.erase(index);
        published_[index] = publication_;
    }
    ++publication_;
    return selected;
}

std::vector<Index3D> BlockQueue::TakeCount(std::size_t count, const Exclude& exclude)
{
    return Take(
        count, std::numeric_limits<std::size_t>::max(),
        [](Index3D) { return std::optional<std::size_t>(0); }, exclude);
}

std::size_t StreamRate::ByteBudget(const std::string& name, int mbps, Clock::time_point now)
{
    auto& state = rates_[name];
    if (state.previous)
    {
        if (now < *state.previous || state.intervals == std::numeric_limits<std::uint64_t>::max())
            throw std::invalid_argument(
                "Stream clock must be monotonic with representable interval count");
        const long double delta =
            std::chrono::duration<long double>(now.time_since_epoch()).count() -
            std::chrono::duration<long double>(state.previous->time_since_epoch()).count();
        state.seconds += static_cast<double>(delta);
        ++state.intervals;
    }
    state.previous = now;
    const float hz = static_cast<float>(std::clamp(state.intervals == 0 || !(state.seconds > 0)
            ? 0.0
            : static_cast<double>(state.intervals) / state.seconds,
        1.0, 100.0));
    if (mbps < 0)
        return std::numeric_limits<std::size_t>::max();
    const float budget = static_cast<float>(mbps) / hz * 125000.0F;
    if (static_cast<long double>(budget) >=
        static_cast<long double>(std::numeric_limits<std::size_t>::max()))
        return std::numeric_limits<std::size_t>::max();
    return static_cast<std::size_t>(budget);
}

std::vector<std::uint8_t> EncodeLayerChunk(const LayerChunk& chunk)
{
    ValidateChunk(chunk);
    detail::Writer payload;
    payload(chunk.voxel_size_m, chunk.channel, chunk.transfer, chunk.sequence, chunk.replacement,
        chunk.first, chunk.last);
    std::visit(
        [&](const auto& updates)
        {
            payload(static_cast<std::uint64_t>(updates.size()));
            for (const auto& update : updates)
            {
                payload(update.index, update.removed);
                if (!update.removed)
                    payload(update.block);
            }
        },
        chunk.blocks);
    return detail::Envelope(
        kMagic, static_cast<std::uint8_t>(chunk.blocks.index() + 1), payload.bytes);
}

LayerChunk DecodeLayerChunk(const std::vector<std::uint8_t>& bytes, DecodeLimits limits)
{
    const auto kind = detail::CheckEnvelope(kMagic, bytes, limits);
    detail::Reader reader(bytes.data() + 32, bytes.size() - 32, limits);
    LayerChunk result;
    reader(result.voxel_size_m, result.channel, result.transfer, result.sequence,
        result.replacement, result.first, result.last);
    switch (kind)
    {
    case 1:
        result.blocks = ReadRecords<TsdfBlock>(reader);
        break;
    case 2:
        result.blocks = ReadRecords<OccupancyBlock>(reader);
        break;
    case 3:
        result.blocks = ReadRecords<ColorBlock>(reader);
        break;
    case 4:
        result.blocks = ReadRecords<FreespaceBlock>(reader);
        break;
    case 5:
        result.blocks = ReadRecords<EsdfBlock>(reader);
        break;
    case 6:
        result.blocks = ReadRecords<MeshBlock>(reader);
        break;
    default:
        throw std::invalid_argument("Unknown streamed layer type");
    }
    if (reader.Remaining() != 0)
        throw std::invalid_argument("Layer packet has trailing bytes");
    ValidateChunk(result);
    return result;
}

void LayerSender::Begin(LayerSnapshot snapshot, std::uint64_t transfer)
{
    if (active_ || transfer == 0 || transfer <= transfer_ ||
        (kind_ && *kind_ != snapshot.blocks.index()))
        throw std::invalid_argument(
            "Layer sender needs a completed/aborted transfer and increasing same-kind identifier");
    TsdfLayer resolution(snapshot.voxel_size_m);
    std::map<Index3D, std::size_t> lookup;
    std::vector<Index3D> indices;
    std::visit(
        [&](const auto& updates)
        {
            for (std::size_t i = 0; i < updates.size(); ++i)
            {
                if (!lookup.emplace(updates[i].index, i).second)
                    throw std::invalid_argument("Layer capture contains duplicate indices");
                indices.push_back(updates[i].index);
            }
        },
        snapshot.blocks);
    auto queue = queue_;
    queue.ClearPending();
    queue.Add(indices);
    queue_ = std::move(queue);
    lookup_ = std::move(lookup);
    kind_ = snapshot.blocks.index();
    snapshot_ = std::move(snapshot);
    transfer_ = transfer;
    sequence_ = 0;
    active_ = true;
    finished_ = false;
    in_flight_.reset();
}

std::shared_ptr<const std::vector<std::uint8_t>> LayerSender::Next(
    std::size_t bytes, const StreamFilter& filter)
{
    if (in_flight_)
        return in_flight_;
    if (!active_)
    {
        if (finished_)
            return {};
        throw std::logic_error("Layer sender has no active transfer");
    }
    if (bytes <= kEmptyLayerChunkBytes)
        return {};
    (void)IsStreamBlockExcluded({}, snapshot_->voxel_size_m * kVoxelsPerSide, filter);
    auto queue = queue_;
    std::shared_ptr<const std::vector<std::uint8_t>> packet;
    std::visit(
        [&](const auto& updates)
        {
            const auto find = [&](Index3D index) -> const auto&
            { return updates.at(lookup_.at(index)); };
            const auto selected = queue.Take(
                std::numeric_limits<std::size_t>::max(), bytes - kEmptyLayerChunkBytes,
                [&](Index3D index) { return std::optional<std::size_t>(RecordSize(find(index))); },
                [&](Index3D index)
                {
                    return !find(index).removed &&
                        IsStreamBlockExcluded(
                            index, snapshot_->voxel_size_m * kVoxelsPerSide, filter);
                });
            if (selected.empty() && queue.Size() != 0)
                return;
            std::decay_t<decltype(updates)> chosen;
            chosen.reserve(selected.size());
            for (auto index : selected)
                chosen.push_back(find(index));
            LayerChunk chunk{snapshot_->voxel_size_m, channel_, transfer_, sequence_,
                snapshot_->replacement, sequence_ == 0, queue.Size() == 0, std::move(chosen)};
            auto encoded = EncodeLayerChunk(chunk);
            if (encoded.size() >= bytes)
                throw std::logic_error("Encoded stream cost exceeds selected budget");
            if (!chunk.last && sequence_ == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("Layer sequence exhausted");
            packet = std::make_shared<const std::vector<std::uint8_t>>(std::move(encoded));
            in_flight_last_ = chunk.last;
        },
        snapshot_->blocks);
    if (packet)
    {
        queue_ = std::move(queue);
        in_flight_ = packet;
    }
    return packet;
}

void LayerSender::Acknowledge(std::uint64_t transfer, std::uint64_t sequence)
{
    if (!in_flight_ || transfer != transfer_ || sequence != sequence_)
        throw std::invalid_argument("Layer acknowledgement does not match the outstanding packet");
    in_flight_.reset();
    if (in_flight_last_)
    {
        active_ = false;
        finished_ = true;
    }
    else
        ++sequence_;
}

const UpdateBatch& LayerSender::CompletedTicket() const
{
    if (!finished_ || !snapshot_ || !snapshot_->ticket)
        throw std::logic_error("Layer ticket is unavailable before complete delivery");
    return *snapshot_->ticket;
}

void LayerSender::Abort() noexcept
{
    in_flight_.reset();
    snapshot_.reset();
    lookup_.clear();
    queue_.ClearPending();
    active_ = finished_ = false;
}

BlockQueue::BlockQueue(std::uint64_t first_publication) : publication_(first_publication) {}

std::size_t BlockQueue::Size() const noexcept
{
    return pending_.size();
}

void BlockQueue::ClearPending() noexcept
{
    pending_.clear();
}

void BlockQueue::Reset() noexcept
{
    pending_.clear();
    published_.clear();
    publication_ = 0;
}

void StreamRate::Reset() noexcept
{
    rates_.clear();
}

LayerSender::LayerSender(std::uint32_t channel) : channel_(channel) {}

bool LayerSender::IsComplete() const noexcept
{
    return finished_;
}

}  // namespace spacemit_mapping
