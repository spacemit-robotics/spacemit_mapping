// SPDX-License-Identifier: Apache-2.0
/**
 * @file archive.cpp
 * @brief Encode and decode complete single-map or multi-map state.
 */

#include "envelope.h"

#include <algorithm>

namespace spacemit_mapping
{
namespace
{
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
    "Map format requires IEEE754 binary32");
static_assert(sizeof(int) == 4, "Map format requires 32-bit int parameters");
constexpr std::array<std::uint8_t, 8> kMagic = {'R', 'M', 'A', 'P', 'D', 'A', 'T', 'A'};

template <class State> std::vector<std::uint8_t> Encode(const State& state, std::uint8_t kind)
{
    detail::Writer payload;
    payload(state);
    return detail::Envelope(kMagic, kind, payload.bytes);
}
}  // namespace

std::vector<std::uint8_t> EncodeMap(const MapState& state)
{
    return Encode(state, 1);
}

std::vector<std::uint8_t> EncodeMap(const MultiMapState& state)
{
    return Encode(state, 2);
}

MapArchive DecodeMap(const std::vector<std::uint8_t>& bytes, DecodeLimits limits)
{
    const auto kind = detail::CheckEnvelope(kMagic, bytes, limits);
    if (kind != 1 && kind != 2)
        throw std::invalid_argument("Unsupported map archive kind");
    detail::Reader payload(bytes.data() + 32, bytes.size() - 32, limits);
    MapArchive result = kind == 1 ? MapArchive(payload.ReadObject<MapState>())
                                    : MapArchive(payload.ReadObject<MultiMapState>());
    if (payload.Remaining() != 0)
        throw std::invalid_argument("Map archive has trailing payload bytes");
    return result;
}

MapSession MakeMap(const MapState& state)
{
    MapSession result(state.voxel_size_m, state.kind, state.pending_capacity);
    result.Restore(state);
    return result;
}

MultiMapSession MakeMaps(const MultiMapState& state)
{
    MultiMapSession result(state.background.voxel_size_m, state.mode, state.distance,
        state.background.pending_capacity);
    if (state.foreground.pending_capacity != state.background.pending_capacity)
        result.GetForeground() = MapSession(state.foreground.voxel_size_m, state.foreground.kind,
            state.foreground.pending_capacity);
    result.Restore(state);
    return result;
}

}  // namespace spacemit_mapping
