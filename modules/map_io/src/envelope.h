// SPDX-License-Identifier: Apache-2.0
/**
 * @file envelope.h
 * @brief Check archive framing, size limits and payload integrity.
 */

#ifndef ENVELOPE_H
#define ENVELOPE_H

#include "wire.h"
#include <algorithm>

namespace spacemit_mapping::detail
{
inline std::uint64_t EnvelopeChecksum(const std::vector<std::uint8_t>& bytes)
{
    std::uint64_t hash = 14695981039346656037ULL;
    for (std::size_t i = 0; i < bytes.size(); ++i)
        if (i < 24 || i >= 32)
        {
            hash ^= bytes[i];
            hash *= 1099511628211ULL;
        }
    return hash;
}

inline std::vector<std::uint8_t> Envelope(const std::array<std::uint8_t, 8>& magic,
    std::uint8_t kind, const std::vector<std::uint8_t>& payload)
{
    Writer output;
    output(magic, std::uint32_t(1), kind, std::array<std::uint8_t, 3>{},
        static_cast<std::uint64_t>(payload.size()), std::uint64_t(0));
    output.bytes.insert(output.bytes.end(), payload.begin(), payload.end());
    const auto hash = EnvelopeChecksum(output.bytes);
    for (std::size_t i = 0; i < 8; ++i)
        output.bytes[24 + i] = static_cast<std::uint8_t>(hash >> (8 * i));
    return std::move(output.bytes);
}

inline std::uint8_t CheckEnvelope(const std::array<std::uint8_t, 8>& magic,
    const std::vector<std::uint8_t>& bytes, DecodeLimits limits)
{
    if (bytes.size() > limits.maximum_file_bytes || bytes.size() < 32 ||
        !std::equal(magic.begin(), magic.end(), bytes.begin()))
        throw std::invalid_argument("Invalid map header or file size limit");
    Reader header(bytes.data() + 8, 24, limits);
    const auto version = header.ReadObject<std::uint32_t>();
    const auto kind = header.ReadObject<std::uint8_t>();
    const auto reserved = header.ReadObject<std::array<std::uint8_t, 3>>();
    const auto length = header.ReadObject<std::uint64_t>(),
                expected = header.ReadObject<std::uint64_t>();
    if (version != 1 || reserved != std::array<std::uint8_t, 3>{} || length != bytes.size() - 32 ||
        expected != EnvelopeChecksum(bytes))
        throw std::invalid_argument("Unsupported or corrupt map envelope");
    return kind;
}
}  // namespace spacemit_mapping::detail

#endif  // ENVELOPE_H
