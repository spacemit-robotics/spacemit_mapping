// SPDX-License-Identifier: Apache-2.0
/**
 * @file archive.h
 * @brief Encode and decode complete single-map or multi-map state.
 */

#ifndef ARCHIVE_H
#define ARCHIVE_H

#include "spacemit_mapping/mapping/state.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <variant>
#include <vector>

namespace spacemit_mapping
{

using MapArchive = std::variant<MapState, MultiMapState>;

// Bounds applied before allocating memory for data read from an archive.
struct DecodeLimits
{
    std::size_t maximum_file_bytes = 512ULL * 1024 * 1024;
    std::size_t maximum_decoded_bytes = 1024ULL * 1024 * 1024;
    std::size_t maximum_blocks = 1024 * 1024;
    std::size_t maximum_vector_elements = 32 * 1024 * 1024;
};

// Serialize the given state with its type, format version and payload checksum.
std::vector<std::uint8_t> EncodeMap(const MapState& state);
std::vector<std::uint8_t> EncodeMap(const MultiMapState& state);
// Validate the envelope and limits before decoding either a single or a dual map. Invalid
// payloads throw without changing any active session.
MapArchive DecodeMap(const std::vector<std::uint8_t>& bytes, DecodeLimits limits = {});

// Write a complete archive with a temporary file in the destination directory.
void WriteMapFile(const std::filesystem::path& path, const MapState& state);
void WriteMapFile(const std::filesystem::path& path, const MultiMapState& state);
// Read a bounded archive and validate it using the supplied decode limits.
MapArchive ReadMapFile(const std::filesystem::path& path, DecodeLimits limits = {});
// Construct and restore an independent session at the saved resolution.
MapSession MakeMap(const MapState& state);
// Restore both maps and the saved mapping mode.
MultiMapSession MakeMaps(const MultiMapState& state);

}  // namespace spacemit_mapping

#endif  // ARCHIVE_H
