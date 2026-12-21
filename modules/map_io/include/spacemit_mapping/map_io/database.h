// SPDX-License-Identifier: Apache-2.0
/**
 * @file database.h
 * @brief Read and write named map archives in a SQLite database.
 */

#ifndef DATABASE_H
#define DATABASE_H

#include "spacemit_mapping/map_io/archive.h"

#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <string>

namespace spacemit_mapping
{

// Link spacemit_mapping::map_sqlite, enabled by SPACEMIT_MAPPING_MAP_IO_SQLITE.
// One key is replaced atomically; other keys and tables remain untouched.
void WriteMapDatabase(
    const std::filesystem::path& path, const std::string& key, const MapState& state);
void WriteMapDatabase(
    const std::filesystem::path& path, const std::string& key, const MultiMapState& state);
MapArchive ReadMapDatabase(
    const std::filesystem::path& path, const std::string& key, DecodeLimits limits = {});

}  // namespace spacemit_mapping

#endif  // DATABASE_H
