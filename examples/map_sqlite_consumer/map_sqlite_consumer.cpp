// SPDX-License-Identifier: Apache-2.0
/**
 * @file map_sqlite_consumer.cpp
 * @brief Persist and retrieve a named map in a SQLite database.
 */

#include "spacemit_mapping/map_io/database.h"

#include <exception>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <variant>

int main()
{
    const auto directory = std::filesystem::temp_directory_path() /
        ("spacemit_mapping-sql-example-" + std::to_string(::getpid()));
    bool owned = false;
    try
    {
        owned = std::filesystem::create_directory(directory);
        if (!owned)
            throw std::runtime_error("Example directory already exists");
        spacemit_mapping::MapSession map(0.1F, spacemit_mapping::MapKind::kOccupancy);
        map.GetOccupancy().Allocate({-1, 2, 3}).log_odds[7] = 1.25F;
        spacemit_mapping::WriteMapDatabase(directory / "map.sqlite", "scene", map.Snapshot());
        auto state = std::get<spacemit_mapping::MapState>(
            spacemit_mapping::ReadMapDatabase(directory / "map.sqlite", "scene"));
        auto restored = spacemit_mapping::MakeMap(state);
        const bool valid = restored.GetOccupancy().Find({-1, 2, 3})->log_odds[7] == 1.25F;
        std::filesystem::remove_all(directory);
        std::cout << "map database restored_blocks=" << restored.GetOccupancy().Size() << '\n';
        return valid ? 0 : 1;
    }
    catch (const std::exception& error)
    {
        if (owned)
            std::filesystem::remove_all(directory);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
