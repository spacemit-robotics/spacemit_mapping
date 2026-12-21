// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_map_database.cpp
 * @brief Verify named SQLite archives and independent key replacement.
 */

#include "spacemit_mapping/map_io/database.h"

#include <sqlite3.h>

#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace
{
using spacemit_mapping::DecodeLimits;
using spacemit_mapping::EncodeMap;
using spacemit_mapping::MakeMap;
using spacemit_mapping::MapKind;
using spacemit_mapping::MappingMode;
using spacemit_mapping::MapSession;
using spacemit_mapping::MapState;
using spacemit_mapping::MultiMapSession;
using spacemit_mapping::MultiMapState;
using spacemit_mapping::ObservationSource;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::ReadMapDatabase;
using spacemit_mapping::WriteMapDatabase;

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
    throw std::runtime_error("Database operation should fail");
}

void Sql(const std::filesystem::path& path, const char* command)
{
    sqlite3* db = nullptr;
    Require(sqlite3_open(path.c_str(), &db) == SQLITE_OK, "Test database open failed");
    const auto status = sqlite3_exec(db, command, nullptr, nullptr, nullptr);
    const std::string message = sqlite3_errmsg(db);
    sqlite3_close(db);
    if (status != SQLITE_OK)
        throw std::runtime_error(message);
}

void Roundtrip(const std::filesystem::path& path)
{
    MapSession map(0.1F, MapKind::kTsdfWithHistory);
    const PinholeCamera camera(12, 8, 10, 10, 6, 4);
    std::vector<float> depth(96, 1.5F);
    map.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {});
    map.UpdateFreespace(100);
    map.UpdateFreespace(1500);
    map.UpdateDistance();
    map.UpdateMesh();
    const auto original = map.Snapshot();
    WriteMapDatabase(path, "one", original);
    auto loaded = MakeMap(std::get<MapState>(ReadMapDatabase(path, "one")));
    Require(EncodeMap(loaded.Snapshot()) == EncodeMap(original),
        "SQL map lost source or continuation state");
    map.DecayExcludingLastView(ObservationSource::kCamera);
    loaded.DecayExcludingLastView(ObservationSource::kCamera);
    map.UpdateFreespace(2000);
    loaded.UpdateFreespace(2000);
    Require(EncodeMap(loaded.Snapshot()) == EncodeMap(map.Snapshot()),
        "SQL map did not resume history and cached view");
    MultiMapSession maps(0.1F, MappingMode::kDynamic);
    maps.IntegrateCamera({depth.data(), depth.size(), 12, 8}, camera, {}, 100);
    WriteMapDatabase(path, "two", maps.Snapshot());
    Require(EncodeMap(std::get<MultiMapState>(ReadMapDatabase(path, "two"))) ==
            EncodeMap(maps.Snapshot()),
        "SQL dual-map archive differs");
    Require(EncodeMap(std::get<MapState>(ReadMapDatabase(path, "one"))) == EncodeMap(original),
        "Writing a second key overwrote the first");
    map.GetTsdf().Allocate({8, 9, 10}).distance_m[3] = 0.25F;
    WriteMapDatabase(path, "one", map.Snapshot());
    Require(
        EncodeMap(std::get<MapState>(ReadMapDatabase(path, "one"))) == EncodeMap(map.Snapshot()),
        "SQL overwrite did not replace selected key");
    const auto remaining = EncodeMap(std::get<MultiMapState>(ReadMapDatabase(path, "two")));
    Sql(path, "CREATE TABLE unrelated(value INTEGER); INSERT INTO unrelated VALUES(123)");
    WriteMapDatabase(path, "one", original);
    Require(EncodeMap(std::get<MultiMapState>(ReadMapDatabase(path, "two"))) == remaining,
        "Overwriting one key changed another");
    sqlite3* db = nullptr;
    Require(sqlite3_open(path.c_str(), &db) == SQLITE_OK, "Independent database query failed");
    int matches = 0;
    const auto check = [](void* out, int count, char** values, char**)
    {
        if (count == 1 && values[0] && std::string(values[0]) == "1")
            *static_cast<int*>(out) = 1;
        return 0;
    };
    const auto status = sqlite3_exec(
        db, "SELECT count(*) FROM unrelated WHERE value=123", check, &matches, nullptr);
    sqlite3_close(db);
    Require(status == SQLITE_OK && matches == 1, "Writing archives changed an unrelated table");
}

void Failure(const std::filesystem::path& path)
{
    MapSession map(0.1F, MapKind::kOccupancy);
    map.GetOccupancy().Allocate({-1, 2, 3}).log_odds[0] = 1;
    const auto original = map.Snapshot();
    WriteMapDatabase(path, "map", original);
    Rejects([&] { ReadMapDatabase(path, "missing"); });
    Rejects([&] { ReadMapDatabase(path, ""); });
    DecodeLimits limits;
    limits.maximum_file_bytes = 32;
    Rejects([&] { ReadMapDatabase(path, "map", limits); });
    limits = {};
    limits.maximum_decoded_bytes = 1;
    Rejects([&] { ReadMapDatabase(path, "map", limits); });
    sqlite3* raw = nullptr;
    Require(sqlite3_open(path.c_str(), &raw) == SQLITE_OK, "Lock fixture open failed");
    std::unique_ptr<sqlite3, decltype(&sqlite3_close)> locker(raw, sqlite3_close);
    Require(sqlite3_exec(locker.get(), "BEGIN IMMEDIATE", nullptr, nullptr, nullptr) == SQLITE_OK,
        "Lock fixture transaction failed");
    Rejects([&] { WriteMapDatabase(path, "map", original); });
    Require(sqlite3_exec(locker.get(), "ROLLBACK", nullptr, nullptr, nullptr) == SQLITE_OK,
        "Lock fixture rollback failed");
    locker.reset();
    Sql(path,
        "CREATE TRIGGER block_map_update BEFORE UPDATE ON spacemit_mapping_archives BEGIN SELECT "
        "RAISE(ABORT,'injected failure'); END");
    map.GetOccupancy().Allocate({3, 4, 5}).log_odds[0] = 2;
    Rejects([&] { WriteMapDatabase(path, "map", map.Snapshot()); });
    Require(EncodeMap(std::get<MapState>(ReadMapDatabase(path, "map"))) == EncodeMap(original),
        "Failed transaction changed existing archive");
    Sql(path,
        "DROP TRIGGER block_map_update; UPDATE spacemit_mapping_archives SET payload=zeroblob(64) "
        "WHERE map_key='map'");
    Rejects([&] { ReadMapDatabase(path, "map"); });
    Sql(path,
        "UPDATE spacemit_mapping_archives SET payload='text instead of blob' WHERE map_key='map'");
    Rejects([&] { ReadMapDatabase(path, "map"); });
    WriteMapDatabase(path, "map", original);
    Sql(path,
        "PRAGMA ignore_check_constraints=ON; UPDATE spacemit_mapping_archives SET format_version=2 "
        "WHERE map_key='map'");
    Rejects([&] { ReadMapDatabase(path, "map"); });
    Rejects([&] { ReadMapDatabase(path.parent_path() / "missing.db", "map"); });
    Require(!std::filesystem::exists(path.parent_path() / "missing.db"),
        "Read-only open created a missing database");
}
}  // namespace

int main(int argc, char** argv)
{
    const auto dir = std::filesystem::temp_directory_path() /
        ("spacemit_mapping-db-" + std::to_string(::getpid()));
    try
    {
        Require(argc == 2 && std::filesystem::create_directory(dir),
            "Choose group and use a fresh test directory");
        const std::string group = argv[1];
        const auto path = dir / "maps.sqlite";
        if (group == "roundtrip")
            Roundtrip(path);
        else if (group == "failure")
            Failure(path);
        else
            throw std::invalid_argument("Unknown SQL test group");
        std::filesystem::remove_all(dir);
        std::cout << "PASS map database " << group << '\n';
    }
    catch (const std::exception& error)
    {
        std::filesystem::remove_all(dir);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
