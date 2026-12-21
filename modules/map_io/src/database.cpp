// SPDX-License-Identifier: Apache-2.0
/**
 * @file database.cpp
 * @brief Read and write named map archives in a SQLite database.
 */

#include "spacemit_mapping/map_io/database.h"

#include <sqlite3.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{
using Database = std::unique_ptr<sqlite3, decltype(&sqlite3_close)>;
using Statement = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;

[[noreturn]] void DatabaseError(sqlite3* db, const char* operation)
{
    throw std::runtime_error(std::string(operation) + ": " + sqlite3_errmsg(db));
}

void Check(sqlite3* db, int status, const char* operation)
{
    if (status != SQLITE_OK)
        DatabaseError(db, operation);
}

Database Open(const std::filesystem::path& path, int flags)
{
    sqlite3* raw = nullptr;
    const int status = sqlite3_open_v2(path.c_str(), &raw, flags, nullptr);
    Database db(raw, sqlite3_close);
    if (status != SQLITE_OK)
        throw std::runtime_error(raw ? sqlite3_errmsg(raw) : "Cannot allocate map database");
    return db;
}

void Execute(sqlite3* db, const char* sql)
{
    Check(db, sqlite3_exec(db, sql, nullptr, nullptr, nullptr), "Execute map database SQL");
}

Statement Prepare(sqlite3* db, const char* sql)
{
    sqlite3_stmt* raw = nullptr;
    const int status = sqlite3_prepare_v2(db, sql, -1, &raw, nullptr);
    Statement result(raw, sqlite3_finalize);
    Check(db, status, "Prepare map database SQL");
    return result;
}

void BindKey(sqlite3* db, sqlite3_stmt* statement, const std::string& key)
{
    if (key.empty() || key.size() > std::size_t(std::numeric_limits<int>::max()))
        throw std::invalid_argument("Map database key must be nonempty and representable");
    Check(db,
        sqlite3_bind_text(statement, 1, key.data(), static_cast<int>(key.size()), SQLITE_TRANSIENT),
        "Bind map key");
}

struct Transaction
{
    explicit Transaction(sqlite3* selected, bool write) : db(selected)
    {
        Execute(db, write ? "BEGIN IMMEDIATE" : "BEGIN");
    }

    ~Transaction()
    {
        if (active)
            sqlite3_exec(db, "ROLLBACK", nullptr, nullptr, nullptr);
    }

    void Commit()
    {
        Execute(db, "COMMIT");
        active = false;
    }

    sqlite3* db;
    bool active = true;
};

void Store(const std::filesystem::path& path, const std::string& key,
    const std::vector<std::uint8_t>& bytes)
{
    if (key.empty())
        throw std::invalid_argument("Map database key must be nonempty");
    auto db = Open(path, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE);
    Transaction transaction(db.get(), true);
    Execute(db.get(),
        "CREATE TABLE IF NOT EXISTS spacemit_mapping_archives ("
        "map_key TEXT PRIMARY KEY NOT NULL, format_version INTEGER NOT NULL "
        "CHECK(format_version=1), "
        "payload BLOB NOT NULL) WITHOUT ROWID");
    auto statement = Prepare(db.get(),
        "INSERT INTO spacemit_mapping_archives(map_key,format_version,payload) VALUES(?1,1,?2) "
        "ON CONFLICT(map_key) DO UPDATE SET "
        "format_version=excluded.format_version,payload=excluded.payload");
    BindKey(db.get(), statement.get(), key);
    Check(db.get(),
        sqlite3_bind_blob64(statement.get(), 2, bytes.data(), bytes.size(), SQLITE_TRANSIENT),
        "Bind map archive");
    if (sqlite3_step(statement.get()) != SQLITE_DONE)
        DatabaseError(db.get(), "Write map archive");
    statement.reset();
    transaction.Commit();
}
}  // namespace

void WriteMapDatabase(
    const std::filesystem::path& path, const std::string& key, const MapState& state)
{
    Store(path, key, EncodeMap(state));
}

void WriteMapDatabase(
    const std::filesystem::path& path, const std::string& key, const MultiMapState& state)
{
    Store(path, key, EncodeMap(state));
}

MapArchive ReadMapDatabase(
    const std::filesystem::path& path, const std::string& key, DecodeLimits limits)
{
    if (key.empty())
        throw std::invalid_argument("Map database key must be nonempty");
    auto db = Open(path, SQLITE_OPEN_READONLY);
    const auto maximum = std::size_t(std::numeric_limits<int>::max());
    const auto allowance =
        limits.maximum_file_bytes > maximum - 4096 ? maximum : limits.maximum_file_bytes + 4096;
    sqlite3_limit(db.get(), SQLITE_LIMIT_LENGTH, static_cast<int>(allowance));
    Transaction transaction(db.get(), false);
    std::uint64_t expected = 0;
    {
        auto metadata = Prepare(db.get(),
            "SELECT format_version,length(payload),typeof(payload) FROM spacemit_mapping_archives "
            "WHERE map_key=?1");
        BindKey(db.get(), metadata.get(), key);
        const auto status = sqlite3_step(metadata.get());
        if (status == SQLITE_DONE)
            throw std::invalid_argument("Map database key is absent");
        if (status != SQLITE_ROW)
            DatabaseError(db.get(), "Read map metadata");
        const auto type = sqlite3_column_text(metadata.get(), 2);
        if (sqlite3_column_type(metadata.get(), 0) != SQLITE_INTEGER ||
            sqlite3_column_int64(metadata.get(), 0) != 1 ||
            sqlite3_column_type(metadata.get(), 1) != SQLITE_INTEGER || !type ||
            std::string(reinterpret_cast<const char*>(type)) != "blob")
            throw std::invalid_argument("Map database archive type or version is invalid");
        const auto length = sqlite3_column_int64(metadata.get(), 1);
        if (length < 32 || static_cast<std::uint64_t>(length) > limits.maximum_file_bytes)
            throw std::invalid_argument("Map database archive exceeds file limit or is truncated");
        expected = static_cast<std::uint64_t>(length);
    }
    auto statement =
        Prepare(db.get(), "SELECT payload FROM spacemit_mapping_archives WHERE map_key=?1");
    BindKey(db.get(), statement.get(), key);
    if (sqlite3_step(statement.get()) != SQLITE_ROW)
        DatabaseError(db.get(), "Read map archive");
    const auto* data = static_cast<const std::uint8_t*>(sqlite3_column_blob(statement.get(), 0));
    const auto count = sqlite3_column_bytes(statement.get(), 0);
    if (!data || count < 0 || static_cast<std::uint64_t>(count) != expected)
        throw std::runtime_error("Map database archive length changed or allocation failed");
    std::vector<std::uint8_t> bytes(data, data + count);
    auto result = DecodeMap(bytes, limits);
    statement.reset();
    transaction.Commit();
    return result;
}

}  // namespace spacemit_mapping
