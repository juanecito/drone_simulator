// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT
//
// Schema of the tile-cache index `cache.db` (SPECIFICATION §4.10, FR-NET-04). It is a separate
// file so the cache can be wiped without touching user data. Never edit a released migration.

#include <array>
#include <string_view>

#include "ds/storage/migrations.hpp"

namespace ds::storage {
namespace {

constexpr std::array<std::string_view, 3> kCacheVersion1{
    R"sql(CREATE TABLE IF NOT EXISTS tiles (
    provider      TEXT NOT NULL,
    key           TEXT NOT NULL,             -- request URL without credentials
    path          TEXT NOT NULL,             -- relative to the cache root
    size          INTEGER NOT NULL,
    content_type  TEXT NOT NULL DEFAULT '',
    etag          TEXT NOT NULL DEFAULT '',
    last_modified TEXT NOT NULL DEFAULT '',
    content_hash  TEXT NOT NULL,             -- SHA-256 (FR-TER-O14)
    stored_at     INTEGER NOT NULL,          -- Unix seconds
    last_access   INTEGER NOT NULL,          -- Unix seconds (LRU)
    expires_at    INTEGER,                   -- Unix seconds; NULL = never
    pinned        INTEGER NOT NULL DEFAULT 0,
    PRIMARY KEY (provider, key)
))sql",
    R"sql(CREATE INDEX IF NOT EXISTS tiles_by_access ON tiles (last_access))sql",
    R"sql(CREATE INDEX IF NOT EXISTS tiles_by_provider ON tiles (provider, last_access))sql",
};

// Totals per provider, kept by triggers, so Settings › Cache and the eviction check after
// every download read a few rows instead of scanning the index. Writes to `tiles` must fire
// the triggers: an UPSERT, never INSERT OR REPLACE (its implicit delete fires no trigger).
constexpr std::array<std::string_view, 5> kCacheVersion2{
    R"sql(CREATE TABLE IF NOT EXISTS tile_totals (
    provider       TEXT PRIMARY KEY,
    entries        INTEGER NOT NULL,
    bytes          INTEGER NOT NULL,
    pinned_entries INTEGER NOT NULL,
    pinned_bytes   INTEGER NOT NULL
) WITHOUT ROWID)sql",
    R"sql(INSERT INTO tile_totals (provider, entries, bytes, pinned_entries, pinned_bytes)
SELECT provider, COUNT(*), SUM(size), SUM(pinned != 0),
       SUM(CASE WHEN pinned != 0 THEN size ELSE 0 END)
FROM tiles GROUP BY provider)sql",
    R"sql(CREATE TRIGGER IF NOT EXISTS tiles_totals_insert AFTER INSERT ON tiles BEGIN
    INSERT INTO tile_totals (provider, entries, bytes, pinned_entries, pinned_bytes)
    VALUES (NEW.provider, 1, NEW.size, NEW.pinned != 0,
            CASE WHEN NEW.pinned != 0 THEN NEW.size ELSE 0 END)
    ON CONFLICT (provider) DO UPDATE SET
        entries = entries + 1,
        bytes = bytes + excluded.bytes,
        pinned_entries = pinned_entries + excluded.pinned_entries,
        pinned_bytes = pinned_bytes + excluded.pinned_bytes;
END)sql",
    R"sql(CREATE TRIGGER IF NOT EXISTS tiles_totals_delete AFTER DELETE ON tiles BEGIN
    UPDATE tile_totals SET
        entries = entries - 1,
        bytes = bytes - OLD.size,
        pinned_entries = pinned_entries - (OLD.pinned != 0),
        pinned_bytes = pinned_bytes - CASE WHEN OLD.pinned != 0 THEN OLD.size ELSE 0 END
    WHERE provider = OLD.provider;
    DELETE FROM tile_totals WHERE provider = OLD.provider AND entries <= 0;
END)sql",
    R"sql(CREATE TRIGGER IF NOT EXISTS tiles_totals_update
AFTER UPDATE OF provider, size, pinned ON tiles BEGIN
    UPDATE tile_totals SET
        entries = entries - 1,
        bytes = bytes - OLD.size,
        pinned_entries = pinned_entries - (OLD.pinned != 0),
        pinned_bytes = pinned_bytes - CASE WHEN OLD.pinned != 0 THEN OLD.size ELSE 0 END
    WHERE provider = OLD.provider;
    INSERT INTO tile_totals (provider, entries, bytes, pinned_entries, pinned_bytes)
    VALUES (NEW.provider, 1, NEW.size, NEW.pinned != 0,
            CASE WHEN NEW.pinned != 0 THEN NEW.size ELSE 0 END)
    ON CONFLICT (provider) DO UPDATE SET
        entries = entries + 1,
        bytes = bytes + excluded.bytes,
        pinned_entries = pinned_entries + excluded.pinned_entries,
        pinned_bytes = pinned_bytes + excluded.pinned_bytes;
    DELETE FROM tile_totals WHERE provider = OLD.provider AND entries <= 0;
END)sql",
};

constexpr std::array<Migration, 2> kCacheMigrations{{
    {1, "tile cache index", kCacheVersion1},
    {2, "tile cache totals per provider", kCacheVersion2},
}};

}  // namespace

std::span<const Migration> cacheSchemaMigrations() noexcept { return kCacheMigrations; }

}  // namespace ds::storage
