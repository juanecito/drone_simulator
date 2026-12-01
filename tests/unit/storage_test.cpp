// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include <QSqlQuery>
#include <QVariant>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <format>
#include <future>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "ds/storage/connection.hpp"
#include "ds/storage/input_profile_store.hpp"
#include "ds/storage/migrations.hpp"
#include "ds/storage/mission_store.hpp"
#include "ds/storage/provider_store.hpp"
#include "ds/storage/recording_store.hpp"
#include "ds/storage/session_store.hpp"
#include "ds/storage/settings_store.hpp"
#include "ds/storage/storage_service.hpp"
#include "ds/storage/terrain_preset_store.hpp"
#include "ds/storage/vehicle_profile_store.hpp"

namespace {

using namespace ds::storage;

DbConnection memoryDb() {
    auto db = DbConnection::openInMemory();
    if (!db) {
        throw std::runtime_error(db.error().message);
    }
    return std::move(*db);
}

DbConnection migratedDb() {
    DbConnection db = memoryDb();
    if (auto ok = migrate(db); !ok) {
        throw std::runtime_error(ok.error().message);
    }
    return db;
}

QVariant scalar(DbConnection& db, std::string_view sql) {
    auto query = db.prepare(sql);
    EXPECT_TRUE(query.has_value()) << (query ? "" : query.error().message);
    if (!query || !execute(*query) || !query->next()) {
        return {};
    }
    return query->value(0);
}

bool run(DbConnection& db, std::string_view sql) { return db.execute(sql).has_value(); }

// --- Connection (FR-DB-04, FR-DB-06) ------------------------------------------------------------

TEST(StorageConnection, EnablesForeignKeys) {
    DbConnection db = memoryDb();
    EXPECT_TRUE(db.inMemory());
    EXPECT_EQ(scalar(db, "PRAGMA foreign_keys").toInt(), 1);
}

TEST(StorageConnection, ConnectionsAreIndependentAndRemovedOnDestruction) {
    std::string name;
    {
        DbConnection a = memoryDb();
        DbConnection b = memoryDb();
        EXPECT_NE(a.connectionName(), b.connectionName());
        ASSERT_TRUE(run(a, "CREATE TABLE t (x)"));
        EXPECT_FALSE(run(b, "SELECT * FROM t"));  // Separate in-memory databases.
        name = a.connectionName();
    }
    EXPECT_FALSE(QSqlDatabase::contains(QString::fromStdString(name)));
}

TEST(StorageConnection, SqlErrorsAreMapped) {
    DbConnection db = memoryDb();
    const auto result = db.execute("SELEKT 1");
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, StorageErrorCode::Query);
    EXPECT_NE(result.error().message.find("SELEKT"), std::string::npos);
}

TEST(StorageTransaction, RollsBackWhenNotCommitted) {
    DbConnection db = memoryDb();
    ASSERT_TRUE(run(db, "CREATE TABLE t (x INTEGER)"));
    {
        auto tx = Transaction::begin(db);
        ASSERT_TRUE(tx.has_value());
        ASSERT_TRUE(run(db, "INSERT INTO t VALUES (1)"));
    }
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM t").toInt(), 0);
    {
        auto tx = Transaction::begin(db);
        ASSERT_TRUE(tx.has_value());
        ASSERT_TRUE(run(db, "INSERT INTO t VALUES (2)"));
        ASSERT_TRUE(tx->commit().has_value());
    }
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM t").toInt(), 1);
}

// --- Migrations (FR-DB-03) ---------------------------------------------------------------------

TEST(StorageMigrations, EmptyDatabaseGoesToLatest) {
    DbConnection db = memoryDb();
    const auto report = migrate(db);
    ASSERT_TRUE(report.has_value()) << report.error().message;
    EXPECT_EQ(report->fromVersion, 0);
    EXPECT_EQ(report->toVersion, latestSchemaVersion());
    EXPECT_FALSE(report->backup.has_value());  // Nothing to back up in memory.
    EXPECT_EQ(*schemaVersion(db), latestSchemaVersion());
    for (const char* table : {"settings", "vehicle_profiles", "data_providers", "provider_calls",
                              "provider_credentials", "terrain_presets", "downloaded_areas",
                              "scenes", "scene_items", "missions", "input_profiles", "sessions",
                              "mission_attempts", "telemetry_samples", "schema_version"}) {
        auto query = db.prepare("SELECT COUNT(*) FROM sqlite_master WHERE name = :name");
        ASSERT_TRUE(query.has_value());
        query->bindValue(QStringLiteral(":name"), QString::fromLatin1(table));
        ASSERT_TRUE(execute(*query).has_value());
        ASSERT_TRUE(query->next());
        EXPECT_EQ(query->value(0).toInt(), 1) << table;
    }
}

TEST(StorageMigrations, SecondRunIsANoOp) {
    DbConnection db = migratedDb();
    const auto again = migrate(db);
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(again->fromVersion, latestSchemaVersion());
    EXPECT_EQ(again->toVersion, latestSchemaVersion());
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM schema_version").toInt(), 1);
}

TEST(StorageMigrations, FailedMigrationLeavesDatabaseUnchanged) {
    DbConnection db = migratedDb();
    constexpr std::array<std::string_view, 2> v2{"CREATE TABLE extra (x INTEGER)",
                                                 "THIS IS NOT SQL"};
    std::vector<Migration> migrations(schemaMigrations().begin(), schemaMigrations().end());
    migrations.push_back({latestSchemaVersion() + 1, "broken", v2});
    const auto result = migrate(db, migrations);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, StorageErrorCode::Migration);
    EXPECT_EQ(*schemaVersion(db), latestSchemaVersion());
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM sqlite_master WHERE name = 'extra'").toInt(), 0);
}

TEST(StorageMigrations, NewerDatabaseIsRefused) {
    DbConnection db = migratedDb();
    ASSERT_TRUE(run(db, "UPDATE schema_version SET version = 99"));
    const auto result = migrate(db);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, StorageErrorCode::NewerSchema);
    EXPECT_EQ(*schemaVersion(db), 99);
}

TEST(StorageMigrations, VersionsMustBeContiguous) {
    DbConnection db = memoryDb();
    constexpr std::array<std::string_view, 1> sql{"CREATE TABLE a (x)"};
    const std::array<Migration, 1> gap{{{2, "starts at 2", sql}}};
    const auto result = migrate(db, gap);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, StorageErrorCode::Migration);
}

// --- Schema constraints -----------------------------------------------------------------------

TEST(StorageSchema, TerrainPresetChecks) {
    DbConnection db = migratedDb();
    // Procedural needs a seed.
    EXPECT_FALSE(run(db,
                     "INSERT INTO terrain_presets (preset_key, name, source_type, params_json) "
                     "VALUES ('p1', 'P1', 'procedural', '{}')"));
    EXPECT_TRUE(run(db,
                    "INSERT INTO terrain_presets (preset_key, name, source_type, seed, "
                    "params_json) VALUES ('p2', 'P2', 'procedural', 42, '{}')"));
    // Online needs a provider.
    EXPECT_FALSE(run(db,
                     "INSERT INTO terrain_presets (preset_key, name, source_type, params_json) "
                     "VALUES ('o1', 'O1', 'online', '{}')"));
    // File needs files.
    EXPECT_FALSE(run(db,
                     "INSERT INTO terrain_presets (preset_key, name, source_type, params_json) "
                     "VALUES ('f1', 'F1', 'file', '{}')"));
    // Extent: both or neither.
    EXPECT_FALSE(run(db,
                     "INSERT INTO terrain_presets (preset_key, name, source_type, seed, "
                     "extent_width_m, params_json) VALUES ('p3', 'P3', 'procedural', 1, "
                     "1000, '{}')"));
    EXPECT_TRUE(run(db,
                    "INSERT INTO terrain_presets (preset_key, name, source_type, seed, "
                    "extent_width_m, extent_length_m, params_json) VALUES ('p4', 'P4', "
                    "'procedural', 1, 1000, 2000, '{}')"));
    // Unknown source type.
    EXPECT_FALSE(run(db,
                     "INSERT INTO terrain_presets (preset_key, name, source_type, seed, "
                     "params_json) VALUES ('x', 'X', 'magic', 1, '{}')"));
}

TEST(StorageSchema, ForeignKeysAreEnforced) {
    DbConnection db = migratedDb();
    ASSERT_TRUE(run(db,
                    "INSERT INTO data_providers (id, provider_key, name, kind, protocol, "
                    "url_template, params_json, attribution, origin) VALUES (1, 'otp', "
                    "'OpenTopography', 'elevation', 'rest_bbox', 'https://example.org', "
                    "'{}', 'OpenTopography', 'builtin')"));
    ASSERT_TRUE(run(db,
                    "INSERT INTO terrain_presets (preset_key, name, source_type, "
                    "elevation_provider_id, params_json) VALUES ('o', 'O', 'online', 1, "
                    "'{}')"));
    EXPECT_FALSE(run(db, "DELETE FROM data_providers WHERE id = 1"));  // ON DELETE RESTRICT
    EXPECT_FALSE(run(db,
                     "INSERT INTO provider_calls (provider_id, called_at) VALUES "
                     "(7, '2026-01-01')"));  // No provider 7.
}

TEST(StorageSchema, MissionProgressView) {
    DbConnection db = migratedDb();
    ASSERT_TRUE(run(db,
                    "INSERT INTO missions (id, mission_key, title, vehicle_type, origin, "
                    "file_path, file_sha256, schema_version, status) VALUES "
                    "(1, 'm1', 'M1', 'aerial', 'builtin', 'a.mission.json', 'x', 1, 'valid'), "
                    "(2, 'm2', 'M2', 'ground', 'builtin', 'b.mission.json', 'y', 1, 'valid')"));
    ASSERT_TRUE(run(db,
                    "INSERT INTO mission_attempts (mission_id, started_at, outcome, score, "
                    "stars, duration_s, results_json) VALUES "
                    "(1, 't1', 'failed', 10, 0, 50, '{}'), "
                    "(1, 't2', 'succeeded', 80, 2, 120, '{}'), "
                    "(1, 't3', 'succeeded', 95, 3, 100, '{}')"));
    auto query = db.prepare(
        "SELECT attempts, successes, best_stars, best_score, best_time_s "
        "FROM mission_progress WHERE mission_id = :id");
    ASSERT_TRUE(query.has_value());
    query->bindValue(QStringLiteral(":id"), 1);
    ASSERT_TRUE(execute(*query).has_value());
    ASSERT_TRUE(query->next());
    EXPECT_EQ(query->value(0).toInt(), 3);
    EXPECT_EQ(query->value(1).toInt(), 2);
    EXPECT_EQ(query->value(2).toInt(), 3);
    EXPECT_DOUBLE_EQ(query->value(3).toDouble(), 95.0);
    EXPECT_DOUBLE_EQ(query->value(4).toDouble(), 100.0);

    query->bindValue(QStringLiteral(":id"), 2);  // No attempts yet.
    ASSERT_TRUE(execute(*query).has_value());
    ASSERT_TRUE(query->next());
    EXPECT_EQ(query->value(0).toInt(), 0);
    EXPECT_EQ(query->value(1).toInt(), 0);
    EXPECT_TRUE(query->value(2).isNull());
}

TEST(StorageSchema, StarsAreLimitedToThree) {
    DbConnection db = migratedDb();
    ASSERT_TRUE(run(db,
                    "INSERT INTO missions (id, mission_key, title, vehicle_type, origin, "
                    "file_path, file_sha256, schema_version, status) VALUES (1, 'm', 'M', "
                    "'aerial', 'user', 'm.mission.json', 'x', 1, 'valid')"));
    EXPECT_FALSE(run(db,
                     "INSERT INTO mission_attempts (mission_id, started_at, outcome, stars, "
                     "results_json) VALUES (1, 't', 'succeeded', 4, '{}')"));
}

// --- Settings ----------------------------------------------------------------------------------

TEST(StorageSettings, TypedRoundTrips) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    ASSERT_TRUE(settings.setString("display.units", "metric"));
    ASSERT_TRUE(settings.setInteger("history.limit", -9007199254740991));
    ASSERT_TRUE(settings.setNumber("graphics.fovDeg", 92.5));
    ASSERT_TRUE(settings.setBoolean("graphics.vsync", true));
    ASSERT_TRUE(settings.setBytes("ui.state", {0, 1, 2, 250, 255}));
    ASSERT_TRUE(settings.setJson("controls.map", R"({"roll":1,"pitch":[2,3]})"));

    EXPECT_EQ(settings.string("display.units").value(), "metric");
    EXPECT_EQ(settings.integer("history.limit").value(), -9007199254740991);
    EXPECT_DOUBLE_EQ(*settings.number("graphics.fovDeg").value(), 92.5);
    EXPECT_EQ(settings.boolean("graphics.vsync").value(), true);
    EXPECT_EQ(settings.bytes("ui.state").value(), (std::vector<std::uint8_t>{0, 1, 2, 250, 255}));
    EXPECT_EQ(settings.json("controls.map").value(), R"({"pitch":[2,3],"roll":1})");
}

TEST(StorageSettings, StringsAreJsonEscaped) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    const std::string tricky = "quote \" backslash \\ newline \n ñ ✈";
    ASSERT_TRUE(settings.setString("k", tricky));
    EXPECT_EQ(settings.string("k").value(), tricky);
}

TEST(StorageSettings, MissingKeyIsNullopt) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    const auto value = settings.string("nothing.here");
    ASSERT_TRUE(value.has_value());
    EXPECT_FALSE(value->has_value());
}

TEST(StorageSettings, WrongTypeIsAnError) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    ASSERT_TRUE(settings.setString("k", "text"));
    const auto asInt = settings.integer("k");
    ASSERT_FALSE(asInt.has_value());
    EXPECT_EQ(asInt.error().code, StorageErrorCode::InvalidValue);
    ASSERT_TRUE(settings.setNumber("n", 1.5));
    EXPECT_FALSE(settings.integer("n").has_value());  // Not a whole number.
}

TEST(StorageSettings, RejectsInvalidInput) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    EXPECT_FALSE(settings.setJson("k", "{not json").has_value());
    EXPECT_FALSE(settings.setJson("k", "1 2").has_value());
    EXPECT_FALSE(settings.setJson("", "1").has_value());
    EXPECT_FALSE(settings.setNumber("k", std::numeric_limits<double>::infinity()).has_value());
}

TEST(StorageSettings, OverwriteRemoveAndKeys) {
    DbConnection db = migratedDb();
    SettingsStore settings(db);
    ASSERT_TRUE(settings.setInteger("b", 1));
    ASSERT_TRUE(settings.setInteger("b", 2));
    ASSERT_TRUE(settings.setInteger("a", 3));
    EXPECT_EQ(settings.integer("b").value(), 2);
    EXPECT_EQ(settings.keys().value(), (std::vector<std::string>{"a", "b"}));
    ASSERT_TRUE(settings.remove("b"));
    ASSERT_TRUE(settings.remove("does-not-exist"));
    EXPECT_EQ(settings.keys().value(), (std::vector<std::string>{"a"}));
}

// --- Storage thread (FR-DB-07) -----------------------------------------------------------------

TEST(StorageService, RunsTasksInOrderOnItsOwnThread) {
    auto service = StorageService::start({});
    ASSERT_TRUE(service.has_value()) << service.error().message;
    EXPECT_TRUE((*service)->info().inMemory);
    EXPECT_EQ((*service)->info().migration.toVersion, latestSchemaVersion());

    const auto callerThread = std::this_thread::get_id();
    std::vector<std::future<bool>> writes;
    for (int i = 0; i < 50; ++i) {
        writes.push_back((*service)->submit([i, callerThread](DbConnection& db) {
            SettingsStore settings(db);
            return std::this_thread::get_id() != callerThread &&
                   settings.setInteger("counter", i).has_value();
        }));
    }
    for (auto& write : writes) {
        EXPECT_TRUE(write.get());
    }
    auto last = (*service)->submit(
        [](DbConnection& db) { return SettingsStore(db).integer("counter").value(); });
    EXPECT_EQ(last.get(), 49);
}

TEST(StorageService, TaskExceptionsReachTheCaller) {
    auto service = StorageService::start({});
    ASSERT_TRUE(service.has_value());
    auto failing = (*service)->submit([](DbConnection&) -> int { throw std::runtime_error("x"); });
    EXPECT_THROW(failing.get(), std::runtime_error);
    auto ok = (*service)->submit([](DbConnection&) { return 7; });  // Still running.
    EXPECT_EQ(ok.get(), 7);
}

TEST(StorageService, ReportsOpenErrors) {
    auto service = StorageService::start({std::filesystem::path("/nonexistent-dir/x/y.db")});
    ASSERT_FALSE(service.has_value());
    EXPECT_EQ(service.error().code, StorageErrorCode::CannotOpen);
}

// --- Terrain presets (FR-TER-10) ----------------------------------------------------------------

TEST(TerrainPresetStore, SaveFindListUpdateRemove) {
    DbConnection db = migratedDb();
    TerrainPresetStore store(db);
    TerrainPresetRecord alps{.key = "user.alps",
                             .name = "Alps",
                             .seed = 0xFEDCBA9876543210ULL,  // Above INT64_MAX: bit-cast.
                             .originLatDeg = 46.5,
                             .originLonDeg = 8.0,
                             .originAltM = 1500.0,
                             .extentWidthM = 20000.0,
                             .extentLengthM = 10000.0,
                             .paramsJson = R"({"octaves":8,"amplitudeM":900})"};
    const auto id = store.save(alps);
    ASSERT_TRUE(id.has_value()) << id.error().message;
    alps.id = *id;
    const auto found = store.find("user.alps");
    ASSERT_TRUE(found.has_value());
    ASSERT_TRUE(found->has_value());
    EXPECT_EQ(**found, alps);

    TerrainPresetRecord dunes{.key = "user.dunes", .name = "dunes", .seed = 7};
    ASSERT_TRUE(store.save(dunes).has_value());
    const auto all = store.list();
    ASSERT_TRUE(all.has_value());
    ASSERT_EQ(all->size(), 2U);
    EXPECT_EQ((*all)[0].name, "Alps");  // Case-insensitive name order.
    EXPECT_FALSE((*all)[1].extentWidthM.has_value());

    alps.name = "Alps (big)";
    alps.extentWidthM = 50000.0;
    const auto again = store.save(alps);  // Same key ⇒ update, same id.
    ASSERT_TRUE(again.has_value());
    EXPECT_EQ(*again, *id);
    EXPECT_EQ(store.find("user.alps")->value().name, "Alps (big)");

    EXPECT_TRUE(store.remove("user.alps").value());
    EXPECT_FALSE(store.remove("user.alps").value());
    EXPECT_FALSE(store.find("user.alps")->has_value());
}

TEST(TerrainPresetStore, ConstraintsAndValidation) {
    DbConnection db = migratedDb();
    TerrainPresetStore store(db);
    // Procedural without seed: CHECK constraint.
    const auto noSeed = store.save({.key = "a", .name = "A"});
    ASSERT_FALSE(noSeed.has_value());
    EXPECT_EQ(noSeed.error().code, StorageErrorCode::Query);
    // Only one extent side: CHECK constraint.
    EXPECT_FALSE(
        store.save({.key = "b", .name = "B", .seed = 1, .extentWidthM = 1000.0}).has_value());
    // Unknown source type: CHECK constraint.
    EXPECT_FALSE(
        store.save({.key = "c", .name = "C", .sourceType = "magic", .seed = 1}).has_value());
    // Application-level checks.
    EXPECT_EQ(store.save({.key = "", .name = "D", .seed = 1}).error().code,
              StorageErrorCode::InvalidValue);
    EXPECT_EQ(store.save({.key = "e", .name = "E", .seed = 1, .paramsJson = "[1,2]"}).error().code,
              StorageErrorCode::InvalidValue);
    EXPECT_EQ(store.save({.key = "f", .name = "F", .seed = 1, .paramsJson = "{oops"}).error().code,
              StorageErrorCode::InvalidValue);
    EXPECT_TRUE(store.list()->empty());
}

}  // namespace

// --- Vehicle profiles, input profiles, sessions (M3) -----------------------------------------

namespace {

VehicleProfileRecord profile(std::string key, std::string name, std::string params = "{}") {
    VehicleProfileRecord r;
    r.key = std::move(key);
    r.name = std::move(name);
    r.paramsJson = std::move(params);
    return r;
}

// --- Data providers, call log, credentials (FR-TER-O02, FR-TER-O17, FR-NET-07) ----------------

ds::net::ProviderConfig providerFixture(std::string key, std::string name) {
    ds::net::ProviderConfig p;
    p.key = std::move(key);
    p.name = std::move(name);
    p.urlTemplate = "https://example.org/dem?d={dataset}&bbox={bbox}";
    p.datasets.push_back(ds::net::DatasetConfig{.id = "D30", .name = "D30", .resolutionM = 30});
    p.defaultDataset = "D30";
    p.attribution = "Example";
    p.dailyCallLimit = 50;
    p.rateLimitRps = 1.0;
    return p;
}

TEST(StorageTime, IsoUtcRoundTrip) {
    EXPECT_EQ(unixToIsoUtc(0), "1970-01-01T00:00:00Z");
    EXPECT_EQ(unixToIsoUtc(1'800'000'000), "2027-01-15T08:00:00Z");
    EXPECT_EQ(isoUtcToUnix("2027-01-15T08:00:00Z"), 1'800'000'000);
    EXPECT_FALSE(isoUtcToUnix("2027-02-30T08:00:00Z"));
    EXPECT_FALSE(isoUtcToUnix("2027-01-15 08:00:00"));
}

TEST(StorageProviders, SyncBuiltinSaveUserAndProtectBoth) {
    DbConnection db = migratedDb();
    ProviderStore store(db);
    const std::array presets{providerFixture("opentopography", "OpenTopography")};
    ASSERT_TRUE(store.syncBuiltin(presets));
    auto found = store.find("opentopography");
    ASSERT_TRUE(found && *found);
    EXPECT_EQ((*found)->origin, "builtin");
    EXPECT_EQ((*found)->dailyCallLimit, 50);
    EXPECT_EQ(ds::net::toJson(**found), ds::net::toJson(presets[0]));
    EXPECT_EQ(scalar(db, "SELECT daily_call_limit FROM data_providers").toInt(), 50);

    // Users cannot overwrite a built-in provider…
    EXPECT_FALSE(store.saveUser(providerFixture("opentopography", "Mine")));
    // …and a built-in sync never overwrites a user provider.
    ASSERT_TRUE(store.saveUser(providerFixture("national-wcs", "National WCS")));
    const std::array clash{providerFixture("national-wcs", "Builtin clash")};
    ASSERT_TRUE(store.syncBuiltin(clash));
    EXPECT_EQ((*store.find("national-wcs"))->name, "National WCS");
    EXPECT_EQ((*store.find("national-wcs"))->origin, "user");
    // Invalid user providers are rejected.
    auto bad = providerFixture("bad", "Bad");
    bad.urlTemplate = "https://example.org/{nope}";
    EXPECT_FALSE(store.saveUser(bad));

    const auto all = store.list();
    ASSERT_TRUE(all);
    ASSERT_EQ(all->size(), 2U);
    EXPECT_EQ(all->front().name, "National WCS");
    EXPECT_FALSE(*store.removeUser("opentopography"));
    EXPECT_TRUE(*store.removeUser("national-wcs"));
}

TEST(StorageProviders, CallLogUsageAndPrune) {
    DbConnection db = migratedDb();
    ProviderStore store(db);
    const std::array presets{providerFixture("ot", "OT")};
    ASSERT_TRUE(store.syncBuiltin(presets));
    const std::int64_t t0 = 1'800'000'000;
    ASSERT_TRUE(store.recordCall({"ot", t0 - 100'000, "D30", std::nullopt, 200, 5}));
    ASSERT_TRUE(store.recordCall({"ot", t0, "D30", ds::net::GeoRect{1, 2, 3, 4}, 200, 1000}));
    ASSERT_TRUE(store.recordCall({"ot", t0 + 60, "D30", std::nullopt, 500, 0}));
    EXPECT_FALSE(store.recordCall({"unknown", t0, "", std::nullopt, 200, 0}));
    auto times = store.callTimesSince("ot", t0);
    ASSERT_TRUE(times);
    EXPECT_EQ(*times, (std::vector<std::int64_t>{t0, t0 + 60}));
    auto usage = store.usageSince("ot", t0);
    ASSERT_TRUE(usage);
    EXPECT_EQ(usage->calls, 2);
    EXPECT_EQ(usage->errors, 1);
    EXPECT_EQ(usage->bytes, 1000U);
    EXPECT_DOUBLE_EQ(scalar(db, "SELECT north FROM provider_calls WHERE bytes = 1000").toDouble(),
                     4.0);
    EXPECT_EQ(*store.pruneCalls(t0 - 1), 1);
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM provider_calls").toInt(), 2);
    // Deleting the provider deletes its calls (ON DELETE CASCADE).
    ASSERT_TRUE(run(db, "DELETE FROM data_providers"));
    EXPECT_EQ(scalar(db, "SELECT COUNT(*) FROM provider_calls").toInt(), 0);
}

TEST(StorageProviders, FallbackCredentials) {
    DbConnection db = migratedDb();
    ProviderStore store(db);
    const std::array presets{providerFixture("ot", "OT")};
    ASSERT_TRUE(store.syncBuiltin(presets));
    EXPECT_FALSE(*store.credential("ot"));
    ASSERT_TRUE(store.setCredential("ot", "k1"));
    ASSERT_TRUE(store.setCredential("ot", "k2"));
    EXPECT_EQ(*store.credential("ot"), "k2");
    EXPECT_FALSE(store.setCredential("nope", "k"));
    ASSERT_TRUE(store.clearCredential("ot"));
    EXPECT_FALSE(*store.credential("ot"));
}

// --- Tile cache index in cache.db (FR-NET-04)
// -----------------------------------------------------

TEST(StorageCacheIndex, TilesTableRoundTripAndLruOrder) {
    DbConnection db = memoryDb();
    ASSERT_TRUE(migrate(db, cacheSchemaMigrations()));
    CacheIndexStore store(db);
    ds::net::CacheEntry a{"ot", "https://x/a",        "ot/aa/a.bin", 10,  "image/tiff", "\"e\"",
                          "",   std::string(64, 'a'), 100,           100, 500,          false};
    ds::net::CacheEntry b = a;
    b.key = "https://x/b";
    b.relativePath = "ot/bb/b.bin";
    b.lastAccessUnixS = 50;
    b.expiresAtUnixS.reset();
    ASSERT_TRUE(store.put(a));
    ASSERT_TRUE(store.put(b));
    EXPECT_EQ(**store.find("ot", "https://x/a"), a);
    EXPECT_EQ(**store.find("ot", "https://x/b"), b);
    auto lru = store.list("");
    ASSERT_TRUE(lru);
    ASSERT_EQ(lru->size(), 2U);
    EXPECT_EQ(lru->front().key, "https://x/b");
    ASSERT_TRUE(store.touch("ot", "https://x/b", 200));
    EXPECT_EQ(store.list("ot")->front().key, "https://x/a");
    EXPECT_TRUE(*store.setPinned("ot", "https://x/a", true));
    EXPECT_FALSE(*store.setPinned("ot", "missing", true));
    EXPECT_TRUE((*store.find("ot", "https://x/a"))->pinned);
    ASSERT_TRUE(store.remove("ot", "https://x/a"));
    EXPECT_FALSE(*store.find("ot", "https://x/a"));
    EXPECT_TRUE(store.list("other")->empty());
}

// Settings › Cache polls the usage while flying: one aggregate query, the same figures as
// summing the whole index (the default of net::CacheIndex).
TEST(StorageCacheIndex, UsageIsAggregatedPerProvider) {
    DbConnection db = memoryDb();
    ASSERT_TRUE(migrate(db, cacheSchemaMigrations()));
    CacheIndexStore store(db);
    EXPECT_TRUE(store.usage()->empty());
    ds::net::InMemoryCacheIndex reference;
    int n = 0;
    for (const char* provider : {"osm", "ot", "ign"}) {
        for (int i = 0; i < 4; ++i, ++n) {
            ds::net::CacheEntry e{provider,
                                  std::format("k{}", n),
                                  std::format("{}/{}.bin", provider, n),
                                  static_cast<std::uint64_t>(100 + n),
                                  "",
                                  "",
                                  "",
                                  std::string(64, 'a'),
                                  n,
                                  n,
                                  std::nullopt,
                                  i % 2 == 0};
            ASSERT_TRUE(store.put(e));
            ASSERT_TRUE(reference.put(e));
        }
    }
    const auto usage = store.usage();
    ASSERT_TRUE(usage) << usage.error().message;
    const auto expected = reference.usage();
    ASSERT_TRUE(expected);
    ASSERT_EQ(usage->size(), 3U);
    ASSERT_EQ(usage->size(), expected->size());
    for (std::size_t i = 0; i < usage->size(); ++i) {
        const ds::net::CacheUsage& u = (*usage)[i];
        const ds::net::CacheUsage& x = (*expected)[i];
        EXPECT_EQ(u.provider, x.provider);
        EXPECT_EQ(u.entries, x.entries);
        EXPECT_EQ(u.bytes, x.bytes);
        EXPECT_EQ(u.pinnedEntries, x.pinnedEntries);
        EXPECT_EQ(u.pinnedBytes, x.pinnedBytes);
    }
    EXPECT_EQ(usage->front().provider, "ign");  // Sorted by provider key.
    EXPECT_EQ(usage->front().entries, 4);
    EXPECT_EQ(usage->front().pinnedEntries, 2);

    // The totals follow replacements, pins and removals (triggers on `tiles`).
    const auto sameAsReference = [&] {
        const auto got = store.usage();
        const auto want = reference.usage();
        ASSERT_TRUE(got && want);
        ASSERT_EQ(got->size(), want->size());
        for (std::size_t i = 0; i < got->size(); ++i) {
            EXPECT_EQ((*got)[i].provider, (*want)[i].provider);
            EXPECT_EQ((*got)[i].entries, (*want)[i].entries);
            EXPECT_EQ((*got)[i].bytes, (*want)[i].bytes);
            EXPECT_EQ((*got)[i].pinnedEntries, (*want)[i].pinnedEntries);
            EXPECT_EQ((*got)[i].pinnedBytes, (*want)[i].pinnedBytes);
        }
    };
    ds::net::CacheEntry bigger = **store.find("osm", "k0");
    bigger.sizeBytes = 5000;
    ASSERT_TRUE(store.put(bigger));  // Same key: replaced, counted once.
    ASSERT_TRUE(reference.put(bigger));
    sameAsReference();
    ASSERT_TRUE(*store.setPinned("osm", "k1", true));
    ASSERT_TRUE(*reference.setPinned("osm", "k1", true));
    ASSERT_TRUE(*store.setPinned("osm", "k0", false));
    ASSERT_TRUE(*reference.setPinned("osm", "k0", false));
    sameAsReference();
    ASSERT_TRUE(store.touch("ign", "k8", 999));  // The access time changes no total.
    sameAsReference();
    for (int k = 0; k < 4; ++k) {  // A provider with nothing left disappears.
        ASSERT_TRUE(store.remove("ot", std::format("k{}", 4 + k)));
        ASSERT_TRUE(reference.remove("ot", std::format("k{}", 4 + k)));
    }
    sameAsReference();
    EXPECT_EQ(store.usage()->size(), 2U);
}

// A cache.db of version 1 gets its totals computed when it is migrated to version 2.
TEST(StorageCacheIndex, TotalsAreFilledWhenMigratingAnExistingCache) {
    DbConnection db = memoryDb();
    ASSERT_TRUE(migrate(db, cacheSchemaMigrations().first(1)));
    for (int i = 0; i < 3; ++i) {
        auto q = db.prepare(
            "INSERT INTO tiles (provider, key, path, size, content_hash, stored_at, "
            "last_access, pinned) VALUES ('ot', :key, 'p', :size, 'h', 1, 1, :pinned)");
        ASSERT_TRUE(q);
        q->bindValue(QStringLiteral(":key"), QString::number(i));
        q->bindValue(QStringLiteral(":size"), 10 * (i + 1));
        q->bindValue(QStringLiteral(":pinned"), i == 2 ? 1 : 0);
        ASSERT_TRUE(execute(*q));
    }
    auto report = migrate(db, cacheSchemaMigrations());
    ASSERT_TRUE(report) << report.error().message;
    EXPECT_EQ(report->fromVersion, 1);
    EXPECT_EQ(report->toVersion, 2);
    const auto usage = CacheIndexStore(db).usage();
    ASSERT_TRUE(usage);
    ASSERT_EQ(usage->size(), 1U);
    EXPECT_EQ(usage->front().entries, 3);
    EXPECT_EQ(usage->front().bytes, 60U);
    EXPECT_EQ(usage->front().pinnedEntries, 1);
    EXPECT_EQ(usage->front().pinnedBytes, 30U);
}

TEST(StorageAdapters, LedgerAndCacheIndexThroughServices) {
    auto userDb = StorageService::start({});
    ASSERT_TRUE(userDb) << userDb.error().message;
    auto cacheDb = StorageService::start({std::nullopt, cacheSchemaMigrations()});
    ASSERT_TRUE(cacheDb) << cacheDb.error().message;
    EXPECT_EQ((*cacheDb)->info().migration.toVersion, 2);
    const std::array presets{providerFixture("ot", "OT")};
    ASSERT_TRUE((*userDb)
                    ->submit([&](DbConnection& c) { return ProviderStore(c).syncBuiltin(presets); })
                    .get());

    StorageUsageLedger ledger(**userDb);
    const std::int64_t now = 1'800'000'000;
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(ledger.record({"ot", now - (i * 3600), "D30", std::nullopt, 200, 1}));
    }
    auto quota = ds::net::quotaStatus(ledger, "ot", 50, now);
    ASSERT_TRUE(quota);
    EXPECT_EQ(quota->used, 3);
    EXPECT_EQ(quota->remaining, 47);

    StorageCacheIndex index(**cacheDb);
    ds::net::CacheEntry e{"ot", "k", "ot/k.bin",   1,    "", "", "", std::string(64, 'f'),
                          1,    1,   std::nullopt, false};
    ASSERT_TRUE(index.put(e));
    EXPECT_EQ(**index.find("ot", "k"), e);
    EXPECT_TRUE(*index.setPinned("ot", "k", true));
    EXPECT_EQ(index.list("")->size(), 1U);
    const auto usage = index.usage();  // Aggregated on the storage thread.
    ASSERT_TRUE(usage);
    ASSERT_EQ(usage->size(), 1U);
    EXPECT_EQ(usage->front().pinnedEntries, 1);
    ASSERT_TRUE(index.remove("ot", "k"));
    EXPECT_FALSE(*index.find("ot", "k"));
}


// --- Missions (FR-MIS-01a, FR-MIS-12, FR-DB-09) -------------------------------------------------

MissionIndexRecord missionRow(const char* key, const char* origin = "builtin") {
    MissionIndexRecord r;
    r.missionKey = key;
    r.title = std::string("Mission ") + key;
    r.origin = origin;
    r.chapter = "basics";
    r.filePath = std::string("/missions/") + key + ".mission.json";
    r.fileSha256 = std::string(64, 'a');
    return r;
}

MissionAttemptRecord attempt(const char* key, const char* outcome, int stars, double score,
                             double duration) {
    MissionAttemptRecord a;
    a.missionKey = key;
    a.startedAt = "2026-06-21T10:00:00Z";
    a.outcome = outcome;
    a.stars = stars;
    a.score = score;
    a.durationS = duration;
    a.resultsJson = R"({"objectives": []})";
    return a;
}

TEST(StorageMissions, SyncKeepsProgressOfMissingMissions) {
    DbConnection db = migratedDb();
    MissionStore store(db);
    ASSERT_TRUE(store.sync("builtin", {missionRow("m1"), missionRow("m2")}));
    ASSERT_TRUE(store.recordAttempt(attempt("m2", "succeeded", 2, 1500.0, 80.0)));
    ASSERT_TRUE(store.recordAttempt(attempt("m2", "succeeded", 3, 1800.0, 60.0)));
    ASSERT_TRUE(store.recordAttempt(attempt("m2", "failed", 0, 300.0, 20.0)));
    // m2's file disappears: the row stays (missing) with its progress.
    auto changed = missionRow("m1");
    changed.title = "Renamed";
    changed.fileSha256 = std::string(64, 'b');
    ASSERT_TRUE(store.sync("builtin", {changed}));
    const auto list = store.list();
    ASSERT_TRUE(list) << list.error().message;
    ASSERT_EQ(list->size(), 2U);
    EXPECT_EQ((*list)[0].mission.title, "Renamed");
    EXPECT_EQ((*list)[0].mission.status, "valid");
    EXPECT_EQ((*list)[0].progress.attempts, 0);
    EXPECT_FALSE((*list)[0].progress.bestTimeS);
    EXPECT_EQ((*list)[1].mission.status, "missing");
    EXPECT_EQ((*list)[1].progress.attempts, 3);
    EXPECT_EQ((*list)[1].progress.successes, 2);
    EXPECT_EQ((*list)[1].progress.bestStars, 3);
    EXPECT_DOUBLE_EQ((*list)[1].progress.bestScore, 1800.0);
    EXPECT_DOUBLE_EQ(*(*list)[1].progress.bestTimeS, 60.0);
    // User missions are synchronised separately and do not mark built-in ones missing.
    ASSERT_TRUE(store.sync("user", {missionRow("u1", "user")}));
    EXPECT_EQ((*store.find("m1"))->mission.status, "valid");
    EXPECT_FALSE(store.sync("user", {missionRow("m3", "builtin")}));
}

TEST(StorageMissions, InvalidMissionsKeepTheirErrors) {
    DbConnection db = migratedDb();
    MissionStore store(db);
    auto bad = missionRow("bad", "user");
    bad.status = "invalid";
    bad.validationErrorsJson = R"(["objectives[1].target: unknown item \"pad2\""])";
    ASSERT_TRUE(store.upsert(bad));
    const auto found = store.find("bad");
    ASSERT_TRUE(found && *found);
    EXPECT_EQ((*found)->mission, bad);
    EXPECT_FALSE(store.find("nope").value());
    bad.validationErrorsJson = "not json";
    EXPECT_FALSE(store.upsert(bad));
    bad.validationErrorsJson.clear();
    bad.status = "broken";
    EXPECT_FALSE(store.upsert(bad));
}

TEST(StorageMissions, AttemptsBestAndValidation) {
    DbConnection db = migratedDb();
    MissionStore store(db);
    ASSERT_TRUE(store.upsert(missionRow("m1")));
    ASSERT_TRUE(store.upsert(missionRow("m2")));
    auto a = attempt("m1", "succeeded", 2, 1500.0, 80.0);
    a.terrainDataHash = std::string(64, 'c');
    const auto id = store.recordAttempt(a);
    ASSERT_TRUE(id) << id.error().message;
    ASSERT_TRUE(store.recordAttempt(attempt("m1", "succeeded", 2, 1600.0, 90.0)));
    ASSERT_TRUE(store.recordAttempt(attempt("m2", "aborted", 0, 0.0, 5.0)));
    const auto all = store.attempts();
    ASSERT_TRUE(all);
    EXPECT_EQ(all->size(), 3U);
    const auto m1 = store.attempts("m1");
    ASSERT_EQ(m1->size(), 2U);
    EXPECT_EQ(m1->back().id, *id);
    EXPECT_EQ(m1->back().terrainDataHash, a.terrainDataHash);
    const auto best = store.bestAttempt("m1");
    ASSERT_TRUE(best && *best);
    EXPECT_DOUBLE_EQ((*best)->score, 1600.0);
    EXPECT_FALSE(store.recordAttempt(attempt("unknown", "failed", 0, 0.0, 1.0)));
    EXPECT_FALSE(store.recordAttempt(attempt("m1", "failed", 2, 0.0, 1.0)));  // Stars need success.
    EXPECT_FALSE(store.recordAttempt(attempt("m1", "won", 0, 0.0, 1.0)));
    auto badJson = attempt("m1", "failed", 0, 0.0, 1.0);
    badJson.resultsJson = "[]";
    EXPECT_FALSE(store.recordAttempt(badJson));
    EXPECT_EQ(store.clearAttempts().value(), 3);
    EXPECT_FALSE(store.bestAttempt("m1").value());
}

}  // namespace

TEST(StorageVehicleProfiles, BuiltInSyncNeverOverwritesUserProfiles) {
    DbConnection db = migratedDb();
    VehicleProfileStore store(db);
    // A user profile already uses a key that a later release ships.
    ASSERT_TRUE(store.saveUser(profile("camera-250g", "My camera drone", R"({"mine":1})")));
    const std::vector<VehicleProfileRecord> shipped{
        profile("fpv-5in-racer", "5-inch FPV racer", R"({"v":1})"),
        profile("camera-250g", "Sub-250 g camera drone", R"({"v":1})")};
    const auto first = store.syncBuiltIn(shipped);
    ASSERT_TRUE(first) << first.error().message;
    EXPECT_EQ(*first, (ProfileSyncReport{.inserted = 1, .updated = 0, .skipped = 1}));
    // Second start: nothing changes; a new release changes one profile.
    EXPECT_EQ(*store.syncBuiltIn(shipped), (ProfileSyncReport{.skipped = 1}));
    std::vector<VehicleProfileRecord> next = shipped;
    next[0].paramsJson = R"({"v":2})";
    EXPECT_EQ(*store.syncBuiltIn(next), (ProfileSyncReport{.updated = 1, .skipped = 1}));

    const auto mine = store.find("camera-250g");
    ASSERT_TRUE(mine && *mine);
    EXPECT_EQ((*mine)->origin, "user");
    EXPECT_EQ((*mine)->paramsJson, R"({"mine":1})");
    const auto fpv = store.find("fpv-5in-racer");
    ASSERT_TRUE(fpv && *fpv);
    EXPECT_EQ((*fpv)->origin, "builtin");
    EXPECT_EQ((*fpv)->paramsJson, R"({"v":2})");
    // Built-in first, then by name.
    const auto all = store.list();
    ASSERT_TRUE(all);
    ASSERT_EQ(all->size(), 2U);
    EXPECT_EQ(all->front().key, "fpv-5in-racer");
    EXPECT_TRUE(store.list("ground")->empty());
    EXPECT_EQ(store.list("aerial")->size(), 2U);
}

TEST(StorageVehicleProfiles, BuiltInProfilesAreReadOnly) {
    DbConnection db = migratedDb();
    VehicleProfileStore store(db);
    const std::vector<VehicleProfileRecord> shipped{profile("survey-1500g", "Survey quad")};
    ASSERT_TRUE(store.syncBuiltIn(shipped));
    const auto overwrite = store.saveUser(profile("survey-1500g", "Hacked"));
    ASSERT_FALSE(overwrite);
    EXPECT_EQ(overwrite.error().code, StorageErrorCode::InvalidValue);
    const auto removed = store.remove("survey-1500g");
    ASSERT_FALSE(removed);
    EXPECT_EQ(removed.error().code, StorageErrorCode::InvalidValue);
    // A copy under a new key is a normal user profile.
    ASSERT_TRUE(store.saveUser(profile("survey-copy", "Survey quad (copy)")));
    EXPECT_TRUE(*store.remove("survey-copy"));
    EXPECT_FALSE(*store.remove("survey-copy"));
}

TEST(StorageVehicleProfiles, RejectsInvalidRecords) {
    DbConnection db = migratedDb();
    VehicleProfileStore store(db);
    EXPECT_FALSE(store.saveUser(profile("", "No key")));
    EXPECT_FALSE(store.saveUser(profile("k", "")));
    EXPECT_FALSE(store.saveUser(profile("k", "Array", "[1, 2]")));
    EXPECT_FALSE(store.saveUser(profile("k", "Broken", "{")));
    VehicleProfileRecord boat = profile("boat", "Boat");
    boat.vehicleType = "marine";
    EXPECT_FALSE(store.saveUser(boat));
    // A sync with one invalid record changes nothing.
    const std::vector<VehicleProfileRecord> bad{profile("a", "A"), profile("b", "B", "nope")};
    EXPECT_FALSE(store.syncBuiltIn(bad));
    EXPECT_TRUE(store.list()->empty());
}

TEST(StorageInputProfiles, SaveFindReplaceAndRemove) {
    DbConnection db = migratedDb();
    InputProfileStore store(db);
    InputProfileRecord radio;
    radio.deviceGuid = "0300aa";
    radio.name = "Radio AETR";
    radio.mappingJson = R"({"schemaVersion":1})";
    const auto id = store.save(radio);
    ASSERT_TRUE(id) << id.error().message;
    InputProfileRecord pad = radio;
    pad.deviceGuid = "0300bb";
    pad.name = "Gamepad mode 2";
    ASSERT_TRUE(store.save(pad));
    // Same device, type and name: replaced, same id.
    radio.mappingJson = R"({"schemaVersion":1,"filterHz":20})";
    EXPECT_EQ(*store.save(radio), *id);

    const auto found = store.find("0300aa", "aerial", "Radio AETR");
    ASSERT_TRUE(found && *found);
    EXPECT_EQ((*found)->mappingJson, radio.mappingJson);
    EXPECT_FALSE(*store.find("0300aa", "ground", "Radio AETR"));
    EXPECT_EQ(store.list()->size(), 2U);
    EXPECT_EQ(store.list(std::string_view("0300bb"))->size(), 1U);
    EXPECT_TRUE(*store.remove(*id));
    EXPECT_FALSE(*store.remove(*id));

    InputProfileRecord invalid = pad;
    invalid.mappingJson = "[]";
    EXPECT_FALSE(store.save(invalid));
    invalid = pad;
    invalid.name.clear();
    EXPECT_FALSE(store.save(invalid));
}

TEST(StorageSessions, InsertUpdateListAndProfileLink) {
    DbConnection db = migratedDb();
    VehicleProfileStore profiles(db);
    const std::vector<VehicleProfileRecord> shipped{profile("camera-250g", "Camera drone")};
    ASSERT_TRUE(profiles.syncBuiltIn(shipped));
    SessionStore store(db);
    SessionRecord s;
    s.vehicleProfileKey = "camera-250g";
    s.startedAt = "2026-06-21T10:00:00Z";
    const auto id = store.insert(s);
    ASSERT_TRUE(id) << id.error().message;
    s.id = *id;
    s.durationS = 312.5;
    s.maxAltitudeAglM = 48.0;
    s.maxSpeedMs = 14.2;
    s.distanceM = 1830.0;
    s.energyUsedWh = 6.1;
    s.crashes = 1;
    EXPECT_TRUE(*store.update(s));

    SessionRecord older;
    older.vehicleProfileKey = "deleted-profile";  // Unknown: stored without a link.
    older.startedAt = "2026-06-20T08:00:00Z";
    ASSERT_TRUE(store.insert(older));
    const auto list = store.recent();
    ASSERT_TRUE(list);
    ASSERT_EQ(list->size(), 2U);
    EXPECT_EQ(list->front(), s);
    EXPECT_EQ(list->back().vehicleProfileKey, "");
    EXPECT_EQ(store.recent(1)->size(), 1U);

    SessionRecord bad = s;
    bad.distanceM = -1.0;
    EXPECT_FALSE(store.update(bad));
    bad = s;
    bad.maxSpeedMs = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(store.insert(bad));
    bad = s;
    bad.startedAt.clear();
    EXPECT_FALSE(store.insert(bad));
    SessionRecord missing = s;
    missing.id = 9999;
    EXPECT_FALSE(*store.update(missing));
    EXPECT_TRUE(*store.remove(*id));
    EXPECT_EQ(store.recent()->size(), 1U);
}

namespace {

TEST(StorageRecordings, SaveFlightWithTelemetryReplayAndAttemptLink) {
    DbConnection db = migratedDb();
    MissionStore missions(db);
    ASSERT_TRUE(missions.sync("builtin", {missionRow("m1")}));
    const auto attemptId = missions.recordAttempt(attempt("m1", "succeeded", 3, 900.0, 42.0));
    ASSERT_TRUE(attemptId);

    SessionRecord s;
    s.startedAt = "2026-06-21T10:00:00Z";
    s.durationS = 42.0;
    std::vector<TelemetryRow> samples;
    for (int i = 0; i < 841; ++i) {
        TelemetryRow r;
        r.tS = i * 0.05;
        r.posY = 2.0 + i;
        r.altAgl = i;
        r.batteryV = 8.2 - i * 1e-4;
        samples.push_back(r);
    }
    samples[3].speed = std::nan("");  // Stored as NULL, read back as NaN.
    ReplayRecord replay;
    replay.missionKey = "m1";
    replay.durationS = 42.0;
    replay.ticks = 21000;
    replay.metaJson = R"({"format": 1, "header": {}})";
    replay.inputs = {'D', 'S', 'R', 'I', 1, 0x40, 0, 0, 1, 0, 0, 0xFF};

    RecordingStore store(db);
    const auto id = store.saveFlight(s, samples, replay, *attemptId);
    ASSERT_TRUE(id) << id.error().message;

    auto back = store.telemetry(*id);
    ASSERT_TRUE(back);
    ASSERT_EQ(back->size(), samples.size());
    EXPECT_TRUE(std::isnan((*back)[3].speed));
    (*back)[3].speed = samples[3].speed = 0.0;
    EXPECT_EQ(*back, samples);

    const auto stored = store.replay(*id);
    ASSERT_TRUE(stored && *stored);
    replay.sessionId = *id;
    EXPECT_EQ(**stored, replay);

    const auto sessions = SessionStore(db).recent();
    ASSERT_TRUE(sessions && sessions->size() == 1);
    EXPECT_EQ(sessions->front().missionKey, "m1");
    EXPECT_TRUE(sessions->front().hasReplay);
    const auto attempts = missions.attempts("m1");
    ASSERT_TRUE(attempts && attempts->size() == 1);
    EXPECT_EQ(attempts->front().sessionId, *id);

    // Deleting the session takes its telemetry and replay with it.
    EXPECT_TRUE(*SessionStore(db).remove(*id));
    EXPECT_TRUE(store.telemetry(*id)->empty());
    EXPECT_FALSE(store.replay(*id)->has_value());
    EXPECT_FALSE(missions.attempts("m1")->front().sessionId.has_value());
}

TEST(StorageRecordings, AFailedSaveLeavesNothingBehind) {
    DbConnection db = migratedDb();
    RecordingStore store(db);
    SessionRecord s;
    s.startedAt = "2026-06-21T10:00:00Z";
    ReplayRecord replay;
    replay.metaJson = "not json";
    EXPECT_FALSE(store.saveFlight(s, std::vector<TelemetryRow>(5), replay));
    s.vehicleType = "boat";
    EXPECT_FALSE(store.saveFlight(s, std::vector<TelemetryRow>(5), std::nullopt));
    EXPECT_TRUE(SessionStore(db).recent()->empty());
    QSqlQuery q = *db.prepare("SELECT COUNT(*) FROM telemetry_samples");
    ASSERT_TRUE(q.exec() && q.next());
    EXPECT_EQ(q.value(0).toInt(), 0);
}

}  // namespace
