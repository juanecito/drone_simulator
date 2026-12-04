// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "ds/astro/time.hpp"
#include "ds/geo/coordinates.hpp"
#include "ds/input/control.hpp"
#include "ds/items/registry.hpp"
#include "ds/missions/flight_rules.hpp"
#include "ds/physics/aerial_vehicle.hpp"
#include "ds/physics/failures.hpp"
#include "ds/physics/ground_vehicle.hpp"
#include "ds/physics/humanoid_vehicle.hpp"
#include "ds/physics/vehicle_factory.hpp"
#include "ds/physics/wind.hpp"
#include "ds/sim/events.hpp"
#include "ds/sim/launch_platform.hpp"
#include "ds/sim/mission_session.hpp"
#include "ds/sim/recording.hpp"
#include "ds/sim/world_snapshot.hpp"
#include "ds/weather/weather.hpp"
#include "ds/weather/wind_levels.hpp"

/// @file
/// @brief The simulated world, advanced one fixed step at a time — runnable headless, without
/// GUI or OpenGL (FR-LOOP-05, FR-LOOP-08). Deterministic for a given configuration and input
/// sequence (FR-X-05).
/// @ingroup sim

namespace ds::sim {

/// @brief Terrain lookup: height, normal, friction and material at world (x, z). Must be
/// thread-safe.
using GroundFunction = physics::GroundQuery;

/// @brief Flat ground at height 0 (tests).
[[nodiscard]] GroundFunction flatGround(double heightM = 0.0);

/// @brief Line of sight over the terrain @p ground: true unless the terrain rises above the
/// straight line between the two points (sampled every ≤ 5 m, at most 400 samples).
[[nodiscard]] missions::LineOfSightFunction terrainLineOfSight(GroundFunction ground);

/// @brief Configuration of a world.
struct WorldConfig {
    physics::VehicleProfile profile;    ///< Vehicle (aerial or ground).
    std::uint64_t seed = 1;             ///< Session seed (sensors, wind).
    GroundFunction ground;              ///< Terrain (flat ground at 0 if empty).
    std::optional<double> waterLevelM;  ///< Water surface, if any.
    double originAltitudeM = 0.0;       ///< AMSL altitude of world height 0.
    weather::AirConditions air;         ///< Air at the ground (without @ref weather).
    weather::WindSettings wind;         ///< Wind level and direction (without @ref weather).
    weather::WindLevelTable windTable = weather::WindLevelTable::builtIn();  ///< Levels.
    /// Weather generator settings (FR-WX-01). Without them the weather is a clear sky with
    /// @ref air, @ref wind and @ref visibilityM, seeded with the session seed.
    std::optional<weather::WeatherSettings> weather;
    /// Weather presets (FR-WX-01).
    weather::WeatherPresetTable weatherPresets = weather::WeatherPresetTable::builtIn();
    double roughnessM = 0.03;          ///< Surface roughness for the wind profile.
    physics::Vec3 startPosition{0.0};  ///< Take-off point (x, z; placed on the ground).
    double startHeadingRad = 0.0;      ///< Initial heading.
    astro::UtcTime startUtc{};         ///< Simulation clock at the start.
    /// Geographic position of world (0, 0, 0) (sun position for the flight rules).
    geo::Geodetic geoOrigin{};
    double visibilityM = 60'000.0;  ///< Visibility (VLOS limit; without @ref weather).
};

/// @brief Flight rules in free mode (FR-MIS-06d): the default rules, checked from the pilot's
/// position, shown as warnings; with @ref enforce a rule broken for longer than allowed ends
/// the flight (FlightRuleBrokenEvent).
struct FreeFlightRules {
    physics::Vec3 pilotPosition{0.0};  ///< Pilot on the ground (the eye is 1.7 m above).
    bool enforce = false;              ///< End the flight when a rule is broken.
};

/// @brief Maps a transmitter flight-mode index to the vehicle's mode.
[[nodiscard]] physics::FlightMode toFlightMode(int index) noexcept;

/// @brief Maps a transmitter mode index to the ground drone's drive mode: 0 and 1 (the
/// default) = Manual, 2 and above = Speed control.
[[nodiscard]] physics::DriveMode toDriveMode(int index) noexcept;

/// @brief Converts device controls into the vehicle's pilot command.
[[nodiscard]] physics::PilotCommand toPilotCommand(const input::ControlInputs& controls) noexcept;

/// @brief One vehicle in its environment.
class World {
public:
    /// @brief Builds the world and places the vehicle at the start position.
    explicit World(WorldConfig config);
    ~World();
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&&) = delete;
    World& operator=(World&&) = delete;

    /// @brief Puts the vehicle back at the start, refills the battery, restarts the wind and
    /// the statistics, and publishes SimResetEvent.
    void reset();
    /// @brief Moves the take-off point and resets.
    void resetAt(const physics::Vec3& position, double headingRad);
    /// @brief Failure injection (FR-PHY-15): starts @p failure now (missions schedule them;
    /// free mode injects from the Simulation tab). A reset ends every failure.
    void injectFailure(const physics::Failure& failure);
    /// @brief Ends every injected failure.
    void clearFailures();
    /// @brief The active injected failures.
    [[nodiscard]] const physics::FailureInjector& failures() const noexcept { return failures_; }
    /// @brief Advances one step of @p dt seconds with @p controls (FR-LOOP-05 order).
    void tick(const input::ControlInputs& controls, double dt);

    /// @brief Replaces the terrain (the vehicle is lifted onto it if it ended up below).
    void setGround(GroundFunction ground, std::optional<double> waterLevelM,
                   double originAltitudeM);
    /// @brief Replaces the weather generator settings (FR-WX-01). The weather keeps its clock;
    /// the wind changes without restarting.
    void setWeather(const weather::WeatherSettings& settings);
    /// @brief Changes the air at the ground (the temperature, QNH and humidity overrides of the
    /// weather settings).
    void setAir(const weather::AirConditions& air);
    /// @brief Changes the wind level and direction of the weather settings (restarts the wind
    /// model with the session seed).
    void setWind(const weather::WindSettings& wind);
    /// @brief Sets the simulation clock.
    void setUtc(astro::UtcTime utc) noexcept;
    /// @brief Replaces the vehicle (new profile, either type) and resets.
    void setProfile(const physics::VehicleProfile& profile);
    /// @brief Changes the visibility override of the weather settings (VLOS limit).
    void setVisibility(double visibilityM);
    /// @brief Changes the geographic origin (sun position).
    void setGeoOrigin(const geo::Geodetic& origin) noexcept;

    /// @brief Flies @p session (null ends the mission). Free-mode rules are not checked while
    /// a mission runs: the mission checks its own. A recorded session that has ticked ends
    /// here (the next reset starts a new one).
    void setMission(std::unique_ptr<MissionSession> session);
    /// @brief The mission being flown, or null.
    [[nodiscard]] MissionSession* mission() noexcept { return mission_.get(); }
    /// @brief Retries the mission (recorded for replays).
    void retryMission();
    /// @brief Aborts the mission (recorded for replays).
    void abortMission();

    // --- Recording and replays (FR-X-05, FR-X-06) ---------------------------------------
    /// @brief Records every session from the next reset on — or from now, if the world has
    /// not ticked since the last one — or stops recording: the replay log and 20 Hz telemetry. A
    /// session runs from one reset to the next. While recording, analog controls are quantised to
    /// the stored 16-bit grid (quantized()).
    void setRecording(bool enabled);
    /// @brief Whether sessions are recorded.
    [[nodiscard]] bool recording() const noexcept { return recordingEnabled_; }
    /// @brief The application's description of the scene (terrain, environment, items), copied
    /// into the header of the sessions that start from now on — and of the current one if it
    /// has not ticked yet.
    void setSceneTag(common::Json scene);
    /// @brief Ends the current session's recording (before shutting down).
    void finishRecording();
    /// @brief Sessions finished since the last call (sessions without a tick are dropped).
    [[nodiscard]] std::vector<FlightRecording> takeRecordings();
    /// @brief Plays @p log (FR-X-06): the world is put back into the state of the header —
    /// vehicle, seeds, clock, weather, take-off point — and then ticks with the recorded
    /// controls, time steps and changes, ignoring the controls and time step tick() gets.
    /// At the end the world stops advancing. The ground, the water and the items must already
    /// be those of the header's scene; @p mission is a new session of the header's mission
    /// (null in free flight). Nothing is recorded while a replay plays.
    common::Result<void> startReplay(ReplayLog log, std::unique_ptr<MissionSession> mission);
    /// @brief Ends the replay (the world stays where it is; recording resumes at the next
    /// reset).
    void stopReplay();
    /// @brief Position in the replay.
    [[nodiscard]] ReplayStatus replayStatus() const noexcept;
    /// @brief Free-mode flight rules; nullopt switches them off.
    void setFreeFlightRules(std::optional<FreeFlightRules> rules);
    /// @brief Items of the free-flight scene (Items tab): obstacles outside missions. During a
    /// mission the mission's own items are the obstacles.
    void setFreeItems(const std::vector<items::Item>& freeItems);
    /// @brief The free-flight scene's items.
    [[nodiscard]] const items::ItemRegistry& freeItems() const noexcept { return freeItems_; }
    /// @brief Apparent sun elevation at the origin, degrees (updated every simulated second).
    [[nodiscard]] double sunElevationDeg() const noexcept { return sunElevationDeg_; }

    /// @brief Surface a vehicle point at @p point stands on (FR-GND-03, FR-ITM-13): the terrain,
    /// or the top of a ramp, a bridge deck or the launch platform under the point that is not
    /// above it (by more than 2 cm). Decks and the platform are paved.
    [[nodiscard]] physics::GroundSample surfaceAt(const physics::Vec3& point) const;
    /// @brief The level pad an aerial drone starts from on sloped ground (and can land back
    /// on), placed at every reset; nullopt on flat ground and for ground drones.
    [[nodiscard]] const std::optional<LaunchPlatform>& launchPlatform() const noexcept {
        return platform_;
    }

    /// @brief Fills @p snapshot (allocation-free for a reused snapshot).
    void fillSnapshot(WorldSnapshot& snapshot) const;
    /// @brief Event bus (handlers run on the simulation thread).
    [[nodiscard]] EventBus& events() noexcept { return events_; }
    /// @brief The vehicle.
    [[nodiscard]] physics::Vehicle& vehicle() noexcept { return *vehicle_; }
    /// @brief The vehicle.
    [[nodiscard]] const physics::Vehicle& vehicle() const noexcept { return *vehicle_; }
    /// @brief The vehicle if it is an aerial drone, else null.
    [[nodiscard]] physics::AerialVehicle* aerialVehicle() noexcept;
    /// @brief The vehicle if it is an aerial drone, else null.
    [[nodiscard]] const physics::AerialVehicle* aerialVehicle() const noexcept;
    /// @brief The vehicle if it is a ground drone, else null.
    [[nodiscard]] physics::GroundVehicle* groundVehicle() noexcept;
    /// @brief The vehicle if it is a ground drone, else null.
    [[nodiscard]] const physics::GroundVehicle* groundVehicle() const noexcept;
    /// @brief The vehicle as a humanoid, or null.
    [[nodiscard]] physics::HumanoidVehicle* humanoidVehicle() noexcept;
    /// @brief The vehicle as a humanoid, or null.
    [[nodiscard]] const physics::HumanoidVehicle* humanoidVehicle() const noexcept;
    /// @brief Wind model.
    [[nodiscard]] const physics::WindModel& wind() const noexcept { return wind_; }
    /// @brief Weather generator settings in use.
    [[nodiscard]] const weather::WeatherSettings& weatherSettings() const noexcept {
        return weatherSettings_;
    }
    /// @brief The weather now (its clock restarts with the session).
    [[nodiscard]] const weather::WeatherState& weather() const noexcept { return weather_.state(); }
    /// @brief Air at the ground now.
    [[nodiscard]] const weather::AirConditions& air() const noexcept {
        return weather_.state().conditions.air;
    }
    /// @brief Visibility at the vehicle's height above the ground (in a cloud or above a fog
    /// layer it differs from the ground value).
    [[nodiscard]] double visibilityAtVehicle() const noexcept;
    /// @brief Environment of the last tick.
    [[nodiscard]] const physics::EnvironmentSample& environment() const noexcept { return env_; }
    /// @brief Configuration.
    [[nodiscard]] const WorldConfig& config() const noexcept { return config_; }
    /// @brief Simulated seconds since the start.
    [[nodiscard]] double time() const noexcept { return time_; }
    /// @brief Ticks since the start.
    [[nodiscard]] std::uint64_t tickCount() const noexcept { return ticks_; }
    /// @brief Simulation clock.
    [[nodiscard]] astro::UtcTime utc() const noexcept;
    /// @brief Flight statistics.
    [[nodiscard]] const SessionStats& stats() const noexcept { return stats_; }
    /// @brief Pilot controls of the last tick.
    [[nodiscard]] const input::ControlInputs& controls() const noexcept { return controls_; }

private:
    physics::EnvironmentSample sampleEnvironment(const physics::Vec3& position) const;
    [[nodiscard]] const items::ItemRegistry& activeItems() const noexcept;
    void restartWind();
    void placeLaunchPlatform();
    void rebuildWeather();
    void applyWeatherToWind();
    void publishVehicleEvents();
    void resolveObstacles();
    void updateSun();
    void checkFreeRules();
    void tickBody(const input::ControlInputs& controls, double dt);
    void beginRecording();
    void recordCommand(common::Json command);
    void recordTick(const input::ControlInputs& controls, double dt);
    void sampleTelemetry();
    void applyReplayCommands();
    bool sceneChangedMidSession();

    WorldConfig config_;
    std::unique_ptr<physics::Vehicle> vehicle_;
    physics::WindModel wind_;
    weather::WeatherSettings weatherSettings_;
    weather::WeatherGenerator weather_;
    double windLevelApplied_ = 0.0;  // Weather wind the wind model was last set to.
    double windFromApplied_ = 0.0;
    physics::EnvironmentSample env_;
    physics::SurfaceQuery surfaceQuery_;  ///< surfaceAt(), for the vehicle's contacts.
    EventBus events_;
    physics::FailureInjector failures_;
    double time_ = 0.0;
    std::uint64_t ticks_ = 0;
    std::uint64_t resets_ = 0;
    astro::UtcTime clockBase_{};
    double clockBaseTime_ = 0.0;
    physics::Vec3 home_{0.0};
    std::optional<LaunchPlatform> platform_;
    SessionStats stats_;
    physics::Vec3 lastPosition_{0.0};
    input::ControlInputs controls_;
    std::unique_ptr<MissionSession> mission_;
    items::ItemRegistry freeItems_;
    std::vector<missions::VehicleIncident> incidents_;
    std::optional<FreeFlightRules> freeRules_;
    std::unique_ptr<missions::FlightRulesMonitor> freeMonitor_;
    double sunElevationDeg_ = 45.0;
    double sunUpdatedAtS_ = -1e9;
    double sessionStartS_ = 0.0;          ///< time_ at the last reset.
    std::uint64_t sessionStartTick_ = 0;  ///< ticks_ at the last reset.
    bool inTick_ = false;                 ///< Changes made inside tick() are not recorded commands.

    struct ActiveRecording {
        FlightRecording recording;
        InputEncoder encoder;
        double lastDt = 0.0;
        std::uint64_t samples = 0;
    };
    bool recordingEnabled_ = false;
    common::Json sceneTag_ = common::Json::object();
    std::optional<ActiveRecording> recording_;
    std::vector<FlightRecording> finished_;

    struct ActiveReplay {
        ReplayLog log;
        std::optional<InputDecoder> decoder;
        std::size_t nextCommand = 0;
        std::uint64_t tick = 0;
        double dt = 0.0;
        double timeS = 0.0;
        double durationS = 0.0;
        bool finished = false;
    };
    std::unique_ptr<ActiveReplay> replay_;  // Heap: the decoder points into its log.
};

}  // namespace ds::sim
