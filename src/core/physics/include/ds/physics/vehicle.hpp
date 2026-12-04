// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "ds/physics/aerial_profile.hpp"
#include "ds/physics/atmosphere.hpp"
#include "ds/physics/estimator.hpp"
#include "ds/physics/failures.hpp"
#include "ds/physics/pilot_command.hpp"
#include "ds/physics/powertrain.hpp"
#include "ds/physics/rigid_body.hpp"
#include "ds/physics/sensors.hpp"
#include "ds/physics/surface.hpp"

/// @file
/// @brief Common interface of aerial and ground vehicles (SPECIFICATION §4.2): rigid body,
/// battery, sensors, controller, collision shape and telemetry, so that the loop, missions,
/// cameras, HUD and storage treat both types alike.
/// @ingroup physics

namespace ds::physics {

/// @brief Vehicle type.
enum class VehicleType { Aerial, Ground };

/// @brief "aerial" or "ground" (as stored in the database).
[[nodiscard]] std::string_view vehicleTypeName(VehicleType type) noexcept;

/// @brief Terrain under a point: height and surface normal (world frame).
struct GroundSample {
    double heightM = 0.0;        ///< World height of the surface.
    Vec3 normal{0.0, 1.0, 0.0};  ///< Upward unit normal.
    double friction = 0.8;       ///< Friction coefficient of the surface material.
    SurfaceMaterial material = SurfaceMaterial::Grass;  ///< Material (tyre grip, FR-GND-04).
};

/// @brief Terrain lookup at world (x, z). Must be thread-safe.
using GroundQuery = std::function<GroundSample(double x, double z)>;

/// @brief Drivable surface under a world point: the highest of the terrain and the tops of
/// items (ramps, bridge decks) that are not above the point. A point under a bridge gets
/// the terrain; a point on the deck gets the deck.
using SurfaceQuery = std::function<GroundSample(const Vec3& point)>;

/// @brief Environment at the vehicle for one tick (computed once per tick by the world).
struct EnvironmentSample {
    AirState air;                          ///< Air at the vehicle.
    double qnhHpa = 1013.25;               ///< Altimeter setting.
    double ambientC = 15.0;                ///< Air temperature, °C (battery cooling).
    Vec3 wind{0.0};                        ///< Wind velocity, world frame.
    weather::Precipitation precipitation;  ///< Rain or snow falling (FR-WX-06).
    weather::GroundCover groundCover;      ///< Wet ground and snow (FR-WX-07).
    Vec3 groundPoint{0.0};                 ///< Terrain point under the vehicle (x, height, z).
    GroundSample ground;  ///< Surface under the vehicle (terrain or a deck; local plane).
    std::optional<double> waterLevelM;  ///< World height of the water surface, if any.
    /// Terrain lookup for contacts away from the centre (the wheels of ground drones); null
    /// ⇒ the local plane @ref ground is used everywhere. Not owned.
    const GroundQuery* groundQuery = nullptr;
    /// Surface lookup that also knows the drivable items (ramps, bridges); used instead of
    /// @ref groundQuery when set. Not owned.
    const SurfaceQuery* surfaceQuery = nullptr;
};

/// @brief A collision point inside an obstacle (see AerialVehicle::resolveObstacles()).
struct ObstacleContact {
    Vec3 normal{0.0, 1.0, 0.0};  ///< Unit world direction out of the obstacle.
    double depthM = 0.0;         ///< Penetration along @ref normal.
    std::string name;            ///< Obstacle name, for the crash reason.
    double restitution = 0.2;    ///< Fraction of the normal speed kept when bouncing off.
    double friction = 0.0;       ///< Coulomb friction coefficient along the surface.
    /// @brief Mass of the obstacle, kg. It does not move; a light obstacle takes part of the
    /// impact (the bounce is scaled by `M / (m + M)`).
    double massKg = std::numeric_limits<double>::infinity();
};

/// @brief The contact of a world point with the obstacles around it, or nullopt.
using ObstacleProbe = std::function<std::optional<ObstacleContact>(const Vec3& point)>;

/// @brief Something that happened to the vehicle during a tick.
struct VehicleEvent {
    /// @brief Event kinds.
    enum class Kind {
        Collision,        ///< Contact with an impact (value: impact speed, m/s).
        Crash,            ///< Destroyed (value: impact speed; text: reason).
        BatteryLow,       ///< Low-voltage warning.
        BatteryCritical,  ///< Critical-voltage warning.
        BatteryDepleted,  ///< Empty: motors stop.
        WaterEntered,     ///< Fell into water.
        Armed,            ///< Motors armed.
        Disarmed,         ///< Motors disarmed.
        ArmRefused,       ///< Pre-arm check failed (text: reason).
        FailsafeOn,       ///< RC link lost: failsafe landing.
        FailsafeOff,      ///< RC link back.
        NumericalReset,   ///< NaN/Inf detected: state reset (FR-PHY-17).
        Rollover,         ///< Ground: tipped onto its side or roof (FR-GND-07).
        Stuck,            ///< Ground: no progress under power (value: seconds; FR-GND-08).
    };
    Kind kind = Kind::Collision;  ///< What happened.
    double value = 0.0;           ///< Kind-specific value.
    std::string text;             ///< Kind-specific text.
};

/// @brief A point of the collision shape (body frame, relative to the centre of mass).
struct CollisionPoint {
    Vec3 body{0.0};     ///< Position.
    bool gear = false;  ///< Landing gear (meant to touch the ground) vs. arms/props/top.
};

/// @brief Battery read-out.
struct BatteryTelemetry {
    double voltage = 0.0;                           ///< Terminal voltage, V.
    double current = 0.0;                           ///< Current, A.
    double stateOfCharge = 1.0;                     ///< 0–1.
    double temperatureC = 25.0;                     ///< Pack temperature.
    double consumedMah = 0.0;                       ///< Charge used.
    double consumedWh = 0.0;                        ///< Energy used.
    int cells = 0;                                  ///< Cells in series.
    BatteryWarning warning = BatteryWarning::None;  ///< Warning state.
};

/// @brief Most wheels of any ground drone layout.
inline constexpr int kMaxWheels = 6;

/// @brief Ground-drone part of the telemetry (FR-GFX-20).
struct GroundTelemetry {
    DriveMode mode = DriveMode::Manual;            ///< Drive mode.
    int wheelCount = 0;                            ///< Wheels in use (0 for aerial).
    std::array<double, kMaxWheels> wheelSpeed{};   ///< Wheel speeds, rad/s.
    std::array<double, kMaxWheels> wheelAngle{};   ///< Wheel rotation angles (visuals).
    std::array<double, kMaxWheels> compression{};  ///< Suspension compression, m.
    std::array<double, kMaxWheels> wheelLoad{};    ///< Normal load, N.
    std::array<double, kMaxWheels> slip{};         ///< Combined slip (0 = grip).
    std::array<bool, kMaxWheels> contact{};        ///< Wheel on the ground.
    double leftCommand = 0.0;                      ///< Left motors, −1 … 1.
    double rightCommand = 0.0;                     ///< Right motors, −1 … 1.
    bool braking = false;                          ///< Brake applied.
    double speedMs = 0.0;                          ///< Forward ground speed (truth).
    double odometrySpeedMs = 0.0;                  ///< Speed from the wheel encoders.
    double odometerM = 0.0;                        ///< Distance from the wheel encoders.
    double cruiseSetpointMs = 0.0;                 ///< Speed-control target.
    double slopeDeg = 0.0;                         ///< Slope of the terrain under it.
    /// Lateral load transfer (N_right − N_left) / ΣN: ±1 = one side's wheels lifting.
    double loadTransfer = 0.0;
    double maxSlip = 0.0;                              ///< Largest wheel slip.
    SurfaceMaterial surface = SurfaceMaterial::Grass;  ///< Material under the vehicle.
    weather::GroundCover cover;                        ///< Wetness and snow on it.
    bool rolledOver = false;                           ///< On its side or roof.
    double stuckS = 0.0;                               ///< Time without progress under power.
    bool inWater = false;                              ///< Deeper than the wading depth.
    double waterDepthM = 0.0;                          ///< Water depth at the vehicle.
};

/// @brief Gait state of a humanoid (walking ground drone).
enum class GaitState {
    Standing,  ///< Both feet down, balancing.
    Shifting,  ///< Both feet down, moving the weight over the first stance foot.
    Walking,   ///< Stepping (also to recover from a push).
    Fallen,    ///< Down: the legs no longer carry it (fall, crash, empty battery, water).
};

/// @brief "Standing", "Shifting", "Walking" or "Fallen".
[[nodiscard]] std::string_view gaitStateName(GaitState state) noexcept;

/// @brief One foot of a humanoid.
struct FootTelemetry {
    Vec3 position{0.0};     ///< Sole centre, world frame.
    double yawRad = 0.0;    ///< Heading of the foot, clockwise from north.
    bool contact = false;   ///< Bearing weight.
    double loadN = 0.0;     ///< Normal load.
    bool slipping = false;  ///< Sliding: more sideways force than the sole's grip.
};

/// @brief Humanoid part of the telemetry (walking ground drones only).
struct HumanoidTelemetry {
    bool present = false;                  ///< True for a humanoid.
    GaitState gait = GaitState::Standing;  ///< Gait state.
    int stance = -1;                       ///< Stance foot: 0 left, 1 right, −1 both.
    std::array<FootTelemetry, 2> feet{};   ///< Left and right foot.
    double swingPhase = 0.0;               ///< Progress of the current step, 0 … 1.
    int steps = 0;                         ///< Steps since the reset.
    double stepLengthM = 0.0;              ///< Length of the last step, along the heading.
    double cadenceSpm = 0.0;               ///< Steps per minute (0 standing).
    Vec3 centreOfPressure{0.0};            ///< Where the ground reaction acts, world frame.
    Vec3 capturePoint{0.0};                ///< Divergent component of motion (x + v/ω), world.
    /// Distance of the capture point inside the support polygon (negative: outside, it must
    /// step).
    double balanceMarginM = 0.0;
    double tiltDeg = 0.0;             ///< Body tilt from upright.
    double powerW = 0.0;              ///< Battery power.
    double speedCommandMs = 0.0;      ///< Walking speed asked for.
    double turnRateCommandDps = 0.0;  ///< Turn rate asked for (positive = right).
};

/// @brief Telemetry of one tick (shown in the HUD and the Simulation tab).
struct VehicleTelemetry {
    VehicleType type = VehicleType::Aerial;  ///< Type.
    bool armed = false;                      ///< Motors armed.
    bool crashed = false;                    ///< Crashed (reset needed).
    bool onGround = false;                   ///< Landing gear touching the ground.
    bool failsafe = false;                   ///< RC-loss failsafe active.
    FlightMode mode = FlightMode::Angle;     ///< Flight mode.
    std::optional<RthStage> rthStage;        ///< Stage of a return to home.
    bool gpsModeUnavailable = false;         ///< Position hold / RTH asked for without GPS.
    ArmBlock armBlock = ArmBlock::None;      ///< Last arming refusal.
    double throttle = 0.0;                   ///< Pilot throttle 0–1.
    std::array<double, 4> motorCommand{};    ///< ESC commands 0–1.
    std::array<double, 4> motorRpm{};        ///< Motor speeds.
    std::array<double, 4> propAngleRad{};    ///< Propeller angles (visuals).
    double motorSpeedFraction = 0.0;         ///< Mean speed / maximum speed.
    BatteryTelemetry battery;                ///< Battery.
    EstimatedState estimate;                 ///< Flight-controller estimate.
    GpsSample gps;                           ///< Last GPS sample.
    double airspeedMs = 0.0;                 ///< Speed relative to the air.
    Vec3 wind{0.0};                          ///< Wind at the vehicle.
    double armedTimeS = 0.0;                 ///< Time since arming.
    double totalThrustN = 0.0;               ///< Sum of rotor thrust.
    GroundTelemetry ground;                  ///< Ground drones only.
    HumanoidTelemetry humanoid;              ///< Humanoids (walking ground drones) only.
};

/// @brief A simulated vehicle. Methods are called by the simulation loop in the order of
/// FR-LOOP-05: sensors → controller → integrate → collisions.
class Vehicle {
public:
    Vehicle() = default;
    virtual ~Vehicle() = default;
    Vehicle(const Vehicle&) = delete;
    Vehicle& operator=(const Vehicle&) = delete;
    Vehicle(Vehicle&&) = delete;
    Vehicle& operator=(Vehicle&&) = delete;

    /// @brief Aerial or ground.
    [[nodiscard]] virtual VehicleType type() const noexcept = 0;
    /// @brief Key of the profile it was built from.
    [[nodiscard]] virtual const std::string& profileKey() const noexcept = 0;
    /// @brief Places the vehicle at rest on the ground under @p position with heading
    /// @p headingRad; full battery at the ambient temperature; sensors powered on.
    virtual void reset(const Vec3& position, double headingRad, const EnvironmentSample& env) = 0;
    /// @brief Samples the sensors and runs the estimator.
    virtual void updateSensors(const EnvironmentSample& env, double dt) = 0;
    /// @brief Runs the onboard controller with the pilot's commands.
    virtual void updateController(const PilotCommand& command, double dt) = 0;
    /// @brief Integrates the physics over @p dt.
    virtual void integrate(const EnvironmentSample& env, double dt) = 0;
    /// @brief Contact bookkeeping: impacts, crashes, water (forces are part of integrate()).
    virtual void resolveCollisions(const EnvironmentSample& env, double dt) = 0;
    /// @brief Takes the events since the last call.
    [[nodiscard]] virtual std::vector<VehicleEvent> takeEvents() = 0;
    /// @brief Ground-truth rigid-body state.
    [[nodiscard]] virtual const RigidBodyState& bodyState() const noexcept = 0;
    /// @brief Telemetry.
    [[nodiscard]] virtual VehicleTelemetry telemetry() const = 0;
    /// @brief Collision shape.
    [[nodiscard]] virtual std::span<const CollisionPoint> collisionPoints() const noexcept = 0;
    /// @brief Height of the centre of mass above the landing gear's contact plane at rest.
    [[nodiscard]] virtual double restHeightM() const noexcept = 0;
    /// @brief Contacts with obstacles (trees, masts, buildings, gate frames, boxes): every
    /// collision point inside one is pushed out along the contact normal and its velocity into
    /// the obstacle removed; hard hits are Collision events or crashes. Call after
    /// resolveCollisions().
    virtual void resolveObstacles(const ObstacleProbe& probe) = 0;
    /// @brief True while the motors are armed.
    [[nodiscard]] virtual bool armed() const noexcept = 0;
    /// @brief Battery.
    [[nodiscard]] virtual const Battery& battery() const noexcept = 0;
    /// @brief Mass properties (including payload).
    [[nodiscard]] virtual const MassProperties& mass() const noexcept = 0;
    /// @brief Onboard (FPV) camera.
    [[nodiscard]] virtual const CameraParams& camera() const noexcept = 0;
    /// @brief Last sensor readings.
    [[nodiscard]] virtual const SensorReadings& sensors() const noexcept = 0;
    /// @brief Overrides the state (moving onto new terrain; tests).
    virtual void setBodyState(const RigidBodyState& state) noexcept = 0;
    /// @brief Attaches a payload of @p massKg at @p offsetBody with drag area @p dragAreaM2
    /// (FR-PHY-08).
    virtual void attachPayload(double massKg, const Vec3& offsetBody, double dragAreaM2) = 0;
    /// @brief Releases the payload.
    virtual void releasePayload() = 0;
    /// @brief Failure injection (FR-PHY-15): sensor errors and motor power, from now on.
    virtual void setFaults(const VehicleFaults& faults) = 0;
    /// @brief Failure injection: a battery cell fault loses @p fraction of the capacity.
    virtual void loseBatteryCapacity(double fraction) = 0;
};

}  // namespace ds::physics
