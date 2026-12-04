// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "ds/common/error.hpp"
#include "ds/common/json.hpp"
#include "ds/physics/aerial_profile.hpp"
#include "ds/physics/frames.hpp"
#include "ds/physics/powertrain.hpp"
#include "ds/physics/profile_params.hpp"
#include "ds/physics/surface.hpp"

/// @file
/// @brief Humanoid walking robot profile: body, legs, gait, balance controller, power, battery,
/// sensors and limits; its JSON form (`assets/vehicles/ground/*.json` with
/// `"locomotion": "biped"`) and derived performance figures (Vehicle tab).
/// @details A humanoid is a ground drone that walks: it is stored as vehicle type "ground",
/// uses the ground controls (drive = walking speed, steering = turn rate) and can be the
/// vehicle of ground missions. Model and equations: docs/HUMANOID_MODEL.md.
/// @ingroup physics

namespace ds::physics {

/// @brief Whole-body mass properties and outline. The legs are light next to the torso and
/// are treated as massless: the robot is one rigid body standing on its feet.
struct HumanoidBodyParams {
    double massKg = 50.0;              ///< All-up mass (with the battery).
    double heightM = 1.80;             ///< Standing height, sole to the top of the head.
    double comHeightM = 0.95;          ///< Centre of mass above the soles, standing.
    double shoulderWidthM = 0.44;      ///< Shoulder width (collision shape, model).
    double hipWidthM = 0.22;           ///< Distance between the hip joints.
    double depthM = 0.24;              ///< Chest depth, front to back.
    double inertiaXxKgM2 = 8.0;        ///< Roll inertia about the centre of mass.
    double inertiaYyKgM2 = 8.5;        ///< Pitch inertia about the centre of mass.
    double inertiaZzKgM2 = 1.4;        ///< Yaw inertia about the centre of mass.
    double dragAreaForwardM2 = 0.40;   ///< C_d·A along body x.
    double dragAreaSideM2 = 0.25;      ///< C_d·A along body y.
    double dragAreaVerticalM2 = 0.12;  ///< C_d·A along body z.
    double crashSpeedMs = 7.0;         ///< Impact speed of a body part that breaks it.
};

/// @brief Legs and feet. Each stance leg is a force servo between the hip and the sole.
struct LegParams {
    double legLengthM = 0.86;       ///< Hip joint to sole, leg straight.
    double hipBelowComM = 0.09;     ///< Hip joints below the centre of mass.
    double footLengthM = 0.24;      ///< Sole length.
    double footWidthM = 0.10;       ///< Sole width.
    double stiffnessNPerM = 18000;  ///< Height servo stiffness (whole body on its legs).
    double dampingNsPerM = 1700;    ///< Height servo damping.
    double maxForceN = 1600.0;      ///< Strongest push of the legs together.
    double soleGrip = 1.0;          ///< Sole grip relative to the reference rubber sole.
};

/// @brief Gait and walking commands.
struct GaitParams {
    double stepTimeS = 0.5;          ///< Duration of one step (single support).
    double maxStepLengthM = 0.70;    ///< Longest step forwards (foot to foot).
    double stepWidthM = 0.22;        ///< Nominal distance between the feet, sideways.
    double maxStepUpM = 0.22;        ///< Highest step up onto a ledge.
    double footClearanceM = 0.08;    ///< Swing foot lift.
    double maxSpeedMs = 1.4;         ///< Walking speed at full stick forwards.
    double maxReverseSpeedMs = 0.5;  ///< Walking speed at full stick backwards.
    double maxTurnRateDps = 60.0;    ///< Turn rate at full steering.
    double accelerationMs2 = 0.8;    ///< Speed command ramp.
    double speedExpo = 0.2;          ///< 0 … 1: softer response around neutral.
    double failsafeDelayS = 0.5;     ///< RC loss → stop and stand.
};

/// @brief Balance controller (capture-point stepping with centre-of-pressure control).
struct BalanceParams {
    double postureFrequencyHz = 1.0;  ///< Bandwidth of the upright posture servo.
    double postureDamping = 0.9;      ///< Damping ratio of the posture servo.
    double dcmGain = 1.5;             ///< Standing: capture-point feedback gain.
};

/// @brief Electrical loads besides the battery.
struct HumanoidPowerParams {
    double computeW = 100.0;           ///< Computers, sensors, radios (always on).
    double standingW = 60.0;           ///< Joint servos holding the robot upright.
    double costOfTransport = 0.25;     ///< Extra walking losses per (weight × speed).
    double actuatorEfficiency = 0.65;  ///< Battery power → positive mechanical work.
};

/// @brief Operating limits.
struct HumanoidLimits {
    double wadingDepthM = 0.50;  ///< Deepest water it can walk through.
    double stuckDetectS = 5.0;   ///< No progress while walking for this long ⇒ stuck.
    double maxSlopeDeg = 25.0;   ///< Steepest foothold the ankles can stand on.
    double fallTiltDeg = 40.0;   ///< Body tilt past which it has fallen.
};

/// @brief Complete humanoid profile.
struct HumanoidProfile {
    std::string key;            ///< Stable key, e.g. "humanoid-180cm-50kg".
    std::string name;           ///< Display name.
    std::string description;    ///< Short description.
    HumanoidBodyParams body;    ///< Body.
    LegParams legs;             ///< Legs and feet.
    GaitParams gait;            ///< Gait and walking commands.
    BalanceParams balance;      ///< Balance controller.
    HumanoidPowerParams power;  ///< Electrical loads.
    BatteryParams battery{.chemistry = Chemistry::LiIon,
                          .cellsInSeries = 14,
                          .capacityAh = 45.0,
                          .cellResistanceOhm = 0.004,
                          .maxDischargeC = 5.0,
                          .massKg = 10.0,
                          .heatCapacityJPerK = 9000.0,
                          .coolingWPerK = 4.0,
                          .lowCellVoltage = 3.4,
                          .criticalCellVoltage = 3.2,
                          .cutoffCellVoltage = 2.9};          ///< Battery pack.
    SensorParams sensors;                                     ///< IMU, barometer, GPS, compass.
    HumanoidLimits limits;                                    ///< Water, stuck, slope, fall.
    CameraParams camera{.uptiltDeg = -10.0, .fovDeg = 90.0};  ///< Head camera.
    /// Model file drawn instead of the procedural body (FR-GFX-12); empty = procedural.
    std::string modelFile;

    /// @brief Hip joint of the left (side −1) or right (side +1) leg in the body frame
    /// (x forward, y right, z down), relative to the centre of mass.
    [[nodiscard]] Vec3 hipBody(double side) const noexcept;
    /// @brief Longest hip-to-sole distance at which a leg still pushes (leg plus half a foot:
    /// heel strike and toe-off).
    [[nodiscard]] double legReachM() const noexcept;
    /// @brief Energy of the battery when full, Wh.
    [[nodiscard]] double batteryEnergyWh() const noexcept;
};

/// @brief Parses a profile; error messages name the JSON path of every bad value.
[[nodiscard]] common::Result<HumanoidProfile> humanoidProfileFromJson(const common::Json& json);
/// @brief Reads a profile file.
[[nodiscard]] common::Result<HumanoidProfile> loadHumanoidProfile(
    const std::filesystem::path& file);
/// @brief Serialises a profile (round-trips through humanoidProfileFromJson()).
[[nodiscard]] common::Json humanoidProfileToJson(const HumanoidProfile& profile);
/// @brief True if @p json is a humanoid profile (`vehicleType` "ground", `locomotion` "biped").
[[nodiscard]] bool isHumanoidProfileJson(const common::Json& json);

/// @brief An editable numeric humanoid profile parameter (Vehicle tab).
using HumanoidParamDescriptor = BasicParamDescriptor<HumanoidProfile>;

/// @brief All editable numeric parameters, in display order. The JSON reader uses the same
/// ranges, so the editor can never produce a profile the loader rejects.
[[nodiscard]] std::span<const HumanoidParamDescriptor> humanoidParameters();

/// @brief Standing limit on one surface material.
struct FootholdLimit {
    SurfaceMaterial material = SurfaceMaterial::Grass;  ///< Surface.
    double maxSlopeDeg = 0.0;                           ///< Steepest slope it can walk up.
    bool frictionLimited = true;  ///< The soles slip (true) or the ankles run out (false) first.
};

/// @brief Performance figures derived from a profile with the model's own equations.
struct HumanoidStats {
    double topSpeedMs = 0.0;            ///< Fastest walk (speed command and step length).
    double cadenceSpm = 0.0;            ///< Steps per minute.
    double stepLengthAtTopM = 0.0;      ///< Step length at the top speed.
    double pendulumPeriodS = 0.0;       ///< 2π·√(h/g): the time scale of balance.
    double standingPowerW = 0.0;        ///< Battery power standing still.
    double cruiseSpeedMs = 0.0;         ///< Speed of the range estimate (70 % of the top).
    double cruisePowerW = 0.0;          ///< Battery power at that speed on level ground.
    double cruiseCurrentA = 0.0;        ///< Battery current at that speed.
    double energyWh = 0.0;              ///< Battery energy when full.
    double standingEnduranceH = 0.0;    ///< Standing time on a full pack.
    double walkingEnduranceH = 0.0;     ///< Walking time at the cruise speed.
    double rangeKm = 0.0;               ///< Distance at the cruise speed.
    std::vector<FootholdLimit> slopes;  ///< Steepest slope per material.
};

/// @brief Computes HumanoidStats for @p profile.
[[nodiscard]] HumanoidStats computeHumanoidStats(const HumanoidProfile& profile);

}  // namespace ds::physics
