// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/physics/humanoid_profile.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include "ds/common/math.hpp"

namespace ds::physics {
namespace {

using common::Json;

// NOLINTBEGIN(cppcoreguidelines-macro-usage)
#define DS_NUMBER(ptr, group, label, unit, lo, hi, dec, member)  \
    HumanoidParamDescriptor {                                    \
        ptr, group, label, unit, lo, hi, dec, ParamKind::Number, \
            [](const HumanoidProfile& p) { return p.member; },   \
            [](HumanoidProfile& p, double v) { p.member = v; }   \
    }
#define DS_INTEGER(ptr, group, label, unit, lo, hi, member)                                   \
    HumanoidParamDescriptor {                                                                 \
        ptr, group, label, unit, lo, hi, 0, ParamKind::Integer,                               \
            [](const HumanoidProfile& p) { return static_cast<double>(p.member); },           \
            [](HumanoidProfile& p, double v) { p.member = static_cast<int>(std::lround(v)); } \
    }
// NOLINTEND(cppcoreguidelines-macro-usage)

const std::vector<HumanoidParamDescriptor>& descriptors() {
    static const std::vector<HumanoidParamDescriptor> kList = {
        // Body
        DS_NUMBER("/body/massKg", "Body", "All-up mass", "kg", 5.0, 300.0, 1, body.massKg),
        DS_NUMBER("/body/heightM", "Body", "Standing height", "m", 0.3, 3.0, 2, body.heightM),
        DS_NUMBER("/body/comHeightM", "Body", "Centre of mass height", "m", 0.15, 2.0, 3,
                  body.comHeightM),
        DS_NUMBER("/body/shoulderWidthM", "Body", "Shoulder width", "m", 0.05, 1.5, 3,
                  body.shoulderWidthM),
        DS_NUMBER("/body/hipWidthM", "Body", "Hip width", "m", 0.04, 1.0, 3, body.hipWidthM),
        DS_NUMBER("/body/depthM", "Body", "Chest depth", "m", 0.04, 1.0, 3, body.depthM),
        DS_NUMBER("/body/inertiaXxKgM2", "Body", "Roll inertia", "kg·m²", 0.01, 200.0, 2,
                  body.inertiaXxKgM2),
        DS_NUMBER("/body/inertiaYyKgM2", "Body", "Pitch inertia", "kg·m²", 0.01, 200.0, 2,
                  body.inertiaYyKgM2),
        DS_NUMBER("/body/inertiaZzKgM2", "Body", "Yaw inertia", "kg·m²", 0.01, 200.0, 2,
                  body.inertiaZzKgM2),
        DS_NUMBER("/body/dragAreaForwardM2", "Body", "Drag area forward (C_d·A)", "m²", 0.0, 4.0, 3,
                  body.dragAreaForwardM2),
        DS_NUMBER("/body/dragAreaSideM2", "Body", "Drag area sideways (C_d·A)", "m²", 0.0, 4.0, 3,
                  body.dragAreaSideM2),
        DS_NUMBER("/body/dragAreaVerticalM2", "Body", "Drag area vertical (C_d·A)", "m²", 0.0, 4.0,
                  3, body.dragAreaVerticalM2),
        DS_NUMBER("/body/crashSpeedMs", "Body", "Crash impact speed", "m/s", 0.5, 30.0, 1,
                  body.crashSpeedMs),
        // Legs
        DS_NUMBER("/legs/legLengthM", "Legs", "Leg length (hip to sole)", "m", 0.1, 1.8, 3,
                  legs.legLengthM),
        DS_NUMBER("/legs/hipBelowComM", "Legs", "Hips below the centre of mass", "m", 0.0, 0.5, 3,
                  legs.hipBelowComM),
        DS_NUMBER("/legs/footLengthM", "Legs", "Foot length", "m", 0.04, 0.6, 3, legs.footLengthM),
        DS_NUMBER("/legs/footWidthM", "Legs", "Foot width", "m", 0.02, 0.4, 3, legs.footWidthM),
        DS_NUMBER("/legs/stiffnessNPerM", "Legs", "Height servo stiffness", "N/m", 100.0, 1e6, 0,
                  legs.stiffnessNPerM),
        DS_NUMBER("/legs/dampingNsPerM", "Legs", "Height servo damping", "N·s/m", 0.0, 1e5, 0,
                  legs.dampingNsPerM),
        DS_NUMBER("/legs/maxForceN", "Legs", "Strongest leg push", "N", 10.0, 20000.0, 0,
                  legs.maxForceN),
        DS_NUMBER("/legs/soleGrip", "Legs", "Sole grip (relative)", "", 0.2, 2.0, 2, legs.soleGrip),
        // Gait
        DS_NUMBER("/gait/stepTimeS", "Gait", "Step time", "s", 0.2, 2.0, 2, gait.stepTimeS),
        DS_NUMBER("/gait/maxStepLengthM", "Gait", "Longest step", "m", 0.05, 1.5, 2,
                  gait.maxStepLengthM),
        DS_NUMBER("/gait/stepWidthM", "Gait", "Step width", "m", 0.04, 1.0, 3, gait.stepWidthM),
        DS_NUMBER("/gait/maxStepUpM", "Gait", "Highest step up", "m", 0.0, 1.0, 3, gait.maxStepUpM),
        DS_NUMBER("/gait/footClearanceM", "Gait", "Foot lift", "m", 0.01, 0.5, 3,
                  gait.footClearanceM),
        DS_NUMBER("/gait/maxSpeedMs", "Gait", "Full-stick speed forwards", "m/s", 0.1, 5.0, 2,
                  gait.maxSpeedMs),
        DS_NUMBER("/gait/maxReverseSpeedMs", "Gait", "Full-stick speed backwards", "m/s", 0.0, 3.0,
                  2, gait.maxReverseSpeedMs),
        DS_NUMBER("/gait/maxTurnRateDps", "Gait", "Full-steering turn rate", "°/s", 5.0, 360.0, 0,
                  gait.maxTurnRateDps),
        DS_NUMBER("/gait/accelerationMs2", "Gait", "Speed ramp", "m/s²", 0.05, 5.0, 2,
                  gait.accelerationMs2),
        DS_NUMBER("/gait/speedExpo", "Gait", "Speed expo", "", 0.0, 1.0, 2, gait.speedExpo),
        DS_NUMBER("/gait/failsafeDelayS", "Gait", "Failsafe delay", "s", 0.1, 10.0, 1,
                  gait.failsafeDelayS),
        // Balance
        DS_NUMBER("/balance/postureFrequencyHz", "Balance", "Posture servo bandwidth", "Hz", 0.2,
                  5.0, 2, balance.postureFrequencyHz),
        DS_NUMBER("/balance/postureDamping", "Balance", "Posture servo damping", "", 0.2, 2.0, 2,
                  balance.postureDamping),
        DS_NUMBER("/balance/dcmGain", "Balance", "Capture-point gain (standing)", "", 0.2, 5.0, 2,
                  balance.dcmGain),
        // Power
        DS_NUMBER("/power/computeW", "Power", "Computers and sensors", "W", 0.0, 2000.0, 0,
                  power.computeW),
        DS_NUMBER("/power/standingW", "Power", "Servos holding it upright", "W", 0.0, 2000.0, 0,
                  power.standingW),
        DS_NUMBER("/power/costOfTransport", "Power", "Walking losses (cost of transport)", "", 0.0,
                  3.0, 3, power.costOfTransport),
        DS_NUMBER("/power/actuatorEfficiency", "Power", "Actuator efficiency", "", 0.1, 1.0, 2,
                  power.actuatorEfficiency),
        // Battery
        DS_INTEGER("/battery/cellsInSeries", "Battery", "Cells in series", "S", 1, 30,
                   battery.cellsInSeries),
        DS_NUMBER("/battery/capacityAh", "Battery", "Capacity", "Ah", 0.5, 500.0, 2,
                  battery.capacityAh),
        DS_NUMBER("/battery/cellResistanceOhm", "Battery", "Internal resistance per cell", "Ω",
                  0.0001, 0.2, 4, battery.cellResistanceOhm),
        DS_NUMBER("/battery/maxDischargeC", "Battery", "Rated discharge", "C", 0.5, 200.0, 1,
                  battery.maxDischargeC),
        DS_NUMBER("/battery/massKg", "Battery", "Pack mass", "kg", 0.05, 100.0, 2, battery.massKg),
        DS_NUMBER("/battery/heatCapacityJPerK", "Battery", "Heat capacity", "J/K", 1.0, 200000.0, 0,
                  battery.heatCapacityJPerK),
        DS_NUMBER("/battery/coolingWPerK", "Battery", "Cooling", "W/K", 0.01, 200.0, 2,
                  battery.coolingWPerK),
        DS_NUMBER("/battery/lowCellVoltage", "Battery", "Low warning (per cell)", "V", 2.5, 4.2, 2,
                  battery.lowCellVoltage),
        DS_NUMBER("/battery/criticalCellVoltage", "Battery", "Critical warning (per cell)", "V",
                  2.5, 4.2, 2, battery.criticalCellVoltage),
        DS_NUMBER("/battery/cutoffCellVoltage", "Battery", "Cut-off (per cell)", "V", 2.0, 4.0, 2,
                  battery.cutoffCellVoltage),
        // Sensors
        DS_NUMBER("/sensors/gyroNoiseDps", "Sensors", "Gyro noise", "°/s", 0.0, 5.0, 3,
                  sensors.gyroNoiseDps),
        DS_NUMBER("/sensors/gyroBiasDps", "Sensors", "Gyro bias", "°/s", 0.0, 10.0, 3,
                  sensors.gyroBiasDps),
        DS_NUMBER("/sensors/gyroBiasWalkDps", "Sensors", "Gyro bias walk", "°/s/√s", 0.0, 1.0, 4,
                  sensors.gyroBiasWalkDps),
        DS_NUMBER("/sensors/accelNoiseMs2", "Sensors", "Accelerometer noise", "m/s²", 0.0, 5.0, 3,
                  sensors.accelNoiseMs2),
        DS_NUMBER("/sensors/accelBiasMs2", "Sensors", "Accelerometer bias", "m/s²", 0.0, 2.0, 3,
                  sensors.accelBiasMs2),
        DS_NUMBER("/sensors/vibrationMs2", "Sensors", "Vibration at full speed", "m/s²", 0.0, 50.0,
                  2, sensors.vibrationMs2),
        DS_NUMBER("/sensors/baroNoiseM", "Sensors", "Barometer noise", "m", 0.0, 5.0, 2,
                  sensors.baroNoiseM),
        DS_NUMBER("/sensors/baroRateHz", "Sensors", "Barometer rate", "Hz", 1.0, 200.0, 0,
                  sensors.baroRateHz),
        DS_NUMBER("/sensors/gpsRateHz", "Sensors", "GPS rate", "Hz", 1.0, 20.0, 0,
                  sensors.gpsRateHz),
        DS_NUMBER("/sensors/gpsHorizontalNoiseM", "Sensors", "GPS horizontal error", "m", 0.0, 20.0,
                  2, sensors.gpsHorizontalNoiseM),
        DS_NUMBER("/sensors/gpsVerticalNoiseM", "Sensors", "GPS vertical error", "m", 0.0, 30.0, 2,
                  sensors.gpsVerticalNoiseM),
        DS_NUMBER("/sensors/gpsVelocityNoiseMs", "Sensors", "GPS velocity noise", "m/s", 0.0, 2.0,
                  3, sensors.gpsVelocityNoiseMs),
        DS_NUMBER("/sensors/gpsAcquisitionS", "Sensors", "GPS time to first fix", "s", 0.0, 300.0,
                  0, sensors.gpsAcquisitionS),
        DS_NUMBER("/sensors/magNoiseDeg", "Sensors", "Compass noise", "°", 0.0, 10.0, 2,
                  sensors.magNoiseDeg),
        // Limits
        DS_NUMBER("/limits/wadingDepthM", "Limits", "Wading depth", "m", 0.0, 3.0, 2,
                  limits.wadingDepthM),
        DS_NUMBER("/limits/stuckDetectS", "Limits", "Stuck detection time", "s", 1.0, 120.0, 1,
                  limits.stuckDetectS),
        DS_NUMBER("/limits/maxSlopeDeg", "Limits", "Steepest foothold", "°", 2.0, 60.0, 0,
                  limits.maxSlopeDeg),
        DS_NUMBER("/limits/fallTiltDeg", "Limits", "Fall tilt", "°", 10.0, 80.0, 0,
                  limits.fallTiltDeg),
        // Camera
        DS_NUMBER("/camera/uptiltDeg", "Head camera", "Camera uptilt", "°", -60.0, 60.0, 0,
                  camera.uptiltDeg),
        DS_NUMBER("/camera/fovDeg", "Head camera", "Horizontal field of view", "°", 40.0, 170.0, 0,
                  camera.fovDeg),
    };
    return kList;
}

#undef DS_NUMBER
#undef DS_INTEGER

const Json* findPointer(const Json& root, std::string_view pointer) {
    try {
        const Json::json_pointer p{std::string(pointer)};
        return root.contains(p) ? &root.at(p) : nullptr;
    } catch (const Json::exception&) {
        return nullptr;
    }
}

}  // namespace

Vec3 HumanoidProfile::hipBody(double side) const noexcept {
    return {0.0, std::copysign(0.5 * body.hipWidthM, side), legs.hipBelowComM};
}

double HumanoidProfile::legReachM() const noexcept {
    return legs.legLengthM + 0.5 * legs.footLengthM;
}

double HumanoidProfile::batteryEnergyWh() const noexcept {
    // Mean of the open-circuit voltage over the discharge, times the capacity.
    double sum = 0.0;
    constexpr int kSamples = 50;
    for (int i = 0; i < kSamples; ++i) {
        const double soc = (static_cast<double>(i) + 0.5) / kSamples;
        sum += openCircuitCellVoltage(battery.chemistry, soc);
    }
    return battery.cellsInSeries * sum / kSamples * battery.capacityAh;
}

std::span<const HumanoidParamDescriptor> humanoidParameters() { return descriptors(); }

bool isHumanoidProfileJson(const Json& json) {
    return json.is_object() && json.contains("vehicleType") && json["vehicleType"] == "ground" &&
           json.contains("locomotion") && json["locomotion"] == "biped";
}

common::Result<HumanoidProfile> humanoidProfileFromJson(const Json& json) {
    if (!json.is_object()) {
        return common::makeError("vehicle profile: the document must be a JSON object");
    }
    common::JsonReader root(json);
    HumanoidProfile p;
    root.integer("schemaVersion", 1, 1);
    (void)root.choice("vehicleType", {"ground"});
    (void)root.choice("locomotion", {"biped"});
    p.key = root.string("key");
    p.name = root.string("name");
    p.description = root.string("description", "");
    p.modelFile = root.string("modelFile", "");

    // Numeric parameters: absent ones keep their defaults (forward compatibility).
    for (const HumanoidParamDescriptor& d : descriptors()) {
        const Json* value = findPointer(json, d.pointer);
        if (value == nullptr) {
            continue;
        }
        const bool typeOk =
            d.kind == ParamKind::Integer ? value->is_number_integer() : value->is_number();
        const double v = typeOk ? value->get<double>() : 0.0;
        if (!typeOk || !std::isfinite(v) || v < d.min || v > d.max) {
            root.fail(d.pointer.substr(1),
                      std::format("must be {} between {} and {}",
                                  d.kind == ParamKind::Integer ? "an integer" : "a number", d.min,
                                  d.max));
            continue;
        }
        d.set(p, v);
    }
    if (const Json* chem = findPointer(json, "/battery/chemistry"); chem != nullptr) {
        if (chem->is_string() && *chem == "lipo") {
            p.battery.chemistry = Chemistry::LiPo;
        } else if (chem->is_string() && *chem == "liion") {
            p.battery.chemistry = Chemistry::LiIon;
        } else {
            root.fail("battery/chemistry", "must be one of: lipo, liion");
        }
    }

    // Cross-field checks.
    const auto& b = p.battery;
    if (!(b.cutoffCellVoltage < b.criticalCellVoltage &&
          b.criticalCellVoltage < b.lowCellVoltage)) {
        root.fail("battery", "cell voltages must satisfy cut-off < critical < low");
    }
    if (p.body.comHeightM >= p.body.heightM) {
        root.fail("body/comHeightM", "the centre of mass must be below the top of the head");
    }
    const double hip = p.body.comHeightM - p.legs.hipBelowComM;
    if (hip > p.legs.legLengthM) {
        root.fail("legs/legLengthM",
                  std::format("the legs cannot reach the ground: hips {:.3f} m high, legs "
                              "{:.3f} m long",
                              hip, p.legs.legLengthM));
    } else if (hip < 0.6 * p.legs.legLengthM) {
        root.fail("legs/legLengthM",
                  std::format("the hips ({:.3f} m) are too low for {:.3f} m legs: it would "
                              "stand crouched",
                              hip, p.legs.legLengthM));
    }
    if (p.legs.maxForceN < 1.5 * p.body.massKg * kGravity) {
        root.fail("legs/maxForceN", std::format("the legs must push at least 1.5 × the weight "
                                                "({:.0f} N)",
                                                1.5 * p.body.massKg * kGravity));
    }
    if (p.gait.stepWidthM < p.legs.footWidthM) {
        root.fail("gait/stepWidthM", "the feet would overlap: step width below the foot width");
    }
    if (p.battery.massKg >= p.body.massKg) {
        root.fail("battery/massKg", "the battery is part of the all-up mass");
    }

    if (!root.ok()) {
        std::string text = root.errorText();
        for (std::size_t pos = text.find("~1"); pos != std::string::npos;
             pos = text.find("~1", pos)) {
            text.replace(pos, 2, "/");
        }
        return common::makeError("vehicle profile: " + text);
    }
    return p;
}

common::Result<HumanoidProfile> loadHumanoidProfile(const std::filesystem::path& file) {
    auto json = common::readJsonFile(file, std::size_t{1} << 20U);
    if (!json) {
        return std::unexpected(json.error());
    }
    auto profile = humanoidProfileFromJson(*json);
    if (!profile) {
        return common::makeError(std::format("{}: {}", file.string(), profile.error().message));
    }
    return profile;
}

Json humanoidProfileToJson(const HumanoidProfile& p) {
    Json j = Json::object();
    j["schemaVersion"] = 1;
    j["vehicleType"] = "ground";
    j["locomotion"] = "biped";
    j["key"] = p.key;
    j["name"] = p.name;
    j["description"] = p.description;
    if (!p.modelFile.empty()) {
        j["modelFile"] = p.modelFile;
    }
    for (const HumanoidParamDescriptor& d : descriptors()) {
        const Json::json_pointer ptr{std::string(d.pointer)};
        if (d.kind == ParamKind::Integer) {
            j[ptr] = static_cast<int>(std::lround(d.get(p)));
        } else {
            j[ptr] = d.get(p);
        }
    }
    j["battery"]["chemistry"] = chemistryName(p.battery.chemistry);
    return j;
}

// ---------------------------------------------------------------------------------------------
// Derived figures (the power model of the simulation for steady walking).
// ---------------------------------------------------------------------------------------------

HumanoidStats computeHumanoidStats(const HumanoidProfile& p) {
    HumanoidStats s;
    const double m = p.body.massKg;
    const double t = p.gait.stepTimeS;
    const double h = p.body.comHeightM;
    s.topSpeedMs = std::min(p.gait.maxSpeedMs, p.gait.maxStepLengthM / t);
    s.cadenceSpm = 60.0 / t;
    s.stepLengthAtTopM = s.topSpeedMs * t;
    s.pendulumPeriodS = common::kTwoPi * std::sqrt(h / kGravity);
    s.standingPowerW = p.power.computeW + p.power.standingW;
    s.energyWh = p.batteryEnergyWh();

    // Steady walking at speed v with step length L = v·T: the inverted pendulum over each
    // stance foot speeds up and slows down by ½·m·ω²·(L/2)² per step; the actuators supply
    // the positive half of that work, plus the walking losses (cost of transport).
    s.cruiseSpeedMs = 0.7 * s.topSpeedMs;
    const double length = s.cruiseSpeedMs * t;
    const double omega2 = kGravity / h;
    const double pendulumW = m * omega2 * length * length / 8.0 / t / p.power.actuatorEfficiency;
    s.cruisePowerW =
        s.standingPowerW + pendulumW + p.power.costOfTransport * m * kGravity * s.cruiseSpeedMs;
    const double volts = p.battery.cellsInSeries * openCircuitCellVoltage(p.battery.chemistry, 0.6);
    s.cruiseCurrentA = s.cruisePowerW / std::max(1e-6, volts);
    const double usable = 0.85 * s.energyWh;
    s.standingEnduranceH = usable / std::max(1e-6, s.standingPowerW);
    s.walkingEnduranceH = usable / std::max(1e-6, s.cruisePowerW);
    s.rangeKm = s.cruiseSpeedMs * s.walkingEnduranceH * 3.6;

    // Steepest slope: the soles slip (tan θ = μ) or the ankles run out of range.
    for (const SurfaceMaterial material : allSurfaceMaterials()) {
        const double mu = surfaceProperties(material).peakFriction * p.legs.soleGrip;
        const double friction = common::radToDeg(std::atan(mu));
        s.slopes.push_back(
            {material, std::min(friction, p.limits.maxSlopeDeg), friction < p.limits.maxSlopeDeg});
    }
    return s;
}

}  // namespace ds::physics
