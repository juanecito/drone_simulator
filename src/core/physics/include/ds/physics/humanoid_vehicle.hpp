// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "ds/physics/drive_controller.hpp"
#include "ds/physics/humanoid_profile.hpp"
#include "ds/physics/sensors.hpp"
#include "ds/physics/vehicle.hpp"

/// @file
/// @brief The humanoid robot: a walking ground drone. One rigid body (the legs are massless)
/// carried by the ground reaction of its stance feet; a balance controller places the feet
/// from the capture point and moves the centre of pressure within the soles; falls,
/// slipping, water, battery and the ground controls as for the rover.
/// @details Equations and figures: docs/HUMANOID_MODEL.md.
/// @ingroup physics

namespace ds::physics {

/// @brief Simulated humanoid robot.
class HumanoidVehicle final : public Vehicle {
public:
    /// @brief Robot built from @p profile; sensor noise from @p seed.
    HumanoidVehicle(const HumanoidProfile& profile, std::uint64_t seed);

    [[nodiscard]] VehicleType type() const noexcept override { return VehicleType::Ground; }
    [[nodiscard]] const std::string& profileKey() const noexcept override { return profile_.key; }
    void reset(const Vec3& position, double headingRad, const EnvironmentSample& env) override;
    void updateSensors(const EnvironmentSample& env, double dt) override;
    void updateController(const PilotCommand& command, double dt) override;
    void integrate(const EnvironmentSample& env, double dt) override;
    void resolveCollisions(const EnvironmentSample& env, double dt) override;
    void resolveObstacles(const ObstacleProbe& probe) override;
    [[nodiscard]] std::vector<VehicleEvent> takeEvents() override;
    [[nodiscard]] const RigidBodyState& bodyState() const noexcept override { return body_; }
    [[nodiscard]] VehicleTelemetry telemetry() const override;
    [[nodiscard]] std::span<const CollisionPoint> collisionPoints() const noexcept override {
        return points_;
    }
    [[nodiscard]] double restHeightM() const noexcept override;
    [[nodiscard]] bool armed() const noexcept override { return controller_.armed(); }
    [[nodiscard]] const Battery& battery() const noexcept override { return battery_; }
    [[nodiscard]] const MassProperties& mass() const noexcept override { return mass_; }
    [[nodiscard]] const CameraParams& camera() const noexcept override { return profile_.camera; }
    [[nodiscard]] const SensorReadings& sensors() const noexcept override {
        return sensors_.readings();
    }
    void setBodyState(const RigidBodyState& state) noexcept override;
    void attachPayload(double massKg, const Vec3& offsetBody, double dragAreaM2) override;
    void releasePayload() override;
    void setFaults(const VehicleFaults& faults) override;
    void loseBatteryCapacity(double fraction) override { battery_.loseCapacity(fraction); }

    /// @brief Profile.
    [[nodiscard]] const HumanoidProfile& profile() const noexcept { return profile_; }
    /// @brief Gait state.
    [[nodiscard]] GaitState gait() const noexcept { return gait_; }
    /// @brief Integration sub-steps per tick of @p dt seconds.
    [[nodiscard]] int substepsFor(double dt) const noexcept;
    /// @brief A shove: adds @p deltaVelocity (world frame, m/s) to the body (tests, collisions).
    void push(const Vec3& deltaVelocity) noexcept { body_.velocity += deltaVelocity; }
    /// @brief Natural frequency ω = √(g/h) of the inverted pendulum, 1/s.
    [[nodiscard]] double pendulumOmega() const noexcept { return omega_; }

private:
    // One foot: where its sole is and what it stands on.
    struct Foot {
        Vec3 position{0.0};          // Sole centre (world).
        double yaw = 0.0;            // Heading, clockwise from north.
        Vec3 normal{0.0, 1.0, 0.0};  // Surface normal under it.
        SurfaceMaterial material = SurfaceMaterial::Grass;
        bool contact = true;  // Bearing weight (stance) or in the air (swing).
        double load = 0.0;    // Normal load of the last evaluation.
        bool slipping = false;
    };
    // Terrain plane under one body point, sampled once per tick.
    struct ContactPlane {
        Vec3 point{0.0};
        Vec3 normal{0.0, 1.0, 0.0};
        SurfaceMaterial material = SurfaceMaterial::Grass;
    };
    // Result of one force evaluation (the first RK4 stage of a sub-step).
    struct Support {
        Vec3 force{0.0};   // Ground reaction on the body (world).
        Vec3 torque{0.0};  // Its moment about the centre of mass (world).
        Vec3 cop{0.0};     // Centre of pressure (world).
        glm::dvec2 slip{0.0};
        bool slipping = false;
        bool carried = false;  // The legs reach the ground and push.
    };

    Wrench evaluate(const RigidBodyState& s, Support* support) const;
    void step(double h);
    void sampleTerrain(const EnvironmentSample& env);
    void updateGait(const EnvironmentSample& env, double dt);
    void touchDown(const EnvironmentSample& env);
    void startStep(int stance);
    void planStep();
    void updateSupportPolygon();
    void fall(VehicleEvent::Kind kind, double value, std::string text);
    void limpFeet();
    void updateMassProperties();
    void pushEvent(VehicleEvent::Kind kind, double value = 0.0, std::string text = {});
    [[nodiscard]] Foot footAt(const EnvironmentSample& env, const Vec3& point, double yaw) const;
    [[nodiscard]] std::optional<Foot> foothold(const EnvironmentSample& env, const glm::dvec2& at,
                                               double yaw, double stanceHeight) const;
    void lookAhead(const EnvironmentSample& env);
    [[nodiscard]] DriveConditions conditions() const noexcept;
    [[nodiscard]] Vec3 pointWorld(const Vec3& body) const noexcept;
    [[nodiscard]] glm::dvec2 capturePoint(const RigidBodyState& s) const noexcept;
    [[nodiscard]] double supportHeight(const glm::dvec2& point) const noexcept;
    [[nodiscard]] Vec3 supportNormal() const noexcept;
    [[nodiscard]] double frictionLimit() const noexcept;
    [[nodiscard]] bool wantsToMove() const noexcept;

    HumanoidProfile profile_;
    SensorSuite sensors_;
    StateEstimator estimator_;
    DriveController controller_;  // Arming, failsafe and mode (its motor output is unused).
    Battery battery_;
    VehicleFaults faults_;
    RigidBodyState body_;
    MassProperties mass_;
    std::vector<CollisionPoint> points_;
    std::vector<ContactPlane> pointPlanes_;
    std::vector<double> preStepNormalSpeed_;
    std::vector<bool> pointContact_;
    double omega_ = 3.2;  // √(g/h).

    // Gait.
    GaitState gait_ = GaitState::Standing;
    std::array<Foot, 2> feet_{};       // Left, right.
    int stance_ = 0;                   // Stance foot while walking or shifting.
    double stepTime_ = 0.0;            // Time into the current step (or weight shift).
    Vec3 liftOff_{0.0};                // Where the swing foot left the ground.
    Vec3 swingTarget_{0.0};            // Where it will land.
    glm::dvec2 xiRef_{0.0};            // Standing/shifting: capture point to hold.
    glm::dvec2 xiEndRef_{0.0};         // Walking: capture point planned for the end of the step.
    glm::dvec2 nextOffset_{0.0};       // Capture point relative to the next stance foot.
    std::vector<glm::dvec2> polygon_;  // Support polygon (x, z), counter-clockwise.
    double yawRef_ = 0.0;              // Heading the posture servo holds.
    Support support_;                  // Last evaluation (telemetry, power, slip).
    int steps_ = 0;
    double lastStepLength_ = 0.0;
    double cadence_ = 0.0;
    double sinceLastStep_ = 0.0;

    // Commands.
    DriveOutput output_;
    double pilotSpeed_ = 0.0;   // Speed the pilot asks for.
    double speedTarget_ = 0.0;  // Speed the robot heads for (0 when blocked).
    double speedCmd_ = 0.0;     // Ramped walking speed command, m/s.
    double turnRateCmd_ = 0.0;  // Turn rate command, rad/s (positive = right).
    bool braking_ = false;
    // A step too high ahead: no walking on in that direction (until it turns away or backs
    // off).
    bool blocked_ = false;
    double blockedHeading_ = 0.0;
    double blockedDirection_ = 0.0;  // +1 forwards, −1 backwards.

    // Environment of the tick.
    Vec3 wind_{0.0};
    double airDensity_ = 1.225;
    std::optional<double> waterLevel_;
    double waterDepth_ = 0.0;
    double slopeDeg_ = 0.0;
    SurfaceMaterial surface_ = SurfaceMaterial::Grass;
    weather::GroundCover cover_;

    // Status.
    std::vector<VehicleEvent> events_;
    Vec3 specificForce_{0.0, 0.0, -kGravity};
    double powerW_ = 0.0;
    double odometerM_ = 0.0;
    double odometrySpeed_ = 0.0;
    double fallTimer_ = 0.0;
    double stuckTimer_ = 0.0;
    Vec3 stuckAnchor_{0.0};
    bool stuckReported_ = false;
    bool crashed_ = false;
    bool fallen_ = false;
    bool inWater_ = false;
    bool onGround_ = true;
    bool wasArmed_ = false;
    bool wasFailsafe_ = false;
    ArmBlock lastBlock_ = ArmBlock::None;
    BatteryWarning lastWarning_ = BatteryWarning::None;
    // Payload.
    double payloadMassKg_ = 0.0;
    Vec3 payloadOffset_{0.0};
    double payloadDragArea_ = 0.0;
};

}  // namespace ds::physics
