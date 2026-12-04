// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

// Unit tests of the humanoid robot (walking ground drone): profile, derived figures, and the
// robot driven headless through the world (standing, walking, turning, stopping, push
// recovery, falls, slopes, slipping, water, battery, failsafe, determinism).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

#include "ds/common/json.hpp"
#include "ds/common/math.hpp"
#include "ds/physics/humanoid_profile.hpp"
#include "ds/physics/humanoid_vehicle.hpp"
#include "ds/physics/vehicle_factory.hpp"
#include "ds/sim/world.hpp"

namespace {

using namespace ds;
using physics::GaitState;
using physics::HumanoidProfile;
using physics::SurfaceMaterial;
using physics::Vec3;

HumanoidProfile humanoid() {
    auto p = physics::loadHumanoidProfile(std::filesystem::path(DS_TEST_ASSETS_DIR) / "vehicles" /
                                          "ground" / "humanoid-180cm-50kg.json");
    EXPECT_TRUE(p.has_value()) << (p ? "" : p.error().message);
    return p ? *p : HumanoidProfile{};
}

// Inclined plane rising by @p slopeDeg towards the north (−z); all of it made of @p material.
sim::GroundFunction plane(double slopeDeg, SurfaceMaterial material) {
    const double t = std::tan(common::degToRad(slopeDeg));
    return [t, material](double /*x*/, double z) {
        physics::GroundSample g;
        g.heightM = -t * z;
        g.normal = glm::normalize(Vec3(0.0, 1.0, t));
        g.material = material;
        return g;
    };
}

sim::WorldConfig humanoidWorld(sim::GroundFunction ground = plane(0.0, SurfaceMaterial::Paved)) {
    sim::WorldConfig c;
    c.profile = humanoid();
    c.seed = 11;
    c.ground = std::move(ground);
    c.startHeadingRad = 0.0;  // North (−z).
    return c;
}

// Drives a world with fixed controls; the arm switch is cycled first.
struct Walker {
    sim::World& world;
    input::ControlInputs controls{};
    double dt = 0.002;

    void run(double seconds) {
        const int n = static_cast<int>(std::lround(seconds / dt));
        for (int i = 0; i < n; ++i) {
            world.tick(controls, dt);
        }
    }
    void arm() {
        controls.arm = false;
        run(0.1);
        controls.arm = true;
        run(0.1);
    }
    [[nodiscard]] physics::VehicleTelemetry telemetry() const {
        return world.vehicle().telemetry();
    }
    [[nodiscard]] GaitState gait() const { return telemetry().humanoid.gait; }
    [[nodiscard]] const physics::RigidBodyState& body() const {
        return world.vehicle().bodyState();
    }
};

double headingDeg(const sim::World& w) {
    return common::radToDeg(physics::eulerFromOrientation(w.vehicle().bodyState().orientation).yaw);
}

// --- Profile ---------------------------------------------------------------------------------

TEST(HumanoidProfile, ReferenceProfileLoadsAndRoundTrips) {
    const HumanoidProfile p = humanoid();
    EXPECT_EQ(p.key, "humanoid-180cm-50kg");
    EXPECT_DOUBLE_EQ(p.body.massKg, 50.0);
    EXPECT_DOUBLE_EQ(p.body.heightM, 1.80);
    EXPECT_EQ(p.battery.chemistry, physics::Chemistry::LiIon);
    // High-capacity pack: about 2.3 kWh.
    EXPECT_NEAR(p.batteryEnergyWh(), 2300.0, 150.0);
    const auto again = physics::humanoidProfileFromJson(physics::humanoidProfileToJson(p));
    ASSERT_TRUE(again.has_value()) << again.error().message;
    EXPECT_EQ(physics::humanoidProfileToJson(*again), physics::humanoidProfileToJson(p));
    // Through the type-dispatching reader: a ground drone that walks.
    const auto any = physics::vehicleProfileFromJson(physics::humanoidProfileToJson(p));
    ASSERT_TRUE(any.has_value());
    EXPECT_TRUE(physics::isHumanoid(*any));
    EXPECT_EQ(physics::profileType(*any), physics::VehicleType::Ground);
    EXPECT_EQ(physics::profileKey(*any), "humanoid-180cm-50kg");
    EXPECT_EQ(physics::vehicleProfileToJson(*any)["locomotion"], "biped");
}

TEST(HumanoidProfile, RejectsBadValuesWithTheirPaths) {
    common::Json j = physics::humanoidProfileToJson(humanoid());
    j["legs"]["legLengthM"] = 0.5;  // Hips 0.86 m high.
    j["legs"]["maxForceN"] = 100;   // Cannot carry its weight.
    j["body"]["comHeightM"] = 2.0;  // Above the head.
    j["gait"]["stepTimeS"] = -1;
    const auto r = physics::humanoidProfileFromJson(j);
    ASSERT_FALSE(r.has_value());
    const std::string& e = r.error().message;
    EXPECT_NE(e.find("legs/legLengthM"), std::string::npos) << e;
    EXPECT_NE(e.find("legs/maxForceN"), std::string::npos) << e;
    EXPECT_NE(e.find("body/comHeightM"), std::string::npos) << e;
    EXPECT_NE(e.find("gait/stepTimeS"), std::string::npos) << e;
    // A rover file is not a humanoid, and the dispatching reader keeps it a rover.
    common::Json rover;
    ASSERT_NO_THROW(rover = common::Json::parse(R"({"vehicleType": "ground"})"));
    EXPECT_FALSE(physics::isHumanoidProfileJson(rover));
    EXPECT_FALSE(physics::humanoidProfileFromJson(rover).has_value());
}

TEST(HumanoidProfile, DerivedFigures) {
    const HumanoidProfile p = humanoid();
    const physics::HumanoidStats s = physics::computeHumanoidStats(p);
    EXPECT_DOUBLE_EQ(s.topSpeedMs, 1.4);  // 0.7 m steps every 0.5 s.
    EXPECT_DOUBLE_EQ(s.cadenceSpm, 120.0);
    EXPECT_NEAR(s.pendulumPeriodS, 1.956, 0.01);
    EXPECT_DOUBLE_EQ(s.standingPowerW, 160.0);
    EXPECT_GT(s.cruisePowerW, s.standingPowerW);
    EXPECT_GT(s.standingEnduranceH, 10.0);
    EXPECT_GT(s.walkingEnduranceH, 5.0);
    EXPECT_GT(s.rangeKm, 20.0);
    // Packed snow: the soles slip; asphalt: the ankles run out first.
    for (const physics::FootholdLimit& l : s.slopes) {
        if (l.material == SurfaceMaterial::Snow) {
            EXPECT_TRUE(l.frictionLimited);
            EXPECT_NEAR(l.maxSlopeDeg, 16.7, 0.1);
        } else if (l.material == SurfaceMaterial::Paved) {
            EXPECT_FALSE(l.frictionLimited);
            EXPECT_DOUBLE_EQ(l.maxSlopeDeg, 25.0);
        }
    }
}

// --- Standing and walking ---------------------------------------------------------------------

TEST(HumanoidVehicle, StandsStillOnItsFeet) {
    sim::World world(humanoidWorld());
    ASSERT_NE(world.humanoidVehicle(), nullptr);
    Walker w{world};
    const Vec3 start = w.body().position;
    w.run(5.0);
    const physics::VehicleTelemetry t = w.telemetry();
    EXPECT_EQ(t.humanoid.gait, GaitState::Standing);
    EXPECT_LT(glm::length(w.body().position - start), 0.01);
    EXPECT_NEAR(w.body().position.y, 0.95, 0.01);
    EXPECT_LT(t.humanoid.tiltDeg, 0.5);
    EXPECT_GT(t.humanoid.balanceMarginM, 0.0);
    // Each foot carries half the weight.
    EXPECT_NEAR(t.humanoid.feet[0].loadN, 0.5 * 50.0 * physics::kGravity, 10.0);
    EXPECT_NEAR(t.humanoid.feet[1].loadN, 0.5 * 50.0 * physics::kGravity, 10.0);
    EXPECT_NEAR(t.humanoid.powerW, 160.0, 5.0);
    EXPECT_EQ(t.humanoid.steps, 0);
    EXPECT_TRUE(t.onGround);
}

TEST(HumanoidVehicle, WalksStraightAtItsTopSpeed) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    ASSERT_TRUE(w.world.vehicle().armed());
    w.controls.drive = 1.0;
    w.run(4.0);  // Speed ramp and the first steps.
    EXPECT_EQ(w.gait(), GaitState::Walking);
    const Vec3 a = w.body().position;
    w.run(10.0);
    const Vec3 b = w.body().position;
    const double speed = -(b.z - a.z) / 10.0;  // North.
    EXPECT_NEAR(speed, 1.4, 0.1);
    EXPECT_LT(std::abs(b.x - a.x), 0.5);
    EXPECT_LT(std::abs(headingDeg(world)), 3.0);
    const physics::VehicleTelemetry t = w.telemetry();
    EXPECT_NEAR(t.humanoid.cadenceSpm, 120.0, 5.0);
    EXPECT_NEAR(t.humanoid.stepLengthM, 0.7, 0.1);
    EXPECT_LT(t.humanoid.tiltDeg, 10.0);
    EXPECT_NEAR(t.ground.odometrySpeedMs, 1.4, 0.2);
    EXPECT_FALSE(t.ground.rolledOver);
}

TEST(HumanoidVehicle, StopsOnBothFeetWhenTheStickIsReleased) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.drive = 0.6;
    w.run(5.0);
    ASSERT_EQ(w.gait(), GaitState::Walking);
    w.controls.drive = 0.0;
    w.run(4.0);
    EXPECT_EQ(w.gait(), GaitState::Standing);
    EXPECT_LT(glm::length(w.body().velocity), 0.05);
    const physics::VehicleTelemetry t = w.telemetry();
    // Feet side by side.
    const Vec3 d = t.humanoid.feet[1].position - t.humanoid.feet[0].position;
    EXPECT_LT(std::abs(d.z), 0.15);
    EXPECT_NEAR(std::abs(d.x), 0.22, 0.1);
}

TEST(HumanoidVehicle, WalksBackwards) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.drive = -1.0;
    w.run(4.0);
    const Vec3 a = w.body().position;
    w.run(4.0);
    const double speed = (w.body().position.z - a.z) / 4.0;  // South.
    EXPECT_NEAR(speed, 0.5, 0.1);
}

TEST(HumanoidVehicle, TurnsOnTheSpotToTheRightWithRightSteering) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.steering = 1.0;
    w.run(3.0);
    const Vec3 start = w.body().position;
    const double before = headingDeg(world);
    w.run(1.0);
    const double turned = common::wrapDegrees180(headingDeg(world) - before);
    EXPECT_NEAR(turned, 60.0, 12.0);  // Clockwise.
    EXPECT_LT(glm::length(w.body().position - start), 0.4);
    w.controls.steering = 0.0;
    w.run(3.0);
    EXPECT_EQ(w.gait(), GaitState::Standing);
}

TEST(HumanoidVehicle, WalksARightHandCircle) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.drive = 0.7;
    w.controls.steering = 0.5;
    w.run(3.0);
    const double before = headingDeg(world);
    w.run(4.0);
    EXPECT_GT(common::wrapDegrees180(headingDeg(world) - before), 60.0);
    EXPECT_EQ(w.gait(), GaitState::Walking);
    EXPECT_LT(w.telemetry().humanoid.tiltDeg, 15.0);
}

// --- Balance ----------------------------------------------------------------------------------

TEST(HumanoidVehicle, RecoversFromAPushWithAStep) {
    for (const Vec3 push : {Vec3(0.0, 0.0, -0.6), Vec3(0.5, 0.0, 0.0), Vec3(0.0, 0.0, 0.4)}) {
        sim::World world(humanoidWorld());
        Walker w{world};
        w.run(1.0);
        world.humanoidVehicle()->push(push);
        bool stepped = false;
        for (int i = 0; i < 40; ++i) {
            w.run(0.1);
            stepped = stepped || w.gait() == GaitState::Walking;
        }
        EXPECT_TRUE(stepped) << push.x << " " << push.z;
        EXPECT_EQ(w.gait(), GaitState::Standing) << push.x << " " << push.z;
        EXPECT_FALSE(w.telemetry().ground.rolledOver);
        EXPECT_LT(glm::length(w.body().velocity), 0.05);
    }
}

TEST(HumanoidVehicle, AHardShoveKnocksItOver) {
    sim::World world(humanoidWorld());
    Walker w{world};
    int falls = 0;
    (void)world.events().subscribe<sim::RolloverEvent>([&](const sim::RolloverEvent&) { ++falls; });
    w.run(1.0);
    world.humanoidVehicle()->push(Vec3(3.5, 0.0, 0.0));
    w.run(4.0);
    EXPECT_EQ(falls, 1);
    const physics::VehicleTelemetry t = w.telemetry();
    EXPECT_EQ(t.humanoid.gait, GaitState::Fallen);
    EXPECT_TRUE(t.ground.rolledOver);
    EXPECT_GT(t.humanoid.tiltDeg, 60.0);  // Lying down.
    EXPECT_LT(w.body().position.y, 0.4);
    // It cannot be armed again before a reset.
    w.arm();
    EXPECT_FALSE(world.vehicle().armed());
    EXPECT_EQ(world.vehicle().telemetry().armBlock, physics::ArmBlock::RolledOver);
}

// --- Terrain ----------------------------------------------------------------------------------

TEST(HumanoidVehicle, ClimbsWithinItsLimitsAndSlipsBeyondThem) {
    const auto climb = [](double slopeDeg, SurfaceMaterial material) {
        sim::World world(humanoidWorld(plane(slopeDeg, material)));
        Walker w{world};
        w.arm();
        w.controls.drive = 0.5;
        const double z0 = w.body().position.z;
        w.run(10.0);
        return std::pair{-(w.body().position.z - z0), w.telemetry()};
    };
    // 15° of grass (μ 0.55, 29°): up it goes.
    const auto [grass, tg] = climb(15.0, SurfaceMaterial::Grass);
    EXPECT_GT(grass, 3.0);
    EXPECT_FALSE(tg.ground.rolledOver);
    // 20° of packed snow (μ 0.3, 16.7°): the soles slip and it gets nowhere.
    const auto [snow, ts] = climb(20.0, SurfaceMaterial::Snow);
    EXPECT_LT(snow, 1.0);
    // 30° of asphalt: past what the ankles allow (25°).
    const auto [steep, tp] = climb(30.0, SurfaceMaterial::Paved);
    EXPECT_LT(steep, 1.0);
}

TEST(HumanoidVehicle, StandsOnASlopeWithinItsGrip) {
    sim::World world(humanoidWorld(plane(12.0, SurfaceMaterial::Grass)));
    Walker w{world};
    const Vec3 start = w.body().position;
    w.run(5.0);
    EXPECT_EQ(w.gait(), GaitState::Standing);
    EXPECT_LT(glm::length(w.body().position - start), 0.05);
    EXPECT_LT(w.telemetry().humanoid.tiltDeg, 2.0);  // Upright, not square to the slope.
}

// A 1 m wide step of @p heightM across the path, 2 m ahead (north).
sim::GroundFunction ledge(double heightM) {
    return [heightM](double /*x*/, double z) {
        physics::GroundSample g;
        g.heightM = z < -2.0 ? heightM : 0.0;
        g.material = SurfaceMaterial::Paved;
        return g;
    };
}

TEST(HumanoidVehicle, StepsUpALowLedgeButNotAWall) {
    {
        sim::World world(humanoidWorld(ledge(0.15)));
        Walker w{world};
        w.arm();
        w.controls.drive = 0.4;
        w.run(12.0);
        EXPECT_LT(w.body().position.z, -3.0);
        EXPECT_NEAR(w.body().position.y, 0.15 + 0.95, 0.05);
        EXPECT_FALSE(w.telemetry().ground.rolledOver);
    }
    {
        sim::World world(humanoidWorld(ledge(0.6)));
        int stuck = 0;
        (void)world.events().subscribe<sim::VehicleStuckEvent>(
            [&](const sim::VehicleStuckEvent&) { ++stuck; });
        Walker w{world};
        w.arm();
        w.controls.drive = 0.4;
        w.run(12.0);
        EXPECT_GT(w.body().position.z, -2.0);
        EXPECT_LT(w.body().position.z, -1.0);      // It stopped close to the wall...
        EXPECT_EQ(w.gait(), GaitState::Standing);  // ...on both feet...
        EXPECT_EQ(stuck, 1);                       // ...and says it cannot go on.
        // Turning away frees it.
        w.controls.drive = 0.0;
        w.controls.steering = 1.0;
        w.run(3.0);
        w.controls.steering = 0.0;
        w.controls.drive = 0.4;
        const Vec3 a = w.body().position;
        w.run(3.0);
        EXPECT_GT(glm::length(w.body().position - a), 0.8);
    }
}

TEST(HumanoidVehicle, WadesShallowWaterAndDrownsInDeepWater) {
    const auto wade = [](double depth) {
        sim::WorldConfig c = humanoidWorld();
        c.waterLevelM = depth;
        sim::World world(c);
        int drowned = 0;
        (void)world.events().subscribe<sim::WaterEnteredEvent>(
            [&](const sim::WaterEnteredEvent&) { ++drowned; });
        Walker w{world};
        w.arm();
        w.controls.drive = 0.5;
        w.run(3.0);
        return std::pair{drowned, w.telemetry()};
    };
    const auto [shallow, ts] = wade(0.3);
    EXPECT_EQ(shallow, 0);
    EXPECT_EQ(ts.humanoid.gait, GaitState::Walking);
    const auto [deep, td] = wade(0.7);
    EXPECT_EQ(deep, 1);
    EXPECT_EQ(td.humanoid.gait, GaitState::Fallen);
    EXPECT_TRUE(td.ground.inWater);
}

// --- Power, controls, determinism ---------------------------------------------------------------

TEST(HumanoidVehicle, WalkingPowerMatchesTheDerivedFigures) {
    const HumanoidProfile p = humanoid();
    const physics::HumanoidStats stats = physics::computeHumanoidStats(p);
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.drive = 0.7;  // About 70 % of the top speed after the expo.
    w.run(5.0);
    const double wh0 = w.telemetry().battery.consumedWh;
    const Vec3 a = w.body().position;
    w.run(20.0);
    const double speed = glm::length(w.body().position - a) / 20.0;
    const double power = (w.telemetry().battery.consumedWh - wh0) * 3600.0 / 20.0;
    // The derived figure at the measured speed.
    const double t = p.gait.stepTimeS;
    const double l = speed * t;
    const double expected = stats.standingPowerW +
                            50.0 * physics::kGravity / p.body.comHeightM * l * l / 8.0 / t /
                                p.power.actuatorEfficiency +
                            p.power.costOfTransport * 50.0 * physics::kGravity * speed;
    EXPECT_NEAR(power, expected, 0.25 * expected) << "speed " << speed;
    EXPECT_GT(power, stats.standingPowerW + 50.0);
}

TEST(HumanoidVehicle, FailsafeStopsItAndItStands) {
    sim::World world(humanoidWorld());
    Walker w{world};
    w.arm();
    w.controls.drive = 1.0;
    w.run(4.0);
    w.controls.linkValid = false;
    w.run(5.0);
    const physics::VehicleTelemetry t = w.telemetry();
    EXPECT_TRUE(t.failsafe);
    EXPECT_EQ(t.humanoid.gait, GaitState::Standing);
    EXPECT_LT(glm::length(w.body().velocity), 0.05);
}

TEST(HumanoidVehicle, AnEmptyBatteryLetsItCollapse) {
    sim::World world(humanoidWorld());
    world.vehicle().loseBatteryCapacity(0.9999);
    Walker w{world};
    w.run(5.0);
    const physics::VehicleTelemetry t = w.telemetry();
    EXPECT_EQ(t.battery.warning, physics::BatteryWarning::Depleted);
    EXPECT_EQ(t.humanoid.gait, GaitState::Fallen);
    EXPECT_DOUBLE_EQ(t.humanoid.powerW, 0.0);
    EXPECT_LT(w.body().position.y, 0.5);
}

TEST(HumanoidVehicle, IsDeterministicAndStableAtAnyTickRate) {
    const auto walk = [](double dt) {
        sim::World world(humanoidWorld());
        Walker w{world, {}, dt};
        w.arm();
        w.controls.drive = 0.8;
        w.controls.steering = 0.2;
        w.run(8.0);
        return w.world.vehicle().bodyState();
    };
    const physics::RigidBodyState a = walk(0.002);
    const physics::RigidBodyState b = walk(0.002);
    EXPECT_EQ(a.position, b.position);
    const physics::RigidBodyState slow = walk(1.0 / 240.0);
    EXPECT_LT(glm::length(slow.position - a.position), 1.0);
    EXPECT_LT(physics::tiltAngle(slow.orientation), 0.2);
}

TEST(HumanoidWorld, FillsTheSnapshotAndSwitchesToOtherVehicles) {
    sim::World world(humanoidWorld());
    EXPECT_NE(world.humanoidVehicle(), nullptr);
    EXPECT_EQ(world.groundVehicle(), nullptr);
    EXPECT_EQ(world.vehicle().type(), physics::VehicleType::Ground);
    sim::WorldSnapshot s;
    world.fillSnapshot(s);
    EXPECT_EQ(s.profileKey, "humanoid-180cm-50kg");
    EXPECT_TRUE(s.telemetry.humanoid.present);
    EXPECT_EQ(s.telemetry.ground.wheelCount, 0);
    EXPECT_NEAR(s.aglM, 0.0, 0.01);
    auto rover = physics::loadGroundProfile(std::filesystem::path(DS_TEST_ASSETS_DIR) / "vehicles" /
                                            "ground" / "rover-4wd-3kg.json");
    ASSERT_TRUE(rover.has_value());
    world.setProfile(*rover);
    EXPECT_NE(world.groundVehicle(), nullptr);
    EXPECT_FALSE(world.vehicle().telemetry().humanoid.present);
    world.setProfile(humanoid());
    EXPECT_NE(world.humanoidVehicle(), nullptr);
}

TEST(HumanoidWorld, PayloadChangesTheMassAndItStillStands) {
    sim::World world(humanoidWorld());
    world.vehicle().attachPayload(5.0, Vec3(-0.15, 0.0, -0.3), 0.02);  // A backpack.
    EXPECT_NEAR(world.vehicle().mass().massKg, 55.0, 1e-12);
    Walker w{world};
    w.arm();
    w.controls.drive = 0.6;
    w.run(6.0);
    EXPECT_EQ(w.gait(), GaitState::Walking);
    EXPECT_FALSE(w.telemetry().ground.rolledOver);
}

}  // namespace
