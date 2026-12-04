// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/physics/humanoid_vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "ds/common/math.hpp"
#include "ds/physics/atmosphere.hpp"

namespace ds::physics {
namespace {

using Vec2 = glm::dvec2;

// Body contacts with the terrain (penalty method, as for the other vehicles).
constexpr double kContactOmega = 120.0;
constexpr double kContactDamping = 0.7;
constexpr double kBodySlideSmoothing = 0.05;  // m/s.
constexpr double kBodyFriction = 0.5;         // Sliding body / surface peak friction.
// Integration.
constexpr double kMaxSubstepS = 0.001;
constexpr int kMaxSubsteps = 32;
// Balance and gait.
constexpr double kSoleMargin = 0.01;        // Centre of pressure kept this far inside the soles.
constexpr double kMinStepTimeLeftS = 0.02;  // Floor of the time left in a step (CoP law).
constexpr double kShiftToleranceM = 0.03;   // Weight shift done when the capture point is near.
constexpr double kShiftMinS = 0.1;
constexpr double kShiftMaxS = 0.8;
constexpr double kPushMarginM = -0.005;  // Capture point this far outside the feet ⇒ step.
constexpr double kStopSpeedMs = 0.25;    // Stops stepping below this speed...
constexpr double kStopStepM = 0.15;      // ...after a step shorter than this.
constexpr double kMoveSpeedMs = 0.05;    // Speed command that starts walking.
constexpr double kMoveTurnRad = 0.087;   // Turn rate command (5°/s) that starts walking.
constexpr double kMaxHipYawRad = 0.6;    // Heading ahead of the stance foot.
constexpr double kUnblockTurnRad = 0.5;  // Turned this far from a blocked step ⇒ free again.
constexpr double kTurnFilterS = 0.25;
constexpr double kMinSwingFraction = 0.5;  // Earliest touch-down, as a fraction of a step.
constexpr double kOutOfReachM = 0.02;      // Capture point beyond the foothold range ⇒ land.
constexpr double kStanceYawArm = 0.3;      // Free yaw moment arm of one sole / foot length.
// Events.
constexpr double kCollisionEventSpeed = 1.0;
constexpr double kFallHoldS = 0.25;
constexpr double kCollapsedHeight = 0.55;  // Centre of mass below this × its height ⇒ down.
constexpr double kStuckProgressM = 0.3;
constexpr double kStuckSpeedMs = 0.2;
constexpr double kOdometryTauS = 0.2;

Vec2 flat(const Vec3& v) { return {v.x, v.z}; }
// Heading frame on the ground (x east, z south): forward and right for a heading clockwise
// from north.
Vec2 forward2(double yaw) { return {std::sin(yaw), -std::cos(yaw)}; }
Vec2 right2(double yaw) { return {std::cos(yaw), std::sin(yaw)}; }
double cross2(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }

// Convex hull (Andrew's monotone chain), counter-clockwise in (x, z).
std::vector<Vec2> convexHull(std::vector<Vec2> pts) {
    std::ranges::sort(
        pts, [](const Vec2& a, const Vec2& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    if (pts.size() < 3) {
        return pts;
    }
    std::vector<Vec2> hull(2 * pts.size());
    std::size_t k = 0;
    for (const Vec2& p : pts) {
        while (k >= 2 && cross2(hull[k - 1] - hull[k - 2], p - hull[k - 2]) <= 0.0) {
            --k;
        }
        hull[k++] = p;
    }
    for (std::size_t i = pts.size() - 1, t = k + 1; i-- > 0;) {
        const Vec2& p = pts[i];
        while (k >= t && cross2(hull[k - 1] - hull[k - 2], p - hull[k - 2]) <= 0.0) {
            --k;
        }
        hull[k++] = p;
    }
    hull.resize(k - 1);
    return hull;
}

Vec2 closestOnSegment(const Vec2& a, const Vec2& b, const Vec2& p) {
    const Vec2 ab = b - a;
    const double len2 = glm::dot(ab, ab);
    const double t = len2 > 0.0 ? std::clamp(glm::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    return a + t * ab;
}

// Signed distance of @p p from the boundary of the convex polygon: positive inside.
double signedDistance(const std::vector<Vec2>& poly, const Vec2& p) {
    if (poly.empty()) {
        return -1.0;
    }
    if (poly.size() < 3) {
        return -glm::length(p - closestOnSegment(poly.front(), poly.back(), p));
    }
    bool inside = true;
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % poly.size()];
        if (cross2(b - a, p - a) < 0.0) {
            inside = false;
        }
        nearest = std::min(nearest, glm::length(p - closestOnSegment(a, b, p)));
    }
    return inside ? nearest : -nearest;
}

// The point of the convex polygon nearest to @p p (p itself when inside).
Vec2 clampToPolygon(const std::vector<Vec2>& poly, const Vec2& p) {
    if (poly.empty()) {
        return p;
    }
    if (poly.size() < 3) {
        return closestOnSegment(poly.front(), poly.back(), p);
    }
    if (signedDistance(poly, p) >= 0.0) {
        return p;
    }
    Vec2 best = poly.front();
    double bestDistance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec2 c = closestOnSegment(poly[i], poly[(i + 1) % poly.size()], p);
        if (const double d = glm::length(p - c); d < bestDistance) {
            bestDistance = d;
            best = c;
        }
    }
    return best;
}

// Height at (x, z) of the plane through @p point with upward normal @p n.
double planeHeight(const Vec3& point, const Vec3& n, const Vec2& at) {
    return point.y -
           (n.x * (at.x - point.x) + n.y * 0.0 + n.z * (at.y - point.z)) / std::max(n.y, 0.05);
}

}  // namespace

std::string_view gaitStateName(GaitState state) noexcept {
    switch (state) {
        case GaitState::Standing: return "Standing";
        case GaitState::Shifting: return "Shifting";
        case GaitState::Walking: return "Walking";
        case GaitState::Fallen: return "Fallen";
    }
    return "?";
}

HumanoidVehicle::HumanoidVehicle(const HumanoidProfile& profile, std::uint64_t seed)
    : profile_(profile),
      sensors_(profile.sensors, seed),
      controller_(DriveControllerParams{.failsafeDelayS = profile.gait.failsafeDelayS}),
      battery_(profile.battery),
      omega_(std::sqrt(kGravity / profile.body.comHeightM)) {
    const HumanoidBodyParams& b = profile_.body;
    const LegParams& l = profile_.legs;
    const double top = -(b.heightM - b.comHeightM);  // Body z of the top of the head.
    const double hw = 0.5 * b.hipWidthM;
    const double sw = 0.5 * b.shoulderWidthM;
    const double d = 0.5 * b.depthM;
    const double hip = l.hipBelowComM;
    const double sole = b.comHeightM;  // Body z of the soles, standing.
    // Upper body, hips, hands and knees: they touch the terrain when it falls.
    const auto add = [this](const Vec3& p, bool gear) { points_.push_back({p, gear}); };
    add({0.0, 0.0, top}, false);
    add({0.6 * d, 0.0, top + 0.12}, false);
    for (const double side : {-1.0, 1.0}) {
        add({0.0, side * sw, top + 0.30}, false);
        add({0.0, side * (hw + 0.04), hip}, false);
        add({0.0, side * (sw + 0.04), hip + 0.05}, false);
        add({0.05, side * hw, sole - 0.48 * sole}, false);
    }
    add({d, 0.0, top + 0.45}, false);
    add({-d, 0.0, top + 0.45}, false);
    add({0.8 * d, 0.0, hip}, false);
    add({-0.8 * d, 0.0, hip}, false);
    // Shins and feet: for obstacles only (the legs carry it on the terrain).
    for (const double side : {-1.0, 1.0}) {
        add({0.06, side * hw, sole - 0.25 * sole}, true);
        add({0.5 * l.footLengthM, side * hw, sole - 0.04}, true);
        add({-0.5 * l.footLengthM, side * hw, sole - 0.04}, true);
    }
    pointPlanes_.resize(points_.size());
    preStepNormalSpeed_.assign(points_.size(), 0.0);
    pointContact_.assign(points_.size(), false);
    updateMassProperties();
}

void HumanoidVehicle::updateMassProperties() {
    const HumanoidBodyParams& f = profile_.body;
    const double m0 = f.massKg;
    const double mp = payloadMassKg_;
    mass_.massKg = m0 + mp;
    const Vec3 c = mp > 0.0 ? payloadOffset_ * (mp / mass_.massKg) : Vec3(0.0);
    mass_.centreOfMassOffset = c;
    glm::dmat3 inertia(0.0);
    inertia[0][0] = f.inertiaXxKgM2;
    inertia[1][1] = f.inertiaYyKgM2;
    inertia[2][2] = f.inertiaZzKgM2;
    auto pointInertia = [](double m, const Vec3& r) {
        glm::dmat3 i(m * glm::dot(r, r));
        return i - m * glm::outerProduct(r, r);
    };
    inertia += pointInertia(m0, -c);
    if (mp > 0.0) {
        inertia += pointInertia(mp, payloadOffset_ - c);
    }
    mass_.inertia = inertia;
}

void HumanoidVehicle::attachPayload(double massKg, const Vec3& offsetBody, double dragAreaM2) {
    const Vec3 oldC = mass_.centreOfMassOffset;
    payloadMassKg_ = std::max(0.0, massKg);
    payloadOffset_ = offsetBody;
    payloadDragArea_ = std::max(0.0, dragAreaM2);
    updateMassProperties();
    body_.position += body_.orientation * (mass_.centreOfMassOffset - oldC);
}

void HumanoidVehicle::releasePayload() { attachPayload(0.0, Vec3(0.0), 0.0); }

double HumanoidVehicle::restHeightM() const noexcept {
    return profile_.body.comHeightM - mass_.centreOfMassOffset.z;
}

int HumanoidVehicle::substepsFor(double dt) const noexcept {
    return std::clamp(static_cast<int>(std::ceil(dt / kMaxSubstepS - 1e-9)), 1, kMaxSubsteps);
}

void HumanoidVehicle::setBodyState(const RigidBodyState& state) noexcept {
    // The feet move with the body (moving onto new terrain keeps the stance).
    const Vec3 delta = state.position - body_.position;
    for (Foot& f : feet_) {
        f.position += delta;
    }
    liftOff_ += delta;
    swingTarget_ += delta;
    body_ = state;
    updateSupportPolygon();
    xiRef_ = flat(0.5 * (feet_[0].position + feet_[1].position));
}

void HumanoidVehicle::pushEvent(VehicleEvent::Kind kind, double value, std::string text) {
    events_.push_back({kind, value, std::move(text)});
}

std::vector<VehicleEvent> HumanoidVehicle::takeEvents() { return std::exchange(events_, {}); }

Vec3 HumanoidVehicle::pointWorld(const Vec3& body) const noexcept {
    return body_.position + body_.orientation * (body - mass_.centreOfMassOffset);
}

DriveConditions HumanoidVehicle::conditions() const noexcept {
    DriveConditions c;
    c.batteryCritical = battery_.warning() == BatteryWarning::Critical || battery_.depleted();
    c.crashed = crashed_;
    c.rolledOver = fallen_;
    c.inWater = inWater_;
    c.odometrySpeedMs = odometrySpeed_;
    return c;
}

Vec2 HumanoidVehicle::capturePoint(const RigidBodyState& s) const noexcept {
    return flat(s.position) + flat(s.velocity) / omega_;
}

bool HumanoidVehicle::wantsToMove() const noexcept {
    return std::abs(speedCmd_) > kMoveSpeedMs || std::abs(speedTarget_) > kMoveSpeedMs ||
           std::abs(turnRateCmd_) > kMoveTurnRad;
}

HumanoidVehicle::Foot HumanoidVehicle::footAt(const EnvironmentSample& env, const Vec3& point,
                                              double yaw) const {
    Foot f;
    f.yaw = yaw;
    f.contact = true;
    GroundSample g;
    if (env.surfaceQuery != nullptr && *env.surfaceQuery) {
        g = (*env.surfaceQuery)(point);
    } else if (env.groundQuery != nullptr && *env.groundQuery) {
        g = (*env.groundQuery)(point.x, point.z);
    } else {
        g = env.ground;
        g.heightM = planeHeight(env.groundPoint, glm::normalize(env.ground.normal), flat(point));
    }
    f.position = Vec3(point.x, g.heightM, point.z);
    f.normal = glm::normalize(g.normal);
    f.material = g.material;
    return f;
}

void HumanoidVehicle::reset(const Vec3& position, double headingRad, const EnvironmentSample& env) {
    body_ = {};
    body_.orientation = orientationFromEuler({0.0, 0.0, headingRad});
    yawRef_ = headingRad;
    const Vec2 r = right2(headingRad);
    const double half = 0.5 * profile_.gait.stepWidthM;
    for (int i = 0; i < 2; ++i) {
        const double side = i == 0 ? -1.0 : 1.0;
        const Vec3 at(position.x + side * half * r.x, position.y, position.z + side * half * r.y);
        feet_[static_cast<std::size_t>(i)] = footAt(env, at, headingRad);
    }
    const double ground = 0.5 * (feet_[0].position.y + feet_[1].position.y);
    body_.position = Vec3(position.x, ground + restHeightM(), position.z);
    gait_ = GaitState::Standing;
    stance_ = 0;
    stepTime_ = 0.0;
    liftOff_ = feet_[1].position;
    swingTarget_ = liftOff_;
    steps_ = 0;
    lastStepLength_ = 0.0;
    cadence_ = 0.0;
    sinceLastStep_ = 0.0;
    support_ = {};
    output_ = {};
    speedTarget_ = 0.0;
    pilotSpeed_ = 0.0;
    speedCmd_ = 0.0;
    turnRateCmd_ = 0.0;
    braking_ = false;
    blocked_ = false;
    battery_.reset(env.ambientC);
    sensors_.reset();
    estimator_.reset(headingRad, pressureAltitudeM(env.air.pressurePa, env.qnhHpa));
    controller_.reset();
    events_.clear();
    specificForce_ = Vec3(0.0, 0.0, -kGravity);
    wind_ = env.wind;
    airDensity_ = env.air.densityKgM3;
    powerW_ = 0.0;
    odometerM_ = 0.0;
    odometrySpeed_ = 0.0;
    fallTimer_ = 0.0;
    stuckTimer_ = 0.0;
    stuckAnchor_ = body_.position;
    stuckReported_ = false;
    crashed_ = false;
    fallen_ = false;
    inWater_ = false;
    onGround_ = true;
    wasArmed_ = false;
    wasFailsafe_ = false;
    lastBlock_ = ArmBlock::None;
    lastWarning_ = BatteryWarning::None;
    std::fill(preStepNormalSpeed_.begin(), preStepNormalSpeed_.end(), 0.0);
    std::fill(pointContact_.begin(), pointContact_.end(), false);
    sampleTerrain(env);
    updateSupportPolygon();
    xiRef_ = flat(0.5 * (feet_[0].position + feet_[1].position));
}

void HumanoidVehicle::setFaults(const VehicleFaults& faults) {
    faults_ = faults;
    sensors_.setFaults(faults.sensors);
}

void HumanoidVehicle::updateSensors(const EnvironmentSample& env, double dt) {
    SensorTruth t;
    t.body = body_;
    t.specificForceBody = specificForce_;
    t.staticPressurePa = env.air.pressurePa;
    t.qnhHpa = env.qnhHpa;
    t.heightAboveGroundM = body_.position.y - env.groundPoint.y - restHeightM();
    const double speed = glm::length(flat(body_.velocity));
    t.motorSpeedFraction = std::clamp(speed / profile_.gait.maxSpeedMs, 0.0, 1.0);
    t.motorFrequencyHz = gait_ == GaitState::Walking ? 1.0 / profile_.gait.stepTimeS : 0.0;
    const bool stationary = !controller_.armed() && glm::length(body_.velocity) < 0.02 &&
                            glm::length(body_.angularVelocity) < 0.01;
    estimator_.update(sensors_.update(t, dt), dt, stationary);

    // Leg odometry: the forward speed from the joint encoders and the IMU.
    const Vec2 f = forward2(eulerFromOrientation(body_.orientation).yaw);
    if (dt > 0.0) {
        const double a = 1.0 - std::exp(-dt / kOdometryTauS);
        odometrySpeed_ += a * (glm::dot(flat(body_.velocity), f) - odometrySpeed_);
    }
}

void HumanoidVehicle::updateController(const PilotCommand& command, double dt) {
    const bool armedBefore = controller_.armed();
    output_ = controller_.update(command, conditions(), dt);
    if (battery_.depleted()) {
        controller_.forceDisarm();
    }
    if (controller_.armed() != wasArmed_) {
        pushEvent(controller_.armed() ? VehicleEvent::Kind::Armed : VehicleEvent::Kind::Disarmed);
        wasArmed_ = controller_.armed();
    }
    if (!armedBefore && !controller_.armed() && controller_.armBlock() != ArmBlock::None &&
        controller_.armBlock() != lastBlock_) {
        pushEvent(VehicleEvent::Kind::ArmRefused, 0.0,
                  std::string(armBlockText(controller_.armBlock())));
    }
    lastBlock_ = controller_.armed() ? ArmBlock::None : controller_.armBlock();
    if (!command.arm) {
        lastBlock_ = ArmBlock::None;
    }
    if (controller_.failsafe() != wasFailsafe_) {
        pushEvent(controller_.failsafe() ? VehicleEvent::Kind::FailsafeOn
                                         : VehicleEvent::Kind::FailsafeOff);
        wasFailsafe_ = controller_.failsafe();
    }

    // Walking commands: speed from the drive stick, turn rate from the steering; the brake
    // stops it twice as fast. Disarmed it stands (and still steps to keep its balance).
    const GaitParams& g = profile_.gait;
    double target = 0.0;
    double turn = 0.0;
    braking_ = command.brake;
    if (controller_.armed() && !controller_.failsafe() && !command.brake &&
        gait_ != GaitState::Fallen) {
        const double x = throttleCurve(std::clamp(command.drive, -1.0, 1.0), g.speedExpo);
        target = x >= 0.0 ? x * g.maxSpeedMs : x * g.maxReverseSpeedMs;
        turn = std::clamp(command.steering, -1.0, 1.0) * common::degToRad(g.maxTurnRateDps);
    }
    pilotSpeed_ = target;
    if (blocked_) {
        // In front of a step too high to climb: stay put until it turns away or backs off.
        if (target * blockedDirection_ <= 0.0 ||
            std::abs(common::wrapRadiansPi(yawRef_ - blockedHeading_)) > kUnblockTurnRad) {
            blocked_ = false;
        } else {
            target = 0.0;
        }
    }
    speedTarget_ = target;
    const double rate = g.accelerationMs2 * (braking_ || blocked_ ? 2.0 : 1.0) * dt;
    speedCmd_ += std::clamp(target - speedCmd_, -rate, rate);
    turnRateCmd_ += (1.0 - std::exp(-dt / kTurnFilterS)) * (turn - turnRateCmd_);
    if (gait_ == GaitState::Fallen) {
        speedCmd_ = 0.0;
        turnRateCmd_ = 0.0;
    }
}

void HumanoidVehicle::sampleTerrain(const EnvironmentSample& env) {
    ContactPlane centre;
    centre.point = env.groundPoint;
    centre.normal = glm::normalize(env.ground.normal);
    centre.material = env.ground.material;
    std::fill(pointPlanes_.begin(), pointPlanes_.end(), centre);
    // Upright, the body is far above the ground: the plane under the centre will do. Falling
    // or down, every body point gets the terrain under it.
    const bool down = gait_ == GaitState::Fallen || tiltAngle(body_.orientation) > 0.35;
    if (down) {
        for (std::size_t j = 0; j < points_.size(); ++j) {
            if (points_[j].gear) {
                continue;
            }
            const Vec3 p = pointWorld(points_[j].body);
            const Foot f = footAt(env, p, 0.0);
            pointPlanes_[j] = {f.position, f.normal, f.material};
        }
    }
    surface_ = env.ground.material;
    cover_ = env.groundCover;
    slopeDeg_ = common::radToDeg(std::acos(std::clamp(centre.normal.y, -1.0, 1.0)));
    waterLevel_ = env.waterLevelM;
    waterDepth_ = env.waterLevelM ? std::max(0.0, *env.waterLevelM - env.ground.heightM) : 0.0;
}

void HumanoidVehicle::updateSupportPolygon() {
    polygon_.clear();
    if (gait_ == GaitState::Fallen) {
        return;
    }
    const LegParams& l = profile_.legs;
    const double a = std::max(0.005, 0.5 * l.footLengthM - kSoleMargin);
    const double b = std::max(0.005, 0.5 * l.footWidthM - kSoleMargin);
    std::vector<Vec2> corners;
    for (std::size_t i = 0; i < 2; ++i) {
        const Foot& f = feet_[i];
        const bool bearing = gait_ == GaitState::Walking ? static_cast<int>(i) == stance_ : true;
        if (!bearing) {
            continue;
        }
        const Vec2 c = flat(f.position);
        const Vec2 fw = forward2(f.yaw);
        const Vec2 rt = right2(f.yaw);
        for (const double sa : {-1.0, 1.0}) {
            for (const double sb : {-1.0, 1.0}) {
                corners.push_back(c + sa * a * fw + sb * b * rt);
            }
        }
    }
    polygon_ = convexHull(std::move(corners));
}

double HumanoidVehicle::supportHeight(const Vec2& point) const noexcept {
    const Foot& left = feet_[0];
    const Foot& right = feet_[1];
    if (gait_ == GaitState::Walking) {
        const Foot& s = feet_[static_cast<std::size_t>(stance_)];
        return planeHeight(s.position, s.normal, point);
    }
    const Vec2 a = flat(left.position);
    const Vec2 b = flat(right.position);
    const Vec2 ab = b - a;
    const double len2 = glm::dot(ab, ab);
    const double t = len2 > 0.0 ? std::clamp(glm::dot(point - a, ab) / len2, 0.0, 1.0) : 0.5;
    return (1.0 - t) * planeHeight(left.position, left.normal, point) +
           t * planeHeight(right.position, right.normal, point);
}

Vec3 HumanoidVehicle::supportNormal() const noexcept {
    if (gait_ == GaitState::Walking) {
        return feet_[static_cast<std::size_t>(stance_)].normal;
    }
    return glm::normalize(feet_[0].normal + feet_[1].normal);
}

double HumanoidVehicle::frictionLimit() const noexcept {
    // Sole grip on the material; on a foothold steeper than the ankles allow, the sole rests
    // on its edge and holds no more than the ankle limit.
    double mu = std::numeric_limits<double>::infinity();
    const double ankle = std::tan(common::degToRad(profile_.limits.maxSlopeDeg));
    for (std::size_t i = 0; i < 2; ++i) {
        if (gait_ == GaitState::Walking && static_cast<int>(i) != stance_) {
            continue;
        }
        const Foot& f = feet_[i];
        double m = surfaceProperties(f.material, cover_).peakFriction * profile_.legs.soleGrip;
        if (std::acos(std::clamp(f.normal.y, -1.0, 1.0)) > std::atan(ankle)) {
            m = std::min(m, ankle);
        }
        mu = std::min(mu, m);
    }
    return std::isfinite(mu) ? mu : 0.0;
}

Wrench HumanoidVehicle::evaluate(const RigidBodyState& s, Support* support) const {
    Wrench w;
    const Quat& q = s.orientation;
    const HumanoidProfile& p = profile_;
    const double m = mass_.massKg;

    // Aerodynamic drag (C_d·A per body axis, relative to the air).
    {
        const Vec3 air = worldToBody(q, s.velocity - wind_);
        const HumanoidBodyParams& b = p.body;
        const Vec3 area(b.dragAreaForwardM2 + payloadDragArea_, b.dragAreaSideM2 + payloadDragArea_,
                        b.dragAreaVerticalM2 + payloadDragArea_);
        w.forceWorld += q * (-0.5 * airDensity_ * area * glm::abs(air) * air);
    }

    // The legs: one ground reaction at the centre of pressure, inside the support polygon.
    Support sp;
    if (gait_ != GaitState::Fallen && !polygon_.empty()) {
        const Vec3& c = s.position;
        const Vec2 ch = flat(c);
        const Vec2 xi = capturePoint(s);
        // Centre of pressure that steers the capture point: to the planned end-of-step point
        // while walking, onto the reference while standing.
        Vec2 qd;
        if (gait_ == GaitState::Walking) {
            const double tau = std::max(p.gait.stepTimeS - stepTime_, kMinStepTimeLeftS);
            const double e = std::exp(omega_ * tau);
            qd = (xiEndRef_ - xi * e) / (1.0 - e);
        } else {
            qd = xi + p.balance.dcmGain * (xi - xiRef_);
        }
        qd = clampToPolygon(polygon_, qd);
        const double ground = supportHeight(qd);
        const double height = c.y - ground;

        // Can a stance leg reach its foot?
        bool reach = false;
        for (std::size_t i = 0; i < 2; ++i) {
            if (gait_ == GaitState::Walking && static_cast<int>(i) != stance_) {
                continue;
            }
            const double side = i == 0 ? -1.0 : 1.0;
            const Vec3 hip = c + q * (p.hipBody(side) - mass_.centreOfMassOffset);
            reach = reach || glm::length(feet_[i].position - hip) <= p.legReachM();
        }
        if (reach && height > 0.0) {
            // Height servo, and the inverted pendulum's horizontal force: its line of action
            // runs from the centre of pressure through the centre of mass.
            double fy = m * kGravity + p.legs.stiffnessNPerM * (restHeightM() - height) -
                        p.legs.dampingNsPerM * s.velocity.y;
            fy = std::clamp(fy, 0.0, p.legs.maxForceN);
            Vec2 fh = fy * (ch - qd) / std::max(height, 0.3);
            if (const double len = glm::length(fh); len > p.legs.maxForceN) {
                fh *= p.legs.maxForceN / len;
            }
            Vec3 force(fh.x, fy, fh.y);

            // Posture: upright, facing the reference heading.
            const Vec3 omegaWorld = q * s.angularVelocity;
            const double wn = common::kTwoPi * p.balance.postureFrequencyHz;
            const double zeta = p.balance.postureDamping;
            const double tiltInertia = 0.5 * (p.body.inertiaXxKgM2 + p.body.inertiaYyKgM2);
            const Vec3 up = q * Vec3(0.0, 0.0, -1.0);
            Vec3 wanted = tiltInertia * wn * wn * glm::cross(up, Vec3(0.0, 1.0, 0.0)) -
                          2.0 * zeta * tiltInertia * wn * Vec3(omegaWorld.x, 0.0, omegaWorld.z);
            const double wy = 2.0 * wn;
            const double yawError = common::wrapRadiansPi(yawRef_ - eulerFromOrientation(q).yaw);
            const double yawRate = -omegaWorld.y;  // Clockwise seen from above.
            const double feedForward = gait_ == GaitState::Walking ? turnRateCmd_ : 0.0;
            wanted.y = -(p.body.inertiaZzKgM2 * wy * wy * yawError +
                         2.0 * zeta * p.body.inertiaZzKgM2 * wy * (feedForward - yawRate));

            // Shift the centre of pressure for the posture torque (ankle and hip strategy);
            // what the soles cannot give tilts the body.
            const Vec3 p0(qd.x, ground, qd.y);
            const Vec3 rest = wanted - glm::cross(p0 - c, force);
            const Vec2 shift = fy > 1.0 ? Vec2(rest.z / fy, -rest.x / fy) : Vec2(0.0);
            const Vec2 cop = clampToPolygon(polygon_, qd + shift);
            const Vec3 copWorld(cop.x, supportHeight(cop), cop.y);

            // Friction cone of the soles.
            const Vec3 n = supportNormal();
            const double normal = glm::dot(force, n);
            if (normal > 0.0) {
                const double mu = frictionLimit();
                Vec3 tangential = force - normal * n;
                const double ft = glm::length(tangential);
                if (ft > mu * normal) {
                    tangential *= mu * normal / ft;
                    sp.slipping = true;
                    sp.slip = flat(tangential) / std::max(ft, 1e-9);
                }
                force = normal * n + tangential;
                Vec3 torque = glm::cross(copWorld - c, force);
                double arm = kStanceYawArm * p.legs.footLengthM;
                if (gait_ != GaitState::Walking) {
                    arm = std::max(
                        arm, 0.5 * glm::length(flat(feet_[0].position) - flat(feet_[1].position)));
                }
                const double maxFree = mu * normal * arm;
                torque.y += std::clamp(wanted.y - torque.y, -maxFree, maxFree);
                w.forceWorld += force;
                w.torqueBody += worldToBody(q, torque);
                sp.force = force;
                sp.torque = torque;
                sp.cop = copWorld;
                sp.carried = true;
            }
        }
    }

    // Body against the terrain (falls).
    const Vec3 com = mass_.centreOfMassOffset;
    const double kc = m * kContactOmega * kContactOmega / 4.0;
    const double damping = 2.0 * kContactDamping * m * kContactOmega / 4.0;
    for (std::size_t j = 0; j < points_.size(); ++j) {
        if (points_[j].gear) {
            continue;
        }
        const ContactPlane& g = pointPlanes_[j];
        const Vec3& n = g.normal;
        const Vec3 rb = points_[j].body - com;
        const Vec3 pw = s.position + q * rb;
        const double depth = -glm::dot(n, pw - g.point);
        if (depth <= 0.0) {
            continue;
        }
        const Vec3 vp = s.velocity + q * glm::cross(s.angularVelocity, rb);
        const double vn = glm::dot(vp, n);
        const double fn = std::max(0.0, kc * depth - damping * vn);
        const Vec3 vt = vp - vn * n;
        const double mu = kBodyFriction * surfaceProperties(g.material, cover_).peakFriction;
        const Vec3 ft =
            -mu * fn * vt / std::sqrt(glm::dot(vt, vt) + kBodySlideSmoothing * kBodySlideSmoothing);
        const Vec3 f = fn * n + ft;
        w.forceWorld += f;
        w.torqueBody += glm::cross(rb, worldToBody(q, f));
    }

    // Water: drag on the part of the body in it.
    if (waterLevel_) {
        const double bottom = s.position.y - restHeightM();
        const double depth =
            std::clamp((*waterLevel_ - bottom) / std::max(0.1, p.body.heightM), 0.0, 1.0);
        if (depth > 0.0) {
            w.forceWorld -= 3.0 * m * depth * s.velocity;
            w.torqueBody -= 0.5 * depth * (mass_.inertia * s.angularVelocity);
        }
    }
    if (support != nullptr) {
        *support = sp;
    }
    return w;
}

void HumanoidVehicle::step(double h) {
    const RigidBodyState start = body_;
    int stage = 0;
    Support support;
    const Wrench first = integrateRk4(
        body_, mass_,
        [&](const RigidBodyState& s) {
            const Wrench result = evaluate(s, stage == 0 ? &support : nullptr);
            ++stage;
            return result;
        },
        h);
    support_ = support;
    specificForce_ = worldToBody(start.orientation, first.forceWorld / mass_.massKg);
}

// --- Gait ------------------------------------------------------------------------------------

void HumanoidVehicle::planStep() {
    // Steady walking at the commanded speed: the next foothold is one step length ahead of
    // the stance foot and one step width to the side, and the capture point at the end of
    // this step must lie where the next step starts (deadbeat capture-point walking).
    const GaitParams& g = profile_.gait;
    const double length =
        std::clamp(speedCmd_ * g.stepTimeS, -0.5 * g.maxStepLengthM, g.maxStepLengthM);
    const Vec2 f = forward2(yawRef_);
    const Vec2 r = right2(yawRef_);
    const double side = stance_ == 0 ? 1.0 : -1.0;  // Towards the swing foot.
    const double e = std::exp(omega_ * g.stepTimeS);
    const double sagittal = length / (e - 1.0);
    const double lateral = g.stepWidthM / (e + 1.0);
    const Vec2 next = flat(feet_[static_cast<std::size_t>(stance_)].position) + length * f +
                      side * g.stepWidthM * r;
    nextOffset_ = sagittal * f - side * lateral * r;
    xiEndRef_ = next + nextOffset_;
    if (gait_ == GaitState::Shifting) {
        xiRef_ = flat(feet_[static_cast<std::size_t>(stance_)].position) + sagittal * f +
                 side * lateral * r;
    }
}

namespace {

// Keeps a foothold within the legs' range: ahead/behind and outwards of the stance foot (no
// cross-over steps), and within reach of the hips.
Vec2 limitFoothold(const HumanoidProfile& p, const Vec2& stance, double side, double yaw,
                   const Vec2& com, const Vec2& wanted) {
    const Vec2 f = forward2(yaw);
    const Vec2 r = right2(yaw);
    const Vec2 rel = wanted - stance;
    const double along =
        std::clamp(glm::dot(rel, f), -0.5 * p.gait.maxStepLengthM, p.gait.maxStepLengthM);
    const double minWidth = std::max(p.legs.footWidthM + 0.03, 0.5 * p.gait.stepWidthM);
    const double across =
        std::clamp(side * glm::dot(rel, r), minWidth, std::max(minWidth, 2.5 * p.gait.stepWidthM));
    Vec2 foot = stance + along * f + side * across * r;
    const double hip = p.body.comHeightM - p.legs.hipBelowComM;
    const double reach = std::sqrt(std::max(0.0, p.legReachM() * p.legReachM() - hip * hip));
    const Vec2 fromCom = foot - com;
    if (const double d = glm::length(fromCom); d > reach) {
        foot = com + fromCom * (reach / d);
    }
    return foot;
}

}  // namespace

void HumanoidVehicle::startStep(int stance) {
    gait_ = GaitState::Walking;
    stance_ = stance;
    stepTime_ = 0.0;
    Foot& swing = feet_[static_cast<std::size_t>(1 - stance)];
    swing.contact = false;
    swing.load = 0.0;
    swing.slipping = false;
    liftOff_ = swing.position;
    swingTarget_ = liftOff_;
    feet_[static_cast<std::size_t>(stance)].contact = true;
    planStep();
    updateSupportPolygon();
}

std::optional<HumanoidVehicle::Foot> HumanoidVehicle::foothold(const EnvironmentSample& env,
                                                               const Vec2& at, double yaw,
                                                               double stanceHeight) const {
    // The whole sole must rest on the ground no higher than a step up: heel and toe within a
    // few centimetres of the plane under the centre of the sole (no foot over an edge).
    const double half = 0.5 * profile_.legs.footLengthM;
    const Vec2 f = forward2(yaw);
    const double y = body_.position.y;
    Foot centre = footAt(env, Vec3(at.x, y, at.y), yaw);
    double highest = centre.position.y;
    double off = 0.0;
    for (const double s : {-half, half}) {
        const Vec2 p = at + s * f;
        const double h = footAt(env, Vec3(p.x, y, p.y), yaw).position.y;
        highest = std::max(highest, h);
        off = std::max(off, std::abs(h - planeHeight(centre.position, centre.normal, p)));
    }
    constexpr double kSoleOffPlaneM = 0.04;
    if (highest - stanceHeight > profile_.gait.maxStepUpM || off > kSoleOffPlaneM) {
        return std::nullopt;
    }
    return centre;
}

void HumanoidVehicle::lookAhead(const EnvironmentSample& env) {
    // The robot sees the ground ahead: a rise higher than a step up within its stopping
    // distance (along the walking direction, on the centre line and both foot lines) makes it
    // stop in front of it.
    if (std::abs(speedCmd_) < kMoveSpeedMs || blocked_) {
        return;
    }
    const GaitParams& g = profile_.gait;
    const double direction = speedCmd_ >= 0.0 ? 1.0 : -1.0;
    const Vec2 f = direction * forward2(yawRef_);
    const Vec2 r = right2(yawRef_);
    const double v = std::abs(speedCmd_);
    const double stopping = v * v / (4.0 * g.accelerationMs2) + 2.0 * v * g.stepTimeS +
                            0.5 * profile_.legs.footLengthM + 0.3;
    constexpr double kSpacing = 0.05;
    const Vec2 origin = flat(body_.position);
    for (const double lateral : {0.0, -0.5 * g.stepWidthM, 0.5 * g.stepWidthM}) {
        double previous = 0.0;
        for (double d = 0.0; d <= stopping; d += kSpacing) {
            const Vec2 p = origin + d * f + lateral * r;
            const double h = footAt(env, Vec3(p.x, body_.position.y, p.y), yawRef_).position.y;
            if (d > 0.0 && h - previous > g.maxStepUpM) {
                blocked_ = true;
                blockedHeading_ = yawRef_;
                blockedDirection_ = direction;
                return;
            }
            previous = h;
        }
    }
}

void HumanoidVehicle::touchDown(const EnvironmentSample& env) {
    const GaitParams& g = profile_.gait;
    const auto swingIndex = static_cast<std::size_t>(1 - stance_);
    const Foot& stance = feet_[static_cast<std::size_t>(stance_)];
    const double side = stance_ == 0 ? 1.0 : -1.0;
    const Vec2 xi = capturePoint(body_);
    const Vec2 target = limitFoothold(profile_, flat(stance.position), side, yawRef_,
                                      flat(body_.position), xi - nextOffset_);
    // Where the sole does not fit (a step too high, an edge), a shorter step towards the
    // place beside the stance foot.
    const Vec2 beside = flat(stance.position) + side * g.stepWidthM * right2(yawRef_);
    std::optional<Foot> found;
    constexpr int kTries = 8;
    for (int i = 0; i <= kTries && !found; ++i) {
        const double t = static_cast<double>(i) / kTries;
        found = foothold(env, glm::mix(target, beside, t), yawRef_, stance.position.y);
    }
    Foot landed;
    if (found) {
        landed = *found;
    } else {
        landed = stance;
        landed.position = Vec3(beside.x, stance.position.y, beside.y);
        landed.yaw = yawRef_;
    }
    landed.contact = true;
    const Vec3 previous = stance.position;
    feet_[swingIndex] = landed;
    lastStepLength_ = glm::dot(flat(landed.position) - flat(previous), forward2(yawRef_));
    odometerM_ += std::abs(lastStepLength_);
    ++steps_;
    cadence_ = 60.0 / std::max(sinceLastStep_, 1e-3);
    sinceLastStep_ = 0.0;
    lookAhead(env);

    // Stop on two feet once the robot is slow, the last step closed up and the capture point
    // lies between the feet.
    if (!wantsToMove() && glm::length(flat(body_.velocity)) < kStopSpeedMs &&
        std::abs(lastStepLength_) < kStopStepM) {
        gait_ = GaitState::Standing;
        updateSupportPolygon();
        if (signedDistance(polygon_, xi) > 0.0) {
            feet_[0].contact = true;
            feet_[1].contact = true;
            xiRef_ = flat(0.5 * (feet_[0].position + feet_[1].position));
            stepTime_ = 0.0;
            return;
        }
    }
    startStep(static_cast<int>(swingIndex));
}

void HumanoidVehicle::limpFeet() {
    for (std::size_t i = 0; i < 2; ++i) {
        const double side = i == 0 ? -1.0 : 1.0;
        Foot& f = feet_[i];
        f.position = pointWorld(profile_.hipBody(side) + Vec3(0.0, 0.0, profile_.legs.legLengthM));
        f.contact = false;
        f.load = 0.0;
        f.slipping = false;
    }
}

void HumanoidVehicle::fall(VehicleEvent::Kind kind, double value, std::string text) {
    if (gait_ != GaitState::Fallen) {
        gait_ = GaitState::Fallen;
        polygon_.clear();
        support_ = {};
        controller_.forceDisarm();
        speedCmd_ = 0.0;
        turnRateCmd_ = 0.0;
    }
    if (kind == VehicleEvent::Kind::Rollover) {
        fallen_ = true;
        pushEvent(kind, value, std::move(text));
    }
}

void HumanoidVehicle::updateGait(const EnvironmentSample& env, double dt) {
    if (gait_ == GaitState::Fallen) {
        limpFeet();
        return;
    }
    const GaitParams& g = profile_.gait;
    sinceLastStep_ += dt;
    if (sinceLastStep_ > 2.0 * g.stepTimeS) {
        cadence_ = 0.0;
    }
    const Vec2 xi = capturePoint(body_);
    switch (gait_) {
        case GaitState::Standing: {
            updateSupportPolygon();
            const Vec2 mid = flat(0.5 * (feet_[0].position + feet_[1].position));
            xiRef_ = mid;
            if (signedDistance(polygon_, xi) < kPushMarginM) {
                // Pushed: step with the foot on the side the capture point went to.
                const bool right = glm::dot(xi - mid, right2(yawRef_)) >= 0.0;
                startStep(right ? 0 : 1);
            } else if (wantsToMove()) {
                // Turning right starts with the right foot (the left one carries the weight).
                stance_ = turnRateCmd_ < -kMoveTurnRad ? 1 : 0;
                gait_ = GaitState::Shifting;
                stepTime_ = 0.0;
                lookAhead(env);
                planStep();
            }
            break;
        }
        case GaitState::Shifting: {
            if (!wantsToMove()) {
                gait_ = GaitState::Standing;
                xiRef_ = flat(0.5 * (feet_[0].position + feet_[1].position));
                break;
            }
            planStep();
            stepTime_ += dt;
            if ((glm::length(xi - xiRef_) < kShiftToleranceM && stepTime_ > kShiftMinS) ||
                stepTime_ > kShiftMaxS || signedDistance(polygon_, xi) < kPushMarginM) {
                startStep(stance_);
            }
            break;
        }
        case GaitState::Walking: {
            const Foot& stance = feet_[static_cast<std::size_t>(stance_)];
            yawRef_ += turnRateCmd_ * dt;
            const double ahead = common::wrapRadiansPi(yawRef_ - stance.yaw);
            yawRef_ = stance.yaw + std::clamp(ahead, -kMaxHipYawRad, kMaxHipYawRad);
            stepTime_ += dt;
            planStep();
            // Where the capture point will be at touch-down (centre of pressure held), and so
            // where the swing foot is heading.
            const double tau = std::max(0.0, g.stepTimeS - stepTime_);
            const Vec2 cop = support_.carried ? flat(support_.cop) : flat(stance.position);
            const Vec2 xiEnd = cop + (xi - cop) * std::exp(omega_ * tau);
            const double side = stance_ == 0 ? 1.0 : -1.0;
            const Vec2 target = limitFoothold(profile_, flat(stance.position), side, yawRef_,
                                              flat(body_.position), xiEnd - nextOffset_);
            // Pushed further than one step can catch: put the foot down early, as far out as
            // it goes, and catch the rest with the next step.
            const Vec2 now = xi - nextOffset_;
            const bool outOfReach =
                glm::length(now - limitFoothold(profile_, flat(stance.position), side, yawRef_,
                                                flat(body_.position), now)) > kOutOfReachM;
            swingTarget_ =
                footAt(env, Vec3(target.x, body_.position.y, target.y), yawRef_).position;
            const double phase = std::clamp(stepTime_ / g.stepTimeS, 0.0, 1.0);
            const double smooth = phase * phase * (3.0 - 2.0 * phase);
            Vec3 swing = glm::mix(liftOff_, swingTarget_, smooth);
            const double rise = std::max(0.0, swingTarget_.y - liftOff_.y);
            swing.y += (g.footClearanceM + rise) * std::sin(common::kPi * phase);
            Foot& swingFoot = feet_[static_cast<std::size_t>(1 - stance_)];
            swingFoot.position = swing;
            swingFoot.yaw = glm::mix(swingFoot.yaw, yawRef_, smooth);
            if (stepTime_ >= g.stepTimeS ||
                (outOfReach && stepTime_ >= kMinSwingFraction * g.stepTimeS)) {
                touchDown(env);
            }
            break;
        }
        case GaitState::Fallen: break;
    }
    updateSupportPolygon();
}

// --- Tick ------------------------------------------------------------------------------------

void HumanoidVehicle::integrate(const EnvironmentSample& env, double dt) {
    wind_ = env.wind;
    airDensity_ = env.air.densityKgM3;
    sampleTerrain(env);
    updateGait(env, dt);

    for (std::size_t j = 0; j < points_.size(); ++j) {
        const Vec3 rb = points_[j].body - mass_.centreOfMassOffset;
        const Vec3 vp = body_.velocity + body_.orientation * glm::cross(body_.angularVelocity, rb);
        preStepNormalSpeed_[j] = glm::dot(vp, pointPlanes_[j].normal);
    }

    const RigidBodyState before = body_;
    const int n = substepsFor(dt);
    const double h = dt / static_cast<double>(n);
    double work = 0.0;  // Positive mechanical work of the legs.
    bool slipped = false;
    for (int i = 0; i < n; ++i) {
        step(h);
        if (support_.carried) {
            const double power =
                glm::dot(support_.force, body_.velocity) +
                glm::dot(support_.torque, body_.orientation * body_.angularVelocity);
            work += std::max(0.0, power) * h;
        }
        if (support_.slipping) {
            // A sliding sole skates along with the body.
            slipped = true;
            const Vec3 slide(body_.velocity.x * h, 0.0, body_.velocity.z * h);
            for (std::size_t k = 0; k < 2; ++k) {
                if (gait_ != GaitState::Walking || static_cast<int>(k) == stance_) {
                    feet_[k].position += slide;
                }
            }
        }
    }
    if (slipped) {
        updateSupportPolygon();
    }

    // Foot loads: the normal force shared by the centre of pressure's position between them.
    const double load = support_.carried ? glm::dot(support_.force, supportNormal()) : 0.0;
    for (Foot& f : feet_) {
        f.load = 0.0;
        f.slipping = false;
    }
    if (gait_ == GaitState::Walking) {
        Foot& s = feet_[static_cast<std::size_t>(stance_)];
        s.load = load;
        s.slipping = support_.slipping;
    } else if (gait_ != GaitState::Fallen) {
        const Vec2 a = flat(feet_[0].position);
        const Vec2 ab = flat(feet_[1].position) - a;
        const double len2 = glm::dot(ab, ab);
        const double t =
            len2 > 0.0 ? std::clamp(glm::dot(flat(support_.cop) - a, ab) / len2, 0.0, 1.0) : 0.5;
        feet_[0].load = (1.0 - t) * load;
        feet_[1].load = t * load;
        feet_[0].slipping = feet_[1].slipping = support_.slipping;
    }

    // Numerical safety (FR-PHY-17).
    if (!isFinite(body_)) {
        body_ = isFinite(before) ? before : RigidBodyState{};
        if (!isFinite(before)) {
            body_.position = env.groundPoint + Vec3(0.0, restHeightM(), 0.0);
        }
        body_.velocity = Vec3(0.0);
        body_.angularVelocity = Vec3(0.0);
        controller_.forceDisarm();
        pushEvent(VehicleEvent::Kind::NumericalReset, 0.0, "invalid numbers in the vehicle state");
    }

    // Power: computers always; servos while it stands; positive leg work through the
    // actuators; walking losses (cost of transport).
    const HumanoidPowerParams& pw = profile_.power;
    double power = pw.computeW;
    if (gait_ != GaitState::Fallen) {
        power += pw.standingW + work / dt / pw.actuatorEfficiency;
    }
    if (gait_ == GaitState::Walking) {
        power += pw.costOfTransport * mass_.massKg * kGravity * glm::length(flat(body_.velocity));
    }
    if (battery_.depleted()) {
        power = 0.0;
    }
    powerW_ = power;
    const double volts = std::max(1.0, battery_.voltageAt(battery_.current()));
    battery_.update(power / volts, env.ambientC, dt);
    if (battery_.warning() != lastWarning_) {
        switch (battery_.warning()) {
            case BatteryWarning::Low: pushEvent(VehicleEvent::Kind::BatteryLow); break;
            case BatteryWarning::Critical: pushEvent(VehicleEvent::Kind::BatteryCritical); break;
            case BatteryWarning::Depleted: pushEvent(VehicleEvent::Kind::BatteryDepleted); break;
            case BatteryWarning::None: break;
        }
        lastWarning_ = battery_.warning();
    }
    if (battery_.depleted() && gait_ != GaitState::Fallen) {
        fall(VehicleEvent::Kind::BatteryDepleted, 0.0, {});  // The servos let go.
    }
}

void HumanoidVehicle::resolveCollisions(const EnvironmentSample& env, double dt) {
    // Body impacts with the terrain (falls).
    bool bodyContact = false;
    for (std::size_t j = 0; j < points_.size(); ++j) {
        if (points_[j].gear) {
            continue;
        }
        const Vec3 p = pointWorld(points_[j].body);
        const bool contact = glm::dot(pointPlanes_[j].normal, p - pointPlanes_[j].point) < 0.0;
        if (contact && !pointContact_[j]) {
            const double impact = std::max(0.0, -preStepNormalSpeed_[j]);
            if (impact > kCollisionEventSpeed) {
                pushEvent(VehicleEvent::Kind::Collision, impact);
            }
            if (impact > profile_.body.crashSpeedMs && !crashed_) {
                crashed_ = true;
                fall(VehicleEvent::Kind::Crash, impact, {});
                pushEvent(VehicleEvent::Kind::Crash, impact, "impact with the ground");
            }
        }
        pointContact_[j] = contact;
        bodyContact = bodyContact || contact;
    }
    onGround_ = support_.carried || bodyContact;

    // Fallen: tilted past the limit, or collapsed onto its knees, for a moment.
    const double tilt = common::radToDeg(tiltAngle(body_.orientation));
    if (gait_ != GaitState::Fallen) {
        const double height = body_.position.y - supportHeight(flat(body_.position));
        const bool down = tilt > profile_.limits.fallTiltDeg ||
                          height < kCollapsedHeight * profile_.body.comHeightM;
        fallTimer_ = down ? fallTimer_ + dt : 0.0;
        if (fallTimer_ >= kFallHoldS) {
            fall(VehicleEvent::Kind::Rollover, tilt, "fell over");
        }
    }

    // Stuck: walking without getting anywhere.
    const Vec3 moved = body_.position - stuckAnchor_;
    if (controller_.armed() && std::abs(pilotSpeed_) > kStuckSpeedMs) {
        if (std::hypot(moved.x, moved.z) > kStuckProgressM) {
            stuckAnchor_ = body_.position;
            stuckTimer_ = 0.0;
        } else {
            stuckTimer_ += dt;
        }
    } else {
        stuckAnchor_ = body_.position;
        stuckTimer_ = 0.0;
    }
    if (stuckTimer_ >= profile_.limits.stuckDetectS && !stuckReported_) {
        stuckReported_ = true;
        pushEvent(VehicleEvent::Kind::Stuck, stuckTimer_);
    } else if (stuckTimer_ == 0.0) {
        stuckReported_ = false;
    }

    // Water deeper than the wading depth drowns the electronics.
    if (env.waterLevelM && !inWater_ && waterDepth_ > profile_.limits.wadingDepthM) {
        inWater_ = true;
        fall(VehicleEvent::Kind::WaterEntered, waterDepth_, {});
        pushEvent(VehicleEvent::Kind::WaterEntered, waterDepth_);
    }
}

void HumanoidVehicle::resolveObstacles(const ObstacleProbe& probe) {
    if (!probe) {
        return;
    }
    std::optional<ObstacleContact> deepest;
    bool foot = false;
    for (const CollisionPoint& point : points_) {
        if (auto contact = probe(pointWorld(point.body));
            contact && (!deepest || contact->depthM > deepest->depthM)) {
            deepest = std::move(contact);
            foot = point.gear;
        }
    }
    if (!deepest) {
        return;
    }
    const Vec3& n = deepest->normal;
    body_.position += n * deepest->depthM;
    const Vec3 shift = n * deepest->depthM;
    if (gait_ != GaitState::Fallen) {
        for (Foot& f : feet_) {
            f.position += Vec3(shift.x, 0.0, shift.z);  // Pushed back, feet and all.
        }
        updateSupportPolygon();
    }
    const double normalSpeed = glm::dot(body_.velocity, n);
    if (normalSpeed < 0.0) {
        const double m = mass_.massKg;
        const double obstacleMass = deepest->massKg;
        const double share = std::isfinite(obstacleMass) ? obstacleMass / (m + obstacleMass) : 1.0;
        const double restitution = std::clamp(deepest->restitution, 0.0, 1.0);
        const double dvNormal = -(1.0 + restitution) * normalSpeed * share;
        body_.velocity += dvNormal * n;
        const Vec3 tangential = body_.velocity - glm::dot(body_.velocity, n) * n;
        const double slide = glm::length(tangential);
        if (slide > 1e-9 && deepest->friction > 0.0 && n.y < 0.7) {
            body_.velocity -= tangential * (std::min(slide, deepest->friction * dvNormal) / slide);
        }
        const double impact = -normalSpeed;
        if (impact > kCollisionEventSpeed) {
            pushEvent(VehicleEvent::Kind::Collision, impact);
        }
        if (!crashed_ && impact > profile_.body.crashSpeedMs) {
            crashed_ = true;
            fall(VehicleEvent::Kind::Crash, impact, {});
            pushEvent(VehicleEvent::Kind::Crash, impact, "collision with " + deepest->name);
        }
    }
    if (foot && n.y > 0.7) {
        onGround_ = true;
    }
}

VehicleTelemetry HumanoidVehicle::telemetry() const {
    VehicleTelemetry t;
    t.type = VehicleType::Ground;
    t.armed = controller_.armed();
    t.crashed = crashed_;
    t.onGround = onGround_;
    t.failsafe = controller_.failsafe();
    t.armBlock = controller_.armBlock();
    const GaitParams& g = profile_.gait;
    t.throttle = std::abs(speedCmd_) / g.maxSpeedMs;
    t.battery.voltage = battery_.voltage();
    t.battery.current = battery_.current();
    t.battery.stateOfCharge = battery_.stateOfCharge();
    t.battery.temperatureC = battery_.temperatureC();
    t.battery.consumedMah = battery_.consumedMah();
    t.battery.consumedWh = battery_.consumedWh();
    t.battery.cells = profile_.battery.cellsInSeries;
    t.battery.warning = battery_.warning();
    t.estimate = estimator_.state();
    t.gps = sensors_.readings().gps;
    t.wind = wind_;
    t.airspeedMs = glm::length(body_.velocity - wind_);
    t.armedTimeS = controller_.armedTime();
    const double yaw = eulerFromOrientation(body_.orientation).yaw;
    const double speed = glm::dot(flat(body_.velocity), forward2(yaw));
    t.motorSpeedFraction = std::clamp(std::abs(speed) / g.maxSpeedMs, 0.0, 1.0);

    GroundTelemetry& gr = t.ground;
    gr.mode = controller_.mode();
    gr.wheelCount = 0;
    gr.leftCommand = speedCmd_ / g.maxSpeedMs;
    gr.rightCommand = gr.leftCommand;
    gr.braking = braking_;
    gr.speedMs = speed;
    gr.odometrySpeedMs = odometrySpeed_;
    gr.odometerM = odometerM_;
    gr.cruiseSetpointMs = speedCmd_;
    gr.slopeDeg = slopeDeg_;
    const double total = feet_[0].load + feet_[1].load;
    gr.loadTransfer = total > 1e-9 ? (feet_[1].load - feet_[0].load) / total : 0.0;
    gr.maxSlip = support_.slipping ? 1.0 : 0.0;
    gr.surface = surface_;
    gr.cover = cover_;
    gr.rolledOver = fallen_;
    gr.stuckS = stuckTimer_;
    gr.inWater = inWater_;
    gr.waterDepthM = waterDepth_;

    HumanoidTelemetry& h = t.humanoid;
    h.present = true;
    h.gait = gait_;
    h.stance = gait_ == GaitState::Walking ? stance_ : -1;
    for (std::size_t i = 0; i < 2; ++i) {
        const Foot& f = feet_[i];
        h.feet[i] = {.position = f.position,
                     .yawRad = f.yaw,
                     .contact = gait_ != GaitState::Fallen && f.contact,
                     .loadN = f.load,
                     .slipping = f.slipping};
    }
    h.swingPhase =
        gait_ == GaitState::Walking ? std::clamp(stepTime_ / g.stepTimeS, 0.0, 1.0) : 0.0;
    h.steps = steps_;
    h.stepLengthM = lastStepLength_;
    h.cadenceSpm = gait_ == GaitState::Walking ? cadence_ : 0.0;
    h.centreOfPressure = support_.cop;
    const Vec2 xi = capturePoint(body_);
    h.capturePoint =
        Vec3(xi.x, gait_ == GaitState::Fallen ? body_.position.y : supportHeight(xi), xi.y);
    h.balanceMarginM = signedDistance(polygon_, xi);
    h.tiltDeg = common::radToDeg(tiltAngle(body_.orientation));
    h.powerW = powerW_;
    h.speedCommandMs = speedCmd_;
    h.turnRateCommandDps = common::radToDeg(turnRateCmd_);
    return t;
}

}  // namespace ds::physics
