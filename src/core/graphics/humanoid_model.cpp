// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/graphics/humanoid_model.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace ds::graphics {
namespace {

// Linear albedos: light grey shell panels, dark joints, black visor.
constexpr glm::vec3 kShellColor{0.55F, 0.56F, 0.58F};
constexpr glm::vec3 kTrimColor{0.20F, 0.09F, 0.01F};  // Orange accents (battery, soles).
constexpr glm::vec3 kJointColor{0.03F, 0.03F, 0.035F};
constexpr glm::vec3 kVisorColor{0.01F, 0.01F, 0.012F};
constexpr float kLampLuminance = 6000.0F;  // cd/m²: lamp faces, not the beam.

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kArmSwingPerM = 1.0;  // Arm swing per metre of the same-side foot ahead, rad.
constexpr double kMaxArmSwingRad = 0.6;
constexpr double kElbowBendRad = 0.35;

// Body-frame landmarks, scaled with the height (reference 1.80 m).
struct Landmarks {
    double scale;
    double top;       // z of the top of the head.
    double shoulder;  // z of the shoulder joints.
    double chestBottom;
    double upperArm;
    double forearm;
};

Landmarks landmarks(const HumanoidShape& s) {
    Landmarks l{};
    l.scale = s.heightM / 1.80;
    l.top = -(s.heightM - s.comHeightM);
    l.shoulder = l.top + 0.33 * l.scale;
    l.chestBottom = l.top + 0.78 * l.scale;
    l.upperArm = 0.28 * l.scale;
    l.forearm = 0.26 * l.scale;
    return l;
}

// Rotation of the unit +z axis onto @p dir (any roll).
glm::dquat alongZ(const glm::dvec3& dir) {
    const glm::dvec3 d = glm::normalize(dir);
    if (glm::dot(d, glm::dvec3(0, 0, 1)) < -0.9999) {
        return glm::angleAxis(std::numbers::pi, glm::dvec3(1, 0, 0));
    }
    return glm::dquat(glm::dvec3(0, 0, 1), d);
}

// Body (FRD) → world rotation of a foot heading @p yaw (clockwise from north), level.
glm::dquat footOrientation(double yaw) {
    const glm::dvec3 x(std::sin(yaw), 0.0, -std::cos(yaw));
    const glm::dvec3 y(std::cos(yaw), 0.0, std::sin(yaw));
    const glm::dvec3 z(0.0, -1.0, 0.0);
    return glm::normalize(glm::quat_cast(glm::dmat3(x, y, z)));
}

}  // namespace

HumanoidModel::HumanoidModel(HumanoidShape shape) : shape_(std::move(shape)) {
    const Landmarks l = landmarks(shape_);
    const auto sc = static_cast<float>(l.scale);
    const auto d = static_cast<float>(0.5 * shape_.depthM);
    const auto sw = static_cast<float>(0.5 * shape_.shoulderWidthM);
    const auto hw = static_cast<float>(0.5 * shape_.hipWidthM);
    const auto top = static_cast<float>(l.top);
    const auto hip = static_cast<float>(shape_.hipBelowComM);

    auto body = std::make_shared<Mesh>();
    // Head: a rounded helmet with a dark visor and the camera behind it.
    const float headR = 0.11F * sc;
    const glm::vec3 head(0.0F, 0.0F, top + headR + 0.005F);
    appendSphere(*body, head, headR, 16, {kShellColor});
    appendBox(*body, head + glm::vec3(0.75F * headR, 0.0F, 0.1F * headR),
              glm::vec3(0.3F * headR, 0.8F * headR, 0.35F * headR), {kVisorColor});
    appendCylinder(*body, glm::vec3(0, 0, top + 2.0F * headR), glm::vec3(0, 0, top + 0.31F * sc),
                   0.045F * sc, 10, {kJointColor});
    // Chest, waist and pelvis.
    const float chestTop = top + 0.30F * sc;
    const auto chestBottom = static_cast<float>(l.chestBottom);
    appendBox(*body, glm::vec3(0, 0, 0.5F * (chestTop + chestBottom)),
              glm::vec3(d, sw - 0.04F * sc, 0.5F * (chestBottom - chestTop)), {kShellColor});
    appendBox(*body, glm::vec3(0, 0, 0.5F * (chestBottom + hip)),
              glm::vec3(0.75F * d, hw + 0.02F * sc, 0.5F * (hip - chestBottom) + 0.01F),
              {kJointColor});
    appendBox(*body, glm::vec3(0, 0, hip), glm::vec3(0.8F * d, hw + 0.05F * sc, 0.07F * sc),
              {kShellColor});
    // Battery pack on the back.
    appendBox(*body, glm::vec3(-d - 0.04F * sc, 0, top + 0.52F * sc),
              glm::vec3(0.04F * sc, 0.13F * sc, 0.16F * sc), {kTrimColor});
    // Shoulder caps.
    for (const float side : {-1.0F, 1.0F}) {
        appendSphere(*body, glm::vec3(0, side * sw, static_cast<float>(l.shoulder)), 0.065F * sc,
                     12, {kShellColor});
    }
    body_ = std::move(body);

    auto limb = std::make_shared<Mesh>();
    appendCylinder(*limb, glm::vec3(0), glm::vec3(0, 0, 1), 1.0F, 12, {kShellColor});
    limb_ = std::move(limb);
    auto joint = std::make_shared<Mesh>();
    appendSphere(*joint, glm::vec3(0), 1.0F, 12, {kJointColor});
    joint_ = std::move(joint);
    auto foot = std::make_shared<Mesh>();
    appendBox(*foot, glm::vec3(0, 0, -0.1F), glm::vec3(0.5F, 0.5F, 0.4F), {kShellColor});
    appendBox(*foot, glm::vec3(0, 0, 0.4F), glm::vec3(0.5F, 0.5F, 0.1F), {kTrimColor});  // Sole.
    foot_ = std::move(foot);
    auto lamp = std::make_shared<Mesh>();
    const float lampSize = 0.012F * sc;
    appendBox(*lamp, glm::vec3(0), glm::vec3(0.003F, lampSize, 0.6F * lampSize),
              {glm::vec3(0.2F), 1.0F, kLampLuminance});
    for (MeshVertex& v : lamp->vertices) {
        v.color = glm::vec4(1.0F, 0.95F, 0.85F, 1.0F);
    }
    lamp_ = std::move(lamp);
}

glm::dvec3 HumanoidModel::hipAt(double side) const noexcept {
    return {0.0, std::copysign(0.5 * shape_.hipWidthM, side), shape_.hipBelowComM};
}

glm::dvec3 HumanoidModel::cameraAt() const noexcept {
    const Landmarks l = landmarks(shape_);
    return {0.11 * l.scale + 0.01, 0.0, l.top + 0.12 * l.scale};
}

glm::dvec3 HumanoidModel::headlightAt(double side) const noexcept {
    const Landmarks l = landmarks(shape_);
    return {0.105 * l.scale, side * 0.06 * l.scale, l.top + 0.15 * l.scale};
}

glm::dvec3 HumanoidModel::kneeAt(const glm::dvec3& hip, const glm::dvec3& ankle,
                                 const glm::dvec3& forward) const noexcept {
    const double bone = 0.5 * (shape_.legLengthM - kAnkleHeightM);
    glm::dvec3 axis = ankle - hip;
    const double length = glm::length(axis);
    if (length < 1e-9) {
        return hip + bone * forward;
    }
    axis /= length;
    const double half = 0.5 * std::min(length, 2.0 * bone * 0.9999);
    glm::dvec3 bend = forward - glm::dot(forward, axis) * axis;
    const double bl = glm::length(bend);
    bend = bl > 1e-9 ? bend / bl : glm::dvec3(0.0);
    return hip + axis * half + bend * std::sqrt(std::max(0.0, bone * bone - half * half));
}

MeshBounds HumanoidModel::bodyBounds() const { return meshBounds(*body_); }

void HumanoidModel::setBodyMesh(std::shared_ptr<const Mesh> mesh) { customBody_ = std::move(mesh); }

void HumanoidModel::appendBone(const glm::dvec3& a, const glm::dvec3& b, double radius,
                               std::vector<DrawItem>& out) const {
    const glm::dvec3 d = b - a;
    const double length = glm::length(d);
    if (length < 1e-6) {
        return;
    }
    const auto r = static_cast<float>(radius);
    out.push_back({.mesh = limb_,
                   .position = a,
                   .orientation = alongZ(d),
                   .scale = glm::vec3(r, r, static_cast<float>(length))});
}

void HumanoidModel::appendJoint(const glm::dvec3& at, double radius,
                                std::vector<DrawItem>& out) const {
    out.push_back({.mesh = joint_,
                   .position = at,
                   .orientation = glm::dquat(1.0, 0.0, 0.0, 0.0),
                   .scale = glm::vec3(static_cast<float>(radius))});
}

void HumanoidModel::appendDrawItems(const HumanoidVisualState& state,
                                    std::vector<DrawItem>& out) const {
    const glm::dquat& q = state.orientation;
    const glm::dvec3& p = state.position;
    const Landmarks l = landmarks(shape_);
    out.push_back({.mesh = customBody_ ? customBody_ : body_, .position = p, .orientation = q});
    const glm::dvec3 forward = q * glm::dvec3(1.0, 0.0, 0.0);
    const glm::dvec3 up(0.0, 1.0, 0.0);

    std::array<double, 2> footAhead{};
    for (std::size_t i = 0; i < 2; ++i) {
        const double side = i == 0 ? -1.0 : 1.0;
        const glm::dvec3 hip = p + q * hipAt(side);
        const glm::dvec3 sole = state.feet[i];
        // The ankle sits above the sole (along the body when it lies limp).
        const glm::dvec3 lift =
            state.fallen ? q * glm::dvec3(0.0, 0.0, -kAnkleHeightM) : up * kAnkleHeightM;
        const glm::dvec3 ankle = sole + lift;
        const glm::dvec3 knee = kneeAt(hip, ankle, forward);
        appendJoint(hip, 0.07 * l.scale, out);
        appendBone(hip, knee, 0.065 * l.scale, out);
        appendJoint(knee, 0.062 * l.scale, out);
        appendBone(knee, ankle, 0.052 * l.scale, out);
        appendJoint(ankle, 0.045 * l.scale, out);
        const glm::dquat fq = state.fallen ? q : footOrientation(state.footYawRad[i]);
        out.push_back({.mesh = foot_,
                       .position = sole + fq * glm::dvec3(0.02 * l.scale, 0.0, -0.04 * l.scale),
                       .orientation = fq,
                       .scale = glm::vec3(static_cast<float>(shape_.footLengthM),
                                          static_cast<float>(shape_.footWidthM),
                                          static_cast<float>(0.08 * l.scale))});
        footAhead[i] = glm::dot(sole - hip, forward);
    }

    // Arms swing opposite to the leg on their side.
    for (std::size_t i = 0; i < 2; ++i) {
        const double side = i == 0 ? -1.0 : 1.0;
        const double swing =
            std::clamp(-kArmSwingPerM * footAhead[i], -kMaxArmSwingRad, kMaxArmSwingRad);
        const glm::dvec3 shoulder(0.0, side * (0.5 * shape_.shoulderWidthM + 0.02 * l.scale),
                                  l.shoulder);
        const glm::dvec3 elbow =
            shoulder + l.upperArm * glm::dvec3(std::sin(swing), 0.03 * side, std::cos(swing));
        const double fore = swing + kElbowBendRad;
        const glm::dvec3 hand = elbow + l.forearm * glm::dvec3(std::sin(fore), 0.0, std::cos(fore));
        appendBone(p + q * shoulder, p + q * elbow, 0.045 * l.scale, out);
        appendJoint(p + q * elbow, 0.045 * l.scale, out);
        appendBone(p + q * elbow, p + q * hand, 0.04 * l.scale, out);
        appendJoint(p + q * hand, 0.05 * l.scale, out);
    }

    const float on = state.lights ? 1.0F : 0.0F;
    for (const double side : {-1.0, 1.0}) {
        out.push_back({.mesh = lamp_,
                       .position = p + q * headlightAt(side),
                       .orientation = q,
                       .emissiveScale = on,
                       .castsShadow = false});
    }
}

void HumanoidModel::appendLights(const HumanoidVisualState& state,
                                 std::vector<SpotLight>& out) const {
    if (!state.lights) {
        return;
    }
    const double down = kHeadlightDownDeg * kDeg;
    const glm::dvec3 axis = state.orientation * glm::dvec3(std::cos(down), 0.0, std::sin(down));
    for (const double side : {-1.0, 1.0}) {
        out.push_back({.position = state.position + state.orientation * headlightAt(side),
                       .direction = axis,
                       .color = headlightColor(),
                       .intensityCd = kHeadlightCd,
                       .innerAngleRad = kHeadlightInnerDeg * kDeg,
                       .outerAngleRad = kHeadlightOuterDeg * kDeg,
                       .rangeM = kHeadlightRangeM});
    }
}

}  // namespace ds::graphics
