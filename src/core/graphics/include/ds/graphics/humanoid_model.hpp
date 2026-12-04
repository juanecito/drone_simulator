// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <memory>
#include <vector>

#include "ds/graphics/light.hpp"
#include "ds/graphics/mesh.hpp"
#include "ds/graphics/mesh_loader.hpp"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

/// @file
/// @brief Procedural humanoid robot model: torso and head fixed to the body, legs solved
/// from the hips to the simulated feet (two-bone inverse kinematics, knees forward), arms
/// swinging against the legs, head lamps. Generic shapes only: not modelled on any commercial
/// product.
/// @ingroup graphics

namespace ds::graphics {

/// @brief Dimensions of a humanoid, in its body frame (x forward, y right, z down, origin at
/// the centre of mass), metres.
struct HumanoidShape {
    double heightM = 1.80;         ///< Standing height, sole to the top of the head.
    double comHeightM = 0.95;      ///< Centre of mass above the soles, standing.
    double hipBelowComM = 0.09;    ///< Hip joints below the centre of mass.
    double hipWidthM = 0.22;       ///< Distance between the hip joints.
    double shoulderWidthM = 0.44;  ///< Shoulder width.
    double depthM = 0.24;          ///< Chest depth.
    double legLengthM = 0.90;      ///< Hip joint to sole, leg straight.
    double footLengthM = 0.24;     ///< Sole length.
    double footWidthM = 0.10;      ///< Sole width.
    double cameraUptiltDeg = -10;  ///< Head camera tilt (visual only).
};

/// @brief What changes from frame to frame.
struct HumanoidVisualState {
    glm::dvec3 position{0.0};                    ///< Body origin, world.
    glm::dquat orientation{1.0, 0.0, 0.0, 0.0};  ///< Body (FRD) → world.
    std::array<glm::dvec3, 2> feet{};            ///< Sole centres (left, right), world.
    std::array<double, 2> footYawRad{};          ///< Foot headings, clockwise from north.
    bool fallen = false;  ///< Limp: the feet follow the body instead of the ground.
    bool lights = true;   ///< Head lamps on.
};

/// @brief GPU-independent humanoid model: builds the meshes once, emits draw items per frame.
class HumanoidModel {
public:
    /// @brief Luminous intensity of each head lamp on its axis.
    static constexpr double kHeadlightCd = 400.0;
    /// @brief Head lamp beam: full intensity within this half-angle…
    static constexpr double kHeadlightInnerDeg = 12.0;
    /// @brief …fading out by this one.
    static constexpr double kHeadlightOuterDeg = 30.0;
    /// @brief Head lamps aim this far below the body's x axis.
    static constexpr double kHeadlightDownDeg = 15.0;
    /// @brief Distance where the beam is cut off.
    static constexpr double kHeadlightRangeM = 60.0;
    /// @brief Ankle joint above the sole.
    static constexpr double kAnkleHeightM = 0.08;

    /// @brief Builds the meshes for @p shape.
    explicit HumanoidModel(HumanoidShape shape);

    /// @brief Appends the items for @p state to @p out.
    void appendDrawItems(const HumanoidVisualState& state, std::vector<DrawItem>& out) const;
    /// @brief Appends the head lamp beams for @p state to @p out (none when off).
    void appendLights(const HumanoidVisualState& state, std::vector<SpotLight>& out) const;

    /// @brief The shape.
    [[nodiscard]] const HumanoidShape& shape() const noexcept { return shape_; }
    /// @brief Hip joint of leg @p side (−1 left, +1 right), body frame.
    [[nodiscard]] glm::dvec3 hipAt(double side) const noexcept;
    /// @brief Head camera position, body frame.
    [[nodiscard]] glm::dvec3 cameraAt() const noexcept;
    /// @brief Knee of a leg from @p hip to @p ankle (world) bending towards @p forward:
    /// thigh and shank of equal length, the leg stretched when the ankle is out of reach.
    [[nodiscard]] glm::dvec3 kneeAt(const glm::dvec3& hip, const glm::dvec3& ankle,
                                    const glm::dvec3& forward) const noexcept;
    /// @brief Bounds of the procedural torso and head, body frame: where a model file is fitted.
    [[nodiscard]] MeshBounds bodyBounds() const;
    /// @brief Draws @p mesh (body frame) instead of the procedural torso and head; the limbs
    /// and lamps stay. Null restores the procedural body.
    void setBodyMesh(std::shared_ptr<const Mesh> mesh);

private:
    void appendBone(const glm::dvec3& a, const glm::dvec3& b, double radius,
                    std::vector<DrawItem>& out) const;
    void appendJoint(const glm::dvec3& at, double radius, std::vector<DrawItem>& out) const;
    [[nodiscard]] glm::dvec3 headlightAt(double side) const noexcept;

    HumanoidShape shape_;
    std::shared_ptr<const Mesh> body_;
    std::shared_ptr<const Mesh> customBody_;
    std::shared_ptr<const Mesh> limb_;   // Unit cylinder along +z, radius 1.
    std::shared_ptr<const Mesh> joint_;  // Unit sphere.
    std::shared_ptr<const Mesh> foot_;   // Unit box.
    std::shared_ptr<const Mesh> lamp_;
};

}  // namespace ds::graphics
