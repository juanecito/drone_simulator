// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <QElapsedTimer>
#include <QImage>
#include <QPoint>
#include <QPointer>
#include <QRectF>
#include <QString>
#include <QWindow>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

#include "ds/graphics/overlay.hpp"
#include "ds/graphics/renderer.hpp"
#include "ds/sim/hud_overlay.hpp"

class QOpenGLContext;

/// @file
/// @brief 3D viewport window hosting the OpenGL renderer (FR-UI-01, FR-GFX-01, FR-UI-05).
/// @ingroup app

namespace ds::app {

class SceneController;
class SimulationController;

/// @brief The 3D view: a native window with the application's only OpenGL 4.5 context and
/// the Renderer; renders the scene continuously, draws the HUD over it in the same context
/// (graphics::Overlay), drives the free-fly camera and routes the flight keys.
/// @details The main window embeds it with `QWidget::createWindowContainer()`. The context
/// format comes from `QSurfaceFormat::defaultFormat()`, which main() sets to 4.5 core before
/// `QApplication` is created. Frames are drawn straight into the window's back buffer and
/// swapped by the viewport (no offscreen copy, no Qt composition); the next frame is
/// requested after each swap, which V-Sync paces.
///
/// Free camera: click to capture the mouse (look around), `Esc` to release it;
/// `W`/`S`/`A`/`D` (or arrows) move, `E`/`Q` (or Page Up/Down) climb and descend, `Shift` is
/// 10× faster, the mouse wheel changes the speed.
///
/// In the Chase camera two insets in the bottom corners show the vehicle from straight above
/// (north up) and from right behind its nose; each can be hidden (setChaseInsetsShown()).
///
/// Vehicle cameras (FR-IN-05): aerial drones: `W`/`S` throttle, `A`/`D` yaw, arrows pitch
/// and roll, `Space` arms or disarms; ground drones: `W`/`S` (or up/down) forward and reverse,
/// `A`/`D` (or left/right) steer, `Space` brakes while held. Both: `Enter` arms or disarms,
/// `1`–`4` select the flight or drive mode, `L` the lights. Always: `C` next camera, `P`
/// pause or resume, `R` reset the vehicle.
class Viewport final : public QWindow {
    Q_OBJECT

public:
    /// @brief Creates the viewport. Without @p scene it only clears the frame; without
    /// @p simulation there is no vehicle (free camera only).
    explicit Viewport(SceneController* scene = nullptr, SimulationController* simulation = nullptr,
                      QWindow* parent = nullptr);
    ~Viewport() override;

    Viewport(const Viewport&) = delete;
    Viewport& operator=(const Viewport&) = delete;
    Viewport(Viewport&&) = delete;
    Viewport& operator=(Viewport&&) = delete;

    /// @brief Context information, available after glReady() was emitted.
    [[nodiscard]] const std::optional<graphics::GlInfo>& glInfo() const noexcept { return glInfo_; }
    /// @brief True while the mouse is captured for camera control.
    [[nodiscard]] bool mouseCaptured() const noexcept { return captured_; }
    /// @brief Frames per second, averaged over the last quarter second.
    [[nodiscard]] double framesPerSecond() const noexcept { return fps_; }
    /// @brief Counters of the last frame.
    [[nodiscard]] const graphics::FrameStats& frameStats() const noexcept {
        return renderer_->lastStats();
    }
    /// @brief Last auto-exposure read-out (refreshed twice a second).
    [[nodiscard]] const graphics::ExposureReadout& exposure() const noexcept { return exposure_; }
    /// @brief The camera of the last frame (free or vehicle camera).
    [[nodiscard]] const graphics::Camera& lastCamera() const noexcept { return lastCamera_; }
    /// @brief The OpenGL context (null until the window is first exposed).
    [[nodiscard]] QOpenGLContext* context() const noexcept { return context_.get(); }
    /// @brief Renders a frame now and returns it (with the HUD), at device-pixel resolution;
    /// a null image before the context is ready. For tests and screenshots.
    [[nodiscard]] QImage grabFramebuffer();
    /// @brief Destroys the OpenGL context and creates a new one, as after the graphics device
    /// was lost: the renderer's objects are released with the old context and rebuilt in the
    /// new one; glReady() is emitted again.
    void recreateContext();
    /// @brief Rectangles of the chase insets in window coordinates (the top view bottom left,
    /// the behind view bottom right), or nothing when neither is shown (not the Chase camera,
    /// both hidden, or a viewport smaller than 320 × 240). A hidden inset keeps its rectangle:
    /// see chaseInsetsShown().
    [[nodiscard]] std::optional<std::array<QRectF, 2>> chaseInsetRects() const;
    /// @brief Shows or hides the chase top view (bottom left) and behind view (bottom right);
    /// both are shown by default.
    void setChaseInsetsShown(bool top, bool behind);
    /// @brief Which chase insets are shown: {top view, behind view}.
    [[nodiscard]] std::array<bool, 2> chaseInsetsShown() const noexcept { return insetShown_; }
    /// @brief Changes the quality settings.
    void setRenderSettings(const graphics::RenderSettings& settings);

    /// @brief Releases the mouse (also bound to `Esc`).
    void releaseMouse();

signals:
    /// @brief The context was created and validated.
    void glReady(const QString& summary);
    /// @brief The context could not be used; @p message is meant for the user.
    void glFailed(const QString& message);
    /// @brief Emitted about four times a second with fresh frame statistics.
    void statsUpdated();
    /// @brief Mouse capture started or ended.
    void mouseCaptureChanged(bool captured);

protected:
    /// @brief Frame requests (UpdateRequest), and the native surface going away (its GL
    /// objects are released first).
    bool event(QEvent* event) override;
    /// @brief Creates the context on first exposure, then renders.
    void exposeEvent(QExposeEvent* event) override;
    /// @brief Movement keys and `Esc` (releases the mouse).
    void keyPressEvent(QKeyEvent* event) override;
    /// @brief Movement keys.
    void keyReleaseEvent(QKeyEvent* event) override;
    /// @brief A left click captures the mouse (FR-UI-05).
    void mousePressEvent(QMouseEvent* event) override;
    /// @brief Mouse look while captured.
    void mouseMoveEvent(QMouseEvent* event) override;
    /// @brief Changes the free-fly speed.
    void wheelEvent(QWheelEvent* event) override;
    /// @brief Stops all movement when the view loses focus.
    void focusOutEvent(QFocusEvent* event) override;

private:
    struct Keys {
        bool forward = false, back = false, left = false, right = false;
        bool up = false, down = false, boost = false;
    };
    bool setKey(int key, bool pressed);
    bool flightKey(SimulationController& sim, int key, bool pressed);
    bool commandKey(SimulationController& sim, int key);
    void captureMouse();
    // Creates the context and loads OpenGL and the shaders; false (glFailed() emitted) if not.
    bool initializeGl();
    // Releases the renderer's objects with the context current, before the context or the
    // window surface goes away.
    void releaseGl();
    // Makes the context current, recreating it if the graphics device was lost.
    bool makeCurrent();
    // Renders one frame into the back buffer (call with the context current).
    graphics::FrameTarget renderFrame();
    // Renders and swaps a frame, then schedules the next.
    void renderNow();
    // Next frame after a buffer swap: at once, or slowly while a file dialog is open.
    void scheduleFrame();
    // Advances the simulation and sends the frame statistics, from the event loop between
    // frames: never while painting. Their slots may repaint widgets at once
    // (QProgressBar::setValue() does), which makes Qt's window context current in the middle
    // of paintGL().
    void advanceSimulation();
    void renderScene(const graphics::FrameTarget& target);
    void renderInsets(const SimulationController& sim, const graphics::FrameTarget& target,
                      const graphics::FrameInput& main);
    // The 2D overlay over the frame: HUD (vehicle cameras) or compass (free camera), inset
    // frames, data attribution.
    void drawOverlay(const SimulationController* sim, const graphics::Camera& camera);
    void drawHud(const SimulationController& sim, double scale);
    [[nodiscard]] double hudScale() const noexcept;

    SceneController* scene_;
    QPointer<SimulationController> simulation_;  // Cleared if it is deleted first.
    std::uint32_t flightKeys_ = 0;
    graphics::Camera lastCamera_;
    std::array<graphics::Camera, 2> insetCameras_;  // Of the last frame (top, behind).
    std::array<bool, 2> insetShown_{true, true};    // Top, behind.
    std::unique_ptr<QOpenGLContext> context_;
    std::unique_ptr<graphics::Renderer> renderer_;
    std::optional<graphics::GlInfo> glInfo_;
    bool glUsable_ = false;  // Context created and validated, resources loaded.
    bool glFailed_ = false;  // glFailed() was emitted: no more attempts.
    sim::HudFonts hudFonts_;
    graphics::Overlay overlay_;
    Keys keys_;
    bool captured_ = false;
    QPoint lastMouse_;
    double yawDelta_ = 0.0;
    double pitchDelta_ = 0.0;
    QElapsedTimer clock_;
    QElapsedTimer simClock_;  // Between advanceSimulation() calls.
    QElapsedTimer statsClock_;
    QElapsedTimer exposureClock_;
    QElapsedTimer reloadClock_;
    bool slowFramePending_ = false;
    bool framePending_ = false;  // A frame is requested (requestUpdate() or queued).
    bool statsPending_ = false;  // statsUpdated() is due (sent between frames).
    double animationTime_ = 0.0;
    int framesSinceStats_ = 0;
    double fps_ = 0.0;
    graphics::ExposureReadout exposure_;
};

}  // namespace ds::app
