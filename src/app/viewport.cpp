// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/app/viewport.hpp"

#include <QApplication>
#include <QCursor>
#include <QDateTime>
#include <QExposeEvent>
#include <QFileDialog>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QPlatformSurfaceEvent>
#include <QScreen>
#include <QSurfaceFormat>
#include <QTimer>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "ds/app/asset_paths.hpp"
#include "ds/app/scene_controller.hpp"
#include "ds/app/simulation_controller.hpp"
#include "ds/common/log.hpp"
#include "ds/common/math.hpp"
#include "ds/input/keyboard.hpp"

namespace ds::app {
namespace {

// Bridges the Qt-free renderer to Qt's function resolver (SPECIFICATION §3.1).
graphics::GlProcAddress resolveGlFunction(void* user, const char* name) {
    return static_cast<QOpenGLContext*>(user)->getProcAddress(name);
}

int toDevicePixels(int logical, qreal ratio) {
    return static_cast<int>(std::lround(static_cast<qreal>(logical) * ratio));
}

int toDevicePixels(double logical, qreal ratio) {
    return static_cast<int>(std::lround(logical * ratio));
}

constexpr double kMouseRadiansPerPixel = 0.0025;
constexpr double kMaxFrameSeconds = 0.25;
// Frame interval while a file dialog is open (scheduleFrame()).
constexpr int kDialogFrameMs = 100;
// Chase insets: width as a fraction of the viewport, at most this fraction of its height.
constexpr double kInsetWidthFraction = 0.22;
constexpr double kInsetMaxHeightFraction = 0.28;
constexpr double kInsetAspect = 16.0 / 9.0;

#ifdef NDEBUG
constexpr bool kHotReload = false;
#else
constexpr bool kHotReload = true;  // FR-GFX-04: shader hot reload in Debug builds.
#endif

}  // namespace

Viewport::Viewport(SceneController* scene, SimulationController* simulation, QWindow* parent)
    : QWindow(parent),
      scene_(scene),
      simulation_(scene != nullptr ? simulation : nullptr),
      renderer_(std::make_unique<graphics::Renderer>()) {
    setSurfaceType(QSurface::OpenGLSurface);
    setFormat(QSurfaceFormat::defaultFormat());
    setMinimumSize(QSize(320, 240));
    // The HUD font: glyphs are rasterised on the CPU as they are needed.
    if (scene_ != nullptr) {
        const std::vector<std::filesystem::path> fallbacks = sim::systemFallbackFonts();
        if (auto fonts = sim::loadHudFonts(findAssetDirectory() / "fonts", fallbacks)) {
            hudFonts_ = std::move(*fonts);
        } else {
            log::warn("{}; the HUD is drawn without text", fonts.error().message);
        }
        overlay_.setAtlas(hudFonts_.atlas.get());
    }
    // The first frame shows the vehicle where the simulation has it.
    QMetaObject::invokeMethod(this, &Viewport::advanceSimulation, Qt::QueuedConnection);
}

Viewport::~Viewport() {
    // GL resources owned by the renderer must be released with the context current.
    releaseGl();
}

void Viewport::releaseGl() {
    if (context_ == nullptr || !renderer_->isInitialized()) {
        return;
    }
    // The window surface may already be gone: any surface of the same format will do.
    if (handle() != nullptr && context_->makeCurrent(this)) {
        renderer_->releaseResources();
        context_->doneCurrent();
        return;
    }
    QOffscreenSurface surface;
    surface.setFormat(context_->format());
    surface.create();
    if (context_->makeCurrent(&surface)) {
        renderer_->releaseResources();
        context_->doneCurrent();
    }
}

void Viewport::setRenderSettings(const graphics::RenderSettings& settings) {
    renderer_->setSettings(settings);
}

bool Viewport::initializeGl() {
    if (glFailed_) {
        return false;
    }
    const auto fail = [this](const QString& message) {
        log::error("{}", message.toStdString());
        glFailed_ = true;
        glUsable_ = false;
        emit glFailed(message);
        return false;
    };
    if (context_ == nullptr) {
        context_ = std::make_unique<QOpenGLContext>();
        context_->setFormat(requestedFormat());
        if (!context_->create() || !context_->makeCurrent(this)) {
            context_.reset();
            return fail(tr("Could not create an OpenGL context. Drone Simulator needs OpenGL "
                           "%1.%2 (core profile) or newer; check that the graphics driver is "
                           "installed.")
                            .arg(graphics::Renderer::kRequiredMajor)
                            .arg(graphics::Renderer::kRequiredMinor));
        }
    } else if (!context_->makeCurrent(this)) {
        return false;
    }

    auto info = renderer_->initialize(&resolveGlFunction, context_.get());
    if (!info) {
        return fail(QString::fromStdString(info.error().message));
    }
    glInfo_ = *info;

    if (scene_ != nullptr) {
        const std::filesystem::path assets = findAssetDirectory();
        auto loaded = renderer_->loadResources({.shaderDirectory = assets / "shaders",
                                                .moonTexture = assets / "sky" / "moon_albedo.pgm"});
        if (!loaded) {
            return fail(tr("The 3D view could not be set up:\n\n%1")
                            .arg(QString::fromStdString(loaded.error().message)));
        }
    }
    glUsable_ = true;
    clock_.start();
    statsClock_.start();
    exposureClock_.start();
    reloadClock_.start();
    emit glReady(QStringLiteral("OpenGL %1.%2 — %3")
                     .arg(info->major)
                     .arg(info->minor)
                     .arg(QString::fromStdString(info->renderer)));
    return true;
}

bool Viewport::makeCurrent() {
    if (context_ == nullptr || !glUsable_) {
        return false;
    }
    // A lost graphics device (suspend/resume with the NVIDIA driver, a GPU reset) invalidates
    // the context: start again with a new one.
    if (!context_->isValid() || !context_->makeCurrent(this)) {
        if (!context_->isValid()) {
            log::warn("OpenGL context lost; creating a new one");
            recreateContext();
            return glUsable_ && context_ != nullptr && context_->makeCurrent(this);
        }
        return false;
    }
    return true;
}

void Viewport::recreateContext() {
    releaseGl();
    if (context_ != nullptr) {
        context_.reset();
    }
    glUsable_ = false;
    glInfo_.reset();
    if (isExposed()) {
        if (initializeGl()) {
            log::info("OpenGL context recreated");
            requestUpdate();
            framePending_ = true;
        }
    }
}

bool Viewport::event(QEvent* event) {
    switch (event->type()) {
        case QEvent::UpdateRequest:
            framePending_ = false;
            renderNow();
            return true;
        case QEvent::PlatformSurface:
            // The native window is about to be destroyed (the window is being re-parented or
            // closed): its GL objects go first; the next exposure rebuilds them.
            if (static_cast<QPlatformSurfaceEvent*>(event)->surfaceEventType() ==
                QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed) {
                releaseGl();
                glUsable_ = false;
            }
            break;
        default: break;
    }
    return QWindow::event(event);
}

void Viewport::exposeEvent(QExposeEvent* /*event*/) {
    if (!isExposed()) {
        return;
    }
    if (!glUsable_ && !initializeGl()) {
        return;
    }
    renderNow();
}

graphics::FrameTarget Viewport::renderFrame() {
    const qreal ratio = devicePixelRatio();
    const graphics::FrameTarget target{
        .framebuffer = context_->defaultFramebufferObject(),
        .width = toDevicePixels(width(), ratio),
        .height = toDevicePixels(height(), ratio),
    };
    if (scene_ == nullptr || !renderer_->hasResources()) {
        renderer_->renderFrame(target);
    } else {
        renderScene(target);
    }
    return target;
}

void Viewport::renderNow() {
    if (!isExposed() || !makeCurrent()) {
        return;
    }
    renderFrame();
    context_->swapBuffers(this);
    // Current only while drawing: the GUI thread's other work never runs with it current.
    context_->doneCurrent();
    if (scene_ != nullptr) {
        scheduleFrame();  // Continuous rendering, paced by the buffer swap (V-Sync).
    }
}

QImage Viewport::grabFramebuffer() {
    if (!isExposed() || !makeCurrent()) {
        return {};
    }
    const graphics::FrameTarget target = renderFrame();
    const graphics::RgbaImage pixels = renderer_->readPixels(target);
    context_->swapBuffers(this);
    context_->doneCurrent();
    QImage image(pixels.width, pixels.height, QImage::Format_RGBA8888);
    for (int y = 0; y < pixels.height; ++y) {
        std::memcpy(image.scanLine(y),
                    pixels.pixels.data() +
                        static_cast<std::size_t>(y) * static_cast<std::size_t>(pixels.width) * 4,
                    static_cast<std::size_t>(pixels.width) * 4);
    }
    image.setDevicePixelRatio(devicePixelRatio());
    return image;
}

void Viewport::scheduleFrame() {
    if (framePending_) {
        return;
    }
    // A native file dialog (the GTK file chooser on GNOME) runs its own GLib loop and draws
    // only when Qt has no posted events left. A frame posted after every swap would starve
    // it: the dialog never appears and the application looks frozen. Render slowly instead.
    if (qobject_cast<QFileDialog*>(QApplication::activeModalWidget()) != nullptr) {
        if (!slowFramePending_) {
            slowFramePending_ = true;
            QTimer::singleShot(kDialogFrameMs, this, [this] {
                slowFramePending_ = false;
                advanceSimulation();
                framePending_ = true;
                requestUpdate();
            });
        }
        return;
    }
    // The simulation goes on from the event loop, between frames.
    framePending_ = true;
    QMetaObject::invokeMethod(
        this,
        [this] {
            advanceSimulation();
            requestUpdate();
        },
        Qt::QueuedConnection);
}

void Viewport::advanceSimulation() {
    const double dt =
        simClock_.isValid()
            ? std::min(static_cast<double>(simClock_.nsecsElapsed()) * 1e-9, kMaxFrameSeconds)
            : 0.0;
    simClock_.start();
    if (SimulationController* const sim = simulation_.data()) {
        sim->updateFrame(dt,
                         static_cast<double>(width()) / static_cast<double>(std::max(height(), 1)));
    }
    if (std::exchange(statsPending_, false)) {
        emit statsUpdated();
    }
}

void Viewport::renderScene(const graphics::FrameTarget& target) {
    const double dt = std::min(static_cast<double>(clock_.nsecsElapsed()) * 1e-9, kMaxFrameSeconds);
    clock_.restart();
    animationTime_ += dt;

    // Hot reload shaders only in debug mode every 1s
    if (kHotReload && reloadClock_.elapsed() > 1000) {
        reloadClock_.restart();
        if (auto reloaded = renderer_->reloadChangedShaders(); !reloaded) {
            log::error("{}", reloaded.error().message);
        }
    }

    // One raw pointer per call: the QPointer is only re-read between events.
    SimulationController* const sim = simulation_.data();
    const bool vehicleView = sim != nullptr && sim->vehicleView();
    graphics::FreeFlyInput input;
    if (!vehicleView) {
        input.forward = (keys_.forward ? 1.0 : 0.0) - (keys_.back ? 1.0 : 0.0);
        input.right = (keys_.right ? 1.0 : 0.0) - (keys_.left ? 1.0 : 0.0);
        input.up = (keys_.up ? 1.0 : 0.0) - (keys_.down ? 1.0 : 0.0);
        input.boost = keys_.boost;
    }
    input.yawDeltaRad = std::exchange(yawDelta_, 0.0);
    input.pitchDeltaRad = std::exchange(pitchDelta_, 0.0);
    scene_->freeFly().update(scene_->camera(), input, dt);
    scene_->advance(dt);
    const graphics::Camera camera =
        (sim != nullptr && vehicleView) ? sim->vehicleCamera() : scene_->camera();

    scene_->focusTerrain(camera.position.x, camera.position.z);  // Online blocks ahead.
    const auto chunks =
        scene_->streamer().update(camera.position.x, camera.position.y, camera.position.z);
    const TerrainConfig& terrainConfig = scene_->terrain();
    const EnvironmentConfig& env = scene_->environment();
    graphics::FrameInput frame;
    frame.camera = camera;
    frame.originAltitudeM = terrainConfig.origin.heightM;
    frame.sky = scene_->sky().state();
    frame.stars = &scene_->sky().stars();
    frame.starsVersion = scene_->sky().starsVersion();
    frame.terrain.chunks = chunks;
    frame.terrain.gridSize = scene_->layout().gridSize;
    frame.terrain.extent = scene_->source()->extent();  // File terrain: from the data.
    frame.terrain.waterLevelM = scene_->source()->waterLevel();
    frame.terrain.waterBeyondExtent = terrainConfig.kind == TerrainKind::Procedural &&
                                      terrainConfig.params.edge == terrain::EdgeMode::Water;
    if (terrain::OrthoStreamer* ortho = scene_->orthoStreamer()) {
        ortho->update(chunks, camera.position.x, camera.position.z);  // Imagery (FR-TER-I06).
        frame.terrain.ortho = ortho;
    }
    frame.exposure = env.exposure;
    if (sim != nullptr) {
        frame.weather = sim->weatherView();
        frame.cameraVelocity = vehicleView ? sim->cameraVelocity() : glm::dvec3(0.0);
        frame.lensWetness = vehicleView ? sim->lensWetness() : 0.0;
    } else {
        frame.weather.aerosolVisibilityM = env.visibilityM;
    }
    frame.dtSeconds = dt;
    frame.timeSeconds = animationTime_;
    frame.resetExposure = scene_->takeExposureReset();
    if (sim != nullptr) {
        frame.objects = sim->drawItems();
        frame.lights = sim->lights();
    }
    renderer_->renderFrame(target, frame);
    if (sim != nullptr && chaseInsetRects()) {
        renderInsets(*sim, target, frame);
    }
    lastCamera_ = camera;
    drawOverlay(sim, camera);
    renderer_->renderOverlay(target, overlay_);

    ++framesSinceStats_;
    if (exposureClock_.elapsed() >= 500) {
        exposureClock_.restart();
        exposure_ = renderer_->readExposure();
    }
    if (const qint64 ms = statsClock_.elapsed(); ms >= 250) {
        fps_ = 1000.0 * framesSinceStats_ / static_cast<double>(ms);
        framesSinceStats_ = 0;
        statsClock_.restart();
        statsPending_ = true;  // Sent between frames: its slots may repaint widgets at once.
    }
}

bool Viewport::setKey(int key, bool pressed) {
    switch (key) {
        case Qt::Key_W:
        case Qt::Key_Up: keys_.forward = pressed; return true;
        case Qt::Key_S:
        case Qt::Key_Down: keys_.back = pressed; return true;
        case Qt::Key_A:
        case Qt::Key_Left: keys_.left = pressed; return true;
        case Qt::Key_D:
        case Qt::Key_Right: keys_.right = pressed; return true;
        case Qt::Key_E:
        case Qt::Key_PageUp: keys_.up = pressed; return true;
        case Qt::Key_Q:
        case Qt::Key_PageDown: keys_.down = pressed; return true;
        case Qt::Key_Shift: keys_.boost = pressed; return true;
        default: return false;
    }
}

bool Viewport::flightKey(SimulationController& sim, int key, bool pressed) {
    using input::FlightKey;
    FlightKey bit{};
    switch (key) {
        case Qt::Key_W: bit = FlightKey::ThrottleUp; break;
        case Qt::Key_S: bit = FlightKey::ThrottleDown; break;
        case Qt::Key_A: bit = FlightKey::YawLeft; break;
        case Qt::Key_D: bit = FlightKey::YawRight; break;
        case Qt::Key_Up: bit = FlightKey::PitchForward; break;
        case Qt::Key_Down: bit = FlightKey::PitchBack; break;
        case Qt::Key_Left: bit = FlightKey::RollLeft; break;
        case Qt::Key_Right: bit = FlightKey::RollRight; break;
        case Qt::Key_Space:
            // Ground drones brake while Space is held; aerial drones arm with it (commandKey).
            if (pressed && sim.vehicleType() != physics::VehicleType::Ground) {
                return false;
            }
            bit = FlightKey::Brake;
            break;
        default: return false;
    }
    const auto mask = static_cast<std::uint32_t>(bit);
    flightKeys_ = pressed ? (flightKeys_ | mask) : (flightKeys_ & ~mask);
    sim.setFlightKeys(flightKeys_);
    return true;
}

bool Viewport::commandKey(SimulationController& sim, int key) {
    using input::KeyboardAction;
    switch (key) {
        case Qt::Key_C: sim.cycleCameraMode(); return true;
        case Qt::Key_P: sim.togglePause(); return true;
        case Qt::Key_R: sim.reset(); return true;
        default: break;
    }
    if (!sim.vehicleView()) {
        return false;
    }
    switch (key) {
        case Qt::Key_Space:
            if (sim.vehicleType() == physics::VehicleType::Ground) {
                return false;  // Brake: a held flight key.
            }
            sim.keyboardAction(KeyboardAction::ToggleArm);
            return true;
        case Qt::Key_Return:
        case Qt::Key_Enter: sim.keyboardAction(KeyboardAction::ToggleArm); return true;
        case Qt::Key_1: sim.keyboardAction(KeyboardAction::Mode1); return true;
        case Qt::Key_2: sim.keyboardAction(KeyboardAction::Mode2); return true;
        case Qt::Key_3: sim.keyboardAction(KeyboardAction::Mode3); return true;
        case Qt::Key_4: sim.keyboardAction(KeyboardAction::Mode4); return true;
        case Qt::Key_L: sim.keyboardAction(KeyboardAction::ToggleLights); return true;
        case Qt::Key_H:
            if (sim.vehicleType() == physics::VehicleType::Ground) {
                return false;
            }
            sim.keyboardAction(KeyboardAction::ToggleReturnToHome);
            return true;
        default: return false;
    }
}

void Viewport::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape && captured_) {
        releaseMouse();
        return;
    }
    if (event->isAutoRepeat()) {
        // Held keys stay held; swallow the repeats of keys we handle.
        QWindow::keyPressEvent(event);
        return;
    }
    if (SimulationController* const sim = simulation_.data()) {
        if (commandKey(*sim, event->key())) {
            if (!sim->vehicleView()) {
                flightKeys_ = 0;
                sim->setFlightKeys(0);
            }
            return;
        }
        if (sim->vehicleView() && flightKey(*sim, event->key(), true)) {
            return;
        }
    }
    if (!setKey(event->key(), true)) {
        QWindow::keyPressEvent(event);
    }
}

void Viewport::keyReleaseEvent(QKeyEvent* event) {
    if (event->isAutoRepeat()) {
        QWindow::keyReleaseEvent(event);
        return;
    }
    // Releases always clear both sets (the view may have changed while the key was held).
    SimulationController* const sim = simulation_.data();
    const bool flight = sim != nullptr && flightKey(*sim, event->key(), false);
    const bool camera = setKey(event->key(), false);
    if (!flight && !camera) {
        QWindow::keyReleaseEvent(event);
    }
}

std::optional<std::array<QRectF, 2>> Viewport::chaseInsetRects() const {
    const SimulationController* const sim = simulation_.data();
    if (sim == nullptr || sim->cameraMode() != graphics::CameraMode::Chase || width() < 320 ||
        height() < 240 || (!insetShown_[0] && !insetShown_[1])) {
        return std::nullopt;
    }
    const double scale = hudScale();
    const double margin = 12.0 * scale;
    double w = kInsetWidthFraction * width();
    double h = w / kInsetAspect;
    if (h > kInsetMaxHeightFraction * height()) {
        h = kInsetMaxHeightFraction * height();
        w = h * kInsetAspect;
    }
    const double top = height() - margin - h;
    return std::array{QRectF(margin, top, w, h), QRectF(width() - margin - w, top, w, h)};
}

void Viewport::setChaseInsetsShown(bool top, bool behind) {
    insetShown_ = {top, behind};
    requestUpdate();
}

void Viewport::renderInsets(const SimulationController& sim, const graphics::FrameTarget& target,
                            const graphics::FrameInput& main) {
    const qreal ratio = devicePixelRatio();
    const auto rects = *chaseInsetRects();
    const auto cameras = sim.chaseInsetCameras(rects[0].width() / rects[0].height());
    insetCameras_ = cameras;
    graphics::FrameInput frame = main;
    frame.dtSeconds = 0.0;
    frame.resetExposure = false;
    for (std::size_t i = 0; i < rects.size(); ++i) {
        if (!insetShown_[i]) {
            continue;
        }
        const QRectF& r = rects[i];
        const int x = toDevicePixels(r.left(), ratio);
        const int y = toDevicePixels(r.top(), ratio);
        frame.camera = cameras[i];
        renderer_->renderInset(target,
                               {.x = x,
                                .y = y,
                                .width = toDevicePixels(r.right(), ratio) - x,
                                .height = toDevicePixels(r.bottom(), ratio) - y},
                               frame);
    }
}

double Viewport::hudScale() const noexcept {
    return std::clamp(static_cast<double>(height()) / 720.0, 0.8, 2.0);
}

void Viewport::drawOverlay(const SimulationController* sim, const graphics::Camera& camera) {
    overlay_.reset(width(), height(), devicePixelRatio());
    const double scale = hudScale();
    const double pixelsPerPoint =
        (screen() != nullptr ? screen()->logicalDotsPerInchY() : 96.0) / 72.0;
    if (sim != nullptr && sim->vehicleView()) {
        drawHud(*sim, scale);
    } else if (sim != nullptr) {
        // Free camera: only the compass, with the drone's heading and the camera's
        // (FR-GFX-14b).
        const sim::HudTypeface& face = hudFonts_.face;
        const double px = sim::hudFontPx(face, 10.0 * scale, pixelsPerPoint);
        const double radius = sim::compassRadius(scale);
        const double margin = 12.0 * scale;
        const double line = sim::hudLineHeight(overlay_, face, px);
        sim::drawCompass(overlay_, face, {0.5 * width(), height() - margin - line - 4.0 - radius},
                         radius, px, sim->hud().compass,
                         common::normalizeDegrees(common::radToDeg(camera.yawRad)));
    }
    // The data attribution of the visible terrain (FR-TER-O13, FR-TER-F10), bottom right.
    sim::drawAttribution(overlay_, scene_->attribution(), scale, pixelsPerPoint);
}

namespace {

graphics::Rect toRect(const QRectF& r) { return {r.x(), r.y(), r.width(), r.height()}; }

}  // namespace

void Viewport::drawHud(const SimulationController& sim, double scale) {
    const qint64 ms = QDateTime::currentMSecsSinceEpoch();
    sim::HudOverlayOptions options;
    options.horizon = sim.cameraMode() == graphics::CameraMode::Fpv;
    options.blinkOn = (ms / 500) % 2 == 0;
    options.scale = scale;
    options.pixelsPerPoint = (screen() != nullptr ? screen()->logicalDotsPerInchY() : 96.0) / 72.0;
    options.camera = &lastCamera_;
    const auto insets = chaseInsetRects();
    if (insets) {
        const double reserved = (*insets)[0].height() + 6.0 * options.scale;
        options.bottomReservedLeft = insetShown_[0] ? reserved : 0.0;
        options.bottomReservedRight = insetShown_[1] ? reserved : 0.0;
    }
    const sim::HudTypeface& face = hudFonts_.face;
    sim::drawHud(overlay_, face,
                 {0.0, 0.0, static_cast<double>(width()), static_cast<double>(height())}, sim.hud(),
                 options);
    if (insets && insetShown_[0]) {
        // The vehicle is small seen from above: mark it with its heading.
        const graphics::Rect top = toRect((*insets)[0]);
        const graphics::VehiclePose& pose = sim.vehiclePose();
        if (const auto at = sim::projectToScreen(insetCameras_[0], top, pose.position);
            at && top.contains(*at)) {
            const glm::dvec3 nose = pose.orientation * glm::dvec3(1.0, 0.0, 0.0);
            if (std::hypot(nose.x, nose.z) > 1e-3) {
                overlay_.setClip(top);
                sim::drawMapMarker(overlay_, *at, common::radToDeg(std::atan2(nose.x, -nose.z)),
                                   options.scale);
                overlay_.setClip(std::nullopt);
            }
        }
        sim::drawInsetFrame(overlay_, face, top, tr("Top · N↑").toStdString(), options.scale,
                            options.pixelsPerPoint);
    }
    if (insets && insetShown_[1]) {
        sim::drawInsetFrame(overlay_, face, toRect((*insets)[1]), tr("Behind").toStdString(),
                            options.scale, options.pixelsPerPoint);
    }
}

void Viewport::captureMouse() {
    if (captured_) {
        return;
    }
    captured_ = true;
    setCursor(Qt::BlankCursor);
    setMouseGrabEnabled(true);
    setKeyboardGrabEnabled(true);
    lastMouse_ = mapFromGlobal(QCursor::pos());
    emit mouseCaptureChanged(true);
}

void Viewport::releaseMouse() {
    if (!captured_) {
        return;
    }
    captured_ = false;
    setMouseGrabEnabled(false);
    setKeyboardGrabEnabled(false);
    unsetCursor();
    keys_ = {};
    emit mouseCaptureChanged(false);
}

void Viewport::mousePressEvent(QMouseEvent* event) {
    requestActivate();
    const SimulationController* const sim = simulation_.data();
    const bool vehicleView = sim != nullptr && sim->vehicleView();
    if (event->button() == Qt::LeftButton && scene_ != nullptr && !vehicleView) {
        captureMouse();
    }
    QWindow::mousePressEvent(event);
}

void Viewport::mouseMoveEvent(QMouseEvent* event) {
    if (!captured_) {
        QWindow::mouseMoveEvent(event);
        return;
    }
    const QPoint pos = event->position().toPoint();
    const QPoint delta = pos - lastMouse_;
    yawDelta_ += delta.x() * kMouseRadiansPerPixel;
    pitchDelta_ -= delta.y() * kMouseRadiansPerPixel;
    lastMouse_ = pos;
    // Re-centre near the edges so the pointer never stops at the screen border (platforms
    // that forbid warping, such as Wayland, simply keep the relative motion).
    const QRect area(QPoint(0, 0), size());
    const QRect inner = area.adjusted(width() / 4, height() / 4, -width() / 4, -height() / 4);
    if (!inner.contains(pos)) {
        const QPoint centre = area.center();
        QCursor::setPos(mapToGlobal(centre));
        lastMouse_ = centre;
    }
}

void Viewport::wheelEvent(QWheelEvent* event) {
    if (scene_ != nullptr) {
        const double steps = event->angleDelta().y() / 120.0;
        auto& freeFly = scene_->freeFly();
        freeFly.setBaseSpeed(std::clamp(freeFly.baseSpeed() * std::pow(1.25, steps), 1.0, 2000.0));
    }
    event->accept();
}

void Viewport::focusOutEvent(QFocusEvent* event) {
    keys_ = {};
    if (SimulationController* const sim = simulation_.data()) {
        flightKeys_ = 0;
        sim->setFlightKeys(0);
    }
    QWindow::focusOutEvent(event);
}

}  // namespace ds::app
