// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

// The HUD drawn by the renderer's 2D overlay pass into an offscreen framebuffer (FR-GFX-14,
// FR-GFX-14a, FR-GFX-20, FR-WX-10).

#include "ds/sim/hud_overlay.hpp"

#include <QColor>
#include <QImage>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QOpenGLFramebufferObject>
#include <QOpenGLFunctions>
#include <QString>
#include <QSurfaceFormat>

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>

#include "ds/app/opengl_check.hpp"
#include "ds/geo/coordinates.hpp"
#include "ds/graphics/overlay.hpp"
#include "ds/graphics/renderer.hpp"
#include "ds/sim/hud.hpp"

namespace {

using namespace ds;

const std::filesystem::path kAssets{DS_TEST_ASSETS_DIR};
const QColor kBackground(70, 90, 120);

graphics::GlProcAddress resolve(void* user, const char* name) {
    return static_cast<QOpenGLContext*>(user)->getProcAddress(name);
}

class HudOverlayTest : public ::testing::Test {
protected:
    void SetUp() override {
        if (const auto check = app::checkOpenGlContext(); !check) {
            GTEST_SKIP() << "OpenGL 4.5 core not available: " << check.error().message;
        }
        context_ = std::make_unique<QOpenGLContext>();
        context_->setFormat(QSurfaceFormat::defaultFormat());
        ASSERT_TRUE(context_->create());
        surface_ = std::make_unique<QOffscreenSurface>();
        surface_->setFormat(context_->format());
        surface_->create();
        ASSERT_TRUE(context_->makeCurrent(surface_.get()));
        renderer_ = std::make_unique<graphics::Renderer>();
        ASSERT_TRUE(renderer_->initialize(&resolve, context_.get()).has_value());
        const auto loaded = renderer_->loadResources({.shaderDirectory = kAssets / "shaders"});
        ASSERT_TRUE(loaded.has_value()) << loaded.error().message;
        auto fonts = sim::loadHudFonts(kAssets / "fonts", sim::systemFallbackFonts());
        ASSERT_TRUE(fonts.has_value()) << fonts.error().message;
        fonts_ = std::move(*fonts);
        overlay_.setAtlas(fonts_.atlas.get());
    }

    void TearDown() override {
        if (context_ != nullptr) {
            context_->makeCurrent(surface_.get());
            renderer_.reset();
            context_->doneCurrent();
        }
    }

    // @p hud drawn over a plain background, as the window shows it.
    QImage draw(const sim::HudModel& hud, const char* name,
                const sim::HudOverlayOptions& options = {}) {
        constexpr int kWidth = 1280;
        constexpr int kHeight = 720;
        QOpenGLFramebufferObject fbo(kWidth, kHeight);
        EXPECT_TRUE(fbo.isValid());
        QOpenGLFunctions& gl = *context_->functions();
        fbo.bind();
        gl.glViewport(0, 0, kWidth, kHeight);
        gl.glClearColor(kBackground.redF(), kBackground.greenF(), kBackground.blueF(), 1.0F);
        gl.glClear(GL_COLOR_BUFFER_BIT);
        overlay_.reset(kWidth, kHeight, 1.0);
        sim::drawHud(overlay_, fonts_.face, {0.0, 0.0, kWidth, kHeight}, hud, options);
        const graphics::FrameTarget target{
            .framebuffer = fbo.handle(), .width = kWidth, .height = kHeight};
        renderer_->renderOverlay(target, overlay_);
        const graphics::RgbaImage pixels = renderer_->readPixels(target);
        QImage image(pixels.width, pixels.height, QImage::Format_RGBA8888);
        for (int y = 0; y < pixels.height; ++y) {
            std::memcpy(image.scanLine(y),
                        pixels.pixels.data() + static_cast<std::size_t>(y) * kWidth * 4,
                        static_cast<std::size_t>(kWidth) * 4);
        }
        image = image.convertToFormat(QImage::Format_RGB32);
        if (const char* dir = std::getenv("DS_TEST_IMAGE_DIR")) {
            image.save(QString::fromUtf8(dir) + QStringLiteral("/%1.png").arg(name));
        }
        return image;
    }

    std::unique_ptr<QOpenGLContext> context_;
    std::unique_ptr<QOffscreenSurface> surface_;
    std::unique_ptr<graphics::Renderer> renderer_;
    sim::HudFonts fonts_;
    graphics::Overlay overlay_;
};

TEST_F(HudOverlayTest, DrawsTheWeatherUnderTheWind) {
    // FR-WX-10: the weather line sits under the wind, in red in a thunderstorm, and the wind
    // arrow moves below it.
    sim::WorldSnapshot s;
    s.hasVehicle = true;
    s.telemetry.armed = true;
    s.windLevel = 5;
    s.windFromDeg = 250.0;
    s.windMeanSpeedMs = 9.0;
    s.windGustMs = 14.0;
    s.weather.clouds = {{weather::CloudType::Cumulonimbus, 7.0, 900.0, 9000.0}};
    s.weather.precipitation = {weather::PrecipitationType::Rain, 12.0};
    s.weather.thunderstorm = true;
    s.visibilityM = 2500.0;
    const sim::HudModel hud = sim::buildHud(s, geo::LocalFrame({40.4, -3.7, 650.0}), {});
    EXPECT_EQ(hud.weather.level, sim::HudLevel::Warning);

    const QImage image = draw(hud, "weather_hud");
    // Red text in the right half, below the middle (the weather line is the only red there).
    int red = 0;
    for (int y = image.height() / 2; y < image.height() * 3 / 4; ++y) {
        for (int x = image.width() / 2; x < image.width(); ++x) {
            const QColor c = image.pixelColor(x, y);
            red += c.red() > 180 && c.green() < 90 && c.blue() < 90 ? 1 : 0;
        }
    }
    EXPECT_GT(red, 50);
}

TEST_F(HudOverlayTest, PositionPanelEnclosesItsText) {
    // FR-GFX-14a: every glyph of the top-left position panel, long lines included, lies on
    // its plate: in each row, all bright text pixels are left of the plate's right edge.
    sim::WorldSnapshot s;
    s.hasVehicle = true;
    sim::HudModel hud = sim::buildHud(s, geo::LocalFrame({40.4, -3.7, 650.0}), {});
    hud.positionElevation = "Elev 2 712.4 m AMSL   AGL 135.2 m";
    hud.positionLatLon = "48.865833°  -122.321111°   48°51'57.00\"N  122°19'16.00\"W";
    hud.compass.heading.text.clear();  // Keep the top centre empty.

    const QImage image = draw(hud, "position_panel");
    // The plate's colour, from its left padding (left of the text).
    const QColor plate = image.pixelColor(8, 30);
    ASSERT_NE(plate, kBackground);
    const auto isPlate = [&plate](const QColor& c) {
        return std::abs(c.red() - plate.red()) <= 4 && std::abs(c.green() - plate.green()) <= 4 &&
               std::abs(c.blue() - plate.blue()) <= 4;
    };
    int textPixels = 0;
    for (int y = 0; y < 120; ++y) {
        int plateRight = -1;
        for (int x = 0; x < image.width() - 300; ++x) {
            if (isPlate(image.pixelColor(x, y))) {
                plateRight = x;
            }
        }
        for (int x = 0; x < image.width() - 300; ++x) {
            const QColor c = image.pixelColor(x, y);
            if (c.green() > 170 && c.red() < 120) {
                ++textPixels;
                EXPECT_LT(x, plateRight) << "text outside the plate at row " << y << ", x " << x;
            }
        }
    }
    EXPECT_GT(textPixels, 500);
}

TEST_F(HudOverlayTest, DrawsTheGroundGauges) {
    // FR-GFX-20: the load-transfer bar and the wheel-slip diagram are drawn under the
    // attitude column; one wheel spinning (red), one off the ground (grey).
    sim::WorldSnapshot s;
    s.hasVehicle = true;
    s.telemetry.type = physics::VehicleType::Ground;
    s.telemetry.armed = true;
    physics::GroundTelemetry& g = s.telemetry.ground;
    g.wheelCount = 4;
    g.contact = {true, true, true, false};
    g.slip = {0.05, 0.3, 0.8, 0.0};
    g.maxSlip = 0.8;
    g.loadTransfer = 0.7;
    const sim::HudModel hud = sim::buildHud(s, geo::LocalFrame({40.4, -3.7, 650.0}), {});
    ASSERT_TRUE(hud.ground.has_value());

    const QImage image = draw(hud, "ground_hud");
    // Strongly red pixels exist in the left half: the spinning wheel (the rest of the HUD
    // there is green, amber or translucent).
    int red = 0;
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width() / 2; ++x) {
            const QColor c = image.pixelColor(x, y);
            if (c.red() > 200 && c.green() < 90 && c.blue() < 90) {
                ++red;
            }
        }
    }
    EXPECT_GT(red, 24);
}

TEST_F(HudOverlayTest, TranslucentStrokesBlendOnce) {
    // A translucent polyline crossing itself and its own joints: every covered pixel gets the
    // same colour (each shape is blended once, through the stencil buffer).
    overlay_.reset(64, 64, 1.0);
    const std::array<glm::dvec2, 4> zigzag{glm::dvec2{8, 8}, glm::dvec2{56, 56}, glm::dvec2{56, 8},
                                           glm::dvec2{8, 56}};
    overlay_.strokePolyline(zigzag, false, 6.0, {255, 255, 255, 128});
    QOpenGLFramebufferObject fbo(64, 64);
    QOpenGLFunctions& gl = *context_->functions();
    fbo.bind();
    gl.glClearColor(0.0F, 0.0F, 0.0F, 1.0F);
    gl.glClear(GL_COLOR_BUFFER_BIT);
    const graphics::FrameTarget target{.framebuffer = fbo.handle(), .width = 64, .height = 64};
    renderer_->renderOverlay(target, overlay_);
    const graphics::RgbaImage image = renderer_->readPixels(target);
    int brightest = 0;
    for (std::size_t i = 0; i < image.pixels.size(); i += 4) {
        brightest = std::max<int>(brightest, image.pixels[i]);
    }
    EXPECT_GE(brightest, 120);
    EXPECT_LE(brightest, 136) << "a crossing was blended twice";
}

}  // namespace
