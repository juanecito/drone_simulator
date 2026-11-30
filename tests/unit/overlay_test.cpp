// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

// The CPU side of the 2D overlay: UTF-8, glyph atlas, triangulation, shapes, text layout and
// the HUD layout (no OpenGL).

#include "ds/graphics/overlay.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <numeric>
#include <vector>

#include "ds/graphics/glyph_atlas.hpp"
#include "ds/sim/hud.hpp"
#include "ds/sim/hud_overlay.hpp"

namespace {

using namespace ds;
using graphics::GlyphAtlas;
using graphics::Overlay;

const std::filesystem::path kFonts = std::filesystem::path(DS_TEST_ASSETS_DIR) / "fonts";

double triangleArea(glm::dvec2 a, glm::dvec2 b, glm::dvec2 c) {
    return 0.5 * std::abs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
}

std::unique_ptr<GlyphAtlas> b612() {
    const std::array files{kFonts / "B612-Regular.ttf"};
    auto atlas = GlyphAtlas::create(files);
    EXPECT_TRUE(atlas.has_value()) << atlas.error().message;
    return atlas ? std::move(*atlas) : nullptr;
}

TEST(Utf8, RoundTripsAndReplacesInvalidBytes) {
    const std::string text = "N↑ 12°C ✓ 𝄞";
    EXPECT_EQ(graphics::encodeUtf8(graphics::decodeUtf8(text)), text);
    EXPECT_EQ(graphics::decodeUtf8("a\xff"
                                   "b"),
              U"a�b");
    EXPECT_EQ(graphics::decodeUtf8("a\xe2\x86"), U"a�");  // Truncated.
}

TEST(Triangulate, CoversConcavePolygonsOfEitherWinding) {
    // An L shape (concave), area 3.
    std::vector<glm::dvec2> l{{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}};
    for (int pass = 0; pass < 2; ++pass) {
        const std::vector<std::uint32_t> idx = graphics::triangulatePolygon(l);
        ASSERT_EQ(idx.size(), 12U);  // n − 2 triangles.
        double area = 0.0;
        for (std::size_t i = 0; i < idx.size(); i += 3) {
            area += triangleArea(l[idx[i]], l[idx[i + 1]], l[idx[i + 2]]);
        }
        EXPECT_NEAR(area, 3.0, 1e-9);
        std::reverse(l.begin(), l.end());
    }
    const std::array<glm::dvec2, 3> flat{glm::dvec2{0, 0}, glm::dvec2{1, 1}, glm::dvec2{2, 2}};
    EXPECT_TRUE(graphics::triangulatePolygon(flat).empty());
}

TEST(Overlay, ShapesBecomeOneCommandEach) {
    Overlay o;
    o.reset(100, 100, 1.0);
    o.fillRect({10, 10, 20, 20}, {255, 0, 0, 255});
    o.strokeRect({10, 10, 20, 20}, 2.0, {0, 255, 0, 128});
    o.fillEllipse({50, 50}, 10, 10, {0, 0, 255, 255});
    o.fillRect({0, 0, 0, 5}, {255, 255, 255, 255});  // Empty: nothing.
    o.fillRect({0, 0, 5, 5}, {255, 255, 255, 0});    // Transparent: nothing.
    ASSERT_EQ(o.commands().size(), 3U);
    for (const Overlay::Command& c : o.commands()) {
        EXPECT_EQ(c.kind, Overlay::Kind::Solid);
        EXPECT_GT(c.count, 0U);
        EXPECT_EQ(c.count % 3, 0U);
    }
    EXPECT_EQ(o.commands()[0].count, 6U);
    // The fill covers exactly the rectangle.
    double area = 0.0;
    const auto& v = o.vertices();
    for (std::uint32_t i = 0; i < 6; i += 3) {
        area += triangleArea(v[i].position, v[i + 1].position, v[i + 2].position);
    }
    EXPECT_NEAR(area, 400.0, 1e-3);
    o.reset(10, 10, 1.0);
    EXPECT_TRUE(o.empty());
}

TEST(Overlay, ClipIsRecordedPerCommand) {
    Overlay o;
    o.reset(100, 100, 1.0);
    o.setClip(graphics::Rect{0, 0, 50, 50});
    o.strokeLine({0, 0}, {100, 100}, 2.0, {255, 255, 255, 255});
    o.setClip(std::nullopt);
    o.strokeLine({0, 100}, {100, 0}, 2.0, {255, 255, 255, 255});
    ASSERT_EQ(o.commands().size(), 2U);
    EXPECT_TRUE(o.commands()[0].clip.has_value());
    EXPECT_FALSE(o.commands()[1].clip.has_value());
}

TEST(GlyphAtlas, MeasuresAndPacksGlyphs) {
    auto atlas = b612();
    ASSERT_NE(atlas, nullptr);
    const std::uint64_t version = atlas->version();
    const GlyphAtlas::Glyph& a = atlas->glyph(U'A');
    EXPECT_GT(a.width, 2 * GlyphAtlas::kSpreadPx);
    EXPECT_GT(a.advance, 0.0);
    EXPECT_GT(atlas->version(), version);
    const GlyphAtlas::Glyph& space = atlas->glyph(U' ');
    EXPECT_EQ(space.width, 0);
    EXPECT_GT(space.advance, 0.0);
    // Sizes scale linearly; ascent and descent are positive.
    EXPECT_NEAR(atlas->advance("HUD 123", 26.0), 2.0 * atlas->advance("HUD 123", 13.0), 1e-9);
    EXPECT_GT(atlas->ascent(13.0), 0.0);
    EXPECT_GT(atlas->descent(13.0), 0.0);
    // Ink of a capital: above the baseline, about the cap height.
    const GlyphAtlas::Ink ink = atlas->ink("H", 48.0);
    ASSERT_FALSE(ink.empty);
    EXPECT_LT(ink.top, -20.0);
    EXPECT_NEAR(ink.bottom, 0.0, 2.0);
    // Many distinct glyphs: the atlas grows and keeps them.
    const int size = atlas->size();
    for (char32_t c = 0x100; c < 0x500; ++c) {
        (void)atlas->glyph(c);
    }
    EXPECT_GE(atlas->size(), size);
    EXPECT_EQ(atlas->glyph(U'A').x, a.x);
}

TEST(GlyphAtlas, FallbackFontsProvideMissingCharacters) {
    std::vector<std::filesystem::path> files{kFonts / "B612-Regular.ttf"};
    const auto system = sim::systemFallbackFonts();
    if (system.empty()) {
        GTEST_SKIP() << "No system fallback font installed";
    }
    files.insert(files.end(), system.begin(), system.end());
    auto atlas = GlyphAtlas::create(files);
    ASSERT_TRUE(atlas.has_value());
    EXPECT_EQ((*atlas)->glyph(U'A').face, 0);
    const GlyphAtlas::Glyph& cross = (*atlas)->glyph(U'✗');
    EXPECT_GT(cross.face, 0);
    EXPECT_NE(cross.index, 0U);
    const std::array missing{kFonts / "no-such-font.ttf"};
    EXPECT_FALSE(GlyphAtlas::create(missing).has_value());
}

TEST(Overlay, TextLayoutAlignsAndElides) {
    auto atlas = b612();
    ASSERT_NE(atlas, nullptr);
    Overlay o(atlas.get());
    o.reset(400, 200, 1.0);
    const graphics::TextStyle style{.sizePx = 20.0, .outline = {0, 0, 0, 200}, .outlineWidth = 3.0};
    const double w = o.textWidth("HDG 123", 20.0);
    EXPECT_GT(w, 40.0);
    const graphics::Rect left =
        o.textBounds({100, 50}, "HDG 123", style, graphics::TextAlign::Left);
    const graphics::Rect right =
        o.textBounds({100, 50}, "HDG 123", style, graphics::TextAlign::Right);
    const graphics::Rect centre =
        o.textBounds({100, 50}, "HDG 123", style, graphics::TextAlign::Center);
    EXPECT_NEAR(left.left() - right.left(), w, 1e-9);
    EXPECT_NEAR(left.left() - centre.left(), 0.5 * w, 1e-9);
    EXPECT_GT(left.top(), 50.0);  // Under the top of the line.
    EXPECT_LT(left.bottom(), 50.0 + o.lineHeight(20.0));
    o.text({100, 50}, "HDG 123", style, graphics::TextAlign::Left);
    ASSERT_EQ(o.commands().size(), 2U);  // Halo, then glyphs.
    EXPECT_EQ(o.commands()[0].kind, Overlay::Kind::TextHalo);
    EXPECT_EQ(o.commands()[1].kind, Overlay::Kind::TextFill);
    EXPECT_EQ(o.commands()[1].count, 6U * 6U);  // Six visible glyphs.
    EXPECT_FLOAT_EQ(o.commands()[0].distanceOffset, 1.5F);

    const std::string longText = "Beacon at the far end of the valley";
    const std::string elided = o.elide(longText, 20.0, 120.0);
    EXPECT_LE(o.textWidth(elided, 20.0), 120.0);
    EXPECT_TRUE(elided.ends_with("…"));
    EXPECT_EQ(o.elide("Short", 20.0, 400.0), "Short");
}

TEST(HudOverlay, SegmentTextOnlyForSegmentFonts) {
    const sim::HudTypeface plain;
    const sim::HudTypeface segments{.segments = true};
    EXPECT_EQ(sim::segmentText(plain, "A – B"), "A – B");
    EXPECT_EQ(sim::segmentText(segments, "A – B·▸"), "A  -  B->");
}

TEST(HudOverlay, LoadsTheBundledFontFirst) {
    auto fonts = sim::loadHudFonts(kFonts, {});
    ASSERT_TRUE(fonts.has_value()) << fonts.error().message;
    EXPECT_EQ(fonts->atlas->files().front().filename(), "B612-Regular.ttf");
    EXPECT_FALSE(fonts->face.segments);
}

TEST(HudOverlay, DrawsEveryPartOfTheHud) {
    auto fonts = sim::loadHudFonts(kFonts, sim::systemFallbackFonts());
    ASSERT_TRUE(fonts.has_value());
    sim::HudModel hud;
    hud.positionUtm = "UTM 30T  440 123.4 E  4 474 567.8 N";
    hud.altitudeAgl = {"AGL 35 m", sim::HudLevel::Normal};
    hud.battery = {"BAT 15.8 V", sim::HudLevel::Caution};
    hud.compass.heading = {"HDG 123°T", sim::HudLevel::Normal};
    hud.compass.declination = {"DECL 2.1°W", sim::HudLevel::Normal};
    hud.windArrowRad = 0.5;
    Overlay o(fonts->atlas.get());
    o.reset(1280, 720, 1.0);
    sim::drawHud(o, fonts->face, {0, 0, 1280, 720}, hud, {.horizon = true});
    int solid = 0;
    int text = 0;
    for (const Overlay::Command& c : o.commands()) {
        (c.kind == Overlay::Kind::Solid ? solid : text) += 1;
        for (std::uint32_t i = c.first; i < c.first + c.count; ++i) {
            const glm::vec2 p = o.vertices()[i].position;
            EXPECT_GE(p.x, -20.0F);
            EXPECT_LE(p.x, 1300.0F);
            EXPECT_GE(p.y, -20.0F);
            EXPECT_LE(p.y, 740.0F);
        }
    }
    EXPECT_GT(solid, 40);  // Plate, horizon, compass ticks, arrows.
    EXPECT_GT(text, 10);
}

TEST(HudOverlay, ProjectsPointsInFrontOnly) {
    graphics::Camera camera;
    camera.position = {0.0, 0.0, 0.0};
    const graphics::Rect area{0, 0, 800, 600};
    // The default camera looks along −z.
    const auto ahead = sim::projectToScreen(camera, area, {0.0, 0.0, -10.0});
    ASSERT_TRUE(ahead.has_value());
    EXPECT_NEAR(ahead->x, 400.0, 1.0);
    EXPECT_NEAR(ahead->y, 300.0, 1.0);
    EXPECT_FALSE(sim::projectToScreen(camera, area, {0.0, 0.0, 10.0}).has_value());
}

}  // namespace
