// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/sim/hud_overlay.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <system_error>
#include <utility>

#include "ds/common/log.hpp"

#include <glm/mat4x4.hpp>
#include <glm/vec4.hpp>

namespace ds::sim {

using graphics::Overlay;
using graphics::Rect;
using graphics::Rgba8;
using graphics::TextAlign;
using graphics::TextStyle;

namespace {

// HUD palette: one green for text and symbols, a paler green to set some apart, amber and
// red only for cautions and warnings.
constexpr Rgba8 green(std::uint8_t alpha = 255) { return {70, 200, 85, alpha}; }
constexpr Rgba8 paleGreen(std::uint8_t alpha = 255) { return {150, 210, 150, alpha}; }
// Dark green halo around letters and symbols, so they stay readable over sky and snow.
constexpr Rgba8 kOutline{0, 25, 0, 210};
// Translucent dark green behind panels.
constexpr Rgba8 kPlate{0, 32, 8, 150};

constexpr Rgba8 colorFor(HudLevel level) {
    switch (level) {
        case HudLevel::Caution: return {255, 190, 40, 255};
        case HudLevel::Warning: return {255, 70, 60, 255};
        case HudLevel::Good: return paleGreen();
        case HudLevel::Muted: return {40, 120, 52, 255};
        case HudLevel::Normal: break;
    }
    return green();
}

constexpr double degToRad(double deg) noexcept { return deg * std::numbers::pi / 180.0; }

TextStyle textStyle(const HudTypeface& face, double px, Rgba8 color) {
    return TextStyle{.sizePx = px,
                     .color = color,
                     .outline = kOutline,
                     .outlineWidth = face.outline,
                     .thicken = face.thicken};
}

// Point at @p distance from @p centre in compass direction @p deg (clockwise from up).
glm::dvec2 polar(glm::dvec2 centre, double deg, double distance) {
    const double a = degToRad(deg);
    return centre + glm::dvec2(distance * std::sin(a), -distance * std::cos(a));
}

// @p p turned by @p deg clockwise on screen around @p centre (QPainter::rotate()).
glm::dvec2 rotated(glm::dvec2 centre, glm::dvec2 p, double deg) {
    const double a = degToRad(deg);
    const double c = std::cos(a);
    const double s = std::sin(a);
    return centre + glm::dvec2(p.x * c - p.y * s, p.x * s + p.y * c);
}

// Filled closed shape with an outline of @p penWidth in @p pen.
void outlinedShape(Overlay& o, std::span<const glm::dvec2> points, Rgba8 fill, double penWidth,
                   Rgba8 pen) {
    o.fillPolygon(points, fill);
    o.strokePolyline(points, true, penWidth, pen);
}

// Text (through segmentText()) with a dark outline, anchored by @p align at @p anchor (top of
// the line).
void outlinedText(Overlay& o, const HudTypeface& face, double px, glm::dvec2 anchor,
                  std::string_view text, Rgba8 color, TextAlign align) {
    o.text(anchor, segmentText(face, text), textStyle(face, px, color), align);
}

// Left-aligned lines (already through segmentText()) from @p at on a plate that encloses
// every glyph with its outline (sized from the glyphs, not from font metrics); returns the
// plate.
Rect textPanel(Overlay& o, const HudTypeface& face, double px, glm::dvec2 at,
               const std::vector<std::pair<std::string, Rgba8>>& lines) {
    const double line = hudLineHeight(o, face, px);
    Rect bounds{at.x, at.y, 0.0, line * static_cast<double>(lines.size())};
    glm::dvec2 pen = at;
    for (const auto& [text, color] : lines) {
        const Rect ink = o.textBounds(pen, text, textStyle(face, px, color), TextAlign::Left);
        if (ink.width > 0.0 || ink.height > 0.0) {
            bounds = bounds.united(ink);
        }
        pen.y += line;
    }
    const double pad = 0.5 * (face.outline + face.thicken) + 5.0;
    const Rect plate = bounds.adjusted(-pad, -pad, pad, pad);
    o.fillRoundedRect(plate, 4.0, kPlate);
    pen = at;
    for (const auto& [text, color] : lines) {
        o.text(pen, text, textStyle(face, px, color), TextAlign::Left);
        pen.y += line;
    }
    return plate;
}

// A column of items, top to bottom from @p anchor.
void column(Overlay& o, const HudTypeface& face, double px, glm::dvec2 anchor,
            std::initializer_list<const HudItem*> items, TextAlign align) {
    const double line = hudLineHeight(o, face, px);
    for (const HudItem* item : items) {
        if (item->text.empty()) {
            continue;
        }
        outlinedText(o, face, px, anchor, item->text, colorFor(item->level), align);
        anchor.y += line;
    }
}

void horizon(Overlay& o, const Rect& area, const HudModel& hud) {
    const glm::dvec2 c = area.center();
    const double pxPerRad = 0.5 * area.height / 0.6;  // ±34° of pitch on screen.
    const double turn = -hud.rollRad * 180.0 / std::numbers::pi;
    const auto line = [&](glm::dvec2 a, glm::dvec2 b, double width, Rgba8 color) {
        o.strokeLine(rotated(c, a, turn), rotated(c, b, turn), width, color);
    };
    const double y0 = hud.pitchRad * pxPerRad;
    const double half = 0.18 * area.width;
    line({-half, y0}, {-0.25 * half, y0}, 1.5, green(190));
    line({0.25 * half, y0}, {half, y0}, 1.5, green(190));
    // Pitch ladder every 10°.
    for (int deg = -30; deg <= 30; deg += 10) {
        if (deg == 0) {
            continue;
        }
        const double y = y0 - degToRad(deg) * pxPerRad;
        if (std::abs(y) > 0.4 * area.height) {
            continue;
        }
        line({-0.4 * half, y}, {-0.15 * half, y}, 1.0, green(120));
        line({0.15 * half, y}, {0.4 * half, y}, 1.0, green(120));
    }
    // Fixed aircraft symbol.
    o.strokeLine(c + glm::dvec2(-22, 0), c + glm::dvec2(-8, 0), 2.0, green(230));
    o.strokeLine(c + glm::dvec2(8, 0), c + glm::dvec2(22, 0), 2.0, green(230));
    o.strokeEllipse(c, 3.0, 3.0, 2.0, green(230));
}

void rectWithPen(Overlay& o, const Rect& r, Rgba8 fill, double penWidth, Rgba8 pen) {
    o.fillRect(r, fill);
    o.strokeRect(r, penWidth, pen);
}

// Ground drone gauges under the attitude column (FR-GFX-20): the lateral load transfer as a
// bar (the marker reaching an end means the wheels on the other side lift) and a top view of
// the wheels coloured by their slip (grey: off the ground).
void groundGauges(Overlay& o, glm::dvec2 topLeft, const HudGround& g, double scale) {
    if (g.wheelCount == 0) {
        return;  // A walking robot: its balance is on the roll read-out and the warnings.
    }
    const double barW = 110.0 * scale;
    const double barH = 7.0 * scale;
    const Rect bar{topLeft.x, topLeft.y, barW, barH};
    rectWithPen(o, bar, kPlate, 1.0, kOutline);
    // Amber and red zones at both ends.
    for (const double side : {-1.0, 1.0}) {
        for (const auto& [from, color] :
             {std::pair{kRolloverCaution, colorFor(HudLevel::Caution)},
              std::pair{kRolloverWarning, colorFor(HudLevel::Warning)}}) {
            const double x0 = bar.center().x + side * from * 0.5 * barW;
            const double x1 = bar.center().x + side * 0.5 * barW;
            o.fillRect({std::min(x0, x1), bar.top(), std::abs(x1 - x0), bar.height},
                       color.withAlpha(90));
        }
    }
    const double x = bar.center().x + g.loadTransfer * 0.5 * barW;
    const glm::dvec2 top(x, bar.top() - 3.0 * scale);
    const glm::dvec2 bottom(x, bar.bottom() + 3.0 * scale);
    o.strokeLine(top, bottom, 3.0 * scale, kOutline);
    o.strokeLine(top, bottom, 1.5 * scale, colorFor(g.stability));
    o.strokeLine({bar.center().x, bar.top()}, {bar.center().x, bar.bottom()}, 1.0, green(160));

    // Wheels seen from above, nose up: left column, right column, front to rear.
    const int perSide = std::max(g.wheelCount / 2, 1);
    const double wheelW = 6.0 * scale;
    const double wheelH = 10.0 * scale;
    const double gap = 3.0 * scale;
    const double bodyW = 18.0 * scale;
    const double wheelsTop = bar.bottom() + 9.0 * scale;
    const double left = topLeft.x;
    const double bodyH = perSide * wheelH + (perSide - 1) * gap;
    rectWithPen(o, {left + wheelW + 2.0 * scale, wheelsTop, bodyW, bodyH}, green(60), 1.0,
                kOutline);
    for (int i = 0; i < g.wheelCount; ++i) {
        const bool right = i >= perSide;
        const int row = right ? i - perSide : i;
        const double wx = right ? left + wheelW + 4.0 * scale + bodyW : left;
        const double wy = wheelsTop + row * (wheelH + gap);
        const auto k = static_cast<std::size_t>(i);
        const HudLevel level = !g.wheelContact[k]               ? HudLevel::Muted
                               : g.wheelSlip[k] >= kSlipWarning ? HudLevel::Warning
                               : g.wheelSlip[k] >= kSlipCaution ? HudLevel::Caution
                                                                : HudLevel::Good;
        Rgba8 c = colorFor(level);
        if (level == HudLevel::Muted) {
            c.a = 110;
        }
        rectWithPen(o, {wx, wy, wheelW, wheelH}, c, 1.0, kOutline);
    }
}

void windArrow(Overlay& o, glm::dvec2 centre, double radius, double angleRad) {
    const double turn = angleRad * 180.0 / std::numbers::pi;  // 0 = towards the top (the nose).
    std::array<glm::dvec2, 7> arrow{glm::dvec2{0, -radius},         {0.45 * radius, -0.1 * radius},
                                    {0.15 * radius, -0.1 * radius}, {0.15 * radius, radius},
                                    {-0.15 * radius, radius},       {-0.15 * radius, -0.1 * radius},
                                    {-0.45 * radius, -0.1 * radius}};
    for (glm::dvec2& p : arrow) {
        p = rotated(centre, p, turn);
    }
    outlinedShape(o, arrow, green(220), 2.0, kOutline);
}

// Mission panel (left, under the position panel); returns its bottom edge.
double missionPanel(Overlay& o, const HudTypeface& face, double px, glm::dvec2 at,
                    const HudMission& m, double maxWidth) {
    std::vector<std::pair<std::string, Rgba8>> lines;
    lines.reserve(2 + m.objectives.size() + m.notes.size());
    const auto add = [&](const std::string& text, Rgba8 color) {
        lines.emplace_back(o.elide(segmentText(face, text), px, maxWidth), color);
    };
    add(m.title, colorFor(HudLevel::Normal));
    // The state line uses the timer's colour when it is not normal, else the state's.
    add(m.state.text + "   " + m.timer.text,
        colorFor(m.timer.level != HudLevel::Normal ? m.timer.level : m.state.level));
    for (const HudItem& item : m.objectives) {
        add(item.text, colorFor(item.level));
    }
    for (const HudItem& item : m.notes) {
        add(item.text, colorFor(item.level));
    }
    return textPanel(o, face, px, at, lines).bottom();
}

// Guidance marker: a diamond over the target with its label, or an arrow at the screen edge
// pointing towards it.
void marker(Overlay& o, const HudTypeface& face, double px, const Rect& area,
            const graphics::Camera& camera, const HudMarker& m, double scale) {
    const double r = 7.0 * scale;
    const Rect inner = area.adjusted(30 * scale, 30 * scale, -30 * scale, -30 * scale);
    const auto projected = projectToScreen(camera, area, m.position);
    const Rgba8 color = paleGreen();
    if (projected && inner.contains(*projected)) {
        const glm::dvec2 c = *projected;
        const std::array<glm::dvec2, 4> diamond{glm::dvec2{c.x, c.y - r}, glm::dvec2{c.x + r, c.y},
                                                glm::dvec2{c.x, c.y + r}, glm::dvec2{c.x - r, c.y}};
        o.strokePolyline(diamond, true, 3.0, kOutline);
        o.strokePolyline(diamond, true, 1.8, color);
        outlinedText(o, face, px, {c.x, c.y + r + 2}, m.label, color, TextAlign::Center);
        return;
    }
    // Off screen or behind: an arrow at the edge, on the side to turn to.
    const glm::dvec3 rel = m.position - camera.position;
    const glm::vec4 v = camera.view() * glm::vec4(glm::vec3(rel), 0.0F);
    glm::dvec2 dir(v.x, -v.y);  // Left/right and up/down as seen from the camera.
    const double len = std::hypot(dir.x, dir.y);
    dir = len < 1e-6 ? glm::dvec2(0.0, 1.0) : dir / len;
    const glm::dvec2 c = inner.center();
    const double tx = std::abs(dir.x) > 1e-6 ? 0.5 * inner.width / std::abs(dir.x) : 1e9;
    const double ty = std::abs(dir.y) > 1e-6 ? 0.5 * inner.height / std::abs(dir.y) : 1e9;
    const glm::dvec2 tip = c + dir * std::min(tx, ty);
    const glm::dvec2 side(-dir.y, dir.x);
    const std::array<glm::dvec2, 3> arrow{tip, tip - dir * (2.2 * r) + side * r,
                                          tip - dir * (2.2 * r) - side * r};
    outlinedShape(o, arrow, color, 2.0, kOutline);
    const glm::dvec2 label = tip - dir * (3.5 * r);
    outlinedText(o, face, px, {label.x, label.y - 0.5 * o.lineHeight(px)}, m.label, color,
                 TextAlign::Center);
}

}  // namespace

std::vector<std::filesystem::path> systemFallbackFonts() {
    // DejaVu Sans has the check marks and thin spaces the HUD fonts lack.
    static constexpr std::array kCandidates{
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/noto/NotoSansSymbols2-Regular.ttf",
        "/usr/share/fonts/noto/NotoSansSymbols2-Regular.ttf",
    };
    std::vector<std::filesystem::path> out;
    for (const char* file : kCandidates) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(file, ec)) {
            out.emplace_back(file);
        }
    }
    return out;
}

common::Result<HudFonts> loadHudFonts(const std::filesystem::path& fontsDirectory,
                                      std::span<const std::filesystem::path> fallbacks) {
    struct Candidate {
        std::filesystem::path file;
        HudTypeface face;
    };
    const std::array<Candidate, 6> candidates{
        // B612, designed for cockpit displays: plain text, a lighter outline.
        Candidate{fontsDirectory / "B612-Regular.ttf", {.lineFactor = 1.15, .outline = 2.5}},
        // DSEG14 Classic: its segment digits fill the whole cell, so a tenth smaller and more
        // leading.
        Candidate{fontsDirectory / "DSEG14Classic-Regular.ttf",
                  {.segments = true, .sizeFactor = 0.9, .lineFactor = 1.4}},
        // A system monospace font (bold).
        Candidate{"/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", {}},
        Candidate{"/usr/share/fonts/TTF/DejaVuSansMono-Bold.ttf", {}},
        Candidate{"/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf", {}},
        Candidate{"/usr/share/fonts/liberation-mono/LiberationMono-Bold.ttf", {}},
    };
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Candidate& c = candidates[i];
        std::error_code ec;
        if (!std::filesystem::is_regular_file(c.file, ec)) {
            continue;
        }
        std::vector<std::filesystem::path> files{c.file};
        files.insert(files.end(), fallbacks.begin(), fallbacks.end());
        auto atlas = graphics::GlyphAtlas::create(files);
        if (!atlas) {
            log::warn("HUD font {} could not be loaded: {}", c.file.string(),
                      atlas.error().message);
            continue;
        }
        if (i >= 2) {
            log::warn("No HUD font in {}; using {}", fontsDirectory.string(), c.file.string());
        }
        return HudFonts{.atlas = std::move(*atlas), .face = c.face};
    }
    return common::makeError("No HUD font could be loaded from " + fontsDirectory.string() +
                             " or the system.");
}

std::string segmentText(const HudTypeface& face, std::string_view text) {
    if (!face.segments) {
        return std::string(text);
    }
    // DSEG draws lowercase as capitals; its space is a quarter of a cell, too narrow to part
    // words, so each blank becomes two (half a cell); the dashes and bullets it lacks become
    // "-" and ">". Other missing symbols (✓ ✗) come from a fallback font.
    std::u32string out;
    for (const char32_t c : graphics::decodeUtf8(text)) {
        switch (c) {
            case U' ': out += U"  "; break;
            case 0x2013:  // – en dash
            case 0x2014:  // — em dash
            case 0x2212:  // − minus
            case 0x00B7:  // · middle dot
                out += U'-';
                break;
            case 0x25B8: out += U'>'; break;  // ▸
            default: out += c; break;
        }
    }
    return graphics::encodeUtf8(out);
}

double hudFontPx(const HudTypeface& face, double pointSize, double pixelsPerPoint) noexcept {
    return face.sizeFactor * pointSize * pixelsPerPoint;
}

double hudLineHeight(const Overlay& overlay, const HudTypeface& face, double fontPx) noexcept {
    return overlay.lineHeight(fontPx) * face.lineFactor;
}

void drawCompass(Overlay& o, const HudTypeface& face, glm::dvec2 c, double r, double fontPx,
                 const HudCompass& compass, std::optional<double> viewHeadingDeg) {
    const Rgba8 trueNorth = paleGreen();
    const Rgba8 magneticNorth = paleGreen();
    const Rgba8 ring = green(220);

    // Plate and ring.
    o.fillEllipse(c, r, r, kPlate);
    o.strokeEllipse(c, r, r, 1.5, ring);

    // Ticks: every 10°, longer every 30°, longest and pale at true north.
    for (int deg = 0; deg < 360; deg += 10) {
        const bool cardinal = deg % 90 == 0;
        const double inner = r * (cardinal ? 0.80 : deg % 30 == 0 ? 0.86 : 0.91);
        o.strokeLine(polar(c, deg, inner), polar(c, deg, r), cardinal ? 2.0 : 1.0,
                     deg == 0 ? trueNorth : ring);
    }

    // Cardinal points of true (geographic) north.
    const double small = 0.85 * fontPx;
    const double labelHeight = o.lineHeight(small);
    constexpr std::array<std::pair<const char*, double>, 4> kCardinals{
        {{"N", 0.0}, {"E", 90.0}, {"S", 180.0}, {"W", 270.0}}};
    for (const auto& [text, deg] : kCardinals) {
        const glm::dvec2 at = polar(c, deg, r * 0.66) - glm::dvec2(0.0, 0.5 * labelHeight);
        outlinedText(o, face, small, at, text, deg == 0.0 ? trueNorth : colorFor(HudLevel::Normal),
                     TextAlign::Center);
    }

    // Magnetic north: pale marker outside the ring, turned by the declination.
    {
        const double d = compass.declinationDeg;
        const std::array<glm::dvec2, 3> markerShape{
            polar(c, d, r + 1.0), polar(c, d - 6.0, r + 0.25 * r), polar(c, d + 6.0, r + 0.25 * r)};
        outlinedShape(o, markerShape, magneticNorth, 1.0, kOutline);
        const glm::dvec2 label =
            polar(c, d, r + 0.25 * r + 0.55 * labelHeight) - glm::dvec2(0.0, 0.5 * labelHeight);
        outlinedText(o, face, small, label, "MN", magneticNorth, TextAlign::Center);
    }

    // Camera view direction (free camera).
    if (viewHeadingDeg) {
        o.strokeDashedLine(c, polar(c, *viewHeadingDeg, 0.92 * r), 1.2, green(170));
    }

    // Vehicle heading: arrow from the centre.
    {
        const double h = compass.trueHeadingDeg;
        const std::array<glm::dvec2, 4> arrow{polar(c, h, 0.48 * r), polar(c, h + 145.0, 0.30 * r),
                                              polar(c, h + 180.0, 0.12 * r),
                                              polar(c, h - 145.0, 0.30 * r)};
        outlinedShape(o, arrow, green(), 1.5, kOutline);
    }

    // Declination (or a warning) under the rose.
    outlinedText(o, face, small, c + glm::dvec2(0.0, r + 4.0), compass.declination.text,
                 colorFor(compass.declination.level), TextAlign::Center);
}

std::optional<glm::dvec2> projectToScreen(const graphics::Camera& camera, const Rect& area,
                                          const glm::dvec3& world) {
    const glm::vec4 clip =
        camera.viewProjection() * glm::vec4(glm::vec3(world - camera.position), 1.0F);
    if (clip.w <= 1e-4F) {
        return std::nullopt;
    }
    const double x = static_cast<double>(clip.x / clip.w);
    const double y = static_cast<double>(clip.y / clip.w);
    return glm::dvec2(area.left() + (0.5 + 0.5 * x) * area.width,
                      area.top() + (0.5 - 0.5 * y) * area.height);
}

void drawInsetFrame(Overlay& o, const HudTypeface& face, const Rect& area, std::string_view label,
                    double scale, double pixelsPerPoint) {
    o.strokeRect(area, 3.0, kOutline);
    // The light line on whole device pixels, over the edge row of the inset's picture, so it
    // keeps its colour on any pixel grid (not spread over two half-covered rows).
    const double ratio = o.pixelRatio();
    const double device = std::max(1.0, std::round(ratio));  // Line width, device pixels.
    const double offset = std::fmod(device, 2.0) == 1.0 ? 0.5 : 0.0;
    const auto snap = [ratio, offset](double v) {
        return (std::round(v * ratio - offset) + offset) / ratio;
    };
    const double l = snap(area.left());
    const double t = snap(area.top());
    o.strokeRect({l, t, snap(area.right()) - l, snap(area.bottom()) - t}, device / ratio,
                 paleGreen());
    const double px = hudFontPx(face, 8.0 * scale, pixelsPerPoint);
    outlinedText(o, face, px, {area.left() + 5.0 * scale, area.top() + 3.0 * scale}, label,
                 colorFor(HudLevel::Normal), TextAlign::Left);
}

void drawMapMarker(Overlay& o, glm::dvec2 at, double headingDeg, double scale) {
    const double r = 11.0 * scale;
    const std::array<glm::dvec2, 4> arrow{
        polar(at, headingDeg, r), polar(at, headingDeg + 140.0, r),
        polar(at, headingDeg + 180.0, 0.4 * r), polar(at, headingDeg - 140.0, r)};
    // Not filled: the vehicle stays visible inside.
    o.strokePolyline(arrow, true, 3.5 * scale, kOutline);
    o.strokePolyline(arrow, true, 1.5 * scale, green());
}

void drawAttribution(Overlay& o, std::string_view text, double scale, double pixelsPerPoint) {
    if (text.empty()) {
        return;
    }
    const double px = 7.5 * scale * pixelsPerPoint;
    const double margin = 4.0 * scale;
    const std::string shown = o.elide(text, px, 0.6 * o.width());
    const double w = o.textWidth(shown, px) + 2.0 * margin;
    const double h = o.lineHeight(px) + 0.5 * margin;
    const Rect box{o.width() - w, o.height() - h, w, h};
    o.fillRect(box, {0, 0, 0, 110});
    o.text({box.center().x, box.top() + 0.25 * margin}, shown,
           TextStyle{.sizePx = px, .color = {235, 235, 235, 255}}, TextAlign::Center);
}

void drawHud(Overlay& o, const HudTypeface& face, const Rect& area, const HudModel& hud,
             const HudOverlayOptions& options) {
    const double px = hudFontPx(face, 10.0 * options.scale, options.pixelsPerPoint);
    const double margin = 12.0 * options.scale;
    const double line = hudLineHeight(o, face, px);

    if (options.horizon) {
        horizon(o, area, hud);
    }

    // Position panel (top left, FR-GFX-14a) on a translucent plate.
    Rect positionPlate;
    {
        const Rgba8 color = colorFor(HudLevel::Normal);
        std::vector<std::pair<std::string, Rgba8>> lines;
        for (const std::string* text :
             {&hud.positionUtm, &hud.positionElevation, &hud.positionLatLon}) {
            if (!text->empty()) {
                lines.emplace_back(segmentText(face, *text), color);
            }
        }
        positionPlate = textPanel(o, face, px, {area.left() + margin, area.top() + margin}, lines);
    }

    // Mission panel under the position panel; guidance markers.
    double leftColumnTop = area.center().y - line;
    if (hud.mission) {
        const double top = area.top() + margin + 4.0 * line;
        const double bottom =
            missionPanel(o, face, px, {area.left() + margin, top}, *hud.mission, 0.42 * area.width);
        leftColumnTop = std::max(leftColumnTop, bottom + 0.6 * line);
    }
    if (options.camera != nullptr) {
        for (const HudMarker& m : hud.markers) {
            marker(o, face, px, area, *options.camera, m, options.scale);
        }
    }

    // Clocks and timer (top right).
    column(o, face, px, {area.right() - margin, area.top() + margin},
           {&hud.clockLocal, &hud.clockUtc, &hud.timer, &hud.replay}, TextAlign::Right);

    // Heading, true and magnetic (top centre); under the position panel if a narrow view
    // would make them overlap.
    double headingTop = area.top() + margin;
    {
        const std::string text = segmentText(face, hud.compass.heading.text);
        const TextStyle style = textStyle(face, px, colorFor(hud.compass.heading.level));
        const Rect bounds =
            o.textBounds({area.center().x, headingTop}, text, style, TextAlign::Center);
        if (bounds.left() < positionPlate.right() + 0.5 * margin) {
            headingTop = positionPlate.bottom() + 0.3 * line;
        }
        o.text({area.center().x, headingTop}, text, style, TextAlign::Center);
    }

    // Warnings (under the heading, flashing).
    if (options.blinkOn) {
        glm::dvec2 at(area.center().x, headingTop + 2.0 * line);
        for (const HudItem& w : hud.warnings) {
            outlinedText(o, face, px, at, w.text, colorFor(w.level), TextAlign::Center);
            at.y += line;
        }
    }

    // Heights and climb, or a ground drone's attitude and slope (left middle); speeds,
    // distances and wind (right middle).
    const double middle = area.center().y - line;
    const double leftTop = std::max(middle, leftColumnTop);
    if (hud.ground) {
        const HudGround& g = *hud.ground;
        column(o, face, px, {area.left() + margin, leftTop}, {&g.pitch, &g.roll, &g.slope},
               TextAlign::Left);
        groundGauges(o, {area.left() + margin, leftTop + 3.0 * line + 4.0 * options.scale}, g,
                     options.scale);
        column(o, face, px, {area.right() - margin, middle},
               {&hud.speed, &g.slip, &g.odometer, &hud.home, &hud.pilotDistance, &hud.wind,
                &hud.weather},
               TextAlign::Right);
    } else {
        column(o, face, px, {area.left() + margin, leftTop},
               {&hud.altitudeAgl, &hud.altitudeAmsl, &hud.verticalSpeed}, TextAlign::Left);
        column(o, face, px, {area.right() - margin, middle},
               {&hud.speed, &hud.home, &hud.pilotDistance, &hud.wind, &hud.weather},
               TextAlign::Right);
    }
    if (hud.windArrowRad) {
        const double rows = hud.ground ? 8.0 : 6.0;
        windArrow(o, {area.right() - margin - 14.0 * options.scale, middle + rows * line},
                  12.0 * options.scale, *hud.windArrowRad);
    }

    // Vehicle state (bottom).
    const double bottom = area.bottom() - margin - 3.0 * line;
    column(o, face, px, {area.left() + margin, bottom - options.bottomReservedLeft},
           {&hud.battery, &hud.gps, &hud.lights}, TextAlign::Left);
    column(o, face, px, {area.right() - margin, bottom - options.bottomReservedRight},
           {&hud.armed, &hud.mode, &hud.throttle}, TextAlign::Right);

    // Compass rose (bottom centre, FR-GFX-14b).
    const double radius = compassRadius(options.scale);
    drawCompass(o, face, {area.center().x, area.bottom() - margin - line - 4.0 - radius}, radius,
                px, hud.compass);
}

}  // namespace ds::sim
