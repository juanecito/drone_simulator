// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "ds/common/error.hpp"
#include "ds/graphics/camera.hpp"
#include "ds/graphics/glyph_atlas.hpp"
#include "ds/graphics/overlay.hpp"
#include "ds/sim/hud.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

/// @file
/// @brief Layout of the HUD (FR-GFX-14, FR-GFX-14a/b, FR-GFX-20) as a 2D graphics::Overlay that
/// the renderer draws in the 3D view's OpenGL context: OSD columns, position and mission
/// panels, compass rose, artificial horizon, guidance markers, chase inset frames and the map
/// data attribution. No Qt.
/// @ingroup sim

namespace ds::sim {

/// @brief How text is drawn with the loaded HUD font.
struct HudTypeface {
    bool segments = false;    ///< DSEG: text goes through segmentText().
    double sizeFactor = 1.0;  ///< Font size relative to the requested one.
    double lineFactor = 1.1;  ///< Line distance in font heights.
    double outline = 3.0;     ///< Width of the dark outline (halo), overlay units.
    double thicken = 0.0;     ///< Width of a stroke in the text colour that fattens thin glyphs.
};

/// @brief The HUD font: its glyph atlas and how to draw with it.
struct HudFonts {
    std::unique_ptr<graphics::GlyphAtlas> atlas;  ///< Glyphs (primary font, then fallbacks).
    HudTypeface face;                             ///< Drawing parameters of the primary font.
};

/// @brief System fonts used for characters the HUD font lacks (for example ✗), in order:
/// those of a fixed list of common locations that exist.
[[nodiscard]] std::vector<std::filesystem::path> systemFallbackFonts();

/// @brief Loads the HUD font from @p fontsDirectory: B612 (cockpit display font), else DSEG14
/// Classic, else a system monospace font; @p fallbacks are added for missing characters.
/// @return An error if no font at all can be read.
[[nodiscard]] common::Result<HudFonts> loadHudFonts(
    const std::filesystem::path& fontsDirectory, std::span<const std::filesystem::path> fallbacks);

/// @brief Text as a 14-segment display shows it (DSEG face only; otherwise unchanged): each
/// blank doubled, dashes and bullets as "-" and ">". Apply once.
[[nodiscard]] std::string segmentText(const HudTypeface& face, std::string_view text);

/// @brief Options of drawHud().
struct HudOverlayOptions {
    bool horizon = false;  ///< Artificial horizon and pitch ladder (FPV view).
    bool blinkOn = true;   ///< Phase of flashing warnings.
    double scale = 1.0;    ///< Size scale (overlay units per design pixel at 720 lines).
    /// Overlay units per typographic point (the screen's logical DPI / 72).
    double pixelsPerPoint = 96.0 / 72.0;
    /// Camera of the frame, to place the guidance markers (none drawn if null).
    const graphics::Camera* camera = nullptr;
    /// Height kept free in the bottom-left corner (the chase top view): the left vehicle-state
    /// column is drawn above it.
    double bottomReservedLeft = 0.0;
    /// Height kept free in the bottom-right corner (the chase behind view).
    double bottomReservedRight = 0.0;
};

/// @brief Size of the HUD font for @p pointSize points, overlay units per em.
[[nodiscard]] double hudFontPx(const HudTypeface& face, double pointSize,
                               double pixelsPerPoint) noexcept;

/// @brief Line distance of HUD text of @p fontPx in @p overlay.
[[nodiscard]] double hudLineHeight(const graphics::Overlay& overlay, const HudTypeface& face,
                                   double fontPx) noexcept;

/// @brief Draws @p hud into @p area: green text with a dark outline, amber cautions, red
/// warnings, panels on translucent plates.
void drawHud(graphics::Overlay& overlay, const HudTypeface& face, const graphics::Rect& area,
             const HudModel& hud, const HudOverlayOptions& options);

/// @brief Compass rose (FR-GFX-14b) of @p radius at @p centre with labels of @p fontPx: true
/// north ticks and letters, magnetic north marker, the vehicle's heading arrow, the
/// declination under it, and the camera's view direction if given (free camera).
void drawCompass(graphics::Overlay& overlay, const HudTypeface& face, glm::dvec2 centre,
                 double radius, double fontPx, const HudCompass& compass,
                 std::optional<double> viewHeadingDeg = std::nullopt);

/// @brief Frame and label of a picture-in-picture inset (chase top and behind views).
void drawInsetFrame(graphics::Overlay& overlay, const HudTypeface& face, const graphics::Rect& area,
                    std::string_view label, double scale, double pixelsPerPoint);

/// @brief Vehicle marker of the chase top view: an outlined arrow at @p at pointing to
/// @p headingDeg (clockwise from the top of the screen).
void drawMapMarker(graphics::Overlay& overlay, glm::dvec2 at, double headingDeg, double scale);

/// @brief Map data attribution (FR-TER-O13, FR-TER-F10) on a dark box in the bottom-right
/// corner, shortened to 60 % of the width.
void drawAttribution(graphics::Overlay& overlay, std::string_view text, double scale,
                     double pixelsPerPoint);

/// @brief Where @p world appears in @p area seen from @p camera, or nothing behind it.
[[nodiscard]] std::optional<glm::dvec2> projectToScreen(const graphics::Camera& camera,
                                                        const graphics::Rect& area,
                                                        const glm::dvec3& world);

/// @brief Radius of the compass rose at @p scale.
[[nodiscard]] constexpr double compassRadius(double scale) noexcept { return 52.0 * scale; }

}  // namespace ds::sim
