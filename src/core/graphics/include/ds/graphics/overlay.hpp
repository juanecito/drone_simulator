// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "ds/graphics/glyph_atlas.hpp"

#include <glm/vec2.hpp>

/// @file
/// @brief 2D overlay drawn over the 3D view by the renderer (HUD, inset frames, map
/// attribution): filled and stroked shapes and outlined text, recorded as triangles.
/// @ingroup graphics

namespace ds::graphics {

/// @brief 8-bit colour, sRGB-encoded, straight (not premultiplied) alpha.
struct Rgba8 {
    std::uint8_t r = 0;    ///< Red.
    std::uint8_t g = 0;    ///< Green.
    std::uint8_t b = 0;    ///< Blue.
    std::uint8_t a = 255;  ///< Opacity.
    /// @brief The same colour with opacity @p alpha.
    [[nodiscard]] constexpr Rgba8 withAlpha(std::uint8_t alpha) const noexcept {
        return {r, g, b, alpha};
    }
    /// @brief Equality.
    bool operator==(const Rgba8&) const = default;
};

/// @brief Axis-aligned rectangle in overlay units (y down).
struct Rect {
    double x = 0.0;       ///< Left edge.
    double y = 0.0;       ///< Top edge.
    double width = 0.0;   ///< Width.
    double height = 0.0;  ///< Height.

    [[nodiscard]] double left() const noexcept { return x; }             ///< Left edge.
    [[nodiscard]] double top() const noexcept { return y; }              ///< Top edge.
    [[nodiscard]] double right() const noexcept { return x + width; }    ///< Right edge.
    [[nodiscard]] double bottom() const noexcept { return y + height; }  ///< Bottom edge.
    /// @brief Centre point.
    [[nodiscard]] glm::dvec2 center() const noexcept { return {x + 0.5 * width, y + 0.5 * height}; }
    /// @brief True if @p p lies inside (edges included).
    [[nodiscard]] bool contains(glm::dvec2 p) const noexcept {
        return p.x >= x && p.x <= right() && p.y >= y && p.y <= bottom();
    }
    /// @brief The rectangle with each edge moved: left by @p dl, top by @p dt, …
    [[nodiscard]] Rect adjusted(double dl, double dt, double dr, double db) const noexcept {
        return {x + dl, y + dt, width - dl + dr, height - dt + db};
    }
    /// @brief Smallest rectangle containing both.
    [[nodiscard]] Rect united(const Rect& o) const noexcept;
    /// @brief Equality.
    bool operator==(const Rect&) const = default;
};

/// @brief Horizontal anchoring of a text run.
enum class TextAlign {
    Left,    ///< The anchor is the left end.
    Center,  ///< The anchor is the middle.
    Right,   ///< The anchor is the right end.
};

/// @brief How a text run is drawn.
struct TextStyle {
    double sizePx = 13.0;             ///< Font size, overlay units per em.
    Rgba8 color{255, 255, 255, 255};  ///< Fill colour.
    Rgba8 outline{0, 0, 0, 0};        ///< Halo colour (alpha 0: no halo).
    /// Halo width, centred on the glyph outline (as a pen stroking the glyph's path).
    double outlineWidth = 0.0;
    /// Width of an extra stroke in the fill colour that fattens thin glyphs (0: none).
    double thicken = 0.0;
};

/// @brief Line joints of a stroked polyline.
enum class LineJoin {
    Bevel,  ///< Cut corners (QPen's default).
    Miter,  ///< Sharp corners (bevelled past four half-widths).
    Round,  ///< Rounded corners.
};

/// @brief A recorded 2D overlay: the CPU side of the renderer's overlay pass
/// (Renderer::renderOverlay()).
/// @details Coordinates are overlay units with the origin at the top-left corner and y down:
/// logical pixels of the window; pixelRatio() device pixels per unit. Shapes are tessellated
/// at once. Each shape is one Command, which the renderer draws so that its own triangles
/// never blend twice (a translucent stroke has no darker joints); later commands are drawn
/// over earlier ones. Anti-aliasing comes from the renderer's multisampled overlay target;
/// text from the signed-distance-field glyphs of the GlyphAtlas.
class Overlay {
public:
    /// @brief One vertex: position (overlay units), atlas texel, colour.
    struct Vertex {
        glm::vec2 position{0.0F};             ///< Overlay units.
        glm::vec2 uv{0.0F};                   ///< Atlas texel (text only).
        std::array<std::uint8_t, 4> color{};  ///< sRGB, straight alpha.
    };
    static_assert(sizeof(Vertex) == 20);

    /// @brief What a command draws.
    enum class Kind : std::uint8_t {
        Solid,     ///< Flat-coloured triangles.
        TextHalo,  ///< Glyph quads: the halo (outline) around the glyphs.
        TextFill,  ///< Glyph quads: the glyphs.
    };

    /// @brief A range of triangles drawn together.
    struct Command {
        Kind kind = Kind::Solid;   ///< Kind.
        std::uint32_t first = 0;   ///< First vertex.
        std::uint32_t count = 0;   ///< Vertex count (a multiple of 3).
        std::optional<Rect> clip;  ///< Scissor rectangle, overlay units.
        /// Text: overlay units per unit of the stored field (distance = (texel − 0.5) · this).
        float distanceScale = 0.0F;
        /// Text: distance added to the field (half the halo or thickening width), overlay units.
        float distanceOffset = 0.0F;
    };

    /// @brief An overlay drawing text with @p atlas (text is skipped without one).
    explicit Overlay(GlyphAtlas* atlas = nullptr) noexcept : atlas_(atlas) {}

    /// @brief Empties the overlay and sets the area: @p width × @p height overlay units,
    /// @p pixelRatio device pixels per unit.
    void reset(double width, double height, double pixelRatio);
    /// @brief Width, overlay units.
    [[nodiscard]] double width() const noexcept { return width_; }
    /// @brief Height, overlay units.
    [[nodiscard]] double height() const noexcept { return height_; }
    /// @brief Device pixels per overlay unit.
    [[nodiscard]] double pixelRatio() const noexcept { return pixelRatio_; }
    /// @brief The glyph atlas (may be null).
    [[nodiscard]] GlyphAtlas* atlas() const noexcept { return atlas_; }
    /// @brief Changes the glyph atlas.
    void setAtlas(GlyphAtlas* atlas) noexcept { atlas_ = atlas; }

    /// @brief Clips the following commands to @p clip (none: the whole area).
    void setClip(std::optional<Rect> clip) noexcept { clip_ = clip; }

    // --- Shapes ------------------------------------------------------------------------------

    /// @brief Fills a simple polygon (convex or not, either winding).
    void fillPolygon(std::span<const glm::dvec2> points, Rgba8 color);
    /// @brief Strokes a polyline of @p width centred on the points; @p closed joins the last
    /// point to the first. Open ends have square caps (half the width past the end points).
    void strokePolyline(std::span<const glm::dvec2> points, bool closed, double width, Rgba8 color,
                        LineJoin join = LineJoin::Bevel);
    /// @brief Strokes a straight line with square caps.
    void strokeLine(glm::dvec2 a, glm::dvec2 b, double width, Rgba8 color);
    /// @brief Strokes a dashed line (dashes 4 widths long, gaps 2 widths: Qt::DashLine).
    void strokeDashedLine(glm::dvec2 a, glm::dvec2 b, double width, Rgba8 color);
    /// @brief Fills a rectangle.
    void fillRect(const Rect& rect, Rgba8 color);
    /// @brief Strokes a rectangle's outline, centred on its edges.
    void strokeRect(const Rect& rect, double width, Rgba8 color);
    /// @brief Fills a rectangle with rounded corners.
    void fillRoundedRect(const Rect& rect, double radius, Rgba8 color);
    /// @brief Fills an ellipse.
    void fillEllipse(glm::dvec2 centre, double rx, double ry, Rgba8 color);
    /// @brief Strokes an ellipse's outline.
    void strokeEllipse(glm::dvec2 centre, double rx, double ry, double width, Rgba8 color);

    // --- Text --------------------------------------------------------------------------------

    /// @brief Height above the baseline of text of @p sizePx (0 without an atlas).
    [[nodiscard]] double ascent(double sizePx) const noexcept;
    /// @brief Line height (ascent + descent) of text of @p sizePx.
    [[nodiscard]] double lineHeight(double sizePx) const noexcept;
    /// @brief Width of @p text at @p sizePx.
    [[nodiscard]] double textWidth(std::string_view text, double sizePx) const;
    /// @brief @p text shortened with "…" at the end to fit in @p maxWidth.
    [[nodiscard]] std::string elide(std::string_view text, double sizePx, double maxWidth) const;
    /// @brief Bounds of the glyphs of @p text drawn by text() with the same arguments
    /// (halo excluded); an empty rectangle at the anchor if nothing is visible.
    [[nodiscard]] Rect textBounds(glm::dvec2 anchor, std::string_view text, const TextStyle& style,
                                  TextAlign align) const;
    /// @brief Draws @p text with the top of its line at @p anchor.y, anchored horizontally by
    /// @p align at @p anchor.x: first the halo, then the glyphs.
    void text(glm::dvec2 anchor, std::string_view text, const TextStyle& style, TextAlign align);

    // --- Output ------------------------------------------------------------------------------

    /// @brief Vertices of all commands.
    [[nodiscard]] const std::vector<Vertex>& vertices() const noexcept { return vertices_; }
    /// @brief Commands in drawing order.
    [[nodiscard]] const std::vector<Command>& commands() const noexcept { return commands_; }
    /// @brief True if nothing is drawn.
    [[nodiscard]] bool empty() const noexcept { return commands_.empty(); }

private:
    void begin(Kind kind);
    void end();
    void triangle(glm::dvec2 a, glm::dvec2 b, glm::dvec2 c, Rgba8 color);
    void quad(glm::dvec2 a, glm::dvec2 b, glm::dvec2 c, glm::dvec2 d, Rgba8 color);
    void glyphQuads(glm::dvec2 anchor, std::u32string_view text, double sizePx, Rgba8 color);
    [[nodiscard]] double alignedX(glm::dvec2 anchor, std::string_view text, double sizePx,
                                  TextAlign align) const;

    GlyphAtlas* atlas_ = nullptr;
    double width_ = 0.0;
    double height_ = 0.0;
    double pixelRatio_ = 1.0;
    std::optional<Rect> clip_;
    std::vector<Vertex> vertices_;
    std::vector<Command> commands_;
};

/// @brief Triangulates a simple polygon by ear clipping: indices into @p points, three per
/// triangle (empty for fewer than three points or a degenerate polygon).
[[nodiscard]] std::vector<std::uint32_t> triangulatePolygon(std::span<const glm::dvec2> points);

/// @brief Points of an ellipse outline, clockwise on screen from the top, enough for a
/// smooth curve at @p pixelRatio device pixels per unit.
[[nodiscard]] std::vector<glm::dvec2> ellipsePoints(glm::dvec2 centre, double rx, double ry,
                                                    double pixelRatio = 1.0);

}  // namespace ds::graphics
