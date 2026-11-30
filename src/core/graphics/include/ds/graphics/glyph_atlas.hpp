// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>

#include "ds/common/error.hpp"

/// @file
/// @brief Signed-distance-field glyphs of a font and its fallbacks, packed in one 8-bit atlas
/// for the 2D overlay (HUD) drawn by the renderer. Fonts are read with FreeType; no Qt.
/// @ingroup graphics

namespace ds::graphics {

/// @brief Decodes UTF-8; invalid sequences become U+FFFD.
[[nodiscard]] std::u32string decodeUtf8(std::string_view text);
/// @brief Encodes code points as UTF-8.
[[nodiscard]] std::string encodeUtf8(std::u32string_view text);

/// @brief Glyphs of one or more font files, rasterised on first use as signed distance fields
/// into a single-channel atlas (CPU side; the renderer mirrors it in a texture).
/// @details The first font is the primary one: its metrics (ascent, descent) are the text's
/// metrics. A character it lacks is taken from the first fallback font that has it; a
/// character no font has is drawn as the primary font's missing-glyph box.
///
/// Glyphs are rendered once at kBasePx pixels per em and scaled to any size: an atlas texel
/// holds the distance to the glyph outline, 0.5 on the outline, larger inside, mapped linearly
/// from −kSpreadPx … +kSpreadPx base pixels to 0 … 1.
///
/// Not thread-safe: use it from one thread (the GUI thread).
class GlyphAtlas {
public:
    /// @brief Pixels per em of the stored glyphs.
    static constexpr int kBasePx = 48;
    /// @brief Distance range of the field on each side of the outline, base pixels.
    static constexpr int kSpreadPx = 10;

    /// @brief A glyph in the atlas.
    struct Glyph {
        double advance = 0.0;     ///< Pen advance, base pixels.
        int x = 0;                ///< Atlas column of the bitmap's left edge.
        int y = 0;                ///< Atlas row of the bitmap's top edge.
        int width = 0;            ///< Bitmap width, texels (0 for a blank such as a space).
        int height = 0;           ///< Bitmap height, texels.
        double left = 0.0;        ///< Bitmap left edge from the pen, base pixels (right +).
        double top = 0.0;         ///< Bitmap top edge above the baseline, base pixels (up +).
        int face = 0;             ///< Font it came from (0 = primary).
        std::uint32_t index = 0;  ///< Glyph index in that font (kerning).
    };

    /// @brief Ink extent of a text run, relative to the pen at the start of its baseline
    /// (x right, y down), in the requested pixel size.
    struct Ink {
        double left = 0.0;    ///< Leftmost ink.
        double top = 0.0;     ///< Highest ink (negative: above the baseline).
        double right = 0.0;   ///< Rightmost ink.
        double bottom = 0.0;  ///< Lowest ink.
        bool empty = true;    ///< No visible glyph.
    };

    /// @brief Opens @p fonts (primary first, then fallbacks). Fallbacks that cannot be read
    /// are skipped with a warning.
    /// @return An error if no font, or the primary font, cannot be opened.
    [[nodiscard]] static common::Result<std::unique_ptr<GlyphAtlas>> create(
        std::span<const std::filesystem::path> fonts);

    ~GlyphAtlas();
    GlyphAtlas(const GlyphAtlas&) = delete;
    GlyphAtlas& operator=(const GlyphAtlas&) = delete;
    GlyphAtlas(GlyphAtlas&&) = delete;
    GlyphAtlas& operator=(GlyphAtlas&&) = delete;

    /// @brief The glyph of @p c, rasterised into the atlas on first use.
    const Glyph& glyph(char32_t c);
    /// @brief Kerning between two glyphs of the same font, base pixels (0 across fonts).
    [[nodiscard]] double kerning(const Glyph& left, const Glyph& right) const;

    /// @brief Height of the primary font above the baseline at @p px pixels per em.
    [[nodiscard]] double ascent(double px) const noexcept;
    /// @brief Depth of the primary font below the baseline at @p px (positive).
    [[nodiscard]] double descent(double px) const noexcept;
    /// @brief Width of @p utf8 at @p px pixels per em (advances and kerning).
    [[nodiscard]] double advance(std::string_view utf8, double px);
    /// @brief Ink extent of @p utf8 at @p px pixels per em (field padding excluded).
    [[nodiscard]] Ink ink(std::string_view utf8, double px);

    /// @brief Atlas side, texels (square; grows when full).
    [[nodiscard]] int size() const noexcept { return size_; }
    /// @brief Atlas texels, size() × size(), row-major from the top-left corner.
    [[nodiscard]] const std::uint8_t* pixels() const noexcept;
    /// @brief Changes whenever texels or the size change (the renderer re-uploads then).
    [[nodiscard]] std::uint64_t version() const noexcept { return version_; }
    /// @brief Font files in use (primary first).
    [[nodiscard]] std::span<const std::filesystem::path> files() const noexcept;

private:
    struct Impl;
    explicit GlyphAtlas(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> impl_;
    int size_ = 0;
    std::uint64_t version_ = 1;
};

}  // namespace ds::graphics
