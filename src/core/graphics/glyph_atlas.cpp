// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/graphics/glyph_atlas.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_MODULE_H

#include <algorithm>
#include <cstring>
#include <format>
#include <unordered_map>
#include <vector>

#include "ds/common/log.hpp"

#if FREETYPE_MAJOR < 2 || (FREETYPE_MAJOR == 2 && FREETYPE_MINOR < 11)
#error "FreeType 2.11 or newer is needed (FT_RENDER_MODE_SDF)"
#endif

namespace ds::graphics {

std::u32string decodeUtf8(std::string_view text) {
    std::u32string out;
    out.reserve(text.size());
    std::size_t i = 0;
    const auto byte = [&text](std::size_t k) { return static_cast<unsigned char>(text[k]); };
    while (i < text.size()) {
        const unsigned char b = byte(i);
        int extra = 0;
        char32_t c = 0;
        if (b < 0x80) {
            c = b;
        } else if ((b & 0xE0) == 0xC0) {
            c = b & 0x1F;
            extra = 1;
        } else if ((b & 0xF0) == 0xE0) {
            c = b & 0x0F;
            extra = 2;
        } else if ((b & 0xF8) == 0xF0) {
            c = b & 0x07;
            extra = 3;
        } else {
            out.push_back(U'�');
            ++i;
            continue;
        }
        if (i + static_cast<std::size_t>(extra) >= text.size()) {  // Truncated sequence.
            out.push_back(U'�');
            break;
        }
        bool ok = true;
        for (int k = 1; k <= extra; ++k) {
            const unsigned char n = byte(i + static_cast<std::size_t>(k));
            if ((n & 0xC0) != 0x80) {
                ok = false;
                break;
            }
            c = (c << 6U) | (n & 0x3FU);
        }
        if (!ok) {
            out.push_back(U'�');
            ++i;
            continue;
        }
        out.push_back(c);
        i += static_cast<std::size_t>(extra) + 1;
    }
    return out;
}

std::string encodeUtf8(std::u32string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char32_t c : text) {
        if (c < 0x80) {
            out.push_back(static_cast<char>(c));
        } else if (c < 0x800) {
            out.push_back(static_cast<char>(0xC0 | (c >> 6U)));
            out.push_back(static_cast<char>(0x80 | (c & 0x3FU)));
        } else if (c < 0x10000) {
            out.push_back(static_cast<char>(0xE0 | (c >> 12U)));
            out.push_back(static_cast<char>(0x80 | ((c >> 6U) & 0x3FU)));
            out.push_back(static_cast<char>(0x80 | (c & 0x3FU)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (c >> 18U)));
            out.push_back(static_cast<char>(0x80 | ((c >> 12U) & 0x3FU)));
            out.push_back(static_cast<char>(0x80 | ((c >> 6U) & 0x3FU)));
            out.push_back(static_cast<char>(0x80 | (c & 0x3FU)));
        }
    }
    return out;
}

namespace {

constexpr int kInitialSize = 512;
constexpr int kMaxSize = 4096;
constexpr int kPadding = 1;  // Empty texels between glyphs (linear filtering).

}  // namespace

struct GlyphAtlas::Impl {
    FT_Library library = nullptr;
    std::vector<FT_Face> faces;
    std::vector<std::filesystem::path> files;
    std::unordered_map<char32_t, Glyph> glyphs;
    std::vector<std::uint8_t> pixels;
    int size = 0;
    // Shelf packer: rows of glyphs, filled left to right.
    int shelfX = 0;
    int shelfY = 0;
    int shelfHeight = 0;
    double ascent = 0.0;   // Base pixels.
    double descent = 0.0;  // Base pixels, positive.

    ~Impl() {
        for (FT_Face face : faces) {
            FT_Done_Face(face);
        }
        if (library != nullptr) {
            FT_Done_FreeType(library);
        }
    }

    // Free space for a w × h bitmap; grows the atlas (keeping every texel in place) if needed.
    bool place(int w, int h, int& x, int& y) {
        for (;;) {
            if (shelfX + w + kPadding > size) {
                shelfY += shelfHeight + kPadding;
                shelfX = 0;
                shelfHeight = 0;
            }
            if (shelfY + h + kPadding <= size && w + kPadding <= size) {
                x = shelfX + kPadding;
                y = shelfY + kPadding;
                shelfX += w + kPadding;
                shelfHeight = std::max(shelfHeight, h);
                return true;
            }
            if (size >= kMaxSize) {
                return false;
            }
            grow();
        }
    }

    void grow() {
        const int bigger = size * 2;
        std::vector<std::uint8_t> next(
            static_cast<std::size_t>(bigger) * static_cast<std::size_t>(bigger), 0);
        for (int row = 0; row < size; ++row) {
            std::memcpy(
                next.data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(bigger),
                pixels.data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(size),
                static_cast<std::size_t>(size));
        }
        pixels = std::move(next);
        size = bigger;
        log::debug("Glyph atlas grown to {}×{}", size, size);
    }
};

GlyphAtlas::GlyphAtlas(std::unique_ptr<Impl> impl) : impl_(std::move(impl)), size_(impl_->size) {}

GlyphAtlas::~GlyphAtlas() = default;

common::Result<std::unique_ptr<GlyphAtlas>> GlyphAtlas::create(
    std::span<const std::filesystem::path> fonts) {
    if (fonts.empty()) {
        return common::makeError("No font file was given for the HUD.");
    }
    auto impl = std::make_unique<Impl>();
    if (FT_Init_FreeType(&impl->library) != 0) {
        return common::makeError("FreeType could not be initialised.");
    }
    FT_Int spread = kSpreadPx;
    FT_Property_Set(impl->library, "sdf", "spread", &spread);
    FT_Property_Set(impl->library, "bsdf", "spread", &spread);
    for (std::size_t i = 0; i < fonts.size(); ++i) {
        FT_Face face = nullptr;
        const std::string path = fonts[i].string();
        if (FT_New_Face(impl->library, path.c_str(), 0, &face) != 0 ||
            FT_Set_Pixel_Sizes(face, 0, kBasePx) != 0) {
            if (face != nullptr) {
                FT_Done_Face(face);
            }
            if (i == 0) {
                return common::makeError(std::format("Font '{}' could not be read.", path));
            }
            log::warn("Fallback font '{}' could not be read; skipped", path);
            continue;
        }
        impl->faces.push_back(face);
        impl->files.push_back(fonts[i]);
    }
    const FT_Size_Metrics& m = impl->faces.front()->size->metrics;
    impl->ascent = static_cast<double>(m.ascender) / 64.0;
    impl->descent = -static_cast<double>(m.descender) / 64.0;
    impl->size = kInitialSize;
    impl->pixels.assign(static_cast<std::size_t>(kInitialSize) * kInitialSize, 0);
    return std::unique_ptr<GlyphAtlas>(new GlyphAtlas(std::move(impl)));
}

const GlyphAtlas::Glyph& GlyphAtlas::glyph(char32_t c) {
    Impl& d = *impl_;
    if (const auto it = d.glyphs.find(c); it != d.glyphs.end()) {
        return it->second;
    }
    // The first font that has the character; else the primary font's missing-glyph box.
    int faceIndex = 0;
    FT_UInt index = 0;
    for (std::size_t i = 0; i < d.faces.size(); ++i) {
        index = FT_Get_Char_Index(d.faces[i], static_cast<FT_ULong>(c));
        if (index != 0) {
            faceIndex = static_cast<int>(i);
            break;
        }
    }
    FT_Face face = d.faces[static_cast<std::size_t>(faceIndex)];
    Glyph g;
    g.face = faceIndex;
    g.index = index;
    if (FT_Load_Glyph(face, index, FT_LOAD_DEFAULT | FT_LOAD_NO_HINTING) == 0) {
        g.advance = static_cast<double>(face->glyph->advance.x) / 64.0;
        const bool blank =
            face->glyph->format == FT_GLYPH_FORMAT_OUTLINE && face->glyph->outline.n_contours == 0;
        if (!blank && FT_Render_Glyph(face->glyph, FT_RENDER_MODE_SDF) == 0) {
            const FT_Bitmap& bitmap = face->glyph->bitmap;
            const int w = static_cast<int>(bitmap.width);
            const int h = static_cast<int>(bitmap.rows);
            int x = 0;
            int y = 0;
            if (w > 0 && h > 0 && d.place(w, h, x, y)) {
                for (int row = 0; row < h; ++row) {
                    std::memcpy(
                        d.pixels.data() +
                            static_cast<std::size_t>(y + row) * static_cast<std::size_t>(d.size) +
                            static_cast<std::size_t>(x),
                        bitmap.buffer + static_cast<std::ptrdiff_t>(row) * bitmap.pitch,
                        static_cast<std::size_t>(w));
                }
                g.x = x;
                g.y = y;
                g.width = w;
                g.height = h;
                g.left = face->glyph->bitmap_left;
                g.top = face->glyph->bitmap_top;
                size_ = d.size;
                ++version_;
            } else if (w > 0 && h > 0) {
                log::warn("Glyph atlas full: U+{:04X} not drawn", static_cast<std::uint32_t>(c));
            }
        }
    }
    return d.glyphs.emplace(c, g).first->second;
}

double GlyphAtlas::kerning(const Glyph& left, const Glyph& right) const {
    if (left.face != right.face || left.index == 0 || right.index == 0) {
        return 0.0;
    }
    FT_Face face = impl_->faces[static_cast<std::size_t>(left.face)];
    if (!FT_HAS_KERNING(face)) {
        return 0.0;
    }
    FT_Vector delta{};
    if (FT_Get_Kerning(face, left.index, right.index, FT_KERNING_UNFITTED, &delta) != 0) {
        return 0.0;
    }
    return static_cast<double>(delta.x) / 64.0;
}

double GlyphAtlas::ascent(double px) const noexcept { return impl_->ascent * px / kBasePx; }

double GlyphAtlas::descent(double px) const noexcept { return impl_->descent * px / kBasePx; }

double GlyphAtlas::advance(std::string_view utf8, double px) {
    double pen = 0.0;
    const Glyph* previous = nullptr;
    for (const char32_t c : decodeUtf8(utf8)) {
        const Glyph& g = glyph(c);
        if (previous != nullptr) {
            pen += kerning(*previous, g);
        }
        pen += g.advance;
        previous = &g;
    }
    return pen * px / kBasePx;
}

GlyphAtlas::Ink GlyphAtlas::ink(std::string_view utf8, double px) {
    Ink ink;
    double pen = 0.0;
    const Glyph* previous = nullptr;
    const double s = px / kBasePx;
    for (const char32_t c : decodeUtf8(utf8)) {
        const Glyph& g = glyph(c);
        if (previous != nullptr) {
            pen += kerning(*previous, g);
        }
        if (g.width > 2 * kSpreadPx && g.height > 2 * kSpreadPx) {
            const double l = (pen + g.left + kSpreadPx) * s;
            const double r = (pen + g.left + static_cast<double>(g.width - kSpreadPx)) * s;
            const double t = (-g.top + kSpreadPx) * s;
            const double b = (-g.top + static_cast<double>(g.height - kSpreadPx)) * s;
            if (ink.empty) {
                ink = {.left = l, .top = t, .right = r, .bottom = b, .empty = false};
            } else {
                ink.left = std::min(ink.left, l);
                ink.top = std::min(ink.top, t);
                ink.right = std::max(ink.right, r);
                ink.bottom = std::max(ink.bottom, b);
            }
        }
        pen += g.advance;
        previous = &g;
    }
    return ink;
}

const std::uint8_t* GlyphAtlas::pixels() const noexcept { return impl_->pixels.data(); }

std::span<const std::filesystem::path> GlyphAtlas::files() const noexcept { return impl_->files; }

}  // namespace ds::graphics
