// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ds/graphics/overlay.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <glm/geometric.hpp>

namespace ds::graphics {
namespace {

constexpr double kEpsilon = 1e-9;
constexpr double kMiterLimit = 4.0;  // Miter length / half width before bevelling.

double cross(glm::dvec2 a, glm::dvec2 b) noexcept { return a.x * b.y - a.y * b.x; }

// Twice the signed area (positive: clockwise on screen, y down).
double signedArea2(std::span<const glm::dvec2> p) noexcept {
    double sum = 0.0;
    for (std::size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) {
        sum += cross(p[j], p[i]);
    }
    return sum;
}

// Consecutive duplicates removed (and the closing duplicate of a closed polyline).
std::vector<glm::dvec2> distinctPoints(std::span<const glm::dvec2> points, bool closed) {
    std::vector<glm::dvec2> out;
    out.reserve(points.size());
    for (const glm::dvec2& p : points) {
        if (out.empty() || glm::length(p - out.back()) > 1e-6) {
            out.push_back(p);
        }
    }
    if (closed && out.size() > 1 && glm::length(out.front() - out.back()) <= 1e-6) {
        out.pop_back();
    }
    return out;
}

bool pointInTriangle(glm::dvec2 p, glm::dvec2 a, glm::dvec2 b, glm::dvec2 c) noexcept {
    const double d1 = cross(b - a, p - a);
    const double d2 = cross(c - b, p - b);
    const double d3 = cross(a - c, p - c);
    const bool negative = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    const bool positive = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    return !(negative && positive);
}

}  // namespace

Rect Rect::united(const Rect& o) const noexcept {
    const double l = std::min(left(), o.left());
    const double t = std::min(top(), o.top());
    const double r = std::max(right(), o.right());
    const double b = std::max(bottom(), o.bottom());
    return {l, t, r - l, b - t};
}

std::vector<std::uint32_t> triangulatePolygon(std::span<const glm::dvec2> input) {
    const std::vector<glm::dvec2> points = distinctPoints(input, true);
    std::vector<std::uint32_t> out;
    const std::size_t n = points.size();
    if (n < 3) {
        return out;
    }
    const double area = signedArea2(points);
    if (std::abs(area) < kEpsilon) {
        return out;
    }
    // Ear clipping on a clockwise (screen) copy of the index list.
    std::vector<std::uint32_t> ring(n);
    for (std::size_t i = 0; i < n; ++i) {
        ring[i] = static_cast<std::uint32_t>(area > 0.0 ? i : n - 1 - i);
    }
    // Map from the deduplicated points back to the input indices.
    std::vector<std::uint32_t> original;
    original.reserve(n);
    for (std::size_t i = 0, k = 0; i < input.size() && k < n; ++i) {
        if (glm::length(input[i] - points[k]) <= 1e-6) {
            original.push_back(static_cast<std::uint32_t>(i));
            ++k;
        }
    }
    std::size_t guard = 0;
    while (ring.size() > 3 && guard < n * n) {
        ++guard;
        bool clipped = false;
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const std::size_t ip = (i + ring.size() - 1) % ring.size();
            const std::size_t in = (i + 1) % ring.size();
            const glm::dvec2 a = points[ring[ip]];
            const glm::dvec2 b = points[ring[i]];
            const glm::dvec2 c = points[ring[in]];
            if (cross(b - a, c - b) <= kEpsilon) {
                continue;  // Reflex or flat corner: not an ear.
            }
            bool empty = true;
            for (std::size_t k = 0; k < ring.size() && empty; ++k) {
                if (k == ip || k == i || k == in) {
                    continue;
                }
                empty = !pointInTriangle(points[ring[k]], a, b, c);
            }
            if (!empty) {
                continue;
            }
            out.insert(out.end(), {original[ring[ip]], original[ring[i]], original[ring[in]]});
            ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) {
            // Not a simple polygon (self-intersecting): fall back to a fan.
            for (std::size_t i = 1; i + 1 < ring.size(); ++i) {
                out.insert(out.end(),
                           {original[ring[0]], original[ring[i]], original[ring[i + 1]]});
            }
            return out;
        }
    }
    if (ring.size() == 3) {
        out.insert(out.end(), {original[ring[0]], original[ring[1]], original[ring[2]]});
    }
    return out;
}

std::vector<glm::dvec2> ellipsePoints(glm::dvec2 centre, double rx, double ry, double pixelRatio) {
    const double r = std::max(std::abs(rx), std::abs(ry)) * std::max(pixelRatio, 0.1);
    const int n =
        std::clamp(static_cast<int>(std::ceil(2.0 * std::numbers::pi * r / 2.5)), 16, 256);
    std::vector<glm::dvec2> out;
    out.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const double t = 2.0 * std::numbers::pi * i / n;
        out.emplace_back(centre.x + rx * std::sin(t), centre.y - ry * std::cos(t));
    }
    return out;
}

void Overlay::reset(double width, double height, double pixelRatio) {
    width_ = width;
    height_ = height;
    pixelRatio_ = pixelRatio > 0.0 ? pixelRatio : 1.0;
    clip_.reset();
    vertices_.clear();
    commands_.clear();
}

void Overlay::begin(Kind kind) {
    commands_.push_back(Command{.kind = kind,
                                .first = static_cast<std::uint32_t>(vertices_.size()),
                                .count = 0,
                                .clip = clip_});
}

void Overlay::end() {
    Command& c = commands_.back();
    c.count = static_cast<std::uint32_t>(vertices_.size()) - c.first;
    if (c.count == 0) {
        commands_.pop_back();
    }
}

void Overlay::triangle(glm::dvec2 a, glm::dvec2 b, glm::dvec2 c, Rgba8 color) {
    const std::array<std::uint8_t, 4> rgba{color.r, color.g, color.b, color.a};
    vertices_.push_back({glm::vec2(a), glm::vec2(0.0F), rgba});
    vertices_.push_back({glm::vec2(b), glm::vec2(0.0F), rgba});
    vertices_.push_back({glm::vec2(c), glm::vec2(0.0F), rgba});
}

void Overlay::quad(glm::dvec2 a, glm::dvec2 b, glm::dvec2 c, glm::dvec2 d, Rgba8 color) {
    triangle(a, b, c, color);
    triangle(a, c, d, color);
}

void Overlay::fillPolygon(std::span<const glm::dvec2> points, Rgba8 color) {
    if (color.a == 0) {
        return;
    }
    const std::vector<std::uint32_t> indices = triangulatePolygon(points);
    begin(Kind::Solid);
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
        triangle(points[indices[i]], points[indices[i + 1]], points[indices[i + 2]], color);
    }
    end();
}

void Overlay::strokePolyline(std::span<const glm::dvec2> input, bool closed, double width,
                             Rgba8 color, LineJoin join) {
    if (color.a == 0 || width <= 0.0) {
        return;
    }
    const std::vector<glm::dvec2> p = distinctPoints(input, closed);
    const std::size_t n = p.size();
    if (n < 2) {
        return;
    }
    const double hw = 0.5 * width;
    const std::size_t segments = closed ? n : n - 1;
    begin(Kind::Solid);
    // Segments as quads; open ends get square caps.
    for (std::size_t i = 0; i < segments; ++i) {
        glm::dvec2 a = p[i];
        glm::dvec2 b = p[(i + 1) % n];
        const glm::dvec2 dir = glm::normalize(b - a);
        const glm::dvec2 normal(-dir.y, dir.x);
        if (!closed && i == 0) {
            a -= dir * hw;
        }
        if (!closed && i == segments - 1) {
            b += dir * hw;
        }
        quad(a + normal * hw, b + normal * hw, b - normal * hw, a - normal * hw, color);
    }
    // Joints: fill the wedge between two segments (the renderer never blends a command's
    // own triangles twice, so overlaps on the inner side are harmless).
    const std::size_t firstJoint = closed ? 0 : 1;
    const std::size_t lastJoint = closed ? n : n - 1;
    for (std::size_t i = firstJoint; i < lastJoint; ++i) {
        const glm::dvec2 v = p[i];
        const glm::dvec2 d0 = glm::normalize(v - p[(i + n - 1) % n]);
        const glm::dvec2 d1 = glm::normalize(p[(i + 1) % n] - v);
        if (std::abs(cross(d0, d1)) < 1e-9 && glm::dot(d0, d1) > 0.0) {
            continue;  // Straight on.
        }
        const glm::dvec2 n0(-d0.y, d0.x);
        const glm::dvec2 n1(-d1.y, d1.x);
        if (join == LineJoin::Round) {
            const std::vector<glm::dvec2> disc = ellipsePoints(v, hw, hw, pixelRatio_);
            for (std::size_t k = 0; k < disc.size(); ++k) {
                triangle(v, disc[k], disc[(k + 1) % disc.size()], color);
            }
            continue;
        }
        for (const double side : {1.0, -1.0}) {
            const glm::dvec2 a = v + side * n0 * hw;
            const glm::dvec2 b = v + side * n1 * hw;
            if (join == LineJoin::Miter) {
                const glm::dvec2 sum = n0 + n1;
                const double len = glm::length(sum);
                if (len > 1e-9) {
                    const glm::dvec2 m = sum / len;
                    const double miter = hw / std::max(glm::dot(m, n1), 1e-9);
                    if (miter <= kMiterLimit * hw) {
                        const glm::dvec2 tip = v + side * m * miter;
                        triangle(v, a, tip, color);
                        triangle(v, tip, b, color);
                        continue;
                    }
                }
            }
            triangle(v, a, b, color);
        }
    }
    end();
}

void Overlay::strokeLine(glm::dvec2 a, glm::dvec2 b, double width, Rgba8 color) {
    const std::array<glm::dvec2, 2> points{a, b};
    strokePolyline(points, false, width, color);
}

void Overlay::strokeDashedLine(glm::dvec2 a, glm::dvec2 b, double width, Rgba8 color) {
    if (color.a == 0 || width <= 0.0) {
        return;
    }
    const double length = glm::length(b - a);
    if (length < 1e-9) {
        return;
    }
    const glm::dvec2 dir = (b - a) / length;
    const glm::dvec2 normal(-dir.y, dir.x);
    const double hw = 0.5 * width;
    const double dash = 4.0 * width;
    const double gap = 2.0 * width;
    begin(Kind::Solid);
    for (double s = 0.0; s < length; s += dash + gap) {
        // Square caps on each dash, as QPainter draws Qt::DashLine.
        const glm::dvec2 p0 = a + dir * (s - hw);
        const glm::dvec2 p1 = a + dir * (std::min(s + dash, length) + hw);
        quad(p0 + normal * hw, p1 + normal * hw, p1 - normal * hw, p0 - normal * hw, color);
    }
    end();
}

void Overlay::fillRect(const Rect& r, Rgba8 color) {
    if (color.a == 0 || r.width <= 0.0 || r.height <= 0.0) {
        return;
    }
    begin(Kind::Solid);
    quad({r.left(), r.top()}, {r.right(), r.top()}, {r.right(), r.bottom()}, {r.left(), r.bottom()},
         color);
    end();
}

void Overlay::strokeRect(const Rect& r, double width, Rgba8 color) {
    const std::array<glm::dvec2, 4> corners{
        glm::dvec2{r.left(), r.top()}, glm::dvec2{r.right(), r.top()},
        glm::dvec2{r.right(), r.bottom()}, glm::dvec2{r.left(), r.bottom()}};
    strokePolyline(corners, true, width, color, LineJoin::Miter);
}

void Overlay::fillRoundedRect(const Rect& r, double radius, Rgba8 color) {
    radius = std::clamp(radius, 0.0, 0.5 * std::min(r.width, r.height));
    if (radius <= 0.0) {
        fillRect(r, color);
        return;
    }
    constexpr int kSteps = 6;
    std::vector<glm::dvec2> points;
    points.reserve(4 * (kSteps + 1));
    const std::array<glm::dvec2, 4> centres{glm::dvec2{r.right() - radius, r.top() + radius},
                                            glm::dvec2{r.right() - radius, r.bottom() - radius},
                                            glm::dvec2{r.left() + radius, r.bottom() - radius},
                                            glm::dvec2{r.left() + radius, r.top() + radius}};
    for (int corner = 0; corner < 4; ++corner) {
        for (int k = 0; k <= kSteps; ++k) {
            // Clockwise on screen, starting at the top of the top-right corner.
            const double t = (corner * 90.0 + 90.0 * k / kSteps) * std::numbers::pi / 180.0;
            points.emplace_back(centres[static_cast<std::size_t>(corner)].x + radius * std::sin(t),
                                centres[static_cast<std::size_t>(corner)].y - radius * std::cos(t));
        }
    }
    fillPolygon(points, color);
}

void Overlay::fillEllipse(glm::dvec2 centre, double rx, double ry, Rgba8 color) {
    const std::vector<glm::dvec2> points = ellipsePoints(centre, rx, ry, pixelRatio_);
    fillPolygon(points, color);
}

void Overlay::strokeEllipse(glm::dvec2 centre, double rx, double ry, double width, Rgba8 color) {
    const std::vector<glm::dvec2> points = ellipsePoints(centre, rx, ry, pixelRatio_);
    strokePolyline(points, true, width, color, LineJoin::Miter);
}

double Overlay::ascent(double sizePx) const noexcept {
    return atlas_ != nullptr ? atlas_->ascent(sizePx) : 0.0;
}

double Overlay::lineHeight(double sizePx) const noexcept {
    return atlas_ != nullptr ? atlas_->ascent(sizePx) + atlas_->descent(sizePx) : 0.0;
}

double Overlay::textWidth(std::string_view text, double sizePx) const {
    return atlas_ != nullptr ? atlas_->advance(text, sizePx) : 0.0;
}

std::string Overlay::elide(std::string_view text, double sizePx, double maxWidth) const {
    if (atlas_ == nullptr || textWidth(text, sizePx) <= maxWidth) {
        return std::string(text);
    }
    const std::u32string chars = decodeUtf8(text);
    const std::string ellipsis = encodeUtf8(U"…");
    for (std::size_t keep = chars.size(); keep-- > 0;) {
        std::string shown = encodeUtf8(std::u32string_view(chars).substr(0, keep)) + ellipsis;
        if (textWidth(shown, sizePx) <= maxWidth) {
            return shown;
        }
    }
    return ellipsis;
}

double Overlay::alignedX(glm::dvec2 anchor, std::string_view text, double sizePx,
                         TextAlign align) const {
    switch (align) {
        case TextAlign::Left: return anchor.x;
        case TextAlign::Center: return anchor.x - 0.5 * textWidth(text, sizePx);
        case TextAlign::Right: return anchor.x - textWidth(text, sizePx);
    }
    return anchor.x;
}

Rect Overlay::textBounds(glm::dvec2 anchor, std::string_view text, const TextStyle& style,
                         TextAlign align) const {
    if (atlas_ == nullptr) {
        return {anchor.x, anchor.y, 0.0, 0.0};
    }
    const double x = alignedX(anchor, text, style.sizePx, align);
    const double baseline = anchor.y + ascent(style.sizePx);
    const GlyphAtlas::Ink ink = atlas_->ink(text, style.sizePx);
    if (ink.empty) {
        return {x, anchor.y, 0.0, 0.0};
    }
    return {x + ink.left, baseline + ink.top, ink.right - ink.left, ink.bottom - ink.top};
}

void Overlay::glyphQuads(glm::dvec2 origin, std::u32string_view text, double sizePx, Rgba8 color) {
    const double s = sizePx / GlyphAtlas::kBasePx;
    const double baseline = origin.y + atlas_->ascent(sizePx);
    const std::array<std::uint8_t, 4> rgba{color.r, color.g, color.b, color.a};
    double pen = 0.0;
    const GlyphAtlas::Glyph* previous = nullptr;
    for (const char32_t c : text) {
        const GlyphAtlas::Glyph& g = atlas_->glyph(c);
        if (previous != nullptr) {
            pen += atlas_->kerning(*previous, g);
        }
        if (g.width > 0 && g.height > 0) {
            const double left = origin.x + (pen + g.left) * s;
            const double top = baseline - g.top * s;
            const auto x0 = static_cast<float>(left);
            const auto y0 = static_cast<float>(top);
            const auto x1 = static_cast<float>(left + g.width * s);
            const auto y1 = static_cast<float>(top + g.height * s);
            const auto u0 = static_cast<float>(g.x);
            const auto v0 = static_cast<float>(g.y);
            const auto u1 = static_cast<float>(g.x + g.width);
            const auto v1 = static_cast<float>(g.y + g.height);
            const Vertex tl{{x0, y0}, {u0, v0}, rgba};
            const Vertex tr{{x1, y0}, {u1, v0}, rgba};
            const Vertex br{{x1, y1}, {u1, v1}, rgba};
            const Vertex bl{{x0, y1}, {u0, v1}, rgba};
            vertices_.insert(vertices_.end(), {tl, tr, br, tl, br, bl});
        }
        pen += g.advance;
        previous = &g;
    }
}

void Overlay::text(glm::dvec2 anchor, std::string_view text, const TextStyle& style,
                   TextAlign align) {
    if (atlas_ == nullptr || text.empty() || style.sizePx <= 0.0) {
        return;
    }
    const std::u32string chars = decodeUtf8(text);
    const glm::dvec2 origin(alignedX(anchor, text, style.sizePx, align), anchor.y);
    const auto scale =
        static_cast<float>(2.0 * GlyphAtlas::kSpreadPx * style.sizePx / GlyphAtlas::kBasePx);
    if (style.outline.a > 0 && style.outlineWidth > 0.0) {
        begin(Kind::TextHalo);
        glyphQuads(origin, chars, style.sizePx, style.outline);
        commands_.back().distanceScale = scale;
        commands_.back().distanceOffset =
            static_cast<float>(0.5 * (style.outlineWidth + style.thicken));
        end();
    }
    if (style.color.a > 0) {
        begin(Kind::TextFill);
        glyphQuads(origin, chars, style.sizePx, style.color);
        commands_.back().distanceScale = scale;
        commands_.back().distanceOffset = static_cast<float>(0.5 * style.thicken);
        end();
    }
}

}  // namespace ds::graphics
