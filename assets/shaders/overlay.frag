#version 450
// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT
//
// 2D overlay (HUD): flat colour for shapes; for text, coverage from the signed distance field
// of the glyph atlas (GlyphAtlas: 0.5 on the outline, larger inside). Writes premultiplied
// colour; shapes are anti-aliased by the multisampled target, text by the field.

layout(location = 1) uniform vec2 u_atlasSize;  // Atlas width and height, texels.
layout(location = 2) uniform int u_text;        // 0: shape; 1: text (halo or glyphs).
// x: device pixels per field unit; y: distance added to the field (half the halo width).
layout(location = 3) uniform vec2 u_distance;

layout(binding = 7) uniform sampler2D t_glyphs;

layout(location = 0) in vec2 v_uv;
layout(location = 1) in vec4 v_color;
layout(location = 0) out vec4 o_color;

void main() {
    float alpha = v_color.a;
    if (u_text != 0) {
        float field = textureLod(t_glyphs, v_uv / u_atlasSize, 0.0).r;
        float d = (field - 0.5) * u_distance.x + u_distance.y;  // Device pixels, + inside.
        float coverage = clamp(d + 0.5, 0.0, 1.0);
        if (coverage <= 0.0) {
            discard;
        }
        alpha *= coverage;
    }
    o_color = vec4(v_color.rgb * alpha, alpha);
}
