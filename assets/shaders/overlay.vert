#version 450
// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT
//
// 2D overlay (HUD): Overlay::Vertex in overlay units, origin top left, y down.

layout(location = 0) in vec2 a_position;  // Overlay units.
layout(location = 1) in vec2 a_uv;        // Glyph atlas texel (text).
layout(location = 2) in vec4 a_color;     // sRGB, straight alpha.

layout(location = 0) uniform vec2 u_size;  // Overlay width and height, overlay units.

layout(location = 0) out vec2 v_uv;
layout(location = 1) out vec4 v_color;

void main() {
    v_uv = a_uv;
    v_color = a_color;
    vec2 ndc = a_position / u_size * 2.0 - 1.0;
    gl_Position = vec4(ndc.x, -ndc.y, 0.0, 1.0);
}
