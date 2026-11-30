#version 450
// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT
//
// The resolved 2D overlay (premultiplied alpha) over the frame; blended with ONE,
// ONE_MINUS_SRC_ALPHA. The overlay target has the size of the frame target.

layout(binding = 8) uniform sampler2D t_overlay;

layout(location = 0) in vec2 v_ndc;
layout(location = 0) out vec4 o_color;

void main() {
    o_color = texelFetch(t_overlay, ivec2(gl_FragCoord.xy), 0);
}
