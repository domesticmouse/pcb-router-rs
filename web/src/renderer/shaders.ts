export const POLY_VERTEX_SHADER = `#version 300 es
precision highp float;

layout(location = 0) in vec2 a_pos_mm;

uniform vec2 u_pan_mm;
uniform float u_zoom_px_per_mm;
uniform vec2 u_viewport_px;

void main() {
  float lx = (a_pos_mm.x - u_pan_mm.x) * u_zoom_px_per_mm;
  float ly = (u_pan_mm.y - a_pos_mm.y) * u_zoom_px_per_mm;
  vec2 ndc = vec2(
    (lx / u_viewport_px.x) * 2.0 - 1.0,
    1.0 - (ly / u_viewport_px.y) * 2.0
  );
  gl_Position = vec4(ndc, 0.0, 1.0);
}
`;

export const POLY_FRAGMENT_SHADER = `#version 300 es
precision highp float;

uniform vec4 u_color;
out vec4 fragColor;

void main() {
  fragColor = vec4(u_color.rgb * u_color.a, u_color.a);
}
`;

export const SDF_VERTEX_SHADER = `#version 300 es
precision highp float;

layout(location = 0) in vec2 a_quad;
layout(location = 1) in vec4 a_inst0;
layout(location = 2) in vec4 a_inst1;

uniform vec2 u_pan_mm;
uniform float u_zoom_px_per_mm;
uniform vec2 u_viewport_px;
uniform float u_min_width_px;
uniform float u_px_mm;

out vec2 v_local;
flat out vec4 v_params;
flat out int v_tag;

void main() {
  int tag = int(a_inst1.z + 0.5);
  v_tag = tag;

  float min_half_mm = 0.5 * u_min_width_px / u_zoom_px_per_mm;
  float aa_pad = 1.5 * u_px_mm;
  vec2 world_mm;

  if (tag == 0) {
    // CAPSULE: [x0, y0, x1, y1, halfW, 0, 0, 0]
    vec2 p0 = a_inst0.xy;
    vec2 p1 = a_inst0.zw;
    float half_w = max(a_inst1.x, min_half_mm);
    vec2 d = p1 - p0;
    float seg_len = length(d);
    vec2 dir = seg_len > 1e-6 ? (d / seg_len) : vec2(1.0, 0.0);
    vec2 perp = vec2(-dir.y, dir.x);
    vec2 center = 0.5 * (p0 + p1);
    float half_len = 0.5 * seg_len;
    float ex = half_len + half_w + aa_pad;
    float ey = half_w + aa_pad;
    vec2 local = vec2(a_quad.x * ex, a_quad.y * ey);
    world_mm = center + dir * local.x + perp * local.y;
    v_local = local;
    v_params = vec4(half_len, half_w, 0.0, 0.0);
  } else if (tag == 1) {
    // CIRCLE: [cx, cy, radius, 0, 0, 0, 1, 0]
    vec2 center = a_inst0.xy;
    if (u_min_width_px <= 0.0 && a_inst0.z * u_zoom_px_per_mm < 0.5) {
      v_local = vec2(0.0);
      v_params = vec4(0.0);
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      return;
    }
    float r = max(a_inst0.z, min_half_mm);
    float ext = r + aa_pad;
    vec2 local = a_quad * ext;
    world_mm = center + local;
    v_local = local;
    v_params = vec4(r, 0.0, 0.0, 0.0);
  } else {
    // ROUNDRECT: [cx, cy, halfW, halfH, cornerR, cosT, 2, sinT]
    vec2 center = a_inst0.xy;
    if (u_min_width_px <= 0.0 && min(a_inst0.z, a_inst0.w) * u_zoom_px_per_mm < 0.5) {
      v_local = vec2(0.0);
      v_params = vec4(0.0);
      gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
      return;
    }
    float half_w = max(a_inst0.z, min_half_mm);
    float half_h = max(a_inst0.w, min_half_mm);
    float corner_r = clamp(a_inst1.x, 0.0, min(half_w, half_h));
    float cos_t = a_inst1.y;
    float sin_t = a_inst1.w;
    vec2 local = a_quad * vec2(half_w + aa_pad, half_h + aa_pad);
    vec2 rotated = vec2(
      local.x * cos_t - local.y * sin_t,
      local.x * sin_t + local.y * cos_t
    );
    world_mm = center + rotated;
    v_local = local;
    v_params = vec4(half_w, half_h, corner_r, 0.0);
  }

  float lx = (world_mm.x - u_pan_mm.x) * u_zoom_px_per_mm;
  float ly = (u_pan_mm.y - world_mm.y) * u_zoom_px_per_mm;
  vec2 ndc = vec2(
    (lx / u_viewport_px.x) * 2.0 - 1.0,
    1.0 - (ly / u_viewport_px.y) * 2.0
  );
  gl_Position = vec4(ndc, 0.0, 1.0);
}
`;

export const SDF_FRAGMENT_SHADER = `#version 300 es
precision highp float;

in vec2 v_local;
flat in vec4 v_params;
flat in int v_tag;

uniform vec4 u_color;
uniform float u_px_mm;

out vec4 fragColor;

void main() {
  float dist;
  if (v_tag == 0) {
    vec2 q = vec2(max(abs(v_local.x) - v_params.x, 0.0), v_local.y);
    dist = length(q) - v_params.y;
  } else if (v_tag == 1) {
    dist = length(v_local) - v_params.x;
  } else {
    vec2 q = abs(v_local) - (v_params.xy - v_params.z);
    dist = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - v_params.z;
  }

  float coverage = 1.0 - smoothstep(-0.5 * u_px_mm, 0.5 * u_px_mm, dist);
  if (coverage <= 0.001) {
    discard;
  }
  float a = u_color.a * coverage;
  fragColor = vec4(u_color.rgb * a, a);
}
`;

export const BLIT_VERTEX_SHADER = `#version 300 es
precision highp float;

out vec2 v_uv;

void main() {
  // Fullscreen triangle covering [-1, 1]^2 with 3 vertices (no VBO needed).
  vec2 pos = vec2(
    float((gl_VertexID & 1) << 2) - 1.0,
    float((gl_VertexID & 2) << 1) - 1.0
  );
  v_uv = pos * 0.5 + 0.5;
  gl_Position = vec4(pos, 0.0, 1.0);
}
`;

export const BLIT_FRAGMENT_SHADER = `#version 300 es
precision highp float;

in vec2 v_uv;
uniform sampler2D u_tex;
uniform float u_alpha;

out vec4 fragColor;

void main() {
  vec4 texel = texture(u_tex, v_uv);
  if (texel.a <= 0.001) {
    discard;
  }
  fragColor = texel * u_alpha;
}
`;
