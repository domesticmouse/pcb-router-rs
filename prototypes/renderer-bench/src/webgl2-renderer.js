// PROTOTYPE (Wayfinder #222): KiCanvas-style 2-shader WebGL2 renderer
// Shader 1: earcut-triangulated polygons (zones, outline, cutouts, keepouts)
// Shader 2: instanced analytic-SDF primitives (round-capped tracks, rotated pads, vias, strokes)
// + Per-layer offscreen FBO compositing to eliminate same-layer alpha overlap seams.

import earcut from '../vendor/earcut.js';
import { hexToRgb01 } from './board-data.js';

const ALPHA_POUR = 0x40 / 255;     // ~0.251
const ALPHA_KEEPOUT = 0x38 / 255;  // ~0.220
const ALPHA_TRACK = 0xe6 / 255;    // ~0.902
const ALPHA_PAD = 0xeb / 255;      // ~0.922

// --- Shader 1: Triangulated Polygons ---
const POLY_VS = `#version 300 es
precision highp float;
layout(location = 0) in vec2 a_pos;
uniform vec2 u_pan;
uniform float u_zoom;
uniform vec2 u_viewport;
void main() {
  vec2 px = vec2((a_pos.x - u_pan.x) * u_zoom, (u_pan.y - a_pos.y) * u_zoom);
  vec2 ndc = vec2((px.x / u_viewport.x) * 2.0 - 1.0, 1.0 - (px.y / u_viewport.y) * 2.0);
  gl_Position = vec4(ndc, 0.0, 1.0);
}
`;

const POLY_FS = `#version 300 es
precision highp float;
uniform vec4 u_color;
out vec4 outColor;
void main() {
  outColor = u_color;
}
`;

// --- Shader 2: Instanced Analytic-SDF Tracks / Pads / Vias / Strokes ---
// kind 0: round-capped segment a_p0p1=(x1,y1,x2,y2), a_params=(0, width_mm, min_px, 0)
// kind 1: rotated rounded-rect/oval/circle a_p0p1=(cx,cy,w_mm,h_mm), a_params=(1, cr_mm, rot_rad, min_px)
const SDF_VS = `#version 300 es
precision highp float;
layout(location = 0) in vec2 a_quad;       // [-1, 1] unit quad
layout(location = 1) in vec4 a_p0p1;
layout(location = 2) in vec4 a_params;
layout(location = 3) in vec4 a_color;

uniform vec2 u_pan;
uniform float u_zoom;
uniform vec2 u_viewport;
uniform float u_dpr;
uniform float u_overrideAlpha; // >= 0 overrides a_color.a

out vec2 v_localPx;
out vec4 v_sdfData; // kind 0: (halfLenPx, halfWidthPx, 0, 0); kind 1: (hwPx, hhPx, crPx, 1)
out vec4 v_color;

void main() {
  float kind = a_params.x;
  float aaMarginPx = 1.5 / u_dpr;
  vec2 worldPos;

  if (kind < 0.5) {
    // Round-capped track / border segment
    vec2 p0 = a_p0p1.xy;
    vec2 p1 = a_p0p1.zw;
    vec2 d = p1 - p0;
    float lenMm = length(d);
    vec2 dir = lenMm > 1e-7 ? d / lenMm : vec2(1.0, 0.0);
    vec2 nrm = vec2(-dir.y, dir.x);
    vec2 mid = 0.5 * (p0 + p1);

    float widthPx = max(a_params.y * u_zoom, a_params.z);
    float halfWPx = 0.5 * widthPx;
    float halfLenPx = 0.5 * lenMm * u_zoom;

    float extX = halfLenPx + halfWPx + aaMarginPx;
    float extY = halfWPx + aaMarginPx;
    vec2 localPx = vec2(a_quad.x * extX, a_quad.y * extY);
    vec2 localMm = localPx / u_zoom;
    worldPos = mid + dir * localMm.x + nrm * localMm.y;

    v_localPx = localPx;
    v_sdfData = vec4(halfLenPx, halfWPx, 0.0, 0.0);
  } else {
    // Rotated rounded-rect / oval / circle pad or via
    vec2 center = a_p0p1.xy;
    float minPx = a_params.w;
    float wPx = max(a_p0p1.z * u_zoom, minPx);
    float hPx = max(a_p0p1.w * u_zoom, minPx);
    float hwPx = 0.5 * wPx;
    float hhPx = 0.5 * hPx;
    float crPx = min(a_params.y * u_zoom, min(hwPx, hhPx));
    float rot = a_params.z;

    float extX = hwPx + aaMarginPx;
    float extY = hhPx + aaMarginPx;
    vec2 localPx = vec2(a_quad.x * extX, a_quad.y * extY);
    float c = cos(rot);
    float s = sin(rot);
    vec2 rotPx = vec2(localPx.x * c - localPx.y * s, localPx.x * s + localPx.y * c);
    worldPos = center + rotPx / u_zoom;

    v_localPx = localPx;
    v_sdfData = vec4(hwPx, hhPx, crPx, 1.0);
  }

  vec2 px = vec2((worldPos.x - u_pan.x) * u_zoom, (u_pan.y - worldPos.y) * u_zoom);
  vec2 ndc = vec2((px.x / u_viewport.x) * 2.0 - 1.0, 1.0 - (px.y / u_viewport.y) * 2.0);
  gl_Position = vec4(ndc, 0.0, 1.0);
  v_color = vec4(a_color.rgb, u_overrideAlpha >= 0.0 ? u_overrideAlpha : a_color.a);
}
`;

const SDF_FS = `#version 300 es
precision highp float;
in vec2 v_localPx;
in vec4 v_sdfData;
in vec4 v_color;
uniform float u_dpr;
out vec4 outColor;

void main() {
  float dist;
  if (v_sdfData.w < 0.5) {
    // Capsule SDF
    float halfLen = v_sdfData.x;
    float halfW = v_sdfData.y;
    vec2 q = vec2(max(abs(v_localPx.x) - halfLen, 0.0), abs(v_localPx.y));
    dist = length(q) - halfW;
  } else {
    // Rounded-box SDF (covers rect, roundrect, oval, and circle)
    vec2 b = v_sdfData.xy - vec2(v_sdfData.z);
    vec2 q = abs(v_localPx) - b;
    dist = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - v_sdfData.z;
  }

  float aa = 0.75 / u_dpr;
  float alpha = 1.0 - smoothstep(-aa, aa, dist);
  if (alpha <= 0.001) discard;
  outColor = vec4(v_color.rgb, v_color.a * alpha);
}
`;

// --- Helper Blit Shader for Per-Layer FBO Compositing ---
const BLIT_VS = `#version 300 es
precision highp float;
out vec2 v_uv;
void main() {
  vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
  v_uv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.0, 1.0);
}
`;

const BLIT_FS = `#version 300 es
precision highp float;
in vec2 v_uv;
uniform sampler2D u_tex;
uniform float u_alpha;
out vec4 outColor;
void main() {
  vec4 c = texture(u_tex, v_uv);
  outColor = c * u_alpha;
}
`;

function compileShader(gl, type, src) {
  const sh = gl.createShader(type);
  gl.shaderSource(sh, src);
  gl.compileShader(sh);
  if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
    const info = gl.getShaderInfoLog(sh);
    gl.deleteShader(sh);
    throw new Error(`WebGL2 shader compile failed: ${info}`);
  }
  return sh;
}

function linkProgram(gl, vsSrc, fsSrc) {
  const vs = compileShader(gl, gl.VERTEX_SHADER, vsSrc);
  const fs = compileShader(gl, gl.FRAGMENT_SHADER, fsSrc);
  const prog = gl.createProgram();
  gl.attachShader(prog, vs);
  gl.attachShader(prog, fs);
  gl.linkProgram(prog);
  gl.deleteShader(vs);
  gl.deleteShader(fs);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
    const info = gl.getProgramInfoLog(prog);
    gl.deleteProgram(prog);
    throw new Error(`WebGL2 program link failed: ${info}`);
  }
  return prog;
}

function triangulateFlatRing(pts) {
  const indices = earcut(pts, null, 2);
  const out = new Float32Array(indices.length * 2);
  for (let i = 0; i < indices.length; i++) {
    const idx = indices[i] * 2;
    out[i * 2] = pts[idx];
    out[i * 2 + 1] = pts[idx + 1];
  }
  return out;
}

function ringToStrokeInstances(pts, widthPx, rgb) {
  const n = pts.length / 2;
  const out = new Float32Array(n * 12);
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const o = i * 12;
    out[o] = pts[i * 2];
    out[o + 1] = pts[i * 2 + 1];
    out[o + 2] = pts[j * 2];
    out[o + 3] = pts[j * 2 + 1];
    out[o + 4] = 0; // kind 0 capsule
    out[o + 5] = 0; // world width 0 -> uses min_px
    out[o + 6] = widthPx;
    out[o + 7] = 0;
    out[o + 8] = rgb[0];
    out[o + 9] = rgb[1];
    out[o + 10] = rgb[2];
    out[o + 11] = 1.0;
  }
  return out;
}

export class WebGL2Renderer {
  constructor(canvas, boardData) {
    this.canvas = canvas;
    this.gl = canvas.getContext('webgl2', {
      alpha: false,
      antialias: true,
      premultipliedAlpha: false,
      powerPreference: 'high-performance',
    });
    if (!this.gl) {
      throw new Error('WebGL2 context unavailable');
    }
    this.board = boardData;
    this.name = 'WebGL2 (2-shader + earcut + FBO)';
    this.perLayerCompositing = true;
    this.simulateBufferUpload = false;

    const gl = this.gl;
    const tShader0 = performance.now();
    this.polyProg = linkProgram(gl, POLY_VS, POLY_FS);
    this.sdfProg = linkProgram(gl, SDF_VS, SDF_FS);
    this.blitProg = linkProgram(gl, BLIT_VS, BLIT_FS);
    const shaderCompileMs = performance.now() - tShader0;

    this.polyLoc = {
      pan: gl.getUniformLocation(this.polyProg, 'u_pan'),
      zoom: gl.getUniformLocation(this.polyProg, 'u_zoom'),
      viewport: gl.getUniformLocation(this.polyProg, 'u_viewport'),
      color: gl.getUniformLocation(this.polyProg, 'u_color'),
    };
    this.sdfLoc = {
      pan: gl.getUniformLocation(this.sdfProg, 'u_pan'),
      zoom: gl.getUniformLocation(this.sdfProg, 'u_zoom'),
      viewport: gl.getUniformLocation(this.sdfProg, 'u_viewport'),
      dpr: gl.getUniformLocation(this.sdfProg, 'u_dpr'),
      overrideAlpha: gl.getUniformLocation(this.sdfProg, 'u_overrideAlpha'),
    };
    this.blitLoc = {
      tex: gl.getUniformLocation(this.blitProg, 'u_tex'),
      alpha: gl.getUniformLocation(this.blitProg, 'u_alpha'),
    };

    // Shared unit quad VBO for instanced SDF shader
    this.quadVbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, this.quadVbo);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      new Float32Array([-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1]),
      gl.STATIC_DRAW,
    );
    this.blitVao = gl.createVertexArray();

    // FBO resources (sized in resize())
    this.fbo = gl.createFramebuffer();
    this.fboTex = gl.createTexture();
    this.fboW = 0;
    this.fboH = 0;

    this.initStats = {
      shaderCompileMs,
      earcutMs: 0,
      uploadMs: 0,
      triangleCount: 0,
      topPolyTimings: [],
    };

    this._buildGeometry();
  }

  _createPolyVao(vertsFloat32) {
    const gl = this.gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, vertsFloat32, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);
    return { vao, vbo, vertexCount: vertsFloat32.length / 2 };
  }

  _createSdfVao(instanceFloat32, usage = this.gl.STATIC_DRAW) {
    const gl = this.gl;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    gl.bindVertexArray(vao);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.quadVbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, instanceFloat32, usage);
    const stride = 12 * 4;
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, stride, 0);
    gl.vertexAttribDivisor(1, 1);

    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 4, gl.FLOAT, false, stride, 16);
    gl.vertexAttribDivisor(2, 1);

    gl.enableVertexAttribArray(3);
    gl.vertexAttribPointer(3, 4, gl.FLOAT, false, stride, 32);
    gl.vertexAttribDivisor(3, 1);

    gl.bindVertexArray(null);
    return { vao, vbo, count: instanceFloat32.length / 12, data: instanceFloat32 };
  }

  _buildGeometry() {
    const { meta, tracks, vias, zonePolys, zoneRings, zoneVerts, layerTrackIndices } = this.board;
    const layerCount = meta.layers.length;

    // 1. Outline & cutouts
    const borderRgb = hexToRgb01('#facc15');
    const outlinePts =
      meta.outline_polygon && meta.outline_polygon.length >= 6
        ? meta.outline_polygon
        : [
            meta.outline.min_x, meta.outline.min_y,
            meta.outline.max_x, meta.outline.min_y,
            meta.outline.max_x, meta.outline.max_y,
            meta.outline.min_x, meta.outline.max_y,
          ];
    this.outlineFillMesh = this._createPolyVao(triangulateFlatRing(outlinePts));
    this.outlineStrokeMesh = this._createSdfVao(ringToStrokeInstances(outlinePts, 1.5, borderRgb));

    if (meta.cutouts.length) {
      const cutTris = [];
      const cutStrokes = [];
      for (const pts of meta.cutouts) {
        cutTris.push(triangulateFlatRing(pts));
        cutStrokes.push(ringToStrokeInstances(pts, 1.3, borderRgb));
      }
      this.cutoutsFillMesh = this._createPolyVao(concatF32(cutTris));
      this.cutoutsStrokeMesh = this._createSdfVao(concatF32(cutStrokes));
    } else {
      this.cutoutsFillMesh = null;
      this.cutoutsStrokeMesh = null;
    }

    // 2. Filled Copper Zones: earcut triangulation per polygon, merged into 1 VBO per layer
    const tEarcutStart = performance.now();
    const layerTriChunks = Array.from({ length: layerCount }, () => []);
    const polyTimings = [];
    let totalTriangles = 0;

    for (let pi = 0; pi < meta.zone_polygons_count; pi++) {
      const layerIdx = zonePolys[pi * 4];
      const ringStart = zonePolys[pi * 4 + 1];
      const ringCount = zonePolys[pi * 4 + 2];
      const totalVerts = zonePolys[pi * 4 + 3];

      const flat = new Float64Array(totalVerts * 2);
      const holes = [];
      let cursor = 0;
      for (let r = 0; r < ringCount; r++) {
        const ro = (ringStart + r) * 4;
        const isHole = zoneRings[ro + 1];
        const vStart = zoneRings[ro + 2];
        const vCount = zoneRings[ro + 3];
        if (isHole) holes.push(cursor);
        for (let v = 0; v < vCount; v++) {
          flat[(cursor + v) * 2] = zoneVerts[(vStart + v) * 2];
          flat[(cursor + v) * 2 + 1] = zoneVerts[(vStart + v) * 2 + 1];
        }
        cursor += vCount;
      }

      const tp0 = performance.now();
      const indices = earcut(flat, holes.length ? holes : null, 2);
      const tpMs = performance.now() - tp0;

      if (totalVerts >= 2000) {
        polyTimings.push({
          polyIndex: pi,
          layerName: meta.layers[layerIdx]?.name ?? `L${layerIdx}`,
          verts: totalVerts,
          triangles: indices.length / 3,
          ms: tpMs,
        });
      }

      if (indices.length >= 3 && layerIdx < layerCount) {
        const triVerts = new Float32Array(indices.length * 2);
        for (let i = 0; i < indices.length; i++) {
          const vi = indices[i] * 2;
          triVerts[i * 2] = flat[vi];
          triVerts[i * 2 + 1] = flat[vi + 1];
        }
        layerTriChunks[layerIdx].push(triVerts);
        totalTriangles += indices.length / 3;
      }
    }
    this.initStats.earcutMs = performance.now() - tEarcutStart;
    this.initStats.triangleCount = totalTriangles;
    polyTimings.sort((a, b) => b.verts - a.verts);
    this.initStats.topPolyTimings = polyTimings.slice(0, 6);

    const tUpload0 = performance.now();
    this.zoneMeshesByLayer = layerTriChunks.map((chunks) =>
      chunks.length ? this._createPolyVao(concatF32(chunks)) : null,
    );

    // 3. Keepouts
    if (meta.keepouts.length) {
      const koTris = [];
      const koStrokes = [];
      const koStrokeRgb = hexToRgb01('#fb923c');
      for (const ko of meta.keepouts) {
        const pts =
          ko.kind === 'rect'
            ? [ko.min_x, ko.min_y, ko.max_x, ko.min_y, ko.max_x, ko.max_y, ko.min_x, ko.max_y]
            : ko.pts;
        koTris.push(triangulateFlatRing(pts));
        koStrokes.push(ringToStrokeInstances(pts, 1.0, koStrokeRgb));
      }
      this.keepoutsFillMesh = this._createPolyVao(concatF32(koTris));
      this.keepoutsStrokeMesh = this._createSdfVao(concatF32(koStrokes));
    } else {
      this.keepoutsFillMesh = null;
      this.keepoutsStrokeMesh = null;
    }

    // 4. Tracks: 1 instanced SDF VBO per layer (net-sorted for O(log N) timeline scrubbing)
    this.trackMeshesByLayer = [];
    for (let li = 0; li < layerCount; li++) {
      const indices = layerTrackIndices[li];
      const rgb = hexToRgb01(meta.layers[li].color);
      const data = new Float32Array(indices.length * 12);
      for (let k = 0; k < indices.length; k++) {
        const ti = indices[k];
        const to = ti * 6;
        const o = k * 12;
        data[o] = tracks[to];
        data[o + 1] = tracks[to + 1];
        data[o + 2] = tracks[to + 2];
        data[o + 3] = tracks[to + 3];
        data[o + 4] = 0; // capsule
        data[o + 5] = tracks[to + 4];
        data[o + 6] = 1.0; // min 1px width
        data[o + 7] = 0;
        data[o + 8] = rgb[0];
        data[o + 9] = rgb[1];
        data[o + 10] = rgb[2];
        data[o + 11] = ALPHA_TRACK;
      }
      const mesh = this._createSdfVao(data, this.gl.DYNAMIC_DRAW);
      mesh.origIndices = indices;
      this.trackMeshesByLayer.push(mesh);
    }

    // 5. Pads: grouped into buckets (per-single-layer SMD + THT/all-layers) + separate drill VBO
    // so layer toggling stays 0-CPU-reupload!
    this.padLayerBuckets = Array.from({ length: layerCount }, () => []);
    this.padThtList = [];
    for (const pad of meta.pads) {
      if (pad.all_layers || pad.layers.length !== 1) {
        this.padThtList.push(pad);
      } else {
        this.padLayerBuckets[pad.layers[0]].push(pad);
      }
    }
    const buildPadPair = (list) => {
      if (!list.length) return { body: null, drills: null };
      const bodyData = new Float32Array(list.length * 12);
      const drillPads = list.filter((p) => p.drill != null);
      const drillData = new Float32Array(drillPads.length * 12);
      const drillRgb = hexToRgb01('#0f172a');

      for (let i = 0; i < list.length; i++) {
        const p = list[i];
        const rgb = hexToRgb01(p.color);
        const o = i * 12;
        bodyData[o] = p.x;
        bodyData[o + 1] = p.y;
        bodyData[o + 2] = p.w;
        bodyData[o + 3] = p.h;
        bodyData[o + 4] = 1; // rounded-rect / oval / circle SDF
        bodyData[o + 5] = p.shape === 'oval' ? Math.min(p.w, p.h) * 0.5 : p.cr;
        bodyData[o + 6] = (p.rot_deg * Math.PI) / 180;
        bodyData[o + 7] = p.shape === 'circle' ? 1.5 : 1.0;
        bodyData[o + 8] = rgb[0];
        bodyData[o + 9] = rgb[1];
        bodyData[o + 10] = rgb[2];
        bodyData[o + 11] = ALPHA_PAD;
      }
      for (let i = 0; i < drillPads.length; i++) {
        const p = drillPads[i];
        const o = i * 12;
        drillData[o] = p.x;
        drillData[o + 1] = p.y;
        drillData[o + 2] = p.drill;
        drillData[o + 3] = p.drill;
        drillData[o + 4] = 1;
        drillData[o + 5] = p.drill * 0.5;
        drillData[o + 6] = 0;
        drillData[o + 7] = 1.5;
        drillData[o + 8] = drillRgb[0];
        drillData[o + 9] = drillRgb[1];
        drillData[o + 10] = drillRgb[2];
        drillData[o + 11] = 1.0;
      }
      return {
        body: this._createSdfVao(bodyData),
        drills: drillPads.length ? this._createSdfVao(drillData) : null,
      };
    };

    this.padMeshesByLayer = this.padLayerBuckets.map(buildPadPair);
    this.padThtMesh = buildPadPair(this.padThtList);

    // 6. Vias: 1 instanced VBO for outer rings, 1 for drills (net-sorted for timeline scrubbing)
    const viaOuterRgb = hexToRgb01('#e2e8f0');
    const viaDrillRgb = hexToRgb01('#0f172a');
    const viaOuterData = new Float32Array(meta.vias_count * 12);
    const viaDrillData = new Float32Array(meta.vias_count * 12);
    for (let i = 0; i < meta.vias_count; i++) {
      const vo = i * 5;
      const o = i * 12;
      const vx = vias[vo];
      const vy = vias[vo + 1];
      const d = vias[vo + 2];
      const drill = vias[vo + 3];

      viaOuterData[o] = vx;
      viaOuterData[o + 1] = vy;
      viaOuterData[o + 2] = d;
      viaOuterData[o + 3] = d;
      viaOuterData[o + 4] = 1;
      viaOuterData[o + 5] = d * 0.5;
      viaOuterData[o + 6] = 0;
      viaOuterData[o + 7] = 1.5;
      viaOuterData[o + 8] = viaOuterRgb[0];
      viaOuterData[o + 9] = viaOuterRgb[1];
      viaOuterData[o + 10] = viaOuterRgb[2];
      viaOuterData[o + 11] = 1.0;

      viaDrillData[o] = vx;
      viaDrillData[o + 1] = vy;
      viaDrillData[o + 2] = drill;
      viaDrillData[o + 3] = drill;
      viaDrillData[o + 4] = 1;
      viaDrillData[o + 5] = drill * 0.5;
      viaDrillData[o + 6] = 0;
      viaDrillData[o + 7] = 1.5;
      viaDrillData[o + 8] = viaDrillRgb[0];
      viaDrillData[o + 9] = viaDrillRgb[1];
      viaDrillData[o + 10] = viaDrillRgb[2];
      viaDrillData[o + 11] = 1.0;
    }
    this.viaOuterMesh = this._createSdfVao(viaOuterData);
    this.viaDrillMesh = this._createSdfVao(viaDrillData);

    this.initStats.uploadMs = performance.now() - tUpload0;
  }

  resize(cssWidth, cssHeight, dpr) {
    const w = Math.max(1, Math.round(cssWidth * dpr));
    const h = Math.max(1, Math.round(cssHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
    this.cssWidth = cssWidth;
    this.cssHeight = cssHeight;
    this.dpr = dpr;

    if (this.fboW !== w || this.fboH !== h) {
      const gl = this.gl;
      gl.bindTexture(gl.TEXTURE_2D, this.fboTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

      gl.bindFramebuffer(gl.FRAMEBUFFER, this.fbo);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.fboTex, 0);
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      this.fboW = w;
      this.fboH = h;
    }
  }

  _drawPoly(mesh, camera, r, g, b, a) {
    if (!mesh || mesh.vertexCount === 0) return;
    const gl = this.gl;
    gl.useProgram(this.polyProg);
    gl.uniform2f(this.polyLoc.pan, camera.panX, camera.panY);
    gl.uniform1f(this.polyLoc.zoom, camera.zoom);
    gl.uniform2f(this.polyLoc.viewport, this.cssWidth, this.cssHeight);
    gl.uniform4f(this.polyLoc.color, r, g, b, a);
    gl.bindVertexArray(mesh.vao);
    gl.drawArrays(gl.TRIANGLES, 0, mesh.vertexCount);
  }

  _drawSdf(mesh, camera, count = mesh.count, overrideAlpha = -1.0) {
    if (!mesh || count <= 0) return;
    const gl = this.gl;
    gl.useProgram(this.sdfProg);
    gl.uniform2f(this.sdfLoc.pan, camera.panX, camera.panY);
    gl.uniform1f(this.sdfLoc.zoom, camera.zoom);
    gl.uniform2f(this.sdfLoc.viewport, this.cssWidth, this.cssHeight);
    gl.uniform1f(this.sdfLoc.dpr, this.dpr);
    gl.uniform1f(this.sdfLoc.overrideAlpha, overrideAlpha);
    gl.bindVertexArray(mesh.vao);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, 6, count);
  }

  _blitFbo(alpha) {
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.useProgram(this.blitProg);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.fboTex);
    gl.uniform1i(this.blitLoc.tex, 0);
    gl.uniform1f(this.blitLoc.alpha, alpha);
    gl.bindVertexArray(this.blitVao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
  }

  render(camera, vis, timelineFrac) {
    const gl = this.gl;
    const { meta } = this.board;
    const w = this.canvas.width;
    const h = this.canvas.height;

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, w, h);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

    // 0. Canvas backdrop (#0f172a)
    gl.clearColor(0x0f / 255, 0x17 / 255, 0x2a / 255, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT);

    // 1. Board outline & interior cutouts
    if (vis.outline) {
      const sub = hexToRgb01('#0d2219');
      this._drawPoly(this.outlineFillMesh, camera, sub[0], sub[1], sub[2], 1.0);
      this._drawSdf(this.outlineStrokeMesh, camera);
      if (this.cutoutsFillMesh) {
        const bg = hexToRgb01('#0f172a');
        this._drawPoly(this.cutoutsFillMesh, camera, bg[0], bg[1], bg[2], 1.0);
        this._drawSdf(this.cutoutsStrokeMesh, camera);
      }
    }

    // 2. Filled copper pours (bottom-to-top by layer)
    if (vis.pours) {
      for (let li = 0; li < meta.layers.length; li++) {
        if (!vis.layers[li]) continue;
        const mesh = this.zoneMeshesByLayer[li];
        if (!mesh) continue;
        const rgb = hexToRgb01(meta.layers[li].color);
        if (this.perLayerCompositing) {
          gl.bindFramebuffer(gl.FRAMEBUFFER, this.fbo);
          gl.clearColor(0, 0, 0, 0);
          gl.clear(gl.COLOR_BUFFER_BIT);
          this._drawPoly(mesh, camera, rgb[0], rgb[1], rgb[2], 1.0);
          this._blitFbo(ALPHA_POUR);
        } else {
          this._drawPoly(mesh, camera, rgb[0], rgb[1], rgb[2], ALPHA_POUR);
        }
      }
    }

    // 3. Keepouts
    if (vis.keepouts && this.keepoutsFillMesh) {
      const ko = hexToRgb01('#f97316');
      this._drawPoly(this.keepoutsFillMesh, camera, ko[0], ko[1], ko[2], ALPHA_KEEPOUT);
      this._drawSdf(this.keepoutsStrokeMesh, camera);
    }

    // 4. Tracks grouped by layer (bottom-to-top)
    const maxTrackIdx = Math.round(meta.tracks_count * timelineFrac);
    for (let li = 0; li < meta.layers.length; li++) {
      if (!vis.layers[li]) continue;
      const mesh = this.trackMeshesByLayer[li];
      if (!mesh || mesh.count === 0) continue;
      const drawCount = upperBound(mesh.origIndices, maxTrackIdx);
      if (drawCount === 0) continue;

      if (this.simulateBufferUpload) {
        gl.bindBuffer(gl.ARRAY_BUFFER, mesh.vbo);
        gl.bufferSubData(gl.ARRAY_BUFFER, 0, mesh.data.subarray(0, drawCount * 12));
      }

      if (this.perLayerCompositing) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, this.fbo);
        gl.clearColor(0, 0, 0, 0);
        gl.clear(gl.COLOR_BUFFER_BIT);
        this._drawSdf(mesh, camera, drawCount, 1.0);
        this._blitFbo(ALPHA_TRACK);
      } else {
        this._drawSdf(mesh, camera, drawCount, ALPHA_TRACK);
      }
    }

    // 5. Pads (SMD per visible layer, then THT)
    if (vis.pads) {
      for (let li = 0; li < meta.layers.length; li++) {
        if (!vis.layers[li]) continue;
        const pair = this.padMeshesByLayer[li];
        if (pair.body) this._drawSdf(pair.body, camera);
        if (pair.drills) this._drawSdf(pair.drills, camera);
      }
      if (this.padThtMesh.body) this._drawSdf(this.padThtMesh.body, camera);
      if (this.padThtMesh.drills) this._drawSdf(this.padThtMesh.drills, camera);
    }

    // 6. Vias (#e2e8f0 outer ring, #0f172a drill)
    if (vis.vias) {
      const maxViaIdx = Math.round(meta.vias_count * timelineFrac);
      if (maxViaIdx > 0) {
        this._drawSdf(this.viaOuterMesh, camera, maxViaIdx);
        this._drawSdf(this.viaDrillMesh, camera, maxViaIdx);
      }
    }

    gl.bindVertexArray(null);
  }

  destroy() {
    const gl = this.gl;
    gl.deleteFramebuffer(this.fbo);
    gl.deleteTexture(this.fboTex);
    gl.deleteProgram(this.polyProg);
    gl.deleteProgram(this.sdfProg);
    gl.deleteProgram(this.blitProg);
  }
}

function concatF32(arrays) {
  let total = 0;
  for (const a of arrays) total += a.length;
  const out = new Float32Array(total);
  let off = 0;
  for (const a of arrays) {
    out.set(a, off);
    off += a.length;
  }
  return out;
}

function upperBound(u32Arr, target) {
  let lo = 0;
  let hi = u32Arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (u32Arr[mid] < target) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}
