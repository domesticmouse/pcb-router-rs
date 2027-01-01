import { isLayerVisible, isMultiLayerPadVisible } from '../state/visibility.ts';
import {
  BLIT_FRAGMENT_SHADER,
  BLIT_VERTEX_SHADER,
  POLY_FRAGMENT_SHADER,
  POLY_VERTEX_SHADER,
  SDF_FRAGMENT_SHADER,
  SDF_VERTEX_SHADER,
} from './shaders.ts';
import type {
  BoardRenderer,
  CameraState,
  DynamicFrameScene,
  IndexRange,
  InstanceRange,
  LayerVisibility,
  PourMeshData,
  StaticBoardScene,
} from './types.ts';

type Rgba = readonly [number, number, number, number];

const COLOR_BACKDROP: Rgba = [0x0f / 255, 0x17 / 255, 0x2a / 255, 1.0];
const COLOR_SUBSTRATE: Rgba = [0x0d / 255, 0x22 / 255, 0x19 / 255, 1.0];
const COLOR_OUTLINE: Rgba = [0xfa / 255, 0xcc / 255, 0x15 / 255, 1.0];
const COLOR_KEEPOUT_FILL: Rgba = [0xf9 / 255, 0x73 / 255, 0x16 / 255, 0x38 / 255];
const COLOR_KEEPOUT_STROKE: Rgba = [0xfb / 255, 0x92 / 255, 0x3c / 255, 1.0];
const COLOR_THT_PAD: Rgba = [0xd4 / 255, 0xa0 / 255, 0x17 / 255, 0xeb / 255];
const COLOR_VIA_OUTER: Rgba = [0xe2 / 255, 0xe8 / 255, 0xf0 / 255, 1.0];
const COLOR_DRILL: Rgba = COLOR_BACKDROP;
const FALLBACK_LAYER_RGB: readonly [number, number, number] = [0x94 / 255, 0xa3 / 255, 0xb8 / 255];

const ALPHA_POUR = 0x40 / 255;
const ALPHA_TRACK = 0xe6 / 255;
const ALPHA_PAD = 0xeb / 255;

const SDF_STRIDE_FLOATS = 8;
const SDF_STRIDE_BYTES = SDF_STRIDE_FLOATS * 4;
const SDF_TAG_CIRCLE = 1;
const SDF_TAG_ROUNDRECT = 2;
const MIN_VISIBLE_DRILL_RADIUS_PX = 0.5;
const QUAD_VERTS = new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]);

export class WebGL2UnavailableError extends Error {
  constructor(message = 'WebGL2 is unavailable in this browser or environment.') {
    super(message);
    this.name = 'WebGL2UnavailableError';
  }
}

interface PolyProgram {
  program: WebGLProgram;
  uPanMm: WebGLUniformLocation;
  uZoomPxPerMm: WebGLUniformLocation;
  uViewportPx: WebGLUniformLocation;
  uColor: WebGLUniformLocation;
}

interface SdfProgram {
  program: WebGLProgram;
  uPanMm: WebGLUniformLocation;
  uZoomPxPerMm: WebGLUniformLocation;
  uViewportPx: WebGLUniformLocation;
  uMinWidthPx: WebGLUniformLocation;
  uPxMm: WebGLUniformLocation;
  uColor: WebGLUniformLocation;
}

interface BlitProgram {
  program: WebGLProgram;
  uTex: WebGLUniformLocation;
  uAlpha: WebGLUniformLocation;
}

interface SdfBufferBinding {
  readonly vao: WebGLVertexArrayObject;
  readonly vbo: WebGLBuffer;
}

interface DynamicSdfBufferBinding extends SdfBufferBinding {
  capacityBytes: number;
}

interface DynamicBuffer {
  readonly buffer: WebGLBuffer;
  capacityBytes: number;
}

interface GlResources {
  poly: PolyProgram;
  sdf: SdfProgram;
  blit: BlitProgram;
  quadVbo: WebGLBuffer;
  blitVao: WebGLVertexArrayObject;
  staticPolyVao: WebGLVertexArrayObject;
  staticPolyVbo: WebGLBuffer;
  staticPolyIbo: WebGLBuffer;
  staticSdf: SdfBufferBinding;
  pourPolyVao: WebGLVertexArrayObject;
  pourPolyVbo: DynamicBuffer;
  pourPolyIbo: DynamicBuffer;
  tracksSdf: DynamicSdfBufferBinding;
  viasSdf: DynamicSdfBufferBinding;
  msaaFbo: WebGLFramebuffer | null;
  msaaRb: WebGLRenderbuffer | null;
  resolveFbo: WebGLFramebuffer;
  resolveTex: WebGLTexture;
  fboWidth: number;
  fboHeight: number;
  maxSamples: number;
  maxTextureSize: number;
}

function maxDrillRadiusMm(buffer: Float32Array, range: InstanceRange): number {
  let maxR = 0;
  const start = range.offset * SDF_STRIDE_FLOATS;
  const end = Math.min(buffer.length, (range.offset + range.count) * SDF_STRIDE_FLOATS);
  for (let i = start; i + SDF_STRIDE_FLOATS <= end; i += SDF_STRIDE_FLOATS) {
    const tag = Math.round(buffer[i + 6] ?? 0);
    let r = 0;
    if (tag === SDF_TAG_CIRCLE) {
      r = buffer[i + 2] ?? 0;
    } else if (tag === SDF_TAG_ROUNDRECT) {
      r = Math.min(buffer[i + 2] ?? 0, buffer[i + 3] ?? 0);
    }
    if (r > maxR) {
      maxR = r;
    }
  }
  return maxR;
}

function parseHexRgb(hex: string): readonly [number, number, number] {
  const clean = hex.startsWith('#') ? hex.slice(1) : hex;
  if (clean.length !== 6) {
    return FALLBACK_LAYER_RGB;
  }
  const value = Number.parseInt(clean, 16);
  if (!Number.isFinite(value)) {
    return FALLBACK_LAYER_RGB;
  }
  return [((value >> 16) & 0xff) / 255, ((value >> 8) & 0xff) / 255, (value & 0xff) / 255];
}

function compileShader(gl: WebGL2RenderingContext, type: number, source: string): WebGLShader {
  const shader = gl.createShader(type);
  if (!shader) {
    throw new Error('Failed to allocate WebGLShader');
  }
  gl.shaderSource(shader, source);
  gl.compileShader(shader);
  if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
    const log = gl.getShaderInfoLog(shader) ?? 'Unknown shader compile error';
    gl.deleteShader(shader);
    throw new Error(`Shader compilation failed: ${log}`);
  }
  return shader;
}

function linkProgram(gl: WebGL2RenderingContext, vertSrc: string, fragSrc: string): WebGLProgram {
  const vs = compileShader(gl, gl.VERTEX_SHADER, vertSrc);
  const fs = compileShader(gl, gl.FRAGMENT_SHADER, fragSrc);
  const program = gl.createProgram();
  if (!program) {
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    throw new Error('Failed to allocate WebGLProgram');
  }
  gl.attachShader(program, vs);
  gl.attachShader(program, fs);
  gl.linkProgram(program);
  gl.deleteShader(vs);
  gl.deleteShader(fs);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    const log = gl.getProgramInfoLog(program) ?? 'Unknown link error';
    gl.deleteProgram(program);
    throw new Error(`Program link failed: ${log}`);
  }
  return program;
}

function requireUniform(
  gl: WebGL2RenderingContext,
  program: WebGLProgram,
  name: string,
): WebGLUniformLocation {
  const loc = gl.getUniformLocation(program, name);
  if (!loc) {
    throw new Error(`Missing uniform "${name}"`);
  }
  return loc;
}

function createPolyVao(
  gl: WebGL2RenderingContext,
  vbo: WebGLBuffer,
  ibo: WebGLBuffer,
): WebGLVertexArrayObject {
  const vao = gl.createVertexArray();
  if (!vao) throw new Error('Failed to create POLY VAO');
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 8, 0);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
  gl.bindVertexArray(null);
  return vao;
}

function createSdfVao(
  gl: WebGL2RenderingContext,
  quadVbo: WebGLBuffer,
  instVbo: WebGLBuffer,
): WebGLVertexArrayObject {
  const vao = gl.createVertexArray();
  if (!vao) throw new Error('Failed to create SDF VAO');
  gl.bindVertexArray(vao);

  gl.bindBuffer(gl.ARRAY_BUFFER, quadVbo);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 8, 0);
  gl.vertexAttribDivisor(0, 0);

  gl.bindBuffer(gl.ARRAY_BUFFER, instVbo);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, 0);
  gl.vertexAttribDivisor(1, 1);

  gl.enableVertexAttribArray(2);
  gl.vertexAttribPointer(2, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, 16);
  gl.vertexAttribDivisor(2, 1);

  gl.bindVertexArray(null);
  return vao;
}

/**
 * WebGL2 3-shader (`POLY`, `SDF`, `BLIT`) board renderer with reusable `4x` MSAA offscreen
 * FBO premultiplied compositing, exact 6-stage `pcb-ui` z-order, and zero-round-trip
 * `webglcontextlost`/`webglcontextrestored` recovery.
 */
export class WebGL2BoardRenderer implements BoardRenderer {
  private readonly canvas: HTMLCanvasElement;
  private readonly gl: WebGL2RenderingContext;
  private res: GlResources | null = null;

  // Retained scene typed arrays for zero-round-trip context-loss recovery
  private staticScene: StaticBoardScene | null = null;
  private dynamicFrame: DynamicFrameScene | null = null;
  private activePours: PourMeshData | null = null;
  private layerColors = new Map<number, readonly [number, number, number]>();
  private bottomToTopLayerIds: number[] = [];

  // Precomputed max drill radii (mm) per drill bucket so render() never rescans buffers
  private padDrillMaxAll = 0;
  private padDrillMaxByLayer = new Map<number, number>();
  private padDrillMaxMultiLayer: number[] = [];
  private viaDrillMaxRadius = 0;

  private visibility: LayerVisibility = {
    layers: {},
    outline: true,
    pads: true,
    vias: true,
    keepouts: true,
    pours: true,
  };
  private camera: CameraState = { panXNm: 0, panYNm: 0, zoomPxPerNm: 1e-5 };

  private cssWidth = 1;
  private cssHeight = 1;
  private dpr = 1;
  private backingWidth = 1;
  private backingHeight = 1;
  private contextLost = false;
  private disposed = false;

  private readonly onContextLostHandler: (e: Event) => void;
  private readonly onContextRestoredHandler: () => void;

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    const gl = canvas.getContext('webgl2', {
      antialias: true,
      alpha: false,
      depth: false,
      stencil: false,
      premultipliedAlpha: true,
    });
    if (!gl) {
      throw new WebGL2UnavailableError();
    }
    this.gl = gl;

    this.onContextLostHandler = (e: Event) => {
      e.preventDefault();
      this.contextLost = true;
      this.res = null;
    };
    this.onContextRestoredHandler = () => {
      if (this.disposed) return;
      this.contextLost = false;
      this.initGlResources();
      this.reuploadAllRetainedBuffers();
      this.render();
    };

    this.initGlResources();

    canvas.addEventListener('webglcontextlost', this.onContextLostHandler);
    canvas.addEventListener('webglcontextrestored', this.onContextRestoredHandler);
  }

  setStaticBoard(scene: StaticBoardScene | null): void {
    this.staticScene = scene;
    this.dynamicFrame = null;
    this.activePours = null;
    this.layerColors.clear();
    this.bottomToTopLayerIds = [];
    this.padDrillMaxAll = 0;
    this.padDrillMaxByLayer.clear();
    this.padDrillMaxMultiLayer = [];
    this.viaDrillMaxRadius = 0;

    if (scene) {
      for (const layer of scene.layers) {
        this.layerColors.set(layer.id, parseHexRgb(layer.color));
      }
      // `scene.layers` is top-to-bottom stackup order; render bottom-to-top.
      this.bottomToTopLayerIds = [...scene.layers].reverse().map((l) => l.id);

      this.padDrillMaxAll = maxDrillRadiusMm(scene.sdfInstances, scene.padDrills.all);
      for (const range of scene.padDrills.byLayer) {
        this.padDrillMaxByLayer.set(range.layerId, maxDrillRadiusMm(scene.sdfInstances, range));
      }
      this.padDrillMaxMultiLayer = scene.padDrills.multiLayer.map((bucket) =>
        maxDrillRadiusMm(scene.sdfInstances, bucket),
      );
    }

    this.uploadStaticBuffers();
    this.uploadDynamicBuffers();
    this.uploadPourBuffers();
  }

  setFrame(frame: DynamicFrameScene | null): void {
    this.dynamicFrame = frame;
    this.viaDrillMaxRadius = frame ? maxDrillRadiusMm(frame.viasBuffer, frame.drillRange) : 0;
    if (frame === null) {
      this.activePours = null;
      this.uploadPourBuffers();
    } else if (frame.pours === null) {
      this.activePours = null;
      this.uploadPourBuffers();
    } else if (frame.pours !== undefined) {
      this.activePours = frame.pours;
      this.uploadPourBuffers();
    }
    this.uploadDynamicBuffers();
  }

  setVisibility(visibility: LayerVisibility): void {
    this.visibility = visibility;
  }

  setCamera(camera: CameraState): void {
    this.camera = camera;
  }

  resize(cssWidth: number, cssHeight: number, dpr: number): void {
    if (
      !Number.isFinite(cssWidth) ||
      !Number.isFinite(cssHeight) ||
      cssWidth <= 0 ||
      cssHeight <= 0
    ) {
      return;
    }
    const safeDpr = Number.isFinite(dpr) && dpr > 0 ? dpr : 1;
    const maxTex = this.res?.maxTextureSize ?? 4096;
    const bw = Math.max(1, Math.min(maxTex, Math.round(cssWidth * safeDpr)));
    const bh = Math.max(1, Math.min(maxTex, Math.round(cssHeight * safeDpr)));

    this.cssWidth = cssWidth;
    this.cssHeight = cssHeight;
    this.dpr = bw / cssWidth;
    this.backingWidth = bw;
    this.backingHeight = bh;

    if (this.canvas.width !== bw || this.canvas.height !== bh) {
      this.canvas.width = bw;
      this.canvas.height = bh;
    }
    this.ensureOffscreenFboSize();
  }

  render(): void {
    if (this.disposed || this.contextLost || !this.res) {
      return;
    }
    const gl = this.gl;
    const res = this.res;

    this.ensureOffscreenFboSize();

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, this.backingWidth, this.backingHeight);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

    gl.clearColor(COLOR_BACKDROP[0], COLOR_BACKDROP[1], COLOR_BACKDROP[2], 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT);

    const scene = this.staticScene;
    if (!scene) {
      return;
    }

    // Compute board-center-relative pan in f64 mm on CPU before uploading f32 uniforms.
    const zoomPxPerMm = this.camera.zoomPxPerNm * 1e6;
    const panXMm = (this.camera.panXNm - scene.originNm[0]) * 1e-6;
    const panYMm = (this.camera.panYNm - scene.originNm[1]) * 1e-6;
    const pxMm = 1.0 / (zoomPxPerMm * this.dpr);

    // Hoist frame-invariant uniforms once per program per render() call.
    gl.useProgram(res.poly.program);
    gl.uniform2f(res.poly.uPanMm, panXMm, panYMm);
    gl.uniform1f(res.poly.uZoomPxPerMm, zoomPxPerMm);
    gl.uniform2f(res.poly.uViewportPx, this.cssWidth, this.cssHeight);

    gl.useProgram(res.sdf.program);
    gl.uniform2f(res.sdf.uPanMm, panXMm, panYMm);
    gl.uniform1f(res.sdf.uZoomPxPerMm, zoomPxPerMm);
    gl.uniform2f(res.sdf.uViewportPx, this.cssWidth, this.cssHeight);
    gl.uniform1f(res.sdf.uPxMm, pxMm);

    const vis = this.visibility;

    // ── Stage 1: Board Substrate, Board Outline, interior cutouts ──────────────
    if (vis.outline) {
      this.drawPolyRange(res.staticPolyVao, scene.substrate, COLOR_SUBSTRATE);
      this.drawSdfRange(res.staticSdf, scene.outlineStrokes, COLOR_OUTLINE, 1.5);
      this.drawPolyRange(res.staticPolyVao, scene.cutouts, COLOR_BACKDROP);
      this.drawSdfRange(res.staticSdf, scene.cutoutStrokes, COLOR_OUTLINE, 1.3);
    }

    // ── Stage 2: Filled Copper Zones (bottom-to-top, 4x MSAA FBO composite) ──
    if (vis.pours && this.activePours && this.activePours.ranges.length > 0) {
      for (const layerId of this.orderedRenderLayerIds(this.activePours.ranges)) {
        if (!this.isLayerVisible(layerId)) continue;
        const pourRange = this.activePours.ranges.find((r) => r.layerId === layerId);
        if (!pourRange || pourRange.indexCount === 0) continue;

        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.renderIntoMsaaAndBlit(ALPHA_POUR, () => {
          this.drawPolyRange(res.pourPolyVao, pourRange, [rgb[0], rgb[1], rgb[2], 1.0]);
        });
      }
    }

    // ── Stage 3: Keepouts ────────────────────────────────────────────────────
    if (vis.keepouts) {
      if (scene.keepoutFills.indexCount > 0) {
        this.renderIntoMsaaAndBlit(COLOR_KEEPOUT_FILL[3], () => {
          this.drawPolyRange(res.staticPolyVao, scene.keepoutFills, [
            COLOR_KEEPOUT_FILL[0],
            COLOR_KEEPOUT_FILL[1],
            COLOR_KEEPOUT_FILL[2],
            1.0,
          ]);
        });
      }
      this.drawSdfRange(res.staticSdf, scene.keepoutStrokes, COLOR_KEEPOUT_STROKE, 1.0);
    }

    // ── Stage 4: Round-capped tracks (bottom-to-top, 4x MSAA FBO composite) ──
    const frame = this.dynamicFrame;
    if (frame && frame.trackRanges.length > 0) {
      for (const layerId of this.orderedRenderLayerIds(frame.trackRanges)) {
        if (!this.isLayerVisible(layerId)) continue;
        const trackRange = frame.trackRanges.find((r) => r.layerId === layerId);
        if (!trackRange || trackRange.count === 0) continue;

        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.renderIntoMsaaAndBlit(ALPHA_TRACK, () => {
          this.drawSdfRange(res.tracksSdf, trackRange, [rgb[0], rgb[1], rgb[2], 1.0], 1.0);
        });
      }
    }

    // ── Stage 5: Pads (SMD by layer, THT/NPTH, multiLayerPads, drills) ───────
    if (vis.pads) {
      for (const layerId of this.orderedRenderLayerIds(scene.smdPadsByLayer)) {
        if (!this.isLayerVisible(layerId)) continue;
        const smdRange = scene.smdPadsByLayer.find((r) => r.layerId === layerId);
        if (!smdRange || smdRange.count === 0) continue;
        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.drawSdfRange(res.staticSdf, smdRange, [rgb[0], rgb[1], rgb[2], ALPHA_PAD], 1.0);
      }

      this.drawSdfRange(res.staticSdf, scene.thtPads, COLOR_THT_PAD, 1.0);

      for (const bucket of scene.multiLayerPads) {
        if (bucket.count === 0) continue;
        if (!isMultiLayerPadVisible(vis, bucket.layerIds)) continue;
        this.drawSdfRange(res.staticSdf, bucket, COLOR_THT_PAD, 1.0);
      }

      for (const layerId of this.orderedRenderLayerIds(scene.padDrills.byLayer)) {
        if (!this.isLayerVisible(layerId)) continue;
        const drillRange = scene.padDrills.byLayer.find((r) => r.layerId === layerId);
        if (!drillRange || drillRange.count === 0) continue;
        this.drawDrillRange(
          res.staticSdf,
          drillRange,
          this.padDrillMaxByLayer.get(layerId) ?? 0,
          zoomPxPerMm,
        );
      }

      this.drawDrillRange(res.staticSdf, scene.padDrills.all, this.padDrillMaxAll, zoomPxPerMm);

      for (let i = 0; i < scene.padDrills.multiLayer.length; i++) {
        const bucket = scene.padDrills.multiLayer[i]!;
        if (bucket.count === 0) continue;
        if (!isMultiLayerPadVisible(vis, bucket.layerIds)) continue;
        this.drawDrillRange(res.staticSdf, bucket, this.padDrillMaxMultiLayer[i] ?? 0, zoomPxPerMm);
      }
    }

    // ── Stage 6: Through-Vias (outer ring #e2e8f0, drill #0f172a) ────────────
    if (vis.vias && frame) {
      this.drawSdfRange(res.viasSdf, frame.outerRange, COLOR_VIA_OUTER, 1.5);
      this.drawDrillRange(res.viasSdf, frame.drillRange, this.viaDrillMaxRadius, zoomPxPerMm);
    }
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.canvas.removeEventListener('webglcontextlost', this.onContextLostHandler);
    this.canvas.removeEventListener('webglcontextrestored', this.onContextRestoredHandler);

    if (this.res && !this.contextLost) {
      this.deleteGlResources(this.res);
    }
    this.res = null;
    this.staticScene = null;
    this.dynamicFrame = null;
    this.activePours = null;
  }

  private deleteGlResources(r: GlResources): void {
    const gl = this.gl;
    gl.deleteProgram(r.poly.program);
    gl.deleteProgram(r.sdf.program);
    gl.deleteProgram(r.blit.program);
    gl.deleteVertexArray(r.blitVao);
    gl.deleteVertexArray(r.staticPolyVao);
    gl.deleteVertexArray(r.staticSdf.vao);
    gl.deleteVertexArray(r.pourPolyVao);
    gl.deleteVertexArray(r.tracksSdf.vao);
    gl.deleteVertexArray(r.viasSdf.vao);
    gl.deleteBuffer(r.quadVbo);
    gl.deleteBuffer(r.staticPolyVbo);
    gl.deleteBuffer(r.staticPolyIbo);
    gl.deleteBuffer(r.staticSdf.vbo);
    gl.deleteBuffer(r.pourPolyVbo.buffer);
    gl.deleteBuffer(r.pourPolyIbo.buffer);
    gl.deleteBuffer(r.tracksSdf.vbo);
    gl.deleteBuffer(r.viasSdf.vbo);
    if (r.msaaFbo !== null) {
      gl.deleteFramebuffer(r.msaaFbo);
    }
    if (r.msaaRb !== null) {
      gl.deleteRenderbuffer(r.msaaRb);
    }
    gl.deleteFramebuffer(r.resolveFbo);
    gl.deleteTexture(r.resolveTex);
  }

  private orderedRenderLayerIds(
    ranges: readonly { readonly layerId: number }[],
  ): readonly number[] {
    let extra: number[] | null = null;
    for (const r of ranges) {
      if (!this.layerColors.has(r.layerId)) {
        if (!extra) extra = [];
        if (!extra.includes(r.layerId)) {
          extra.push(r.layerId);
        }
      }
    }
    if (!extra) {
      return this.bottomToTopLayerIds;
    }
    extra.reverse();
    return [...extra, ...this.bottomToTopLayerIds];
  }

  private isLayerVisible(layerId: number): boolean {
    return isLayerVisible(this.visibility, layerId);
  }

  private initGlResources(): void {
    const gl = this.gl;

    const polyProg = linkProgram(gl, POLY_VERTEX_SHADER, POLY_FRAGMENT_SHADER);
    const poly: PolyProgram = {
      program: polyProg,
      uPanMm: requireUniform(gl, polyProg, 'u_pan_mm'),
      uZoomPxPerMm: requireUniform(gl, polyProg, 'u_zoom_px_per_mm'),
      uViewportPx: requireUniform(gl, polyProg, 'u_viewport_px'),
      uColor: requireUniform(gl, polyProg, 'u_color'),
    };

    const sdfProg = linkProgram(gl, SDF_VERTEX_SHADER, SDF_FRAGMENT_SHADER);
    const sdf: SdfProgram = {
      program: sdfProg,
      uPanMm: requireUniform(gl, sdfProg, 'u_pan_mm'),
      uZoomPxPerMm: requireUniform(gl, sdfProg, 'u_zoom_px_per_mm'),
      uViewportPx: requireUniform(gl, sdfProg, 'u_viewport_px'),
      uMinWidthPx: requireUniform(gl, sdfProg, 'u_min_width_px'),
      uPxMm: requireUniform(gl, sdfProg, 'u_px_mm'),
      uColor: requireUniform(gl, sdfProg, 'u_color'),
    };

    const blitProg = linkProgram(gl, BLIT_VERTEX_SHADER, BLIT_FRAGMENT_SHADER);
    const blit: BlitProgram = {
      program: blitProg,
      uTex: requireUniform(gl, blitProg, 'u_tex'),
      uAlpha: requireUniform(gl, blitProg, 'u_alpha'),
    };

    const createBuf = (): WebGLBuffer => {
      const b = gl.createBuffer();
      if (!b) throw new Error('Failed to create WebGLBuffer');
      return b;
    };

    const quadVbo = createBuf();
    gl.bindBuffer(gl.ARRAY_BUFFER, quadVbo);
    gl.bufferData(gl.ARRAY_BUFFER, QUAD_VERTS, gl.STATIC_DRAW);

    const blitVao = gl.createVertexArray();
    if (!blitVao) throw new Error('Failed to create BLIT VAO');

    const createSdfBinding = (): SdfBufferBinding => {
      const vbo = createBuf();
      return { vao: createSdfVao(gl, quadVbo, vbo), vbo };
    };

    const staticPolyVbo = createBuf();
    const staticPolyIbo = createBuf();
    const staticPolyVao = createPolyVao(gl, staticPolyVbo, staticPolyIbo);

    const staticSdf = createSdfBinding();

    const pourPolyVbo: DynamicBuffer = { buffer: createBuf(), capacityBytes: 0 };
    const pourPolyIbo: DynamicBuffer = { buffer: createBuf(), capacityBytes: 0 };
    const pourPolyVao = createPolyVao(gl, pourPolyVbo.buffer, pourPolyIbo.buffer);

    const tracksSdf: DynamicSdfBufferBinding = { ...createSdfBinding(), capacityBytes: 0 };
    const viasSdf: DynamicSdfBufferBinding = { ...createSdfBinding(), capacityBytes: 0 };

    const rawMaxSamples = Number(gl.getParameter(gl.MAX_SAMPLES));
    const maxSamples =
      Number.isFinite(rawMaxSamples) && rawMaxSamples > 0
        ? Math.min(4, Math.trunc(rawMaxSamples))
        : 0;
    const rawMaxTextureSize = Number(gl.getParameter(gl.MAX_TEXTURE_SIZE));
    const maxTextureSize =
      Number.isFinite(rawMaxTextureSize) && rawMaxTextureSize > 0 ? rawMaxTextureSize : 4096;

    const msaaFbo = maxSamples > 0 ? gl.createFramebuffer() : null;
    const msaaRb = maxSamples > 0 ? gl.createRenderbuffer() : null;
    const resolveFbo = gl.createFramebuffer();
    const resolveTex = gl.createTexture();
    if ((maxSamples > 0 && (!msaaFbo || !msaaRb)) || !resolveFbo || !resolveTex) {
      throw new Error('Failed to allocate offscreen FBO resources');
    }

    gl.bindTexture(gl.TEXTURE_2D, resolveTex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

    const nextRes: GlResources = {
      poly,
      sdf,
      blit,
      quadVbo,
      blitVao,
      staticPolyVao,
      staticPolyVbo,
      staticPolyIbo,
      staticSdf,
      pourPolyVao,
      pourPolyVbo,
      pourPolyIbo,
      tracksSdf,
      viasSdf,
      msaaFbo,
      msaaRb,
      resolveFbo,
      resolveTex,
      fboWidth: 0,
      fboHeight: 0,
      maxSamples,
      maxTextureSize,
    };

    this.res = nextRes;
    try {
      this.ensureOffscreenFboSize();
    } catch (err) {
      this.res = null;
      this.deleteGlResources(nextRes);
      throw err;
    }
  }

  private ensureOffscreenFboSize(): void {
    if (!this.res || this.contextLost || this.gl.isContextLost()) return;
    const res = this.res;
    if (res.fboWidth === this.backingWidth && res.fboHeight === this.backingHeight) {
      return;
    }

    const gl = this.gl;
    const w = this.backingWidth;
    const h = this.backingHeight;

    if (res.maxSamples > 0 && res.msaaFbo !== null && res.msaaRb !== null) {
      gl.bindRenderbuffer(gl.RENDERBUFFER, res.msaaRb);
      gl.renderbufferStorageMultisample(gl.RENDERBUFFER, res.maxSamples, gl.RGBA8, w, h);
      gl.bindFramebuffer(gl.FRAMEBUFFER, res.msaaFbo);
      gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, res.msaaRb);
      const msaaStatus = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
      if (msaaStatus !== gl.FRAMEBUFFER_COMPLETE) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
        throw new Error(`MSAA framebuffer incomplete (status 0x${msaaStatus.toString(16)})`);
      }
    }

    gl.bindTexture(gl.TEXTURE_2D, res.resolveTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, res.resolveFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, res.resolveTex, 0);
    const resolveStatus = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
    if (resolveStatus !== gl.FRAMEBUFFER_COMPLETE) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      throw new Error(`Resolve framebuffer incomplete (status 0x${resolveStatus.toString(16)})`);
    }

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    res.fboWidth = w;
    res.fboHeight = h;
  }

  private reuploadAllRetainedBuffers(): void {
    this.uploadStaticBuffers();
    this.uploadDynamicBuffers();
    this.uploadPourBuffers();
  }

  private uploadStaticBuffers(): void {
    if (!this.res || this.contextLost) return;
    const gl = this.gl;
    const scene = this.staticScene;

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.staticPolyVbo);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      scene ? scene.polyVertices : new Float32Array(0),
      gl.STATIC_DRAW,
    );

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, this.res.staticPolyIbo);
    gl.bufferData(
      gl.ELEMENT_ARRAY_BUFFER,
      scene ? scene.polyIndices : new Uint32Array(0),
      gl.STATIC_DRAW,
    );

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.staticSdf.vbo);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      scene ? scene.sdfInstances : new Float32Array(0),
      gl.STATIC_DRAW,
    );
  }

  private uploadDynamicBuffer(
    target: number,
    buffer: WebGLBuffer,
    state: { capacityBytes: number },
    data: ArrayBufferView | null,
  ): void {
    const gl = this.gl;
    gl.bindBuffer(target, buffer);
    if (data === null) {
      gl.bufferData(target, new Uint8Array(0), gl.DYNAMIC_DRAW);
      state.capacityBytes = 0;
      return;
    }
    if (data.byteLength === 0) {
      return;
    }
    if (data.byteLength <= state.capacityBytes) {
      gl.bufferSubData(target, 0, data);
    } else {
      gl.bufferData(target, data, gl.DYNAMIC_DRAW);
      state.capacityBytes = data.byteLength;
    }
  }

  private uploadDynamicBuffers(): void {
    if (!this.res || this.contextLost) return;
    const gl = this.gl;
    const frame = this.dynamicFrame;

    this.uploadDynamicBuffer(
      gl.ARRAY_BUFFER,
      this.res.tracksSdf.vbo,
      this.res.tracksSdf,
      frame ? frame.tracksBuffer : null,
    );
    this.uploadDynamicBuffer(
      gl.ARRAY_BUFFER,
      this.res.viasSdf.vbo,
      this.res.viasSdf,
      frame ? frame.viasBuffer : null,
    );
  }

  private uploadPourBuffers(): void {
    if (!this.res || this.contextLost) return;
    const gl = this.gl;
    const pours = this.activePours;

    this.uploadDynamicBuffer(
      gl.ARRAY_BUFFER,
      this.res.pourPolyVbo.buffer,
      this.res.pourPolyVbo,
      pours ? pours.vertices : null,
    );
    this.uploadDynamicBuffer(
      gl.ELEMENT_ARRAY_BUFFER,
      this.res.pourPolyIbo.buffer,
      this.res.pourPolyIbo,
      pours ? pours.indices : null,
    );
  }

  private drawPolyRange(vao: WebGLVertexArrayObject, range: IndexRange, color: Rgba): void {
    if (!this.res || range.indexCount === 0) return;
    const gl = this.gl;
    const p = this.res.poly;

    gl.useProgram(p.program);
    gl.uniform4f(p.uColor, color[0], color[1], color[2], color[3]);

    gl.bindVertexArray(vao);
    gl.drawElements(gl.TRIANGLES, range.indexCount, gl.UNSIGNED_INT, range.indexOffset * 4);
    gl.bindVertexArray(null);
  }

  private drawSdfRange(
    binding: SdfBufferBinding,
    range: InstanceRange,
    color: Rgba,
    minWidthPx: number,
  ): void {
    if (!this.res || range.count === 0) return;
    const gl = this.gl;
    const s = this.res.sdf;

    gl.useProgram(s.program);
    gl.uniform1f(s.uMinWidthPx, minWidthPx);
    gl.uniform4f(s.uColor, color[0], color[1], color[2], color[3]);

    gl.bindVertexArray(binding.vao);
    // Offset instance attribute pointers for non-zero base instance in WebGL2.
    const baseByteOffset = range.offset * SDF_STRIDE_BYTES;
    gl.bindBuffer(gl.ARRAY_BUFFER, binding.vbo);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, baseByteOffset);
    gl.vertexAttribPointer(2, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, baseByteOffset + 16);

    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, range.count);
    gl.bindVertexArray(null);
  }

  private drawDrillRange(
    binding: SdfBufferBinding,
    range: InstanceRange,
    maxRadiusMm: number,
    zoomPxPerMm: number,
  ): void {
    if (!this.res || range.count === 0) return;
    if (maxRadiusMm * zoomPxPerMm < MIN_VISIBLE_DRILL_RADIUS_PX) {
      return;
    }
    this.drawSdfRange(binding, range, COLOR_DRILL, 0.0);
  }

  private renderIntoMsaaAndBlit(alpha: number, drawFullOpacity: () => void): void {
    if (!this.res) return;
    const gl = this.gl;
    const res = this.res;

    if (res.msaaFbo !== null && res.maxSamples > 0) {
      // 1. Render full-opacity layer into reusable MSAA FBO
      gl.bindFramebuffer(gl.FRAMEBUFFER, res.msaaFbo);
      gl.viewport(0, 0, this.backingWidth, this.backingHeight);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT);
      drawFullOpacity();

      // 2. Resolve MSAA renderbuffer -> RGBA8 texture
      gl.bindFramebuffer(gl.READ_FRAMEBUFFER, res.msaaFbo);
      gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, res.resolveFbo);
      gl.blitFramebuffer(
        0,
        0,
        this.backingWidth,
        this.backingHeight,
        0,
        0,
        this.backingWidth,
        this.backingHeight,
        gl.COLOR_BUFFER_BIT,
        gl.NEAREST,
      );
    } else {
      // MAX_SAMPLES === 0: bypass MSAA renderbuffer and draw directly into resolveFbo
      gl.bindFramebuffer(gl.FRAMEBUFFER, res.resolveFbo);
      gl.viewport(0, 0, this.backingWidth, this.backingHeight);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT);
      drawFullOpacity();
    }

    // 3. Premultiplied alpha composite onto default framebuffer
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, this.backingWidth, this.backingHeight);
    gl.useProgram(res.blit.program);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, res.resolveTex);
    gl.uniform1i(res.blit.uTex, 0);
    gl.uniform1f(res.blit.uAlpha, alpha);

    gl.bindVertexArray(res.blitVao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.bindVertexArray(null);
  }
}
