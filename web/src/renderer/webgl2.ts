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

const SDF_STRIDE_BYTES = 8 * 4;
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

interface GlResources {
  poly: PolyProgram;
  sdf: SdfProgram;
  blit: BlitProgram;
  quadVbo: WebGLBuffer;
  blitVao: WebGLVertexArrayObject;
  staticPolyVao: WebGLVertexArrayObject;
  staticPolyVbo: WebGLBuffer;
  staticPolyIbo: WebGLBuffer;
  staticSdfVao: WebGLVertexArrayObject;
  staticSdfVbo: WebGLBuffer;
  pourPolyVao: WebGLVertexArrayObject;
  pourPolyVbo: WebGLBuffer;
  pourPolyIbo: WebGLBuffer;
  tracksSdfVao: WebGLVertexArrayObject;
  tracksSdfVbo: WebGLBuffer;
  viasSdfVao: WebGLVertexArrayObject;
  viasSdfVbo: WebGLBuffer;
  msaaFbo: WebGLFramebuffer;
  msaaRb: WebGLRenderbuffer;
  resolveFbo: WebGLFramebuffer;
  resolveTex: WebGLTexture;
  fboWidth: number;
  fboHeight: number;
  maxSamples: number;
  maxTextureSize: number;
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

    canvas.addEventListener('webglcontextlost', this.onContextLostHandler);
    canvas.addEventListener('webglcontextrestored', this.onContextRestoredHandler);

    this.initGlResources();
  }

  setStaticBoard(scene: StaticBoardScene | null): void {
    this.staticScene = scene;
    this.dynamicFrame = null;
    this.activePours = null;
    this.layerColors.clear();
    this.bottomToTopLayerIds = [];

    if (scene) {
      for (const layer of scene.layers) {
        this.layerColors.set(layer.id, parseHexRgb(layer.color));
      }
      // `scene.layers` is top-to-bottom stackup order; render bottom-to-top.
      this.bottomToTopLayerIds = [...scene.layers].reverse().map((l) => l.id);
    }

    this.uploadStaticBuffers();
    this.uploadPourBuffers();
  }

  setFrame(frame: DynamicFrameScene | null): void {
    this.dynamicFrame = frame;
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
    const panXMm = (this.camera.panXNm - scene.originNm[0]) * 1e-6;
    const panYMm = (this.camera.panYNm - scene.originNm[1]) * 1e-6;
    const zoomPxPerMm = this.camera.zoomPxPerNm * 1e6;
    const pxMm = 1.0 / (zoomPxPerMm * this.dpr);

    const vis = this.visibility;

    // ── Stage 1: Board Substrate, Board Outline, interior cutouts ──────────────
    if (vis.outline) {
      this.drawPolyRange(
        res.staticPolyVao,
        scene.substrate,
        COLOR_SUBSTRATE,
        panXMm,
        panYMm,
        zoomPxPerMm,
      );
      this.drawSdfRange(
        res.staticSdfVao,
        scene.outlineStrokes,
        COLOR_OUTLINE,
        1.5,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
      this.drawPolyRange(
        res.staticPolyVao,
        scene.cutouts,
        COLOR_BACKDROP,
        panXMm,
        panYMm,
        zoomPxPerMm,
      );
      this.drawSdfRange(
        res.staticSdfVao,
        scene.cutoutStrokes,
        COLOR_OUTLINE,
        1.3,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
    }

    // ── Stage 2: Filled Copper Zones (bottom-to-top, 4x MSAA FBO composite) ──
    if (vis.pours && this.activePours && this.activePours.ranges.length > 0) {
      for (const layerId of this.bottomToTopLayerIds) {
        if (!this.isLayerVisible(layerId)) continue;
        const pourRange = this.activePours.ranges.find((r) => r.layerId === layerId);
        if (!pourRange || pourRange.indexCount === 0) continue;

        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.renderIntoMsaaAndBlit(ALPHA_POUR, () => {
          this.drawPolyRange(
            res.pourPolyVao,
            pourRange,
            [rgb[0], rgb[1], rgb[2], 1.0],
            panXMm,
            panYMm,
            zoomPxPerMm,
          );
        });
      }
    }

    // ── Stage 3: Keepouts ────────────────────────────────────────────────────
    if (vis.keepouts) {
      if (scene.keepoutFills.indexCount > 0) {
        this.renderIntoMsaaAndBlit(COLOR_KEEPOUT_FILL[3], () => {
          this.drawPolyRange(
            res.staticPolyVao,
            scene.keepoutFills,
            [COLOR_KEEPOUT_FILL[0], COLOR_KEEPOUT_FILL[1], COLOR_KEEPOUT_FILL[2], 1.0],
            panXMm,
            panYMm,
            zoomPxPerMm,
          );
        });
      }
      this.drawSdfRange(
        res.staticSdfVao,
        scene.keepoutStrokes,
        COLOR_KEEPOUT_STROKE,
        1.0,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
    }

    // ── Stage 4: Round-capped tracks (bottom-to-top, 4x MSAA FBO composite) ──
    const frame = this.dynamicFrame;
    if (frame && frame.trackRanges.length > 0) {
      for (const layerId of this.bottomToTopLayerIds) {
        if (!this.isLayerVisible(layerId)) continue;
        const trackRange = frame.trackRanges.find((r) => r.layerId === layerId);
        if (!trackRange || trackRange.count === 0) continue;

        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.renderIntoMsaaAndBlit(ALPHA_TRACK, () => {
          this.drawSdfRange(
            res.tracksSdfVao,
            trackRange,
            [rgb[0], rgb[1], rgb[2], 1.0],
            1.0,
            panXMm,
            panYMm,
            zoomPxPerMm,
            pxMm,
          );
        });
      }
    }

    // ── Stage 5: Pads (SMD by layer, THT/NPTH, multiLayerPads, drills) ───────
    if (vis.pads) {
      for (const layerId of this.bottomToTopLayerIds) {
        if (!this.isLayerVisible(layerId)) continue;
        const smdRange = scene.smdPadsByLayer.find((r) => r.layerId === layerId);
        if (!smdRange || smdRange.count === 0) continue;
        const rgb = this.layerColors.get(layerId) ?? FALLBACK_LAYER_RGB;
        this.drawSdfRange(
          res.staticSdfVao,
          smdRange,
          [rgb[0], rgb[1], rgb[2], ALPHA_PAD],
          1.0,
          panXMm,
          panYMm,
          zoomPxPerMm,
          pxMm,
        );
      }

      this.drawSdfRange(
        res.staticSdfVao,
        scene.thtPads,
        COLOR_THT_PAD,
        1.0,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );

      for (const bucket of scene.multiLayerPads) {
        if (bucket.count === 0) continue;
        if (!isMultiLayerPadVisible(vis, bucket.layerIds)) continue;
        this.drawSdfRange(
          res.staticSdfVao,
          bucket,
          COLOR_THT_PAD,
          1.0,
          panXMm,
          panYMm,
          zoomPxPerMm,
          pxMm,
        );
      }

      this.drawSdfRange(
        res.staticSdfVao,
        scene.padDrills,
        COLOR_DRILL,
        1.5,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
    }

    // ── Stage 6: Through-Vias (outer ring #e2e8f0, drill #0f172a) ────────────
    if (vis.vias && frame) {
      this.drawSdfRange(
        res.viasSdfVao,
        frame.outerRange,
        COLOR_VIA_OUTER,
        1.5,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
      this.drawSdfRange(
        res.viasSdfVao,
        frame.drillRange,
        COLOR_DRILL,
        1.5,
        panXMm,
        panYMm,
        zoomPxPerMm,
        pxMm,
      );
    }
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.canvas.removeEventListener('webglcontextlost', this.onContextLostHandler);
    this.canvas.removeEventListener('webglcontextrestored', this.onContextRestoredHandler);

    if (this.res && !this.contextLost) {
      const gl = this.gl;
      const r = this.res;
      gl.deleteProgram(r.poly.program);
      gl.deleteProgram(r.sdf.program);
      gl.deleteProgram(r.blit.program);
      gl.deleteVertexArray(r.blitVao);
      gl.deleteVertexArray(r.staticPolyVao);
      gl.deleteVertexArray(r.staticSdfVao);
      gl.deleteVertexArray(r.pourPolyVao);
      gl.deleteVertexArray(r.tracksSdfVao);
      gl.deleteVertexArray(r.viasSdfVao);
      gl.deleteBuffer(r.quadVbo);
      gl.deleteBuffer(r.staticPolyVbo);
      gl.deleteBuffer(r.staticPolyIbo);
      gl.deleteBuffer(r.staticSdfVbo);
      gl.deleteBuffer(r.pourPolyVbo);
      gl.deleteBuffer(r.pourPolyIbo);
      gl.deleteBuffer(r.tracksSdfVbo);
      gl.deleteBuffer(r.viasSdfVbo);
      gl.deleteFramebuffer(r.msaaFbo);
      gl.deleteRenderbuffer(r.msaaRb);
      gl.deleteFramebuffer(r.resolveFbo);
      gl.deleteTexture(r.resolveTex);
    }
    this.res = null;
    this.staticScene = null;
    this.dynamicFrame = null;
    this.activePours = null;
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

    const staticPolyVbo = createBuf();
    const staticPolyIbo = createBuf();
    const staticPolyVao = createPolyVao(gl, staticPolyVbo, staticPolyIbo);

    const staticSdfVbo = createBuf();
    const staticSdfVao = createSdfVao(gl, quadVbo, staticSdfVbo);

    const pourPolyVbo = createBuf();
    const pourPolyIbo = createBuf();
    const pourPolyVao = createPolyVao(gl, pourPolyVbo, pourPolyIbo);

    const tracksSdfVbo = createBuf();
    const tracksSdfVao = createSdfVao(gl, quadVbo, tracksSdfVbo);

    const viasSdfVbo = createBuf();
    const viasSdfVao = createSdfVao(gl, quadVbo, viasSdfVbo);

    const msaaFbo = gl.createFramebuffer();
    const msaaRb = gl.createRenderbuffer();
    const resolveFbo = gl.createFramebuffer();
    const resolveTex = gl.createTexture();
    if (!msaaFbo || !msaaRb || !resolveFbo || !resolveTex) {
      throw new Error('Failed to allocate offscreen FBO resources');
    }

    gl.bindTexture(gl.TEXTURE_2D, resolveTex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

    const maxSamples = Math.min(4, Number(gl.getParameter(gl.MAX_SAMPLES)) || 1);
    const maxTextureSize = Number(gl.getParameter(gl.MAX_TEXTURE_SIZE)) || 4096;

    this.res = {
      poly,
      sdf,
      blit,
      quadVbo,
      blitVao,
      staticPolyVao,
      staticPolyVbo,
      staticPolyIbo,
      staticSdfVao,
      staticSdfVbo,
      pourPolyVao,
      pourPolyVbo,
      pourPolyIbo,
      tracksSdfVao,
      tracksSdfVbo,
      viasSdfVao,
      viasSdfVbo,
      msaaFbo,
      msaaRb,
      resolveFbo,
      resolveTex,
      fboWidth: 0,
      fboHeight: 0,
      maxSamples,
      maxTextureSize,
    };

    this.ensureOffscreenFboSize();
  }

  private ensureOffscreenFboSize(): void {
    if (!this.res || this.contextLost) return;
    const res = this.res;
    if (res.fboWidth === this.backingWidth && res.fboHeight === this.backingHeight) {
      return;
    }

    const gl = this.gl;
    const w = this.backingWidth;
    const h = this.backingHeight;

    gl.bindRenderbuffer(gl.RENDERBUFFER, res.msaaRb);
    gl.renderbufferStorageMultisample(gl.RENDERBUFFER, res.maxSamples, gl.RGBA8, w, h);
    gl.bindFramebuffer(gl.FRAMEBUFFER, res.msaaFbo);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, res.msaaRb);

    gl.bindTexture(gl.TEXTURE_2D, res.resolveTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, res.resolveFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, res.resolveTex, 0);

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

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.staticSdfVbo);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      scene ? scene.sdfInstances : new Float32Array(0),
      gl.STATIC_DRAW,
    );
  }

  private uploadDynamicBuffers(): void {
    if (!this.res || this.contextLost) return;
    const gl = this.gl;
    const frame = this.dynamicFrame;

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.tracksSdfVbo);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      frame ? frame.tracksBuffer : new Float32Array(0),
      gl.DYNAMIC_DRAW,
    );

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.viasSdfVbo);
    gl.bufferData(gl.ARRAY_BUFFER, frame ? frame.viasBuffer : new Float32Array(0), gl.DYNAMIC_DRAW);
  }

  private uploadPourBuffers(): void {
    if (!this.res || this.contextLost) return;
    const gl = this.gl;
    const pours = this.activePours;

    gl.bindBuffer(gl.ARRAY_BUFFER, this.res.pourPolyVbo);
    gl.bufferData(gl.ARRAY_BUFFER, pours ? pours.vertices : new Float32Array(0), gl.DYNAMIC_DRAW);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, this.res.pourPolyIbo);
    gl.bufferData(
      gl.ELEMENT_ARRAY_BUFFER,
      pours ? pours.indices : new Uint32Array(0),
      gl.DYNAMIC_DRAW,
    );
  }

  private drawPolyRange(
    vao: WebGLVertexArrayObject,
    range: IndexRange,
    color: Rgba,
    panXMm: number,
    panYMm: number,
    zoomPxPerMm: number,
  ): void {
    if (!this.res || range.indexCount === 0) return;
    const gl = this.gl;
    const p = this.res.poly;

    gl.useProgram(p.program);
    gl.uniform2f(p.uPanMm, panXMm, panYMm);
    gl.uniform1f(p.uZoomPxPerMm, zoomPxPerMm);
    gl.uniform2f(p.uViewportPx, this.cssWidth, this.cssHeight);
    gl.uniform4f(p.uColor, color[0], color[1], color[2], color[3]);

    gl.bindVertexArray(vao);
    gl.drawElements(gl.TRIANGLES, range.indexCount, gl.UNSIGNED_INT, range.indexOffset * 4);
    gl.bindVertexArray(null);
  }

  private drawSdfRange(
    vao: WebGLVertexArrayObject,
    range: InstanceRange,
    color: Rgba,
    minWidthPx: number,
    panXMm: number,
    panYMm: number,
    zoomPxPerMm: number,
    pxMm: number,
  ): void {
    if (!this.res || range.count === 0) return;
    const gl = this.gl;
    const s = this.res.sdf;

    gl.useProgram(s.program);
    gl.uniform2f(s.uPanMm, panXMm, panYMm);
    gl.uniform1f(s.uZoomPxPerMm, zoomPxPerMm);
    gl.uniform2f(s.uViewportPx, this.cssWidth, this.cssHeight);
    gl.uniform1f(s.uMinWidthPx, minWidthPx);
    gl.uniform1f(s.uPxMm, pxMm);
    gl.uniform4f(s.uColor, color[0], color[1], color[2], color[3]);

    gl.bindVertexArray(vao);
    // Offset instance attribute pointers for non-zero base instance in WebGL2.
    const instVbo =
      vao === this.res.staticSdfVao
        ? this.res.staticSdfVbo
        : vao === this.res.tracksSdfVao
          ? this.res.tracksSdfVbo
          : this.res.viasSdfVbo;
    const baseByteOffset = range.offset * SDF_STRIDE_BYTES;
    gl.bindBuffer(gl.ARRAY_BUFFER, instVbo);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, baseByteOffset);
    gl.vertexAttribPointer(2, 4, gl.FLOAT, false, SDF_STRIDE_BYTES, baseByteOffset + 16);

    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, range.count);
    gl.bindVertexArray(null);
  }

  private renderIntoMsaaAndBlit(alpha: number, drawFullOpacity: () => void): void {
    if (!this.res) return;
    const gl = this.gl;
    const res = this.res;

    // 1. Render full-opacity layer into reusable 4x MSAA FBO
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
