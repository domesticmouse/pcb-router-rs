import { describe, expect, it } from 'vitest';
import { createVisibility, toggleLayer, toggleOverlay } from '../state/visibility.ts';
import { SDF_VERTEX_SHADER } from './shaders.ts';
import type { DynamicFrameScene, StaticBoardScene } from './types.ts';
import { WebGL2BoardRenderer } from './webgl2.ts';

interface RecordedSdfDraw {
  readonly vbo: object | null;
  readonly baseByteOffset: number;
  readonly count: number;
  readonly minWidthPx: number;
  readonly color: readonly [number, number, number, number];
}

interface RecordedPolyDraw {
  readonly vao: object | null;
  readonly count: number;
  readonly byteOffset: number;
  readonly color: readonly [number, number, number, number];
}

interface RecordedBufferUpload {
  readonly op: 'bufferData' | 'bufferSubData';
  readonly target: number;
  readonly buffer: object | null;
  readonly byteLength: number;
  readonly usage?: number;
}

interface MockGlOptions {
  readonly maxSamples?: number;
  readonly msaaFboStatus?: number;
  readonly resolveFboStatus?: number;
  readonly failShaderCompile?: boolean;
}

const GL_CONSTS = {
  VERTEX_SHADER: 0x8b31,
  FRAGMENT_SHADER: 0x8b30,
  COMPILE_STATUS: 0x8b81,
  LINK_STATUS: 0x8b82,
  ARRAY_BUFFER: 0x8892,
  ELEMENT_ARRAY_BUFFER: 0x8893,
  STATIC_DRAW: 0x88e4,
  DYNAMIC_DRAW: 0x88e8,
  FLOAT: 0x1406,
  UNSIGNED_INT: 0x1405,
  UNSIGNED_BYTE: 0x1401,
  TRIANGLES: 0x0004,
  TRIANGLE_STRIP: 0x0005,
  TEXTURE_2D: 0x0de1,
  TEXTURE0: 0x84c0,
  TEXTURE_MIN_FILTER: 0x2801,
  TEXTURE_MAG_FILTER: 0x2800,
  TEXTURE_WRAP_S: 0x2802,
  TEXTURE_WRAP_T: 0x2803,
  NEAREST: 0x2600,
  CLAMP_TO_EDGE: 0x812f,
  RGBA: 0x1908,
  RGBA8: 0x8058,
  FRAMEBUFFER: 0x8d40,
  READ_FRAMEBUFFER: 0x8ca8,
  DRAW_FRAMEBUFFER: 0x8ca9,
  RENDERBUFFER: 0x8d41,
  COLOR_ATTACHMENT0: 0x8ce0,
  FRAMEBUFFER_COMPLETE: 0x8cd5,
  FRAMEBUFFER_INCOMPLETE_ATTACHMENT: 0x8cd6,
  COLOR_BUFFER_BIT: 0x4000,
  DEPTH_TEST: 0x0b71,
  CULL_FACE: 0x0b44,
  BLEND: 0x0be2,
  ONE: 1,
  ONE_MINUS_SRC_ALPHA: 0x0303,
  MAX_SAMPLES: 0x8d57,
  MAX_TEXTURE_SIZE: 0x0d33,
} as const;

function createMockGlAndCanvas(options: MockGlOptions = {}) {
  const maxSamples = options.maxSamples ?? 4;
  const msaaFboStatus = options.msaaFboStatus ?? GL_CONSTS.FRAMEBUFFER_COMPLETE;
  const resolveFboStatus = options.resolveFboStatus ?? GL_CONSTS.FRAMEBUFFER_COMPLETE;

  let nextId = 1;
  const makeHandle = (kind: string) => ({ kind, id: nextId++ });

  let currentProgram: object | null = null;
  let currentVao: object | null = null;
  let currentArrayBuffer: object | null = null;
  let currentElementArrayBuffer: object | null = null;
  let currentFbo: object | null = null;
  let currentMinWidthPx = -1;
  let currentColor: readonly [number, number, number, number] = [0, 0, 0, 0];
  let inst1Offset = 0;

  const uniformNames = new Map<object, string>();
  const uniformPrograms = new Map<object, object>();
  const uniformCalls: Array<{ readonly program: object; readonly name: string }> = [];
  const createdFbos: Array<{ kind: string; id: number }> = [];
  const fboAttachments = new Map<object, 'msaa' | 'resolve'>();

  const sdfDraws: RecordedSdfDraw[] = [];
  const polyDraws: RecordedPolyDraw[] = [];
  const bufferUploads: RecordedBufferUpload[] = [];
  const checkedFbos: Array<'msaa' | 'resolve' | 'unknown'> = [];
  const boundDrawFbos: Array<object | null> = [];
  let multisampleCalls = 0;
  let blitCalls = 0;
  let deletedNullCount = 0;

  const gl = {
    ...GL_CONSTS,
    isContextLost: () => false,
    getParameter: (pname: number): number => {
      if (pname === GL_CONSTS.MAX_SAMPLES) return maxSamples;
      if (pname === GL_CONSTS.MAX_TEXTURE_SIZE) return 4096;
      return 0;
    },
    createShader: () => makeHandle('shader'),
    shaderSource: () => {},
    compileShader: () => {},
    getShaderParameter: (_shader: object, pname: number) =>
      pname === GL_CONSTS.COMPILE_STATUS ? !options.failShaderCompile : true,
    getShaderInfoLog: () => (options.failShaderCompile ? 'mock compile error' : ''),
    deleteShader: () => {},
    createProgram: () => makeHandle('program'),
    attachShader: () => {},
    linkProgram: () => {},
    getProgramParameter: () => true,
    getProgramInfoLog: () => '',
    deleteProgram: (p: object | null) => {
      if (p === null) deletedNullCount++;
    },
    getUniformLocation: (prog: object, name: string) => {
      const loc = makeHandle(`uniform:${name}`);
      uniformNames.set(loc, name);
      uniformPrograms.set(loc, prog);
      return loc;
    },
    createVertexArray: () => makeHandle('vao'),
    bindVertexArray: (vao: object | null) => {
      currentVao = vao;
    },
    deleteVertexArray: (v: object | null) => {
      if (v === null) deletedNullCount++;
    },
    createBuffer: () => makeHandle('buffer'),
    bindBuffer: (target: number, buf: object | null) => {
      if (target === GL_CONSTS.ARRAY_BUFFER) {
        currentArrayBuffer = buf;
      } else if (target === GL_CONSTS.ELEMENT_ARRAY_BUFFER) {
        currentElementArrayBuffer = buf;
      }
    },
    bufferData: (target: number, data: ArrayBufferView | number | null, usage: number) => {
      const buffer =
        target === GL_CONSTS.ELEMENT_ARRAY_BUFFER ? currentElementArrayBuffer : currentArrayBuffer;
      const byteLength =
        typeof data === 'number' ? data : data && 'byteLength' in data ? data.byteLength : 0;
      bufferUploads.push({ op: 'bufferData', target, buffer, byteLength, usage });
    },
    bufferSubData: (target: number, _offset: number, data: ArrayBufferView) => {
      const buffer =
        target === GL_CONSTS.ELEMENT_ARRAY_BUFFER ? currentElementArrayBuffer : currentArrayBuffer;
      bufferUploads.push({ op: 'bufferSubData', target, buffer, byteLength: data.byteLength });
    },
    deleteBuffer: (b: object | null) => {
      if (b === null) deletedNullCount++;
    },
    enableVertexAttribArray: () => {},
    vertexAttribPointer: (
      index: number,
      _size: number,
      _type: number,
      _norm: boolean,
      _stride: number,
      offset: number,
    ) => {
      if (index === 1) {
        inst1Offset = offset;
      }
    },
    vertexAttribDivisor: () => {},
    createFramebuffer: () => {
      const fbo = makeHandle('fbo');
      createdFbos.push(fbo);
      return fbo;
    },
    bindFramebuffer: (target: number, fbo: object | null) => {
      if (target === GL_CONSTS.FRAMEBUFFER || target === GL_CONSTS.DRAW_FRAMEBUFFER) {
        currentFbo = fbo;
        boundDrawFbos.push(fbo);
      }
    },
    deleteFramebuffer: (f: object | null) => {
      if (f === null) deletedNullCount++;
    },
    createRenderbuffer: () => makeHandle('rb'),
    bindRenderbuffer: () => {},
    renderbufferStorageMultisample: () => {
      multisampleCalls++;
    },
    framebufferRenderbuffer: () => {
      if (currentFbo) fboAttachments.set(currentFbo, 'msaa');
    },
    deleteRenderbuffer: (rb: object | null) => {
      if (rb === null) deletedNullCount++;
    },
    createTexture: () => makeHandle('tex'),
    bindTexture: () => {},
    texParameteri: () => {},
    texImage2D: () => {},
    activeTexture: () => {},
    framebufferTexture2D: () => {
      if (currentFbo) fboAttachments.set(currentFbo, 'resolve');
    },
    deleteTexture: (t: object | null) => {
      if (t === null) deletedNullCount++;
    },
    checkFramebufferStatus: () => {
      const kind = currentFbo ? (fboAttachments.get(currentFbo) ?? 'unknown') : 'unknown';
      checkedFbos.push(kind);
      return kind === 'msaa' ? msaaFboStatus : resolveFboStatus;
    },
    viewport: () => {},
    disable: () => {},
    enable: () => {},
    blendFunc: () => {},
    clearColor: () => {},
    clear: () => {},
    useProgram: (prog: object | null) => {
      currentProgram = prog;
    },
    uniform1i: (loc: object) => {
      const name = uniformNames.get(loc);
      const prog = uniformPrograms.get(loc);
      if (name && prog) uniformCalls.push({ program: prog, name });
    },
    uniform1f: (loc: object, v: number) => {
      const name = uniformNames.get(loc);
      const prog = uniformPrograms.get(loc);
      if (name && prog) uniformCalls.push({ program: prog, name });
      if (name === 'u_min_width_px') {
        currentMinWidthPx = v;
      }
    },
    uniform2f: (loc: object) => {
      const name = uniformNames.get(loc);
      const prog = uniformPrograms.get(loc);
      if (name && prog) uniformCalls.push({ program: prog, name });
    },
    uniform4f: (loc: object, r: number, g: number, b: number, a: number) => {
      const name = uniformNames.get(loc);
      const prog = uniformPrograms.get(loc);
      if (name && prog) uniformCalls.push({ program: prog, name });
      if (name === 'u_color') {
        currentColor = [r, g, b, a];
      }
    },
    drawElements: (_mode: number, count: number, _type: number, byteOffset: number) => {
      polyDraws.push({ vao: currentVao, count, byteOffset, color: currentColor });
    },
    drawArrays: () => {},
    drawArraysInstanced: (_mode: number, _first: number, _vertCount: number, instCount: number) => {
      if (currentProgram) {
        sdfDraws.push({
          vbo: currentArrayBuffer,
          baseByteOffset: inst1Offset,
          count: instCount,
          minWidthPx: currentMinWidthPx,
          color: currentColor,
        });
      }
    },
    blitFramebuffer: () => {
      blitCalls++;
    },
  };

  const listeners = new Map<string, Set<EventListenerOrEventListenerObject>>();
  const canvas = {
    width: 0,
    height: 0,
    getContext: (id: string) => (id === 'webgl2' ? gl : null),
    addEventListener: (type: string, fn: EventListenerOrEventListenerObject) => {
      const set = listeners.get(type) ?? new Set();
      set.add(fn);
      listeners.set(type, set);
    },
    removeEventListener: (type: string, fn: EventListenerOrEventListenerObject) => {
      listeners.get(type)?.delete(fn);
    },
  };

  return {
    canvas: canvas as unknown as HTMLCanvasElement,
    gl,
    listeners,
    sdfDraws,
    polyDraws,
    bufferUploads,
    uniformCalls,
    checkedFbos,
    boundDrawFbos,
    fboAttachments,
    getMultisampleCalls: () => multisampleCalls,
    getBlitCalls: () => blitCalls,
    getDeletedNullCount: () => deletedNullCount,
  };
}

function packCircle(cx: number, cy: number, radiusMm: number): number[] {
  return [cx, cy, radiusMm, 0, 0, 0, 1, 0];
}

function packRoundRect(
  cx: number,
  cy: number,
  halfW: number,
  halfH: number,
  cornerR = Math.min(halfW, halfH),
  cosT = 1,
  sinT = 0,
): number[] {
  return [cx, cy, halfW, halfH, cornerR, cosT, 2, sinT];
}

function packCapsule(x0: number, y0: number, x1: number, y1: number, halfW: number): number[] {
  return [x0, y0, x1, y1, halfW, 0, 0, 0];
}

function makeSceneWithBucketedDrills(): StaticBoardScene {
  // Instances:
  // 0: SMD pad on layer 0
  // 1: THT pad (All)
  // 2: Multi-layer pad [0, 2]
  // 3: Drill for All (radius 0.4 mm)
  // 4: Drill for Single(layer 0) (radius 0.3 mm)
  // 5: Drill for Some([0, 2]) (radius 0.5 mm)
  const sdfInstances = new Float32Array([
    ...packCircle(0, 0, 1.0),
    ...packCircle(2, 0, 1.0),
    ...packCircle(4, 0, 1.0),
    ...packCircle(2, 0, 0.4),
    ...packCircle(0, 0, 0.3),
    ...packCircle(4, 0, 0.5),
  ]);

  return {
    boardName: 'drill_vis_test',
    originNm: [0, 0],
    outlineNm: { minX: -10_000_000, minY: -10_000_000, maxX: 10_000_000, maxY: 10_000_000 },
    layers: [
      { id: 0, name: 'F.Cu', role: 'signal', color: '#ef4444' },
      { id: 1, name: 'In1.Cu', role: 'power', color: '#eab308' },
      { id: 2, name: 'B.Cu', role: 'signal', color: '#3b82f6' },
    ],
    polyVertices: new Float32Array(0),
    polyIndices: new Uint32Array(0),
    substrate: { indexOffset: 0, indexCount: 0 },
    cutouts: { indexOffset: 0, indexCount: 0 },
    keepoutFills: { indexOffset: 0, indexCount: 0 },
    sdfInstances,
    outlineStrokes: { offset: 0, count: 0 },
    cutoutStrokes: { offset: 0, count: 0 },
    keepoutStrokes: { offset: 0, count: 0 },
    smdPadsByLayer: [{ layerId: 0, offset: 0, count: 1 }],
    thtPads: { offset: 1, count: 1 },
    multiLayerPads: [{ layerIds: [0, 2], offset: 2, count: 1 }],
    padDrills: {
      all: { offset: 3, count: 1 },
      byLayer: [{ layerId: 0, offset: 4, count: 1 }],
      multiLayer: [{ layerIds: [0, 2], offset: 5, count: 1 }],
    },
  };
}

describe('WebGL2BoardRenderer hardening', () => {
  it('gates padDrills by LayerSet visibility (All / Single / Some) matching pcb-ui', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);
    const scene = makeSceneWithBucketedDrills();

    renderer.resize(800, 600, 1);
    renderer.setStaticBoard(scene);
    // Zoomed in: 10 px/mm -> smallest drill radius 0.3 mm = 3.0 px >= 0.5 px
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 10e-6 });

    const allOn = createVisibility(scene.layers);
    renderer.setVisibility(allOn);
    env.sdfDraws.length = 0;
    renderer.render();

    const drillOffsetsAllOn = env.sdfDraws
      .filter((d) => d.minWidthPx === 0.0)
      .map((d) => d.baseByteOffset / 32);
    expect(drillOffsetsAllOn).toEqual([4, 3, 5]); // byLayer(0), all, multiLayer([0,2])

    // Hide layer 0 -> Single(0) drill hidden; All and Some([0,2]) remain visible (layer 2 still on)
    const hide0 = toggleLayer(allOn, 0);
    renderer.setVisibility(hide0);
    env.sdfDraws.length = 0;
    renderer.render();
    const drillOffsetsHide0 = env.sdfDraws
      .filter((d) => d.minWidthPx === 0.0)
      .map((d) => d.baseByteOffset / 32);
    expect(drillOffsetsHide0).toEqual([3, 5]);

    // Hide layer 2 as well -> only All drill remains visible
    const hide0And2 = toggleLayer(hide0, 2);
    renderer.setVisibility(hide0And2);
    env.sdfDraws.length = 0;
    renderer.render();
    const drillOffsetsHide0And2 = env.sdfDraws
      .filter((d) => d.minWidthPx === 0.0)
      .map((d) => d.baseByteOffset / 32);
    expect(drillOffsetsHide0And2).toEqual([3]);

    // Hide Pads overlay -> all pad drills hidden
    const padsOff = toggleOverlay(allOn, 'pads');
    renderer.setVisibility(padsOff);
    env.sdfDraws.length = 0;
    renderer.render();
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 0.0)).toHaveLength(0);

    renderer.dispose();
  });

  it('draws drills with minWidthPx = 0.0 when >= 0.5 px and skips drills when < 0.5 px', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);
    const scene = makeSceneWithBucketedDrills();

    const frame: DynamicFrameScene = {
      frameIndex: 0,
      pourRevision: 0,
      tracksBuffer: new Float32Array(0),
      trackRanges: [],
      viasBuffer: new Float32Array([
        ...packCircle(0, 0, 0.3), // outer radius 0.3 mm
        ...packCircle(0, 0, 0.15), // drill radius 0.15 mm
      ]),
      outerRange: { offset: 0, count: 1 },
      drillRange: { offset: 1, count: 1 },
      pours: null,
    };

    renderer.resize(800, 600, 1);
    renderer.setStaticBoard(scene);
    renderer.setFrame(frame);
    renderer.setVisibility(createVisibility(scene.layers));

    // Zoomed in: 10 px/mm -> via drill r = 1.5 px >= 0.5 px -> all drills draw with minWidthPx = 0.0
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 10e-6 });
    env.sdfDraws.length = 0;
    renderer.render();
    const zoomedInDrills = env.sdfDraws.filter((d) => d.minWidthPx === 0.0);
    expect(zoomedInDrills).toHaveLength(4); // 3 pad drill buckets + 1 via drill range
    // Via outer ring keeps minWidthPx = 1.5
    expect(env.sdfDraws.some((d) => d.minWidthPx === 1.5 && d.count === 1)).toBe(true);

    // Zoomed out: 0.5 px/mm -> largest pad drill 0.5 mm * 0.5 = 0.25 px < 0.5 px -> all drills skipped!
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 0.5e-6 });
    env.sdfDraws.length = 0;
    renderer.render();
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 0.0)).toHaveLength(0);
    // Outer pads (minWidthPx = 1.0) and via outer ring (minWidthPx = 1.5) still render!
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 1.0)).toHaveLength(3);
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 1.5)).toHaveLength(1);

    // Verify SDF_VERTEX_SHADER also clips mixed-size sub-0.5px drills per instance
    expect(SDF_VERTEX_SHADER).toContain(
      'u_min_width_px <= 0.0 && a_inst0.z * u_zoom_px_per_mm < 0.5',
    );

    renderer.dispose();
  });

  it('culls oval ROUNDRECT drills by min(halfW, halfH) for both halfW > halfH and halfH > halfW', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);

    // Instance 0: horizontal oval drill (halfW = 1.0 mm > halfH = 0.2 mm) -> minor radius 0.2 mm
    // Instance 1: vertical oval drill   (halfW = 0.2 mm < halfH = 1.0 mm) -> minor radius 0.2 mm
    const sdfInstances = new Float32Array([
      ...packRoundRect(0, 0, 1.0, 0.2),
      ...packRoundRect(5, 0, 0.2, 1.0),
    ]);
    const scene: StaticBoardScene = {
      ...makeSceneWithBucketedDrills(),
      sdfInstances,
      smdPadsByLayer: [],
      thtPads: { offset: 0, count: 0 },
      multiLayerPads: [],
      padDrills: {
        all: { offset: 0, count: 1 },
        byLayer: [{ layerId: 0, offset: 1, count: 1 }],
        multiLayer: [],
      },
    };

    renderer.resize(800, 600, 1);
    renderer.setStaticBoard(scene);
    renderer.setVisibility(createVisibility(scene.layers));

    // At 1.0 px/mm: minor radius 0.2 mm * 1.0 = 0.2 px < 0.5 px (even though major is 1.0 px >= 0.5 px)
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 1.0e-6 });
    env.sdfDraws.length = 0;
    renderer.render();
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 0.0)).toHaveLength(0);

    // At 3.0 px/mm: minor radius 0.2 mm * 3.0 = 0.6 px >= 0.5 px -> both oval drill buckets draw
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 3.0e-6 });
    env.sdfDraws.length = 0;
    renderer.render();
    expect(env.sdfDraws.filter((d) => d.minWidthPx === 0.0)).toHaveLength(2);

    // Verify ROUNDRECT vertex branch also culls mixed-size sub-0.5px oval drills per instance
    expect(SDF_VERTEX_SHADER).toContain(
      'u_min_width_px <= 0.0 && min(a_inst0.z, a_inst0.w) * u_zoom_px_per_mm < 0.5',
    );

    renderer.dispose();
  });

  it('renders extra LayerIds in dynamic trackRanges and pourRanges outside scene.layers', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);
    const scene = makeSceneWithBucketedDrills();

    const frame: DynamicFrameScene = {
      frameIndex: 0,
      pourRevision: 1,
      tracksBuffer: new Float32Array([...packCapsule(0, 0, 5, 0, 0.2)]),
      trackRanges: [{ layerId: 9, offset: 0, count: 1 }],
      viasBuffer: new Float32Array(0),
      outerRange: { offset: 0, count: 0 },
      drillRange: { offset: 0, count: 0 },
      pours: {
        vertices: new Float32Array([0, 0, 1, 0, 0, 1]),
        indices: new Uint32Array([0, 1, 2]),
        ranges: [{ layerId: 9, indexOffset: 0, indexCount: 3 }],
      },
    };

    renderer.resize(400, 300, 1);
    renderer.setStaticBoard(scene);
    renderer.setFrame(frame);
    renderer.setVisibility(createVisibility(scene.layers));

    env.polyDraws.length = 0;
    env.sdfDraws.length = 0;
    renderer.render();

    expect(env.polyDraws).toHaveLength(1);
    expect(env.polyDraws[0]!.count).toBe(3);
    // Track on extra layerId 9 rendered
    expect(env.sdfDraws.some((d) => d.minWidthPx === 1.0 && d.count === 1)).toBe(true);

    // Hiding extra layerId 9 hides both its pour and its track
    renderer.setVisibility(toggleLayer(createVisibility(scene.layers), 9));
    env.polyDraws.length = 0;
    renderer.render();
    expect(env.polyDraws).toHaveLength(0);

    renderer.dispose();
  });

  it('bypasses MSAA renderbuffer and draws directly into resolveFbo when MAX_SAMPLES === 0', () => {
    const env = createMockGlAndCanvas({ maxSamples: 0 });
    const renderer = new WebGL2BoardRenderer(env.canvas);
    const scene = makeSceneWithBucketedDrills();
    const frame: DynamicFrameScene = {
      frameIndex: 0,
      pourRevision: 1,
      tracksBuffer: new Float32Array([...packCapsule(0, 0, 5, 0, 0.2)]),
      trackRanges: [{ layerId: 0, offset: 0, count: 1 }],
      viasBuffer: new Float32Array(0),
      outerRange: { offset: 0, count: 0 },
      drillRange: { offset: 0, count: 0 },
      pours: {
        vertices: new Float32Array([0, 0, 1, 0, 0, 1]),
        indices: new Uint32Array([0, 1, 2]),
        ranges: [{ layerId: 0, indexOffset: 0, indexCount: 3 }],
      },
    };

    renderer.resize(400, 300, 1);
    renderer.setStaticBoard(scene);
    renderer.setFrame(frame);
    renderer.setVisibility(createVisibility(scene.layers));
    renderer.render();

    expect(env.getMultisampleCalls()).toBe(0);
    expect(env.getBlitCalls()).toBe(0);
    expect(env.checkedFbos).toContain('resolve');
    expect(env.checkedFbos).not.toContain('msaa');

    // Offscreen passes bound resolveFbo directly
    const nonNullFbos = env.boundDrawFbos.filter((f) => f !== null);
    expect(nonNullFbos.length).toBeGreaterThan(0);
    expect(nonNullFbos.every((f) => env.fboAttachments.get(f) === 'resolve')).toBe(true);

    renderer.dispose();
    expect(env.getDeletedNullCount()).toBe(0);
  });

  it('checks gl.checkFramebufferStatus on every FBO setup and throws on incomplete FBO', () => {
    const okEnv = createMockGlAndCanvas({ maxSamples: 4 });
    const okRenderer = new WebGL2BoardRenderer(okEnv.canvas);
    expect(okEnv.checkedFbos).toEqual(['msaa', 'resolve']);
    okRenderer.dispose();

    const badMsaa = createMockGlAndCanvas({
      maxSamples: 4,
      msaaFboStatus: GL_CONSTS.FRAMEBUFFER_INCOMPLETE_ATTACHMENT,
    });
    expect(() => new WebGL2BoardRenderer(badMsaa.canvas)).toThrow(/MSAA framebuffer incomplete/i);
    // Context-loss listeners must NOT be registered when initGlResources throws!
    expect(badMsaa.listeners.get('webglcontextlost')?.size ?? 0).toBe(0);
    expect(badMsaa.listeners.get('webglcontextrestored')?.size ?? 0).toBe(0);

    const badResolve = createMockGlAndCanvas({
      maxSamples: 0,
      resolveFboStatus: GL_CONSTS.FRAMEBUFFER_INCOMPLETE_ATTACHMENT,
    });
    expect(() => new WebGL2BoardRenderer(badResolve.canvas)).toThrow(
      /Resolve framebuffer incomplete/i,
    );
    expect(badResolve.listeners.get('webglcontextlost')?.size ?? 0).toBe(0);
    expect(badResolve.listeners.get('webglcontextrestored')?.size ?? 0).toBe(0);
  });

  it('registers context-loss listeners only after initGlResources succeeds and removes them on dispose', () => {
    const failEnv = createMockGlAndCanvas({ failShaderCompile: true });
    expect(() => new WebGL2BoardRenderer(failEnv.canvas)).toThrow(/Shader compilation failed/i);
    expect(failEnv.listeners.get('webglcontextlost')?.size ?? 0).toBe(0);
    expect(failEnv.listeners.get('webglcontextrestored')?.size ?? 0).toBe(0);

    const okEnv = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(okEnv.canvas);
    expect(okEnv.listeners.get('webglcontextlost')?.size).toBe(1);
    expect(okEnv.listeners.get('webglcontextrestored')?.size).toBe(1);

    renderer.dispose();
    expect(okEnv.listeners.get('webglcontextlost')?.size).toBe(0);
    expect(okEnv.listeners.get('webglcontextrestored')?.size).toBe(0);
  });

  it('hoists frame-invariant uniforms once per program per render() across many draw ranges', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);

    const base = makeSceneWithBucketedDrills();
    const scene: StaticBoardScene = {
      ...base,
      polyVertices: new Float32Array([0, 0, 1, 0, 0, 1]),
      polyIndices: new Uint32Array([0, 1, 2]),
      substrate: { indexOffset: 0, indexCount: 3 },
      cutouts: { indexOffset: 0, indexCount: 3 },
      keepoutFills: { indexOffset: 0, indexCount: 3 },
      outlineStrokes: { offset: 0, count: 1 },
      cutoutStrokes: { offset: 0, count: 1 },
      keepoutStrokes: { offset: 0, count: 1 },
    };

    const frame: DynamicFrameScene = {
      frameIndex: 0,
      pourRevision: 1,
      tracksBuffer: new Float32Array([
        ...packCapsule(0, 0, 5, 0, 0.2),
        ...packCapsule(0, 1, 5, 1, 0.2),
      ]),
      trackRanges: [
        { layerId: 0, offset: 0, count: 1 },
        { layerId: 2, offset: 1, count: 1 },
      ],
      viasBuffer: new Float32Array([...packCircle(0, 0, 0.3), ...packCircle(0, 0, 0.15)]),
      outerRange: { offset: 0, count: 1 },
      drillRange: { offset: 1, count: 1 },
      pours: {
        vertices: new Float32Array([0, 0, 1, 0, 0, 1]),
        indices: new Uint32Array([0, 1, 2]),
        ranges: [
          { layerId: 0, indexOffset: 0, indexCount: 3 },
          { layerId: 2, indexOffset: 0, indexCount: 3 },
        ],
      },
    };

    renderer.resize(800, 600, 1);
    renderer.setStaticBoard(scene);
    renderer.setFrame(frame);
    renderer.setVisibility(createVisibility(scene.layers));
    renderer.setCamera({ panXNm: 0, panYNm: 0, zoomPxPerNm: 10e-6 });

    env.polyDraws.length = 0;
    env.sdfDraws.length = 0;
    env.uniformCalls.length = 0;
    renderer.render();

    // 5 POLY draws (substrate, cutouts, keepoutFills, 2 pour layers)
    expect(env.polyDraws).toHaveLength(5);
    // 13 SDF draws (outline, cutout, keepout, 2 track layers, 3 pad buckets, 3 pad drill buckets, via outer + drill)
    expect(env.sdfDraws).toHaveLength(13);

    const countByName = (name: string) => env.uniformCalls.filter((c) => c.name === name).length;
    const programsForName = (name: string) =>
      new Set(env.uniformCalls.filter((c) => c.name === name).map((c) => c.program)).size;

    // Hoisted once per program (POLY + SDF = 2 total, 2 distinct programs)
    expect(countByName('u_pan_mm')).toBe(2);
    expect(programsForName('u_pan_mm')).toBe(2);
    expect(countByName('u_zoom_px_per_mm')).toBe(2);
    expect(programsForName('u_zoom_px_per_mm')).toBe(2);
    expect(countByName('u_viewport_px')).toBe(2);
    expect(programsForName('u_viewport_px')).toBe(2);

    // SDF-only frame-invariant uniform uploaded once
    expect(countByName('u_px_mm')).toBe(1);

    // Per-draw uniforms still uploaded per draw call
    expect(countByName('u_color')).toBe(env.polyDraws.length + env.sdfDraws.length);
    expect(countByName('u_min_width_px')).toBe(env.sdfDraws.length);

    renderer.dispose();
  });

  it('reuses dynamic VBO/IBO GPU capacity via bufferSubData and resets on clear, board change, and context loss', () => {
    const env = createMockGlAndCanvas();
    const renderer = new WebGL2BoardRenderer(env.canvas);
    const scene = makeSceneWithBucketedDrills();

    const makeFrame = (
      trackCount: number,
      viaCount: number,
      pours: DynamicFrameScene['pours'],
    ): DynamicFrameScene => ({
      frameIndex: 0,
      pourRevision: 1,
      tracksBuffer: new Float32Array(trackCount * 8),
      trackRanges: trackCount > 0 ? [{ layerId: 0, offset: 0, count: trackCount }] : [],
      viasBuffer: new Float32Array(viaCount * 8),
      outerRange: { offset: 0, count: viaCount },
      drillRange: { offset: 0, count: 0 },
      pours,
    });

    const makePours = (triCount: number) => ({
      vertices: new Float32Array(triCount * 6),
      indices: new Uint32Array(triCount * 3),
      ranges: [{ layerId: 0, indexOffset: 0, indexCount: triCount * 3 }],
    });

    renderer.resize(800, 600, 1);
    renderer.setStaticBoard(scene);

    // 1. First non-empty frame allocates all 4 dynamic buffers via bufferData
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(2, 2, makePours(2)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData')).toHaveLength(4);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    // 2. Smaller or equal frame reuses all 4 dynamic buffers via bufferSubData
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(1, 2, makePours(1)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData')).toHaveLength(0);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(4);

    // 3. Larger frame grows all 4 dynamic buffers via bufferData
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(4, 3, makePours(4)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData')).toHaveLength(4);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    // 4. pours === null releases pour VBO/IBO via empty bufferData, while tracks/vias reuse via bufferSubData
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(2, 2, null));
    expect(
      env.bufferUploads.filter((u) => u.op === 'bufferData' && u.byteLength === 0),
    ).toHaveLength(2);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(2);

    // Next non-empty pour must reallocate via bufferData (capacity was reset to 0)
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(2, 2, makePours(1)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData' && u.byteLength > 0)).toHaveLength(
      2,
    );
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(2);

    // 5. setFrame(null) releases all 4 dynamic buffers via empty bufferData and resets capacities
    env.bufferUploads.length = 0;
    renderer.setFrame(null);
    expect(
      env.bufferUploads.filter((u) => u.op === 'bufferData' && u.byteLength === 0),
    ).toHaveLength(4);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(2, 2, makePours(2)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData' && u.byteLength > 0)).toHaveLength(
      4,
    );
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    // 6. setStaticBoard resets and releases all 4 dynamic buffers via empty bufferData
    env.bufferUploads.length = 0;
    renderer.setStaticBoard(scene);
    const dynamicReleases = env.bufferUploads.filter(
      (u) => u.op === 'bufferData' && u.usage === GL_CONSTS.DYNAMIC_DRAW && u.byteLength === 0,
    );
    expect(dynamicReleases).toHaveLength(4);

    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(2, 2, makePours(2)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData' && u.byteLength > 0)).toHaveLength(
      4,
    );
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    // 7. webglcontextlost + webglcontextrestored resets capacity so restored buffers allocate via bufferData
    const lostFn = [...(env.listeners.get('webglcontextlost') ?? [])][0] as (e: Event) => void;
    const restoredFn = [...(env.listeners.get('webglcontextrestored') ?? [])][0] as () => void;
    lostFn({ preventDefault: () => {} } as Event);

    env.bufferUploads.length = 0;
    restoredFn();
    const restoredDynamicAllocs = env.bufferUploads.filter(
      (u) => u.op === 'bufferData' && u.usage === GL_CONSTS.DYNAMIC_DRAW && u.byteLength > 0,
    );
    expect(restoredDynamicAllocs).toHaveLength(4);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(0);

    // Subsequent fitting frame after restore reuses capacity via bufferSubData
    env.bufferUploads.length = 0;
    renderer.setFrame(makeFrame(1, 1, makePours(1)));
    expect(env.bufferUploads.filter((u) => u.op === 'bufferData')).toHaveLength(0);
    expect(env.bufferUploads.filter((u) => u.op === 'bufferSubData')).toHaveLength(4);

    renderer.dispose();
  });
});
