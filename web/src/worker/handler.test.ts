import { describe, expect, it, vi } from 'vitest';
import { SDF_INSTANCE_STRIDE } from '../renderer/decode.ts';
import {
  createWorkerMessageHandler,
  type EncodedFrameHandleLike,
  type EncodedRunResultHandleLike,
  type StaticBoardHandleLike,
  type WasmSessionLike,
} from './handler.ts';
import type { WorkerRequest, WorkerResponse } from './protocol.ts';

function validStaticMetaJson(): string {
  return JSON.stringify({
    boardName: 'test_board',
    originNm: [0, 0],
    outlineNm: { minX: 0, minY: 0, maxX: 10_000_000, maxY: 10_000_000 },
    layers: [{ id: 0, name: 'F.Cu', role: 'signal', color: '#ef4444' }],
    substrate: { indexOffset: 0, indexCount: 0 },
    cutouts: { indexOffset: 0, indexCount: 0 },
    keepoutFills: { indexOffset: 0, indexCount: 0 },
    outlineStrokes: { offset: 0, count: 0 },
    cutoutStrokes: { offset: 0, count: 0 },
    keepoutStrokes: { offset: 0, count: 0 },
    smdPadsByLayer: [],
    thtPads: { offset: 0, count: 0 },
    multiLayerPads: [],
    padDrills: { all: { offset: 0, count: 0 }, byLayer: [], multiLayer: [] },
  });
}

function validDynamicMetaJson(frameIndex = 0): string {
  return JSON.stringify({
    frameIndex,
    pourRevision: 0,
    trackRanges: [],
    outerRange: { offset: 0, count: 0 },
    drillRange: { offset: 0, count: 0 },
    poursChanged: false,
    pourRanges: null,
  });
}

function validEventMetaJson(index = 0): string {
  return JSON.stringify({
    index,
    phase: 'Signal Routing',
    iteration: null,
    kind: 'PhaseStarted',
    label: 'Phase: Signal Routing',
  });
}

function makeStaticHandle(
  overrides: Partial<StaticBoardHandleLike> = {},
): StaticBoardHandleLike & { free: ReturnType<typeof vi.fn<() => void>> } {
  return {
    meta_json: () => validStaticMetaJson(),
    poly_vertices: () => new Float32Array(0),
    poly_indices: () => new Uint32Array(0),
    sdf_instances: () => new Float32Array(0),
    free: vi.fn<() => void>(),
    ...overrides,
  } as StaticBoardHandleLike & { free: ReturnType<typeof vi.fn<() => void>> };
}

function makeFrameHandle(
  overrides: Partial<EncodedFrameHandleLike> = {},
): EncodedFrameHandleLike & { free: ReturnType<typeof vi.fn<() => void>> } {
  return {
    meta_json: () => validDynamicMetaJson(),
    event_meta_json: () => validEventMetaJson(),
    tracks_buffer: () => new Float32Array(0),
    vias_buffer: () => new Float32Array(0),
    pour_vertices: () => undefined,
    pour_indices: () => undefined,
    free: vi.fn<() => void>(),
    ...overrides,
  } as EncodedFrameHandleLike & { free: ReturnType<typeof vi.fn<() => void>> };
}

function makeRunResultHandle(
  overrides: Partial<EncodedRunResultHandleLike> = {},
): EncodedRunResultHandleLike & { free: ReturnType<typeof vi.fn<() => void>> } {
  return {
    meta_json: () => validDynamicMetaJson(1),
    run_meta_json: () =>
      JSON.stringify({
        totalEvents: 2,
        elapsedMs: 12.5,
        eventMeta: JSON.parse(validEventMetaJson(1)),
        evictedCount: 0,
      }),
    tracks_buffer: () => new Float32Array(0),
    vias_buffer: () => new Float32Array(0),
    pour_vertices: () => undefined,
    pour_indices: () => undefined,
    free: vi.fn<() => void>(),
    ...overrides,
  } as EncodedRunResultHandleLike & { free: ReturnType<typeof vi.fn<() => void>> };
}

function makeStubSession(overrides: Partial<WasmSessionLike> = {}): WasmSessionLike {
  return {
    load_board: vi.fn(() => makeStaticHandle()),
    load_reference: vi.fn(() => makeFrameHandle()),
    start_run: vi.fn(() => makeRunResultHandle()),
    get_frame: vi.fn(() => makeFrameHandle()),
    ...overrides,
  };
}

async function createInitializedHandler(
  session: WasmSessionLike,
  readAndClearLastPanicMessage: () => string = () => '',
): Promise<{
  handle: (msg: WorkerRequest) => void;
  posted: Array<{ response: WorkerResponse; transfer?: Transferable[] }>;
}> {
  const posted: Array<{ response: WorkerResponse; transfer?: Transferable[] }> = [];
  const handle = createWorkerMessageHandler({
    initWasm: async () => {},
    createSession: () => session,
    post: (response, transfer) => posted.push({ response, transfer }),
    readAndClearLastPanicMessage,
  });
  handle({ type: 'init', wasmUrl: '/ok.wasm' });
  await Promise.resolve();
  await Promise.resolve();
  return { handle, posted };
}

describe('createWorkerMessageHandler', () => {
  it('queues requests received before init resolves and drains them in order after ready', async () => {
    let resolveInit!: () => void;
    const initPromise = new Promise<void>((resolve) => {
      resolveInit = resolve;
    });
    const session = makeStubSession();
    const posted: Array<{ response: WorkerResponse; transfer?: Transferable[] }> = [];

    const handle = createWorkerMessageHandler({
      initWasm: vi.fn(() => initPromise),
      createSession: () => session,
      post: (response, transfer) => posted.push({ response, transfer }),
      readAndClearLastPanicMessage: () => '',
    });

    // Requests arriving before init completes are queued.
    handle({ type: 'loadBoard', requestId: 1, pcbText: '(kicad_pcb)', proText: null });
    handle({ type: 'loadReference', runId: 2 });
    handle({ type: 'init', wasmUrl: '/wasm/pcb_wasm_bg.wasm' });
    // Duplicate init while initializing is ignored.
    handle({ type: 'init', wasmUrl: '/wasm/pcb_wasm_bg.wasm' });

    expect(posted).toHaveLength(0);

    resolveInit();
    await initPromise;
    await Promise.resolve();

    expect(posted.map((p) => p.response.type)).toEqual(['ready', 'boardLoaded', 'frameData']);
    expect(session.load_board).toHaveBeenCalledWith('(kicad_pcb)', null);
    expect(session.load_reference).toHaveBeenCalledWith(2);
  });

  it('posts fatal init error when initWasm rejects', async () => {
    const posted: WorkerResponse[] = [];
    const handle = createWorkerMessageHandler({
      initWasm: () => Promise.reject(new Error('HTTP 500')),
      createSession: () => makeStubSession(),
      post: (response) => posted.push(response),
      readAndClearLastPanicMessage: () => '',
    });

    handle({ type: 'init', wasmUrl: '/bad.wasm' });
    await new Promise((r) => setTimeout(r, 0));

    expect(posted).toEqual([
      {
        type: 'error',
        fatal: true,
        kind: 'init',
        message: 'HTTP 500',
      },
    ]);
  });

  it('frees WASM handles in finally blocks even when getters or decoders throw', async () => {
    const staticHandle = makeStaticHandle({
      poly_vertices: () => {
        throw new Error('getter boom');
      },
    });
    const refHandle = makeFrameHandle({
      tracks_buffer: () => new Float32Array(3), // misaligned -> ProtocolDecodeError
    });
    const progressFrameHandle = makeFrameHandle({
      vias_buffer: () => new Float32Array(5), // misaligned -> ProtocolDecodeError
    });
    const runResultHandle = makeRunResultHandle({
      run_meta_json: () => '{bad json',
    });
    const getFrameHandle = makeFrameHandle({
      event_meta_json: () => '{bad json',
    });

    const session = makeStubSession({
      load_board: () => staticHandle,
      load_reference: () => refHandle,
      start_run: (_runId, _mode, onProgress) => {
        onProgress(
          JSON.stringify({
            totalEvents: 1,
            activePhase: 'Signal Routing',
            elapsedMs: 1,
            eventMeta: JSON.parse(validEventMetaJson(0)),
            evictedCount: 0,
          }),
          progressFrameHandle,
        );
        return runResultHandle;
      },
      get_frame: () => getFrameHandle,
    });

    const { handle } = await createInitializedHandler(session);

    handle({ type: 'loadBoard', requestId: 10, pcbText: '(kicad_pcb)', proText: null });
    expect(staticHandle.free).toHaveBeenCalledTimes(1);

    handle({ type: 'loadReference', runId: 11 });
    expect(refHandle.free).toHaveBeenCalledTimes(1);

    handle({ type: 'startRun', runId: 12, mode: 'shape' });
    expect(progressFrameHandle.free).toHaveBeenCalledTimes(1);
    expect(runResultHandle.free).toHaveBeenCalledTimes(1);

    handle({ type: 'getFrame', runId: 12, frameIndex: 0, knownPourRevision: 1 });
    expect(getFrameHandle.free).toHaveBeenCalledTimes(1);
  });

  it('classifies ProtocolDecodeError as internal across loadBoard, progress, runComplete, and getFrame', async () => {
    const progressHandle = makeFrameHandle();
    const session = makeStubSession({
      load_board: () =>
        makeStaticHandle({
          meta_json: () => JSON.stringify({ boardName: 123 }),
        }),
      start_run: (_runId, _mode, onProgress) => {
        // Simulate js_sys::Function::call2 swallowing exceptions from onProgress
        try {
          onProgress(JSON.stringify({ totalEvents: 'bad' }), progressHandle);
        } catch {
          // swallowed in real WASM
        }
        return makeRunResultHandle({
          run_meta_json: () => JSON.stringify({ totalEvents: 'not-a-number' }),
        });
      },
      get_frame: () =>
        makeFrameHandle({
          event_meta_json: () => JSON.stringify({ index: -1 }),
        }),
    });

    const { handle, posted } = await createInitializedHandler(session);

    handle({ type: 'loadBoard', requestId: 1, pcbText: '(kicad_pcb)', proText: null });
    handle({ type: 'startRun', runId: 2, mode: 'shape' });
    handle({ type: 'getFrame', runId: 2, frameIndex: 0 });

    expect(progressHandle.free).toHaveBeenCalledTimes(1);
    const errors = posted.map((p) => p.response).filter((m) => m.type === 'error');
    expect(errors).toHaveLength(4);
    expect(errors[0]).toMatchObject({
      type: 'error',
      requestId: 1,
      fatal: false,
      kind: 'internal',
    });
    expect(errors[1]).toMatchObject({ type: 'error', runId: 2, fatal: false, kind: 'internal' });
    expect(errors[2]).toMatchObject({ type: 'error', runId: 2, fatal: false, kind: 'internal' });
    expect(errors[3]).toMatchObject({ type: 'error', runId: 2, fatal: false, kind: 'internal' });
  });

  it('classifies WASM panics and OOM RuntimeErrors using readAndClearLastPanicMessage', async () => {
    let panicMsg = '';
    const session = makeStubSession();

    const { handle, posted } = await createInitializedHandler(session, () => {
      const cur = panicMsg;
      panicMsg = '';
      return cur;
    });

    session.start_run = () => {
      panicMsg = 'panicked at session.rs:42';
      throw new WebAssembly.RuntimeError('unreachable');
    };
    handle({ type: 'startRun', runId: 5, mode: 'grid' });

    expect(posted.at(-1)?.response).toEqual({
      type: 'error',
      runId: 5,
      fatal: true,
      kind: 'panic',
      message: 'WASM panic: panicked at session.rs:42',
    });

    // Empty panic message -> fatal OOM
    session.start_run = () => {
      throw new WebAssembly.RuntimeError('unreachable');
    };
    handle({ type: 'startRun', runId: 6, mode: 'grid' });

    expect(posted.at(-1)?.response).toMatchObject({
      type: 'error',
      runId: 6,
      fatal: true,
      kind: 'oom',
    });
  });

  it('posts progress, runComplete, and getFrame with decoded metadata and transferable buffers', async () => {
    const progressTracks = new Float32Array(SDF_INSTANCE_STRIDE);
    const finalVias = new Float32Array(SDF_INSTANCE_STRIDE);
    const progressFrame = makeFrameHandle({
      meta_json: () =>
        JSON.stringify({
          frameIndex: 0,
          pourRevision: 0,
          trackRanges: [{ layerId: 0, offset: 0, count: 1 }],
          outerRange: { offset: 0, count: 0 },
          drillRange: { offset: 0, count: 0 },
          poursChanged: false,
          pourRanges: null,
        }),
      tracks_buffer: () => progressTracks,
    });
    const runResult = makeRunResultHandle({
      meta_json: () =>
        JSON.stringify({
          frameIndex: 1,
          pourRevision: 0,
          trackRanges: [],
          outerRange: { offset: 0, count: 1 },
          drillRange: { offset: 0, count: 0 },
          poursChanged: false,
          pourRanges: null,
        }),
      vias_buffer: () => finalVias,
    });
    const scrubbedFrame = makeFrameHandle({
      meta_json: () => validDynamicMetaJson(0),
    });

    const session = makeStubSession({
      start_run: (_runId, _mode, onProgress) => {
        onProgress(
          JSON.stringify({
            totalEvents: 1,
            activePhase: 'Signal Routing',
            elapsedMs: 5.5,
            eventMeta: JSON.parse(validEventMetaJson(0)),
            evictedCount: 0,
          }),
          progressFrame,
        );
        return runResult;
      },
      get_frame: vi.fn(() => scrubbedFrame),
    });

    const { handle, posted } = await createInitializedHandler(session);

    handle({ type: 'startRun', runId: 9, mode: 'shape' });
    handle({ type: 'getFrame', runId: 9, frameIndex: 0, knownPourRevision: 0 });

    expect(posted.map((p) => p.response.type)).toEqual([
      'ready',
      'progress',
      'runComplete',
      'frameData',
    ]);
    expect(posted[1]!.transfer).toContain(progressTracks.buffer);
    expect(posted[2]!.transfer).toContain(finalVias.buffer);
    expect(session.get_frame).toHaveBeenCalledWith(9, 0, 0);
    expect(progressFrame.free).toHaveBeenCalledTimes(1);
    expect(runResult.free).toHaveBeenCalledTimes(1);
    expect(scrubbedFrame.free).toHaveBeenCalledTimes(1);
  });
});
