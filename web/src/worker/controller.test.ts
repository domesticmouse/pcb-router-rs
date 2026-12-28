import { describe, expect, it, vi } from 'vitest';
import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';
import type { EventMeta, WorkerRequest, WorkerResponse } from './protocol.ts';
import {
  ELAPSED_TICK_MS,
  WorkerController,
  type RunTelemetry,
  type WorkerLike,
} from './controller.ts';

class FakeWorker implements WorkerLike {
  onmessage: ((event: MessageEvent<WorkerResponse>) => void) | null = null;
  onerror: ((event: ErrorEvent) => void) | null = null;
  onmessageerror: ((event: MessageEvent) => void) | null = null;
  readonly posted: WorkerRequest[] = [];
  terminated = false;

  postMessage(message: WorkerRequest): void {
    this.posted.push(message);
  }

  terminate(): void {
    this.terminated = true;
  }

  emit(response: WorkerResponse): void {
    this.onmessage?.({ data: response } as MessageEvent<WorkerResponse>);
  }

  emitError(message: string): void {
    this.onerror?.({ message } as ErrorEvent);
  }
}

class FakeTimerScheduler {
  nowMs = 0;
  private nextId = 1;
  private readonly callbacks = new Map<number, { fn: () => void; ms: number }>();

  readonly now = (): number => this.nowMs;

  readonly setIntervalFn = (fn: () => void, ms: number): ReturnType<typeof setInterval> => {
    const id = this.nextId++;
    this.callbacks.set(id, { fn, ms });
    return id as unknown as ReturnType<typeof setInterval>;
  };

  readonly clearIntervalFn = (id: ReturnType<typeof setInterval>): void => {
    this.callbacks.delete(id as unknown as number);
  };

  activeCount(): number {
    return this.callbacks.size;
  }

  advanceAndTick(deltaMs: number): void {
    this.nowMs += deltaMs;
    for (const entry of Array.from(this.callbacks.values())) {
      entry.fn();
    }
  }
}

function makeStubStaticScene(boardName = 'kick_drum'): StaticBoardScene {
  return {
    boardName,
    originNm: [0, 0],
    outlineNm: { minX: 0, minY: 0, maxX: 48_500_000, maxY: 108_000_000 },
    layers: [{ id: 0, name: 'F.Cu', role: 'signal', color: '#ef4444' }],
    polyVertices: new Float32Array(0),
    polyIndices: new Uint32Array(0),
    substrate: { indexOffset: 0, indexCount: 0 },
    cutouts: { indexOffset: 0, indexCount: 0 },
    keepoutFills: { indexOffset: 0, indexCount: 0 },
    sdfInstances: new Float32Array(0),
    outlineStrokes: { offset: 0, count: 0 },
    cutoutStrokes: { offset: 0, count: 0 },
    keepoutStrokes: { offset: 0, count: 0 },
    smdPadsByLayer: [],
    thtPads: { offset: 0, count: 0 },
    multiLayerPads: [],
    padDrills: { offset: 0, count: 0 },
  };
}

function makeStubFrame(frameIndex = 0, pourRevision = 1): DynamicFrameScene {
  return {
    frameIndex,
    pourRevision,
    tracksBuffer: new Float32Array(0),
    trackRanges: [],
    viasBuffer: new Float32Array(0),
    outerRange: { offset: 0, count: 0 },
    drillRange: { offset: 0, count: 0 },
    pours: null,
  };
}

function makeStubMeta(index = 0, phase = 'Signal Routing'): EventMeta {
  return {
    index,
    phase,
    iteration: null,
    kind: 'PhaseStarted',
    label: `Phase: ${phase}`,
  };
}

function setupController(overrides?: { fetchFn?: typeof fetch }) {
  const workers: FakeWorker[] = [];
  const scheduler = new FakeTimerScheduler();
  const onBoardLoaded = vi.fn();
  const onFrame = vi.fn();
  const onTelemetry = vi.fn<(t: RunTelemetry) => void>();
  const onError = vi.fn();

  const controller = new WorkerController({
    wasmUrl: 'https://example.test/pcb_wasm_bg.wasm',
    createWorker: () => {
      const w = new FakeWorker();
      workers.push(w);
      return w;
    },
    fetchFn: overrides?.fetchFn,
    now: scheduler.now,
    setIntervalFn: scheduler.setIntervalFn,
    clearIntervalFn: scheduler.clearIntervalFn,
    callbacks: { onBoardLoaded, onFrame, onTelemetry, onError },
  });

  return { controller, workers, scheduler, onBoardLoaded, onFrame, onTelemetry, onError };
}

function completeReferenceBoot(worker: FakeWorker, boardName = 'kick_drum') {
  worker.emit({ type: 'ready' });
  const loadReq = worker.posted.find((m) => m.type === 'loadBoard');
  if (!loadReq || loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
  worker.emit({
    type: 'boardLoaded',
    requestId: loadReq.requestId,
    scene: makeStubStaticScene(boardName),
  });
  const refReq = worker.posted.find((m) => m.type === 'loadReference');
  if (!refReq || refReq.type !== 'loadReference') throw new Error('expected loadReference');
  worker.emit({
    type: 'frameData',
    runId: refReq.runId,
    eventMeta: makeStubMeta(0),
    frame: makeStubFrame(0),
  });
}

describe('WorkerController', () => {
  it('completes ready -> loadBoard -> loadReference handshake in sequence', () => {
    const { controller, workers, onBoardLoaded, onFrame, onTelemetry, onError } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', '{"pro":true}', 'reference');
    expect(workers).toHaveLength(1);
    const worker = workers[0]!;
    expect(worker.posted).toEqual([
      { type: 'init', wasmUrl: 'https://example.test/pcb_wasm_bg.wasm' },
    ]);

    worker.emit({ type: 'ready' });
    const loadReq = worker.posted[1]!;
    expect(loadReq.type).toBe('loadBoard');
    if (loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    expect(loadReq.pcbText).toBe('(kicad_pcb)');
    expect(loadReq.proText).toBe('{"pro":true}');

    const scene = makeStubStaticScene('kick_drum');
    worker.emit({ type: 'boardLoaded', requestId: loadReq.requestId, scene });
    expect(onBoardLoaded).toHaveBeenCalledWith(scene, { refitCamera: true });

    const refReq = worker.posted[2]!;
    expect(refReq.type).toBe('loadReference');
    if (refReq.type !== 'loadReference') throw new Error('expected loadReference');

    const frame = makeStubFrame();
    worker.emit({ type: 'frameData', runId: refReq.runId, eventMeta: makeStubMeta(0), frame });
    expect(onFrame).toHaveBeenCalledWith(frame);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ status: 'Idle', totalEvents: 1 }),
    );
    expect(onError).not.toHaveBeenCalled();

    controller.dispose();
    expect(worker.terminated).toBe(true);
  });

  it('drops stale responses from superseded workerGen and runIds', () => {
    const { controller, workers, onBoardLoaded, onFrame } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb 1)', null, 'reference');
    const worker1 = workers[0]!;
    worker1.emit({ type: 'ready' });

    // Switch fixture -> terminates worker1, spawns worker2
    controller.loadBoardStrings('snare_drum', '(kicad_pcb 2)', null, 'reference');
    expect(worker1.terminated).toBe(true);
    expect(workers).toHaveLength(2);

    // Late message from worker1 is ignored
    worker1.emit({ type: 'boardLoaded', requestId: 1, scene: makeStubStaticScene('kick_drum') });
    expect(onBoardLoaded).not.toHaveBeenCalled();

    const worker2 = workers[1]!;
    worker2.emit({ type: 'ready' });
    const req2 = worker2.posted[1]!;
    if (req2.type !== 'loadBoard') throw new Error('expected loadBoard');
    const snareScene = makeStubStaticScene('snare_drum');
    worker2.emit({ type: 'boardLoaded', requestId: req2.requestId, scene: snareScene });
    expect(onBoardLoaded).toHaveBeenCalledTimes(1);
    expect(onBoardLoaded).toHaveBeenCalledWith(snareScene, { refitCamera: true });

    // Wrong runId frame/progress/runComplete are dropped
    worker2.emit({
      type: 'frameData',
      runId: 9999,
      eventMeta: makeStubMeta(0),
      frame: makeStubFrame(),
    });
    worker2.emit({
      type: 'progress',
      runId: 9999,
      totalEvents: 5,
      activePhase: 'Signal Routing',
      elapsedMs: 50,
      eventMeta: makeStubMeta(4),
      frame: makeStubFrame(4),
    });
    worker2.emit({
      type: 'runComplete',
      runId: 9999,
      totalEvents: 5,
      elapsedMs: 50,
      eventMeta: makeStubMeta(4),
      frame: makeStubFrame(4),
    });
    expect(onFrame).not.toHaveBeenCalled();

    controller.dispose();
  });

  it('aborts in-flight fixture fetch via AbortController on rapid fixture switching', async () => {
    const signals: AbortSignal[] = [];
    const resolvers: Array<(res: Response) => void> = [];
    const fetchFn = vi.fn((_input: string | URL | Request, init?: RequestInit) => {
      if (init?.signal) {
        signals.push(init.signal);
      }
      return new Promise<Response>((resolve, reject) => {
        init?.signal?.addEventListener('abort', () => {
          reject(new DOMException('Aborted', 'AbortError'));
        });
        resolvers.push(resolve);
      });
    }) as unknown as typeof fetch;

    const { controller, workers, onError } = setupController({ fetchFn });

    const p1 = controller.loadFixture(
      { id: 'kick_drum', hasPro: false },
      'reference',
      'https://example.test/viewer/',
    );
    expect(signals).toHaveLength(1);
    expect(signals[0]!.aborted).toBe(false);

    // Immediately switch to snare_drum before kick_drum fetch resolves
    const p2 = controller.loadFixture(
      { id: 'snare_drum', hasPro: false },
      'grid',
      'https://example.test/viewer/',
    );
    expect(signals[0]!.aborted).toBe(true);
    expect(signals).toHaveLength(2);
    expect(signals[1]!.aborted).toBe(false);

    // Resolve the second fetch
    resolvers[1]!(new Response('(kicad_pcb snare)', { status: 200 }));
    await Promise.all([p1, p2]);

    expect(onError).not.toHaveBeenCalled();
    expect(workers).toHaveLength(1);
    workers[0]!.emit({ type: 'ready' });
    const loadReq = workers[0]!.posted.find((m) => m.type === 'loadBoard');
    expect(loadReq).toMatchObject({ type: 'loadBoard', pcbText: '(kicad_pcb snare)' });

    controller.dispose();
  });

  it('coalesces rapid actions into a 1-slot pendingIntent while worker boots', () => {
    const { controller, workers } = setupController();

    // First fixture starts booting worker1
    controller.loadBoardStrings('kick_drum', '(kicad_pcb 1)', null, 'reference');
    expect(workers).toHaveLength(1);
    const worker = workers[0]!;

    // While worker1 is still booting (before `ready`), switch fixture twice
    controller.loadBoardStrings('snare_drum', '(kicad_pcb 2)', null, 'grid');
    controller.loadBoardStrings('drum_sequencer_riser', '(kicad_pcb 3)', null, 'shape');

    // No extra workers spawned while fresh unloaded worker is still booting
    expect(workers).toHaveLength(1);

    // Once `ready` arrives, only the latest coalesced intent executes
    worker.emit({ type: 'ready' });
    const loads = worker.posted.filter((m) => m.type === 'loadBoard');
    expect(loads).toHaveLength(1);
    expect(loads[0]).toMatchObject({ type: 'loadBoard', pcbText: '(kicad_pcb 3)' });

    controller.dispose();
  });

  it('keeps initial first-run warm, keeps worker alive on Finished, and unconditionally recycles before second routed Run', () => {
    const { controller, workers, onBoardLoaded } = setupController();

    // Initial boot in KiCad Reference
    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'reference');
    const worker1 = workers[0]!;
    completeReferenceBoot(worker1, 'kick_drum');
    expect(onBoardLoaded).toHaveBeenCalledTimes(1);

    // First routed Run from KiCad Reference stays warm (no terminate, no re-parse)
    controller.startRun('grid');
    expect(workers).toHaveLength(1);
    expect(worker1.terminated).toBe(false);
    const run1 = worker1.posted.find((m) => m.type === 'startRun');
    expect(run1).toMatchObject({ type: 'startRun', mode: 'grid' });
    if (!run1 || run1.type !== 'startRun') throw new Error('expected startRun');

    // Complete run 1 -> worker MUST stay alive for post-run TimelineStore
    worker1.emit({
      type: 'runComplete',
      runId: run1.runId,
      totalEvents: 12,
      elapsedMs: 123.4,
      eventMeta: makeStubMeta(11, 'Pour Fill'),
      frame: makeStubFrame(11, 1),
    });
    expect(controller.getStatus()).toBe('Finished');
    expect(worker1.terminated).toBe(false);

    // Second routed Run MUST terminate worker1, spawn worker2, lazily re-hydrate with refitCamera: false
    controller.startRun('shape');
    expect(worker1.terminated).toBe(true);
    expect(workers).toHaveLength(2);
    const worker2 = workers[1]!;
    worker2.emit({ type: 'ready' });

    const rehydrateReq = worker2.posted.find((m) => m.type === 'loadBoard');
    expect(rehydrateReq).toMatchObject({ type: 'loadBoard', pcbText: '(kicad_pcb)' });
    if (!rehydrateReq || rehydrateReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker2.emit({
      type: 'boardLoaded',
      requestId: rehydrateReq.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    expect(onBoardLoaded).toHaveBeenLastCalledWith(expect.anything(), { refitCamera: false });
    expect(worker2.posted.find((m) => m.type === 'startRun')).toMatchObject({
      type: 'startRun',
      mode: 'shape',
    });

    controller.dispose();
  });

  it('hard-cancels on Stop, freezes canvas and timer, respawns unloaded worker, and lazily re-hydrates on next Run', () => {
    const { controller, workers, scheduler, onFrame, onTelemetry } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'grid');
    const worker1 = workers[0]!;
    worker1.emit({ type: 'ready' });
    const load1 = worker1.posted[1]!;
    if (load1.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker1.emit({
      type: 'boardLoaded',
      requestId: load1.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    const run1 = worker1.posted[2]!;
    if (run1.type !== 'startRun') throw new Error('expected startRun');

    // Progress frame arrives and 4 Hz timer ticks
    const liveFrame = makeStubFrame(3, 0);
    scheduler.advanceAndTick(ELAPSED_TICK_MS);
    worker1.emit({
      type: 'progress',
      runId: run1.runId,
      totalEvents: 4,
      activePhase: 'Signal Routing',
      elapsedMs: 240,
      eventMeta: makeStubMeta(3),
      frame: liveFrame,
    });
    expect(onFrame).toHaveBeenCalledTimes(1);
    expect(scheduler.activeCount()).toBe(1);

    // Click Stop mid-run
    controller.stop();
    expect(worker1.terminated).toBe(true);
    expect(controller.getStatus()).toBe('Cancelled');
    expect(scheduler.activeCount()).toBe(0);
    expect(onFrame).toHaveBeenCalledTimes(1); // canvas frozen on last rendered frame

    // Eagerly respawned unloaded worker2 sends only `init`, NOT `loadBoard`
    expect(workers).toHaveLength(2);
    const worker2 = workers[1]!;
    expect(worker2.posted).toEqual([
      { type: 'init', wasmUrl: 'https://example.test/pcb_wasm_bg.wasm' },
    ]);
    worker2.emit({ type: 'ready' });
    expect(worker2.posted).toHaveLength(1); // still unloaded!

    // Frozen elapsedMs stays intact on Cancelled
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ status: 'Cancelled', elapsedMs: ELAPSED_TICK_MS }),
    );

    // Subsequent Run lazily re-hydrates retained fixture strings and starts routing
    controller.startRun('shape');
    const load2 = worker2.posted[1]!;
    expect(load2).toMatchObject({ type: 'loadBoard', pcbText: '(kicad_pcb)' });
    if (load2.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker2.emit({
      type: 'boardLoaded',
      requestId: load2.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    expect(worker2.posted[2]).toMatchObject({ type: 'startRun', mode: 'shape' });

    controller.dispose();
  });

  it('ticks 4 Hz elapsed timer in Running and freezes on Finished, preserving Pinned canvas frame', () => {
    const { controller, workers, scheduler, onFrame, onTelemetry } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'grid');
    const worker = workers[0]!;
    worker.emit({ type: 'ready' });
    const loadReq = worker.posted[1]!;
    if (loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker.emit({
      type: 'boardLoaded',
      requestId: loadReq.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    const runReq = worker.posted[2]!;
    if (runReq.type !== 'startRun') throw new Error('expected startRun');

    expect(scheduler.activeCount()).toBe(1);
    scheduler.advanceAndTick(250);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ status: 'Running', elapsedMs: 250 }),
    );
    scheduler.advanceAndTick(250);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ status: 'Running', elapsedMs: 500 }),
    );

    // Pin the canvas mid-run: incoming progress and runComplete must NOT swap the canvas frame
    controller.setScrubMode('Pinned');
    worker.emit({
      type: 'progress',
      runId: runReq.runId,
      totalEvents: 10,
      activePhase: 'Post-Opt',
      elapsedMs: 510,
      eventMeta: makeStubMeta(9, 'Post-Opt'),
      frame: makeStubFrame(9),
    });
    expect(onFrame).not.toHaveBeenCalled();

    worker.emit({
      type: 'runComplete',
      runId: runReq.runId,
      totalEvents: 20,
      elapsedMs: 612.5,
      eventMeta: makeStubMeta(19, 'Pour Fill'),
      frame: makeStubFrame(19),
    });
    expect(scheduler.activeCount()).toBe(0);
    expect(onFrame).not.toHaveBeenCalled();
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ status: 'Finished', elapsedMs: 612.5, totalEvents: 20 }),
    );

    controller.dispose();
  });

  it('handles two-tier error recovery: non-fatal keeps worker alive, fatal terminates and eagerly respawns', () => {
    const { controller, workers, onError } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'reference');
    const worker1 = workers[0]!;
    completeReferenceBoot(worker1, 'kick_drum');

    // Non-fatal route error keeps worker1 alive
    controller.startRun('grid');
    const run1 = worker1.posted.find((m) => m.type === 'startRun');
    if (!run1 || run1.type !== 'startRun') throw new Error('expected startRun');
    worker1.emit({
      type: 'error',
      runId: run1.runId,
      fatal: false,
      kind: 'route',
      message: 'routing failed on net GND',
    });
    expect(controller.getStatus()).toBe('Error');
    expect(onError).toHaveBeenLastCalledWith('routing failed on net GND');
    expect(worker1.terminated).toBe(false);
    expect(workers).toHaveLength(1);

    // Fatal OOM error terminates poisoned worker and eagerly respawns an unloaded worker
    controller.startRun('shape');
    const worker2 = workers[1]!;
    worker2.emit({ type: 'ready' });
    const load2 = worker2.posted[1]!;
    if (load2.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker2.emit({
      type: 'boardLoaded',
      requestId: load2.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    const run2 = worker2.posted[2]!;
    if (run2.type !== 'startRun') throw new Error('expected startRun');

    worker2.emit({
      type: 'error',
      runId: run2.runId,
      fatal: true,
      kind: 'oom',
      message: 'WASM runtime abort (probable out-of-memory allocation failure).',
    });
    expect(worker2.terminated).toBe(true);
    expect(controller.getStatus()).toBe('Error');
    expect(workers).toHaveLength(3); // eagerly respawned unloaded worker3
    expect(workers[2]!.posted).toEqual([
      { type: 'init', wasmUrl: 'https://example.test/pcb_wasm_bg.wasm' },
    ]);

    // Fatal init error terminates without infinite respawn
    workers[2]!.emit({
      type: 'error',
      fatal: true,
      kind: 'init',
      message: 'Failed to load WASM binary',
    });
    expect(workers[2]!.terminated).toBe(true);
    expect(workers).toHaveLength(3);

    controller.dispose();
  });

  it('requests scrubbed frames with renderedPourRevision in Finished and jumps back to latest on Live', () => {
    const { controller, workers, onFrame, onTelemetry } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'grid');
    const worker = workers[0]!;
    worker.emit({ type: 'ready' });
    const loadReq = worker.posted[1]!;
    if (loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker.emit({
      type: 'boardLoaded',
      requestId: loadReq.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    const runReq = worker.posted[2]!;
    if (runReq.type !== 'startRun') throw new Error('expected startRun');

    // Requesting a frame while Running is ignored
    controller.requestFrame(0);
    expect(worker.posted.filter((m) => m.type === 'getFrame')).toHaveLength(0);

    // Finish the run on frame 4 with pourRevision = 2
    worker.emit({
      type: 'runComplete',
      runId: runReq.runId,
      totalEvents: 5,
      elapsedMs: 100,
      eventMeta: makeStubMeta(4, 'Pour Fill'),
      frame: makeStubFrame(4, 2),
    });
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({
        status: 'Finished',
        currentFrameIndex: 4,
        scrubMode: 'FollowLive',
      }),
    );

    // Scrub to frame 1 -> switches to Pinned and passes knownPourRevision = 2
    controller.requestFrame(1);
    expect(controller.getScrubMode()).toBe('Pinned');
    const get1 = worker.posted.at(-1)!;
    expect(get1).toEqual({
      type: 'getFrame',
      runId: runReq.runId,
      frameIndex: 1,
      knownPourRevision: 2,
    });

    // Worker responds with frame 1 (pourRevision = 0)
    const frame1 = makeStubFrame(1, 0);
    worker.emit({
      type: 'frameData',
      runId: runReq.runId,
      eventMeta: makeStubMeta(1, 'Signal Routing'),
      frame: frame1,
    });
    expect(onFrame).toHaveBeenLastCalledWith(frame1);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({
        status: 'Finished',
        currentFrameIndex: 1,
        scrubMode: 'Pinned',
      }),
    );

    // Clicking Live while Pinned in Finished switches back to FollowLive and fetches final frame (4)
    // using the currently rendered pourRevision (0)
    controller.toggleLive();
    expect(controller.getScrubMode()).toBe('FollowLive');
    const getLast = worker.posted.at(-1)!;
    expect(getLast).toEqual({
      type: 'getFrame',
      runId: runReq.runId,
      frameIndex: 4,
      knownPourRevision: 0,
    });

    const frame4 = makeStubFrame(4, 2);
    worker.emit({
      type: 'frameData',
      runId: runReq.runId,
      eventMeta: makeStubMeta(4, 'Pour Fill'),
      frame: frame4,
    });
    expect(onFrame).toHaveBeenLastCalledWith(frame4);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({
        status: 'Finished',
        currentFrameIndex: 4,
        scrubMode: 'FollowLive',
      }),
    );

    controller.dispose();
  });

  it('preserves pinned frame across runComplete and jumps to latest frame when clicking Live', () => {
    const { controller, workers, onFrame, onTelemetry } = setupController();

    controller.loadBoardStrings('kick_drum', '(kicad_pcb)', null, 'grid');
    const worker = workers[0]!;
    worker.emit({ type: 'ready' });
    const loadReq = worker.posted[1]!;
    if (loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    worker.emit({
      type: 'boardLoaded',
      requestId: loadReq.requestId,
      scene: makeStubStaticScene('kick_drum'),
    });
    const runReq = worker.posted[2]!;
    if (runReq.type !== 'startRun') throw new Error('expected startRun');

    // Deliver frame 2 while FollowLive
    const frame2 = makeStubFrame(2, 0);
    worker.emit({
      type: 'progress',
      runId: runReq.runId,
      totalEvents: 3,
      activePhase: 'Signal Routing',
      elapsedMs: 50,
      eventMeta: makeStubMeta(2, 'Signal Routing'),
      frame: frame2,
    });
    expect(onFrame).toHaveBeenCalledTimes(1);

    // User clicks Live mid-run -> Pinned on frame 2
    controller.toggleLive();
    expect(controller.getScrubMode()).toBe('Pinned');
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({ currentFrameIndex: 2, scrubMode: 'Pinned' }),
    );

    // Run completes at frame 9 (totalEvents = 10) -> pinned frame 2 is preserved!
    worker.emit({
      type: 'runComplete',
      runId: runReq.runId,
      totalEvents: 10,
      elapsedMs: 200,
      eventMeta: makeStubMeta(9, 'Pour Fill'),
      frame: makeStubFrame(9, 1),
    });
    expect(onFrame).toHaveBeenCalledTimes(1);
    expect(onTelemetry).toHaveBeenLastCalledWith(
      expect.objectContaining({
        status: 'Finished',
        totalEvents: 10,
        currentFrameIndex: 2,
        scrubMode: 'Pinned',
      }),
    );

    // Clicking Live while Pinned in Finished requests final frame 9 with knownPourRevision = 0
    controller.toggleLive();
    expect(controller.getScrubMode()).toBe('FollowLive');
    expect(worker.posted.at(-1)).toEqual({
      type: 'getFrame',
      runId: runReq.runId,
      frameIndex: 9,
      knownPourRevision: 0,
    });

    controller.dispose();
  });
});
