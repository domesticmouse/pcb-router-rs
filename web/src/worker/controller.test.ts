import { describe, expect, it, vi } from 'vitest';
import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';
import type { WorkerRequest, WorkerResponse } from './protocol.ts';
import { WorkerController, type WorkerLike } from './controller.ts';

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

function makeStubFrame(): DynamicFrameScene {
  return {
    frameIndex: 0,
    pourRevision: 1,
    tracksBuffer: new Float32Array(0),
    trackRanges: [],
    viasBuffer: new Float32Array(0),
    outerRange: { offset: 0, count: 0 },
    drillRange: { offset: 0, count: 0 },
    pours: null,
  };
}

describe('WorkerController', () => {
  it('completes ready -> loadBoard -> loadReference handshake in sequence', async () => {
    const workers: FakeWorker[] = [];
    const onBoardLoaded = vi.fn();
    const onFrame = vi.fn();
    const onStatus = vi.fn();
    const onError = vi.fn();

    const controller = new WorkerController({
      wasmUrl: 'https://example.test/pcb_wasm_bg.wasm',
      createWorker: () => {
        const w = new FakeWorker();
        workers.push(w);
        return w;
      },
      callbacks: { onBoardLoaded, onFrame, onStatus, onError },
    });

    // Request a board load before the worker has sent `ready`
    controller.loadBoardForReference('kick_drum', '(kicad_pcb)', '{"pro":true}');

    expect(workers).toHaveLength(1);
    const worker = workers[0]!;
    expect(worker.posted).toEqual([
      { type: 'init', wasmUrl: 'https://example.test/pcb_wasm_bg.wasm' },
    ]);

    // Worker finishes WASM init and posts `ready`
    worker.emit({ type: 'ready' });
    expect(worker.posted).toHaveLength(2);
    const loadReq = worker.posted[1]!;
    expect(loadReq.type).toBe('loadBoard');
    if (loadReq.type !== 'loadBoard') throw new Error('expected loadBoard');
    expect(loadReq.pcbText).toBe('(kicad_pcb)');
    expect(loadReq.proText).toBe('{"pro":true}');

    // Worker finishes parsing static board
    const scene = makeStubStaticScene('kick_drum');
    worker.emit({ type: 'boardLoaded', requestId: loadReq.requestId, scene });
    expect(onBoardLoaded).toHaveBeenCalledWith(scene);

    // Controller immediately requests `loadReference`
    expect(worker.posted).toHaveLength(3);
    const refReq = worker.posted[2]!;
    expect(refReq.type).toBe('loadReference');
    if (refReq.type !== 'loadReference') throw new Error('expected loadReference');

    // Worker returns reference frame 0
    const frame = makeStubFrame();
    worker.emit({ type: 'frameData', runId: refReq.runId, frame });
    expect(onFrame).toHaveBeenCalledWith(frame);
    expect(onStatus).toHaveBeenLastCalledWith('ready');
    expect(onError).not.toHaveBeenCalled();

    controller.dispose();
    expect(worker.terminated).toBe(true);
  });

  it('ignores stale responses from superseded worker generations or runIds', () => {
    const workers: FakeWorker[] = [];
    const onBoardLoaded = vi.fn();
    const onFrame = vi.fn();
    const onStatus = vi.fn();
    const onError = vi.fn();

    const controller = new WorkerController({
      wasmUrl: 'https://example.test/pcb_wasm_bg.wasm',
      createWorker: () => {
        const w = new FakeWorker();
        workers.push(w);
        return w;
      },
      callbacks: { onBoardLoaded, onFrame, onStatus, onError },
    });

    controller.loadBoardForReference('kick_drum', '(kicad_pcb 1)', null);
    const worker1 = workers[0]!;
    worker1.emit({ type: 'ready' });

    // Switch to another board, which terminates worker1 and spawns worker2
    controller.loadBoardForReference('snare_drum', '(kicad_pcb 2)', null);
    expect(worker1.terminated).toBe(true);
    expect(workers).toHaveLength(2);

    // Late message from worker1 must be dropped
    worker1.emit({ type: 'boardLoaded', requestId: 1, scene: makeStubStaticScene('kick_drum') });
    expect(onBoardLoaded).not.toHaveBeenCalled();

    // worker2 completes normally
    const worker2 = workers[1]!;
    worker2.emit({ type: 'ready' });
    const req2 = worker2.posted[1]!;
    if (req2.type !== 'loadBoard') throw new Error('expected loadBoard');
    const snareScene = makeStubStaticScene('snare_drum');
    worker2.emit({ type: 'boardLoaded', requestId: req2.requestId, scene: snareScene });
    expect(onBoardLoaded).toHaveBeenCalledTimes(1);
    expect(onBoardLoaded).toHaveBeenCalledWith(snareScene);

    // Wrong runId frame must be ignored
    worker2.emit({ type: 'frameData', runId: 9999, frame: makeStubFrame() });
    expect(onFrame).not.toHaveBeenCalled();

    controller.dispose();
  });
});
