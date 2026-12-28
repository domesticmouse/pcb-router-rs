/// <reference lib="webworker" />

import init, { WasmSession } from '../wasm-pkg/pcb_wasm.js';
import { decodeDynamicFrameScene, decodeStaticBoardScene } from '../renderer/decode.ts';
import type { WorkerErrorKind, WorkerRequest, WorkerResponse } from './protocol.ts';

declare const self: DedicatedWorkerGlobalScope;

const LAST_PANIC_GLOBAL_KEY = '__pcbLastPanicMessage';

let session: WasmSession | null = null;
let initialized = false;
let initializing = false;
const pendingQueue: WorkerRequest[] = [];

function post(response: WorkerResponse, transfer: Transferable[] = []): void {
  self.postMessage(response, transfer);
}

function readAndClearLastPanicMessage(): string {
  const g = globalThis as Record<string, unknown>;
  const raw = g[LAST_PANIC_GLOBAL_KEY];
  g[LAST_PANIC_GLOBAL_KEY] = '';
  return typeof raw === 'string' ? raw.trim() : '';
}

function classifyError(
  err: unknown,
  defaultKind: WorkerErrorKind,
): { fatal: boolean; kind: WorkerErrorKind; message: string } {
  const panicMsg = readAndClearLastPanicMessage();

  if (err instanceof WebAssembly.RuntimeError) {
    if (panicMsg.length > 0) {
      return {
        fatal: true,
        kind: 'panic',
        message: `WASM panic: ${panicMsg}`,
      };
    }
    return {
      fatal: true,
      kind: 'oom',
      message: 'WASM runtime abort (probable out-of-memory allocation failure).',
    };
  }

  if (err instanceof RangeError) {
    return {
      fatal: true,
      kind: 'oom',
      message: `Memory allocation failed: ${err.message}`,
    };
  }

  const message = typeof err === 'string' ? err : err instanceof Error ? err.message : String(err);
  return {
    fatal: defaultKind === 'init',
    kind: defaultKind,
    message,
  };
}

function handleMessage(msg: WorkerRequest): void {
  if (msg.type === 'init') {
    if (initialized || initializing) {
      return;
    }
    initializing = true;
    void (async () => {
      try {
        await init({ module_or_path: msg.wasmUrl });
        session = new WasmSession();
        initialized = true;
        initializing = false;
        post({ type: 'ready' });
        while (pendingQueue.length > 0) {
          const next = pendingQueue.shift();
          if (next) {
            handleMessage(next);
          }
        }
      } catch (err) {
        initializing = false;
        const classified = classifyError(err, 'init');
        post({
          type: 'error',
          fatal: true,
          kind: classified.kind,
          message: classified.message,
        });
      }
    })();
    return;
  }

  if (!initialized || !session) {
    pendingQueue.push(msg);
    return;
  }

  switch (msg.type) {
    case 'loadBoard': {
      readAndClearLastPanicMessage();
      try {
        const handle = session.load_board(msg.pcbText, msg.proText);
        let metaJson: string;
        let polyVertices: Float32Array;
        let polyIndices: Uint32Array;
        let sdfInstances: Float32Array;
        try {
          metaJson = handle.meta_json();
          polyVertices = handle.poly_vertices();
          polyIndices = handle.poly_indices();
          sdfInstances = handle.sdf_instances();
        } finally {
          handle.free();
        }

        const scene = decodeStaticBoardScene(metaJson, polyVertices, polyIndices, sdfInstances);
        post({ type: 'boardLoaded', requestId: msg.requestId, scene }, [
          polyVertices.buffer,
          polyIndices.buffer,
          sdfInstances.buffer,
        ]);
      } catch (err) {
        const classified = classifyError(err, 'parse');
        post({
          type: 'error',
          requestId: msg.requestId,
          fatal: classified.fatal,
          kind: classified.kind,
          message: classified.message,
        });
      }
      break;
    }

    case 'loadReference': {
      readAndClearLastPanicMessage();
      try {
        const handle = session.load_reference(msg.runId);
        let metaJson: string;
        let tracksBuffer: Float32Array;
        let viasBuffer: Float32Array;
        let pourVertices: Float32Array | undefined;
        let pourIndices: Uint32Array | undefined;
        try {
          metaJson = handle.meta_json();
          tracksBuffer = handle.tracks_buffer();
          viasBuffer = handle.vias_buffer();
          pourVertices = handle.pour_vertices();
          pourIndices = handle.pour_indices();
        } finally {
          handle.free();
        }

        const frame = decodeDynamicFrameScene(
          metaJson,
          tracksBuffer,
          viasBuffer,
          pourVertices,
          pourIndices,
        );
        const transfer: Transferable[] = [tracksBuffer.buffer, viasBuffer.buffer];
        if (pourVertices) transfer.push(pourVertices.buffer);
        if (pourIndices) transfer.push(pourIndices.buffer);

        post({ type: 'frameData', runId: msg.runId, frame }, transfer);
      } catch (err) {
        const classified = classifyError(err, 'internal');
        post({
          type: 'error',
          runId: msg.runId,
          fatal: classified.fatal,
          kind: classified.kind,
          message: classified.message,
        });
      }
      break;
    }

    case 'startRun':
    case 'getFrame': {
      post({
        type: 'error',
        runId: msg.runId,
        fatal: false,
        kind: 'internal',
        message: `Worker request "${msg.type}" is not implemented in Slice 1.`,
      });
      break;
    }
  }
}

// Register onmessage synchronously at module evaluation time before any await.
self.onmessage = (event: MessageEvent<WorkerRequest>) => {
  handleMessage(event.data);
};
