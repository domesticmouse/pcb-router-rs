/// <reference lib="webworker" />

import init, { type EncodedFrame, WasmSession } from '../wasm-pkg/pcb_wasm.js';
import { decodeDynamicFrameScene, decodeStaticBoardScene } from '../renderer/decode.ts';
import type { DynamicFrameScene } from '../renderer/types.ts';
import { classifyWorkerError } from './classify.ts';
import type { EventMeta, WorkerErrorKind, WorkerRequest, WorkerResponse } from './protocol.ts';

declare const self: DedicatedWorkerGlobalScope;

const LAST_PANIC_GLOBAL_KEY = '__pcbLastPanicMessage';

let session: WasmSession | null = null;
let initialized = false;
let initializing = false;
const pendingQueue: WorkerRequest[] = [];

interface FrameBufferHandle {
  meta_json(): string;
  tracks_buffer(): Float32Array;
  vias_buffer(): Float32Array;
  pour_vertices(): Float32Array | undefined;
  pour_indices(): Uint32Array | undefined;
}

interface RawProgressMeta {
  totalEvents: number;
  evictedCount?: number;
  activePhase: string;
  elapsedMs: number;
  eventMeta: EventMeta;
}

interface RawRunCompleteMeta {
  totalEvents: number;
  evictedCount?: number;
  elapsedMs: number;
  eventMeta: EventMeta;
}

function post(response: WorkerResponse, transfer: Transferable[] = []): void {
  self.postMessage(response, transfer);
}

function readAndClearLastPanicMessage(): string {
  const g = globalThis as Record<string, unknown>;
  const raw = g[LAST_PANIC_GLOBAL_KEY];
  g[LAST_PANIC_GLOBAL_KEY] = '';
  return typeof raw === 'string' ? raw.trim() : '';
}

function extractFrame(handle: FrameBufferHandle): {
  frame: DynamicFrameScene;
  transfer: Transferable[];
} {
  const metaJson = handle.meta_json();
  const tracksBuffer = handle.tracks_buffer();
  const viasBuffer = handle.vias_buffer();
  const pourVertices = handle.pour_vertices();
  const pourIndices = handle.pour_indices();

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

  return { frame, transfer };
}

function postFrameFromHandle(runId: number, handle: EncodedFrame): void {
  let eventMetaJson: string;
  let extracted: { frame: DynamicFrameScene; transfer: Transferable[] };
  try {
    eventMetaJson = handle.event_meta_json();
    extracted = extractFrame(handle);
  } finally {
    handle.free();
  }

  const eventMeta = JSON.parse(eventMetaJson) as EventMeta;
  post({ type: 'frameData', runId, eventMeta, frame: extracted.frame }, extracted.transfer);
}

function postError(
  err: unknown,
  defaultKind: WorkerErrorKind,
  ids: { readonly requestId?: number; readonly runId?: number } = {},
): void {
  const classified = classifyWorkerError(err, readAndClearLastPanicMessage(), defaultKind);
  post({
    type: 'error',
    ...(ids.requestId !== undefined ? { requestId: ids.requestId } : {}),
    ...(ids.runId !== undefined ? { runId: ids.runId } : {}),
    fatal: classified.fatal,
    kind: classified.kind,
    message: classified.message,
  });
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
        postError(err, 'init');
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
        postError(err, 'parse', { requestId: msg.requestId });
      }
      break;
    }

    case 'loadReference': {
      readAndClearLastPanicMessage();
      try {
        postFrameFromHandle(msg.runId, session.load_reference(msg.runId));
      } catch (err) {
        postError(err, 'internal', { runId: msg.runId });
      }
      break;
    }

    case 'startRun': {
      readAndClearLastPanicMessage();
      try {
        const resultHandle = session.start_run(
          msg.runId,
          msg.mode,
          (progressMetaJson: string, frameHandle: EncodedFrame) => {
            let extracted: { frame: DynamicFrameScene; transfer: Transferable[] };
            try {
              extracted = extractFrame(frameHandle);
            } finally {
              frameHandle.free();
            }
            const meta = JSON.parse(progressMetaJson) as RawProgressMeta;
            post(
              {
                type: 'progress',
                runId: msg.runId,
                totalEvents: meta.totalEvents,
                evictedCount: meta.evictedCount ?? 0,
                activePhase: meta.activePhase,
                elapsedMs: meta.elapsedMs,
                eventMeta: meta.eventMeta,
                frame: extracted.frame,
              },
              extracted.transfer,
            );
          },
        );

        let runMetaJson: string;
        let extracted: { frame: DynamicFrameScene; transfer: Transferable[] };
        try {
          runMetaJson = resultHandle.run_meta_json();
          extracted = extractFrame(resultHandle);
        } finally {
          resultHandle.free();
        }

        const meta = JSON.parse(runMetaJson) as RawRunCompleteMeta;
        post(
          {
            type: 'runComplete',
            runId: msg.runId,
            totalEvents: meta.totalEvents,
            evictedCount: meta.evictedCount ?? 0,
            elapsedMs: meta.elapsedMs,
            eventMeta: meta.eventMeta,
            frame: extracted.frame,
          },
          extracted.transfer,
        );
      } catch (err) {
        postError(err, 'route', { runId: msg.runId });
      }
      break;
    }

    case 'getFrame': {
      readAndClearLastPanicMessage();
      try {
        postFrameFromHandle(
          msg.runId,
          session.get_frame(msg.runId, msg.frameIndex, msg.knownPourRevision),
        );
      } catch (err) {
        postError(err, 'internal', { runId: msg.runId });
      }
      break;
    }
  }
}

// Register onmessage synchronously at module evaluation time before any await.
self.onmessage = (event: MessageEvent<WorkerRequest>) => {
  handleMessage(event.data);
};
