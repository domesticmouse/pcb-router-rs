import {
  decodeDynamicFrameScene,
  decodeEventMeta,
  decodeProgressMeta,
  decodeRunCompleteMeta,
  decodeStaticBoardScene,
} from '../renderer/decode.ts';
import type { DynamicFrameScene } from '../renderer/types.ts';
import { classifyWorkerError } from './classify.ts';
import type { WorkerErrorKind, WorkerRequest, WorkerResponse } from './protocol.ts';

export interface StaticBoardHandleLike {
  meta_json(): string;
  poly_vertices(): Float32Array;
  poly_indices(): Uint32Array;
  sdf_instances(): Float32Array;
  free(): void;
}

export interface FrameBufferHandleLike {
  meta_json(): string;
  tracks_buffer(): Float32Array;
  vias_buffer(): Float32Array;
  pour_vertices(): Float32Array | undefined;
  pour_indices(): Uint32Array | undefined;
  free(): void;
}

export interface EncodedFrameHandleLike extends FrameBufferHandleLike {
  event_meta_json(): string;
}

export interface EncodedRunResultHandleLike extends FrameBufferHandleLike {
  run_meta_json(): string;
}

export interface WasmSessionLike {
  load_board(pcbText: string, proText?: string | null): StaticBoardHandleLike;
  load_reference(runId: number): EncodedFrameHandleLike;
  start_run(
    runId: number,
    mode: string,
    onProgress: (progressMetaJson: string, frameHandle: EncodedFrameHandleLike) => void,
  ): EncodedRunResultHandleLike;
  get_frame(
    runId: number,
    frameIndex: number,
    knownPourRevision?: number | null,
  ): EncodedFrameHandleLike;
}

export interface WorkerHandlerDeps {
  readonly initWasm: (wasmUrl: string) => Promise<void>;
  readonly createSession: () => WasmSessionLike;
  readonly post: (response: WorkerResponse, transfer?: Transferable[]) => void;
  readonly readAndClearLastPanicMessage: () => string;
}

function extractFrame(handle: FrameBufferHandleLike): {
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

/**
 * Create the stateful message handler used by `router.worker.ts`, decoupled from
 * `DedicatedWorkerGlobalScope` and compiled WASM bindings for pure-Node unit testing.
 */
export function createWorkerMessageHandler(deps: WorkerHandlerDeps): (msg: WorkerRequest) => void {
  let session: WasmSessionLike | null = null;
  let initialized = false;
  let initializing = false;
  const pendingQueue: WorkerRequest[] = [];

  function postError(
    err: unknown,
    defaultKind: WorkerErrorKind,
    ids: { readonly requestId?: number; readonly runId?: number } = {},
  ): void {
    const classified = classifyWorkerError(err, deps.readAndClearLastPanicMessage(), defaultKind);
    deps.post({
      type: 'error',
      ...(ids.requestId !== undefined ? { requestId: ids.requestId } : {}),
      ...(ids.runId !== undefined ? { runId: ids.runId } : {}),
      fatal: classified.fatal,
      kind: classified.kind,
      message: classified.message,
    });
  }

  function postFrameFromHandle(runId: number, handle: EncodedFrameHandleLike): void {
    let eventMetaJson: string;
    let extracted: { frame: DynamicFrameScene; transfer: Transferable[] };
    try {
      eventMetaJson = handle.event_meta_json();
      extracted = extractFrame(handle);
    } finally {
      handle.free();
    }

    const eventMeta = decodeEventMeta(eventMetaJson);
    deps.post({ type: 'frameData', runId, eventMeta, frame: extracted.frame }, extracted.transfer);
  }

  function handleMessage(msg: WorkerRequest): void {
    if (msg.type === 'init') {
      if (initialized || initializing) {
        return;
      }
      initializing = true;
      void (async () => {
        try {
          await deps.initWasm(msg.wasmUrl);
          session = deps.createSession();
          initialized = true;
          initializing = false;
          deps.post({ type: 'ready' });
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
        deps.readAndClearLastPanicMessage();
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
          deps.post({ type: 'boardLoaded', requestId: msg.requestId, scene }, [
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
        deps.readAndClearLastPanicMessage();
        try {
          postFrameFromHandle(msg.runId, session.load_reference(msg.runId));
        } catch (err) {
          postError(err, 'internal', { runId: msg.runId });
        }
        break;
      }

      case 'startRun': {
        deps.readAndClearLastPanicMessage();
        try {
          const resultHandle = session.start_run(
            msg.runId,
            msg.mode,
            (progressMetaJson: string, frameHandle: EncodedFrameHandleLike) => {
              try {
                let extracted: { frame: DynamicFrameScene; transfer: Transferable[] };
                try {
                  extracted = extractFrame(frameHandle);
                } finally {
                  frameHandle.free();
                }
                const meta = decodeProgressMeta(progressMetaJson);
                deps.post(
                  {
                    type: 'progress',
                    runId: msg.runId,
                    totalEvents: meta.totalEvents,
                    evictedCount: meta.evictedCount,
                    activePhase: meta.activePhase,
                    elapsedMs: meta.elapsedMs,
                    eventMeta: meta.eventMeta,
                    frame: extracted.frame,
                  },
                  extracted.transfer,
                );
              } catch (err) {
                // `js_sys::Function::call2` in `pcb-wasm` catches JS exceptions from `on_progress`,
                // so report progress decode/buffer errors explicitly rather than letting them drop.
                postError(err, 'internal', { runId: msg.runId });
              }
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

          const meta = decodeRunCompleteMeta(runMetaJson);
          deps.post(
            {
              type: 'runComplete',
              runId: msg.runId,
              totalEvents: meta.totalEvents,
              evictedCount: meta.evictedCount,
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
        deps.readAndClearLastPanicMessage();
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

  return handleMessage;
}
