import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';
import type { FixtureIndexEntry, WorkerRequest, WorkerResponse } from './protocol.ts';

export type ControllerStatus = 'idle' | 'loading' | 'ready' | 'error';

export interface WorkerLike {
  onmessage: ((event: MessageEvent<WorkerResponse>) => void) | null;
  onerror: ((event: ErrorEvent) => void) | null;
  onmessageerror: ((event: MessageEvent) => void) | null;
  postMessage(message: WorkerRequest, transfer?: Transferable[]): void;
  terminate(): void;
}

export interface WorkerControllerCallbacks {
  onBoardLoaded: (scene: StaticBoardScene) => void;
  onFrame: (frame: DynamicFrameScene) => void;
  onStatus: (status: ControllerStatus) => void;
  onError: (message: string) => void;
}

export interface WorkerControllerOptions {
  wasmUrl: string;
  createWorker?: () => WorkerLike;
  callbacks: WorkerControllerCallbacks;
}

interface PendingLoadIntent {
  readonly fixtureId: string;
  readonly pcbText: string;
  readonly proText: string | null;
}

const DEFAULT_FIXTURE_ID = 'kick_drum';

/**
 * Fetch the sorted fixture index emitted by the Vite fixture plugin (`fixtures/index.json`).
 */
export async function fetchFixtureIndex(
  baseUri: string = document.baseURI,
  signal?: AbortSignal,
): Promise<FixtureIndexEntry[]> {
  const url = new URL('fixtures/index.json', baseUri);
  const res = await fetch(url, { signal });
  if (!res.ok) {
    throw new Error(`Failed to fetch fixtures/index.json (${res.status} ${res.statusText})`);
  }
  const data: unknown = await res.json();
  if (!Array.isArray(data)) {
    throw new Error('Invalid fixtures/index.json: expected array');
  }
  return data.filter(
    (item): item is FixtureIndexEntry =>
      typeof item === 'object' &&
      item !== null &&
      typeof (item as { id?: unknown }).id === 'string' &&
      typeof (item as { hasPro?: unknown }).hasPro === 'boolean',
  );
}

/**
 * Pick the default fixture (`kick_drum` if present, otherwise the first alphabetical entry).
 */
export function selectDefaultFixture(
  entries: readonly FixtureIndexEntry[],
): FixtureIndexEntry | null {
  return entries.find((entry) => entry.id === DEFAULT_FIXTURE_ID) ?? entries[0] ?? null;
}

/**
 * Imperative Dedicated Web Worker orchestrator living strictly outside Svelte reactive proxies.
 *
 * Enforces:
 * - Single-worker invariant (synchronously terminates any prior worker before spawning a new one)
 * - Monotonic `workerGen`, `requestId`, and `runId` fencing against stale `postMessage` frames
 * - `AbortController` cancellation of in-flight fixture fetches
 * - 1-slot `pendingIntent` coalescing while a fresh worker boots (`init` -> `ready`)
 */
export class WorkerController {
  private readonly wasmUrl: string;
  private readonly createWorker: () => WorkerLike;
  private readonly callbacks: WorkerControllerCallbacks;

  private worker: WorkerLike | null = null;
  private workerGen = 0;
  private workerReady = false;
  private workerLoadedFixtureId: string | null = null;
  private nextRequestId = 0;
  private activeRequestId = 0;
  private nextRunId = 0;
  private activeRunId = 0;
  private pendingIntent: PendingLoadIntent | null = null;
  private fetchAbort: AbortController | null = null;
  private disposed = false;

  constructor(options: WorkerControllerOptions) {
    this.wasmUrl = options.wasmUrl;
    this.createWorker =
      options.createWorker ??
      (() => new Worker(new URL('./router.worker.ts', import.meta.url), { type: 'module' }));
    this.callbacks = options.callbacks;
  }

  /**
   * Fetch `<entry.id>.kicad_pcb` (and optional `.kicad_pro`) and load it in `KiCad Reference` mode.
   */
  async loadFixtureForReference(
    entry: FixtureIndexEntry,
    baseUri: string = document.baseURI,
  ): Promise<void> {
    if (this.disposed) return;

    this.fetchAbort?.abort();
    const abort = new AbortController();
    this.fetchAbort = abort;
    this.callbacks.onStatus('loading');

    try {
      const pcbUrl = new URL(`fixtures/${entry.id}.kicad_pcb`, baseUri);
      const pcbPromise = fetch(pcbUrl, { signal: abort.signal }).then(async (res) => {
        if (!res.ok) {
          throw new Error(
            `Failed to fetch ${entry.id}.kicad_pcb (${res.status} ${res.statusText})`,
          );
        }
        return res.text();
      });

      const proPromise: Promise<string | null> = entry.hasPro
        ? fetch(new URL(`fixtures/${entry.id}.kicad_pro`, baseUri), { signal: abort.signal }).then(
            async (res) => {
              if (!res.ok) {
                throw new Error(
                  `Failed to fetch ${entry.id}.kicad_pro (${res.status} ${res.statusText})`,
                );
              }
              return res.text();
            },
          )
        : Promise.resolve(null);

      const [pcbText, proText] = await Promise.all([pcbPromise, proPromise]);
      if (abort.signal.aborted || this.disposed) {
        return;
      }
      this.loadBoardForReference(entry.id, pcbText, proText);
    } catch (err) {
      if (abort.signal.aborted || this.disposed) {
        return;
      }
      const message = err instanceof Error ? err.message : String(err);
      this.callbacks.onStatus('error');
      this.callbacks.onError(message);
    }
  }

  /**
   * Load raw `.kicad_pcb` (and optional `.kicad_pro`) text into the worker and request
   * `KiCad Reference` frame 0.
   */
  loadBoardForReference(fixtureId: string, pcbText: string, proText: string | null): void {
    if (this.disposed) return;

    this.callbacks.onStatus('loading');
    const intent: PendingLoadIntent = { fixtureId, pcbText, proText };

    // Always recycle the worker when switching fixtures or when no worker exists yet.
    if (!this.worker || this.workerLoadedFixtureId !== null || this.activeRequestId > 0) {
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    if (!this.workerReady) {
      this.pendingIntent = intent;
      return;
    }

    this.dispatchLoadBoard(intent);
  }

  dispose(): void {
    this.disposed = true;
    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.pendingIntent = null;
    this.terminateWorker();
  }

  private terminateWorker(): void {
    if (this.worker) {
      this.worker.onmessage = null;
      this.worker.onerror = null;
      this.worker.onmessageerror = null;
      this.worker.terminate();
      this.worker = null;
    }
    this.workerReady = false;
    this.workerLoadedFixtureId = null;
  }

  private spawnFreshWorker(): void {
    this.terminateWorker();
    const gen = ++this.workerGen;
    const worker = this.createWorker();
    this.worker = worker;

    worker.onmessage = (event) => {
      if (this.disposed || gen !== this.workerGen) {
        return;
      }
      this.handleResponse(event.data);
    };

    worker.onerror = (event) => {
      if (this.disposed || gen !== this.workerGen) {
        return;
      }
      const message = event.message || 'Web Worker crashed unexpectedly';
      this.terminateWorker();
      this.callbacks.onStatus('error');
      this.callbacks.onError(message);
    };

    worker.onmessageerror = () => {
      if (this.disposed || gen !== this.workerGen) {
        return;
      }
      this.terminateWorker();
      this.callbacks.onStatus('error');
      this.callbacks.onError('Failed to deserialize message from Web Worker');
    };

    worker.postMessage({ type: 'init', wasmUrl: this.wasmUrl });
  }

  private dispatchLoadBoard(intent: PendingLoadIntent): void {
    if (!this.worker || !this.workerReady) {
      this.pendingIntent = intent;
      return;
    }
    const requestId = ++this.nextRequestId;
    this.activeRequestId = requestId;
    this.workerLoadedFixtureId = intent.fixtureId;
    this.worker.postMessage({
      type: 'loadBoard',
      requestId,
      pcbText: intent.pcbText,
      proText: intent.proText,
    });
  }

  private handleResponse(msg: WorkerResponse): void {
    switch (msg.type) {
      case 'ready': {
        this.workerReady = true;
        const intent = this.pendingIntent;
        this.pendingIntent = null;
        if (intent) {
          this.dispatchLoadBoard(intent);
        }
        break;
      }
      case 'boardLoaded': {
        if (msg.requestId !== this.activeRequestId) {
          return;
        }
        this.callbacks.onBoardLoaded(msg.scene);
        const runId = ++this.nextRunId;
        this.activeRunId = runId;
        this.worker?.postMessage({ type: 'loadReference', runId });
        break;
      }
      case 'frameData': {
        if (msg.runId !== this.activeRunId) {
          return;
        }
        this.callbacks.onFrame(msg.frame);
        this.callbacks.onStatus('ready');
        break;
      }
      case 'error': {
        if (msg.requestId !== undefined && msg.requestId !== this.activeRequestId) {
          return;
        }
        if (msg.runId !== undefined && msg.runId !== this.activeRunId) {
          return;
        }
        if (msg.fatal) {
          this.terminateWorker();
        }
        this.callbacks.onStatus('error');
        this.callbacks.onError(msg.message);
        break;
      }
      case 'progress':
      case 'runComplete':
        // Slice 2 live routing messages
        break;
    }
  }
}
