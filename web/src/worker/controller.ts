import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';
import type {
  EngineMode,
  EventMeta,
  FixtureIndexEntry,
  RoutedMode,
  RunStatus,
  ScrubMode,
  WorkerRequest,
  WorkerResponse,
} from './protocol.ts';

export const ELAPSED_TICK_MS = 250; // 4 Hz main-thread elapsed timer in Running
export const UNKNOWN_POUR_REVISION = 0xffff_ffff;

export interface RunTelemetry {
  readonly status: RunStatus;
  readonly activePhase: string | null;
  readonly elapsedMs: number;
  readonly totalEvents: number;
  readonly currentFrameIndex: number;
  readonly scrubMode: ScrubMode;
  readonly eventMeta: EventMeta | null;
}

export interface WorkerLike {
  onmessage: ((event: MessageEvent<WorkerResponse>) => void) | null;
  onerror: ((event: ErrorEvent) => void) | null;
  onmessageerror: ((event: MessageEvent) => void) | null;
  postMessage(message: WorkerRequest, transfer?: Transferable[]): void;
  terminate(): void;
}

export interface WorkerControllerCallbacks {
  onBoardLoaded: (scene: StaticBoardScene, options: { readonly refitCamera: boolean }) => void;
  onFrame: (frame: DynamicFrameScene) => void;
  onTelemetry: (telemetry: RunTelemetry) => void;
  onError: (message: string) => void;
}

export interface WorkerControllerOptions {
  wasmUrl: string;
  createWorker?: () => WorkerLike;
  fetchFn?: typeof fetch;
  now?: () => number;
  setIntervalFn?: (fn: () => void, ms: number) => ReturnType<typeof setInterval>;
  clearIntervalFn?: (id: ReturnType<typeof setInterval>) => void;
  callbacks: WorkerControllerCallbacks;
}

interface CommittedFixture {
  readonly fixtureId: string;
  readonly pcbText: string;
  readonly proText: string | null;
}

type PendingIntent =
  | {
      readonly kind: 'loadFixture';
      readonly fixtureId: string;
      readonly pcbText: string;
      readonly proText: string | null;
      readonly mode: EngineMode;
      readonly refitCamera: boolean;
    }
  | {
      readonly kind: 'run';
      readonly mode: RoutedMode;
    }
  | {
      readonly kind: 'reference';
    };

interface InFlightLoad {
  readonly requestId: number;
  readonly fixture: CommittedFixture;
  readonly refitCamera: boolean;
  readonly afterLoad:
    { readonly kind: 'reference' } | { readonly kind: 'run'; readonly mode: RoutedMode };
}

const DEFAULT_FIXTURE_ID = 'kick_drum';

/**
 * Fetch the sorted fixture index emitted by the Vite fixture plugin (`fixtures/index.json`).
 */
export async function fetchFixtureIndex(
  baseUri: string = document.baseURI,
  signal?: AbortSignal,
  fetchFn: typeof fetch = (input, init) => globalThis.fetch(input, init),
): Promise<FixtureIndexEntry[]> {
  const url = new URL('fixtures/index.json', baseUri);
  const res = await fetchFn(url, { signal });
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
 * - Closure-captured monotonic `workerGen`, `requestId`, and `runId` fencing
 * - `AbortController` cancellation of in-flight fixture fetches
 * - 1-slot `pendingIntent` coalescing while a fresh worker boots (`init` -> `ready`)
 * - Hard-cancel `stop()` via `worker.terminate()` + eager unloaded-worker respawn
 * - Lazy re-hydration of retained fixture strings on next `Run` or `KiCad Reference` switch
 * - Unconditional worker recycle on fixture switch, `Stop`, fatal crash/OOM, and before any
 *   subsequent routed `Run` (never terminating on normal run completion so `TimelineStore` stays live)
 * - 4 Hz main-thread elapsed timer while `Running` (no automatic wall-clock timeout)
 */
export class WorkerController {
  private readonly wasmUrl: string;
  private readonly createWorker: () => WorkerLike;
  private readonly fetchFn: typeof fetch;
  private readonly now: () => number;
  private readonly setIntervalFn: (fn: () => void, ms: number) => ReturnType<typeof setInterval>;
  private readonly clearIntervalFn: (id: ReturnType<typeof setInterval>) => void;
  private readonly callbacks: WorkerControllerCallbacks;

  private worker: WorkerLike | null = null;
  private workerGen = 0;
  private workerReady = false;
  private workerLoadedFixtureId: string | null = null;
  private hasExecutedRoutedRun = false;

  private nextRequestId = 0;
  private activeRequestId = 0;
  private inFlightLoad: InFlightLoad | null = null;

  private nextRunId = 0;
  private activeRunId = 0;

  private committedFixture: CommittedFixture | null = null;
  private activeMode: EngineMode = 'reference';
  private scrubMode: ScrubMode = 'FollowLive';
  private currentFrameIndex = 0;
  private renderedPourRevision = UNKNOWN_POUR_REVISION;
  private latestFrame: DynamicFrameScene | null = null;
  private latestEventMeta: EventMeta | null = null;
  private latestPours: DynamicFrameScene['pours'] = undefined;
  private pinnedMissedPourUpdate = false;
  private frameRequestInFlight = false;
  private pendingScrubFrameIndex: number | null = null;
  private pendingIntent: PendingIntent | null = null;
  private fetchAbort: AbortController | null = null;

  private status: RunStatus = 'Idle';
  private activePhase: string | null = null;
  private elapsedMs = 0;
  private totalEvents = 0;
  private eventMeta: EventMeta | null = null;

  private runStartedAtMs = 0;
  private elapsedTimerId: ReturnType<typeof setInterval> | null = null;
  private disposed = false;

  constructor(options: WorkerControllerOptions) {
    this.wasmUrl = options.wasmUrl;
    this.createWorker =
      options.createWorker ??
      (() => new Worker(new URL('./router.worker.ts', import.meta.url), { type: 'module' }));
    this.fetchFn = options.fetchFn ?? ((input, init) => globalThis.fetch(input, init));
    this.now = options.now ?? (() => performance.now());
    this.setIntervalFn = options.setIntervalFn ?? ((fn, ms) => globalThis.setInterval(fn, ms));
    this.clearIntervalFn = options.clearIntervalFn ?? ((id) => globalThis.clearInterval(id));
    this.callbacks = options.callbacks;
  }

  getStatus(): RunStatus {
    return this.status;
  }

  getCommittedFixtureId(): string | null {
    return this.committedFixture?.fixtureId ?? null;
  }

  getScrubMode(): ScrubMode {
    return this.scrubMode;
  }

  getCurrentFrameIndex(): number {
    return this.currentFrameIndex;
  }

  toggleLive(): void {
    this.setScrubMode(this.scrubMode === 'FollowLive' ? 'Pinned' : 'FollowLive');
  }

  setScrubMode(mode: ScrubMode): void {
    if (this.status !== 'Running' && this.status !== 'Finished') {
      return;
    }
    const prev = this.scrubMode;
    this.scrubMode = mode;

    if (prev === 'Pinned' && mode === 'FollowLive') {
      if (this.status === 'Finished' && this.totalEvents > 0) {
        const lastIndex = this.totalEvents - 1;
        if (this.currentFrameIndex !== lastIndex && this.worker && this.workerReady) {
          this.setTelemetry(
            this.status,
            this.activePhase,
            this.elapsedMs,
            this.totalEvents,
            this.eventMeta,
          );
          this.dispatchGetFrame(lastIndex);
          return;
        }
      } else if (this.status === 'Running' && this.latestFrame) {
        const frameToEmit: DynamicFrameScene =
          this.pinnedMissedPourUpdate && this.latestFrame.pours === undefined
            ? { ...this.latestFrame, pours: this.latestPours }
            : this.latestFrame;
        this.pinnedMissedPourUpdate = false;
        this.emitFrame(frameToEmit);
        this.setTelemetry(
          this.status,
          this.activePhase,
          this.elapsedMs,
          this.totalEvents,
          this.latestEventMeta ?? this.eventMeta,
        );
        return;
      }
    }

    if (prev !== mode) {
      this.setTelemetry(
        this.status,
        this.activePhase,
        this.elapsedMs,
        this.totalEvents,
        this.eventMeta,
      );
    }
  }

  /**
   * Request a specific post-run timeline frame via `getFrame`, switching `ScrubMode` to `Pinned`
   * and passing `renderedPourRevision` so adjacent frames sharing a pour revision skip
   * re-triangulation in WASM. At most one `getFrame` is in flight at a time so `knownPourRevision`
   * never desynchronizes across rapid slider scrubs.
   */
  requestFrame(frameIndex: number): void {
    if (
      this.disposed ||
      this.status !== 'Finished' ||
      this.totalEvents <= 0 ||
      !this.worker ||
      !this.workerReady
    ) {
      return;
    }
    const clamped = Math.max(0, Math.min(this.totalEvents - 1, Math.trunc(frameIndex)));
    this.scrubMode = 'Pinned';
    this.setTelemetry(
      this.status,
      this.activePhase,
      this.elapsedMs,
      this.totalEvents,
      this.eventMeta,
    );
    this.dispatchGetFrame(clamped);
  }

  private dispatchGetFrame(frameIndex: number): void {
    if (!this.worker || !this.workerReady) return;
    if (this.frameRequestInFlight) {
      this.pendingScrubFrameIndex = frameIndex;
      return;
    }
    this.frameRequestInFlight = true;
    this.pendingScrubFrameIndex = null;
    this.worker.postMessage({
      type: 'getFrame',
      runId: this.activeRunId,
      frameIndex,
      knownPourRevision: this.renderedPourRevision,
    });
  }

  private emitFrame(frame: DynamicFrameScene): void {
    this.renderedPourRevision = frame.pourRevision;
    this.currentFrameIndex = frame.frameIndex;
    this.callbacks.onFrame(frame);
  }

  private resetLatestFrameCache(): void {
    this.currentFrameIndex = 0;
    this.renderedPourRevision = UNKNOWN_POUR_REVISION;
    this.latestFrame = null;
    this.latestEventMeta = null;
    this.latestPours = undefined;
    this.pinnedMissedPourUpdate = false;
    this.frameRequestInFlight = false;
    this.pendingScrubFrameIndex = null;
  }

  /**
   * Fetch `<entry.id>.kicad_pcb` (and optional `.kicad_pro`) and load it in `mode`, refitting
   * `Camera` and resetting `LayerVisibility`.
   */
  async loadFixture(
    entry: FixtureIndexEntry,
    mode: EngineMode,
    baseUri: string = document.baseURI,
  ): Promise<void> {
    if (this.disposed) return;

    this.fetchAbort?.abort();
    const abort = new AbortController();
    this.fetchAbort = abort;

    this.stopElapsedTimer();
    this.activeMode = mode;
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRequestId = ++this.nextRequestId;
    const hadInFlightLoad = this.inFlightLoad !== null;
    this.inFlightLoad = null;
    this.activeRunId = ++this.nextRunId;
    this.pendingIntent = null;

    // Terminate any running, parsing, or previously loaded worker immediately on fixture switch.
    if (
      this.worker &&
      (this.workerLoadedFixtureId !== null || this.hasExecutedRoutedRun || hadInFlightLoad)
    ) {
      this.terminateWorker();
    }

    this.setTelemetry('Loading', null, 0, 0, null);

    try {
      const fetchFixtureText = async (filename: string): Promise<string> => {
        const res = await this.fetchFn(new URL(`fixtures/${filename}`, baseUri), {
          signal: abort.signal,
        });
        if (!res.ok) {
          throw new Error(`Failed to fetch ${filename} (${res.status} ${res.statusText})`);
        }
        return res.text();
      };

      const pcbPromise = fetchFixtureText(`${entry.id}.kicad_pcb`);
      const proPromise: Promise<string | null> = entry.hasPro
        ? fetchFixtureText(`${entry.id}.kicad_pro`)
        : Promise.resolve(null);

      const [pcbText, proText] = await Promise.all([pcbPromise, proPromise]);
      if (abort.signal.aborted || this.disposed) {
        return;
      }
      this.loadBoardStrings(entry.id, pcbText, proText, mode);
    } catch (err) {
      if (abort.signal.aborted || this.disposed) {
        return;
      }
      const message = err instanceof Error ? err.message : String(err);
      this.setTelemetry(
        'Error',
        this.activePhase,
        this.elapsedMs,
        this.totalEvents,
        this.eventMeta,
      );
      this.callbacks.onError(message);
    }
  }

  /**
   * Load raw `.kicad_pcb` (and optional `.kicad_pro`) text into a fresh worker and enter `mode`.
   */
  loadBoardStrings(
    fixtureId: string,
    pcbText: string,
    proText: string | null,
    mode: EngineMode,
  ): void {
    if (this.disposed) return;

    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.stopElapsedTimer();

    this.activeMode = mode;
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;
    this.setTelemetry('Loading', null, 0, 0, null);

    const intent: PendingIntent = {
      kind: 'loadFixture',
      fixtureId,
      pcbText,
      proText,
      mode,
      refitCamera: true,
    };

    // Unconditionally recycle any worker that has loaded a fixture or executed a routed run.
    // If a fresh unloaded worker is already booting, coalesce into its 1-slot pendingIntent.
    if (
      !this.worker ||
      this.workerLoadedFixtureId !== null ||
      this.hasExecutedRoutedRun ||
      this.inFlightLoad !== null
    ) {
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    if (!this.workerReady) {
      this.pendingIntent = intent;
      return;
    }

    this.executeIntent(intent);
  }

  /**
   * Start a routed run (`GridRouter` or `ShapeRouter`) on the currently committed fixture.
   *
   * - Unconditionally recycles the worker if a previous routed run has executed on it.
   * - Lazily re-hydrates retained fixture strings (preserving `Camera`) if the worker is unloaded.
   * - Keeps initial first-run warm when transitioning from `KiCad Reference`.
   */
  startRun(mode: RoutedMode): void {
    if (this.disposed || !this.committedFixture) return;

    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.stopElapsedTimer();

    this.activeMode = mode;
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;

    const intent: PendingIntent = { kind: 'run', mode };

    // Always recycle if a previous routed run has executed on this worker or no worker exists.
    if (!this.worker || this.hasExecutedRoutedRun) {
      this.setTelemetry('Loading', null, 0, 0, null);
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    if (!this.workerReady) {
      this.setTelemetry('Loading', null, 0, 0, null);
      this.pendingIntent = intent;
      return;
    }

    this.executeIntent(intent);
  }

  /**
   * Switch to `KiCad Reference` mode on the currently committed fixture, cancelling any active
   * run while preserving `Camera` and `LayerVisibility`.
   */
  switchToReference(): void {
    if (this.disposed) return;

    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.stopElapsedTimer();

    this.activeMode = 'reference';
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;

    if (!this.committedFixture) {
      this.setTelemetry('Idle', null, 0, 0, null);
      return;
    }

    const intent: PendingIntent = { kind: 'reference' };

    // If a routed run is actively executing, hard-cancel by terminating and respawning.
    if (!this.worker || this.status === 'Running') {
      this.setTelemetry('Loading', null, 0, 0, null);
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    if (!this.workerReady) {
      this.setTelemetry('Loading', null, 0, 0, null);
      this.pendingIntent = intent;
      return;
    }

    this.executeIntent(intent);
  }

  /**
   * Hard-cancel an in-flight routed run via `worker.terminate()`, freezing the canvas on the last
   * rendered frame, transitioning immediately to `Cancelled`, and eagerly respawning an unloaded
   * worker that will lazily re-hydrate the retained fixture on the next `Run` or `KiCad Reference`.
   */
  stop(): void {
    if (this.disposed || this.status !== 'Running') return;

    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.stopElapsedTimer();

    this.activeRequestId = ++this.nextRequestId;
    this.inFlightLoad = null;
    this.activeRunId = ++this.nextRunId;
    this.pendingIntent = null;

    this.setTelemetry(
      'Cancelled',
      this.activePhase,
      this.elapsedMs,
      this.totalEvents,
      this.eventMeta,
    );

    // Synchronously terminate the running worker and eagerly respawn an unloaded worker.
    this.spawnFreshWorker();
  }

  dispose(): void {
    this.disposed = true;
    this.fetchAbort?.abort();
    this.fetchAbort = null;
    this.stopElapsedTimer();
    this.pendingIntent = null;
    this.inFlightLoad = null;
    this.terminateWorker();
  }

  private setTelemetry(
    status: RunStatus,
    activePhase: string | null,
    elapsedMs: number,
    totalEvents: number,
    eventMeta: EventMeta | null,
  ): void {
    this.status = status;
    this.activePhase = activePhase;
    this.elapsedMs = elapsedMs;
    this.totalEvents = totalEvents;
    this.eventMeta = eventMeta;
    this.callbacks.onTelemetry({
      status,
      activePhase,
      elapsedMs,
      totalEvents,
      currentFrameIndex: this.currentFrameIndex,
      scrubMode: this.scrubMode,
      eventMeta,
    });
  }

  private startElapsedTimer(): void {
    this.stopElapsedTimer();
    this.runStartedAtMs = this.now();
    this.elapsedTimerId = this.setIntervalFn(() => {
      if (this.disposed || this.status !== 'Running') {
        this.stopElapsedTimer();
        return;
      }
      const nextElapsed = Math.max(0, this.now() - this.runStartedAtMs);
      this.setTelemetry('Running', this.activePhase, nextElapsed, this.totalEvents, this.eventMeta);
    }, ELAPSED_TICK_MS);
  }

  private stopElapsedTimer(): void {
    if (this.elapsedTimerId !== null) {
      this.clearIntervalFn(this.elapsedTimerId);
      this.elapsedTimerId = null;
    }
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
    this.hasExecutedRoutedRun = false;
    this.inFlightLoad = null;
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
      this.handleFatalWorkerCrash(message, true);
    };

    worker.onmessageerror = () => {
      if (this.disposed || gen !== this.workerGen) {
        return;
      }
      this.handleFatalWorkerCrash('Failed to deserialize message from Web Worker', true);
    };

    worker.postMessage({ type: 'init', wasmUrl: this.wasmUrl });
  }

  private handleFatalWorkerCrash(message: string, respawn: boolean): void {
    this.stopElapsedTimer();
    this.pendingIntent = null;
    this.inFlightLoad = null;
    this.activeRequestId = ++this.nextRequestId;
    this.activeRunId = ++this.nextRunId;

    this.setTelemetry('Error', this.activePhase, this.elapsedMs, this.totalEvents, this.eventMeta);
    this.callbacks.onError(message);

    if (respawn) {
      this.spawnFreshWorker();
    } else {
      this.terminateWorker();
    }
  }

  private executeIntent(intent: PendingIntent): void {
    if (!this.worker || !this.workerReady) {
      this.pendingIntent = intent;
      return;
    }

    switch (intent.kind) {
      case 'loadFixture': {
        this.dispatchLoadBoard(
          {
            fixtureId: intent.fixtureId,
            pcbText: intent.pcbText,
            proText: intent.proText,
          },
          intent.refitCamera,
          intent.mode === 'reference' ? { kind: 'reference' } : { kind: 'run', mode: intent.mode },
        );
        break;
      }
      case 'run': {
        if (!this.committedFixture) return;
        if (this.workerLoadedFixtureId !== this.committedFixture.fixtureId) {
          this.setTelemetry('Loading', null, 0, 0, null);
          this.dispatchLoadBoard(this.committedFixture, false, { kind: 'run', mode: intent.mode });
        } else {
          this.dispatchStartRun(intent.mode);
        }
        break;
      }
      case 'reference': {
        if (!this.committedFixture) {
          this.setTelemetry('Idle', null, 0, 0, null);
          return;
        }
        if (this.workerLoadedFixtureId !== this.committedFixture.fixtureId) {
          this.setTelemetry('Loading', null, 0, 0, null);
          this.dispatchLoadBoard(this.committedFixture, false, { kind: 'reference' });
        } else {
          this.dispatchLoadReference();
        }
        break;
      }
    }
  }

  private dispatchLoadBoard(
    fixture: CommittedFixture,
    refitCamera: boolean,
    afterLoad: { readonly kind: 'reference' } | { readonly kind: 'run'; readonly mode: RoutedMode },
  ): void {
    if (!this.worker || !this.workerReady) return;
    const requestId = ++this.nextRequestId;
    this.activeRequestId = requestId;
    this.inFlightLoad = { requestId, fixture, refitCamera, afterLoad };
    this.worker.postMessage({
      type: 'loadBoard',
      requestId,
      pcbText: fixture.pcbText,
      proText: fixture.proText,
    });
  }

  private dispatchLoadReference(): void {
    if (!this.worker || !this.workerReady) return;
    const runId = ++this.nextRunId;
    this.activeRunId = runId;
    this.worker.postMessage({ type: 'loadReference', runId });
  }

  private dispatchStartRun(mode: RoutedMode): void {
    if (!this.worker || !this.workerReady) return;
    const runId = ++this.nextRunId;
    this.activeRunId = runId;
    this.hasExecutedRoutedRun = true;
    this.setTelemetry('Running', null, 0, 0, null);
    this.startElapsedTimer();
    this.worker.postMessage({ type: 'startRun', runId, mode });
  }

  private handleResponse(msg: WorkerResponse): void {
    switch (msg.type) {
      case 'ready': {
        this.workerReady = true;
        const intent = this.pendingIntent;
        this.pendingIntent = null;
        if (intent) {
          this.executeIntent(intent);
        }
        break;
      }

      case 'boardLoaded': {
        if (msg.requestId !== this.activeRequestId || !this.inFlightLoad) {
          return;
        }
        const load = this.inFlightLoad;
        this.inFlightLoad = null;
        this.committedFixture = load.fixture;
        this.workerLoadedFixtureId = load.fixture.fixtureId;

        this.callbacks.onBoardLoaded(msg.scene, { refitCamera: load.refitCamera });

        if (load.afterLoad.kind === 'reference') {
          this.dispatchLoadReference();
        } else {
          this.dispatchStartRun(load.afterLoad.mode);
        }
        break;
      }

      case 'progress': {
        if (msg.runId !== this.activeRunId || this.status !== 'Running') {
          return;
        }
        this.latestFrame = msg.frame;
        this.latestEventMeta = msg.eventMeta;
        if (msg.frame.pours !== undefined) {
          this.latestPours = msg.frame.pours;
          if (this.scrubMode === 'Pinned') {
            this.pinnedMissedPourUpdate = true;
          }
        }
        if (this.scrubMode === 'FollowLive') {
          const frameToEmit: DynamicFrameScene =
            this.pinnedMissedPourUpdate && msg.frame.pours === undefined
              ? { ...msg.frame, pours: this.latestPours }
              : msg.frame;
          this.pinnedMissedPourUpdate = false;
          this.emitFrame(frameToEmit);
          this.setTelemetry(
            'Running',
            msg.activePhase,
            this.elapsedMs,
            msg.totalEvents,
            msg.eventMeta,
          );
        } else {
          this.setTelemetry(
            'Running',
            msg.activePhase,
            this.elapsedMs,
            msg.totalEvents,
            this.eventMeta,
          );
        }
        break;
      }

      case 'runComplete': {
        if (msg.runId !== this.activeRunId) {
          return;
        }
        this.latestFrame = msg.frame;
        this.latestEventMeta = msg.eventMeta;
        if (msg.frame.pours !== undefined) {
          this.latestPours = msg.frame.pours;
          if (this.scrubMode === 'Pinned') {
            this.pinnedMissedPourUpdate = true;
          }
        }
        this.stopElapsedTimer();
        if (this.scrubMode === 'FollowLive') {
          const frameToEmit: DynamicFrameScene =
            this.pinnedMissedPourUpdate && msg.frame.pours === undefined
              ? { ...msg.frame, pours: this.latestPours }
              : msg.frame;
          this.pinnedMissedPourUpdate = false;
          this.emitFrame(frameToEmit);
          this.setTelemetry(
            'Finished',
            msg.eventMeta.phase,
            msg.elapsedMs,
            msg.totalEvents,
            msg.eventMeta,
          );
        } else {
          this.setTelemetry(
            'Finished',
            msg.eventMeta.phase,
            msg.elapsedMs,
            msg.totalEvents,
            this.eventMeta ?? msg.eventMeta,
          );
        }
        break;
      }

      case 'frameData': {
        if (msg.runId !== this.activeRunId) {
          return;
        }
        this.frameRequestInFlight = false;
        this.emitFrame(msg.frame);
        if (this.activeMode === 'reference') {
          this.setTelemetry('Idle', null, 0, 1, msg.eventMeta);
        } else {
          this.setTelemetry(
            this.status,
            msg.eventMeta.phase,
            this.elapsedMs,
            this.totalEvents,
            msg.eventMeta,
          );
          if (this.pendingScrubFrameIndex !== null && this.status === 'Finished') {
            const nextIndex = this.pendingScrubFrameIndex;
            this.pendingScrubFrameIndex = null;
            this.dispatchGetFrame(nextIndex);
          }
        }
        break;
      }

      case 'error': {
        if (msg.requestId !== undefined && msg.requestId !== this.activeRequestId) {
          return;
        }
        if (msg.runId !== undefined && msg.runId !== this.activeRunId) {
          return;
        }
        if (msg.requestId !== undefined && this.inFlightLoad?.requestId === msg.requestId) {
          this.inFlightLoad = null;
        }
        if (msg.fatal) {
          // Do not respawn on `init` failure to avoid an infinite broken-WASM respawn loop.
          this.handleFatalWorkerCrash(msg.message, msg.kind !== 'init');
          return;
        }
        // Non-fatal error (`fatal: false`): keep worker alive.
        this.stopElapsedTimer();
        this.setTelemetry(
          'Error',
          this.activePhase,
          this.elapsedMs,
          this.totalEvents,
          this.eventMeta,
        );
        this.callbacks.onError(msg.message);
        break;
      }
    }
  }
}
