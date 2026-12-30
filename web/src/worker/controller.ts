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

type AfterLoadAction =
  { readonly kind: 'reference' } | { readonly kind: 'run'; readonly mode: RoutedMode };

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

interface InFlightFetch {
  readonly abort: AbortController;
  readonly fixtureId: string;
  mode: EngineMode;
}

interface InFlightLoad {
  readonly requestId: number;
  readonly fixture: CommittedFixture;
  readonly refitCamera: boolean;
  afterLoad: AfterLoadAction;
}

interface TelemetryPatch {
  readonly status?: RunStatus;
  readonly activePhase?: string | null;
  readonly elapsedMs?: number;
  readonly totalEvents?: number;
  readonly eventMeta?: EventMeta | null;
}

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
 * Imperative Dedicated Web Worker orchestrator living strictly outside Svelte reactive proxies.
 *
 * Enforces:
 * - Single-worker invariant (synchronously terminates any prior worker before spawning a new one)
 * - Closure-captured monotonic `workerGen`, `requestId`, and `runId` fencing
 * - `AbortController` cancellation of in-flight fixture fetches
 * - 1-slot `pendingIntent` coalescing while a fresh worker boots (`init` -> `ready`)
 * - In-place mode retargeting across in-flight fixture fetches, booting loads, and `loadBoard`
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
  private lastEvictedCount = 0;
  private hasRenderedRunFrame = false;
  private renderedPourRevision: number | null = null;
  private latestFrame: DynamicFrameScene | null = null;
  private latestEventMeta: EventMeta | null = null;
  private latestPours: DynamicFrameScene['pours'] = undefined;
  private pinnedMissedPourUpdate = false;
  private inFlightFrameIndex: number | null = null;
  private pendingScrubFrameIndex: number | null = null;
  private pendingIntent: PendingIntent | null = null;
  private inFlightFetch: InFlightFetch | null = null;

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
    if (mode === 'Pinned' && !this.hasRenderedRunFrame) {
      return;
    }
    const prev = this.scrubMode;
    this.scrubMode = mode;

    if (prev === 'Pinned' && mode === 'FollowLive') {
      if (this.status === 'Finished' && this.totalEvents > 0) {
        const lastIndex = this.totalEvents - 1;
        if (
          (!this.hasRenderedRunFrame ||
            this.currentFrameIndex !== lastIndex ||
            this.inFlightFrameIndex !== null) &&
          this.worker &&
          this.workerReady
        ) {
          this.notifyTelemetry();
          this.dispatchGetFrame(lastIndex);
          return;
        }
      } else if (this.status === 'Running' && this.latestFrame) {
        this.emitLiveFrame(this.latestFrame);
        this.patchTelemetry({ eventMeta: this.latestEventMeta ?? this.eventMeta });
        return;
      }
    }

    if (prev !== mode) {
      this.notifyTelemetry();
    }
  }

  /**
   * Step the post-run timeline by `delta` (`-1` or `+1`), accumulating rapid presses across
   * in-flight `getFrame` round-trips while keeping `currentFrameIndex` as rendered truth.
   */
  stepFrame(delta: -1 | 1): void {
    if (
      this.disposed ||
      this.status !== 'Finished' ||
      this.totalEvents <= 0 ||
      !this.worker ||
      !this.workerReady
    ) {
      return;
    }
    const baseIndex =
      this.pendingScrubFrameIndex ?? this.inFlightFrameIndex ?? this.currentFrameIndex;
    const nextIndex = Math.max(0, Math.min(this.totalEvents - 1, baseIndex + delta));
    if (nextIndex === baseIndex) {
      return;
    }
    this.requestFrame(nextIndex);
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
    this.notifyTelemetry();
    this.dispatchGetFrame(clamped);
  }

  private dispatchGetFrame(frameIndex: number): void {
    if (!this.worker || !this.workerReady) return;
    if (this.inFlightFrameIndex !== null) {
      this.pendingScrubFrameIndex = frameIndex === this.inFlightFrameIndex ? null : frameIndex;
      return;
    }
    this.inFlightFrameIndex = frameIndex;
    this.pendingScrubFrameIndex = null;
    this.worker.postMessage({
      type: 'getFrame',
      runId: this.activeRunId,
      frameIndex,
      knownPourRevision: this.renderedPourRevision ?? undefined,
    });
  }

  private recordIncomingFrame(frame: DynamicFrameScene, meta: EventMeta): void {
    this.latestFrame = frame;
    this.latestEventMeta = meta;
    if (frame.pours !== undefined) {
      this.latestPours = frame.pours;
      if (this.scrubMode === 'Pinned') {
        this.pinnedMissedPourUpdate = true;
      }
    }
  }

  private emitLiveFrame(frame: DynamicFrameScene): void {
    const frameToEmit: DynamicFrameScene =
      this.pinnedMissedPourUpdate && frame.pours === undefined
        ? { ...frame, pours: this.latestPours }
        : frame;
    this.pinnedMissedPourUpdate = false;
    this.emitFrame(frameToEmit);
  }

  private emitFrame(frame: DynamicFrameScene): void {
    this.renderedPourRevision = frame.pourRevision;
    this.currentFrameIndex = frame.frameIndex;
    if (this.activeMode !== 'reference') {
      this.hasRenderedRunFrame = true;
    }
    this.callbacks.onFrame(frame);
  }

  private resetLatestFrameCache(): void {
    this.currentFrameIndex = 0;
    this.lastEvictedCount = 0;
    this.hasRenderedRunFrame = false;
    this.renderedPourRevision = null;
    this.latestFrame = null;
    this.latestEventMeta = null;
    this.latestPours = undefined;
    this.pinnedMissedPourUpdate = false;
    this.inFlightFrameIndex = null;
    this.pendingScrubFrameIndex = null;
  }

  private applyEvictionShift(evictedCount: number | undefined, totalEvents: number): void {
    const nextEvicted = evictedCount ?? 0;
    if (nextEvicted > this.lastEvictedCount) {
      const delta = nextEvicted - this.lastEvictedCount;
      this.lastEvictedCount = nextEvicted;
      if (this.scrubMode === 'Pinned') {
        this.currentFrameIndex = Math.max(0, this.currentFrameIndex - delta);
      }
    }
    if (this.scrubMode === 'Pinned') {
      this.currentFrameIndex =
        totalEvents > 0 ? Math.min(this.currentFrameIndex, totalEvents - 1) : 0;
    }
  }

  /**
   * Retarget an in-flight fixture `fetch()`, booting `loadFixture` intent, or in-flight
   * `loadBoard` parse to `mode` in place without aborting or restarting the fixture load.
   */
  private retargetInFlightLoading(mode: EngineMode): boolean {
    if (this.inFlightFetch) {
      this.activeMode = mode;
      this.inFlightFetch.mode = mode;
      return true;
    }
    if (this.pendingIntent?.kind === 'loadFixture') {
      this.activeMode = mode;
      this.pendingIntent = { ...this.pendingIntent, mode };
      return true;
    }
    if (this.inFlightLoad) {
      this.activeMode = mode;
      this.inFlightLoad.afterLoad =
        mode === 'reference' ? { kind: 'reference' } : { kind: 'run', mode };
      return true;
    }
    return false;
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

    this.inFlightFetch?.abort.abort();
    const fetchState: InFlightFetch = {
      abort: new AbortController(),
      fixtureId: entry.id,
      mode,
    };
    this.inFlightFetch = fetchState;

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

    this.resetTelemetry('Loading');

    try {
      const fetchFixtureText = async (filename: string): Promise<string> => {
        const res = await this.fetchFn(new URL(`fixtures/${filename}`, baseUri), {
          signal: fetchState.abort.signal,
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
      if (fetchState.abort.signal.aborted || this.disposed || this.inFlightFetch !== fetchState) {
        return;
      }
      const targetMode = fetchState.mode;
      this.inFlightFetch = null;
      this.loadBoardStrings(entry.id, pcbText, proText, targetMode);
    } catch (err) {
      if (fetchState.abort.signal.aborted || this.disposed || this.inFlightFetch !== fetchState) {
        return;
      }
      this.inFlightFetch = null;
      const message = err instanceof Error ? err.message : String(err);
      this.patchTelemetry({ status: 'Error' });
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

    this.inFlightFetch?.abort.abort();
    this.inFlightFetch = null;
    this.stopElapsedTimer();

    this.activeMode = mode;
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;
    this.resetTelemetry('Loading');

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
   * Start a routed run (`GridRouter` or `ShapeRouter`) on the currently committed fixture, or
   * retarget an in-flight fixture load in place.
   *
   * - Unconditionally recycles the worker if a previous routed run has executed on it.
   * - Lazily re-hydrates retained fixture strings (preserving `Camera`) if the worker is unloaded.
   * - Keeps initial first-run warm when transitioning from `KiCad Reference`.
   */
  startRun(mode: RoutedMode): void {
    if (this.disposed) return;
    if (this.retargetInFlightLoading(mode)) return;
    if (!this.committedFixture) return;

    this.stopElapsedTimer();

    this.activeMode = mode;
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;

    const intent: PendingIntent = { kind: 'run', mode };

    // Always recycle if a previous routed run has executed on this worker or no worker exists.
    if (!this.worker || this.hasExecutedRoutedRun) {
      this.resetTelemetry('Loading');
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    if (!this.workerReady) {
      this.resetTelemetry('Loading');
      this.pendingIntent = intent;
      return;
    }

    this.executeIntent(intent);
  }

  /**
   * Switch to `KiCad Reference` mode on the currently committed fixture (or retarget an in-flight
   * fixture load in place), cancelling any active run while preserving `Camera` and
   * `LayerVisibility`.
   */
  switchToReference(): void {
    if (this.disposed) return;
    if (this.retargetInFlightLoading('reference')) return;

    this.stopElapsedTimer();

    this.activeMode = 'reference';
    this.scrubMode = 'FollowLive';
    this.resetLatestFrameCache();
    this.activeRunId = ++this.nextRunId;

    if (!this.committedFixture) {
      this.resetTelemetry('Idle');
      return;
    }

    const intent: PendingIntent = { kind: 'reference' };

    // If a routed run is actively executing, hard-cancel by terminating and respawning.
    if (!this.worker || this.status === 'Running') {
      this.resetTelemetry('Loading');
      this.pendingIntent = intent;
      this.spawnFreshWorker();
      return;
    }

    this.resetTelemetry('Loading');

    if (!this.workerReady) {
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

    this.inFlightFetch?.abort.abort();
    this.inFlightFetch = null;
    this.stopElapsedTimer();

    this.activeRequestId = ++this.nextRequestId;
    this.inFlightLoad = null;
    this.activeRunId = ++this.nextRunId;
    this.pendingIntent = null;
    this.inFlightFrameIndex = null;
    this.pendingScrubFrameIndex = null;

    this.patchTelemetry({ status: 'Cancelled' });

    // Synchronously terminate the running worker and eagerly respawn an unloaded worker.
    this.spawnFreshWorker();
  }

  dispose(): void {
    this.disposed = true;
    this.inFlightFetch?.abort.abort();
    this.inFlightFetch = null;
    this.stopElapsedTimer();
    this.pendingIntent = null;
    this.inFlightLoad = null;
    this.inFlightFrameIndex = null;
    this.pendingScrubFrameIndex = null;
    this.terminateWorker();
  }

  private notifyTelemetry(): void {
    this.callbacks.onTelemetry({
      status: this.status,
      activePhase: this.activePhase,
      elapsedMs: this.elapsedMs,
      totalEvents: this.totalEvents,
      currentFrameIndex: this.currentFrameIndex,
      scrubMode: this.scrubMode,
      eventMeta: this.eventMeta,
    });
  }

  private patchTelemetry(patch: TelemetryPatch): void {
    if (patch.status !== undefined) this.status = patch.status;
    if (patch.activePhase !== undefined) this.activePhase = patch.activePhase;
    if (patch.elapsedMs !== undefined) this.elapsedMs = patch.elapsedMs;
    if (patch.totalEvents !== undefined) this.totalEvents = patch.totalEvents;
    if (patch.eventMeta !== undefined) this.eventMeta = patch.eventMeta;
    this.notifyTelemetry();
  }

  private resetTelemetry(status: RunStatus): void {
    this.patchTelemetry({
      status,
      activePhase: null,
      elapsedMs: 0,
      totalEvents: 0,
      eventMeta: null,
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
      this.patchTelemetry({ status: 'Running', elapsedMs: nextElapsed });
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
    this.inFlightFrameIndex = null;
    this.pendingScrubFrameIndex = null;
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
    this.inFlightFrameIndex = null;
    this.pendingScrubFrameIndex = null;
    this.activeRequestId = ++this.nextRequestId;
    this.activeRunId = ++this.nextRunId;

    this.patchTelemetry({ status: 'Error' });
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
          this.resetTelemetry('Loading');
          this.dispatchLoadBoard(this.committedFixture, false, { kind: 'run', mode: intent.mode });
        } else {
          this.dispatchStartRun(intent.mode);
        }
        break;
      }
      case 'reference': {
        if (!this.committedFixture) {
          this.resetTelemetry('Idle');
          return;
        }
        if (this.workerLoadedFixtureId !== this.committedFixture.fixtureId) {
          if (this.status !== 'Loading') {
            this.resetTelemetry('Loading');
          }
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
    afterLoad: AfterLoadAction,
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
    if (this.status !== 'Loading') {
      this.resetTelemetry('Loading');
    }
    const runId = ++this.nextRunId;
    this.activeRunId = runId;
    this.worker.postMessage({ type: 'loadReference', runId });
  }

  private dispatchStartRun(mode: RoutedMode): void {
    if (!this.worker || !this.workerReady) return;
    const runId = ++this.nextRunId;
    this.activeRunId = runId;
    this.hasExecutedRoutedRun = true;
    this.hasRenderedRunFrame = false;
    this.resetTelemetry('Running');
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
        this.applyEvictionShift(msg.evictedCount, msg.totalEvents);
        this.recordIncomingFrame(msg.frame, msg.eventMeta);
        if (this.scrubMode === 'FollowLive') {
          this.emitLiveFrame(msg.frame);
          this.patchTelemetry({
            status: 'Running',
            activePhase: msg.activePhase,
            totalEvents: msg.totalEvents,
            eventMeta: msg.eventMeta,
          });
        } else {
          this.patchTelemetry({
            status: 'Running',
            activePhase: msg.activePhase,
            totalEvents: msg.totalEvents,
          });
        }
        break;
      }

      case 'runComplete': {
        if (msg.runId !== this.activeRunId) {
          return;
        }
        this.applyEvictionShift(msg.evictedCount, msg.totalEvents);
        this.recordIncomingFrame(msg.frame, msg.eventMeta);
        this.stopElapsedTimer();
        if (this.scrubMode === 'FollowLive') {
          this.emitLiveFrame(msg.frame);
          this.patchTelemetry({
            status: 'Finished',
            activePhase: msg.eventMeta.phase,
            elapsedMs: msg.elapsedMs,
            totalEvents: msg.totalEvents,
            eventMeta: msg.eventMeta,
          });
        } else {
          this.patchTelemetry({
            status: 'Finished',
            activePhase: msg.eventMeta.phase,
            elapsedMs: msg.elapsedMs,
            totalEvents: msg.totalEvents,
          });
        }
        break;
      }

      case 'frameData': {
        if (msg.runId !== this.activeRunId) {
          return;
        }
        this.inFlightFrameIndex = null;
        this.emitFrame(msg.frame);
        if (this.activeMode === 'reference') {
          this.patchTelemetry({
            status: 'Idle',
            activePhase: null,
            elapsedMs: 0,
            totalEvents: 1,
            eventMeta: msg.eventMeta,
          });
        } else {
          this.patchTelemetry({
            activePhase: msg.eventMeta.phase,
            eventMeta: msg.eventMeta,
          });
          if (this.pendingScrubFrameIndex !== null && this.status === 'Finished') {
            const nextIndex = this.pendingScrubFrameIndex;
            this.pendingScrubFrameIndex = null;
            if (nextIndex !== this.currentFrameIndex) {
              this.dispatchGetFrame(nextIndex);
            }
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
        if (msg.runId !== undefined && msg.runId === this.activeRunId) {
          this.inFlightFrameIndex = null;
          this.pendingScrubFrameIndex = null;
        }
        if (msg.fatal) {
          // Do not respawn on `init` failure to avoid an infinite broken-WASM respawn loop.
          this.handleFatalWorkerCrash(msg.message, msg.kind !== 'init');
          return;
        }
        // Non-fatal error (`fatal: false`): keep worker alive.
        this.stopElapsedTimer();
        this.patchTelemetry({ status: 'Error' });
        this.callbacks.onError(msg.message);
        break;
      }
    }
  }
}
