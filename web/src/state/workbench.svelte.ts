import type { LayerMeta, LayerVisibility } from '../renderer/types.ts';
import { DEFAULT_FIXTURE_ID } from '../url/query.ts';
import type { RunTelemetry } from '../worker/controller.ts';
import type {
  EngineMode,
  EventMeta,
  FixtureIndexEntry,
  RunStatus,
  ScrubMode,
} from '../worker/protocol.ts';
import { createVisibility } from './visibility.ts';

/**
 * Reactive Svelte 5 runes UI chrome state.
 *
 * Strictly holds serializable UI chrome state only; imperative objects (`WorkerController`,
 * `Camera`, `BoardRenderer`, `ViewportController`, and typed-array buffers) live outside
 * reactive proxies.
 */
export class WorkbenchState {
  fixtures: FixtureIndexEntry[] = $state([]);
  selectedFixtureId = $state(DEFAULT_FIXTURE_ID);
  mode: EngineMode = $state('reference');
  status: RunStatus = $state('Loading');
  activePhase: string | null = $state(null);
  elapsedMs = $state(0);
  totalEvents = $state(0);
  currentFrameIndex = $state(0);
  scrubMode: ScrubMode = $state('FollowLive');
  eventMeta: EventMeta | null = $state(null);
  layers: LayerMeta[] = $state([]);
  visibility: LayerVisibility = $state(createVisibility([]));
  boardLoaded = $state(false);
  errorMessage: string | null = $state(null);
  webglUnavailableReason: string | null = $state(null);

  applyTelemetry(telemetry: RunTelemetry): void {
    this.status = telemetry.status;
    this.activePhase = telemetry.activePhase;
    this.elapsedMs = telemetry.elapsedMs;
    this.totalEvents = telemetry.totalEvents;
    this.currentFrameIndex = telemetry.currentFrameIndex;
    this.scrubMode = telemetry.scrubMode;
    this.eventMeta = telemetry.eventMeta;
  }

  setError(message: string): void {
    this.errorMessage = message;
  }

  clearError(): void {
    this.errorMessage = null;
  }
}
