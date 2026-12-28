import type { RunTelemetry } from '../worker/controller.ts';
import type { EngineMode, EventMeta, FixtureIndexEntry, RunStatus } from '../worker/protocol.ts';

/**
 * Reactive Svelte 5 runes UI chrome state.
 *
 * Strictly holds serializable UI chrome state only; imperative objects (`WorkerController`,
 * `Camera`, `BoardRenderer`, `ViewportController`, and typed-array buffers) live outside
 * reactive proxies.
 */
export class WorkbenchState {
  fixtures: FixtureIndexEntry[] = $state([]);
  selectedFixtureId = $state('kick_drum');
  mode: EngineMode = $state('reference');
  status: RunStatus = $state('Loading');
  activePhase: string | null = $state(null);
  elapsedMs = $state(0);
  totalEvents = $state(0);
  eventMeta: EventMeta | null = $state(null);
  boardLoaded = $state(false);
  errorMessage: string | null = $state(null);
  webglUnavailableReason: string | null = $state(null);

  applyTelemetry(telemetry: RunTelemetry): void {
    this.status = telemetry.status;
    this.activePhase = telemetry.activePhase;
    this.elapsedMs = telemetry.elapsedMs;
    this.totalEvents = telemetry.totalEvents;
    this.eventMeta = telemetry.eventMeta;
  }

  setError(message: string): void {
    this.errorMessage = message;
  }

  clearError(): void {
    this.errorMessage = null;
  }
}
