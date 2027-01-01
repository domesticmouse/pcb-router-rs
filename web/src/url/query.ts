import type { EngineMode, FixtureIndexEntry } from '../worker/protocol.ts';

/**
 * Intentional web showcase default fixture (multi-layer board with copper pours).
 * Native frontends (`pcb-ui`, `pcb-tui`) use `pcb_workbench::state::DEFAULT_FIXTURE_ID`
 * (`"sample_breakout"`) for fast local startup.
 */
export const DEFAULT_FIXTURE_ID = 'kick_drum';

export interface ResolvedInitialQuery {
  readonly fixture: FixtureIndexEntry | null;
  readonly mode: EngineMode;
  readonly notice: string | null;
}

export interface HistoryWindowLike {
  readonly location: Pick<Location, 'pathname' | 'search' | 'hash'>;
  readonly history: Pick<History, 'replaceState'>;
}

/**
 * Parse the `?mode=` query parameter, case-insensitively accepting canonical viewer modes
 * (`reference`, `grid`, `shape`) and `pcb-bench` engine slug aliases
 * (`kicad-reference`, `grid-pathfinder`, `shape-pathfinder`).
 *
 * Missing or unknown values default to `'reference'`.
 */
export function parseModeParam(raw: string | null): EngineMode {
  const normalized = raw?.trim().toLowerCase();
  switch (normalized) {
    case 'reference':
    case 'kicad-reference':
      return 'reference';
    case 'grid':
    case 'grid-pathfinder':
      return 'grid';
    case 'shape':
    case 'shape-pathfinder':
      return 'shape';
    default:
      return 'reference';
  }
}

function pickDefaultFixture(entries: readonly FixtureIndexEntry[]): FixtureIndexEntry | null {
  if (entries.length === 0) return null;
  const preferred = entries.find((entry) => entry.id === DEFAULT_FIXTURE_ID);
  if (preferred) return preferred;
  return entries.reduce((first, entry) => (entry.id < first.id ? entry : first));
}

/**
 * Resolve `?fixture=<id>&mode=<mode>` against the loaded `fixtures/index.json` allowlist.
 *
 * - Strictly allowlists `fixture` by exact ID match before any fetch or `replaceState` call.
 * - Missing or empty `fixture` defaults to `kick_drum` (or first alphabetical fixture if absent).
 * - Invalid `fixture` falls back to the default fixture and returns a plain-text notice for the
 *   dismissible error banner (rendered via text-only interpolation, never `{@html}`).
 */
export function resolveInitialQuery(
  search: string,
  entries: readonly FixtureIndexEntry[],
): ResolvedInitialQuery {
  const params = new URLSearchParams(search);
  const mode = parseModeParam(params.get('mode'));
  const fallback = pickDefaultFixture(entries);

  if (!fallback) {
    return { fixture: null, mode, notice: null };
  }

  const rawFixture = params.get('fixture');
  if (rawFixture === null || rawFixture.trim() === '') {
    return { fixture: fallback, mode, notice: null };
  }

  const matched = entries.find((entry) => entry.id === rawFixture);
  if (matched) {
    return { fixture: matched, mode, notice: null };
  }

  return {
    fixture: fallback,
    mode,
    notice: `Unknown fixture "${rawFixture}" — loaded "${fallback.id}" instead.`,
  };
}

/**
 * Format the viewer query string for an allowlisted fixture ID and engine mode.
 * Omits the default `&mode=reference`.
 */
export function buildViewerQuery(fixtureId: string, mode: EngineMode): string {
  const base = `?fixture=${encodeURIComponent(fixtureId)}`;
  return mode === 'reference' ? base : `${base}&mode=${mode}`;
}

/**
 * Synchronize the browser URL query string via `history.replaceState` when it differs
 * from the active fixture and mode, preserving `pathname` and `hash`.
 */
export function syncViewerUrl(
  fixtureId: string,
  mode: EngineMode,
  win: HistoryWindowLike = window,
): void {
  const nextSearch = buildViewerQuery(fixtureId, mode);
  if (win.location.search === nextSearch) return;
  win.history.replaceState(null, '', `${win.location.pathname}${nextSearch}${win.location.hash}`);
}
