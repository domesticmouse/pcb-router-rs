<script lang="ts">
  import type { EngineMode, FixtureIndexEntry, RunStatus } from '../worker/protocol.ts';

  interface Props {
    fixtures: readonly FixtureIndexEntry[];
    selectedFixtureId: string;
    mode: EngineMode;
    status: RunStatus;
    activePhase: string | null;
    elapsedMs: number;
    totalEvents: number;
    boardLoaded: boolean;
    webglUnavailable: boolean;
    onSelectFixture: (fixtureId: string) => void;
    onSelectMode: (mode: EngineMode) => void;
    onRun: () => void;
    onStop: () => void;
    onFit: () => void;
  }

  const {
    fixtures,
    selectedFixtureId,
    mode,
    status,
    activePhase,
    elapsedMs,
    totalEvents,
    boardLoaded,
    webglUnavailable,
    onSelectFixture,
    onSelectMode,
    onRun,
    onStop,
    onFit,
  }: Props = $props();

  const MODES: readonly { readonly id: EngineMode; readonly label: string }[] = [
    { id: 'reference', label: 'KiCad Reference' },
    { id: 'grid', label: 'GridRouter' },
    { id: 'shape', label: 'ShapeRouter' },
  ];

  const isRunning = $derived(status === 'Running');
  const runDisabled = $derived(
    mode === 'reference' || status === 'Loading' || !boardLoaded || webglUnavailable,
  );
  const fitDisabled = $derived(!boardLoaded || webglUnavailable);
  const controlsDisabled = $derived(webglUnavailable || fixtures.length === 0);
  const modeDisabled = $derived(controlsDisabled || !boardLoaded);

  const statusSummary = $derived.by(() => {
    if (mode === 'reference') {
      if (status === 'Loading') return 'Loading';
      if (status === 'Error') return 'Error';
      return 'Idle · KiCad Reference';
    }
    const parts: string[] = [status];
    if (activePhase) {
      parts.push(activePhase);
    }
    if (
      status === 'Running' ||
      status === 'Finished' ||
      status === 'Cancelled' ||
      totalEvents > 0
    ) {
      parts.push(`${(elapsedMs / 1000).toFixed(1)}s`);
      parts.push(`${totalEvents} events`);
    }
    return parts.join(' · ');
  });

  function handleFixtureChange(event: Event): void {
    const target = event.currentTarget as HTMLSelectElement;
    if (target.value) {
      onSelectFixture(target.value);
    }
  }
</script>

<header class="toolbar" role="toolbar" aria-label="PCB Viewer Controls">
  <div class="toolbar-left">
    <span class="brand">pcb-router-rs</span>

    <select
      class="fixture-select"
      aria-label="Fixture"
      value={selectedFixtureId}
      onchange={handleFixtureChange}
      disabled={controlsDisabled}
    >
      {#if fixtures.length === 0}
        <option value="">No fixtures</option>
      {:else}
        {#each fixtures as entry (entry.id)}
          <option value={entry.id}>{entry.id}</option>
        {/each}
      {/if}
    </select>

    <div class="segmented" role="group" aria-label="Routing mode">
      {#each MODES as item (item.id)}
        <button
          type="button"
          class={['seg-btn', { active: mode === item.id }]}
          aria-pressed={mode === item.id}
          disabled={modeDisabled}
          onclick={() => onSelectMode(item.id)}
        >
          {item.label}
        </button>
      {/each}
    </div>

    {#if isRunning}
      <button type="button" class="btn-danger" onclick={onStop}>Stop</button>
    {:else}
      <button type="button" class="btn-primary" onclick={onRun} disabled={runDisabled}>Run</button>
    {/if}

    <button type="button" class="btn-outline" onclick={onFit} disabled={fitDisabled}>
      Fit (F)
    </button>
  </div>

  <div class="toolbar-right">
    <span class="status-badge" data-status={status.toLowerCase()} aria-live="polite">
      <span class="status-dot" aria-hidden="true"></span>
      <span class="status-text">{statusSummary}</span>
    </span>
  </div>
</header>

<style>
  .toolbar {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    height: 44px;
    padding: 0 14px;
    background: var(--surface);
    border-bottom: 1px solid var(--border);
    flex-shrink: 0;
  }

  .toolbar-left,
  .toolbar-right {
    display: flex;
    align-items: center;
    gap: 10px;
    min-width: 0;
  }

  .brand {
    font-family: var(--mono);
    font-weight: 700;
    color: var(--text);
    letter-spacing: -0.01em;
    white-space: nowrap;
  }

  .fixture-select {
    height: 28px;
    padding: 0 8px;
    border-radius: 4px;
    border: 1px solid var(--border);
    background: var(--surface-2);
    color: var(--text);
    font-family: var(--mono);
    font-size: 12px;
    cursor: pointer;
  }

  .fixture-select:focus-visible {
    outline: 2px solid var(--accent);
    outline-offset: 1px;
  }

  .fixture-select:disabled {
    opacity: 0.45;
    cursor: not-allowed;
  }

  .segmented {
    display: inline-flex;
    align-items: center;
    border: 1px solid var(--border);
    border-radius: 4px;
    overflow: hidden;
    background: var(--surface-2);
  }

  .seg-btn {
    height: 26px;
    padding: 0 10px;
    border: none;
    border-right: 1px solid var(--border);
    background: transparent;
    color: var(--muted);
    font-family: var(--sans);
    font-size: 12px;
    cursor: pointer;
    white-space: nowrap;
  }

  .seg-btn:last-child {
    border-right: none;
  }

  .seg-btn:hover:not(:disabled):not(.active) {
    color: var(--text);
    background: rgba(255, 255, 255, 0.04);
  }

  .seg-btn.active {
    background: var(--accent);
    color: #0b1120;
    font-weight: 600;
  }

  .seg-btn:disabled {
    opacity: 0.45;
    cursor: not-allowed;
  }

  .btn-primary,
  .btn-danger,
  .btn-outline {
    height: 28px;
    padding: 0 10px;
    border-radius: 4px;
    font-family: var(--sans);
    font-size: 12px;
    font-weight: 500;
    cursor: pointer;
    white-space: nowrap;
  }

  .btn-primary {
    border: 1px solid var(--accent);
    background: var(--accent);
    color: #0b1120;
    font-weight: 600;
  }

  .btn-primary:hover:not(:disabled) {
    background: var(--accent-hover);
    border-color: var(--accent-hover);
  }

  .btn-danger {
    border: 1px solid var(--danger);
    background: var(--danger);
    color: #fff;
    font-weight: 600;
  }

  .btn-danger:hover {
    background: var(--danger-hover);
    border-color: var(--danger-hover);
  }

  .btn-outline {
    border: 1px solid var(--border);
    background: transparent;
    color: var(--text);
  }

  .btn-outline:hover:not(:disabled) {
    background: var(--surface-2);
    border-color: var(--accent);
  }

  .btn-primary:disabled,
  .btn-outline:disabled {
    opacity: 0.45;
    cursor: not-allowed;
  }

  .status-badge {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-family: var(--mono);
    font-size: 12px;
    font-variant-numeric: tabular-nums;
    color: var(--muted);
    white-space: nowrap;
  }

  .status-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--status-idle);
    flex-shrink: 0;
  }

  .status-badge[data-status='loading'] .status-dot {
    background: var(--status-loading);
  }

  .status-badge[data-status='running'] .status-dot {
    background: var(--status-running);
  }

  .status-badge[data-status='finished'] .status-dot {
    background: var(--status-finished);
  }

  .status-badge[data-status='cancelled'] .status-dot {
    background: var(--status-cancelled);
  }

  .status-badge[data-status='error'] .status-dot {
    background: var(--status-error);
  }
</style>
