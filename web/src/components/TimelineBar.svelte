<script lang="ts">
  import type { EngineMode, EventMeta, RunStatus, ScrubMode } from '../worker/protocol.ts';

  interface Props {
    mode: EngineMode;
    status: RunStatus;
    scrubMode: ScrubMode;
    currentFrameIndex: number;
    totalEvents: number;
    eventMeta: EventMeta | null;
    onStep: (delta: -1 | 1) => void;
    onScrub: (frameIndex: number) => void;
    onToggleLive: () => void;
  }

  const {
    mode,
    status,
    scrubMode,
    currentFrameIndex,
    totalEvents,
    eventMeta,
    onStep,
    onScrub,
    onToggleLive,
  }: Props = $props();

  const canScrub = $derived(status === 'Finished' && totalEvents > 0);
  const canToggleLive = $derived(
    (status === 'Running' || status === 'Finished') && totalEvents > 0,
  );
  const isFollowLive = $derived(scrubMode === 'FollowLive');
  const sliderMax = $derived(Math.max(0, totalEvents - 1));
  const clampedFrame = $derived(
    totalEvents === 0 ? 0 : Math.max(0, Math.min(totalEvents - 1, currentFrameIndex)),
  );
  const counterText = $derived(
    totalEvents === 0 ? '0 / 0' : `${clampedFrame + 1} / ${totalEvents}`,
  );
  const eventLabel = $derived(eventMeta?.label ?? '');

  function handleSliderInput(event: Event): void {
    const target = event.currentTarget as HTMLInputElement;
    const value = Number.parseInt(target.value, 10);
    if (Number.isFinite(value)) {
      onScrub(value);
    }
  }
</script>

<footer class="timeline-bar" aria-label="Routing Timeline">
  {#if mode === 'reference'}
    <span class="reference-hint">
      KiCad Reference is static — switch to GridRouter or ShapeRouter to scrub routing events.
    </span>
  {:else}
    <div class="step-group">
      <button
        type="button"
        class="step-btn"
        aria-label="Previous event"
        title="Previous event (Left Arrow)"
        disabled={!canScrub || clampedFrame <= 0}
        onclick={() => onStep(-1)}
      >
        &lt;
      </button>
      <button
        type="button"
        class="step-btn"
        aria-label="Next event"
        title="Next event (Right Arrow)"
        disabled={!canScrub || clampedFrame >= sliderMax}
        onclick={() => onStep(1)}
      >
        &gt;
      </button>
    </div>

    <input
      type="range"
      class="scrubber"
      aria-label="Timeline frame"
      min="0"
      max={sliderMax}
      value={clampedFrame}
      disabled={!canScrub}
      oninput={handleSliderInput}
    />

    <button
      type="button"
      class={['live-btn', { active: isFollowLive }]}
      aria-pressed={isFollowLive}
      disabled={!canToggleLive}
      onclick={onToggleLive}
    >
      {isFollowLive ? 'Live ●' : 'Live'}
    </button>

    <span class="frame-counter">{counterText}</span>

    <span class="event-label" title={eventLabel}>
      {eventLabel}
    </span>
  {/if}
</footer>

<style>
  .timeline-bar {
    display: flex;
    align-items: center;
    gap: 10px;
    height: 44px;
    padding: 0 14px;
    background: var(--surface);
    border-top: 1px solid var(--border);
    flex-shrink: 0;
  }

  .reference-hint {
    color: var(--muted);
    font-size: 12px;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }

  .step-group {
    display: inline-flex;
    align-items: center;
    gap: 4px;
    flex-shrink: 0;
  }

  .step-btn {
    width: 28px;
    height: 26px;
    padding: 0;
    border-radius: 4px;
    border: 1px solid var(--border);
    background: var(--surface-2);
    color: var(--text);
    font-family: var(--mono);
    font-size: 12px;
    font-weight: 600;
    cursor: pointer;
    flex-shrink: 0;
  }

  .step-btn:hover:not(:disabled) {
    border-color: var(--accent);
    background: rgba(56, 189, 248, 0.12);
  }

  .step-btn:disabled {
    opacity: 0.4;
    cursor: not-allowed;
  }

  .scrubber {
    flex: 1;
    min-width: 100px;
    margin: 0;
    accent-color: var(--accent);
    cursor: pointer;
  }

  .scrubber:disabled {
    opacity: 0.4;
    cursor: not-allowed;
  }

  .live-btn {
    width: 64px;
    height: 26px;
    padding: 0 8px;
    border-radius: 4px;
    border: 1px solid var(--border);
    background: transparent;
    color: var(--muted);
    font-family: var(--sans);
    font-size: 12px;
    font-weight: 600;
    cursor: pointer;
    flex-shrink: 0;
    white-space: nowrap;
  }

  .live-btn:hover:not(:disabled) {
    border-color: var(--accent);
    color: var(--text);
  }

  .live-btn.active {
    border-color: var(--accent);
    background: rgba(56, 189, 248, 0.16);
    color: var(--accent);
  }

  .live-btn:disabled {
    opacity: 0.4;
    cursor: not-allowed;
  }

  .frame-counter {
    width: 96px;
    flex-shrink: 0;
    text-align: right;
    font-family: var(--mono);
    font-size: 12px;
    font-variant-numeric: tabular-nums;
    color: var(--text);
    white-space: nowrap;
  }

  .event-label {
    width: 240px;
    flex-shrink: 0;
    font-family: var(--mono);
    font-size: 12px;
    color: var(--muted);
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
</style>
