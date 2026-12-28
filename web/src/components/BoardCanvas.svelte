<script lang="ts">
  interface Props {
    webglUnavailableReason: string | null;
    canvasEl?: HTMLCanvasElement;
  }

  let { webglUnavailableReason, canvasEl = $bindable(undefined) }: Props = $props();
</script>

<main class="canvas-region">
  {#if webglUnavailableReason !== null}
    <section class="diagnostic-panel" role="alert">
      <h1>WebGL2 Unavailable</h1>
      <p>{webglUnavailableReason}</p>
      <p class="diagnostic-hint">
        This viewer requires WebGL2 to render PCB geometry. Ensure hardware acceleration is enabled
        in your browser settings and that your GPU driver supports WebGL2.
      </p>
    </section>
  {:else}
    <canvas bind:this={canvasEl} class="board-canvas" aria-label="Interactive PCB viewport"
    ></canvas>
  {/if}
</main>

<style>
  .canvas-region {
    position: relative;
    flex: 1;
    min-width: 0;
    min-height: 0;
    overflow: hidden;
    background: var(--canvas-bg);
    display: flex;
    align-items: center;
    justify-content: center;
  }

  .board-canvas {
    display: block;
    width: 100%;
    height: 100%;
    cursor: grab;
    touch-action: none;
    overscroll-behavior: none;
  }

  :global(.board-canvas.grabbing) {
    cursor: grabbing;
  }

  .diagnostic-panel {
    max-width: 460px;
    padding: 20px 24px;
    border-radius: 8px;
    border: 1px solid var(--error-border);
    background: var(--surface);
    color: var(--text);
  }

  .diagnostic-panel h1 {
    margin: 0 0 8px;
    font-size: 16px;
    color: var(--status-error);
  }

  .diagnostic-panel p {
    margin: 0 0 10px;
    color: var(--text);
  }

  .diagnostic-hint {
    margin-bottom: 0;
    color: var(--muted);
    font-size: 12px;
  }
</style>
