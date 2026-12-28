<script lang="ts">
  import wasmAssetUrl from './wasm-pkg/pcb_wasm_bg.wasm?url';
  import { createDefaultVisibility } from './renderer/types.ts';
  import { ViewportController } from './renderer/viewport.ts';
  import { WebGL2BoardRenderer, WebGL2UnavailableError } from './renderer/webgl2.ts';
  import {
    WorkerController,
    fetchFixtureIndex,
    selectDefaultFixture,
    type ControllerStatus,
  } from './worker/controller.ts';

  let canvasEl: HTMLCanvasElement | undefined = $state(undefined);
  let status: ControllerStatus = $state('loading');
  let fixtureName = $state('kick_drum');
  let errorMessage: string | null = $state(null);
  let webglUnavailableReason: string | null = $state(null);

  // Imperative handles live outside Svelte reactive proxies.
  let viewportRef: ViewportController | null = null;

  function handleFit(): void {
    viewportRef?.fitBoard();
  }

  function dismissError(): void {
    errorMessage = null;
  }

  $effect(() => {
    const canvas = canvasEl;
    if (!canvas) return;

    let renderer: WebGL2BoardRenderer;
    try {
      renderer = new WebGL2BoardRenderer(canvas);
    } catch (err) {
      webglUnavailableReason =
        err instanceof WebGL2UnavailableError
          ? err.message
          : err instanceof Error
            ? err.message
            : 'Unable to initialize WebGL2 context.';
      status = 'error';
      return;
    }

    const viewport = new ViewportController(canvas, renderer);
    viewportRef = viewport;

    const resolvedWasmUrl = new URL(wasmAssetUrl, window.location.href).href;
    const workerController = new WorkerController({
      wasmUrl: resolvedWasmUrl,
      callbacks: {
        onBoardLoaded(scene) {
          fixtureName = scene.boardName || fixtureName;
          renderer.setVisibility(createDefaultVisibility(scene.layers));
          renderer.setStaticBoard(scene);
          viewport.setBoardOutline(scene.outlineNm);
        },
        onFrame(frame) {
          renderer.setFrame(frame);
          viewport.requestRender();
        },
        onStatus(next) {
          status = next;
        },
        onError(message) {
          errorMessage = message;
        },
      },
    });

    const abort = new AbortController();
    void (async () => {
      try {
        const entries = await fetchFixtureIndex(document.baseURI, abort.signal);
        const initial = selectDefaultFixture(entries);
        if (!initial) {
          status = 'error';
          errorMessage = 'No KiCad fixtures found in fixtures/index.json.';
          return;
        }
        fixtureName = initial.id;
        await workerController.loadFixtureForReference(initial, document.baseURI);
      } catch (err) {
        if (abort.signal.aborted) return;
        status = 'error';
        errorMessage = err instanceof Error ? err.message : String(err);
      }
    })();

    return () => {
      abort.abort();
      viewportRef = null;
      workerController.dispose();
      viewport.dispose();
      renderer.dispose();
    };
  });
</script>

<div class="shell">
  <header class="toolbar" role="toolbar" aria-label="PCB Viewer Controls">
    <div class="toolbar-left">
      <span class="brand">pcb-router-rs</span>
      <span class="fixture-pill">{fixtureName}</span>
      <span class="mode-pill">KiCad Reference</span>
      <button
        type="button"
        class="btn-outline"
        onclick={handleFit}
        disabled={webglUnavailableReason !== null}
      >
        Fit (F)
      </button>
    </div>

    <div class="toolbar-right">
      <span class="status-badge" data-status={status}>
        <span class="status-dot" aria-hidden="true"></span>
        <span>
          {#if status === 'loading'}
            Loading
          {:else if status === 'ready'}
            Ready · KiCad Reference
          {:else if status === 'error'}
            Error
          {:else}
            Idle
          {/if}
        </span>
      </span>
    </div>
  </header>

  {#if errorMessage !== null}
    <div class="error-banner" role="alert">
      <span class="error-text">{errorMessage}</span>
      <button type="button" class="btn-dismiss" onclick={dismissError}>Dismiss</button>
    </div>
  {/if}

  <main class="canvas-region">
    {#if webglUnavailableReason !== null}
      <section class="diagnostic-panel" role="alert">
        <h1>WebGL2 Unavailable</h1>
        <p>{webglUnavailableReason}</p>
        <p class="diagnostic-hint">
          This viewer requires WebGL2 to render PCB geometry. Ensure hardware acceleration is
          enabled in your browser settings and that your GPU driver supports WebGL2.
        </p>
      </section>
    {:else}
      <canvas bind:this={canvasEl} class="board-canvas" aria-label="Interactive PCB viewport"
      ></canvas>
    {/if}
  </main>
</div>

<style>
  .shell {
    display: flex;
    flex-direction: column;
    width: 100%;
    height: 100dvh;
    overflow: hidden;
    background: var(--bg);
  }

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
  }

  .fixture-pill,
  .mode-pill {
    padding: 3px 8px;
    border-radius: 4px;
    font-size: 12px;
    border: 1px solid var(--border);
    background: var(--surface-2);
    color: var(--text);
    font-family: var(--mono);
  }

  .mode-pill {
    color: var(--accent);
  }

  .btn-outline {
    padding: 4px 10px;
    border-radius: 4px;
    border: 1px solid var(--border);
    background: transparent;
    color: var(--text);
    font-family: var(--sans);
    font-size: 12px;
    cursor: pointer;
  }

  .btn-outline:hover:not(:disabled) {
    background: var(--surface-2);
    border-color: var(--accent);
  }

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
  }

  .status-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--muted);
  }

  .status-badge[data-status='loading'] .status-dot {
    background: var(--status-loading);
  }

  .status-badge[data-status='ready'] .status-dot {
    background: var(--status-ready);
  }

  .status-badge[data-status='error'] .status-dot {
    background: var(--status-error);
  }

  .error-banner {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 8px 14px;
    background: var(--error-bg);
    border-bottom: 1px solid var(--error-border);
    color: var(--status-error);
    font-size: 12px;
    flex-shrink: 0;
  }

  .error-text {
    font-family: var(--mono);
    overflow-wrap: anywhere;
  }

  .btn-dismiss {
    padding: 3px 8px;
    border-radius: 4px;
    border: 1px solid var(--error-border);
    background: transparent;
    color: var(--text);
    font-size: 12px;
    cursor: pointer;
    flex-shrink: 0;
  }

  .canvas-region {
    position: relative;
    flex: 1;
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
