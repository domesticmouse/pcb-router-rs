<script lang="ts">
  import wasmAssetUrl from './wasm-pkg/pcb_wasm_bg.wasm?url';
  import BoardCanvas from './components/BoardCanvas.svelte';
  import ErrorBanner from './components/ErrorBanner.svelte';
  import Toolbar from './components/Toolbar.svelte';
  import { createDefaultVisibility } from './renderer/types.ts';
  import { ViewportController } from './renderer/viewport.ts';
  import { WebGL2BoardRenderer, WebGL2UnavailableError } from './renderer/webgl2.ts';
  import { WorkbenchState } from './state/workbench.svelte.ts';
  import {
    WorkerController,
    fetchFixtureIndex,
    selectDefaultFixture,
  } from './worker/controller.ts';
  import type { EngineMode } from './worker/protocol.ts';

  const workbench = new WorkbenchState();

  let canvasEl: HTMLCanvasElement | undefined = $state(undefined);

  // Imperative handles live strictly outside Svelte reactive proxies.
  let viewportRef: ViewportController | null = null;
  let workerRef: WorkerController | null = null;

  function handleSelectFixture(fixtureId: string): void {
    if (fixtureId === workbench.selectedFixtureId) return;
    const entry = workbench.fixtures.find((f) => f.id === fixtureId);
    if (!entry) return;
    workbench.selectedFixtureId = entry.id;
    workbench.clearError();
    void workerRef?.loadFixture(entry, workbench.mode, document.baseURI);
  }

  function handleSelectMode(nextMode: EngineMode): void {
    if (nextMode === workbench.mode) return;
    workbench.mode = nextMode;
    workbench.clearError();
    const committedId = workerRef?.getCommittedFixtureId();
    if (committedId) {
      workbench.selectedFixtureId = committedId;
    }
    if (nextMode === 'reference') {
      workerRef?.switchToReference();
    } else {
      workerRef?.startRun(nextMode);
    }
  }

  function handleRun(): void {
    if (workbench.mode === 'reference') return;
    workbench.clearError();
    workerRef?.startRun(workbench.mode);
  }

  function handleStop(): void {
    workerRef?.stop();
  }

  function handleFit(): void {
    viewportRef?.fitBoard();
  }

  function handleDismissError(): void {
    workbench.clearError();
  }

  $effect(() => {
    const canvas = canvasEl;
    if (!canvas) return;

    let renderer: WebGL2BoardRenderer;
    try {
      renderer = new WebGL2BoardRenderer(canvas);
    } catch (err) {
      workbench.webglUnavailableReason =
        err instanceof WebGL2UnavailableError
          ? err.message
          : err instanceof Error
            ? err.message
            : 'Unable to initialize WebGL2 context.';
      workbench.status = 'Error';
      return;
    }

    const viewport = new ViewportController(canvas, renderer);
    viewportRef = viewport;

    const resolvedWasmUrl = new URL(wasmAssetUrl, window.location.href).href;
    const workerController = new WorkerController({
      wasmUrl: resolvedWasmUrl,
      callbacks: {
        onBoardLoaded(scene, { refitCamera }) {
          workbench.boardLoaded = true;
          if (refitCamera) {
            renderer.setVisibility(createDefaultVisibility(scene.layers));
          }
          renderer.setStaticBoard(scene);
          if (refitCamera) {
            viewport.setBoardOutline(scene.outlineNm);
          } else {
            viewport.requestRender();
          }
        },
        onFrame(frame) {
          renderer.setFrame(frame);
          viewport.requestRender();
        },
        onTelemetry(telemetry) {
          workbench.applyTelemetry(telemetry);
        },
        onError(message) {
          const committedId = workerController.getCommittedFixtureId();
          if (committedId) {
            workbench.selectedFixtureId = committedId;
          }
          workbench.setError(message);
        },
      },
    });
    workerRef = workerController;

    const abort = new AbortController();
    void (async () => {
      try {
        const entries = await fetchFixtureIndex(document.baseURI, abort.signal);
        if (abort.signal.aborted) return;
        workbench.fixtures = entries;
        const initial = selectDefaultFixture(entries);
        if (!initial) {
          workbench.status = 'Error';
          workbench.setError('No KiCad fixtures found in fixtures/index.json.');
          return;
        }
        workbench.selectedFixtureId = initial.id;
        await workerController.loadFixture(initial, workbench.mode, document.baseURI);
      } catch (err) {
        if (abort.signal.aborted) return;
        workbench.status = 'Error';
        workbench.setError(err instanceof Error ? err.message : String(err));
      }
    })();

    return () => {
      abort.abort();
      viewportRef = null;
      workerRef = null;
      workerController.dispose();
      viewport.dispose();
      renderer.dispose();
    };
  });
</script>

<div class="shell">
  <Toolbar
    fixtures={workbench.fixtures}
    selectedFixtureId={workbench.selectedFixtureId}
    mode={workbench.mode}
    status={workbench.status}
    activePhase={workbench.activePhase}
    elapsedMs={workbench.elapsedMs}
    totalEvents={workbench.totalEvents}
    boardLoaded={workbench.boardLoaded}
    webglUnavailable={workbench.webglUnavailableReason !== null}
    onSelectFixture={handleSelectFixture}
    onSelectMode={handleSelectMode}
    onRun={handleRun}
    onStop={handleStop}
    onFit={handleFit}
  />

  <ErrorBanner message={workbench.errorMessage} onDismiss={handleDismissError} />

  <div class="workspace-row">
    <BoardCanvas webglUnavailableReason={workbench.webglUnavailableReason} bind:canvasEl />
  </div>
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

  .workspace-row {
    display: flex;
    flex: 1;
    min-height: 0;
    min-width: 0;
    overflow: hidden;
  }
</style>
