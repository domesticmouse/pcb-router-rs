<script lang="ts">
  import wasmAssetUrl from './wasm-pkg/pcb_wasm_bg.wasm?url';
  import BoardCanvas from './components/BoardCanvas.svelte';
  import ErrorBanner from './components/ErrorBanner.svelte';
  import LayerSidebar from './components/LayerSidebar.svelte';
  import TimelineBar from './components/TimelineBar.svelte';
  import Toolbar from './components/Toolbar.svelte';
  import type { LayerVisibility } from './renderer/types.ts';
  import { ViewportController } from './renderer/viewport.ts';
  import { WebGL2BoardRenderer, WebGL2UnavailableError } from './renderer/webgl2.ts';
  import { dispatchGlobalShortcut } from './state/shortcuts.ts';
  import {
    createVisibility,
    toggleLayer,
    toggleLayerByIndex,
    toggleOverlay,
    type OverlayKey,
  } from './state/visibility.ts';
  import { WorkbenchState } from './state/workbench.svelte.ts';
  import { resolveInitialQuery, syncViewerUrl } from './url/query.ts';
  import { WorkerController, fetchFixtureIndex } from './worker/controller.ts';
  import type { EngineMode } from './worker/protocol.ts';

  const workbench = new WorkbenchState();

  let canvasEl: HTMLCanvasElement | undefined = $state(undefined);

  // Imperative handles live strictly outside Svelte reactive proxies.
  let rendererRef: WebGL2BoardRenderer | null = null;
  let viewportRef: ViewportController | null = null;
  let workerRef: WorkerController | null = null;
  let currentVisibility: LayerVisibility = createVisibility([]);

  function applyVisibility(next: LayerVisibility): void {
    currentVisibility = next;
    workbench.visibility = next;
    rendererRef?.setVisibility(next);
    viewportRef?.requestRender();
  }

  function handleSelectFixture(fixtureId: string): void {
    if (fixtureId === workbench.selectedFixtureId) return;
    const entry = workbench.fixtures.find((f) => f.id === fixtureId);
    if (!entry) return;
    workbench.selectedFixtureId = entry.id;
    workbench.clearError();
    syncViewerUrl(entry.id, workbench.mode);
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
    if (workbench.fixtures.some((f) => f.id === workbench.selectedFixtureId)) {
      syncViewerUrl(workbench.selectedFixtureId, nextMode);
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

  function handleToggleLayer(layerId: number): void {
    applyVisibility(toggleLayer(currentVisibility, layerId));
  }

  function handleToggleLayerByIndex(index: number): void {
    const next = toggleLayerByIndex(currentVisibility, workbench.layers, index);
    if (next !== currentVisibility) {
      applyVisibility(next);
    }
  }

  function handleToggleOverlay(key: OverlayKey): void {
    applyVisibility(toggleOverlay(currentVisibility, key));
  }

  function handleStepTimeline(delta: -1 | 1): void {
    if (workbench.status !== 'Finished' || workbench.totalEvents <= 0) return;
    const nextIndex = Math.max(
      0,
      Math.min(workbench.totalEvents - 1, workbench.currentFrameIndex + delta),
    );
    if (nextIndex === workbench.currentFrameIndex) return;
    workerRef?.requestFrame(nextIndex);
  }

  function handleScrubFrame(frameIndex: number): void {
    workerRef?.requestFrame(frameIndex);
  }

  function handleToggleLive(): void {
    workerRef?.toggleLive();
  }

  $effect(() => {
    const onKeyDown = (event: KeyboardEvent): void => {
      dispatchGlobalShortcut(event, {
        canStepTimeline: () =>
          workbench.mode !== 'reference' &&
          workbench.status === 'Finished' &&
          workbench.totalEvents > 0,
        hasError: () => workbench.errorMessage !== null,
        onFit: handleFit,
        onStepTimeline: handleStepTimeline,
        onToggleLayer: handleToggleLayerByIndex,
        onDismissError: handleDismissError,
      });
    };

    window.addEventListener('keydown', onKeyDown);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
    };
  });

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
    rendererRef = renderer;

    const viewport = new ViewportController(canvas, renderer);
    viewportRef = viewport;

    const resolvedWasmUrl = new URL(wasmAssetUrl, window.location.href).href;
    const workerController = new WorkerController({
      wasmUrl: resolvedWasmUrl,
      callbacks: {
        onBoardLoaded(scene, { refitCamera }) {
          workbench.boardLoaded = true;
          workbench.layers = [...scene.layers];
          if (refitCamera) {
            const nextVis = createVisibility(scene.layers);
            currentVisibility = nextVis;
            workbench.visibility = nextVis;
            renderer.setVisibility(nextVis);
          } else {
            renderer.setVisibility(currentVisibility);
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
            syncViewerUrl(committedId, workbench.mode);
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
        const resolved = resolveInitialQuery(window.location.search, entries);
        if (!resolved.fixture) {
          workbench.status = 'Error';
          workbench.setError('No KiCad fixtures found in fixtures/index.json.');
          return;
        }
        workbench.mode = resolved.mode;
        workbench.selectedFixtureId = resolved.fixture.id;
        if (resolved.notice !== null) {
          workbench.setError(resolved.notice);
        }
        syncViewerUrl(resolved.fixture.id, resolved.mode);
        await workerController.loadFixture(resolved.fixture, resolved.mode, document.baseURI);
      } catch (err) {
        if (abort.signal.aborted) return;
        workbench.fixtures = [];
        workbench.status = 'Error';
        workbench.setError(err instanceof Error ? err.message : String(err));
      }
    })();

    return () => {
      abort.abort();
      rendererRef = null;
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
    <LayerSidebar
      layers={workbench.layers}
      visibility={workbench.visibility}
      disabled={!workbench.boardLoaded || workbench.webglUnavailableReason !== null}
      onToggleLayer={handleToggleLayer}
      onToggleOverlay={handleToggleOverlay}
    />
    <BoardCanvas webglUnavailableReason={workbench.webglUnavailableReason} bind:canvasEl />
  </div>

  <TimelineBar
    mode={workbench.mode}
    status={workbench.status}
    scrubMode={workbench.scrubMode}
    currentFrameIndex={workbench.currentFrameIndex}
    totalEvents={workbench.totalEvents}
    eventMeta={workbench.eventMeta}
    onStep={handleStepTimeline}
    onScrub={handleScrubFrame}
    onToggleLive={handleToggleLive}
  />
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
