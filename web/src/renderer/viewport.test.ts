import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import type { BoardRenderer, CameraState } from './types.ts';
import { MAX_WHEEL_ZOOM_EXPONENT, ViewportController } from './viewport.ts';

type ListenerFn = (event: unknown) => void;

class MockResizeObserver {
  static instances: MockResizeObserver[] = [];
  disconnected = false;
  readonly callback: ResizeObserverCallback;

  constructor(callback: ResizeObserverCallback) {
    this.callback = callback;
    MockResizeObserver.instances.push(this);
  }

  observe(): void {}
  unobserve(): void {}
  disconnect(): void {
    this.disconnected = true;
  }
}

function createMockCanvas(width = 800, height = 600) {
  const listeners = new Map<string, Set<ListenerFn>>();
  const capturedPointers = new Set<number>();
  const classes = new Set<string>();
  const setCaptureCalls: number[] = [];
  const releaseCaptureCalls: number[] = [];

  const canvas = {
    addEventListener(type: string, fn: ListenerFn) {
      const set = listeners.get(type) ?? new Set();
      set.add(fn);
      listeners.set(type, set);
    },
    removeEventListener(type: string, fn: ListenerFn) {
      listeners.get(type)?.delete(fn);
    },
    setPointerCapture(id: number) {
      capturedPointers.add(id);
      setCaptureCalls.push(id);
    },
    hasPointerCapture(id: number) {
      return capturedPointers.has(id);
    },
    releasePointerCapture(id: number) {
      capturedPointers.delete(id);
      releaseCaptureCalls.push(id);
    },
    classList: {
      add(cls: string) {
        classes.add(cls);
      },
      remove(cls: string) {
        classes.delete(cls);
      },
      contains(cls: string) {
        return classes.has(cls);
      },
    },
    getBoundingClientRect() {
      return { left: 0, top: 0, width, height, right: width, bottom: height, x: 0, y: 0 };
    },
  };

  function dispatch(type: string, event: Record<string, unknown>) {
    const handlers = listeners.get(type);
    if (!handlers) return;
    for (const fn of Array.from(handlers)) {
      fn({ preventDefault: () => {}, ...event });
    }
  }

  return {
    canvas: canvas as unknown as HTMLCanvasElement,
    listeners,
    capturedPointers,
    classes,
    setCaptureCalls,
    releaseCaptureCalls,
    dispatch,
  };
}

function createStubRenderer() {
  const cameras: CameraState[] = [];
  const renderer: BoardRenderer = {
    setStaticBoard: vi.fn(),
    setFrame: vi.fn(),
    setVisibility: vi.fn(),
    setCamera: vi.fn((c: CameraState) => {
      cameras.push(c);
    }),
    resize: vi.fn(),
    render: vi.fn(),
    dispose: vi.fn(),
  };
  return { renderer, cameras };
}

describe('ViewportController guards', () => {
  const origResizeObserver = globalThis.ResizeObserver;
  const origRaf = globalThis.requestAnimationFrame;
  const origCancelRaf = globalThis.cancelAnimationFrame;

  let nextRafId = 1;
  let pendingRafs = new Map<number, FrameRequestCallback>();
  let cancelledRafs: number[] = [];

  beforeEach(() => {
    MockResizeObserver.instances = [];
    nextRafId = 1;
    pendingRafs = new Map();
    cancelledRafs = [];

    globalThis.ResizeObserver = MockResizeObserver as unknown as typeof ResizeObserver;
    globalThis.requestAnimationFrame = (cb: FrameRequestCallback) => {
      const id = nextRafId++;
      pendingRafs.set(id, cb);
      return id;
    };
    globalThis.cancelAnimationFrame = (id: number) => {
      pendingRafs.delete(id);
      cancelledRafs.push(id);
    };
  });

  afterEach(() => {
    globalThis.ResizeObserver = origResizeObserver;
    globalThis.requestAnimationFrame = origRaf;
    globalThis.cancelAnimationFrame = origCancelRaf;
  });

  it('guards against secondary pointerdown/move/up while primary drag is active', () => {
    const mock = createMockCanvas();
    const { renderer, cameras } = createStubRenderer();
    const viewport = new ViewportController(mock.canvas, renderer);

    // Primary pointer 1 begins drag
    mock.dispatch('pointerdown', { button: 0, pointerId: 1, clientX: 100, clientY: 100 });
    expect(mock.setCaptureCalls).toEqual([1]);
    expect(mock.classes.has('grabbing')).toBe(true);

    // Secondary pointer 2 presses down mid-drag -> MUST be ignored
    mock.dispatch('pointerdown', { button: 0, pointerId: 2, clientX: 400, clientY: 400 });
    expect(mock.setCaptureCalls).toEqual([1]);
    expect(mock.capturedPointers.has(2)).toBe(false);

    const camCountBeforeMove2 = cameras.length;
    // Secondary pointer 2 moves -> ignored
    mock.dispatch('pointermove', { pointerId: 2, clientX: 450, clientY: 450 });
    expect(cameras).toHaveLength(camCountBeforeMove2);

    // Secondary pointer 2 releases -> does NOT end pointer 1 drag
    mock.dispatch('pointerup', { pointerId: 2 });
    expect(mock.capturedPointers.has(1)).toBe(true);
    expect(mock.classes.has('grabbing')).toBe(true);

    // Primary pointer 1 still pans smoothly
    mock.dispatch('pointermove', { pointerId: 1, clientX: 120, clientY: 110 });
    expect(cameras).toHaveLength(camCountBeforeMove2 + 1);

    // Primary pointer 1 releases -> clears capture and .grabbing
    mock.dispatch('pointerup', { pointerId: 1 });
    expect(mock.releaseCaptureCalls).toEqual([1]);
    expect(mock.classes.has('grabbing')).toBe(false);

    viewport.dispose();
  });

  it('cleans up active pointer capture, .grabbing, rAF, and listeners on dispose()', () => {
    const mock = createMockCanvas();
    const { renderer, cameras } = createStubRenderer();
    const viewport = new ViewportController(mock.canvas, renderer);

    // Start a drag so pointer capture + .grabbing + pending rAF are all active
    mock.dispatch('pointerdown', { button: 0, pointerId: 7, clientX: 50, clientY: 50 });
    mock.dispatch('pointermove', { pointerId: 7, clientX: 70, clientY: 60 });
    expect(mock.capturedPointers.has(7)).toBe(true);
    expect(mock.classes.has('grabbing')).toBe(true);
    expect(pendingRafs.size).toBe(1);

    viewport.dispose();

    expect(mock.releaseCaptureCalls).toEqual([7]);
    expect(mock.capturedPointers.size).toBe(0);
    expect(mock.classes.has('grabbing')).toBe(false);
    expect(cancelledRafs).toHaveLength(1);
    expect(MockResizeObserver.instances[0]?.disconnected).toBe(true);
    for (const set of mock.listeners.values()) {
      expect(set.size).toBe(0);
    }

    // Calls after dispose are safe no-ops
    const camsAfterDispose = cameras.length;
    viewport.setBoardOutline({ minX: 0, minY: 0, maxX: 10_000_000, maxY: 10_000_000 });
    viewport.fitBoard();
    viewport.requestRender();
    expect(cameras).toHaveLength(camsAfterDispose);
    expect(pendingRafs.size).toBe(0);
  });

  it('clamps extreme wheel zoom exponents and ignores non-finite deltaY', () => {
    const mock = createMockCanvas();
    const { renderer, cameras } = createStubRenderer();
    const viewport = new ViewportController(mock.canvas, renderer);

    const initialZoom = cameras.at(-1)!.zoomPxPerNm;

    // Extreme negative deltaY (zoom in) clamps exponent to +MAX_WHEEL_ZOOM_EXPONENT
    mock.dispatch('wheel', {
      deltaY: -1_000_000,
      deltaMode: 0,
      ctrlKey: false,
      clientX: 400,
      clientY: 300,
    });
    const zoomedIn = cameras.at(-1)!.zoomPxPerNm;
    expect(Number.isFinite(zoomedIn)).toBe(true);
    expect(zoomedIn / initialZoom).toBeCloseTo(Math.exp(MAX_WHEEL_ZOOM_EXPONENT), 6);

    // Extreme positive page-mode deltaY (zoom out) clamps exponent to -MAX_WHEEL_ZOOM_EXPONENT
    mock.dispatch('wheel', {
      deltaY: 1_000_000,
      deltaMode: 2,
      ctrlKey: true,
      clientX: 400,
      clientY: 300,
    });
    const zoomedBack = cameras.at(-1)!.zoomPxPerNm;
    expect(Number.isFinite(zoomedBack)).toBe(true);
    expect(zoomedBack).toBeCloseTo(initialZoom, 12);

    // Non-finite and zero deltaY do not mutate camera or schedule renders
    const camCountBeforeInvalid = cameras.length;
    mock.dispatch('wheel', {
      deltaY: Number.NaN,
      deltaMode: 0,
      ctrlKey: false,
      clientX: 400,
      clientY: 300,
    });
    mock.dispatch('wheel', {
      deltaY: Number.POSITIVE_INFINITY,
      deltaMode: 0,
      ctrlKey: false,
      clientX: 400,
      clientY: 300,
    });
    mock.dispatch('wheel', {
      deltaY: 0,
      deltaMode: 0,
      ctrlKey: false,
      clientX: 400,
      clientY: 300,
    });
    expect(cameras).toHaveLength(camCountBeforeInvalid);

    viewport.dispose();
  });
});
