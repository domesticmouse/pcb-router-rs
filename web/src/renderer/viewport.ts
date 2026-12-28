import { Camera } from './camera.ts';
import type { BoardRenderer, RectNm } from './types.ts';

function isEditableElement(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) {
    return false;
  }
  const tag = target.tagName;
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') {
    return true;
  }
  return target.isContentEditable;
}

/**
 * Imperative canvas interaction controller outside Svelte reactive proxies.
 *
 * Handles left/middle-drag pan, scroll-wheel and trackpad-pinch cursor-anchored zoom,
 * `ResizeObserver` HiDPI resizing, `Fit (F)`, and dirty-flagged `requestAnimationFrame` renders.
 */
export class ViewportController {
  private readonly canvas: HTMLCanvasElement;
  private readonly renderer: BoardRenderer;
  private readonly camera = new Camera();

  private boardOutline: RectNm | null = null;
  private pendingFit = false;
  private cssWidth = 0;
  private cssHeight = 0;

  private activePointerId: number | null = null;
  private lastClientX = 0;
  private lastClientY = 0;

  private rafId: number | null = null;
  private disposed = false;

  private readonly resizeObserver: ResizeObserver;
  private readonly onPointerDown: (e: PointerEvent) => void;
  private readonly onPointerMove: (e: PointerEvent) => void;
  private readonly onPointerUp: (e: PointerEvent) => void;
  private readonly onWheel: (e: WheelEvent) => void;
  private readonly onKeyDown: (e: KeyboardEvent) => void;

  constructor(canvas: HTMLCanvasElement, renderer: BoardRenderer) {
    this.canvas = canvas;
    this.renderer = renderer;

    this.onPointerDown = (e: PointerEvent) => {
      if (e.button !== 0 && e.button !== 1) return;
      e.preventDefault();
      this.activePointerId = e.pointerId;
      this.lastClientX = e.clientX;
      this.lastClientY = e.clientY;
      this.canvas.setPointerCapture(e.pointerId);
      this.canvas.classList.add('grabbing');
    };

    this.onPointerMove = (e: PointerEvent) => {
      if (this.activePointerId !== e.pointerId) return;
      const dx = e.clientX - this.lastClientX;
      const dy = e.clientY - this.lastClientY;
      this.lastClientX = e.clientX;
      this.lastClientY = e.clientY;
      this.camera.panByPx(dx, dy);
      this.renderer.setCamera(this.camera.snapshot());
      this.requestRender();
    };

    this.onPointerUp = (e: PointerEvent) => {
      if (this.activePointerId !== e.pointerId) return;
      this.activePointerId = null;
      if (this.canvas.hasPointerCapture(e.pointerId)) {
        this.canvas.releasePointerCapture(e.pointerId);
      }
      this.canvas.classList.remove('grabbing');
    };

    this.onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const rect = this.canvas.getBoundingClientRect();
      const lx = e.clientX - rect.left;
      const ly = e.clientY - rect.top;

      // Normalize deltaMode (0: pixel, 1: line, 2: page)
      let deltaY = e.deltaY;
      if (e.deltaMode === 1) {
        deltaY *= 16;
      } else if (e.deltaMode === 2) {
        deltaY *= Math.max(this.cssHeight, 400);
      }

      // Trackpad pinch gestures arrive as wheel events with ctrlKey=true and smaller deltaY.
      const sensitivity = e.ctrlKey ? 0.01 : 0.0018;
      const factor = Math.exp(-deltaY * sensitivity);
      this.camera.zoomAtLocalPx(lx, ly, factor);
      this.renderer.setCamera(this.camera.snapshot());
      this.requestRender();
    };

    this.onKeyDown = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey || e.isComposing) return;
      if (isEditableElement(e.target)) return;
      if (e.key === 'f' || e.key === 'F') {
        e.preventDefault();
        this.fitBoard();
      }
    };

    canvas.addEventListener('pointerdown', this.onPointerDown);
    canvas.addEventListener('pointermove', this.onPointerMove);
    canvas.addEventListener('pointerup', this.onPointerUp);
    canvas.addEventListener('pointercancel', this.onPointerUp);
    canvas.addEventListener('wheel', this.onWheel, { passive: false });
    window.addEventListener('keydown', this.onKeyDown);

    this.resizeObserver = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const { width, height } = entry.contentRect;
      this.handleResize(width, height);
    });
    this.resizeObserver.observe(canvas);

    const rect = canvas.getBoundingClientRect();
    if (rect.width > 0 && rect.height > 0) {
      this.handleResize(rect.width, rect.height);
    }
  }

  setBoardOutline(outline: RectNm | null): void {
    this.boardOutline = outline;
    if (outline) {
      this.fitBoard();
    } else {
      this.requestRender();
    }
  }

  fitBoard(): void {
    if (!this.boardOutline) return;
    if (this.cssWidth <= 0 || this.cssHeight <= 0) {
      this.pendingFit = true;
      return;
    }
    if (this.camera.fitBoard(this.boardOutline, this.cssWidth, this.cssHeight)) {
      this.pendingFit = false;
      this.renderer.setCamera(this.camera.snapshot());
      this.requestRender();
    }
  }

  requestRender(): void {
    if (this.disposed || this.rafId !== null) {
      return;
    }
    this.rafId = window.requestAnimationFrame(() => {
      this.rafId = null;
      if (!this.disposed) {
        this.renderer.render();
      }
    });
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    if (this.rafId !== null) {
      window.cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    this.resizeObserver.disconnect();
    this.canvas.removeEventListener('pointerdown', this.onPointerDown);
    this.canvas.removeEventListener('pointermove', this.onPointerMove);
    this.canvas.removeEventListener('pointerup', this.onPointerUp);
    this.canvas.removeEventListener('pointercancel', this.onPointerUp);
    this.canvas.removeEventListener('wheel', this.onWheel);
    window.removeEventListener('keydown', this.onKeyDown);
  }

  private handleResize(width: number, height: number): void {
    if (this.disposed || width <= 0 || height <= 0) return;

    const prevW = this.cssWidth;
    const prevH = this.cssHeight;
    this.cssWidth = width;
    this.cssHeight = height;

    // Preserve viewport center across container resizes once fitted.
    if (prevW > 0 && prevH > 0 && !this.pendingFit) {
      const dx = (width - prevW) * 0.5;
      const dy = (height - prevH) * 0.5;
      this.camera.panByPx(dx, dy);
    }

    this.renderer.resize(width, height, window.devicePixelRatio || 1);

    if (this.pendingFit && this.boardOutline) {
      if (this.camera.fitBoard(this.boardOutline, width, height)) {
        this.pendingFit = false;
      }
    }

    this.renderer.setCamera(this.camera.snapshot());
    this.requestRender();
  }
}
