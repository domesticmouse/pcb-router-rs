import type { CameraState, RectNm } from './types.ts';

/** Minimum allowed camera zoom (`px / nm`), matching `crates/pcb-workbench/src/camera.rs`. */
export const MIN_ZOOM_PX_PER_NM = 1e-8;
/** Maximum allowed camera zoom (`px / nm`), matching `crates/pcb-workbench/src/camera.rs`. */
export const MAX_ZOOM_PX_PER_NM = 1e-2;
/** Fit-to-board padding factor on each side (`5%` per side -> `1.10` total span). */
export const FIT_PADDING_FACTOR = 1.1;

function clampZoom(zoom: number): number {
  return Math.min(MAX_ZOOM_PX_PER_NM, Math.max(MIN_ZOOM_PX_PER_NM, zoom));
}

/**
 * 2D orthographic camera mapping `pcb-core` nanometers (`+Y` up) to CSS pixels (`+Y` down).
 *
 * All pan/zoom math stays in `f64` nanometers; board-center-relative `f32` mm offsets are
 * computed at uniform-upload time so large nanometer coordinates never lose precision.
 */
export class Camera {
  /** World X coordinate (nm) aligned with the canvas left edge. */
  panXNm: number;
  /** World Y coordinate (nm) aligned with the canvas top edge. */
  panYNm: number;
  /** Scale factor in CSS pixels per nanometer, clamped to `[1e-8, 1e-2]`. */
  zoomPxPerNm: number;

  constructor(panXNm = 0, panYNm = 0, zoomPxPerNm = 1e-5) {
    this.panXNm = panXNm;
    this.panYNm = panYNm;
    this.zoomPxPerNm = clampZoom(zoomPxPerNm);
  }

  /** Project a world coordinate `(wxNm, wyNm)` to local canvas CSS pixels `(lx, ly)`. */
  worldToLocalPx(wxNm: number, wyNm: number): [number, number] {
    const lx = (wxNm - this.panXNm) * this.zoomPxPerNm;
    const ly = (this.panYNm - wyNm) * this.zoomPxPerNm;
    return [lx, ly];
  }

  /** Unproject a local canvas CSS pixel `(lx, ly)` to world `(wxNm, wyNm)`. */
  localPxToWorld(lx: number, ly: number): [number, number] {
    const wx = this.panXNm + lx / this.zoomPxPerNm;
    const wy = this.panYNm - ly / this.zoomPxPerNm;
    return [wx, wy];
  }

  /** Pan the camera by a screen-space drag delta `(dxPx, dyPx)`. */
  panByPx(dxPx: number, dyPx: number): void {
    this.panXNm -= dxPx / this.zoomPxPerNm;
    this.panYNm += dyPx / this.zoomPxPerNm;
  }

  /**
   * Zoom around a local canvas cursor point `(cursorLx, cursorLy)` by `factor`, keeping the
   * world coordinate under the cursor invariant.
   */
  zoomAtLocalPx(cursorLx: number, cursorLy: number, factor: number): void {
    if (!Number.isFinite(factor) || factor <= 0) {
      return;
    }
    const [wx, wy] = this.localPxToWorld(cursorLx, cursorLy);
    const newZoom = clampZoom(this.zoomPxPerNm * factor);
    this.zoomPxPerNm = newZoom;
    this.panXNm = wx - cursorLx / newZoom;
    this.panYNm = wy + cursorLy / newZoom;
  }

  /**
   * Fit `outline` into a viewport of `(viewportWPx, viewportHPx)` with 5% padding on each side.
   * Returns `false` and leaves the camera unchanged for degenerate `<= 0` viewports.
   */
  fitBoard(outline: RectNm, viewportWPx: number, viewportHPx: number): boolean {
    if (
      !Number.isFinite(viewportWPx) ||
      !Number.isFinite(viewportHPx) ||
      viewportWPx <= 0 ||
      viewportHPx <= 0
    ) {
      return false;
    }
    const bw = Math.max(outline.maxX - outline.minX, 1);
    const bh = Math.max(outline.maxY - outline.minY, 1);
    const zoomX = viewportWPx / (bw * FIT_PADDING_FACTOR);
    const zoomY = viewportHPx / (bh * FIT_PADDING_FACTOR);
    const zoom = clampZoom(Math.min(zoomX, zoomY));

    const cx = (outline.minX + outline.maxX) * 0.5;
    const cy = (outline.minY + outline.maxY) * 0.5;
    this.zoomPxPerNm = zoom;
    this.panXNm = cx - (viewportWPx * 0.5) / zoom;
    this.panYNm = cy + (viewportHPx * 0.5) / zoom;
    return true;
  }

  snapshot(): CameraState {
    return {
      panXNm: this.panXNm,
      panYNm: this.panYNm,
      zoomPxPerNm: this.zoomPxPerNm,
    };
  }
}
