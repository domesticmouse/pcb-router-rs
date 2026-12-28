import { describe, expect, it } from 'vitest';
import { Camera, MAX_ZOOM_PX_PER_NM, MIN_ZOOM_PX_PER_NM } from './camera.ts';

describe('Camera', () => {
  it('clamps zoom to [1e-8, 1e-2] px/nm', () => {
    const cam = new Camera();
    cam.zoomAtLocalPx(100, 100, 1e-20);
    expect(cam.zoomPxPerNm).toBe(MIN_ZOOM_PX_PER_NM);

    cam.zoomAtLocalPx(100, 100, 1e20);
    expect(cam.zoomPxPerNm).toBe(MAX_ZOOM_PX_PER_NM);
  });

  it('ignores non-finite or non-positive zoom factors', () => {
    const cam = new Camera(10_000, 20_000, 2e-5);
    cam.zoomAtLocalPx(50, 60, 0);
    cam.zoomAtLocalPx(50, 60, -2);
    cam.zoomAtLocalPx(50, 60, Number.NaN);
    cam.zoomAtLocalPx(50, 60, Number.POSITIVE_INFINITY);
    expect(cam.snapshot()).toEqual({
      panXNm: 10_000,
      panYNm: 20_000,
      zoomPxPerNm: 2e-5,
    });
  });

  it('keeps world coordinates invariant under the cursor during cursor-anchored zoom', () => {
    const cam = new Camera(5_000_000, 80_000_000, 1e-5);
    const cursorX = 320;
    const cursorY = 180;
    const before = cam.localPxToWorld(cursorX, cursorY);

    cam.zoomAtLocalPx(cursorX, cursorY, 2.5);
    const afterZoomIn = cam.localPxToWorld(cursorX, cursorY);
    expect(afterZoomIn[0]).toBeCloseTo(before[0], 3);
    expect(afterZoomIn[1]).toBeCloseTo(before[1], 3);

    cam.zoomAtLocalPx(cursorX, cursorY, 0.25);
    const afterZoomOut = cam.localPxToWorld(cursorX, cursorY);
    expect(afterZoomOut[0]).toBeCloseTo(before[0], 3);
    expect(afterZoomOut[1]).toBeCloseTo(before[1], 3);
  });

  it('fits a board outline with 5% per-side padding (1.10x total span) centered in viewport', () => {
    const cam = new Camera();
    // 100 mm x 50 mm board centered at (50 mm, 25 mm)
    const outline = {
      minX: 0,
      minY: 0,
      maxX: 100_000_000,
      maxY: 50_000_000,
    };
    const fitted = cam.fitBoard(outline, 1100, 1100);
    expect(fitted).toBe(true);
    // Width-limited: 1100 / (100e6 * 1.10) = 1e-5 px/nm
    expect(cam.zoomPxPerNm).toBeCloseTo(1e-5, 12);

    // Board center (50 mm, 25 mm) maps to viewport center (550, 550)
    const [cxPx, cyPx] = cam.worldToLocalPx(50_000_000, 25_000_000);
    expect(cxPx).toBeCloseTo(550, 6);
    expect(cyPx).toBeCloseTo(550, 6);

    // Left edge (0 mm) maps to 50 px (~4.545% margin = 5% of 1000 px board span)
    const [leftPx] = cam.worldToLocalPx(0, 25_000_000);
    const [rightPx] = cam.worldToLocalPx(100_000_000, 25_000_000);
    expect(leftPx).toBeCloseTo(50, 6);
    expect(rightPx).toBeCloseTo(1050, 6);
  });

  it('returns false from fitBoard and leaves camera unchanged on degenerate viewport', () => {
    const cam = new Camera(123, 456, 3e-5);
    const outline = { minX: 0, minY: 0, maxX: 10_000_000, maxY: 10_000_000 };
    expect(cam.fitBoard(outline, 0, 500)).toBe(false);
    expect(cam.fitBoard(outline, 500, -10)).toBe(false);
    expect(cam.fitBoard(outline, Number.NaN, 500)).toBe(false);
    expect(cam.snapshot()).toEqual({
      panXNm: 123,
      panYNm: 456,
      zoomPxPerNm: 3e-5,
    });
  });

  it('pans in screen pixel coordinates with +Y up world and +Y down screen', () => {
    const cam = new Camera(0, 0, 1e-5); // 10 px / mm
    cam.panByPx(100, 50); // drag right 100 px, down 50 px
    // Origin (0, 0) should now appear at (100, 50)
    const [px, py] = cam.worldToLocalPx(0, 0);
    expect(px).toBeCloseTo(100, 6);
    expect(py).toBeCloseTo(50, 6);
  });
});
