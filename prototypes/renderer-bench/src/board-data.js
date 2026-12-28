// PROTOTYPE (Wayfinder #222): Shared board geometry loader and f64 orthographic camera
// matching crates/pcb-ui/src/canvas.rs.

export const MIN_ZOOM_PX_PER_MM = 0.01;     // 1e-8 px/nm
export const MAX_ZOOM_PX_PER_MM = 10000.0;  // 1e-2 px/nm
const FIT_PADDING_FACTOR = 1.10;

export class Camera {
  constructor() {
    this.panX = 0; // world mm at left edge
    this.panY = 0; // world mm at top edge (+Y up)
    this.zoom = 10; // CSS px per mm
  }

  clone() {
    const c = new Camera();
    c.panX = this.panX;
    c.panY = this.panY;
    c.zoom = this.zoom;
    return c;
  }

  copyFrom(other) {
    this.panX = other.panX;
    this.panY = other.panY;
    this.zoom = other.zoom;
  }

  worldToPx(wx, wy) {
    return [
      (wx - this.panX) * this.zoom,
      (this.panY - wy) * this.zoom,
    ];
  }

  pxToWorld(lx, ly) {
    return [
      this.panX + lx / this.zoom,
      this.panY - ly / this.zoom,
    ];
  }

  panByPx(dx, dy) {
    this.panX -= dx / this.zoom;
    this.panY += dy / this.zoom;
  }

  zoomAtPx(cursorLx, cursorLy, factor) {
    if (!Number.isFinite(factor) || factor <= 0) return;
    const [wx, wy] = this.pxToWorld(cursorLx, cursorLy);
    const nextZoom = Math.min(
      MAX_ZOOM_PX_PER_MM,
      Math.max(MIN_ZOOM_PX_PER_MM, this.zoom * factor),
    );
    this.zoom = nextZoom;
    this.panX = wx - cursorLx / nextZoom;
    this.panY = wy + cursorLy / nextZoom;
  }

  fitRect(rect, viewportW, viewportH) {
    if (viewportW <= 0 || viewportH <= 0) return false;
    const bw = Math.max(rect.max_x - rect.min_x, 1e-3);
    const bh = Math.max(rect.max_y - rect.min_y, 1e-3);
    const z = Math.min(
      viewportW / (bw * FIT_PADDING_FACTOR),
      viewportH / (bh * FIT_PADDING_FACTOR),
    );
    this.zoom = Math.min(MAX_ZOOM_PX_PER_MM, Math.max(MIN_ZOOM_PX_PER_MM, z));
    const cx = (rect.min_x + rect.max_x) * 0.5;
    const cy = (rect.min_y + rect.max_y) * 0.5;
    this.panX = cx - (viewportW * 0.5) / this.zoom;
    this.panY = cy + (viewportH * 0.5) / this.zoom;
    return true;
  }

  centerAt(wx, wy, zoom, viewportW, viewportH) {
    this.zoom = Math.min(MAX_ZOOM_PX_PER_MM, Math.max(MIN_ZOOM_PX_PER_MM, zoom));
    this.panX = wx - (viewportW * 0.5) / this.zoom;
    this.panY = wy + (viewportH * 0.5) / this.zoom;
  }

  visibleWorldAabb(viewportW, viewportH) {
    return {
      minX: this.panX,
      maxX: this.panX + Math.max(0, viewportW) / this.zoom,
      maxY: this.panY,
      minY: this.panY - Math.max(0, viewportH) / this.zoom,
    };
  }
}

export function hexToRgb01(hex) {
  const n = parseInt(hex.replace('#', ''), 16);
  return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255];
}

export function hexToRgbaCss(hex, alpha) {
  const n = parseInt(hex.replace('#', ''), 16);
  return `rgba(${(n >> 16) & 255}, ${(n >> 8) & 255}, ${n & 255}, ${alpha})`;
}

export async function loadCombinedUnit() {
  const t0 = performance.now();
  const [metaRes, binRes] = await Promise.all([
    fetch('./data/combined_unit.meta.json'),
    fetch('./data/combined_unit.bin'),
  ]);
  if (!metaRes.ok || !binRes.ok) {
    throw new Error(`Failed to fetch combined_unit data (${metaRes.status}, ${binRes.status})`);
  }
  const [meta, binBuf] = await Promise.all([metaRes.json(), binRes.arrayBuffer()]);

  const b = meta.buffers;
  const tracks = new Float32Array(binBuf, b.tracks_f32x6.byte_offset, b.tracks_f32x6.count * 6);
  const vias = new Float32Array(binBuf, b.vias_f32x5.byte_offset, b.vias_f32x5.count * 5);
  const zonePolys = new Uint32Array(binBuf, b.zone_polys_u32x4.byte_offset, b.zone_polys_u32x4.count * 4);
  const zoneRings = new Uint32Array(binBuf, b.zone_rings_u32x4.byte_offset, b.zone_rings_u32x4.count * 4);
  const zoneVerts = new Float32Array(binBuf, b.zone_verts_f32x2.byte_offset, b.zone_verts_f32x2.count * 2);

  // Precompute per-layer track buckets (preserving net-sorted order for timeline scrubbing)
  const layerCount = meta.layers.length;
  const tracksByLayer = Array.from({ length: layerCount }, () => []);
  for (let i = 0; i < meta.tracks_count; i++) {
    const layerIdx = tracks[i * 6 + 5] | 0;
    if (layerIdx >= 0 && layerIdx < layerCount) {
      tracksByLayer[layerIdx].push(i);
    }
  }
  const layerTrackIndices = tracksByLayer.map((arr) => new Uint32Array(arr));

  // Locate interesting inspection presets from the real geometry
  let rotatedPad = meta.pads.find(
    (p) => (p.shape === 'oval' || p.shape === 'roundrect') && Math.abs(p.rot_deg % 90) > 0.1,
  );
  if (!rotatedPad) {
    rotatedPad = meta.pads.find(
      (p) => (p.shape === 'oval' || p.shape === 'roundrect') && Math.abs(p.rot_deg) > 0.1,
    );
  }
  if (!rotatedPad) {
    rotatedPad = meta.pads.find((p) => p.shape === 'oval' || p.shape === 'roundrect') || meta.pads[0];
  }

  // Find a THT pad + nearby via for drill/annular inspection
  const thtPad = meta.pads.find((p) => p.drill != null && p.all_layers) || meta.pads[0];

  // Find a dense track junction on F.Cu (top layer, render_index = layerCount - 1)
  const topLayerIdx = layerCount - 1;
  let junctionX = 0;
  let junctionY = 0;
  for (let i = 0; i < meta.tracks_count; i++) {
    if ((tracks[i * 6 + 5] | 0) === topLayerIdx) {
      const x1 = tracks[i * 6];
      const y1 = tracks[i * 6 + 1];
      const x2 = tracks[i * 6 + 2];
      const y2 = tracks[i * 6 + 3];
      if (Math.abs(x1 - x2) > 0.2 && Math.abs(y1 - y2) > 0.2) {
        junctionX = x1;
        junctionY = y1;
        break;
      }
    }
  }

  const presets = {
    fit: { label: 'Fit Board', kind: 'fit' },
    keyhole: {
      label: 'Zone Holes & Keyhole Seams',
      kind: 'point',
      x: thtPad ? thtPad.x : 0,
      y: thtPad ? thtPad.y : 0,
      zoom: 55,
    },
    rotatedPad: {
      label: 'Rotated Oval / RoundRect Pads',
      kind: 'point',
      x: rotatedPad ? rotatedPad.x : 0,
      y: rotatedPad ? rotatedPad.y : 0,
      zoom: 160,
    },
    junctions: {
      label: 'Track Overlap Seams',
      kind: 'point',
      x: junctionX,
      y: junctionY,
      zoom: 120,
    },
    maxZoom: {
      label: 'Max Zoom (10,000 px/mm)',
      kind: 'point',
      x: rotatedPad ? rotatedPad.x : 0,
      y: rotatedPad ? rotatedPad.y : 0,
      zoom: MAX_ZOOM_PX_PER_MM,
    },
  };

  return {
    meta,
    tracks,
    vias,
    zonePolys,
    zoneRings,
    zoneVerts,
    layerTrackIndices,
    presets,
    loadMs: performance.now() - t0,
  };
}
