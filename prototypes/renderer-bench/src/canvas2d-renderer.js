// PROTOTYPE (Wayfinder #222): HTML5 Canvas 2D renderer using Path2D + evenodd fill
// + optional per-layer alpha compositing & pour offscreen bitmap cache.
// Matches the 6-stage pcb-ui z-order from crates/pcb-ui/src/canvas.rs.

import { hexToRgbaCss } from './board-data.js';

const ALPHA_POUR = 0x40 / 255;     // ~0.251
const ALPHA_KEEPOUT = 0x38 / 255;  // ~0.220
const ALPHA_TRACK = 0xe6 / 255;    // ~0.902
const ALPHA_PAD = 0xeb / 255;      // ~0.922

export class Canvas2DRenderer {
  constructor(canvas, boardData) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.board = boardData;
    this.name = 'Canvas 2D (Path2D + evenodd)';

    // Options toggled from UI
    this.perLayerCompositing = true; // eliminates same-layer alpha overlap seams
    this.usePourCache = false;       // optional offscreen bitmap cache for pours

    // Reusable offscreen canvas for per-layer alpha compositing
    this.layerScratch = document.createElement('canvas');
    this.layerScratchCtx = this.layerScratch.getContext('2d');

    // Optional pour bitmap cache (invalidated when camera/visibility/size changes)
    this.pourCacheCanvas = document.createElement('canvas');
    this.pourCacheCtx = this.pourCacheCanvas.getContext('2d');
    this.pourCacheKey = '';

    // Prebuild Path2D objects in world mm (+Y up; flipped by scale(zoom, -zoom))
    const t0 = performance.now();
    this._buildStaticPaths();
    this.initStats = {
      pathBuildMs: performance.now() - t0,
      zonePathCount: this.zonePathsByLayer.reduce((acc, arr) => acc + arr.length, 0),
      earcutMs: 0,
      triangleCount: 0,
    };
  }

  _buildStaticPaths() {
    const { meta, zonePolys, zoneRings, zoneVerts } = this.board;

    // 1. Outline & cutouts Path2D
    if (meta.outline_polygon && meta.outline_polygon.length >= 6) {
      const p = new Path2D();
      p.moveTo(meta.outline_polygon[0], meta.outline_polygon[1]);
      for (let i = 2; i < meta.outline_polygon.length; i += 2) {
        p.lineTo(meta.outline_polygon[i], meta.outline_polygon[i + 1]);
      }
      p.closePath();
      this.outlinePath = p;
    } else {
      const o = meta.outline;
      const p = new Path2D();
      p.rect(o.min_x, o.min_y, o.max_x - o.min_x, o.max_y - o.min_y);
      this.outlinePath = p;
    }

    this.cutoutPaths = meta.cutouts.map((pts) => {
      const p = new Path2D();
      p.moveTo(pts[0], pts[1]);
      for (let i = 2; i < pts.length; i += 2) {
        p.lineTo(pts[i], pts[i + 1]);
      }
      p.closePath();
      return p;
    });

    // 2. Filled Copper Zones: one combined Path2D per layer (or per poly with AABB)
    // Using one Path2D per polygon with AABB allows viewport culling when zoomed in!
    const layerCount = meta.layers.length;
    this.zonePathsByLayer = Array.from({ length: layerCount }, () => []);
    for (let pi = 0; pi < meta.zone_polygons_count; pi++) {
      const layerIdx = zonePolys[pi * 4];
      const ringStart = zonePolys[pi * 4 + 1];
      const ringCount = zonePolys[pi * 4 + 2];

      const path = new Path2D();
      let minX = Infinity;
      let minY = Infinity;
      let maxX = -Infinity;
      let maxY = -Infinity;

      for (let r = 0; r < ringCount; r++) {
        const ro = (ringStart + r) * 4;
        const vStart = zoneRings[ro + 2];
        const vCount = zoneRings[ro + 3];
        if (vCount < 3) continue;
        const x0 = zoneVerts[vStart * 2];
        const y0 = zoneVerts[vStart * 2 + 1];
        path.moveTo(x0, y0);
        if (x0 < minX) minX = x0;
        if (x0 > maxX) maxX = x0;
        if (y0 < minY) minY = y0;
        if (y0 > maxY) maxY = y0;
        for (let v = 1; v < vCount; v++) {
          const x = zoneVerts[(vStart + v) * 2];
          const y = zoneVerts[(vStart + v) * 2 + 1];
          path.lineTo(x, y);
          if (x < minX) minX = x;
          if (x > maxX) maxX = x;
          if (y < minY) minY = y;
          if (y > maxY) maxY = y;
        }
        path.closePath();
      }

      if (layerIdx < layerCount) {
        this.zonePathsByLayer[layerIdx].push({ path, minX, minY, maxX, maxY });
      }
    }

    // 3. Keepouts Path2D
    this.keepoutPaths = meta.keepouts.map((ko) => {
      const p = new Path2D();
      if (ko.kind === 'rect') {
        p.rect(ko.min_x, ko.min_y, ko.max_x - ko.min_x, ko.max_y - ko.min_y);
      } else {
        p.moveTo(ko.pts[0], ko.pts[1]);
        for (let i = 2; i < ko.pts.length; i += 2) {
          p.lineTo(ko.pts[i], ko.pts[i + 1]);
        }
        p.closePath();
      }
      return p;
    });
  }

  resize(cssWidth, cssHeight, dpr) {
    const w = Math.max(1, Math.round(cssWidth * dpr));
    const h = Math.max(1, Math.round(cssHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
      this.layerScratch.width = w;
      this.layerScratch.height = h;
      this.pourCacheCanvas.width = w;
      this.pourCacheCanvas.height = h;
      this.pourCacheKey = '';
    }
    this.cssWidth = cssWidth;
    this.cssHeight = cssHeight;
    this.dpr = dpr;
  }

  _setWorldTransform(ctx, camera) {
    const s = camera.zoom * this.dpr;
    ctx.setTransform(s, 0, 0, -s, -camera.panX * s, camera.panY * s);
  }

  _renderPoursTo(ctx, camera, vis, visibleAabb) {
    const { meta } = this.board;
    this._setWorldTransform(ctx, camera);

    for (let li = 0; li < meta.layers.length; li++) {
      if (!vis.layers[li]) continue;
      const polys = this.zonePathsByLayer[li];
      if (!polys.length) continue;

      if (this.perLayerCompositing) {
        const sctx = this.layerScratchCtx;
        sctx.setTransform(1, 0, 0, 1, 0, 0);
        sctx.clearRect(0, 0, this.layerScratch.width, this.layerScratch.height);
        this._setWorldTransform(sctx, camera);
        sctx.fillStyle = meta.layers[li].color;
        for (let i = 0; i < polys.length; i++) {
          const z = polys[i];
          if (
            z.maxX < visibleAabb.minX ||
            z.minX > visibleAabb.maxX ||
            z.maxY < visibleAabb.minY ||
            z.minY > visibleAabb.maxY
          ) {
            continue;
          }
          sctx.fill(z.path, 'evenodd');
        }
        ctx.save();
        ctx.setTransform(1, 0, 0, 1, 0, 0);
        ctx.globalAlpha = ALPHA_POUR;
        ctx.drawImage(this.layerScratch, 0, 0);
        ctx.restore();
      } else {
        ctx.fillStyle = hexToRgbaCss(meta.layers[li].color, ALPHA_POUR);
        for (let i = 0; i < polys.length; i++) {
          const z = polys[i];
          if (
            z.maxX < visibleAabb.minX ||
            z.minX > visibleAabb.maxX ||
            z.maxY < visibleAabb.minY ||
            z.minY > visibleAabb.maxY
          ) {
            continue;
          }
          ctx.fill(z.path, 'evenodd');
        }
      }
    }
  }

  render(camera, vis, timelineFrac) {
    const ctx = this.ctx;
    const { meta, tracks, vias, layerTrackIndices } = this.board;
    const w = this.canvas.width;
    const h = this.canvas.height;
    const visibleAabb = camera.visibleWorldAabb(this.cssWidth, this.cssHeight);

    // 0. Canvas backdrop
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalAlpha = 1;
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, w, h);

    // 1. Board outline & interior cutouts
    if (vis.outline) {
      this._setWorldTransform(ctx, camera);
      ctx.fillStyle = '#0d2219';
      ctx.fill(this.outlinePath);
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = 1.5 / camera.zoom;
      ctx.stroke(this.outlinePath);

      if (this.cutoutPaths.length) {
        ctx.fillStyle = '#0f172a';
        ctx.lineWidth = 1.3 / camera.zoom;
        for (const cp of this.cutoutPaths) {
          ctx.fill(cp);
          ctx.stroke(cp);
        }
      }
    }

    // 2. Filled copper pours (bottom-to-top by layer)
    if (vis.pours) {
      if (this.usePourCache) {
        const key = `${camera.panX.toFixed(6)}:${camera.panY.toFixed(6)}:${camera.zoom.toFixed(6)}:${vis.layers.join(',')}:${this.perLayerCompositing}`;
        if (key !== this.pourCacheKey) {
          this.pourCacheCtx.setTransform(1, 0, 0, 1, 0, 0);
          this.pourCacheCtx.clearRect(0, 0, w, h);
          this._renderPoursTo(this.pourCacheCtx, camera, vis, visibleAabb);
          this.pourCacheKey = key;
        }
        ctx.setTransform(1, 0, 0, 1, 0, 0);
        ctx.drawImage(this.pourCacheCanvas, 0, 0);
      } else {
        this._renderPoursTo(ctx, camera, vis, visibleAabb);
      }
    }

    // 3. Keepouts
    if (vis.keepouts && this.keepoutPaths.length) {
      this._setWorldTransform(ctx, camera);
      ctx.fillStyle = hexToRgbaCss('#f97316', ALPHA_KEEPOUT);
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.0 / camera.zoom;
      for (const kp of this.keepoutPaths) {
        ctx.fill(kp);
        ctx.stroke(kp);
      }
    }

    // 4. Tracks grouped by layer (bottom-to-top)
    const maxTrackIdx = Math.round(meta.tracks_count * timelineFrac);
    const minWorldWidth = 1.0 / camera.zoom;

    for (let li = 0; li < meta.layers.length; li++) {
      if (!vis.layers[li]) continue;
      const indices = layerTrackIndices[li];
      if (!indices.length) continue;

      const targetCtx = this.perLayerCompositing ? this.layerScratchCtx : ctx;
      if (this.perLayerCompositing) {
        targetCtx.setTransform(1, 0, 0, 1, 0, 0);
        targetCtx.clearRect(0, 0, w, h);
      }
      this._setWorldTransform(targetCtx, camera);
      targetCtx.strokeStyle = this.perLayerCompositing
        ? meta.layers[li].color
        : hexToRgbaCss(meta.layers[li].color, ALPHA_TRACK);
      targetCtx.lineCap = 'round';

      // Group strokes by width bucket (quantized to 0.005 mm) to cut stroke() calls
      let currentWidth = -1;
      let pathOpen = false;

      for (let k = 0; k < indices.length; k++) {
        const ti = indices[k];
        if (ti >= maxTrackIdx) break; // net-sorted!
        const o = ti * 6;
        const x1 = tracks[o];
        const y1 = tracks[o + 1];
        const x2 = tracks[o + 2];
        const y2 = tracks[o + 3];
        const tw = tracks[o + 4];
        const hw = tw * 0.5;

        if (
          Math.max(x1, x2) + hw < visibleAabb.minX ||
          Math.min(x1, x2) - hw > visibleAabb.maxX ||
          Math.max(y1, y2) + hw < visibleAabb.minY ||
          Math.min(y1, y2) - hw > visibleAabb.maxY
        ) {
          continue;
        }

        const drawW = Math.max(tw, minWorldWidth);
        if (Math.abs(drawW - currentWidth) > 1e-4) {
          if (pathOpen) targetCtx.stroke();
          targetCtx.beginPath();
          targetCtx.lineWidth = drawW;
          currentWidth = drawW;
          pathOpen = true;
        }
        targetCtx.moveTo(x1, y1);
        targetCtx.lineTo(x2, y2);
      }
      if (pathOpen) targetCtx.stroke();

      if (this.perLayerCompositing) {
        ctx.save();
        ctx.setTransform(1, 0, 0, 1, 0, 0);
        ctx.globalAlpha = ALPHA_TRACK;
        ctx.drawImage(this.layerScratch, 0, 0);
        ctx.restore();
      }
    }

    // 5. Pads (SMD in layer color, THT in #d4a017, drills in #0f172a)
    if (vis.pads) {
      this._setWorldTransform(ctx, camera);
      const pads = meta.pads;
      const minPadSize = 1.0 / camera.zoom;

      for (let i = 0; i < pads.length; i++) {
        const pad = pads[i];
        if (!pad.all_layers && !pad.layers.some((li) => vis.layers[li])) continue;
        const rBound = Math.max(pad.w, pad.h) * 0.75;
        if (
          pad.x + rBound < visibleAabb.minX ||
          pad.x - rBound > visibleAabb.maxX ||
          pad.y + rBound < visibleAabb.minY ||
          pad.y - rBound > visibleAabb.maxY
        ) {
          continue;
        }

        ctx.fillStyle = hexToRgbaCss(pad.color, ALPHA_PAD);
        const pw = Math.max(pad.w, minPadSize);
        const ph = Math.max(pad.h, minPadSize);

        if (pad.shape === 'circle') {
          ctx.beginPath();
          ctx.arc(pad.x, pad.y, Math.max(pw * 0.5, 0.75 / camera.zoom), 0, Math.PI * 2);
          ctx.fill();
        } else {
          ctx.save();
          ctx.translate(pad.x, pad.y);
          // Board CCW positive rotation matches world +Y up transform directly!
          if (pad.rot_deg !== 0) {
            ctx.rotate((pad.rot_deg * Math.PI) / 180);
          }
          const cr = pad.shape === 'oval' ? Math.min(pw, ph) * 0.5 : Math.min(pad.cr, Math.min(pw, ph) * 0.5);
          ctx.beginPath();
          if (cr > 0.25 / camera.zoom && typeof ctx.roundRect === 'function') {
            ctx.roundRect(-pw * 0.5, -ph * 0.5, pw, ph, cr);
          } else {
            ctx.rect(-pw * 0.5, -ph * 0.5, pw, ph);
          }
          ctx.fill();
          ctx.restore();
        }

        if (pad.drill != null) {
          ctx.fillStyle = '#0f172a';
          ctx.beginPath();
          ctx.arc(pad.x, pad.y, Math.max(pad.drill * 0.5, 0.75 / camera.zoom), 0, Math.PI * 2);
          ctx.fill();
        }
      }
    }

    // 6. Vias (#e2e8f0 outer ring, #0f172a drill)
    if (vis.vias) {
      this._setWorldTransform(ctx, camera);
      const maxViaIdx = Math.round(meta.vias_count * timelineFrac);
      const minR = 0.75 / camera.zoom;

      // Batch all outer rings then all drills into 2 fill calls!
      ctx.fillStyle = '#e2e8f0';
      ctx.beginPath();
      for (let i = 0; i < maxViaIdx; i++) {
        const o = i * 5;
        const vx = vias[o];
        const vy = vias[o + 1];
        const r = Math.max(vias[o + 2] * 0.5, minR);
        if (
          vx + r < visibleAabb.minX ||
          vx - r > visibleAabb.maxX ||
          vy + r < visibleAabb.minY ||
          vy - r > visibleAabb.maxY
        ) {
          continue;
        }
        ctx.moveTo(vx + r, vy);
        ctx.arc(vx, vy, r, 0, Math.PI * 2);
      }
      ctx.fill();

      ctx.fillStyle = '#0f172a';
      ctx.beginPath();
      for (let i = 0; i < maxViaIdx; i++) {
        const o = i * 5;
        const vx = vias[o];
        const vy = vias[o + 1];
        const r = Math.max(vias[o + 3] * 0.5, minR);
        if (
          vx + r < visibleAabb.minX ||
          vx - r > visibleAabb.maxX ||
          vy + r < visibleAabb.minY ||
          vy - r > visibleAabb.maxY
        ) {
          continue;
        }
        ctx.moveTo(vx + r, vy);
        ctx.arc(vx, vy, r, 0, Math.PI * 2);
      }
      ctx.fill();
    }
  }

  destroy() {
    this.layerScratch.width = 0;
    this.layerScratch.height = 0;
    this.pourCacheCanvas.width = 0;
    this.pourCacheCanvas.height = 0;
  }
}
