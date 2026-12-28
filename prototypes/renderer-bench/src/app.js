// PROTOTYPE (Wayfinder #222): Interactive Canvas 2D vs. WebGL2 PCB renderer harness.
// Three variants switchable via ?variant= (canvas2d, webgl2, split).

import { Camera, loadCombinedUnit, MIN_ZOOM_PX_PER_MM, MAX_ZOOM_PX_PER_MM } from './board-data.js';
import { Canvas2DRenderer } from './canvas2d-renderer.js';
import { WebGL2Renderer } from './webgl2-renderer.js';

const VARIANTS = [
  { key: 'canvas2d', label: 'A · Canvas 2D (Path2D)' },
  { key: 'webgl2', label: 'B · WebGL2 (2-shader)' },
  { key: 'split', label: 'C · Split Side-by-Side' },
];

const stageEl = document.getElementById('stage');
const boardSummaryEl = document.getElementById('board-summary');
const presetBarEl = document.getElementById('preset-bar');
const layerTogglesEl = document.getElementById('layer-toggles');
const initMetricsEl = document.getElementById('init-metrics');
const timelineSlider = document.getElementById('timeline-slider');
const timelineLabel = document.getElementById('timeline-label');
const btnScrub = document.getElementById('btn-scrub');
const btnBench = document.getElementById('btn-bench');
const benchDialog = document.getElementById('bench-dialog');
const benchOutput = document.getElementById('bench-output');
const btnCopyMd = document.getElementById('btn-copy-md');
const btnCloseDialog = document.getElementById('btn-close-dialog');
const optCompositing = document.getElementById('opt-compositing');
const optPourCache = document.getElementById('opt-pour-cache');
const optSubData = document.getElementById('opt-subdata');
const swPrev = document.getElementById('sw-prev');
const swNext = document.getElementById('sw-next');
const swLabel = document.getElementById('sw-label');

const mRenderer = document.getElementById('m-renderer');
const mLast = document.getElementById('m-last');
const mAvg = document.getElementById('m-avg');
const mP95 = document.getElementById('m-p95');
const mZoom = document.getElementById('m-zoom');
const mDpr = document.getElementById('m-dpr');

let boardData = null;
let currentVariant = getUrlVariant();
let camera = new Camera();
let timelineFrac = 1.0;
let scrubRunning = false;
let scrubRaf = 0;
let dirty = false;
let lastMarkdownReport = '';

let vis = {
  outline: true,
  pours: true,
  keepouts: true,
  pads: true,
  vias: true,
  layers: [],
};

// Active mounted panes: [{ kind, canvas, renderer, badgeEl, times: [] }]
let panes = [];

function getUrlVariant() {
  const p = new URLSearchParams(window.location.search).get('variant');
  return VARIANTS.some((v) => v.key === p) ? p : 'canvas2d';
}

function setUrlVariant(key) {
  const url = new URL(window.location.href);
  url.searchParams.set('variant', key);
  history.replaceState(null, '', url);
  currentVariant = key;
  updateSwitcherLabel();
  mountVariant();
}

function updateSwitcherLabel() {
  const v = VARIANTS.find((x) => x.key === currentVariant) || VARIANTS[0];
  swLabel.textContent = v.label;
}

function cycleVariant(delta) {
  const idx = VARIANTS.findIndex((x) => x.key === currentVariant);
  const next = VARIANTS[(idx + delta + VARIANTS.length) % VARIANTS.length];
  setUrlVariant(next.key);
}

swPrev.addEventListener('click', () => cycleVariant(-1));
swNext.addEventListener('click', () => cycleVariant(1));
window.addEventListener('keydown', (e) => {
  const tag = document.activeElement?.tagName;
  if (tag === 'INPUT' || tag === 'TEXTAREA' || document.activeElement?.isContentEditable) return;
  if (e.key === 'ArrowLeft') cycleVariant(-1);
  else if (e.key === 'ArrowRight') cycleVariant(1);
  else if (e.key === 'f' || e.key === 'F') applyPreset('fit');
});

function createPane(kind) {
  const paneEl = document.createElement('div');
  paneEl.className = 'pane';

  const canvas = document.createElement('canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', `PCB combined_unit rendered with ${kind}`);
  paneEl.appendChild(canvas);

  const badgeEl = document.createElement('div');
  badgeEl.className = 'pane-badge';
  badgeEl.textContent = kind === 'canvas2d' ? 'Canvas 2D' : 'WebGL2';
  paneEl.appendChild(badgeEl);

  stageEl.appendChild(paneEl);

  const renderer =
    kind === 'canvas2d'
      ? new Canvas2DRenderer(canvas, boardData)
      : new WebGL2Renderer(canvas, boardData);

  applyOptionsToRenderer(renderer);
  wirePointerControls(canvas);

  return { kind, paneEl, canvas, renderer, badgeEl, times: [] };
}

function applyOptionsToRenderer(r) {
  r.perLayerCompositing = optCompositing.checked;
  if ('usePourCache' in r) r.usePourCache = optPourCache.checked;
  if ('simulateBufferUpload' in r) r.simulateBufferUpload = optSubData.checked;
}

function mountVariant() {
  for (const p of panes) {
    p.renderer.destroy();
  }
  panes = [];
  stageEl.innerHTML = '';

  if (currentVariant === 'split') {
    panes.push(createPane('canvas2d'));
    panes.push(createPane('webgl2'));
  } else {
    panes.push(createPane(currentVariant));
  }

  resizePanes();
  updateInitMetrics();
  requestRender();
}

function resizePanes() {
  const dpr = window.devicePixelRatio || 1;
  for (const p of panes) {
    const rect = p.paneEl.getBoundingClientRect();
    p.renderer.resize(rect.width, rect.height, dpr);
  }
  if (panes.length) {
    const r = panes[0].paneEl.getBoundingClientRect();
    mDpr.textContent = `${Math.round(r.width)}×${Math.round(r.height)} @ ${dpr.toFixed(1)}x`;
  }
  requestRender();
}

function wirePointerControls(canvas) {
  let dragging = false;
  let lastX = 0;
  let lastY = 0;

  canvas.addEventListener('pointerdown', (e) => {
    dragging = true;
    lastX = e.clientX;
    lastY = e.clientY;
    canvas.setPointerCapture(e.pointerId);
  });

  canvas.addEventListener('pointermove', (e) => {
    if (!dragging) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    camera.panByPx(dx, dy);
    requestRender();
  });

  const endDrag = () => { dragging = false; };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);

  canvas.addEventListener(
    'wheel',
    (e) => {
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const lx = e.clientX - rect.left;
      const ly = e.clientY - rect.top;
      const factor = Math.pow(1.0018, -e.deltaY);
      camera.zoomAtPx(lx, ly, factor);
      requestRender();
    },
    { passive: false },
  );

  canvas.addEventListener('dblclick', () => applyPreset('fit'));
}

function applyPreset(key) {
  if (!boardData || !panes.length) return;
  const preset = boardData.presets[key];
  if (!preset) return;
  const rect = panes[0].paneEl.getBoundingClientRect();
  if (preset.kind === 'fit') {
    camera.fitRect(boardData.meta.outline, rect.width, rect.height);
  } else {
    camera.centerAt(preset.x, preset.y, preset.zoom, rect.width, rect.height);
  }
  requestRender();
}

function updateInitMetrics() {
  const rows = [];
  rows.push(['Data fetch', `${boardData.loadMs.toFixed(1)} ms`]);
  for (const p of panes) {
    const s = p.renderer.initStats;
    if (p.kind === 'canvas2d') {
      rows.push(['C2D Path2D build', `${s.pathBuildMs.toFixed(1)} ms`]);
      rows.push(['C2D zone paths', `${s.zonePathCount}`]);
    } else {
      rows.push(['GL2 shaders', `${s.shaderCompileMs.toFixed(1)} ms`]);
      rows.push(['earcut (227k verts)', `${s.earcutMs.toFixed(1)} ms`]);
      rows.push(['GL2 VBO upload', `${s.uploadMs.toFixed(1)} ms`]);
      rows.push(['Zone triangles', `${s.triangleCount.toLocaleString()}`]);
      if (s.topPolyTimings.length) {
        const biggest = s.topPolyTimings[0];
        rows.push([`Max poly (${biggest.verts.toLocaleString()}v)`, `${biggest.ms.toFixed(1)} ms`]);
      }
    }
  }
  initMetricsEl.innerHTML = rows
    .map(([k, v]) => `<div class="metric"><span>${k}</span><strong>${v}</strong></div>`)
    .join('');
}

function percentile(arr, p) {
  if (!arr.length) return 0;
  const sorted = [...arr].sort((a, b) => a - b);
  const idx = Math.min(sorted.length - 1, Math.floor((p / 100) * sorted.length));
  return sorted[idx];
}

function requestRender() {
  if (!dirty) {
    dirty = true;
    requestAnimationFrame(renderTick);
  }
}

function renderTick() {
  dirty = false;
  if (!panes.length) return;

  for (const p of panes) {
    const t0 = performance.now();
    p.renderer.render(camera, vis, timelineFrac);
    if (p.kind === 'webgl2') {
      // Flush command buffer so JS timing includes submission
      p.renderer.gl.flush();
    }
    const dt = performance.now() - t0;
    p.times.push(dt);
    if (p.times.length > 30) p.times.shift();

    const avg = p.times.reduce((a, b) => a + b, 0) / p.times.length;
    const p95 = percentile(p.times, 95);
    p.badgeEl.textContent = `${p.kind === 'canvas2d' ? 'Canvas 2D' : 'WebGL2'} · ${dt.toFixed(2)} ms (avg ${avg.toFixed(2)} / p95 ${p95.toFixed(2)})`;
  }

  const primary = panes[0];
  const last = primary.times[primary.times.length - 1] || 0;
  const avg = primary.times.reduce((a, b) => a + b, 0) / primary.times.length;
  const p95 = percentile(primary.times, 95);
  mRenderer.textContent = panes.length > 1 ? 'Split (C2D | GL2)' : primary.renderer.name.split(' ')[0];
  mLast.textContent = `${last.toFixed(2)} ms`;
  mAvg.textContent = `${avg.toFixed(2)} ms`;
  mP95.textContent = `${p95.toFixed(2)} ms`;
  mZoom.textContent = `${camera.zoom >= 10 ? camera.zoom.toFixed(1) : camera.zoom.toFixed(3)} px/mm`;
}

// --- 60 Hz Timeline Scrub Stress ---
function toggleScrubStress() {
  scrubRunning = !scrubRunning;
  btnScrub.textContent = scrubRunning ? 'Stop 60 Hz Scrub Stress' : 'Start 60 Hz Scrub Stress';
  btnScrub.classList.toggle('active', scrubRunning);
  if (scrubRunning) {
    let phase = 0;
    const step = () => {
      if (!scrubRunning) return;
      phase = (phase + 0.016) % 2.0;
      timelineFrac = phase <= 1.0 ? phase : 2.0 - phase;
      timelineSlider.value = String(Math.round(timelineFrac * 1000));
      timelineLabel.textContent = `${Math.round(timelineFrac * 100)}%`;
      renderTick();
      scrubRaf = requestAnimationFrame(step);
    };
    scrubRaf = requestAnimationFrame(step);
  } else {
    cancelAnimationFrame(scrubRaf);
  }
}
btnScrub.addEventListener('click', toggleScrubStress);

timelineSlider.addEventListener('input', () => {
  timelineFrac = Number(timelineSlider.value) / 1000;
  timelineLabel.textContent = `${Math.round(timelineFrac * 100)}%`;
  requestRender();
});

for (const cb of document.querySelectorAll('input[data-vis]')) {
  cb.addEventListener('change', () => {
    vis[cb.dataset.vis] = cb.checked;
    requestRender();
  });
}

for (const opt of [optCompositing, optPourCache, optSubData]) {
  opt.addEventListener('change', () => {
    for (const p of panes) applyOptionsToRenderer(p.renderer);
    requestRender();
  });
}

// --- Automated Benchmark Suite (runs both Canvas 2D and WebGL2 back-to-back) ---
async function runBenchmarkSuite() {
  if (scrubRunning) toggleScrubStress();
  btnBench.disabled = true;
  benchDialog.showModal();
  benchOutput.textContent = 'Running scripted workloads on Canvas 2D and WebGL2… (please keep tab visible)';

  await new Promise((r) => setTimeout(r, 50));

  const dpr = window.devicePixelRatio || 1;
  const stageRect = stageEl.getBoundingClientRect();
  const benchW = Math.max(800, Math.round(stageRect.width));
  const benchH = Math.max(500, Math.round(stageRect.height));

  // Mount temporary full-size benchmark canvas in off-flow overlay so GPU actually presents
  const results = {};
  for (const kind of ['canvas2d', 'webgl2']) {
    const c = document.createElement('canvas');
    c.style.cssText = `position:fixed;left:0;top:0;width:${benchW}px;height:${benchH}px;opacity:0.01;pointer-events:none;`;
    document.body.appendChild(c);

    const renderer =
      kind === 'canvas2d'
        ? new Canvas2DRenderer(c, boardData)
        : new WebGL2Renderer(c, boardData);
    renderer.resize(benchW, benchH, dpr);
    renderer.perLayerCompositing = optCompositing.checked;
    if ('usePourCache' in renderer) renderer.usePourCache = optPourCache.checked;
    if ('simulateBufferUpload' in renderer) renderer.simulateBufferUpload = optSubData.checked;

    const benchCam = new Camera();
    benchCam.fitRect(boardData.meta.outline, benchW, benchH);
    const benchVis = {
      outline: true,
      pours: true,
      keepouts: true,
      pads: true,
      vias: true,
      layers: boardData.meta.layers.map(() => true),
    };

    // Warmup 5 frames
    for (let i = 0; i < 5; i++) {
      renderer.render(benchCam, benchVis, 1.0);
      if (kind === 'webgl2') renderer.gl.finish();
    }

    const measure = async (frames, fn) => {
      const times = [];
      for (let i = 0; i < frames; i++) {
        fn(i, frames);
        const t0 = performance.now();
        renderer.render(benchCam, benchVis, benchState.timeline);
        if (kind === 'webgl2') renderer.gl.finish();
        times.push(performance.now() - t0);
        if (i % 10 === 9) await new Promise((r) => requestAnimationFrame(r));
      }
      const avg = times.reduce((a, b) => a + b, 0) / times.length;
      return {
        avg,
        p50: percentile(times, 50),
        p95: percentile(times, 95),
        max: Math.max(...times),
      };
    };

    const benchState = { timeline: 1.0 };

    // 1. Pan sweep (60 frames)
    benchCam.fitRect(boardData.meta.outline, benchW, benchH);
    const pan = await measure(60, (i) => {
      benchState.timeline = 1.0;
      benchCam.panByPx(i < 30 ? 8 : -8, i < 30 ? 4 : -4);
    });

    // 2. 6-order-of-magnitude zoom sweep (60 frames)
    const logMin = Math.log10(MIN_ZOOM_PX_PER_MM);
    const logMax = Math.log10(MAX_ZOOM_PX_PER_MM);
    const zoom = await measure(60, (i, n) => {
      benchState.timeline = 1.0;
      const t = i < n / 2 ? i / (n / 2) : (n - i) / (n / 2);
      const z = Math.pow(10, logMin + (logMax - logMin) * t);
      benchCam.centerAt(0, 0, z, benchW, benchH);
    });

    // 3. Layer toggle (30 frames at fit-to-board)
    benchCam.fitRect(boardData.meta.outline, benchW, benchH);
    const layerToggle = await measure(30, (i) => {
      benchState.timeline = 1.0;
      const li = i % boardData.meta.layers.length;
      benchVis.layers[li] = !benchVis.layers[li];
    });
    benchVis.layers.fill(true);

    // 4. Simulated 60 Hz timeline scrub (60 frames)
    benchCam.fitRect(boardData.meta.outline, benchW, benchH);
    const scrub = await measure(60, (i, n) => {
      benchState.timeline = (i + 1) / n;
    });

    results[kind] = {
      initStats: renderer.initStats,
      pan,
      zoom,
      layerToggle,
      scrub,
    };

    renderer.destroy();
    c.remove();
  }

  renderBenchmarkReport(results, benchW, benchH, dpr);
  btnBench.disabled = false;
}

function renderBenchmarkReport(res, w, h, dpr) {
  const c2d = res.canvas2d;
  const gl2 = res.webgl2;
  const fmt = (s) => `${s.avg.toFixed(2)} / ${s.p95.toFixed(2)} / ${s.max.toFixed(2)} ms`;
  const rows = [
    ['Pan sweep (60f)', c2d.pan, gl2.pan],
    ['6-order zoom sweep (60f)', c2d.zoom, gl2.zoom],
    ['Layer toggle (30f)', c2d.layerToggle, gl2.layerToggle],
    ['Timeline scrub 0→100% (60f)', c2d.scrub, gl2.scrub],
  ];

  const htmlRows = rows
    .map(([label, a, b]) => {
      const aWin = a.avg < b.avg ? 'class="win"' : '';
      const bWin = b.avg < a.avg ? 'class="win"' : '';
      const speedup = (a.avg / Math.max(b.avg, 0.01)).toFixed(1);
      return `<tr>
        <td>${label}</td>
        <td ${aWin}>${fmt(a)}</td>
        <td ${bWin}>${fmt(b)}</td>
        <td>${speedup}×</td>
      </tr>`;
    })
    .join('');

  const polyRows = gl2.initStats.topPolyTimings
    .map(
      (p) =>
        `<tr><td>poly #${p.polyIndex} (${p.layerName})</td><td>${p.verts.toLocaleString()}</td><td>${p.triangles.toLocaleString()}</td><td>${p.ms.toFixed(2)} ms</td></tr>`,
    )
    .join('');

  benchOutput.innerHTML = `
    <p>Viewport: <strong>${w}×${h} CSS px @ ${dpr}x DPR</strong> (${Math.round(w * dpr)}×${Math.round(h * dpr)} backing px) · Per-layer compositing: <strong>${optCompositing.checked ? 'ON' : 'OFF'}</strong> · C2D pour cache: <strong>${optPourCache.checked ? 'ON' : 'OFF'}</strong> · GL2 bufferSubData: <strong>${optSubData.checked ? 'ON' : 'OFF'}</strong></p>
    <h4>Frame Times (avg / p95 / max ms — lower is better; 16.67 ms = 60 Hz)</h4>
    <table>
      <thead><tr><th>Workload</th><th>Canvas 2D (Path2D)</th><th>WebGL2 (2-shader, gl.finish)</th><th>Speedup (C2D / GL2)</th></tr></thead>
      <tbody>${htmlRows}</tbody>
    </table>
    <h4>One-Time Startup / Geometry Build</h4>
    <table>
      <thead><tr><th>Metric</th><th>Canvas 2D</th><th>WebGL2</th></tr></thead>
      <tbody>
        <tr><td>Path2D build / Shader compile</td><td>${c2d.initStats.pathBuildMs.toFixed(1)} ms</td><td>${gl2.initStats.shaderCompileMs.toFixed(1)} ms</td></tr>
        <tr><td>earcut triangulation (226,990 verts, 116 polys)</td><td>0.0 ms (evenodd native)</td><td>${gl2.initStats.earcutMs.toFixed(1)} ms (${gl2.initStats.triangleCount.toLocaleString()} tris)</td></tr>
        <tr><td>GPU VBO upload</td><td>—</td><td>${gl2.initStats.uploadMs.toFixed(1)} ms</td></tr>
      </tbody>
    </table>
    <h4>Largest Keyhole-Seam Polygons (earcut v3 latency)</h4>
    <table>
      <thead><tr><th>Polygon</th><th>Vertices</th><th>Triangles</th><th>earcut time</th></tr></thead>
      <tbody>${polyRows}</tbody>
    </table>
  `;

  // Also build copyable Markdown summary for Issue #222
  const mdLines = [
    `### Empirical Benchmark — \`combined_unit\` (${w}×${h} @ ${dpr}x DPR, compositing=${optCompositing.checked ? 'ON' : 'OFF'})`,
    '',
    '| Workload | Canvas 2D (avg / p95 / max) | WebGL2 (avg / p95 / max) | Ratio |',
    '| --- | ---: | ---: | ---: |',
    ...rows.map(
      ([label, a, b]) =>
        `| ${label} | ${fmt(a)} | ${fmt(b)} | ${(a.avg / Math.max(b.avg, 0.01)).toFixed(1)}× |`,
    ),
    '',
    `- **Canvas 2D Path2D build:** ${c2d.initStats.pathBuildMs.toFixed(1)} ms`,
    `- **WebGL2 shader compile:** ${gl2.initStats.shaderCompileMs.toFixed(1)} ms, **earcut (226,990 verts):** ${gl2.initStats.earcutMs.toFixed(1)} ms (${gl2.initStats.triangleCount.toLocaleString()} tris), **VBO upload:** ${gl2.initStats.uploadMs.toFixed(1)} ms`,
    ...gl2.initStats.topPolyTimings.map(
      (p) => `  - poly #${p.polyIndex} (${p.layerName}, ${p.verts.toLocaleString()} verts): ${p.ms.toFixed(2)} ms`,
    ),
  ];
  lastMarkdownReport = mdLines.join('\n');
  window.__BENCH_RESULTS__ = res;
}

btnBench.addEventListener('click', runBenchmarkSuite);
btnCloseDialog.addEventListener('click', () => benchDialog.close());
btnCopyMd.addEventListener('click', async () => {
  if (!lastMarkdownReport) return;
  await navigator.clipboard.writeText(lastMarkdownReport);
  btnCopyMd.textContent = 'Copied!';
  setTimeout(() => { btnCopyMd.textContent = 'Copy Markdown'; }, 1200);
});

// --- Boot ---
async function boot() {
  boardData = await loadCombinedUnit();
  const m = boardData.meta;
  boardSummaryEl.textContent = `${m.layers.length} layers · ${m.footprints_count} footprints · ${m.tracks_count.toLocaleString()} tracks · ${m.pads.length.toLocaleString()} pads · ${m.vias_count.toLocaleString()} vias · ${m.zone_polygons_count} zone polys (${m.zone_vertices_count.toLocaleString()} verts)`;

  vis.layers = m.layers.map(() => true);

  // Build preset buttons
  for (const [key, preset] of Object.entries(boardData.presets)) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.textContent = preset.label;
    btn.addEventListener('click', () => applyPreset(key));
    presetBarEl.appendChild(btn);
  }

  // Build layer toggles (top-to-bottom UI order, mapped to render_index)
  for (let i = m.layers.length - 1; i >= 0; i--) {
    const layer = m.layers[i];
    const label = document.createElement('label');
    const cb = document.createElement('input');
    cb.type = 'checkbox';
    cb.checked = true;
    cb.addEventListener('change', () => {
      vis.layers[layer.render_index] = cb.checked;
      requestRender();
    });
    const sw = document.createElement('span');
    sw.className = 'swatch';
    sw.style.background = layer.color;
    label.append(cb, sw, document.createTextNode(`${layer.name}`));
    layerTogglesEl.appendChild(label);
  }

  updateSwitcherLabel();
  mountVariant();
  applyPreset('fit');

  window.addEventListener('resize', resizePanes);
  // Expose helper for automated verification
  window.__PROTOTYPE__ = { applyPreset, setUrlVariant, runBenchmarkSuite };
}

boot().catch((err) => {
  boardSummaryEl.textContent = `Error: ${err.message}`;
  console.error(err);
});
