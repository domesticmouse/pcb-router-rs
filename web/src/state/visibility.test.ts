import { describe, expect, it } from 'vitest';
import type { LayerMeta } from '../renderer/types.ts';
import {
  OVERLAY_ITEMS,
  createVisibility,
  isLayerVisible,
  isMultiLayerPadVisible,
  toggleLayer,
  toggleLayerByIndex,
  toggleOverlay,
} from './visibility.ts';

const SAMPLE_LAYERS: readonly LayerMeta[] = [
  { id: 0, name: 'F.Cu', role: 'signal', color: '#ef4444' },
  { id: 1, name: 'In1.Cu', role: 'power', color: '#22c55e' },
  { id: 2, name: 'In2.Cu', role: 'signal', color: '#eab308' },
  { id: 3, name: 'B.Cu', role: 'signal', color: '#3b82f6' },
];

describe('LayerVisibility helpers', () => {
  it('exposes the 5 overlays in exact pcb-ui order', () => {
    expect(OVERLAY_ITEMS.map((item) => item.label)).toEqual([
      'Outline / Cutouts',
      'Pads',
      'Vias',
      'Keepouts',
      'Copper Pours',
    ]);
  });

  it('defaults all copper layers and all 5 overlays to visible', () => {
    const vis = createVisibility(SAMPLE_LAYERS);
    expect(vis).toEqual({
      layers: { 0: true, 1: true, 2: true, 3: true },
      outline: true,
      pads: true,
      vias: true,
      keepouts: true,
      pours: true,
    });
  });

  it('toggles individual layers immutably by id and by stackup index', () => {
    const initial = createVisibility(SAMPLE_LAYERS);
    const afterHide = toggleLayer(initial, 1);

    expect(isLayerVisible(initial, 1)).toBe(true);
    expect(isLayerVisible(afterHide, 1)).toBe(false);
    expect(isLayerVisible(afterHide, 0)).toBe(true);

    const afterIndexToggle = toggleLayerByIndex(afterHide, SAMPLE_LAYERS, 1);
    expect(isLayerVisible(afterIndexToggle, 1)).toBe(true);

    // Out-of-bounds index returns the same reference unchanged
    expect(toggleLayerByIndex(afterIndexToggle, SAMPLE_LAYERS, -1)).toBe(afterIndexToggle);
    expect(toggleLayerByIndex(afterIndexToggle, SAMPLE_LAYERS, 9)).toBe(afterIndexToggle);
  });

  it('toggles each structural overlay immutably', () => {
    const initial = createVisibility(SAMPLE_LAYERS);
    const hiddenPads = toggleOverlay(initial, 'pads');
    expect(initial.pads).toBe(true);
    expect(hiddenPads.pads).toBe(false);
    expect(hiddenPads.vias).toBe(true);

    const hiddenPours = toggleOverlay(hiddenPads, 'pours');
    expect(hiddenPours.pours).toBe(false);
    expect(hiddenPours.pads).toBe(false);
  });

  it('shows multiLayerPads iff pads overlay is on and at least one layer in its LayerSet is visible', () => {
    const allOn = createVisibility(SAMPLE_LAYERS);
    expect(isMultiLayerPadVisible(allOn, [0, 3])).toBe(true);
    expect(isMultiLayerPadVisible(allOn, [])).toBe(false);

    // Hide layer 0 -> still visible because layer 3 is visible
    const layer0Hidden = toggleLayer(allOn, 0);
    expect(isMultiLayerPadVisible(layer0Hidden, [0, 3])).toBe(true);

    // Hide layer 3 too -> now hidden because no layer in [0, 3] is visible
    const bothHidden = toggleLayer(layer0Hidden, 3);
    expect(isMultiLayerPadVisible(bothHidden, [0, 3])).toBe(false);
    // Unrelated layer bucket [1, 2] remains visible
    expect(isMultiLayerPadVisible(bothHidden, [1, 2])).toBe(true);

    // Pads overlay off hides multiLayerPads even when all copper layers are visible
    const padsOff = toggleOverlay(allOn, 'pads');
    expect(isMultiLayerPadVisible(padsOff, [0, 3])).toBe(false);
  });
});
