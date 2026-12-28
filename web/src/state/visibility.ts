import type { LayerMeta, LayerVisibility } from '../renderer/types.ts';

export type OverlayKey = 'outline' | 'pads' | 'vias' | 'keepouts' | 'pours';

export interface OverlayDescriptor {
  readonly key: OverlayKey;
  readonly label: string;
}

/**
 * Structural overlays in exact `pcb-ui` sidebar order.
 */
export const OVERLAY_ITEMS: readonly OverlayDescriptor[] = [
  { key: 'outline', label: 'Outline / Cutouts' },
  { key: 'pads', label: 'Pads' },
  { key: 'vias', label: 'Vias' },
  { key: 'keepouts', label: 'Keepouts' },
  { key: 'pours', label: 'Copper Pours' },
];

/**
 * Create default all-visible `LayerVisibility` for the given copper stackup.
 */
export function createVisibility(layers: readonly LayerMeta[]): LayerVisibility {
  const layerMap: Record<number, boolean> = {};
  for (const layer of layers) {
    layerMap[layer.id] = true;
  }
  return {
    layers: layerMap,
    outline: true,
    pads: true,
    vias: true,
    keepouts: true,
    pours: true,
  };
}

/**
 * Check whether copper layer `layerId` is visible (defaults to `true` if absent).
 */
export function isLayerVisible(visibility: LayerVisibility, layerId: number): boolean {
  return visibility.layers[layerId] ?? true;
}

/**
 * Return a new `LayerVisibility` with copper layer `layerId` toggled.
 */
export function toggleLayer(visibility: LayerVisibility, layerId: number): LayerVisibility {
  const next = !isLayerVisible(visibility, layerId);
  return {
    ...visibility,
    layers: {
      ...visibility.layers,
      [layerId]: next,
    },
  };
}

/**
 * Return a new `LayerVisibility` toggling the copper layer at stackup `index` (`0`-based).
 * Returns `visibility` unchanged if `index` is out of range.
 */
export function toggleLayerByIndex(
  visibility: LayerVisibility,
  layers: readonly LayerMeta[],
  index: number,
): LayerVisibility {
  if (index < 0 || index >= layers.length) {
    return visibility;
  }
  const layer = layers[index];
  if (!layer) {
    return visibility;
  }
  return toggleLayer(visibility, layer.id);
}

/**
 * Return a new `LayerVisibility` with the specified structural overlay toggled.
 */
export function toggleOverlay(visibility: LayerVisibility, key: OverlayKey): LayerVisibility {
  return {
    ...visibility,
    [key]: !visibility[key],
  };
}

/**
 * `multiLayerPads` (`LayerSet::Some`) are visible iff the `Pads` overlay is enabled AND at least
 * one copper layer in `layerIds` is currently visible.
 */
export function isMultiLayerPadVisible(
  visibility: LayerVisibility,
  layerIds: readonly number[],
): boolean {
  if (!visibility.pads || layerIds.length === 0) {
    return false;
  }
  return layerIds.some((id) => isLayerVisible(visibility, id));
}
