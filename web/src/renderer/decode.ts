import type {
  DynamicFrameScene,
  IndexRange,
  InstanceRange,
  LayerIndexRange,
  LayerInstanceRange,
  LayerMeta,
  MultiLayerInstanceRange,
  PadDrillRanges,
  PourMeshData,
  RectNm,
  StaticBoardScene,
} from './types.ts';

/** Number of `f32` values per universal `32 B` SDF instance (matches `crates/pcb-wasm`). */
export const SDF_INSTANCE_STRIDE = 8;

interface RawStaticBoardMeta {
  boardName: string;
  originNm: [number, number];
  outlineNm: RectNm;
  layers: LayerMeta[];
  substrate: IndexRange;
  cutouts: IndexRange;
  keepoutFills: IndexRange;
  outlineStrokes: InstanceRange;
  cutoutStrokes: InstanceRange;
  keepoutStrokes: InstanceRange;
  smdPadsByLayer: LayerInstanceRange[];
  thtPads: InstanceRange;
  multiLayerPads: MultiLayerInstanceRange[];
  padDrills: PadDrillRanges;
}

interface RawDynamicFrameMeta {
  frameIndex: number;
  pourRevision: number;
  trackRanges: LayerInstanceRange[];
  outerRange: InstanceRange;
  drillRange: InstanceRange;
  poursChanged: boolean;
  pourRanges: LayerIndexRange[] | null;
}

function validateIndexRange(name: string, range: IndexRange, indexLength: number): void {
  if (
    !Number.isInteger(range.indexOffset) ||
    !Number.isInteger(range.indexCount) ||
    range.indexOffset < 0 ||
    range.indexCount < 0 ||
    range.indexOffset + range.indexCount > indexLength
  ) {
    throw new Error(
      `Invalid POLY index range "${name}": offset=${range.indexOffset}, count=${range.indexCount}, bufferLength=${indexLength}`,
    );
  }
}

function validateInstanceRange(name: string, range: InstanceRange, instanceCount: number): void {
  if (
    !Number.isInteger(range.offset) ||
    !Number.isInteger(range.count) ||
    range.offset < 0 ||
    range.count < 0 ||
    range.offset + range.count > instanceCount
  ) {
    throw new Error(
      `Invalid SDF instance range "${name}": offset=${range.offset}, count=${range.count}, bufferInstances=${instanceCount}`,
    );
  }
}

/**
 * Parse `EncodedStaticBoard.meta_json()` and validate every POLY/SDF buffer range against
 * the accompanying typed arrays.
 */
export function decodeStaticBoardScene(
  metaJson: string,
  polyVertices: Float32Array,
  polyIndices: Uint32Array,
  sdfInstances: Float32Array,
): StaticBoardScene {
  const meta = JSON.parse(metaJson) as RawStaticBoardMeta;

  if (polyVertices.length % 2 !== 0) {
    throw new Error(`Invalid polyVertices length (${polyVertices.length}): must be even`);
  }
  if (sdfInstances.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new Error(
      `Invalid sdfInstances length (${sdfInstances.length}): must be a multiple of ${SDF_INSTANCE_STRIDE}`,
    );
  }

  const indexLen = polyIndices.length;
  const instanceCount = sdfInstances.length / SDF_INSTANCE_STRIDE;

  validateIndexRange('substrate', meta.substrate, indexLen);
  validateIndexRange('cutouts', meta.cutouts, indexLen);
  validateIndexRange('keepoutFills', meta.keepoutFills, indexLen);

  validateInstanceRange('outlineStrokes', meta.outlineStrokes, instanceCount);
  validateInstanceRange('cutoutStrokes', meta.cutoutStrokes, instanceCount);
  validateInstanceRange('keepoutStrokes', meta.keepoutStrokes, instanceCount);
  validateInstanceRange('thtPads', meta.thtPads, instanceCount);
  validateInstanceRange('padDrills.all', meta.padDrills.all, instanceCount);

  for (const r of meta.smdPadsByLayer) {
    validateInstanceRange(`smdPadsByLayer[${r.layerId}]`, r, instanceCount);
  }
  for (const r of meta.multiLayerPads) {
    validateInstanceRange(`multiLayerPads[${r.layerIds.join(',')}]`, r, instanceCount);
  }
  for (const r of meta.padDrills.byLayer) {
    validateInstanceRange(`padDrills.byLayer[${r.layerId}]`, r, instanceCount);
  }
  for (const r of meta.padDrills.multiLayer) {
    validateInstanceRange(`padDrills.multiLayer[${r.layerIds.join(',')}]`, r, instanceCount);
  }

  return {
    boardName: meta.boardName,
    originNm: meta.originNm,
    outlineNm: meta.outlineNm,
    layers: meta.layers,
    polyVertices,
    polyIndices,
    substrate: meta.substrate,
    cutouts: meta.cutouts,
    keepoutFills: meta.keepoutFills,
    sdfInstances,
    outlineStrokes: meta.outlineStrokes,
    cutoutStrokes: meta.cutoutStrokes,
    keepoutStrokes: meta.keepoutStrokes,
    smdPadsByLayer: meta.smdPadsByLayer,
    thtPads: meta.thtPads,
    multiLayerPads: meta.multiLayerPads,
    padDrills: meta.padDrills,
  };
}

/**
 * Parse `EncodedFrame.meta_json()` and validate every track, via, and pour buffer range against
 * the accompanying typed arrays.
 */
export function decodeDynamicFrameScene(
  metaJson: string,
  tracksBuffer: Float32Array,
  viasBuffer: Float32Array,
  pourVertices: Float32Array | undefined,
  pourIndices: Uint32Array | undefined,
): DynamicFrameScene {
  const meta = JSON.parse(metaJson) as RawDynamicFrameMeta;

  if (tracksBuffer.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new Error(
      `Invalid tracksBuffer length (${tracksBuffer.length}): must be a multiple of ${SDF_INSTANCE_STRIDE}`,
    );
  }
  if (viasBuffer.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new Error(
      `Invalid viasBuffer length (${viasBuffer.length}): must be a multiple of ${SDF_INSTANCE_STRIDE}`,
    );
  }

  const trackCount = tracksBuffer.length / SDF_INSTANCE_STRIDE;
  const viaCount = viasBuffer.length / SDF_INSTANCE_STRIDE;

  for (const r of meta.trackRanges) {
    validateInstanceRange(`trackRanges[${r.layerId}]`, r, trackCount);
  }
  validateInstanceRange('outerRange', meta.outerRange, viaCount);
  validateInstanceRange('drillRange', meta.drillRange, viaCount);

  let pours: PourMeshData | null | undefined;
  if (!meta.poursChanged) {
    pours = undefined;
  } else if (meta.pourRanges === null) {
    pours = null;
  } else {
    if (!pourVertices || !pourIndices) {
      throw new Error('poursChanged is true with non-null pourRanges, but pour buffers are absent');
    }
    if (pourVertices.length % 2 !== 0) {
      throw new Error(`Invalid pourVertices length (${pourVertices.length}): must be even`);
    }
    for (const r of meta.pourRanges) {
      validateIndexRange(`pourRanges[${r.layerId}]`, r, pourIndices.length);
    }
    pours = {
      vertices: pourVertices,
      indices: pourIndices,
      ranges: meta.pourRanges,
    };
  }

  return {
    frameIndex: meta.frameIndex,
    pourRevision: meta.pourRevision,
    tracksBuffer,
    trackRanges: meta.trackRanges,
    viasBuffer,
    outerRange: meta.outerRange,
    drillRange: meta.drillRange,
    pours,
  };
}
