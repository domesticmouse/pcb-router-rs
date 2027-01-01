import type { EventMeta } from '../worker/protocol.ts';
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

/**
 * Thrown when a WASM->TS JSON metadata payload or its accompanying binary buffer ranges violate
 * the wire protocol contract. Mapped to `kind: 'internal'` by `classifyWorkerError`.
 */
export class ProtocolDecodeError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'ProtocolDecodeError';
  }
}

export interface StaticBoardMeta {
  readonly boardName: string;
  readonly originNm: readonly [number, number];
  readonly outlineNm: RectNm;
  readonly layers: readonly LayerMeta[];
  readonly substrate: IndexRange;
  readonly cutouts: IndexRange;
  readonly keepoutFills: IndexRange;
  readonly outlineStrokes: InstanceRange;
  readonly cutoutStrokes: InstanceRange;
  readonly keepoutStrokes: InstanceRange;
  readonly smdPadsByLayer: readonly LayerInstanceRange[];
  readonly thtPads: InstanceRange;
  readonly multiLayerPads: readonly MultiLayerInstanceRange[];
  readonly padDrills: PadDrillRanges;
}

export interface DynamicFrameMeta {
  readonly frameIndex: number;
  readonly pourRevision: number;
  readonly trackRanges: readonly LayerInstanceRange[];
  readonly outerRange: InstanceRange;
  readonly drillRange: InstanceRange;
  readonly poursChanged: boolean;
  readonly pourRanges: readonly LayerIndexRange[] | null;
}

export interface ProgressMeta {
  readonly totalEvents: number;
  readonly activePhase: string;
  readonly elapsedMs: number;
  readonly eventMeta: EventMeta;
  readonly evictedCount: number;
}

export interface RunCompleteMeta {
  readonly totalEvents: number;
  readonly elapsedMs: number;
  readonly eventMeta: EventMeta;
  readonly evictedCount: number;
}

function parseJsonObject(json: string, context: string): Record<string, unknown> {
  let parsed: unknown;
  try {
    parsed = JSON.parse(json);
  } catch (err) {
    const detail = err instanceof Error ? err.message : String(err);
    throw new ProtocolDecodeError(`Invalid JSON in ${context}: ${detail}`);
  }
  return expectRecord(parsed, context);
}

function expectRecord(value: unknown, path: string): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) {
    throw new ProtocolDecodeError(`Expected object at "${path}"`);
  }
  return value as Record<string, unknown>;
}

function expectArray(value: unknown, path: string): unknown[] {
  if (!Array.isArray(value)) {
    throw new ProtocolDecodeError(`Expected array at "${path}"`);
  }
  return value;
}

function expectString(value: unknown, path: string): string {
  if (typeof value !== 'string') {
    throw new ProtocolDecodeError(`Expected string at "${path}"`);
  }
  return value;
}

function expectBoolean(value: unknown, path: string): boolean {
  if (typeof value !== 'boolean') {
    throw new ProtocolDecodeError(`Expected boolean at "${path}"`);
  }
  return value;
}

function expectNonNegFiniteNumber(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < 0) {
    throw new ProtocolDecodeError(`Expected non-negative finite number at "${path}"`);
  }
  return value;
}

function expectSafeInt(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isSafeInteger(value)) {
    throw new ProtocolDecodeError(`Expected safe integer at "${path}"`);
  }
  return value;
}

function expectNonNegInt(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isSafeInteger(value) || value < 0) {
    throw new ProtocolDecodeError(`Expected non-negative integer at "${path}"`);
  }
  return value;
}

function decodeRectNm(value: unknown, path: string): RectNm {
  const obj = expectRecord(value, path);
  return {
    minX: expectSafeInt(obj.minX, `${path}.minX`),
    minY: expectSafeInt(obj.minY, `${path}.minY`),
    maxX: expectSafeInt(obj.maxX, `${path}.maxX`),
    maxY: expectSafeInt(obj.maxY, `${path}.maxY`),
  };
}

function decodeLayerMeta(value: unknown, path: string): LayerMeta {
  const obj = expectRecord(value, path);
  return {
    id: expectNonNegInt(obj.id, `${path}.id`),
    name: expectString(obj.name, `${path}.name`),
    role: expectString(obj.role, `${path}.role`),
    color: expectString(obj.color, `${path}.color`),
  };
}

function decodeIndexRange(value: unknown, path: string): IndexRange {
  const obj = expectRecord(value, path);
  return {
    indexOffset: expectNonNegInt(obj.indexOffset, `${path}.indexOffset`),
    indexCount: expectNonNegInt(obj.indexCount, `${path}.indexCount`),
  };
}

function decodeLayerIndexRange(value: unknown, path: string): LayerIndexRange {
  const obj = expectRecord(value, path);
  return {
    layerId: expectNonNegInt(obj.layerId, `${path}.layerId`),
    indexOffset: expectNonNegInt(obj.indexOffset, `${path}.indexOffset`),
    indexCount: expectNonNegInt(obj.indexCount, `${path}.indexCount`),
  };
}

function decodeInstanceRange(value: unknown, path: string): InstanceRange {
  const obj = expectRecord(value, path);
  return {
    offset: expectNonNegInt(obj.offset, `${path}.offset`),
    count: expectNonNegInt(obj.count, `${path}.count`),
  };
}

function decodeLayerInstanceRange(value: unknown, path: string): LayerInstanceRange {
  const obj = expectRecord(value, path);
  return {
    layerId: expectNonNegInt(obj.layerId, `${path}.layerId`),
    offset: expectNonNegInt(obj.offset, `${path}.offset`),
    count: expectNonNegInt(obj.count, `${path}.count`),
  };
}

function decodeMultiLayerInstanceRange(value: unknown, path: string): MultiLayerInstanceRange {
  const obj = expectRecord(value, path);
  const rawIds = expectArray(obj.layerIds, `${path}.layerIds`);
  const layerIds = rawIds.map((id, i) => expectNonNegInt(id, `${path}.layerIds[${i}]`));
  return {
    layerIds,
    offset: expectNonNegInt(obj.offset, `${path}.offset`),
    count: expectNonNegInt(obj.count, `${path}.count`),
  };
}

function decodePadDrillRanges(value: unknown, path: string): PadDrillRanges {
  const obj = expectRecord(value, path);
  return {
    all: decodeInstanceRange(obj.all, `${path}.all`),
    byLayer: expectArray(obj.byLayer, `${path}.byLayer`).map((item, i) =>
      decodeLayerInstanceRange(item, `${path}.byLayer[${i}]`),
    ),
    multiLayer: expectArray(obj.multiLayer, `${path}.multiLayer`).map((item, i) =>
      decodeMultiLayerInstanceRange(item, `${path}.multiLayer[${i}]`),
    ),
  };
}

function decodeEventMetaObject(value: unknown, path: string): EventMeta {
  const obj = expectRecord(value, path);
  const iteration =
    obj.iteration === null ? null : expectNonNegInt(obj.iteration, `${path}.iteration`);
  return {
    index: expectNonNegInt(obj.index, `${path}.index`),
    phase: expectString(obj.phase, `${path}.phase`),
    iteration,
    kind: expectString(obj.kind, `${path}.kind`),
    label: expectString(obj.label, `${path}.label`),
  };
}

/**
 * Parse and validate an `EventMeta` JSON payload from WASM.
 */
export function decodeEventMeta(json: string): EventMeta {
  return decodeEventMetaObject(parseJsonObject(json, 'EventMeta'), 'EventMeta');
}

/**
 * Parse and validate a `ProgressMeta` JSON payload from WASM.
 */
export function decodeProgressMeta(json: string): ProgressMeta {
  const obj = parseJsonObject(json, 'ProgressMeta');
  return {
    totalEvents: expectNonNegInt(obj.totalEvents, 'ProgressMeta.totalEvents'),
    activePhase: expectString(obj.activePhase, 'ProgressMeta.activePhase'),
    elapsedMs: expectNonNegFiniteNumber(obj.elapsedMs, 'ProgressMeta.elapsedMs'),
    eventMeta: decodeEventMetaObject(obj.eventMeta, 'ProgressMeta.eventMeta'),
    evictedCount: expectNonNegInt(obj.evictedCount, 'ProgressMeta.evictedCount'),
  };
}

/**
 * Parse and validate a `RunCompleteMeta` JSON payload from WASM.
 */
export function decodeRunCompleteMeta(json: string): RunCompleteMeta {
  const obj = parseJsonObject(json, 'RunCompleteMeta');
  return {
    totalEvents: expectNonNegInt(obj.totalEvents, 'RunCompleteMeta.totalEvents'),
    elapsedMs: expectNonNegFiniteNumber(obj.elapsedMs, 'RunCompleteMeta.elapsedMs'),
    eventMeta: decodeEventMetaObject(obj.eventMeta, 'RunCompleteMeta.eventMeta'),
    evictedCount: expectNonNegInt(obj.evictedCount, 'RunCompleteMeta.evictedCount'),
  };
}

/**
 * Parse and validate a `StaticBoardMeta` JSON payload from WASM.
 */
export function decodeStaticBoardMeta(json: string): StaticBoardMeta {
  const obj = parseJsonObject(json, 'StaticBoardMeta');
  const rawOrigin = expectArray(obj.originNm, 'StaticBoardMeta.originNm');
  if (rawOrigin.length !== 2) {
    throw new ProtocolDecodeError(
      `Expected 2-element tuple at "StaticBoardMeta.originNm", got length ${rawOrigin.length}`,
    );
  }
  const originNm: readonly [number, number] = [
    expectSafeInt(rawOrigin[0], 'StaticBoardMeta.originNm[0]'),
    expectSafeInt(rawOrigin[1], 'StaticBoardMeta.originNm[1]'),
  ];

  return {
    boardName: expectString(obj.boardName, 'StaticBoardMeta.boardName'),
    originNm,
    outlineNm: decodeRectNm(obj.outlineNm, 'StaticBoardMeta.outlineNm'),
    layers: expectArray(obj.layers, 'StaticBoardMeta.layers').map((item, i) =>
      decodeLayerMeta(item, `StaticBoardMeta.layers[${i}]`),
    ),
    substrate: decodeIndexRange(obj.substrate, 'StaticBoardMeta.substrate'),
    cutouts: decodeIndexRange(obj.cutouts, 'StaticBoardMeta.cutouts'),
    keepoutFills: decodeIndexRange(obj.keepoutFills, 'StaticBoardMeta.keepoutFills'),
    outlineStrokes: decodeInstanceRange(obj.outlineStrokes, 'StaticBoardMeta.outlineStrokes'),
    cutoutStrokes: decodeInstanceRange(obj.cutoutStrokes, 'StaticBoardMeta.cutoutStrokes'),
    keepoutStrokes: decodeInstanceRange(obj.keepoutStrokes, 'StaticBoardMeta.keepoutStrokes'),
    smdPadsByLayer: expectArray(obj.smdPadsByLayer, 'StaticBoardMeta.smdPadsByLayer').map(
      (item, i) => decodeLayerInstanceRange(item, `StaticBoardMeta.smdPadsByLayer[${i}]`),
    ),
    thtPads: decodeInstanceRange(obj.thtPads, 'StaticBoardMeta.thtPads'),
    multiLayerPads: expectArray(obj.multiLayerPads, 'StaticBoardMeta.multiLayerPads').map(
      (item, i) => decodeMultiLayerInstanceRange(item, `StaticBoardMeta.multiLayerPads[${i}]`),
    ),
    padDrills: decodePadDrillRanges(obj.padDrills, 'StaticBoardMeta.padDrills'),
  };
}

/**
 * Parse and validate a `DynamicFrameMeta` JSON payload from WASM.
 */
export function decodeDynamicFrameMeta(json: string): DynamicFrameMeta {
  const obj = parseJsonObject(json, 'DynamicFrameMeta');
  const poursChanged = expectBoolean(obj.poursChanged, 'DynamicFrameMeta.poursChanged');
  const pourRanges =
    obj.pourRanges === null
      ? null
      : expectArray(obj.pourRanges, 'DynamicFrameMeta.pourRanges').map((item, i) =>
          decodeLayerIndexRange(item, `DynamicFrameMeta.pourRanges[${i}]`),
        );

  if (!poursChanged && pourRanges !== null) {
    throw new ProtocolDecodeError(
      'Invalid DynamicFrameMeta: poursChanged is false but pourRanges is non-null',
    );
  }

  return {
    frameIndex: expectNonNegInt(obj.frameIndex, 'DynamicFrameMeta.frameIndex'),
    pourRevision: expectNonNegInt(obj.pourRevision, 'DynamicFrameMeta.pourRevision'),
    trackRanges: expectArray(obj.trackRanges, 'DynamicFrameMeta.trackRanges').map((item, i) =>
      decodeLayerInstanceRange(item, `DynamicFrameMeta.trackRanges[${i}]`),
    ),
    outerRange: decodeInstanceRange(obj.outerRange, 'DynamicFrameMeta.outerRange'),
    drillRange: decodeInstanceRange(obj.drillRange, 'DynamicFrameMeta.drillRange'),
    poursChanged,
    pourRanges,
  };
}

function validateIndexRange(name: string, range: IndexRange, indexLength: number): void {
  if (
    !Number.isInteger(range.indexOffset) ||
    !Number.isInteger(range.indexCount) ||
    range.indexOffset < 0 ||
    range.indexCount < 0 ||
    range.indexOffset + range.indexCount > indexLength
  ) {
    throw new ProtocolDecodeError(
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
    throw new ProtocolDecodeError(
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
  const meta = decodeStaticBoardMeta(metaJson);

  if (polyVertices.length % 2 !== 0) {
    throw new ProtocolDecodeError(
      `Invalid polyVertices length (${polyVertices.length}): must be even`,
    );
  }
  if (sdfInstances.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new ProtocolDecodeError(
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
  const meta = decodeDynamicFrameMeta(metaJson);

  if (tracksBuffer.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new ProtocolDecodeError(
      `Invalid tracksBuffer length (${tracksBuffer.length}): must be a multiple of ${SDF_INSTANCE_STRIDE}`,
    );
  }
  if (viasBuffer.length % SDF_INSTANCE_STRIDE !== 0) {
    throw new ProtocolDecodeError(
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
      throw new ProtocolDecodeError(
        'poursChanged is true with non-null pourRanges, but pour buffers are absent',
      );
    }
    if (pourVertices.length % 2 !== 0) {
      throw new ProtocolDecodeError(
        `Invalid pourVertices length (${pourVertices.length}): must be even`,
      );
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
