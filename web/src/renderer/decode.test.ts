import { describe, expect, it } from 'vitest';
import {
  ProtocolDecodeError,
  SDF_INSTANCE_STRIDE,
  decodeDynamicFrameMeta,
  decodeDynamicFrameScene,
  decodeEventMeta,
  decodeProgressMeta,
  decodeRunCompleteMeta,
  decodeStaticBoardMeta,
  decodeStaticBoardScene,
} from './decode.ts';

function validStaticMetaObject(): Record<string, unknown> {
  return {
    boardName: 'kick_drum',
    originNm: [10_000_000, 20_000_000],
    outlineNm: { minX: 0, minY: 0, maxX: 20_000_000, maxY: 40_000_000 },
    layers: [
      { id: 0, name: 'F.Cu', role: 'signal', color: '#ef4444' },
      { id: 1, name: 'B.Cu', role: 'signal', color: '#3b82f6' },
    ],
    substrate: { indexOffset: 0, indexCount: 6 },
    cutouts: { indexOffset: 6, indexCount: 0 },
    keepoutFills: { indexOffset: 6, indexCount: 3 },
    outlineStrokes: { offset: 0, count: 4 },
    cutoutStrokes: { offset: 4, count: 0 },
    keepoutStrokes: { offset: 4, count: 1 },
    smdPadsByLayer: [{ layerId: 0, offset: 5, count: 2 }],
    thtPads: { offset: 7, count: 1 },
    multiLayerPads: [{ layerIds: [0, 1], offset: 8, count: 1 }],
    padDrills: {
      all: { offset: 9, count: 1 },
      byLayer: [{ layerId: 0, offset: 10, count: 1 }],
      multiLayer: [{ layerIds: [0, 1], offset: 11, count: 1 }],
    },
  };
}

function validStaticMetaJson(): string {
  return JSON.stringify(validStaticMetaObject());
}

function validEventMetaObject(): Record<string, unknown> {
  return {
    index: 4,
    phase: 'Signal Routing',
    iteration: 2,
    kind: 'NetRouted',
    label: 'Signal Routing · Iter 2 · Routed GND',
  };
}

describe('decodeEventMeta', () => {
  it('decodes valid EventMeta with numeric and null iteration', () => {
    expect(decodeEventMeta(JSON.stringify(validEventMetaObject()))).toEqual(validEventMetaObject());

    const nullIter = { ...validEventMetaObject(), iteration: null };
    expect(decodeEventMeta(JSON.stringify(nullIter))).toEqual(nullIter);
  });

  it('rejects malformed JSON and invalid field types with ProtocolDecodeError', () => {
    expect(() => decodeEventMeta('{bad json')).toThrow(ProtocolDecodeError);
    expect(() => decodeEventMeta('[]')).toThrow(ProtocolDecodeError);
    expect(() => decodeEventMeta(JSON.stringify({ ...validEventMetaObject(), index: -1 }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() =>
      decodeEventMeta(JSON.stringify({ ...validEventMetaObject(), iteration: '2' })),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeEventMeta(JSON.stringify({ ...validEventMetaObject(), label: 123 })),
    ).toThrow(ProtocolDecodeError);
  });
});

describe('decodeProgressMeta', () => {
  it('decodes valid ProgressMeta', () => {
    const raw = {
      totalEvents: 10,
      activePhase: 'Signal Routing',
      elapsedMs: 42.5,
      eventMeta: validEventMetaObject(),
      evictedCount: 0,
    };
    expect(decodeProgressMeta(JSON.stringify(raw))).toEqual(raw);
  });

  it('rejects missing or invalid fields with ProtocolDecodeError', () => {
    const base = {
      totalEvents: 10,
      activePhase: 'Signal Routing',
      elapsedMs: 42.5,
      eventMeta: validEventMetaObject(),
      evictedCount: 0,
    };
    expect(() => decodeProgressMeta('null')).toThrow(ProtocolDecodeError);
    expect(() => decodeProgressMeta(JSON.stringify({ ...base, elapsedMs: -1 }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() => decodeProgressMeta(JSON.stringify({ ...base, activePhase: 5 }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() => decodeProgressMeta(JSON.stringify({ ...base, evictedCount: '0' }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() => decodeProgressMeta(JSON.stringify({ ...base, eventMeta: {} }))).toThrow(
      ProtocolDecodeError,
    );
  });
});

describe('decodeRunCompleteMeta', () => {
  it('decodes valid RunCompleteMeta', () => {
    const raw = {
      totalEvents: 25,
      elapsedMs: 123.45,
      eventMeta: validEventMetaObject(),
      evictedCount: 3,
    };
    expect(decodeRunCompleteMeta(JSON.stringify(raw))).toEqual(raw);
  });

  it('rejects missing or invalid fields with ProtocolDecodeError', () => {
    const base = {
      totalEvents: 25,
      elapsedMs: 123.45,
      eventMeta: validEventMetaObject(),
      evictedCount: 3,
    };
    expect(() => decodeRunCompleteMeta('"string"')).toThrow(ProtocolDecodeError);
    expect(() => decodeRunCompleteMeta(JSON.stringify({ ...base, totalEvents: 1.5 }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() => decodeRunCompleteMeta(JSON.stringify({ ...base, elapsedMs: null }))).toThrow(
      ProtocolDecodeError,
    );
    expect(() =>
      decodeRunCompleteMeta(JSON.stringify({ ...base, eventMeta: { index: 'bad' } })),
    ).toThrow(ProtocolDecodeError);
  });
});

describe('decodeStaticBoardScene', () => {
  it('decodes valid static board metadata and typed-array buffers', () => {
    const polyVertices = new Float32Array(12); // 6 vertices
    const polyIndices = new Uint32Array([0, 1, 2, 0, 2, 3, 3, 4, 5]); // 9 indices
    const sdfInstances = new Float32Array(12 * SDF_INSTANCE_STRIDE);

    const scene = decodeStaticBoardScene(
      validStaticMetaJson(),
      polyVertices,
      polyIndices,
      sdfInstances,
    );

    expect(scene.boardName).toBe('kick_drum');
    expect(scene.originNm).toEqual([10_000_000, 20_000_000]);
    expect(scene.layers).toHaveLength(2);
    expect(scene.substrate).toEqual({ indexOffset: 0, indexCount: 6 });
    expect(scene.smdPadsByLayer).toEqual([{ layerId: 0, offset: 5, count: 2 }]);
    expect(scene.multiLayerPads).toEqual([{ layerIds: [0, 1], offset: 8, count: 1 }]);
    expect(scene.padDrills).toEqual({
      all: { offset: 9, count: 1 },
      byLayer: [{ layerId: 0, offset: 10, count: 1 }],
      multiLayer: [{ layerIds: [0, 1], offset: 11, count: 1 }],
    });
    expect(scene.polyVertices).toBe(polyVertices);
    expect(scene.polyIndices).toBe(polyIndices);
    expect(scene.sdfInstances).toBe(sdfInstances);
  });

  it('rejects malformed StaticBoardMeta JSON fields with ProtocolDecodeError', () => {
    expect(() => decodeStaticBoardMeta('not-json')).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardMeta(JSON.stringify({ ...validStaticMetaObject(), boardName: 42 })),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardMeta(JSON.stringify({ ...validStaticMetaObject(), originNm: [1] })),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardMeta(
        JSON.stringify({ ...validStaticMetaObject(), outlineNm: { minX: '0' } }),
      ),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardMeta(
        JSON.stringify({ ...validStaticMetaObject(), layers: [{ id: 0, name: 'F.Cu' }] }),
      ),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardMeta(
        JSON.stringify({
          ...validStaticMetaObject(),
          multiLayerPads: [{ layerIds: ['0'], offset: 0, count: 0 }],
        }),
      ),
    ).toThrow(ProtocolDecodeError);
  });

  it('rejects out-of-bounds POLY index ranges with ProtocolDecodeError', () => {
    const polyVertices = new Float32Array(8);
    const polyIndices = new Uint32Array(5); // shorter than substrate.indexCount (6)
    const sdfInstances = new Float32Array(12 * SDF_INSTANCE_STRIDE);

    expect(() =>
      decodeStaticBoardScene(validStaticMetaJson(), polyVertices, polyIndices, sdfInstances),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardScene(validStaticMetaJson(), polyVertices, polyIndices, sdfInstances),
    ).toThrow(/substrate/i);
  });

  it('rejects misaligned buffers with ProtocolDecodeError', () => {
    const polyIndices = new Uint32Array(9);
    const sdfInstances = new Float32Array(12 * SDF_INSTANCE_STRIDE);
    expect(() =>
      decodeStaticBoardScene(validStaticMetaJson(), new Float32Array(3), polyIndices, sdfInstances),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeStaticBoardScene(
        validStaticMetaJson(),
        new Float32Array(12),
        polyIndices,
        new Float32Array(7),
      ),
    ).toThrow(ProtocolDecodeError);
  });

  it('rejects out-of-bounds SDF instance ranges across padDrills buckets', () => {
    const polyVertices = new Float32Array(12);
    const polyIndices = new Uint32Array(9);

    // Missing padDrills.all (offset 9, count 1)
    expect(() =>
      decodeStaticBoardScene(
        validStaticMetaJson(),
        polyVertices,
        polyIndices,
        new Float32Array(9 * SDF_INSTANCE_STRIDE),
      ),
    ).toThrow(/padDrills\.all/i);

    // Missing padDrills.byLayer (offset 10, count 1)
    expect(() =>
      decodeStaticBoardScene(
        validStaticMetaJson(),
        polyVertices,
        polyIndices,
        new Float32Array(10 * SDF_INSTANCE_STRIDE),
      ),
    ).toThrow(/padDrills\.byLayer/i);

    // Missing padDrills.multiLayer (offset 11, count 1)
    expect(() =>
      decodeStaticBoardScene(
        validStaticMetaJson(),
        polyVertices,
        polyIndices,
        new Float32Array(11 * SDF_INSTANCE_STRIDE),
      ),
    ).toThrow(/padDrills\.multiLayer/i);
  });
});

describe('decodeDynamicFrameScene', () => {
  it('decodes tri-state pour payloads (Updated, Unchanged, Cleared)', () => {
    const tracks = new Float32Array(2 * SDF_INSTANCE_STRIDE);
    const vias = new Float32Array(2 * SDF_INSTANCE_STRIDE);
    const pourVerts = new Float32Array(6);
    const pourIdx = new Uint32Array([0, 1, 2]);

    const updatedMeta = JSON.stringify({
      frameIndex: 0,
      pourRevision: 1,
      trackRanges: [{ layerId: 0, offset: 0, count: 2 }],
      outerRange: { offset: 0, count: 1 },
      drillRange: { offset: 1, count: 1 },
      poursChanged: true,
      pourRanges: [{ layerId: 1, indexOffset: 0, indexCount: 3 }],
    });
    const updated = decodeDynamicFrameScene(updatedMeta, tracks, vias, pourVerts, pourIdx);
    expect(updated.pours).toEqual({
      vertices: pourVerts,
      indices: pourIdx,
      ranges: [{ layerId: 1, indexOffset: 0, indexCount: 3 }],
    });

    const unchangedMeta = JSON.stringify({
      frameIndex: 1,
      pourRevision: 1,
      trackRanges: [],
      outerRange: { offset: 0, count: 0 },
      drillRange: { offset: 0, count: 0 },
      poursChanged: false,
      pourRanges: null,
    });
    const unchanged = decodeDynamicFrameScene(unchangedMeta, tracks, vias, undefined, undefined);
    expect(unchanged.pours).toBeUndefined();

    const clearedMeta = JSON.stringify({
      frameIndex: 2,
      pourRevision: 0,
      trackRanges: [],
      outerRange: { offset: 0, count: 0 },
      drillRange: { offset: 0, count: 0 },
      poursChanged: true,
      pourRanges: null,
    });
    const cleared = decodeDynamicFrameScene(clearedMeta, tracks, vias, undefined, undefined);
    expect(cleared.pours).toBeNull();
  });

  it('rejects malformed DynamicFrameMeta payloads with ProtocolDecodeError', () => {
    expect(() => decodeDynamicFrameMeta('{')).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeDynamicFrameMeta(
        JSON.stringify({
          frameIndex: 0,
          pourRevision: 0,
          trackRanges: [],
          outerRange: { offset: 0, count: 0 },
          drillRange: { offset: 0, count: 0 },
          poursChanged: false,
          pourRanges: [],
        }),
      ),
    ).toThrow(ProtocolDecodeError);
    expect(() =>
      decodeDynamicFrameMeta(
        JSON.stringify({
          frameIndex: '0',
          pourRevision: 0,
          trackRanges: [],
          outerRange: { offset: 0, count: 0 },
          drillRange: { offset: 0, count: 0 },
          poursChanged: false,
          pourRanges: null,
        }),
      ),
    ).toThrow(ProtocolDecodeError);
  });

  it('rejects out-of-bounds track or pour ranges with ProtocolDecodeError', () => {
    const tracks = new Float32Array(1 * SDF_INSTANCE_STRIDE);
    const vias = new Float32Array(0);
    const badTrackMeta = JSON.stringify({
      frameIndex: 0,
      pourRevision: 0,
      trackRanges: [{ layerId: 0, offset: 0, count: 2 }],
      outerRange: { offset: 0, count: 0 },
      drillRange: { offset: 0, count: 0 },
      poursChanged: false,
      pourRanges: null,
    });
    expect(() => decodeDynamicFrameScene(badTrackMeta, tracks, vias, undefined, undefined)).toThrow(
      ProtocolDecodeError,
    );
    expect(() => decodeDynamicFrameScene(badTrackMeta, tracks, vias, undefined, undefined)).toThrow(
      /trackRanges/i,
    );
  });
});
