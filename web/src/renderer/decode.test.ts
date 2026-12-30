import { describe, expect, it } from 'vitest';
import { SDF_INSTANCE_STRIDE, decodeDynamicFrameScene, decodeStaticBoardScene } from './decode.ts';

function validStaticMetaJson(): string {
  return JSON.stringify({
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
  });
}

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

  it('rejects out-of-bounds POLY index ranges', () => {
    const polyVertices = new Float32Array(8);
    const polyIndices = new Uint32Array(5); // shorter than substrate.indexCount (6)
    const sdfInstances = new Float32Array(12 * SDF_INSTANCE_STRIDE);

    expect(() =>
      decodeStaticBoardScene(validStaticMetaJson(), polyVertices, polyIndices, sdfInstances),
    ).toThrow(/substrate/i);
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

  it('rejects out-of-bounds track or pour ranges', () => {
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
      /trackRanges/i,
    );
  });
});
