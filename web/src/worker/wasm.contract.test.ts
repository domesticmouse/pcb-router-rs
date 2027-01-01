import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { beforeAll, describe, expect, it } from 'vitest';
import init, {
  type EncodedFrame,
  type EncodedRunResult,
  type EncodedStaticBoard,
  WasmSession,
} from '../wasm-pkg/pcb_wasm.js';
import {
  decodeDynamicFrameScene,
  decodeEventMeta,
  decodeProgressMeta,
  decodeRunCompleteMeta,
  decodeStaticBoardScene,
  type ProgressMeta,
} from '../renderer/decode.ts';
import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';

const THIS_DIR = path.dirname(fileURLToPath(import.meta.url));
const WASM_BINARY_PATH = path.resolve(THIS_DIR, '../wasm-pkg/pcb_wasm_bg.wasm');
const FIXTURES_DIR = path.resolve(THIS_DIR, '../../../fixtures/kicad');

function decodeStaticHandle(handle: EncodedStaticBoard): StaticBoardScene {
  try {
    return decodeStaticBoardScene(
      handle.meta_json(),
      handle.poly_vertices(),
      handle.poly_indices(),
      handle.sdf_instances(),
    );
  } finally {
    handle.free();
  }
}

function decodeFrameBuffers(handle: EncodedFrame | EncodedRunResult): DynamicFrameScene {
  return decodeDynamicFrameScene(
    handle.meta_json(),
    handle.tracks_buffer(),
    handle.vias_buffer(),
    handle.pour_vertices(),
    handle.pour_indices(),
  );
}

describe('live WASM <-> TS protocol contract', () => {
  beforeAll(async () => {
    const wasmBytes = fs.readFileSync(WASM_BINARY_PATH);
    await init({ module_or_path: wasmBytes });
  });

  it('decodes real WasmSession outputs across load_board, load_reference, start_run, and get_frame', () => {
    const breakoutPcb = fs.readFileSync(
      path.join(FIXTURES_DIR, 'sample_breakout.kicad_pcb'),
      'utf8',
    );
    const riserPcb = fs.readFileSync(
      path.join(FIXTURES_DIR, 'drum_sequencer_riser.kicad_pcb'),
      'utf8',
    );

    const session = new WasmSession();
    try {
      // 1. StaticBoardMeta + POLY/SDF buffers on a fixture with cutouts, keepouts, pads, drills
      const staticScene = decodeStaticHandle(session.load_board(breakoutPcb, undefined));
      expect(staticScene.boardName.length).toBeGreaterThan(0);
      expect(staticScene.layers.length).toBeGreaterThanOrEqual(2);
      expect(staticScene.substrate.indexCount).toBeGreaterThanOrEqual(6);
      expect(staticScene.cutouts.indexCount).toBeGreaterThanOrEqual(6);
      expect(staticScene.keepoutFills.indexCount).toBeGreaterThanOrEqual(6);

      // 2. load_reference -> EventMeta + DynamicFrameMeta (with Updated pours)
      const refHandle = session.load_reference(1);
      let refEventMeta;
      let refFrame;
      try {
        refEventMeta = decodeEventMeta(refHandle.event_meta_json());
        refFrame = decodeFrameBuffers(refHandle);
      } finally {
        refHandle.free();
      }
      expect(refEventMeta.index).toBe(0);
      expect(refEventMeta.kind).toBe('PhaseStarted');
      expect(refFrame.frameIndex).toBe(0);
      expect(refFrame.pours).not.toBeNull();
      expect(refFrame.pours).not.toBeUndefined();

      // 3. start_run on fast routing fixture -> ProgressMeta + DynamicFrameMeta + RunCompleteMeta
      decodeStaticHandle(session.load_board(riserPcb, undefined));

      const progressUpdates: ProgressMeta[] = [];
      const runResult = session.start_run(
        2,
        'shape',
        (progressMetaJson: string, frameHandle: EncodedFrame) => {
          try {
            const progressMeta = decodeProgressMeta(progressMetaJson);
            decodeFrameBuffers(frameHandle);
            progressUpdates.push(progressMeta);
          } finally {
            frameHandle.free();
          }
        },
      );
      let runCompleteMeta;
      let finalFrame;
      try {
        runCompleteMeta = decodeRunCompleteMeta(runResult.run_meta_json());
        finalFrame = decodeFrameBuffers(runResult);
      } finally {
        runResult.free();
      }

      expect(progressUpdates.length).toBeGreaterThan(0);
      expect(runCompleteMeta.totalEvents).toBeGreaterThan(0);
      expect(finalFrame.frameIndex).toBe(runCompleteMeta.totalEvents - 1);

      // 4. get_frame -> EventMeta + DynamicFrameMeta (fresh vs pourRevision-unchanged)
      const frame0Fresh = session.get_frame(2, 0, undefined);
      let frame0Rev: number;
      try {
        const meta = decodeEventMeta(frame0Fresh.event_meta_json());
        const decoded = decodeFrameBuffers(frame0Fresh);
        expect(meta.index).toBe(0);
        expect(decoded.frameIndex).toBe(0);
        frame0Rev = decoded.pourRevision;
      } finally {
        frame0Fresh.free();
      }

      const frame0Unchanged = session.get_frame(2, 0, frame0Rev);
      try {
        decodeEventMeta(frame0Unchanged.event_meta_json());
        const decoded = decodeFrameBuffers(frame0Unchanged);
        expect(decoded.pours).toBeUndefined();
      } finally {
        frame0Unchanged.free();
      }
    } finally {
      session.free();
    }
  });
});
