import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { beforeAll, describe, expect, it } from 'vitest';
import init, { type EncodedFrame, WasmSession } from '../wasm-pkg/pcb_wasm.js';
import {
  decodeDynamicFrameScene,
  decodeEventMeta,
  decodeProgressMeta,
  decodeRunCompleteMeta,
  decodeStaticBoardScene,
  type ProgressMeta,
} from '../renderer/decode.ts';

const THIS_DIR = path.dirname(fileURLToPath(import.meta.url));
const WASM_BINARY_PATH = path.resolve(THIS_DIR, '../wasm-pkg/pcb_wasm_bg.wasm');
const FIXTURES_DIR = path.resolve(THIS_DIR, '../../../fixtures/kicad');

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
      const staticHandle = session.load_board(breakoutPcb, undefined);
      let staticScene;
      try {
        staticScene = decodeStaticBoardScene(
          staticHandle.meta_json(),
          staticHandle.poly_vertices(),
          staticHandle.poly_indices(),
          staticHandle.sdf_instances(),
        );
      } finally {
        staticHandle.free();
      }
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
        refFrame = decodeDynamicFrameScene(
          refHandle.meta_json(),
          refHandle.tracks_buffer(),
          refHandle.vias_buffer(),
          refHandle.pour_vertices(),
          refHandle.pour_indices(),
        );
      } finally {
        refHandle.free();
      }
      expect(refEventMeta.index).toBe(0);
      expect(refEventMeta.kind).toBe('PhaseStarted');
      expect(refFrame.frameIndex).toBe(0);
      expect(refFrame.pours).not.toBeNull();
      expect(refFrame.pours).not.toBeUndefined();

      // 3. start_run on fast routing fixture -> ProgressMeta + DynamicFrameMeta + RunCompleteMeta
      const riserStatic = session.load_board(riserPcb, undefined);
      try {
        decodeStaticBoardScene(
          riserStatic.meta_json(),
          riserStatic.poly_vertices(),
          riserStatic.poly_indices(),
          riserStatic.sdf_instances(),
        );
      } finally {
        riserStatic.free();
      }

      const progressUpdates: ProgressMeta[] = [];
      const runResult = session.start_run(
        2,
        'shape',
        (progressMetaJson: string, frameHandle: EncodedFrame) => {
          try {
            const progressMeta = decodeProgressMeta(progressMetaJson);
            decodeDynamicFrameScene(
              frameHandle.meta_json(),
              frameHandle.tracks_buffer(),
              frameHandle.vias_buffer(),
              frameHandle.pour_vertices(),
              frameHandle.pour_indices(),
            );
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
        finalFrame = decodeDynamicFrameScene(
          runResult.meta_json(),
          runResult.tracks_buffer(),
          runResult.vias_buffer(),
          runResult.pour_vertices(),
          runResult.pour_indices(),
        );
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
        const decoded = decodeDynamicFrameScene(
          frame0Fresh.meta_json(),
          frame0Fresh.tracks_buffer(),
          frame0Fresh.vias_buffer(),
          frame0Fresh.pour_vertices(),
          frame0Fresh.pour_indices(),
        );
        expect(meta.index).toBe(0);
        expect(decoded.frameIndex).toBe(0);
        frame0Rev = decoded.pourRevision;
      } finally {
        frame0Fresh.free();
      }

      const frame0Unchanged = session.get_frame(2, 0, frame0Rev);
      try {
        decodeEventMeta(frame0Unchanged.event_meta_json());
        const decoded = decodeDynamicFrameScene(
          frame0Unchanged.meta_json(),
          frame0Unchanged.tracks_buffer(),
          frame0Unchanged.vias_buffer(),
          frame0Unchanged.pour_vertices(),
          frame0Unchanged.pour_indices(),
        );
        expect(decoded.pours).toBeUndefined();
      } finally {
        frame0Unchanged.free();
      }
    } finally {
      session.free();
    }
  });
});
