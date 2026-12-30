import type { DynamicFrameScene, StaticBoardScene } from '../renderer/types.ts';

export interface FixtureIndexEntry {
  readonly id: string;
  readonly hasPro: boolean;
}

export type EngineMode = 'reference' | 'grid' | 'shape';
export type RoutedMode = 'grid' | 'shape';
export type RunStatus = 'Idle' | 'Loading' | 'Running' | 'Finished' | 'Cancelled' | 'Error';
export type ScrubMode = 'FollowLive' | 'Pinned';

export interface EventMeta {
  readonly index: number;
  readonly phase: string;
  readonly iteration: number | null;
  readonly kind: string;
  readonly label: string;
}

export type WorkerErrorKind = 'init' | 'parse' | 'route' | 'oom' | 'panic' | 'internal';

export type WorkerRequest =
  | { readonly type: 'init'; readonly wasmUrl: string }
  | {
      readonly type: 'loadBoard';
      readonly requestId: number;
      readonly pcbText: string;
      readonly proText: string | null;
    }
  | { readonly type: 'loadReference'; readonly runId: number }
  | { readonly type: 'startRun'; readonly runId: number; readonly mode: RoutedMode }
  | {
      readonly type: 'getFrame';
      readonly runId: number;
      readonly frameIndex: number;
      readonly knownPourRevision?: number;
    };

export type WorkerResponse =
  | { readonly type: 'ready' }
  | { readonly type: 'boardLoaded'; readonly requestId: number; readonly scene: StaticBoardScene }
  | {
      readonly type: 'progress';
      readonly runId: number;
      readonly totalEvents: number;
      readonly evictedCount?: number;
      readonly activePhase: string;
      readonly elapsedMs: number;
      readonly eventMeta: EventMeta;
      readonly frame: DynamicFrameScene;
    }
  | {
      readonly type: 'runComplete';
      readonly runId: number;
      readonly totalEvents: number;
      readonly evictedCount?: number;
      readonly elapsedMs: number;
      readonly eventMeta: EventMeta;
      readonly frame: DynamicFrameScene;
    }
  | {
      readonly type: 'frameData';
      readonly runId: number;
      readonly eventMeta: EventMeta;
      readonly frame: DynamicFrameScene;
    }
  | {
      readonly type: 'error';
      readonly requestId?: number;
      readonly runId?: number;
      readonly fatal: boolean;
      readonly kind: WorkerErrorKind;
      readonly message: string;
    };
