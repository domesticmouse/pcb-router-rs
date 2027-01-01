/// <reference lib="webworker" />

import init, { WasmSession } from '../wasm-pkg/pcb_wasm.js';
import { createWorkerMessageHandler } from './handler.ts';
import type { WorkerRequest, WorkerResponse } from './protocol.ts';

declare const self: DedicatedWorkerGlobalScope;

const LAST_PANIC_GLOBAL_KEY = '__pcbLastPanicMessage';

function readAndClearLastPanicMessage(): string {
  const g = globalThis as Record<string, unknown>;
  const raw = g[LAST_PANIC_GLOBAL_KEY];
  g[LAST_PANIC_GLOBAL_KEY] = '';
  return typeof raw === 'string' ? raw.trim() : '';
}

const handleMessage = createWorkerMessageHandler({
  initWasm: async (wasmUrl: string) => {
    await init({ module_or_path: wasmUrl });
  },
  createSession: () => new WasmSession(),
  post: (response: WorkerResponse, transfer: Transferable[] = []) => {
    self.postMessage(response, transfer);
  },
  readAndClearLastPanicMessage,
});

// Register onmessage synchronously at module evaluation time before any await.
self.onmessage = (event: MessageEvent<WorkerRequest>) => {
  handleMessage(event.data);
};
