import { ProtocolDecodeError } from '../renderer/decode.ts';
import type { WorkerErrorKind } from './protocol.ts';

export interface ClassifiedWorkerError {
  readonly fatal: boolean;
  readonly kind: WorkerErrorKind;
  readonly message: string;
}

/**
 * Classify an error caught inside the WASM Web Worker into non-fatal (`fatal: false`) vs.
 * fatal (`fatal: true`) recovery tiers.
 *
 * On `wasm32` with `panic = "abort"`, Rust allocator OOM (`handle_alloc_error`) executes
 * `unreachable` without running `std::panic::set_hook`, throwing `WebAssembly.RuntimeError`
 * with an empty `lastPanicMessage`. Both `RangeError` and `WebAssembly.RuntimeError` with
 * empty `lastPanicMessage` therefore classify as `kind: 'oom'`, while `WebAssembly.RuntimeError`
 * with a non-empty `lastPanicMessage` classifies as `kind: 'panic'`.
 */
export function classifyWorkerError(
  err: unknown,
  lastPanicMessage: string,
  defaultKind: WorkerErrorKind,
): ClassifiedWorkerError {
  const panicMsg = lastPanicMessage.trim();

  if (err instanceof WebAssembly.RuntimeError) {
    if (panicMsg.length > 0) {
      return {
        fatal: true,
        kind: 'panic',
        message: `WASM panic: ${panicMsg}`,
      };
    }
    return {
      fatal: true,
      kind: 'oom',
      message: 'WASM runtime abort (probable out-of-memory allocation failure).',
    };
  }

  if (err instanceof RangeError) {
    return {
      fatal: true,
      kind: 'oom',
      message: `Memory allocation failed: ${err.message}`,
    };
  }

  if (err instanceof ProtocolDecodeError) {
    return {
      fatal: false,
      kind: 'internal',
      message: err.message,
    };
  }

  const message = typeof err === 'string' ? err : err instanceof Error ? err.message : String(err);
  return {
    fatal: defaultKind === 'init',
    kind: defaultKind,
    message,
  };
}
