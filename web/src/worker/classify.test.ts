import { describe, expect, it } from 'vitest';
import { ProtocolDecodeError } from '../renderer/decode.ts';
import { classifyWorkerError } from './classify.ts';

describe('classifyWorkerError', () => {
  it('classifies WebAssembly.RuntimeError with empty lastPanicMessage as fatal OOM', () => {
    const err = new WebAssembly.RuntimeError('unreachable');
    const result = classifyWorkerError(err, '', 'route');
    expect(result.fatal).toBe(true);
    expect(result.kind).toBe('oom');
    expect(result.message).toMatch(/out-of-memory/i);

    const whitespace = classifyWorkerError(err, '   \n\t  ', 'route');
    expect(whitespace.fatal).toBe(true);
    expect(whitespace.kind).toBe('oom');
  });

  it('classifies WebAssembly.RuntimeError with non-empty lastPanicMessage as fatal panic', () => {
    const err = new WebAssembly.RuntimeError('unreachable');
    const result = classifyWorkerError(
      err,
      'pcb-wasm panicked at src/session.rs:42:9: boom',
      'route',
    );
    expect(result.fatal).toBe(true);
    expect(result.kind).toBe('panic');
    expect(result.message).toBe('WASM panic: pcb-wasm panicked at src/session.rs:42:9: boom');
  });

  it('classifies RangeError as fatal OOM', () => {
    const err = new RangeError('WebAssembly.Memory.grow(): Unable to grow instance memory');
    const result = classifyWorkerError(err, '', 'route');
    expect(result.fatal).toBe(true);
    expect(result.kind).toBe('oom');
    expect(result.message).toContain('Unable to grow instance memory');
  });

  it('classifies expected Rust Err strings as non-fatal for parse and route', () => {
    const parseErr = classifyWorkerError('unexpected token at line 3', '', 'parse');
    expect(parseErr).toEqual({
      fatal: false,
      kind: 'parse',
      message: 'unexpected token at line 3',
    });

    const routeErr = classifyWorkerError(new Error('unroutable net'), '', 'route');
    expect(routeErr).toEqual({
      fatal: false,
      kind: 'route',
      message: 'unroutable net',
    });
  });

  it('marks init failures as fatal', () => {
    const initErr = classifyWorkerError(new Error('HTTP 404'), '', 'init');
    expect(initErr).toEqual({
      fatal: true,
      kind: 'init',
      message: 'HTTP 404',
    });
  });

  it('classifies ProtocolDecodeError as non-fatal internal regardless of defaultKind', () => {
    const decodeErr = new ProtocolDecodeError('Expected string at "StaticBoardMeta.boardName"');
    expect(classifyWorkerError(decodeErr, '', 'parse')).toEqual({
      fatal: false,
      kind: 'internal',
      message: 'Expected string at "StaticBoardMeta.boardName"',
    });
    expect(classifyWorkerError(decodeErr, '', 'route')).toEqual({
      fatal: false,
      kind: 'internal',
      message: 'Expected string at "StaticBoardMeta.boardName"',
    });
  });
});
