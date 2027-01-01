import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { PassThrough } from 'node:stream';
import type { IncomingMessage, ServerResponse } from 'node:http';
import type { Connect, ViteDevServer } from 'vite';
import { afterAll, beforeAll, describe, expect, it, vi } from 'vitest';
import { fixturesPlugin } from '../vite.config.ts';

interface CapturedResponse {
  statusCode: number;
  headers: Record<string, string>;
  body: string;
  nextCalled: boolean;
}

async function invokeMiddleware(
  middleware: Connect.NextHandleFunction,
  url: string | undefined,
): Promise<CapturedResponse> {
  return new Promise((resolve) => {
    const headers: Record<string, string> = {};
    const stream = new PassThrough();
    const chunks: Buffer[] = [];
    let nextCalled = false;
    const res = Object.assign(stream, {
      statusCode: 200,
      setHeader(name: string, value: string) {
        headers[name.toLowerCase()] = String(value);
        return res;
      },
    }) as unknown as ServerResponse;

    stream.on('data', (chunk: Buffer | string) => {
      chunks.push(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk));
    });
    stream.on('finish', () => {
      resolve({
        statusCode: res.statusCode,
        headers,
        body: Buffer.concat(chunks).toString('utf8'),
        nextCalled,
      });
    });

    const req = { url } as IncomingMessage;
    middleware(req, res, () => {
      nextCalled = true;
      resolve({ statusCode: res.statusCode, headers, body: '', nextCalled });
    });
  });
}

describe('fixturesPlugin', () => {
  let tempDir: string;
  let middleware: Connect.NextHandleFunction;

  beforeAll(() => {
    tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'pcb-fixtures-test-'));
    fs.writeFileSync(
      path.join(tempDir, 'manifest.json'),
      JSON.stringify({
        fixtures: {
          zeta_board: {},
          alpha_board: {},
          missing_file_board: {},
        },
      }),
    );
    fs.writeFileSync(path.join(tempDir, 'alpha_board.kicad_pcb'), '(kicad_pcb alpha)');
    fs.writeFileSync(path.join(tempDir, 'alpha_board.kicad_pro'), '{"alpha":true}');
    fs.writeFileSync(path.join(tempDir, 'zeta_board.kicad_pcb'), '(kicad_pcb zeta)');
    fs.writeFileSync(path.join(tempDir, 'README.md'), '# Do not serve');
    fs.writeFileSync(path.join(tempDir, 'unlisted.kicad_pcb'), '(kicad_pcb unlisted)');

    const plugin = fixturesPlugin(tempDir);
    const use = vi.fn((fn: Connect.NextHandleFunction) => {
      middleware = fn;
    });
    const fakeServer = { middlewares: { use } } as unknown as ViteDevServer;
    const configureServer = plugin.configureServer;
    if (typeof configureServer === 'function') {
      configureServer.call({} as never, fakeServer);
    } else if (configureServer && typeof configureServer === 'object') {
      configureServer.handler.call({} as never, fakeServer);
    }
    expect(use).toHaveBeenCalledTimes(1);
  });

  afterAll(() => {
    fs.rmSync(tempDir, { recursive: true, force: true });
  });

  it('passes through non-fixture and empty URLs to next()', async () => {
    const res1 = await invokeMiddleware(middleware, '/src/main.ts');
    expect(res1.nextCalled).toBe(true);

    const res2 = await invokeMiddleware(middleware, undefined);
    expect(res2.nextCalled).toBe(true);
  });

  it('serves sorted fixtures/index.json with accurate hasPro flags', async () => {
    const res = await invokeMiddleware(middleware, '/fixtures/index.json?v=123');
    expect(res.nextCalled).toBe(false);
    expect(res.statusCode).toBe(200);
    expect(res.headers['content-type']).toContain('application/json');
    expect(JSON.parse(res.body)).toEqual([
      { id: 'alpha_board', hasPro: true },
      { id: 'missing_file_board', hasPro: false },
      { id: 'zeta_board', hasPro: false },
    ]);
  });

  it('serves valid listed .kicad_pcb and .kicad_pro fixtures', async () => {
    const pcb = await invokeMiddleware(middleware, '/fixtures/alpha_board.kicad_pcb');
    expect(pcb.statusCode).toBe(200);
    expect(pcb.headers['content-type']).toContain('text/plain');
    expect(pcb.body).toBe('(kicad_pcb alpha)');

    const pro = await invokeMiddleware(middleware, '/fixtures/alpha_board.kicad_pro?t=1');
    expect(pro.statusCode).toBe(200);
    expect(pro.body).toBe('{"alpha":true}');
  });

  it('rejects path traversal, nested paths, README.md, and manifest.json with 403', async () => {
    const forbiddenPaths = [
      '/fixtures/../manifest.json',
      '/fixtures/..%2Falpha_board.kicad_pcb',
      '/fixtures/sub/alpha_board.kicad_pcb',
      '/fixtures/sub\\alpha_board.kicad_pcb',
      '/fixtures/README.md',
      '/fixtures/manifest.json',
      '/fixtures/alpha_board.txt',
    ];
    for (const url of forbiddenPaths) {
      const res = await invokeMiddleware(middleware, url);
      expect(res.statusCode, `expected 403 for ${url}`).toBe(403);
    }
  });

  it('returns 404 for unlisted fixture IDs and missing files on disk', async () => {
    const unlisted = await invokeMiddleware(middleware, '/fixtures/unlisted.kicad_pcb');
    expect(unlisted.statusCode).toBe(404);

    const missingPro = await invokeMiddleware(middleware, '/fixtures/zeta_board.kicad_pro');
    expect(missingPro.statusCode).toBe(404);

    const missingPcb = await invokeMiddleware(middleware, '/fixtures/missing_file_board.kicad_pcb');
    expect(missingPcb.statusCode).toBe(404);
  });

  it('emits index.json and listed fixture assets in generateBundle without README or manifest', () => {
    const plugin = fixturesPlugin(tempDir);
    const emitted: Array<{ fileName: string; source: string | Uint8Array }> = [];
    const ctx = {
      emitFile(asset: { type: string; fileName: string; source: string | Uint8Array }) {
        emitted.push({ fileName: asset.fileName, source: asset.source });
      },
    };
    const generateBundle = plugin.generateBundle;
    if (typeof generateBundle === 'function') {
      generateBundle.call(ctx as never, {} as never, {} as never, false);
    } else if (generateBundle && typeof generateBundle === 'object') {
      generateBundle.handler.call(ctx as never, {} as never, {} as never, false);
    }

    const fileNames = emitted.map((e) => e.fileName).sort();
    expect(fileNames).toEqual([
      'fixtures/alpha_board.kicad_pcb',
      'fixtures/alpha_board.kicad_pro',
      'fixtures/index.json',
      'fixtures/zeta_board.kicad_pcb',
    ]);
  });
});
