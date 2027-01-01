/// <reference types="vitest/config" />
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { svelte } from '@sveltejs/vite-plugin-svelte';
import { defineConfig, type Plugin } from 'vite';

interface FixtureManifest {
  fixtures: Record<string, unknown>;
}

interface FixtureIndexEntry {
  id: string;
  hasPro: boolean;
}

const SAFE_FIXTURE_FILE_RE = /^[A-Za-z0-9_-]+\.(kicad_pcb|kicad_pro)$/;

function loadFixtureEntries(fixturesDir: string): FixtureIndexEntry[] {
  const manifestPath = path.join(fixturesDir, 'manifest.json');
  const raw = fs.readFileSync(manifestPath, 'utf8');
  const parsed = JSON.parse(raw) as FixtureManifest;
  const ids = Object.keys(parsed.fixtures).sort();
  return ids.map((id) => ({
    id,
    hasPro: fs.existsSync(path.join(fixturesDir, `${id}.kicad_pro`)),
  }));
}

export function fixturesPlugin(customFixturesDir?: string): Plugin {
  const webDir = path.dirname(fileURLToPath(import.meta.url));
  const fixturesDir = customFixturesDir ?? path.resolve(webDir, '../fixtures/kicad');

  return {
    name: 'pcb-router-kicad-fixtures',
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        const rawUrl = req.url;
        if (!rawUrl) {
          next();
          return;
        }
        const pathname = rawUrl.split('?')[0] ?? '';
        const marker = '/fixtures/';
        const idx = pathname.indexOf(marker);
        if (idx === -1) {
          next();
          return;
        }
        const rel = pathname.slice(idx + marker.length);
        if (rel === 'index.json') {
          const entries = loadFixtureEntries(fixturesDir);
          res.statusCode = 200;
          res.setHeader('Content-Type', 'application/json; charset=utf-8');
          res.end(JSON.stringify(entries, null, 2));
          return;
        }

        // Reject path traversal, README.md, and non-KiCad files.
        if (
          rel.includes('..') ||
          rel.includes('/') ||
          rel.includes('\\') ||
          !SAFE_FIXTURE_FILE_RE.test(rel)
        ) {
          res.statusCode = 403;
          res.setHeader('Content-Type', 'text/plain; charset=utf-8');
          res.end('Forbidden fixture path');
          return;
        }

        const entries = loadFixtureEntries(fixturesDir);
        const allowedIds = new Set(entries.map((e) => e.id));
        const dotIdx = rel.indexOf('.');
        const id = dotIdx === -1 ? '' : rel.slice(0, dotIdx);
        if (!allowedIds.has(id)) {
          res.statusCode = 404;
          res.setHeader('Content-Type', 'text/plain; charset=utf-8');
          res.end('Fixture not found');
          return;
        }

        const filePath = path.join(fixturesDir, rel);
        if (!fs.existsSync(filePath)) {
          res.statusCode = 404;
          res.setHeader('Content-Type', 'text/plain; charset=utf-8');
          res.end('Fixture file not found');
          return;
        }

        res.statusCode = 200;
        res.setHeader('Content-Type', 'text/plain; charset=utf-8');
        fs.createReadStream(filePath).pipe(res);
      });
    },
    generateBundle() {
      const entries = loadFixtureEntries(fixturesDir);
      this.emitFile({
        type: 'asset',
        fileName: 'fixtures/index.json',
        source: JSON.stringify(entries, null, 2),
      });
      for (const entry of entries) {
        const pcbName = `${entry.id}.kicad_pcb`;
        const pcbPath = path.join(fixturesDir, pcbName);
        if (fs.existsSync(pcbPath)) {
          this.emitFile({
            type: 'asset',
            fileName: `fixtures/${pcbName}`,
            source: fs.readFileSync(pcbPath),
          });
        }
        if (entry.hasPro) {
          const proName = `${entry.id}.kicad_pro`;
          const proPath = path.join(fixturesDir, proName);
          if (fs.existsSync(proPath)) {
            this.emitFile({
              type: 'asset',
              fileName: `fixtures/${proName}`,
              source: fs.readFileSync(proPath),
            });
          }
        }
      }
    },
  };
}

export default defineConfig({
  base: './',
  plugins: [svelte(), fixturesPlugin()],
  worker: {
    format: 'es',
  },
  test: {
    environment: 'node',
    include:
      process.env.VITEST_CONTRACT === '1' ? ['src/**/*.contract.test.ts'] : ['src/**/*.test.ts'],
    exclude: process.env.VITEST_CONTRACT === '1' ? [] : ['src/**/*.contract.test.ts'],
  },
});
