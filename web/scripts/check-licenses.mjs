#!/usr/bin/env node
/**
 * Verifies ADR-0016 JS dependency and SPDX license policy:
 *  1. Browser runtime `dependencies` in `web/package.json` contain only `svelte`.
 *  2. Production runtime dependencies (`--prod`) satisfy the permissive
 *     Apache-2.0-compatible SPDX allowlist with zero exceptions.
 *  3. All installed packages (prod + dev) satisfy the permissive Apache-2.0-compatible
 *     SPDX allowlist, with narrow build/CLI-only `devDependencies` exceptions for
 *     `BlueOak-1.0.0`, `lightningcss`/`lightningcss-*` (`MPL-2.0`, transitive from
 *     Vite 8), and `argparse` (`Python-2.0`, transitive from ESLint 9).
 */

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const webDir = path.resolve(scriptDir, '..');

const RUNTIME_ALLOWED_LICENSES = new Set([
  'MIT',
  'Apache-2.0',
  'BSD-2-Clause',
  'BSD-3-Clause',
  'ISC',
  'CC0-1.0',
  '0BSD',
  'Unlicense',
]);

const DEV_ONLY_ALLOWED_LICENSES = new Set(['BlueOak-1.0.0']);
const ALL_ALLOWED_LICENSES = new Set([...RUNTIME_ALLOWED_LICENSES, ...DEV_ONLY_ALLOWED_LICENSES]);

/**
 * Narrow package-scoped dev-only exceptions for transitive build/lint CLI tools
 * mandated by ADR-0016 (Vite 8 CSS bundler and ESLint 9 config loader).
 * Never permitted in production runtime dependencies.
 * @param {string} name
 * @param {string} license
 * @returns {boolean}
 */
function isDevOnlyPackageException(name, license) {
  if (name === 'argparse' && license === 'Python-2.0') {
    return true;
  }
  if ((name === 'lightningcss' || name.startsWith('lightningcss-')) && license === 'MPL-2.0') {
    return true;
  }
  return false;
}

/**
 * Evaluate a simple SPDX expression (handles parenthesized OR / AND expressions).
 * @param {string} expr
 * @param {Set<string>} allowed
 * @returns {boolean}
 */
function isSpdxAllowed(expr, allowed) {
  const trimmed = expr.trim();
  if (!trimmed || trimmed === 'Unknown' || trimmed === 'UNLICENSED') {
    return false;
  }
  if (allowed.has(trimmed)) {
    return true;
  }

  // Strip balanced outer parentheses.
  let inner = trimmed;
  while (inner.startsWith('(') && inner.endsWith(')')) {
    let depth = 0;
    let wrapsWhole = true;
    for (let i = 0; i < inner.length; i++) {
      if (inner[i] === '(') depth++;
      else if (inner[i] === ')') depth--;
      if (depth === 0 && i < inner.length - 1) {
        wrapsWhole = false;
        break;
      }
    }
    if (!wrapsWhole) break;
    inner = inner.slice(1, -1).trim();
  }

  // Split top-level OR first (lower precedence than AND in SPDX).
  const orParts = splitTopLevel(inner, ' OR ');
  if (orParts.length > 1) {
    return orParts.some((part) => isSpdxAllowed(part, allowed));
  }

  const andParts = splitTopLevel(inner, ' AND ');
  if (andParts.length > 1) {
    return andParts.every((part) => isSpdxAllowed(part, allowed));
  }

  return allowed.has(inner);
}

/**
 * Split `str` on `sep` only when outside parentheses.
 * @param {string} str
 * @param {string} sep
 * @returns {string[]}
 */
function splitTopLevel(str, sep) {
  const parts = [];
  let depth = 0;
  let start = 0;
  for (let i = 0; i <= str.length - sep.length; i++) {
    const ch = str[i];
    if (ch === '(') depth++;
    else if (ch === ')') depth--;
    if (depth === 0 && str.slice(i, i + sep.length) === sep) {
      parts.push(str.slice(start, i));
      start = i + sep.length;
      i += sep.length - 1;
    }
  }
  parts.push(str.slice(start));
  return parts;
}

// 1. Check runtime dependencies in web/package.json
const pkgPath = path.join(webDir, 'package.json');
const pkg = JSON.parse(fs.readFileSync(pkgPath, 'utf8'));
const runtimeDeps = Object.keys(pkg.dependencies ?? {});
const disallowedRuntimeDeps = runtimeDeps.filter((dep) => dep !== 'svelte');
if (runtimeDeps.length !== 1 || disallowedRuntimeDeps.length > 0) {
  console.error(
    `[check-licenses] ADR-0016 violation: web/package.json dependencies must contain only "svelte", found: [${runtimeDeps.join(', ')}]`,
  );
  process.exit(1);
}

// 2. Check production dependency licenses strictly against RUNTIME_ALLOWED_LICENSES
const prodRaw = execFileSync('pnpm', ['licenses', 'list', '--prod', '--json'], {
  cwd: webDir,
  encoding: 'utf8',
});
const prodLicenses = JSON.parse(prodRaw);

/** @type {Array<{ scope: string; license: string; pkg: string }>} */
const violations = [];

for (const [license, entries] of Object.entries(prodLicenses)) {
  if (!isSpdxAllowed(license, RUNTIME_ALLOWED_LICENSES)) {
    for (const entry of entries) {
      violations.push({
        scope: 'prod',
        license,
        pkg: `${entry.name}@${(entry.versions ?? []).join(',')}`,
      });
    }
  }
}

// 3. Check all dependency licenses (prod + dev) against ALL_ALLOWED_LICENSES
const allRaw = execFileSync('pnpm', ['licenses', 'list', '--json'], {
  cwd: webDir,
  encoding: 'utf8',
});
const allLicenses = JSON.parse(allRaw);

for (const [license, entries] of Object.entries(allLicenses)) {
  if (!isSpdxAllowed(license, ALL_ALLOWED_LICENSES)) {
    for (const entry of entries) {
      if (isDevOnlyPackageException(entry.name, license)) {
        continue;
      }
      violations.push({
        scope: 'all',
        license,
        pkg: `${entry.name}@${(entry.versions ?? []).join(',')}`,
      });
    }
  }
}

if (violations.length > 0) {
  console.error('[check-licenses] Disallowed SPDX licenses found:');
  for (const v of violations) {
    console.error(`  - [${v.scope}] ${v.pkg}: ${v.license}`);
  }
  process.exit(1);
}

const totalGroups = Object.keys(allLicenses).length;
console.log(
  `[check-licenses] OK: runtime deps = [${runtimeDeps.join(', ')}], ${totalGroups} SPDX license groups verified.`,
);
