#!/usr/bin/env node
import { copyFileSync, chmodSync, existsSync, mkdirSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const desktopDir = path.resolve(__dirname, '..');
const repoRoot = path.resolve(desktopDir, '..');
const isWin = process.platform === 'win32';
const exeName = isWin ? 'uav_planner_cli.exe' : 'uav_planner_cli';

const candidates = [
  path.join(repoRoot, 'build', 'release', exeName),
  path.join(repoRoot, 'build', 'release', 'Release', exeName),
  path.join(repoRoot, 'build', 'debug', exeName),
  path.join(repoRoot, 'build', exeName),
];

const found = candidates.find((p) => existsSync(p));
if (!found) {
  console.error(
    `[stage-engine] Native C++20 engine binary not found. Build it first:\n` +
      `  cmake --preset release && cmake --build --preset release`
  );
  process.exit(1);
}

const outDir = path.join(desktopDir, 'resources', 'engine');
mkdirSync(outDir, { recursive: true });
const dest = path.join(outDir, exeName);
copyFileSync(found, dest);
if (!isWin) {
  chmodSync(dest, 0o755);
}
console.log(`[stage-engine] Staged native C++20 engine -> ${dest}`);
