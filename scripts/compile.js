import { mkdirSync } from 'node:fs';
import { execFileSync } from 'node:child_process';

mkdirSync('public', { recursive: true });
execFileSync('clang', [
  '--target=wasm32', '-std=c17', '-Wall', '-Wextra', '-Werror', '-O3',
  '-ffreestanding', '-nostdlib', '-Wl,--no-entry', '-Wl,--strip-all',
  'src/physics.c', '-o', 'public/physics.wasm',
], { stdio: 'inherit' });
