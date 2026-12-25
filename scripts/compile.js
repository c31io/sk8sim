import { mkdirSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { execFileSync } from 'node:child_process';

mkdirSync('public', { recursive: true });
const temp=mkdtempSync(join(tmpdir(),'sk8sim-'));
const flags=['--target=wasm32','-Wall','-Wextra','-Werror','-O3','-mbulk-memory','-ffreestanding','-nostdlib'];
function clang(...args) {
  execFileSync('clang',[...flags,...args],{stdio:'inherit'});
}
try {
  const board=join(temp,'physics.o');
  clang('-std=c17','-c','src/physics.c','-o',board);
  clang('-std=c++20','-msimd128','-fno-exceptions','-fno-rtti','-fno-threadsafe-statics',
    '-Wl,--no-entry','-Wl,--strip-all','-Wl,--export=__wasm_call_ctors','-Wl,-z,stack-size=524288',
    board,'src/body.cpp','-o','public/physics.wasm');
} finally {
  rmSync(temp,{recursive:true,force:true});
}
