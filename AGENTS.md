# SK8SIM

SK8SIM is a skateboard physics experiment, not a library of keyframed tricks. The question is **what motion can this rider produce, and how does the board respond?** Treat a skater's observation as evidence. Fix the cause in contact, balance, geometry or rendering rather than hiding it with a pose offset, a timestamp override or a camera change.

Start with the relevant **Model notes** in `index.html` for assumptions, controls, signs and references. `SKATER.md` covers the optional local model. Keep those sources current when behavior changes. This file is for durable development guidance, not a session log.

## Run from a clean checkout

- Use Node.js 22.12+ with npm, LLVM `clang` with the wasm32 target, and `wasm-ld` on `PATH`. No Emscripten or C++ runtime. Run commands from the repository root.
- `npm ci`, then `npm run dev`. Use a WebGPU-capable browser on localhost. **Feet** and **Legs** need no model. For **Skater** and intro rendering, follow `SKATER.md` and run `npm run skater -- "path/to/archive.zip"`. Never expose the asset server publicly or redistribute the model, even in a private repo.
- `npm run dev`, `npm run build` and `npm run intro` compile WASM first. Vite does **not** rebuild native edits during development: run `npm run wasm` and reload to replace the live worker. Browser tests use `dist/`, not the dev server.
- Keep `.skater/`, `videos/`, `.playwright/`, `public/physics.wasm`, `dist/` and `node_modules/` local. Preserve existing user recordings and exports. Do not assume ignored files exist on another machine.

## Production deployment

- Never push to any remote unless the user explicitly requests a push. A request to commit alone is not permission to push.

- [sk8sim.c31.io](https://sk8sim.c31.io/) runs on Vercel from `c31io/sk8sim` on GitHub. Treat pushes to `main` as production releases. Namecheap manages DNS for `c31.io`. The `sk8sim` CNAME points to `6947c06e603dc1c5.vercel-dns-017.com`. If reconnecting, confirm the target in Vercel under **Settings → Domains**.
- Use the repository root and the Vite preset. Leave dashboard overrides off. `vercel.json` installs `clang` and `lld` with `dnf`, runs `npm ci`, then `npm run build` to compile WASM and publish `dist/`.
- **Skater** loads on demand through `api/skater.js`. The existing private Vercel Blob store must be connected to Production. The endpoint serves the processed rig publicly without sign-in. Keep the original PMX, packed rig and `.env.local` out of Git and deployment uploads. Keep Blob credentials server-side.
- Browsers can cache the rig for one year. For a replacement, bump `rigVersion` in `src/rig-version.js`, then run `npm run skater:upload` and verify success **before** deploying. Keep the prior Blob for rollback. See `SKATER.md` for setup and tests.
- After deployment, open the production URL in a WebGPU browser, switch from **Feet** to **Skater** and check the versioned `/api/skater` request and rendered rider. Local preview uses the PMX directly and cannot verify the production Blob connection.

## Where changes belong

| Concern | Start here |
| --- | --- |
| Presets, reference fits, catch, landing, failure stops | `src/model.js` (`preset`, `loadModel`, `enforceLimits`); drive in `src/takeoff.js` and `src/loads.js` |
| Airborne contacts | `src/ollie.js` and `src/spin.js`; numerical search in `src/shooting.js` and `src/shooting.h` |
| Board, rider momentum, ground, trucks and air | `src/physics.c` via `src/dynamics.js`; `src/geometry.js`, `src/trucks.js`, `src/obstacle.js` |
| Articulated rider | `src/body-motion.js` packs events for `src/body.cpp`. In `src/body/`, start with `grips.h`, `legs.h`, `flight.h` for contact and reach; `arms.h`, `balance.h`, `projection.h` for the whole-body fit; `actuation.h` for loads. |
| Worker and UI | `src/simulations.js` queues and caches, `src/simulation.worker.js` solves, `src/playback.js` records and reflects. `src/main.js`, `index.html`, `src/style.css` own controls and plots. |
| Rendering | `src/view.js` stages the scene. `src/skater.js`, `src/pmx.js`, `src/shading.js`, `src/hip-skin.js`, `src/dress.js` and `src/cloth.js` handle the original rig and visual details. |

### Contracts that are easy to break

- `scripts/compile.js` links freestanding C17 and C++20 into **one** WASM instance. Board integration runs at 2 kHz; samples and event times use milliseconds. Physics uses SI units. +X is travel, +Y up, Z across the deck. Setup angles are in degrees; frame roll/pitch/yaw are radians.
- Native frame order, strides, capacities and JS readers must agree. Change both sides together: board samples in `src/physics.c`, `src/body.cpp` and `src/dynamics.js`; body packets in `src/body-motion.js` and `src/body.cpp`; recorded poses and loads in `src/body/recording.h`, `src/pose.js` and `src/actuation.js`. Check fixed workspace bounds when adding constraints. Avoid allocations in sample loops.
- Live WASM views are overwritten by the next solve. Read metrics before starting another attempt or use `recordRun` and `playback` for persistent comparisons. Keep one worker, canvas and loaded rig. Show **Solving** while pending; change the highlighted trick only when its recording is displayed.
- Solve nose-first on smooth ground for Regular (left lead). Goofy is an equal-capacity reflection, not a second solve. Swap sides, negate Z for polar vectors and X/Y for axial vectors. Check poses, forces, wind, labels and joint readouts when adding channels. Don't revive removed stance, surface or classic-ollie variants incidentally.

## Physical and visual acceptance

- The 155 cm, 40 kg rider and board exchange forces and moments at the shoes. Gravity and air act externally; tucking limbs redistributes momentum but cannot move the whole rider's COM in flight. Compare angular momentum **from motion** with **from forces**. Residuals are fit error, not free corrective torque. Check peak and RMS as well as net drift.
- Feet, Legs and Skater must agree. Constrain loaded pressure points to the soles; let the articulated body place unloaded feet. Distinguish ball markers, pressure points and planted shoe positions. Preserve grip through touchdown and roll-away while pressure shifts. Don't move the mesh independently to fake clearance. Hair, sleeves and tail are visual only.
- The ollie searches for contact intervals. Flips and shove-its start from a stroke pattern but fit impulses and catch stance. Unset landing coordinates are solver variables; an edit overrides only that component. Preserve open-loop experiments: weakening a pop, flick or catch must be allowed to fail. Never silently refit to rescue an edited attempt.
- A preset should clear its obstacle, catch where applicable, land without wheel bite or balance loss and stand back up inside joint limits. The obstacle measures swept clearance, not collision response. On a limit violation, playback stops before `joints.first`; `requested` is diagnostic, not a successful run. Don't loosen limits to make a test pass.

| ID | Technique to preserve |
| --- | --- |
| 0 Hippie jump | Start over bolts. Rider clears a four-deck-high rod; wheels stay down. |
| 1 Ollie | Boned over four decks. Guide foot sends the board forward, rear shoe edge draws it back for a two-truck landing. Don't prescribe a contact count. |
| 2 Kickflip / 3 Heelflip | Forward-down toe / heel flick, rear foot catches first. Open the arms for balance without a large compensating swing. |
| 4 FS / 5 BS pop shove-it | Bent rear knee through scoop. Down first, then sweep toe-side / heel-side as wheels unload. Front foot catches flat near the apex. Land parallel, offset heel-side / toe-side respectively. |

Flips and shove-its clear three decks. For non-scoop pops, look for coordinated rear knee and ankle extension at tail strike. Treat these as technique goals, not hardcoded poses or times.

## Diagnose and verify

For a timestamp report, identify the trick, settings, stance, view and **simulation** time. Inspect neighboring milliseconds and the same phase on both sides of the change. Compare Feet and Legs with Skater to separate solver motion from skinning or camera artifacts. Check the fitted joints, not just targets. Scrub through release, flick/scoop, catch, compression and standing; a still frame can hide a velocity spike.

After `npm run wasm`, run this focused probe from the root with `node --input-type=module` on stdin. Change `id` and the sample time as needed. This is a diagnostic, not the regression suite.

```js
import { readFile } from 'node:fs/promises';
import { loadModel, preset, tricks } from './src/model.js';
const solve = await loadModel(await readFile('public/physics.wasm'));
const id = 3;
const m = solve(id, preset(id));
const { strike, release, catchTime, land, finish, balanceLost } = m;
console.log(tricks[id], { strike, release, catchTime, land, finish, balanceLost,
  firstLimit: m.joints.first, clearance: m.obstacle?.clearance, bite: m.trucks.bite });
console.log(m.at(Math.min(500, finish)));
```

- Physics: `npm run wasm` then `node scripts/physics.js`. Includes motion checks and, **only if the PMX is installed**, `scripts/skater-physics.js` for skinned rig and clearance. Cover the affected presets and plausible failing inputs; prefer observable outcomes to exact solver coefficients.
- UI: `npm run build` then `node scripts/browser.js`. Uses Playwright Chromium (`npx playwright install chromium`) or installed Chrome with WebGPU. Inspect the relevant `.playwright/` screenshots and actual playback. Report any skipped model or GPU coverage.
- Full integration: `npm run verify` builds and runs both suites. Don't repeat the full suite for each tuning iteration. Report what actually ran, any remaining physical tradeoffs and reproducible settings for unresolved issues.

## Intro and audio

`npm run intro -- intro-new.mp4` requires the local model, browser and FFmpeg. Use a fresh filename; bare names go under `videos/`. Default is portrait 720×1280 at 30 fps. `--draft` is landscape, not a portrait preview. `scripts/intro-scene.js` owns the edit, cameras, speed ramps and HUD; `scripts/intro.js` encodes. Only the final trick rolls out. Map cues through the film clock, not wall time. Inspect the encoded frames and audio around the cuts.

`src/impacts.js` derives shared board cues from contact. Hippie jump has quieter unloaded rolling and no wheel landing hit. Hold rolling through the outgoing wipe, then de-click. The tracked renderer produces board audio; separate music mixes are local assets. Preserve source credits in the app and video.
