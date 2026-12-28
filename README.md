# sk8sim

[Open the simulator](https://sk8sim.c31.io/) in a WebGPU-capable browser.

What happens if you catch a kickflip a little farther back on the tail? sk8sim models how a skater and skateboard push against each other, from takeoff through roll-away. The board responds to forces at the shoes, the ground and the air rather than following a keyframed path.

Presets include the hippie jump, ollie, kickflip, heelflip, and both frontside and backside pop shove-its. Switch between **Regular** and **Goofy** to mirror the motion and loads.

## Try an experiment

1. Choose **Kickflip** and select **Landing** in **Trick breakdown**. Note the wheel load on each truck.
2. Open **Foot setup → Landing**. In Regular stance, move **Right · tail** one step to the right to catch the board farther back.
3. Compare the nose and tail loads at touchdown. The impact can shift from one truck to the other even when the landing time stays the same.
4. Select **Reset inputs** to return to the preset.

Scrub the timeline in 1 ms steps or play at 0.1× to see when each shoe makes contact. **Feet** shows the shoes and board. **Legs** adds the joints, center of mass and angular momentum plots. **Skater** shows the same motion on a full character rig.

## How it works

The simulation runs in a browser worker. A C rigid-body solver integrates the board’s motion at 2 kHz, and a C++ solver fits the rider’s pose to the shoe contacts, balance and joint limits. Both compile into one WebAssembly module. Three.js renders the recorded motion with WebGPU.

The ollie solver searches for when and where each foot should push. Flips and shove-its start with a pattern of pushes and fit their impulses and catch positions. Presets ship with the fitted commands, not frames. The browser still computes motion, forces and joint loads. Changing a landing slider overrides just that coordinate. The solver won’t silently adjust the other inputs to save a missed catch.

- **Joint limits:** Playback stops at the last feasible sample. **Inspect requested motion** shows what the rider was asked to do, not a successful attempt.
- **Obstacle clearance:** A negative gap means the board or rider clipped the obstacle. The obstacle measures clearance but doesn’t apply a collision force.

Open **Model notes** in the simulator for assumptions, units and references. These are estimates for one modeled rider, not measurements or coaching advice.

## Run locally

Install Node.js 22.12 or newer with npm, LLVM `clang` with the `wasm32` target, and `wasm-ld` on your `PATH`. No Emscripten or C++ runtime is required.

```sh
git clone https://github.com/c31io/sk8sim.git
cd sk8sim
npm ci
npm run dev
```

Open the localhost URL printed by Vite. **Feet** and **Legs** work without extra assets. For **Skater**, follow [the model setup instructions](SKATER.md). Keep the local model server on localhost.

`npm run dev` compiles WebAssembly before starting Vite. After editing C, C++ or header files, run `npm run wasm` and reload the page. Vite doesn’t rebuild native code on save.

## Fit the presets locally

Run these commands manually on a development machine. They compile WebAssembly first. Neither the dev server nor the production build generates solutions.

```sh
npm run optimize                       # Fit and check all six tricks
npm run optimize -- --trick kickflip   # Replace only the kickflip entry
npm run optimize -- --workers 12       # Limit parallel work to 12 local threads
npm run solutions:verify               # Replay and check saved solutions without searching
```

Use `hippie-jump`, `ollie`, `kickflip`, `heelflip`, `fs-pop-shove-it`, `bs-pop-shove-it` or the corresponding ID (0–5). The default worker limit is the machine’s available parallelism. Independent candidates run concurrently; each worker has its own solver.

The generator checks the recorded motion against a fresh fit before replacing `src/solutions.json`. The hippie jump has no airborne board stroke. All six tricks include separate **Optimize stance** and **Optimize launch** results. These only apply when requested from the unchanged preset. Edits use the browser’s single worker; changes to reference conditions such as preferred catch positions trigger a new fit.

After changing the physics, presets or search, run the full optimization, review the results in the simulator and commit the JSON with the changes. Updating one entry does not refresh the others. The production build rejects missing, stale or damaged solutions. During development, the simulator can fit outdated entries live without writing them to disk.

## Build and test

```sh
npm run build               # Compile WebAssembly and build the site in dist/
node scripts/physics.js     # Check the simulation against the compiled module
node scripts/browser.js     # Exercise the built site in a WebGPU browser
```

`npm run verify` runs all three steps. The browser checks use Playwright Chromium or an installed Chrome. To install Chromium, run `npx playwright install chromium`. Checks that require the optional skater model run only when it’s installed.

## License and credits

The code is available under the [MIT License](LICENSE). The optional skater model, [祀 by 茶叶味香皂](https://www.aplaybox.com/details/model/53A0yW33VBny), is not included or covered by that license. See [SKATER.md](SKATER.md) for its terms.

Board sounds are adapted from [Skateboard_Pop_Shove-It by mbezzola](https://freesound.org/people/mbezzola/sounds/105077/) and [SkateRolling by Lanterr](https://freesound.org/people/Lanterr/sounds/688733/) (CC0).
