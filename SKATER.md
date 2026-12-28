# Skater model

[《明日方舟：终末地》祀 by 茶叶味香皂](https://www.aplaybox.com/details/model/53A0yW33VBny) · Aplaybox model 53A0yW33VBny

Download the original `【明日方舟：终末地】祀_by_茶叶味香皂_cebfb4069aed02a58a7eaa8da0e18bd5.zip` from the author. The supported archive has SHA-256 `b91c996ff7b482ec1d18fda34c980992479fa7b89c8d08e5e8767625f05bce52`.

Use Node.js with npm and LLVM’s `clang` and `wasm-ld` on `PATH`. The dev server and production build compile the board (C17) and the articulated rider (C++20) into `public/physics.wasm`. No Emscripten SDK or C++ runtime is required. After editing native sources, run `npm run wasm` and reload the page to restart the simulation worker.

```sh
npm ci
npm run skater -- "path/to/the/downloaded.zip"
npm run dev
```

Select **Skater**. The installer verifies the archive and extracts it into `.skater/`. The local Vite development and preview servers serve the files directly. For **Legs** and **Feet**, skip the installer. All three views use the same solved joint motion; the mesh is not required for the physics.

Run `npm run verify` to build and check the simulation and browser. With the model installed, the physics checks also exercise the skinned rig.

The Skater view uses [Warfarin Studio’s Si viewer](https://studio.warfarin.wiki/char?id=chr_0036_jsspsi) as its lighting reference (Shading, Rim lights and Shadows on). Keep the archive’s `other tex/` folder alongside `textures/` for the material maps. No network connection to the viewer is needed.

For the arm swing reference, open **Animations → Featured → Movement → Jump** in the viewer. The simulator uses its own balance and contact timing. The rider returns to a neutral standing position after landing.

For facial expressions, place your Warfarin Studio Si face data in `.skater/409d25bbc9d7dbe7.json` alongside the PMX before starting Skater or packing the rig. The eyes, brows and mouth hold **Serious A** through touchdown and blend to **Confidence A** during landing compression. Without the optional file the face stays neutral. Keep the source local.

The author's `.skater/ReadMe.txt` governs use. Keep the model for personal, noncommercial display. Do not redistribute it, extract parts for other models or expose the local server publicly. The assets are ignored by Git and excluded from `dist/`.

## Skater on Vercel

Visitors select **Skater** without signing in. The server reads one fixed runtime from private Blob storage and streams it through `/api/skater`. Anyone who can access the site can save the processed geometry and textures. The private store protects the storage credentials and other objects. It does not grant redistribution rights. Confirm permission for public delivery before connecting a model to a public project.

If the runtime already exists, connect its existing private Blob store to the Vercel project for Production and redeploy. The function uses the connected store’s server credentials. No viewer password or client-side token is needed. Feet and Legs work without storage.

Browsers can cache a successful `/api/skater?v=2` response for one year, subject to eviction. The unversioned endpoint and errors remain uncached. For a replacement rig, increment `rigVersion` in `src/rig-version.js` before packing. Upload and verify the new file before deploying the change. This updates the browser URL and private Blob path together. Keep the previous file for rollbacks. The version inside the binary manifest describes the file format and can stay the same.

For a new store:

1. Install the model locally as above. Run `npm run skater:pack` to create `.skater/si-v2.sk8rig`. The packer checks the binary geometry against the render buffers. It includes joint pivots, the two facial poses when installed, hair limits, material settings, shader maps and the author's credit. It omits the source JSON, PMX file, morphs, unrelated dynamics and unused maps.
2. In the project's Storage tab, create a **Private** Blob store. For local upload, select **Add a read-write token env var to this connection** and put `BLOB_READ_WRITE_TOKEN=...` in the ignored `.env.local` beside `package.json`. Never prefix a secret with `VITE_`.
3. Run `npm run skater:upload` locally. It rebuilds the package, uploads only `skater/si-v2.sk8rig` and verifies a private read byte for byte. It will not overwrite an existing object. No model files are needed at build time.

To check anonymous loading, run `npm run build`, `npm run skater:pack` and `node scripts/runtime-skater.js`. This uses loopback Chromium and substitutes a local file for the private Blob response. To check the real store instead, run `node --env-file=.env.local scripts/runtime-skater.js --live`. Normal localhost development and preview still use the original PMX.
