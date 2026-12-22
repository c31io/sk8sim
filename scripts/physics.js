import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { loadModel, tricks, stances, surfaces } from '../src/model.js';

const simulate = await loadModel(await readFile('public/physics.wasm'));
const deg = 180 / Math.PI;
let count = 0, worst = 0;
for (const [trick, name] of tricks.entries()) {
  for (const [stance, label] of stances.entries()) {
    let smoothSpeed;
    for (const [surface, ground] of surfaces.entries()) {
      const id = `${name} / ${label} / ${ground}`;
      const m = simulate(trick, stance, surface);
      const landing = m.at(m.land);
      const roll = [0,0,-360,360,0,0][trick];
      const yaw = [0,0,0,0,180,-180][trick] * (stance === 1 ? -1 : 1);
      // Accumulated turns distinguish a full flip from no flip at all.
      const error = Math.hypot(landing.pitch*deg, landing.roll*deg-roll, landing.yaw*deg-yaw);
      assert.ok(error <= 15, `${id}: ${error}° off target`);
      worst = Math.max(worst,error);
      const up = Math.cos(landing.pitch)*Math.cos(landing.roll);
      assert.ok(up >= Math.cos(15/deg), `${id}: inverted deck`);
      assert.ok(Math.abs(m.clearance) < .008, `${id}: wheel gap ${m.clearance} m`);
      assert.equal(Math.sign(landing.x), [1,-1,-1,1][stance], id);
      assert.equal(m.end, trick ? [-1,1,-1,1][stance] : 0, id);
      if (surface) assert.ok(landing.speed < smoothSpeed, `${id}: rolling resistance`);
      else smoothSpeed = landing.speed;
      const sample = {};
      let peak = 0, impulse = 0;
      for (let ms = 0; ms <= m.land; ms++) {
        const f = m.at(ms,sample);
        assert.ok(Object.values(f).every(Number.isFinite), `${id}: nonfinite sample ${ms}`);
        assert.ok(f.left >= 0 && f.right >= 0, `${id}: negative push`);
        peak = Math.max(peak,f.y);
        if (ms < m.release) impulse += (f.left + f.right - 65*9.81) * .001;
        if (trick && ms > m.release && ms < m.land) {
          const t = (ms-m.release)/1000;
          const height = m.at(m.release).y + t*m.boardVz - 4.905*t*t;
          assert.ok(Math.abs(f.y - height) < 1e-8, `${id}: non-ballistic at ${ms}`);
        }
      }
      assert.ok(trick ? peak > .23 : peak < .09, `${id}: board height ${peak} m`);
      assert.ok(impulse > 100 && impulse < 200, `${id}: rider impulse ${impulse}`);
      for (const foot of m.feet) {
        assert.ok(foot.peak > 0 && foot.time > 0 && foot.time < m.snap, `${id}: missing preload`);
        assert.ok(Math.abs(foot.x) < .415 && Math.abs(foot.z) < .103, `${id}: off-deck contact`);
      }
      count++;
    }
  }
}
assert.equal(count,48);
console.log(`${count}/48 wheels-down landings. Worst rotation error: ${worst.toFixed(2)}°.`);
