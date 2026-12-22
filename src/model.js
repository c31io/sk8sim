export const tricks = ['Hippie jump', 'Ollie', 'Kickflip', 'Heelflip', 'FS pop shove-it', 'BS pop shove-it'];
export const stances = ['Regular', 'Switch', 'Fakie', 'Nollie'];
export const surfaces = ['Smooth', 'Rough'];

// Views refer to the current simulation only. One sample per millisecond.
const fields = ['snap', 'release', 'land', 'direction', 'end', 'leftX', 'leftZ', 'rightX', 'rightZ',
  'jumpImpulse', 'spinImpulse', 'spinArm', 'guideImpulse', 'boardVz', 'clearance'];
const channels = ['x', 'y', 'pitch', 'roll', 'yaw', 'left', 'right', 'speed'];

export async function loadModel(bytes) {
  const { instance } = await WebAssembly.instantiate(bytes, { math: Math });
  const wasm = instance.exports;
  const summary = new Float64Array(wasm.memory.buffer, wasm.summary(), fields.length);
  const samples = new Float64Array(wasm.memory.buffer, wasm.samples());
  return (trick, stance, surface) => {
    const land = wasm.simulate(trick, stance, surface);
    if (land < 0) throw new Error('No touchdown in the simulation window');
    const result = { trick, stance, surface };
    fields.forEach((name, i) => result[name] = summary[i]);
    result.at = (ms, out = {}) => {
      const offset = Math.round(ms) * channels.length;
      for (let i = 0; i < channels.length; i++) out[channels[i]] = samples[offset + i];
      return out;
    };
    result.feet = ['left', 'right'].map((side, index) => {
      const foot = { side, x: result[`${side}X`], z: result[`${side}Z`], peak: 0, time: 0, snap: 0 };
      for (let t = 0; t <= result.release; t++) {
        const force = samples[t * channels.length + 5 + index];
        if (t >= result.snap) foot.snap = Math.max(foot.snap, force);
        else if (force > foot.peak) { foot.peak = force; foot.time = t; }
      }
      return foot;
    });
    return result;
  };
}
