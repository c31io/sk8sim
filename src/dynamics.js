import { panels } from './geometry.js';

const fields = ['x','y','z','qx','qy','qz','qw','vx','vy','vz','lx','ly','lz',
  'left','right','gap','contact','normalImpulse','airX','airY','airZ','torqueX','torqueY','torqueZ',
  'leftPointX','leftPointY','leftPointZ','rightPointX','rightPointY','rightPointZ',
  'leftForceX','leftForceZ','rightForceX','rightForceZ'];

// Views expire on the next run. Units: m, s, kg, N; timeline in milliseconds.
export async function dynamics(bytes) {
  const { instance } = await WebAssembly.instantiate(bytes,{math:Math});
  const wasm = instance.exports;
  const view = (address,length) => new Float64Array(wasm.memory.buffer,address,length);
  const raw = view(wasm.samples(),2001*fields.length);
  const initial = view(wasm.state(),23);
  const commands = view(wasm.inputs(),16*11);
  panels(view(wasm.airfoil(),64*7));
  function at(ms, out = {}) {
    const offset = Math.round(ms)*fields.length;
    for (let i=0;i<fields.length;i++) out[fields[i]]=raw[offset+i];
    const {qx:x,qy:y,qz:z,qw:w}=out;
    out.roll = Math.atan2(2*(w*x-y*z),1-2*(x*x+z*z));
    out.pitch = Math.asin(Math.min(1,Math.max(-1,2*(x*y+w*z))));
    out.yaw = Math.atan2(2*(w*y-x*z),1-2*(y*y+z*z));
    return out;
  }
  function integrate(pulses,duration,resume=0) {
    pulses.forEach(({start,width,point,force,foot=0,strike=false,flat=false},i) => {
      commands.set([start,width,...point,...force,foot,+strike,+flat],i*11);
    });
    const strike = wasm.simulate(pulses.length,duration,resume);
    if (strike === -2) throw new RangeError('Expected at most 16 pulses and 2000 ms');
    return strike;
  }
  return function run({position=[0,.064,0], velocity=[3.6,0,0], momentum=[0,0,0], orientation=[0,0,0,1],
    amplitude=0, rolling=.014, restitution=.46, gravity=9.81, wind=[0,0,0], density=1.225, pulses=[], duration=1100,
    riderMass=0,gripUntil=0}) {
    initial.set([...position,...velocity,...momentum,...orientation,amplitude,rolling,restitution,gravity,...wind,density,riderMass,gripUntil]);
    return {strike:integrate(pulses,duration),at,raw,duration,integrate};
  };
}
