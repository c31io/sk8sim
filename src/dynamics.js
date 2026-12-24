import { bodySolver } from './body-motion.js';
import { contactHull, panels } from './geometry.js';
import { shooting } from './shooting.js';
import { steering, progression, axleInertia, dampingRatio, stockStiffness, wheelGap } from './trucks.js';

const fields = ['x','y','z','qx','qy','qz','qw','vx','vy','vz','lx','ly','lz',
  'left','right','gap','contact','normalImpulse','airX','airY','airZ','torqueX','torqueY','torqueZ',
  'leftPointX','leftPointY','leftPointZ','rightPointX','rightPointY','rightPointZ',
  'leftForceX','leftForceZ','rightForceX','rightForceZ',
  'riderX','riderY','riderZ','riderVx','riderVy','riderVz','riderLx','riderLy','riderLz',
  'tailLean','tailRate','noseLean','noseRate','tailLoad','noseLoad','maxLean',
  'leftTwist','rightTwist'];

const loads = fields.indexOf('left');
const shear = fields.indexOf('leftForceX');

// Live WASM views and transferred recordings have the same frame layout.
export function boardSamples(raw,goofy=false) {
  function at(ms, out = {}) {
    const offset = Math.round(ms)*fields.length;
    for (let i=0;i<fields.length;i++) out[fields[i]]=raw[offset+i];
    if (goofy) {
      // Reflect across the track. Angular quantities are axial vectors:
      // flip X and Y, not Z. The nose still travels along +X.
      out.z=-out.z; out.vz=-out.vz; out.airZ=-out.airZ;
      out.riderZ=-out.riderZ; out.riderVz=-out.riderVz;
      out.qx=-out.qx; out.qy=-out.qy;
      out.lx=-out.lx; out.ly=-out.ly;
      out.riderLx=-out.riderLx; out.riderLy=-out.riderLy;
      out.torqueX=-out.torqueX; out.torqueY=-out.torqueY;
      out.tailLean=-out.tailLean; out.noseLean=-out.noseLean;
      out.tailRate=-out.tailRate; out.noseRate=-out.noseRate;
      const {left,leftPointX,leftPointY,leftPointZ,leftForceX,leftForceZ,leftTwist}=out;
      out.left=out.right; out.right=left;
      out.leftPointX=out.rightPointX; out.rightPointX=leftPointX;
      out.leftPointY=out.rightPointY; out.rightPointY=leftPointY;
      out.leftPointZ=-out.rightPointZ; out.rightPointZ=-leftPointZ;
      out.leftForceX=out.rightForceX; out.rightForceX=leftForceX;
      out.leftForceZ=-out.rightForceZ; out.rightForceZ=-leftForceZ;
      out.leftTwist=-out.rightTwist; out.rightTwist=-leftTwist;
    }
    out.clearance=wheelGap(out.maxLean);
    const {qx:x,qy:y,qz:z,qw:w}=out;
    out.roll = Math.atan2(2*(w*x-y*z),1-2*(x*x+z*z));
    out.pitch = Math.asin(Math.min(1,Math.max(-1,2*(x*y+w*z))));
    out.yaw = Math.atan2(2*(w*y-x*z),1-2*(y*y+z*z));
    return out;
  }
  // Direction of the net shoe impulse in the requested contact window.
  // Read only the six force channels, leaving the solver's samples intact.
  function gripDirection(t,first,last,weights,out) {
    const radius=weights.length-1;
    const stop=Math.min(last,t+radius);
    let lx=0,ly=0,lz=0,rx=0,ry=0,rz=0;
    for (let i=Math.max(first,t-radius);i<=stop;i++) {
      const w=weights[Math.abs(i-t)];
      const base=i*fields.length;
      ly+=raw[base+loads]*w;
      ry+=raw[base+loads+1]*w;
      lx+=raw[base+shear]*w;
      lz+=raw[base+shear+1]*w;
      rx+=raw[base+shear+2]*w;
      rz+=raw[base+shear+3]*w;
    }
    if (goofy) {
      const x=lx,y=ly,z=lz;
      lx=rx; ly=ry; lz=-rz;
      rx=x; ry=y; rz=-z;
    }
    // Retain the instantaneous downward load and its application point.
    if (ly>0) {
      out.leftForceX=out.left*lx/ly;
      out.leftForceZ=out.left*lz/ly;
    }
    if (ry>0) {
      out.rightForceX=out.right*rx/ry;
      out.rightForceZ=out.right*rz/ry;
    }
  }
  return {at,gripDirection};
}
// Views expire on the next run. Units: m, s, kg, N; timeline in milliseconds.
export async function dynamics(bytes) {
  const { instance } = await WebAssembly.instantiate(bytes,{math:Math});
  const wasm = instance.exports;
  wasm.__wasm_call_ctors();
  const view = (address,length) => new Float64Array(wasm.memory.buffer,address,length);
  const raw = view(wasm.samples(),3201*fields.length);
  const curves=[0,1].map(i=>view(wasm.curve(i),3200));
  const initial = view(wasm.state(),32);
  const stride=15;
  const commands = view(wasm.inputs(),wasm.capacity()*stride);
  const rider=bodySolver(wasm,view);
  const optimizer=shooting(wasm,view);
  optimizer.collocate=rider.collocate;
  panels(view(wasm.airfoil(),64*7));
  contactHull(view(wasm.probes(),18*4));
  const {at,gripDirection}=boardSamples(raw);
  function integrate(pulses,duration,resume=0,trial=false,linear=false) {
    pulses.forEach(({start,width,point,force,foot=0,strike=false,flat=false,curve,scoop,passive,slide=0,rise=0,across=0,brakeRadius=0},i) => {
      if (curve) {
        if (curve.length!==2*width) throw new RangeError('Expected two force samples per millisecond');
        curves[foot].set(curve);
      }
      const shape=passive ? 4 : scoop ? 3 : curve ? 2 : +flat;
      commands.set([start,width,...point,...force,foot,+strike,shape,slide,rise,across,brakeRadius],i*stride);
    });
    if (trial) return wasm.flight(pulses.length,duration,linear);
    const strike = wasm.simulate(pulses.length,duration,resume);
    if (strike === -2) throw new RangeError(`Expected at most ${wasm.capacity()} pulses and 3200 ms`);
    return strike;
  }
  return function run({position=[0,.064,0], velocity=[3.6,0,0], momentum=[0,0,0], orientation=[0,0,0,1],
    rolling=.014, restitution=.46, gravity=9.81, wind=[0,0,0], density=1.225, pulses=[], duration=1100,
    riderMass=0,gripUntil=0,riderOffset=[0,.568,0],stiffness=stockStiffness,carve=0,transfer=0}) {
    const damping=2*dampingRatio*Math.sqrt(stiffness*axleInertia);
    initial.set([...position,...velocity,...momentum,...orientation,rolling,restitution,gravity,...wind,density,riderMass,gripUntil,...riderOffset,
      stiffness,progression,axleInertia,damping,steering,carve,transfer]);
    return {strike:integrate(pulses,duration),at,raw,duration,integrate,gripDirection,optimizer,rider,
      snapshot:finish=>raw.slice(0,(finish+1)*fields.length),
      flight:(contacts,end,linear)=>integrate(contacts,end,0,true,linear)};
  };
}
