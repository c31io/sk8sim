import { Quaternion, Vector3 } from 'three/webgpu';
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
  const view = (address,length) => new Float64Array(wasm.memory.buffer,address,length);
  const raw = view(wasm.samples(),3201*fields.length);
  const curves=[0,1].map(i=>view(wasm.curve(i),3200));
  const initial = view(wasm.state(),32);
  const stride=15;
  const commands = view(wasm.inputs(),wasm.capacity()*stride);
  const optimizer=shooting(wasm,view);
  panels(view(wasm.airfoil(),64*7));
  contactHull(view(wasm.probes(),18*4));
  const {at,gripDirection}=boardSamples(raw);
  // Two planted shoes leave one undetermined force: equal and opposite
  // traction along the line joining the pressure points. It produces
  // exactly zero resultant AND zero couple on each body. On landing the
  // baseline already includes braking, steering and the balance response.
  function distribute(model) {
    const f={}, feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
    const span=new Vector3(), point=new Vector3(), arm=new Vector3(), force=new Vector3(), slope=new Vector3();
    let moment,stiffness;
    // Minimize the sum of squared contact moments |r × (F ± k d)|².
    // Include the whole loaded chain when absorbing and standing up.
    function joint(center,sign) {
      arm.subVectors(point,center);
      slope.crossVectors(arm,span);
      moment+=sign*slope.dot(arm.cross(force));
      stiffness+=slope.lengthSq();
    }
    function resolve(t,landing) {
      if (!f.left || !f.right) return;
      const {legs}=model.poseAt(feet,f,t);
      span.set(f.leftPointX-f.rightPointX,f.leftPointY-f.rightPointY,f.leftPointZ-f.rightPointZ);
      moment=stiffness=0;
      let room=Infinity;
      for (let i=0;i<2;i++) {
        if (i) {
          point.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ);
          force.set(f.rightForceX,-f.right,f.rightForceZ);
        } else {
          point.set(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
          force.set(f.leftForceX,-f.left,f.leftForceZ);
        }
        // Reserve enough friction even for the shoe losing normal load.
        room=Math.min(room,-.8*force.y-Math.hypot(force.x,force.z));
        const sign=i ? 1 : -1;
        joint(legs[i].hip,sign);
        if (landing) {
          joint(legs[i].knee,sign);
          joint(legs[i].ankle,sign);
        }
      }
      if (room<=0 || !stiffness) return;
      const cap=room/(Math.hypot(span.x,span.z)+.8*Math.abs(span.y));
      // Let the scoop take over without creating a second, opposing
      // cross-deck shove while the wheels are still loaded.
      const u=!landing && model.trick>=4 ? Math.max(0,Math.min(1,(model.snap-t)/80)) : 1;
      span.multiplyScalar(u*u*(3-2*u)*Math.max(-cap,Math.min(cap,moment/stiffness)));
      const j=t*fields.length;
      raw[j+loads]-=span.y; raw[j+loads+1]+=span.y;
      raw[j+shear]+=span.x; raw[j+shear+1]+=span.z;
      raw[j+shear+2]-=span.x; raw[j+shear+3]-=span.z;
    }
    if (model.end) for (let t=0;t<model.snap+model.overlap && t<=model.finish;t++) {
      at(t,f);
      resolve(t,false);
    }
    if (!model.landing) return;
    // The saved wheel-impact sample precedes the first absorption pulse.
    for (let t=model.land+1;t<=model.finish;t++) {
      at(t,f);
      resolve(t,true);
      for (let i=0;i<2;i++) {
        const foot=model.landing.feet[i], load=raw[t*fields.length+loads+i];
        if (load>foot.peak) { foot.peak=load; foot.time=t; }
      }
    }
  }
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
    return {strike:integrate(pulses,duration),at,raw,duration,integrate,gripDirection,optimizer,distribute,
      snapshot:finish=>raw.slice(0,(finish+1)*fields.length),
      flight:(contacts,end,linear)=>integrate(contacts,end,0,true,linear)};
  };
}
