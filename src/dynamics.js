import { bodySolver } from './body-motion.js';
import { contactHull, panels } from './geometry.js';
import { shooting } from './shooting.js';
import { steering, progression, axleInertia, dampingRatio, stockStiffness, wheelGap } from './trucks.js';

// Frame in physics.c; gripDirection reads just the load and shear pairs.
const frameStride=52, loads=13, shear=30;

// Live WASM views and transferred recordings have the same frame layout.
export function boardSamples(raw,goofy=false) {
  function at(ms, out = {}) {
    // Fixed property stores keep the same reusable frame fast across the
    // millions of reads in the catch search and obstacle sweeps.
    let j=Math.round(ms)*frameStride;
    out.x=raw[j++]; out.y=raw[j++]; out.z=raw[j++];
    out.qx=raw[j++]; out.qy=raw[j++]; out.qz=raw[j++]; out.qw=raw[j++];
    out.vx=raw[j++]; out.vy=raw[j++]; out.vz=raw[j++];
    out.lx=raw[j++]; out.ly=raw[j++]; out.lz=raw[j++];
    out.left=raw[j++]; out.right=raw[j++];
    out.gap=raw[j++]; out.contact=raw[j++]; out.normalImpulse=raw[j++];
    out.airX=raw[j++]; out.airY=raw[j++]; out.airZ=raw[j++];
    out.torqueX=raw[j++]; out.torqueY=raw[j++]; out.torqueZ=raw[j++];
    out.leftPointX=raw[j++]; out.leftPointY=raw[j++]; out.leftPointZ=raw[j++];
    out.rightPointX=raw[j++]; out.rightPointY=raw[j++]; out.rightPointZ=raw[j++];
    out.leftForceX=raw[j++]; out.leftForceZ=raw[j++];
    out.rightForceX=raw[j++]; out.rightForceZ=raw[j++];
    out.riderX=raw[j++]; out.riderY=raw[j++]; out.riderZ=raw[j++];
    out.riderVx=raw[j++]; out.riderVy=raw[j++]; out.riderVz=raw[j++];
    out.riderLx=raw[j++]; out.riderLy=raw[j++]; out.riderLz=raw[j++];
    out.tailLean=raw[j++]; out.tailRate=raw[j++];
    out.noseLean=raw[j++]; out.noseRate=raw[j++];
    out.tailLoad=raw[j++]; out.noseLoad=raw[j++]; out.maxLean=raw[j++];
    out.leftTwist=raw[j++]; out.rightTwist=raw[j++];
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
      const base=i*frameStride;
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
  const raw = view(wasm.samples(),3201*frameStride);
  const curves=[0,1].map(i=>view(wasm.curve(i),3200));
  const toe=view(wasm.toeMotion(),8+3*3201);
  const shoe=view(wasm.slideDrive(),4+7*401), tail=view(wasm.tailResponse(),28);
  const legDrive=view(wasm.legDrive(),28), leg=view(wasm.legResult(),7+321*27);
  function response() {
    const [onset,off,loaded,firstX,lastX]=tail;
    const effect=i=>({pitch:tail[i],lift:tail[i+1]});
    return {onset,off,loaded,firstX,lastX,normal:effect(5),shear:effect(7),ground:effect(9),
      rear:effect(11),other:effect(13),speed:tail[15],pitch:tail[16],
      rise:tail[17],entry:tail[18],pressure:tail[19],friction:tail[20],impact:tail[21],pop:tail[22],drift:tail[23],
      earlyNormal:effect(24),earlyShear:effect(26)};
  }
  const initial = view(wasm.state(),32);
  const stride=15;
  const commands = view(wasm.inputs(),wasm.capacity()*stride);
  const rider=bodySolver(wasm,view);
  const optimizer=shooting(wasm,view);
  optimizer.collocate=rider.collocate;
  panels(view(wasm.airfoil(),64*7));
  contactHull(view(wasm.probes(),18*4));
  const {at,gripDirection}=boardSamples(raw);
  function pack(pulses) {
    pulses.forEach(({start,width,point,force,foot=0,strike=false,flat=false,curve,scoop,motion,driveGain,leg,
      onset,vertical,verticalGain,rampIn,rampOut,motor,friction=.8,transfer,passive,slide=0,rise=0,across=0,brakeRadius=0},i) => {
      if (curve) {
        if (curve.length!==2*width) throw new RangeError('Expected two force samples per millisecond');
        curves[foot].set(curve);
      }
      if (vertical || motor) {
        const offset=5+3*3201;
        toe[offset]=transfer;
        toe[offset+1]=motor ? (motor.length-4)/7-1 : Math.ceil(2*(onset+width-transfer));
        toe[offset+2]=friction;
        toe[4+2*3201]=verticalGain;
      }
      if (motor) {
        if (motor.length<18 || (motor.length-4)%7 || motor.length>shoe.length)
          throw new RangeError('Expected a guide motor of at most 200 ms');
        shoe.set(motor);
      } else if (motion) {
        const count=motion.length/2, offset=1+2*3201;
        if (count<2 || count>3201 || count!==(scoop ? Math.ceil(width)+1 : vertical.length))
          throw new RangeError('Expected toe velocities through release');
        toe[0]=driveGain;
        toe.set(motion,1);
        toe[offset]=count-1;
        if (vertical) {
          toe[offset+1]=rampIn;
          toe[offset+2]=rampOut;
          toe.set(vertical,offset+4);
        }
      }
      if (leg) {
        if (leg.effort.length!==15) throw new RangeError('Expected three sets of joint excitations');
        legDrive[0]=leg.scale; legDrive[1]=leg.travel; legDrive[2]=leg.shoe;
        legDrive[3]=leg.yaw; legDrive[4]=initial[20];
        legDrive[5]=leg.kneeLimit; legDrive[6]=leg.ankleLimit;
        legDrive.set(leg.effort,7);
        legDrive.set(leg.stance,22);
      }
      const shape=leg ? 8 : motor ? 7 : motion ? (scoop ? 5 : 6) : passive ? 4 : scoop ? 3 : curve ? 2 : +flat;
      commands.set([onset??start,width,...point,...force,foot,+(strike && onset===undefined),shape,slide,rise,across,brakeRadius],i*stride);
    });
    return pulses.length;
  }
  function integrate(pulses,duration,resume=0,from=-1,through=0) {
    const strike = wasm.simulate(pack(pulses),duration,resume,from,through);
    if (strike === -2) throw new RangeError(`Expected at most ${wasm.capacity()} pulses and 3200 ms`);
    if (strike===-3) throw new RangeError('Rear shoe did not unload within the leg workspace');
    return strike;
  }
  return function run({position=[0,.064,0], velocity=[3.6,0,0], momentum=[0,0,0], orientation=[0,0,0,1],
    rolling=.014, restitution=.46, gravity=9.81, wind=[0,0,0], density=1.225, pulses=[], duration=1100,
    riderMass=0,gripUntil=0,riderOffset=[0,.568,0],stiffness=stockStiffness,carve=0,transfer=0},search=false) {
    const damping=2*dampingRatio*Math.sqrt(stiffness*axleInertia);
    initial.set([...position,...velocity,...momentum,...orientation,rolling,restitution,gravity,...wind,density,riderMass,gripUntil,...riderOffset,
      stiffness,progression,axleInertia,damping,steering,carve,transfer]);
    function replay(commands,time,through) {
      return integrate(commands,duration,0,search ? time : -1,through);
    }
    const strike=replay(pulses,0);
    return {strike,at,raw,duration,integrate,gripDirection,optimizer,rider,response,tail,leg,
      relaunch(commands,from=Math.floor(strike)) { this.strike=replay(commands,from); },
      catchAt:replay,
      snapshot:finish=>raw.slice(0,(finish+1)*frameStride),
      flight:(contacts,end,linear)=>wasm.flight(pack(contacts),end,linear)};
  };
}
