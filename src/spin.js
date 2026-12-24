import { Quaternion, Vector3 } from 'three/webgpu';
import { collocate } from './actuation.js';
import { profile } from './geometry.js';

const phases=[.1,.5,.9]; // same support knots as collocate()
const orientation=new Quaternion(), normal=new Vector3();

// Resolve the measured push against the local kick, including the last
// part of toe-off if it overlaps the scoop. Reserve a little grip between
// samples, as for the ollie's slide. Return excess shear in N.
function slip(p,u,f) {
  const offset=(p.scoop ? u*u*u : u)-.5;
  const x=p.point[0]+p.slide*offset, z=p.point[2]+p.across*offset, h=.0001;
  const nx=(profile(x-h,z)-profile(x+h,z))/(2*h);
  const nz=(profile(x,z-h)-profile(x,z+h))/(2*h);
  normal.set(nx,1,nz).normalize().applyQuaternion(orientation.set(f.qx,f.qy,f.qz,f.qw));
  const X=p.foot ? f.rightForceX : f.leftForceX;
  const Y=p.foot ? -f.right : -f.left;
  const Z=p.foot ? f.rightForceZ : f.leftForceZ;
  const pressure=-(X*normal.x+Y*normal.y+Z*normal.z);
  return Math.max(0,Math.sqrt(Math.max(0,X*X+Y*Y+Z*Z-pressure*pressure))-.78*pressure);
}

// Solve in impulse coordinates, not force ratios: changing guide pressure
// need not also change horizontal momentum. Takeoff stays fixed. Both
// interception times and the subsequent pad loads vary on every trial.
export function spinFlight(trick,seed,evaluate) {
  const shove=trick>=4, sign=trick===2 || trick===5 ? -1 : 1;
  // The board lands heel-side on FS, toe-side on BS. Its target is
  // independent of how far off center the rear shoe starts the scoop.
  const landingOffset=shove ? -sign*.025 : 0;
  const commands={...seed}, controls=[];
  function vary(key,scale,lo=-8,hi=8) {
    const value=key==='forward' ? seed.guide*seed.forward : seed[key];
    controls.push({key,value,scale,lo,hi});
  }
  vary('guide',.025,.1);
  vary('forward',.04,0);
  vary('side',.02);
  vary('rear',.05,.1);
  vary('front',.05,.1);
  if (shove) {
    vary('scoop',.025);
    vary('push',.04);
    vary('back',.04,.1);
    vary('frontX',.04);
    vary('frontZ',.04);
    for (const key of ['frontPressure','backPressure']) vary(key,.002,-.024,.024);
    vary('edge',.002,-.06,.06);
    vary('scoopZ',.002,-.04,.04);
  } else {
    vary('rearSide',.04);
    vary('frontSide',.04);
  }

  // Condense the full articulated motion about the loaded strokes. Native
  // supports use the same pulse indices as the integrator, including the
  // initial drive and travel pulses that do not participate in shooting.
  const initial=evaluate(seed), {optimizer}=initial;
  // One station per shoe, shared by braking, descent and roll-away.
  // Reflect both deck axes after a half-turn. Pressure is a distinct
  // control: shifting it within the shoe must not move the ankle.
  const hand=shove ? -1 : 1;
  commands.landing=[];
  for (const {foot,grip} of initial.returns) {
    const station={side:grip.side,x:Math.abs(grip.x),z:hand*grip.z,angle:grip.angle};
    commands.landing[foot]=station;
    function coordinate(key,scale,lo,hi) {
      controls.push({station,key,value:station[key],scale,lo,hi});
    }
    coordinate('x',.010,.11,.24);
    coordinate('z',.010,-.055,.055);
    coordinate('angle',4,-20,65);
  }
  const freeTilt=trick>=3;
  if (freeTilt) {
    // Use the interior of the descent, leaving the last fifth free of
    // commanded pressure before the wheels supply their own reaction.
    const [a,b]=initial.returns;
    const stop=Math.max(a.grip.plant+a.width,b.grip.plant+b.width);
    commands.holdWidth=.8*(initial.land-stop);
    for (const key of ['frontToe','frontHeel','rearToe','rearHeel']) {
      controls.push({key,value:0,scale:.02,lo:0,hi:2});
      commands[key]=0;
    }
  }
  const body=evaluate(commands,true), {settings}=body;
  const first=body.pulses.findIndex(p=>p.strike);
  const strokes=body.pulses.slice(first).concat(body.returns);
  const origin=phases.length*first;
  collocate(body,strokes,optimizer.supports.subarray(origin*optimizer.supportSize));
  // Squared normalized moment plus squared normalized joint power. Freeze
  // the measured 1 ms speeds in this local model; trial moments still vary
  // with both the contact wrench and the projected posture.
  const f={}, state={}, effort=[];
  for (const p of strokes) for (const u of phases) {
    body.joints.read(body.strike+p.start+p.width*u-.25,p.foot,state);
    // A long hold shouldn't cost as little as a brief pressure peak at
    // the same torque. Integrate the squared effort over its duration.
    const weight=freeTilt ? Math.sqrt(p.width/24) : 1;
    effort.push(weight*Math.hypot(1,state.kneeSpeed/settings.kneeSpeed)/settings.kneeTorque,
      weight*Math.hypot(1,state.ankleSpeed/settings.ankleSpeed)/settings.ankleTorque);
  }
  // Sample the solved knees in deck coordinates across the transfer.
  // Minimize transverse shin levers, not distance from a preset stance.
  const supports=[], shoes=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  for (const t of [body.returns[1].grip.plant,body.land,body.landing.rolling]) {
    body.at(t,f);
    const {legs}=body.poseAt(shoes,f,t);
    orientation.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (const [i,leg] of legs.entries()) {
      normal.copy(leg.knee);
      normal.y-=f.y;
      normal.applyQuaternion(orientation);
      supports.push({i,x:normal.x*hand*(i?-1:1),z:normal.z*hand});
    }
  }
  const rad=Math.PI/180;
  const neutral=commands.landing.map(g=>({...g}));
  let rows;

  function residual(x,r,trial,pass) {
    for (let i=0;i<x.length;i++) {
      const {station,key}=controls[i];
      (station??commands)[key]=x[i];
    }
    commands.forward/=commands.guide;
    const m=evaluate(commands), {at,catchTime,land,returns}=m;
    const stop=catchTime!==null && returns[1]?.grip ?
      Math.max(returns[0].grip.plant+returns[0].width,returns[1].grip.plant+returns[1].width) : land;
    if (!m.wheels || m.obstacle.clearance===null || (shove && m.level===null) || stop+(commands.holdWidth??0)>=land) {
      // A missed contact has no valid articulated stencil. Keep the active
      // residual dimension for the line search and reject this step.
      r.length=rows;
      r.fill(0); r[0]=1e4;
      return;
    }
    r.length=0;
    // Momentum and slip immediately before impact, never the rebounding
    // truck's impulse. Integrated angles disambiguate a missed revolution.
    at(land-1,f);
    r.push((m.roll-(shove ? 0 : sign*2*Math.PI))/.018,m.pitch/.009,
      (m.yaw-(shove ? sign*Math.PI : 0))/(shove ? .002 : .004),f.lx/.009,f.ly/(shove ? .009 : .09),f.lz/.16,
      (f.x-f.riderX)/.002,(f.z-f.riderZ-landingOffset)/.003,
      (f.vx-f.riderVx)/.16,(f.vz-f.riderVz)/(shove ? .025 : .045),(m.obstacle.clearance-.018)/.003);
    if (shove) {
      // Leave enough bend to absorb the landing. Interpolate the last
      // fraction of a millisecond before the wheels take load.
      const reach=f.riderY-.082-f.riderVy*(f.y-.082)/f.vy;
      r.push((reach-.912)/.0015,(commands.front+commands.back)/5);
      // Cross level by toe-off, not late on the way down.
      at(m.strike+m.pulses[first].width,f);
      r.push(f.pitch/.008,f.roll/.02,(f.pitch+.002)/.0008);
    }
    at(catchTime,f);
    r.push(f.vy/(shove ? .008 : .32));
    if (!freeTilt) r.push(f.pitch/.11);
    if (shove) {
      // Stop the half-turn, not the other two axes. Keep the early
      // leveling stroke and the landing boundary conditions.
      at(stop,f);
      r.push(Math.sin(f.yaw)/.004);
    }
    for (const {i,x,z} of supports) {
      const g=commands.landing[i], yaw=g.angle*rad;
      r.push(((x-g.x)*Math.cos(yaw)-(z-g.z)*Math.sin(yaw))/.08);
    }
    let knot=origin, index=0;
    for (let i=first;i<m.pulses.length+returns.length;i++) {
      const p=i<m.pulses.length ? m.pulses[i] : returns[i-m.pulses.length];
      // Rotation about the ball also moves the ankle. Split displacement
      // of the pressure lever from displacement of the leg in the stencil.
      let dx=0,dz=0;
      if (p.grip) {
        const before=neutral[p.foot], ref=strokes[i-first];
        const a=before.angle*rad, b=p.grip.angle*rad, length=.35*settings.shoe*hand;
        dx=(p.foot ? -length : length)*(Math.sin(b)-Math.sin(a));
        dz=p.point[2]-p.grip.z-(ref.point[2]-ref.grip.z)+length*(Math.cos(b)-Math.cos(a));
      }
      let flex,bend,bank;
      for (const u of phases) {
        const t=m.strike+p.start+u*p.width;
        const [gap,limit,knee,ankle,q,b,h]=optimizer.leg(knot++,t,u,!trial && !pass,dx,dz);
        r.push(gap/.001,limit/.015,knee*effort[index++],ankle*effort[index++],
          Math.max(0,Math.abs(knee)-settings.kneeTorque)/10,Math.max(0,ankle-settings.ankleTorque)/5,
          slip(p,u,at(t-.25,f))/2);
        if (flex!==undefined) {
          const rate=Math.abs(q-flex)*2500/p.width;
          const swing=Math.hypot((b-bend)*Math.cos((h+bank)/2),h-bank)*2500/p.width;
          r.push(rate/settings.kneeSpeed,swing/settings.ankleSpeed,
            Math.max(0,rate-settings.kneeSpeed)/.25,Math.max(0,swing-settings.ankleSpeed)/.25);
        }
        flex=q; bend=b; bank=h;
      }
    }
    rows=r.length;
  }
  optimizer.shoot(controls,residual,freeTilt ? 16 : 3);
  return commands;
}
