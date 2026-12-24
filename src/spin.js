import { Quaternion, Vector3 } from 'three/webgpu';
import { collocate } from './actuation.js';
import { profile } from './geometry.js';

const phases=[.1,.5,.9]; // same support knots as collocate()
const orientation=new Quaternion(), normal=new Vector3();

// Resolve the measured push against the local kick, including the last
// part of toe-off if it overlaps the scoop. Reserve a little grip between
// samples, as for the ollie's slide. Return excess shear in N.
function slip(p,u,f) {
  const x=p.point[0]+p.slide*(u-.5), z=p.point[2], h=.0001;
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
// need not also change horizontal momentum. Takeoff and the pressure paths
// stay fixed. The two return times come from interception on every trial.
export function spinFlight(trick,seed,evaluate) {
  const shove=trick>=4, sign=trick===2 || trick===5 ? -1 : 1;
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
    vary('check',.05,.1);
    vary('push',.05);
    vary('sweep',.05);
    vary('back',.08,.1);
    for (const key of ['frontX','backX','frontZ','backZ']) vary(key,.06);
  } else {
    vary('rearSide',.04);
    vary('frontSide',.04);
  }

  // Condense the full articulated motion about the loaded strokes. Native
  // supports use the same pulse indices as the integrator, including the
  // initial drive and travel pulses that do not participate in shooting.
  const {optimizer}=evaluate(seed);
  const body=evaluate(seed,true), {settings}=body;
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
    effort.push(Math.hypot(1,state.kneeSpeed/settings.kneeSpeed)/settings.kneeTorque,
      Math.hypot(1,state.ankleSpeed/settings.ankleSpeed)/settings.ankleTorque);
  }
  let rows;

  function residual(x,r,trial,pass) {
    for (let i=0;i<x.length;i++) commands[controls[i].key]=x[i];
    commands.forward/=commands.guide;
    const m=evaluate(commands), {at,catchTime,land,returns}=m;
    if (catchTime===null || returns.length!==2 || !m.wheels || m.obstacle.clearance===null ||
        (shove && m.level===null) || returns[1].grip.plant+returns[1].width>=land) {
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
    r.push((m.roll-(shove ? 0 : sign*2*Math.PI))/.018,m.pitch/.015,
      (m.yaw-(shove ? sign*Math.PI : 0))/(shove ? .002 : .004),f.lx/.009,f.ly/(shove ? .009 : .09),f.lz/.16,
      (f.x-f.riderX)/.002,(f.z-f.riderZ-(shove ? settings.feet[1].z : 0))/.003,
      (f.vx-f.riderVx)/.16,(f.vz-f.riderVz)/(shove ? .025 : .045),(m.obstacle.clearance-.018)/.003);
    if (shove) {
      // A hard two-foot check can drive the deck to the ground while
      // the legs are still extending. Aim for the soft-knee riding height
      // at truck contact, interpolating the last fraction of a millisecond.
      const reach=f.riderY-.082-f.riderVy*(f.y-.082)/f.vy;
      r.push((reach-.922)/.0015,(commands.front+commands.back)/5);
      // Cross level while the tail is still under pressure. A late
      // crossing on the descent is not a level turn on the way up.
      const check=m.pulses.at(-1), start=m.strike+check.start;
      at(start+check.width*2/3,f);
      r.push(f.pitch/.016,f.roll/.04);
      at(start+check.width*5/6,f);
      r.push(Math.max(0,f.pitch+.003)/.003);
    }
    at(catchTime,f);
    r.push(f.vy/(shove ? .012 : .32),f.pitch/.11);
    if (shove) {
      r.push(Math.max(0,.01-f.pitch)/.004,f.roll/.04);
      // Turn flat after clearing the rising truck. Keep yaw checked from
      // the end of the braking stroke through the descent.
      for (let j=0;j<=5;j++) {
        at(m.level+(catchTime-m.level)*j/5,f);
        r.push(f.pitch/.08,f.roll/.08);
      }
      at(returns[1].grip.plant+returns[1].width,f);
      r.push(Math.sin(f.yaw)/.004,f.pitch/.13,f.roll/.065);
    }
    let knot=origin, index=0;
    for (let i=first;i<m.pulses.length+returns.length;i++) {
      const p=i<m.pulses.length ? m.pulses[i] : returns[i-m.pulses.length];
      let flex,bend,bank;
      for (const u of phases) {
        const t=m.strike+p.start+u*p.width;
        const [gap,limit,knee,ankle,q,b,h]=optimizer.leg(knot++,t,u,!trial && !pass);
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
  optimizer.shoot(controls,residual,shove ? 8 : 3);
  return commands;
}
