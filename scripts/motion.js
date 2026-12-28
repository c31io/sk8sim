import assert from 'node:assert/strict';
import { Quaternion, Vector3 } from 'three/webgpu';
import { heel, toe } from '../src/sole.js';
import { channels } from '../src/actuation.js';
import { supportMargin, tricks } from '../src/model.js';

// Cheap enough to use on a live solve or its reflection, without another
// solve or a mesh. Never follow `requested` past a physical stop.
export function checkOutcome(m,id=tricks[m.trick]) {
  const {trick,settings,obstacle,landing,land,finish,trucks}=m;
  assert.ok(!m.requested && !m.conditionMiss && !m.joints.first,
    `${id}: rejected attempt ${JSON.stringify(m.conditionMiss??m.joints.first)}`);
  assert.ok(landing && m.wheels && !m.inFlight && m.balanceLost==null && trucks.bite===null,
    `${id}: no supported landing (balance lost ${m.balanceLost}, bite ${trucks.bite})`);
  assert.ok(land<landing.rolling && landing.rolling+landing.rise<finish && finish===landing.finish,
    `${id}: stopped before rolling away`);
  assert.ok(obstacle.rod===(trick===0) && obstacle.count===(trick<=1 ? 4 : 3) &&
    Math.abs(obstacle.height-.2032*obstacle.count)<1e-8,`${id}: wrong obstacle`);
  assert.ok(Number.isFinite(obstacle.clearance) && obstacle.clearance>0 &&
    m.release<obstacle.time && obstacle.time<land,`${id}: swept clearance ${obstacle.clearance} m`);
  assert.equal(m.airborne,trick!==0,`${id}: board flight`);
  assert.ok(trucks.time>=land && trucks.time<=finish && trucks.clearance>.001 &&
    m.at(trucks.time).clearance===trucks.clearance,`${id}: unsafe truck clearance`);

  // A level arrival alone cannot distinguish a missed, reversed or double
  // turn. Follow the recorded angles across their branch cuts to first contact.
  const wrap=a=>a>Math.PI ? a-2*Math.PI : a< -Math.PI ? a+2*Math.PI : a;
  let roll=0,yaw=0,lastRoll=0,lastYaw=0,margin=Infinity;
  const f={}, joint={};
  for (let t=0;t<=finish;t++) {
    m.at(t,f);
    if (t<=land) {
      roll+=wrap(f.roll-lastRoll);
      yaw+=wrap(f.yaw-lastYaw);
      lastRoll=f.roll;
      lastYaw=f.yaw;
      if (!trick) assert.ok(f.contact<4 && Math.abs(f.gap)<.003,`${id}: board lifted at ${t} ms`);
    }
    assert.ok(f.clearance>0 && f.noseLoad>=0 && f.tailLoad>=0,`${id}: wheel contact at ${t} ms`);
    if (t>=land) {
      assert.ok(f.clearance>=trucks.clearance,`${id}: unreported wheel bite risk at ${t} ms`);
      margin=Math.min(margin,supportMargin(f));
      assert.ok(margin>=0,`${id}: unsupported at ${t} ms`);
      if (t>=landing.rolling+landing.rise)
        assert.ok(Math.hypot(f.riderLx,f.riderLz)<.2,`${id}: tipping on exit at ${t} ms`);
    }
    for (let i=0;i<2;i++) {
      m.joints.read(t,i,joint);
      for (const key of channels) assert.ok(joint[key]<=settings[key],`${id}: ${key} at ${t} ms`);
    }
  }
  const contact=m.at(land), deg=180/Math.PI;
  const dx=roll*deg-settings.hand*[0,0,-360,360,0,0][trick];
  const dy=yaw*deg-settings.hand*[0,0,0,0,180,-180][trick];
  const error=Math.hypot(contact.pitch*deg,dx,dy);
  assert.ok(error<=15 && (trick<2 || Math.abs(trick<4 ? dx : dy)<8) &&
    1-2*(contact.qx**2+contact.qz**2)>=Math.cos(15/deg) && Math.abs(contact.gap)<.008,
    `${id}: touchdown error ${error}°, roll ${roll*deg}°, yaw ${yaw*deg}°`);
  assert.ok(Math.abs(m.roll-roll)<1e-8 && Math.abs(m.yaw-yaw)<1e-8,`${id}: misreported rotation`);
  for (const end of ['nose','tail']) {
    const t=landing[end+'Touch'];
    assert.ok(t>=land && t<=landing.rolling && m.at(t)[end+'Load']>0,`${id}: missing ${end} truck contact`);
  }
  assert.ok((f.x-contact.x)*m.direction>1 && f.vx*m.direction>0 && f.riderVx*m.direction>0,
    `${id}: no forward roll-away`);
  assert.ok(f.contact<4 && Math.abs(f.gap)<.004 && 1-2*(f.qx**2+f.qz**2)>.98 &&
    f.riderY>m.at(landing.rolling).riderY && Math.abs(f.riderVy)<.01 &&
    Math.abs(f.left+f.right-m.riderMass*9.81)<1e-8,`${id}: unstable roll-away`);
  return {error,margin};
}

// Regression envelopes, not injury thresholds. A 26 rad/s knee can gain
// its full speed in about 16 ms here. A loaded snap or impact can change
// velocity much faster: bound its finite change over the same stencil,
// rather than treating a change in one physics step as muscle acceleration.
// At 1 ms, limit the speed actually reversed to about 10% of that knee
// rate in flight and half under load. A .39 m shin sweeping at full rate
// gives a ~10 m/s sole speed scale. Reserve its upper fifth for contact;
// a rebound can reverse a ~3 m/s descent, a free swing cannot.
const step=10; // ms, as in inverse dynamics
function limits(loaded) {
  const peak=(limit,unit)=>({limit,unit,value:0});
  return {
    acceleration:peak(loaded ? 3200 : 1600,'rad/s²'),
    reversal:peak(loaded ? 13 : 2.5,'rad/s'),
    speed:peak(loaded ? 10 : 8,'m/s'),
    velocityChange:peak(loaded ? 7 : 2,'m/s')
  };
}

function record(peak,value,name,time) {
  if (value<=peak.value) return;
  assert.ok(Number.isFinite(value),`${name} at ${time} ms: non-finite motion`);
  peak.value=value; peak.name=name; peak.time=time;
}

export function motionSummary(model) {
  const {release,land,finish,landing}=model;
  const flight=limits(false), loaded=limits(true);
  // The wheels can leave the ground while BOTH shoes are still driving
  // the board. End the loaded phase at the first free shoe. A single
  // late contact never grants the other limb the impact allowance.
  let doubleSupport=release;
  const frame={};
  while (doubleSupport<land) {
    model.at(doubleSupport,frame);
    if (!frame.left || !frame.right) break;
    doubleSupport++;
  }
  function envelope(start,end,plant) {
    return start<doubleSupport || end>=land || (start<plant && plant<end) ? loaded : flight;
  }

  // Short-arc log in parent coordinates. Keep the sign and axis: neither
  // Euler wrap nor equivalent q and -q can create a spurious reversal.
  const turn=new Quaternion(), a=new Vector3(), b=new Vector3(), sum=new Vector3();
  function increment(out,from,to) {
    let dot;
    if (from.isQuaternion) {
      turn.copy(from).invert().premultiply(to);
      out.set(turn.x,turn.y,turn.z);
      if (turn.w<0) out.negate();
      dot=Math.abs(turn.w);
    } else {
      // Shoulder swing: the arm direction has no independent axial twist.
      out.crossVectors(from,to);
      dot=from.dot(to);
    }
    const s=out.length();
    if (s) out.multiplyScalar(Math.atan2(s,dot)*(from.isQuaternion ? 2 : 1)/s);
    else assert.ok(dot>=0,'arm direction flipped by 180°');
  }
  function joint(name,plant,direction=false) {
    const n=2*step+1;
    const poses=Array.from({length:n},()=>direction ? new Vector3() : new Quaternion());
    const last=new Vector3();
    return (t,pose)=>{
      const current=poses[t%n].copy(pose);
      if (!t) return;
      increment(b,poses[(t-1)%n],current);
      // Half the cancelled travel equals the smaller speed on a complete
      // reversal. Unlike an angle test this ignores turning at near rest.
      if (t>=2) {
        const back=(last.length()+b.length()-sum.addVectors(last,b).length())*500;
        record(envelope(t-2,t,plant).reversal,back,name,t-1);
      }
      last.copy(b);
      if (t<2*step) return;
      const middle=poses[(t-step)%n];
      increment(a,poses[(t-2*step)%n],middle);
      increment(b,middle,current);
      record(envelope(t-2*step,t,plant).acceleration,a.distanceTo(b)*(1000/step)**2,name,t-step);
    };
  }

  // The tracking origin moves with the deck. Subtract the rider COM in
  // those same axes, not the rotating board or an assumed approach speed.
  function marker(name,plant) {
    const prev=new Vector3(), velocity=new Vector3();
    return (t,p)=>{
      if (t) {
        a.subVectors(p,prev).multiplyScalar(1000);
        record(envelope(t-1,t,plant).speed,a.length(),name,t);
        if (t>=2) record(envelope(t-2,t,plant).velocityChange,a.distanceTo(velocity),name,t-1);
        velocity.copy(a);
      }
      prev.copy(p);
    };
  }

  const pelvis=joint('pelvis'), spine=joint('spine'), neck=joint('neck');
  const feet=model.feet.map(({side},i)=>{
    const {plant}=landing.feet[i];
    return {position:new Vector3(),quaternion:new Quaternion(),
      hip:joint(`${side} hip`,plant),knee:joint(`${side} knee`,plant),ankle:joint(`${side} ankle`,plant),
      swing:joint(`${side} knee plane`,plant,true),reach:joint(`${side} hand`,undefined,true),
      clavicle:joint(`${side} clavicle`),shoulder:joint(`${side} shoulder`,undefined,true),elbow:joint(`${side} elbow`),
      ball:marker(`${side} ball`,plant),rim:Object.entries({toe,heel}).map(([name,p])=>({
        offset:new Vector3(i ? -p.x : p.x,0,p.z).multiplyScalar(model.settings.shoe),
        sample:marker(`${side} ${name}`,plant)
      }))};
  });
  const f={}, q=new Quaternion(), axis=new Vector3(1,0,0), point=new Vector3();
  function relative(parent,child) { return q.copy(parent).invert().multiply(child); }
  for (let t=0;t<=finish;t++) {
    model.at(t,f);
    const {articulation:rig,center}=model.poseAt(feet,f,t);
    pelvis(t,rig.pelvis);
    spine(t,relative(rig.pelvis,rig.chest));
    neck(t,relative(rig.chest,rig.neck));
    for (let i=0;i<2;i++) {
      const foot=feet[i], link=rig.links[i], arm=rig.arms[i];
      // Flexion alone misses a whipping hinge plane. Test actual changes
      // of direction at both ends of the chain, not a preferred silhouette.
      foot.swing(t,link.flex.axis);
      foot.reach(t,point.copy(arm.upper).multiplyScalar(rig.humerus).addScaledVector(arm.fore,rig.forearm).normalize());
      foot.hip(t,relative(rig.pelvis,link.upper));
      foot.knee(t,relative(link.upper,link.lower));
      foot.ankle(t,relative(link.lower,foot.quaternion));
      foot.clavicle(t,arm.clavicle);
      foot.shoulder(t,point.copy(arm.upper).applyQuaternion(q.copy(rig.chest).invert()));
      foot.elbow(t,q.setFromAxisAngle(axis,arm.upper.angleTo(arm.fore)));
      foot.ball(t,point.subVectors(foot.position,center));
      for (const {offset,sample} of foot.rim)
        sample(t,point.copy(offset).applyQuaternion(foot.quaternion).add(foot.position).sub(center));
    }
  }
  return {flight,loaded};
}

export function checkMotionQuality(model,id) {
  for (const [phase,peaks] of Object.entries(motionSummary(model))) {
    for (const [metric,{value,limit,unit,name,time}] of Object.entries(peaks)) {
      assert.ok(value<=limit,`${id}: ${phase} ${name} ${metric} ${value.toFixed(2)} ${unit} at ${time} ms (limit ${limit})`);
    }
  }
}
