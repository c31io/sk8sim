import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { existsSync } from 'node:fs';
import { loadModel, preset, tricks, supportMargin } from '../src/model.js';
import { dynamics } from '../src/dynamics.js';
import { playback, recordRun } from '../src/playback.js';
import { optimize } from '../src/optimize.js';
import { checkMotionQuality, checkOutcome } from './motion.js';
import { readSolutions } from './solutions.js';
import { channels } from '../src/actuation.js';
import { axleX, boltOffset, halfWidth, innerBolt, mount, outerBolt, profile, railWidth } from '../src/geometry.js';
import { Quaternion, Vector3 } from 'three/webgpu';
import { rim, toe } from '../src/sole.js';
import { steadyGrip } from '../src/pushes.js';
import { stockStiffness, wheelGap } from '../src/trucks.js';

const bytes = await readFile('public/physics.wasm');
const solve = await dynamics(bytes);
const solutions=readSolutions({required:false});
const attempt = await loadModel(bytes,{solutions});
const weight=40*9.81;
const joints=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
// A failed edit can still answer a question about the requested board
// response. Keep that opt-in distinct from the actual, bounded attempt.
function simulate(...args) {
  const run=attempt(...args);
  const {first,read}=run.joints;
  const state={};
  if (first) {
    assert.equal(run.finish,Math.max(0,first.time-1));
    assert.equal(run.landing,null);
    assert.equal(run.at(first.time).riderY,run.at(run.finish).riderY);
    read(first.time,first.side==='left'?0:1,state);
    assert.ok(state[first.key]>run.settings[first.key]);
    if (first.time<=run.requested.catchTime) assert.equal(run.catchTime,null);
  }
  for (let t=0;t<=run.finish && t!==first?.time;t++) for (let i=0;i<2;i++) {
    read(t,i,state);
    for (const key of channels) assert.ok(state[key]<=run.settings[key],`${key} at ${t}`);
  }
  return run;
}
function requested(...args) {
  const run=simulate(...args);
  return run.requested??run;
}

// Resolve the measured resultant against the local concave, not the
// deck's flat center. This includes any overlapping pop pressure.
function gripRatio(f,side) {
  const q=new Quaternion(f.qx,f.qy,f.qz,f.qw).invert();
  const {x,z}=new Vector3(f[side+'PointX'],f[side+'PointY'],f[side+'PointZ']).applyQuaternion(q);
  const h=.0001;
  const normal=new Vector3(profile(x-h,z)-profile(x+h,z),2*h,profile(x,z-h)-profile(x,z+h)).normalize();
  const force=new Vector3(f[side+'ForceX'],-f[side],f[side+'ForceZ']).applyQuaternion(q);
  const load=-normal.dot(force);
  assert.ok(load>0,'grip must be in compression');
  return force.addScaledVector(normal,load).length()/load;
}

// Conditions report the loaded and free knee leads in the travel frame.
// Test the readout independently of the chosen follow-through.
function checkFlick(m) {
  const i=m.lead, point=new Vector3();
  const stroke=m.pulses.find(p=>p.foot===i && p.peak!=null);
  for (const [t,lead] of [[stroke.peak,m.loadedLead],[m.flickTime,m.flick.lead]]) {
    const f=m.at(t), {knee}=m.poseAt(joints,f,t).legs[i];
    point.set(i ? -toe.x : toe.x,0,toe.z).multiplyScalar(m.settings.shoe)
      .applyQuaternion(joints[i].quaternion).add(joints[i].position);
    near((knee.x-point.x)*m.direction,lead);
    if (t===m.flickTime) near(f.riderY-point.y,m.flick.depth);
  }
}

const deg = 180/Math.PI;
const near = (actual,expected,tol=1e-8) => assert.ok(Math.abs(actual-expected)<tol,`${actual} vs ${expected}`);

near(halfWidth(0)*2,.2032);
near(2*innerBolt,.3556);
near(outerBolt-innerBolt,.053975);
near(2*boltOffset,.041275);
near(2*axleX,.4318);
near(profile(outerBolt,0),0);
near(profile(-outerBolt,0),0);

// Stationary foot: an upward push ahead of the ankle opposes the foot's
// weight moment. The shank is vertical so its weight adds no knee moment.
const {instance:{exports:lab}}=await WebAssembly.instantiate(bytes,{math:Math});
lab.__wasm_call_ctors();
const input=lab.bodyInputs(), scratch=new Float64Array(lab.memory.buffer,input,5*27+7);
const {activeEnergy}=lab;
// Joint-space load in N·m, positive for pointing, inversion and toe-in.
function ankleResponse(q,v,moment) {
  scratch.set([...q,...v,...moment]);
  lab.ankleResponse(200,input,input+9*8);
  return {effort:scratch.slice(9,12),passive:scratch.slice(12,15),
    positive:scratch.slice(15,18),negative:scratch.slice(18,21)};
}
{
  const zero=[0,0,0], load=[10,10,10];
  const rest=ankleResponse(zero,zero,zero);
  const hold=ankleResponse(zero,zero,load);
  const reverse=ankleResponse(zero,zero,[-10,-10,-10]);
  const moving=ankleResponse(zero,[2,2,2],load), braking=ankleResponse(zero,[-2,-2,-2],load);
  const pose=ankleResponse([-.3,.25,.4],zero,zero);
  const supported=ankleResponse([-.3,.25,.4],zero,pose.passive);
  for (let j=0;j<3;j++) {
    near(rest.effort[j],0);
    near(supported.effort[j],0);
    near(hold.effort[j]*hold.positive[j],10);
    near(reverse.effort[j]*reverse.negative[j],-10);
    assert.ok(moving.effort[j]>hold.effort[j] && moving.effort[j]>braking.effort[j]);
  }
  assert.ok(hold.effort[0]<hold.effort[1] && hold.effort[1]<hold.effort[2]);
  assert.ok(-reverse.effort[0]>hold.effort[0] && -reverse.effort[1]>hold.effort[1]);
  assert.ok(pose.positive[0]>rest.positive[0] && pose.positive[1]<rest.positive[1] && pose.positive[2]<rest.positive[2]);
  // The passive coupling must work in both directions. Banking alone
  // needs a counter-twist to hold still, even at zero external moment.
  const bank=ankleResponse([0,.2,0],zero,zero);
  assert.ok(bank.passive[1]<0 && bank.passive[2]>0 && bank.effort[2]<0);
  near(bank.passive[2],ankleResponse([0,0,.2],zero,zero).passive[1]);
  near(bank.passive[0],ankleResponse([.2,0,0],zero,zero).passive[1]);
}
function jointSolve(a,b,c,current,previous,out) {
  let j=0;
  for (const state of [a,b,c,current,previous]) {
    for (const key of ['hip','knee','ankle','heel','toe','pressure','push','couple']) {
      state[key].toArray(scratch,j);
      j+=3;
    }
    scratch.set([state.flex,state.bend,state.bank],j);
    j+=3;
  }
  lab.inverseDynamics(65,10,input,input+8*j);
  for (const key of [...channels,'ankleForce','ankleCompression','ankleShear']) out[key]=scratch[j++];
}
const link={hip:new Vector3(.42,.43,0),knee:new Vector3(0,.43,0),ankle:new Vector3(),
  heel:new Vector3(-.05,0,0),toe:new Vector3(.21,0,0),pressure:new Vector3(.1,0,0),
  push:new Vector3(0,-500,0),couple:new Vector3(),flex:1,bend:.2,bank:.1};
const demand={};
jointSolve(link,link,link,link,{...link,flex:.99,bank:.08},demand);
near(demand.kneeTorque,50-.08*65*.0145*9.81);
near(demand.ankleTorque,demand.kneeTorque);
near(demand.kneeSpeed,10); near(demand.ankleSpeed,20);
const compression=500-65*.0145*9.81;
near(demand.ankleCompression,compression);
near(demand.ankleForce,compression);
near(demand.ankleShear,0);
// The same reaction on an inclined shin is not purely axial. A free
// twisting couple contributes to torque, never to net force.
link.knee.set(.258,.344,0);
link.couple.set(0,10,0);
jointSolve(link,link,link,link,link,demand);
near(demand.ankleCompression,.8*compression);
near(demand.ankleShear,.6*compression);
near(demand.ankleForce,compression);
near(demand.ankleTorque,Math.hypot(50-.08*65*.0145*9.81,10));
link.couple.set(0,0,0);
link.knee.set(0,.43,0);
link.push.set(30,0,-40);
jointSolve(link,link,link,link,link,demand);
near(demand.ankleCompression,-65*.0145*9.81);
near(demand.ankleShear,50);
link.push.set(0,0,0);
const fallen={...link};
for (const k of ['knee','ankle','heel','toe']) fallen[k]=link[k].clone().add(new Vector3(0,-.5*9.81*.01**2,0));
jointSolve(fallen,link,fallen,link,link,demand);
near(demand.kneeTorque,0); near(demand.ankleTorque,0);
near(demand.ankleForce,0); near(demand.ankleShear,0); near(demand.ankleCompression,0);
for (const key of channels) {
  const options=preset(0);
  options[key]=key.endsWith('Speed')?1:15;
  const stop=attempt(0,options);
  assert.equal(stop.joints.first.key,key);
  assert.ok(!stop.landing && stop.requested);
}
// Share commands recruitment, not an exact redistribution after the
// joint capacities, moving deck and unilateral release are applied.
{
  const p=preset(0);
  const initial=attempt(0,p).motors[0].impulse;
  p.share=.6;
  const run=requested(0,p);
  assert.ok(run.motors[0].impulse>initial && run.motors[0].impulse>run.motors[1].impulse);
  let total=0;
  for (let t=0;t<=run.release;t++) {
    const f=run.at(t);
    total+=(t ? .001 : .0005)*(f.left+f.right);
  }
  near(total-weight*Math.max(...run.motors.map(m=>m.off))*.001,run.jumpImpulse,.05);
}

// A loaded isometric hold has a cost. Equal and opposite movements at
// different joints both consume energy, even with zero net joint work.
near(activeEnergy(0,0,14,1),0);
const hold=activeEnergy(20,0,14,.5);
assert.ok(hold>0);
near(activeEnergy(20,0,14,1),2*hold);
const brake=activeEnergy(20,-5,14,.5);
assert.ok(hold<brake && brake<activeEnergy(20,5,14,.5));
{
  const joint=()=>({local:new Vector3(),rotation:new Quaternion(),moment:new Vector3()});
  const motionSample=()=>({hip:joint(),ankle:joint(),shoulder:joint(),extension:0,elbow:0,flexion:0});
  function cost(a,b) {
    let j=0;
    for (const {motion:m,flex} of [a,b]) {
      scratch.set([flex,m.extension,m.elbow,m.flexion],j); j+=4;
      for (const p of [m.hip,m.ankle,m.shoulder]) {
        p.local.toArray(scratch,j);
        p.rotation.toArray(scratch,j+3);
        p.moment.toArray(scratch,j+7);
        j+=10;
      }
    }
    return lab.energyIntegrator(input);
  }
  const start={motion:motionSample(),flex:1}, end={motion:motionSample(),flex:.99};
  for (const {motion} of [start,end]) {
    motion.extension=10;
    motion.shoulder.moment.set(0,0,-10);
    motion.shoulder.local.set(1,0,0);
  }
  const holding=cost(start,start);
  end.motion.shoulder.local.set(Math.cos(.01),Math.sin(.01),0);
  near(cost(start,end)-holding,.1*(1.283+.423));
  end.motion.shoulder.local.copy(start.motion.shoulder.local);
  end.motion.shoulder.rotation.setFromAxisAngle(new Vector3(0,0,1),1);
  near(cost(start,end)-holding,.1*1.283); // shoulder moving with torso
  start.motion.flexion=end.motion.flexion=10;
  end.motion.elbow=.01;
  near(cost(start,end)-cost(start,start),.2*1.283); // independent elbow and knee work
}

// No trick presets in these tests. Independently check F=ma, r×J, conservation,
// aerodynamics and contact response using isolated initial-value problems.
const free = {position:[0,2,0],velocity:[3,0,0],duration:250,density:0};
const fall = solve(free);
near(fall.at(250).x,.75);
near(fall.at(250).vy-fall.at(0).vy,-9.81*.25);
near(fall.at(250).y,2.018-9.81*.25**2/2,.001);
const tumbling = solve({...free,momentum:[.1,.3,-.25]});
for (const t of [0,50,150,250]) {
  const f=tumbling.at(t);
  near(f.lx,.1); near(f.ly,.3); near(f.lz,-.25);
  near(Math.hypot(f.qx,f.qy,f.qz,f.qw),1);
}
for (const sign of [-1,1]) {
  const pulse={point:[sign*.2,0,0],force:[0,-450,0],start:0,width:.5,flat:true};
  const f=solve({...free,gravity:0,pulses:[pulse]}).at(200);
  near(f.vy,-.1); near(f.lz,-sign*.045); near(f.lx,0);
}
// Rotate the application point with the deck, not the world-space push.
const half=Math.SQRT1_2;
const applied=solve({...free,gravity:0,orientation:[0,half,0,half],pulses:[
  {foot:1,point:[.18,.024,.03],force:[-20,-300,80],start:0,width:10,flat:true},
]}).at(0);
near(applied.rightPointX,.03); near(applied.rightPointY,.006); near(applied.rightPointZ,-.18);
near(applied.rightForceX,-20); near(applied.right,300); near(applied.rightForceZ,80);
near(applied.leftForceX,0); near(applied.left,0); near(applied.leftForceZ,0);
const flow = {...free,density:1.225,gravity:0};
assert.ok(solve(flow).at(250).vx<3, 'still air should oppose travel');
assert.ok(solve({...flow,wind:[6,0,0]}).at(250).vx>3, 'following wind should accelerate');
near(solve({...flow,wind:[3,0,0]}).at(250).vx,3);
const spin=solve({...flow,velocity:[0,0,0],momentum:[.24,0,0]}).at(0);
assert.ok(spin.torqueX<0, 'air must resist a pure roll even with no translation');
const broadside=solve({...flow,velocity:[0,-5,0]}).at(0);
assert.ok(broadside.airY>1 && broadside.airY<5, 'broadside pressure scale');
// One off-center 0.5 ms shoe impulse with no external force. Opposite
// linear impulses, but different moment arms about the two moving COMs.
const pair=solve({...free,gravity:0,riderMass:65,riderOffset:[.1,.75,.01],pulses:[
  {point:[.28,.024,.07],force:[40,-200,120],start:0,width:.5,flat:true},
]});
for (const t of [0,250]) {
  const f=pair.at(t);
  near(65*(f.riderVx-3),-.02); near(65*f.riderVy,.1); near(65*f.riderVz,-.06);
  near(f.riderLx,.03756); near(f.riderLy,.0096); near(f.riderLz,.00348);
  near(f.riderX,.1+f.riderVx*t/1000);
  near(f.riderY,2.75+f.riderVy*t/1000);
  near(f.riderZ,.01+f.riderVz*t/1000);
  near(65*f.riderVz+2.25*f.vz,0);
}
// A pure shoe couple checks spin without changing lateral velocity.
for (const spin of [-.1,.1,.0001]) {
  const run=solve({...free,gravity:0,momentum:[0,spin,0],riderMass:65,riderOffset:[0,.75,0],
    pulses:[{point:[0,.024,0],force:[0,-200,0],start:0,width:.5,flat:true,brakeRadius:.02}]});
  const f=run.at(0);
  near(f.ly,Math.sign(spin)*Math.max(0,Math.abs(spin)-.0016));
  near(f.leftTwist*.0005,f.ly-spin);
  near(f.riderLy+f.ly,spin);
  near(f.vz,0); near(f.vx,3);
}
const passenger=solve({...free,riderMass:65}).at(250);
near(passenger.riderVy,-9.81*.2505);
near(passenger.riderY,2.568-9.81*.25**2/2,.001);
const riderWind=solve({...flow,riderMass:65,wind:[3,0,8]}).at(250);
near(riderWind.riderVx,3);
assert.ok(riderWind.riderVz>0 && riderWind.riderVz<8,'drag accelerates the rider with a crosswind');
near(Math.hypot(riderWind.riderLx,riderWind.riderLy,riderWind.riderLz),0);
const rest=solve({velocity:[0,0,0],duration:200}).at(200);
near(rest.y,.082,.0002); near(rest.vy,0,.001);
// A sustained load over the rear bolts is not an impact, even when
// its unconstrained impulse would exceed the restitution threshold.
const loadedRear=solve({density:0,velocity:[0,0,0],duration:60,
  pulses:[{point:[-mount,.024,0],force:[0,-1200,0],start:5,width:55,flat:true}]});
for (let t=5;t<60;t++) near(loadedRear.at(t).vy,0,.005);
const dropped=solve({density:0,gravity:0,velocity:[0,-2,0],duration:1});
near(dropped.at(0).vy,.12*2,.01);
console.log('Free fall, linear/angular impulse, angular momentum, rest contact and relative wind passed.');

// Inversion exchanges the grip and graphic sides. Test the solid
// laminate, including the ends of the shoe away from the marker.
function checkLaminate(m,id,off) {
  const point=new Vector3(), origin=new Vector3(), inverse=new Quaternion(), localSole=new Quaternion(), f={};
  const join=Math.max(...m.landing.feet.map(p=>p.plant??m.land));
  for (let t=Math.ceil(off);t<=join;t++) {
    m.at(t,f);
    m.poseAt(joints,f,t);
    inverse.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (const [i,foot] of joints.entries()) {
      origin.copy(foot.position);
      origin.y-=f.y;
      origin.applyQuaternion(inverse);
      localSole.multiplyQuaternions(inverse,foot.quaternion);
      assert.ok(soleGap(origin,localSole,i,m.settings.shoe,point,true,1)>=0,
        `${id}: shoe ${i} cut through deck at ${t} ms`);
    }
  }
}

// A pressure resultant can be inside the footprint or on a segment
// between sampled rim vertices. It need not be on a specific corner.
function onSole(p,i,length,tolerance) {
  const x=(i ? -p.x : p.x)/length,z=p.z/length;
  let inside=false;
  for (let j=1;j<rim.length;j++) {
    const a=rim[j-1], b=rim[j], dx=b.x-a.x,dz=b.z-a.z;
    if ((a.z>z)!==(b.z>z) && x<a.x+dx*(z-a.z)/dz) inside=!inside;
    const u=Math.max(0,Math.min(1,((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz)));
    if (Math.hypot(x-a.x-u*dx,z-a.z-u*dz)*length<tolerance) return true;
  }
  return inside;
}

function checkMotion(m,id) {
  const f={}, board=new Quaternion(), rotation=new Quaternion(), pressure=new Vector3();
  const ball=new Vector3(), point=new Vector3(), shoe=m.settings.shoe;
  const locked=joints.map(()=>new Quaternion());
  const flip=m.trick===2 || m.trick===3;
  const meets=m.landing.feet.map(p=>p.plant??m.drag?.plant??m.land);
  const first=Math.min(...meets);
  const motor=m.pulses.find(p=>p.vertical || p.motor);
  const passive=m.returns.filter(p=>p.passive);
  let free=0,longest=0,mid;
  for (let t=0;t<=m.finish;t++) {
    m.at(t,f);
    const body=m.poseAt(joints,f,t);
    board.set(f.qx,f.qy,f.qz,f.qw).invert();
    if (!m.trick && t>=m.release && t<m.land)
      assert.ok(!f.left && !f.right,`${id}: rider loaded the board in flight at ${t} ms`);
    if (t>=m.release && t<first && (m.catchTime==null || t<m.catchTime) && !f.left && !f.right) {
      if (++free>longest) {
        longest=free;
        mid=t-Math.floor(free/2);
      }
    } else free=0;
    for (let i=0;i<2;i++) {
      const {position,quaternion}=joints[i], {side}=m.feet[i], grip=m.landing.feet[i];
      const label=`${id}: ${side} at ${t} ms`;
      near(quaternion.length(),1);
      ball.copy(position);
      ball.y-=f.y;
      ball.applyQuaternion(board);
      rotation.multiplyQuaternions(board,quaternion);
      if (!t) {
        near(ball.x,m.feet[i].x);
        near(ball.z,m.feet[i].z);
      }
      // Ball markers can rock vertically on a curved surface. A planted
      // shoe cannot follow the center of pressure across the grip.
      if (t>=meets[i]) {
        near(ball.x,grip.x);
        near(ball.z,grip.z);
        if (t===m.land) locked[i].copy(rotation);
        if (t>m.land) assert.ok(rotation.angleTo(locked[i])<1e-6,`${label}: grip slipped`);
      }
      // Check the bearing rim, not the depth of the pressure resultant:
      // a rigid shoe can bridge the hollow between two loaded edges.
      // Check the entire free sweep separately from the compressible pad.
      const gap=soleGap(ball,rotation,i,shoe,point,flip && t<m.land,m.trick===1 && t<m.land ? 8 : 1);
      const loaded=f[side]>0;
      assert.ok(gap>=(loaded ? -.0016 : 0),`${label}: sole cut through deck by ${-gap} m`);
      if (loaded || t<=m.snap || t>=m.land) assert.ok(gap<.008,`${label}: unsupported sole, gap ${gap}`);
      const fx=f[side+'ForceX'],fz=f[side+'ForceZ'];
      if (t>=m.land) assert.ok(Math.hypot(fx,fz)<=.8*f[side]+1e-6,`${label}: landing friction`);
      if (t<m.snap) assert.ok(Math.hypot(fx,fz)<=.8*f[side]+1e-6,`${label}: approach friction`);
      if (!f[side] && !fx && !fz) continue;
      // A driven slide is constrained in the local contact plane.
      // On a rotating kick its normal is not the world vertical.
      const onset=motor?.onset??m.strike;
      if ((motor?.foot===i && t+.25>=onset && t+.25<onset+motor.width) ||
          (t>=m.snap && t<m.motors[i].off)) {
        assert.ok(gripRatio(f,side)<=.800001,`${label}: sliding friction`);
      } else assert.ok(f[side]>=0,`${label}: tensile contact`);
      pressure.set(f[side+'PointX'],f[side+'PointY'],f[side+'PointZ']);
      point.copy(pressure).applyQuaternion(board);
      assert.ok(Math.abs(point.z)<=halfWidth(point.x)+1e-8,`${label}: pressure off deck`);
      pressure.y+=f.y;
      pressure.sub(position).applyQuaternion(rotation.copy(quaternion).invert());
      if (t>=m.release && t<m.land && m.trick===1) {
        assert.ok(Math.abs(pressure.y)<.004 && onSole(pressure,i,shoe,.006),`${label}: push outside sole`);
        assert.ok(body.legs[i].ankle.distanceTo(body.articulation.links[i].rig.ankle)<.001,`${label}: broken ankle closure`);
      } else if (t>=meets[i]) {
        assert.ok(onSole(pressure,i,shoe,.006),`${label}: pressure outside planted sole`);
      } else {
        assert.ok(onSole(pressure,i,shoe,.012),`${label}: pressure outside driving sole`);
      }
    }
  }
  for (const p of passive) {
    // A passive pad can absorb relative motion but cannot drive it.
    const side=m.feet[p.foot].side, start=m.strike+p.start;
    for (let t=Math.ceil(start);t+.25<start+p.width;t++) {
      m.at(t,f);
      // Check material slip, not the motion of a shifting pressure
      // center. Velocity and angular momentum are about the board COM.
      board.set(f.qx,f.qy,f.qz,f.qw);
      const omega=point.set(f.lx,f.ly,f.lz).applyQuaternion(rotation.copy(board).invert());
      omega.set(omega.x/.012,omega.y/.124,omega.z/.115).applyQuaternion(board);
      const arm=ball.set(0,.018,0).applyQuaternion(board)
        .add(pressure.set(f[side+'PointX'],f[side+'PointY'],f[side+'PointZ']));
      omega.cross(arm);
      const vx=f.vx-f.riderVx+omega.x, vz=f.vz-f.riderVz+omega.z;
      assert.ok(vx*f[side+'ForceX']+vz*f[side+'ForceZ']<=0,`${id}: passive shoe added work at ${t} ms`);
    }
  }
  if (mid!=null) checkFreeSwing(m,id,mid);
  if (m.trick>=2) checkCatch(m,id,meets);
}

function checkCatch(m,id,meets) {
  const first=Math.min(...meets), last=Math.max(...meets);
  assert.ok(m.release<first && first<m.land && first===m.catchTime,`${id}: no airborne catch`);
  for (const [i,plant] of meets.entries()) {
    if (plant===m.land) continue;
    const {side}=m.feet[i];
    assert.ok(m.at(plant)[side]>0 && m.at(plant).gap>0,`${id}: missing ${side} catch reaction`);
  }
  if (first===last || last===m.land) return;
  // Shift only the rider during single support. The planted shoe stays
  // with the grip; its free partner moves with the rider.
  const i=meets.indexOf(first), time=Math.floor((first+last)/2), f=m.at(time);
  m.poseAt(joints,f,time);
  const locked=joints[i].position.clone(), freeY=joints[1-i].position.y;
  f.riderY+=.001;
  m.poseAt(joints,f,time);
  near(joints[i].position.distanceTo(locked),0);
  assert.ok(joints[1-i].position.y-freeY>.0005,`${id}: uncaught foot was locked to the deck`);
}

// The support rectangle moves with both axles, not the world axes.
const rotated={x:1,z:2,qx:0,qy:Math.SQRT1_2,qz:0,qw:Math.SQRT1_2,riderX:1,riderZ:2+axleX-.01,tailLean:0,noseLean:0};
near(supportMargin(rotated),.01);
near(supportMargin({...rotated,riderX:1.09}),-.014);
near(supportMargin({...rotated,riderZ:2-axleX-.03}),-.03);

// Replay through compression with two straight-down loads on one rail.
// No planted-shoe controller: it would move the pressures back inboard.
// This tests clearance, not the ability to balance outside the wheel track.
function railLanding(jump,stiffness,z) {
  const {land,riderMass}=jump;
  const width=jump.landing.rolling-land, start=land+.5;
  const peak=-riderMass*jump.at(land).riderVy*1000*Math.sin(Math.PI/(4*width));
  const pulses=jump.pulses.slice();
  for (const foot of [0,1]) {
    const x=foot ? -mount : mount, point=[x,.024+profile(x,z),z];
    pulses.push({foot,start,width,point,force:[0,-riderMass*9.81/2,0],flat:true},
      {foot,start,width,point,force:[0,-peak,0]});
  }
  const run=solve({...jump,pulses,stiffness,duration:land+width}), frame={};
  let gap=Infinity;
  for (let t=land;t<=run.duration;t++) gap=Math.min(gap,run.at(t,frame).clearance);
  return gap;
}
near(wheelGap(0),.022);
// Reuse the actual solves for the rail proof, knob comparisons and PMX.
const presets=tricks.map((id,trick)=>{
  const recorded=recordRun((...args)=>{
    const m=attempt(...args);
    checkPreset(m,id);
    return m;
  },trick,preset(trick));
  const m=playback(recorded);
  checkOutcome(m.goofy,`${id} (Goofy)`);
  return m;
});
const proofJump=presets[0];
// A rise-time edit changes the actual recovery push, not the descent or
// the end height. Both extremes must fit the native load and pose tables.
for (const rise of [600,1200]) {
  const jump=attempt(0,{...preset(0),rise});
  checkOutcome(jump);
  const {rolling}=jump.landing;
  assert.equal(rolling,proofJump.landing.rolling);
  assert.equal(jump.finish,rolling+rise+150);
  const load=m=>m.at(rolling+150).left;
  assert.ok(rise<proofJump.landing.rise ? load(jump)>load(proofJump) : load(jump)<load(proofJump));
  near(jump.at(jump.finish).riderY,proofJump.at(proofJump.finish).riderY,.005);
}
{
  // Start above the economical push, with a manually turned front shoe.
  const s=preset(0);
  s.drive+=8;
  s.feet[0].angle++;
  const original=structuredClone(s);
  let initial, calls=0;
  const best=optimize((...args)=>{
    const m=attempt(...args);
    if (++calls===1) initial={impulse:m.jumpImpulse,margin:m.landing.margin,clearance:m.obstacle.clearance};
    return m;
  },0,s,'launch',solutions[0]);
  assert.deepEqual(s,original);
  assert.ok(calls<=8 && best.energy<best.initialEnergy);
  assert.deepEqual({...best.settings,drive:s.drive},s,'launch must leave unrelated controls alone');
  const winner=playback(best.recording);
  checkOutcome(winner);
  checkOutcome(winner.goofy);
  near(winner.joints.energy(winner.finish,0)+winner.joints.energy(winner.finish,1),best.energy);
  assert.equal(winner.settings.drive,best.settings.drive);
  assert.ok(winner.jumpImpulse<initial.impulse && winner.jumpImpulse===winner.goofy.jumpImpulse);
  assert.ok(winner.landing.margin>=.9*initial.margin && winner.obstacle.clearance>=Math.min(.006,initial.clearance));
  s.motors[0]={hip:0,knee:0,ankle:0};
  assert.equal(optimize(attempt,0,s,'launch',solutions[0]),null,'an unsupported launch cannot win on energy');
}
// Choose a capacity between measured demands, not one calibrated to
// the timing or amplitude of a particular landing pulse.
const ankle={}, demandPeak=[0,0];
for (let t=0;t<=proofJump.landing.rolling;t++) for (let i=0;i<2;i++) {
  proofJump.joints.read(t,i,ankle);
  const phase=+(t>proofJump.land);
  demandPeak[phase]=Math.max(demandPeak[phase],ankle.ankleTorque);
}
const delayed=simulate(0,{...preset(0),ankleTorque:(demandPeak[0]+demandPeak[1])/2});
assert.ok(delayed.finish>=proofJump.land && delayed.joints.first && !delayed.landing,
  'failure during absorption cannot count as a roll-away');
for (const z of [-railWidth,railWidth]) {
  const gap=railLanding(proofJump,stockStiffness,z);
  console.log(`Hippie jump, rail ${z*1000} mm: minimum wheel gap ${(gap*1000).toFixed(3)} mm.`);
  assert.ok(gap>0,'same-rail landing must not bite');
}
for (let k=5;k<stockStiffness;k+=5) {
  const left=railLanding(proofJump,k,railWidth),right=railLanding(proofJump,k,-railWidth);
  assert.ok(left<=0 || right<=0,`${k} N·m/rad already clears both rails`);
}
const soft=preset(0);
soft.stiffness=50;
const cushioned=requested(0,soft);
assert.ok(cushioned.landing && cushioned.trucks.clearance>.001,'spread braking should keep the wheels clear');
// With immediate balance feedback the centered landing no longer
// bites. Load one edge of the same soft setup to exercise actual bite.
soft.stiffness=5;
soft.landing[0].z=-.055;
const bite=requested(0,soft);
assert.ok(bite.trucks.bite>bite.land && bite.finish===bite.trucks.bite,'stop on actual landing bite');
assert.ok(bite.at(bite.finish-1).clearance>0 && bite.at(bite.finish).clearance<=0,'first wheel contact');
for (const sign of [-1,1]) {
  const lean=preset(1);
  lean.carve=sign*.03;
  const carve=requested(1,lean);
  const loaded=carve.at(carve.snap/2), release=carve.at(carve.release), meet=carve.at(carve.land);
  assert.ok(loaded.noseLean*sign<-.01 && loaded.tailLean*sign<-.01,'opposed steering from loaded axles');
  assert.ok(carve.at(carve.snap).yaw*sign<-.02 && release.vz*sign>.09,'steering must change the takeoff velocity');
  assert.ok((meet.z-release.z)*sign>.035 && meet.z*sign>.08,'rolling carve must carry into the ollie');
  lean.carve=sign*.006;
  const gentle=requested(1,lean);
  assert.ok(gentle.landing && gentle.at(gentle.land).z*sign>.025,'a gentle carve changes where the wheels land');
  const flight=carve.at((carve.release+carve.land)/2);
  near(flight.noseLoad+flight.tailLoad,0);
  assert.ok(Math.max(Math.abs(flight.noseLean),Math.abs(flight.tailLean))<.001,'free hangers return to neutral');
}

const windblown=preset(0);
windblown.crosswind=15;
const stepOff=requested(0,windblown);
assert.ok(stepOff.wheels && supportMargin(stepOff.at(stepOff.land))<0,'wheel contact without rider support');
assert.equal(stepOff.balanceLost,stepOff.land);
assert.equal(stepOff.landing,null);
assert.equal(stepOff.finish,stepOff.land,'no roll-away after a step-off');
const missFrame=stepOff.at(stepOff.land);
const freeFeet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
stepOff.poseAt(freeFeet,missFrame,stepOff.land);
for (const {position} of freeFeet) {
  assert.ok(Math.abs(missFrame.z+position.z-missFrame.riderZ)<.05,'missed shoes should follow the rider, not the deck');
}
const unreachable=preset(2);
unreachable.travelScale=6;
const escaped=requested(2,unreachable);
assert.equal(escaped.catchTime,null,'cannot catch a board beyond reach');
assert.equal(escaped.landing,null);

// During inversion either face of the laminate can meet a shoe.
function soleGap(ball,q,i,length,p,eitherFace,subdivisions) {
  function distance(v) {
    if (Math.abs(v.z)>halfWidth(v.x)) return Infinity;
    const y=v.y-profile(v.x,v.z);
    return (eitherFace ? Math.abs(y) : y)-.006;
  }
  let gap=distance(ball);
  // A banked edge can touch the rail halfway between two outline
  // vertices. Check it by dense sampling, independently of the solver.
  let prev=rim[0];
  for (const point of rim) {
    for (let j=1;j<=subdivisions;j++) {
      const x=prev.x+(point.x-prev.x)*j/subdivisions;
      const z=prev.z+(point.z-prev.z)*j/subdivisions;
      p.set(i?-x:x,0,z).multiplyScalar(length).applyQuaternion(q).add(ball);
      gap=Math.min(gap,distance(p));
    }
    prev=point;
  }
  return gap;
}

// Check the visible pose, not just the angles reported by the solver.
function checkBody(m,t,f,b,{center,thigh,shin,inverse}) {
  near(b.legs[0].hip.distanceTo(b.legs[1].hip),.14653774);
  assert.ok(b.legs[0].knee.distanceTo(b.legs[1].knee)>.11,`${tricks[m.trick]}: knees overlap at ${t} ms`);
  center.copy(b.upper).multiplyScalar(.678);
  for (const [i,l] of b.legs.entries()) {
    thigh.subVectors(l.hip,l.knee);
    shin.subVectors(l.knee,l.ankle);
    near(thigh.length(),.37775669,1e-7);
    near(shin.length(),Math.hypot(.38654703,.01278183,.00004124));
    near(thigh.angleTo(shin),l.flex);
    shin.normalize().applyQuaternion(inverse.copy(joints[i].quaternion).invert());
    near(Math.atan2(shin.z,shin.y),l.bend);
    near(Math.asin(shin.x),l.bank);
    assert.ok(l.flex*deg>=4.999 && l.flex*deg<=150.001);
    assert.ok(l.bend*deg>=-50.001 && l.bend*deg<=38.001 && Math.abs(l.bank)*deg<=30.001);
    center.addScaledVector(l.hip,.05).addScaledVector(l.knee,.07325).addScaledVector(l.ankle,.02325)
      .addScaledVector(l.heel,.00725).addScaledVector(l.toe,.00725);
  }
  near(center.x+f.x,f.riderX); near(center.y,f.riderY); near(center.z+f.z,f.riderZ);
  for (const axis of ['x','y','z']) {
    assert.ok(Number.isFinite(b.legL[axis]+b.upperL[axis]));
    near(b.legP[axis]+b.upperP[axis],m.riderMass*f['riderV'+axis]);
  }
}

function checkFreeSwing(m,id,mid) {
  const f=m.at(mid);
  const body=m.poseAt(joints,f,mid);
  const before=body.legs.map((l,i)=>[l.knee.clone(),l.ankle.clone(),joints[i].position.clone()]);
  const shift=new Vector3(.005,.003,-.002);
  f.riderX+=shift.x; f.riderY+=shift.y; f.riderZ+=shift.z;
  const after=m.poseAt(joints,f,mid);
  for (const [i,l] of after.legs.entries()) {
    for (const [j,p] of [l.knee,l.ankle,joints[i].position].entries()) {
      assert.ok(before[i][j].add(shift).distanceTo(p)<1e-7,
        `${id}: ${m.feet[i].side} free limb stayed tethered to the deck at ${mid} ms`);
    }
  }
}

// Re-integrate the recorded reactions in world coordinates.
// The recorder averages approach traction but samples pressure points,
// drive pulses and touchdown at 1 ms. Audit the full integrated history.
function checkReactions(m,id) {
  const f={}, v=new Vector3(...m.velocity), wind=new Vector3(...m.wind), flow=new Vector3();
  const L=new Vector3(), lever=new Vector3(), impulse=new Vector3(), moment=new Vector3();
  const up=new Vector3(), q=new Quaternion(), actual=new Vector3();
  for (let t=0;t<=m.finish;t++) {
    m.at(t,f);
    const dt=t ? .001 : .0005;
    flow.subVectors(wind,v);
    v.addScaledVector(flow,.208*m.density*flow.length()*dt/m.riderMass);
    v.y-=9.81*dt;
    up.set(0,1,0).applyQuaternion(q.set(f.qx,f.qy,f.qz,f.qw));
    for (const side of ['left','right']) {
      lever.set(f.x-f.riderX+f[side+'PointX'],f.y-f.riderY+f[side+'PointY'],f.z-f.riderZ+f[side+'PointZ']);
      impulse.set(-f[side+'ForceX'],f[side],-f[side+'ForceZ']).multiplyScalar(dt);
      v.addScaledVector(impulse,1/m.riderMass);
      L.add(moment.crossVectors(lever,impulse)).addScaledVector(up,-dt*f[side+'Twist']);
    }
    assert.ok(v.distanceTo(actual.set(f.riderVx,f.riderVy,f.riderVz))<.021,`${id}: COM impulse at ${t}`);
    assert.ok(L.distanceTo(actual.set(f.riderLx,f.riderLy,f.riderLz))<.55,`${id}: angular impulse at ${t}`);
  }
}

// Replay the two-foot push without the internal traction solve. The
// fitted load must reduce off-axis effort without altering either wrench.
function checkThrust(m,id) {
  const original=solve({...m,duration:m.snap+m.overlap});
  const r=new Vector3(), force=new Vector3(), arm=new Vector3(), torque=new Vector3();
  const df=new Vector3(), dm=new Vector3();
  let before=0, after=0;
  for (let t=0;t<m.snap+m.overlap;t++) {
    const f=m.at(t), base=original.at(t), {legs}=m.poseAt(joints,f,t);
    df.set(0,0,0); dm.set(0,0,0);
    for (const [i,side] of ['left','right'].entries()) {
      r.set(f[side+'PointX'],f[side+'PointY']+f.y,f[side+'PointZ']);
      arm.subVectors(r,legs[i].hip);
      for (const sample of [base,f]) {
        const sign=sample===f ? 1 : -1;
        force.set(sample[side+'ForceX'],-sample[side],sample[side+'ForceZ']);
        assert.ok(force.y<=0 && Math.hypot(force.x,force.z)<=-.8*force.y+1e-6,`${id}: traction at ${t}`);
        df.addScaledVector(force,sign);
        dm.addScaledVector(torque.crossVectors(r,force),sign);
        const cost=torque.crossVectors(arm,force).lengthSq();
        if (sample===f) after+=cost; else before+=cost;
      }
    }
    near(df.length(),0,1e-9);
    near(dm.length(),0,1e-9);
  }
  assert.ok(after<before,`${id}: transfer increased hip moments`);
}
// Angular momentum from the solved links must follow external impulse.
// Check all free-flight samples, not just the two ends of an exchange.
function checkMomentum(m,id) {
  const delta=new Vector3(), sum=new Vector3(), external=new Vector3(), frame={};
  let squared=0,count=0,peak=0;
  for (let t=m.release;t<m.land;t++) {
    const {legL,upperL}=m.poseAt(joints,m.at(t,frame),t,true);
    delta.addVectors(legL,upperL).sub(external.set(frame.riderLx,frame.riderLy,frame.riderLz));
    sum.add(delta);
    squared+=delta.lengthSq();
    peak=Math.max(peak,delta.length());
    count++;
  }
  const rms=Math.sqrt(squared/count), integral=sum.length()*.001;
  console.log(`${id}: flight momentum error ${rms.toFixed(3)} RMS, ${peak.toFixed(3)} peak kg·m²/s, ${integral.toFixed(4)} kg·m² integrated`);
  // Bound accumulated error (kg·m²) as well as brief local spikes.
  // A high instantaneous residual must not persist through the jump.
  assert.ok(rms<.50 && integral<.12 && peak<7,`${id}: uncompensated body rotation`);
}
function pitchMoment(f) {
  let pitch=0;
  for (const side of ['left','right'])
    pitch+=(f.x+f[side+'PointX']-f.riderX)*f[side]+(f.y+f[side+'PointY']-f.riderY)*f[side+'ForceX'];
  return pitch;
}

// Measure only the part of each 1 ms change that immediately reverses.
// A rapid but monotonic release is not chatter. Stop before wood impact.
function checkDrive(m,id) {
  const off=Math.ceil(Math.max(...m.motors.map(l=>l.off)));
  let peak=0, a=m.at(0), b=m.at(1), c={};
  function reversal(x,y,z) {
    if ((y-x)*(z-y)<0) peak=Math.max(peak,Math.min(Math.abs(y-x),Math.abs(z-y)));
  }
  for (let t=2;t<=off;t++) {
    m.at(t,c);
    reversal(a.left,b.left,c.left);
    reversal(a.right,b.right,c.right);
    reversal(a.left+a.right,b.left+b.right,c.left+c.right);
    const old=a; a=b; b=c; c=old;
  }
  assert.ok(peak<.05*weight,`${id}: ${peak} N takeoff force reversal in 1 ms`);
  return peak;
}

function checkPreset(m,id) {
  const {error,margin}=checkOutcome(m,id);
  const {trick,landing,land,finish}=m;
  const setup=m.at(0), f=m.at(land), bottom=m.at(landing.rolling);
  near(setup.left+setup.right,weight,.01);
  near(pitchMoment(setup),0,.01);
  checkReactions(m,id);
  const reversal=checkDrive(m,id);
  if (trick) checkThrust(m,id);
  checkMomentum(m,id);
  checkMotion(m,id);
  checkMotionQuality(m,id);
  if (trick===2) checkFlick(m);
  for (const foot of [...m.feet,...landing.feet]) {
    near(m.at(foot.time)[foot.side],foot.peak);
    assert.ok(Math.abs(foot.z)<halfWidth(foot.x),`${id}: off-deck contact`);
  }
  const absorb=landing.rolling-land;
  assert.ok(f.riderVy<0 && absorb*(-f.riderVy)/2000<=f.riderY-f.y-.54 && bottom.riderY-bottom.y>.535,
    `${id}: absorption exceeds available leg travel`);
  const next=m.at(land+1);
  for (const a of ['X','Y','Z']) near(next['rider'+a],f['rider'+a]+.001*f['riderV'+a.toLowerCase()],.00002);
  for (let i=0;i<2;i++) {
    const spent=t=>m.joints.energy(t,i);
    near(spent(0),0);
    assert.ok(spent(land)>0 && spent(landing.rolling)>spent(land) && spent(finish)>spent(landing.rolling),
      `${id}: jump, absorption and recovery should each cost energy`);
    if (!trick) assert.ok(spent(land)>spent(m.release),`${id}: unloaded movement also costs energy`);
  }
  let impact=0,peakLanding=0;
  const joint={}, sample={};
  const vertical=new Vector3();
  const scratch={center:new Vector3(),thigh:new Vector3(),shin:new Vector3(),inverse:new Quaternion()};
  for (let t=0;t<=finish;t++) {
    m.at(t,sample);
    for (const key in sample) assert.ok(Number.isFinite(sample[key]),`${id}: nonfinite ${key} at ${t}`);
    near(Math.hypot(sample.qx,sample.qy,sample.qz,sample.qw),1);
    if (t>land && t<=landing.rolling) {
      const load=sample.left+sample.right;
      impact+=(load-weight)*.001;
      peakLanding=Math.max(peakLanding,load);
    }
    if (t<=m.snap+m.popWidth)
      assert.ok(sample.left<=m.feet[0].peak && sample.right<=m.feet[1].peak,`${id}: missed takeoff peak`);
    if (t>land)
      assert.ok(sample.left<=landing.feet[0].peak && sample.right<=landing.feet[1].peak,`${id}: missed landing peak`);
    const body=m.poseAt(joints,sample,t,true), rig=body.articulation;
    checkBody(m,t,sample,body,scratch);
    if (trick>=4 && t<=m.snap/2) {
      const [front,rear]=body.legs;
      assert.ok(Math.abs(front.hip.y-rear.hip.y)<.04,`${id}: uneven hips in scoop setup at ${t} ms`);
      for (const leg of body.legs) assert.ok(Math.abs(leg.knee.x-leg.ankle.x)<.07,
        `${id}: knee folded away from the planted ankle at ${t} ms`);
    }
    if (trick===3 && t>=m.strike && t<m.catchTime) {
      const toe=vertical.set(0,0,1).applyQuaternion(joints[0].quaternion);
      assert.ok(toe.x>=0,`${id}: guide toe turned past +Z toward the tail at ${t} ms`);
    }
    if (t>=landing.rolling+landing.rise) {
      vertical.set(0,1,0).applyQuaternion(rig.chest);
      assert.ok(vertical.y>Math.cos(7/deg),`${id}: tipping after standing at ${t}`);
    }
    for (let i=0;i<2;i++) {
      m.joints.read(t,i,joint);
      assert.ok(Number.isFinite(joint.plantarEffort) && Number.isFinite(joint.inversionEffort) && Number.isFinite(joint.twistEffort),
        `${id}: nonfinite ankle effort at ${t} ms`);
      const spent=m.joints.energy(t,i);
      assert.ok(Number.isFinite(spent) && (!t || spent>=m.joints.energy(t-1,i)),`${id}: metabolic cost at ${t} ms`);
    }
  }
  near(impact,-m.riderMass*f.riderVy,.05);
  // Regression envelope for the presets, not a limit on edited attempts.
  assert.ok(peakLanding<4*weight,`${id}: combined landing force peaked at ${peakLanding} N`);
  console.log(`${id}: cleared by ${(m.obstacle.clearance*1000).toFixed(1)} mm, rotation error ${error.toFixed(2)}°, `+
    `minimum support ${(1000*margin).toFixed(1)} mm, wheel gap ${(1000*m.trucks.clearance).toFixed(2)} mm, `+
    `peak takeoff force reversal ${reversal.toFixed(2)} N.`);
}
const low=preset(1);
low.popScale=0;
assert.ok(!(requested(1,low).obstacle.clearance>0),'removing pop must not lift the deck over the stack');

// At 1/4 speed, successive 60 Hz frames are roughly 4 ms apart.
const ride=presets[5];
const shown=t=>{
  const frame=ride.at(t);
  steadyGrip(ride,t,frame);
  return frame;
};
let maxStep=0;
for (const side of ['left','right']) {
  for (const [start,end] of [[0,ride.snap],[ride.land+1,ride.finish]]) {
    let previous;
    for (let t=start;t<end;t+=4) {
      const frame=shown(t);
      const force=new Vector3(frame[`${side}ForceX`],-frame[side],frame[`${side}ForceZ`]);
      if (previous) maxStep=Math.max(maxStep,previous.angleTo(force)*deg);
      previous=force;
    }
  }
}
assert.ok(maxStep<2,`unstable displayed grip: ${maxStep}° in 4 ms`);
const initialGrip=shown(ride.land+100);
for (const t of [ride.snap,ride.snap+ride.overlap,ride.release,ride.land-1,ride.land]) {
  assert.deepEqual(shown(t),ride.at(t),'display filtering must not cross contact boundaries');
}
assert.deepEqual(shown(ride.land+100),initialGrip,'grip depends on seek order');
console.log(`BS shove-it: largest displayed grip change ${maxStep.toFixed(2)}° per 4 ms.`);
// Perturb the free motor or its clock, never the catch fit.
{
  const m=presets[2], flick=m.pulses.find(p=>p.vertical);
  const {onset,width,peak}=flick, nominal=m.at(peak);
  const start=Math.ceil(onset-.25), stop=Math.ceil(onset+width-.25);
  assert.ok(nominal.left>0 && peak>=start && peak<stop,'peak must be inside the loaded stroke');
  for (let t=start;t<stop;t++) assert.ok(m.at(t).left<=nominal.left,'report measured peak pressure');
  const replay=change=>solve({...m,pulses:m.pulses.map(p=>p===flick ? {...p,...change} : p)});
  const early=replay({onset:onset-width/2});
  assert.ok(early.at(Math.round(onset-width/4)).left>0,'the motor clock controls the onset of pressure');
  const attack=Math.round(onset+.2*width), release=Math.round(onset+.8*width);
  const quick=replay({rampIn:.12,rampOut:.5});
  const up=quick.at(attack).left, down=quick.at(release).left;
  const slow=replay({rampIn:.5,rampOut:.12});
  assert.ok(up>slow.at(attack).left && down<slow.at(release).left,'move pressure earlier at the same duration');
  const vertical=dy=>replay({vertical:flick.vertical.map(v=>v+dy)});
  assert.ok(vertical(-1).at(peak).left>nominal.left && vertical(1).at(peak).left<nominal.left,
    'resist closing speed, not elapsed time alone');
  const separate=vertical(30);
  for (let t=start;t<stop;t++) {
    const f=separate.at(t);
    near(Math.hypot(f.left,f.leftForceX,f.leftForceZ),0);
  }
  const drive=(dx,dz)=>replay({motion:flick.motion.map((v,i)=>v+(i%2 ? dz : dx))});
  const slower=drive(-1,0).at(peak);
  assert.ok(slower.leftForceX<nominal.leftForceX && slower.lz>nominal.lz,
    'slower forward toe reduces nose pressure torque');
  const fast=drive(0,-5);
  assert.ok(fast.at(peak).lx<nominal.lx,'outward toe speed must drive flip momentum');
  let ratio=0;
  for (let t=start;t<stop;t++) ratio=Math.max(ratio,gripRatio(fast.at(t),'left'));
  near(ratio,.8,1e-6);
}
{
  // Auto can already be close to zero. Compare the two requested goals
  // against one another, not against an unconstrained stroke.
  const s=preset(2);
  s.conditions.loaded={mode:'preferred',target:0};
  const neutral=attempt(2,s);
  checkOutcome(neutral,'Neutral loaded lead');
  checkFlick(neutral);
  checkMotionQuality(neutral,'Neutral loaded lead');
  assert.notEqual(neutral.loadedLead,presets[2].loadedLead,'zero preference is not Auto');
  s.conditions.loaded.target=.03;
  const mild=attempt(2,s);
  checkOutcome(mild,'Loaded lead');
  const error=m=>Math.abs(m.loadedLead-s.conditions.loaded.target);
  assert.ok(Math.abs(neutral.loadedLead)<Math.abs(mild.loadedLead) && error(mild)<error(neutral),
    'each loaded lead preference should move the knee toward its target');
  checkFlick(mild);
  checkMotionQuality(mild,'Loaded lead');
  s.guideScale=0;
  const disabled=attempt(2,s);
  assert.equal(disabled.loadedLead,undefined);
  assert.ok(!disabled.landing && disabled.catchTime===null,'the preference cannot rescue a missing guide push');
}
{
  // Fit the free swing without either horizontal offset or a depth
  // target. Muscle activity cannot disappear at release, even with
  // simultaneous recruitment of the opposing group.
  const s=preset(2);
  s.conditions.depth.mode='auto';
  s.conditions.reach=false;
  function freeSwing() {
    const m=attempt(2,s);
    const pulse=m.pulses.find(p=>p.vertical);
    assert.ok(m.landing && m.catchTime!=null && !m.joints.first);
    checkLaminate(m,'Free reach',pulse.onset+pulse.width);
    checkMotionQuality(m,'Free reach');
    return m;
  }
  // With no requested lead both shoes still have to clear the rail.
  freeSwing();
  s.conditions.loaded={mode:'preferred',target:.03};
  const depth=freeSwing().flick.depth;
  s.conditions.activation=true;
  const active=freeSwing();
  const [peak,off,follow]=active.recruitment;
  assert.ok(peak.time<off.time && off.time<follow.time && follow.time===active.flickTime);
  assert.ok(peak.extension+peak.flexion>0 && Math.abs(active.flick.depth-depth)>1e-6,
    'recruitment must affect motion, not just the readout');
  for (const [a,b] of [[peak,off],[off,follow]]) {
    const dt=b.time-a.time;
    for (const group of ['extension','flexion']) {
      assert.ok(b[group]>=a[group]*Math.exp(-dt/40)-1e-10);
      assert.ok(b[group]<=1-(1-a[group])*Math.exp(-dt/10)+1e-10);
    }
  }
  s.guideScale=0;
  const missed=attempt(2,s);
  assert.ok(!missed.recruitment && !missed.landing && missed.catchTime===null);
}
{
  // A skimming shoe can meet the flat, separate and reload on the kick.
  // A moving pressure station is not one prescribed material point.
  const s=preset(2);
  Object.assign(s.conditions,{sliding:true,activation:true,reach:false,loaded:{mode:'preferred',target:.03}});
  s.conditions.depth.mode='auto';
  const m=attempt(2,s), p=m.pulses.find(p=>p.motor), b=m.tail;
  assert.ok(m.landing && !m.joints.first && m.recruitment && b.loaded>0);
  checkOutcome(m,'Sliding grip');
  checkMotion(m,'Sliding grip');
  checkMomentum(m,'Sliding grip');
  checkMotionQuality(m,'Sliding grip');
  checkLaminate(m,'Sliding grip',p.transfer);
  assert.ok(b.onset<b.off && b.firstX!==b.lastX,'a sliding patch must move');
  assert.ok(b.loaded<=b.off-b.onset && b.off<p.transfer+(p.motor.length-11)/14);
  const inverse=new Quaternion(), point=new Vector3();
  let saturated=false;
  for (let t=p.transfer;t<m.catchTime;t++) {
    const f=m.at(t);
    if (!Math.hypot(f.left,f.leftForceX,f.leftForceZ)) continue;
    assert.ok(t>=b.onset && t<b.off);
    const ratio=gripRatio(f,'left');
    assert.ok(ratio<=.800001,`sliding friction at ${t} ms`);
    saturated||=ratio>.799;
    point.set(f.leftPointX,f.leftPointY,f.leftPointZ).applyQuaternion(inverse.set(f.qx,f.qy,f.qz,f.qw).invert());
    near(point.y,profile(point.x,point.z)+.006,1e-7);
    assert.ok(Math.abs(point.z)<=halfWidth(point.x));
    m.poseAt(joints,f,t);
    point.set(f.leftPointX,f.y+f.leftPointY,f.leftPointZ).sub(joints[0].position)
      .applyQuaternion(inverse.copy(joints[0].quaternion).invert());
    assert.ok(Math.abs(point.y)<.002 && rim.some(r=>Math.hypot(point.x-r.x*s.shoe,point.z-r.z*s.shoe)<.012),
      `pressure off the sliding rim at ${t} ms`);
  }
  assert.ok(saturated,'fast slip must reach the grip limit');
  const height=t=>{
    const f=m.at(t);
    return f.y+point.set(-.39,profile(-.39,0),0).applyQuaternion(inverse.set(f.qx,f.qy,f.qz,f.qw)).y;
  };
  // Endpoints on the 2 kHz grid can be half a sample from a saved pose.
  near(b.rise,height(b.off)-height(m.strike),.004);
  near(b.rise,b.entry+b.pressure+b.friction+b.impact+b.pop+b.drift);
  assert.ok(b.impact>0 && b.pressure>0 && b.normal.pitch<0);
  if (b.onset<m.strike) assert.ok(b.earlyNormal.pitch<0 && Math.abs(b.earlyShear.lift)>0,'separate the slide from the rebound');
  const replay=change=>solve({...m,pulses:m.pulses.map(a=>a===p ? {...a,...change} : a)});
  const smooth=replay({friction:0});
  near(smooth.response().shear.pitch,0);
  near(smooth.response().friction,0);
  assert.ok(Math.abs(smooth.at(b.off).lx-m.at(b.off).lx)>.01,'no automatic recovery of lost grip');
  const lifted=p.motor.slice();
  lifted[1]+=.25;
  const air=replay({motor:lifted});
  assert.equal(air.response().loaded,0);
  for (let t=p.transfer;t<b.off;t++) {
    const f=air.at(t);
    near(Math.hypot(f.leftForceX,f.left,f.leftForceZ),0);
  }
  s.guideScale=0;
  const miss=attempt(2,s);
  assert.ok(!miss.landing && !miss.tail.loaded && miss.loadedLead===undefined);
  // Without activation the free station can meet the edge as the rail
  // turns upright. Clear it without an ankle snap or a reach target.
  s.guideScale=1;
  s.conditions.activation=false;
  const neutral=attempt(2,s);
  assert.ok(neutral.landing && !neutral.joints.first);
  checkLaminate(neutral,'Sliding free ankle',neutral.pulses.find(p=>p.motor).transfer);
  checkMotionQuality(neutral,'Sliding free ankle');
}
{
  const s=preset(2);
  // Both sides and every joint drive the actual board. Replay only the
  // loaded phase in an independent instance, without refitting the flight.
  for (const m of presets) {
    const time=Math.ceil(Math.max(...m.motors.map(l=>l.off)))+1;
    const base=solve({...m,duration:time},true);
    const original=base.at(time);
    base.relaunch(m.pulses,m.snap);
    assert.deepEqual(base.at(time),original,'checkpoint lost actuator state');
    for (let i=0;i<2;i++) near(base.legs[15*i+5],m.motors[i].off);
    const off=Math.max(...m.motors.map(l=>l.off));
    near(m.jumpImpulse,base.legs[11]+base.legs[26]-.001*weight*off);
    for (const [i,motor] of m.motors.entries()) {
      const {hip,knee,ankle,off}=motor;
      assert.ok(hip>0 && hip<=180 && knee>0 && knee<=180 && ankle>0 && ankle<=90);
      assert.ok(m.at(Math.floor(off-.5))[m.feet[i].side]>0);
      assert.deepEqual(m.goofy.motors[1-i],motor);
      const p=m.pulses.find(p=>p.foot===i && p.actuator);
      for (const axis of [8,9,10]) {
        const actuator=p.actuator.slice();
        actuator[axis]*=.5;
        const pulses=m.pulses.map(a=>a===p ? {...p,actuator} : a);
        const trial=solve({...m,pulses,duration:time});
        const changed=trial.at(time);
        assert.ok(Math.abs(changed.riderVy-original.riderVy)>.001,
          `${tricks[m.trick]}: side ${i} motor ${axis-8} did not affect takeoff`);
      }
      // A partial reduction can change impulse without crossing a
      // different half-step. A slack leg cannot sustain the push.
      const actuator=p.actuator.slice();
      actuator.fill(0,8);
      const slack=solve({...m,pulses:m.pulses.map(a=>a===p ? {...p,actuator} : a),duration:time});
      assert.ok(slack.legs[15*i+5]>0 && slack.legs[15*i+5]<m.snap);
    }
  }
  const m=presets[2];
  assert.ok(m.popAngles.hip>0 && m.popAngles.shin>0 && m.popAngles.vertical>0);
  for (const t of [m.snap,Math.floor(m.motors[1].off-1),Math.ceil(m.motors[1].off),m.catchTime,m.land]) {
    const a=m.at(t), b=m.goofy.at(t);
    near(a.right,b.left); near(a.rightForceZ,-b.leftForceZ);
    const original=m.poseAt(joints,a,t).legs[1], reflected=m.goofy.poseAt(joints,b,t).legs[0];
    near(original.knee.z,-reflected.knee.z);
    near(original.flex,reflected.flex);
    near(original.bank,-reflected.bank);
  }
  s.motors=preset(2).motors.map(()=>({hip:0,knee:0,ankle:0}));
  const miss=attempt(2,s);
  assert.ok(!miss.landing && miss.strike<0 && miss.motors.every(l=>!l.hip && !l.knee && !l.ankle));
  assert.ok(miss.finish===miss.driveLost && miss.finish<miss.snap);
  for (const i of [0,1]) {
    const p=preset(2);
    p.motors[i]=s.motors[i];
    const one=attempt(2,p);
    assert.ok(!one.landing && one.finish===one.driveLost && one.finish<one.snap);
    assert.equal(one.motors[1-i].off,null,'do not report a future release');
  }
  s.motors=preset(2).motors;
  s.kneeTorque=90;
  s.ankleTorque=45;
  const limited=attempt(2,s);
  assert.ok(limited.motors.every(m=>m.knee<=90 && m.ankle<=45));
  assert.ok(limited.joints.first && !limited.landing && limited.finish<limited.joints.first.time);
  Object.assign(s,preset(2));
  Object.assign(s.conditions,{sliding:true,activation:true,reach:false,loaded:{mode:'preferred',target:.03}});
  s.conditions.depth.mode='auto';
  for (const target of [.06,.09]) {
    s.conditions.loaded.target=target;
    const high=attempt(2,s);
    checkOutcome(high,'Sliding loaded lead');
    checkLaminate(high,'Loaded lead',high.snap);
    checkMotionQuality(high,'Loaded lead');
  }
}
// Both the heel and the scoop must yield vertically to moving material.
// Raising the free sole removes pressure without editing the motor clock.
for (const m of presets.slice(3)) {
  const drive=m.pulses.find(p=>p.vertical), side=m.feet[drive.foot].side;
  const t=Math.round(m.strike+drive.width*.6);
  const replay=dy=>solve({...m,pulses:m.pulses.map(p=>p===drive ? {...p,vertical:p.vertical.map(v=>v+dy)} : p)});
  assert.ok(replay(.3).at(t)[side]<m.at(t)[side],'opening speed must reduce pressure');
  const lifted=replay(20);
  for (let t=Math.ceil(m.strike);t<m.strike+drive.width-.25;t++) near(lifted.at(t)[side],0);
}
{
  // A follow-through edit changes the rider, not the calibrated board
  // impulses. Test the free, preferred and required results independently.
  const p=preset(2);
  p.conditions.depth.mode='auto';
  const free=attempt(2,p);
  assert.ok(free.landing && Number.isFinite(free.flick.lead));
  p.conditions.depth.mode='preferred';
  p.conditions.lead.mode='preferred';
  const style=attempt(2,p);
  const leadError=m=>Math.abs(m.flick.lead-p.conditions.lead.target);
  assert.ok(style.landing && style.flick.depth>free.flick.depth && leadError(style)<leadError(free));
  near(style.roll,free.roll);
  assert.equal(style.catchTime,free.catchTime);
  checkFlick(style);
  p.conditions.depth.mode=p.conditions.lead.mode='fixed';
  const fixed=attempt(2,p);
  assert.ok(fixed.landing);
  near(fixed.flick.lead,p.conditions.lead.target,.001);
  near(fixed.flick.depth,p.conditions.depth.target,.001);
  p.conditions.depth.target=.85;
  const missed=attempt(2,p);
  assert.ok(!missed.landing && missed.requested && missed.conditionMiss);
  assert.equal(missed.finish,missed.flickTime-1);
  const stance=preset(2);
  stance.conditions.catch[0]=null;
  const automatic=attempt(2,stance);
  stance.conditions.catch[0]=.22;
  const preferred=attempt(2,stance);
  assert.ok(preferred.settings.landing[0].x>automatic.settings.landing[0].x,'front aim influences the catch fit');
  stance.landing[0].x=.20;
  const override=attempt(2,stance);
  near(override.settings.landing[0].x,.20);
  near(override.settings.landing[1].x,preferred.settings.landing[1].x);
  stance.spinScale=0;
  assert.equal(attempt(2,stance).catchTime,null,'a changed catch aim cannot rescue a disabled flick');
}
const custom=preset(2);
custom.spinScale=0;
// Without the flick the nose pitches past vertical. Euler roll then
// jumps by pi even though the deck has no appreciable flip momentum.
const noFlick=requested(2,custom);
assert.equal(noFlick.catchTime,null);
for (let t=noFlick.release;t<noFlick.land;t++)
  assert.ok(Math.abs(noFlick.at(t).lx)<.01,'no automatic flip without a flick');
custom.popScale=0;
const missed=simulate(2,custom);
assert.equal(missed.airborne,false,'no launch from a missing pop');
assert.equal(missed.landing,null,'a missed pop must not invent a catch');
assert.equal(missed.finish,missed.land);
assert.equal(missed.joints.first,null,'no-pop attempt ends at the grounded miss, not a later joint failure');
assert.ok(missed.at(missed.finish).riderY>missed.at(0).riderY);
for (const trick of [4,5]) {
  const off=preset(trick);
  off.spinScale=0;
  const straight=requested(trick,off);
  // The missed turn pitches past vertical. Euler yaw can jump by pi,
  // and air can change angular momentum even without a scoop.
  const release=Math.ceil(straight.release);
  let airYaw=0;
  const frame={};
  for (let t=release;t<straight.land;t++) airYaw+=straight.at(t,frame).torqueY*.001;
  assert.ok(Math.abs(straight.at(straight.land-1).ly-airYaw)<.01 &&
    straight.catchTime===null,'no automatic shove or catch');
  off.spinScale=1;
  off.guideScale=0;
  const single=requested(trick,off);
  // Without the guide's counterpush the board departs sideways.
  assert.ok(!single.landing && single.catchTime===null);
  const beforeImpact=single.at(single.land-1);
  assert.ok(Math.abs(beforeImpact.vz)>.12 && Math.abs(beforeImpact.z-single.centerZ)>.10,
    'the lone scoop must push the deck sideways');
  const paired=presets[trick];
  const sweep=paired.pulses.find(p=>p.scoop);
  const at=paired.strike+sweep.start+Math.round(.75*sweep.width);
  const full=paired.at(at);
  const slower=solve({...paired,pulses:paired.pulses.map(p=>p===sweep ?
    {...p,motion:p.motion.map((v,i)=>i%2 ? v*.5 : v)} : p)}).at(at);
  assert.ok(Math.abs(slower.rightForceZ)<Math.abs(full.rightForceZ) && Math.abs(slower.ly)<Math.abs(full.ly),
    'slower toe sweep reduces shear and turning momentum');
  // Keep the guide's downward load but remove its counterpush. Compare
  // to the paired stroke: tipping the deck also unloads the driving toe.
  const pulses=paired.pulses.map(p=>p.strike && !paired.feet[p.foot].pop ?
    {...p,force:[p.force[0],p.force[1],0]} : p);
  const drifting=solve({...paired,pulses});
  const direction=trick===4 ? 1 : -1;
  const end=drifting.strike+sweep.start+sweep.width;
  const unopposed=drifting.at(Math.ceil(end));
  assert.ok(direction*(unopposed.z-paired.centerZ)>.02 && direction*unopposed.vz>0 &&
    direction*(drifting.at(at).vz-full.vz)>.1,'removing the guide counterpush must expose sideways drift');
  assert.ok(full.right>0 && drifting.at(at).right===0 && unopposed.right===0,
    'the rear shoe cannot keep driving a deck that has rolled away');
}

// A different impulse or a different grip may miss. Neither edit should
// silently recalibrate the approach to recover the reference trajectory.
for (const trick of [1,2,3,4,5]) {
  const baseline=presets[trick], id=tricks[trick];
  const unbraked=requested(trick,{...preset(trick),catchScale:0});
  assert.equal(unbraked.catchTime,null);
  const before=Math.floor(baseline.catchTime)-1;
  assert.deepEqual(unbraked.at(before),baseline.at(before),`${id}: disabling the catch changed takeoff`);
  if (trick===1) {
    assert.ok(!unbraked.landing || !(unbraked.obstacle.clearance>0),'disabled recovery rescued the ollie');
    continue;
  }
  assert.ok(!unbraked.landing,`${id}: unbraked rotation should not ride away`);
  const axis=trick<4 ? 'lx' : 'ly';
  // A faster spin can miss altogether. Compare each run immediately
  // before interception or impact, before supplying a catch impulse.
  const slow=requested(trick,{...preset(trick),spinScale:.97});
  const slower=slow.at((slow.catchTime??slow.land)-1)[axis];
  const fast=requested(trick,{...preset(trick),spinScale:1.03});
  const quick=fast.at((fast.catchTime??fast.land)-1)[axis];
  assert.ok(Math.abs(quick)>Math.abs(slower),`${id}: spin scale must change angular momentum`);
  if (slow.catchTime!=null && fast.catchTime!=null)
    assert.ok(slow.catchTime-slow.strike>fast.catchTime-fast.strike,`${id}: slower rotation intercepted too early`);

  const first=baseline.landing.feet.findIndex(f=>f.plant===baseline.catchTime);
  assert.ok(first>=0);
  const normal=baseline.landing.feet[first], s=preset(trick);
  s.landing[first].x=Math.abs(normal.x)-.01;
  const moved=requested(trick,s);
  const changed=moved.returns.find(p=>p.foot===first && p.grip);
  assert.ok(changed,`${id}: no reaction at the edited shoe`);
  const {grip}=changed;
  near(grip.x,Math.sign(normal.x)*s.landing[first].x);
  near(grip.angle,normal.angle);
  near(changed.point[0],grip.x);
  assert.deepEqual(moved.at(before),baseline.at(before),`${id}: catch placement steered the approach`);
  const sample=Math.min(moved.land,baseline.land,Math.round(grip.plant+changed.width));
  assert.ok(Math.abs(moved.at(sample).lz-baseline.at(sample).lz)>.005,`${id}: shoe relocation did not change pitch momentum`);
}

{
  const normal=presets[3];
  const stroke=normal.returns.find(p=>p.grip?.plant===normal.catchTime);
  const side=normal.feet[stroke.foot].side;
  for (const catchScale of [.6,1.6]) {
    const changed=requested(3,{...preset(3),catchScale});
    assert.deepEqual(changed.at(normal.catchTime-1),normal.at(normal.catchTime-1),'braking changed the launch');
    const time=Math.round(normal.catchTime+stroke.width/2);
    assert.ok((changed.at(time)[side]-normal.at(time)[side])*(catchScale-1)>0,'catch scale changes braking load');
    assert.ok(Math.abs(changed.at(time).lx-normal.at(time).lx)>.001,'braking must alter roll momentum');
  }
}

// Perturb the other shoe independently. Inspect the changed braking
// moment and the supported weight split, not a prescribed landing path.
{
  const regular=presets[4], s=preset(4);
  const first=regular.landing.feet.findIndex(f=>f.plant===regular.catchTime);
  const other=1-first, normal=regular.landing.feet[other];
  s.landing[other].x=Math.abs(normal.x)-.010;
  const moved=requested(4,s);
  const touch=moved.returns.find(p=>p.foot===other && p.grip);
  const before=Math.min(touch.grip.plant,normal.plant)-1;
  assert.deepEqual(moved.at(before),regular.at(before),'moving one grip changed motion before that shoe landed');
  const at=Math.min(moved.land,regular.land,Math.round(touch.grip.plant+touch.width));
  assert.ok(Math.abs(moved.at(at).lz-regular.at(at).lz)>.005,'changed lever did not affect pitch');
  const settled=regular.at(regular.finish), rebalanced=moved.at(moved.finish);
  assert.ok(moved.landing && rebalanced[normal.side]>settled[normal.side],'shorter lever should carry more weight');
  for (const f of [settled,rebalanced]) near(pitchMoment(f),0,.5);
  near(rebalanced.left+rebalanced.right,settled.left+settled.right);

  const grip=regular.landing.feet[first];
  s.landing[first].z=.010+regular.landing.hand*grip.z;
  s.landing[first].angle=22;
  const edited=requested(4,s);
  const shifted=edited.returns.find(p=>p.foot===first && p.grip);
  near(shifted.grip.angle,22);
  near(shifted.grip.z-grip.z,.010*regular.landing.hand);
  near(shifted.point[2]-regular.returns.find(p=>p.foot===first && p.grip).point[2],.010*regular.landing.hand);
  const t=Math.round(shifted.grip.plant+shifted.width);
  assert.ok(Math.abs(edited.at(t).lx-regular.at(t).lx)>.005,'moving the pressure laterally must affect roll');
}

const reach=preset(1), standard=presets[1];
const rear=standard.feet.findIndex(f=>f.pop);
reach.landing[rear].x=Math.abs(standard.landing.feet[rear].x)-.01;
const narrow=simulate(1,reach);
checkOutcome(narrow,'Narrow ollie');
checkMotion(narrow,'Narrow ollie');
near(Math.abs(narrow.landing.feet[rear].x),reach.landing[rear].x);
// The landing edit is also a boundary condition for the ollie fit.
// Compare net force histories without pairing strokes by index.
let change=0;
const base={}, trial={};
for (let t=Math.max(standard.release,narrow.release);t<Math.min(standard.land,narrow.land);t++) {
  standard.at(t,base);
  narrow.at(t,trial);
  change+=Math.abs(base.left-trial.left)+Math.abs(base.right-trial.right);
}
assert.ok(change*.001>.01,'stance edit must affect the fitted contact impulses');

// A different search grid or load threshold should still find a
// rideable crossing. The active set is not a technique contract.
const strokes=m=>[...m.pulses,...m.returns].filter(p=>p.strike && p.force[1]<0);
const lightest=Math.min(...strokes(standard).map(p=>-p.force[1]));
for (const options of [{gridMs:60},{minimumLoad:15},{minimumLoad:Math.ceil(lightest)+1}]) {
  const refit=(await loadModel(bytes,{solutions,...options}))(1);
  checkOutcome(refit,`Ollie ${JSON.stringify(options)}`);
  checkMotionQuality(refit,`Ollie ${JSON.stringify(options)}`);
  if (options.minimumLoad) for (const p of strokes(refit))
    assert.ok(-p.force[1]>=options.minimumLoad,'retained a sub-threshold contact');
}
// Roll-in changes the actual deck-relative pose, not just the marker.
const stance=preset(1);
Object.assign(stance.feet[standard.lead],{z:.05,angle:25});
const setup=requested(1,stance), start=setup.at(0);
setup.poseAt(joints,start,0);
const setupShoe=joints[standard.lead], board=new Quaternion(start.qx,start.qy,start.qz,start.qw).invert();
near(setupShoe.position.clone().setY(setupShoe.position.y-start.y).applyQuaternion(board).z,.05);
const forward=new Vector3(0,0,1).applyQuaternion(setupShoe.quaternion).applyQuaternion(board);
near(Math.atan2(forward.x,forward.z)*deg,25,.1);
const adjusted=preset(1);
adjusted.feet[rear].x=-.26;
const moved=requested(1,adjusted);
assert.ok(Math.abs(moved.height-standard.height)>.03,'moving pop contact must alter launch');
const smooth=presets[2];
const vacuum=requested(2,{...preset(2),air:false});
assert.ok(smooth.airPeak>0 && vacuum.airPeak===0 && Math.abs(smooth.roll-vacuum.roll)>.001);
console.log('Open-loop misses, joint stops, stance edits, contact search and air-off passed.');

if (existsSync('.skater/祀.pmx')) {
  // The PMX parser ships extensionless imports; use the app's resolver.
  const {createServer}=await import('vite');
  const server=await createServer({
    configFile:false,server:{middlewareMode:true,hmr:false,watch:null},
    optimizeDeps:{noDiscovery:true},ssr:{noExternal:['@noname0310/mmd-parser']}
  });
  try {
    const {checkSkater}=await server.ssrLoadModule('/scripts/skater-physics.js');
    await checkSkater((k,settings)=>settings ? attempt(k,settings) : presets[k]);
  } finally {
    await server.close();
  }
}
