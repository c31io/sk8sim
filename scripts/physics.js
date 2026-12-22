import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { loadModel, preset, tricks, stances, surfaces } from '../src/model.js';
import { dynamics } from '../src/dynamics.js';
import { halfWidth } from '../src/geometry.js';
import { Quaternion, Vector3 } from 'three/webgpu';
import { footMotion } from '../src/foot-motion.js';
import { steadyGrip } from '../src/pushes.js';

const bytes = await readFile('public/physics.wasm');
const solve = await dynamics(bytes);
const simulate = await loadModel(bytes);
const deg = 180/Math.PI;
const near = (actual,expected,tol=1e-8) => assert.ok(Math.abs(actual-expected)<tol,`${actual} vs ${expected}`);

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
const rest=solve({velocity:[0,0,0],duration:200}).at(200);
near(rest.y,.082,.0002); near(rest.vy,0,.001);
console.log('Free fall, linear/angular impulse, angular momentum, rest contact and relative wind passed.');

function checkMotion(m,id) {
  const move = footMotion(m);
  const feet = [0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const frame = {};
  function seek(t) {
    m.at(t,frame);
    move(feet,frame,t);
  }
  const local = new Vector3(), inverse = new Quaternion();
  function onBoard(i) {
    inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert();
    local.copy(feet[i].position);
    local.y-=frame.y;
    return local.applyQuaternion(inverse);
  }
  seek(0);
  m.feet.forEach((f,i)=>{
    near(onBoard(i).x,f.x); near(onBoard(i).z,f.z);
  });
  if (m.trick) {
    const i=m.feet.findIndex(f=>!f.pop);
    const side=m.feet[i].side;
    const start=Math.abs(m.feet[i].x);
    seek(Math.round((m.snap+m.strike)/2));
    const halfway=Math.abs(onBoard(i).x);
    seek(Math.round(m.strike+12));
    assert.ok(start<halfway && halfway<Math.abs(onBoard(i).x),`${id}: guide must slide toward the raised end`);
    const guide=feet[i].position;
    near(guide.x,frame[`${side}PointX`],.0021);
    near(guide.y-frame.y,frame[`${side}PointY`],.0021);
    near(guide.z,frame[`${side}PointZ`],.0021);
    if (m.trick===2 || m.trick===3) {
      const off=m.strike+24;
      seek(Math.round(off+.20*(m.land-off)));
      const edge=(m.trick===2?-1:1)*m.settings.hand;
      assert.ok(guide.z*edge>.103,`${id}: flick must exit the correct rail`);
    }
  }
  const mid=Math.round((m.release+m.land)/2);
  seek(mid);
  for (const [i,f] of feet.entries()) {
    assert.ok(f.position.y>frame.y+.10,`${id}: airborne foot ${i} must clear the rotating deck`);
    assert.ok(f.position.x*m.settings.hand*(i?-1:1)>0,`${id}: feet should not cross during a shove`);
    near(f.quaternion.length(),1);
  }
  const before=feet[0].position.clone();
  seek(m.land-1);
  const returning=feet[0].position.clone();
  seek(m.land);
  assert.ok(returning.distanceTo(feet[0].position)<.015,`${id}: jump at touchdown`);
  m.landing.feet.forEach((f,i)=>{
    near(onBoard(i).x,f.x); near(onBoard(i).z,f.z);
  });
  seek(mid);
  near(before.distanceTo(feet[0].position),0);
}

let count=0, worst=0;
const failures=[];
for (const [trick,name] of tricks.entries()) for (const [stance,label] of stances.entries()) {
  let smoothSpeed;
  for (const [surface,ground] of surfaces.entries()) {
    const id=`${name} / ${label} / ${ground}`;
    const m=simulate(trick,stance,surface);
    const f=m.at(m.land);
    const roll=[0,0,-360,360,0,0][trick];
    const yaw=[0,0,0,0,180,-180][trick]*(stance===1?-1:1);
    const error=Math.hypot(m.pitch*deg,m.roll*deg-roll,m.yaw*deg-yaw);
    const up=1-2*(f.qx*f.qx+f.qz*f.qz);
    if (!(error<=15 && m.wheels && !m.inFlight && up>=Math.cos(15/deg) && Math.abs(f.gap)<.008)) {
      failures.push(`${id}: ${error.toFixed(2)}° error, probe ${f.contact}, gap ${f.gap.toFixed(4)} m`);
    }
    worst=Math.max(worst,error);
    assert.equal(Math.sign(f.x),[1,-1,-1,1][stance],id);
    assert.equal(m.end,trick?[-1,1,-1,1][stance]:0,id);
    const loaded=Math.abs(m.at(m.snap-1).vx);
    assert.ok(loaded>2.5 && loaded<3.7,`${id}: ${loaded} m/s just before unloading`);
    if (surface) assert.ok(loaded<smoothSpeed,`${id}: loaded rolling resistance`);
    else smoothSpeed=loaded;
    assert.ok(trick ? m.height>.19 && m.strike>=m.snap && m.airborne : m.height<.095,id);
    for (const foot of m.feet) {
      assert.ok(foot.peak>0 && foot.time>0 && foot.time<m.snap,id);
      assert.ok(Math.abs(foot.z)<halfWidth(foot.x),`${id}: off-deck contact`);
    }
    const landing=m.landing;
    assert.ok(landing && m.land<landing.rolling && landing.rolling<m.finish,`${id}: missing roll-away`);
    checkMotion(m,id);
    const exit=m.at(m.finish);
    assert.ok((exit.x-f.x)*m.direction>1 && exit.vx*m.direction>0,`${id}: no forward roll-away (${exit.x-f.x} m, ${exit.vx} m/s)`);
    assert.ok(exit.contact<4 && Math.abs(exit.gap)<.004 && 1-2*(exit.qx**2+exit.qz**2)>.98,`${id}: unstable roll-away (${exit.gap} m gap)`);
    near(exit.left+exit.right,65*9.81);
    if (trick) {
      const pop=m.at(m.snap+20), guide=m.at(Math.round(m.strike+12));
      const side=m.end===1?'left':'right', other=side==='left'?'right':'left';
      assert.ok(pop[side]>0 && pop[other]===0 && guide[side]===0 && guide[other]>0,id);
      near(pop[`${side}ForceZ`]/pop[side],m.pulses[4].force[2]/-m.pulses[4].force[1]);
      near(guide[`${other}ForceZ`]/guide[other],m.pulses[5].force[2]/-m.pulses[5].force[1]);
    }
    const clear=m.at(m.land-10);
    for (const side of ['left','right']) {
      near(Math.hypot(clear[side],clear[`${side}ForceX`],clear[`${side}ForceZ`]),0);
      const impactFrame=m.at(m.land+80);
      assert.ok(Math.hypot(impactFrame[`${side}ForceX`],impactFrame[`${side}ForceZ`])<=.8*impactFrame[side]+1e-6,`${id}: shoe friction`);
    }
    for (const [i,foot] of landing.feet.entries()) {
      const sign=(i?-1:1)*(trick>=4?-1:1);
      assert.equal(Math.sign(foot.x),sign,`${id}: foot must stay on rider's side after yaw`);
      assert.ok(Math.abs(foot.z)<halfWidth(foot.x) && Math.abs(Math.abs(foot.x)-.18)<.025,`${id}: not over bolts`);
      assert.ok(m.at(foot.time)[foot.side]>exit[foot.side],`${id}: no impact load`);
    }
    let impulse=0,impact=0;
    const sample={};
    for (let t=0;t<=m.finish;t++) {
      m.at(t,sample);
      assert.ok(Object.values(sample).every(Number.isFinite),`${id}: nonfinite at ${t}`);
      if (t<m.snap) impulse+=(sample.left+sample.right-65*9.81)*.001;
      if (t>m.land && t<=landing.rolling) impact+=(sample.left+sample.right-65*9.81)*.001;
      near(Math.hypot(sample.qx,sample.qy,sample.qz,sample.qw),1);
    }
    near(impulse,m.jumpImpulse,.01);
    near(impact,65*9.81*(m.land-m.snap)/2000,.05);
    count++;
  }
}
assert.equal(count,48);
assert.deepEqual(failures,[]);
console.log(`${count}/48 reference landings and loaded roll-aways. Worst rotation error: ${worst.toFixed(2)}°.`);

// At 1/4 speed, successive 60 Hz frames are roughly 4 ms apart. Rough
// ground should affect the direction, but not make a loaded shoe chatter.
const roughRide=simulate(5,3,1);
const shown=t=>{
  const frame=roughRide.at(t);
  steadyGrip(roughRide,t,frame);
  return frame;
};
let maxStep=0;
for (const side of ['left','right']) {
  for (const [start,end] of [[0,roughRide.snap],[roughRide.land+1,roughRide.finish]]) {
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
const initialGrip=shown(roughRide.land+100);
for (const t of [roughRide.snap,roughRide.snap+20,Math.round(roughRide.strike+12),roughRide.land-1,roughRide.land]) {
  assert.deepEqual(shown(t),roughRide.at(t),'display filtering must not cross contact boundaries');
}
assert.deepEqual(shown(roughRide.land+100),initialGrip,'grip depends on seek order');
console.log(`Rough nollie BS shove-it: largest displayed grip change ${maxStep.toFixed(2)}° per 4 ms.`);
const custom=preset(2,0);
custom.spinScale=0;
assert.ok(Math.abs(simulate(2,0,0,custom).roll)<Math.PI, 'no automatic flip without a flick');
custom.popScale=0;
const missed=simulate(2,0,0,custom);
assert.equal(missed.airborne,false,'no launch from a missing pop');
assert.equal(missed.landing,null,'a missed pop must not invent a catch');
assert.equal(missed.finish,missed.land);
checkMotion(simulate(2,3,1,preset(2,3,true)),'goofy nollie kickflip');
const goofy=preset(4,0,true);
const normal=simulate(4,0,0,goofy);
checkMotion(normal,'goofy frontside shove');
assert.ok(normal.landing.feet[0].x>0 && normal.landing.feet[1].x<0,'goofy shove swaps deck ends');
const touchdown=normal.at(normal.land);
const settled=normal.at(normal.finish);
goofy.landing[0].x=.125;
goofy.landing[0].z=-.045;
const relocated=simulate(4,0,0,goofy);
assert.deepEqual(relocated.at(relocated.land),touchdown,'landing edits must not change flight');
assert.ok(Math.abs(relocated.at(relocated.finish).x-settled.x)>1e-5,'landing position must affect physical contact');
const adjusted=preset(1,0);
const baseline=simulate(1,0,0,adjusted);
adjusted.feet[1].x=-.26;
const moved=simulate(1,0,0,adjusted);
assert.ok(Math.abs(moved.height-baseline.height)>.03,'moving pop contact must alter launch');
const locked=preset(2,0);
locked.fixedSurface=0;
const smooth=simulate(2,0,0,locked);
const rough=simulate(2,0,1,locked);
assert.deepEqual(smooth.pulses,rough.pulses);
assert.ok(Math.abs(smooth.roll-rough.roll)>.05,'same inputs on different ground');
locked.air=false;
const vacuum=simulate(2,0,0,locked);
assert.ok(smooth.airPeak>0 && vacuum.airPeak===0 && Math.abs(smooth.roll-vacuum.roll)>.001);
console.log('No flick, no pop, contact relocation, locked terrain comparison and air-off passed.');
