import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { existsSync } from 'node:fs';
import { loadModel, preset, tricks, supportMargin } from '../src/model.js';
import { dynamics } from '../src/dynamics.js';
import { playback, recordRun } from '../src/playback.js';
import { checkMotionQuality } from './motion.js';
import { channels } from '../src/actuation.js';
import { axleX, boltOffset, halfWidth, innerBolt, mount, outerBolt, profile, railWidth } from '../src/geometry.js';
import { Quaternion, Vector3 } from 'three/webgpu';
import { rim, forefoot, toe } from '../src/sole.js';
import { steadyGrip } from '../src/pushes.js';
import { stockStiffness, wheelGap } from '../src/trucks.js';

const bytes = await readFile('public/physics.wasm');
const solve = await dynamics(bytes);
const attempt = await loadModel(bytes);
const weight=40*9.81;
const outcomes={accepted:0,stopped:0};
// Evaluate the physical stop on every run. The board response to a given
// set of loads is a separate question, including when the rider can't
// produce those loads. Keep testing that entire requested trajectory too.
function simulate(...args) {
  const run=attempt(...args);
  const {first,read}=run.joints;
  const state={};
  if (first) {
    outcomes.stopped++;
    assert.equal(run.finish,Math.max(0,first.time-1));
    assert.equal(run.landing,null);
    assert.equal(run.at(first.time).riderY,run.at(run.finish).riderY);
    read(first.time,first.side==='left'?0:1,state);
    assert.ok(state[first.key]>run.settings[first.key]);
    if (first.time<=run.requested.catchTime) assert.equal(run.catchTime,null);
  } else outcomes.accepted++;
  for (let t=0;t<=run.finish && t!==first?.time;t++) for (let i=0;i<2;i++) {
    read(t,i,state);
    for (const key of channels) assert.ok(state[key]<=run.settings[key],`${key} at ${t}`);
  }
  return run.requested??run;
}
// Only edited attempts may use the diagnostic trajectory. Every preset
// must reach the actual roll-away with both legs inside the envelope.
function execute(trick) {
  const run=simulate(trick);
  const p=run.settings, id=tricks[trick];
  assert.ok(!run.joints.first,`${id}: ${JSON.stringify(run.joints.first)}`);
  assert.ok(run.landing && run.finish>run.landing.rolling+run.landing.rise && !run.balanceLost && run.trucks.bite===null,id);
  const setup=run.at(0);
  // Before the drive, sum measured moments about the rider, not the
  // board. Friction at the moving grip has a vertical lever as well.
  let pitch=0;
  for (const side of ['left','right']) {
    const dx=setup.x+setup[side+'PointX']-setup.riderX;
    const dy=setup.y+setup[side+'PointY']-setup.riderY;
    pitch+=dx*setup[side]+dy*setup[side+'ForceX'];
  }
  near(setup.left+setup.right,weight,.01);
  near(pitch,0,.01);
  if (trick) assert.ok(setup.right>0 && setup.right<100,'light rear contact under the forward COM');
  run.poseAt(joints,setup,0);
  for (const [i,foot] of p.feet.entries()) {
    if (foot.pop) continue;
    const sign=Math.sign(foot.x), shoe=joints[i];
    if (!trick) {
      near(sign*shoe.position.x,mount);
      continue;
    }
    let leading=-Infinity;
    for (const {x,z} of rim) {
      const point=new Vector3(i ? -x : x,0,z).multiplyScalar(p.shoe).applyQuaternion(shoe.quaternion);
      leading=Math.max(leading,sign*(shoe.position.x+point.x));
    }
    if (trick>=4) {
      assert.ok(innerBolt-leading>.045 && shoe.position.x>0,`${id}: set the guide back on the nose half`);
      near(p.feet[1].x,preset(1).feet[1].x);
    } else near(innerBolt-leading,.030,.0001);
  }
  if (trick>=2) checkCatch(run,id);
  if (trick>=3) {
    checkKneeTracking(run,id);
    checkDescent(run,id);
  }
  if (trick===2) checkKick(run,id);
  if (trick>=1 && trick<=3) {
    // Check the actual line to the rear toe as the knee folds, not
    // just the joint angle at impact. The guide stroke varies by trick.
    const pop=p.feet.findIndex(foot=>foot.pop);
    const stroke=run.pulses.find(p=>p.strike && p.foot!==pop);
    const toeLine=new Vector3();
    const clear=Math.ceil(run.strike+stroke.start+stroke.width);
    const end=Math.max(400,Math.ceil(run.strike+run.popWidth));
    for (let t=Math.min(clear,400);t<=end;t++) {
      const body=checkBody(run,t), leg=body.legs[pop], link=body.articulation.links[pop];
      toeLine.set(0,0,.269*p.shoe).applyQuaternion(link.foot).add(joints[pop].position).sub(leg.ankle);
      assert.ok(link.shin.angleTo(toeLine)*deg<5,`${id}: rear ankle folded during follow-through at ${t} ms`);
    }
  }
  if (trick===3) {
    const pop=p.feet.findIndex(foot=>foot.pop);
    const shoe=i=>p.feet[i].z*p.hand;
    const pressure=i=>run.pulses[i].point[2]*p.hand;
    assert.ok(shoe(pop)<pressure(pop) && pressure(pop)<0 &&
      shoe(1-pop)>pressure(1-pop) && pressure(1-pop)>0,`${id}: stagger the balls and counterload the heel side`);
    // The drive impulses balance across the deck, not each instant of the push.
    near(pressure(0),-pressure(1));
    // Compare the hinge axes in 3D. Projecting the toe onto the floor
    // confuses plantarflexion with a change of heading at full reach.
    const ankleAxis=new Vector3();
    for (let t=run.snap;t<=Math.ceil(run.strike);t++) {
      const link=checkBody(run,t).articulation.links[pop];
      ankleAxis.set(-1,0,0).applyQuaternion(link.foot);
      const misalignment=ankleAxis.angleTo(link.flex.axis)*deg;
      assert.ok(misalignment<18,`${id}: rear knee and ankle diverged ${misalignment}° at ${t} ms`);
    }
    const stroke=run.pulses.find(p=>p.strike && p.foot!==pop);
    // As the rear leg tucks and opens for the catch, the knee should
    // sweep back once, not dart toward the nose and reverse. Measure
    // in the rider's frame so travel and board drift cancel out.
    let previous, backtrack=0;
    for (let t=Math.ceil((run.release+run.catchTime)/2);t<run.catchTime;t++) {
      const body=checkBody(run,t);
      const x=body.legs[pop].knee.x-body.center.x;
      if (previous!==undefined) backtrack+=Math.max(0,x-previous);
      previous=x;
    }
    assert.ok(backtrack<.015,`${id}: rear knee reversed ${backtrack*1000} mm approaching the catch`);
    for (const fraction of [.125,.5,.875]) {
      const t=Math.round(run.strike+stroke.start+fraction*stroke.width);
      const {articulation}=checkBody(run,t);
      for (const {flex,thigh} of articulation.links) {
        // The hinge, unlike a foot heading, measures where the knee
        // actually opens even when the rear leg is almost straight.
        const heading=Math.atan2(flex.axis.z,-flex.axis.x)*deg;
        assert.ok(heading>5 && heading<45 && thigh.x>0,`${id}: knee heading ${heading}° at ${t} ms`);
      }
    }
  }
  if (trick) checkPop(run,id);
  if (trick===1) checkExtension(run,id);
  checkMotionQuality(run,id);
  return run;
}

// Measure the push, not an endpoint pose. The wood can strike after the
// shoe has left the tail. Extending only then cannot drive the board.
function checkPop(m,id) {
  const i=m.feet.findIndex(foot=>foot.pop), side=m.feet[i].side;
  const start=checkBody(m,m.snap).legs[i];
  const knee=start.flex, ankle=start.bend;
  let flex=knee, bend=ankle, paired=0, load=0;
  const frame={};
  for (let t=m.snap+1;t<=Math.round(m.strike);t++) {
    const leg=m.poseAt(joints,m.at(t,frame),t).legs[i];
    if (leg.flex<flex && leg.bend<bend) paired+=frame[side];
    load+=frame[side];
    flex=leg.flex;
    bend=leg.bend;
  }
  assert.ok(paired>.5*load,`${id}: most of the snap impulse needs both joints extending`);
  assert.ok((knee-flex)*deg>20 && (ankle-bend)*deg>10,`${id}: ineffective extension into the pop`);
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

// Track the free hinge, thigh opening and actual contact corner separately.
function checkKick(m,id) {
  const i=m.feet.findIndex(f=>!f.pop), hand=m.settings.hand;
  const corner=new Vector3((i?-1:1)*toe.x,0,toe.z).multiplyScalar(m.settings.shoe);
  function sample(t) {
    const body=checkBody(m,t), {knee}=body.legs[i], {pelvis}=body;
    const axis=body.articulation.links[i].flex.axis;
    const tip=corner.clone().applyQuaternion(joints[i].quaternion).add(joints[i].position);
    return {
      tip,
      heading:deg*Math.atan2(axis.z,-axis.x),
      top:deg*Math.atan2((pelvis.x-knee.x)*m.end,(knee.z-pelvis.z)*hand),
      lead:(knee.x-tip.x)*-m.end,
      ankle:body.legs[i].bend*deg, legYaw:body.legL.y, upperYaw:body.upperL.y
    };
  }
  const {onset,width}=m.pulses.find(p=>p.vertical);
  const off=onset+width, flight=m.landing.feet[i].plant-off;
  const setup=sample(0), release=sample(Math.ceil(off));
  const lead=sample(Math.round(off+.15*flight));
  const exit=sample(Math.round(off+.24*flight)), through=sample(Math.round(off+.48*flight));
  let previous;
  for (let t=Math.ceil(onset-.25);t<=Math.round(off+.24*flight);t++) {
    const s=sample(t);
    if (t>m.release) assert.ok(Math.abs(s.heading-previous)<.60,
      `${id}: guide knee swivels faster than 600°/s at ${t} ms`);
    previous=s.heading;
    if (t+.25<off) {
      const f=m.at(t);
      const pressure=new Vector3(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
      assert.ok(pressure.distanceTo(s.tip)<.003,`${id}: missed outer toe at ${t} ms`);
      assert.ok(f.leftForceX>0 && f.left>0 && gripRatio(f,'left')<=.8+1e-6,
        `${id}: lost traction on the pocket at ${t} ms`);
    }
  }
  const peak=m.pulses.find(p=>p.vertical).peak;
  near(sample(peak).lead,m.loadedLead);
  const follow=sample(m.flickTime);
  assert.ok(Math.abs(follow.ankle-release.ankle)>5 && Math.abs(through.ankle)<Math.abs(follow.ankle),
    `${id}: guide ankle must articulate after toe-off and unwind toward the catch`);
  assert.ok(lead.top>setup.top && through.top<lead.top,`${id}: open the guide thigh and recover`);
  near(follow.lead,m.flick.lead);
  near(m.at(m.flickTime).riderY-follow.tip.y,m.flick.depth);
  assert.ok(Math.abs(exit.legYaw-through.legYaw)>.1,`${id}: leg sweep must exchange angular momentum`);
  near(exit.legYaw+exit.upperYaw,through.legYaw+through.upperYaw,.25);
}

// After braking, the two soles can exert opposing moments, but neither
// may pull on the deck or apply pressure outside its planted pad.
function checkDescent(m,id) {
  const [a,b]=m.returns;
  const start=Math.max(a.grip.plant+a.width,b.grip.plant+b.width);
  const f={}, q=new Quaternion(), point=new Vector3();
  for (let t=Math.ceil(start);t<m.land;t++) {
    m.at(t,f);
    m.poseAt(joints,f,t);
    for (const [i,{side}] of m.feet.entries()) {
      assert.ok(f[side]>=0,`${id}: tensile pressure at ${t}`);
      if (!f[side]) continue;
      const shoe=joints[i];
      point.set(f[side+'PointX'],f.y+f[side+'PointY'],f[side+'PointZ'])
        .sub(shoe.position).applyQuaternion(q.copy(shoe.quaternion).invert());
      assert.ok(Math.abs(point.y)<.01 && Math.abs(point.x)<.10*m.settings.shoe &&
          Math.abs(point.z)<.20*m.settings.shoe,
        `${id}: ${side} pressure outside the planted pad at ${t}`);
    }
  }
}

// A legal flexion rate alone doesn't prevent folding into a split.
function checkKneeTracking(m,id) {
  const frame={};
  // Include the approach and compression. Planted shoes alone don't
  // catch a transient split or collapse of the two knee planes.
  for (let t=m.catchTime-60;t<=m.landing.rolling;t++) {
    const {legs}=m.poseAt(joints,m.at(t,frame),t);
    const knees=legs[0].knee.x-legs[1].knee.x;
    const ankles=legs[0].ankle.x-legs[1].ankle.x;
    assert.ok(Math.abs(knees-ankles)<.15,`${id}: knees ${knees} vs ankles ${ankles} at ${t} ms`);
  }
}

function checkCatch(m,id) {
  const flip=m.trick<4;
  const i=m.feet.findIndex(f=>f.pop===flip);
  const first=m.feet[i].side, other=m.feet[1-i].side;
  const join=m.landing.feet[1-i].plant;
  assert.ok(m.catchTime>m.release && m.catchTime+1<join && join<m.land,id);
  near(m.landing.feet[i].plant,m.catchTime);
  const time=Math.floor((m.catchTime+join)/2), f=m.at(time);
  assert.ok(f[first]>0 && !f[other] && f.gap>0,`${id}: ${first} must arrest rotation alone`);
  if (!flip) {
    checkShoveApproach(m,id);
    assert.ok(f[first+'Twist']*f.ly<0 && Math.abs(f.ly)<Math.abs(m.at(m.catchTime-1).ly),
      `${id}: front foot must check yaw, not just press down`);
  }
  const feet=m.feet.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  m.poseAt(feet,f,time);
  const pressure=new Vector3(f[first+'PointX'],f.y+f[first+'PointY'],f[first+'PointZ']);
  pressure.sub(feet[i].position).applyQuaternion(feet[i].quaternion.clone().invert());
  assert.ok(Math.abs(pressure.y)<.008 && Math.abs(pressure.x)<.055 && Math.abs(pressure.z)<.19,
    `${id}: first impulse must be under the catching shoe`);
  const inverse=new Quaternion(f.qx,f.qy,f.qz,f.qw).invert();
  const shoe=feet[1-i], ball=shoe.position.clone();
  ball.y-=f.y;
  ball.applyQuaternion(inverse);
  const q=inverse.multiply(shoe.quaternion);
  const point=new Vector3();
  for (const p of rim) {
    point.set(i?p.x:-p.x,0,p.z).multiplyScalar(m.settings.shoe).applyQuaternion(q).add(ball);
    if (Math.abs(point.z)<=halfWidth(point.x)) {
      assert.ok(point.y>.006+profile(point.x,point.z),`${id}: second shoe already touching at ${time}`);
    }
  }
  // In single support only the catching leg must compensate for a
  // change in rider height. Its partner should keep swinging freely.
  const locked=feet[i].position.clone(), freeY=shoe.position.y;
  f.riderY+=.001;
  m.poseAt(feet,f,time);
  near(feet[i].position.distanceTo(locked),0);
  near(shoe.position.y-freeY,.001,.00001);
}
function checkShoveApproach(m,id) {
  const entry=m.at(m.catchTime);
  assert.ok(Math.abs(entry.yaw)*deg>160 && Math.abs(entry.yaw)<Math.PI &&
    Math.abs(entry.vy)<.04 && m.height-entry.y<.001,`${id}: catch the incoming truck at the apex`);
  const [first,second]=m.returns;
  const end=Math.max(first.grip.plant+first.width,second.grip.plant+second.width);
  for (const [i,grip] of m.landing.feet.entries()) {
    const f=m.at(grip.plant);
    m.poseAt(joints,f,grip.plant);
    const reach=m.direction*(joints[i].position.x+f.x-f.riderX);
    assert.ok((i ? -reach : reach)>.15,`${id}: catch over the ${i ? 'trailing' : 'incoming'} truck`);
  }
  assert.ok(end<m.land-50,`${id}: finish braking in the air`);
  const level=m.at(m.level);
  assert.ok(m.level>m.release && m.level<m.catchTime-150 && level.vy>1 &&
    Math.abs(level.pitch)*deg<1 && Math.abs(level.yaw)*deg<60,`${id}: level early on the rise`);
  for (let t=m.level;t<m.catchTime;t++) {
    const f=m.at(t);
    assert.ok(Math.hypot(f.pitch,f.roll)*deg<6,`${id}: stay level through the free turn at ${t}`);
  }
  const rear=m.feet.findIndex(foot=>foot.pop);
  // No second scoop. From rebound to free spin the rear shear builds
  // to a single peak, then goes to zero without a re-application.
  let previous=0, unloading=false;
  const sweep=(m.trick===5 ? -1 : 1)*m.settings.hand;
  for (let t=m.snap;t<m.catchTime;t++) {
    const f=m.at(t), shear=sweep*f.rightForceZ;
    if (t<=m.strike || shear>0) {
      const knee=checkBody(m,t).legs[rear];
      assert.ok(knee.flex*deg>=39.99,`${id}: straightened the scoop knee at ${t}`);
    }
    if (f.tailLoad+f.noseLoad>0) {
      assert.ok(!shear && !f.leftForceZ,`${id}: swept the tail on loaded wheels at ${t}`);
    }
    if (shear>0) assert.ok(gripRatio(f,'right')<=.8+1e-6,`${id}: scoop slipped at ${t}`);
    if (shear<previous) unloading=true;
    assert.ok(shear>=0 && (!unloading || shear<=previous),`${id}: reversed or repeated the scoop at ${t}`);
    previous=shear;
  }
  assert.ok(unloading && !previous,`${id}: release the rear toe before the catch`);
  {
    // A knee can whip inward while its flexion rate stays legal.
    const last=[new Vector3(),new Vector3()], toe=new Vector3(), shear=new Vector3();
    const toeOff=m.strike+m.pulses.find(p=>p.scoop).width;
    let peak=0,alignment=0;
    for (let t=m.snap;t<=toeOff;t++) {
      const f=m.at(t), {legs,articulation}=m.poseAt(joints,f,t);
      shear.set(f.rightForceX,0,f.rightForceZ);
      if (t>=m.strike && shear.lengthSq()>peak) {
        peak=shear.lengthSq();
        toe.set(0,0,1).applyQuaternion(joints[rear].quaternion).setY(0);
        alignment=sweep*toe.normalize().dot(shear.normalize());
      }
      assert.ok(legs[0].knee.x-legs[1].knee.x>.10,`${id}: knees collapse during scoop at ${t}`);
      for (let i=0;i<2;i++) {
        const axis=articulation.links[i].flex.axis;
        if (t>m.snap) assert.ok(axis.angleTo(last[i])<.017,`${id}: knee plane snaps at ${t}`);
        last[i].copy(axis);
      }
    }
    assert.ok(alignment>Math.cos(15/deg),`${id}: scoop across the shoe instead of along it`);
  }
  const legs=checkBody(m,m.catchTime).legs;
  assert.ok(Math.abs(legs[0].flex-legs[1].flex)*deg<10,`${id}: catch without forcing the guide leg straight`);
  for (let t=m.catchTime;t<=end;t++) {
    const f=m.at(t);
    assert.ok(f.gap>0 && f.left>=0 && f.right>=0,`${id}: invalid airborne support at ${t}`);
    if (t<second.grip.plant || t+1>=second.grip.plant+second.width) continue;
    // Work against the moving pad, including its velocity from yaw.
    const next=m.at(t+1);
    const vx=f.vx-f.riderVx+1000*(next.rightPointX-f.rightPointX);
    const vz=f.vz-f.riderVz+1000*(next.rightPointZ-f.rightPointZ);
    assert.ok(vx*f.rightForceX+vz*f.rightForceZ<=0,`${id}: rear foot drives the turn at ${t}`);
  }
  for (let t=end;t<m.land;t++) {
    const f=m.at(t);
    assert.ok(Math.abs(f.ly)<.06*Math.abs(entry.ly) && Math.abs(f.yaw)*deg>179,
      `${id}: hold the half-turn at ${t}`);
  }
  const approach=m.at(m.land-1);
  assert.ok(Math.hypot(approach.pitch,approach.roll)*deg<1,
    `${id}: bring both trucks down together`);
  const shoes=m.feet.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const q=new Quaternion(), point=new Vector3();
  for (const [i,grip] of m.landing.feet.entries()) {
    // One lift followed by one descent, not a second hop to wait for
    // the board. Measure the actual sole relative to the moving rider.
    const release=m.pulses.findLast(p=>p.strike && p.foot===i);
    let peak=-Infinity, low=Infinity;
    const lastBall=new Vector3();
    for (let t=Math.ceil(m.strike+release.start+release.width);t<grip.plant;t++) {
      const f=m.at(t);
      m.poseAt(shoes,f,t);
      const shoe=shoes[i], ball=shoe.position;
      if (i===rear) {
        // Measure the whole recovery, not just the 470–540 ms crossover.
        // Remove rolling and lateral drift but retain the actual lift.
        point.set(ball.x+f.x-f.riderX,ball.y,ball.z+f.z-f.riderZ);
        assert.ok(Math.abs(point.z)<.16,`${id}: rear foot chased the tail at ${t} ms`);
        if (peak>-Infinity) assert.ok(point.distanceTo(lastBall)<.005,
          `${id}: rear shoe moving faster than 5 m/s at ${t} ms`);
        lastBall.copy(point);
      }
      peak=Math.max(peak,ball.y);
      if (peak-ball.y>.002) low=Math.min(low,ball.y);
      assert.ok(ball.y<low+.002,`${id}: shoe ${i} lifts again at ${t}`);
      q.set(f.qx,f.qy,f.qz,f.qw).invert();
      point.copy(ball);
      point.y-=f.y;
      point.applyQuaternion(q);
      const gap=soleGap(point,q.multiply(shoe.quaternion),i,m.settings.shoe);
      assert.ok(gap>=0,`${id}: shoe ${i} clips the turning deck at ${t} ms, gap ${gap}`);
    }
    // The shoe is approaching the incoming truck, not descending over
    // an already aligned grip. Check the full closing distance.
    let previous=Infinity, firstZ, firstGrip;
    for (let t=grip.plant-30;t<=grip.plant;t++) {
      const f=m.at(t);
      m.poseAt(shoes,f,t);
      q.set(f.qx,f.qy,f.qz,f.qw);
      point.set(grip.x,.006+profile(grip.x,grip.z),grip.z).applyQuaternion(q);
      const shoe=shoes[i].position;
      point.y+=f.y;
      const clearance=shoe.distanceTo(point);
      assert.ok(clearance<previous-.0005,`${id}: shoe ${i} waiting for the truck at ${t}`);
      const lateral=shoe.z+f.z-f.riderZ;
      if (i!==rear) assert.ok(Math.abs(lateral)<.025,`${id}: guide chased the truck past the center line at ${t}`);
      if (t===grip.plant) {
        assert.ok(peak-shoe.y>.02 && clearance<.009,`${id}: catch while descending onto the grip`);
        if (i===rear) assert.ok(lateral*(m.trick===4 ? -1 : 1)>.04,`${id}: catch on the landing side`);
        else assert.ok(Math.abs(lateral)<.015,`${id}: catch on the line of travel`);
      }
      previous=clearance;
      if (t===grip.plant-30) {
        firstZ=shoe.z;
        firstGrip=point.z;
      }
      if (t<grip.plant) near(f[grip.side],0);
    }
    assert.ok(Math.abs(point.z-firstGrip)-Math.abs(shoes[i].position.z-firstZ)>.03,
      `${id}: the board must rotate into shoe ${i}, not carry it through the approach`);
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
  assert.ok(!stop.landing && stop.requested.landing);
}
// Changing drive share should redistribute the push without changing lift.
{
  const p=preset(0);
  p.share=.6;
  const run=simulate(0,p);
  let left=0, total=0;
  for (let t=0;t<run.snap+run.overlap;t++) {
    const f=run.at(t);
    left+=f.left;
    total+=f.left+f.right;
  }
  near(left/total,p.share,.0001);
  near(total/1000-weight*(run.snap+run.overlap+.25)/1000,run.jumpImpulse,.01);
}
const feasible=attempt(0);
assert.ok(!feasible.joints.first && feasible.landing && feasible.finish>feasible.land);
const delayed=attempt(0,{...preset(0),ankleTorque:22});
assert.ok(delayed.finish>=feasible.land && delayed.joints.first && !delayed.landing,'failure during absorption cannot count as a roll-away');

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
console.log('Free fall, linear/angular impulse, angular momentum, rest contact and relative wind passed.');

// Inversion exchanges the grip and graphic sides. Test the solid
// laminate, including the ends of the shoe away from the marker.
function checkLaminate(m,id,off,join) {
  const point=new Vector3(), origin=new Vector3(), inverse=new Quaternion(), localSole=new Quaternion();
  const feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()})), f={};
  for (let t=Math.ceil(off);t<=join;t++) {
    m.at(t,f);
    m.poseAt(feet,f,t);
    inverse.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (const [j,foot] of feet.entries()) {
      origin.copy(foot.position);
      origin.y-=f.y;
      origin.applyQuaternion(inverse);
      localSole.multiplyQuaternions(inverse,foot.quaternion);
      for (const p of rim) {
        point.set(j?-p.x:p.x,0,p.z).multiplyScalar(m.settings.shoe).applyQuaternion(localSole).add(origin);
        if (Math.abs(point.z)>halfWidth(point.x)) continue;
        assert.ok(Math.abs(point.y-profile(point.x,point.z))>=.006,`${id}: shoe ${j} cut through deck at ${t} ms`);
      }
    }
  }
}

function checkMotion(m,id) {
  const move = m.poseAt;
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
  for (let t=0;t<=m.snap;t+=10) {
    seek(t);
    for (const [i,shoe] of feet.entries()) {
      const gap=soleGap(onBoard(i),inverse.multiply(shoe.quaternion),i,m.settings.shoe);
      assert.ok(gap>=0 && gap<.008,`${id}: loaded sole ${i} at ${t} ms, gap ${gap}`);
    }
  }
  if (m.trick) {
    const i=m.feet.findIndex(f=>!f.pop);
    const side=m.feet[i].side;
    const start=Math.abs(m.feet[i].x);
    seek(Math.round((m.snap+m.overlap+m.strike)/2));
    const halfway=Math.abs(onBoard(i).x);
    const guide=m.pulses.find(p=>p.strike && p.foot===i);
    const stroke=u=>Math.round(m.strike+guide.start+guide.width*u);
    seek(stroke(.5));
    assert.ok(start<halfway && halfway<Math.abs(onBoard(i).x),`${id}: guide must slide toward the raised end`);
    const flip=m.trick===2 || m.trick===3;
    const pressure=()=>new Vector3(frame[`${side}PointX`],frame.y+frame[`${side}PointY`],frame[`${side}PointZ`]);
    const shoe=feet[i];
    const tip=pressure().sub(shoe.position).applyQuaternion(shoe.quaternion.clone().invert());
    const atTip=()=>tip.clone().applyQuaternion(shoe.quaternion).add(shoe.position);
    if (m.trick<4) {
      const outer=tip.x*(i?-1:1)/m.settings.shoe, along=tip.z/m.settings.shoe;
      assert.ok(outer>.07 && Math.abs(tip.y)<.003,`${id}: pressure should be on the outside of the shoe`);
      assert.ok(rim.some(p=>Math.hypot(p.x-outer,p.z-along)<.012),`${id}: pressure must reach the rim`);
      if (m.trick===2) assert.ok(along>.15,`${id}: use the outer toe`);
      if (m.trick===3) assert.ok(along<-.48,`${id}: use the outer heel`);
      if (!flip) assert.ok(outer>.16 && Math.abs(along)<.12,`${id}: drag with the side of the forefoot`);
      let first;
      for (const u of [.125,.875]) {
        seek(stroke(u));
        near(atTip().distanceTo(pressure()),0,.0006);
        const point=pressure();
        point.y-=frame.y;
        point.applyQuaternion(inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert());
        if (first) assert.ok((first.x-point.x)*m.end>.02,`${id}: loaded contact must travel up the kick`);
        else first=point;
        assert.ok(Math.abs(point.z)<=halfWidth(point.x),`${id}: drag off deck`);
      }
      seek(stroke(.5));
    }
    if (m.trick>=4) {
      const rear=m.feet[1-i].side;
      const scoop=feet[1-i];
      const pad=new Vector3(frame[`${rear}PointX`],frame.y+frame[`${rear}PointY`],frame[`${rear}PointZ`])
        .sub(scoop.position).applyQuaternion(scoop.quaternion.clone().invert());
      assert.ok(pad.distanceTo(new Vector3(0,0,.26*m.settings.shoe))<.012,`${id}: scoop off the toe pad`);
      assert.ok(frame[rear]>0 && frame[side]>0 && frame.leftForceZ*frame.rightForceZ<0,`${id}: both feet turn the board`);
      assert.ok(m.catchTime>m.release && m.catchTime<m.land-24,`${id}: no airborne guide catch`);
      seek(Math.floor((m.catchTime+m.returns[1].grip.plant)/2));
      assert.ok(frame[side]>0 && !frame[rear] && frame.gap>.035,`${id}: guide catches first`);
      const target=m.landing.feet[i];
      const grip=pressure();
      grip.y-=frame.y;
      grip.applyQuaternion(inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert());
      near(grip.x,target.x);
      assert.ok(Math.abs(grip.z-target.z)<.025,`${id}: braking pressure outside the forefoot`);
      assert.ok(onBoard(i).y-grip.y<.012,`${id}: guide must be on the grip while loaded`);
      const heading=inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert().clone().multiply(shoe.quaternion);
      for (const t of [Math.ceil(m.catchTime),Math.round(m.catchTime+12),m.land-1,m.land,m.finish]) {
        seek(t);
        const p=onBoard(i);
        near(p.x,target.x); near(p.z,target.z);
        near(heading.angleTo(inverse.multiply(shoe.quaternion)),0,1e-6);
      }
    }
    if (flip) {
      const rear=m.feet[1-i].side;
      assert.ok(frame[`${side}ForceX`]*m.end<0 && frame[side]>0,`${id}: forward-down flick`);
      const off=m.strike+guide.start+guide.width;
      assert.ok(m.catchTime>off && m.catchTime<m.land-40,`${id}: missing airborne catch`);
      seek(Math.round(off));
      const from=atTip(), startHeight=frame.riderY;
      const join=m.landing.feet[i].plant;
      seek(Math.round(off+.20*(join-off)));
      const edge=(m.trick===2?-1:1)*m.settings.hand;
      const exit=atTip();
      assert.ok((exit.z-from.z)*edge>0 && (exit.x-from.x)*m.end<0 && exit.y-frame.riderY<from.y-startHeight,
        `${id}: flick must go out, forward and down relative to the rider`);
      if (m.trick===3) {
        const t=Math.round(off+.40*(join-off));
        const {ankle,knee}=checkBody(m,t).legs[i];
        assert.ok((knee.x-ankle.x)*m.end>.20 && Math.abs(ankle.z-knee.z)<.08,
          `${id}: drive the heel forward in line with the knee`);
      }
      checkLaminate(m,id,off,join);
      for (let t=Math.round(m.catchTime)-65;t<=m.catchTime;t+=3) {
        seek(t);
        const board=new Quaternion(frame.qx,frame.qy,frame.qz,frame.qw);
        for (const z of [-railWidth,railWidth]) {
          const x=m.landing.feet[i].x;
          const rail=new Vector3(x,.006+profile(x,z),z).applyQuaternion(board);
          rail.y+=frame.y;
          rail.sub(feet[i].position).applyQuaternion(feet[i].quaternion.clone().invert());
          assert.ok(rail.y<0,`${id}: guide shoe clips the rail before catch at ${t}`);
        }
      }
      const previous=feet.map(f=>f.quaternion.clone());
      for (let t=m.catchTime-60;t<=join+25;t++) {
        seek(t);
        for (const [j,{quaternion:q}] of feet.entries()) {
          const tilt=2*Math.asin(Math.hypot(q.x,q.z))*deg;
          assert.ok(tilt<=20.01,`${id}: sole followed deck to ${tilt}° at ${t}`);
          if (t>m.catchTime-60) assert.ok(q.angleTo(previous[j])<.011,`${id}: ankle snapped at ${t}`);
          previous[j].copy(q);
        }
      }
      seek(join-1);
      assert.ok(frame[rear]>0 && frame[side]===0 && frame.gap>.02,`${id}: back foot must catch first`);
      const rail=m.returns[1].point[2];
      const beforeJoin=Math.sin(frame.roll)*rail;
      seek(join);
      assert.ok(Math.sin(frame.roll)*rail<beforeJoin && Math.sin(frame.roll)*rail<=.006 && frame[rear]>0 && frame[side]>0,
        `${id}: guide must meet the rising rail within one concave depth`);
      const before=Math.abs(m.at(m.catchTime-1).lx);
      assert.ok(Math.abs(m.at(join+m.returns[1].width).lx)<before*.15,`${id}: catch must arrest roll`);
    }
    if (m.trick===1) {
      const hand=m.settings.hand;
      const back=m.feet[1-i].side;
      assert.ok(frame[`${side}ForceZ`]*hand>0 && frame[`${side}ForceX`]*m.end<0,`${id}: guide drags forward and toe side`);
      assert.ok(m.level>m.release && m.level<m.catchTime && m.at(m.level-1).pitch*m.end<0 &&
        m.at(m.level).pitch*m.end>=0,`${id}: front stroke must carry through level before the pull`);
      for (let t=Math.ceil(m.release);t<m.land;t+=3) {
        seek(t);
        for (let j=0;j<2;j++) {
          const ball=onBoard(j);
          const gap=soleGap(ball,inverse.multiply(feet[j].quaternion),j,m.settings.shoe);
          assert.ok(gap>=0 && gap<.04,`${id}: ${gap} m sole clearance at ${t}`);
        }
      }
      const pullWidth=m.returns[0].width;
      const pressure=()=>new Vector3(frame[`${back}PointX`],frame[`${back}PointY`],frame[`${back}PointZ`])
        .applyQuaternion(new Quaternion(frame.qx,frame.qy,frame.qz,frame.qw).invert()).x;
      seek(Math.ceil(m.catchTime-.25));
      const startPull=onBoard(1-i).x, pressureX=pressure();
      seek(Math.round(m.catchTime+pullWidth/2));
      const across=(frame.z-m.centerZ)*hand;
      assert.ok(across>.020 && across<.032,`${id}: toe-side displacement ${across}`);
      assert.ok(frame[back]>0 && frame[`${back}ForceX`]*m.end>0 && !frame[side],`${id}: independent rear drag`);
      const rearX=onBoard(1-i).x;
      seek(Math.ceil(m.catchTime+pullWidth-.25)-1);
      const endPull=onBoard(1-i).x;
      assert.ok((endPull-startPull)*m.end>.03 && (endPull-rearX)*m.end>0 && frame.lz*m.end<0,`${id}: rear drag reverses pitch`);
      assert.ok((pressure()-pressureX)*m.end>.05,`${id}: pressure travels toward the tail in the deck frame`);
      const brake=m.returns.findLast(p=>p.foot===i);
      assert.ok(frame[`${back}ForceZ`]*hand<0 && brake &&
        m.at(m.strike+brake.start+brake.width/2)[`${side}ForceZ`]*hand<0,`${id}: sequential lateral recovery`);
      assert.ok(Math.abs(m.at(m.land).z-m.centerZ)<across,`${id}: return toward takeoff line`);
      // Measure in the deck frame so pitch and approach speed don't count
      // as foot slip. Even the shortest flights must plant early.
      seek(m.land-40);
      const previous=feet.map((_,j)=>onBoard(j).clone());
      for (let t=m.land-39;t<=m.land;t++) {
        seek(t);
        for (const [j,prev] of previous.entries()) {
          const ball=onBoard(j);
          const speed=Math.hypot(ball.x-prev.x,ball.z-prev.z)*1000;
          assert.ok(speed<2.25,`${id}: late shoe slide ${speed} m/s at ${t}`);
          if (t>m.land-10) near(ball.distanceTo(prev),0,1e-6);
          prev.copy(ball);
        }
      }
    }
  }
  const mid=Math.round((m.release+m.land)/2);
  seek(mid);
  for (const [i,f] of feet.entries()) {
    if (!m.trick) assert.ok(f.position.y>frame.y+.10,`${id}: airborne foot ${i} must clear the deck`);
    assert.ok(f.position.x*m.settings.hand*(i?-1:1)>0,`${id}: feet should not cross during a shove`);
    near(f.quaternion.length(),1);
  }
  const before=feet[0].position.clone();
  if (m.trick!==1) {
    for (const [j,foot] of m.landing.feet.entries()) {
      const first=m.catchTime===null ? m.land-40 : Math.ceil(foot.plant);
      if (m.catchTime!==null) {
        if (m.feet[j].pop===(m.trick<4)) near(foot.plant,m.catchTime);
        else assert.ok(foot.plant>m.catchTime && foot.plant<m.land,`${id}: second shoe must settle in flight`);
      }
      seek(first);
      const height=onBoard(j).y;
      for (let t=first;t<=m.land;t++) {
        seek(t);
        const p=onBoard(j);
        near(p.x,foot.x); near(p.z,foot.z);
        if (m.catchTime===null && t<m.land) near(frame[foot.side],0);
      }
      if (m.catchTime===null) assert.ok(height>onBoard(j).y+.005,`${id}: line up without planting early`);
      seek(m.land+30);
      const s=foot.side;
      const arm=new Vector3(frame[`${s}PointX`],frame[`${s}PointY`],frame[`${s}PointZ`]);
      arm.applyQuaternion(inverse.set(frame.qx,frame.qy,frame.qz,frame.qw).invert());
      near(arm.x,foot.x);
      // The ball stays planted while pressure shifts to brake the
      // turn. At 30 ms we're 30/80 of the way through engagement.
      const heelward=(foot.z-arm.z)*m.landing.hand;
      if (m.trick>=4) {
        const u=30/80;
        assert.ok(Math.abs(heelward)<=.035*u*u*(3-2*u)+1e-9,`${id}: pressure outside the engaged pad`);
      }
      else assert.ok(heelward>0 && heelward<.35*m.settings.shoe,`${id}: brake between ball and ankle`);
      seek(m.finish);
      near(onBoard(j).x,foot.x); near(onBoard(j).z,foot.z);
    }
  }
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

let maxDrift=0;
function checkShove(m,id) {
  const sign=m.trick===4 ? 1 : -1;
  assert.ok(Math.abs(m.yaw*deg-sign*180)<10 && m.landing,`${id}: expected a rolling half-turn`);
  const contact=m.at(m.land), approach=m.at(m.land-1);
  const side=(m.trick===5 ? 1 : -1)*m.settings.hand;
  const offset=(contact.z-contact.riderZ)*side;
  assert.ok(offset>.015 && offset<.04 && Math.abs(m.yaw*deg-sign*180)<.5 &&
    Math.abs(approach.vz-approach.riderVz)<.08,`${id}: translate sideways and land parallel, offset ${offset}`);
  const foot=m.feet.find(foot=>foot.pop), rear=foot.side;
  assert.ok(foot.z*side>0,`${id}: wrong side of tail at setup`);
  assert.ok(m.at(Math.floor(m.strike-1))[rear]<.2*m.at(m.snap+m.overlap)[rear],`${id}: unload before turning`);
  const f={};
  for (let t=m.snap;t<=m.land;t++) {
    m.at(t,f);
    const drift=Math.abs(f.z-m.centerZ);
    maxDrift=Math.max(maxDrift,drift);
    assert.ok(drift<railWidth,`${id}: more than half a deck sideways at ${t} ms`);
    if (t<m.strike+12) assert.ok(f[rear]>0,`${id}: rear pressure gap at ${t} ms`);
    if (t+.25<m.strike) {
      assert.ok(!f.leftForceZ && !f.rightForceZ,`${id}: early shove on loaded wheels`);
      assert.ok(Math.abs(f.yaw)<.08,`${id}: wheel scrub before strike`);
    } else if (t<m.strike+24) {
      assert.ok(f.gap>0 || f.contact>=4 || !f.normalImpulse,`${id}: pushing across a loaded wheel`);
    }
  }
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
const proofJump=attempt(0);
for (const z of [-railWidth,railWidth]) {
  const gap=railLanding(proofJump,stockStiffness,z);
  console.log(`Hippie jump, rail ${z*1000} mm: minimum wheel gap ${(gap*1000).toFixed(3)} mm.`);
  assert.ok(gap>0,'same-rail landing must not bite');
}
for (let k=5;k<stockStiffness;k+=5) {
  assert.ok(railLanding(proofJump,k,railWidth)<=0 || railLanding(proofJump,k,-railWidth)<=0,
    `${k} N·m/rad already clears both rails`);
}
const soft=preset(0);
soft.stiffness=50;
const cushioned=simulate(0,soft);
assert.ok(cushioned.landing && cushioned.trucks.clearance>.001,'spread braking should keep the wheels clear');
// With immediate balance feedback the centered landing no longer
// bites. Load one edge of the same soft setup to exercise actual bite.
soft.stiffness=5;
soft.landing[0].z=-.055;
const bite=simulate(0,soft);
assert.ok(bite.trucks.bite>bite.land && bite.finish===bite.trucks.bite,'stop on actual landing bite');
assert.ok(bite.at(bite.finish-1).clearance>0 && bite.at(bite.finish).clearance<=0,'first wheel contact');
for (const sign of [-1,1]) {
  const lean=preset(1);
  lean.carve=sign*.03;
  const carve=simulate(1,lean);
  // Sample steering before the guide adds the boned ollie's own toe-side push.
  const loaded=carve.at(100), release=carve.at(carve.snap+carve.popWidth), meet=carve.at(carve.land);
  assert.ok(loaded.noseLean*sign<-.01 && loaded.tailLean*sign<-.01,'opposed steering from loaded axles');
  assert.ok(carve.at(280).yaw*sign<-.02 && release.vz*sign>.09,'steering must change the takeoff velocity');
  assert.ok((meet.z-release.z)*sign>.035 && meet.z*sign>.08,'rolling carve must carry into the ollie');
  lean.carve=sign*.006;
  const gentle=simulate(1,lean);
  assert.ok(gentle.landing && gentle.at(gentle.land).z*sign>.025,'roll away from a gentle carve');
  const flight=carve.at(carve.strike+80);
  near(flight.noseLoad+flight.tailLoad,0);
  assert.ok(Math.max(Math.abs(flight.noseLean),Math.abs(flight.tailLean))<.001,'free hangers return to neutral');
}

const windblown=preset(0);
windblown.crosswind=15;
const stepOff=simulate(0,windblown);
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
const escaped=simulate(2,unreachable);
assert.equal(escaped.catchTime,null,'cannot catch a board beyond reach');
assert.equal(escaped.landing,null);

// Count angular travel, not just coincident start/end poses: an ankle
// stuck at its stop for half the kick can still finish on time.
function checkExtension(m,id) {
  const pull=m.returns[0], brake=m.returns.findLast(p=>p.foot!==pull.foot);
  const feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const frame={};
  function together(i,start,end,phase) {
    let knee=0,ankle=0,pairedKnee=0,pairedAnkle=0,flex,bend;
    for (let t=start;t<=end;t++) {
      m.at(t,frame);
      const leg=m.poseAt(feet,frame,t).legs[i];
      if (t>start) {
        const dk=Math.max(0,flex-leg.flex), da=Math.max(0,bend-leg.bend);
        knee+=dk;
        ankle+=da;
        if (da>0) pairedKnee+=dk;
        if (dk>0) pairedAnkle+=da;
      }
      flex=leg.flex;
      bend=leg.bend;
    }
    assert.ok(knee>5/deg && ankle>2/deg && pairedKnee>.8*knee && pairedAnkle>.75*ankle,
      `${id}: ${m.feet[i].side} knee and ankle must extend together during ${phase}`);
  }
  for (let i=0;i<2;i++) together(i,m.snap-100,m.snap,'drive');
  together(m.lead,m.level-25,Math.round(m.catchTime+pull.width/2),'guide kick');
  together(pull.foot,Math.round(m.catchTime+pull.width),brake ? Math.round(m.strike+brake.start+brake.width/2) : m.land,'return');
}

function checkRearEdge(m,id) {
  const i=m.feet.findIndex(foot=>foot.pop), side=m.feet[i].side;
  const sign=i ? -1 : 1, edge=forefoot;
  const local=new Vector3(sign*edge.x,0,edge.z).multiplyScalar(m.settings.shoe);
  const across=new Vector3(), pressure=new Vector3(), rotation=new Quaternion();
  const feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const f={};
  function sample(t) {
    m.at(t,f);
    const leg=m.poseAt(feet,f,t).legs[i];
    rotation.set(f.qx,f.qy,f.qz,f.qw).invert();
    across.set(sign,0,0).applyQuaternion(feet[i].quaternion).applyQuaternion(rotation);
    return leg;
  }
  // The force sample is at the midpoint of a 0.5 ms physics step.
  for (let t=Math.ceil(m.catchTime-.25);t+.25<m.catchTime+m.returns[0].width;t++) {
    const {ankle}=sample(t), ball=feet[i].position;
    const roll=ankle.x-ball.x;
    assert.ok(m.end*roll>0 && f[side+'ForceX']*roll>0,
      `${id}: rear ankle should roll from the ball toward the pull at ${t} ms`);
    pressure.set(f[side+'PointX'],f.y+f[side+'PointY'],f[side+'PointZ']).sub(ball)
      .applyQuaternion(rotation.copy(feet[i].quaternion).invert());
    assert.ok(f[side]>0 && across.y<-.25 && pressure.distanceTo(local)<.006,
      `${id}: keep the loaded pull on the outside edge at ${t} ms`);
  }
  sample(m.land);
  assert.ok(Math.abs(across.y)<.15,`${id}: unbank the pop shoe before landing`);
}

// A rigid shoe can bear on its rim while the ball sits above the concave.
function soleGap(ball,q,i,length,subdivisions=1) {
  let gap=Math.abs(ball.z)<=halfWidth(ball.x) ? ball.y-.006-profile(ball.x,ball.z) : Infinity;
  const p=new Vector3();
  // A banked edge can touch the rail halfway between two outline
  // vertices. Check it by dense sampling, independently of the solver.
  let prev=rim[0];
  for (const point of rim) {
    for (let j=1;j<=subdivisions;j++) {
      const x=prev.x+(point.x-prev.x)*j/subdivisions;
      const z=prev.z+(point.z-prev.z)*j/subdivisions;
      p.set(i?-x:x,0,z).multiplyScalar(length).applyQuaternion(q).add(ball);
      if (Math.abs(p.z)<=halfWidth(p.x)) gap=Math.min(gap,p.y-.006-profile(p.x,p.z));
    }
    prev=point;
  }
  return gap;
}

// Check the visible pose, not just the angles reported by the solver.
const joints=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
function checkBody(m,t) {
  const f=m.at(t);
  const b=m.poseAt(joints,f,t,true);
  near(b.legs[0].hip.distanceTo(b.legs[1].hip),.14653774);
  const center=b.upper.clone().multiplyScalar(.678);
  for (const [i,l] of b.legs.entries()) {
    const thigh=l.hip.clone().sub(l.knee), shin=l.knee.clone().sub(l.ankle);
    near(thigh.length(),.37775669,1e-7);
    near(shin.length(),Math.hypot(.38654703,.01278183,.00004124));
    near(thigh.angleTo(shin),l.flex);
    shin.normalize().applyQuaternion(joints[i].quaternion.clone().invert());
    near(Math.atan2(shin.z,shin.y),l.bend);
    near(Math.asin(shin.x),l.bank);
    assert.ok(l.flex*deg>=4.999 && l.flex*deg<=150.001);
    assert.ok(l.bend*deg>=-50.001 && l.bend*deg<=38.001 && Math.abs(l.bank)*deg<=30.001);
    center.addScaledVector(l.hip,.05).addScaledVector(l.knee,.07325).addScaledVector(l.ankle,.02325)
      .addScaledVector(l.heel,.00725).addScaledVector(l.toe,.00725);
  }
  near(center.x+f.x,f.riderX); near(center.y,f.riderY); near(center.z+f.z,f.riderZ);
  if (t===0) {
    for (const {hip,knee} of b.legs) {
      assert.ok(hip.y>knee.y-.025 && knee.y<center.y && center.y<b.upper.y,
        'start near parallel or higher, carrying the upper mass above the knees');
    }
  }
  for (const axis of ['x','y','z']) {
    assert.ok(Number.isFinite(b.legL[axis]+b.upperL[axis]));
    near(b.legP[axis]+b.upperP[axis],40*f['riderV'+axis]);
  }
  return b;
}

function checkArms(m) {
  const wristHeights=t=>{
    const p=m.poseAt(joints,m.at(t),t).articulation;
    return p.arms.map(a=>a.upper.y*p.humerus+a.fore.y*p.forearm);
  };
  const down=wristHeights(0), raised=wristHeights(m.snap+130);
  assert.ok(down.every((y,i)=>y<-.2 && raised[i]>y+.03),`${tricks[m.trick]}: open both arms from below the shoulders`);
  const spinning=m.trick>=2;
  if (m.trick) {
    const previous=[new Vector3(),new Vector3()], reach=new Vector3();
    const takeoff=[0,0], flight=[0,0], off=m.snap+m.popWidth;
    for (let t=0;t<=(spinning ? m.land : off);t++) {
      const {articulation:p}=m.poseAt(joints,m.at(t),t);
      for (const [i,arm] of p.arms.entries()) {
        reach.copy(arm.upper).multiplyScalar(p.humerus).addScaledVector(arm.fore,p.forearm);
        // Check the fitted arms, not the pre-solve plan. Both hands
        // can be at shoulder height yet reach across the same knee.
        if (m.trick===3 && t>=m.release && t<=m.catchTime) {
          assert.ok((i ? -1 : 1)*reach.x>.4*(p.humerus+p.forearm),
            `Heelflip: ${m.feet[i].side} arm lost its lateral reach at ${t} ms`);
        }
        if (t) {
          const arc=reach.angleTo(previous[i]);
          const turn=t<=off ? takeoff : flight;
          turn[i]+=arc;
          if (spinning) assert.ok(arc*1000<16,`${tricks[m.trick]}: hand whips around shoulder at ${t} ms`);
        }
        previous[i].copy(reach);
      }
    }
    assert.ok(takeoff.every(angle=>angle<.8*Math.PI),`${tricks[m.trick]}: windmill on takeoff`);
    if (spinning) assert.ok(flight.every(angle=>angle<.75*Math.PI),`${tricks[m.trick]}: windmill through rotation and catch`);
  }
  if (m.trick===1) {
    const off=m.snap+m.popWidth, start=m.at(0);
    const mid=(m.feet[0].x+m.feet[1].x)/2;
    assert.ok(start.riderX-start.x>mid,'ollie COM ahead of mid-stance');
    const lift=m.snap+m.overlap, f=m.at(lift);
    const up=new Vector3(0,1,0).applyQuaternion(m.poseAt(joints,f,lift).articulation.chest);
    assert.ok(f.riderX-f.x>mid+.03 && up.x>-.15,'stack over the forward COM at lift');
    // The guide generates a backward pitch impulse. The rear contact
    // must cancel it before the next stroke, even with free arms.
    assert.ok(m.at(m.driveTime).riderLz>0 && m.at(m.snap).riderLz>0);
    for (let t=lift+1;t<=off;t++) {
      const f=m.at(t);
      assert.equal(f.left,0);
      assert.ok(f.riderLz<=m.at(t-1).riderLz+1e-8,'rear pop must arrest pitch');
    }
    near(m.at(off).riderLz,0,.001);
    // Compare the fitted links over the 10 ms inverse dynamics stencil.
    // Unlike the external impulse, pose derivatives carry sampling error.
    let drift=0;
    for (let t=off-5;t<=off+5;t++) {
      const f=m.at(t), pose=m.poseAt(joints,f,t,true);
      const error=pose.legL.z+pose.upperL.z-f.riderLz;
      assert.ok(Math.abs(error)<3,`ollie: pitch mismatch at ${t}`);
      drift+=error;
    }
    near(drift/11,0,.1);
  }
  const hand=m.settings.hand;
  function seek(t) {
    const body=m.poseAt(joints,m.at(t),t,true);
    const pose=m.poseAt.armPlan(t);
    for (const v of Object.values(pose)) near(v.length(),1);
    near(pose.across.dot(pose.up),0);
    if (t===0 || t===m.finish) {
      const [left,right]=body.legs;
      const hips=new Vector3().subVectors(left.hip,right.hip).setY(0).normalize();
      const opening=hips.angleTo(pose.across)*deg;
      assert.ok(opening>(t===0 ? 24 : 8) && opening<(t===0 ? 46 : 32) && pose.across.z*m.direction<hips.z*m.direction,
        `${tricks[m.trick]}: shoulders should open toward travel, not the pop end`);
    }
    assert.ok(pose.up.y>Math.cos(50/deg) && pose.across.x*hand>0,
      `excessive torso tilt or reversed shoulders at ${t} ms`);
    return pose;
  }
  const start=seek(0), crouch=start.up.y;
  const stagger=start.left.y-start.right.y;
  assert.ok(crouch>Math.cos(35/deg) && crouch<Math.cos(10/deg),'moderate forward hinge in the crouch');
  assert.ok(seek(m.snap+m.overlap).up.y>crouch,'chest rises as the knees extend');
  if (!m.trick) {
    // The two-foot jump has a level hip line. Reversing the leading push
    // reverses the bank and relative rise from an asymmetric setup.
    const drive=seek(120);
    assert.ok(drive.across.y*hand*m.direction>0 && (drive.left.y-drive.right.y-stagger)*hand*m.direction>0,
      'shoulders and arms must take up the staggered drive impulse');
  }
  const middle=Math.round((m.release+m.land)/2);
  const open=seek(middle);
  assert.ok(open.left.dot(open.right)<-.8,'spread the arms in flight');
  const before=open.right.clone();
  seek(m.land);
  const folded=seek(m.landing.rolling);
  assert.ok(folded.left.dot(folded.across)>.8 && folded.right.dot(folded.across)<-.8 &&
    Math.min(folded.left.y,folded.right.y)>-.25,'balance the landing fold with both elbows out at chest height');
  const setup=seek(0);
  assert.ok(setup.left.y<-.6 && setup.right.y<-.6,'start with low arms');
  if (m.trick<4) {
    const side=-m.direction*hand;
    const rear=side===1 ? setup.left : setup.right;
    assert.ok(side*rear.dot(setup.across)>.25,'trailing arm opens outside the stance without a yaw wind-up');
  }
  const riding=seek(m.finish);
  assert.ok(riding.up.y>Math.cos(10/deg) && riding.left.y<-.95 && riding.right.y<-.95,
    'stand upright with relaxed arms after the catch');
  near(seek(middle).right.distanceTo(before),0);
}

// Change only the forefoot stagger and then only the toe angle. Neither
// the board heading nor a memorized pose can pass both.
function setupHeading(z,angle) {
  const s=preset(1);
  Object.assign(s.feet[0],{z,angle});
  const m=simulate(1,s);
  const [left,right]=m.poseAt(joints,m.at(0),0).legs;
  return Math.atan2(right.hip.z-left.hip.z,left.hip.x-right.hip.x);
}
const neutralHeading=setupHeading(0,5);
assert.ok(setupHeading(.05,5)<neutralHeading-.02 && setupHeading(0,25)>neutralHeading+.1,
  'pelvis should follow the stance line and the toe bisector');

function checkFreeSwing(m,id) {
  // Move the rider, not the deck. The entire unsupported chain should
  // translate rigidly, including the sole, even when the board is inverted.
  let off=m.release;
  for (const p of m.pulses) if (p.strike) off=Math.max(off,m.strike+p.start+p.width);
  const mid=Math.round((off+(m.drag ? m.level : m.catchTime??m.land))/2);
  const f=m.at(mid);
  assert.ok(!f.left && !f.right,`${id}: expected an unloaded swing`);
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

function checkOllieSwing(m,pop,id) {
  const f={};
  // A single dropped rim sample can change sole velocity sharply even
  // when both reported hinge rates pass. Measure in deck coordinates.
  const old=[new Vector3(),new Vector3()], velocity=[new Vector3(),new Vector3()];
  const q=new Quaternion(), relative=new Quaternion(), p=new Vector3(), step=new Vector3();
  const start=Math.floor(m.catchTime)-20, end=m.catchTime+m.returns[0].width+10;
  // Include the whole return, not just the last 40 ms before wheel
  // contact: a fast replant can finish before that window even begins.
  const brake=m.returns.findLast(p=>p.foot!==pop);
  const braking=m.strike+brake.start;
  for (let t=m.release;t<=m.land;t++) {
    m.at(t,f);
    m.poseAt(joints,f,t);
    q.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (let i=0;i<2;i++) {
      p.copy(joints[i].position);
      p.y-=f.y;
      p.applyQuaternion(q);
      const pulling=t>=start && t<=end;
      const gap=soleGap(p,relative.multiplyQuaternions(q,joints[i].quaternion),i,m.settings.shoe,8);
      assert.ok(gap>=0 && (!pulling || i===pop || gap<.004),`${id}: ${gap} m rim clearance at ${t} ms`);
      step.subVectors(p,old[i]);
      const returning=i!==pop && t>=m.catchTime;
      const speedLimit=returning ? (t>=braking ? 1.5 : 3.25) : 4.5;
      if (t>m.release) assert.ok(step.length()*1000<speedLimit,
        `${id}: ${m.feet[i].side} shoe raced across the grip at ${t} ms (${step.length()*1000} m/s)`);
      if (t>=m.release+2) assert.ok(step.distanceTo(velocity[i])<(pulling ? .0005 : .001),
        `${id}: ${m.feet[i].side} sole velocity jumped at ${t} ms`);
      velocity[i].copy(step);
      old[i].copy(p);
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
    assert.ok(f.left>0 && f.right>0,`${id}: lost a loaded contact before transfer at ${t}`);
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
    if (m.trick===2 && t===410) assert.ok(delta.length()<.2,'kickflip: fictitious recovery during the flick');
    sum.add(delta);
    squared+=delta.lengthSq();
    peak=Math.max(peak,delta.length());
    count++;
  }
  const rms=Math.sqrt(squared/count), bias=sum.length()/count;
  console.log(`${id}: flight momentum error ${rms.toFixed(3)} RMS, ${bias.toFixed(3)} net, ${peak.toFixed(3)} peak kg·m²/s`);
  // Bound accumulated error (kg·m²) as well as brief local spikes.
  // A high instantaneous residual must not persist through the jump.
  assert.ok(rms<.50 && sum.length()*.001<.12 && peak<7,`${id}: uncompensated body rotation`);
}
const margins=tricks.map(()=>Infinity);
function checkObstacle(m,id) {
    const {trick,settings:p,obstacle:o}=m;
    near(o.height,trick<=1 ? .8128 : .6096);
    assert.ok(o.clearance>=.010 && o.clearance<=.030 && o.time>m.release && o.time<m.land,
      `${id}: expected a controlled pass with 10–30 mm to spare, got ${o.clearance*1000} mm`);
    margins[trick]=Math.min(margins[trick],o.clearance);
    assert.ok(m.landing && m.trucks.clearance>.001 && m.finish>m.landing.rolling+m.landing.rise,`${id}: failed roll-away`);
    if (trick===2 || trick===3) near(m.roll*deg,(trick===2?-360:360)*p.hand,8);
    if (trick>=4) near(m.yaw*deg,trick===4?180:-180,8);
    checkFreeSwing(m,id);
    for (let t=0;t<m.finish;t+=16) checkBody(m,t);
    for (const t of [m.pulses.find(p=>p.vertical)?.peak??Math.round(m.strike+12),600,o.time,m.land,m.finish]) checkBody(m,t);
    if (trick===1) {
      const t=Math.round(m.catchTime+m.returns[0].width/2), f=m.at(t);
      const i=m.feet.findIndex(foot=>!foot.pop);
      checkOllieSwing(m,1-i,id);
      // A smooth flexion trace can hide fast changes of the bend plane.
      // Measure the actual hinge from the three joint centers, not yaw
      // in the rotating shoe frame, over a sliding 16 ms display frame.
      const history=Array.from({length:16},()=>[new Vector3(),new Vector3()]);
      const sweep=[0,0];
      const axis=new Vector3(), thigh=new Vector3(), shin=new Vector3();
      for (let ms=m.snap;ms<m.land;ms++) {
        const legs=m.poseAt(joints,m.at(ms),ms).legs;
        for (let j=0;j<2;j++) {
          const {hip,knee,ankle}=legs[j], prev=history[ms%16][j];
          axis.crossVectors(thigh.subVectors(hip,knee),shin.subVectors(knee,ankle)).normalize();
          if (ms>=m.snap+16) {
            const change=axis.angleTo(prev)*deg;
            const airborne=ms>=m.release+16;
            assert.ok(change<(airborne ? 8.5 : 15),`${id}: knee plane whips at ${ms} ms`);
            // Small reversals can accumulate even at a safe peak speed.
            // Sum disjoint display frames so backtracking cannot cancel.
            if (airborne && (ms-m.release)%16===0) sweep[j]+=change;
          }
          prev.copy(axis);
        }
      }
      for (const [j,turn] of sweep.entries())
        assert.ok(turn<120,`${id}: knee ${j} swept ${turn.toFixed(1)}° in flight`);
      const body=checkBody(m,t), lead=body.legs[i], trail=body.legs[1-i];
      const opening=Math.atan2((trail.hip.z-lead.hip.z)*p.hand,(lead.hip.x-trail.hip.x)*-m.end);
      assert.ok(opening>15/deg && opening<40/deg,`${id}: open hips toward the extended shoe`);
      assert.ok(trail.knee.y>trail.hip.y+.04 && (trail.knee.x-trail.ankle.x)*m.end>.07 &&
        (lead.knee.x-body.center.x)*-m.end>.2,`${id}: fold the rear knee up and keep the guide knee forward`);
      // The kick tips down under the extending leg. Do not force the
      // ball and heel flat at the expense of ankle alignment.
      const inverse=new Quaternion(f.qx,f.qy,f.qz,f.qw).invert();
      const front=joints[i].position.clone();
      front.y-=f.y;
      front.applyQuaternion(inverse);
      const orientation=inverse.multiply(joints[i].quaternion);
      assert.ok(Math.hypot(lead.bend,lead.bank)<15/deg &&
        (lead.ankle.x-joints[i].position.x)*m.end>0,`${id}: straight ankle over the trailing side of the ball`);
      const gapAtKick=soleGap(front,orientation,i,p.shoe,8);
      assert.ok(m.level<m.catchTime && f.pitch*m.end>20/deg && front.x*-m.end>.33 &&
        lead.flex<45/deg && joints[1-i].position.y-joints[i].position.y>.18,
        `${id}: extend the guide leg and tuck the pop foot`);
      assert.ok(gapAtKick>=0 && gapAtKick<.004,
        `${id}: guide sole stays against the grip`);
      const level=m.at(m.level), landing=m.at(m.land);
      assert.ok((level.z-level.riderZ)*p.hand>.015 && (f.z-f.riderZ)*p.hand>.02 &&
        Math.abs(landing.z-landing.riderZ)<.002,`${id}: toe-side tuck must return under the rider`);
      for (let t=m.release;t<=m.land;t++) {
        assert.ok(Math.abs(m.at(t).yaw)*deg<1,`${id}: translate without turning at ${t}`);
      }
      const offset=frame=>(frame.x-frame.riderX)*-m.end;
      assert.ok(offset(f)>.18 && offset(f)>offset(m.at(m.release))+.06 &&
        Math.abs(offset(m.at(m.land)))<.04,`${id}: send the board out and draw it back under the rider`);
      // Measure truck crossings at the rotated axle centers.
      const axle=new Vector3(), rotation=new Quaternion();
      for (const sign of [1,-1]) {
        let pitch;
        for (let ms=Math.ceil(m.release);ms<m.land;ms++) {
          const q=m.at(ms);
          rotation.set(q.qx,q.qy,q.qz,q.qw);
          axle.set(axleX*sign*m.direction,-.055,0).applyQuaternion(rotation);
          if ((q.x+axle.x-o.x)*m.direction>=0) {
            pitch=q.pitch*m.direction;
            break;
          }
        }
        assert.ok(pitch*sign>0,`${id}: raise the crossing truck, pitch ${pitch*deg}°`);
      }
      checkRearEdge(m,id);
      // A second push through a hovering guide was invisible to the
      // minimum rim-height test. Check every loaded frame in sole space.
      for (let ms=m.release;ms<m.land;ms++) {
        const frame=m.at(ms);
        if (!frame.left && !frame.right) continue;
        const body=m.poseAt(joints,frame,ms);
        for (const [j,{side}] of m.feet.entries()) if (frame[side]) {
          const foot=joints[j];
          const point=new Vector3(frame[side+'PointX'],frame.y+frame[side+'PointY'],frame[side+'PointZ'])
            .sub(foot.position).applyQuaternion(foot.quaternion.clone().invert());
          assert.ok(Math.abs(point.y)<.004 && rim.some(v=>Math.hypot(point.x-(j?-1:1)*v.x*p.shoe,point.z-v.z*p.shoe)<.006),
            `${id}: ${side} loaded outside the sole at ${ms} ms`);
          const ankle=body.legs[j].ankle;
          assert.ok(ankle.distanceTo(body.articulation.links[j].rig.ankle)<.001,`${id}: broken ankle closure at ${ms} ms`);
        }
      }
      const rear=m.feet[1-i].side;
      assert.ok(f[rear]>0 && f[rear+'ForceX']*m.end>0 && m.at(m.catchTime+m.returns[0].width).lz*m.end<0,
        `${id}: pop foot must pull the board back to level`);
      assert.ok(Math.abs(m.at(m.land-3).pitch)<1/deg,id);
      assert.ok([m.landing.noseTouch,m.landing.tailTouch].every(time=>time>=m.land && time<=m.land+1),
        `${id}: bring the high kick back to both trucks`);
    }
    if (!trick) {
      assert.ok(o.rod && m.height<.1);
      const launch=checkBody(m,m.release+120);
      const early=launch.legL.clone(), upper=launch.upperL.clone();
      // The closest pass can be the leading toe while the trailing shoe
      // is still rising. Both feet must be up as they straddle the bar.
      const mid=Math.round((m.release+m.land)/2);
      const b=checkBody(m,mid);
      const x=m.at(mid).x;
      assert.ok(joints.every(j=>j.position.y>o.height) &&
        (x+joints[0].position.x-o.x)*(x+joints[1].position.x-o.x)<0,'both shoes tuck over the rod');
      const exchange=b.legL.clone().sub(early);
      assert.ok(exchange.length()>.1,'legs carry changing momentum in free flight');
      near(b.upperL.clone().sub(upper).add(exchange).length(),0,.15);
    }
}
const low=preset(1);
low.popScale=0;
assert.ok(!(simulate(1,low).obstacle.clearance>0),'removing pop must not lift the deck over the stack');

let worstOffset=0, minSupport=Infinity, tightest=Infinity;
let worst=0;
const failures=[];
for (const [trick,id] of tricks.entries()) {
  const m=execute(trick);
  checkReactions(m,id);
  if (trick) checkThrust(m,id);
  checkMomentum(m,id);
  checkObstacle(m,id);
  const f=m.at(m.land);
  const roll=[0,0,-360,360,0,0][trick];
  const yaw=[0,0,0,0,180,-180][trick];
  const error=Math.hypot(m.pitch*deg,m.roll*deg-roll,m.yaw*deg-yaw);
  const up=1-2*(f.qx*f.qx+f.qz*f.qz);
  if (!(error<=15 && m.wheels && !m.inFlight && up>=Math.cos(15/deg) && Math.abs(f.gap)<.008)) {
    failures.push(`${id}: ${error.toFixed(2)}° error, probe ${f.contact}, gap ${f.gap.toFixed(4)} m`);
  }
  worst=Math.max(worst,error);
  assert.ok(f.x>0,id);
  assert.equal(m.end,trick ? -1 : 0,id);
  assert.ok(m.feet[0].x>0,`${id}: left shoe on wrong end`);
  const loaded=Math.abs(m.at(m.snap-1).vx);
  assert.ok(loaded>2.5 && loaded<3.7,`${id}: ${loaded} m/s just before unloading`);
  assert.ok(trick ? m.height>.19 && m.strike>=m.snap && m.airborne : m.height<.095,id);
  const lead=m.feet.find(foot=>trick ? !foot.pop : foot.x*m.direction>0);
  const rear=m.feet.find(foot=>foot!==lead);
  const early=m.at(75), shoulder=m.at(m.snap-1);
  assert.ok(early[lead.side]>1.15*early[rear.side] && shoulder[lead.side]<shoulder[rear.side],
    `${id}: guide leads the drive before the rear takes over`);
  assert.ok(lead.time<m.driveTime && m.driveTime<rear.time,`${id}: stagger the force peaks`);
  for (const foot of m.feet) {
    near(m.at(foot.time)[foot.side],foot.peak);
    assert.ok(Math.abs(foot.z)<halfWidth(foot.x),`${id}: off-deck contact`);
  }
  const landing=m.landing;
  const offset=Math.hypot(f.riderX-f.x,f.riderZ-f.z);
  worstOffset=Math.max(worstOffset,offset);
  assert.ok(landing && m.land<landing.rolling && landing.rolling<m.finish && m.balanceLost===undefined,
    `${id}: missing roll-away at ${m.land}, offset ${offset}, margin ${supportMargin(f)}, lost ${m.balanceLost}`);
  assert.equal(m.trucks.bite,null,`${id}: wheel bite`);
  assert.ok(m.trucks.time>=m.land && m.trucks.time<=m.finish && m.trucks.clearance>=.001,`${id}: unsafe landing clearance`);
  near(m.at(m.trucks.time).clearance,m.trucks.clearance);
  tightest=Math.min(tightest,m.trucks.clearance);
  checkMotion(m,id);
  checkArms(m);
  const exit=m.at(m.finish);
  assert.ok((exit.x-f.x)*m.direction>1 && exit.vx*m.direction>0,`${id}: no forward roll-away (${exit.x-f.x} m, ${exit.vx} m/s)`);
  assert.ok(exit.contact<4 && Math.abs(exit.gap)<.004 && 1-2*(exit.qx**2+exit.qz**2)>.98,`${id}: unstable roll-away (${exit.gap} m gap)`);
  near(exit.left+exit.right,weight);
  const bottom=m.at(landing.rolling), quarter=Math.round(landing.rise/4);
  const extend=m.at(landing.rolling+quarter), slow=m.at(landing.rolling+3*quarter);
  assert.ok(extend.left+extend.right>weight && slow.left+slow.right<weight &&
    extend.riderVy>0 && slow.riderVy>0,`${id}: push up, then ease off before standing`);
  assert.ok(exit.riderY>bottom.riderY && Math.abs(exit.riderY-exit.y-.932)<.01,`${id}: rise out of compression`);
  const upright=checkBody(m,m.finish);
  for (const leg of upright.legs) assert.ok(leg.flex>10/deg && leg.flex<35/deg,`${id}: roll away on soft knees`);
  const vertical=new Vector3();
  for (let t=landing.rolling+landing.rise;t<=m.finish;t++) {
    const state=m.at(t), {articulation}=m.poseAt(joints,state,t);
    vertical.set(0,1,0).applyQuaternion(articulation.chest);
    assert.ok(vertical.y>Math.cos(7/deg),`${id}: tipping after standing at ${t}`);
    assert.ok(Math.hypot(state.riderLx,state.riderLz)<.2,`${id}: still pitching or rolling at ${t}`);
  }
  if (trick) {
    const side='right', other='left';
    const strike=m.pulses.find(p=>p.strike && m.feet[p.foot].side===other);
    const pop=m.at(m.snap+m.overlap), guide=m.at(strike.peak??Math.round(m.strike+12));
    assert.ok(pop[side]>0 && pop[other]===0 && guide[other]>0,id);
    if (trick>=4) checkShove(m,id);
    else near(guide[side],0);
    near(pop[`${side}ForceZ`],0);
    const drive=m.at(m.driveTime), start=m.at(m.snap-1);
    // Sample the fitted crest, not the reference seed. The fifth-order
    // unloading curve is still flat to measurement precision at 0.25 ms.
    const snapPeak=pop[side];
    // A forward COM deliberately shifts load to the guide. Both soles
    // must stay loaded through the crest, before the rear takes over.
    if (trick===1) {
      assert.ok(drive.left>drive.right && drive.right>.2*(drive.left+drive.right) && start.right>weight,
        `${id}: forward-biased two-foot drive until transfer`);
    } else assert.ok(drive.left>.95*weight && drive.right>.95*weight && start[side]>weight,`${id}: shared drive until transfer`);
    for (let t=m.snap;t<m.snap+m.overlap;t++) {
      const f=m.at(t), prev=m.at(t-1);
      assert.ok(f[side]>=prev[side] && f[other]>0 && f[other]<prev[other],`${id}: handoff at ${t}`);
      // Shorter kick leverage can make the snap higher than the drive.
      // The combined load must stay inside their crossfade envelope.
      assert.ok(f.left+f.right<=Math.max(start.left+start.right,snapPeak)+.1,`${id}: double-counted jump and snap`);
    }
    // Only fixed-force strokes have a constant side/down ratio. Driven
    // toes are checked against the moving surface in checkKick/checkShove.
    if (!strike.motion) near(guide[`${other}ForceZ`]/guide[other],strike.force[2]/-strike.force[1]);
  }
  const absorb=landing.rolling-m.land;
  assert.ok(absorb*(-f.riderVy)/2000<=f.riderY-f.y-.54 && bottom.riderY-bottom.y>.535,
    `${id}: absorb the drop without bottoming out in a deep tuck`);
  for (const i of [0,1]) {
    const spent=t=>m.joints.energy(t,i);
    near(spent(0),0);
    assert.ok(spent(m.land)>0 && spent(landing.rolling)>spent(m.land) && spent(m.finish)>spent(landing.rolling),
      `${id}: jumping, absorbing the impact and standing up each cost energy`);
    if (!trick) assert.ok(spent(m.land)>spent(m.release),`${id}: tucking without board contact costs energy`);
  }
  // Braking starts half a millisecond after the saved impact frame.
  // Inspect the combined load: balance may shift it between the feet.
  const crest=m.land+Math.round(absorb/2);
  const peakFrame=m.at(crest), quarterLoad=m.at(m.land+Math.round(absorb/4));
  // The board must push inward on the two legs, not only offer a
  // vertical reaction. Include the hippie jump and steady roll-away.
  for (const t of [crest,landing.rolling,m.finish]) {
    const s=m.at(t);
    assert.ok(s.leftForceX>0 && s.rightForceX<0,
      `${id}: no opposing traction at ${t} ms`);
  }
  near((quarterLoad.left+quarterLoad.right-weight)/(peakFrame.left+peakFrame.right-weight),Math.SQRT1_2,.02);
  let previousLoad=weight;
  const clear=m.at(m.land-10);
  for (const side of ['left','right']) {
    near(Math.hypot(clear[side],clear[`${side}ForceX`],clear[`${side}ForceZ`]),0);
    const impactFrame=m.at(m.land+80);
    assert.ok(Math.hypot(impactFrame[`${side}ForceX`],impactFrame[`${side}ForceZ`])<=.8*impactFrame[side]+1e-6,`${id}: shoe friction`);
  }
  for (const [i,foot] of landing.feet.entries()) {
    const sign=(i?-1:1)*(trick>=4?-1:1);
    assert.equal(Math.sign(foot.x),sign,`${id}: foot must stay on rider's side after yaw`);
    assert.ok(Math.abs(foot.z)<halfWidth(foot.x) && Math.abs(Math.abs(foot.x)-mount)<=outerBolt-mount,`${id}: not over bolts`);
    assert.ok(m.at(foot.time)[foot.side]>exit[foot.side],`${id}: no impact load`);
    near(m.at(foot.time)[foot.side],foot.peak);
  }
  let impulse=0,impact=0,peakPush=0,peakTorque=0;
  const joint={};
  const sample={};
  for (let t=0;t<=m.finish;t++) {
    m.at(t,sample);
    assert.ok(Object.values(sample).every(Number.isFinite),`${id}: nonfinite at ${t}`);
    if (t<m.snap) {
      assert.ok(sample.left+sample.right>=weight,`${id}: no squat before drive`);
      if (t>=m.driveTime) assert.ok(sample.left+sample.right>.93*m.drivePeak,
        `${id}: do not unload into a trough before the pop`);
    }
    assert.ok(sample.clearance>0 && sample.noseLoad>=0 && sample.tailLoad>=0,`${id}: wheel contact at ${t}`);
    if (t>=m.land) {
      assert.ok(sample.clearance>=m.trucks.clearance,`${id}: unreported tighter clearance at ${t}`);
      for (const side of ['left','right']) {
        assert.ok(Math.hypot(sample[side+'ForceX'],sample[side+'ForceZ'])<=.8*sample[side]+1e-6,
          `${id}: landing grip exceeds friction at ${t}`);
      }
      const margin=supportMargin(sample);
      minSupport=Math.min(minSupport,margin);
      assert.ok(margin>=0,`${id}: unsupported at ${t} ms`);
    }
    if (t>=m.snap && t<m.snap+m.popWidth && (!trick || t<=m.strike)) {
      for (const side of ['left','right']) {
        assert.ok(Math.abs(sample[`${side}ForceX`])<=.8*sample[side]+1e-6,`${id}: takeoff traction at ${t} ms`);
      }
    }
    for (let i=0;i<2;i++) {
      m.joints.read(t,i,joint);
      assert.ok(Number.isFinite(joint.plantarEffort) && Number.isFinite(joint.inversionEffort) && Number.isFinite(joint.twistEffort),
        `${id}: nonfinite ankle effort at ${t} ms`);
      const spent=m.joints.energy(t,i);
      assert.ok(Number.isFinite(spent) && (!t || spent>=m.joints.energy(t-1,i)),`${id}: metabolic cost at ${t} ms`);
      peakTorque=Math.max(peakTorque,joint.ankleTorque);
    }
    if (t<m.snap+m.popWidth) {
      assert.ok(sample.left<=m.feet[0].peak && sample.right<=m.feet[1].peak,`${id}: missed a takeoff peak`);
      peakPush=Math.max(peakPush,sample.left+sample.right);
      impulse+=(sample.left+sample.right-weight)*.001;
    }
    else if (trick>=4 && t<m.strike+24) impulse+=(sample.left+sample.right)*.001;
    if (t>m.land && t<=landing.rolling) {
      const load=sample.left+sample.right;
      assert.ok(t<=crest ? load>previousLoad : load<previousLoad,`${id}: landing must have one rounded peak at ${crest} ms, failed at ${t}`);
      previousLoad=load;
      impact+=(load-weight)*.001;
    }
    near(Math.hypot(sample.qx,sample.qy,sample.qz,sample.qw),1);
  }
  // Frames sample t+.25 ms. Account for the endpoint bias in the integral.
  // Keep residual toe pressure. Subtract the rebound on the same time
  // grid: the strike is detected after loading its frame, not before.
  const endDrive=trick>=4 ? m.strike+24 : m.snap+m.popWidth;
  for (const p of m.pulses) {
    if (!p.strike || p.start>0) continue;
    if (p.vertical) {
      for (let t=Math.ceil(p.onset-.25);t<endDrive && t+.25<p.onset+p.width;t++) impulse-=.001*m.at(t).left;
      continue;
    }
    for (let t=Math.floor(m.strike)+1;t<endDrive && t<m.strike+p.width;t++) {
      const u=(t+.25-m.strike)/p.width;
      impulse+=.001*p.force[1]*(p.scoop ? 40/Math.PI*u**3*(1-u) : Math.sin(Math.PI*u));
    }
  }
  near(impulse-.00025*weight,m.jumpImpulse,.01);
  assert.ok(peakPush<=1.04*m.drivePeak,`${id}: the snap should not create a second spike`);
  // Performance budgets for these obstacles, not physiological limits.
  assert.ok(peakPush<=2.65*weight && peakTorque<=115,
    `${id}: excessive effort (${peakPush} N takeoff, ${peakTorque} N·m ankle)`);
  assert.ok(f.riderVy<0 && f.riderY>m.at(0).riderY,`${id}: rider should be descending into contact`);
  near(impact,-40*f.riderVy,.05);
  near(exit.riderVy,0,.01);
  const next=m.at(m.land+1);
  near(next.riderX,f.riderX+.001*f.riderVx,.00002);
  near(next.riderY,f.riderY+.001*f.riderVy,.00002);
  near(next.riderZ,f.riderZ+.001*f.riderVz,.00002);
}
assert.deepEqual(failures,[]);
console.log(`${tricks.length} constrained obstacle roll-aways. Worst rotation error: ${worst.toFixed(2)}°. Minimum gaps in mm (${tricks.join(', ')}): ${margins.map(gap=>Math.floor(gap*1000)).join(', ')}.`);
console.log(`Stock ${stockStiffness} N·m/rad per truck; minimum landing clearance ${(tightest*1000).toFixed(2)} mm. Both carve directions and soft-bushing bite passed.`);
console.log(`Maximum rider offset at touchdown: ${(1000*worstOffset).toFixed(1)} mm. Minimum support margin through roll-away: ${(1000*minSupport).toFixed(1)} mm.`);

// At 1/4 speed, successive 60 Hz frames are roughly 4 ms apart.
const ride=simulate(5);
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
for (const t of [ride.snap,ride.snap+20,Math.round(ride.strike+12),ride.land-1,ride.land]) {
  assert.deepEqual(shown(t),ride.at(t),'display filtering must not cross contact boundaries');
}
assert.deepEqual(shown(ride.land+100),initialGrip,'grip depends on seek order');
console.log(`BS shove-it: largest displayed grip change ${maxStep.toFixed(2)}° per 4 ms.`);
// Perturb the free motor or its clock, never the catch fit.
{
  const m=simulate(2), flick=m.pulses.find(p=>p.vertical);
  const {onset,width,peak}=flick, nominal=m.at(peak);
  const start=Math.ceil(onset-.25), stop=Math.ceil(onset+width-.25);
  assert.ok(m.at(start-1).left===0 && m.at(stop).left===0 && m.at(Math.floor(m.strike)).left>0,
    'the rising pocket can load the toe before the tail hits');
  for (let t=start;t<stop;t++) assert.ok(m.at(t).left<=nominal.left,'report measured peak pressure');
  const replay=change=>solve({...m,pulses:m.pulses.map(p=>p===flick ? {...p,...change} : p)});
  const early=replay({onset:onset-14});
  assert.ok(early.at(start-5).left>0 && early.strike>m.strike,'loading the rising nose delays actual impact');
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
  // A zero-distance preference is not Auto. Refit from the same rider
  // with no follow-through lead goal, then let the toe pass the knee.
  const s=preset(2);
  const control=attempt(2,s);
  const width=control.pulses.find(p=>p.vertical).width;
  s.conditions.loaded={mode:'preferred',target:0};
  const neutral=attempt(2,s);
  assert.ok(neutral.landing && Math.abs(neutral.loadedLead)<Math.abs(control.loadedLead));
  s.conditions.loaded.target=.03;
  const mild=attempt(2,s);
  const stroke=mild.pulses.find(p=>p.vertical);
  assert.ok(mild.landing && mild.loadedLead>neutral.loadedLead && mild.loadedLead>0 && mild.flick.lead<0);
  assert.notEqual(stroke.width,width,'contact timing responds to the loaded technique');
  checkKick(mild,'Loaded lead');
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
    assert.ok(m.landing && m.catchTime<m.landing.feet[0].plant && !m.joints.first);
    checkLaminate(m,'Free reach',pulse.onset+pulse.width,m.landing.feet[0].plant);
    checkMotionQuality(m,'Free reach');
    return m;
  }
  // With no requested lead the guide still has to clear the rail, and
  // the rear shoe must settle without a velocity jump after the catch.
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
  checkCatch(m,'Sliding grip');
  checkObstacle(m,'Sliding grip');
  checkMomentum(m,'Sliding grip');
  checkMotionQuality(m,'Sliding grip');
  checkLaminate(m,'Sliding grip',p.transfer,m.landing.feet[0].plant);
  assert.ok(b.onset<m.strike && b.off>m.strike && b.firstX<outerBolt && b.lastX>outerBolt);
  assert.ok(b.loaded<=b.off-b.onset && b.off<p.transfer+(p.motor.length-11)/14);
  const inverse=new Quaternion(), point=new Vector3();
  let early=false,saturated=false;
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
    early||=t<m.strike && point.x<outerBolt && f.leftForceX>0;
    m.poseAt(joints,f,t);
    point.set(f.leftPointX,f.y+f.leftPointY,f.leftPointZ).sub(joints[0].position)
      .applyQuaternion(inverse.copy(joints[0].quaternion).invert());
    assert.ok(Math.abs(point.y)<.002 && rim.some(r=>Math.hypot(point.x-r.x*s.shoe,point.z-r.z*s.shoe)<.012),
      `pressure off the sliding rim at ${t} ms`);
  }
  assert.ok(early && saturated,'the rising deck must develop traction before the pocket');
  const height=t=>{
    const f=m.at(t);
    return f.y+point.set(-.39,profile(-.39,0),0).applyQuaternion(inverse.set(f.qx,f.qy,f.qz,f.qw)).y;
  };
  // Endpoints on the 2 kHz grid can be half a sample from a saved pose.
  near(b.rise,height(b.off)-height(m.strike),.004);
  near(b.rise,b.entry+b.pressure+b.friction+b.impact+b.pop+b.drift);
  assert.ok(b.impact>0 && b.pressure>0 && b.normal.pitch<0);
  assert.ok(b.earlyNormal.pitch<0 && Math.abs(b.earlyShear.lift)>0,'separate the slide from the rebound');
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
  checkLaminate(neutral,'Sliding free ankle',p.transfer,neutral.landing.feet[0].plant);
  checkMotionQuality(neutral,'Sliding free ankle');
}
{
  const s=preset(2);
  Object.assign(s.conditions,{legPop:true,sliding:true,activation:true,reach:false,loaded:{mode:'preferred',target:.03}});
  s.conditions.depth.mode='auto';
  const m=attempt(2,s), id='Rear-leg drive';
  assert.ok(m.landing && !m.joints.first && m.popAngles.hip>0 && m.popAngles.shin>0 && m.popAngles.vertical>0);
  checkPop(m,id);
  checkCatch(m,id);
  checkObstacle(m,id);
  checkMomentum(m,id);
  checkReactions(m,id);
  checkMotionQuality(m,id);
  checkLaminate(m,id,m.snap,m.landing.feet[0].plant);
  const pad=new Vector3(), q=new Quaternion(), point=new Vector3(), center=new Vector3();
  const {off,hip,knee,ankle}=m.rearDrive, time=Math.ceil(m.strike)-1;
  // Replay in a separate WASM instance: the integrated limb is live
  // storage, and the projected pose belongs to the original solve.
  const {leg}=solve({...m,duration:time});
  near(m.snap+leg[0],off);
  assert.ok(hip<=180+1e-8 && knee<=180 && ankle<=90);
  const peaks=[0,0,0];
  for (let step=0;step<2*leg[0];step++) {
    // Trace in pop.h: seven summary values, then half-ms samples.
    const base=7+27*step, j=base+20;
    peaks[0]=Math.max(peaks[0],Math.hypot(leg[j],leg[j+1],leg[j+2]));
    peaks[1]=Math.max(peaks[1],Math.abs(leg[j+3]));
    peaks[2]=Math.max(peaks[2],Math.abs(leg[j+4]));
    if (step%2) continue;
    const t=m.snap+step/2, f=m.at(t);
    assert.ok(f.right>0 && gripRatio(f,'right')<=.800001,`tail lost grip at ${t} ms`);
    const rear=m.poseAt(joints,f,t).legs[1];
    center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    // The display seats the compressed tread on the hard laminate.
    for (const [i,pos] of [rear.hip,rear.knee,rear.ankle,joints[1].position].entries()) {
      point.fromArray(leg,base+3*i).add(center);
      assert.ok(point.distanceTo(pos)<.006,`rear joint ${i} left the driven leg at ${t} ms`);
    }
    pad.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ).sub(joints[1].position)
      .applyQuaternion(q.copy(joints[1].quaternion).invert());
    // The rolling contact can lie between vertices of the closed rim.
    const onRim=rim.some((b,i)=>{
      if (!i) return false;
      const a=rim[i-1], x=-pad.x/s.shoe-a.x, z=pad.z/s.shoe-a.z;
      const dx=b.x-a.x, dz=b.z-a.z;
      const u=Math.max(0,Math.min(1,(x*dx+z*dz)/(dx*dx+dz*dz)));
      return s.shoe*Math.hypot(x-u*dx,z-u*dz)<.003;
    });
    assert.ok(Math.abs(pad.y)<.002 && onRim,`rear pressure missed the toe at ${t} ms`);
  }
  near(peaks[0],hip); near(peaks[1],knee); near(peaks[2],ankle);
  for (let t=Math.ceil(off);t<m.catchTime;t++) near(m.at(t).right,0);
  // Compare before the wood impact, at the same integer time after
  // unloading. The motor clock must not dictate the contact duration.
  const p=m.pulses.find(p=>p.leg), nominal=m.at(time);
  let earliest=off, latest=off;
  for (const axis of [2,3,4]) {
    const effort=p.leg.effort.slice();
    for (let j=axis;j<effort.length;j+=5) effort[j]*=.5;
    const pulses=m.pulses.map(a=>a===p ? {...p,leg:{...p.leg,effort}} : a);
    const trial=solve({...m,pulses,duration:time}), changed=trial.at(time);
    const unloaded=m.snap+trial.leg[0];
    assert.ok(unloaded<time && !changed.right);
    earliest=Math.min(earliest,unloaded);
    latest=Math.max(latest,unloaded);
    assert.ok(Math.hypot(changed.vx-nominal.vx,changed.vy-nominal.vy,changed.vz-nominal.vz)>.005);
    if (axis===3) assert.ok(changed.lz<nominal.lz,'weaker knee must reduce nose-up momentum');
  }
  assert.ok(earliest<off && latest>off,'independent motor edits must allow both earlier and later toe-off');
  // A requested destination can change the free leg, never the launch fit.
  s.conditions.reach=true;
  s.conditions.depth.mode='preferred';
  const reached=playback(recordRun(attempt,2,s));
  near(reached.at(time).vy,nominal.vy);
  near(reached.at(time).lz,nominal.lz);
  assert.ok(reached.landing && reached.flick.depth>m.flick.depth && reached.catchTime===m.catchTime);
  const {goofy}=reached;
  near(goofy.rearDrive.off,off);
  for (const t of [m.snap,Math.floor(off-1),Math.ceil(off),m.catchTime,m.land]) {
    const a=reached.at(t), b=goofy.at(t);
    near(a.right,b.left); near(a.rightForceZ,-b.leftForceZ);
    const original=reached.poseAt(joints,a,t).legs[1], reflected=goofy.poseAt(joints,b,t).legs[0];
    near(original.knee.z,-reflected.knee.z);
    near(original.flex,reflected.flex);
    near(original.bank,-reflected.bank);
  }
  s.conditions.reach=false;
  s.conditions.depth.mode='auto';
  s.popScale=0;
  const miss=attempt(2,s);
  assert.ok(!miss.landing && miss.strike<0 && !miss.tail.loaded,'no substitute push when the motors are off');
  assert.ok(miss.rearDrive.off<off && miss.rearDrive.hip===0);
  s.popScale=1;
  s.kneeTorque=90;
  s.ankleTorque=45;
  const limited=attempt(2,s);
  assert.ok(limited.rearDrive.knee<=90 && limited.rearDrive.ankle<=45);
  assert.ok(limited.joints.first && !limited.landing && limited.finish<limited.joints.first.time);
  s.kneeTorque=m.settings.kneeTorque;
  s.ankleTorque=m.settings.ankleTorque;
  // With a late flick the rising rail can cross the toe while the
  // unloading pivot still constrains the ankle.
  for (const target of [.06,.09]) {
    s.conditions.loaded.target=target;
    const high=attempt(2,s);
    assert.ok(high.landing && !high.joints.first);
    checkLaminate(high,id,high.snap,high.landing.feet[0].plant);
    checkMotionQuality(high,id);
  }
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
  const flick=style.pulses.find(p=>p.vertical), off=flick.onset+flick.width;
  const t=Math.round(off+.48*(style.landing.feet[0].plant-off));
  const knee=checkBody(style,t).legs[0].knee;
  const tip=new Vector3(toe.x,0,toe.z).multiplyScalar(p.shoe).applyQuaternion(joints[0].quaternion).add(joints[0].position);
  assert.ok(tip.x>knee.x,'toe passes the leading knee during recovery');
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
const noFlick=simulate(2,custom);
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
console.log(`Maximum shove-it deck-center displacement through touchdown: ${(maxDrift*1000).toFixed(1)} mm.`);
for (const trick of [4,5]) {
  const off=preset(trick);
  off.spinScale=0;
  const straight=simulate(trick,off);
  // The missed turn pitches past vertical. Euler yaw can jump by pi,
  // and air can change angular momentum even without a scoop.
  const release=Math.ceil(straight.release);
  let airYaw=0;
  const frame={};
  for (let t=release;t<straight.land;t++) airYaw+=straight.at(t,frame).torqueY*.001;
  assert.ok(Math.abs(straight.at(straight.strike+200).yaw)<.25 && Math.abs(straight.at(straight.land-1).ly-airYaw)<.01 &&
    straight.catchTime===null,'no automatic shove or catch');
  off.spinScale=1;
  off.guideScale=0;
  const single=simulate(trick,off);
  // Without the guide's counterpush the board departs sideways.
  assert.ok(!single.landing && single.catchTime===null);
  const beforeImpact=single.at(single.land-1);
  assert.ok(Math.abs(beforeImpact.vz)>.12 && Math.abs(beforeImpact.z-single.centerZ)>.10,
    'the lone scoop must push the deck sideways');
  const paired=simulate(trick);
  const sweep=paired.pulses.find(p=>p.scoop);
  const at=paired.strike+Math.round(.75*sweep.width);
  const full=paired.at(at);
  const slower=solve({...paired,pulses:paired.pulses.map(p=>p===sweep ?
    {...p,motion:p.motion.map((v,i)=>i%2 ? v*.5 : v)} : p)}).at(at);
  assert.ok(Math.abs(slower.rightForceZ)<Math.abs(full.rightForceZ) && Math.abs(slower.ly)<Math.abs(full.ly),
    'slower toe sweep reduces shear and turning momentum at the same pressure');
  // Without the guide counterpush the deck rolls out from under the
  // driving toe. Peak drift speed then precedes the end of the stroke.
  const pulses=paired.pulses.map(p=>p.strike && !paired.feet[p.foot].pop ?
    {...p,force:[p.force[0],p.force[1],0]} : p);
  const drifting=solve({...paired,pulses});
  const direction=trick===4 ? 1 : -1;
  let peakSpeed=0;
  for (let t=Math.ceil(drifting.strike);t<=drifting.strike+100;t++)
    peakSpeed=Math.max(peakSpeed,direction*drifting.at(t,frame).vz);
  const unopposed=drifting.at(drifting.strike+100);
  assert.ok(peakSpeed>.1 && direction*(unopposed.z-paired.centerZ)>.02,
    'removing the guide counterpush must expose sideways drift');
  assert.ok(unopposed.right===0 && Math.abs(unopposed.roll)>Math.PI/4,
    'the rear shoe cannot keep driving a deck that has rolled away');
}
for (const trick of [2,3]) {
  const options=preset(trick);
  const regular=simulate(trick,options);
  const entry=regular.at(regular.catchTime-1);
  const caught=regular.at(regular.catchTime+24);
  options.landing[1].x=Math.abs(regular.landing.feet[1].x)-.02;
  const moved=simulate(trick,options);
  assert.deepEqual(moved.at(moved.catchTime-1),entry);
  assert.ok(Math.abs(moved.at(moved.catchTime+24).lz-caught.lz)>.02,'rear grip must affect the catch torque');
  near(moved.landing.feet[1].x-regular.landing.feet[1].x,.02);
  near(moved.landing.feet[1].x,-options.landing[1].x);
  near(moved.landing.feet[1].angle,regular.landing.feet[1].angle);
}
for (const trick of [1,2,3]) {
  const unbraked=preset(trick);
  unbraked.catchScale=0;
  const freeRide=simulate(trick,unbraked);
  assert.equal(freeRide.catchTime,null);
  if (trick===1) assert.ok(freeRide.at(freeRide.land).z-freeRide.centerZ>.035,'no lateral recovery without the return push');
  else assert.ok(Math.abs(freeRide.roll)>Math.PI*2.2,'without catch, roll continues');
}
for (const trick of [2,3,4,5]) {
  const p=preset(trick);
  p.spinScale=.97;
  const slow=simulate(trick,p);
  p.spinScale=1.03;
  const fast=simulate(trick,p);
  assert.ok(slow.catchTime && fast.catchTime && slow.catchTime-slow.strike>fast.catchTime-fast.strike,
    `${tricks[trick]}: a slower rotation should meet the catching foot later`);
}
const heel=preset(3);
const heelRun=simulate(3,heel);
const soles=heel.feet.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
const at600=heelRun.at(600);
heelRun.poseAt(soles,at600,600);
assert.ok(Math.abs(at600.roll)*deg>35 && at600.left+at600.right===0,'heelflip still rotating freely at 0.60 s');
for (const {quaternion:q} of soles) {
  assert.ok(new Vector3(0,1,0).applyQuaternion(q).y>=Math.cos(20/deg),'unloaded sole must not chase heelflip roll at 0.60 s');
}
heel.catchScale=.6;
const lighter=simulate(3,heel);
assert.ok(lighter.catchTime===heelRun.catchTime && lighter.returns[1].start<heelRun.returns[1].start,
  'less rear braking should let the rail rise to the guide sooner');
heel.catchScale=1.6;
const stalled=simulate(3,heel);
assert.ok(stalled.catchTime && stalled.at(stalled.catchTime+10).right>0 && !stalled.landing);
for (let t=stalled.catchTime;t<stalled.land;t++) near(stalled.at(t).left,0);
const shove=preset(4);
const normal=simulate(4,shove);
assert.ok(normal.landing.feet[0].x<0 && normal.landing.feet[1].x>0,'shove swaps deck ends');
const beforeCatch=normal.at(normal.catchTime-1);
const afterCatch=normal.at(normal.catchTime+25);
const beforeRear=normal.at(normal.returns[1].grip.plant-1);
const rolling=normal.at(normal.landing.rolling);
const settled=normal.at(normal.finish);
shove.landing[1].x=normal.landing.feet[1].x-.010;
const relocated=simulate(4,shove);
assert.deepEqual(relocated.at(relocated.returns[1].grip.plant-1),beforeRear,'rear reach cannot change flight before rear grip');
assert.ok(Math.abs(relocated.at(relocated.catchTime+25).lz-afterCatch.lz)>.005,'second catch changes pitch momentum');
const shifted=relocated.at(relocated.landing.rolling);
assert.ok(Math.hypot(shifted.x-rolling.x,shifted.z-rolling.z)>.001,'stance must affect the path out of absorption');
const rebalanced=relocated.at(relocated.finish);
// Moving the rear grip inward increases its share. Compare actual
// moments about each run's moving COM, including the braking traction.
assert.ok(rebalanced.right>settled.right);
for (const f of [settled,rebalanced]) {
  let pitch=0;
  for (const side of ['left','right']) {
    pitch+=(f.x+f[side+'PointX']-f.riderX)*f[side]+(f.y+f[side+'PointY']-f.riderY)*f[side+'ForceX'];
  }
  near(pitch,0,.5);
}
near(rebalanced.left+rebalanced.right,settled.left+settled.right);
shove.landing[0].x=-normal.landing.feet[0].x-.010;
const shorter=simulate(4,shove);
near(shorter.returns[0].point[0],shorter.landing.feet[0].x);
shove.landing[0].z=.010-normal.landing.feet[0].z;
shove.landing[0].angle=22;
const edited=simulate(4,shove);
assert.deepEqual(edited.at(edited.catchTime-1),beforeCatch,'catch placement must not steer the approach');
const caught=edited.at(edited.catchTime+25);
assert.ok(Math.hypot(caught.lx-afterCatch.lx,caught.lz-afterCatch.lz)>.02,'moving the catching shoe must change airborne momentum');
near(edited.returns[0].point[0]-normal.returns[0].point[0],.01);
near(edited.returns[0].point[0],edited.returns[0].grip.x);
near(edited.returns[0].point[2]-normal.returns[0].point[2],-.010);
near(edited.landing?.feet[0].angle??edited.returns[0].grip.angle,22);
assert.ok(Math.abs(edited.roll)>20/deg && !edited.landing,
  'offsetting the loaded shoe can tip the board too far for a ride-out');
const reach=preset(1);
const standard=simulate(1,reach);
// The optimizer can recover the same torque by pushing harder. Compare
// the perpendicular moment arm about the COM and the solved impulse.
function pullArm(m) {
  const f=m.at(m.catchTime+m.returns[0].width/2);
  const r=new Vector3(0,.018,0).applyQuaternion(new Quaternion(f.qx,f.qy,f.qz,f.qw));
  const moment=-(f.rightPointX+r.x)*f.right-(f.rightPointY+r.y)*f.rightForceX;
  return moment/Math.hypot(f.right,f.rightForceX);
}
const armLength=pullArm(standard);
const impulseOf=p=>new Vector3(...p.force).multiplyScalar(p.width/(500*Math.PI));
const pullImpulse=impulseOf(standard.returns[0]);
const plant=standard.landing.feet[1].x;
const contacts=contactRuns(standard);
reach.landing[1].x=.195;
const narrow=simulate(1,reach);
assert.ok(pullArm(narrow)<armLength-.005,'narrowing the stance must shorten the pull lever');
assert.ok(impulseOf(narrow.returns[0]).distanceTo(pullImpulse)>.01*pullImpulse.length(),
  'a shorter lever must change the solved impulse, not just relocate the force');
assert.ok(narrow.landing.feet[1].x>plant+.005,'rear plant must follow the narrower stance');
checkMotion(narrow,'narrow ollie');
const loadedFoot=narrow.at(narrow.land+30);
const loadArm=new Vector3(loadedFoot.rightPointX,loadedFoot.rightPointY,loadedFoot.rightPointZ)
  .applyQuaternion(new Quaternion(loadedFoot.qx,loadedFoot.qy,loadedFoot.qz,loadedFoot.qw).invert());
near(loadArm.x,narrow.landing.feet[1].x);
// Count actual loaded intervals per shoe, not solver variables or phase
// labels. Removing light contacts must re-solve the pass, not zero out
// samples on the old trajectory or insist on a specific contact count.
function contactRuns(m) {
  const starts=[];
  let prev=m.at(m.strike);
  for (let t=Math.floor(m.strike)+1;t<m.land;t++) {
    const f=m.at(t);
    for (const side of ['left','right']) if (f[side]>0 && !prev[side]) starts.push(side);
    prev=f;
  }
  return starts;
}
const coarser=(await loadModel(bytes,{gridMs:60}))(1);
const moderate=(await loadModel(bytes,{minimumLoad:15}))(1);
// Change the active set relative to the lightest solved stroke, not
// a fixed force that may now be below every fitted contact.
const lightest=Math.min(...[...standard.pulses,...standard.returns]
  .filter(p=>p.strike && p.force[1]<0).map(p=>-p.force[1]));
const firm=(await loadModel(bytes,{minimumLoad:Math.ceil(lightest)+1}))(1);
for (const m of [coarser,moderate,firm]) {
  assert.ok(!m.joints.first && m.landing && m.obstacle.clearance>.01,'feasible re-fit after changing contact search');
  assert.ok(Math.abs(m.landing.noseTouch-m.landing.tailTouch)<=1,'re-fit both truck contacts');
}
// A coarser search may split the work across an extra light touch.
// Compare the actual board response and total normal impulse instead
// of requiring the active set to be identical.
function airborneImpulse(m) {
  let sum=0;
  for (let t=Math.floor(m.strike)+1;t<m.land;t++) {
    const f=m.at(t);
    sum+=f.left+f.right;
  }
  return sum*.001;
}
near(coarser.height,standard.height,.005);
near(coarser.catchTime,standard.catchTime,10);
near(airborneImpulse(coarser)/airborneImpulse(standard),1,.05);
assert.ok(contactRuns(firm).length<contacts.length,'light touches must be removable without prescribing the sequence');
const adjusted=preset(1);
const baseline=simulate(1,adjusted);
adjusted.feet[1].x=-.26;
const moved=simulate(1,adjusted);
assert.ok(Math.abs(moved.height-baseline.height)>.03,'moving pop contact must alter launch');
const smooth=simulate(2);
const vacuum=simulate(2,{...preset(2),air:false});
assert.ok(smooth.airPeak>0 && vacuum.airPeak===0 && Math.abs(smooth.roll-vacuum.roll)>.001);
console.log('No flick, no pop, contact relocation and air-off passed.');
console.log(`Joint envelope: ${outcomes.accepted} within limits, ${outcomes.stopped} stopped, including edited attempts.`);

if (existsSync('.skater/祀.pmx')) {
  // The PMX parser ships extensionless imports; use the app's resolver.
  const {createServer}=await import('vite');
  const server=await createServer({
    configFile:false,server:{middlewareMode:true,hmr:false,watch:null},
    optimizeDeps:{noDiscovery:true},ssr:{noExternal:['@noname0310/mmd-parser']}
  });
  try {
    const {checkSkater}=await server.ssrLoadModule('/scripts/skater-physics.js');
    await checkSkater(attempt);
  } finally {
    await server.close();
  }
}
