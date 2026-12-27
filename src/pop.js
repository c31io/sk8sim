import { Quaternion, Vector3 } from 'three/webgpu';
import { overlap, popWidth, snap } from './takeoff.js';

// Three quadratic control moments: hip (ball), knee extension and ankle
// plantarflexion. These are the moments available to load the contact,
// over and above accelerating the reference limbs. No force samples.
const stride=18;
export function extension(reference) {
  const feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const path=new Float64Array(2*popWidth*stride);
  const raw=new Float64Array(3*popWidth);
  const levers=new Float64Array(2*popWidth*3);
  const hip=new Vector3(), knee=new Vector3(), ankle=new Vector3(), hinge=new Vector3(), plantar=new Vector3();
  const offset=new Vector3(), pad=new Vector3(), previous=new Vector3(), rotation=new Quaternion();
  const material=new Vector3(), velocity=new Vector3(), q=new Quaternion(), f={};
  const arm=new Vector3(), nextArm=new Vector3();
  const shoe=feet[1];
  // Measure the velocity of the same piece of rubber in adjacent poses.
  // This includes hip travel relative to COM and all three joint turns.
  for (let i=0;i<=popWidth;i++) {
    const t=snap+i;
    reference.at(t,f);
    const {legs}=reference.poseAt(feet,f,t), l=legs[1];
    offset.set(f.x-f.riderX,-f.riderY,f.z-f.riderZ);
    pad.fromArray(reference.pulses[1].point);
    pad.y-=.018;
    pad.applyQuaternion(q.set(f.qx,f.qy,f.qz,f.qw));
    pad.y+=f.y;
    nextArm.subVectors(l.ankle,pad);
    if (i) {
      material.subVectors(pad,shoe.position).applyQuaternion(q.copy(shoe.quaternion).invert());
      velocity.copy(pad).add(offset).sub(previous).sub(material.applyQuaternion(rotation)).multiplyScalar(1000)
        .toArray(raw,3*(i-1));
      for (let half=0;half<2;half++) {
        const j=(2*(i-1)+half)*stride;
        const u=.25+.5*half;
        material.copy(l.hip).add(offset).lerp(hip,1-u).toArray(path,j);
        material.copy(l.knee).add(offset).lerp(knee,1-u).toArray(path,j+3);
        material.copy(l.ankle).add(offset).lerp(ankle,1-u).toArray(path,j+6);
        material.copy(arm).lerp(nextArm,u).toArray(levers,j/6);
        hinge.toArray(path,j+9); plantar.toArray(path,j+12);
      }
    }
    hip.copy(l.hip).add(offset); knee.copy(l.knee).add(offset); ankle.copy(l.ankle).add(offset);
    hinge.subVectors(hip,knee).cross(material.subVectors(ankle,knee)).normalize();
    plantar.set(1,0,0).applyQuaternion(shoe.quaternion);
    previous.copy(shoe.position).add(offset); rotation.copy(shoe.quaternion);
    arm.copy(nextArm);
  }
  // The reference fit has 5 ms knots. Do not command its individual
  // wheel-impact velocity jumps a second time on the free joint drive.
  for (let i=0;i<2*popWidth;i++) {
    const radius=Math.min(i,2*popWidth-1-i,5);
    for (let k=0;k<3;k++) {
      let sum=0;
      for (let j=i-radius;j<=i+radius;j++) sum+=raw[3*(j>>1)+k];
      path[i*stride+15+k]=sum/(2*radius+1);
    }
  }
  return {path,levers,effort:new Float64Array(15),stance:reference.settings.feet[1],shoe:reference.settings.shoe};
}

// Keep edited attempts open loop. A change in stance moves the pressure
// point in the board solver; rotate the distal lever about that pad too.
export function legCommand(plan,settings) {
  const {stance,shoe,effort}=plan;
  const yaw=(stance.angle-settings.feet[1].angle)*Math.PI/180;
  let path=plan.path;
  if (yaw || settings.shoe!==shoe) {
    path=path.slice();
    const v=new Vector3(),axis=new Vector3(0,1,0),arm=new Vector3(),ankle=new Vector3();
    for (let j=0;j<path.length;j+=stride) {
      v.fromArray(path,j+12).applyAxisAngle(axis,yaw).toArray(path,j+12);
      arm.fromArray(plan.levers,j/6);
      ankle.fromArray(path,j+6).sub(arm).add(arm.applyAxisAngle(axis,yaw).multiplyScalar(settings.shoe/shoe)).toArray(path,j+6);
    }
  }
  return {path,effort,scale:settings.popScale,travel:settings.travelScale,overlap};
}

// Shoot a short, uncaught attempt. Preserve the launch task, not the
// force history or the direction of the push at any instant.
export function fitExtension(solve,config,target) {
  const off=snap+popWidth;
  const run=solve({...config,duration:off},true), {optimizer}=run;
  const {effort}=config.pulses.find(p=>p.leg).leg;
  const controls=[];
  for (let i=0;i<3;i++) {
    for (const [value,scale,lo,hi] of [[200,12,-350,350],[0,5,-150,150],[150,12,-350,350],
      [110,10,0,400],[0,4,-100,200]]) controls.push({value,scale,lo,hi});
  }
  const f={};
  optimizer.shoot(controls,(x,r)=>{
    effort.set(x);
    run.relaunch(config.pulses,snap);
    run.at(off,f);
    r.length=0;
    r.push((f.vy-target.vy)/.03,(f.lz-target.lz)/.012,(f.vx-target.vx)/.03,
      (f.pitch-target.pitch)/.004,(f.y-target.y)/.002,(f.x-target.x)/.003,
      (f.vz-target.vz)/.01,(f.lx-target.lx)/.0005,(f.ly-target.ly)/.002,
      (f.roll-target.roll)/.005,(f.yaw-target.yaw)/.002,
      (f.riderVy-target.riderVy)/.01,(f.riderLz-target.riderLz)/.025);
    for (let i=0;i<x.length;i++) {
      const capacity=controls[i].hi;
      r.push(x[i]/capacity);
      if (i>=5) r.push((x[i]-x[i-5])/capacity);
    }
  },18);
}
