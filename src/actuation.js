import { Quaternion, Vector3 } from 'three/webgpu';
import { shinShare, footShare } from './legs.js';

// Assumed per-limb capacities, not injury thresholds. Same on either side.
export const capacities={kneeTorque:400,ankleTorque:200,kneeSpeed:26,ankleSpeed:24};
export const channels=Object.keys(capacities);
// Net reaction components are measurements, not additional failure limits.
const fields=[...channels,'ankleForce','ankleCompression','ankleShear'];
const stride=fields.length;
const point=()=>new Vector3();
const ends=['knee','ankle','heel','toe'];
function limb() {
  return {hip:point(),knee:point(),ankle:point(),heel:point(),toe:point(),
    pressure:point(),push:point(),couple:point(),flex:0,bend:0,bank:0};
}

// Absolute endpoint accelerations, including motion of the tracking origin.
// For a uniform rod integrate (r-joint) × (a-g) over its length. Both r
// and a vary linearly along the rod; the cross terms carry its spin inertia.
export function inverseDynamics(mass,step) {
  const acc={knee:point(),ankle:point(),heel:point(),toe:point()};
  const arm=point(),sum=point(),cross=point(),moment=point(),axis=point();
  const scale=(1000/step)**2;
  function rod(joint,x,y,ax,ay,share) {
    const m=mass*share/6;
    moment.addScaledVector(cross.crossVectors(arm.subVectors(x,joint),sum.copy(ax).multiplyScalar(2).add(ay)),m);
    moment.addScaledVector(cross.crossVectors(arm.subVectors(y,joint),sum.copy(ay).multiplyScalar(2).add(ax)),m);
  }
  return (a,b,c,leg,prev,out)=>{
    for (const k of ends) {
      acc[k].subVectors(a[k],b[k]).add(arm.subVectors(c[k],b[k])).multiplyScalar(scale);
      acc[k].y+=9.81;
    }
    const {hip,knee,ankle,heel,toe,pressure,push}=leg;
    // Stored push is shoe on board. Subtracting board on shoe therefore
    // ADDS the stored moment, including the tangential grip impulse.
    moment.crossVectors(arm.subVectors(pressure,ankle),push).add(leg.couple);
    rod(ankle,heel,toe,acc.heel,acc.toe,footShare);
    out.ankleTorque=moment.length();
    // Shank on foot = m(a_COM - g) - board on foot. Resolve in the
    // moving shin frame: positive toward the ankle means compression.
    sum.copy(acc.heel).add(acc.toe).multiplyScalar(mass*footShare/2).add(push);
    arm.subVectors(ankle,knee);
    const length=arm.length();
    out.ankleForce=sum.length();
    out.ankleCompression=sum.dot(arm)/length;
    // The same cross product translates the foot wrench to the knee.
    cross.crossVectors(arm,sum);
    out.ankleShear=cross.length()/length;
    moment.add(cross);
    rod(knee,knee,ankle,acc.knee,acc.ankle,shinShare);
    axis.crossVectors(arm.subVectors(hip,knee),sum.subVectors(ankle,knee)).normalize();
    out.kneeTorque=Math.abs(moment.dot(axis));
    // Angular motion relative to the adjoining link, not deck rotation.
    // Great-circle angle of the shin in sole coordinates includes banking.
    out.kneeSpeed=1000*Math.abs(leg.flex-prev.flex);
    const h=Math.sin((leg.bank-prev.bank)/2)**2+
      Math.cos(leg.bank)*Math.cos(prev.bank)*Math.sin((leg.bend-prev.bend)/2)**2;
    out.ankleSpeed=2000*Math.asin(Math.sqrt(Math.min(1,h)));
  };
}

// Test every 1 ms interval. The 10 ms spacing of the acceleration stencil
// keeps substep contact chatter out of the second derivative. Do not filter
// the shoe load or angular displacement. Endpoints use one-sided stencils.
export function jointDemand(model) {
  const {finish,at,moveFeet,riderMass,settings}=model;
  const step=Math.min(10,Math.floor(finish/2));
  const size=2*step+1, ring=Array.from({length:size},()=>[limb(),limb()]);
  const feet=[0,1].map(()=>({position:point(),quaternion:new Quaternion()}));
  const solve=inverseDynamics(riderMass,step), f={}, origin=point();
  const values=new Float64Array((finish+1)*2*stride), out={};
  let first=null, next=0;
  for (let t=0;t<=finish;t++) {
    const mid=Math.max(step,Math.min(finish-step,t));
    for (;next<=mid+step;next++) {
      at(next,f);
      const body=moveFeet(feet,f,next), pair=ring[next%size];
      origin.set(f.x,0,f.z);
      for (let i=0;i<2;i++) {
        const l=body.legs[i], p=pair[i];
        p.hip.copy(l.hip).add(origin);
        for (const k of ends) p[k].copy(l[k]).add(origin);
        p.flex=l.flex; p.bend=l.bend; p.bank=l.bank;
        if (i===0) {
          p.pressure.set(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
          p.push.set(f.leftForceX,-f.left,f.leftForceZ);
        } else {
          p.pressure.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ);
          p.push.set(f.rightForceX,-f.right,f.rightForceZ);
        }
        p.pressure.add(origin);
        const twist=i===0 ? f.leftTwist : f.rightTwist;
        if (twist) {
          const {qx:x,qy:y,qz:z,qw:w}=f;
          p.couple.set(2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)).multiplyScalar(twist);
        } else p.couple.set(0,0,0);
      }
    }
    for (let i=0;i<2;i++) {
      const leg=ring[t%size][i], prev=ring[Math.max(0,t-1)%size][i];
      solve(ring[(mid-step)%size][i],ring[mid%size][i],ring[(mid+step)%size][i],leg,prev,out);
      const offset=(2*t+i)*stride;
      for (let j=0;j<stride;j++) values[offset+j]=out[fields[j]];
      if (!first) for (const key of channels) {
        if (out[key]>settings[key]) {
          first={time:t,side:model.feet[i].side,key,demand:out[key],limit:settings[key]};
          break;
        }
      }
    }
  }
  return {first,read(t,i,out){
    const offset=(2*Math.round(t)+i)*stride;
    for (let j=0;j<stride;j++) out[fields[j]]=values[offset+j];
  }};
}
