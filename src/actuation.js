import { Quaternion, Vector3 } from 'three/webgpu';
import { thighShare, shinShare, footShare } from './legs.js';
import { armShare, bodyMotion, motionSample, energyIntegrator } from './metabolism.js';
import { upperFraction } from './arms.js';

// Assumed per-limb capacities, not injury thresholds. Same on either side.
export const capacities={kneeTorque:400,ankleTorque:200,kneeSpeed:26,ankleSpeed:24};
export const channels=Object.keys(capacities);
// Net reaction components are measurements, not additional failure limits.
const fields=[...channels,'ankleForce','ankleCompression','ankleShear'];
const stride=fields.length+1; // cumulative metabolic cost follows the joint readings
const point=()=>new Vector3();
const ends=['knee','ankle','heel','toe'];
function limb() {
  return {hip:point(),knee:point(),ankle:point(),heel:point(),toe:point(),
    pressure:point(),push:point(),couple:point(),flex:0,bend:0,bank:0};
}

function contact(p,f,i,origin) {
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

// Absolute endpoint accelerations, including motion of the tracking origin.
// For a uniform rod integrate (r-joint) × (a-g) over its length. Both r
// and a vary linearly along the rod; the cross terms carry its spin inertia.
export function inverseDynamics(mass,step) {
  const acc={knee:point(),ankle:point(),heel:point(),toe:point(),hip:point(),shoulder:point(),elbow:point(),wrist:point()};
  const reaction=point();
  const arm=point(),sum=point(),cross=point(),moment=point(),axis=point();
  const scale=(1000/step)**2;
  function rod(joint,x,y,ax,ay,share) {
    const m=mass*share/6;
    moment.addScaledVector(cross.crossVectors(arm.subVectors(x,joint),sum.copy(ax).multiplyScalar(2).add(ay)),m);
    moment.addScaledVector(cross.crossVectors(arm.subVectors(y,joint),sum.copy(ay).multiplyScalar(2).add(ax)),m);
  }
  function accelerate(a,b,c,k) {
    acc[k].subVectors(a[k],b[k]).add(arm.subVectors(c[k],b[k])).multiplyScalar(scale);
    acc[k].y+=9.81;
  }
  return (a,b,c,leg,prev,out)=>{
    for (const k of ends) accelerate(a,b,c,k);
    const {hip,knee,ankle,heel,toe,pressure,push}=leg;
    // Stored push is shoe on board. Subtracting board on shoe therefore
    // ADDS the stored moment, including the tangential grip impulse.
    moment.crossVectors(arm.subVectors(pressure,ankle),push).add(leg.couple);
    rod(ankle,heel,toe,acc.heel,acc.toe,footShare);
    out.ankleTorque=moment.length();
    if (out.ankleMoment) out.ankleMoment.copy(moment);
    if (leg.lateral) out.plantar=moment.dot(leg.lateral);
    if (leg.motion) leg.motion.ankle.moment.copy(moment);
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
    if (leg.motion) reaction.copy(sum).addScaledVector(acc.knee,mass*shinShare/2).addScaledVector(acc.ankle,mass*shinShare/2);
    rod(knee,knee,ankle,acc.knee,acc.ankle,shinShare);
    axis.crossVectors(arm.subVectors(hip,knee),sum.subVectors(ankle,knee)).normalize();
    out.extension=moment.dot(axis);
    if (out.kneeMoment) out.kneeMoment.copy(moment);
    out.kneeTorque=Math.abs(out.extension);
    if (leg.motion) {
      // Carry the full distal wrench to the hip before adding the
      // thigh inertia. Only the knee itself is a one-axis hinge.
      leg.motion.extension=out.extension;
      accelerate(a,b,c,'hip');
      moment.add(cross.crossVectors(arm.subVectors(knee,hip),reaction));
      rod(hip,hip,knee,acc.hip,acc.knee,thighShare);
      leg.motion.hip.moment.copy(moment);
      accelerate(a,b,c,'shoulder');
      accelerate(a,b,c,'elbow');
      accelerate(a,b,c,'wrist');
      const {shoulder,elbow,wrist}=leg;
      const forearm=armShare*(1-upperFraction);
      moment.set(0,0,0);
      rod(elbow,elbow,wrist,acc.elbow,acc.wrist,forearm);
      axis.crossVectors(arm.subVectors(elbow,shoulder),sum.subVectors(wrist,elbow)).normalize();
      leg.motion.flexion=moment.dot(axis);
      sum.addVectors(acc.elbow,acc.wrist).multiplyScalar(mass*forearm/2);
      moment.add(cross.crossVectors(arm,sum));
      rod(shoulder,shoulder,elbow,acc.shoulder,acc.elbow,armShare*upperFraction);
      leg.motion.shoulder.moment.copy(moment);
    }
    // Angular motion relative to the adjoining link, not deck rotation.
    // Great-circle angle of the shin in sole coordinates includes banking.
    out.kneeSpeed=1000*Math.abs(leg.flex-prev.flex);
    const h=Math.sin((leg.bank-prev.bank)/2)**2+
      Math.cos(leg.bank)*Math.cos(prev.bank)*Math.sin((leg.bend-prev.bend)/2)**2;
    out.ankleSpeed=2000*Math.asin(Math.sqrt(Math.min(1,h)));
  };
}

// Anderson et al. (2007), Eq. 9 and Table 3, 18–25 F active curves.
// https://pmc.ncbi.nlm.nih.gov/articles/PMC6820133/  Use the shape and
// opposing strength ratio, not an unscaled population torque as a stop.
const extension=[1,1.187,1.274,1.393,3.623,.173];
const flexion=[.080/.159,.873,.635,1.698,4.412,.175];
const plantar=[1,1.399,.424,.862,3.109,.189];
const dorsal=[.027/.104,1.079,-.302,.864,2.399,.771];

// Descent step on log(1 + (moment / available torque)²) at fixed load
// and speed. Restrict the strength estimate to the dynamometer range;
// a tuck outside it is not evidence that the joint has zero capacity.
function adjust(q,velocity,moment,peak,curve,low,high) {
  const [ratio,k,optimum,a,b,e]=curve;
  const x=k*(Math.max(low,Math.min(high,q))-optimum);
  const v=Math.min(8.73,Math.abs(velocity));
  const hill=(2*a*b+v*(b-3*a))/(2*a*b+v*(2*b-4*a));
  const capacity=peak*ratio*Math.cos(x)*hill*(velocity<0 ? 1+e*v : 1);
  const effort=moment*moment/(moment*moment+capacity*capacity);
  return -.025*effort*k*Math.tan(x);
}

// Evaluate the actual projected links, not the target leg angles. Use
// the same ankle-to-toe mass rod as the skin's centroid constraint.
export function poseEffort(model,dt,footOffset) {
  const solve=inverseDynamics(model.riderMass,dt), demand={}, origin=point();
  const ring=Array.from({length:3},()=>[limb(),limb()]);
  for (const pair of ring) for (const p of pair) p.lateral=point();
  const {settings}=model;
  return (pose,frame,knot,path,start)=>{
    origin.set(frame.x,0,frame.z);
    for (const l of pose.links) {
      const i=l.i, p=ring[knot%3][i];
      p.hip.copy(pose.root).add(l.offset).add(origin);
      p.knee.copy(p.hip).add(l.thigh);
      p.ankle.copy(p.knee).add(l.shin);
      p.heel.copy(p.ankle);
      p.toe.copy(footOffset);
      if (i) p.toe.x*=-1;
      p.toe.applyQuaternion(l.foot).add(p.ankle);
      p.lateral.set(1,0,0).applyQuaternion(l.foot);
      p.flex=l.flex.value; p.bend=l.bend.value; p.bank=l.tilt.value;
      contact(p,frame,i,origin);
      if (knot<2) continue;
      const a=ring[(knot+1)%3][i], b=ring[(knot+2)%3][i];
      solve(a,b,p,b,a,demand);
      const {extension:m,plantar:n}=demand;
      const knee=(a.flex-p.flex)*500/dt, ankle=(a.bend-p.bend)*500/dt;
      path[start+l.flex.index]+=adjust(b.flex,m>=0?knee:-knee,m,settings.kneeTorque,
        m>=0?extension:flexion,0,1.8);
      path[start+l.bend.index]+=adjust(b.bend,n>=0?ankle:-ankle,n,settings.ankleTorque,
        n>=0?plantar:dorsal,-.6,.5);
    }
  };
}

// Condense the solved skeleton, not a second IK chain. A small change of
// pressure position in the COM frame is equivalent to shifting the rider
// the other way relative to the support. Project both feet, trunk and arms
// for each column; a blocked joint can move the pelvis or leave a gap.
export function collocate(model,contacts,supports) {
  const f={}, origin=point(), delta=point(), axis=point(), pad=point();
  const feet=[0,1].map(()=>({position:point(),quaternion:new Quaternion()}));
  const solve=inverseDynamics(model.riderMass,10);
  const states=[limb(),limb(),limb()], out={ankleMoment:point(),kneeMoment:point()};
  const h=.002;
  let offset=0;
  for (const {foot,start,width} of contacts) for (const u of [.1,.5,.9]) {
    const t=Math.round(model.strike+start+u*width-.25);
    // Sample the center last, so its projection supplies the nominal
    // posture as well as the center of the acceleration stencil.
    let body;
    for (const j of [0,2,1]) {
      const ms=t+10*(j-1);
      body=model.poseAt(feet,model.at(ms,f),ms);
      const leg=body.legs[foot];
      const state=states[j];
      origin.set(f.x,0,f.z);
      for (const k of ends) state[k].copy(leg[k]).add(origin);
      state.hip.copy(leg.hip).add(origin);
    }
    // Leave push and couple zero: playback's inverse dynamics then gives
    // the inertial part of the moment. Trial wrenches are added in WASM.
    const [a,b,c]=states;
    solve(a,b,c,b,b,out);
    out.kneeMoment.toArray(supports,offset);
    out.ankleMoment.toArray(supports,offset+3);
    if (foot) pad.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ);
    else pad.set(f.leftPointX,f.y+f.leftPointY,f.leftPointZ);
    const {flex,bend,tilt}=body.articulation.links[foot];
    delta.set(flex.low,bend.low,-tilt.high).toArray(supports,offset+6);
    delta.set(flex.high,bend.high,-tilt.low).toArray(supports,offset+9);
    offset+=12;
    const base=offset;
    for (const key of [null,'riderX','riderY','riderZ']) {
      if (key) {
        f[key]-=h;
        body=model.poseAt(feet,f,t);
        f[key]+=h;
      }
      const leg=body.legs[foot], link=body.articulation.links[foot];
      // Posture in shooting.h: closure, angles, pressure levers and
      // the actual hinge direction used by inverseDynamics.
      delta.subVectors(leg.ankle,link.rig.ankle).toArray(supports,offset);
      delta.set(leg.flex,leg.bend,leg.bank).toArray(supports,offset+3);
      delta.subVectors(pad,leg.knee).toArray(supports,offset+6);
      delta.subVectors(pad,leg.ankle).toArray(supports,offset+9);
      axis.subVectors(leg.hip,leg.knee).cross(delta.subVectors(leg.ankle,leg.knee)).normalize().toArray(supports,offset+12);
      if (key) for (let k=0;k<15;k++) supports[offset+k]=(supports[offset+k]-supports[base+k])/h;
      offset+=15;
    }
  }
}

// Test every 1 ms interval. The 10 ms spacing of the acceleration stencil
// keeps substep contact chatter out of the second derivative. Do not filter
// the shoe load or angular displacement. Endpoints use one-sided stencils.
export function jointDemand(model,record) {
  const {finish,at,poseAt,riderMass,settings}=model;
  const step=Math.min(10,Math.floor(finish/2));
  const size=2*step+1;
  const motion=bodyMotion(), integrate=energyIntegrator();
  const ring=Array.from({length:size},()=>[0,1].map(()=>({
    ...limb(),shoulder:point(),elbow:point(),wrist:point(),motion:motionSample()
  })));
  const feet=[0,1].map(()=>({position:point(),quaternion:new Quaternion()}));
  const solve=inverseDynamics(riderMass,step), f={}, origin=point();
  const values=new Float64Array((finish+1)*2*stride), out={};
  let first=null, next=0;
  for (let t=0;t<=finish;t++) {
    const mid=Math.max(step,Math.min(finish-step,t));
    for (;next<=mid+step;next++) {
      at(next,f);
      const body=poseAt(feet,f,next), pair=ring[next%size];
      if (record) record(body,feet,next,finish);
      origin.set(f.x,0,f.z);
      for (let i=0;i<2;i++) {
        const l=body.legs[i], p=pair[i];
        p.hip.copy(l.hip).add(origin);
        for (const k of ends) p[k].copy(l[k]).add(origin);
        p.flex=l.flex; p.bend=l.bend; p.bank=l.bank;
        contact(p,f,i,origin);
      }
      motion(body.articulation,feet,pair,origin);
    }
    for (let i=0;i<2;i++) {
      const leg=ring[t%size][i], prev=ring[Math.max(0,t-1)%size][i];
      solve(ring[(mid-step)%size][i],ring[mid%size][i],ring[(mid+step)%size][i],leg,prev,out);
      const offset=(2*t+i)*stride;
      for (let j=0;j<fields.length;j++) values[offset+j]=out[fields[j]];
      const energy=offset+fields.length;
      if (t) values[energy]=values[energy-2*stride]+integrate(prev,leg);
      if (!first) for (const key of channels) {
        if (out[key]>settings[key]) {
          first={time:t,side:model.feet[i].side,key,demand:out[key],limit:settings[key]};
          break;
        }
      }
    }
  }
  return jointSamples(first,values);
}

export function jointSamples(first,values) {
  return {first,values,
    energy(t,i) { return values[(2*Math.round(t)+i)*stride+fields.length]; },
    read(t,i,out) {
      const offset=(2*Math.round(t)+i)*stride;
      for (let j=0;j<fields.length;j++) out[fields[j]]=values[offset+j];
    }
  };
}
