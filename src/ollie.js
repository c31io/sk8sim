import { Matrix4, Quaternion, Vector3 } from 'three/webgpu';
import { halfPelvis, shin, thigh } from './anthropometry.js';
import { halfWidth, profile } from './geometry.js';
import { forefoot, rim } from './sole.js';

const vec=()=>new Vector3();
const X=new Vector3(1,0,0), Y=new Vector3(0,1,0), Z=new Vector3(0,0,1);
const rad=Math.PI/180;
const clamp=(v,lo,hi)=>Math.min(hi,Math.max(lo,v));
const smooth=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
// Take up stroke velocity continuously at the ends of the pressure window.
const ramp=t=>t<=-5 ? 0 : t<5 ? (t+5)**2/20 : t;

// A pelvis offset and hip line, then a thigh rotation, knee flexion,
// shin twist and two ankle angles per side. No shoe positions or world
// shoe rotations in the trajectory. Grip estimates only seed the solve.
const stride=6+2*8;

// Hold endpoint poses and tangents. Minimize squared second differences
// of the joint controls in between. The pressure poses are soft priors
// (twice the diagonal bending cost), not prescribed shoe transforms.
function solveSwing(path,constraints) {
  const prior=path.slice();
  for (let pass=0;pass<48;pass++) {
    let residual=0;
    for (let base=3*stride;base<path.length-3*stride;base+=stride) {
      const weight=constraints.has(base/stride-1) ? 12 : 0;
      for (let k=base;k<base+stride;k++) {
        const neighbors=4*(path[k-stride]+path[k+stride])-path[k-2*stride]-path[k+2*stride];
        let value=(neighbors+weight*prior[k])/(6+weight);
        const joint=(k-base-6)%8;
        if (joint===4) value=clamp(value,5*rad,150*rad);
        if (joint===6) value=clamp(value,-50*rad,38*rad);
        if (joint===7) value=clamp(value,-30*rad,30*rad);
        residual=Math.max(residual,Math.abs(value-path[k]));
        path[k]=value;
      }
    }
    if (residual<1e-7) break;
  }
}

export function ollieMotion(model,seed,body,feet) {
  const {strike,pulses,catchTime,returns:[pull],settings:{shoe}}=model;
  const guide=pulses.find(p=>p.strike && p.foot!==pull.foot);
  const start=Math.ceil(strike+guide.width), end=model.paths[0].plant;
  if (end<=start) return null;
  const count=Math.ceil(2*(end-start)/pull.width), dt=(end-start)/count;
  const path=new Float64Array(stride*(count+3)), state=new Float64Array(stride);
  const frame={}, basis=new Matrix4(), thighQ=new Quaternion(), lower=new Quaternion(), turn=new Quaternion();
  const x=vec(), y=vec(), z=vec(), delta=vec(), axis=vec(), contact=vec(), target=vec();
  const ankle=new Vector3(0,.075,-.35*shoe);
  const board=new Quaternion(), inverse=new Quaternion(), normal=vec();
  const previous=vec(), crossing=vec();
  const edge=new Vector3(pull.foot ? -forefoot.x : forefoot.x,0,forefoot.z).multiplyScalar(shoe);

  // Boundary conditions: leave the extended pop, fold to level, meet
  // the pressure strokes and plant. Leave the rest of the swing free.
  const knot=time=>Math.round((time-start)/dt);
  const constraints=new Set([0,1,2,3,knot((start+model.level)/2),knot(model.level),count-1,count]);
  for (const pulse of model.returns) {
    const t=strike+pulse.start;
    // Include approach and departure velocity for the sliding edge.
    if (pulse===pull) {
      constraints.add(knot(t)-1);
      constraints.add(knot(t+pulse.width)+1);
    }
    constraints.add(knot(t));
    constraints.add(knot(t+pulse.width/2));
    constraints.add(knot(t+pulse.width));
  }
  let prev=0;
  for (let j=0;j<=count;j++) {
    if (!constraints.has(j)) continue;
    const time=Math.round(start+j*dt), base=(j+1)*stride;
    seed(body,feet,model.at(time,frame),time);
    delta.subVectors(body.pelvis,body.center).toArray(path,base);
    delta.subVectors(body.legs[0].hip,body.pelvis).toArray(path,base+3);
    for (let i=0;i<2;i++) {
      const l=body.legs[i], k=base+6+8*i;
      y.subVectors(l.hip,l.knee).normalize();
      z.subVectors(l.knee,l.ankle).normalize();
      x.crossVectors(z,y).normalize();
      z.crossVectors(x,y);
      thighQ.setFromRotationMatrix(basis.makeBasis(x,y,z));
      thighQ.toArray(path,k);
      const prior=prev+6+8*i;
      if (j && thighQ.dot(turn.fromArray(path,prior))<0) for (let a=k;a<k+4;a++) path[a]*=-1;
      lower.copy(thighQ).multiply(turn.setFromAxisAngle(X,-l.flex));
      // Undo the ankle before measuring axial rotation about the shin.
      turn.setFromAxisAngle(Z,-l.bank);
      x.copy(X).applyQuaternion(turn).applyAxisAngle(X,l.bend).applyQuaternion(feet[i].quaternion)
        .applyQuaternion(lower.invert());
      let twist=Math.atan2(-x.z,x.x);
      if (j) twist-=2*Math.PI*Math.round((twist-path[prior+5])/(2*Math.PI));
      path[k+4]=l.flex; path[k+5]=twist; path[k+6]=l.bend; path[k+7]=l.bank;
    }
    for (let k=prev+stride;k<base;k+=stride) {
      const u=(k-prev)/(base-prev);
      for (let a=0;a<stride;a++) path[k+a]=(1-u)*path[prev+a]+u*path[base+a];
    }
    prev=base;
  }
  solveSwing(path,constraints);
  // Extrapolated end controls make the cubic pass through both the
  // release and the planted pose. Its interior stays inside angle limits.
  const last=(count+1)*stride;
  for (let i=0;i<stride;i++) {
    path[i]=2*path[stride+i]-path[2*stride+i];
    path[last+stride+i]=2*path[last+i]-path[last-stride+i];
  }
  function forward(l,foot,k) {
    l.knee.copy(Y).applyQuaternion(thighQ).multiplyScalar(-thigh).add(l.hip);
    lower.copy(thighQ).multiply(turn.setFromAxisAngle(X,-l.flex));
    l.ankle.copy(Y).applyQuaternion(lower).multiplyScalar(-shin).add(l.knee);
    foot.quaternion.copy(lower).multiply(turn.setFromAxisAngle(Y,state[k+5]))
      .multiply(turn.setFromAxisAngle(Z,l.bank)).multiply(turn.setFromAxisAngle(X,-l.bend));
    foot.position.copy(l.ankle).sub(delta.copy(ankle).applyQuaternion(foot.quaternion));
  }
  // Use the knee to change reach and swing the thigh to put the loaded
  // edge on the pressure track. The ankle angles stay in the joint frame.
  function pullEdge(l,foot,k) {
    axis.copy(X).applyQuaternion(thighQ).negate();
    x.subVectors(contact,l.hip);
    y.crossVectors(axis,delta.subVectors(contact,l.knee));
    const derivative=x.dot(y);
    if (Math.abs(derivative)>1e-6) {
      l.flex=clamp(l.flex+delta.subVectors(target,contact).dot(x)/derivative,5*rad,150*rad);
      forward(l,foot,k);
    }
    x.copy(edge).applyQuaternion(foot.quaternion).add(foot.position).sub(l.hip).normalize();
    thighQ.premultiply(turn.setFromUnitVectors(x,delta.subVectors(target,l.hip).normalize()));
    forward(l,foot,k);
  }
  // A sole edge slides continuously across the rail. Dropping an entire
  // segment as soon as one vertex clears it creates a step in knee speed.
  function separation(p) {
    return p.y-profile(p.x,p.z)-.006;
  }
  function support(l,foot,k,sign,f,guide,t) {
    const slack=1-smooth(Math.min(t-start,end-t)/45);
    let lastGap,step,goal;
    for (let pass=0;pass<7;pass++) {
      const origin=z.copy(foot.position);
      origin.y-=f.y;
      origin.applyQuaternion(inverse);
      turn.multiplyQuaternions(inverse,foot.quaternion);
      let gap=separation(origin), inside;
      for (const p of rim) {
        delta.set(sign*p.x*shoe,0,p.z*shoe).applyQuaternion(turn).add(origin);
        const onDeck=Math.abs(delta.z)<=halfWidth(delta.x);
        if (onDeck) gap=Math.min(gap,separation(delta));
        if (inside!==undefined && inside!==onDeck) {
          let a=0,b=1;
          for (let n=0;n<12;n++) {
            const mid=(a+b)/2;
            crossing.lerpVectors(previous,delta,mid);
            if ((Math.abs(crossing.z)<=halfWidth(crossing.x))===inside) a=mid;
            else b=mid;
          }
          gap=Math.min(gap,separation(crossing));
        }
        previous.copy(delta);
        inside=onDeck;
      }
      if (!pass) {
        // Take up the last 2 mm progressively instead of stopping the
        // rear ankle in a single frame when it first touches the grip.
        if (guide) goal=.00065+slack*clamp(gap-.00065,0,.010);
        else goal=gap<.0024 ? .0004+Math.max(0,gap+.0016)**2/.008 : Math.min(.034,gap);
      }
      const correction=goal-gap;
      if (Math.abs(correction)<.00001) break;
      // Use a stable lever at the ball even as contact switches sides.
      // The secant factor accounts for the actual slope at the rim.
      step=pass && Math.abs(gap-lastGap)>1e-7 ? correction*clamp(step/(gap-lastGap),.45,3) : correction;
      lastGap=gap;
      axis.copy(X).applyQuaternion(thighQ).negate();
      x.subVectors(foot.position,l.hip).cross(normal);
      const lever=y.crossVectors(axis,delta.subVectors(foot.position,l.knee)).dot(normal);
      const scale=step/(x.lengthSq()+lever*lever+1e-6);
      l.flex=clamp(l.flex+scale*lever,5*rad,150*rad);
      const angle=x.length();
      if (angle) thighQ.premultiply(turn.setFromAxisAngle(x.divideScalar(angle),scale*angle));
      forward(l,foot,k);
    }
  }
  return (out,soles,f,t)=>{
    if (t<=start || t>=end) return false;
    const u=(t-start)/dt, j=Math.floor(u), a=u-j, b=1-a;
    const w0=b**3/6,w1=(4-6*a*a+3*a**3)/6,w2=(4-6*b*b+3*b**3)/6,w3=a**3/6;
    for (let i=0;i<stride;i++) {
      const k=j*stride+i;
      state[i]=w0*path[k]+w1*path[k+stride]+w2*path[k+2*stride]+w3*path[k+3*stride];
    }
    board.set(f.qx,f.qy,f.qz,f.qw);
    inverse.copy(board).invert(); normal.copy(Y).applyQuaternion(board);
    out.center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    out.pelvis.fromArray(state).add(out.center);
    const elapsed=t-catchTime+.25;
    for (let i=0;i<2;i++) {
      const l=out.legs[i], foot=soles[i], k=6+8*i, sign=i?-1:1;
      l.hip.fromArray(state,3).setLength(sign*halfPelvis).add(out.pelvis);
      thighQ.fromArray(state,k).normalize();
      l.flex=state[k+4]; l.bend=state[k+6]; l.bank=state[k+7];
      forward(l,foot,k);
      const load=i===pull.foot ? smooth(1+Math.min(elapsed,pull.width-elapsed)/24) : 0;
      if (load) {
        const s=(ramp(elapsed)-ramp(elapsed-pull.width))/pull.width-.5;
        target.set(pull.point[0]+s*pull.slide,pull.point[1]+s*pull.rise-.018,pull.point[2]).applyQuaternion(board);
        target.y+=f.y;
        contact.copy(edge).applyQuaternion(foot.quaternion).add(foot.position);
        target.lerp(contact,1-load);
        for (let pass=0;pass<3 && contact.distanceToSquared(target)>1e-10;pass++) {
          pullEdge(l,foot,k);
          contact.copy(edge).applyQuaternion(foot.quaternion).add(foot.position);
        }
      }
      support(l,foot,k,sign,f,i!==pull.foot,t);
    }
    return true;
  };
}
