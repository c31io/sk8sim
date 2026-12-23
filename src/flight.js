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
function bounded(channel,value) {
  if (channel<6) return value;
  switch ((channel-6)%8) {
    case 4: return clamp(value,5*rad,150*rad);
    case 6: return clamp(value,-50*rad,38*rad);
    case 7: return clamp(value,-30*rad,30*rad);
    default: return value;
  }
}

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
        const value=bounded(k-base,(neighbors+weight*prior[k])/(6+weight));
        residual=Math.max(residual,Math.abs(value-path[k]));
        path[k]=value;
      }
    }
    if (residual<1e-7) break;
  }
}

function planInterval(start,end,model,grips,seed,body,feet) {
  const {strike,trick}=model;
  const pull=model.drag && model.returns[0];
  const frame={}, basis=new Matrix4(), thighQ=new Quaternion(), lower=new Quaternion(), turn=new Quaternion();
  const x=vec(), y=vec(), z=vec(), delta=vec();
  const spacing=pull ? pull.width/2 : !trick ? 20 : 10;
  const count=Math.max(3,Math.ceil((end-start)/spacing)), dt=(end-start)/count;
  const path=new Float64Array(stride*(count+3));
  const knot=time=>Math.round((time-start)/dt);
  const constraints=new Set([0,1,2,3,count-1,count]);
  if (pull) {
    constraints.add(knot((start+model.level)/2));
    constraints.add(knot(model.level));
    for (const pulse of model.returns) {
      const t=strike+pulse.start;
      if (pulse===pull) {
        constraints.add(knot(t)-1);
        constraints.add(knot(t+pulse.width)+1);
      }
      constraints.add(knot(t));
      constraints.add(knot(t+pulse.width/2));
      constraints.add(knot(t+pulse.width));
    }
  } else {
    // More resolution at the scoop/flick and at the two distinct catches.
    for (const g of grips) {
      for (const fraction of [.24,.4,.5,.7]) constraints.add(knot(g.free+fraction*(g.meet-g.free)));
      for (const offset of [-1,0,1]) constraints.add(knot(g.free)+offset);
      for (const offset of [-60,-40,-30,-20,-10,0]) constraints.add(knot(g.meet+offset));
    }
    for (let j=4;j<count-1;j+=2) constraints.add(j);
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
  return {start,end,path,dt,count};
}

// An impact can change the velocity of the contacting leg, not jerk the
// other knee. Match the pelvis and free limb tangents at a support change.
// Adjacent intervals can represent the same rotation with opposite signs.
function joinSwing(before,after,grips) {
  const a=before.path, b=after.path, last=(before.count+1)*stride;
  for (let part=-1;part<2;part++) {
    const g=grips[part];
    if (g && (after.start<=g.free+1 || after.start>=g.meet)) continue;
    const offset=part<0 ? 0 : 6+8*part;
    let dot=0;
    if (g) for (let j=offset;j<offset+4;j++) dot+=a[last+j]*b[stride+j];
    for (let j=offset;j<offset+(g ? 8 : 6);j++) {
      const sign=dot<0 && j<offset+4 ? -1 : 1;
      const left=last+j, right=stride+j;
      const velocity=(a[left]-a[left-stride]+sign*(b[right+stride]-b[right]))/(before.dt+after.dt);
      a[left-stride]=bounded(j,a[left]-velocity*before.dt);
      b[right+stride]=bounded(j,b[right]+velocity*sign*after.dt);
      a[left+stride]=2*a[left]-a[left-stride];
      b[right-stride]=2*b[right]-b[right+stride];
    }
  }
}

export function planFlight(model,grips,seed,constrain,body,feet) {
  const {strike,catchTime,settings:{shoe},trick}=model;
  const pull=model.drag && model.returns[0];
  const shove=trick>=4;
  const start=Math.floor(Math.min(grips[0].free,grips[1].free));
  const end=Math.max(grips[0].meet,grips[1].meet);
  if (end<=start) return null;
  const landed=grips.every(g=>g.seat);
  const leave=Math.max(grips[0].free,grips[1].free);
  // A change of support is a hard boundary, not a soft prior. A spline
  // straddling impact would average the incoming swing and loaded stance.
  const cuts=new Set([start,end]);
  for (const g of grips) {
    for (const t of [Math.round(strike),pull ? Math.ceil(g.free) : Math.floor(g.free),g.meet]) {
      if (t>start && t<end) cuts.add(t);
    }
  }
  const ordered=[...cuts].sort((a,b)=>a-b), intervals=[];
  for (let j=1;j<ordered.length;j++) {
    intervals.push(planInterval(ordered[j-1],ordered[j],model,grips,seed,body,feet));
    // The popping leg itself reverses at the ground strike. Averaging
    // its approach with the rebound would drag the toe through the kick.
    if (j>1 && ordered[j-1]!==Math.round(strike)) joinSwing(intervals[j-2],intervals[j-1],grips);
  }

  const state=new Float64Array(stride);
  const thighQ=new Quaternion(), lower=new Quaternion(), turn=new Quaternion();
  const x=vec(), y=vec(), z=vec(), delta=vec(), axis=vec(), contact=vec(), target=vec();
  const ankle=new Vector3(0,.075,-.35*shoe);
  const board=new Quaternion(), inverse=new Quaternion(), normal=vec();
  const previous=vec(), crossing=vec();
  const edge=pull && new Vector3(pull.foot ? -forefoot.x : forefoot.x,0,forefoot.z).multiplyScalar(shoe);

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
  function rimGap(foot,sign,f) {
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
    return gap;
  }
  function support(l,foot,k,sign,f,guide,t) {
    const slack=1-smooth(Math.min(t-Math.ceil(leave),end-t)/45);
    let lastGap,step,goal;
    for (let pass=0;pass<7;pass++) {
      const gap=rimGap(foot,sign,f);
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
  // A second pressure interval cannot act through the middle of a
  // tipped-up shoe. Roll onto the local grip tangent, keeping the foot's
  // heading and knee plane. Support the flat pad on the concave's rim.
  const pad=new Quaternion(), slope=vec(), toe=vec(), padPivot=vec().set(0,0,.264*shoe);
  const guide=model.pulses.find(p=>p.strike && p.foot===model.lead);
  const pads=pull ? [...model.pulses,...model.returns].filter(p=>p.strike && p!==pull && p!==guide) : [];
  function seatPad(l,foot,i,f,t,p) {
    const elapsed=t-strike-p.start+.25;
    const after=Math.max(1,Math.min(75,end-strike-p.start-p.width));
    const before=Math.max(1,Math.min(85,strike+p.start-grips[i].free));
    const weight=smooth(1+Math.min(elapsed,p.width-elapsed)/(elapsed<0 ? before : after));
    if (!weight) return;
    const s=(ramp(elapsed)-ramp(elapsed-p.width))/p.width-.5;
    const px=p.point[0]+s*p.slide, pz=p.point[2];
    const dx=(profile(px+.045,pz)-profile(px-.045,pz))/.09;
    slope.set(-dx,1,0).normalize();
    pad.multiplyQuaternions(inverse,foot.quaternion);
    pad.premultiply(turn.setFromUnitVectors(toe.copy(Y).applyQuaternion(pad),slope));
    pad.multiply(turn.setFromAxisAngle(X,.24)).premultiply(board);
    target.set(px,.006+profile(px,pz),pz).applyQuaternion(board);
    target.y+=f.y;
    target.sub(toe.copy(padPivot).applyQuaternion(pad));
    foot.position.lerp(target,weight);
    foot.quaternion.slerp(pad,weight);
    const gap=rimGap(foot,i ? -1 : 1,f);
    // Only the guiding edge stays against the board while unloaded.
    // Let a free rear shoe lift out with the same blend it came in on.
    const settle=i ? 0 : smooth((end-t)/35);
    foot.position.addScaledVector(normal,(.0007-gap)*(gap>.0007 ? settle : 1));
    // An ankle stop can rotate the far rim through the grip even if
    // the pad stays put. Restore clearance and joint closure together.
    for (let pass=0;pass<5;pass++) {
      constrain(l,foot,i,padPivot,0);
      if (pass===4) break;
      const clearance=rimGap(foot,i ? -1 : 1,f);
      if (clearance>=.0006) break;
      foot.position.addScaledVector(normal,.0007-clearance);
    }
  }
  // While one limb is free, constrain only the other limb's loaded
  // pivot. On approach, align above the grip without planting early.
  const grip={position:vec(),quaternion:new Quaternion()}, pivot=vec();
  function intercept(l,foot,i,f,t) {
    const g=grips[i];
    if (t<=g.free) {
      g.anchor.set(0,0,0);
      g.launch(grip,f,t);
      delta.copy(g.anchor).applyQuaternion(grip.quaternion).add(grip.position);
      foot.position.copy(delta).sub(x.copy(g.anchor).applyQuaternion(foot.quaternion));
      constrain(l,foot,i,g.anchor,g.kick && t>=strike && model.settings.spinScale>=1 ? 1 : 0);
      return;
    }
    if (!g.seat || pull) return;
    const left=g.meet-t;
    const align=left<=0 ? 1 : shove ? smooth((55-left)/25) : !trick ? smooth((90-left)/50) : 0;
    if (align) {
      g.seat(grip,f,Math.max(t,g.meet));
      if (left>0) {
        // Preserve the swing height along the deck normal. World Y
        // would creep across the grip on a leaning or pitching deck.
        const height=delta.subVectors(foot.position,grip.position).dot(normal);
        grip.position.addScaledVector(normal,height);
        foot.position.lerp(grip.position,align);
        if (shove) foot.quaternion.slerp(grip.quaternion,align);
      } else {
        foot.position.copy(grip.position);
        foot.quaternion.copy(grip.quaternion);
      }
      constrain(l,foot,i,pivot,0);
    }
  }
  return (out,soles,f,t)=>{
    if (t<=start || (landed && t>=end)) return false;
    let index=0;
    while (index+1<intervals.length && intervals[index].end<=t) index++;
    const {path,dt,start:from,count}=intervals[index];
    const u=Math.min(count,(t-from)/dt), j=Math.min(count-1,Math.floor(u)), a=u-j, b=1-a;
    const w0=b**3/6,w1=(4-6*a*a+3*a**3)/6,w2=(4-6*b*b+3*b**3)/6,w3=a**3/6;
    for (let i=0;i<stride;i++) {
      const k=j*stride+i;
      state[i]=w0*path[k]+w1*path[k+stride]+w2*path[k+2*stride]+w3*path[k+3*stride];
    }
    if (pull || shove || !trick) {
      board.set(f.qx,f.qy,f.qz,f.qw);
      normal.copy(Y).applyQuaternion(board);
      if (pull) inverse.copy(board).invert();
    }
    out.center.set(f.riderX-f.x,f.riderY,f.riderZ-f.z);
    out.pelvis.fromArray(state).add(out.center);
    const elapsed=t-catchTime+.25;
    for (let i=0;i<2;i++) {
      const l=out.legs[i], foot=soles[i], k=6+8*i, sign=i?-1:1;
      l.hip.fromArray(state,3).setLength(sign*halfPelvis).add(out.pelvis);
      thighQ.fromArray(state,k).normalize();
      l.flex=state[k+4]; l.bend=state[k+6]; l.bank=state[k+7];
      const g=grips[i];
      if (g.kick && t>=strike && model.settings.spinScale>=1 && t<=g.free+.25*(g.meet-g.free)) l.bend=-50*rad;
      forward(l,foot,k);
      if (!pull || t<=leave) {
        intercept(l,foot,i,f,t);
        // The other foot may still be launching while this one is
        // already approaching an independently discovered contact.
        if (pull && t>g.free) for (const p of pads) if (i===p.foot) seatPad(l,foot,i,f,t,p);
        continue;
      }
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
      for (const p of pads) if (i===p.foot) seatPad(l,foot,i,f,t,p);
    }
    return true;
  };
}
