import { Line3, Quaternion, Ray, Vector3 } from 'three/webgpu';
import { poseEffort } from './actuation.js';

const X=new Vector3(1,0,0), Y=new Vector3(0,1,0), Z=new Vector3(0,0,1);
// Same leg mass fractions as the dynamics. The remaining 67.8% is
// trunk (hip midpoint to neck), head, upper arms and forearms.
// First moments include every distal segment carried by that link.
// Estimate trunk COM at 54% of the hip-to-neck span; the head mass
// follows the neck joint rotation to the PMX head pivot.
const head=.081, arms=.10, neckLoad=.497*.54+head, waistLoad=neckLoad+arms;
const thighLoad=.10/2+.0465+.0145, shinLoad=.0465/2+.0145;
const rad=Math.PI/180;
const clamp=(x,l,h)=>Math.min(h,Math.max(l,x));

// The root is not a free translation: eliminate it using the mass of
// every segment. Solve both ankle targets together in that COM frame.
export function balancePose(bind,legs) {
  const mid=bind.get('左足').clone().lerp(bind.get('右足'),.5);
  const waist=bind.get('下半身'), pivot=waist.clone().sub(mid);
  const chestMoment=bind.get('首').clone().sub(waist).multiplyScalar(neckLoad);
  const headOffset=bind.get('頭').clone().sub(bind.get('首'));
  const neckOffset=bind.get('首').clone().sub(waist);
  const sight=new Vector3(), aim=new Quaternion();
  const footOffset=bind.get('左足先EX').clone().sub(bind.get('左足首'));
  const wrist=bind.get('左手首'), elbow=bind.get('左ひじ'), shoulder=bind.get('左腕');
  const humerus=shoulder.distanceTo(elbow), forearm=elbow.distanceTo(wrist);
  const distal=forearm+wrist.distanceTo(bind.get('左中指先'));
  const foreMoment=arms/4*forearm**2/(humerus+forearm);
  const upperMoment=arms/4*(humerus+forearm)-foreMoment;
  const sockets=[shoulder,bind.get('右腕')].map(p=>p.clone().sub(waist));
  chestMoment.addScaledVector(shoulder.clone().lerp(bind.get('右腕'),.5).sub(waist),arms);
  const half=bind.get('左足').distanceTo(mid);
  const root=new Vector3(), mass=new Vector3(), delta=new Vector3();
  const spin=new Quaternion(), q=new Quaternion(), plane=new Vector3(), along=new Vector3();
  const chest=new Quaternion(), pelvis=new Quaternion(), torso=new Vector3(), waistArm=new Vector3();
  const travel=new Quaternion(), forward=new Quaternion();

  const params=[], r=new Float64Array(8), A=new Float64Array(8*9);
  function angle(low,high,weight) {
    const p={low:low*rad,high:high*rad,weight,value:0,step:0,blocked:false,axis:new Vector3(),jac:new Float64Array(8)};
    p.index=params.length;
    params.push(p);
    return p;
  }
  // Prefer opening the arms as planned. In particular, don't balance a
  // low tuck by folding both arms down through the knees.
  const swing=angle(-18,58,.3), reach=angle(-40,40,.8);
  const armPose=sockets.map(()=>({upper:new Vector3(),fore:new Vector3(),moment:new Vector3()}));
  const result={root,chest,pelvis,neck:new Quaternion(),arms:armPose};
  const tuck=angle(-18,32,1);
  // In pelvis space a flexed thigh points from -Y toward +Z. The
  // half-plane remains continuous even if the knee passes behind +Y.
  const flexLimit=new Vector3(0,Math.sin(125*rad),Math.cos(125*rad));
  const flexNormal=new Vector3(), correction=new Vector3();
  // Prefer a forward hinge over twisting or tipping the shoulders
  // away from the travel line to make up a reach error.
  const swivel=angle(-28,28,.08), open=angle(-26,26,.7);
  const hinge=angle(0,60,.26), bank=angle(-28,28,.025), hike=angle(-34,34,.55);
  const links=legs.map((rig,i)=>({rig,i,
    pitch:angle(-24,24,.22),roll:angle(-20,20,.05),bend:angle(-50,38,.08),tilt:angle(-30,30,.08),
    twist:angle(-60,60,.45),flex:angle(5,150,.08),foot:new Quaternion(),
    offset:new Vector3(),thigh:new Vector3(),shin:new Vector3(),upper:new Quaternion(),lower:new Quaternion()}));
  result.links=links;
  const trunk=[hinge,bank];
  for (const l of links) l.boot=[l.pitch,l.roll];

  function column(p,a,b,leg=-1) {
    const v=p.jac;
    for (let i=0;i<2;i++) {
      const sign=leg<0 ? (i?-1:1) : +(i===leg);
      v[3*i]=sign*a.x-b.x; v[3*i+1]=sign*a.y-b.y; v[3*i+2]=sign*a.z-b.z;
    }
  }
  function legColumn(l,p,knee=false) {
    delta.crossVectors(p.axis,l.thigh);
    mass.copy(delta).multiplyScalar(thighLoad);
    if (!knee) {
      along.crossVectors(p.axis,l.shin);
      delta.add(along); mass.addScaledVector(along,.0465/2+.0145);
    }
    column(p,delta,mass,l.i);
  }
  // Six ankle coordinates plus one active separation constraint per arm.
  function step(rows) {
    for (const p of params) p.blocked=p.low===p.high;
    for (;;) {
      A.fill(0);
      for (let i=0;i<rows;i++) { A[10*i]=.002; A[9*i+8]=-r[i]; }
      for (const p of params) {
        if (p.blocked) continue;
        const v=p.jac;
        for (let i=0;i<rows;i++) for (let j=0;j<rows;j++) A[9*i+j]+=p.weight*v[i]*v[j];
      }
      for (let i=0;i<rows;i++) for (let j=i+1;j<rows;j++) {
        const t=A[9*j+i]/A[10*i];
        for (let k=i+1;k<9;k++) A[9*j+k]-=t*A[9*i+k];
      }
      for (let i=rows-1;i>=0;i--) {
        let x=A[9*i+8];
        for (let j=i+1;j<rows;j++) x-=A[9*i+j]*A[9*j+8];
        A[9*i+8]=x/A[10*i];
      }
      let clipped=false, largest=.28;
      for (const p of params) {
        if (p.blocked) continue;
        let d=0;
        for (let j=0;j<rows;j++) d+=p.jac[j]*A[9*j+8];
        if (d>0 && p.value>=p.high || d<0 && p.value<=p.low) {
          p.blocked=true; clipped=true;
        } else {
          p.step=d*p.weight;
          largest=Math.max(largest,Math.abs(p.step));
        }
      }
      if (clipped) continue;
      for (const p of params) if (!p.blocked) p.value=clamp(p.value+.28/largest*p.step,p.low,p.high);
      return;
    }
  }
  // The arm and the leg both have to give way: in a tuck the knee
  // can approach the shoulder itself, where moving a hand has no leverage.
  const ray=new Ray(), knee=new Vector3(), ankle=new Vector3();
  const near=new Vector3(), obstacle=new Vector3(), normal=new Vector3();
  const socket=new Vector3(), hit=new Vector3();
  const steer=sockets.map(()=>[X,Y,Z].map(axis=>{
    const p=angle(-35,35,.15);
    p.axis.copy(axis);
    return p;
  }));
  const armControls=[swing,reach,...steer[0],...steer[1]];
  const mobility=armControls.map(p=>p.weight);
  function steerArm(i,upper,fore) {
    const pose=armPose[i];
    for (const p of steer[i]) q.premultiply(spin.setFromAxisAngle(p.axis,p.value));
    pose.upper.copy(upper).applyQuaternion(q);
    pose.fore.copy(fore).applyQuaternion(q);
    pose.moment.copy(pose.upper).multiplyScalar(upperMoment).addScaledVector(pose.fore,foreMoment);
  }
  const shoulderOrigin=new Vector3(), legSegment=new Line3();
  function separate(l,a,b,length,i,row) {
    let distance=Math.sqrt(ray.distanceSqToSegment(a,b,near,obstacle));
    if (near.distanceToSquared(ray.origin)>length*length) {
      ray.at(length,near);
      legSegment.set(a,b).closestPointToPoint(near,true,obstacle);
      distance=near.distanceTo(obstacle);
    }
    // Reserve 20 mm over the combined arm and lower-leg radii. Keep
    // the envelope continuous at the knee, tapering up toward the hip.
    const radius=.12+(a===knee ? 0 : .034*Math.min(1,obstacle.distanceTo(knee)/.22));
    if (distance-radius>=r[row]) return;
    r[row]=distance-radius;
    for (const p of params) p.jac[row]=0;
    normal.subVectors(near,obstacle).normalize();
    // Differentiate the signed gap at the closest pair. Common root
    // translation cancels, so no centroid term belongs in this row.
    hit.subVectors(obstacle,l.offset);
    along.crossVectors(normal,hit);
    l.pitch.jac[row]=l.pitch.axis.dot(along);
    l.roll.jac[row]=l.roll.axis.dot(along);
    l.bend.jac[row]=l.bend.axis.dot(along);
    l.tilt.jac[row]=l.tilt.axis.dot(along);
    l.twist.jac[row]=l.twist.axis.dot(along);
    if (a===knee) along.crossVectors(normal,l.thigh);
    l.flex.jac[row]=l.flex.axis.dot(along);
    along.crossVectors(socket,normal);
    hinge.jac[row]=hinge.axis.dot(along);
    bank.jac[row]=bank.axis.dot(along);
    swivel.jac[row]=along.y;
    tuck.jac[row]=tuck.axis.dot(along.crossVectors(waistArm,normal));
    along.crossVectors(hit.subVectors(waistArm,l.offset),normal);
    hike.jac[row]=hike.axis.dot(along);
    open.jac[row]=along.y;
    along.crossVectors(near.sub(shoulderOrigin),normal);
    for (const p of steer[i]) p.jac[row]=p.axis.dot(along);
  }
  function clearArm(i,row) {
    r[row]=0;
    const {upper,fore}=armPose[i];
    socket.copy(sockets[i]).applyQuaternion(chest);
    shoulderOrigin.addVectors(socket,waistArm);
    for (const l of links) {
      knee.addVectors(l.offset,l.thigh);
      ankle.addVectors(knee,l.shin);
      ray.origin.copy(shoulderOrigin);
      ray.direction=upper;
      separate(l,l.offset,knee,humerus,i,row);
      separate(l,knee,ankle,humerus,i,row);
      ray.origin.addScaledVector(upper,humerus);
      ray.direction=fore;
      separate(l,l.offset,knee,distal,i,row);
      separate(l,knee,ankle,distal,i,row);
    }
    return r[row]<-.0001;
  }
  function solve(body,soles,upper,free,ground,watch,rise,deckY,seed,out) {
    if (!seed) for (const side of steer) for (const p of side) p.value=0;
    const [left,right]=body.legs;
    delta.subVectors(left.hip,right.hip).normalize();
    const yaw=Math.atan2(-delta.z,delta.x);
    hike.value=clamp(Math.asin(delta.y),hike.low,hike.high);
    // Lean into the open chest during approach. The pelvis and both
    // feet retain their own headings throughout the turn.
    // Swing about the planned shoulder frame. A hip correction to
    // clear a knee must not whip both hands around with the pelvis.
    swing.axis.crossVectors(upper.across,upper.up);
    const facing=Math.atan2(-upper.across.z,upper.across.x);
    // As the rider stands up, release some neck twist toward the
    // shoulders' heading without copying their lean or bank.
    forward.copy(travel);
    if (rise) forward.slerp(spin.setFromAxisAngle(Y,facing),.45*rise);
    delta.copy(upper.up).applyQuaternion(spin.setFromAxisAngle(Y,-facing));
    hinge.value=clamp(Math.atan2(delta.z,delta.y),0,hinge.high);
    bank.value=clamp(Math.asin(-delta.x),bank.low,bank.high);
    tuck.value=swivel.value=open.value=swing.value=reach.value=0;
    for (const l of links) {
      const {i,foot}=l, leg=body.legs[i];
      // The unloaded knee can tuck farther than either supported squat.
      l.flex.high=(150-28*ground)*rad;
      // Heel can swing about the ball only between release and catch.
      l.roll.high=free*20*rad; l.roll.low=-l.roll.high;
      l.pitch.high=free*24*rad; l.pitch.low=-l.pitch.high;
      if (seed) continue;
      l.pitch.value=l.roll.value=0;
      foot.copy(soles[i].quaternion);
      l.flex.value=Math.min(leg.flex,l.flex.high);
      l.bend.value=clamp(leg.bend,l.bend.low,l.bend.high); l.tilt.value=-leg.bank;
      q.copy(foot).multiply(spin.setFromAxisAngle(X,l.bend.value)).multiply(spin.setFromAxisAngle(Z,l.tilt.value)).invert();
      plane.crossVectors(delta.subVectors(leg.hip,leg.knee),along.subVectors(leg.knee,leg.ankle)).applyQuaternion(q);
      l.twist.value=clamp(Math.atan2(-plane.z,plane.x),l.twist.low,l.twist.high);
    }
    if (seed) for (let i=0;i<params.length;i++) params[i].value=clamp(seed[i],params[i].low,params[i].high);
    for (let iter=0;;iter++) {
      pelvis.setFromAxisAngle(Y,yaw+open.value);
      reach.axis.copy(Y);
      q.setFromAxisAngle(swing.axis,swing.value).multiply(spin.setFromAxisAngle(Y,reach.value));
      steerArm(0,upper.left,upper.leftFore);
      q.setFromAxisAngle(swing.axis,-swing.value).multiply(spin.setFromAxisAngle(Y,-reach.value));
      steerArm(1,upper.right,upper.rightFore);
      delta.subVectors(armPose[0].moment,armPose[1].moment);
      column(swing,mass.set(0,0,0),along.crossVectors(swing.axis,delta));
      column(reach,mass,along.crossVectors(Y,delta));
      hike.axis.copy(Z).applyQuaternion(pelvis);
      pelvis.multiply(spin.setFromAxisAngle(Z,hike.value));
      tuck.axis.copy(X).applyQuaternion(pelvis);
      pelvis.multiply(spin.setFromAxisAngle(X,tuck.value));
      // Retain the solved swivel about world Y: a tucked knee can
      // reach the shoulder itself, where steering the arm has no effect.
      chest.setFromAxisAngle(Y,facing+swivel.value);
      hinge.axis.copy(X).applyQuaternion(chest);
      chest.multiply(spin.setFromAxisAngle(X,hinge.value));
      bank.axis.copy(Z).applyQuaternion(chest);
      chest.multiply(spin.setFromAxisAngle(Z,bank.value));
      waistArm.copy(pivot).applyQuaternion(pelvis);
      torso.copy(chestMoment).applyQuaternion(chest);
      root.copy(body.center).addScaledVector(waistArm,-waistLoad).sub(torso);
      for (const l of links) {
        const {i,rig,lower,upper,shin,thigh,offset}=l;
        offset.copy(X).applyQuaternion(pelvis).multiplyScalar(i?-half:half);
        l.pitch.axis.copy(X).applyQuaternion(soles[i].quaternion);
        l.foot.copy(soles[i].quaternion).multiply(spin.setFromAxisAngle(X,l.pitch.value));
        l.roll.axis.copy(Z).applyQuaternion(l.foot);
        l.foot.multiply(spin.setFromAxisAngle(Z,l.roll.value));
        rig.ankle.copy(rig.offset).applyQuaternion(l.foot).add(soles[i].position);
        delta.copy(footOffset); if (i) delta.x*=-1;
        root.addScaledVector(delta.applyQuaternion(l.foot),-.0145/2);
        lower.copy(l.foot);
        l.bend.axis.copy(X).applyQuaternion(lower);
        lower.multiply(spin.setFromAxisAngle(X,l.bend.value));
        l.tilt.axis.copy(Z).applyQuaternion(lower);
        lower.multiply(spin.setFromAxisAngle(Z,l.tilt.value));
        l.twist.axis.copy(Y).applyQuaternion(lower);
        lower.multiply(spin.setFromAxisAngle(Y,l.twist.value));
        l.flex.axis.copy(X).applyQuaternion(lower).negate();
        upper.copy(lower).multiply(spin.setFromAxisAngle(X,-l.flex.value));
        shin.copy(Y).applyQuaternion(lower).multiplyScalar(-rig.lower);
        thigh.copy(Y).applyQuaternion(upper).multiplyScalar(-rig.upper);
        root.addScaledVector(thigh,-thighLoad).addScaledVector(shin,-shinLoad);
      }
      root.sub(armPose[0].moment).sub(armPose[1].moment);
      if (watch) {
        // The board center is (0,deckY,0) in the tracking frame. Look
        // from the neck, not the COM. Follow translation, never deck spin.
        sight.set(0,deckY,0).sub(root).sub(waistArm).sub(delta.copy(neckOffset).applyQuaternion(chest)).normalize();
        aim.setFromUnitVectors(delta.copy(Z).applyQuaternion(chest),sight).multiply(chest);
        aim.slerp(forward,1-watch);
      } else aim.copy(forward);
      // Share the turn equally between neck and head, at most 40° each.
      const angle=chest.angleTo(aim);
      result.neck.copy(chest).slerp(aim,angle>80*rad ? 40*rad/angle : .5);
      root.addScaledVector(delta.copy(headOffset).applyQuaternion(result.neck),-head);
      let error=0;
      for (const l of links) {
        delta.copy(root).add(l.offset).add(l.thigh).add(l.shin).sub(l.rig.ankle);
        delta.toArray(r,3*l.i);
        error+=delta.lengthSq();
      }
      let rows=6;
      // Establish the airborne bend plane before resolving collisions.
      // An unseeded free knee can otherwise fold across the other leg.
      // Reserve the last iterations for foot contacts and mass balance.
      if (iter<96 && (seed || !free && iter>2)) {
        if (clearArm(0,rows)) rows++;
        if (clearArm(1,rows)) rows++;
      }
      if ((rows===6 && error<1e-9) || iter===144) {
        if (out) for (let i=0;i<params.length;i++) out[i]=params[i].value;
        return result;
      }
      for (const p of trunk) column(p,delta.set(0,0,0),mass.crossVectors(p.axis,torso));
      column(tuck,delta.set(0,0,0),mass.crossVectors(tuck.axis,waistArm).multiplyScalar(waistLoad));
      column(swivel,delta.set(0,0,0),mass.crossVectors(Y,torso));
      column(open,delta.crossVectors(Y,links[0].offset),mass.crossVectors(Y,waistArm).multiplyScalar(waistLoad));
      column(hike,delta.crossVectors(hike.axis,links[0].offset),mass.crossVectors(hike.axis,waistArm).multiplyScalar(waistLoad));
      for (const l of links) {
        for (const p of l.boot) {
          legColumn(l,p);
          along.crossVectors(p.axis,delta.copy(l.rig.offset).applyQuaternion(l.foot));
          p.jac[3*l.i]-=along.x; p.jac[3*l.i+1]-=along.y; p.jac[3*l.i+2]-=along.z;
        }
        legColumn(l,l.bend); legColumn(l,l.tilt); legColumn(l,l.twist); legColumn(l,l.flex,true);
      }
      for (let i=0;i<2;i++) for (const p of steer[i]) {
        mass.crossVectors(p.axis,armPose[i].moment);
        column(p,delta.set(0,0,0),mass);
      }
      step(rows);
    }
  }

  // Project a smoothed trajectory, not the previous displayed pose. A seek
  // gets the same bend plane as playback, and the projection at display
  // time preserves the mass and contacts even between the 8 ms knots.
  return (model,armMotion)=>{
    travel.setFromAxisAngle(Y,model.direction*Math.PI/2);
    const dt=8, last=Math.ceil(model.finish/dt), n=params.length;
    const frame={}, feet=legs.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
    const seed=new Float64Array(n);
    let path=new Float64Array((last+1)*n), next=new Float64Array(path.length);
    // On a continuous grip stroke the knee must track the rolling shoe.
    // Prefer moving the hips early over winding the shin to its stop and
    // forcing the pelvis to turn abruptly when both contacts lock.
    for (const l of links) l.twist.weight=model.drag ? .012 : .45;
    const ground=t=>clamp(Math.max((model.snap-t)/100,(t-model.land)/70),0,1);
    // Keep the obstacle in view on approach. As the board comes up,
    // let the head cover most of the angle and the eyes do the rest.
    const focus=Math.min(model.obstacle.time,(model.release+model.land)/2);
    const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
    const meet=model.catchTime??model.land;
    // A dragged foot settles progressively onto its edge. Close the
    // remaining pivot freedom with zero rate at the start of the pull.
    const free=t=>clamp(Math.min((t-model.release)/65,
      model.drag ? ease((meet-t)/90) : (meet-t)/30),0,1);
    const {landing}=model;
    function poseAt(t,body,soles,seed,out,deckY) {
      const rise=landing ? ease((t-landing.rolling)/landing.rise) : 0;
      const watch=.81*ease((t-model.snap)/Math.max(1,focus-model.snap))*(1-rise);
      if (watch && deckY===undefined) deckY=model.at(t,frame).y;
      return solve(body,soles,armMotion(t,body),free(t),ground(t),watch,rise,deckY,seed,out);
    }
    const effort=poseEffort(model,dt,footOffset);
    // Propagate the reach required at a straight knee back into the
    // approach and forward into recovery. Limit ankle changes in both
    // axes together. The final contact projection has priority over
    // these rates: the skin is not the hard feasibility test in Legs.
    function slew(start,step) {
      for (let i=start+step;i>=0 && i<=last;i+=step) {
        const prev=(i-step)*n, curr=i*n;
        // Anticipate a high reach instead of throwing both hands up
        // in the single frame in which the legs straighten.
        path[curr+swing.index]=Math.max(path[curr+swing.index],path[prev+swing.index]-dt*.006);
        for (const l of links) {
          const dk=dt*.001*model.settings.kneeSpeed;
          path[curr+l.flex.index]=Math.min(path[curr+l.flex.index],path[prev+l.flex.index]+dk);
          const x=l.bend.index, y=l.tilt.index;
          const dx=path[curr+x]-path[prev+x], dy=path[curr+y]-path[prev+y];
          const distance=Math.hypot(dx,dy), da=dt*.001*model.settings.ankleSpeed;
          if (distance>da) {
            path[curr+x]=path[prev+x]+dx*da/distance;
            path[curr+y]=path[prev+y]+dy*da/distance;
          }
        }
      }
    }
    // First find room for the hands, then resist fast local corrections
    // to the smoothed arm sweep while projecting the contacts again.
    const effortPasses=4, passes=7;
    for (let pass=0;pass<passes;pass++) {
      const refining=pass>=effortPasses;
      for (let i=0;i<armControls.length;i++) armControls[i].weight=mobility[i]*(refining ? .025 : 1);
      if (pass>1) { slew(0,1); slew(last,-1); }
      const radius=pass>2 ? 3 : 6;
      for (let i=0;i<=last;i++) {
        const t=Math.min(i*dt,model.finish);
        const body=model.poseAt(feet,model.at(t,frame),t);
        if (pass) {
          seed.fill(0);
          for (let j=i-radius;j<=i+radius;j++) {
            const start=clamp(j,0,last)*n;
            for (let k=0;k<n;k++) seed[k]+=path[start+k]/(2*radius+1);
          }
        }
        const knot=next.subarray(i*n,(i+1)*n);
        const pose=poseAt(t,body,feet,pass ? seed : null,knot,frame.y);
        if (pass===passes-1) continue;
        // Reducing abduction alone can drop the raised hip so far that
        // the femur folds back past the spine. Turn the pelvis out of
        // both violations together, then reproject the contacts and COM.
        flexNormal.copy(flexLimit).applyQuaternion(pelvis);
        correction.set(0,0,0);
        for (const l of links) {
          const abduction=Math.asin(clamp(l.offset.dot(l.thigh)/(half*l.rig.upper),-1,1));
          if (abduction>45*rad) correction.addScaledVector(
            delta.crossVectors(l.thigh,l.offset).normalize(),abduction-45*rad);
          // As with arm clearance, establish the bend plane first.
          const excess=l.thigh.dot(flexNormal)/l.rig.upper;
          if (pass && excess>0) correction.addScaledVector(
            delta.crossVectors(l.thigh,flexNormal).normalize(),Math.asin(Math.min(1,excess)));
        }
        knot[open.index]+=correction.y;
        knot[hike.index]+=correction.dot(hike.axis);
        knot[tuck.index]+=correction.dot(tuck.axis);
        if (pass && !refining && t===i*dt) effort(pose,frame,i,next,(i-1)*n);
      }
      const previous=path; path=next; next=previous;
    }
    return (body,soles,time)=>{
      const s=Math.min(time/dt,last), i=Math.floor(s), j=Math.min(last,i+1);
      for (let k=0;k<n;k++) seed[k]=path[i*n+k]*(1-s+i)+path[j*n+k]*(s-i);
      return poseAt(time,body,soles,seed);
    };
  };
}
