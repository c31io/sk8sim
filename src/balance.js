import { Line3, Quaternion, Ray, Vector3 } from 'three/webgpu';
import { poseEffort } from './actuation.js';
import { trajectory } from './trajectory.js';
import { centroidConstraint } from './centroid.js';
import { contactPaths } from './contacts.js';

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
  const clavicles=['左','右'].map((side,i)=>sockets[i].clone().sub(bind.get(side+'肩').clone().sub(waist)));
  const half=bind.get('左足').distanceTo(mid);
  const root=new Vector3(), mass=new Vector3(), delta=new Vector3();
  const spin=new Quaternion(), q=new Quaternion(), plane=new Vector3(), along=new Vector3();
  const chest=new Quaternion(), pelvis=new Quaternion(), torso=new Vector3(), waistArm=new Vector3();
  const travel=new Quaternion(), forward=new Quaternion(), sightFrame=new Quaternion();
  let contacts;

  // Two ankle positions, two arm/leg and two arm/head gaps, two hip
  // and two shoulder envelopes, two pop lever components, knee separation,
  // two rail clearances, two knee tracking rows, four free-sole tilt
  // components and up to four style rows. The pop and recovery rows
  // cannot be active together.
  const size=30, stride=size+1;
  const params=[], r=new Float64Array(size), A=new Float64Array(size*stride);
  let plan,pass,overhead,refining=false;
  let extension=0,bone=0,coordination=0,ollie=false,flip=false,pointToe=0;
  let kick,kickWidth,shove,ready,braced,flick,followThrough;
  function variable(low,high,weight) {
    const p={low,high,weight,value:0,step:0,blocked:false,axis:new Vector3(),jac:new Float64Array(size)};
    p.index=params.length;
    params.push(p);
    return p;
  }
  const angle=(lo,hi,weight)=>variable(lo*rad,hi*rad,weight);
  // Prefer opening the arms as planned. In particular, don't balance a
  // low tuck by folding both arms down through the knees.
  const swing=angle(-18,58,.12), reach=angle(-40,40,.8);
  const steer=sockets.map(()=>[X,Y,Z].map(axis=>{
    const p=angle(-35,35,.08);
    p.axis.copy(axis);
    return p;
  }));
  const armPose=sockets.map((_,i)=>({upper:new Vector3(),fore:new Vector3(),moment:new Vector3(),
    socket:new Vector3(),lever:new Vector3(),clavicle:new Quaternion(),side:i ? -1 : 1,
    swing:{index:swing.index,axis:new Vector3()},reach:{index:reach.index,axis:new Vector3()},
    raise:angle(-12,45,.24),retract:angle(-35,42,.24)}));
  const result={root,chest,pelvis,neck:new Quaternion(),arms:armPose,waistArm,humerus,forearm,neckOffset,headOffset};
  const tuck=angle(-18,32,.09);
  // Prefer a forward hinge over twisting or tipping the shoulders
  // away from the travel line to make up a reach error.
  const swivel=angle(-28,28,.22), open=angle(-26,26,.06);
  const hinge=angle(0,60,.08), bank=angle(-28,28,.025), hike=angle(-34,34,.05);
  const links=legs.map((rig,i)=>({rig,i,
    toe:angle(-35,35,.33),pitch:angle(-38,38,.5),roll:angle(-30,30,.2),
    bend:angle(-50,38,.35),tilt:angle(-30,30,.08),
    twist:angle(-60,60,.18),flex:angle(5,150,.5),foot:new Quaternion(),
    offset:new Vector3(),thigh:new Vector3(),shin:new Vector3(),upper:new Quaternion(),lower:new Quaternion(),
    freedom:0,ball:new Vector3(),lever:new Vector3()}));
  result.links=links;
  const trunk=[hinge,bank];
  for (const l of links) {
    l.boot=[l.toe,l.pitch,l.roll];
    l.chain=[...l.boot,l.bend,l.tilt,l.twist,l.flex];
  }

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
  // Pelvis-relative Rx(-flexion) Rz(abduction) Ry(axial rotation).
  // A rounded range box: excursions beyond the comfortable ranges share
  // one squared budget. The extremes are modelling assumptions in degrees,
  // not three independent stops achievable simultaneously.
  const hipFrame=new Quaternion(), thighY=new Vector3(), thighX=new Vector3();
  const pole=new Vector3(), gradient=new Vector3();
  function hipLimit(l,row) {
    hipFrame.copy(pelvis).invert().multiply(l.upper);
    thighY.copy(Y).applyQuaternion(hipFrame);
    thighX.copy(X).applyQuaternion(hipFrame);
    const side=l.i ? -1 : 1;
    const cos=Math.max(.001,Math.hypot(thighY.y,thighY.z));
    const c=thighY.y/cos, s=-thighY.z/cos;
    pole.set(0,s,c);
    let f=Math.atan2(s,c);
    if (f< -Math.PI/2) f+=2*Math.PI;
    const a=Math.atan2(-thighY.x,cos)*side;
    const t=Math.atan2(-pole.dot(thighX),thighX.x/cos)*side;
    const df=(f-clamp(f,-10*rad,110*rad))/(25*rad);
    const da=(a-clamp(a,-15*rad,35*rad))/(20*rad);
    const dt=(t-clamp(t,-32*rad,40*rad))/(25*rad);
    const length=Math.sqrt(df*df+da*da+dt*dt);
    // Leave a small angular reserve for sub-knot contact correction.
    const limit=plan ? 1 : 1.2;
    if (length<=limit+.001) return false;
    // Inverse angular Jacobian. Flexion and axial rotation cease to
    // be orthogonal once the femur swings laterally.
    const x=-df/(25*rad), z=side*da/(20*rad);
    const y=(side*dt/(25*rad)-x*thighY.x)/cos;
    gradient.set(x,c*y+s*z,-s*y+c*z).applyQuaternion(pelvis);
    const scale=(plan && shove ? 1.4 : plan && ollie ? 1 : .22)/gradient.length();
    r[row]=(length-limit)*length*scale;
    gradient.multiplyScalar(scale);
    for (const p of params) p.jac[row]=0;
    for (const p of l.chain) p.jac[row]=p.axis.dot(gradient);
    open.jac[row]=-gradient.y;
    hike.jac[row]=-hike.axis.dot(gradient);
    tuck.jac[row]=-tuck.axis.dot(gradient);
    return true;
  }
  function step(rows,damping) {
    // Closure at a single instant must preserve the shoe trajectory
    // chosen across knots, rather than moving the ball to hide IK error.
    for (const p of params) p.blocked=p.spatial || p.low===p.high;
    for (;;) {
      A.fill(0);
      for (let i=0;i<rows;i++) { A[(stride+1)*i]=damping; A[stride*i+size]=-r[i]; }
      for (const p of params) {
        if (p.blocked) continue;
        const v=p.jac;
        for (let i=0;i<rows;i++) for (let j=0;j<rows;j++) A[stride*i+j]+=p.weight*v[i]*v[j];
      }
      for (let i=0;i<rows;i++) for (let j=i+1;j<rows;j++) {
        const t=A[stride*j+i]/A[(stride+1)*i];
        for (let k=i+1;k<stride;k++) A[stride*j+k]-=t*A[stride*i+k];
      }
      for (let i=rows-1;i>=0;i--) {
        let x=A[stride*i+size];
        for (let j=i+1;j<rows;j++) x-=A[stride*i+j]*A[stride*j+size];
        A[stride*i+size]=x/A[(stride+1)*i];
      }
      let clipped=false, largest=.28;
      for (const p of params) {
        if (p.blocked) continue;
        let d=0;
        for (let j=0;j<rows;j++) d+=p.jac[j]*A[stride*j+size];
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
  const armControls=[swing,reach,...steer[0],...steer[1]];
  const mobility=armControls.map(p=>p.weight);
  function steerArm(i,upper,fore) {
    const pose=armPose[i];
    if (plan) {
      pose.swing.axis.copy(swing.axis).multiplyScalar(pose.side);
      pose.reach.axis.copy(Y).applyQuaternion(q).multiplyScalar(pose.side);
    }
    for (let j=0;j<3;j++) {
      const p=steer[i][j];
      p.axis.set(0,0,0).setComponent(j,1);
      spin.setFromAxisAngle(p.axis,p.value);
      q.premultiply(spin);
      if (plan) {
        pose.swing.axis.applyQuaternion(spin);
        pose.reach.axis.applyQuaternion(spin);
        for (let k=0;k<j;k++) steer[i][k].axis.applyQuaternion(spin);
      }
    }
    pose.upper.copy(upper).applyQuaternion(q);
    pose.fore.copy(fore).applyQuaternion(q);
    pose.moment.copy(pose.upper).multiplyScalar(upperMoment).addScaledVector(pose.fore,foreMoment);
  }
  // Rotate the actual PMX collarbones. Moving the arm alone has no
  // leverage if the contact is at the shoulder socket.
  function collar(i) {
    const {socket,lever,clavicle,raise,retract,side}=armPose[i];
    clavicle.setFromAxisAngle(Z,side*raise.value);
    raise.axis.copy(Z).multiplyScalar(side).applyQuaternion(chest);
    retract.axis.copy(Y).multiplyScalar(side).applyQuaternion(clavicle).applyQuaternion(chest);
    clavicle.multiply(spin.setFromAxisAngle(Y,side*retract.value));
    lever.copy(clavicles[i]).applyQuaternion(clavicle).applyQuaternion(chest);
    socket.subVectors(sockets[i],clavicles[i]).applyQuaternion(chest).add(lever);
    torso.addScaledVector(socket,arms/2);
    column(raise,delta.set(0,0,0),mass.crossVectors(raise.axis,lever).multiplyScalar(arms/2));
    column(retract,delta.set(0,0,0),mass.crossVectors(retract.axis,lever).multiplyScalar(arms/2));
  }

  const shoulderOrigin=new Vector3(), legSegment=new Line3();
  function separate(l,a,b,length,i,row) {
    let distance=Math.sqrt(ray.distanceSqToSegment(a,b,near,obstacle));
    if (near.distanceToSquared(ray.origin)>length*length) {
      ray.at(length,near);
      legSegment.set(a,b).closestPointToPoint(near,true,obstacle);
      distance=near.distanceTo(obstacle);
    }
    // The forearm ray ends at an extended fingertip. Leave room for
    // the wrist to bend and fingers to curl toward the leg in recovery.
    const reserve=near.distanceToSquared(shoulderOrigin)<.16 ? (plan ? .018 : .009) : .035;
    const radius=.10+reserve+(a===knee ? 0 : .034*Math.min(1,obstacle.distanceTo(knee)/.22));
    // In the raised-arm branch keep the upper arm on the same side
    // of a passing knee. Evaluate both routes with actual distances.
    const above=overhead && plan && length===humerus;
    if (above) distance=near.y-obstacle.y;
    if (distance-radius>=r[row]) return;
    r[row]=distance-radius;
    for (const p of params) p.jac[row]=0;
    if (above) normal.copy(Y);
    else normal.subVectors(near,obstacle).normalize();
    // Differentiate the signed gap at the closest pair. Common root
    // translation cancels, so no centroid term belongs in this row.
    hit.subVectors(obstacle,l.offset);
    along.crossVectors(normal,hit);
    for (const p of l.chain) {
      if (p===l.flex && a===knee) along.crossVectors(normal,l.thigh);
      p.jac[row]=p.axis.dot(along);
    }
    const {raise,retract,lever}=armPose[i];
    along.crossVectors(lever,normal);
    raise.jac[row]=raise.axis.dot(along);
    retract.jac[row]=retract.axis.dot(along);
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
    socket.copy(armPose[i].socket);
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
  // Bound wrist height relative to each shoulder, not hand positions in
  // space. The elbows and the direction of opening remain free to balance
  // the angular impulse. Use the same moving frame as the arm speed cost.
  let lowArm, highArm, openingWeight;
  function liftArms(row) {
    for (let i=0;i<2;i++) {
      const arm=armPose[i];
      hit.copy(arm.upper).multiplyScalar(humerus).addScaledVector(arm.fore,forearm);
      const gap=hit.y-clamp(hit.y,lowArm,highArm);
      if (!gap) continue;
      for (const p of params) p.jac[row]=0;
      along.crossVectors(hit,Y);
      swing.jac[row]=arm.swing.axis.dot(along);
      reach.jac[row]=arm.reach.axis.dot(along);
      for (const p of steer[i]) p.jac[row]=p.axis.dot(along);
      r[row]=gap;
      scaleRows(row,row+1,openingWeight);
      row++;
    }
    return row;
  }

  // Work relative to the waist: translating the rider cannot resolve a
  // self-collision. The PMX head pivots below the skull centre and shares
  // its turn equally with the neck (head = neck * inverse(chest) * neck).
  const skull=new Vector3(), spine=new Vector3(), cranium=new Vector3();
  function avoidHead(row) {
    spine.copy(neckOffset).applyQuaternion(chest);
    cranium.copy(headOffset).applyQuaternion(result.neck);
    skull.set(0,.028,0).applyQuaternion(result.neck).applyQuaternion(q.copy(chest).invert())
      .applyQuaternion(result.neck).add(cranium).add(spine);
    for (let i=0;i<2;i++) {
      const arm=armPose[i];
      hit.subVectors(arm.socket,skull);
      near.copy(hit).addScaledVector(arm.upper,clamp(-hit.dot(arm.upper),0,humerus));
      obstacle.copy(hit).addScaledVector(arm.upper,humerus);
      obstacle.addScaledVector(arm.fore,clamp(-obstacle.dot(arm.fore),0,distal));
      if (obstacle.lengthSq()<near.lengthSq()) near.copy(obstacle);
      // 96 mm cranium + 44 mm arm, with 10 mm of planning clearance.
      const gap=near.length()-.15;
      if (gap>=0) continue;
      normal.copy(near).normalize();
      for (const p of params) p.jac[row]=0;
      along.crossVectors(near.sub(hit),normal);
      swing.jac[row]=arm.swing.axis.dot(along);
      reach.jac[row]=arm.reach.axis.dot(along);
      for (const p of steer[i]) p.jac[row]=p.axis.dot(along);
      // At the socket the arm has zero leverage. Move the collarbone
      // and account for the neck following half the chest rotation.
      along.crossVectors(arm.lever,normal);
      arm.raise.jac[row]=arm.raise.axis.dot(along);
      arm.retract.jac[row]=arm.retract.axis.dot(along);
      along.crossVectors(hit.subVectors(arm.socket,spine).addScaledVector(cranium,-.5),normal);
      hinge.jac[row]=hinge.axis.dot(along);
      bank.jac[row]=bank.axis.dot(along);
      swivel.jac[row]=along.y;
      r[row]=gap;
      scaleRows(row,row+1,refining ? (shove ? 30 : 8) : 2);
      row++;
    }
    return row;
  }
  // A knee can be cleared by routing the elbow straight through the
  // ribcage. Keep the upper arm outside the chest in its moving frame;
  // the forearm can still reach across. Differentiate both sides of the
  // shoulder joint, including the two shared swing controls.
  function shoulderLimit(i,row) {
    const arm=armPose[i];
    normal.copy(X).applyQuaternion(chest).multiplyScalar(arm.side);
    const gap=humerus*arm.upper.dot(normal)-(kick || shove ? .014 : 0);
    if (gap>=0) return row;
    for (const p of params) p.jac[row]=0;
    along.crossVectors(arm.upper,normal).multiplyScalar(humerus);
    swing.jac[row]=arm.swing.axis.dot(along);
    reach.jac[row]=arm.reach.axis.dot(along);
    for (const p of steer[i]) p.jac[row]=p.axis.dot(along);
    hinge.jac[row]=-hinge.axis.dot(along);
    bank.jac[row]=-bank.axis.dot(along);
    swivel.jac[row]=-along.y;
    r[row]=gap;
    if (shove) scaleRows(row,row+1,4);
    return row+1;
  }
  // Soft directions in the travel frame. They act on the actual femur
  // or tibia, not a prescribed ankle path. A shank is independent of
  // knee flexion in this foot-to-pelvis parameterization.
  function direction(row,l,link,axis,target,weight) {
    if (!weight) return row;
    for (const p of params) p.jac[row]=0;
    for (const p of l.chain) if (link!==l.shin || p!==l.flex)
      p.jac[row]=weight*along.crossVectors(p.axis,link).dot(axis);
    r[row]=weight*(link.dot(axis)-target);
    return row+1;
  }
  // Once the drive releases, carry each knee over its own ankle in
  // the direction of the intended shoe. This is a soft transverse
  // moment arm, not a target stance width or a knee flexion angle.
  const horizontal=[X,Z];
  function recoverStance(row) {
    for (const l of links) if (l.tracking)
      row=direction(row,l,l.shin,l.across,0,l.tracking);
    // Don't make the free ankle chase the bank of an inverted deck.
    // Charge tilt, not toe heading. At contact the loaded pad alone
    // determines the sole orientation, independently for each shoe.
    if (flip) for (const l of links) {
      if (!l.tracking || !l.freedom) continue;
      const weight=.15*l.tracking*l.freedom;
      delta.copy(Y).applyQuaternion(l.foot);
      for (const axis of horizontal) {
        along.crossVectors(delta,axis);
        for (const p of params) p.jac[row]=0;
        for (const p of l.boot) p.jac[row]=weight*p.axis.dot(along);
        r[row++]=weight*delta.dot(axis);
      }
    }
    return row;
  }
  // Knee centres share a moving pelvis. Translation cancels; its yaw
  // and hike turn both sockets, and the two thigh chains act oppositely.
  // Give the two ~55 mm knee radii room even when one lifts past the other.
  function kneeSpacing(row,ground) {
    const [a,b]=links;
    delta.subVectors(a.offset,b.offset).add(a.thigh).sub(b.thigh);
    const d=delta.length(), clearance=.12;
    const stance=clearance+ground*(2*half-clearance);
    // Keep the knees apart while both shoes are braced. Once off the
    // grip a vertical stagger can supply the same clearance.
    const loaded=(kick || shove) && ground>0 && delta.x<stance;
    // A pointed toe needs a knee lead, not a split. Prefer staying
    // within the planted stance as the rear leg folds. Don't fight
    // the vertical separation demanded by full extension at impact.
    const spread=kick && d>kickWidth;
    if (!loaded && d>=clearance && !spread) return row;
    const weight=spread ? .60*(1-extension) : shove ? 6 : flip ? 4 : 1;
    if (loaded && !spread) normal.copy(X);
    else normal.copy(delta).normalize();
    normal.multiplyScalar(weight);
    for (const p of params) p.jac[row]=0;
    for (const l of links) {
      along.crossVectors(l.thigh,normal);
      for (const p of l.chain) p.jac[row]=(l.i ? -1 : 1)*p.axis.dot(along);
    }
    along.crossVectors(a.offset,normal).multiplyScalar(2);
    open.jac[row]=along.y;
    hike.jac[row]=hike.axis.dot(along);
    r[row]=weight*(spread ? d-kickWidth : loaded ? delta.x-stance : d-clearance);
    return row+1;
  }

  // The overhead reference measures pelvis centre to knee, not hip
  // socket to knee. Leave the pose free inside each one-sided bound.
  const setupPlane=new Vector3(Math.cos(21*rad),0,-Math.sin(21*rad));
  const flickPlane=new Vector3(Math.cos(64*rad),0,-Math.sin(64*rad));
  function guideHeading(row,l,axis,sign,weight) {
    if (!weight || sign*delta.addVectors(l.offset,l.thigh).dot(axis)<=0) return row;
    direction(row,l,l.thigh,axis,-l.offset.dot(axis),weight);
    along.crossVectors(l.offset,axis).multiplyScalar(weight);
    open.jac[row]=along.y;
    hike.jac[row]=hike.axis.dot(along);
    return row+1;
  }
  function flickStyle(row) {
    const [lead,rear]=links;
    if (kick) {
      row=guideHeading(row,lead,setupPlane,1,.65*braced);
      row=guideHeading(row,lead,flickPlane,-1,.75*flick);
      return direction(row,lead,lead.shin,X,-.48+.64*followThrough,.56*flick);
    }
    // Open both knees into the heel stroke, the guide leading. As
    // the foot passes the knee it is the shin that reaches forward.
    row=direction(row,lead,lead.shin,X,.26,.9*flick*followThrough);
    row=direction(row,lead,lead.thigh,X,.125,.8*flick);
    row=direction(row,rear,rear.thigh,X,.075,.40*flick);
    // Near extension, the rear thigh barely moves when the knee
    // swivels. Couple the two hinge axes through the outgoing flick,
    // leaving their common turn free.
    if (!flick) return row;
    const weight=.05*flick;
    for (const p of params) p.jac[row]=0;
    for (const l of links) {
      along.crossVectors(l.flex.axis,Z).multiplyScalar(l.i ? -weight : weight);
      for (const p of l.chain) p.jac[row]=along.dot(p.axis);
    }
    r[row++]=weight*(lead.flex.axis.z-rear.flex.axis.z);
    return row;
  }
  // Penalize the perpendicular lever of the applied force at the rear
  // hip. Use the actual pressure point, not the illustrated boot center.
  // A bent leg can supply a finite moment; it is not a two-force strut.
  const loadAxis=new Vector3(), pad=new Vector3(), acrossPush=new Vector3();
  let popLoad=0, lift=0;
  function scaleRows(first,end,weight) {
    for (let j=first;j<end;j++) {
      r[j]*=weight;
      for (const p of params) p.jac[j]*=weight;
    }
  }
  function popLine(row) {
    if (!popLoad) return row;
    const rear=links[1];
    hit.addVectors(root,rear.offset).sub(pad);
    for (const k of [0,2]) {
      const slope=loadAxis.getComponent(k);
      r[row]=popLoad*(hit.getComponent(k)-slope*hit.y);
      for (const p of params) {
        const a=p.jac;
        if (p.spatial) { a[row]=0; continue; }
        // Read the root derivative on the opposite chain, which has
        // no local ankle displacement. Account for the moving socket.
        const offset=rear.chain.includes(p) ? 0 : 3;
        a[row]=popLoad*(a[offset+k]-slope*a[offset+1]);
      }
      row++;
    }
    return row;
  }
  function solve(body,soles,upper,free,ground,watch,rise,deckY,seed,out,start) {
    if (!seed) for (const [i,side] of steer.entries()) {
      for (const p of side) p.value=0;
      armPose[i].raise.value=overhead ? (8+34*free)*rad : 0;
      armPose[i].retract.value=overhead ? free*30*rad : 0;
    }
    const [left,right]=body.legs;
    delta.subVectors(left.hip,right.hip).normalize();
    const yaw=Math.atan2(-delta.z,delta.x);
    if (ollie) {
      open.high=Math.max(open.low,Math.min(open.high,37*rad-yaw));
      // Open toward the guide knee as it extends past the nose.
      const opening=-26+Math.max(16*rise,45*bone);
      open.low=Math.min(open.high,Math.max(open.low,opening*rad-yaw));
    }
    if (kick) {
      hike.high=(34-26*ready)*rad;
      hike.low=-hike.high;
    }
    hike.value=clamp(Math.asin(delta.y),hike.low,hike.high);
    // Lean into the open chest during approach. The pelvis and both
    // feet retain their own headings throughout the turn.
    // Swing about the planned shoulder frame. A hip correction to
    // clear a knee must not whip both hands around with the pelvis.
    swing.axis.crossVectors(upper.across,upper.up);
    const facing=Math.atan2(-upper.across.z,upper.across.x);
    // Use the planned shoulder heading for sighting the obstacle and
    // riding away. Free the trunk to steer around the knees in flight.
    swivel.high=28*rad*(1-ground);
    swivel.low=-swivel.high;
    // As the rider stands up, release some neck twist toward the
    // shoulders' heading without copying their lean or bank.
    forward.copy(travel);
    if (rise) forward.slerp(spin.setFromAxisAngle(Y,facing),.45*rise);
    // Looking down leaves roll underdetermined. Reference the diagonal
    // between the stance and travel, not each oscillation of the chest.
    if (watch) sightFrame.identity().slerp(forward,.5);
    delta.copy(upper.up).applyQuaternion(spin.setFromAxisAngle(Y,-facing));
    // Unfold into a common cruising stance, with a little forward
    // hinge and room to balance. Keep both shoes and full COM closure.
    hinge.high=(60-55*rise)*rad;
    bank.high=(28-25*rise)*rad;
    bank.low=-bank.high;
    hinge.value=clamp(Math.atan2(delta.z,delta.y),0,hinge.high);
    bank.value=clamp(Math.asin(-delta.x),bank.low,bank.high);
    tuck.value=swivel.value=open.value=swing.value=reach.value=0;
    for (const l of links) {
      const {i,foot}=l, leg=body.legs[i];
      // The unloaded knee can tuck farther than either supported squat.
      // Leave room for knee flexion until the COM has actually risen.
      // Straightening too soon forces the knees together or unseats a shoe.
      l.flex.high=Math.min(150-28*ground,150-116*rise*rise)*rad;
      // Reserve three degrees for closing the drive contacts. Release
      // that reserve during recovery rather than turning the knee out.
      l.bend.high=(plan && !l.tracking ? 35 : 38)*rad;
      l.tilt.high=(plan ? 27 : 30)*rad;
      l.tilt.low=-l.tilt.high;
      // Intersect the normal joint box with the reach envelope at the
      // wood impact and the boned tuck. The optimizer remains free to
      // choose the bend plane, hip hike, trunk and shoulder motion.
      if (ollie || flip) {
        l.flex.high=Math.min(l.flex.high,(150-(i ? 145*extension : 112*bone))*rad);
        if (i) {
          l.bend.high=Math.min(l.bend.high,(38-88*(kick ? extension : extension**2))*rad);
          l.tilt.low=Math.max(l.tilt.low,(-30+15*bone)*rad);
        } else {
          // Point the whole boot along the shin. At full toe reach
          // neither banking nor twisting the ankle can substitute for
          // opening the knee. Restore that freedom as the toe relaxes.
          l.tilt.high=Math.min(l.tilt.high,(30-20*bone-30*pointToe)*rad);
          l.tilt.low=-l.tilt.high;
          l.twist.high=60*(1-pointToe)*rad;
          l.twist.low=-l.twist.high;
        }
      }
      if (!i) l.bend.high=Math.min(l.bend.high,(38-88*pointToe)*rad);
      // Keep the scooping toe loaded after the guide lifts. During a
      // kickflip, blend out of the toe pivot without a cusp at handoff.
      const roll=l.rollRoom || 0;
      const mobility=ollie || shove || (flip && !i) ? l.freedom : free;
      const swingRoom=kick ? free+roll*(1-free) : Math.max(roll,mobility);
      l.toe.high=swingRoom*35*rad; l.toe.low=-l.toe.high;
      l.roll.high=swingRoom*30*rad; l.roll.low=-l.roll.high;
      l.pitch.high=swingRoom*38*rad; l.pitch.low=-l.pitch.high;
      // Rotating farther toe-down about a loaded heel drives the
      // adjacent sole through the pocket before the board can roll.
      if (flip && !kick && !i) l.pitch.high=swingRoom*5*rad;
      if (seed) continue;
      l.toe.value=l.pitch.value=l.roll.value=0;
      foot.copy(soles[i].quaternion);
      l.flex.value=clamp(leg.flex,l.flex.low,l.flex.high);
      l.bend.value=clamp(leg.bend,l.bend.low,l.bend.high); l.tilt.value=-leg.bank;
      q.copy(foot).multiply(spin.setFromAxisAngle(X,l.bend.value)).multiply(spin.setFromAxisAngle(Z,l.tilt.value)).invert();
      plane.crossVectors(delta.subVectors(leg.hip,leg.knee),along.subVectors(leg.knee,leg.ankle)).applyQuaternion(q);
      l.twist.value=clamp(Math.atan2(-plane.z,plane.x),l.twist.low,l.twist.high);
    }
    if (seed) for (const p of params) {
      if (refining && p.spatial) p.low=p.high=seed[p.index];
      p.value=clamp(seed[p.index],p.low,p.high);
    }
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
      collar(0); collar(1);
      root.copy(body.center).addScaledVector(waistArm,-waistLoad).sub(torso);
      for (const l of links) {
        const {i,rig,lower,upper,shin,thigh,offset}=l;
        offset.copy(X).applyQuaternion(pelvis).multiplyScalar(i?-half:half);
        l.toe.axis.copy(Y).applyQuaternion(soles[i].quaternion);
        l.foot.copy(soles[i].quaternion).multiply(spin.setFromAxisAngle(Y,l.toe.value));
        l.pitch.axis.copy(X).applyQuaternion(l.foot);
        l.foot.multiply(spin.setFromAxisAngle(X,l.pitch.value));
        l.roll.axis.copy(Z).applyQuaternion(l.foot);
        l.foot.multiply(spin.setFromAxisAngle(Z,l.roll.value));
        contacts.project(l,body,deckY,soles[i]);
        rig.ankle.copy(rig.offset).applyQuaternion(l.foot).add(l.ball);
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
        aim.setFromUnitVectors(delta.copy(Z).applyQuaternion(sightFrame),sight).multiply(sightFrame);
        aim.slerp(forward,1-watch);
      } else aim.copy(forward);
      // Share the turn equally between neck and head, at most 40° each.
      const angle=chest.angleTo(aim);
      // Blend into the joint stop with continuous angular velocity.
      // A hard clamp here reverses the head as the chest untwists.
      const d=angle-80*rad, w=8*rad;
      result.neck.copy(chest).slerp(aim,d< -w ? .5 : d>w ? 40*rad/angle : .5-(d+w)**2/(8*w*angle));
      root.addScaledVector(delta.copy(headOffset).applyQuaternion(result.neck),-head);
      let error=0;
      for (const l of links) {
        delta.copy(root).add(l.offset).add(l.thigh).add(l.shin).sub(l.rig.ankle);
        delta.toArray(r,3*l.i);
        error+=delta.lengthSq();
      }
      let rows=6;
      // Choose a clearance route only at planning knots. Re-solving an
      // inequality at display time could switch sides halfway through.
      if (out && iter<64 && seed) {
        if (clearArm(0,rows)) rows++;
        if (clearArm(1,rows)) rows++;
        for (const l of links) if (hipLimit(l,rows)) rows++;
      }
      if (!plan && ((rows===6 && error<1e-9) || iter===144)) {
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
          contacts.derivative(l,p.axis,along);
          p.jac[3*l.i]-=along.x; p.jac[3*l.i+1]-=along.y; p.jac[3*l.i+2]-=along.z;
        }
        legColumn(l,l.bend); legColumn(l,l.tilt); legColumn(l,l.twist); legColumn(l,l.flex,true);
        if (l.station) for (const p of l.station) {
          p.jac.fill(0);
          if (l.freedom) {
            delta.copy(p.axis).negate();
            // A rim still touching the deck removes the normal component
            // of a free station's displacement until it lifts clear.
            if (l.support) delta.addScaledVector(contacts.normal,l.support*contacts.normal.dot(p.axis));
            delta.toArray(p.jac,3*l.i);
          }
        }
      }
      for (let i=0;i<2;i++) for (const p of steer[i]) {
        mass.crossVectors(p.axis,armPose[i].moment);
        column(p,delta.set(0,0,0),mass);
      }
      if (plan) {
        // Continuation: first find a collision-free bend plane in flight,
        // then wind the forefoot constraints up to their full stiffness.
        if (shove) scaleRows(6,rows,refining ? 80 : 3);
        else if (flip && refining) scaleRows(6,rows,4);
        rows=popLine(rows);
        // Don't use backward trunk tilt to absorb the transfer. Penalize
        // only its component along travel, leaving the squat hinge free.
        if (lift && delta.copy(Y).applyQuaternion(chest).x<0) {
          for (const p of params) p.jac[rows]=0;
          for (const p of trunk) p.jac[rows]=lift*along.crossVectors(p.axis,delta).x;
          swivel.jac[rows]=lift*along.crossVectors(Y,delta).x;
          r[rows++]=lift*delta.x;
        }
        const weight=refining ? (shove ? 160 : 70) :
          1-.8*free*clamp((18-pass)/14,0,1)+7*clamp((pass-18)/10,0,1);
        if (weight!==1) scaleRows(0,6,weight);
        for (let i=0;i<2;i++) rows=shoulderLimit(i,rows);
        rows=avoidHead(rows);
        if (openingWeight) rows=liftArms(rows);
        // Prefer unfolding knee and ankle together. This soft row couples
        // the joints without assigning either of them an angular trajectory.
        if (coordination) for (const l of links) {
          for (const p of params) p.jac[rows]=0;
          l.bend.jac[rows]=coordination;
          l.flex.jac[rows]=-.34*coordination;
          r[rows++]=coordination*(l.bend.value-.34*(l.flex.value-40*rad));
        }
        // A folded pop leg has to clear its own heel. Prefer a forward
        // shin component instead of prescribing a rear shoe translation.
        const rear=links[1];
        if (bone && rear.shin.x<.20*rear.rig.lower) {
          for (const p of params) p.jac[rows]=0;
          for (const p of rear.chain) if (p!==rear.flex)
            p.jac[rows]=bone*along.crossVectors(p.axis,rear.shin).x;
          r[rows++]=bone*(rear.shin.x-.20*rear.rig.lower);
        }
        // Resist pushing sideways across the shoe. Project the toe axis
        // onto the horizontal perpendicular to the measured scoop shear.
        // The same residual works for a toe drive and a heel drag.
        if (shove && acrossPush.lengthSq()) {
          for (const p of params) p.jac[rows]=0;
          delta.copy(Z).applyQuaternion(rear.foot);
          r[rows]=delta.dot(acrossPush);
          along.crossVectors(delta,acrossPush);
          for (const p of rear.boot) p.jac[rows]=p.axis.dot(along);
          rows++;
        }
        if (flip) rows=flickStyle(rows);
        rows=recoverStance(rows);
        rows=kneeSpacing(rows,ground);
        for (const l of links) rows=contacts.clearRail(l,rows,r,params);
        plan.linearize(start,rows,r);
        return result;
      }
      step(rows,.001);
    }
  }

  // Project a smoothed trajectory, not the previous displayed pose. A seek
  // gets the same bend plane as playback, and the projection at display
  // time preserves the mass and contacts even between knots.
  return (model,armMotion)=>{
    travel.setFromAxisAngle(Y,model.direction*Math.PI/2);
    ollie=model.trick===1 && model.strike>0;
    flip=(model.trick===2 || model.trick===3) && model.strike>0;
    kick=flip && model.trick===2;
    kickWidth=Math.abs(model.feet[0].x-model.feet[1].x)+.04;
    shove=model.trick>=4;
    const scoop=shove && model.pulses.find(p=>p.scoop);
    const toeOff=scoop ? model.strike+scoop.width : -1;
    // Resolve the extension into the strike on the 5 ms half-step of
    // the inverse-dynamics stencil, including when the trucks are leaned.
    const dt=5, last=Math.ceil(model.finish/dt);
    const frame={}, feet=legs.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
    contacts=contactPaths(model,links,variable,dt,feet,frame);
    const n=params.length;
    const seed=new Float64Array(n);
    // Stabilize the moving links, not just the angle corrections. The
    // pelvis carries the tail socket and the chest carries the gaze.
    open.axis.copy(Y); swivel.axis.copy(Y);
    const tracks=[
      {orientation:pelvis,joints:[tuck,open,hike],weight:shove ? 2.4 : ollie ? .010 : flip ? .015 : .006,speed:ollie ? 24 : 0},
      {orientation:chest,joints:[swivel,hinge,bank],weight:shove ? .13 : ollie ? .012 : .006}
    ];
    for (const l of links) {
      l.flex.rate=.00094*dt*model.settings.kneeSpeed;
      // The two ankle coordinates share one angular-speed budget.
      l.tilt.rate=l.bend.rate=.0008*dt*model.settings.ankleSpeed;
      const chain=l.chain, shank=chain.slice(0,-1);
      if (ollie || flip) {
        l.plane={direction:l.flex.axis,joints:shank,weight:0};
        l.reach={direction:l.thigh,joints:chain,weight:0};
        tracks.push(l.plane,l.reach,{orientation:l.foot,joints:l.boot,weight:flip ? .008 : .002});
      }
      // Flexion alone misses the knee swinging across the body. Limit
      // both the hinge swivel and thigh turn through a loaded pivot.
      if (shove) tracks.push({direction:l.flex.axis,joints:shank,weight:.35,speed:9,brace:true},
        {orientation:l.foot,joints:l.boot,weight:.025,fineWeight:.12});
      // Brace the long links through the two-foot scoop; the ankle
      // and clavicle must remain free to articulate relative to them.
      tracks.push({orientation:l.upper,joints:chain,weight:shove ? .03 : .003,brace:shove,speed:shove ? 12 : 0},
        {orientation:l.lower,joints:shank,weight:shove ? .19 : .010,fineWeight:shove ? .22 : 0,brace:shove});
      const arm=armPose[l.i];
      tracks.push({orientation:arm.clavicle,joints:[arm.raise,arm.retract],weight:shove ? .14 : .012,speed:shove ? 26 : 0});
      const joints=[arm.swing,arm.reach,...steer[l.i]];
      // Charge both links in world space. Otherwise the elbows can whip
      // through a flick or the arms can counter-swing with zero net spin.
      const speed=shove ? 10 : flip ? 12 : 0;
      const weight=shove ? .45 : ollie ? .04 : flip ? .06 : .004;
      tracks.push({direction:arm.upper,joints,weight,speed,brace:shove});
      if (flip || shove || ollie) tracks.push({direction:arm.fore,joints,weight:shove ? .25 : flip ? .016 : .004,speed,brace:shove});
    }
    // On a continuous grip stroke the knee must track the rolling shoe.
    // Prefer moving the hips early over winding the shin to its stop and
    // forcing the pelvis to turn abruptly when both contacts lock.
    for (const l of links) l.twist.weight=model.drag ? .06 : .18;
    const ground=t=>clamp(Math.max((model.snap-t)/100,(t-model.land)/70),0,1);
    // Keep the obstacle in view on approach. As the board comes up,
    // let the head cover most of the angle and the eyes do the rest.
    const focus=Math.min(model.obstacle?.time ?? Infinity,(model.release+model.land)/2);
    const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
    const meet=model.catchTime??model.land;
    const free=t=>model.trick===1 ? 0 : clamp(Math.min((t-model.release)/65,
      flip ? ease((meet-t-60)/80) : ease((meet-t)/70)),0,1);
    const maxFold=meet+(model.drag ? model.returns[0].width/2 : 0);
    const {landing}=model;
    const guide=model.grips[0];
    const guideFlight=guide.meet-guide.free;
    const catchSupport=(shove || (flip && !kick)) && model.catchTime!==null && landing;
    const heelCatch=catchSupport && flip;
    const toeRelease=Math.max(guide.free,model.grips[1].free);
    if (catchSupport) for (const l of links) {
      // Reach is specified from the hips, even on a reversed deck.
      const yaw=(l.i ? -1 : 1)*landing.feet[l.i].angle*rad;
      l.across=new Vector3(Math.cos(yaw),0,-Math.sin(yaw));
    }
    function poseAt(t,body,soles,seed,out,deckY,start) {
      // Popping down and sweeping the tail are one loaded action.
      // Keep flexion in reserve throughout, not just after rebound.
      links[1].flex.low=(t>=model.snap && t<=toeOff ? 40 : 5)*rad;
      // The loaded stance already sets the pelvis heading from both
      // feet. Don't counter-turn the waist (and tail) to accommodate
      // the open shoulders. Free that correction as the rider unloads.
      open.high=26*rad*ease((t-model.snap+100)/100);
      open.low=-open.high;
      const rise=landing ? ease((t-landing.rolling)/landing.rise) : 0;
      if (catchSupport) for (const l of links) {
        const g=model.grips[l.i];
        // The heel is still driving out during the first half of its
        // flight. A scoop is already returning as the rear toe lets go.
        const phase=(t-toeRelease)/(g.meet-toeRelease);
        const recovery=ease(heelCatch ? 2*phase-1 : phase);
        l.tracking=(heelCatch ? 1.4 : .42)*recovery*recovery*(1-rise);
      }
      if (shove) for (const p of armControls) {
        const room=1-.90*rise;
        p.high=(p===swing ? 58 : p===reach ? 40 : 35)*rad*room;
        p.low=-(p===swing ? 18 : p===reach ? 40 : 35)*rad*room;
      }
      const sweep=kick && guideFlight>0 ? (t-model.release)/guideFlight : 0;
      if (ollie || flip) {
        // In flight, penalize sweeping the knee around the hip and
        // changing its hinge direction independently of flexion.
        const flight=flip ? .5 : ease((t-model.release)/80)*ease((model.land-t)/80);
        // The knee can swivel at high speed without changing flexion.
        // Dampen the actual hinge direction through release, then ease
        // that cost away as the guide leg reaches its airborne heading.
        for (const l of links) {
          const heading=kick && !l.i ? .06+.68*(1-ease(3.8*sweep)) : ollie ? .40 : .06;
          l.plane.weight=(refining && ollie ? .04*(1-flight) : 0)+flight*heading;
          // Carry the thigh smoothly through the heel-to-guide load
          // transfer when refining the much shorter contact intervals.
          l.reach.weight=(ollie ? .145 : refining && heelCatch ? .16 : .08)*flight;
        }
        coordination=flip ? 0 : .16*ease((t-model.release)/160)*ease((model.land-t)/100);
        const distance=Math.abs(t-model.strike);
        // Use the same terminal reach rate on approach and rebound.
        // Open the cone faster farther from impact so the popping knee
        // can start extending without a last-instant straightening burst.
        const curvature=flip ? 180 : t<model.strike ? 175 : 290;
        const d=Math.max(0,distance-1);
        extension=Math.max(0,1-d*(1+(flip ? d : distance)/curvature)/(flip ? 180 : 160));
        bone=model.drag ? 1-ease((Math.abs(t-maxFold)-5)/105) : 0;
      }
      if (flip) {
        // Free the pelvis to rise during the drive, but don't cue the
        // guide knee to turn with it. Start that sweep at board release.
        ready=1-ease((t-model.snap+180)/120);
        braced=1-ease((t-model.snap)/(model.release-model.snap+30));
        followThrough=ease((t-guide.free)/180);
        const turn=kick ? ease(3*sweep) : ease((t-model.strike+170)/145);
        flick=turn*ease((guide.meet-t-95)/155);
        if (guide.kick) {
          const through=guide.free+.25*guideFlight;
          pointToe=ease(1+(t-model.strike)/120)*ease(1+(through-t)/100);
        }
      }
      const watch=(model.trick ? .81 : .94)*ease((t-model.snap)/Math.max(1,focus-model.snap))*(1-rise);
      if ((watch || model.drag || kick || shove) && deckY===undefined) deckY=model.at(t,frame).y;
      // Use the shear itself, not a unit vector that persists at toe-off.
      if (plan && scoop) acrossPush.set(frame.rightForceZ,0,-frame.rightForceX)
        .multiplyScalar(t>=model.strike && t<toeOff ? .35/50 : 0);
      popLoad=0;
      lift=ollie ? .70*ease((t-model.snap+180)/140)*ease((model.strike+105-t)/115) : 0;
      // Keep both hands open through the catch. A scoop can still
      // counter the deck's yaw without driving one hand back down.
      const armRise=ease((t-model.snap+175)/270);
      lowArm=flip ? -.35+.31*armRise : -.37+.28*armRise;
      highArm=flip ? -.31+.43*armRise : -.28+.41*armRise;
      const hold=ease((model.land-t)/150);
      openingWeight=model.end ? hold*(refining ? 1 : shove ? .3 : flip ? .2 : .13) : 0;
      if (plan && model.end && t<model.snap+model.popWidth && t<model.strike && frame.right>0) {
        pad.set(frame.rightPointX,frame.y+frame.rightPointY,frame.rightPointZ);
        loadAxis.set(-frame.rightForceX/frame.right,1,-frame.rightForceZ/frame.right);
        popLoad=.12*frame.right/1000*ease((t-model.snap+60)/70);
      }
      contacts.limits(t,body,soles,deckY,seed,!refining && (plan || out));
      return solve(body,soles,armMotion(t,body),free(t),ground(t),watch,rise,deckY,seed,out,start);
    }
    const effort=poseEffort(model,dt,footOffset);
    const centroid=centroidConstraint(result,{tuck,open,hike,swivel,hinge,bank,steer},n,model);
    function fit(raised) {
      overhead=raised;
      for (const l of links) l.flex.weight=.5;
      plan=trajectory(params,last,tracks,dt,model.strike);
      const {path}=plan;
      const knots=Array.from({length:last+1},(_,i)=>path.subarray(i*n,(i+1)*n));
      for (let i=0;i<armControls.length;i++) armControls[i].weight=mobility[i];
      // Lower damping as the contacts close. A single step spans the
      // entire trajectory, including both sides of takeoff and touchdown.
      for (pass=0;pass<32;pass++) {
        const weight=.0002*ease((pass-9)/18)**3;
        for (let i=0;i<=last;i++) {
          const t=Math.min(i*dt,model.finish);
          const body=model.poseAt(feet,model.at(t,frame),t);
          const pose=poseAt(t,body,feet,pass ? knots[i] : null,knots[i],frame.y,i*n);
          centroid(plan,i*n,frame,body.center,t,weight);
          if (pass && pass<5 && t===i*dt) effort(pose,frame,i,path,(i-1)*n);
        }
        const decay=Math.pow(.7,pass);
        plan.advance(.036*decay+.0003,.002*decay+.00004);
      }
      plan=null;
      // Keep the rate-limited hinge close to its fitted angle when
      // closing the last millimetres of contact between samples.
      for (const l of links) {
        l.flex.weight=.03;
        if (kick) for (const p of l.boot) p.weight=.08;
        if (kick || model.trick>=4) {
          l.tilt.weight=.02;
          l.bend.weight=.04;
        }
      }
      for (let i=0;i<armControls.length;i++) armControls[i].weight=mobility[i]*.12;
      for (let i=0;i<=last;i++) {
        const t=Math.min(i*dt,model.finish);
        const body=model.poseAt(feet,model.at(t,frame),t);
        poseAt(t,body,feet,knots[i],knots[i],frame.y);
      }
      return path;
    }
    let path=fit(false);
    const join=contacts.joins(n);
    function sample(body,soles,time) {
      const s=Math.min(time/dt,last), i=Math.floor(s), j=Math.min(last,i+1);
      const u=s-i, a=Math.max(0,i-1)*n, b=Math.min(last,j+1)*n;
      const cubic=time>model.release+dt && time<model.land-dt;
      for (let k=0;k<n;k++) {
        const x=path[i*n+k], y=path[j*n+k];
        seed[k]=cubic ? x+(y-x)*u*u*(3-2*u)+.5*u*(1-u)*((1-u)*(y-path[a+k])-u*(path[b+k]-x))
          : x*(1-s+i)+y*(s-i);
      }
      join(time,path,seed);
      return poseAt(time,body,soles,seed);
    }
    // A nearest-point solve has two disconnected routes around a knee.
    // Check between knots too, and choose one route for the whole motion.
    function penetration() {
      let worst=0;
      for (let t=model.release;t<meet;t+=dt/2) {
        sample(model.poseAt(feet,model.at(t,frame),t),feet,t);
        for (let i=0;i<2;i++) {
          clearArm(i,6);
          worst=Math.max(worst,-r[6]);
        }
      }
      return worst;
    }
    const gap=penetration();
    if (gap>.009) {
      const original=path;
      path=fit(true);
      if (penetration()>=gap) path=original;
    }
    // The shooting model only needs the coarse collocation stencil.
    if (!model.refine) return sample;
    // Interpolation and closure at a non-knot strike can change angular
    // momentum. Re-solve on the inverse-dynamics grid with the already
    // joined stations fixed, not a second independent fit per frame.
    for (const track of tracks) {
      if (track.fineWeight) track.weight=track.fineWeight;
      // Preserve the link accelerations through the transfer even
      // when the pressure handoff falls between planning knots.
      if (ollie && track.orientation) track.weight*=2;
      // A short heel-to-guide transfer mustn't move the correction
      // into a jerk at the spine or the shoulder sockets.
      if (heelCatch && track.orientation && (track.orientation===chest ||
          armPose.some(a=>a.clavicle===track.orientation))) track.weight=.06;
      if ((ollie || flip) && armPose.some(a=>a.upper===track.direction || a.fore===track.direction)) {
        track.weight=.02;
        track.speed=flip ? 14 : 24;
      }
    }
    const fine=trajectory(params,model.finish,tracks,1,model.strike);
    const dense=Array.from({length:model.finish+1},(_,i)=>fine.path.subarray(i*n,(i+1)*n));
    for (let t=0;t<=model.finish;t++) {
      sample(model.poseAt(feet,model.at(t,frame),t),feet,t);
      for (const p of params) dense[t][p.index]=p.value;
    }
    for (const l of links) {
      l.flex.weight=.5;
      l.flex.rate/=dt; l.tilt.rate/=dt; l.bend.rate/=dt;
    }
    plan=fine;
    refining=true;
    const iterations=shove ? 24 : kick ? 14 : ollie || heelCatch ? 12 : 5;
    const momentumWeight=shove ? .06 : heelCatch ? .02 : .005;
    for (let j=0;j<iterations;j++) {
      for (let t=0;t<=model.finish;t++) {
        const body=model.poseAt(feet,model.at(t,frame),t);
        poseAt(t,body,feet,dense[t],dense[t],frame.y,t*n);
        centroid(plan,t*n,frame,body.center,t,momentumWeight);
      }
      plan.advance(.003,.01);
    }
    plan=null;
    refining=false;
    for (const l of links) {
      l.flex.weight=.009;
      l.tilt.weight=.01;
      l.bend.weight=.012;
    }
    return (body,soles,t)=>poseAt(t,body,soles,dense[Math.round(t)]);
  };
}
