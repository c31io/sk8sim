import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, innerBolt, mount, profile } from './geometry.js';
import { rim } from './sole.js';

const phases=[.1,.5,.9]; // same support knots as collocate()
// Step scale and moment bounds (N·m) for hip XYZ, knee and ankle.
const motorBounds=[[5,-180,180],[3,-100,100],[5,-180,180],[5,-108,180],[2,-40,90]];
const orientation=new Quaternion(), normal=new Vector3();

// Resolve the measured push against the local kick, including the last
// part of toe-off if it overlaps the scoop. Reserve a little grip between
// samples, as for the ollie's slide. Return excess shear in N.
function slip(p,u,f) {
  const offset=(p.scoop ? u*u*u : u)-.5;
  let x=p.point[0]+p.slide*offset, z=p.point[2]+p.across*offset;
  const h=.0001;
  if (p.motor) {
    normal.set(f.leftPointX,f.leftPointY,f.leftPointZ).applyQuaternion(orientation.set(f.qx,f.qy,f.qz,f.qw).invert());
    x=normal.x; z=normal.z;
  }
  const nx=(profile(x-h,z)-profile(x+h,z))/(2*h);
  const nz=(profile(x,z-h)-profile(x,z+h))/(2*h);
  normal.set(nx,1,nz).normalize().applyQuaternion(orientation.set(f.qx,f.qy,f.qz,f.qw));
  const X=p.foot ? f.rightForceX : f.leftForceX;
  const Y=p.foot ? -f.right : -f.left;
  const Z=p.foot ? f.rightForceZ : f.leftForceZ;
  const pressure=-(X*normal.x+Y*normal.y+Z*normal.z);
  return Math.max(0,Math.sqrt(Math.max(0,X*X+Y*Y+Z*Z-pressure*pressure))-.78*pressure);
}

// Assumed speed loss (m/s) per unit of nominal drive, before grip limits.
const driveSpeed=3;
// Measure the velocity of the sole material at the loaded patch. A moving
// center of pressure alone is not foot motion. Fit a linear motor lead over
// the stroke to initialize the compliant drive against that moving deck.
function toeDrive(body,p,shoes) {
  const velocity=new Float64Array(2*(p.width+1));
  const vertical=p.scoop ? null : new Float64Array(p.width+1);
  const shoe=shoes[p.foot], q=new Quaternion(), before=new Quaternion(), lastRotation=new Quaternion();
  const origin=new Vector3(), ankle=new Vector3(), last=new Vector3(), deck=new Vector3();
  const pad=new Vector3(), point=new Vector3(), v=new Vector3(), board=new Vector3();
  const f={},start=Math.round(body.strike+p.start);
  let x=0,y=0,z=0,dx=0,dy=0,dz=0,w=0,ww=0;
  for (let i=0;i<=p.width;i++) {
    const t=start+i, u=i/p.width;
    body.at(t,f);
    body.poseAt(shoes,f,t);
    origin.set(f.x-f.riderX,f.y-f.riderY,f.z-f.riderZ);
    ankle.copy(shoe.position).add(origin);
    ankle.y-=f.y;
    q.set(f.qx,f.qy,f.qz,f.qw);
    const offset=(p.scoop ? u**3 : u)-.5;
    point.set(p.point[0]+p.slide*offset,p.point[1]-.018+p.rise*offset,p.point[2]+p.across*offset);
    pad.copy(point).applyQuaternion(q).add(origin);
    if (i) {
      board.copy(point).applyQuaternion(before).add(deck).sub(pad).multiplyScalar(-1000);
      v.subVectors(pad,ankle).applyQuaternion(orientation.copy(shoe.quaternion).invert())
        .applyQuaternion(lastRotation).add(last).sub(pad).multiplyScalar(-1000);
      velocity[2*i]=v.x; velocity[2*i+1]=v.z;
      const d=u-.5;
      if (vertical) {
        vertical[i]=v.y;
        y+=board.y-v.y;
        dy+=d*(board.y-v.y);
      }
      x+=board.x-v.x; z+=board.z-v.z;
      dx+=d*(board.x-v.x); dz+=d*(board.z-v.z);
      w+=d; ww+=d*d;
    }
    before.copy(q); deck.copy(origin); last.copy(ankle); lastRotation.copy(shoe.quaternion);
  }
  velocity[0]=velocity[2]; velocity[1]=velocity[3];
  if (vertical) vertical[0]=vertical[1];
  const n=p.width;
  const rateX=(n*dx-w*x)/(n*ww-w*w), rateZ=(n*dz-w*z)/(n*ww-w*w);
  const rateY=(n*dy-w*y)/(n*ww-w*w);
  return {velocity,vertical,rateX,rateY,rateZ,leadY:(y-w*rateY)/n-driveSpeed,
    leadX:(x-w*rateX)/n-driveSpeed*p.force[0]/p.force[1],
    leadZ:(z-w*rateZ)/n-driveSpeed*p.force[2]/p.force[1]};
}

// Linearize a free shoe command around the articulated reference. Skim
// instead of lifting over the rising grip. At the pocket, estimate the
// speed lost to the reference reaction assuming a sticking rubber pad.
// Only initial position, orientations and free velocities go to the board.
function slideDrive(m,p,shoes) {
  const start=m.snap+m.overlap, end=Math.ceil(p.onset+p.width)+30;
  const length=m.settings.shoe, stiffness=-p.force[1]*p.verticalGain;
  const path=new Float64Array(4+7*(2*(end-start)+1));
  const basis=new Float64Array(9*2*(end-start));
  const f={},shoe=shoes[0],q=new Quaternion(),relative=new Quaternion(),last=new Quaternion();
  const position=new Vector3(),previous=new Vector3(),arm=new Vector3(),pad=new Vector3();
  const deck=new Vector3(),before=new Vector3(),rotation=new Quaternion(),local=new Vector3();
  const v=new Vector3(),sticking=new Vector3(),force=new Vector3(),priorForce=new Vector3();
  const smooth=x=>x<=0 ? 0 : x>=1 ? 1 : x*x*(3-2*x);
  const dx=new Vector3(),dz=new Vector3(),tangent=new Vector3();
  let j=4;
  for (let t=start;t<=end;t++) {
    m.at(t,f);
    m.poseAt(shoes,f,t);
    q.set(f.qx,f.qy,f.qz,f.qw);
    deck.set(f.x-f.riderX,f.y-f.riderY,f.z-f.riderZ);
    position.copy(shoe.position);
    position.y-=f.y;
    relative.copy(q).invert();
    local.copy(position).applyQuaternion(relative);
    relative.multiply(shoe.quaternion);
    let gap=Infinity,x=0,z=0;
    for (const point of rim) {
      arm.set(point.x*length,0,point.z*length).applyQuaternion(relative).add(local);
      if (Math.abs(arm.z)>halfWidth(arm.x)) continue;
      const d=arm.y-.006-profile(arm.x,arm.z);
      if (d<gap) {
        gap=d;
        x=arm.x; z=arm.z;
        pad.set(point.x*length,0,point.z*length);
      }
    }
    if (gap<Infinity && t<=p.onset)
      position.addScaledVector(arm.set(0,1,0).applyQuaternion(q),(.0016-gap)*smooth((p.onset-t)/3));
    position.add(deck);
    force.set(f.leftForceX,-f.left,f.leftForceZ);
    if (t===start) {
      position.toArray(path);
      path[3]=length;
    } else {
      v.subVectors(position,previous).multiplyScalar(1000);
      // Velocity at fixed board material, less the shoe's angular part.
      arm.copy(pad).applyQuaternion(shoe.quaternion).add(position).sub(deck).applyQuaternion(q.invert());
      sticking.copy(arm).applyQuaternion(rotation).add(before).sub(previous)
        .sub(arm.copy(pad).applyQuaternion(last)).multiplyScalar(-1000).add(v);
      q.invert();
      const blend=smooth((t-p.onset+5)/10)*smooth((p.onset+p.width-t+4)/8);
      v.lerp(sticking,blend).addScaledVector(priorForce,.5/stiffness).addScaledVector(force,.5/stiffness);
      // Two sweep-speed modes in the grip tangent plane, and approach
      // pressure. Differentiate the entire displacement in world axes:
      // as the nose rises it carries even a stationary patch upward.
      const phase=(t-start)/(p.onset-start), h=.0001;
      const n=arm.set(profile(x-h,z)-profile(x+h,z),2*h,profile(x,z-h)-profile(x,z+h)).normalize();
      // Use the secant over the forefoot travel instead of differentiating
      // the sharply changing tangent at the start of the kick.
      n.x=-(profile(x+.03,z)-profile(x,z))/.03*n.y;
      const shift=smooth(phase*1.65)*(p.onset-start)*2/3;
      const i=(t-start-1)*18;
      tangent.set(1,-n.x/n.y,0).applyQuaternion(q).multiplyScalar(shift);
      sticking.subVectors(tangent,dx).toArray(basis,i);
      dx.copy(tangent);
      tangent.set(0,-n.z/n.y,1).applyQuaternion(q).multiplyScalar(shift);
      sticking.subVectors(tangent,dz).toArray(basis,i+3);
      dz.copy(tangent);
      n.applyQuaternion(q).multiplyScalar(phase<1 ? -4*phase*(1-phase) : 0).toArray(basis,i+6);
      basis.copyWithin(i+9,i,i+9);
      for (let k=0;k<2;k++,j+=7) {
        v.toArray(path,j);
        relative.slerpQuaternions(last,shoe.quaternion,k*.5).toArray(path,j+3);
      }
    }
    previous.copy(position); last.copy(shoe.quaternion); before.copy(deck); rotation.copy(q);
    priorForce.copy(force);
  }
  last.toArray(path,j+3);
  // Average over the adjacent three milliseconds of the reference,
  // without filtering the contact response or the measured impulses.
  for (const [data,offset,stride] of [[path,4,7],[basis,0,9]]) {
    const raw=data.slice();
    for (let i=offset;i<data.length-7;i+=stride) {
      const r=Math.min(3,(i-offset)/stride,Math.floor((raw.length-i)/stride)-2);
      if (r<=0) continue;
      for (let k=0;k<(stride===7 ? 3 : 9);k++) {
        let sum=0;
        for (let u=-r;u<=r;u++) sum+=raw[i+k+u*stride];
        data[i+k]=sum/(2*r+1);
      }
    }
  }
  return {path,basis,end};
}

// Order is a discrete variable. Try both before linearizing the leg
// constraints: a missed foot has no differentiable support stencil.
// Rank actual reachable board shots by impulse effort and the mismatch
// the rider would have to absorb at wheel contact.
function brakingSeed(seed,shove,sign,offset,evaluate) {
  const shot={...seed}, f={};
  let best,score=Infinity;
  for (let i=0;i<2;i++) for (let front=16;front<=40;front+=8) for (let rear=16;rear<=40;rear+=8) {
    shot.first=i;
    shot.frontWidth=front;
    shot.rearWidth=rear;
    const m=evaluate(shot);
    if (!m.wheels || m.margin<0 || m.catchTime===null || !m.returns[1]?.grip || m.obstacle.clearance===null) continue;
    m.at(m.land-1,f);
    // Integral of F² for a half sine, relative to 400 N for 40 ms.
    let cost=0;
    for (const {width,force} of m.returns)
      cost+=width*(force[0]**2+force[1]**2+force[2]**2)/(2*40*400**2);
    cost+=((m.roll-(shove ? 0 : sign*2*Math.PI))/.09)**2+(m.pitch/.07)**2+
      ((m.yaw-(shove ? sign*Math.PI : 0))/.06)**2+(f.lx/.04)**2+(f.ly/.08)**2+(f.lz/.3)**2+
      ((f.x-f.riderX)/.035)**2+((f.z-f.riderZ-offset)/.025)**2+
      ((f.vx-f.riderVx)/.3)**2+((f.vz-f.riderVz)/.15)**2+Math.max(0,-m.obstacle.clearance/.01)**2;
    cost+=(m.at(m.catchTime,f).vy/.5)**2;
    if (cost<score) { best={...shot}; score=cost; }
  }
  if (!best) throw new Error('No reachable two-shoe braking stroke over the wheels');
  return best;
}

// The airborne impulses initialize a rideable trajectory. Fit a velocity
// drive for the outer toe on a kickflip or the rear toe on a shove.
export function spinFlight(trick,seed,evaluate) {
  const shove=trick>=4, kick=trick===2, sign=kick || trick===5 ? -1 : 1;
  // The board lands heel-side on FS, toe-side on BS. Its target is
  // independent of how far off center the rear shoe starts the scoop.
  const landingOffset=shove ? -sign*.025 : 0;
  seed=brakingSeed(seed,shove,sign,landingOffset,evaluate);
  const commands={...seed}, controls=[];
  function vary(key,scale,lo=-8,hi=8) {
    const value=key==='forward' ? seed.guide*seed.forward : seed[key];
    controls.push({key,value,scale,lo,hi});
  }
  vary('frontWidth',2,12,60);
  vary('rearWidth',2,12,60);
  vary('guide',.025,.1);
  if (!kick) {
    vary('forward',.04,0);
    vary('side',.02);
  }
  vary('rear',.05,.1);
  vary('front',.05,.1);
  if (shove) {
    vary('snapForce',4,0,1040);
    vary('rollOff',.2,-10,10);
    vary('travel',.03);
    vary('back',.04,.1);
    vary('frontX',.04);
    vary('frontZ',.04);
    for (const key of ['frontPressure','backPressure']) vary(key,.002,-.024,.024);
    vary('edge',.002,-.06,.06);
    vary('scoopZ',.002,-.04,.04);
  } else {
    vary('rearSide',.04);
    vary('frontSide',.04);
  }

  // Condense the full articulated motion about the loaded strokes. Native
  // supports use the same pulse indices as the integrator, including the
  // initial drive and travel pulses that do not participate in shooting.
  const initial=evaluate(seed), {optimizer}=initial;
  // One station per shoe, shared by braking, descent and roll-away.
  // Reflect both deck axes after a half-turn. Pressure is a distinct
  // control: shifting it within the shoe must not move the ankle.
  const hand=shove ? -1 : 1;
  commands.landing=[];
  for (const {foot,grip} of initial.returns) {
    const station={side:grip.side,x:Math.abs(grip.x),z:hand*grip.z,angle:grip.angle};
    commands.landing[foot]=station;
    function coordinate(key,scale,lo,hi) {
      controls.push({station,key,value:station[key],scale,lo,hi});
    }
    coordinate('x',.010,.11,.24);
    coordinate('z',.010,-.055,.055);
    coordinate('angle',4,-20,65);
  }
  const freeTilt=trick>=3;
  if (freeTilt) {
    // Start in the interior of descent. Refine the duration subject
    // to finishing before the wheels supply their own reaction.
    const [a,b]=initial.returns;
    const stop=Math.max(a.grip.plant+a.width,b.grip.plant+b.width);
    commands.holdWidth=.8*(initial.land-stop);
    controls.push({key:'holdWidth',value:commands.holdWidth,scale:8,lo:12,hi:initial.land-stop});
    for (const key of ['frontToe','frontHeel','rearToe','rearHeel']) {
      controls.push({key,value:0,scale:.02,lo:0,hi:2});
      commands[key]=0;
    }
  }
  // Fit all five axes at each knot against the flight task itself.
  // Keep the shared motor seed immutable across experiments.
  const moments=seed.leg?.effort.slice();
  if (moments) {
    commands.leg={...seed.leg,effort:moments};
    for (let key=0;key<moments.length;key++) {
      const [scale,lo,hi]=motorBounds[key%5];
      controls.push({station:moments,key,value:moments[key],scale,lo,hi});
    }
  }
  const body=evaluate(commands,true), {settings}=body;
  if (!body.landing || !body.returns[1]?.grip) throw new Error('Braking stroke did not leave a rideable landing');
  const first=body.pulses.findIndex(p=>p.strike);
  const origin=phases.length*first;
  const f={}, state={}, effort=[];
  let strokes,neutral;
  function collocate(reference) {
    strokes=reference.pulses.slice(first).concat(reference.returns);
    neutral=commands.landing.map(g=>({...g}));
    optimizer.collocate(strokes,optimizer.supports.subarray(origin*optimizer.supportSize));
    // Recompute inertial and strength estimates at the fitted times.
    // Duration of the variable flick is applied inside each trial.
    effort.length=0;
    for (const p of strokes) for (const u of phases) {
      reference.joints.read(reference.strike+p.start+p.width*u-.25,p.foot,state);
      const weight=p.hold ? Math.sqrt(p.width/24) : 1;
      effort.push(weight*Math.hypot(1,state.kneeSpeed/settings.kneeSpeed)/settings.kneeTorque);
      if (shove || p!==strokes[0])
        effort.push(weight*Math.hypot(1,state.ankleSpeed/settings.ankleSpeed)/settings.ankleTorque);
    }
  }
  collocate(body);
  // Sample the solved knees in deck coordinates across the transfer.
  // Minimize transverse shin levers, not distance from a preset stance.
  const supports=[], shoes=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  for (const t of [body.returns[1].grip.plant,body.land,body.landing.rolling]) {
    body.at(t,f);
    const {legs}=body.poseAt(shoes,f,t);
    orientation.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (const [i,leg] of legs.entries()) {
      normal.copy(leg.knee);
      normal.y-=f.y;
      normal.applyQuaternion(orientation);
      supports.push({i,x:normal.x*hand*(i?-1:1),z:normal.z*hand});
    }
  }
  let toe;
  if (shove || kick) {
    toe=toeDrive(body,strokes[0],shoes);
    commands.motion=new Float64Array(toe.velocity.length);
    commands.driveGain=1/driveSpeed;
    if (kick) {
      commands.vertical=new Float64Array(toe.vertical.length);
      for (const key of ['leadY','rateY'])
        controls.push({key,value:toe[key],scale:.03,lo:-8,hi:8});
      // Absolute rider time, not a negative delay from an impact that
      // this very contact can move. Start from the reference stroke.
      controls.push({key:'onset',value:body.strike,scale:2,lo:body.snap+body.overlap+15,hi:body.strike+12},
        {key:'width',value:strokes[0].width,scale:4,lo:16,hi:80});
      for (const key of ['rampIn','rampOut'])
        controls.push({key,value:.36,scale:.05,lo:.12,hi:.5});
    }
    for (const key of ['leadX','leadZ','rateX','rateZ'])
      controls.push({key,value:toe[key],scale:.03,lo:-8,hi:8});
  }
  const rad=Math.PI/180;
  let rows,free,launch,active=controls;

  function residual(x,r,trial,pass) {
    for (let i=0;i<x.length;i++) {
      const {station,key}=active[i];
      (station??commands)[key]=x[i];
    }
    if (!kick) commands.forward/=commands.guide;
    if (free) {
      const {motor,onset,width}=commands;
      const {path,basis}=free;
      for (let j=4,i=0;j<motor.length-7;j+=7,i+=9) {
        const d=((j-4)/14+body.snap+body.overlap-onset)/width-.5;
        const weight=Math.max(0,1-4*d*d);
        for (let k=0;k<3;k++) motor[j+k]=path[j+k]+basis[i+k]*commands.sweepX+
          basis[i+k+3]*commands.sweepZ+basis[i+k+6]*commands.press;
        motor[j]+=weight*(commands.leadX+d*commands.rateX);
        motor[j+1]+=weight*(commands.leadY+d*commands.rateY);
        motor[j+2]+=weight*(commands.leadZ+d*commands.rateZ);
      }
    } else if (toe) {
      for (let i=0;i<commands.motion.length;i+=2) {
        const d=i/(commands.motion.length-2)-.5;
        if (kick) commands.vertical[i/2]=toe.vertical[i/2]+commands.leadY+d*commands.rateY;
        commands.motion[i]=toe.velocity[i]+commands.leadX+d*commands.rateX;
        commands.motion[i+1]=toe.velocity[i+1]+commands.leadZ+d*commands.rateZ;
      }
    }
    const m=evaluate(commands), {at,catchTime,land,returns}=m;
    if (launch) {
      // A new slipping patch can miss the catch entirely. First match
      // the reference launch state, then release it for the landing fit.
      const {goal,time}=launch;
      at(time,f);
      r.length=0;
      r.push((f.vx-goal.vx)/.02,(f.vy-goal.vy)/.02,(f.vz-goal.vz)/.008,
        (f.lx-goal.lx)/.0008,(f.ly-goal.ly)/.003,(f.lz-goal.lz)/.002,
        (f.roll-goal.roll)/.06,(f.pitch-goal.pitch)/.05,(f.yaw-goal.yaw)/.02,
        commands.press/.05,commands.rateX/3,commands.rateY/3,commands.rateZ/3);
      return;
    }
    const stop=catchTime!==null && returns[1]?.grip ?
      Math.max(returns[0].grip.plant+returns[0].width,returns[1].grip.plant+returns[1].width) : land;
    if (!m.wheels || m.obstacle.clearance===null || (shove && m.level===null) || stop+(commands.holdWidth??0)>=land) {
      // A missed contact has no valid articulated stencil. Keep the active
      // residual dimension for the line search and reject this step.
      if (rows===undefined) throw new Error('Spin reference did not reach the catch and landing');
      r.length=rows;
      r.fill(0); r[0]=1e4;
      return;
    }
    r.length=0;
    if (moments) {
      for (let i=0;i<moments.length;i++) {
        const capacity=motorBounds[i%5][2];
        r.push(moments[i]/capacity);
        if (i>=5) r.push((moments[i]-moments[i-5])/capacity);
      }
      // Integrate over actual contact. The number of residuals stays
      // fixed when a perturbation gains or loses a half-step.
      const {leg,popWidth}=m;
      r.push(Math.sqrt(leg[6]/Math.max(1,2*popWidth))/100,
        leg[1]/180,leg[2]/180,leg[3]/90,Math.max(0,leg[4]-settings.kneeSpeed+2),
        Math.max(0,leg[5]-settings.ankleSpeed+2));
    }
    if (kick) {
      // Integrate squared load and pressure slew, including both edges.
      // Reference scales: 100 N and 10 N/ms over the seed stroke.
      const {onset,width}=m.pulses[first];
      let load=0,rate=0,previous=0;
      for (let t=Math.floor(onset);t<=Math.ceil(onset+width);t++) {
        at(t,f);
        load+=f.left*f.left+f.leftForceX*f.leftForceX+f.leftForceZ*f.leftForceZ;
        rate+=(f.left-previous)**2;
        previous=f.left;
      }
      r.push(Math.sqrt(load/24)/100,Math.sqrt(rate/24)/10);
    }
    // Momentum and slip immediately before impact, never the rebounding
    // truck's impulse. Integrated angles disambiguate a missed revolution.
    at(land-1,f);
    r.push((m.roll-(shove ? 0 : sign*2*Math.PI))/.018,m.pitch/.009,
      (m.yaw-(shove ? sign*Math.PI : 0))/(shove ? .002 : .004),f.lx/.009,f.ly/(shove ? .009 : .09),f.lz/.16,
      (f.x-f.riderX)/.002,(f.z-f.riderZ-landingOffset)/.003,
      (f.vx-f.riderVx)/.16,(f.vz-f.riderVz)/(shove ? .025 : .045),(m.obstacle.clearance-.018)/.003);
    if (shove) {
      // Keep the reference grid fixed across Jacobian columns even if
      // wheel unloading moves the strike by a half-step.
      const end=Math.floor(body.strike+strokes[0].width);
      const demand=optimizer.driveEffort(m.snap,end);
      for (let t=m.snap;t<=end;t++) r.push(.1*demand[2*t],.1*demand[2*t+1]);
      // Leave enough bend to absorb the landing. Interpolate the last
      // fraction of a millisecond before the wheels take load.
      const reach=f.riderY-.082-f.riderVy*(f.y-.082)/f.vy;
      r.push((reach-.912)/.0015,(commands.front+commands.back)/5);
      // Cross level by toe-off, not late on the way down.
      at(m.strike+m.pulses[first].width,f);
      r.push(f.pitch/.008,f.roll/.02,(f.pitch+.002)/.0008);
    }
    at(catchTime,f);
    // Catch under the rider with little whole-body rotation left to
    // absorb. The approach to that catch is free, including at release.
    if (moments) r.push(f.riderLx/.12,f.riderLy/.12,f.riderLz/.20,
      (f.x-f.riderX)/.025,(f.z-f.riderZ)/.015);
    r.push(f.vy/.32);
    if (!freeTilt) {
      // No separate descent stroke: favor catching over the trucks so
      // neither shoe has to shift for the landing impulse.
      r.push(f.pitch/.11);
      for (let i=0;i<2;i++) {
        const aim=settings.conditions.catch[i];
        if (aim!=null) r.push((commands.landing[i].x-aim)/(mount-innerBolt));
      }
    }
    if (shove) {
      // Stop the half-turn, not the other two axes. Keep the early
      // leveling stroke and the landing boundary conditions.
      at(stop,f);
      r.push(Math.sin(f.yaw)/.004);
    }
    for (const {i,x,z} of supports) {
      const g=commands.landing[i], yaw=g.angle*rad;
      r.push(((x-g.x)*Math.cos(yaw)-(z-g.z)*Math.sin(yaw))/.08);
    }
    let knot=origin, index=0;
    for (let i=first;i<m.pulses.length+returns.length;i++) {
      const p=i<m.pulses.length ? m.pulses[i] : returns[i-m.pulses.length];
      // Rotation about the ball also moves the ankle. Split displacement
      // of the pressure lever from displacement of the leg in the stencil.
      let dx=0,dz=0;
      if (p.grip) {
        const before=neutral[p.foot], ref=strokes[i-first];
        const a=before.angle*rad, b=p.grip.angle*rad, length=.35*settings.shoe*hand;
        dx=(p.foot ? -length : length)*(Math.sin(b)-Math.sin(a));
        dz=p.point[2]-p.grip.z-(ref.point[2]-ref.grip.z)+length*(Math.cos(b)-Math.cos(a));
      }
      let flex,bend,bank;
      const duration=p.onset!==undefined || p.grip && !p.hold ? Math.sqrt(p.width/24) : 1;
      for (const u of phases) {
        const t=m.strike+p.start+u*p.width;
        const [gap,limit,knee,ankle,q,b,h,plantar,banking,twist]=optimizer.leg(knot++,p.onset!==undefined ? t-.25 : t,u,!trial && !pass,dx,dz);
        r.push(gap/.001,limit/.015,knee*effort[index++]*duration);
        // The rolling edge can load the weak axes even with a short
        // resultant lever. Retain the independent raw torque stop.
        if (!shove && i===first) r.push(plantar*duration,banking*duration,twist*duration);
        else r.push(ankle*effort[index++]*duration);
        r.push(Math.max(0,Math.abs(knee)-settings.kneeTorque)/10,Math.max(0,ankle-settings.ankleTorque)/5,
          slip(p,u,at(t-.25,f))/2);
        if (flex!==undefined) {
          const rate=Math.abs(q-flex)*2500/p.width;
          const swing=Math.hypot((b-bend)*Math.cos((h+bank)/2),h-bank)*2500/p.width;
          r.push(rate/settings.kneeSpeed,swing/settings.ankleSpeed,
            Math.max(0,rate-settings.kneeSpeed)/.25,Math.max(0,swing-settings.ankleSpeed)/.25);
        }
        flex=q; bend=b; bank=h;
      }
    }
    rows=r.length;
  }
  const fitted=optimizer.shoot(controls,residual,16);
  if (kick) {
    // The toe-off and catch knots can move well outside the seed stroke.
    // Refresh the articulated stencil, not the free motor or its clock.
    collocate(evaluate(commands,true));
    for (let i=0;i<controls.length;i++) controls[i].value=fitted[i];
    const fittedToe=optimizer.shoot(controls,residual,8);
    if (settings.conditions.sliding) {
      const reference=evaluate(commands,true);
      collocate(reference);
      free=slideDrive(reference,strokes[0],shoes);
      commands.motor=free.path.slice();
      commands.stance={...settings.feet[0]};
      for (let i=controls.length-1;i>=0;i--) {
        const c=controls[i];
        if (['width','onset','rampIn','rampOut'].includes(c.key)) controls.splice(i,1);
        else c.value=/^(lead|rate)/.test(c.key) ? 0 : fittedToe[i];
      }
      controls.push({key:'sweepX',value:.89,scale:.035,lo:-1,hi:1.25},
        {key:'sweepZ',value:-.32,scale:.02,lo:-1,hi:1},
        {key:'press',value:.045,scale:.005,lo:.045,hi:.5});
      if (moments) {
        // Seat the new moving patch with the same catch and landing
        // objective before varying the rear motors again.
        active=controls.filter(c=>c.station!==moments);
      } else {
        // Only the prescribed snap uses its old launch to seed sliding.
        const time=free.end-1;
        active=controls.filter(c=>!c.station && !['rear','front','rearSide','frontSide'].includes(c.key));
        launch={time,goal:reference.at(time)};
      }
      const warm=optimizer.shoot(active,residual,14);
      for (let i=0;i<active.length;i++) active[i].value=warm[i];
      active=controls;
      launch=null;
      const fittedSlide=optimizer.shoot(controls,residual,16);
      collocate(evaluate(commands,true));
      for (let i=0;i<controls.length;i++) controls[i].value=fittedSlide[i];
      optimizer.shoot(controls,residual,8);
    }
  }
  return commands;
}
