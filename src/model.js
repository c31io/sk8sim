import { axleX, halfWidth, innerBolt, mount, profile, railWidth } from './geometry.js';
import { leadingEdge } from './sole.js';
import { inputs } from './loads.js';
import { ollieFlight } from './ollie.js';
import { spinFlight } from './spin.js';
import { obstacleClearance } from './obstacle.js';
import { dynamics } from './dynamics.js';
import { capacities } from './actuation.js';
import { takeoff, snap, popWidth, overlap } from './takeoff.js';
import { extension, legCommand } from './pop.js';
import { stockStiffness, steering } from './trucks.js';
import { riderMass } from './anthropometry.js';

export const tricks = ['Hippie jump', 'Ollie', 'Kickflip', 'Heelflip', 'FS pop shove-it', 'BS pop shove-it'];
const weight = riderMass*9.81;

// Ball markers and centers of pressure are distinct. On a heelflip the
// rear ball sits heel-side and the guide toes hang over the opposite rail.
const ballOffset=[.035,.035,-.005,.070,.033,.033];
const rearOffset=[0,0,0,-.040,-.010,.010];
// Fitted net drive impulse per kg, not launch velocity. Lower the drive
// and peak snap together, leaving room for the catch and wheel clearance.
const obstacleSpeed=[2.57,2.875,2.76,2.69,2.31,2.31];
// Pair the starting height with the impulse, not a translation in flight.
const crouch=[.61,.60,.61,.61,.61,.61];
// Use the outside of the forefoot for leverage on the shorter tail.
// The ball marker stays at the chosen setup position.
// The scoop starts farther out on the tail, so the same pressure point
// sits closer to the ball without lengthening the loaded pop lever.
const tailPressure=[0,.020,.016,.005,.009,.009];

// Ball-of-foot locations in deck coordinates. Angles are measured
// from across the deck toward the end closest to the shoe. Not universal fits.
export function preset(trick, shoe = .27) {
  const guideAngle=[9,16,35,10,12,12][trick];
  const setback=trick>=4 ? .060 : .030;
  const guideX=trick===0 ? mount : innerBolt-setback-shoe*leadingEdge(guideAngle);
  const feet = [
    {side:'left',pop:false,x:guideX,z:ballOffset[trick],angle:guideAngle},
    trick ? {side:'right',pop:true,x:trick===1 || trick>=4 ? -.355 : -.34,z:rearOffset[trick],angle:trick===4 ? -10 : 5}
          : {side:'right',pop:false,x:-guideX,z:ballOffset[trick],angle:guideAngle}
  ];
  // For spins, missing coordinates are solved. An edited coordinate
  // overrides just that component, not the other shoe or the impulse.
  const landing = feet.map(({side}) => trick>=2 ? {side} : {side,x:.205,z:.025,angle:9});
  const conditions=trick===2 ? {
    activation:false,reach:true,sliding:false,legPop:false,
    loaded:{mode:'auto',target:.03},
    depth:{mode:'preferred',target:.60},
    lead:{mode:'auto',target:.05},
    catch:[mount,mount]
  } : {activation:false};
  return {...capacities,feet,landing,conditions,hand:1,shoe,share:null,popScale:1,travelScale:1,spinScale:1,guideScale:1,
    catchScale:1,air:true,wind:0,crosswind:0,stiffness:stockStiffness,carve:0};
}

// A half-turn swaps both axes of the stance.
function stancePoint(foot,i,hand) {
  return {...foot,x:foot.x*hand*(i ? -1 : 1),z:foot.z*hand};
}

function gripPoint(settings,i,hand,f,shove) {
  // Project rider drift only for the initial shooting estimate or a
  // touchdown without a catch. A solved grip is already deck-relative.
  const foot=stancePoint(settings.landing[i],i,hand);
  const dx=f.riderX-f.x, dz=f.riderZ-f.z;
  const c=Math.cos(f.yaw), b=Math.sin(f.yaw);
  foot.x+=.5*(c*dx-b*dz);
  if (!shove) foot.z+=.5*(b*dx+c*dz);
  return foot;
}

function driveSetup(solve,trick,settings,commands) {
  const {feet,popScale,air,wind,crosswind}=settings;
  const share=settings.share ?? .5;
  const pop = feet.findIndex(f => f.pop);
  const end = pop<0 ? 0 : Math.sign(feet[pop].x);
  const pulses = [];
  const jumpImpulse=riderMass*obstacleSpeed[trick];
  const force=pop<0 ? 0 : commands.snapForce*(commands.leg ? 1 : popScale);
  const lead=0;
  for (const [foot,{z,pop}] of feet.entries()) {
    const x=feet[foot].x-(pop && end<0 ? tailPressure[trick] : 0);
    // On the heel setup, load the back toes opposite the guide midsole.
    // Equal drive impulses balance across the deck over the shared push.
    const offset=trick===3 ? (pop ? .04-commands.balance : commands.balance-.07) :
      pop ? -rearOffset[trick] : -ballOffset[trick];
    const limit=pop && commands.leg ? Math.min(.09,halfWidth(x)) : .09;
    const center=Math.max(-limit,Math.min(limit,z+offset));
    pulses.push({foot,start:0,width:1,point:[x,.024+profile(x,center),center],force:[0,0,0],flat:true});
  }
  const front=pulses[0].point, rear=pulses[1].point;
  const span=front[0]-rear[0];
  // Start over the guide leg, then roll the stance under the extending
  // body. This is a reach relative to the pressure span, not a load split.
  const driveX=(feet[0].x+feet[1].x)/2+(trick===1 ? .040 : 0);
  const cx=end ? front[0]-.26*span : driveX;
  const transfer=cx-driveX;
  const riderOffset=[cx,.018+crouch[trick],0];
  const setup={riderMass,riderOffset,transfer,gripUntil:snap,velocity:[3.6,0,0],stiffness:settings.stiffness,
    carve:settings.carve,wind:[wind,0,crosswind],density:air ? 1.225 : 0};
  // A standing rider supports weight at the pressure points, not at
  // the ball markers. Include the torque from rolling traction: a
  // transfer dN changes the pitch moment by span*dN. Probe only the
  // first half-step, before the drive or the carve has started.
  let support=(cx-rear[0])/span;
  for (let pass=0;pass<2;pass++) {
    pulses[0].force[1]=-weight*support;
    pulses[1].force[1]=-weight*(1-support);
    riderOffset[2]=rear[2]+support*(front[2]-rear[2]);
    const initial=solve({...setup,pulses,duration:0}).at(0);
    support=Math.min(1,Math.max(0,support-2000*initial.riderLz/(span*weight)));
  }
  riderOffset[2]=rear[2]+support*(front[2]-rear[2]);
  const loads=takeoff(weight,jumpImpulse,share,lead,force,trick,support,commands.rollOff,!!commands.leg);
  for (const p of pulses) {
    p.curve=loads[p.foot];
    p.width=p.curve.length/2;
    p.force[1]=-1;
    p.flat=false;
  }
  // Transfer momentum while the shoe is still loaded, never during free
  // flight. The sign follows travel, not the end being popped. A hippie
  // jump shares the push between the two unloading shoes.
  const travel=commands.leg ? 0 : commands.travel*settings.travelScale*(pop<0 ? 1 : popScale);
  const duration=pop<0 ? 16 : 40;
  const peak=travel*Math.PI*500/duration;
  for (let i=0;i<2;i++) {
    if (pop>=0 && i!==pop) continue;
    if (commands.leg) {
      pulses.push({foot:i,start:snap,width:popWidth,point:pulses[i].point,force:[0,0,0],leg:legCommand(commands.leg,settings)});
      continue;
    }
    const fraction=pop>=0 ? 1 : i===0 ? share : 1-share;
    pulses.push({foot:i,start:snap,width:duration,point:pulses[i].point,force:[peak*fraction,0,0]});
  }
  return {trick,pulses,returns:[],direction:1,end,lead,jumpImpulse,travel,snap,overlap,share,popWidth:pop<0 ? overlap : popWidth,duration:snap+1110,
    ...setup};
}

// Apply setup and flick edits to the fitted command, never to a solved
// pressure station. The motor runs in the translating rider frame.
function guideMotor(commands,{feet,shoe,spinScale}) {
  const {motor,stance}=commands;
  const {x,z,angle}=feet[0];
  if (spinScale===1 && shoe===motor[3] && x===stance.x && z===stance.z && angle===stance.angle) return motor;
  const path=motor.slice();
  path[0]+=x-stance.x;
  path[2]+=z-stance.z;
  path[3]=shoe;
  const yaw=(angle-stance.angle)*Math.PI/360, c=Math.cos(yaw), s=Math.sin(yaw);
  for (let j=4;j<path.length;j+=7) {
    path[j+2]*=spinScale;
    // Premultiply the free orientation by the change in setup yaw.
    path[j+3]=c*motor[j+3]+s*motor[j+5];
    path[j+4]=c*motor[j+4]+s*motor[j+6];
    path[j+5]=c*motor[j+5]-s*motor[j+3];
    path[j+6]=c*motor[j+6]-s*motor[j+4];
  }
  return path;
}

function experiment(solve,trick,settings,commands,drive) {
  const config=drive ? {...drive,pulses:drive.pulses.slice(),returns:[]} : driveSetup(solve,trick,settings,commands);
  const {pulses,returns,end}=config;
  const {feet,spinScale,guideScale,catchScale}=settings;
  const pop=feet.findIndex(f=>f.pop);
  function airbornePush(list,foot,start,width,x,z,down,forward,lateral,slide=0,across=0) {
    const peak=Math.PI*500/width;
    // Straight chord of the curved kick, including the toe rolling across it.
    const from=profile(x-slide/2,z-across/2);
    const rise=slide || across ? profile(x+slide/2,z+across/2)-from : 0;
    const height=across ? from+rise/2 : profile(x,z);
    const push={foot,start,width,point:[x,.024+height,z],strike:true,slide,rise,across,
      force:[-end*forward*peak,-down*peak,lateral*peak]};
    list.push(push);
    return push;
  }
  if (pop>=0 && trick!==1) {
    const guide=feet[1-pop];
    const padRadius=.175*settings.shoe;
    const width=commands.width??24;
    if (commands.scoop) {
      // One uninterrupted scoop from rebound to toe-off. Let pressure
      // roll in toward the bolts as the tail turns out under the shoe.
      // Removing the turn leaves the vertical support on the same foot.
      const across=2*commands.scoopZ*spinScale;
      const stroke=airbornePush(pulses,pop,0,118,feet[pop].x+commands.slide/2,pulses[pop].point[2]+across/2,
        commands.rear,commands.motion ? 0 : commands.push*spinScale,commands.motion ? 0 : commands.scoop*spinScale,commands.slide,across);
      stroke.scoop=true;
      if (commands.motion && spinScale) {
        stroke.motion=commands.motion;
        stroke.driveGain=commands.driveGain*spinScale;
      }
    }
    // Aim at the pocket, independent of how far back the slide starts.
    const x = -end*(commands.pocket ?? .335);
    const drag=commands.scoop ? 0 : -end*.036;
    const limit = Math.min(.098,halfWidth(x+drag/2));
    // Removing a scoop also removes the guide's offset turning lever.
    const z = Math.min(limit,Math.max(-limit,guide.z+commands.edge*spinScale-ballOffset[trick]));
    const down=commands.guide*guideScale;
    const flick=trick===2 && commands.motion;
    const stroke=airbornePush(pulses,1-pop,0,width,x,z,down,
      flick ? 0 : commands.forward*down,flick ? 0 : commands.side*spinScale*guideScale,drag);
    if (flick) {
      stroke.transfer=snap+overlap;
      stroke.onset=commands.onset;
      stroke.verticalGain=commands.driveGain;
      if (commands.motor) {
        stroke.motor=guideMotor(commands,settings);
        stroke.rollIn=commands.onset-.25;
      } else {
        stroke.motion=flick;
        stroke.driveGain=commands.driveGain*spinScale;
        stroke.vertical=commands.vertical;
        stroke.rampIn=commands.rampIn;
        stroke.rampOut=commands.rampOut;
      }
    }
    // Build in order of arrival, but keep the controls attached to the
    // physical shoe. The turning deck can reach either foot first.
    if (catchScale>0 && commands.first!=null) for (let j=0;j<2;j++) {
      const i=j ? 1-commands.first : commands.first;
      const front=i!==pop, width=front ? commands.frontWidth : commands.rearWidth;
      if (commands.scoop) {
        const across=front ? commands.frontPressure : commands.backPressure;
        const stroke=airbornePush(returns,i,null,width,0,across-settings.landing[i].z,
          (front ? commands.front : commands.back)*catchScale,front ? commands.frontX*catchScale : 0,
          front ? commands.frontZ*catchScale : 0);
        stroke.passive=!front;
        stroke.brakeRadius=padRadius;
      } else {
        airbornePush(returns,i,null,width,0,front ? commands.frontZ : commands.rearZ,
          (front ? commands.front : commands.rear)*catchScale,0,(front ? commands.frontSide : commands.rearSide)*catchScale);
      }
    }
    // Two nonnegative loads per pad give both total pressure and roll
    // authority even at zero preload. Combine them into one resultant
    // per shoe so the recorded moment arm matches the applied impulse.
    if (returns.length && commands.holdWidth) {
      for (let i=0;i<2;i++) {
        const {foot}=returns[i];
        const toe=foot ? commands.rearToe : commands.frontToe;
        const heel=foot ? commands.rearHeel : commands.frontHeel;
        const load=toe+heel;
        const offset=load ? (commands.scoop ? -1 : 1)*padRadius*(toe-heel)/load : 0;
        const hold=airbornePush(returns,foot,null,commands.holdWidth,0,offset,load*catchScale,0,0);
        hold.hold=true;
      }
    }
  }
  return config;
}

function analyze(run,config) {
  const {at,strike,duration} = run;
  const {end,snap}=config;
  const f={};
  let release=snap+config.overlap,land=0,airborne=false,roll=0,yaw=0,prevRoll=0,prevYaw=0;
  let height=0,airPeak=0,level=null;
  const trucks={clearance:Infinity,time:0,bite:null};
  const wrap = a => a>Math.PI ? a-2*Math.PI : a < -Math.PI ? a+2*Math.PI : a;
  for (let i=0;i<=duration;i++) {
    at(i,f);
    roll+=wrap(f.roll-prevRoll); yaw+=wrap(f.yaw-prevYaw);
    prevRoll=f.roll; prevYaw=f.yaw;
    height=Math.max(height,f.y);
    airPeak=Math.max(airPeak,Math.hypot(f.airX,f.airY,f.airZ));
    if (f.clearance<trucks.clearance) {
      trucks.clearance=f.clearance;
      trucks.time=i;
      if (f.clearance<=0) { trucks.bite=land=i; break; }
    }
    if (i<snap) continue;
    if (!end) {
      if (i>=release+2000*config.jumpImpulse/weight) {land=i;break;}
    } else if (!airborne) {
      if (f.gap>.008 && i>strike && (strike>=0 || i>snap+80)) { airborne=true; release=i; }
      // A grounded miss ends once toe pressure is gone and the wheels
      // still support the deck. Don't integrate a fictitious leg reach
      // through the floor while waiting for a strike that never came.
      else if (strike<0 && i>=snap+config.popWidth && f.contact<4 && f.normalImpulse>0) {
        land=i;
        break;
      }
    } else if (f.gap<=.00001 || f.noseLoad>0 || f.tailLoad>0) {
      // A wheel can rebound within one saved frame. The load records
      // the first contact even if the final half-step has a positive gap.
      land=i;
      break;
    } else if (level===null && f.pitch*end>=0) level=i;
  }
  const inFlight=airborne && !land;
  if (!land) land=duration;
  const wheels=f.contact<4 && f.gap<.003 && (airborne || !end);
  return {snap,release,land,level,roll,yaw,pitch:f.pitch,wheels,height,airPeak,airborne,strike:strike<=land ? strike : -1,at,trucks,
    inFlight};
}

// Coarse horizontal reach and deck-tilt gates precede the leg solve.
const catchTilt=Math.PI/9;
const upright=f=>1-2*(f.qx*f.qx+f.qz*f.qz);
function reachable(p,[a,b,c]) {
  const {qx:x,qy:y,qz:z,qw:w}=p;
  const dx=p.x-p.riderX+(1-2*(y*y+z*z))*a+2*(x*y-w*z)*(b-.018)+2*(x*z+w*y)*c;
  const dz=p.z-p.riderZ+2*(x*z-w*y)*a+2*(y*z+w*x)*(b-.018)+(1-2*(x*x+y*y))*c;
  return dx*dx+dz*dz<=.55**2;
}

function meetShoe(push,p,time,strike,settings,shove,rider) {
  const {point,foot}=push;
  const hand=shove ? -settings.hand : settings.hand;
  const grip=push.estimate ? gripPoint(settings,foot,hand,p,shove) : stancePoint(settings.landing[foot],foot,hand);
  if (Math.abs(grip.z)>=halfWidth(grip.x)) return false;
  point[0]=grip.x;
  if (!shove) {
    // Limit the lever to the part of the rail under this toe or heel.
    const span=settings.shoe*Math.cos(grip.angle*Math.PI/180);
    const reach=(point[2]-grip.z)*hand;
    point[2]=grip.z+hand*Math.max(-.48*span,Math.min(.23*span,reach));
    if (Math.abs(point[2])>halfWidth(grip.x) || point[2]*p.lx>=0) return false;
    const spare=catchTilt-Math.acos(Math.min(1,upright(p)));
    if (spare<0) return false;
    // A heel catch bridges the concave with the length of the shoe;
    // forefoot pressure can rock over the shorter centre-to-rail span.
    const lever=point[2]*hand<0 ? settings.shoe : railWidth;
    grip.bank=Math.sign(point[2])*Math.min(spare,Math.atan(.006/lever));
  }
  point[1]=.024+profile(point[0],point[2]);
  if (!reachable(p,point) || !rider.canPlant(time,settings,grip,foot,hand)) return false;
  grip.plant=time;
  push.grip=grip;
  push.start=time-strike;
  return true;
}

// Predict when the second pad will be within tread reach. Its actual
// interception uses the board re-integrated under the first shoe.
const padReach=.006;
function flipEntry(result,first,second) {
  const a=first.force[1]*first.width, b=second.force[1]*second.width;
  const distance=Math.asin(Math.min(1,padReach/Math.abs(second.point[2])));
  const rail=first.point[2], f={};
  let inverted=false, previous=0;
  for (let t=result.release;t<result.land;t++) {
    result.at(t,f);
    const rate=f.roll-previous; // rad per sample (1 ms)
    previous=f.roll;
    if (upright(f)<0) inverted=true;
    if (!inverted || upright(f)<Math.cos(catchTilt) || Math.abs(f.yaw)>.5) continue;
    if (f.roll*rail<0 || rate*rail>=0 || f.lx*rail>=0) return null;
    const eta=Math.max(0,Math.abs(f.roll)-distance)/Math.abs(rate);
    const lead=(a*.5*first.width+b*(.5*second.width+eta))/(a+b);
    if (Math.abs(f.roll)<=Math.abs(rate)*lead) return t;
  }
  return null;
}

// Intercept a moving truck within a forefoot's width, when the vertical
// velocity can change sign during the braking stroke.
function shoveEntry(result,first,shoe) {
  const span=.165*shoe, dt=first.width/1000;
  const f=result.at(result.release);
  for (let t=result.release;t<result.land;t++) {
    result.at(t,f);
    if (f.yaw*f.ly<=0 || Math.cos(f.yaw)>=0 || Math.abs(Math.sin(f.yaw))*axleX>span ||
        upright(f)<Math.cos(catchTilt) || Math.abs(f.vy)>9.81*dt/2) continue;
    return t;
  }
  return null;
}

function intercept(run,result,config,settings) {
  const [first,second]=config.returns;
  if (!first || !result.airborne || result.strike<0) return null;
  const {strike,land}=result;
  if (config.trick===1) {
    // An ollie is a continuous drag and pull, not a free-spinning catch.
    const time=strike+first.start;
    if (time<=result.release || time>=land) return null;
    const f=run.at(time);
    if (f.gap<.035 || upright(f)<Math.cos(Math.PI/6) || Math.abs(f.yaw)>.5 ||
        f.lz*config.end<=0 || f.pitch*config.end<=0) return null;
    const applied=config.pulses.slice();
    for (const p of config.returns) {
      if (!reachable(run.at(strike+p.start),p.point)) break;
      applied.push(p);
      run.integrate(applied,run.duration);
    }
    config.returns.length=applied.length-config.pulses.length;
    return config.returns.length ? time : null;
  }
  const shove=config.trick>=4;
  const time=shove ? shoveEntry(result,first,settings.shoe) : flipEntry(result,first,second);
  if (time===null) return null;
  const f=run.at(time);
  if (f.gap<.035 || !meetShoe(first,f,time,strike,settings,shove,run.rider)) return null;
  const pulses=[...config.pulses,first];
  run.catchAt(pulses,time,land);
  // The next shoe needs the narrower pad under the ball over a truck
  // or the rising rail. A missed interception leaves just one shoe.
  for (let t=time+1;t<land;t++) {
    run.at(t,f);
    if (f.gap<=0 || upright(f)<Math.cos(catchTilt)) break;
    if (shove) {
      if (Math.cos(f.yaw)>=0) break;
      if (Math.abs(Math.sin(f.yaw))*axleX>.095*settings.shoe) continue;
    } else {
      if (f.lx*second.point[2]>=0) break;
      if (Math.sin(f.roll)*second.point[2]>padReach) continue;
    }
    if (meetShoe(second,f,t,strike,settings,shove,run.rider)) {
      pulses.push(second);
      // No overlapping pressure points on one sole. The remaining
      // angular momentum and both normal loads determine deck tilt.
      const start=Math.max(first.start+first.width,second.start+second.width);
      for (let i=2;i<config.returns.length;i++) {
        const p=config.returns[i], grip=config.returns[i-2].grip;
        p.start=start;
        p.grip=grip;
        p.point[0]=grip.x;
        const limit=halfWidth(grip.x);
        p.point[2]=Math.max(-limit,Math.min(limit,grip.z+p.point[2]));
        // The planted sole bridges the concave. Its resultant lies on
        // the chord between rail supports, not down in the hollow.
        p.point[1]=.024+profile(grip.x,limit);
        pulses.push(p);
      }
      run.catchAt(pulses,t);
      return time;
    }
    break;
  }
  config.returns.length=1;
  return time;
}

// Signed distance of the rider's plumb line from a projected wheel edge.
function edge(ax,az,bx,bz) {
  return (ax*bz-az*bx)/Math.hypot(bx-ax,bz-az);
}

// Each rolling truck has its own projected track and steering angle. The
// footprint is a quadrilateral; it need not be rectangular or symmetric.
export function supportMargin(f) {
  const {qx:x,qy:y,qz:z,qw:w,tailLean:t,noseLean:n}=f;
  const xx=1-2*(y*y+z*z), xz=2*(x*z-w*y);
  const yx=2*(x*y-w*z), yz=2*(y*z+w*x);
  const zx=2*(x*z+w*y), zz=1-2*(x*x+y*y);
  const dx=f.x-f.riderX-.055*yx, dz=f.z-f.riderZ-.055*yz;
  const tx=dx-axleX*xx, tz=dz-axleX*xz, nx=dx+axleX*xx, nz=dz+axleX*xz;
  const u=.076*Math.cos(t), v=.076*Math.cos(n);
  const a=-u*Math.sin(t*steering), b=-.076*Math.sin(t), c=u*Math.cos(t*steering);
  const d=v*Math.sin(n*steering), e=-.076*Math.sin(n), g=v*Math.cos(n*steering);
  const sx=a*xx+b*yx+c*zx, sz=a*xz+b*yz+c*zz;
  const hx=d*xx+e*yx+g*zx, hz=d*xz+e*yz+g*zz;
  return Math.min(edge(tx-sx,tz-sz,nx-hx,nz-hz),edge(nx-hx,nz-hz,nx+hx,nz+hz),
    edge(nx+hx,nz+hz,tx+sx,tz+sz),edge(tx+sx,tz+sz,tx-sx,tz-sz));
}

// A search may only select a completed attempt, not a diagnostic replay
// of rejected loads. A level board alone does not establish a maneuver.
export function rolloutMargin(m) {
  const {trick,landing,land,finish,trucks}=m;
  if (!landing || m.requested || m.conditionMiss || m.joints.first || !m.wheels || m.inFlight ||
      m.balanceLost!=null || trucks.bite!==null || !(trucks.clearance>0) || !(m.obstacle.clearance>0) ||
      m.airborne!==(trick!==0) || (trick>=2 && m.catchTime===null) ||
      landing.noseTouch==null || landing.tailTouch==null || !(land<landing.rolling && landing.rolling+landing.rise<finish))
    return null;
  const turn=Math.PI*m.settings.hand;
  const roll=m.roll-(trick===2 ? -2*turn : trick===3 ? 2*turn : 0);
  const yaw=m.yaw-(trick===4 ? turn : trick===5 ? -turn : 0);
  const exit=m.at(finish);
  if (!(Math.hypot(roll,yaw,m.pitch)<Math.PI/12 && exit.contact<4 && upright(exit)>.98 &&
      exit.vx*m.direction>0 && exit.riderVx*m.direction>0 && Math.abs(exit.riderVy)<.01)) return null;
  return landing.margin>=0 ? landing.margin : null;
}

// The landing setup is a boundary condition, not a path from the kick.
// Share the lateral rider offset when the shoes settle, then hold grip.
function olliePlant(settings,result) {
  // Settle over the final deck-width of descent, not at a fixed time.
  let plant=result.land;
  const f=result.at(plant);
  while (plant>result.release && f.gap<2*railWidth) result.at(--plant,f);
  const lateral=Math.sin(f.yaw)*(f.riderX-f.x)+Math.cos(f.yaw)*(f.riderZ-f.z);
  const feet=settings.landing.map((foot,i)=>{
    const grip=stancePoint(foot,i,settings.hand);
    grip.z+=.5*lateral;
    return grip;
  });
  return {plant,feet};
}

function rideAway(run,result,settings,drag,returns,catchTime) {
  const {land,wheels,inFlight,trucks}=result;
  if (trucks.bite!==null) return null;
  const contact=run.at(land);
  const up=1-2*(contact.qx**2+contact.qz**2);
  const nose=1-2*(contact.qy**2+contact.qz**2);
  // A sideways or edge-first impact is not a rideable landing. Do not snap
  // orientation to the nearest trick or reattach feet on a failed launch.
  if (!wheels || inFlight || up<Math.cos(Math.PI/9) || Math.abs(nose)<Math.cos(Math.PI/6)) return null;
  let margin=supportMargin(contact);
  if (margin<0) {
    result.balanceLost=land;
    return null;
  }

  trucks.clearance=contact.clearance;
  trucks.time=land;
  const hand=settings.hand*Math.sign(nose);
  // A symmetric stop drops the COM by v*T/2. Reserve room for the
  // knees instead of using the airborne tuck as a loaded squat.
  const speed=Math.max(0,-contact.riderVy);
  const travel=contact.riderY-contact.y-.54;
  const absorb=speed ? Math.min(300,Math.floor(2000*travel/speed)) : 300;
  if (travel<0 || absorb<80) return null;
  // The saved touchdown frame already includes that substep's forces.
  // Start the full absorption curve on the next 0.5 ms step.
  const resume=land+.5;
  const pulses=[];
  const feet=settings.landing.map((_,i)=>{
    let pose=drag?.feet[i];
    if (!pose && catchTime!==null) {
      const push=returns.find(p=>p.foot===i);
      if (push) {
        pose=push.grip;
      }
    }
    if (!pose) {
      // Without an airborne plant, the shoes meet the deck at touchdown.
      pose=gripPoint(settings,i,hand,contact,false);
      pose.plant=land;
    }
    pose.peak=0;
    pose.time=land;
    return pose;
  });
  if (feet.some((f,i)=>Math.abs(f.z)>=halfWidth(f.x) || !run.rider.canPlant(land,settings,f,i,hand,0))) return null;
  // One half-sine on top of body weight, shared equally. The N midpoint
  // samples sum to csc(pi/(2N)); normalize the discrete stopping impulse.
  const rise=850, duration=absorb+rise+150+(settings.extraRide ?? 0);
  const effort=new Float64Array(2*(absorb+rise));
  const step=Math.PI/(2*absorb);
  const peak=1000*riderMass*speed*Math.sin(step/2);
  for (let j=0;j<absorb;j++) {
    effort[j]=effort[2*absorb-1-j]=peak*Math.sin((j+.5)*step);
  }
  // Aim for a soft-knee cruising height, not a locked-out leg. Each
  // foot supplies half of m * d²/dt² of a minimum-jerk rise. The two
  // lobes cancel in impulse; air and contact forces still act throughout.
  const bottom=contact.riderY-contact.y-speed*absorb/2000;
  const cruising=.932;
  const scale=30*riderMass*(cruising-bottom)/(rise*.001)**2;
  for (let j=0;j<2*rise;j++) {
    const u=(j+.5)/(2*rise);
    effort[2*absorb+j]=scale*u*(1-u)*(1-2*u);
  }
  // Load just behind the ball to shorten the ankle lever. After a
  // half-turn the planted balls already straddle the board centerline.
  const midsole=hand*(nose<0 ? 0 : result.airborne && !returns.length ? .025 : .020);
  feet.forEach(({x,z},i)=>{
    z-=midsole;
    const point=[x,.024+profile(x,z),z];
    pulses.push({foot:i,point,start:resume,width:duration+.5,force:[0,-weight/2,0],flat:true});
    pulses.push({foot:i,point,start:resume,width:absorb+rise,force:[0,-1,0],curve:effort});
  });
  let finish=land+duration;
  let noseTouch=contact.noseLoad>0 ? land : null, tailTouch=contact.tailLoad>0 ? land : null;
  run.integrate(pulses,finish,land);
  const last={};
  for (let t=land+1;t<=finish;t++) {
    run.at(t,last);
    if (noseTouch===null && last.noseLoad>0) noseTouch=t;
    if (tailTouch===null && last.tailLoad>0) tailTouch=t;
    if (last.clearance<trucks.clearance) {
      trucks.clearance=last.clearance;
      trucks.time=t;
      if (last.clearance<=0) { trucks.bite=finish=t; break; }
    }
    margin=Math.min(margin,supportMargin(last));
    if (margin<0) {
      result.balanceLost=finish=t;
      break;
    }
  }
  return {hand,feet,finish,noseTouch,tailTouch,margin,rise,rolling:Math.min(finish,land+absorb),distance:Math.hypot(last.x-contact.x,last.z-contact.z),
    speed:Math.hypot(last.vx,last.vz)};
}

function takeoffPeaks({settings,snap,popWidth,land,at}) {
  const feet=settings.feet.map(foot=>({...foot,peak:0,time:0}));
  const f={};
  let driveTime=0,drivePeak=0;
  for (let t=0;t<=Math.min(snap+popWidth,land);t++) {
    at(t,f);
    if (t<snap && f.left+f.right>drivePeak) {
      drivePeak=f.left+f.right;
      driveTime=t;
    }
    for (const foot of feet) {
      if (f[foot.side]>foot.peak) {foot.peak=f[foot.side];foot.time=t;}
    }
  }
  return {feet,driveTime,drivePeak};
}

// As with wheel bite, stop the run rather than pretend an impossible
// reaction was supplied. Keep the requested solution for diagnosis only.
// In particular, no part of a later catch or roll-away counts as a result.
function enforceLimits(plan) {
  const failure=plan.conditionMiss ?? plan.joints.first;
  if (!failure) return plan;
  const finish=Math.max(0,failure.time-1), land=Math.min(finish,plan.land);
  const at=(t,out)=>plan.at(Math.min(finish,t),out);
  const result=analyze({at,strike:plan.strike,duration:land},plan);
  const {trucks}=result;
  const f=at(land);
  for (let t=land+1;t<=finish;t++) {
    at(t,f);
    if (f.clearance<trucks.clearance) {trucks.clearance=f.clearance;trucks.time=t;}
  }
  const obstacle=plan.obstacle && {...plan.obstacle};
  if (obstacle && (obstacle.x-f.x)*plan.direction>-.42) {
    obstacle.clearance=null;
    obstacle.time=finish;
  }
  const bounded={...plan,...result,requested:plan,finish,land,at,obstacle,
    landing:null,balanceLost:undefined,catchTime:plan.catchTime<=finish ? plan.catchTime : null,
    poseAt:(shoes,frame,time,exchange)=>plan.poseAt(shoes,frame,Math.min(time,finish),exchange)};
  return Object.assign(bounded,takeoffPeaks(bounded));
}

export async function loadModel(bytes,ollieSearch) {
  const solve = await dynamics(bytes);
  // Shoot the reference drive before fitting the airborne contacts.
  // A transfer dJ changes pitch momentum by (xFront-xRear)*dJ.
  // The ollie has a distinct release before the guide starts to drag.
  // Cancel the pitch impulse there, not after the leveling stroke.
  const drive=new Map();
  function balanceDrive(trick,p,commands) {
    const ollie=trick===1, stop=ollie ? snap+popWidth : snap+240;
    for (let pass=0;pass<(ollie ? 4 : 2);pass++) {
      const c=experiment(solve,trick,p,commands), run=solve({...c,duration:stop});
      const [a,b]=c.pulses;
      let impulse=0;
      for (let j=0;j<2*(snap+overlap);j++) impulse+=a.curve[j]+b.curve[j];
      impulse=(impulse-(commands.snapForce??0)*overlap)/2000;
      let leverage=(a.point[0]-b.point[0])*impulse;
      let budget=run.at(stop).riderLz;
      if (!ollie) {
        // Overlapping strokes have no isolated pop endpoint. Weight
        // the flight more heavily than the higher-inertia approach.
        const f={}, approach=.20;
        let integrated=0;
        for (let t=0;t<stop;t++) integrated+=run.at(t,f).riderLz;
        const flight=2000*Math.max(0,f.riderVy)/9.81;
        budget=approach*integrated+(flight+(1-approach)*stop)*f.riderLz;
        leverage*=stop+flight-approach*snap*4/7;
      }
      p.share=Math.min(.90,Math.max(.10,p.share-budget/leverage));
    }
  }
  let extensionPlan;
  function rearDrive() {
    if (extensionPlan) return extensionPlan;
    const commands={...inputs(2),leg:extension(),guide:2.50319,forward:1.1,side:-.21754,edge:-.049333};
    return extensionPlan={share:.677,commands};
  }
  function referenceDrive(trick) {
    if (drive.has(trick)) return drive.get(trick);
    const p=preset(trick), commands={...inputs(trick)};
    p.share=.5;
    balanceDrive(trick,p,commands);
    if (trick && !commands.scoop) {
      // A separate pop ends before the airborne contacts. Fit its share
      // of the jump impulse on the original drive, not an edited attempt.
      // Preserve the board's upward speed and pitch momentum at toe-off
      // while trading the short snap against the longer two-foot push.
      const off=snap+popWidth;
      const c=experiment(solve,trick,p,commands);
      c.duration=off+150;
      c.returns=[];
      const run=solve(c), {optimizer,rider}=run;
      const start={...analyze(run,c),...c,settings:p,feet:p.feet,finish:c.duration,catchTime:null};
      const target=run.at(off);
      rider.fit(start,false);
      rider.captureDrive();
      const f={};
      optimizer.shoot([{value:commands.snapForce,scale:10,lo:0,hi:1040}],([peak],r)=>{
        commands.snapForce=peak;
        const trial=driveSetup(solve,trick,p,commands);
        solve({...trial,duration:off}).at(off,f);
        r.length=0;
        r.push((f.vy-target.vy)/.20,(f.lz-target.lz)/.10);
        const effort=optimizer.driveEffort(snap,off-1);
        for (let t=snap;t<off;t++) r.push(.1*effort[2*t],.1*effort[2*t+1]);
      },6);
      balanceDrive(trick,p,commands);
    }
    const plan={share:p.share,commands};
    drive.set(trick,plan);
    return plan;
  }
  // Fit a reference effort, then perturb it open-loop just like the other
  // experiments. Don't silently rescue a disabled pop, guide or catch.
  let reference,stance;
  // Label recovery only after the solve: the rear stroke that takes
  // the most forward momentum out of the deck begins the return.
  function applyContacts(config,contacts,{guideScale,catchScale}) {
    let pull=null;
    for (const p of contacts) if (p.foot===1 && p.force[0]<0 &&
        (!pull || p.force[0]*p.width<pull.force[0]*pull.width)) pull=p;
    for (const {foot,start,width,point,slide,rise,force,brakeRadius,rollIn} of contacts) {
      const recovery=pull && start>=pull.start;
      const scale=recovery ? catchScale : foot===config.lead ? guideScale : 1;
      if (recovery && !scale) continue;
      const contact={foot,start,width,point:point.slice(),slide,rise,brakeRadius,rollIn,strike:true,force:force.map(v=>v*scale)};
      (recovery ? config.returns : config.pulses).push(contact);
    }
  }
  function planOllie(config,settings) {
    const {shoe,landing}=settings;
    const key=[shoe,settings.conditions.activation,...landing.flatMap(p=>[p.x,p.z,p.angle])].join('/');
    if (key!==stance) {
      const {share,commands}=referenceDrive(1);
      const baseline={...preset(1,shoe),conditions:settings.conditions,landing,share};
      const launch=solve({...experiment(solve,1,baseline,commands),duration:snap+110});
      reference=ollieFlight(launch,baseline,contacts=>{
        const trial=experiment(solve,1,baseline,commands);
        applyContacts(trial,contacts,baseline);
        return assemble(trial,baseline);
      },ollieSearch);
      stance=key;
    }
    applyContacts(config,reference,settings);
  }
  // Perturb the same reference effort on edited attempts. During
  // shooting, sweep the board without solving an entire rig per column.
  const spinPlans=new Map();
  function spinning(trick,conditions,plan) {
    // For a joint-driven pop even the guide seed has no reach goal.
    // Explicit follow-through edits affect the final motion only.
    const aims=conditions?.catch;
    const loaded=conditions.loaded?.mode==='preferred' ? conditions.loaded.target : null;
    const previous=spinPlans.get(trick);
    const {activation,sliding,legPop}=conditions??{};
    const reach=legPop ? false : conditions?.reach;
    if (!previous || previous.loaded!==loaded || previous.activation!==activation || previous.legPop!==legPop ||
        previous.reach!==reach || previous.sliding!==sliding || aims?.some((x,i)=>x!==previous.aims[i])) {
      const baseline=preset(trick);
      baseline.conditions={...conditions,reach};
      baseline.share=plan.share;
      // Start near the mounts. Only the first, unarticulated pass uses
      // the drift estimate. All subsequent trials supply both stations.
      baseline.landing=baseline.feet.map(({side})=>({side,x:.205,z:trick>=4 ? 0 : .025,angle:9}));
      let drive,search,peak,rollOff,travel,leg;
      const fit=spinFlight(trick,plan.commands,(commands,articulate=false)=>{
        if (commands.landing) baseline.landing=commands.landing;
        // The fitted pop can change wheel release and strike. Only reuse
        // the launch checkpoint while its whole drive is unchanged.
        if (peak!==commands.snapForce || rollOff!==commands.rollOff || travel!==commands.travel || leg!==commands.leg) {
          ({snapForce:peak,rollOff,travel,leg}=commands);
          drive=driveSetup(solve,trick,baseline,commands);
          search=undefined;
        }
        const config=experiment(solve,trick,baseline,commands,drive);
        if (!commands.landing) for (const stroke of config.returns) stroke.estimate=true;
        // Roll-away replaces the live board inputs.
        if (articulate) search=undefined;
        else if (search) search.relaunch(config.pulses,legPop ? snap : trick===2 ? snap+overlap : undefined);
        else search=solve(config,true);
        const model=assemble(config,baseline,{articulate,run:search});
        model.obstacle=obstacleClearance(model);
        if (!commands.landing) model.margin=supportMargin(model.at(model.land));
        return model;
      });
      spinPlans.set(trick,{aims:aims?.slice(),loaded,activation,reach,sliding,legPop,fit});
    }
    return spinPlans.get(trick).fit;
  }
  function assemble(config,settings,{articulate=true,record,refine=false,run=solve(config)}={}) {
    const {trick}=config;
    if (settings.conditions?.legPop) {
      config.popWidth=run.leg[0];
      if (articulate) {
        const [width,hip,knee,ankle,kneeRate,ankleRate]=run.leg;
        config.rearDrive={off:config.snap+width,hip,knee,ankle,kneeRate,ankleRate};
      }
    }
    let result=analyze(run,config);
    // The motor runs on the rider clock. Convert only the pose/event
    // offset after finding this trial's actual wood impact.
    if (trick===2) for (const p of config.pulses) if (p.onset!==undefined) {
      if (p.motor && run.tail[2]) {
        p.onset=run.tail[0];
        p.width=run.tail[1]-p.onset;
      }
      p.start=p.onset-result.strike;
    }
    const catchTime=intercept(run,result,config,settings);
    if (catchTime!==null) result=analyze(run,config);
    const centerZ=run.at(config.snap).z;
    const drag=trick===1 && catchTime!==null ? olliePlant(settings,result) : null;
    const landing=articulate ? rideAway(run,result,settings,drag,config.returns,catchTime) : null;
    const model={...result,...config,settings,landing,catchTime,centerZ,finish:landing?.finish ?? result.land,
      drag,gripDirection:run.gripDirection};
    if (articulate) {
      if (trick===2 && model.pulses.some(p=>p.onset!==undefined)) model.tail=run.response();
      model.feet=settings.feet;
      if (trick===2 && refine && model.strike>=0) {
        const p=model.pulses.find(p=>p.onset!==undefined);
        const f={};
        let peak=0;
        for (let t=Math.ceil(p.onset-.25);t<p.onset+p.width-.25;t++) {
          if (model.at(t,f).left>peak) {
            peak=f.left;
            p.peak=t;
          }
        }
      }
      run.rider.fit(model,refine);
      if (refine || trick>=2) run.rider.measure(model,refine,record);
      Object.assign(model,takeoffPeaks(model));
      if (record) model.frames=run.snapshot(model.finish);
    } else {
      model.optimizer=run.optimizer;
      if (settings.conditions?.legPop) model.leg=run.leg;
    }
    return model;
  }
  return (trick,settings=preset(trick),record) => {
    const plan=settings.conditions?.legPop ? rearDrive() : referenceDrive(trick);
    if (settings.share===null) settings={...settings,share:plan.share};
    const commands=trick>=2 ? spinning(trick,settings.conditions,plan) : plan.commands;
    if (commands.landing) {
      const landing=commands.landing.map((grip,i)=>({...grip,...settings.landing[i]}));
      settings={...settings,landing};
    }
    const config=experiment(solve,trick,settings,commands);
    if (trick===1) planOllie(config,settings);
    const model=assemble(config,settings,{record,refine:true});
    model.obstacle??=obstacleClearance(model);
    return enforceLimits(model);
  };
}
