import { axleX, halfWidth, innerBolt, mount, profile, railWidth } from './geometry.js';
import { leadingEdge } from './sole.js';
import { inputs } from './loads.js';
import { footMotion } from './foot-motion.js';
import { obstacleClearance } from './obstacle.js';
import { dynamics } from './dynamics.js';
import { canPlant } from './legs.js';
import { capacities, jointDemand } from './actuation.js';
import { takeoff, snap, popWidth, overlap } from './takeoff.js';
import { stockStiffness, steering } from './trucks.js';
import { riderMass } from './anthropometry.js';

export const tricks = ['Hippie jump', 'Ollie', 'Kickflip', 'Heelflip', 'FS pop shove-it', 'BS pop shove-it'];
export const stances = ['Regular', 'Goofy'];
export const modes = ['Normal', 'Switch', 'Fakie', 'Nollie'];
const weight = riderMass*9.81;

// Ball markers and centers of pressure are distinct. On a heelflip the
// rear ball sits heel-side and the guide toes hang over the opposite rail.
const ballOffset=[.035,.035,-.005,.070,.033,.033];
const rearOffset=[0,0,0,-.040,-.025,.025];
// Fitted net drive impulse per kg, not launch velocity. Lower the drive
// and peak snap together, leaving room for the catch and wheel clearance.
const obstacleSpeed=[2.57,2.875,2.76,2.69,2.36,2.36];
// The bone and the turning catch need more leg reach at touchdown.
// Pair the starting height with the impulse, not a translation in flight.
const crouch=[.61,.58,.61,.61,.58,.58];
// Use the outside of the forefoot for leverage on the shorter tail.
// The ball marker stays at the chosen setup position.
const tailPressure=[0,.020,.016,.005,.024,.024];

// Ball-of-foot locations in deck coordinates. Angles are measured
// from across the deck toward the end closest to the shoe. Not universal fits.
export function preset(trick, mode, stance = 0, shoe = .27) {
  const end = mode === 1 || mode === 3 ? 1 : -1;
  const hand = stance === 1 ? -1 : 1;
  const guideAngle=[9,16,35,10,12,12][trick];
  const guideX=trick===0 ? mount : innerBolt-.030-shoe*leadingEdge(guideAngle);
  const feet = [hand,-hand].map((sign,i) => {
    const pop = trick !== 0 && sign === end;
    const popX=(sign > 0 ? .365 : .34)+(trick===1 ? .015 : 0);
    const x = pop ? popX : guideX;
    const z = pop ? rearOffset[trick] : ballOffset[trick];
    const angle = pop ? 5 : guideAngle;
    return {side:i ? 'right' : 'left', pop, x:sign*x,z:hand*z,angle};
  });
  const landing = feet.map(({side}) => ({side,x:.205,z:trick>=4 ? 0 : .025,angle:9}));
  return {...capacities,feet,landing,hand,shoe,share:.5,popScale:1,travelScale:1,spinScale:1,guideScale:1,
    catchScale:1,air:true,wind:0,crosswind:0,stiffness:stockStiffness,carve:0};
}

// Reach is specified from the hips. Project the horizontal rider/board
// separation into deck axes. A half-turn swaps both axes of the stance.
function stancePoint(foot,i,hand) {
  return {...foot,x:foot.x*hand*(i ? -1 : 1),z:foot.z*hand};
}

function gripPoint(settings,i,hand,f,shove) {
  const foot=stancePoint(settings.landing[i],i,hand);
  // At grip share the displacement equally, as for the ollie's brake.
  // Keep the shove's shoe on its landing line. The catch can shift
  // pressure under that sole without repositioning the foot.
  const dx=f.riderX-f.x, dz=f.riderZ-f.z;
  const c=Math.cos(f.yaw), b=Math.sin(f.yaw);
  foot.x+=.5*(c*dx-b*dz);
  if (!shove) foot.z+=.5*(b*dx+c*dz);
  return foot;
}

function experiment(trick,mode,settings) {
  const {feet,hand,share,popScale,spinScale,guideScale,air,wind,crosswind,catchScale}=settings;
  const commands=inputs(trick,mode,hand);
  const direction = mode===1 || mode===2 ? -1 : 1;
  const pop = feet.findIndex(f => f.pop);
  const end = pop<0 ? 0 : Math.sign(feet[pop].x);
  const pulses = [];
  const returns = [];
  function airbornePush(list,foot,start,width,x,z,down,forward,lateral,slide=0) {
    const peak=Math.PI*500/width;
    // The fitted point is the middle of the loaded stroke. Approximate the
    // short section of curved grip by its slope across the stroke.
    const rise=slide ? profile(x+slide/2,z)-profile(x-slide/2,z) : 0;
    const push={foot,start,width,point:[x,.024+profile(x,z),z],strike:true,slide,rise,
      force:[-end*forward*peak,-down*peak,lateral*peak]};
    // The loaded ollie sole resists twisting as it drags across the
    // grip. The normal load limits the couple, not the board heading.
    if (trick===1) push.brakeRadius=.29*settings.shoe;
    list.push(push);
  }
  const jumpImpulse=riderMass*obstacleSpeed[trick];
  const force=pop<0 ? 0 : commands.snapForce*popScale;
  // With no pop the foot leading in the direction of travel goes first.
  const lead=pop<0 ? Number(direction!==hand) : 1-pop;
  const loads=takeoff(weight,jumpImpulse,share,lead,force,trick);
  for (const [foot,curve] of loads.entries()) {
    const {z,pop}=feet[foot];
    const x=feet[foot].x-(pop && end<0 ? tailPressure[trick] : 0);
    // On the heel setup, load the back toes opposite the guide midsole.
    // Equal drive impulses balance across the deck over the shared push.
    const offset=trick===3 ? (pop ? .04-commands.balance : commands.balance-.07) :
      pop ? -rearOffset[trick] : -ballOffset[trick];
    const center=Math.max(-.09,Math.min(.09,z+hand*offset));
    pulses.push({foot,start:0,width:curve.length/2,point:[x,.024+profile(x,center),center],force:[0,-1,0],curve});
  }
  // Transfer momentum while the shoe is still loaded, never during free
  // flight. The sign follows travel, not the end being popped. A hippie
  // jump shares the push between the two unloading shoes.
  const travel=commands.travel*settings.travelScale*(pop<0 ? 1 : popScale);
  const duration=pop<0 ? 16 : 40;
  const peak=direction*travel*Math.PI*500/duration;
  for (let i=0;i<2;i++) {
    if (pop>=0 && i!==pop) continue;
    const fraction=pop>=0 ? 1 : i===0 ? share : 1-share;
    pulses.push({foot:i,start:snap,width:duration,point:pulses[i].point,force:[peak*fraction,0,0]});
  }
  if (pop>=0) {
    const guide=feet[1-pop];
    const width=trick===1 ? 44 : 24;
    // The scoop includes a downward stroke. Shift its share of rebound
    // pressure between the feet without adding a second jump.
    const transfer=commands.scoop ? commands.rear*(1-spinScale) : 0;
    if (commands.scoop) {
      const rear=feet[pop];
      // Start on the same pressure line used during the shared drive;
      // the staggered ball marker rolls onto this point as the tail drops.
      // Push slightly toward the guide end as the tail rises. This keeps
      // the turning couple within the grip available on the tilted kick.
      const down=commands.rear*spinScale;
      airbornePush(pulses,pop,0,width,rear.x,pulses[pop].point[2],down,.18*down,commands.scoop*spinScale);
    }
    // Aim at the pocket, independent of how far back the slide starts.
    const x = -end*(trick===2 || trick===3 ? .335 : commands.scoop ? .34 : .30);
    const drag=commands.scoop ? 0 : -end*(trick===1 ? .066 : .036);
    const limit = Math.min(.098,halfWidth(x+drag/2));
    // Removing a scoop also removes the guide's offset turning lever.
    const reach = trick>=2 ? spinScale : 1;
    const z = Math.min(limit,Math.max(-limit,guide.z+hand*(commands.edge*reach-ballOffset[trick])));
    const down=commands.guide*guideScale;
    airbornePush(pulses,1-pop,0,width,x,z,down+transfer*guideScale,commands.forward*down,commands.side*spinScale*guideScale,drag);
    // When the guide truck leads, let it rise first. Press through the
    // kick later to accelerate the deck ahead and lift the trailing truck.
    if (commands.press) {
      airbornePush(pulses,1-pop,215,70,-end*.343,commands.pressZ,commands.press*guideScale,
        commands.push*guideScale,commands.pressSide*guideScale,-end*.036);
    }
    if (commands.scoop) {
      // Finish closer to the bolts and release before the turning tail
      // carries the rear ankle too far across the rider's recovery path.
      airbornePush(pulses,pop,84,36,end*.325,commands.checkZ*spinScale,commands.check*spinScale,
        commands.push*spinScale,commands.sweep*spinScale);
    }
    if (commands.scoop && catchScale>0) {
      for (const i of [1-pop,pop]) {
        const {x,z}=stancePoint(settings.landing[i],i,-hand);
        const front=i!==pop;
        const across=front ? commands.frontPressure : commands.backPressure;
        airbornePush(returns,i,null,37,x,z+across,(front ? commands.front : commands.back)*catchScale,
          (front ? commands.frontX : commands.backX)*catchScale,(front ? commands.frontZ : commands.backZ)*catchScale);
        returns.at(-1).brakeRadius=.175*settings.shoe;
      }
    } else if (trick===1 && catchScale>0) {
      // Pull back along the rising kick. Its downward and backward loads
      // reverse pitch; delayed guide pressure brakes the return to level.
      const rear=settings.landing[pop], front=settings.landing[1-pop];
      const popFirst=direction===end;
      const rearReach=popFirst ? .092 : .065;
      const frontReach=popFirst ? .080 : .055;
      airbornePush(returns,pop,commands.delay,48,end*(rear.x+rearReach),commands.rearZ+hand*(rear.z-.025),
        commands.rear*catchScale,-commands.pull*catchScale,commands.rearSide*catchScale,end*.08);
      const check=commands.delay+(popFirst ? 120 : 123);
      airbornePush(returns,1-pop,check,36,-end*(front.x+frontReach),commands.frontZ+hand*(front.z-.025),
        commands.front*catchScale,commands.checkAlong*catchScale,commands.frontSide*catchScale,end*.054);
      // Fakie and nollie clear the popped truck first. Let the pull
      // carry through level, then arrest the rebound with that foot.
      if (commands.settle) airbornePush(returns,pop,check+118,42,end*.232,0,commands.settle*catchScale,0,0);
    } else if ((trick===2 || trick===3) && catchScale>0) {
      airbornePush(returns,pop,null,24,end*settings.landing[pop].x,commands.rearZ,
        commands.rear*catchScale,0,commands.rearSide*catchScale);
      airbornePush(returns,1-pop,null,20,-end*settings.landing[1-pop].x,commands.frontZ,
        commands.front*catchScale,0,commands.frontSide*catchScale);
    }
  }
  return {trick,pulses,returns,direction,end,lead,jumpImpulse,travel,snap,overlap,popWidth:pop<0 ? overlap : popWidth,duration:snap+1110,
    // In a loaded squat the hips sit low but the trunk still carries
    // most of the mass. Measure the start from the deck center.
    riderMass,riderOffset:[(feet[0].x+feet[1].x)/2,.018+crouch[trick],(pulses[0].point[2]+pulses[1].point[2])/2],
    gripUntil:snap,velocity:[direction*3.6,0,0],stiffness:settings.stiffness,carve:hand*settings.carve,
    wind:[direction*wind,0,hand*crosswind],density:air ? 1.225 : 0};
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

function meetShoe(push,p,time,strike,settings,shove) {
  const {point,foot}=push;
  const hand=shove ? -settings.hand : settings.hand;
  const grip=gripPoint(settings,foot,hand,p,shove);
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
    // Bias the sole toward the loaded rail only within the remaining range.
    grip.bank=Math.sign(point[2])*Math.min(spare,Math.atan(.006/railWidth));
  }
  point[1]=.024+profile(point[0],point[2]);
  if (!reachable(p,point) || !canPlant(p,settings,grip,foot,hand)) return false;
  grip.plant=time;
  push.grip=grip;
  push.start=time-strike;
  return true;
}

// Estimate braking distance from the current roll rate and the first
// moment of the two half-sine impulses. For planning only, assume the
// guide joins at peak rear load. Its actual contact is solved separately.
function flipEntry(result,rear,guide) {
  const a=rear.force[1]*rear.width, b=guide.force[1]*guide.width;
  const lead=(rear.width+guide.width*b/(a+b))/2;
  const rail=rear.point[2], f={};
  let inverted=false, previous=0;
  for (let t=result.release;t<result.land;t++) {
    result.at(t,f);
    const rate=f.roll-previous; // rad per sample (1 ms)
    previous=f.roll;
    if (upright(f)<0) inverted=true;
    if (!inverted || upright(f)<Math.cos(catchTilt) || Math.abs(f.yaw)>.5) continue;
    if (f.roll*rail<0 || rate*rail>=0 || f.lx*rail>=0) return null;
    if (Math.abs(f.roll)<=Math.abs(rate)*lead) return t;
  }
  return null;
}

// The guide has already leveled the deck on the rise. Intercept the
// incoming truck on the forefoot near the apex, leaving room to brake.
function shoveEntry(result,guide,shoe) {
  const span=.22*shoe, dt=guide.width/1000;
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
        f.lz*config.end<=0 || f.pitch*config.end<=0 || !reachable(f,first.point) ||
        !reachable(run.at(strike+second.start),second.point)) return null;
    run.integrate([...config.pulses,...config.returns],run.duration);
    return time;
  }
  const shove=config.trick>=4;
  const time=shove ? shoveEntry(result,first,settings.shoe) : flipEntry(result,first,second);
  if (time===null) return null;
  const f=run.at(time);
  if (f.gap<.035 || !meetShoe(first,f,time,strike,settings,shove)) return null;
  const pulses=[...config.pulses,first];
  run.integrate(pulses,run.duration);
  // Rear contact on a shove needs both truck alignment under the shoe
  // and at least a quarter of the front half-sine impulse (width/3).
  // On flips the second shoe waits for the low rail to rise.
  for (let t=time+1;t<land;t++) {
    run.at(t,f);
    if (f.gap<=0 || upright(f)<Math.cos(catchTilt)) break;
    if (shove) {
      if (Math.cos(f.yaw)>=0) break;
      if (t-time<first.width/3 || Math.abs(Math.sin(f.yaw))*axleX>.12*settings.shoe) continue;
    } else {
      if (f.lx*second.point[2]>=0) break;
      if (Math.sin(f.roll)*second.point[2]>.006) continue;
    }
    if (meetShoe(second,f,t,strike,settings,shove)) {
      pulses.push(second);
      run.integrate(pulses,run.duration);
      return time;
    }
    break;
  }
  config.returns.pop();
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

// Grip references for the joint planner and the final planted stance.
function ollieReturn(config,settings,result,pull) {
  const {end,returns:[rear,brake],pulses}=config;
  const guide=pulses.find(p=>p.strike);
  const braking=result.strike+brake.start;
  // Hold the high kick through the start of the pull. Allow the guide
  // to finish retracting after the brake before locking both shoes.
  const guideStart=Math.max(result.level,pull);
  const plant=Math.round(result.land-55);
  const frame=result.at(plant);
  return settings.landing.map((foot,i)=>{
    const aim=stancePoint(foot,i,settings.hand);
    const back=i===rear.foot;
    const start=back ? pull : guideStart;
    const duration=back ? rear.width : plant-start;
    const loadedUntil=back ? pull+rear.width : braking+brake.width/2;
    const loadedX=back ? rear.point[0]+rear.slide/2 : brake.point[0];
    const x0=back ? rear.point[0]-rear.slide/2 : guide.point[0]+guide.slide/2-end*.031;
    const z0=back ? rear.point[2] : guide.point[2]-settings.hand*.012;
    function at(time,f,out) {
      const u=Math.min(1,Math.max(0,(time-start)/duration));
      const s=u*u*(3-2*u);
      // Track the rider across the deck while keeping each shoe over
      // its own stroke before retracting toward the bolts.
      const z=aim.z+.5*(Math.sin(f.yaw)*(f.riderX-f.x)+Math.cos(f.yaw)*(f.riderZ-f.z));
      const a=Math.min(1,Math.max(0,(time-start)/(loadedUntil-start)));
      const b=Math.min(1,Math.max(0,(time-loadedUntil)/(plant-loadedUntil)));
      out.x=x0+(loadedX-x0)*a*a*(3-2*a)+(aim.x-loadedX)*b*b*(3-2*b);
      out.z=z0+(z-z0)*s;
    }
    const planted={...aim};
    at(plant,frame,planted);
    return {start,plant,planted,at};
  });
}

function rideAway(run,result,settings,paths,returns,catchTime) {
  const {land,wheels,inFlight,trucks}=result;
  if (trucks.bite!==null) return null;
  const contact=run.at(land);
  const up=1-2*(contact.qx**2+contact.qz**2);
  const nose=1-2*(contact.qy**2+contact.qz**2);
  // A sideways or edge-first impact is not a rideable landing. Do not snap
  // orientation to the nearest trick or reattach feet on a failed launch.
  if (!wheels || inFlight || up<Math.cos(Math.PI/9) || Math.abs(nose)<Math.cos(Math.PI/6)) return null;
  if (supportMargin(contact)<0) {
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
  // Keep a plateau on short strokes; shrinking the entire plateau
  // to zero would double the peak load for the same impulse.
  const ramp=Math.min(40,Math.floor(.21*absorb));
  // The saved touchdown frame already includes that substep's forces.
  // Start the full absorption curve on the next 0.5 ms step.
  const resume=land+.5;
  const pulses=[];
  const feet=settings.landing.map((_,i)=>{
    let pose=paths?.[i].planted;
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
  if (feet.some((f,i)=>Math.abs(f.z)>=halfWidth(f.x) || !canPlant(contact,settings,f,i,hand,0))) return null;
  // For fixed smooth engagement/release ramps a constant middle is
  // the lowest possible peak for this impulse. The two half-area ramps
  // cost one ramp of effective duration. Each shoe supplies half.
  const rise=850, duration=absorb+rise+150;
  const effort=new Float64Array(2*(absorb+rise));
  const peak=500*riderMass*speed/(absorb-ramp);
  effort.fill(peak,0,2*absorb);
  for (let j=0;j<2*ramp;j++) {
    const u=(j+.5)/(2*ramp);
    effort[j]=effort[2*absorb-1-j]=peak*u*u*(3-2*u);
  }
  // Aim for a soft-knee cruising height, not a locked-out leg. Each
  // foot supplies half of m * d²/dt² of a minimum-jerk rise. The two
  // lobes cancel in impulse; air and contact forces still act throughout.
  const bottom=contact.riderY-contact.y-speed*absorb/2000;
  const scale=30*riderMass*(.922-bottom)/(rise*.001)**2;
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
    for (const foot of feet) {
      if (last[foot.side]>foot.peak) { foot.peak=last[foot.side]; foot.time=t; }
    }
    if (last.clearance<trucks.clearance) {
      trucks.clearance=last.clearance;
      trucks.time=t;
      if (last.clearance<=0) { trucks.bite=finish=t; break; }
    }
    if (supportMargin(last)<0) {
      result.balanceLost=finish=t;
      break;
    }
  }
  return {hand,feet,finish,noseTouch,tailTouch,rise,rolling:Math.min(finish,land+absorb),distance:Math.hypot(last.x-contact.x,last.z-contact.z),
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
  const failure=plan.joints.first;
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
    moveFeet:(shoes,frame,time,exchange)=>plan.moveFeet(shoes,frame,Math.min(time,finish),exchange)};
  return Object.assign(bounded,takeoffPeaks(bounded));
}

export async function loadModel(bytes) {
  const solve = await dynamics(bytes);
  return (trick,mode,settings=preset(trick,mode)) => {
    const config=experiment(trick,mode,settings);
    const run=solve(config);
    let result=analyze(run,config);
    const catchTime=intercept(run,result,config,settings);
    if (catchTime!==null) result=analyze(run,config);
    const centerZ=run.at(config.snap).z;
    const paths=trick===1 && catchTime!==null ? ollieReturn(config,settings,result,catchTime) : null;
    const landing=rideAway(run,result,settings,paths,config.returns,catchTime);
    const model={...result,...config,stance:settings.hand<0 ? 1 : 0,mode,settings,landing,catchTime,centerZ,finish:landing?.finish ?? result.land,
      paths,gripDirection:run.gripDirection};
    Object.assign(model,takeoffPeaks(model));
    model.moveFeet=footMotion(model);
    model.joints=jointDemand(model);
    model.obstacle=obstacleClearance(model);
    return enforceLimits(model);
  };
}
