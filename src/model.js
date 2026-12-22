import { halfWidth, profile } from './geometry.js';
import { inputs } from './loads.js';
import { elevatedInputs } from './high-loads.js';
import { footMotion } from './foot-motion.js';
import { obstacleClearance } from './obstacle.js';
import { dynamics } from './dynamics.js';
import { canPlant } from './legs.js';
import { capacities, jointDemand } from './actuation.js';
import { landingLoads, recovery } from './insole.js';
import { takeoff, snap, popWidth, overlap } from './takeoff.js';
import { stockStiffness, steering } from './trucks.js';

export const tricks = ['Hippie jump', 'Ollie', 'Kickflip', 'Heelflip', 'FS pop shove-it', 'BS pop shove-it'];
export const stances = ['Regular', 'Goofy'];
export const modes = ['Normal', 'Switch', 'Fakie', 'Nollie'];
export const surfaces = ['Smooth', 'Rough'];
const weight = 65*9.81;

// Ball markers and centers of pressure are distinct. On a heelflip the
// rear ball sits heel-side and the guide toes hang over the opposite rail.
const ballOffset=[.035,.035,-.005,.070,.033,.033];
const obstacleSpeed=[2.70,2.96,2.90,2.80,2.80,2.80];

// Ball-of-foot locations in deck coordinates. Angles are measured
// from across the deck toward the end closest to the shoe. Not universal fits.
export function preset(trick, mode, stance = 0) {
  const end = mode === 1 || mode === 3 ? 1 : -1;
  const hand = stance === 1 ? -1 : 1;
  const feet = [hand,-hand].map((sign,i) => {
    const pop = trick !== 0 && sign === end;
    const x = pop ? (sign > 0 ? .365 : .34) : [.18,.12,.105,.125,.16,.16][trick];
    const z = pop ? (trick===3 ? -.04 : 0) : ballOffset[trick];
    const angle = pop ? 5 : [9,16,35,10,12,12][trick];
    return {side:i ? 'right' : 'left', pop, x:sign*x,z:hand*z,angle};
  });
  const landing = feet.map(({side}) => ({side,x:.18,z:trick>=4 ? 0 : .025,angle:9}));
  return {...capacities,feet,landing,hand,shoe:.27,share:.5,popScale:1,travelScale:1,spinScale:1,guideScale:1,
    boned:trick===1,high:false,catchScale:1,air:true,wind:0,crosswind:0,stiffness:stockStiffness,carve:0};
}

// Reach is specified from the hips. Project the horizontal rider/board
// separation into deck axes. A half-turn swaps both axes of the stance.
function stancePoint(foot,i,hand) {
  return {...foot,x:foot.x*hand*(i ? -1 : 1),z:foot.z*hand};
}

function trackHips(out,aim,f,share) {
  const dx=f.riderX-f.x, dz=f.riderZ-f.z;
  const c=Math.cos(f.yaw), b=Math.sin(f.yaw);
  out.x=aim.x+share*(c*dx-b*dz);
  out.z=aim.z+share*(b*dx+c*dz);
}

function gripPoint(settings,i,hand,f,shove) {
  const foot=stancePoint(settings.landing[i],i,hand);
  // At grip share the displacement equally, as for the ollie's brake.
  // Keep the shove's shoe on its landing line. The catch can shift
  // pressure under that sole without repositioning the foot.
  const line=foot.z;
  trackHips(foot,foot,f,.5);
  if (shove) foot.z=line;
  return foot;
}

function experiment(trick,mode,surface,settings) {
  const {feet,hand,share,popScale,spinScale,guideScale,air,wind,crosswind,boned,catchScale}=settings;
  const drive=settings.high ? elevatedInputs : inputs;
  const commands=drive(trick,mode,settings.fixedSurface ?? surface,hand,boned);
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
    list.push({foot,start,width,point:[x,.024+profile(x,z),z],strike:true,slide,rise,
      force:[-end*forward*peak,-down*peak,lateral*peak]});
  }
  // The classic ollie has no airborne brake and needs a longer jump.
  const classic=trick===1 && !boned;
  const speed=settings.high ? (classic ? 3.72 : obstacleSpeed[trick]) : Math.sqrt(2*9.81*1.70*.15);
  const jumpImpulse=65*speed;
  const force=pop<0 ? 0 : commands.snapForce*popScale;
  const loads=takeoff(weight,jumpImpulse,share,pop,force,trick>=4,settings.high,classic);
  for (const [foot,curve] of loads.entries()) {
    const {x,z,pop}=feet[foot];
    // On the heel setup, load the back toes opposite the guide midsole.
    // Equal drive then balances about the centerline; edits still move it.
    const offset=trick===3 ? (pop ? .03 : -.06) : pop ? 0 : -ballOffset[trick];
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
    const width=boned ? 44 : 24;
    // The scoop includes a downward stroke. Shift its share of rebound
    // pressure between the feet without adding a second jump.
    const transfer=commands.scoop ? commands.rear*(1-spinScale) : 0;
    if (commands.scoop) {
      const rear=feet[pop];
      airbornePush(pulses,pop,0,width,rear.x,rear.z,commands.rear*spinScale,0,commands.scoop*spinScale);
    }
    const slide = [.0,.18,.19,.17,.14,.14][trick];
    const x = -end*Math.min(.342,Math.abs(guide.x)+slide);
    const drag=commands.scoop ? 0 : -end*(boned ? .066 : .036);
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
    if (commands.scoop && catchScale>0) {
      const {x,z}=stancePoint(settings.landing[1-pop],1-pop,-hand);
      // Spread pressure along the planted sole, not just the ball. The
      // offset sets the roll moment; the friction couple is load-limited.
      airbornePush(returns,1-pop,null,settings.high ? 74 : 56,x,z+commands.pressure,commands.front*catchScale,0,0);
      returns[0].brakeRadius=.29*settings.shoe;
    } else if (boned && catchScale>0) {
      // Pull back along the rising kick. Its downward and backward loads
      // reverse pitch; delayed guide pressure brakes the return to level.
      const rear=settings.landing[pop], front=settings.landing[1-pop];
      const popFirst=direction===end;
      const rearReach=settings.high ? (popFirst ? .117 : .09) : .032;
      const frontReach=settings.high ? (popFirst ? .105 : .08) : .036;
      airbornePush(returns,pop,commands.delay,48,end*(rear.x+rearReach),commands.rearZ+hand*(rear.z-.025),
        commands.rear*catchScale,-(commands.pull??1.25)*catchScale,commands.rearSide*catchScale,end*.08);
      const check=commands.delay+(settings.high ? (popFirst ? 120 : 123) : 46);
      airbornePush(returns,1-pop,check,36,-end*(front.x+frontReach),commands.frontZ+hand*(front.z-.025),
        commands.front*catchScale,(commands.checkAlong??0)*catchScale,commands.frontSide*catchScale,end*.054);
      // Fakie and nollie clear the popped truck first. Let the pull
      // carry through level, then arrest the rebound with that foot.
      if (commands.settle) airbornePush(returns,pop,check+118,42,end*.232,0,commands.settle*catchScale,0,0);
    } else if ((trick===2 || trick===3) && catchScale>0) {
      airbornePush(returns,pop,null,24,end*.18,commands.rearZ,
        commands.rear*catchScale,0,(commands.rearSide??0)*catchScale);
      airbornePush(returns,1-pop,null,20,-end*.18,commands.frontZ,
        commands.front*catchScale,0,(commands.frontSide??0)*catchScale);
    }
  }
  return {pulses,returns,direction,end,jumpImpulse,travel,snap,overlap,popWidth:pop<0 ? overlap : popWidth,duration:snap+(settings.high ? 1110 : 820),
    // In a loaded squat the hips sit low but the trunk still carries
    // most of the mass. Measure the start from the deck center.
    riderMass:65,riderOffset:[(feet[0].x+feet[1].x)/2,.018+.52,(pulses[0].point[2]+pulses[1].point[2])/2],
    gripUntil:snap,velocity:[direction*3.6,0,0],stiffness:settings.stiffness,carve:hand*settings.carve,
    position:[0,surface ? .066 : .064,0], amplitude:surface ? .0014 : 0, rolling:surface ? .042 : .014,
    restitution:surface ? .36 : .46,wind:[direction*wind,0,hand*crosswind],density:air ? 1.225 : 0};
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
    } else if (f.gap<=.00001) { land=i;break; }
    else if (level===null && f.pitch*end>=0) level=i;
  }
  if (!land) land=duration;
  const wheels=f.contact<4 && f.gap<.003 && (airborne || !end);
  return {snap,release,land,level,roll,yaw,pitch:f.pitch,wheels,height,airPeak,airborne,strike:strike<=land ? strike : -1,at,trucks,
    inFlight:airborne && f.gap>.00001};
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
    grip.bank=Math.sign(point[2])*Math.min(spare,Math.atan(.006/.103));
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

// Meet the incoming truck within the central part of the sole. The
// rebound sets the apex; a mistimed half-turn can miss it entirely.
function shoveEntry(result,guide,shoe) {
  const entry=Math.PI-Math.asin(.09*shoe/.18);
  const duration=guide.width/1000;
  const dv=-guide.force[1]*guide.width/(500*Math.PI*2.25);
  const f=result.at(0);
  const rollingHeight=f.y;
  let previous=0;
  for (let t=result.release;t<result.land;t++) {
    result.at(t,f);
    const yaw=Math.abs(f.yaw), rate=(yaw-previous)*1000;
    previous=yaw;
    if (yaw<entry || rate<=0 || f.yaw*f.ly<=0 || upright(f)<Math.cos(catchTilt)) continue;
    // Require the free-flight apex within half a pressure stroke of touch.
    if (f.vy>9.81*duration/2) continue;
    if (f.vy< -9.81*duration/2) return null;
    // The guide must complete the braking impulse in the air. Its
    // half-sine load acts, on average, halfway through that stroke.
    const height=f.y+(f.vy-dv/2)*duration-4.905*duration*duration;
    if (height>=rollingHeight) return t;
  }
  return null;
}

function intercept(run,result,config,settings) {
  const [first,second]=config.returns;
  if (!first || !result.airborne || result.strike<0) return null;
  const {strike,land}=result;
  if (settings.boned) {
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
  const time=second ? flipEntry(result,first,second) : shoveEntry(result,first,settings.shoe);
  if (time===null) return null;
  const f=run.at(time);
  if (f.gap<.035 || !meetShoe(first,f,time,strike,settings,!second)) return null;
  const pulses=[...config.pulses,first];
  run.integrate(pulses,run.duration);
  if (!second) return time;

  // The rear impulse changes the rail trajectory. The guide can settle
  // when the low rail rises within one concave depth of the centerline.
  // If it never reaches the shoe, keep just the actual rear contact.
  for (let t=time+1;t<land;t++) {
    run.at(t,f);
    if (f.gap<=0 || upright(f)<Math.cos(catchTilt) || f.lx*second.point[2]>=0) break;
    if (Math.sin(f.roll)*second.point[2]>.006) continue;
    if (meetShoe(second,f,t,strike,settings,false)) {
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
  const tx=dx-.18*xx, tz=dz-.18*xz, nx=dx+.18*xx, nz=dz+.18*xz;
  const u=.076*Math.cos(t), v=.076*Math.cos(n);
  const a=-u*Math.sin(t*steering), b=-.076*Math.sin(t), c=u*Math.cos(t*steering);
  const d=v*Math.sin(n*steering), e=-.076*Math.sin(n), g=v*Math.cos(n*steering);
  const sx=a*xx+b*yx+c*zx, sz=a*xz+b*yz+c*zz;
  const hx=d*xx+e*yx+g*zx, hz=d*xz+e*yz+g*zz;
  return Math.min(edge(tx-sx,tz-sz,nx-hx,nz-hz),edge(nx-hx,nz-hz,nx+hx,nz+hz),
    edge(nx+hx,nz+hz,tx+sx,tz+sz),edge(tx+sx,tz+sz,tx-sx,tz-sz));
}

// Playback and landing sample the same path in grip coordinates.
function ollieReturn(config,settings,result,pull) {
  const {end,returns:[rear,brake],pulses}=config;
  const guide=pulses.find(p=>p.strike);
  const braking=result.strike+brake.start;
  // Hold the high kick through the start of the pull. Allow the guide
  // to finish retracting after the brake before locking both shoes.
  const guideStart=Math.max(result.level,settings.high ? pull : pull-10);
  const settle=settings.high ? result.land-55 : braking+brake.width;
  const plant=Math.min(result.land,Math.round(settle));
  const frame=result.at(plant);
  return settings.landing.map((foot,i)=>{
    const aim=stancePoint(foot,i,settings.hand);
    const back=i===rear.foot;
    const start=back ? pull : guideStart;
    const duration=back ? rear.width : settings.high ? plant-start : 114;
    const loadedUntil=back ? pull+rear.width : braking+brake.width/2;
    const loadedX=back ? rear.point[0]+rear.slide/2 : brake.point[0];
    const x0=back ? rear.point[0]-rear.slide/2 : guide.point[0]+guide.slide/2-end*.031;
    const z0=back ? rear.point[2] : guide.point[2]-settings.hand*.012;
    function at(time,f,out) {
      const u=Math.min(1,Math.max(0,(time-start)/duration));
      const s=u*u*(3-2*u);
      // Track the rider across the deck. On the high kick, keep each
      // shoe over its own stroke before retracting toward the bolts.
      let share=.5;
      if (!settings.high && time<braking+brake.width) {
        const phase=Math.max(0,(time-braking)/brake.width);
        share=.75+.25*Math.cos(Math.PI*phase);
      }
      trackHips(out,aim,f,share);
      if (settings.high) {
        const a=Math.min(1,Math.max(0,(time-start)/(loadedUntil-start)));
        const b=Math.min(1,Math.max(0,(time-loadedUntil)/(plant-loadedUntil)));
        out.x=x0+(loadedX-x0)*a*a*(3-2*a)+(aim.x-loadedX)*b*b*(3-2*b);
      } else {
        out.x=x0+(out.x-x0)*s;
      }
      out.z=z0+(out.z-z0)*s;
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
  const absorb=!result.airborne ? (settings.high ? 280 : 220) :
    settings.high ? 190 : settings.boned ? recovery : 160, duration=900;
  // Absorb incoming vertical momentum, then support weight. The reaction
  // changes the rider's velocity; neither COM is reset at wheel contact.
  const impact=65*Math.max(0,-contact.riderVy);
  const peak=impact*Math.PI*500/absorb;
  const curves=settings.boned && !settings.high ? landingLoads(weight,impact,settings.feet.findIndex(f=>f.pop)) : null;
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
      } else if (settings.feet[i].pop) {
        // The low end can approach level without reversing pitch.
        // Settle on reversal or when relative vertical travel across
        // the stance drops below one 6 mm concave depth per 50 ms.
        let plant=catchTime;
        const f=run.at(plant);
        const end=Math.sign(settings.feet[i].x);
        const span=settings.landing[i].x+settings.landing[1-i].x;
        while (plant<land) {
          const previous=f.pitch;
          run.at(++plant,f);
          if ((f.pitch-previous)*end*span<=.006/50) break;
        }
        pose=gripPoint(settings,i,hand,f,true);
        pose.plant=plant;
      }
    }
    if (!pose) {
      // A hippie jump and a classic ollie have no airborne catch.
      pose=gripPoint(settings,i,hand,contact,false);
      pose.plant=land;
    }
    pose.peak=0;
    pose.time=land;
    return pose;
  });
  if (feet.some((f,i)=>Math.abs(f.z)>=halfWidth(f.x) || !canPlant(contact,settings,f,i,hand,0))) return null;
  // For the long unbraked drop load the midsole, not the ball. A
  // toe-biased landing with this much vertical speed can bite a wheel.
  const midsole=settings.high && result.airborne && !returns.length ? hand*.025 : 0;
  feet.forEach(({x,z},i)=>{
    z-=midsole;
    const point=[x,.024+profile(x,z),z];
    const start=curves ? resume+absorb : resume;
    pulses.push({foot:i,point,start,width:land+duration+1-start,force:[0,-weight/2,0],flat:true});
    if (curves) {
      const curve=curves[i];
      pulses.push({foot:i,point,start:resume,width:absorb,force:[0,-1,0],curve});
    } else {
      pulses.push({foot:i,point,start:resume,width:absorb,force:[0,-peak/2,0]});
    }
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
  return {hand,feet,finish,noseTouch,tailTouch,rolling:Math.min(finish,land+absorb),distance:Math.hypot(last.x-contact.x,last.z-contact.z),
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
  return (trick,mode,surface,settings=preset(trick,mode)) => {
    const config=experiment(trick,mode,surface,settings);
    const run=solve(config);
    let result=analyze(run,config);
    const catchTime=intercept(run,result,config,settings);
    if (catchTime!==null) result=analyze(run,config);
    const centerZ=run.at(config.snap).z;
    const paths=settings.boned && catchTime!==null ? ollieReturn(config,settings,result,catchTime) : null;
    const landing=rideAway(run,result,settings,paths,config.returns,catchTime);
    const model={...result,...config,trick,stance:settings.hand<0 ? 1 : 0,mode,surface,settings,landing,catchTime,centerZ,finish:landing?.finish ?? result.land,
      paths,gripDirection:run.gripDirection};
    Object.assign(model,takeoffPeaks(model));
    model.moveFeet=footMotion(model);
    model.joints=jointDemand(model);
    if (settings.high) model.obstacle=obstacleClearance(model);
    return enforceLimits(model);
  };
}
