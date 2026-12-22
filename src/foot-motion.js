import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, profile } from './geometry.js';
import { outside, inside, toe, heel, rim } from './sole.js';

const up = new Vector3(0,1,0);
const smooth = t => t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
const mix = (a,b,t) => a+(b-a)*t;
const pose = () => ({position:new Vector3(),quaternion:new Quaternion()});

// The shoe origin is the ball pressure dot. These are kinematic illustrations
// of the force schedule, never another source of impulses for the board.
export function footMotion(model) {
  const {at,settings,snap,strike,land,landing,end,trick} = model;
  const {hand,spinScale,boned,shoe} = settings;
  const board = new Quaternion(), rotation = new Quaternion(), normal = new Vector3();
  const flip = trick===2 || trick===3;
  const guide = model.pulses.find(p=>p.strike && !model.feet[p.foot].pop);
  const rear = model.pulses.find(p=>p.strike && model.feet[p.foot].pop);

  function planted(out,frame,x,z,heading) {
    board.set(frame.qx,frame.qy,frame.qz,frame.qw);
    out.position.set(x,profile(x,z)+.008,z).applyQuaternion(board);
    out.position.y+=frame.y;
    // Align the sole with the local slope of the kick and concave.
    const d=.0005;
    normal.set(profile(x-d,z)-profile(x+d,z),2*d,profile(x,z-d)-profile(x,z+d)).normalize();
    out.quaternion.copy(board).multiply(rotation.setFromUnitVectors(up,normal));
    out.quaternion.multiply(rotation.setFromAxisAngle(up,heading));
  }

  const lateral = new Vector3(1,0,0);
  const longitudinal = new Vector3(0,0,1);
  const shift = new Vector3();
  // Move the ball marker so the active part of the sole, not its center,
  // meets the pressure point. Positive distances run toward the toes.
  function pivot(out,distance,bank) {
    out.quaternion.multiply(rotation.setFromAxisAngle(lateral,bank));
    out.position.sub(shift.set(0,0,distance).applyQuaternion(out.quaternion));
  }

  const paths = model.feet.map((foot,i)=>{
    const sign = i===0 ? 1 : -1;
    const heading = (f,h) => (h<0 ? Math.PI : 0)+sign*f.angle*Math.PI/180;
    const initial = heading(foot,hand);
    const slideStart = snap+model.overlap;
    const sliding = !foot.pop && guide && strike>slideStart;
    const shove = rear && strike>slideStart;
    const off = shove || sliding ? strike+guide.width : foot.pop ? snap+model.popWidth : slideStart;
    const push = foot.pop ? rear : guide;
    const scoop = shove ? push.force[2]*push.width*2/(1000*Math.PI) : 0;
    const flick = sliding && flip ? (trick===2 ? -1 : 1)*hand*spinScale : 0;
    const twist = shove ? .10*Math.sign(foot.x)*scoop : end*flick*(trick===2 ? .23 : .54);
    const edge = trick===2 ? toe : trick===3 ? heel : outside;
    const tip = new Vector3(sign*edge.x*shoe,0,edge.z*shoe);
    const axis = new Vector3();
    // Move the pressure across the sole as it banks, lifting the ball
    // by the full rotated edge height even partway through the transfer.
    function bank(out,x,z,amount) {
      shift.set(sign*x,0,z).applyQuaternion(rotation);
      shift.x*=amount;
      shift.z*=amount;
      out.position.sub(shift.multiplyScalar(shoe).applyQuaternion(out.quaternion));
      out.quaternion.multiply(rotation);
    }
    // Roll onto the anatomical outside edge, then around the corner of
    // the sole for a flick. The ball marker rises away from the grip.
    function drag(out,roll,corner) {
      const a=edge.a*corner;
      axis.set(Math.sin(a),0,-sign*Math.cos(a));
      const angle=roll*mix(.86,.53,corner);
      rotation.setFromAxisAngle(axis,angle);
      bank(out,mix(outside.x,edge.x,corner),mix(outside.z,edge.z,corner),roll);
    }
    const intercept = model.catchTime===null ? null : model.returns.find(p=>p.foot===i);
    const meet = intercept ? strike+intercept.start : land;
    const from = pose(), to = pose();
    const release = at(off), touchdown = at(meet);
    const target = landing?.feet[i];
    const finalHeading = shove && intercept ? heading(settings.landing[i],-hand) :
      target ? heading(target,landing.hand) : initial;
    const startX=sliding ? guide.point[0]+guide.slide/2 : foot.x;
    const startZ=sliding ? guide.point[2] : foot.z;
    // During the approach the far rail can still be higher than the catch
    // point. Bound the grip under this shoe by its four outer corners.
    const rails=[];
    if (flip && intercept) {
      for (const dx of [-.05,.05]) for (const z of [-.103,.103]) {
        const x=intercept.point[0]+dx;
        rails.push(new Vector3(x,.006+profile(x,z),z));
      }
    }

    function contact(out,frame,time) {
      let x=foot.x, z=foot.z, angle=initial;
      if (sliding) {
        const u=(time-slideStart)/(strike-slideStart);
        const stroke=Math.max(0,Math.min(1,(time-strike+.25)/guide.width));
        x=mix(x,guide.point[0]-guide.slide/2,smooth(u))+stroke*guide.slide;
        z=mix(z,guide.point[2],smooth((u-.3)/.7));
        if (!shove) angle+=twist*smooth((time-snap)/(off-snap));
      }
      // Wind up as the pop unloads, keeping both contact dots on the
      // wood through the coupled shove instead of lifting the rear early.
      if (shove) angle+=twist*smooth((time-slideStart)/(off-slideStart));
      planted(out,frame,x,z,angle);
      if (sliding && !shove) {
        const u=(time-slideStart)/(strike-slideStart);
        const corner=flick ? smooth((u-.45)/.55)*Math.min(1,Math.abs(flick)) : 0;
        drag(out,smooth(u/.45),corner);
      }
    }
    contact(from,release,off);
    const tipHeight=from.position.y+shift.copy(tip).applyQuaternion(from.quaternion).y;

    // After the outside-edge stroke, roll through flat onto the opposite
    // edge. The sole faces the raised end at full extension. Unbank as the
    // guide loads the kick again to stop the rear foot's pitch correction.
    function extension(out,frame,time,settle) {
      const pull=model.catchTime;
      const reach=smooth((time-off)/(pull-off));
      const retract=smooth((time-pull)/(meet-pull));
      const [x,,z]=intercept.point;
      const u=target ? smooth((time-settle)/Math.max(1,land-settle)) : 0;
      const extended=startX-end*.014;
      const px=mix(mix(mix(startX,extended,reach),x,retract),target?.x ?? x,u);
      const pz=mix(mix(startZ,z,retract),target?.z ?? z,u);
      planted(out,frame,px,pz,mix(initial,finalHeading,reach));
      const roll=mix(-.86,1.15,reach)*(1-smooth((time-pull-24)/(settle-pull-24)));
      const edge=roll<0 ? outside : inside;
      rotation.setFromAxisAngle(longitudinal,sign*roll);
      bank(out,edge.x,edge.z,smooth(Math.abs(roll)/.45));
      out.position.y+=.009*4*reach*(1-reach);
    }
    // A tangent at the ball cuts into the concave when the shoe flattens
    // across a kick. Support the rigid outline on the high part of the grip.
    let plantedLift;
    function clearRim(out,frame,time) {
      let lift=plantedLift;
      if (time<land || lift===undefined) {
        rotation.copy(board).invert();
        normal.copy(out.position);
        normal.y-=frame.y;
        normal.applyQuaternion(rotation);
        rotation.multiply(out.quaternion);
        lift=0;
        for (const p of rim) {
          shift.set(sign*p.x*shoe,0,p.z*shoe).applyQuaternion(rotation).add(normal);
          if (Math.abs(shift.z)<=halfWidth(shift.x)) {
            lift=Math.max(lift,.006+profile(shift.x,shift.z)-shift.y);
          }
        }
        if (time>=land) plantedLift=lift;
      }
      if (lift>0) out.position.add(shift.set(0,lift+.00001,0).applyQuaternion(board));
    }

    function riding(out,frame,time) {
      const [x,,z]=intercept.point;
      if (shove) {
        planted(out,frame,x,z,finalHeading);
        return;
      }
      const settle=meet+intercept.width;
      if (boned && !foot.pop) return extension(out,frame,time,settle);
      const u=target ? smooth((time-settle)/Math.max(1,land-settle)) : 0;
      const slide=boned ? smooth((time-off)/(meet-off)) : 1;
      const stroke=Math.max(0,Math.min(1,(time-meet+.25)/intercept.width));
      const px=mix(mix(startX,x-intercept.slide/2,slide)+stroke*intercept.slide,target?.x ?? x,u);
      const pz=mix(mix(startZ,z,slide),target?.z ?? z,u);
      planted(out,frame,px,pz,mix(initial,finalHeading,slide));
      if (boned) {
        out.position.y+=.032*4*slide*(1-slide);
      } else if (flip) {
        const toeSide=z*hand>0;
        pivot(out,(toeSide ? .20 : -.43)*shoe*(1-u),(toeSide ? .14 : -.14)*(1-u));
      }
    }
    if (intercept) riding(to,touchdown,meet);
    else if (target) planted(to,touchdown,target.x,target.z,finalHeading);
    else {
      // A missed board doesn't carry the feet with it. Bring the unplanted
      // shoes back under the departing rider, with clearance over the rails.
      to.position.set(touchdown.riderX-touchdown.x+sign*hand*.18,touchdown.y+.08,
        touchdown.riderZ-touchdown.z+hand*.025);
      to.quaternion.setFromAxisAngle(up,initial);
    }
    const airborne = new Quaternion().setFromAxisAngle(up,initial+twist);
    const apex = end ? model.height+(flip ? .15 : .18) : from.position.y+9.81*((land-off)/1000)**2/8;
    const lift = apex-(from.position.y+to.position.y)/2;
    const sideReach = .075*flick+.035*scoop;
    const alongReach = -.105*end*Math.abs(flick);
    const ankle = new Quaternion();
    return (out,frame,time)=>{
      if (time<=off || (end && strike<0 && !model.airborne)) {
        contact(out,frame,time);
      } else if (intercept && (boned || time>=meet)) {
        riding(out,frame,time);
        if (boned) clearRim(out,frame,time);
      } else if (target && time>=land) {
        planted(out,frame,target.x,target.z,finalHeading);
      } else {
        // Follow the rider's heading, not deck roll/yaw. Interpolate horizontal
        // travel in world space before subtracting the tracking camera origin.
        const u=Math.min(1,(time-off)/(meet-off));
        const reach=smooth(u/.20)*(1-smooth((u-.20)/.60));
        const drift=smooth(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(release.x,touchdown.x,u)-frame.x+alongReach*reach;
        out.position.z+=mix(release.z,touchdown.z,u)-frame.z+sideReach*reach;
        out.position.y=mix(from.position.y,to.position.y,u)+4*lift*u*(1-u);
        out.quaternion.copy(from.quaternion).slerp(airborne,smooth(u/.28));
        out.quaternion.multiply(ankle.setFromAxisAngle(lateral,reach*(-.52*hand*flick+.025*scoop)));
        out.quaternion.multiply(ankle.setFromAxisAngle(longitudinal,reach*twist));
        out.quaternion.slerp(to.quaternion,smooth((u-.48)/.52));
        if (flick) {
          // Aim the actual toe/heel below its release height, independent
          // of shoe length, ankle rotation and the height of the jump.
          const stroke=smooth(u/.20)*(1-smooth((u-.20)/.28));
          const offset=shift.copy(tip).applyQuaternion(out.quaternion).y;
          out.position.y=mix(out.position.y,tipHeight-.05-offset,stroke*Math.min(1,Math.abs(flick)));
        }
        if (rails.length && u>.50) {
          board.set(frame.qx,frame.qy,frame.qz,frame.qw);
          normal.copy(up).applyQuaternion(out.quaternion);
          let lift=0;
          for (const rail of rails) {
            shift.copy(rail).applyQuaternion(board).sub(out.position);
            shift.y+=frame.y;
            lift=Math.max(lift,shift.dot(normal)/normal.y);
          }
          out.position.y+=smooth((u-.50)/.12)*(lift+.018*smooth((meet-time)/24));
        }
      }
    };
  });
  return (feet,frame,time)=>{
    paths[0](feet[0],frame,time);
    paths[1](feet[1],frame,time);
  };
}
