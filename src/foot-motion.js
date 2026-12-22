import { Quaternion, Vector3 } from 'three/webgpu';
import { profile } from './geometry.js';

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
    const tip = (trick===2 ? .205 : -.52)*shoe;
    const intercept = model.catchTime===null ? null : model.returns.find(p=>p.foot===i);
    const meet = intercept ? strike+intercept.start : land;
    const from = pose(), to = pose();
    const release = at(off), touchdown = at(meet);
    const target = landing?.feet[i];
    const finalHeading = target ? heading(target,landing.hand) : initial;
    const startX=sliding ? guide.point[0] : foot.x;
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
        // Drag along the grip first, then across the pocket to the exact
        // application point of the guide impulse. Pivot there until release.
        const u=(time-slideStart)/(strike-slideStart);
        x=mix(x,guide.point[0],smooth(u));
        z=mix(z,guide.point[2],smooth((u-.3)/.7));
        if (!shove) angle+=twist*smooth((time-snap)/(off-snap));
      }
      // Wind up as the pop unloads, keeping both contact dots on the
      // wood through the coupled shove instead of lifting the rear early.
      if (shove) angle+=twist*smooth((time-slideStart)/(off-slideStart));
      planted(out,frame,x,z,angle);
      if (flick) {
        const roll=smooth((time-snap)/(strike-snap))*Math.min(1,Math.abs(flick));
        pivot(out,tip*roll,Math.sign(tip)*roll*.30);
      }
    }
    contact(from,release,off);
    const tipHeight=from.position.y+shift.set(0,0,tip).applyQuaternion(from.quaternion).y;

    // On a boned ollie the shoes follow the kicks with a small gap. On a
    // flip they meet the opposite rail at separate times before settling.
    function riding(out,frame,time) {
      const [x,,z]=intercept.point;
      const settle=meet+intercept.width;
      const u=target ? smooth((time-settle)/Math.max(1,land-settle)) : 0;
      const slide=boned ? smooth((time-off)/(meet-off)) : 1;
      const px=mix(mix(startX,x,slide),target?.x ?? x,u);
      const pz=mix(mix(startZ,z,slide),target?.z ?? z,u);
      planted(out,frame,px,pz,mix(initial,finalHeading,slide));
      if (boned) {
        out.position.y+=(foot.pop ? .035 : .012)*4*slide*(1-slide);
      } else if (flip) {
        const toe=z*hand>0;
        pivot(out,(toe ? .20 : -.43)*shoe*(1-u),(toe ? .14 : -.14)*(1-u));
      }
    }
    if (intercept) riding(to,touchdown,meet);
    else if (target) planted(to,touchdown,target.x,target.z,finalHeading);
    else {
      // A missed catch clears the rails instead of sticking to the wood.
      to.position.set(sign*hand*.22,.065,-hand*.25);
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
          const offset=shift.set(0,0,tip).applyQuaternion(out.quaternion).y;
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
