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
  const {hand,spinScale} = settings;
  const board = new Quaternion(), rotation = new Quaternion(), normal = new Vector3();
  const flip = trick===2 || trick===3;
  const guide = model.pulses.find(p=>p.strike);
  const pop = model.pulses.find(p=>p.start===snap && !p.strike);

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

  const paths = model.feet.map((foot,i)=>{
    const sign = i===0 ? 1 : -1;
    const heading = (f,h) => (h<0 ? Math.PI : 0)+sign*f.angle*Math.PI/180;
    const initial = heading(foot,hand);
    const sliding = !foot.pop && guide && strike>snap;
    const off = foot.pop ? snap+pop.width : sliding ? strike+guide.width : snap;
    const scoop = foot.pop ? pop.force[2]*pop.width*2/(1000*Math.PI) : 0;
    const flick = sliding && flip ? (trick===2 ? -1 : 1)*hand*spinScale : 0;
    const twist = foot.pop ? -.032*end*scoop : .32*end*flick;
    const from = pose(), to = pose();
    const release = at(off), touchdown = at(land);

    function contact(out,frame,time) {
      let x=foot.x, z=foot.z, angle=initial;
      if (sliding) {
        // Drag along the grip first, then across the pocket to the exact
        // application point of the guide impulse. Pivot there until release.
        const u=(time-snap)/(strike-snap);
        x=mix(x,guide.point[0],smooth(u));
        z=mix(z,guide.point[2],smooth((u-.3)/.7));
        angle+=twist*smooth((time-snap)/(off-snap));
      } else if (foot.pop) {
        angle+=twist*smooth((time-snap)/pop.width);
      }
      planted(out,frame,x,z,angle);
    }
    contact(from,release,off);
    const target = landing?.feet[i];
    if (target) planted(to,touchdown,target.x,target.z,heading(target,landing.hand));
    else {
      // A missed catch clears the rails instead of sticking to the wood.
      to.position.set(sign*hand*.22,.065,-hand*.25);
      to.quaternion.setFromAxisAngle(up,initial);
    }
    const airborne = new Quaternion().setFromAxisAngle(up,initial+twist);
    const apex = end ? model.height+.18 : from.position.y+9.81*((land-off)/1000)**2/8;
    const lift = apex-(from.position.y+to.position.y)/2;
    const sideReach = .15*flick+.016*scoop;
    const alongReach = flick ? -.072*end*Math.abs(flick) : 0;
    const ankle = new Quaternion();
    const lateral = new Vector3(1,0,0);
    const longitudinal = new Vector3(0,0,1);
    return (out,frame,time)=>{
      if (time<=off || (end && strike<0 && !model.airborne)) {
        contact(out,frame,time);
      } else if (target && time>=land) {
        planted(out,frame,target.x,target.z,heading(target,landing.hand));
      } else {
        // Follow the rider's heading, not deck roll/yaw. Interpolate horizontal
        // travel in world space before subtracting the tracking camera origin.
        const u=Math.min(1,(time-off)/(land-off));
        const reach=smooth(u/.20)*(1-smooth((u-.20)/.60));
        const drift=smooth(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(release.x,touchdown.x,u)-frame.x+alongReach*reach;
        out.position.z+=mix(release.z,touchdown.z,u)-frame.z+sideReach*reach;
        out.position.y=mix(from.position.y,to.position.y,u)+4*lift*u*(1-u);
        out.quaternion.copy(from.quaternion).slerp(airborne,smooth(u/.28));
        out.quaternion.multiply(ankle.setFromAxisAngle(lateral,reach*(.43*flick+.025*scoop)));
        out.quaternion.multiply(ankle.setFromAxisAngle(longitudinal,reach*twist));
        out.quaternion.slerp(to.quaternion,smooth((u-.48)/.52));
      }
    };
  });
  return (feet,frame,time)=>{
    paths[0](feet[0],frame,time);
    paths[1](feet[1],frame,time);
  };
}
