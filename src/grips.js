import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, profile, railWidth } from './geometry.js';
import { outside, forefoot, toe, heel, rim } from './sole.js';

const up = new Vector3(0,1,0);
// Assumed active ankle recovery speed, radians per millisecond.
const ankleRate=.010;
const smooth = t => t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
const mix = (a,b,t) => a+(b-a)*t;
const pose = () => ({position:new Vector3(),quaternion:new Quaternion()});

// Integrate two linear velocity ramps with a constant-speed crossing
// between them. Solve the crossing speed from the distance (m, ms).
function glide(duration,turn,start,end,v0,v1,braking=.20) {
  const brake=braking*duration;
  const v=(end-start-.5*(turn*v0+brake*v1))/(duration-.5*(turn+brake));
  return t=>{
    if (t<turn) return start+t*(v0+.5*(v-v0)*t/turn);
    const left=duration-t;
    if (left<brake) return end-left*(v1+.5*(v-v1)*left/brake);
    return start+v*t+.5*turn*(v0-v);
  };
}

// A grip describes release, task-space planning cues and reattachment.
// Only the contact phases run at playback. Flight is solved in joint space.
export function gripPlan(model) {
  const {at,settings,snap,strike,land,landing,end,trick} = model;
  const {hand,spinScale,shoe} = settings;
  const board = new Quaternion(), rotation = new Quaternion(), normal = new Vector3();
  const flip = trick===2 || trick===3;
  const bone=!!model.drag;
  const guide = model.pulses.find(p=>p.strike && !model.feet[p.foot].pop);
  const rear = trick>=4 && model.pulses.find(p=>p.strike && model.feet[p.foot].pop);

  function planted(out,frame,x,z,heading,setup=false) {
    board.set(frame.qx,frame.qy,frame.qz,frame.qw);
    out.position.set(x,profile(x,z)+.008,z).applyQuaternion(board);
    out.position.y+=frame.y;
    // A planted shoe bridges the concave. Pitch with the kick, but
    // don't tip across the board on the tangent beneath the ball.
    const d=bone ? .10*shoe : .0005;
    normal.set(profile(x-d,z)-profile(x+d,z),2*d,setup ? 0 : profile(x,z-d)-profile(x,z+d)).normalize();
    out.quaternion.copy(board).multiply(rotation.setFromUnitVectors(up,normal));
    out.quaternion.multiply(rotation.setFromAxisAngle(up,heading));
  }

  const lateral = new Vector3(1,0,0);
  const longitudinal = new Vector3(0,0,1);
  const shift = new Vector3();

  const anchors=[new Vector3(),new Vector3()];
  const supports=[];
  const anklePivot=new Vector3(0,.075,-.35*shoe);
  const grips = model.feet.map((foot,i)=>{
    const sign = i===0 ? 1 : -1;
    const anchor=anchors[i];
    const heading = (f,h) => (h<0 ? Math.PI : 0)+sign*f.angle*Math.PI/180;
    const initial = heading(foot,hand);
    // Begin rolling and sliding as the guide unloads, not in a rush
    // after its last newton of support. The hippie jump has no slide.
    const slideStart = snap+model.overlap*(end ? .5 : 1);
    const sliding = !foot.pop && guide && strike>slideStart;
    const shove = rear && strike>slideStart;
    const off = shove || sliding ? strike+guide.start+guide.width : foot.pop ? snap+model.popWidth : slideStart;
    const flick = sliding && flip ? (trick===2 ? -1 : 1)*hand*spinScale : 0;
    const kick=trick===2 && flick!==0;
    const twist = end*flick*(kick ? .15 : .30);
    const bearing=bone ? forefoot : outside;
    const edge = trick===2 ? toe : trick===3 ? heel : bearing;
    const tip = new Vector3(sign*edge.x*shoe,0,edge.z*shoe);
    const axis = new Vector3();
    // Move the pressure across the sole as it banks, lifting the ball
    // by the full rotated edge height even partway through the transfer.
    function bank(out,x,z,amount) {
      shift.set(sign*x,0,z).applyQuaternion(rotation);
      shift.x*=amount;
      shift.z*=amount;
      anchor.copy(shift).multiplyScalar(shoe).applyQuaternion(ankle.copy(rotation).invert());
      out.position.sub(shift.multiplyScalar(shoe).applyQuaternion(out.quaternion));
      out.quaternion.multiply(rotation);
    }
    // Roll onto the anatomical outside edge, then around the corner of
    // the sole for a flick. The ball marker rises away from the grip.
    function drag(out,roll,corner,bankAngle=bone ? 1.02 : .86) {
      // The toe-down pitch supplies part of the slope toward the
      // loaded corner, so the bank alone aims less far around the toe.
      const a=mix(bearing.a,kick ? .78 : edge.a,corner);
      axis.set(Math.sin(a),0,-sign*Math.cos(a));
      const angle=roll*mix(bankAngle,.53,corner);
      rotation.setFromAxisAngle(axis,angle);
      bank(out,mix(bearing.x,edge.x,corner),mix(bearing.z,edge.z,corner),roll);
    }
    const intercept = model.catchTime===null ? null : model.returns.find(p=>p.foot===i);
    const target=landing?.feet[i] ?? model.drag?.feet[i] ?? intercept?.grip;
    const finalHeading=target ? heading(target,landing?.hand ?? (shove ? -hand : hand)) : initial;
    const meet=intercept ? strike+intercept.start : target?.plant ?? land;
    const from=pose(), release=at(off);
    // During the approach the far rail can still be higher than the catch
    // point. Bound the grip under this shoe by its four outer corners.
    const rails=[];
    if (flip && intercept) {
      for (const dx of [-.05,.05]) for (const z of [-railWidth,railWidth]) {
        const x=intercept.point[0]+dx;
        rails.push(new Vector3(x,.006+profile(x,z),z));
      }
    }

    let plantedLift;
    function contact(out,frame,time) {
      let x=foot.x, z=foot.z, angle=initial, stroke=0;
      // Roll the staggered setup onto the loaded toe before lifting
      // the heel. The scoop starts from the actual pressure point.
      const pad=shove && foot.pop ? smooth((time-snap+110)/80) : 0;
      if (pad) {
        const u=Math.max(0,(time-strike)/rear.width)**3;
        x+=rear.slide*u;
        z=mix(z,rear.point[2]+rear.across*(u-.5),pad);
      }
      if (sliding) {
        const u=(time-slideStart)/(strike-slideStart);
        stroke=Math.max(0,Math.min(1,(time-strike-guide.start+.25)/guide.width));
        x=mix(x,guide.point[0]-guide.slide/2,smooth(u))+stroke*guide.slide;
        z=mix(z,guide.point[2],smooth((u-.3)/.7));
        angle+=twist*smooth((time-snap)/(off-snap));
      }
      const setup=!sliding || shove || time<=snap;
      planted(out,frame,x,z,angle,setup);
      if (sliding && !shove && time>=strike) {
        // Use the same chord across the pocket as the force integrator.
        const dy=guide.point[1]-.024+guide.rise*(stroke-.5)-profile(x,z);
        out.position.add(shift.set(0,dy,0).applyQuaternion(board));
      }
      if (foot.pop) {
        // Plantarflex into the rebound. Do not drive the entire ankle
        // through the kick's pitch change when the wood hits the floor.
        const rise=shove ? smooth((time-snap+82)/95) : smooth((time-snap+60)/102);
        // Bank toward the loaded toe and raise the heel over it. Shorten
        // the ankle's moment arm without moving the board pressure point.
        const bank=-frame.pitch*(bone ? .32 : .55)-end*.09*rise;
        out.quaternion.premultiply(rotation.setFromAxisAngle(longitudinal,bank));
        out.quaternion.multiply(rotation.setFromAxisAngle(lateral,(shove ? .96 : .52)*rise));
        // Roll over the toe pad instead of driving it through the wood
        // as the heel rises. The scoop continues from that same pivot.
        anchor.set(0,0,shove ? shoe*.26*pad : shoe*.269*rise);
        out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion));
      } else if (shove && time>=strike) {
        // Press the rising pocket with the outside forefoot, not the
        // middle of a flat sole forced to follow the entire kick angle.
        out.quaternion.premultiply(rotation.setFromAxisAngle(longitudinal,end*.38));
        anchor.set(sign*.17*shoe,0,0);
        out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion));
      }
      if (setup) clearRim(out,frame,false);
      if (sliding && !shove) {
        const u=(time-slideStart)/(strike-slideStart);
        const corner=flick ? smooth((u-.45)/.55)*Math.min(1,Math.abs(flick)) : 0;
        drag(out,smooth((time-snap)/(strike-snap)),corner);
        if (flick && time>=strike) {
          // Pitch about the outer toe rather than swinging it through
          // the kick. Keep that pivot as the grip starts to roll away.
          const pivot=kick ? anchor : tip;
          out.position.add(shift.copy(pivot).applyQuaternion(out.quaternion));
          if (kick) out.quaternion.multiply(rotation.setFromAxisAngle(lateral,.46*corner));
          if (time>strike) out.quaternion.slerp(first.quaternion,.65*(time-strike)/guide.width);
          out.position.sub(shift.copy(pivot).applyQuaternion(out.quaternion));
        }
      }
    }
    const ankle = new Quaternion();
    const first=pose(), firstAnchor=new Vector3();
    // The farther-back shove guide starts rolling toward the nose
    // during the last part of unloading, not after pressure has vanished.
    const leave=snap+model.overlap-(shove ? 4 : 0);
    const lead=bone || trick===3 ? .88 : kick ? .77 : .79;
    const take=sliding ? pose() : null;
    if (sliding) {
      contact(first,at(strike),strike);
      firstAnchor.copy(anchor);
      const departure=at(leave);
      planted(take,departure,foot.x,foot.z,initial,true);
      clearRim(take,departure,false);
    }
    contact(from,release,off);
    // Once the guide lifts, the same toe contact rolls toward the bolts.
    const scooping=shove && foot.pop;
    // Seed the foot along the shove, not the turning deck. A heel-side
    // drag reverses the force, not the shoe. Preserve setup at zero spin.
    const scoopHeading=scooping && rear.force[2] ? Math.atan(rear.force[0]/rear.force[2]) : initial;
    const free=scooping ? strike+rear.width : off;
    const unload=scooping ? at(free) : release;
    const startToe=anchor.z;
    let vx,vy,vz;
    if (scooping) {
      first.quaternion.set(release.qx,release.qy,release.qz,release.qw).invert().multiply(from.quaternion);
      if (intercept) {
        const before=at(free-1);
        scoopThrough(from,before,free-1);
        vx=from.position.x+before.x-before.riderX;
        vy=from.position.y;
        vz=from.position.z+before.z-before.riderZ;
      }
      scoopThrough(from,unload,free);
      if (intercept) {
        vx=from.position.x+unload.x-unload.riderX-vx;
        vy=from.position.y-vy;
        vz=from.position.z+unload.z-unload.riderZ-vz;
      }
    }
    function scoopThrough(out,frame,time) {
      const u=smooth((time-off)/(free-off)), offset=((time-strike)/rear.width)**3-.5;
      const x=rear.point[0]+rear.slide*offset, z=rear.point[2]+rear.across*offset;
      // Turn the tail under the ankle. The backside sweep rolls back
      // onto the forefoot; frontside comes off the tip of the toe.
      const backside=trick===5;
      planted(out,frame,x,z,scoopHeading-frame.yaw,true);
      out.quaternion.multiply(rotation.setFromAxisAngle(lateral,backside ? .18 : .60));
      if (u<1) out.quaternion.slerp(rotation.multiplyQuaternions(board,first.quaternion),1-u);
      anchor.set(0,0,mix(startToe,(backside ? .08 : .269)*shoe,u));
      out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion));
      clearRim(out,frame,false);
    }
    const tipHeight=from.position.y+shift.copy(tip).applyQuaternion(from.quaternion).y;
    const releaseAnchor=anchor.clone();
    const start=sliding ? pose() : null;
    if (sliding) planted(start,at(snap),foot.x,foot.z,initial,true);

    // Bank about the loaded shoe, then swing from the actual release
    // position to the strike. Interpolating in the rotating deck frame
    // instead would add the board's angular velocity to the ankle's.
    function pushOff(out,frame,time) {
      if (scooping && time>off) return scoopThrough(out,frame,time);
      if (!sliding || time<=snap || time>=strike) return contact(out,frame,time);
      const u=(time-snap)/(strike-snap);
      // Keep the guide flat until late in the handoff, then bank
      // steadily into the short shove stroke.
      const a=shove ? Math.max(0,(time-snap-14)/(strike-snap-14)) : smooth(u);
      const v=Math.max(0,(time-leave)/(strike-leave));
      // Blend a constant-speed crossing with smoothstep to ease both
      // ends without stopping the foot at the rising pocket.
      const travel=shove ? v+.24*v*(1-v)*(2*v-1) : v*mix(lead,1,v);
      if (time<=leave) planted(out,frame,foot.x,foot.z,initial,true);
      else out.position.lerpVectors(take.position,first.position,travel);
      out.quaternion.slerpQuaternions(start.quaternion,first.quaternion,a);
      anchor.copy(firstAnchor).multiplyScalar(a);
      out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion).multiplyScalar(1-travel));
      // Lead the bank with the toe. Otherwise rotating the offset to
      // the outside corner draws the ball backward before the flick.
      if (trick===2) out.position.x-=end*.046*smooth(u/.62)*(1-smooth((u-.62)/.38));
      if (trick===3) out.position.x-=end*.010*Math.sin(Math.PI*u)**2;
      board.set(frame.qx,frame.qy,frame.qz,frame.qw);
      clearRim(out,frame,false);
    }
    function launch(out,frame,time) {
      pushOff(out,frame,time);
      if (kick) {
        if (time<strike) anchor.lerp(shift.set(0,0,shoe*.265),1-smooth((time-leave)/(strike-leave)));
        return Math.min(1,Math.abs(flick))*smooth(1+(time-strike)/96);
      }
    }
    if (bone) {
      const {plant}=model.drag;
      const pull=model.returns[0], start=strike+pull.start;
      const duration=start-off;
      const flatten=Math.min(120,plant-start-pull.width);
      const lean=.5*Math.atan2(end*pull.force[0],-pull.force[1]);
      const outward=sign*Math.cos(bearing.a), towardToe=Math.sin(bearing.a);
      board.set(release.qx,release.qy,release.qz,release.qw).invert();
      shift.copy(from.position);
      shift.y-=release.y;
      shift.applyQuaternion(board);
      const startX=shift.x, startZ=shift.z;
      // Warm start the joint search from contact geometry. No free
      // sample of this estimate is a position constraint on the fit.
      const stroke=foot.pop ? pull : guide;
      const pocket=stroke.point[0]+stroke.slide*(foot.pop ? -.5 : .5);
      function seat(out,frame) {
        planted(out,frame,target.x,target.z,finalHeading);
        clearRim(out,frame,true);
      }
      return {free,meet:plant,launch,seat,anchor,prior(out,frame,time) {
        const reach=smooth((time-off)/duration), recover=smooth((time-start)/(plant-start));
        const x=mix(mix(startX,pocket,reach),target.x,recover);
        const z=mix(mix(startZ,stroke.point[2],reach),target.z,recover);
        planted(out,frame,x,z,mix(initial,finalHeading,reach));
        if (foot.pop) {
          const dt=time-start;
          const bankIn=dt<=pull.width ? smooth((dt+132)/132) : 1-smooth((dt-pull.width)/flatten);
          if (bankIn) {
            shift.set(outward,0,towardToe).applyQuaternion(out.quaternion);
            normal.copy(up).applyQuaternion(out.quaternion);
            drag(out,bankIn,0,Math.atan2(shift.y,normal.y)+lean);
          }
        } else {
          const level=model.level??start;
          const extend=smooth((time-level+45)/(start-level+65))*(1-smooth((time-start-20)/(plant-start-20)));
          const roll=sign*(.45*extend-1.02*(1-smooth((time-off)/(.57*duration))));
          out.quaternion.multiply(rotation.setFromAxisAngle(lateral,-.62*extend));
          out.quaternion.multiply(rotation.setFromAxisAngle(longitudinal,roll));
        }
        const leaving=1-smooth((time-off)/(foot.pop ? 85 : 25));
        out.quaternion.slerp(from.quaternion,leaving);
        anchor.copy(releaseAnchor).multiplyScalar(leaving);
        clearRim(out,frame,false);
      }};
    }
    // A tangent at the ball cuts into the concave when the shoe flattens
    // across a kick. Support the rigid outline on the high part of the grip.
    function clearRim(out,frame,locked) {
      let lift=plantedLift;
      if (!locked || lift===undefined) {
        rotation.copy(board).invert();
        normal.copy(out.position);
        normal.y-=frame.y;
        normal.applyQuaternion(rotation);
        rotation.multiply(out.quaternion);
        lift=0;
        for (const p of rim) {
          shift.set(sign*p.x*shoe,0,p.z*shoe).applyQuaternion(rotation).add(normal);
          if (Math.abs(shift.z)<=halfWidth(shift.x)) {
            // Include the small patch between rim samples at a rail.
            const skin=bone ? .008 : shove && !foot.pop && !locked ? .009 : .0076;
            lift=Math.max(lift,skin+profile(shift.x,shift.z)-shift.y);
          }
        }
        if (locked) plantedLift=lift;
      }
      if (lift>0) out.position.add(shift.set(0,lift+.00001,0).applyQuaternion(board));
      return lift>0;
    }
    // At interception an ankle stop can turn the opposite edge back
    // through the grip. Re-seat only during approach, never on the
    // inverted board or on a missed catch.
    if (flip && intercept) supports[i]=(out,frame,time,heading,origin)=>{
      if (time<meet-40 || time>meet+15) return false;
      board.set(frame.qx,frame.qy,frame.qz,frame.qw);
      axis.copy(out.position);
      if (!clearRim(out,frame,false)) return false;
      // Reapply the lift to the requested pose. Feeding the already
      // corrected bank back to the IK creates a jump at first contact.
      out.position.sub(axis).multiplyScalar(1.2).add(origin);
      out.quaternion.copy(heading);
      return true;
    };

    // Meet the rising rail in a reachable world orientation. As the roll
    // slows, transfer from that orientation to the loaded deck tangent.
    const to=pose(), touchdown=at(meet);
    const catchPose=flip && intercept ? new Quaternion()
      .set(touchdown.qx,touchdown.qy,touchdown.qz,touchdown.qw)
      .multiply(rotation.setFromAxisAngle(lateral,target.bank))
      .multiply(rotation.setFromAxisAngle(up,finalHeading)) : null;
    function seat(out,frame,time) {
      planted(out,frame,target.x,target.z,finalHeading);
      const angle=catchPose ? catchPose.angleTo(out.quaternion) : 0;
      const reach=ankleRate*(time-meet);
      if (angle>reach) out.quaternion.slerp(catchPose,1-reach/angle);
      clearRim(out,frame,angle<=reach);
    }
    if (target) seat(to,touchdown,meet);
    else {
      // A missed board doesn't carry the feet with it. Bring the unplanted
      // shoes back under the departing rider, with clearance over the rails.
      to.position.set(touchdown.riderX-touchdown.x+sign*hand*.18,touchdown.y+.08,
        touchdown.riderZ-touchdown.z+hand*.025);
      to.quaternion.setFromAxisAngle(up,initial);
    }
    // Track the hips in free flight, then match the moving grip before
    // contact. Keep the sole clear until the deck has finished flipping.
    const descending=target && !intercept && meet===land;
    const flight=meet-free;
    const grip=target ? pose() : null;
    if (grip) {
      board.set(touchdown.qx,touchdown.qy,touchdown.qz,touchdown.qw).invert();
      grip.position.copy(to.position);
      grip.position.y-=touchdown.y;
      grip.position.applyQuaternion(board);
      grip.quaternion.multiplyQuaternions(board,to.quaternion);
    }
    const airborne = new Quaternion().setFromAxisAngle(up,initial+twist);
    const startX=unload.x-unload.riderX, startZ=unload.z-unload.riderZ;
    const endX=touchdown.x-touchdown.riderX, endZ=touchdown.z-touchdown.riderZ;
    function freeAnkle(u) {
      anchor.copy(releaseAnchor).lerp(anklePivot,smooth(u/.2)).multiplyScalar(1-smooth((u-.5)/.35));
    }
    const sweep=scooping ? (trick===5 ? hand : -hand)*.115*spinScale : 0;
    const stages={free,meet,launch,seat:target ? seat : null,anchor,releaseAnchor,kick};
    if (shove && intercept) {
      // The guide clears the pocket first. The rear toe leaves the rising
      // tail later, sometimes already on the side it needs to clear.
      const x0=from.position.x+startX, z0=from.position.z+startZ;
      const outside=scooping && sweep*z0>0;
      const crest=scooping ? (outside ? .31 : .46) : .53;
      const peak=to.position.y+(scooping ? .32 : .38)*shoe;
      const track=meet-30, travel=track-free;
      // Intercept the future grip in the rider's travel frame. Following
      // the current truck sideways would take the feet past the catch.
      const reachZ=glide(flight,.22*flight,z0,to.position.z+endZ,scooping ? vz : 0,0,.35);
      let reachX;
      if (scooping && travel>0) {
        // Match the moving grip over the last 30 ms. Sample its position
        // and tangent in the same rider-relative frame as the releasing toe.
        const sample={};
        function incoming(time) {
          at(time,sample);
          board.set(sample.qx,sample.qy,sample.qz,sample.qw);
          shift.copy(grip.position).applyQuaternion(board);
          shift.x+=sample.x-sample.riderX;
        }
        incoming(track);
        const x1=shift.x;
        incoming(track-1);
        // A toe-side release already outside the rider has room for a
        // longer turn. Otherwise leave most of the flight for the crossing.
        const turn=travel*(outside && trick===5 ? .375 : .10);
        reachX=glide(travel,turn,x0,x1,vx,x1-shift.x);
      }
      return {...stages,prior(out,frame,time) {
        const dt=time-free, u=dt/flight, drift=smooth(u);
        const rise=u/crest, fall=(u-crest)/(1-crest);
        const fold=fall<0 ? smooth(rise) : 1-smooth(fall);
        freeAnkle(u);
        board.set(frame.qx,frame.qy,frame.qz,frame.qw);
        shift.copy(grip.position).applyQuaternion(board);
        const follow=smooth((u-.10)/.74);
        if (scooping) {
          if (time<track) {
            // Splay the knee for heel clearance, unwinding before tracking.
            out.position.x=frame.riderX-frame.x+reachX(dt)+end*.055*fold*(1-smooth(dt/travel));
          } else out.position.x=shift.x;
        } else {
          const x=mix(x0,to.position.x+endX,drift);
          out.position.x=mix(frame.riderX-frame.x+x,shift.x,follow);
        }
        // Pick up the grip's lateral velocity only as the pad engages.
        const engage=smooth(1-(meet-time)/25);
        out.position.z=mix(frame.riderZ-frame.z+reachZ(dt),shift.z,engage);
        // Carry the loaded toe's vertical speed into a single lift, with
        // zero vertical speed at the crest and no pause on the way down.
        if (fall>=0) out.position.y=mix(peak,to.position.y,fall*fall);
        else if (scooping) out.position.y=mix(from.position.y,peak,fold)+vy*dt*(1-rise)**2;
        else out.position.y=mix(peak,from.position.y,(1-rise)**2);
        out.quaternion.slerpQuaternions(from.quaternion,airborne,smooth(u/(scooping ? .5 : .45))).slerp(to.quaternion,drift);
        if (engage) out.quaternion.slerp(rotation.multiplyQuaternions(board,grip.quaternion),engage);
      }};
    }
    const alignFrom=descending ? .5 : flip ? 1-48/flight : .60;
    const alignUntil=descending ? .82 : 1;
    // The turned-out toe needs the whole interval after unbanking to
    // return to its catch heading on a short flight.
    const unbank=.41, recover=kick ? unbank : .48;
    const apex = end ? model.height+(flip ? .15 : .18) : from.position.y+9.81*((land-off)/1000)**2/8;
    const lift=apex-(from.position.y+to.position.y)/2;
    // Follow the outside toe past the heel-side corner before drawing
    // it back over the rising rail. Reach is relative to the rider.
    const sideReach = (kick ? .175 : .12)*flick+sweep;
    const alongReach = (kick ? -.22 : -.275)*end*Math.abs(flick);
    const ankleFlick = (kick ? -.36 : -.24)*hand*flick;
    const bankFlick = trick===3 ? -.45*end*flick : twist;
    return {...stages,prior(out,frame,time) {
        const u=Math.min(1,(time-free)/flight);
        freeAnkle(u);
        const reach=smooth(u/.24)*(1-smooth((u-.24)/.56));
        // The heel follows through past the nose after the side stroke
        // has peaked. Keep the shin extending forward as the board rolls.
        const forward=trick===3 ? smooth(u/.39)*(1-smooth((u-.39)/.45)) : reach;
        const drift=smooth(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(startX,endX,drift)+frame.riderX-frame.x+alongReach*forward;
        out.position.z+=mix(startZ,endZ,drift)+frame.riderZ-frame.z+sideReach*reach;
        const tuck=foot.pop && flip ? 1-.87*(1-u)**4 : 1;
        const arc=4*u*(1-u)*tuck;
        // Lead knee folds first. The trailing leg stays tucked a little
        // longer; both straighten again before taking the rider's weight.
        let gap=arc*lift;
        if (foot.pop && trick===3) {
          // Delay the rear tuck until the kicking hip has opened.
          gap*=1-.40*smooth(u/.26)*(1-smooth((u-.26)/.46));
        }
        if (!end) {
          const phase=u+.022*sign*hand*model.direction*arc;
          gap+=.48*(4*phase*(1-phase))**2;
        }
        out.position.y=mix(from.position.y,to.position.y,u)+gap;
        out.quaternion.copy(from.quaternion).slerp(airborne,smooth(u/unbank));
        out.quaternion.multiply(ankle.setFromAxisAngle(lateral,reach*ankleFlick));
        out.quaternion.multiply(ankle.setFromAxisAngle(longitudinal,reach*bankFlick));
        if (kick) out.quaternion.premultiply(rotation.setFromAxisAngle(up,.51*end*flick*reach));
        out.quaternion.slerp(to.quaternion,smooth((u-recover)/(1-recover)));
        if (grip && u>alignFrom) {
          const align=smooth((u-alignFrom)/(alignUntil-alignFrom));
          board.set(frame.qx,frame.qy,frame.qz,frame.qw);
          shift.copy(grip.position).applyQuaternion(board);
          shift.y+=frame.y;
          if (descending) {
            // Horizontal placement finishes before the vertical descent.
            // A hippie jump retains its ballistic fall to the rolling deck.
            const height=end ? gap*(1-smooth((u-.5)/.5)) : gap;
            shift.addScaledVector(normal.copy(up).applyQuaternion(board),height);
          } else {
            shift.y+=gap*(1-align);
          }
          out.position.lerp(shift,align);
          // A free foot aims at the interception pose, not the current
          // roll angle of the still-flipping deck underneath it.
          if (!flip) out.quaternion.slerp(rotation.multiplyQuaternions(board,grip.quaternion),align);
        }
        if (flick) {
          // On a high jump the toe/heel drives down relative to the
          // rising skater. Holding it near the floor locks the knee.
          const stroke=smooth(u/.24)*(1-smooth((u-.24)/.33));
          const offset=shift.copy(tip).applyQuaternion(out.quaternion).y;
          const rise=frame.riderY-release.riderY;
          const strength=Math.min(1,Math.abs(flick));
          out.position.y=mix(out.position.y,tipHeight-.05-offset+rise,stroke*strength);
          if (!kick) out.position.y+=.145*strength*smooth((u-.18)/.19)*(1-smooth((u-.37)/.31));
        }
        // Keep the other shoe clear while the first one arrests the
        // rotation. Both ends of this tuck follow solved contact times.
        if (flip && model.catchTime!==null && meet>model.catchTime && time>model.catchTime-80) {
          out.position.y+=.044*smooth((time-model.catchTime+80)/56)*smooth((meet-time)/40);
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
        if (kick) return Math.min(1,Math.abs(flick))*(1-smooth((u-.29)/.30));
    }};
  });
  return {grips,anchors,supports};
}
