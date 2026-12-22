import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, profile } from './geometry.js';
import { outside, forefoot, toe, heel, rim } from './sole.js';
import { bodyFrame, legSolver, momentumSolver } from './legs.js';

const up = new Vector3(0,1,0);
// Assumed active ankle recovery speed, radians per millisecond.
const ankleRate=.010;
const smooth = t => t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
const mix = (a,b,t) => a+(b-a)*t;
// A linear slide with 5 ms either side of each endpoint to take up
// velocity. The pressure can move slightly across the edge as load fades.
const ramp = t => t<=-5 ? 0 : t<5 ? (t+5)**2/20 : t;
const pose = () => ({position:new Vector3(),quaternion:new Quaternion()});

// The shoe origin is the ball marker. Build the intended trajectories,
// then solve both legs together around the externally integrated COM.
export function footMotion(model) {
  const {at,settings,snap,strike,land,landing,end,trick} = model;
  const {hand,spinScale,shoe} = settings;
  const board = new Quaternion(), rotation = new Quaternion(), normal = new Vector3();
  const flip = trick===2 || trick===3;
  const highBone=settings.high && !!model.paths;
  const guide = model.pulses.find(p=>p.strike && !model.feet[p.foot].pop);
  const rear = model.pulses.find(p=>p.strike && model.feet[p.foot].pop);

  function planted(out,frame,x,z,heading) {
    board.set(frame.qx,frame.qy,frame.qz,frame.qw);
    out.position.set(x,profile(x,z)+.008,z).applyQuaternion(board);
    out.position.y+=frame.y;
    // Align the sole with the local slope of the kick and concave.
    // A loaded high-ollie shoe spans the kick transition. Use the
    // slope across its contact patch, not a tangent at a single dot.
    const d=highBone ? .10*shoe : .0005;
    normal.set(profile(x-d,z)-profile(x+d,z),2*d,profile(x,z-d)-profile(x,z+d)).normalize();
    out.quaternion.copy(board).multiply(rotation.setFromUnitVectors(up,normal));
    out.quaternion.multiply(rotation.setFromAxisAngle(up,heading));
  }

  const lateral = new Vector3(1,0,0);
  const longitudinal = new Vector3(0,0,1);
  const shift = new Vector3();

  const anchors=[new Vector3(),new Vector3()];
  const anklePivot=new Vector3(0,.075,-.35*shoe);
  const paths = model.feet.map((foot,i)=>{
    const sign = i===0 ? 1 : -1;
    const anchor=anchors[i];
    const heading = (f,h) => (h<0 ? Math.PI : 0)+sign*f.angle*Math.PI/180;
    const initial = heading(foot,hand);
    // Begin rolling and sliding as the guide unloads, not in a rush
    // after its last newton of support. The hippie jump has no slide.
    const slideStart = snap+model.overlap*(end ? .5 : 1);
    const sliding = !foot.pop && guide && strike>slideStart;
    const shove = rear && strike>slideStart;
    const off = shove || sliding ? strike+guide.width : foot.pop ? snap+model.popWidth : slideStart;
    const push = foot.pop ? rear : guide;
    const scoop = shove ? push.force[2]*push.width*2/(1000*Math.PI) : 0;
    const flick = sliding && flip ? (trick===2 ? -1 : 1)*hand*spinScale : 0;
    const kick=trick===2 && flick!==0;
    const twist = shove ? .10*Math.sign(foot.x)*scoop : end*flick*(kick ? .15 : .54);
    const bearing=highBone ? forefoot : outside;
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
    function drag(out,roll,corner,bankAngle=path ? 1.02 : .86) {
      // The toe-down pitch supplies part of the slope toward the
      // loaded corner, so the bank alone aims less far around the toe.
      const a=mix(bearing.a,kick ? .78 : edge.a,corner);
      axis.set(Math.sin(a),0,-sign*Math.cos(a));
      const angle=roll*mix(bankAngle,.53,corner);
      rotation.setFromAxisAngle(axis,angle);
      bank(out,mix(bearing.x,edge.x,corner),mix(bearing.z,edge.z,corner),roll);
    }
    const intercept = model.catchTime===null ? null : model.returns.find(p=>p.foot===i);
    const target=landing?.feet[i] ?? intercept?.grip;
    const finalHeading=target ? heading(target,landing?.hand ?? (shove ? -hand : hand)) : initial;
    const meet=intercept ? strike+intercept.start : target?.plant ?? land;
    const from=pose(), release=at(off);
    const path=model.paths?.[i];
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
      if (foot.pop) {
        // Plantarflex into the rebound. Do not drive the entire ankle
        // through the kick's pitch change when the wood hits the floor.
        const rise=smooth((time-snap+60)/102);
        out.quaternion.premultiply(rotation.setFromAxisAngle(longitudinal,-frame.pitch*(path ? .32 : .55)));
        out.quaternion.multiply(rotation.setFromAxisAngle(lateral,.48*rise));
        if (path || trick===3) {
          anchor.set(0,0,(path ? shoe*.269 : .03)*rise);
          out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion));
        }
      }
      if (sliding && !shove) {
        const u=(time-slideStart)/(strike-slideStart);
        const corner=flick ? smooth((u-.45)/.55)*Math.min(1,Math.abs(flick)) : 0;
        drag(out,smooth((time-snap)/(strike-snap)),corner);
        if (flick && time>=strike) {
          // Pitch about the outer toe rather than swinging it through
          // the kick. Keep that pivot as the grip starts to roll away.
          const pivot=kick ? anchor : tip;
          out.position.add(shift.copy(pivot).applyQuaternion(out.quaternion));
          if (kick) out.quaternion.multiply(rotation.setFromAxisAngle(lateral,(settings.high ? .46 : .62)*corner));
          if (time>strike) out.quaternion.slerp(first.quaternion,.65*(time-strike)/guide.width);
          out.position.sub(shift.copy(pivot).applyQuaternion(out.quaternion));
        }
      }
    }
    const ankle = new Quaternion();
    const first=pose(), firstAnchor=new Vector3();
    const leave=snap+model.overlap;
    const lead=shove ? .94 : path || trick===3 ? .88 : kick && settings.high ? .77 : .79;
    const take=sliding ? pose() : null;
    if (sliding) {
      contact(first,at(strike),strike);
      firstAnchor.copy(anchor);
      planted(take,at(leave),foot.x,foot.z,initial);
    }
    contact(from,release,off);
    const tipHeight=from.position.y+shift.copy(tip).applyQuaternion(from.quaternion).y;
    const releaseAnchor=anchor.clone();
    const start=sliding ? pose() : null;
    if (sliding) planted(start,at(snap),foot.x,foot.z,initial);

    // Bank about the loaded shoe, then swing from the actual release
    // position to the strike. Interpolating in the rotating deck frame
    // instead would add the board's angular velocity to the ankle's.
    function pushOff(out,frame,time) {
      if (!sliding || time<=snap || time>=strike) return contact(out,frame,time);
      const u=(time-snap)/(strike-snap), a=smooth(u);
      const v=Math.max(0,(time-leave)/(strike-leave));
      const travel=v*mix(lead,1,v);
      if (time<=leave) planted(out,frame,foot.x,foot.z,initial);
      else out.position.lerpVectors(take.position,first.position,travel);
      out.quaternion.slerpQuaternions(start.quaternion,first.quaternion,a);
      anchor.copy(firstAnchor).multiplyScalar(a);
      out.position.sub(shift.copy(anchor).applyQuaternion(out.quaternion).multiplyScalar(1-travel));
      // Lead the bank with the toe. Otherwise rotating the offset to
      // the outside corner draws the ball backward before the flick.
      if (trick===2) out.position.x-=end*.046*smooth(u/.62)*(1-smooth((u-.62)/.38));
      if (trick===3) out.position.x-=end*.010*Math.sin(Math.PI*u)**2;
    }

    let plantedLift;
    if (path) {
      board.set(release.qx,release.qy,release.qz,release.qw).invert();
      shift.copy(from.position);
      shift.y-=release.y;
      shift.applyQuaternion(board);
      const startX=shift.x, startZ=shift.z;
      const moving={x:0,z:0};
      const unbank=(path.start-off)*(highBone ? .57 : .735);
      const pull=foot.pop ? model.returns[0] : null;
      const flatten=pull ? Math.min(120,path.plant-path.start-pull.width) : 0;
      return (out,frame,time)=>{
        if (time<=off) return pushOff(out,frame,time);
        if (time>=path.plant) {
          planted(out,frame,path.planted.x,path.planted.z,finalHeading);
          clearRim(out,frame,true);
          return;
        }
        anchor.copy(releaseAnchor).multiplyScalar(1-smooth((time-off)/65));
        const reach=smooth((time-off)/(path.start-off));
        path.at(time,frame,moving);
        // The pop shoe meets the rising kick on its outside edge. Track
        // the grip stroke with that edge, not the ball of the foot.
        let bankIn=0;
        if (pull) {
          const dt=time-path.start;
          bankIn=dt<=pull.width ? smooth((dt+132)/132) : 1-smooth((dt-pull.width)/flatten);
          if (bankIn) {
            const elapsed=dt+.25;
            const stroke=(ramp(elapsed)-ramp(elapsed-pull.width))/pull.width;
            moving.x=mix(moving.x,pull.point[0]+pull.slide*(stroke-.5),bankIn);
            moving.z=mix(moving.z,pull.point[2],bankIn);
          }
        }
        const turn=highBone && !foot.pop ? sign*.33*reach*(1-smooth((time-path.start)/145)) : 0;
        const heading=mix(initial,finalHeading,reach)+turn;
        planted(out,frame,mix(startX,moving.x,reach),mix(startZ,moving.z,reach),heading);
        if (foot.pop) {
          const rise=.54*(1-smooth((time-off)/108));
          if (rise) out.quaternion.multiply(rotation.setFromAxisAngle(lateral,rise));
          if (bankIn) drag(out,bankIn,0,highBone ? .68 : .49);
        } else {
          // Come off the dragging edge onto the kick's local tangent.
          // Extension turns the toes out, not the sole away from the grip.
          const roll=-sign*1.02*(1-smooth((time-off)/unbank));
          if (roll) out.quaternion.multiply(rotation.setFromAxisAngle(longitudinal,roll));
        }
        const recover=foot.pop ? 50 : 12;
        if (time<off+recover) out.quaternion.slerp(from.quaternion,1-smooth((time-off)/recover));
        clearRim(out,frame,false);
        if (!foot.pop) out.position.add(shift.set(0,.004*(1-smooth((time-off)/46)),0).applyQuaternion(board));
        out.position.y+=(foot.pop ? .032 : highBone ? .004 : .009)*4*reach*(1-reach);
      };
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
            // Retain the planted sole's 2 mm allowance through the
            // deeper bank, including the ankle correction that follows.
            lift=Math.max(lift,(highBone ? .008 : .006)+profile(shift.x,shift.z)-shift.y);
          }
        }
        if (locked) plantedLift=lift;
      }
      if (lift>0) out.position.add(shift.set(0,lift+.00001,0).applyQuaternion(board));
    }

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
    const turning=shove && model.catchTime!==null && target && !descending;
    const flight=meet-off;
    const alignFrom=descending ? .5 : flip ? 1-48/flight : turning ? 1-Math.min(246/flight,.58) : .60;
    const alignUntil=descending ? .82 : turning ? 1-Math.min(58/flight,.25) : 1;
    const grip=target ? pose() : null;
    if (grip) {
      board.set(touchdown.qx,touchdown.qy,touchdown.qz,touchdown.qw).invert();
      grip.position.copy(to.position);
      grip.position.y-=touchdown.y;
      grip.position.applyQuaternion(board);
      grip.quaternion.multiplyQuaternions(board,to.quaternion);
    }
    const airborne = new Quaternion().setFromAxisAngle(up,initial+twist);
    // The turned-out toe needs the whole interval after unbanking to
    // return to its catch heading, especially on short rough-floor flips.
    const unbank=.41, recover=kick ? unbank : .48;
    const apex = end ? model.height+(flip ? .15 : .18) : from.position.y+9.81*((land-off)/1000)**2/8;
    const lift=apex-(from.position.y+to.position.y)/2;
    const startX=release.x-release.riderX, startZ=release.z-release.riderZ;
    const endX=touchdown.x-touchdown.riderX, endZ=touchdown.z-touchdown.riderZ;
    // Follow the outside toe past the heel-side corner before drawing
    // it back over the rising rail. Reach is relative to the rider.
    const guideSweep=settings.high ? -.157 : -.12;
    const sideReach = (kick ? .175 : .076)*flick+(turning && !foot.pop ? guideSweep : .035)*scoop;
    const alongReach = (kick ? -.18 : settings.high ? -.06 : -.07)*end*Math.abs(flick);
    const ankleFlick = (settings.high ? -.36 : trick===2 ? -.30 : -.26)*hand*flick+.025*scoop;
    return (out,frame,time)=>{
      if (time<=off || (end && strike<0 && !model.airborne)) {
        pushOff(out,frame,time);
      } else if (target && time>=meet) {
        seat(out,frame,time);
      } else {
        // Interpolate from each shoe's release relative to the moving hips.
        // This leaves a missed board free to depart underneath the skater.
        const u=Math.min(1,(time-off)/flight);
        anchor.copy(releaseAnchor).lerp(anklePivot,smooth(u/.2)).multiplyScalar(1-smooth((u-.5)/.35));
        const reach=smooth(u/.24)*(1-smooth((u-.24)/.56));
        const drift=smooth(u);
        out.position.lerpVectors(from.position,to.position,drift);
        out.position.x+=mix(startX,endX,drift)+frame.riderX-frame.x+alongReach*reach;
        out.position.z+=mix(startZ,endZ,drift)+frame.riderZ-frame.z+sideReach*reach;
        // Ease the rear shoe off the scoop before accelerating into the
        // tuck. It has less time to rise now that the board meets it higher.
        const tuck=turning && foot.pop ? 1-.45*Math.max(0,1-u/.25)**2 :
          foot.pop && settings.high && flip ? 1-.56*(1-u)**4 : 1;
        const arc=4*u*(1-u)*tuck;
        // Lead knee folds first. The trailing leg stays tucked a little
        // longer; both straighten again before taking the rider's weight.
        let gap=arc*lift;
        if (!end && settings.high) {
          const phase=u+.022*sign*hand*model.direction*arc;
          gap+=.48*(4*phase*(1-phase))**2;
        }
        out.position.y=mix(from.position.y,to.position.y,u)+gap;
        if (turning) {
          // Pull the guide up and in off the rising kick. The scooping
          // shoe follows through, then folds later over the passing rail.
          if (foot.pop) {
            out.position.y+=.117*smooth(u/.23)*(1-smooth((u-.51)/.33));
          } else {
            const lift=1-Math.max(0,1-u/.26)**2;
            const pull=lift*(1-smooth((u-.40)/.43));
            out.position.y+=(settings.high ? .083 : .095)*pull;
            out.position.x+=end*.15*pull;
          }
        }
        out.quaternion.copy(from.quaternion).slerp(airborne,smooth(u/unbank));
        out.quaternion.multiply(ankle.setFromAxisAngle(lateral,reach*ankleFlick));
        out.quaternion.multiply(ankle.setFromAxisAngle(longitudinal,reach*twist));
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
          } else if (turning) {
            // Track the moving grip horizontally before seating the
            // sole. The vertical gap closes with nonzero speed at touch;
            // fading it out with alignment made the shoes wait on deck.
            const v=Math.min(1,(meet-time)/129);
            shift.y+=.24*v*(1+v-v*v);
          } else {
            shift.y+=gap*(1-align);
          }
          out.position.lerp(shift,align);
          // A free foot aims at the interception pose, not the current
          // roll angle of the still-flipping deck underneath it.
          if (!flip) {
            const orient=turning ? smooth(1-(meet-time)/136) : align;
            out.quaternion.slerp(rotation.multiplyQuaternions(board,grip.quaternion),orient);
          }
        }
        if (flick) {
          // On a high jump the toe/heel drives down relative to the
          // rising skater. Holding it near the floor locks the knee.
          const stroke=smooth(u/.24)*(1-smooth((u-.24)/.33));
          const offset=shift.copy(tip).applyQuaternion(out.quaternion).y;
          const rise=settings.high ? frame.riderY-release.riderY : 0;
          const drop=!settings.high && trick===3 ? .025 : .05;
          out.position.y=mix(out.position.y,tipHeight-drop-offset+rise,stroke*Math.min(1,Math.abs(flick)));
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
      }
    };
  });
  const solve=legSolver(model), body=bodyFrame();
  function sample(out,feet,frame,time) {
    for (let i=0;i<2;i++) {
      anchors[i].set(0,0,0);
      paths[i](feet[i],frame,time);
    }
    solve(out,feet,anchors,frame,time);
  }
  // Sampling either side, rather than differencing playback frames, also
  // works on pause, backward seeks and changes of playback speed.
  let prev,next,scratch,momentum;
  const other={};
  return (feet,frame,time,exchange=false)=>{
    sample(body,feet,frame,time);
    if (exchange) {
      if (!momentum) {
        prev=bodyFrame(); next=bodyFrame(); scratch=[pose(),pose()];
        momentum=momentumSolver(model.riderMass);
      }
      const start=Math.max(0,time-1), stop=Math.min(model.finish,time+1);
      sample(prev,scratch,at(start,other),start);
      sample(next,scratch,at(stop,other),stop);
      momentum(body,prev,next,(stop-start)/1000,frame);
    }
    return body;
  };
}
