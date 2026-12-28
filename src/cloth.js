import { Euler, Quaternion, Vector3 } from 'three/webgpu';

// Solve a bend every ~10 cm; the intervening PMX joints retain their
// original local offsets.
const strips=[
  ['L_sleeveD',30,3],['R_sleeveD',30,3],['ribbonC',25,3],
  ['ribbonB',20,4],['ribbonF',25,4],['L_ribbonA',15,4],['R_ribbonA',15,4]
];
const step=8, dt=step/1000;
const fall=.35*9.81*dt*dt; // Shared visual gravity for hair, sleeves and ribbons.
const fabricMassScale=.75; // Uniform scaling changes drag per kg, not the link mass ratios.
const cuffFloor=.15, cuffRate=26, stripTwistRate=16;
// Allow a quarter turn to fold a descending cuff against the ground.
const floorDecay=Math.exp(-dt*cuffRate/(Math.PI/2));
const down=new Vector3(0,-1,0), up=new Vector3(0,1,0);
const point=()=>new Vector3();

// A lighter tip takes more of each tension correction. Keep the same
// amount of taper on long locks and on shorter chains with fewer bends.
const mass=t=>1-.85*t+.10*t*t;
function taper(i,last,lastBend=last) {
  const s=last ? i/last : 0;
  const previous=mass(i ? (i-1)/last : 0);
  return {s,share:previous/(previous+mass(s)),retention:.987+.008*s,
    bend:lastBend ? .065-.05*Math.min(1,i/lastBend) : .065};
}

function panel(bones,[name,count,stride],samples) {
  const tail=name==='tail', wide=name.includes('sleeve');
  const prefix=tail ? `${name}_jnt` : `${name}_01_jnt_`;
  const joints=Array.from({length:count},(_,i)=>bones.get(prefix+(i+1)));
  const links=[];
  const lastLink=Math.floor((count-2)/stride);
  let socket;
  for (let i=0;i<count-1;i+=stride) {
    const rest=point();
    for (let j=i+1;j<=Math.min(i+stride,count-1);j++) rest.add(joints[j].position);
    if (tail && i===0) {
      socket=rest;
      continue;
    }
    const length=rest.length();
    links.push({bone:joints[i],length,p:point(),prev:point(),last:tail ? null : point(),
      // The final strip segment has no further bend beyond it.
      ...taper(links.length,lastLink,lastLink-1),
      axis:rest.normalize(),
      hang:tail ? null : new Quaternion().setFromUnitVectors(rest,down),
      rotations:new Float32Array(4*samples)});
  }
  return {links,root:joints[0],anchor:point(),wide,socket};
}

// Bake in simulation time, never from the last displayed frame. Work in
// a frame translating at approach velocity so the initial rolling pose
// can settle in the same airflow without inventing an acceleration.
export function clothMotion(bones,locks,model,poseBody) {
  const last=Math.ceil(model.finish/step);
  const panels=strips.map(spec=>panel(bones,spec,last+1));
  // The first two panels are the sleeves. The arm ribbons share their
  // attachment parent, but the two arms have different ribbon counts.
  const frontArm=panels[model.lead].root.parent;
  const rearward=new Vector3(0,0,-model.settings.hand);
  const hipCenter=point();
  // Alternate tail joints carry the skin weights. Preserve the curved
  // bind offsets and let the last weighted joint carry its ornament.
  const tail=panel(bones,['tail',17,2],last+1);
  tail.previous=point();
  for (const [i,link] of tail.links.entries()) {
    link.frequency=42-20*i/(tail.links.length-1);
    link.swing=new Quaternion();
  }
  const identity=new Quaternion();
  let previousAxis;
  const hair=locks.map(({root,links,long})=>({
    root,long,anchor:point(),previous:point(),
    links:links.map(({bone,end,min,max},i)=>{
      const length=end.length();
      // Shorter tufts rebound faster. Cap the bend back into the cheek.
      const frequency=long ? 32-14*i/(links.length-1) : 1.7/Math.hypot(length,.02);
      const fringe=bone.name.includes('hairA') || bone.name.includes('hairB');
      const back=long ? 0 : Math.min(max[0],fringe ? .06 : bone.name.includes('hair') ? .1 : Infinity);
      const bank=fringe ? .07 : Infinity;
      const axis=end.clone().divideScalar(length);
      const material=taper(i,links.length-1);
      // Keep the nape's shape, but measure the free end's bend from the
      // preceding tangent, not from the hook sculpted into the bind pose.
      const align=long && i ? new Quaternion().setFromUnitVectors(axis,previousAxis)
        .slerp(identity,1-material.s**3) : null;
      previousAxis=axis;
      const gather=long ? new Quaternion().setFromUnitVectors(axis,
        new Vector3(axis.x*(.2+.2*material.s),axis.y,axis.z-.4).normalize()) : null;
      return {bone,min,max,back,bank,frequency,length,axis,gather,align,...material,
        swing:long ? new Quaternion() : null,
        p:point(),prev:point(),rotations:new Float32Array(4*(last+1))};
    })
  }));
  const chains=[...panels,tail,...hair];
  const scalp=new Quaternion(), local=new Quaternion(), bend=new Euler();
  const waist=bones.get('下半身');
  const tailFrame=new Quaternion(), target=new Quaternion();
  const lateral=new Vector3(1,0,0);
  const rest=point(), direction=point(), carry=point();
  const drift=new Vector3().fromArray(model.velocity);
  const wind=new Vector3().fromArray(model.wind).sub(drift).multiplyScalar(dt);
  const offset=point(), move=point(), flow=point(), delta=point(), span=point();
  const orientation=new Quaternion(), turn=new Quaternion(), parent=new Quaternion();
  const feet=[0,1].map(()=>({position:point(),quaternion:new Quaternion()}));
  const frame={};
  const pelvis=point(), neck=point(), head=point();
  const legs=['左','右'].map(side=>({
    thigh:bones.get(side+'足D'), shin:bones.get(side+'ひざD'), foot:bones.get(side+'足首D'),
    arm:bones.get(side+'腕'), hinge:bones.get(side+'ひじ'), hand:bones.get(side+'手首'),
    finger:bones.get(side+'中指先'),
    hip:point(), knee:point(), ankle:point(), shoulder:point(), elbow:point(), wrist:point(), tip:point()
  }));
  // The cloth is one-way coupled. Keep the hanging strips outside the
  // trunk and bent legs without applying an extra reaction to the skater.
  function exclude(p,a,b,radius) {
    span.subVectors(b,a);
    delta.subVectors(p,a);
    delta.addScaledVector(span,-Math.max(0,Math.min(1,delta.dot(span)/span.lengthSq())));
    const r2=delta.lengthSq();
    if (r2<radius*radius && r2>0) p.addScaledVector(delta,radius/Math.sqrt(r2)-1);
  }
  function tension(links) {
    for (let i=links.length-1;i>0;i--) {
      const {p,length,share}=links[i], a=links[i-1].p;
      delta.subVectors(p,a);
      delta.multiplyScalar(1-length/delta.length());
      p.addScaledVector(delta,-share);
      a.addScaledVector(delta,1-share);
    }
  }
  // Damped Verlet in the moving parent frame. The tail floats without
  // gravity, long locks fall away from the scalp, and the fringe follows
  // the tighter joint limits in the PMX. No time-driven wag or flutter.
  function follow(chain,sample) {
    const {links,anchor,previous,long}=chain;
    const floating=chain===tail;
    const base=floating ? tailFrame : scalp;
    const drag=model.density*(floating ? .12 : (long ? .55 : .25)/fabricMassScale);
    let a=anchor;
    if (sample===-100) previous.copy(a);
    carry.subVectors(a,previous);
    previous.copy(a);
    // Predict the entire lock before distributing tension, then enforce
    // the scalp attachment and PMX angular limits from root to tip.
    if (!floating && sample>-100) {
      for (const {p,prev,frequency,retention,s} of links) {
        move.subVectors(p,prev);
        delta.copy(move);
        // A free tip can outrun its parent: transmit tension without
        // dragging its velocity back to the slower upstream segment.
        move.lerp(carry,1.5*frequency*dt*(long ? 1-s*s : 1)).multiplyScalar(retention);
        carry.copy(delta);
        prev.copy(p);
        flow.subVectors(wind,move);
        p.add(move).addScaledVector(flow,drag*flow.length());
        p.y-=fall;
      }
      tension(links);
    }
    parent.copy(base);
    for (const {axis,length,frequency,p,prev,min,max,back,bank,gather,align,swing,rotations,bend:stiffness,s} of links) {
      // The scalp sets the root direction. Farther down a lock, follow
      // the preceding bend instead of turning directly with the head.
      if (align) parent.multiply(align);
      if (long) target.copy(base).multiply(gather).slerp(parent,.56+.44*s);
      else if (floating) target.copy(parent).slerp(base,.55);
      else target.copy(parent);
      rest.copy(axis).applyQuaternion(target);
      if (sample===-100) {
        p.copy(a).addScaledVector(rest,length);
        prev.copy(p);
      }
      if (floating) {
        move.subVectors(p,prev).lerp(carry,1.5*frequency*dt);
        prev.copy(p);
        flow.subVectors(wind,move);
        p.add(move).addScaledVector(flow,drag*flow.length());
      }
      p.lerp(delta.copy(a).addScaledVector(rest,length),(frequency*dt)**2*(floating ? 1 : stiffness/.065));
      if (long) {
        p.sub(offset);
        exclude(p,neck,head,.115);
        exclude(p,pelvis,neck,.16);
        for (const l of legs) {
          exclude(p,l.shoulder,l.elbow,.088);
          exclude(p,l.elbow,l.wrist,.074);
          exclude(p,l.hip,l.knee,.105);
          exclude(p,l.knee,l.ankle,.08);
        }
        p.add(offset);
        p.y=Math.max(.055,p.y);
      }
      direction.subVectors(p,a).normalize();
      if (floating || long) {
        turn.setFromUnitVectors(rest,direction).multiply(target);
        parent.rotateTowards(turn,floating ? .24 : .55);
        // A fast waist turn or a shoulder brushing a lock can displace
        // several links together. Dissipate the angular impulse before
        // propagating it down the chain. The socket itself stays rigid.
        if (sample===-100) swing.copy(parent);
        const rate=swing.angleTo(parent)/dt;
        swing.slerp(parent,1/Math.hypot(long ? 1+.28*s*(1-s) : 1,rate/11));
        parent.copy(swing);
      } else {
        direction.applyQuaternion(local.copy(parent).invert());
        bend.setFromQuaternion(turn.setFromUnitVectors(axis,direction));
        bend.set(Math.max(min[0],Math.min(back,bend.x)),0,Math.max(-bank,min[2],Math.min(bank,max[2],bend.z)));
        parent.multiply(turn.setFromEuler(bend));
      }
      p.copy(a).addScaledVector(direction.copy(axis).applyQuaternion(parent),length);
      if (floating) carry.subVectors(p,prev);
      if (sample>=0) parent.toArray(rotations,4*sample);
      a=p;
    }
  }
  function projectStrip(p,wide) {
    p.sub(offset);
    exclude(p,pelvis,neck,wide ? .21 : .16);
    for (const leg of legs) {
      exclude(p,leg.hip,leg.knee,wide ? .14 : .10);
      exclude(p,leg.knee,leg.ankle,wide ? .11 : .075);
      // The hanging cuff extends well past its simulated spine.
      exclude(p,leg.wrist,leg.tip,wide ? .20 : .065);
    }
    p.add(offset);
    p.y=Math.max(wide ? cuffFloor : .055,p.y);
  }
  function advance({links,anchor,wide,root},sample) {
    // Damped Verlet. Effective projected area per kg is lower for the
    // lined sleeve than the narrow, light streamers. Drag uses relative air.
    const front=root.parent===frontArm;
    // Release the arranged strips from rest at the start of the ride.
    // Preroll would blow them around the front before the first frame.
    const initial=front ? 0 : -100;
    if (sample<initial) return;
    const drag=.5*model.density*(wide ? .65 : 1.2)/fabricMassScale;
    if (sample===initial) {
      direction.copy(down).multiplyScalar(fall).addScaledVector(wind,drag*wind.length()).normalize();
      // Lay the leading arm's loose fabric around the outside of the hip
      // and across the back hem. Only the initial drape uses this route.
      if (front) hipCenter.lerpVectors(legs[0].hip,legs[1].hip,.5).add(offset);
      // When the wind opposes the drape, turn through a hanging fold
      // instead of doubling the strip back over itself at the hip.
      const opposition=front ? Math.max(0,-direction.dot(rearward)) : 0;
      let a=anchor;
      for (const {p,prev,length} of links) {
        if (front) {
          const depth=delta.subVectors(a,hipCenter).dot(rearward);
          const wrap=Math.max(0,Math.min(.78,(.24-depth)/.26));
          delta.copy(direction).lerp(rearward,wrap).addScaledVector(down,opposition*wrap*(1-wrap)).normalize();
          p.copy(a).addScaledVector(delta,length);
        } else p.copy(a).addScaledVector(direction,length);
        if (wide || front) {
          projectStrip(p,wide);
          if (wide && p.y===cuffFloor && a.y-cuffFloor<length) {
            // Lay the slack along the ground instead of normalizing a
            // near-vertical step back through it. Without airflow use
            // the drape so far, or outward if hanging straight down.
            const drop=a.y-cuffFloor;
            delta.subVectors(p,a).setY(0);
            if (!delta.lengthSq()) delta.subVectors(a,anchor).setY(0);
            if (!delta.lengthSq()) delta.subVectors(a,pelvis).sub(offset).setY(0);
            p.copy(a).add(delta.setLength(Math.sqrt(length*length-drop*drop))).setY(cuffFloor);
          } else p.sub(a).setLength(length).add(a);
        }
        prev.copy(p);
        a=p;
      }
    }
    // Dissipate contact corrections while settling the stationary cuff.
    const settling=wide && sample<0;
    for (const {p,prev,retention} of links) {
      move.subVectors(p,prev).multiplyScalar(settling ? .8 : retention);
      prev.copy(p);
      flow.subVectors(wind,move);
      p.add(move).addScaledVector(flow,drag*flow.length());
      p.y-=fall;
    }
    // Distribute tension through the strip, then project from the pinned
    // end. A light bend resistance smooths folds between adjacent links.
    for (let pass=0;pass<5;pass++) {
      tension(links);
      let a=anchor;
      for (let i=0;i<links.length;i++) {
        const {p,length,bend}=links[i];
        if (i+1<links.length) p.lerp(delta.copy(a).lerp(links[i+1].p,.5),bend);
        if (pass===4) {
          projectStrip(p,wide);
          // Slow the descending cuff over the time it takes a link to
          // bend away from the floor under its angular damping.
          if (wide) p.y=Math.max(p.y,cuffFloor+floorDecay*(links[i].prev.y-cuffFloor));
        }
        delta.subVectors(p,a).setLength(length);
        if (pass===4) {
          const {last,s}=links[i];
          if (sample>initial) {
            // Pass the upstream segment's previous direction down the
            // ribbon, not the bend just solved in this same step.
            // Release the ribbon from its neighbor at the free end.
            // Wide cuffs can turn faster there as the fabric gets lighter.
            const coupling=wide ? 0 : s*(1-s);
            if (coupling) delta.lerp(carry.setLength(length),.6*coupling).setLength(length);
            const rate=last.angleTo(delta)/dt;
            const limit=wide ? cuffRate*(1+.5*s*s) : 18;
            const response=1/Math.hypot(1+3*coupling,rate/limit);
            delta.lerp(last,1-response).setLength(length);
            if (!wide) carry.copy(last);
          }
          // Restoring length and damping can undo the floor projection.
          // Lay the remaining link length along the floor, not through it.
          const floor=wide ? cuffFloor : .055;
          if (a.y+delta.y<floor) {
            const drop=a.y-floor;
            delta.y=0;
            if (!delta.lengthSq()) delta.subVectors(a,pelvis).sub(offset).setY(0);
            delta.setLength(Math.sqrt(length*length-drop*drop)).setY(-drop);
          }
          last.copy(delta);
        }
        p.copy(a).add(delta);
        a=p;
      }
    }
    if (sample<0) return;
    let a=anchor;
    for (const {p,prev,axis,hang,rotations} of links) {
      if (sample===initial) prev.copy(p);
      // Swing from vertical so a horizontal bind-pose cuff can trail in
      // either direction without a 180° twist when the stance reverses.
      delta.subVectors(p,a).normalize();
      turn.setFromUnitVectors(down,delta).multiply(orientation).multiply(hang);
      if (sample>0) {
        // Carry the strip around the bend first. Only the twist about
        // its new tangent is rate-limited, even when the tip flips up.
        parent.fromArray(rotations,4*(sample-1)).normalize();
        direction.copy(axis).applyQuaternion(parent);
        parent.premultiply(target.setFromUnitVectors(direction,delta));
        turn.copy(parent.rotateTowards(turn,stripTwistRate*dt));
      }
      turn.toArray(rotations,4*sample);
      a=p;
    }
  }
  function bake(sample) {
    if (sample===-100 || sample>0) {
      const t=Math.min(model.finish,Math.max(0,sample*step));
      const body=model.poseAt(feet,model.at(t,frame),t);
      poseBody(body,feet,t);
      offset.set(frame.x,0,frame.z).addScaledVector(drift,-t*.001);
      waist.getWorldPosition(pelvis);
      bones.get('首').getWorldPosition(neck);
      bones.get('頭').getWorldPosition(head);
      bones.get('頭').getWorldQuaternion(scalp);
      for (const lock of hair) lock.root.getWorldPosition(lock.anchor).add(offset);
      for (const l of legs) {
        l.thigh.getWorldPosition(l.hip);
        l.shin.getWorldPosition(l.knee);
        l.foot.getWorldPosition(l.ankle);
        l.arm.getWorldPosition(l.shoulder);
        l.hinge.getWorldPosition(l.elbow);
        l.hand.getWorldPosition(l.wrist);
        l.finger.getWorldPosition(l.tip);
      }
      delta.subVectors(legs[0].hip,legs[1].hip);
      orientation.setFromAxisAngle(up,Math.atan2(-delta.z,delta.x));
      // The PMX parents the tail to the chest. Keep that attachment
      // point but aim the first segment from the current pelvis. Only
      // the free links beyond it have inertia, including during preroll.
      waist.getWorldQuaternion(tailFrame);
      tail.root.getWorldPosition(tail.anchor).add(offset)
        .add(delta.copy(tail.socket).applyQuaternion(tailFrame));
      // Carry the free length clear of the ground through compression.
      // Let it settle into its bind curve as the rider stands.
      const rise=model.landing ? Math.min(1,Math.max(0,(t-model.landing.rolling)/model.landing.rise)) : 0;
      // Elevation is in the vertical plane behind the stance. Using
      // the hiked hip axis for it swings the tip across the skater.
      direction.set(0,0,-1).applyQuaternion(tailFrame);
      const pitch=Math.asin(Math.max(-1,Math.min(1,direction.y)));
      tailFrame.copy(orientation).multiply(turn.setFromAxisAngle(lateral,pitch+.52*(1-rise*rise*(3-2*rise))));
      for (const {root,anchor} of panels) root.getWorldPosition(anchor).add(offset);
    }
    for (const strip of panels) advance(strip,sample);
    follow(tail,sample);
    for (const lock of hair) follow(lock,sample);
  }
  // Advance only as far as needed for interpolation. Reverse seeks and
  // visits to a previously viewed trick read the stored rotations directly.
  let baked=-101;
  function prepare(time) {
    const end=Math.min(last,Math.ceil(time/step));
    while (baked<end) bake(++baked);
  }
  function apply(time) {
    const s=Math.min(time/step,last), i=Math.floor(s), j=Math.min(i+1,last);
    for (const {root,links} of chains) {
      root.parent.getWorldQuaternion(parent);
      if (root===tail.root) {
        waist.getWorldQuaternion(tailFrame);
        root.quaternion.copy(parent).invert().multiply(tailFrame);
        parent.copy(tailFrame);
      }
      for (const {bone,rotations} of links) {
        orientation.fromArray(rotations,4*i).slerp(turn.fromArray(rotations,4*j),s-i);
        bone.quaternion.copy(parent).invert().multiply(orientation);
        parent.copy(orientation);
      }
    }
  }
  return {prepare,apply};
}
