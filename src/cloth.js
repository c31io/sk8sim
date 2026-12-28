import { Euler, Quaternion, Vector3 } from 'three/webgpu';

// Solve a bend every ~10 cm; the intervening PMX joints retain their
// original local offsets.
const strips=[
  ['L_sleeveD',30,3],['R_sleeveD',30,3],['ribbonC',25,3],
  ['ribbonB',20,4],['ribbonF',25,4],['L_ribbonA',15,4],['R_ribbonA',15,4]
];
const step=8, dt=step/1000;
const cuffFloor=.15, cuffRate=26;
// Allow a quarter turn to fold a descending cuff against the ground.
const floorDecay=Math.exp(-dt*cuffRate/(Math.PI/2));
const down=new Vector3(0,-1,0), up=new Vector3(0,1,0);
const point=()=>new Vector3();

function panel(bones,[name,count,stride],samples) {
  const tail=name==='tail', wide=name.includes('sleeve');
  const prefix=tail ? `${name}_jnt` : `${name}_01_jnt_`;
  const joints=Array.from({length:count},(_,i)=>bones.get(prefix+(i+1)));
  const links=[];
  const lastLink=Math.floor((count-2)/stride);
  let socket, previousMass=1;
  for (let i=0;i<count-1;i+=stride) {
    const rest=point();
    for (let j=i+1;j<=Math.min(i+stride,count-1);j++) rest.add(joints[j].position);
    if (tail && i===0) {
      socket=rest;
      continue;
    }
    const length=rest.length();
    // Taper the sleeves toward the cuff. A lighter tip takes more of
    // each tension correction without adding energy to its velocity.
    const s=wide ? links.length/lastLink : 0;
    // The last bend is one link before the free end.
    const bend=wide ? .065-.05*Math.min(1,links.length/(lastLink-1)) : .065;
    const mass=1-.85*s+.10*s*s;
    const share=previousMass/(previousMass+mass);
    previousMass=mass;
    links.push({bone:joints[i],length,p:point(),prev:point(),last:wide ? point() : null,
      share,retention:.987+.008*s,bend,
      axis:tail ? rest.normalize() : null,
      hang:tail ? null : new Quaternion().setFromUnitVectors(rest.normalize(),down),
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
  // Alternate tail joints carry the skin weights. Preserve the curved
  // bind offsets and let the last weighted joint carry its ornament.
  const tail=panel(bones,['tail',17,2],last+1);
  tail.previous=point();
  for (const [i,link] of tail.links.entries()) {
    link.frequency=42-20*i/(tail.links.length-1);
    link.swing=new Quaternion();
  }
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
      // The PMX spreads the long locks for the bind pose. In Si's run
      // and jump they leave the nape together, then fan out at the tips.
      const gather=long ? new Quaternion().setFromUnitVectors(axis,
        new Vector3(axis.x*(.2+.2*i/(links.length-1)),axis.y,axis.z-.4).normalize()) : null;
      return {bone,min,max,back,bank,frequency,length,axis,gather,swing:long ? new Quaternion() : null,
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
  // Damped Verlet in the moving parent frame. The tail floats without
  // gravity, long locks fall away from the scalp, and the fringe follows
  // the tighter joint limits in the PMX. No time-driven wag or flutter.
  function follow(chain,sample) {
    const {links,anchor,previous,long}=chain;
    const floating=chain===tail;
    const base=floating ? tailFrame : scalp;
    const drag=model.density*(floating ? .12 : long ? .55 : .25);
    let a=anchor;
    if (sample===-100) previous.copy(a);
    carry.subVectors(a,previous);
    previous.copy(a);
    parent.copy(base);
    for (const {axis,length,frequency,p,prev,min,max,back,bank,gather,swing,rotations} of links) {
      if (long) target.copy(base).multiply(gather).slerp(parent,.56);
      else if (floating) target.copy(parent).slerp(base,.55);
      else target.copy(parent);
      rest.copy(axis).applyQuaternion(target);
      if (sample===-100) {
        p.copy(a).addScaledVector(rest,length);
        prev.copy(p);
      }
      // Dampen motion relative to the preceding joint, not the jump.
      move.subVectors(p,prev).lerp(carry,1.5*frequency*dt);
      prev.copy(p);
      flow.subVectors(wind,move);
      p.add(move).addScaledVector(flow,drag*flow.length());
      if (!floating) p.y-=9.81*dt*dt;
      p.lerp(delta.copy(a).addScaledVector(rest,length),(frequency*dt)**2);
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
        swing.slerp(parent,1/Math.hypot(1,rate/11));
        parent.copy(swing);
      } else {
        direction.applyQuaternion(local.copy(parent).invert());
        bend.setFromQuaternion(turn.setFromUnitVectors(axis,direction));
        bend.set(Math.max(min[0],Math.min(back,bend.x)),0,Math.max(-bank,min[2],Math.min(bank,max[2],bend.z)));
        parent.multiply(turn.setFromEuler(bend));
      }
      p.copy(a).addScaledVector(direction.copy(axis).applyQuaternion(parent),length);
      carry.subVectors(p,prev);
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
  function advance({links,anchor,wide},sample) {
    // Damped Verlet. Effective projected area per kg is lower for the
    // lined sleeve than the narrow, light streamers. Drag uses relative air.
    const drag=.5*model.density*(wide ? .65 : 1.2);
    const fall=(wide ? .5 : 1)*9.81*dt*dt;
    if (sample===-100) {
      // Start the free sleeve in static tension under the same drag and
      // weight as the moving strip. Dropping it straight down through the
      // rider and floor lets the first contact choose which way it trails.
      direction.copy(down);
      if (wide) direction.multiplyScalar(fall).addScaledVector(wind,drag*wind.length()).normalize();
      let a=anchor;
      for (const {p,prev,length} of links) {
        p.copy(a).addScaledVector(direction,length);
        if (wide) {
          projectStrip(p,wide);
          if (p.y===cuffFloor && a.y-cuffFloor<length) {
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
      for (let i=links.length-1;i>0;i--) {
        const {p,length,share}=links[i], a=links[i-1].p;
        delta.subVectors(p,a);
        delta.multiplyScalar(1-length/delta.length());
        p.addScaledVector(delta,-share);
        a.addScaledVector(delta,1-share);
      }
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
        if (wide && pass===4) {
          // Damp rapid bends as tension reaches the free cuff. Feed the
          // corrected direction back into Verlet, preserving link length.
          const {last}=links[i];
          if (sample>-100) {
            const rate=last.angleTo(delta)/dt;
            delta.lerp(last,1-1/Math.hypot(1,rate/cuffRate)).setLength(length);
          }
          // Restoring length and damping can undo the floor projection.
          // Lay the remaining link length along the floor, not through it.
          if (a.y+delta.y<cuffFloor) {
            const drop=a.y-cuffFloor;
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
    for (const {p,hang,rotations} of links) {
      // Swing from vertical so a horizontal bind-pose cuff can trail in
      // either direction without a 180° twist when the stance reverses.
      delta.subVectors(p,a).normalize();
      turn.setFromUnitVectors(down,delta).multiply(orientation).multiply(hang).toArray(rotations,4*sample);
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
