import { Quaternion, Vector3 } from 'three/webgpu';

// Solve a bend every ~10 cm; the intervening PMX joints retain their
// original local offsets. Hair follows the scalp, not the head's pitch.
const strips=[
  ['L_sleeveD',30,3],['R_sleeveD',30,3],['ribbonC',25,3],
  ['ribbonB',20,4],['ribbonF',25,4],['L_ribbonA',15,4],['R_ribbonA',15,4],
  ['L_hairE',17,2],['R_hairE',17,2]
];
const step=8, dt=step/1000;
const down=new Vector3(0,-1,0), up=new Vector3(0,1,0);
const point=()=>new Vector3();

function panel(bones,[name,count,stride],samples) {
  const hair=name.endsWith('hairE');
  const tail=name==='tail';
  const prefix=hair || tail ? `${name}_jnt` : `${name}_01_jnt_`;
  const joints=Array.from({length:count},(_,i)=>bones.get(prefix+(i+1)));
  const links=[];
  for (let i=0;i<count-1;i+=stride) {
    const rest=point();
    for (let j=i+1;j<=Math.min(i+stride,count-1);j++) rest.add(joints[j].position);
    const length=rest.length();
    links.push({bone:joints[i],length,p:point(),prev:point(),
      axis:tail ? rest.normalize() : null,
      hang:tail ? null : new Quaternion().setFromUnitVectors(rest.normalize(),down),
      rotations:new Float32Array(4*samples)});
  }
  return {links,root:joints[0],anchor:point(),wide:name.includes('sleeve'),hair};
}

// Bake in simulation time, never from the last displayed frame. Work in
// a frame translating at approach velocity so the initial rolling pose
// can settle in the same airflow without inventing an acceleration.
export function clothMotion(bones,model,poseBody) {
  const last=Math.ceil(model.finish/step);
  const panels=strips.map(spec=>panel(bones,spec,last+1));
  // Alternate tail joints carry the skin weights. Preserve the curved
  // bind offsets and let the last weighted joint carry its ornament.
  const tail=panel(bones,['tail',17,2],last+1);
  const chains=[...panels,tail];
  const lift=new Quaternion().setFromAxisAngle(new Vector3(1,0,0),.52);
  const tailFrame=new Quaternion(), target=new Quaternion();
  const rest=point(), direction=point(), previousRoot=point(), carry=point();
  const drift=new Vector3().fromArray(model.velocity);
  const wind=new Vector3().fromArray(model.wind).sub(drift).multiplyScalar(dt);
  const offset=point(), move=point(), flow=point(), delta=point(), span=point();
  const orientation=new Quaternion(), turn=new Quaternion(), parent=new Quaternion();
  const feet=[0,1].map(()=>({position:point(),quaternion:new Quaternion()}));
  const frame={};
  const pelvis=point(), neck=point(), head=point();
  const legs=['左','右'].map(side=>({
    thigh:bones.get(side+'足D'), shin:bones.get(side+'ひざD'), foot:bones.get(side+'足首D'),
    hip:point(), knee:point(), ankle:point()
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
  // Weightless, one-way inertial follow. A moving root leaves the free
  // endpoints behind. Restore the original bend, progressively softer
  // toward the tip, with no downward force or time-driven wag.
  function advanceTail(sample) {
    let a=tail.anchor;
    if (sample===-100) previousRoot.copy(a);
    carry.subVectors(a,previousRoot);
    previousRoot.copy(a);
    parent.copy(tailFrame);
    for (let i=0;i<tail.links.length;i++) {
      const {p,prev,axis,length,rotations}=tail.links[i];
      const u=i/(tail.links.length-1);
      const frequency=42-20*u;
      target.copy(tailFrame).slerp(parent,.45);
      rest.copy(axis).applyQuaternion(target);
      if (sample===-100) {
        p.copy(a).addScaledVector(rest,length);
        prev.copy(p);
      }
      // Dampen bending, not the entire skater's velocity. Each pin
      // carries the next link with it during sustained rise or descent.
      move.subVectors(p,prev).lerp(carry,1.5*frequency*dt);
      prev.copy(p);
      flow.subVectors(wind,move);
      p.add(move).addScaledVector(flow,.12*model.density*flow.length());
      p.lerp(delta.copy(a).addScaledVector(rest,length),(frequency*dt)**2);
      // Spread sharp changes over the chain instead of kinking one
      // joint. Apply a swing, not a new twist about the link axis.
      direction.subVectors(p,a).normalize();
      turn.setFromUnitVectors(rest,direction).multiply(target);
      parent.rotateTowards(turn,.24);
      direction.copy(axis).applyQuaternion(parent);
      p.copy(a).addScaledVector(direction,length);
      carry.subVectors(p,prev);
      if (sample>=0) parent.toArray(rotations,4*sample);
      a=p;
    }
  }
  function advance({links,anchor,wide,hair},sample) {
    // Damped Verlet. Effective projected area per kg is lower for the
    // lined sleeve than the narrow, light streamers. Drag uses relative air.
    const drag=.5*model.density*(wide ? .65 : 1.2);
    for (const {p,prev} of links) {
      move.subVectors(p,prev).multiplyScalar(.987);
      prev.copy(p);
      flow.subVectors(wind,move);
      p.add(move).addScaledVector(flow,drag*flow.length());
      p.y-=9.81*dt*dt;
    }
    // Distribute tension through the strip, then project from the pinned
    // end. A light bend resistance smooths folds between adjacent links.
    for (let pass=0;pass<5;pass++) {
      for (let i=links.length-1;i>0;i--) {
        const {p,length}=links[i], a=links[i-1].p;
        delta.subVectors(p,a);
        delta.multiplyScalar(.5*(1-length/delta.length()));
        p.sub(delta); a.add(delta);
      }
      let a=anchor;
      for (let i=0;i<links.length;i++) {
        const {p,length}=links[i];
        if (i+1<links.length) p.lerp(delta.copy(a).lerp(links[i+1].p,.5),.065);
        if (pass===4) {
          p.sub(offset);
          exclude(p,pelvis,neck,wide ? .21 : .16);
          if (hair) exclude(p,neck,head,.115);
          for (const leg of legs) {
            exclude(p,leg.hip,leg.knee,wide ? .14 : .10);
            exclude(p,leg.knee,leg.ankle,wide ? .11 : .075);
          }
          p.add(offset);
          p.y=Math.max(wide ? .13 : .055,p.y);
        }
        delta.subVectors(p,a).setLength(length);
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
  for (let sample=-100;sample<=last;sample++) {
    if (sample===-100 || sample>0) {
      const t=Math.min(model.finish,Math.max(0,sample*step));
      const body=model.moveFeet(feet,model.at(t,frame),t);
      poseBody(body,feet,t);
      offset.set(frame.x,0,frame.z).addScaledVector(drift,-t*.001);
      bones.get('下半身').getWorldPosition(pelvis);
      bones.get('首').getWorldPosition(neck);
      bones.get('頭').getWorldPosition(head);
      for (const l of legs) {
        l.thigh.getWorldPosition(l.hip);
        l.shin.getWorldPosition(l.knee);
        l.foot.getWorldPosition(l.ankle);
      }
      delta.subVectors(legs[0].hip,legs[1].hip);
      orientation.setFromAxisAngle(up,Math.atan2(-delta.z,delta.x));
      tail.root.getWorldPosition(tail.anchor).add(offset);
      tail.root.parent.getWorldQuaternion(turn);
      target.copy(orientation).slerp(turn,.25).multiply(lift);
      if (sample<0) tailFrame.copy(target);
      else tailFrame.slerp(target,1-Math.exp(-dt/.04));
      for (const {root,anchor,links} of panels) {
        root.getWorldPosition(anchor).add(offset);
        if (sample<0) {
          let a=anchor;
          for (const {p,prev,length} of links) {
            p.copy(a).addScaledVector(down,length);
            prev.copy(p);
            a=p;
          }
        }
      }
    }
    for (const strip of panels) advance(strip,sample);
    advanceTail(sample);
  }
  return time=>{
    const s=Math.min(time/step,last), i=Math.floor(s), j=Math.min(i+1,last);
    for (const {root,links} of chains) {
      root.parent.getWorldQuaternion(parent);
      for (const {bone,rotations} of links) {
        orientation.fromArray(rotations,4*i).slerp(turn.fromArray(rotations,4*j),s-i);
        bone.quaternion.copy(parent).invert().multiply(orientation);
        parent.copy(orientation);
      }
    }
  };
}
