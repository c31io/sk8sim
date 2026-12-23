import { MathUtils, Quaternion, Vector3 } from 'three/webgpu';

const point=()=>new Vector3();
const up=new Vector3(0,1,0);
const down=new Vector3(0,-1,0);
const saturate=x=>Math.min(1,Math.max(0,x));

// UV cuts duplicate vertices. Weld only the fabric solver's particles, not
// the PMX geometry: split normals, UVs, skin weights and indices stay intact.
function fabric(mesh) {
  const {geometry,skeleton}=mesh;
  const {position,skinIndex,skinWeight,drape:offset}=geometry.attributes;
  const skirt=skeleton.bones.map(b=>b.name.startsWith('裙子_'));
  const sewn=new Map(), samples=new Map(), particles=[], edges=[];
  let first=position.count,last=0;
  for (let i=0;i<position.count;i++) {
    let j=0;
    while (j<4 && !(skinWeight.getComponent(i,j)>0 && skirt[skinIndex.getComponent(i,j)])) j++;
    if (j===4) continue;
    first=Math.min(first,i); last=i;
    const rest=point().fromBufferAttribute(position,i);
    const key=`${rest.x.toFixed(4)},${rest.y.toFixed(4)},${rest.z.toFixed(4)}`;
    let particle=sewn.get(key);
    if (!particle) {
      const r=Math.hypot(rest.x,rest.z-.03);
      const z=(rest.z-.03)/r;
      const pin=saturate((rest.y-1.003)/.063);
      particle={id:particles.length,rest,x:rest.x/r,z,pin,
        rear:saturate((-z-.12)/.64)*(1-pin),p:point(),anchor:point()};
      particles.push(particle);
      sewn.set(key,particle);
    }
    samples.set(i,{particle,skin:point()});
  }
  const used=new Set(), faces=geometry.index.array;
  for (let i=0;i<faces.length;i+=3) for (let j=0;j<3;j++) {
    const a=samples.get(faces[i+j])?.particle, b=samples.get(faces[i+(j+1)%3])?.particle;
    if (!a || !b || a===b) continue;
    const key=Math.min(a.id,b.id)*particles.length+Math.max(a.id,b.id);
    if (used.has(key)) continue;
    used.add(key);
    edges.push({a:a.p,b:b.p,length:1.15*a.rest.distanceTo(b.rest)});
  }
  return {particles,edges,samples,offset,first,last};
}

// The fitted panel has no corrective morph. Linear skinning rolls its
// entire back under the pelvis at high flexion. Spread that bend between
// the waist and the free thigh instead, leaving the joint pivots alone.
function hipSurface(mesh,hipCenter,legs) {
  const {position,shorts,drape}=mesh.geometry.attributes;
  const samples=[];
  const rest=point(), skinned=point(), target=point(), other=point(), innerPoint=point();
  const rotation=new Quaternion();
  const halfWidth=legs[0].hip.position.x;
  for (let i=0;i<position.count;i++) {
    if (!shorts.getX(i)) continue;
    rest.fromBufferAttribute(position,i).sub(hipCenter);
    const {x,y,z}=rest;
    // The inner seam has nearly rigid thigh weights within millimetres
    // of a shared pelvis vertex. Distribute the turn over both layers
    // (skin and fitted fabric) before separating into the two legs.
    const rear=MathUtils.smoothstep(-z,.008,.064);
    const inner=1-MathUtils.smoothstep(Math.abs(x),.05,.10);
    const mask=Math.max(rear,inner)*MathUtils.smoothstep(y,-.16,-.085)
      *(1-MathUtils.smoothstep(y,.005,.075))*(1-MathUtils.smoothstep(Math.abs(x),.115,.155));
    if (!mask) continue;
    const width=halfWidth*MathUtils.smoothstep(y,-.16,-.075);
    samples.push({i,rest:rest.clone(),mask,rear,left:MathUtils.smoothstep(x,-width,width),
      bend:MathUtils.smoothstep(-y,-.074,.13)});
  }

  function wrap(out,leg,sample,x) {
    const {bend,rear,rest}=sample;
    // Allow compression on the inside of the bend, not on its outer arc.
    if (rear<1) {
      innerPoint.copy(rest);
      innerPoint.x-=x;
      innerPoint.applyQuaternion(leg.hip.quaternion);
      innerPoint.x+=x;
      innerPoint.lerp(rest,1-bend);
      if (!rear) return out.copy(innerPoint);
    }
    out.copy(rest);
    out.x-=x;
    out.applyQuaternion(rotation.identity().slerp(leg.hip.quaternion,bend));
    // In a tuck the lower panel spans the bend under tension instead
    // of following a circular arc. Keep both ends and hip width fixed.
    const span=1-2*bend*bend*(1-bend)*leg.flex;
    out.y*=span;
    out.z*=span;
    out.x+=x;
    if (rear<1) out.lerp(innerPoint,1-rear);
  }

  return (seat,pelvis,rise,back)=>{
    for (const leg of legs) {
      leg.flex=MathUtils.smoothstep(leg.axis.dot(rise),-.85,.55);
      leg.depth=0;
    }
    for (const sample of samples) {
      const {i,left,mask}=sample;
      const flex=MathUtils.lerp(legs[1].flex,legs[0].flex,left);
      mesh.applyBoneTransform(i,skinned.fromBufferAttribute(position,i));
      if (left) wrap(target,legs[0],sample,halfWidth);
      if (left<1) {
        wrap(other,legs[1],sample,-halfWidth);
        if (left) target.lerp(other,1-left);
        else target.copy(other);
      }
      target.applyQuaternion(pelvis).add(seat).sub(skinned).multiplyScalar(mask*flex);
      drape.setXYZ(i,target.x,target.y,target.z);
      if (!sample.rear) continue;
      const depth=target.add(skinned).sub(seat).dot(back);
      const leg=legs[left>.5 ? 0 : 1];
      leg.depth=Math.max(leg.depth,depth);
    }
    drape.addUpdateRange(samples[0].i*3,(samples.at(-1).i-samples[0].i+1)*3);
  };
}

// Sixteen continuous columns, not the almost unweighted *_skirtA/B/C
// controls. Each can swing from its waistband pivot without stretching.
export function dressMotion(mesh,bones,hipCenter) {
  const {particles,edges,samples,offset,first,last}=fabric(mesh);
  const panels=Array.from({length:16},(_,i)=>{
    const joints=Array.from({length:12},(_,j)=>bones.get(`裙子_${j}_${i}`));
    return {root:joints[0],axis:joints[1].position.clone().normalize(),
      sin:Math.sin(i*Math.PI/8),cos:Math.cos(i*Math.PI/8)};
  });
  const legs=['左','右'].map(s=>({hip:bones.get(s+'足D'),knee:bones.get(s+'ひざD'),
    start:point(),axis:point(),swing:new Quaternion()}));
  const side=point(), forward=point(), radial=point(), direction=point(), delta=point(), normal=point();
  const parent=new Quaternion(), yaw=new Quaternion(), turn=new Quaternion();
  const {position}=mesh.geometry.attributes;
  const pelvis=bones.get('下半身'), rotation=new Quaternion();
  const seat=point(), back=point(), across=point(), rise=point();
  const fitHips=hipSurface(mesh,hipCenter,legs);
  const hands=['左','右'].map(side=>({
    wrist:bones.get(side+'手首'),finger:bones.get(side+'中指先'),
    start:point(),axis:point(),inward:point(),length:0
  }));
  // Press the skirt in toward the hips rather than pushing a fold
  // through to the other side of a closing hand.
  function clearHands(p) {
    for (const {start,axis,length,inward} of hands) {
      delta.subVectors(p,start);
      delta.addScaledVector(axis,-Math.max(0,Math.min(length,delta.dot(axis))));
      const d2=delta.lengthSq();
      if (d2>.10**2) continue;
      const depth=delta.dot(inward);
      const compression=Math.max(0,.052-depth);
      p.addScaledVector(inward,compression*saturate((.10**2-d2)/(.10**2-.062**2)));
    }
  }

  // Support the rear as a continuous surface across both hips. Do not
  // let the nearer of two thigh capsules pull the hem through the gap.
  function support({p,rear}) {
    if (!rear) return;
    delta.subVectors(p,seat);
    const x=delta.dot(across), y=delta.dot(rise);
    const depth=MathUtils.lerp(legs[1].depth,legs[0].depth,MathUtils.smoothstep(x,-.07,.07));
    const contour=(depth+.018-.05*saturate((y-.02)/.115))*Math.sqrt(Math.max(0,1-(x/.18)**2));
    p.addScaledVector(back,rear*Math.max(0,contour-delta.dot(back)));
  }

  // Keep each panel on its original side of the leg. A nearest-point
  // push alone traps the front of the dress under a sharply raised knee.
  function wrap({p,x,z,rear}) {
    if (rear===1) return;
    radial.copy(side).multiplyScalar(x).addScaledVector(forward,z);
    for (let pass=0;pass<3;pass++) for (const {start,axis,swing} of legs) {
      delta.subVectors(p,start);
      const t=delta.dot(axis);
      if (t<-.03) continue;
      delta.addScaledVector(axis,-Math.max(0,Math.min(.376,t)));
      const radius=.114-.035*saturate((t-.12)/.26);
      // A splayed thigh can pass through a side panel before a single
      // vertex enters the capsule. Carry the material in its path over
      // the knee as it approaches horizontal, just like the front fold.
      const sweep=saturate(axis.dot(radial)*2)*saturate((axis.y+.35)/.35);
      const weight=Math.max(sweep,saturate((axis.y-.4)*3),saturate((radius+.04-delta.length())/.04),saturate(z*3))*saturate((t+.03)/.09);
      if (!weight) continue;
      const lift=Math.max(sweep,saturate(z*2+.5+Math.max(0,axis.y)*1.8));
      normal.copy(radial).applyQuaternion(turn.identity().slerp(swing,lift));
      p.addScaledVector(normal,(1-rear)*weight*Math.max(0,radius-normal.dot(delta)));
    }
  }

  return ()=>{
    for (const l of legs) {
      l.hip.getWorldPosition(l.start);
      l.knee.getWorldPosition(l.axis).sub(l.start).normalize();
    }
    pelvis.getWorldQuaternion(rotation);
    seat.lerpVectors(legs[0].start,legs[1].start,.5);
    for (const hand of hands) {
      hand.wrist.getWorldPosition(hand.start);
      hand.finger.getWorldPosition(hand.axis).sub(hand.start);
      hand.length=hand.axis.length();
      hand.axis.divideScalar(hand.length);
      hand.inward.subVectors(seat,hand.start);
      hand.inward.addScaledVector(hand.axis,-hand.inward.dot(hand.axis)).normalize();
    }
    back.set(0,0,-1).applyQuaternion(rotation);
    across.set(1,0,0).applyQuaternion(rotation);
    rise.copy(up).applyQuaternion(rotation);
    offset.clearUpdateRanges();
    fitHips(seat,rotation,rise,back);
    side.subVectors(legs[0].start,legs[1].start).setY(0).normalize();
    forward.crossVectors(side,up);
    yaw.setFromAxisAngle(up,Math.atan2(-side.z,side.x));
    // Carry the fabric through a horizontal reach with the thigh's
    // lateral component. This keeps the front fold over a raised knee
    // without twisting the panel when the thigh points almost sideways
    // and the sagittal projection no longer determines a useful pitch.
    for (const {axis,swing} of legs) {
      const lateral=axis.dot(side);
      direction.copy(side).multiplyScalar(lateral).addScaledVector(forward,Math.sqrt(Math.max(0,1-lateral*lateral)));
      swing.setFromUnitVectors(direction,axis).multiply(turn.setFromUnitVectors(down,direction));
    }
    panels[0].root.parent.getWorldQuaternion(parent).invert();
    for (const {root,axis,sin,cos} of panels) {
      radial.copy(side).multiplyScalar(sin).addScaledVector(forward,cos);
      let lift=0;
      for (const l of legs) {
        const pitch=Math.acos(Math.max(-1,Math.min(1,-l.axis.y)));
        lift=Math.max(lift,pitch*saturate(.65+1.1*l.axis.dot(radial)));
      }
      const angle=.34+Math.max(0,lift-.43)*(.45+.3*cos);
      direction.copy(radial).multiplyScalar(Math.sin(angle)).addScaledVector(up,-Math.cos(angle));
      root.quaternion.setFromUnitVectors(delta.copy(axis).applyQuaternion(yaw),direction).multiply(yaw).premultiply(parent);
      root.updateWorldMatrix(false,true);
    }
    // Resolve the actual weighted surface between the bones. Starting
    // from the current skin, rather than the last draw, also works on seek.
    for (const [i,{particle,skin}] of samples) {
      mesh.applyBoneTransform(i,skin.fromBufferAttribute(position,i));
      particle.anchor.copy(skin);
    }
    for (const particle of particles) {
      const {rest,anchor,rear}=particle;
      if (rear) {
        // Carry the seat with the pelvis. Below it the free hem hangs
        // toward gravity instead of swinging with a raised thigh.
        direction.subVectors(rest,hipCenter).applyQuaternion(rotation).add(seat);
        const drop=Math.max(0,hipCenter.y-rest.y);
        direction.addScaledVector(rise,drop).addScaledVector(down,drop);
        anchor.lerp(direction,rear);
      }
      particle.p.copy(anchor);
      wrap(particle);
      support(particle);
    }
    const pin=.08*saturate(1-1.8*Math.max(legs[0].axis.y,legs[1].axis.y));
    for (let pass=0;pass<10;pass++) {
      for (const {a,b,length} of edges) {
        delta.subVectors(a,b);
        const d=delta.length();
        if (d<=length) continue;
        delta.multiplyScalar(.48*(1-length/d));
        a.sub(delta); b.add(delta);
      }
      for (const particle of particles) {
        const {p,anchor,rear}=particle;
        p.lerp(anchor,pin*particle.pin+.12*rear);
        support(particle);
        clearHands(p);
        for (const {start,axis} of legs) {
          delta.subVectors(p,start);
          const t=delta.dot(axis);
          delta.addScaledVector(axis,-Math.max(0,Math.min(.376,t)));
          const r=.113-.038*saturate((t-.12)/.26), d=delta.length();
          if (d<r && d>0) p.addScaledVector(delta,r/d-1);
        }
      }
    }
    // At the coarser hem, both endpoints can clear while the edge cuts
    // through the thigh. Project the closest interior point, distributing
    // the correction between the two endpoints by their barycentric weights.
    for (let pass=0;pass<3;pass++) {
      let contact=false;
      for (const {a,b} of edges) {
        direction.subVectors(b,a);
        if (direction.lengthSq()<.06**2) continue;
        for (const {start,axis} of legs) {
          normal.copy(direction).addScaledVector(axis,-axis.dot(direction));
          delta.subVectors(a,start);
          const t=-delta.dot(normal)/normal.lengthSq();
          if (!(t>0 && t<1)) continue;
          delta.addScaledVector(direction,t);
          const u=delta.dot(axis);
          delta.addScaledVector(axis,-Math.max(0,Math.min(.376,u)));
          const r=.104-.036*saturate((u-.12)/.26), d=delta.length();
          if (d>=r || !d) continue;
          delta.multiplyScalar((r/d-1)/(t*t+(1-t)*(1-t)));
          a.addScaledVector(delta,1-t);
          b.addScaledVector(delta,t);
          contact=true;
        }
      }
      if (!contact) break;
    }
    for (const [i,{particle,skin}] of samples) {
      delta.subVectors(particle.p,skin);
      offset.setXYZ(i,delta.x,delta.y,delta.z);
    }
    offset.addUpdateRange(first*3,(last-first+1)*3);
    offset.needsUpdate=true;
  };
}
