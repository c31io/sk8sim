import { Quaternion, Vector3 } from 'three/webgpu';
import { clothMotion } from './cloth.js';
import { dressMotion } from './dress.js';
import { loadSkin } from './pmx.js';

const up=new Vector3(0,1,0);
const sides=['左','右'];

export async function createSkater(safetyPants,key) {
  return animateSkater(await loadSkin(safetyPants,key));
}

// Use the bind knuckles to mirror the palm and each digit's hinge.
function handPose(bones,bind,side) {
  const wrist=bones.get(side+'手首');
  const forward=bind.get(side+'中指１').clone().sub(bind.get(wrist.name)).normalize();
  const radial=bind.get(side+'人指１').clone().sub(bind.get(side+'小指１'));
  const palm=forward.clone().cross(radial).normalize().multiplyScalar(side==='左' ? 1 : -1);
  const flex=forward.clone().cross(palm).normalize();
  const towardLittle=radial.cross(forward).normalize();
  const joints=[];
  function curl(name,toward,angle) {
    const bone=bones.get(side+name);
    const axis=bone.children[0].position.clone().cross(toward).normalize();
    joints.push({bone,axis,angle:angle*Math.PI/180});
  }
  // A relaxed hand closes progressively from index to little finger.
  for (const [i,name] of ['人指','中指','薬指','小指'].entries()) {
    curl(name+'１',palm,16+4*i);
    curl(name+'２',palm,24+5*i);
    curl(name+'３',palm,12+3*i);
  }
  curl('親指０',palm,16);
  curl('親指１',forward,14);
  curl('親指２',forward,11);
  const turn=new Quaternion();
  return (upper,fore)=>{
    // Open the fingers and let the wrist drop slightly on a balancing
    // reach. Each hand follows its own arm, including on reverse seeks.
    const reach=Math.min(1,1+.5*(upper.y+fore.y));
    wrist.quaternion.setFromAxisAngle(flex,.20*reach-.09)
      .multiply(turn.setFromAxisAngle(towardLittle,.09));
    const relaxed=1-.62*reach;
    for (const {bone,axis,angle} of joints) bone.quaternion.setFromAxisAngle(axis,angle*relaxed);
  };
}

function facialMotion(bones,bind,{span,serious,confidence}) {
  const scale=bind.get('browLf05Joint').distanceTo(bind.get('browRt05Joint'))/span;
  const joints=[];
  for (const name of new Set([...Object.keys(serious),...Object.keys(confidence)])) {
    const bone=bones.get(name);
    function endpoint(values) {
      const p=bone.position.clone(), q=new Quaternion();
      if (values) {
        p.addScaledVector(new Vector3().fromArray(values),scale);
        q.fromArray(values,3);
      }
      return {p,q};
    }
    joints.push({bone,a:endpoint(serious[name]),b:endpoint(confidence[name]),saved:new Vector3()});
  }
  return {
    capture() {
      for (const {bone,saved} of joints) saved.copy(bone.position);
    },
    apply(t,blend) {
      for (const {bone,a,b,saved} of joints) {
        bone.position.lerpVectors(a.p,b.p,t);
        if (blend<1) bone.position.lerp(saved,1-blend);
        bone.quaternion.slerpQuaternions(a.q,b.q,t);
      }
    }
  };
}

export function animateSkater({mesh,bind,bones,locks,expressions}) {
  const face=expressions && facialMotion(bones,bind,expressions);
  const center=bones.get('センター'), origin=center.position.clone();
  const chest=bones.get('上半身'), hips=bones.get('下半身');
  const neck=bones.get('首'), head=bones.get('頭');
  const hipCenter=bind.get('左足D').clone().lerp(bind.get('右足D'),.5);
  const delta=new Vector3();
  const inverse=new Quaternion(), lower=new Quaternion();
  const legs=sides.map(side=>{
    const thigh=bones.get(side+'足'), shin=bones.get(side+'ひざ'), foot=bones.get(side+'足首');
    return {thigh,shin,foot,
      rest:new Quaternion().setFromUnitVectors(foot.position.clone().normalize().negate(),up),
      drives:[thigh,shin,foot].map(bone=>bones.get(bone.name+'D'))};
  });
  const arms=sides.map(side=>{
    const arm=bones.get(side+'腕'), elbow=bones.get(side+'ひじ');
    const humerus=bind.get(elbow.name).clone().sub(bind.get(arm.name)).normalize();
    const forearm=bind.get(side+'手首').clone().sub(bind.get(elbow.name)).normalize();
    return {arm,elbow,humerus,forearm,hand:handPose(bones,bind,side),
      shoulder:bones.get(side+'肩'),cancel:bones.get(side+'肩C')};
  });
  const dress=dressMotion(mesh,bones,hipCenter);
  const fabrics=new WeakMap();
  let fabric,land,compression;
  function setup(model,through=model.finish) {
    land=model.land;
    compression=model.landing ? model.landing.rolling-land : 0;
    fabric=fabrics.get(model);
    if (!fabric) {
      fabric=clothMotion(bones,locks,model,poseBody);
      fabrics.set(model,fabric);
    }
    fabric.prepare(through);
  }
  // Blend local bone rotations, not world-space joint positions. Keep
  // every bind length intact and fit the dress to the intermediate legs.
  const start=center.position.clone();
  let rotations;
  function capture() {
    start.copy(center.position);
    face?.capture();
    rotations??=Array.from(bones.values(),bone=>[bone.quaternion,new Quaternion()]);
    for (const [live,saved] of rotations) saved.copy(live);
  }

  // Body articulation translates only the center. Facial controls run
  // separately so baking cloth never changes the displayed expression.
  function poseBody(body) {
    const pose=body.articulation;
    hips.quaternion.copy(pose.pelvis);
    chest.quaternion.copy(pose.chest);
    center.position.copy(origin).add(pose.root).sub(hipCenter);
    center.position.add(delta.subVectors(hipCenter,bind.get(hips.name)))
      .sub(delta.applyQuaternion(hips.quaternion));
    inverse.copy(chest.quaternion).invert();
    neck.quaternion.copy(inverse).multiply(pose.neck);
    head.quaternion.copy(neck.quaternion);

    for (let i=0;i<2;i++) {
      const {arm,elbow,humerus,forearm,hand,shoulder,cancel}=arms[i];
      const {upper,fore,clavicle}=pose.arms[i];
      shoulder.quaternion.copy(clavicle);
      cancel.quaternion.copy(clavicle).invert();
      delta.copy(upper).applyQuaternion(inverse);
      arm.quaternion.setFromUnitVectors(humerus,delta);
      delta.copy(fore).applyQuaternion(inverse).applyQuaternion(lower.copy(arm.quaternion).invert());
      elbow.quaternion.setFromUnitVectors(forearm,delta);
      hand(upper,fore);
    }
    inverse.copy(pose.pelvis).invert();
    for (const link of pose.links) {
      const {thigh,shin,foot,rest,drives}=legs[link.i];
      lower.copy(link.lower).multiply(rest);
      thigh.quaternion.copy(inverse).multiply(link.upper);
      shin.quaternion.copy(link.upper).invert().multiply(lower);
      foot.quaternion.copy(lower).invert().multiply(link.foot);
      // PMX rotation grants, from the control to the deforming chain.
      drives[0].quaternion.copy(thigh.quaternion);
      drives[1].quaternion.copy(shin.quaternion);
      drives[2].quaternion.copy(foot.quaternion);
    }
  }
  function pose(body,soles,time,blend=1) {
    poseBody(body);
    fabric.apply(time);
    if (face) {
      const t=compression>0 ? Math.max(0,Math.min(1,(time-land)/compression)) : 0;
      face.apply(t*t*(3-2*t),blend);
    }
    if (blend<1) {
      center.position.lerp(start,1-blend);
      for (const [live,saved] of rotations) live.slerp(saved,1-blend);
    }
    dress();
    return head.getWorldPosition(delta).y+.25;
  }
  return {mesh,setup,pose,capture,prepare:time=>fabric.prepare(time)};
}
