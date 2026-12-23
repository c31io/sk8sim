import { Quaternion, Vector3 } from 'three/webgpu';
import { balancePose } from './balance.js';
import { armMotion } from './arms.js';
import { clothMotion } from './cloth.js';
import { dressMotion } from './dress.js';
import { loadSkin } from './pmx.js';

const up=new Vector3(0,1,0), across=new Vector3(1,0,0);
const sides=['左','右'];

// Look into the run-up, track the deck through the catch, then pick up
// the exit line. Travel, not the nose of a spinning deck, sets the heading.
function watch(model) {
  const {direction,settings:{hand},obstacle,snap,release,land,catchTime}=model;
  const origin=hand<0 ? Math.PI : 0;
  const result=new Quaternion(), pitch=new Quaternion();
  const smooth=x=>x<=0 ? 0 : x>=1 ? 1 : x*x*(3-2*x);
  const pickUp=Math.min(land,catchTime??obstacle?.time??land);
  return (time,body,f)=>{
    const focus=smooth((time-snap+150)/(release-snap+220));
    const exit=smooth((time-pickUp)/(land-pickUp+240));
    // Aim low on the obstacle to judge distance. Use the integrated COM
    // as an eye-height reference, independent of the last rendered pose.
    const eye=body.center.y+.35, lead=direction*body.center.x;
    const distance=obstacle ? direction*(obstacle.x-f.x) : 2.4;
    const approach=Math.atan2(eye-.25*(obstacle?.height??0),Math.max(.45,distance-lead));
    const deck=Math.atan2(eye-f.y,Math.max(.2,.30-lead));
    const line=Math.atan2(eye,2.4);
    const down=(approach+(deck-approach)*focus)*(1-exit)+line*exit;
    // Turn less across the shoulder as the board comes under the chin.
    const yaw=origin+direction*hand*(1.23-.43*focus*(1-exit));
    return result.setFromAxisAngle(up,yaw).multiply(pitch.setFromAxisAngle(across,down));
  };
}

export async function createSkater() {
  return animateSkater(await loadSkin());
}

export function animateSkater({mesh,bind,bones}) {
  const center=bones.get('センター'), origin=center.position.clone();
  const chest=bones.get('上半身'), hips=bones.get('下半身');
  const neck=bones.get('首'), head=bones.get('頭'), tail=bones.get('tail_jnt1');
  const hipCenter=bind.get('左足D').clone().lerp(bind.get('右足D'),.5);
  const delta=new Vector3();
  const inverse=new Quaternion(), turn=new Quaternion(), lower=new Quaternion();
  const legs=sides.map(side=>{
    const thigh=bones.get(side+'足'), shin=bones.get(side+'ひざ'), foot=bones.get(side+'足首');
    // The model's boot has a different ankle height and heel from the
    // simulated sneaker. Map their forefoot contacts, not their ankles.
    const ball=bind.get(side+'足先EX').clone().setY(0);
    const offset=bind.get(foot.name).clone().sub(ball);
    return {thigh,shin,foot,offset,ankle:new Vector3(),
      upper:shin.position.length(),lower:foot.position.length(),
      rest:new Quaternion().setFromUnitVectors(foot.position.clone().normalize().negate(),up),
      drives:[thigh,shin,foot].map(bone=>bones.get(bone.name+'D'))};
  });
  const arms=sides.map(side=>{
    const arm=bones.get(side+'腕'), elbow=bones.get(side+'ひじ');
    const humerus=bind.get(elbow.name).clone().sub(bind.get(arm.name)).normalize();
    const forearm=bind.get(side+'手首').clone().sub(bind.get(elbow.name)).normalize();
    return {arm,elbow,humerus,forearm};
  });
  const balance=balancePose(bind,legs);
  const dress=dressMotion(mesh,bones);
  let current,trajectory,fabric;
  function setup(model) {
    if (current===model) return;
    current=model;
    trajectory=balance(model,armMotion(model),watch(model));
    fabric=clothMotion(bones,model,poseBody);
  }

  // The center is the only translated bone. All other transforms use
  // the PMX bind offsets and the relative rotations of adjacent links.
  function poseBody(body,soles,time) {
    const pose=trajectory(body,soles,time);
    hips.quaternion.copy(pose.pelvis);
    chest.quaternion.copy(pose.chest);
    center.position.copy(origin).add(pose.root).sub(hipCenter);
    center.position.add(delta.subVectors(hipCenter,bind.get(hips.name)))
      .sub(delta.applyQuaternion(hips.quaternion));
    inverse.copy(chest.quaternion).invert();
    neck.quaternion.copy(inverse).multiply(pose.neck);
    head.quaternion.copy(neck.quaternion);
    delta.copy(across).applyQuaternion(pose.pelvis);
    const yaw=Math.atan2(-delta.z,delta.x);
    tail.quaternion.copy(inverse).multiply(turn.setFromAxisAngle(up,yaw))
      .multiply(turn.setFromAxisAngle(across,Math.max(.35,1-pose.root.y)));

    for (let i=0;i<2;i++) {
      const {arm,elbow,humerus,forearm}=arms[i];
      delta.copy(i ? pose.right : pose.left).applyQuaternion(inverse);
      arm.quaternion.setFromUnitVectors(humerus,delta);
      elbow.quaternion.setFromUnitVectors(forearm,humerus);
    }
    inverse.copy(pose.pelvis).invert();
    for (const link of pose.links) {
      const {thigh,shin,foot,rest,drives}=link.rig;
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
  function pose(body,soles,time) {
    poseBody(body,soles,time);
    fabric(time);
    dress();
    return head.getWorldPosition(delta).y+.25;
  }
  return {mesh,setup,pose};
}
