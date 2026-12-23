import { Matrix4, Quaternion, Vector3 } from 'three/webgpu';
import { armMotion } from './arms.js';
import { loadSkin } from './pmx.js';

const up=new Vector3(0,1,0), across=new Vector3(1,0,0);
const sides=['左','右'];
const sleeves=['L_sleeveD_01_jnt_1','R_sleeveD_01_jnt_1','ribbonC_01_jnt_1'];
const ribbons=['ribbonB_01_jnt_1','ribbonF_01_jnt_1'];
const drivers=['下半身','上半身','首','頭','tail_jnt1',...sleeves,...ribbons,...sides.flatMap(side=>
  ['肩','腕','ひじ','足D','ひざD','足首D'].map(name=>side+name))];

export async function createSkater() {
  const {mesh,bind,bones}=await loadSkin(drivers);
  const chest=bones.get('上半身'), hips=bones.get('下半身');
  const neck=bones.get('首'), head=bones.get('頭'), tail=bones.get('tail_jnt1');
  const hipCenter=bind.get('左足D').clone().lerp(bind.get('右足D'),.5);
  const matrix=new Matrix4(), axis=new Vector3(), forward=new Vector3(), vertical=new Vector3();
  const target=new Vector3(), anchor=new Vector3(), delta=new Vector3();
  const neutral=new Quaternion(), turn=new Quaternion();
  const legs=sides.map(side=>({thigh:bones.get(side+'足D'),shin:bones.get(side+'ひざD'),foot:bones.get(side+'足首D')}));
  const fabric=sleeves.map(name=>bones.get(name));
  const streamers=ribbons.map(name=>bones.get(name));
  const arms=sides.map(side=>{
    const shoulder=bones.get(side+'肩'), arm=bones.get(side+'腕'), elbow=bones.get(side+'ひじ');
    const humerus=elbow.position.clone().sub(arm.position);
    const forearm=bind.get(side+'手首').clone().sub(elbow.position);
    // Fit the skin to the 36 cm shoulder span and straight 68 cm arm
    // used in the inertia estimate, including the hand past the wrist.
    shoulder.scale.x=(.18-Math.abs(shoulder.position.x))/Math.abs(arm.position.x-shoulder.position.x);
    const reach=.68/(humerus.length()+forearm.length()+.16);
    arm.scale.setScalar(reach);
    elbow.scale.setScalar(reach);
    const length=humerus.length()*reach;
    return {shoulder,arm,elbow,length,humerus:humerus.normalize(),forearm:forearm.normalize()};
  });
  let current,upperBody;
  function setup(model) {
    if (current===model) return;
    current=model;
    upperBody=armMotion(model);
    // Fit the boot to the 75 mm ankle height and the configured sole length.
    // The model's original boots have a high heel, unlike the solver's shoe.
    const length=model.settings.shoe/(2.66*.42/4.88);
    for (const {foot} of legs) foot.scale.set(length,.075/bind.get(foot.name).y,length);
  }

  function orient(bone,x,y) {
    forward.crossVectors(x,y).normalize();
    vertical.crossVectors(forward,x);
    bone.quaternion.setFromRotationMatrix(matrix.makeBasis(x,vertical,forward));
  }
  function attach(bone,parent) {
    bone.position.subVectors(bind.get(bone.name),bind.get(parent.name))
      .multiply(parent.scale).applyQuaternion(parent.quaternion).add(parent.position);
  }
  function pointArm(bone,rest,aim) {
    delta.copy(rest).applyQuaternion(chest.quaternion);
    bone.quaternion.setFromUnitVectors(delta,aim).multiply(chest.quaternion);
  }
  function pose(body,soles,time) {
    const upper=upperBody(time,body);
    const [left,right]=body.legs;
    anchor.copy(left.hip).lerp(right.hip,.5);
    axis.subVectors(left.hip,right.hip).normalize();
    orient(hips,axis,up);
    hips.position.subVectors(bind.get(hips.name),hipCenter).applyQuaternion(hips.quaternion).add(anchor);
    // The two spine roots share a pivot; bending the back must not separate
    // the waist from the pelvis or rotate the legs with the shoulders.
    chest.position.copy(hips.position);
    orient(chest,upper.across,upper.up);
    attach(neck,chest);
    const hand=current.settings.hand;
    neutral.setFromAxisAngle(up,(hand<0 ? Math.PI : 0)+.55*current.direction*hand);
    neutral.multiply(turn.setFromAxisAngle(across,.14));
    neck.quaternion.copy(chest.quaternion).slerp(neutral,.5);
    attach(head,neck);
    head.quaternion.copy(chest.quaternion).slerp(neutral,.75);
    attach(tail,chest);
    // Trail the tail behind the crouched skater rather than through the floor.
    tail.quaternion.setFromAxisAngle(up,Math.atan2(-axis.z,axis.x));
    tail.quaternion.multiply(turn.setFromAxisAngle(across,Math.max(.35,1-tail.position.y)));

    for (let i=0;i<2;i++) {
      const {hip,knee,ankle}=body.legs[i];
      const {thigh,shin,foot}=legs[i];
      thigh.position.copy(hip); shin.position.copy(knee); foot.position.copy(ankle);
      // Use the actual bend plane, not a shortest rotation of a vertical
      // thigh. Both links must turn out together as the knee opens.
      target.subVectors(hip,knee).normalize();
      delta.subVectors(knee,ankle).normalize();
      axis.crossVectors(target,delta).normalize();
      orient(thigh,axis,target);
      orient(shin,axis,delta);
      foot.quaternion.copy(soles[i].quaternion);

      const {shoulder,arm,elbow,humerus,forearm,length}=arms[i];
      const aim=i ? upper.right : upper.left;
      attach(shoulder,chest);
      shoulder.quaternion.copy(chest.quaternion);
      attach(arm,shoulder);
      // The rest pose has a small bend. Align both segments to the same
      // world-space direction, rotating around the shoulder, not the wrist.
      pointArm(arm,humerus,aim);
      elbow.position.copy(arm.position).addScaledVector(aim,length);
      pointArm(elbow,forearm,aim);
    }
    // Long hanging panels pivot at the sleeve, not around the shoulder.
    // Use the available drop to trail the fabric behind a low elbow.
    for (let i=0;i<fabric.length;i++) {
      const panel=fabric[i];
      attach(panel,arms[i===0 ? 0 : 1].arm);
      const pitch=Math.max(.28,1.31-panel.position.y);
      panel.quaternion.setFromAxisAngle(up,hand<0 ? Math.PI : 0)
        .multiply(turn.setFromAxisAngle(across,pitch));
    }
    // The left cuff's ribbons project past the fingertips in the bind pose.
    // Let them trail back rather than spear the floor as the hand lowers.
    for (const ribbon of streamers) {
      attach(ribbon,arms[0].arm);
      ribbon.quaternion.setFromAxisAngle(up,Math.atan2(-upper.across.z,upper.across.x)+.8)
        .multiply(turn.setFromAxisAngle(across,.45));
    }
  }
  return {mesh,setup,pose};
}
