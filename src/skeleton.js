import { Vector3 } from 'three/webgpu';
import { balancePose } from './balance.js';
import { armMotion } from './arms.js';

// Joint centers in metres from the standing, 155 cm bind pose. The
// physics must work without fetching the optional mesh or its textures.
const bind=new Map([
  ['下半身',new Vector3(0,.99741641,.02733454)],
  ['首',new Vector3(0,1.33101372,-.01090667)],
  ['頭',new Vector3(0,1.42102688,-.00325725)]
]);
for (const [name,x,y,z] of [
  ['足',.07326887,.91434131,.00208602],['ひざ',.07326857,.53658462,.00208626],
  ['足首',.07330981,.15003759,-.01069557],['足先EX',.07724285,.05976444,.06199717],
  ['肩',.01394896,1.31928216,.00180065],['腕',.10121375,1.28061725,-.00193986],
  ['ひじ',.26179863,1.1671296,-.02098411],['手首',.45416055,1.03195359,-.02262564],
  ['中指先',.57400248,.96207584,-.02148616]
]) {
  bind.set('左'+name,new Vector3(x,y,z));
  bind.set('右'+name,new Vector3(-x,y,z));
}

export function skeleton(model) {
  const legs=['左','右'].map(s=>{
    const hip=bind.get(s+'足'), knee=bind.get(s+'ひざ'), ankle=bind.get(s+'足首');
    const ball=bind.get(s+'足先EX').clone().setY(0);
    return {upper:hip.distanceTo(knee),lower:knee.distanceTo(ankle),ankle:new Vector3(),
      offset:ankle.clone().sub(ball),toe:bind.get(s+'足先EX').clone().sub(ankle)};
  });
  const sample=balancePose(bind,legs)(model,armMotion(model));
  return (body,soles,time)=>{
    const pose=sample(body,soles,time);
    body.articulation=pose;
    body.pelvis.copy(pose.root);
    for (const l of pose.links) {
      const leg=body.legs[l.i];
      leg.hip.copy(pose.root).add(l.offset);
      leg.knee.copy(leg.hip).add(l.thigh);
      leg.ankle.copy(leg.knee).add(l.shin);
      leg.flex=l.flex.value; leg.bank=-l.tilt.value; leg.bend=l.bend.value;
      leg.heel.copy(leg.ankle);
      leg.toe.copy(l.rig.toe).applyQuaternion(l.foot).add(leg.ankle);
      soles[l.i].position.copy(l.ball);
      soles[l.i].quaternion.copy(l.foot);
    }
  };
}
