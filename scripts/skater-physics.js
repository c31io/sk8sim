import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { MMDParser } from '@noname0310/mmd-parser';
import { Quaternion, SkinnedMesh, Vector3 } from 'three/webgpu';
import { bindSkeleton } from '../src/pmx.js';
import { animateSkater } from '../src/skater.js';
import { tricks } from '../src/model.js';

export async function checkSkater(attempt) {
  const soles=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const data=await readFile('.skater/祀.pmx');
  const pmx=MMDParser.parsePmx(data.buffer.slice(data.byteOffset,data.byteOffset+data.byteLength),true);
  const rig=bindSkeleton(pmx,new SkinnedMesh());
  const actor=animateSkater(rig);
  // Independently measure the deforming joints, not control targets or
  // the centroid reported by the pose solver.
  const position=name=>rig.bones.get(name).getWorldPosition(new Vector3());
  const rotation=new Quaternion();
  let worstCOM=0,worstBoot=0;
  for (let k=0;k<tricks.length;k++) {
    const model=attempt(k,0);
    actor.setup(model);
    for (let t=0;t<=model.finish;t+=4) {
      const body=model.moveFeet(soles,model.at(t),t);
      actor.pose(body,soles,t);
      const hips=position('左足D').lerp(position('右足D'),.5);
      const mass=hips.lerp(position('首'),.54).multiplyScalar(.497).addScaledVector(position('頭'),.081);
      for (const [i,side] of ['左','右'].entries()) {
        const hip=position(side+'足D'), knee=position(side+'ひざD'), ankle=position(side+'足首D');
        const toe=position(side+'足先EX');
        mass.addScaledVector(hip.lerp(knee,.5),.10).addScaledVector(knee.lerp(ankle,.5),.0465)
          .addScaledVector(ankle.lerp(toe,.5),.0145)
          .addScaledVector(position(side+'腕').lerp(position(side+'手首'),.5),.05);
        rig.bones.get(side+'足首D').getWorldQuaternion(rotation);
        const ball=toe.add(new Vector3(0,-rig.bind.get(side+'足先EX').y,0).applyQuaternion(rotation));
        worstBoot=Math.max(worstBoot,ball.distanceTo(soles[i].position));
      }
      worstCOM=Math.max(worstCOM,mass.distanceTo(body.center));
    }
  }
  assert.ok(worstCOM<.0001,`native COM drift: ${worstCOM} m`);
  assert.ok(worstBoot<.001,`native forefoot drift: ${worstBoot} m`);
  console.log(`Native skeleton: maximum COM error ${(worstCOM*1000).toFixed(3)} mm, forefoot error ${(worstBoot*1000).toFixed(3)} mm.`);
}
