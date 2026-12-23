import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { MMDParser } from '@noname0310/mmd-parser';
import { Quaternion, SkinnedMesh, Vector3 } from 'three/webgpu';
import { bindSkeleton, skin } from '../src/pmx.js';
import { animateSkater } from '../src/skater.js';
import { tricks } from '../src/model.js';

export async function checkSkater(attempt) {
  const soles=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const data=await readFile('.skater/祀.pmx');
  const pmx=MMDParser.parsePmx(data.buffer.slice(data.byteOffset,data.byteOffset+data.byteLength),true);
  const rig=bindSkeleton(pmx,new SkinnedMesh(skin(pmx)));
  const actor=animateSkater(rig);
  // Independently measure the deforming joints, not control targets or
  // the centroid reported by the pose solver.
  const position=name=>rig.bones.get(name).getWorldPosition(new Vector3());
  const rotation=new Quaternion(), chest=new Quaternion();
  let worstCOM=0,worstBoot=0;
  const {position:vertex,drape}=rig.mesh.geometry.attributes;
  const fabric=pmx.vertices.flatMap((v,i)=>v.skinIndices.some((n,j)=>
    v.skinWeights[j]>0 && pmx.bones[n].name.startsWith('裙子_')) ? [i] : []);
  const cloth=new Map(fabric.map(id=>[id,new Vector3()]));
  const panels=pmx.faces.filter(f=>f.indices.every(i=>cloth.has(i))).map(f=>f.indices.map(i=>cloth.get(i)));
  assert.ok(panels.length>0,'native dress has weighted triangles');
  const p=new Vector3(),offset=new Vector3(),axis=new Vector3(),relative=new Vector3();
  let minimum=Infinity;
  function clearance(point,hip,length) {
    relative.subVectors(point,hip);
    const along=Math.max(0,Math.min(length,relative.dot(axis)));
    const radius=.087-.036*Math.min(1,Math.max(0,(along-.12)/.26));
    minimum=Math.min(minimum,relative.addScaledVector(axis,-along).length()-radius);
  }
  for (let k=0;k<tricks.length;k++) {
    const model=attempt(k,0);
    actor.setup(model);
    // Include both asymmetric tucks and the deepest part of absorption.
    const times=new Set([0,model.release,model.catchTime??model.obstacle.time,model.land,model.landing.rolling,model.finish]);
    for (let t=0;t<model.finish;t+=4) times.add(t);
    for (const t of times) {
      const body=model.moveFeet(soles,model.at(t),t);
      actor.pose(body,soles,t);
      rig.bones.get('頭').getWorldQuaternion(rotation);
      rig.bones.get('上半身').getWorldQuaternion(chest);
      const gaze=p.set(0,0,1).applyQuaternion(rotation);
      assert.ok(gaze.x*model.direction>0,`${tricks[k]}: face travel at ${t}`);
      const spine=axis.set(0,1,0).applyQuaternion(chest);
      if (t===0 || t===model.finish) {
        assert.ok(gaze.x*model.direction>.7,'look along the travel line');
        // Remove lean before comparing headings. A deeply folded torso
        // can turn its shoulder line nearly vertically rather than in Z.
        const straighten=new Quaternion().setFromUnitVectors(spine,new Vector3(0,1,0));
        const shoulders=position('左腕').sub(position('右腕')).normalize().applyQuaternion(straighten);
        const hips=position('左足D').sub(position('右足D')).setY(0).normalize();
        assert.ok(model.direction*(hips.z-shoulders.z)>.1 && chest.angleTo(rotation)<70*Math.PI/180,
          `${tricks[k]}: torso should share the turn with the neck at ${t} ms`);
      }
      for (const joint of ['頭','首']) {
        rig.bones.get(joint).getWorldQuaternion(rotation);
        assert.ok(spine.dot(p.set(0,1,0).applyQuaternion(rotation))>1-1e-8,
          `${tricks[k]}: keep the neck straight through the trick at ${t} ms`);
      }
      for (const [id,v] of cloth) {
        rig.mesh.applyBoneTransform(id,v.fromBufferAttribute(vertex,id));
        v.add(offset.fromBufferAttribute(drape,id));
      }
      const hips=position('左足D').lerp(position('右足D'),.5);
      const mass=hips.lerp(position('首'),.54).multiplyScalar(.497).addScaledVector(position('頭'),.081);
      for (const [i,side] of ['左','右'].entries()) {
        const hip=position(side+'足D'), knee=position(side+'ひざD'), ankle=position(side+'足首D');
        const toe=position(side+'足先EX');
        if (t===0 || t===model.landing.rolling) {
          assert.ok(axis.subVectors(hip,knee).angleTo(relative.subVectors(knee,ankle))<123*Math.PI/180,
            `${tricks[k]}: loaded squat too deep at ${t}`);
        }
        if (k===1 && i===model.lead && t>=model.catchTime && t<=model.catchTime+24) {
          rig.bones.get(side+'足首D').getWorldQuaternion(rotation);
          const normal=axis.set(0,1,0).applyQuaternion(rotation);
          assert.ok(normal.angleTo(relative.subVectors(knee,ankle))<15*Math.PI/180 &&
            (ankle.x-soles[i].position.x)*model.end>0,`guide boot over-pointed during bone at ${t}`);
        }
        const length=axis.subVectors(knee,hip).length();
        axis.divideScalar(length);
        for (const v of cloth.values()) clearance(v,hip,length);
        for (const [a,b,c] of panels) {
          clearance(p.addVectors(a,b).add(c).divideScalar(3),hip,length);
          clearance(p.lerpVectors(a,b,.5),hip,length);
          clearance(p.lerpVectors(b,c,.5),hip,length);
          clearance(p.lerpVectors(c,a,.5),hip,length);
        }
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
  assert.ok(minimum>=0,`dress penetrates the thigh by ${-minimum} m`);
  console.log(`Minimum sampled native dress clearance: ${(minimum*1000).toFixed(2)} mm.`);
  assert.ok(worstCOM<.0001,`native COM drift: ${worstCOM} m`);
  assert.ok(worstBoot<.001,`native forefoot drift: ${worstBoot} m`);
  console.log(`Native skeleton: maximum COM error ${(worstCOM*1000).toFixed(3)} mm, forefoot error ${(worstBoot*1000).toFixed(3)} mm.`);
}
