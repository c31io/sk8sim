import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { MMDParser } from '@noname0310/mmd-parser';
import { Line3, Quaternion, Ray, SkinnedMesh, Vector3 } from 'three/webgpu';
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
  const rotation=new Quaternion(), chest=new Quaternion(), relativeTurn=new Quaternion();
  const tailBase=new Quaternion(), tailMid=new Quaternion(), bend=new Quaternion();
  const tip=rig.bones.get('tail_jnt17');
  let worstCOM=0,worstBoot=0;
  const {position:vertex,drape}=rig.mesh.geometry.attributes;
  const fabric=pmx.vertices.flatMap((v,i)=>v.skinIndices.some((n,j)=>
    v.skinWeights[j]>0 && pmx.bones[n].name.startsWith('裙子_')) ? [i] : []);
  const cloth=new Map(fabric.map(id=>[id,new Vector3()]));
  const panels=pmx.faces.filter(f=>f.indices.every(i=>cloth.has(i))).map(f=>f.indices.map(i=>cloth.get(i)));
  assert.ok(panels.length>0,'native dress has weighted triangles');
  const p=new Vector3(),offset=new Vector3(),axis=new Vector3(),relative=new Vector3();
  let minimum=Infinity;
  const arm=new Ray(), closest=new Vector3(), onLeg=new Vector3(), segment=new Line3();
  let armGap=Infinity;
  function checkArm(a,b,hip,knee,ankle) {
    arm.origin.copy(a);
    arm.direction.subVectors(b,a).normalize();
    function gap(start,end,radius) {
      let distance=arm.distanceSqToSegment(start,end,closest,onLeg);
      if (closest.distanceToSquared(a)>a.distanceToSquared(b)) {
        segment.set(start,end).closestPointToPoint(b,true,onLeg);
        distance=onLeg.distanceToSquared(b);
      }
      if (start===hip) radius+=.034*Math.min(1,onLeg.distanceTo(knee)/.22);
      armGap=Math.min(armGap,Math.sqrt(distance)-radius);
    }
    // 52–86 mm thigh plus 44 mm arm; check the fingertips as well.
    gap(hip,knee,.096);
    gap(knee,ankle,.100);
  }
  function clearance(point,hip,length) {
    relative.subVectors(point,hip);
    const along=Math.max(0,Math.min(length,relative.dot(axis)));
    const radius=.087-.036*Math.min(1,Math.max(0,(along-.12)/.26));
    minimum=Math.min(minimum,relative.addScaledVector(axis,-along).length()-radius);
  }
  for (let k=0;k<tricks.length;k++) {
    const model=attempt(k,0);
    actor.setup(model);
    const initialBend=new Quaternion(), startTip=new Vector3();
    let flex=0;
    const locks=['L_hairE_jnt17','R_hairE_jnt17','L_hairC_03_jnt','R_hairC_03_jnt','M_hairA_02_jnt'].map(name=>({
      bone:rig.bones.get(name),initial:new Quaternion(),motion:0,previous:new Vector3()
    }));
    // Include both asymmetric tucks and the deepest part of absorption.
    const times=new Set([0,model.release,model.obstacle.time,model.land,model.landing.rolling,model.finish]);
    if (model.catchTime!==null) times.add(model.catchTime);
    for (let t=0;t<model.finish;t+=4) times.add(t);
    const previousArms=[new Vector3(),new Vector3()];
    let lastTime=0;
    for (const t of [...times].sort((a,b)=>a-b)) {
      const frame=model.at(t), body=model.moveFeet(soles,frame,t);
      actor.pose(body,soles,t);
      rig.bones.get('tail_jnt1').getWorldQuaternion(tailBase);
      rig.bones.get('tail_jnt13').getWorldQuaternion(tailMid);
      bend.copy(tailBase).invert().multiply(tailMid);
      if (t===0) {
        initialBend.copy(bend);
        tip.getWorldPosition(startTip);
      }
      if (t>=model.release && t<=model.land) flex=Math.max(flex,initialBend.angleTo(bend));
      assert.ok(tip.getWorldPosition(p).y>.27,`${tricks[k]}: tail ornament too close to ground at ${t} ms`);
      rig.bones.get('頭').getWorldQuaternion(rotation);
      const scalp=rig.bones.get('頭').getWorldPosition(offset);
      relativeTurn.copy(rotation).invert();
      for (const lock of locks) {
        lock.bone.getWorldQuaternion(bend).premultiply(relativeTurn);
        if (t===0) lock.initial.copy(bend);
        lock.motion=Math.max(lock.motion,bend.angleTo(lock.initial));
        assert.ok(lock.bone.getWorldPosition(p).y>0,`${tricks[k]}: hair below ground at ${t} ms`);
        p.sub(scalp);
        if (t) assert.ok(p.distanceTo(lock.previous)<.013*(t-lastTime),
          `${tricks[k]}: ${lock.bone.name} snapped at ${t} ms`);
        lock.previous.copy(p);
      }
      rig.bones.get('上半身').getWorldQuaternion(chest);
      const gaze=p.set(0,0,1).applyQuaternion(rotation);
      const eyes=axis.set(1,0,0).applyQuaternion(rotation);
      if (t<=model.snap || t>=model.land+300) {
        assert.ok(gaze.x*model.direction>.7 && Math.abs(gaze.y)<.35,`${tricks[k]}: face travel on approach and roll-away at ${t}`);
      }
      if (t===model.obstacle.time || t===model.catchTime || t===model.land) {
        const board=relative.set(0,frame.y,0).sub(scalp);
        assert.ok(gaze.y<-.7 && gaze.angleTo(board)<30*Math.PI/180,
          `${tricks[k]}: keep the deck in sight at ${t} ms`);
      }
      if (t===0 || t===model.finish) {
        assert.ok(gaze.x*model.direction>.97 && Math.abs(eyes.y)<.16,
          `${tricks[k]}: keep eyes level toward the obstacle and exit at ${t} ms`);
        const shoulders=position('左腕').sub(position('右腕')).normalize();
        const hips=position('左足D').sub(position('右足D')).setY(0).normalize();
        assert.ok(model.direction*(hips.z-shoulders.z)>.1,
          `${tricks[k]}: torso should share the turn with the neck at ${t} ms`);
      }
      rig.bones.get('首').getWorldQuaternion(relativeTurn);
      assert.ok(chest.angleTo(relativeTurn)<41*Math.PI/180 && relativeTurn.angleTo(rotation)<41*Math.PI/180,
        `${tricks[k]}: excessive neck or head correction at ${t} ms`);
      for (const [id,v] of cloth) {
        rig.mesh.applyBoneTransform(id,v.fromBufferAttribute(vertex,id));
        v.add(offset.fromBufferAttribute(drape,id));
      }
      const hips=position('左足D').lerp(position('右足D'),.5);
      const mass=hips.lerp(position('首'),.54).multiplyScalar(.497).addScaledVector(position('頭'),.081);
      for (const [i,side] of ['左','右'].entries()) {
        const hip=position(side+'足D'), knee=position(side+'ひざD'), ankle=position(side+'足首D');
        const toe=position(side+'足先EX');
        const direction=axis.subVectors(position(side+'手首'),position(side+'腕')).normalize();
        if (t) assert.ok(previousArms[i].angleTo(direction)<.025*(t-lastTime),
          `${tricks[k]}: sudden arm swing at ${t} ms`);
        previousArms[i].copy(direction);
        for (const hand of ['左','右']) {
          const wrist=position(hand+'手首');
          checkArm(position(hand+'腕'),wrist,hip,knee,ankle);
          checkArm(wrist,position(hand+'中指先'),hip,knee,ankle);
        }
        if (t===0 || t===model.landing.rolling) {
          assert.ok(axis.subVectors(hip,knee).angleTo(relative.subVectors(knee,ankle))<123*Math.PI/180,
            `${tricks[k]}: loaded squat too deep at ${t}`);
        }
        if (k===1 && i!==model.lead && t>=model.catchTime && t<model.catchTime+model.returns[0].width) {
          rig.bones.get(side+'足首D').getWorldQuaternion(rotation);
          const normal=axis.set(0,1,0).applyQuaternion(rotation);
          assert.ok(normal.x*model.end>0 && (ankle.x-soles[i].position.x)*model.end>0,
            `back boot should bank toward the popping end at ${t} ms`);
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
      lastTime=t;
    }
    assert.ok(flex>.12,`${tricks[k]}: tail must flex independently of the torso`);
    actor.pose(model.moveFeet(soles,model.at(0),0),soles,0);
    assert.ok(tip.getWorldPosition(p).distanceTo(startTip)<1e-6,'reverse seek restores the tail');
    rig.bones.get('頭').getWorldQuaternion(rotation).invert();
    for (const {bone,initial,motion} of locks) {
      assert.ok(motion>.005,`${tricks[k]}: ${bone.name} stuck to the head`);
      assert.ok(bone.getWorldQuaternion(bend).premultiply(rotation).angleTo(initial)<1e-6,
        'reverse seek restores the hair');
    }
    assert.ok(locks[0].motion>locks[4].motion && locks[1].motion>locks[4].motion,
      `${tricks[k]}: long hair should swing more freely than the fringe`);
  }
  assert.ok(armGap>=0,`arm or hand penetrates a leg by ${-armGap} m`);
  console.log(`Minimum sampled arm/leg clearance: ${(1000*armGap).toFixed(2)} mm.`);
  assert.ok(minimum>=0,`dress penetrates the thigh by ${-minimum} m`);
  console.log(`Minimum sampled native dress clearance: ${(minimum*1000).toFixed(2)} mm.`);
  assert.ok(worstCOM<.0001,`native COM drift: ${worstCOM} m`);
  assert.ok(worstBoot<.001,`native forefoot drift: ${worstBoot} m`);
  console.log(`Native skeleton: maximum COM error ${(worstCOM*1000).toFixed(3)} mm, forefoot error ${(worstBoot*1000).toFixed(3)} mm.`);
}
