import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { MMDParser } from '@noname0310/mmd-parser';
import { Line3, Quaternion, Ray, SkinnedMesh, Triangle, Vector3 } from 'three/webgpu';
import { bindSkeleton, skin } from '../src/pmx.js';
import { animateSkater } from '../src/skater.js';
import { tricks } from '../src/model.js';
import { hipGeometry } from './hip-geometry.js';
import { dressGeometry } from './dress-geometry.js';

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
  const initialDrape=new Float32Array(3*fabric.length);
  const hem=fabric.filter(i=>vertex.getZ(i)<-.14 && Math.abs(vertex.getX(i))<.06 && vertex.getY(i)<.85);
  assert.ok(hem.length,'rear hem samples');
  const back=new Vector3();
  // Track both sides of the fitted panel just above the hip pivots.
  // At peak compression the original linear blend rolled these behind
  // the thigh and almost as far forward as the joint itself.
  const pivot=rig.bind.get('左足D');
  const rearPanel=pmx.vertices.flatMap((_,i)=>{
    const x=Math.abs(vertex.getX(i)), y=vertex.getY(i)-pivot.y;
    return x>.04 && x<.09 && y>0 && y<.02 && vertex.getZ(i)<pivot.z-.082
      && rig.mesh.geometry.attributes.shorts.getX(i) ? [i] : [];
  });
  assert.ok(rearPanel.some(i=>vertex.getX(i)>0) && rearPanel.some(i=>vertex.getX(i)<0));
  const checkGeometry=hipGeometry(rig,pmx);
  const panels=pmx.faces.filter(f=>f.indices.every(i=>cloth.has(i))).map(f=>f.indices.map(i=>cloth.get(i)));
  const checkLayers=dressGeometry(panels,vertex,cloth);
  const sleeves=new Map();
  for (const [i,v] of pmx.vertices.entries()) {
    if (v.skinIndices.some((n,j)=>v.skinWeights[j]>0 && pmx.bones[n].name.includes('sleeveD'))) sleeves.set(i,new Vector3());
  }
  const cuffs=pmx.faces.filter(f=>f.indices.every(i=>sleeves.has(i))).map(f=>f.indices.map(i=>sleeves.get(i)));
  assert.ok(cuffs.length,'weighted sleeve panels');
  const sleeveLinks=['L','R'].map(side=>{
    const joint=i=>rig.bones.get(`${side}_sleeveD_01_jnt_${i}`);
    return {pin:joint(1),middle:joint(16),end:joint(30),start:new Vector3()};
  });
  function checkSleeveFlow(model,label) {
    const flow=axis.fromArray(model.wind).sub(p.fromArray(model.velocity)).normalize();
    for (const {pin,middle,end,start} of sleeveLinks) {
      const origin=pin.getWorldPosition(offset);
      const fold=middle.getWorldPosition(p).sub(origin);
      const trail=relative.subVectors(end.getWorldPosition(start),origin);
      assert.ok(fold.dot(flow)>.1 && trail.dot(flow)>.4 && trail.y<-.2,
        `${label}: ${end.name} should trail downwind from its attachment`);
      assert.ok(trail.setY(0).normalize().dot(flow)>.85,
        `${label}: ${end.name} points across the relative wind`);
    }
  }
  const surface=new Triangle(), palm=new Vector3(), contact=new Vector3();
  let handGap=Infinity;
  function checkHand({c:wrist,d:tip},faces) {
    for (const [a,b,c] of faces) {
      // Reject remote triangles before testing the width of the palm.
      if (a.distanceToSquared(wrist)>.3**2) continue;
      surface.set(a,b,c);
      for (let i=0;i<=4;i++) {
        palm.lerpVectors(wrist,tip,i/4);
        surface.closestPointToPoint(palm,contact);
        const radius=i===4 ? .018 : .033;
        handGap=Math.min(handGap,palm.distanceTo(contact)-radius);
      }
    }
  }
  assert.ok(panels.length>0,'native dress has weighted triangles');
  const p=new Vector3(),offset=new Vector3(),axis=new Vector3(),relative=new Vector3();
  let minimum=Infinity;
  const arm=new Ray(), closest=new Vector3(), onLeg=new Vector3(), segment=new Line3();
  let armGap=Infinity;
  const skull=new Vector3();
  let headGap=Infinity;
  function checkHead(a,b) {
    segment.set(a,b).closestPointToPoint(skull,true,closest);
    headGap=Math.min(headGap,closest.distanceTo(skull)-.140);
  }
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
  // Decompose the native femur from its axes, independent of the
  // planning Jacobian. Opposite sides share one anatomical envelope.
  const moving=['下半身','上半身','左肩','右肩','左足D','右足D'].map((name,i)=>({
    bone:rig.bones.get(name),previous:new Quaternion(),side:i<4 ? 0 : i===4 ? 1 : -1
  }));
  const yAxis=new Vector3(), zAxis=new Vector3();
  const deg=180/Math.PI;
  let fastestHip=0, fastestPelvis=0, highestLoad=0;
  function checkPose(label,dt) {
    for (const joint of moving) {
      const {bone,previous,side}=joint, q=bone.quaternion;
      if (dt) {
        const speed=previous.angleTo(q)*1000/dt;
        // Detect branch switches, not just a valid pair of endpoints.
        assert.ok(speed<(side ? 50 : 35),`${label}: ${bone.name} jumped at ${speed} rad/s`);
        if (side) fastestHip=Math.max(fastestHip,speed);
        if (bone===moving[0].bone) fastestPelvis=Math.max(fastestPelvis,speed);
      }
      previous.copy(q);
      if (!side) continue;
      yAxis.set(0,1,0).applyQuaternion(q);
      zAxis.set(0,0,1).applyQuaternion(q);
      const flex=Math.atan2(-yAxis.z,yAxis.y)*deg;
      const splay=-side*Math.asin(yAxis.x)*deg;
      const twist=side*Math.atan2(zAxis.x,1-2*(q.y*q.y+q.z*q.z))*deg;
      const load=Math.hypot(Math.max(0,-10-flex,flex-110)/25,
        Math.max(0,-15-splay,splay-35)/20,Math.max(0,-32-twist,twist-40)/25);
      assert.ok(load<=1.3,`${label}: ${bone.name} outside coupled hip range: ${flex}, ${splay}, ${twist}`);
      highestLoad=Math.max(highestLoad,load);
    }
  }
  for (const [k,label] of tricks.entries()) {
    const model=attempt(k);
    actor.setup(model);
    const initialBend=new Quaternion(), startTip=new Vector3();
    let flex=0;
    const locks=['L_hairE_jnt17','R_hairE_jnt17','L_hairC_03_jnt','R_hairC_03_jnt','M_hairA_02_jnt'].map(name=>({
      bone:rig.bones.get(name),initial:new Quaternion(),motion:0,previous:new Vector3()
    }));
    // Include both asymmetric tucks and the deepest part of absorption.
    const {rolling,rise}=model.landing;
    const times=new Set([0,model.release,model.obstacle.time,model.land,rolling,rolling+rise/2,rolling+rise,model.finish]);
    if (model.catchTime!==null) times.add(model.catchTime);
    if (k===2) times.add(410);
    // The final contact projection can introduce a spike *between*
    // trajectory knots. Check the displayed bones through the whole pull.
    const rates=[];
    const startPull=Math.floor(model.catchTime)-20;
    const endPull=model.drag ? model.catchTime+model.returns[0].width : 0;
    if (model.drag) {
      for (let t=startPull;t<=endPull;t++) times.add(t);
      for (const name of ['下半身','左足D','右足D','L_sleeveD_01_jnt_30','R_sleeveD_01_jnt_30']) {
        rates.push({bone:rig.bones.get(name),previous:new Quaternion(),limit:name.includes('sleeve') ? 45 : 24});
      }
    }
    // Sample each 8 ms knot and midpoint, including recovery.
    for (let t=0;t<model.finish;t+=4) times.add(t);
    const armLinks=['左','右'].map(side=>({
      shoulder:rig.bones.get(side+'腕'), elbow:rig.bones.get(side+'ひじ'),
      wrist:rig.bones.get(side+'手首'), tip:rig.bones.get(side+'中指先'),
      a:new Vector3(), b:new Vector3(), c:new Vector3(), d:new Vector3(),
      reach:new Vector3(), upper:new Vector3(), min:Infinity, max:0
    }));
    const reachCurl=[0,0];
    // A sequence of fast reversals can pass every local speed limit.
    // Measure deviation from constant angular velocity over two 16 ms
    // frames on the displayed links, including the free end of the tail.
    const tracks=['下半身','上半身','頭','tail_jnt13','左足D','右足D','左ひざD','右ひざD'].map(name=>({
      bone:rig.bones.get(name), history:Array.from({length:4},()=>new Quaternion()), sum:0
    }));
    let samples=0;
    let lastTime=0;
    for (const t of [...times].sort((a,b)=>a-b)) {
      const frame=model.at(t), body=model.poseAt(soles,frame,t);
      actor.pose(body,soles,t);
      const sample=`${label} at ${t} ms`;
      checkPose(sample,t-lastTime);
      if (t%8===0) {
        const slot=t/8%4;
        for (const track of tracks) {
          const {bone,history}=track;
          bone.getWorldQuaternion(rotation);
          if (t>=32) {
            const midpoint=history[slot].slerp(rotation,.5);
            const error=midpoint.angleTo(history[(slot+2)%4])*deg;
            track.sum+=error*error;
            if (model.drag && t-32>=model.release && t<=model.land)
              assert.ok(error<5,`${sample}: ${bone.name} reversed by ${error.toFixed(1)}° in flight`);
          }
          history[slot].copy(rotation);
        }
        if (t>=32) samples++;
      }
      rig.bones.get('tail_jnt1').getWorldQuaternion(tailBase);
      rig.bones.get('下半身').getWorldQuaternion(rotation);
      assert.ok(tailBase.angleTo(rotation)<1e-6,`${sample}: tail socket separated from the waist`);
      if (t===8) for (const {end,start} of sleeveLinks) {
        assert.ok(end.getWorldPosition(p).distanceTo(start)<.01,`${sample}: ${end.name} not settled on approach`);
      }
      if (t===0) {
        checkSleeveFlow(model,sample);
        // A tail can be perfectly attached to a pelvis that the fit
        // turned away from the stance. Check its whole ground projection.
        const [left,right]=body.legs;
        const lateral=axis.subVectors(left.hip,right.hip).setY(0).normalize();
        const behind=back.set(lateral.z,0,-lateral.x);
        const socket=position('tail_jnt1');
        for (const end of ['tail_jnt7','tail_jnt13','tail_jnt17']) {
          const trail=relative.subVectors(position(end),socket);
          assert.ok(trail.dot(behind)>.3 && Math.abs(trail.dot(lateral))<.09,
            `${sample}: ${end} swung across the stance at setup`);
        }
      }
      const airborne=t>=model.release && t<=model.land;
      const layers=t%24===0 || airborne && t%8===0 || t===rolling || t===model.catchTime ||
        t===model.obstacle.time || t===model.finish || t===model.land;
      rig.mesh.updateMatrixWorld(true);
      if (layers || airborne) checkGeometry(sample);
      for (const [id,v] of cloth) {
        rig.mesh.applyBoneTransform(id,v.fromBufferAttribute(vertex,id));
        v.add(offset.fromBufferAttribute(drape,id));
      }
      if (layers) checkLayers(sample);
      for (const arm of armLinks) {
        arm.shoulder.getWorldPosition(arm.a);
        arm.elbow.getWorldPosition(arm.b);
        arm.wrist.getWorldPosition(arm.c);
        arm.tip.getWorldPosition(arm.d);
      }
      const knees=position('左ひざD').distanceTo(position('右ひざD'));
      assert.ok(knees>.11,`${sample}: knees overlap (${knees} m between centres)`);
      if (k===2 && t>=model.strike+75 && t<=model.catchTime)
        assert.ok(knees<.57,`${sample}: knees stay split instead of folding into the flick`);
      // Measure on the deforming skeleton, not the unconstrained arm plan.
      axis.set(1,0,0).applyQuaternion(rig.bones.get('上半身').getWorldQuaternion(chest));
      for (const [i,{a,b}] of armLinks.entries()) {
        const clearance=relative.subVectors(b,a).dot(axis)*(i ? -1 : 1);
        assert.ok(clearance>-.015,`${sample}: elbow crossed the ribcage by ${-clearance} m`);
      }
      if (t===0 || t===rolling || t===model.finish) {
        const rear=model.direction===model.settings.hand ? 1 : 0;
        axis.subVectors(armLinks[rear].a,armLinks[1-rear].a).normalize();
        if (t===0 && k<4) {
          const {a,c}=armLinks[rear];
          assert.ok(relative.subVectors(c,a).dot(axis)>.10,`${sample}: rear wrist crossed into the stance`);
        }
        for (const {a,b,c} of armLinks) {
          if (t===rolling) assert.ok(b.y>a.y-.13 && Math.abs(relative.subVectors(c,a).dot(axis))>.10,
            `${sample}: arm dropped into the landing fold`);
          if (t===model.finish) assert.ok(c.y<a.y-.34,`${sample}: arm did not relax at the side`);
        }
      }
      for (const side of ['左','右']) {
        const hip=position(side+'足D'), knee=position(side+'ひざD'), ankle=position(side+'足首D');
        for (const {a,b,c,d} of armLinks) {
          checkArm(a,b,hip,knee,ankle);
          checkArm(b,c,hip,knee,ankle);
          checkArm(c,d,hip,knee,ankle);
        }
      }
      assert.ok(armGap>=0,`${sample}: arm or hand penetrates a leg by ${-armGap} m`);
      if (rates.length && t>=startPull && t<=endPull) {
        for (const {bone,previous,limit} of rates) {
          bone.getWorldQuaternion(rotation);
          if (lastTime>=startPull) {
            const speed=1000*previous.angleTo(rotation)/(t-lastTime);
            assert.ok(speed<limit,`Ollie: ${bone.name} snapped at ${t} ms (${speed.toFixed(1)} rad/s)`);
          }
          previous.copy(rotation);
        }
      }
      rig.bones.get('tail_jnt13').getWorldQuaternion(tailMid);
      bend.copy(tailBase).invert().multiply(tailMid);
      if (t===0) {
        initialBend.copy(bend);
        tip.getWorldPosition(startTip);
        for (const [i,id] of fabric.entries()) initialDrape.set(drape.array.subarray(3*id,3*id+3),3*i);
      }
      if (t>=model.release && t<=model.land) flex=Math.max(flex,initialBend.angleTo(bend));
      assert.ok(tip.getWorldPosition(p).y>.27,`${tricks[k]}: tail ornament too close to ground at ${t} ms`);
      rig.bones.get('頭').getWorldQuaternion(rotation);
      const scalp=rig.bones.get('頭').getWorldPosition(offset);
      // Use the displayed head rotation and the actual bent wrist and
      // fingertip, independently of the solver's extended forearm proxy.
      skull.set(0,.028,0).applyQuaternion(rotation).add(scalp);
      for (const {a,b,c,d} of armLinks) {
        checkHead(a,b);
        checkHead(b,c);
        checkHead(c,d);
      }
      assert.ok(headGap>=0,`${sample}: arm or hand penetrates the head by ${-headGap} m`);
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
      if (t<=model.snap || t>=rolling+rise) {
        assert.ok(gaze.x*model.direction>.7 && Math.abs(gaze.y)<.35,`${tricks[k]}: face travel on approach and roll-away at ${t}`);
      }
      if (t===model.obstacle.time || t===model.catchTime || t===model.land) {
        const board=relative.set(0,frame.y,0).sub(scalp);
        assert.ok(gaze.y<-.7 && gaze.angleTo(board)<30*Math.PI/180,
          `${tricks[k]}: keep the deck in sight at ${t} ms`);
      }
      if (t===rolling) assert.ok(gaze.y<-.7,`${tricks[k]}: keep looking down through compression`);
      if (t===rolling+rise/2) assert.ok(gaze.y<-.25 && gaze.y>-.87,`${tricks[k]}: raise head with torso`);
      if (t===0 || t===model.finish) {
        assert.ok(Math.abs(eyes.y)<.16,`${tricks[k]}: keep eyes level at ${t} ms`);
        if (t===0) assert.ok(gaze.x*model.direction>.97,`${tricks[k]}: look toward the obstacle`);
        else {
          const facing=new Vector3(0,0,1).applyQuaternion(chest).setY(0).normalize();
          assert.ok(gaze.z*facing.z>0 && gaze.x*model.direction<.96 && gaze.angleTo(facing)>.2,
            `${tricks[k]}: relax the neck partway toward the shoulders on exit`);
        }
        const shoulders=position('左腕').sub(position('右腕')).normalize();
        const hips=position('左足D').sub(position('右足D')).setY(0).normalize();
        assert.ok(model.direction*(hips.z-shoulders.z)>.1,
          `${tricks[k]}: torso should share the turn with the neck at ${t} ms`);
      }
      rig.bones.get('首').getWorldQuaternion(relativeTurn);
      assert.ok(chest.angleTo(relativeTurn)<41*Math.PI/180 && relativeTurn.angleTo(rotation)<41*Math.PI/180,
        `${tricks[k]}: excessive neck or head correction at ${t} ms`);
      let cuffHeight=Infinity;
      for (const [id,v] of sleeves) {
        rig.mesh.applyBoneTransform(id,v.fromBufferAttribute(vertex,id));
        cuffHeight=Math.min(cuffHeight,v.y);
      }
      assert.ok(cuffHeight>=0,`${sample}: sleeve below ground by ${-cuffHeight} m`);
      const hips=position('左足D').lerp(position('右足D'),.5);
      rig.bones.get('下半身').getWorldQuaternion(rotation);
      back.set(0,0,-1).applyQuaternion(rotation);
      if (t===rolling || t===0 || t===model.finish) {
        for (const i of rearPanel) {
          rig.mesh.applyBoneTransform(i,p.fromBufferAttribute(vertex,i));
          p.add(offset.fromBufferAttribute(drape,i));
          const depth=p.sub(hips).dot(back);
          assert.ok(depth>.04 && depth<.107,`${tricks[k]}: fitted hip panel at ${depth} m behind the pivot at ${t} ms`);
        }
      }
      for (const id of hem) assert.ok(relative.subVectors(cloth.get(id),hips).dot(back)>.08,
        `${tricks[k]}: rear hem moved between the legs at ${t} ms`);
      for (const arm of armLinks) {
        checkHand(arm,panels);
        checkHand(arm,cuffs);
        const flex=axis.subVectors(arm.b,arm.a).angleTo(relative.subVectors(arm.c,arm.b));
        arm.min=Math.min(arm.min,flex);
        arm.max=Math.max(arm.max,flex);
      }
      const mass=hips.lerp(position('首'),.54).multiplyScalar(.497).addScaledVector(position('頭'),.081);
      for (const [i,side] of ['左','右'].entries()) {
        const hip=position(side+'足D'), knee=position(side+'ひざD'), ankle=position(side+'足首D');
        const toe=position(side+'足先EX');
        const leg=body.legs[i];
        assert.ok(leg.hip.distanceTo(hip)<.0001 && leg.knee.distanceTo(knee)<.0001 && leg.ankle.distanceTo(ankle)<.0001,
          `${sample}: displayed ${side} chain differs from the load-bearing skeleton`);
        const {a,b,c,reach,upper:previous}=armLinks[i];
        if (t===model.obstacle.time || t===model.finish) {
          const finger=position(side+'中指１').sub(c).normalize();
          const palm=finger.clone().cross(position(side+'人指１').sub(position(side+'小指１')))
            .normalize().multiplyScalar(i ? -1 : 1);
          const curl=name=>position(side+name+'３').sub(position(side+name+'１')).normalize().dot(palm);
          const middle=curl('中指');
          assert.ok(middle>0 && middle<.85,`${tricks[k]}: ${side} fingers must curl toward the palm`);
          if (t===model.obstacle.time) reachCurl[i]=middle;
          else assert.ok(middle>reachCurl[i] && curl('小指')>curl('人指'),
            `${tricks[k]}: ${side} hand should relax after the balancing reach`);
        }
        axis.subVectors(b,a);
        relative.subVectors(c,a);
        if (t) assert.ok(Math.max(previous.angleTo(axis),reach.angleTo(relative))<.025*(t-lastTime),
          `${tricks[k]}: sudden arm swing at ${t} ms`);
        previous.copy(axis);
        reach.copy(relative);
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
        const upper=a.distanceTo(b), fore=b.distanceTo(c);
        mass.addScaledVector(hip.lerp(knee,.5),.10).addScaledVector(knee.lerp(ankle,.5),.0465)
          .addScaledVector(ankle.lerp(toe,.5),.0145)
          .addScaledVector(p.lerpVectors(a,b,.5),.05*upper/(upper+fore))
          .addScaledVector(p.lerpVectors(b,c,.5),.05*fore/(upper+fore));
        rig.bones.get(side+'足首D').getWorldQuaternion(rotation);
        const ball=toe.add(new Vector3(0,-rig.bind.get(side+'足先EX').y,0).applyQuaternion(rotation));
        worstBoot=Math.max(worstBoot,ball.distanceTo(soles[i].position));
      }
      worstCOM=Math.max(worstCOM,mass.distanceTo(body.center));
      lastTime=t;
    }
    for (const arm of armLinks) assert.ok(arm.min>.1 && arm.max-arm.min>.3 && arm.max<1.5,
      `${tricks[k]}: elbows must soften during balance and extend on recovery`);
    for (const {bone,sum} of tracks) {
      const rms=Math.sqrt(sum/samples);
      const limit=bone.name==='頭' || bone.name.startsWith('tail') ? 1 : bone.name.endsWith('足D') ? 2 : 1.5;
      assert.ok(rms<limit,`${label}: ${bone.name} angular jitter ${rms.toFixed(2)}° RMS`);
    }
    assert.ok(flex>.12,`${tricks[k]}: tail must flex independently of the torso`);
    actor.pose(model.poseAt(soles,model.at(0),0),soles,0);
    assert.ok(tip.getWorldPosition(p).distanceTo(startTip)<1e-6,'reverse seek restores the tail');
    for (const {end,start} of sleeveLinks) {
      assert.ok(end.getWorldPosition(p).distanceTo(start)<1e-6,`${label}: reverse seek moved ${end.name}`);
    }
    for (const [i,id] of fabric.entries()) for (let j=0;j<3;j++) {
      assert.equal(drape.array[3*id+j],initialDrape[3*i+j],`${label}: reverse seek changed dress vertex ${id}`);
    }
    rig.bones.get('頭').getWorldQuaternion(rotation).invert();
    for (const {bone,initial,motion} of locks) {
      assert.ok(motion>.005,`${tricks[k]}: ${bone.name} stuck to the head`);
      assert.ok(bone.getWorldQuaternion(bend).premultiply(rotation).angleTo(initial)<1e-6,
        'reverse seek restores the hair');
    }
    assert.ok(locks[0].motion>locks[4].motion && locks[1].motion>locks[4].motion,
      `${tricks[k]}: long hair should swing more freely than the fringe`);
    if (k===0) {
      // Cancel the forward airflow. Both cuffs must now stream sideways,
      // despite the opposing reaches and the unchanged direction of travel.
      const cross=attempt(k,{...model.settings,wind:model.velocity[0],crosswind:4});
      actor.setup(cross);
      actor.pose(cross.poseAt(soles,cross.at(0),0),soles,0);
      checkSleeveFlow(cross,'crosswind');
    }
  }
  console.log(`Native hip matrix: ${tricks.length} cases, peak coupled load ${highestLoad.toFixed(2)}, pelvis ${fastestPelvis.toFixed(1)} rad/s, hip ${fastestHip.toFixed(1)} rad/s.`);
  assert.ok(handGap>=0,`hand penetrates fabric by ${-handGap} m`);
  console.log(`Minimum sampled hand/fabric clearance: ${(1000*handGap).toFixed(2)} mm.`);
  console.log(`Minimum sampled arm/leg clearance: ${(1000*armGap).toFixed(2)} mm.`);
  console.log(`Minimum sampled arm/head clearance: ${(1000*headGap).toFixed(2)} mm.`);
  assert.ok(minimum>=0,`dress penetrates the thigh by ${-minimum} m`);
  console.log(`Minimum sampled native dress clearance: ${(minimum*1000).toFixed(2)} mm.`);
  assert.ok(worstCOM<.0001,`native COM drift: ${worstCOM} m`);
  assert.ok(worstBoot<.001,`native forefoot drift: ${worstBoot} m`);
  console.log(`Native skeleton: maximum COM error ${(worstCOM*1000).toFixed(3)} mm, forefoot error ${(worstBoot*1000).toFixed(3)} mm.`);
}
