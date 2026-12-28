import { Quaternion, Vector3 } from 'three/webgpu';
import { outside, forefoot, toe, heel, rim } from './sole.js';
import { obstacleClearance } from './obstacle.js';
import { channels, jointSamples, jointStride } from './actuation.js';
import { poseReader, poseStride } from './pose.js';

// The board and rider share linear memory. Send contact events once per
// fit, not a JS object or a callback for every iteration at every knot.
export function bodySolver(wasm,view) {
  const input=view(wasm.bodyInputs(),86+2*wasm.capacity()*22);
  let n=0;
  for (const p of rim) { input[n++]=p.x; input[n++]=p.z; }
  for (const p of [outside,forefoot,toe,heel]) { input[n++]=p.x; input[n++]=p.z; input[n++]=p.a; }
  wasm.outline(rim.length);

  function foot(p) {
    input[n++]=p.x; input[n++]=p.z; input[n++]=p.angle; input[n++]=p.bank??0;
    input[n++]=p.plant??-1; input[n++]=+!!p.pop;
  }
  function landing(p) {
    input[n++]=+!!p;
    if (!p) return;
    input[n++]=p.hand??1; input[n++]=p.rolling??0; input[n++]=p.rise??0; input[n++]=p.plant??-1;
    for (const f of p.feet) foot(f);
  }
  function strokes(list) {
    input[n++]=list.length;
    for (const p of list) {
      input[n++]=p.start; input[n++]=p.width; input[n++]=p.slide??0; input[n++]=p.rise??0;
      input[n++]=p.across??0; input[n++]=p.rollIn??0;
      input.set(p.point,n); input.set(p.force,n+3); n+=6;
      input[n++]=p.foot; input[n++]=+!!p.strike; input[n++]=+!!p.scoop;
      input[n++]=+!!p.grip;
      if (p.grip) foot(p.grip);
    }
  }
  function seedSoles(feet,frame,t) {
    wasm.seedSoles(t);
    for (let i=0;i<2;i++) {
      feet[i].position.fromArray(input,7*i);
      feet[i].quaternion.fromArray(input,7*i+3);
    }
  }
  const read=poseReader(false,true);
  let sample;
  function poseAt(feet,f,t,exchange=false) {
    const ptr=wasm.inspectBody(t,exchange,f.riderX,f.riderY,f.riderZ);
    sample??=view(ptr,poseStride+26);
    return read(feet,sample,0,exchange);
  }
  // Inspect the balance target separately from the projected limbs.
  poseAt.armPlan=t=>{
    wasm.armPlan(t);
    return {right:new Vector3().fromArray(input),left:new Vector3().fromArray(input,3),
      across:new Vector3().fromArray(input,6),up:new Vector3().fromArray(input,9),
      leftFore:new Vector3().fromArray(input,12),rightFore:new Vector3().fromArray(input,15)};
  };
  function fit(m,refine) {
    const s=m.settings;
    const header=[m.trick,m.end,m.lead,m.direction,m.finish,m.land,m.snap,m.strike,m.release,m.overlap,m.popWidth,
      m.catchTime??-1,m.level??-1,m.height,m.riderMass,+refine,+m.airborne,
      s.hand,s.shoe,s.spinScale,s.kneeSpeed,s.ankleSpeed,s.kneeTorque,s.ankleTorque];
    input.set(header); n=header.length;
    // The loaded preference belongs to both reference and playback.
    // Follow-through goals affect only the final articulated run.
    input[n++]=+!!s.conditions?.activation;
    input[n++]=+!!s.conditions?.reach;
    input[n++]=+(!!m.tail?.loaded && m.pulses.some(p=>p.motor));
    input[n++]=+!!s.conditions?.legPop;
    const loaded=s.conditions?.loaded;
    input[n++]=+(loaded?.mode==='preferred' && s.spinScale!==0);
    input[n++]=loaded?.target??0;
    const stroke=refine && m.trick===2 && m.strike>0 && s.spinScale && s.guideScale &&
      m.pulses.find(p=>p.strike && !p.foot);
    if (stroke) {
      const off=m.strike+stroke.start+stroke.width;
      const join=m.returns.find(p=>!p.foot && p.grip)?.grip.plant ?? m.land;
      m.flickTime=Math.round(off+.2*(join-off));
    }
    input[n++]=m.flickTime??-1;
    if (stroke) for (const goal of [s.conditions.depth,s.conditions.lead]) {
      input[n++]=goal.mode==='auto' ? 0 : goal.mode==='preferred' ? 1 : 2;
      input[n++]=goal.target;
    }
    for (const f of m.feet) foot(f);
    landing(m.landing); landing(m.drag);
    strokes(m.pulses); strokes(m.returns);
    wasm.planBody();
    // Only the approach gaze uses estimated clearance. Final clearance
    // is measured from the fitted shoes, which can pivot off the rail.
    m.poseAt=seedSoles;
    wasm.fitBody(obstacleClearance(m).time);
    m.poseAt=poseAt;
    if (refine && m.trick===2) popAngles(m);
  }
  // Keep the reference moments in WASM. No joint readouts or recording
  // are consumed for the short launch fit.
  function captureDrive() {
    wasm.jointLoads(0);
  }
  const shoes=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const tip=new Vector3();
  function kneeLead(m,frame,time) {
    const {knee}=poseAt(shoes,frame,time).legs[0];
    tip.set(toe.x,0,toe.z).multiplyScalar(m.settings.shoe).applyQuaternion(shoes[0].quaternion).add(shoes[0].position);
    return knee.x-tip.x;
  }
  function recruitment(t,side) {
    if (!wasm.kneeRecruitment(t,side)) return null;
    return {time:t,extension:input[0],flexion:input[1],extendDrive:input[2],flexDrive:input[3],error:input[4]};
  }
  // Compare the resultant to the projected leg, not to the motor seed.
  // Weight by load so the last trace of pressure cannot dominate.
  function popAngles(m) {
    const f={},force=new Vector3(),pad=new Vector3(),line=new Vector3();
    let load=0,hip=0,shin=0,vertical=0;
    for (let t=m.snap;t<m.snap+m.popWidth && t<=m.finish;t++) {
      m.at(t,f);
      if (!f.right) continue;
      const leg=poseAt(shoes,f,t).legs[1];
      force.set(f.rightForceX,-f.right,f.rightForceZ);
      pad.set(f.rightPointX,f.y+f.rightPointY,f.rightPointZ);
      const w=force.length();
      hip+=w*force.angleTo(line.subVectors(pad,leg.hip));
      shin+=w*force.angleTo(line.subVectors(leg.ankle,leg.knee));
      vertical+=w*force.angleTo(line.set(0,-1,0));
      load+=w;
    }
    if (load) {
      const scale=180/(Math.PI*load);
      m.popAngles={hip:hip*scale,shin:shin*scale,vertical:vertical*scale};
    }
  }
  function measureFlick(m,first) {
    if (m.trick!==2) return;
    const pulse=m.pulses.find(p=>p.onset!==undefined), peak=pulse?.peak;
    if (peak<=m.finish) m.loadedLead=kneeLead(m,m.at(peak),peak);
    const time=m.flickTime;
    if (time===undefined || time>m.finish) return;
    const frame=m.at(time);
    const lead=kneeLead(m,frame,time);
    m.flick={depth:frame.riderY-tip.y,lead};
    if (m.settings.conditions.activation && peak!=null) {
      m.recruitment=[peak,Math.ceil(pulse.onset+pulse.width),time].map(t=>recruitment(t,0));
    }
    // Check the final projected pose, not an optimizer knot. As with a
    // joint stop, no later catch counts if a fixed goal was infeasible.
    if (first && first.time<=time) return;
    for (const key of ['depth','lead']) {
      const {mode,target}=m.settings.conditions[key];
      const actual=m.flick[key];
      if (mode==='fixed' && Math.abs(actual-target)>.001) {
        m.conditionMiss={time,key,target,actual};
        break;
      }
    }
  }
  function measure(m,refine,record=false) {
    const values=view(wasm.jointLoads(record),2*jointStride*(m.finish+1)).slice();
    if (refine && m.landing) {
      const f={};
      for (let t=m.land+1;t<=m.finish;t++) {
        m.at(t,f);
        for (const p of m.landing.feet) if (f[p.side]>p.peak) { p.peak=f[p.side]; p.time=t; }
      }
    }
    let first=null;
    for (let i=0;i<values.length && !first;i+=jointStride) for (let j=0;j<channels.length;j++) {
      const key=channels[j], demand=values[i+j], limit=m.settings[key];
      if (demand>limit) {
        const sample=i/jointStride;
        first={time:Math.floor(sample/2),side:m.feet[sample%2].side,key,demand,limit};
        break;
      }
    }
    m.joints=jointSamples(first,values);
    if (refine && m.settings.conditions.activation) {
      m.driveRecruitment=[recruitment(m.snap,0),recruitment(m.snap,1)];
    }
    measureFlick(m,first);
    if (record) m.poses=view(wasm.poses(),(m.finish+1)*poseStride).slice();
  }
  function collocate(contacts,dest) {
    n=0;
    for (const p of contacts) { input[n++]=p.foot; input[n++]=p.start; input[n++]=p.width; }
    wasm.supportKnots(dest.byteOffset,contacts.length);
  }
  function canPlant(time,s,g,i,hand,bank=g.bank??0) {
    return wasm.canPlant(time,s.hand,s.shoe,g.x,g.z,g.angle,i,hand,bank);
  }
  return {fit,captureDrive,measure,collocate,canPlant};
}
