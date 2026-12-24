import { Quaternion, Vector3 } from 'three/webgpu';
import { bodyFrame, momentumSolver } from './legs.js';
import { boardSamples } from './dynamics.js';
import { jointSamples } from './actuation.js';
import { upperPositions } from './centroid.js';

// The solver reuses these vectors and quaternions. Bind their layout once,
// then record the very samples used for inverse dynamics, not a second fit.
function positions(body) {
  return [body.center,...body.legs.flatMap(l=>[l.hip,l.knee,l.ankle,l.heel,l.toe]),...body.points];
}
function layout(body,feet) {
  const a=body.articulation;
  const channels=[...positions(body),body.upper,a.root,a.chest,a.pelvis,a.neck];
  for (let i=0;i<2;i++) {
    const arm=a.arms[i], leg=a.links[i];
    channels.push(arm.upper,arm.fore,arm.clavicle,leg.upper,leg.lower,leg.foot,feet[i].position);
  }
  const stride=6+channels.reduce((n,v)=>n+(v.isQuaternion ? 4 : 3),0);
  return {channels,stride};
}

export function recordRun(simulate,trick,settings) {
  let channels,stride,poses,armFraction;
  const model=simulate(trick,settings,(body,feet,t,finish)=>{
    if (!t) {
      const {humerus,forearm}=body.articulation;
      armFraction=humerus/(humerus+forearm);
      ({channels,stride}=layout(body,feet));
      poses=new Float64Array((finish+1)*stride);
    }
    upperPositions(body.articulation,body.center,body.points);
    let offset=t*stride;
    for (const v of channels) {
      v.toArray(poses,offset);
      offset+=v.isQuaternion ? 4 : 3;
    }
    for (const leg of body.legs) {
      poses[offset++]=leg.flex;
      poses[offset++]=leg.bend;
      poses[offset++]=leg.bank;
    }
  });
  // A stopped attempt and its requested motion share the same tables.
  function header({at,poseAt,gripDirection,requested,joints,frames,...data}) { return data; }
  const {frames,joints:{first,values}}=model;
  return {frames,poses,first,values,armFraction,run:header(model),requested:model.requested && header(model.requested)};
}

export function playback({run,requested,frames,poses,values,first,armFraction}) {
  const board=boardSamples(frames), joints=jointSamples(first,values);
  const body=bodyFrame(), prev=bodyFrame(), next=bodyFrame();
  body.armFraction=armFraction;
  const before=positions(prev), after=positions(next), momentum=momentumSolver(run.riderMass);
  const feet=[0,1].map(()=>({position:new Vector3()}));
  body.articulation={root:body.pelvis,chest:new Quaternion(),pelvis:new Quaternion(),neck:new Quaternion(),
    arms:feet.map(()=>({upper:new Vector3(),fore:new Vector3(),clavicle:new Quaternion()})),
    links:feet.map((_,i)=>({i,upper:new Quaternion(),lower:new Quaternion(),foot:new Quaternion()}))};
  const {channels,stride}=layout(body,feet);
  function poseAt(soles,frame,t,exchange) {
    let offset=t*stride;
    for (const v of channels) {
      v.fromArray(poses,offset);
      offset+=v.isQuaternion ? 4 : 3;
    }
    for (let i=0;i<2;i++) {
      const leg=body.legs[i];
      leg.flex=poses[offset++];
      leg.bend=poses[offset++];
      leg.bank=poses[offset++];
      soles[i].position.copy(feet[i].position);
      soles[i].quaternion.copy(body.articulation.links[i].foot);
    }
    if (exchange) {
      const a=Math.max(0,t-1), b=Math.min((requested ?? run).finish,t+1);
      for (let j=0;j<before.length;j++) {
        before[j].fromArray(poses,a*stride+3*j);
        after[j].fromArray(poses,b*stride+3*j);
      }
      momentum(body,prev,next,(b-a)/1000,frame);
    }
    return body;
  }
  const methods={...board,poseAt,joints};
  if (requested) {
    run.requested=Object.assign(requested,methods);
    run.at=(t,out)=>board.at(Math.min(run.finish,t),out);
  }
  return {...methods,...run};
}
