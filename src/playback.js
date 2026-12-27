import { poseReader, poseStride } from './pose.js';
import { boardSamples } from './dynamics.js';
import { jointSamples } from './actuation.js';

const goofyOrder=[1,0];

export function recordRun(simulate,trick,settings) {
  const model=simulate(trick,settings,true);
  // A stopped attempt and its requested motion share the same tables.
  function header({at,poseAt,gripDirection,requested,joints,frames,poses,...data}) { return data; }
  const {frames,poses,joints:{first,values}}=model;
  return {frames,poses,first,values,run:header(model),requested:model.requested && header(model.requested)};
}

// Inputs (including wind) are relative to the front foot and toe side.
// Equal left/right capacities make reflection an exact second solution.
// Share the recording; only the small playback buffers are stance-specific.
export function playback(data) {
  let goofy;
  const regular=readRun(data,false);
  Object.defineProperty(regular,'goofy',{get:()=>goofy??=readRun(data,true)});
  return regular;
}

function reflectFeet(feet) {
  return goofyOrder.map((i,j)=>({...feet[i],side:j?'right':'left',z:-feet[i].z}));
}
const across=([x,y,z])=>[x,y,-z];
function reflectMotor(motor) {
  // Initial position and velocity are polar; quaternion axes are axial.
  const mirrored=motor.slice();
  mirrored[2]*=-1;
  for (let i=4;i<mirrored.length;i+=7) {
    mirrored[i+2]*=-1;
    mirrored[i+3]*=-1;
    mirrored[i+4]*=-1;
  }
  return mirrored;
}
function reflectLeg(leg) {
  const path=leg.path.slice(), effort=leg.effort.slice();
  for (let i=0;i<path.length;i+=18) {
    // Joint centers and velocity are polar. Both hinge axes are axial.
    for (const k of [2,5,8,9,10,12,13,17]) path[i+k]*=-1;
  }
  for (let i=0;i<effort.length;i+=5) {
    effort[i]*=-1;
    effort[i+1]*=-1;
  }
  return {...leg,path,effort};
}
function reflectRun(m) {
  const {landing,settings,obstacle}=m;
  // A catch belongs to both lists. Keep a single identity for the timeline.
  const pushes=new Map();
  function reflectPush(p) {
    if (!pushes.has(p)) pushes.set(p,{...p,foot:1-p.foot,point:across(p.point),force:across(p.force),
      across:-(p.across??0),motion:p.motion?.map((v,i)=>i%2 ? -v : v),motor:p.motor && reflectMotor(p.motor),
      leg:p.leg && reflectLeg(p.leg),grip:p.grip && {...p.grip,z:-p.grip.z}});
    return pushes.get(p);
  }
  return {...m,lead:1-m.lead,roll:-m.roll,yaw:-m.yaw,centerZ:-m.centerZ,wind:across(m.wind),
    settings:{...settings,hand:-1,feet:reflectFeet(settings.feet)},
    obstacle:{...obstacle,z:-obstacle.z},feet:reflectFeet(m.feet),
    landing:landing && {...landing,hand:-landing.hand,feet:reflectFeet(landing.feet)},
    pulses:m.pulses.map(reflectPush),returns:m.returns.map(reflectPush)};
}

function readRun({run,requested,frames,poses,values,first},goofy) {
  const board=boardSamples(frames,goofy), samples=jointSamples(first,values);
  const joints=goofy ? {
    first:first && {...first,side:first.side==='left' ? 'right' : 'left'},
    read:(t,i,out)=>samples.read(t,1-i,out),
    energy:(t,i)=>samples.energy(t,1-i)
  } : samples;
  if (goofy) {
    run=reflectRun(run);
    if (requested) requested=reflectRun(requested);
  }
  const read=poseReader(goofy);
  const poseAt=(soles,frame,t,exchange)=>read(soles,poses,t*poseStride,exchange);
  const methods={...board,poseAt,joints};
  const result={...run,...methods};
  if (requested) {
    result.requested={...requested,...methods};
    result.at=(t,out)=>board.at(Math.min(run.finish,t),out);
  }
  return result;
}
