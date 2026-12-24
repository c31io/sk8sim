import { Quaternion, Vector3 } from 'three/webgpu';
import { bodyFrame, momentumSolver } from './legs.js';
import { boardSamples } from './dynamics.js';
import { jointSamples } from './actuation.js';
import { upperPositions } from './centroid.js';

// The solver reuses these vectors and quaternions. Bind their layout once,
// then record the very samples used for inverse dynamics, not a second fit.
const regularOrder=[0,1], goofyOrder=[1,0];
function positions(body,order) {
  const points=[body.center,...body.points.slice(0,3)];
  for (const i of order) {
    const {hip,knee,ankle,heel,toe}=body.legs[i];
    points.push(hip,knee,ankle,heel,toe);
    const j=3+i*3;
    points.push(body.points[j],body.points[j+1],body.points[j+2]);
  }
  return points;
}
function layout(body,feet,order=regularOrder) {
  const a=body.articulation;
  const channels=[...positions(body,order),body.upper,a.root,a.chest,a.pelvis,a.neck];
  for (const i of order) {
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
function reflectRun(m) {
  const {landing,settings,obstacle}=m;
  // A catch belongs to both lists. Keep a single identity for the timeline.
  const pushes=new Map();
  function reflectPush(p) {
    if (!pushes.has(p)) pushes.set(p,{...p,foot:1-p.foot,point:across(p.point),force:across(p.force),
      across:-(p.across??0),grip:p.grip && {...p.grip,z:-p.grip.z}});
    return pushes.get(p);
  }
  return {...m,lead:1-m.lead,roll:-m.roll,yaw:-m.yaw,centerZ:-m.centerZ,wind:across(m.wind),
    settings:{...settings,hand:-1,feet:reflectFeet(settings.feet)},
    obstacle:{...obstacle,z:-obstacle.z},feet:reflectFeet(m.feet),
    landing:landing && {...landing,hand:-landing.hand,feet:reflectFeet(landing.feet)},
    pulses:m.pulses.map(reflectPush),returns:m.returns.map(reflectPush)};
}

function readRun({run,requested,frames,poses,values,first,armFraction},goofy) {
  const order=goofy ? goofyOrder : regularOrder;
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
  const body=bodyFrame(), prev=bodyFrame(), next=bodyFrame();
  body.armFraction=armFraction;
  const before=positions(prev,order), after=positions(next,order), momentum=momentumSolver(run.riderMass);
  const feet=[0,1].map(()=>({position:new Vector3()}));
  body.articulation={root:body.pelvis,chest:new Quaternion(),pelvis:new Quaternion(),neck:new Quaternion(),
    arms:feet.map(()=>({upper:new Vector3(),fore:new Vector3(),clavicle:new Quaternion()})),
    links:feet.map((_,i)=>({i,upper:new Quaternion(),lower:new Quaternion(),foot:new Quaternion()}))};
  const {channels,stride}=layout(body,feet,order);
  const [left,right]=body.articulation.arms;
  function poseAt(soles,frame,t,exchange) {
    let offset=t*stride;
    for (const v of channels) {
      v.fromArray(poses,offset);
      offset+=v.isQuaternion ? 4 : 3;
      if (goofy) {
        // World Z is lateral, while the skeleton's bind pose and soles
        // have lateral X. Clavicles are relative to the chest (X on both sides).
        if (!v.isQuaternion) v.z=-v.z;
        else if (v===left.clavicle || v===right.clavicle) v.set(v.x,-v.y,-v.z,v.w);
        else v.set(-v.z,v.w,-v.x,v.y);
      }
    }
    for (const i of order) {
      const leg=body.legs[i];
      leg.flex=poses[offset++];
      leg.bend=poses[offset++];
      leg.bank=poses[offset++]*(goofy ? -1 : 1);
      soles[i].position.copy(feet[i].position);
      soles[i].quaternion.copy(body.articulation.links[i].foot);
    }
    if (exchange) {
      const a=Math.max(0,t-1), b=Math.min((requested ?? run).finish,t+1);
      for (let j=0;j<before.length;j++) {
        before[j].fromArray(poses,a*stride+3*j);
        after[j].fromArray(poses,b*stride+3*j);
        if (goofy) {
          before[j].z=-before[j].z;
          after[j].z=-after[j].z;
        }
      }
      momentum(body,prev,next,(b-a)/1000,frame);
    }
    return body;
  }
  const methods={...board,poseAt,joints};
  const result={...run,...methods};
  if (requested) {
    result.requested={...requested,...methods};
    result.at=(t,out)=>board.at(Math.min(run.finish,t),out);
  }
  return result;
}
