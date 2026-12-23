import { Quaternion, Vector3 } from 'three/webgpu';
import { balanceMass, bodyFrame, legSolver, momentumSolver } from './legs.js';
import { gripPlan } from './grips.js';
import { planFlight } from './flight.js';

const soles=()=>[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));

// One sampler for physics, inverse dynamics, the skeleton and the markers.
// Only planning may use a reach estimate for an unsupported leg.
export function bodyMotion(model) {
  const {grips,anchors,supports}=gripPlan(model);
  const {posture,constrain}=legSolver(model,supports);
  const body=bodyFrame();
  const grounded=model.end && model.strike<0 && !model.airborne;
  const contacts=grips.map(({prior,...contact})=>contact);
  function supported(out,feet,frame,time,plan) {
    let pointToe=0;
    for (let i=0;i<2;i++) {
      const g=plan[i];
      anchors[i].set(0,0,0);
      const pose=grounded || time<=g.free ? g.launch : g.seat && time>=g.meet ? g.seat : g.prior;
      pointToe=pose(feet[i],frame,time) ?? pointToe;
    }
    posture(out,feet,anchors,frame,time,pointToe);
  }
  const flight=!grounded && planFlight(model,contacts,
    (out,feet,frame,t)=>supported(out,feet,frame,t,grips),constrain,body,soles());
  function sample(out,feet,frame,time) {
    if (!flight || !flight(out,feet,frame,time)) supported(out,feet,frame,time,contacts);
    balanceMass(out,feet,model.settings.shoe);
  }
  // Difference simulation time, not playback frames, for deterministic
  // momentum on pause, backward seeks and changes of playback speed.
  let prev,next,scratch,momentum;
  const other={};
  return (feet,frame,time,exchange=false)=>{
    sample(body,feet,frame,time);
    if (exchange) {
      if (!momentum) {
        prev=bodyFrame(); next=bodyFrame(); scratch=soles();
        momentum=momentumSolver(model.riderMass);
      }
      const start=Math.max(0,time-1), stop=Math.min(model.finish,time+1);
      sample(prev,scratch,model.at(start,other),start);
      sample(next,scratch,model.at(stop,other),stop);
      momentum(body,prev,next,(stop-start)/1000,frame);
    }
    return body;
  };
}
