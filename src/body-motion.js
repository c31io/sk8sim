import { Quaternion, Vector3 } from 'three/webgpu';
import { balanceMass, bodyFrame, legSolver, momentumSolver } from './legs.js';
import { gripPlan } from './grips.js';
import { planFlight } from './flight.js';
import { skeleton } from './skeleton.js';
import { upperPositions } from './centroid.js';
import { obstacleClearance } from './obstacle.js';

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
    // The reach estimate can yield at a joint stop. Once loaded, the
    // grip is the boundary condition for the whole-body fit, not that estimate.
    if (model.landing && time>=model.land) {
      for (let i=0;i<2;i++) plan[i].seat(feet[i],frame,time);
    }
  }
  const flight=!grounded && planFlight(model,contacts,
    (out,feet,frame,t)=>supported(out,feet,frame,t,grips),constrain,body,soles());
  const nominal={}, translation=new Vector3();
  function sample(out,feet,frame,time,project) {
    // Free-flight joint coordinates belong to the solved COM frame.
    // Changing the tracking origin must translate the whole chain, not
    // feed a different ankle target into the contact projection.
    const free=project && time>model.release && time<model.land && !frame.left && !frame.right;
    const f=free ? model.at(time,nominal) : frame;
    if (!flight || !flight(out,feet,f,time)) supported(out,feet,f,time,contacts);
    if (project) {
      if (free) {
        translation.set(frame.riderX-frame.x,frame.riderY,frame.riderZ-frame.z).sub(out.center);
      }
      project(out,feet,time);
      if (free && translation.lengthSq()) {
        out.center.add(translation);
        out.pelvis.add(translation);
        out.articulation.root.add(translation);
        for (const [i,l] of out.legs.entries()) {
          feet[i].position.add(translation);
          l.hip.add(translation); l.knee.add(translation); l.ankle.add(translation);
          l.heel.add(translation); l.toe.add(translation);
        }
      }
    }
    balanceMass(out,feet,model.settings.shoe);
  }
  // Difference simulation time, not playback frames, for deterministic
  // momentum on pause, backward seeks and changes of playback speed.
  let prev,next,scratch,momentum;
  const other={};
  function sampler(project) {
    return (feet,frame,time,exchange=false)=>{
      if (!exchange) {
        sample(body,feet,frame,time,project);
        return body;
      }
      if (!momentum) {
        prev=bodyFrame(); next=bodyFrame(); scratch=soles();
        momentum=momentumSolver(model.riderMass);
      }
      const start=Math.max(0,time-1), stop=Math.min(model.finish,time+1);
      sample(prev,scratch,model.at(start,other),start,project);
      if (project) upperPositions(prev.articulation,prev.center,prev.points);
      sample(next,scratch,model.at(stop,other),stop,project);
      if (project) upperPositions(next.articulation,next.center,next.points);
      sample(body,feet,frame,time,project);
      if (project) {
        const {humerus,forearm}=body.articulation;
        body.armFraction=humerus/(humerus+forearm);
        upperPositions(body.articulation,body.center,body.points);
      }
      momentum(body,prev,next,(stop-start)/1000,frame);
      return body;
    };
  }
  const seed=sampler(null);
  // Estimate gaze timing from the seed. Evaluate actual clearance only
  // from the final skeleton, which can pivot the unloaded shoes.
  const plan={...model,grips:contacts,poseAt:seed};
  plan.obstacle=obstacleClearance(plan);
  return sampler(skeleton(plan));
}
