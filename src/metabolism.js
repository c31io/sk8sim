import { Quaternion, Vector3 } from 'three/webgpu';

// Adapted Kim–Roberts model (Koelewijn et al., Eqs 6–8):
// https://pmc.ncbi.nlm.nih.gov/articles/PMC6750598/
// Joules per interval. Keep each joint separate: eccentric braking costs
// energy, it cannot cancel effort at a different joint. No basal cost or
// unobservable co-contraction. Fixed UR extension speeds (rad/s) from
// https://pmc.ncbi.nlm.nih.gov/articles/PMC5260637/ Tables 2–3 replace
// gait-cycle maxima so pausing a trial can't change the cost of a hold.
export function activeEnergy(moment,work,speed,seconds) {
  return .054*speed*moment*seconds+(work>=0 ? 1.283*work : -.423*work);
}

const point=()=>new Vector3();
export const armShare=.05;

function joint() {
  return {local:point(),rotation:new Quaternion(),moment:point()};
}

export function motionSample() {
  return {hip:joint(),ankle:joint(),shoulder:joint(),extension:0,elbow:0,flexion:0};
}

// Express a link in its moving parent's frame. Rigid travel and rotation
// of the entire skater do not constitute joint motion.
export function bodyMotion() {
  const center=point(), inverse=new Quaternion();
  function relative(joint,rotation) {
    joint.rotation.copy(rotation);
    joint.local.applyQuaternion(inverse.copy(rotation).invert());
  }
  return (rig,feet,pair,origin)=>{
    center.copy(rig.root).add(rig.waistArm).add(origin);
    for (let i=0;i<2;i++) {
      const {upper,fore,socket}=rig.arms[i], p=pair[i], m=p.motion;
      p.shoulder.copy(center).add(socket);
      p.elbow.copy(p.shoulder).addScaledVector(upper,rig.humerus);
      p.wrist.copy(p.elbow).addScaledVector(fore,rig.forearm);
      m.elbow=upper.angleTo(fore);
      m.shoulder.local.copy(upper);
      relative(m.shoulder,rig.chest);
      m.hip.local.subVectors(p.knee,p.hip).normalize();
      relative(m.hip,rig.pelvis);
      m.ankle.local.subVectors(p.knee,p.ankle).normalize();
      relative(m.ankle,feet[i].quaternion);
    }
  };
}

// Trapezoidal moment times angular displacement. Use the relative shin
// direction in the shoe for the ankle, so its rotation has opposite sign.
export function energyIntegrator() {
  const turn=point(), average=point();
  function cost(a,b,speed,sign=1) {
    turn.crossVectors(a.local,b.local);
    const sin=turn.length();
    if (sin) turn.multiplyScalar(Math.atan2(sin,a.local.dot(b.local))/sin).applyQuaternion(b.rotation);
    average.addVectors(a.moment,b.moment).multiplyScalar(.5);
    const load=(a.moment.length()+b.moment.length())*.5;
    return activeEnergy(load,sign*average.dot(turn),speed,.001);
  }
  return (previous,current)=>{
    const a=previous.motion,b=current.motion;
    const knee=.5*(a.extension+b.extension)*(previous.flex-current.flex);
    const elbow=.5*(a.flexion+b.flexion)*(b.elbow-a.elbow);
    return activeEnergy(.5*(Math.abs(a.extension)+Math.abs(b.extension)),knee,28.4,.001)+
      activeEnergy(.5*(Math.abs(a.flexion)+Math.abs(b.flexion)),elbow,18.7,.001)+
      cost(a.ankle,b.ankle,12.6,-1)+cost(a.hip,b.hip,14.1)+cost(a.shoulder,b.shoulder,18.7);
  };
}
