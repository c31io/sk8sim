import { Euler, Quaternion, Vector3 } from 'three/webgpu';
import { height } from './anthropometry.js';

const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
// Let the momentum response die away with the landing impulse, not
// the reach that counterbalances the folded torso.
const absorption=(model,t)=>model.landing ? ease((t-model.land)/(model.landing.rolling-model.land)) : 0;
// Abduction from hanging, in radians. Start on the upward drive, not
// wheel release: in a hippie jump the deck never leaves the ground.
const opening=(snap,t)=>ease((t-snap+150)/220);
function spread(model,t,opened,fold) {
  // Jump: sweep out from a low backswing, then soften on descent.
  // Keep the elbows up beside the chest until the legs start to rise.
  const descend=model.landing ? ease((t-model.land+120)/120) : 0;
  return .20+1.21*opened-.33*descend+.47*fold;
}
const vertical=new Vector3(0,1,0);

const step=8, swing=1.6;
// Upper arm fraction of shoulder-to-wrist length. Distribute the arm
// mass uniformly across the two links, as in the straight-arm limit.
export const upperFraction=.46;
// Each shoulder turns through q while its straight arm sweeps through
// swing*q in space. Integrate r × v along a uniform arm: a is the signed
// shoulder offset and b the projected shoulder-to-hand length, in metres.
const moment=(a,b)=>a*a+(1+swing)*a*b/2+swing*b*b/3;

function excursions(model) {
  const stop=model.landing?.rolling ?? model.finish;
  const count=Math.ceil(stop/step);
  const angles=new Float32Array(3*(count+1));
  const trim=new Float32Array(2*(count+1));
  const frame={}, feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  // Scale all reference moments by stature²: a .34 × .73 × .22 m
  // trunk/head box and two .68 m arms at 1.70 m, each arm 5% of mass.
  const inertia=model.riderMass*(height/1.70)**2;
  const arms=.10*inertia, core=.578*inertia/12;
  const pitch=core*(.73**2+.22**2), yaw=core*(.34**2+.22**2), bank=core*(.34**2+.73**2);
  // Integrate L/I with postural return (220 ms). Limit angular speed
  // smoothly so a brief contact spike can't whip the arms around.
  const memory=Math.exp(-step/220);
  function advance(previous,L,I) {
    return memory*previous+(1-memory)*.22*4*Math.tanh(L/(4*I));
  }
  // Anticipate the board's motion one response time ahead. Filter the
  // error so the hands don't snap on a contact impulse or chase deck spin.
  const response=.11, blend=1-Math.exp(-step/(1000*response));
  for (let i=3;i<angles.length;i+=3) {
    const t=Math.min(stop,(i/3-.5)*step);
    const {upperSpin}=model.poseAt(feet,model.at(t,frame),t,true);
    const j=2*(i/3);
    const dx=frame.riderX-frame.x+response*(frame.riderVx-frame.vx);
    const dz=frame.riderZ-frame.z+response*(frame.riderVz-frame.vz);
    trim[j]=trim[j-2]+blend*(dx-trim[j-2]);
    trim[j+1]=trim[j-1]+blend*(dz-trim[j-1]);
    const open=spread(model,t,opening(model.snap,t),absorption(model,t));
    const down=-.68*Math.cos(open), out=.68*Math.sin(open);
    // The two lateral offsets cancel in the centroid. Remove the shared
    // vertical offset's orbital term to match spin about the upper COM.
    const x=arms*(moment(.20,down)-.10/.678*(.20+down/2)*(.20+swing*down/2));
    const y=arms*moment(.18,out);
    angles[i]=advance(angles[i-3],upperSpin.x,pitch+x);
    angles[i+1]=advance(angles[i-2],upperSpin.y,yaw+y);
    angles[i+2]=advance(angles[i-1],upperSpin.z,bank+x+y);
  }
  return {angles,trim};
}

function angle(angles,i,j,f,limit) {
  return limit*Math.tanh(((1-f)*angles[i]+f*angles[j])/limit);
}

export function armMotion(model) {
  const {angles,trim}=excursions(model);
  const right=new Vector3(), left=new Vector3(), across=new Vector3(), up=new Vector3();
  const leftFore=new Vector3(), rightFore=new Vector3();
  const pose={right,left,across,up,leftFore,rightFore};
  const rotation=new Quaternion(), turn=new Euler(0,0,0,'YXZ');
  const correction=new Vector3(), lever=new Vector3();
  function counterbalance(arm,side) {
    // Sweep each arm according to its own lever about the upper COM.
    // Moving the arms into a fall lets the trunk react the other way.
    lever.copy(up).multiplyScalar(.20).addScaledVector(across,side*.18).addScaledVector(arm,.34);
    arm.addScaledVector(lever.crossVectors(correction,lever),1/.34).normalize();
  }
  // Rear means trailing in travel, not necessarily the popping side.
  const rear=-model.direction*model.settings.hand;
  const trailing=rear===1 ? left : right;
  const pole=new Vector3(), axis=new Vector3(), facing=new Vector3();
  function bend(arm,fore,flex,lift) {
    // Let the elbow trail the reach. A hanging hand comes forward;
    // with the arm spread it also drops below the raised elbow.
    const angle=.20+.13*flex+lift*(.26-.18*arm.y);
    axis.crossVectors(arm,pole).normalize();
    // Preserve the planned direction of the two links' first moment.
    const distal=(1-upperFraction)**2;
    const back=Math.atan2(distal*Math.sin(angle),1-distal+distal*Math.cos(angle));
    fore.copy(arm).applyAxisAngle(axis,angle-back);
    arm.applyAxisAngle(axis,-back);
  }
  function articulate(a,b,lift) {
    // Hanging forearms carry the hands out past the flared hem.
    const outward=1.5*(1-lift);
    pole.set(-across.z,-.85*lift,across.x).addScaledVector(across,outward);
    bend(left,leftFore,a.flex,lift);
    pole.addScaledVector(across,-2*outward);
    bend(right,rightFore,b.flex,lift);
    return pose;
  }
  return (time,body)=>{
    // The upper mass includes both arms; it isn't a point on the spine.
    // Hinge a fifth of the mean knee bend (up to 30° at full tuck).
    // Use the level hip heading so hiking one hip doesn't tip the chest.
    const [a,b]=body.legs;
    across.subVectors(a.hip,b.hip).setY(0).normalize();
    // Approach with the chest open to the obstacle.
    // Turn before hinging so the shoulders stay level in the crouch.
    // As the arms spread, unwind into the smaller riding twist.
    const heading=Math.atan2(model.direction*across.x,-model.direction*across.z);
    const opened=opening(model.snap,time);
    const turnShare=model.trick===2 ? .54 : .46;
    across.applyAxisAngle(vertical,(1-opened)*Math.max(-.76,Math.min(.76,turnShare*heading)));
    // The bent scoop knee doesn't imply the torso is still crouching.
    const hinge=.10*(a.flex+b.flex)*(model.trick>=4 ? 1-.25*opened : 1);
    const forward=Math.sin(hinge);
    up.set(-across.z*forward,Math.cos(hinge),across.x*forward);
    const fold=absorption(model,time), weight=1-fold;
    const relax=model.landing ? ease((time-model.landing.rolling)/model.landing.rise) : 0;
    const open=(1-relax)*spread(model,time,opened,fold)+.32*relax;
    const out=Math.sin(open), down=-Math.cos(open);
    left.copy(across).multiplyScalar(out).setY(down);
    right.copy(across).multiplyScalar(-out).setY(down);
    if (model.trick<4 && opened<1) {
      // A straight jump needs no yaw wind-up. Sweep the trailing arm
      // behind the shoulder and outside the knee, not across the lap.
      facing.set(-across.z,0,across.x);
      trailing.addScaledVector(across,rear*.32*(1-opened)).addScaledVector(facing,-.36*(1-opened)).normalize();
    }

    rotation.setFromAxisAngle(up,opened*.25*heading);
    across.applyQuaternion(rotation);
    left.applyQuaternion(rotation);
    right.applyQuaternion(rotation);

    // World-axis turns already have the correct sign in either stance.
    // Recover to neutral through knee absorption; no integrated history
    // is needed after roll-away or carried across playback seeks.
    if (!weight) return articulate(a,b,1-relax);
    const u=time/step, index=Math.floor(u), f=u-index;
    const i=3*index, j=Math.min(i+3,angles.length-3);
    const x=weight*angle(angles,i,j,f,.23);
    const y=weight*angle(angles,i+1,j+1,f,.49);
    const z=weight*angle(angles,i+2,j+2,f,.32);
    rotation.setFromEuler(turn.set(x,y,z));
    across.applyQuaternion(rotation); up.applyQuaternion(rotation);
    rotation.setFromEuler(turn.set(swing*x,swing*y,swing*z));
    left.applyQuaternion(rotation); right.applyQuaternion(rotation);
    const a0=2*index, a1=Math.min(a0+2,trim.length-2);
    const dx=(1-f)*trim[a0]+f*trim[a1], dz=(1-f)*trim[a0+1]+f*trim[a1+1];
    // Bound the extra swing and fade it with the landing reaction.
    correction.set(dz,0,-dx).multiplyScalar(opened*weight*.55/Math.hypot(.23,dx,dz));
    counterbalance(left,1);
    counterbalance(right,-1);
    return articulate(a,b,opened);
  };
}
