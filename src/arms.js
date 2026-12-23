import { Euler, Quaternion, Vector3 } from 'three/webgpu';

const ease=t=>t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t);
const recovery=({landing,land},t)=>landing ? 1-ease((t-land)/(landing.rolling-land)) : 1;
// Abduction from hanging, in radians. Start on the upward drive, not
// wheel release: in a hippie jump the deck never leaves the ground.
const spread=(snap,t,weight)=>.47+.94*ease((t-snap+150)/220)*weight;

const step=8, swing=1.6;
// Each shoulder turns through q while its straight arm sweeps through
// swing*q in space. Integrate r × v along a uniform arm: a is the signed
// shoulder offset and b the projected shoulder-to-hand length, in metres.
const moment=(a,b)=>a*a+(1+swing)*a*b/2+swing*b*b/3;

function excursions(model) {
  const stop=model.landing?.rolling ?? model.finish;
  const count=Math.ceil(stop/step);
  const angles=new Float32Array(3*(count+1));
  const frame={}, feet=[0,1].map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  // Same upper mass as legs.js: a .34 × .73 × .22 m trunk/head box
  // plus two .68 m rods, each 5% of body mass. Approximate principal
  // axes in the upright stance (±X across, Y up, ±Z forward).
  const arms=.10*model.riderMass, core=.578*model.riderMass/12;
  const pitch=core*(.73**2+.22**2), yaw=core*(.34**2+.22**2), bank=core*(.34**2+.73**2);
  // Integrate L/I with postural return (220 ms). Limit angular speed
  // smoothly so a brief contact spike can't whip the arms around.
  const memory=Math.exp(-step/220);
  function advance(previous,L,I) {
    return memory*previous+(1-memory)*.22*4*Math.tanh(L/(4*I));
  }
  for (let i=3;i<angles.length;i+=3) {
    const t=Math.min(stop,(i/3-.5)*step);
    const {upperSpin}=model.moveFeet(feet,model.at(t,frame),t,true);
    const open=spread(model.snap,t,recovery(model,t));
    const down=-.68*Math.cos(open), out=.68*Math.sin(open);
    // The two lateral offsets cancel in the centroid. Remove the shared
    // vertical offset's orbital term to match spin about the upper COM.
    const x=arms*(moment(.20,down)-.10/.678*(.20+down/2)*(.20+swing*down/2));
    const y=arms*moment(.18,out);
    angles[i]=advance(angles[i-3],upperSpin.x,pitch+x);
    angles[i+1]=advance(angles[i-2],upperSpin.y,yaw+y);
    angles[i+2]=advance(angles[i-1],upperSpin.z,bank+x+y);
  }
  return angles;
}

function angle(angles,i,j,f,limit) {
  return limit*Math.tanh(((1-f)*angles[i]+f*angles[j])/limit);
}

export function armMotion(model) {
  const angles=excursions(model);
  const right=new Vector3(), left=new Vector3(), across=new Vector3(), up=new Vector3();
  const pose={right,left,across,up};
  const rotation=new Quaternion(), turn=new Euler(0,0,0,'YXZ');
  return (time,body)=>{
    // Follow the stance heading, not the spinning deck or the hip hike.
    // Aim the spine through the solved upper mass, limiting forward fold.
    const a=body.legs[0].hip, b=body.legs[1].hip;
    across.subVectors(a,b).setY(0).normalize();
    up.copy(body.upper).addScaledVector(a,-.5).addScaledVector(b,-.5);
    up.addScaledVector(across,-up.dot(across));
    up.y=Math.max(up.y,.6*Math.hypot(up.x,up.z));
    up.normalize();
    const weight=recovery(model,time), open=spread(model.snap,time,weight);
    const out=Math.sin(open), down=-Math.cos(open);
    left.copy(across).multiplyScalar(out).setY(down);
    right.copy(across).multiplyScalar(-out).setY(down);

    // World-axis turns already have the correct sign in either stance.
    // Recover to neutral through knee absorption; no integrated history
    // is needed after roll-away or carried across playback seeks.
    if (!weight) return pose;
    const u=time/step, index=Math.floor(u), f=u-index;
    const i=3*index, j=Math.min(i+3,angles.length-3);
    const x=weight*angle(angles,i,j,f,.23);
    const y=weight*angle(angles,i+1,j+1,f,.49);
    const z=weight*angle(angles,i+2,j+2,f,.32);
    rotation.setFromEuler(turn.set(x,y,z));
    across.applyQuaternion(rotation); up.applyQuaternion(rotation);
    rotation.setFromEuler(turn.set(swing*x,swing*y,swing*z));
    left.applyQuaternion(rotation); right.applyQuaternion(rotation);
    return pose;
  };
}
