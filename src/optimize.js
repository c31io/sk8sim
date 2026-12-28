import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, profile } from './geometry.js';
import { preset, rolloutMargin } from './model.js';
import { recordRun } from './playback.js';
import { rim } from './sole.js';
import { driveRange } from './takeoff.js';

// The resultant can be inside the pad or on a segment between rim samples.
// Mirror the rear shoe in shoe coordinates, not in the moving deck frame.
function bears(point,i,shoe,tolerance) {
  const x=(i ? -point.x : point.x)/shoe, z=point.z/shoe;
  const pad=(tolerance/shoe)**2;
  let inside=false;
  for (let j=1;j<rim.length;j++) {
    const a=rim[j-1], b=rim[j], dx=b.x-a.x, dz=b.z-a.z;
    if ((a.z>z)!==(b.z>z) && x<a.x+dx*(z-a.z)/dz) inside=!inside;
    const u=Math.max(0,Math.min(1,((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz)));
    if ((x-a.x-u*dx)**2+(z-a.z-u*dz)**2<=pad) return true;
  }
  return inside;
}

function supported(m) {
  const soles=m.feet.map(()=>({position:new Vector3(),quaternion:new Quaternion()}));
  const board=new Quaternion(), inverse=new Quaternion(), point=new Vector3();
  const local=new Vector3(), normal=new Vector3(), force=new Vector3(), f={};
  const passive=m.returns.find(p=>p.passive);
  for (let t=0;t<=m.finish;t++) {
    m.at(t,f);
    if (!f.left && !f.right) continue;
    const {legs,articulation}=m.poseAt(soles,f,t);
    if (legs[0].knee.distanceToSquared(legs[1].knee)<.11**2) return false;
    board.set(f.qx,f.qy,f.qz,f.qw).invert();
    for (let i=0;i<2;i++) {
      const {side}=m.feet[i];
      force.set(f[side+'ForceX'],-f[side],f[side+'ForceZ']);
      if (!force.lengthSq()) continue;
      // Use the projected leg, not just the nominal reach at interception.
      if (!(legs[i].ankle.distanceToSquared(articulation.links[i].rig.ankle)<.001**2)) return false;
      point.set(f[side+'PointX'],f[side+'PointY'],f[side+'PointZ']);
      const {x,z}=local.copy(point).applyQuaternion(board);
      const width=halfWidth(x);
      if (!(width>0 && Math.abs(z)<=width+1e-8)) return false;

      // Approach grip, passive braking and rolling grip use horizontal
      // shear. Extension and sliding press into the rotating, curved kick.
      let load=-force.y;
      const braking=passive?.foot===i && t>=m.strike+passive.start && t<m.strike+passive.start+passive.width;
      if (t>=m.snap && t<m.land && !braking) {
        const h=.0001;
        normal.set(profile(x-h,z)-profile(x+h,z),2*h,profile(x,z-h)-profile(x,z+h)).normalize();
        load=-force.applyQuaternion(board).dot(normal);
      }
      if (!(load>0 && force.lengthSq()<=(1+.800001**2)*load*load)) return false;

      // The rolling drive patch must remain under the actual sole too.
      const {position,quaternion}=soles[i];
      point.y+=f.y;
      point.sub(position).applyQuaternion(inverse.copy(quaternion).invert());
      const planted=t>=(m.landing.feet[i].plant??m.drag?.plant??m.land);
      if (!bears(point,i,m.settings.shoe,!t ? 0 : planted ? .006 : .012)) return false;
    }
  }
  return true;
}

// Inspect the live articulated fit before the next solve overwrites it.
// Offline workers only return the score, never pose or frame buffers.
export function score(m,ceiling=Infinity) {
  const {share}=m, margin=rolloutMargin(m);
  if (margin===null || m.settings.feet.some(p=>Math.abs(p.z)>=halfWidth(p.x))) return {share};
  const energy=m.joints.energy(m.finish,0)+m.joints.energy(m.finish,1);
  if (!(energy<ceiling) || !supported(m)) return {share};
  return {share,energy,margin,clearance:m.obstacle.clearance};
}

// Each batch is independent. Commit its scores in proposal order, not
// completion order, so ties and subsequent polls match a serial search.
export function search(trick,settings,action) {
  let best=null, minimum=0, clearance=.006, share, initialEnergy=null;
  function consider(inputs,trial) {
    const {energy,margin}=trial;
    if (inputs===settings) share=trial.share;
    if (!(energy<(best?.energy??Infinity)) || margin<minimum) return false;
    if (inputs===settings) {
      initialEnergy=energy;
      minimum=.9*margin;
      clearance=Math.min(clearance,trial.clearance);
    } else if (action==='launch' && trial.clearance<clearance) return false;
    best={settings:inputs,energy,initialEnergy};
    return true;
  }
  function* launch() {
    // Test both directions: timing a wood strike is not monotonic.
    const {drive}=settings;
    const poll=(...values)=>values.filter(d=>d>=driveRange.min && d<=driveRange.max)
      .map(d=>({...settings,drive:d}));
    yield poll(drive-4,drive+4);
    const step=4*Math.sign((best?.settings.drive??drive)-drive);
    if (step) for (let i=2;i<=4;i++) {
      const next=drive+i*step;
      yield poll(next);
      if (best.settings.drive!==next) break;
    }
    const center=best?.settings.drive??drive;
    yield poll(center-2,center+2);
  }

  const reference=action==='stance' && preset(trick,settings.shoe).feet;
  // Only move untouched components. Round changes to Roll-in increments
  // without snapping an unedited coordinate (e.g. a size-dependent guide X).
  function poll(base,key,front,rear) {
    let changed=false;
    const feet=base.feet.map((foot,i)=>{
      const delta=i ? rear : front;
      if (!delta || Math.abs(settings.feet[i][key]-reference[i][key])>1e-9) return foot;
      const step=key==='angle' ? 1 : key==='z' || foot.pop ? .005 : .001;
      const value=Math.round((foot[key]+delta)/step)*step;
      if (value===foot[key]) return foot;
      if (key==='x' && (foot.pop ? value<-.355 || value>-.22 : Math.abs(value)<.05 || Math.abs(value)>.22)) return foot;
      if (key==='z' && Math.abs(value)>(foot.pop ? .06 : .085)) return foot;
      if (key==='angle' && (value< -20 || value>65)) return foot;
      changed=true;
      return {...foot,[key]:value};
    });
    if (changed) return {...base,feet};
  }
  function* stance() {
    // Turn one shoe at a time before narrowing the stance.
    yield [-8,8].map(angle=>poll(settings,'angle',angle,0)).filter(Boolean);
    const guide=best?.settings??settings;
    yield [-8,8].map(angle=>poll(guide,'angle',0,angle)).filter(Boolean);
    const base=best?.settings??settings;
    const across=.005*(Math.sign(base.feet[0].z-base.feet[1].z)||1);
    yield [
      share>0 && settings.feet[1].x===reference[1].x ?
        poll(base,'x',-.005*(1-share)/share,.005) : poll(base,'x',.003,0),
      poll(base,'x',-.003,0),
      poll(base,'z',-across,across)
    ].filter(Boolean);
  }
  return {batches:action==='launch' ? launch() : stance(),consider,get best() { return best; }};
}

export function optimize(simulate,trick,settings,action,solution) {
  if (solution && JSON.stringify(settings)===JSON.stringify(preset(trick))) {
    const winner=solution[action];
    if (!winner) return null;
    const inputs={...settings,...winner.changes};
    const recording=recordRun(simulate,trick,inputs);
    return {recording,settings:inputs,energy:winner.energy,initialEnergy:winner.initialEnergy};
  }
  const trials=search(trick,settings,action);
  let recording;
  function test(inputs) {
    let model;
    const run=recordRun((...args)=>model=simulate(...args),trick,inputs);
    if (trials.consider(inputs,score(model,trials.best?.energy))) recording=run;
  }
  test(settings);
  for (const batch of trials.batches) for (const inputs of batch) test(inputs);
  return recording ? {...trials.best,recording} : null;
}
