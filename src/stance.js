import { Quaternion, Vector3 } from 'three/webgpu';
import { halfWidth, profile } from './geometry.js';
import { preset, rolloutMargin } from './model.js';
import { recordRun } from './playback.js';
import { rim } from './sole.js';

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
      const {side,pop}=m.feet[i];
      force.set(f[side+'ForceX'],-f[side],f[side+'ForceZ']);
      if (!force.lengthSq()) continue;
      // Use the projected leg, not just the nominal reach at interception.
      if (!(legs[i].ankle.distanceToSquared(articulation.links[i].rig.ankle)<.001**2)) return false;
      point.set(f[side+'PointX'],f[side+'PointY'],f[side+'PointZ']);
      const {x,z}=local.copy(point).applyQuaternion(board);
      const width=halfWidth(x);
      if (!(width>0 && Math.abs(z)<=width+1e-8)) return false;

      // Shared drive, passive braking and rolling grip use horizontal shear.
      // A sliding stroke instead presses into the rotating, curved kick.
      let load=-force.y;
      const braking=passive?.foot===i && t>=m.strike+passive.start && t<m.strike+passive.start+passive.width;
      if (t>=m.snap+m.overlap && t<m.land && !braking) {
        const h=.0001;
        normal.set(profile(x-h,z)-profile(x+h,z),2*h,profile(x,z-h)-profile(x,z+h)).normalize();
        load=-force.applyQuaternion(board).dot(normal);
      }
      if (!(load>0 && force.lengthSq()<=(1+.800001**2)*load*load)) return false;

      // Check the starting station before the heel rolls up. After release
      // allow the compliant driving edge, then the narrower planted pad.
      if (!t || t>=m.release || (!pop && t>=m.snap+m.overlap)) {
        const {position,quaternion}=soles[i];
        point.y+=f.y;
        point.sub(position).applyQuaternion(inverse.copy(quaternion).invert());
        const planted=t>=(m.landing.feet[i].plant??m.drag?.plant??m.land);
        if (!bears(point,i,m.settings.shoe,!t ? 0 : planted ? .006 : .012)) return false;
      }
    }
  }
  return true;
}

export function optimizeStance(simulate,trick,settings) {
  const reference=preset(trick,settings.shoe).feet;
  let best=null, minimum=0, share;
  function trial(inputs) {
    // Keep one pass per candidate. Inspect live closure before the next
    // solve; retain only the winner's transferable tables, never a WASM view.
    let m;
    const recording=recordRun((...args)=>m=simulate(...args),trick,inputs);
    share??=m.share;
    const margin=rolloutMargin(m);
    if (margin===null || margin<minimum || inputs.feet.some(p=>Math.abs(p.z)>=halfWidth(p.x))) return;
    const energy=m.joints.energy(m.finish,0)+m.joints.energy(m.finish,1);
    if (!(energy<(best?.energy??Infinity)) || !supported(m)) return;
    // Don't buy a cheaper effort by using up the reference's roll-away
    // reserve. Keep at least 90% of its worst wheel-support margin.
    if (inputs===settings) minimum=.9*margin;
    best={recording,settings:inputs,energy};
  }
  trial(settings);
  const initialEnergy=best?.energy??null;

  // Only move untouched components. Round changes to Foot setup increments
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
    if (changed) trial({...base,feet});
  }

  // Turn one shoe at a time without moving the pressure stations. Keep
  // the cheaper guide orientation while trying the rear shoe in turn.
  for (const angle of [-8,8]) poll(settings,'angle',angle,0);
  const guide=best?.settings??settings;
  for (const angle of [-8,8]) poll(guide,'angle',0,angle);
  const base=best?.settings??settings;
  // Narrow by one rear slider step, countering its pitch impulse with the
  // guide. Also try a smaller guide-only shift and an opposed lateral step.
  if (share>0 && settings.feet[1].x===reference[1].x) poll(base,'x',-.005*(1-share)/share,.005);
  else poll(base,'x',.003,0);
  poll(base,'x',-.003,0);
  const across=.005*(Math.sign(base.feet[0].z-base.feet[1].z)||1);
  poll(base,'z',-across,across);
  return best && {...best,initialEnergy};
}
