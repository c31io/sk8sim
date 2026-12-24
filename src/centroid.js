import { Vector3 } from 'three/webgpu';

// Coordinates relative to the rider COM. A uniform rod from 8% to 100%
// of the hip-neck line has the same 54% centroid as the mass constraint.
// Arms use the bind lengths, not a guessed arm span. Head = point mass.
const vectors=n=>Array.from({length:n},()=>new Vector3());
export const upperPoints=()=>vectors(9);
export function upperPositions(p,center,x) {
  const {root,waistArm,neckOffset,headOffset}=p;
  x[0].subVectors(root,center);
  x[1].copy(neckOffset).applyQuaternion(p.chest).add(waistArm).add(x[0]);
  x[2].copy(headOffset).applyQuaternion(p.neck).add(x[1]);
  for (let i=0;i<2;i++) {
    const j=3+3*i, arm=p.arms[i];
    x[j].copy(x[0]).add(waistArm).add(arm.socket);
    x[j+1].copy(x[j]).addScaledVector(arm.upper,p.humerus);
    x[j+2].copy(x[j+1]).addScaledVector(arm.fore,p.forearm);
  }
  x[0].lerp(x[1],.08);
}

// ∫ x(s) × v(s) dm = Σ (M x)ᵢ × vᵢ. The consistent mass matrix
// retains link spin; replacing a link by its midpoint loses that term.
function rod(w,x,a,b,m) {
  w[a].addScaledVector(x[a],m/3).addScaledVector(x[b],m/6);
  w[b].addScaledVector(x[b],m/3).addScaledVector(x[a],m/6);
}
export function massArms(w,x,ratio) {
  for (const v of w) v.set(0,0,0);
  rod(w,x,0,1,.497);
  w[2].copy(x[2]).multiplyScalar(.081);
  for (const j of [3,6]) {
    rod(w,x,j,j+1,.05*ratio);
    rod(w,x,j+1,j+2,.05*(1-ratio));
  }
}

// Constrain the angular impulse in configuration space. For adjacent
// knots A,B the midpoint angular momentum is m Σ (M A) × B / Δt.
// Differentiate BOTH ends. Uniform root translation cancels exactly,
// since the first moment about the solved center is zero at each knot.
export function centroidConstraint(p,controls,n,model) {
  const {tuck,open,hike,swivel,hinge,bank,steer}=controls;
  const ratio=p.humerus/(p.humerus+p.forearm);
  const make=()=>({x:vectors(17),w:vectors(17),target:new Vector3(),time:0,
    columns:Array.from({length:n},()=>[])});
  let a=make(), b=make();
  const delta=new Vector3(), cross=new Vector3(), pivot=new Vector3(), root=new Vector3();
  const error=new Vector3(), jac=vectors(2*n);
  // Store only the affected endpoints of each revolute joint.
  function rotate(j,axis,base,first,last=first,factor=1) {
    const entries=b.columns[j.index];
    for (let k=first;k<=last;k++) {
      let v=entries[k];
      if (!v) entries[k]=v=new Vector3();
      v.crossVectors(axis,delta.subVectors(b.x[k],base)).multiplyScalar(factor);
    }
  }
  function shift(j,v,first,last,factor=1) {
    const entries=b.columns[j.index];
    for (let k=first;k<=last;k++) {
      let d=entries[k];
      if (!d) entries[k]=d=new Vector3();
      d.copy(v).multiplyScalar(factor);
    }
  }
  function capture(center) {
    const {x,w}=b;
    upperPositions(p,center,x);
    massArms(w,x,ratio);
    root.subVectors(p.root,center);
    pivot.addVectors(root,p.waistArm);
    for (const j of [swivel,hinge,bank]) {
      delta.subVectors(x[1],pivot).cross(j.axis).negate();
      shift(j,delta,0,0,.08);
      shift(j,delta,1,2);
      // The neck carries about half of a change in chest orientation.
      b.columns[j.index][2].addScaledVector(cross.crossVectors(j.axis,delta.subVectors(x[2],x[1])),.5);
      for (const k of [3,6]) shift(j,cross.crossVectors(j.axis,delta.subVectors(x[k],pivot)),k,k+2);
    }
    for (const j of [tuck,open,hike]) {
      cross.crossVectors(j.axis,p.waistArm);
      shift(j,cross,0,0,.08);
      shift(j,cross,1,8);
    }
    for (let i=0;i<2;i++) {
      const arm=p.arms[i], k=3+i*3;
      for (const j of [arm.raise,arm.retract]) shift(j,cross.crossVectors(j.axis,arm.lever),k,k+2);
      for (const j of [arm.swing,arm.reach,...steer[i]]) rotate(j,j.axis,x[k],k+1,k+2);
      const l=p.links[i], h=9+i*4;
      x[h].addVectors(root,l.offset);
      x[h+1].addVectors(x[h],l.thigh);
      x[h+2].addVectors(x[h+1],l.shin);
      x[h+3].copy(l.rig.toe).applyQuaternion(l.foot).add(x[h+2]);
      rod(w,x,h,h+1,.10); rod(w,x,h+1,h+2,.0465); rod(w,x,h+2,h+3,.0145);
      for (const j of [open,hike]) shift(j,cross.crossVectors(j.axis,l.offset),h,h+3);
      for (const j of l.boot) rotate(j,j.axis,x[h],h+1,h+3);
      for (const j of [l.bend,l.tilt,l.twist]) {
        rotate(j,j.axis,x[h],h+1,h+2);
        shift(j,b.columns[j.index][h+2],h+3,h+3);
      }
      shift(l.flex,cross.crossVectors(l.flex.axis,l.thigh),h+1,h+3);
    }
  }
  function derivative(pose,other,offset,scale) {
    for (let j=0;j<n;j++) {
      const entries=pose.columns[j], v=jac[offset+j].set(0,0,0);
      for (let k=0;k<entries.length;k++) if (entries[k]) v.add(cross.crossVectors(entries[k],other.w[k]));
      v.multiplyScalar(scale);
    }
  }
  return (plan,start,frame,center,t,weight)=>{
    if (!weight) return;
    capture(center);
    b.target.set(frame.riderLx,frame.riderLy,frame.riderLz);
    b.time=t;
    if (start) {
      const scale=1000*model.riderMass/(t-a.time);
      error.set(0,0,0);
      for (let k=0;k<17;k++) error.add(cross.crossVectors(a.w[k],b.x[k]));
      error.multiplyScalar(scale).addScaledVector(a.target,-.5).addScaledVector(b.target,-.5);
      derivative(a,b,0,scale);
      derivative(b,a,n,-scale);
      plan.couple(start-n,jac,error,weight);
    }
    const old=a; a=b; b=old;
  };
}
