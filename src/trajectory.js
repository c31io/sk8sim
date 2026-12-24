import { Quaternion, Vector3 } from 'three/webgpu';

// Each orientation stencil spans three consecutive poses. Only the
// parameters that rotate that link couple across the two-knot band.
export function trajectory(params,last,tracks,dt,strike) {
  const n=params.length, count=(last+1)*n;
  const coupled=strike!==undefined;
  const slideStart=coupled ? n*(Math.ceil(strike/dt)+3) : 0;
  const span=2*n+Math.max(...tracks.map(({joints})=>joints.at(-1).index-joints[0].index)), stride=span+1;
  const matrix=new Float64Array(count*stride), rhs=new Float64Array(count);
  const low=new Float64Array(count), high=new Float64Array(count);
  const path=new Float64Array(count), held=new Int8Array(count);
  const band=new Float64Array(matrix.length), step=new Float64Array(count);

  function linearize(start,rows,residual) {
    for (let j=0;j<n;j++) {
      const i=start+j, p=params[j];
      path[i]=p.value;
      low[i]=p.low; high[i]=p.high;
      const a=p.jac;
      let b=0;
      for (let r=0;r<rows;r++) b-=a[r]*residual[r];
      rhs[i]=b;
      const base=i*stride;
      for (let k=0;k<=j;k++) {
        const c=params[k].jac;
        let dot=0;
        for (let r=0;r<rows;r++) dot+=a[r]*c[r];
        matrix[base+j-k]=dot;
      }
      matrix.fill(0,base+j+1,base+stride);
    }
    for (const rotate of rotations) rotate(start);
  }

  // Estimate world angular velocity from the short arc between successive
  // poses, not by differencing local Euler angles in moving parent frames.
  // To first order, a joint increment rotates the link about its current
  // world axis. Differentiate that increment with the same time stencil.
  const turn=new Quaternion(), velocity=new Vector3(), change=new Vector3();
  // Discrete derivatives scale with knot spacing. Use the same physical
  // response time for the full-body solve and the other native poses.
  const rateScale=(6/dt)**2;
  const accelerationScale=12*rateScale**2;
  function rotation(track) {
    const {orientation,direction,joints}=track;
    const size=joints.length;
    const axes=Array.from({length:3*size},()=>new Vector3());
    const offsets=axes.map((_,j)=>joints[j%size].index+(Math.floor(j/size)-2)*n);
    const previous=direction ? new Vector3() : new Quaternion(), lastVelocity=new Vector3();
    const rate=axes.map((_,j)=>j<size ? 0 : j<2*size ? -1 : 1);
    const acceleration=axes.map((_,j)=>j>=size && j<2*size ? -2 : 1);
    function row(start,first,delta,coeff,w) {
      for (let j=first;j<axes.length;j++) {
        const x=start+offsets[j], a=axes[j], scale=w*coeff[j];
        rhs[x]-=scale*a.dot(delta);
        for (let k=first;k<=j;k++) matrix[x*stride+offsets[j]-offsets[k]]+=scale*coeff[k]*a.dot(axes[k]);
      }
    }
    return start=>{
      for (let j=0;j<size;j++) {
        const axis=axes[2*size+j].copy(joints[j].axis);
        if (direction) axis.cross(direction);
      }
      if (start) {
        const {weight}=track;
        if (direction) velocity.subVectors(direction,previous);
        else {
          turn.multiplyQuaternions(orientation,previous.invert());
          velocity.set(turn.x,turn.y,turn.z).multiplyScalar(turn.w<0 ? -2 : 2);
        }
        if (weight) {
          if (track.speed) {
            const limit=track.speed*dt*.001, speed=velocity.length();
            if (speed>limit) {
              change.copy(velocity).multiplyScalar(1-limit/speed);
              row(start,size,change,rate,20*rateScale);
            }
          }
          row(start,size,velocity,rate,weight*rateScale);
          if (start>=2*n) {
            const drive=track.brace && start*dt/n<strike+160;
            row(start,0,change.subVectors(velocity,lastVelocity),acceleration,(drive ? 14 : 1)*weight*accelerationScale);
          }
        }
        lastVelocity.copy(velocity);
      }
      previous.copy(direction ?? orientation);
      for (let j=0;j<size;j++) {
        const old=axes[j];
        axes[j]=axes[j+size];
        axes[j+size]=axes[j+2*size];
        axes[j+2*size]=old;
      }
    };
  }
  const rotations=tracks.map(rotation);
  // A vector residual coupling consecutive poses fits inside the same
  // band as the acceleration stencils. Its Jacobian spans every chain.
  function couple(start,jac,error,weight) {
    for (let j=0;j<jac.length;j++) {
      const a=jac[j], i=start+j;
      if (!a.lengthSq() || low[i]===high[i]) continue;
      rhs[i]-=weight*a.dot(error);
      const base=i*stride+j;
      for (let k=0;k<=j;k++) matrix[base-k]+=weight*a.dot(jac[k]);
    }
  }
  function advance(tension,damping) {
    for (let i=0;i<count;i++) {
      const p=params[i%n], base=stride*i;
      const weight=1/p.weight;
      matrix[base]+=damping*weight;
      if (i<n) continue;
      const d=path[i]-path[i-n];
      // Penalize fast knee extension before reaching the requested
      // speed. Reweight on the next linearization, not during the solve.
      let k=tension*weight;
      if (p.rate) {
        const speed=d/(p.rate/1.3);
        k*=coupled ? 1+22*Math.min(3,speed**6) : 1+9*Math.min(1,speed**4);
      }
      let gradient=k*d;
      // On the final millisecond mesh charge only the overspeed,
      // reserving some of the joint range for contact projection.
      if (dt===1 && p.rate && Math.abs(d)>.84*p.rate) {
        const stiffness=1000*rateScale;
        gradient+=stiffness*(d-Math.sign(d)*.84*p.rate);
        k+=stiffness;
      }
      rhs[i]-=gradient; rhs[i-n]+=gradient;
      matrix[base]+=k; matrix[base-n*stride]+=k;
      matrix[base+n]-=k;
      // Minimum change of slide velocity. A free station has no position
      // target: only loaded neighbours, limb dynamics and the deck bound it.
      if (p.spatial && i>=2*n) {
        // During the snap the deck frame itself accelerates sharply.
        // Let joint rates dominate until the stencil clears the impact.
        const w=(i<slideStart ? .02 : 10)*rateScale**2, a=w*(d-path[i-n]+path[i-2*n]);
        rhs[i]-=a; rhs[i-n]+=2*a; rhs[i-2*n]-=a;
        matrix[base]+=w; matrix[base-n*stride]+=4*w; matrix[base-2*n*stride]+=w;
        matrix[base+n]-=2*w; matrix[base-n*stride+n]-=2*w;
        matrix[base+2*n]+=w;
      }
    }
    for (let sweep=0;sweep<2;sweep++) {
      band.set(matrix);
      step.set(rhs);
      for (let i=0;i<count;i++) {
        if (!held[i] && low[i]!==high[i]) continue;
        const d=(held[i]===1 ? high[i] : low[i])-path[i];
        const base=stride*i;
        for (let j=1;j<=span && j<=i;j++) {
          step[i-j]-=d*band[base+j];
          band[base+j]=0;
        }
        for (let j=1;j<=span && i+j<count;j++) {
          step[i+j]-=d*band[base+(stride+1)*j];
          band[base+(stride+1)*j]=0;
        }
        band[base]=1; step[i]=d;
      }
      solve();
      let changed=false;
      for (let i=0;i<count;i++) {
        if (low[i]===high[i]) continue;
        if (held[i]) {
          const base=stride*i;
          let g=rhs[i]-matrix[base]*step[i];
          for (let j=1;j<=span && j<=i;j++) g-=matrix[base+j]*step[i-j];
          for (let j=1;j<=span && i+j<count;j++) g-=matrix[base+(stride+1)*j]*step[i+j];
          if (held[i]*g>=0) continue;
          held[i]=0;
        } else {
          const x=path[i]+step[i];
          if (x>=low[i] && x<=high[i]) continue;
          held[i]=x<low[i] ? -1 : 1;
        }
        changed=true;
      }
      if (!changed) break;
    }
    for (let i=0;i<count;i++) {
      const x=path[i]+Math.max(-.3,Math.min(.3,.65*step[i]));
      path[i]=Math.max(low[i],Math.min(high[i],x));
    }
  }

  // In-place band Cholesky with reciprocal diagonal and forward solve.
  function solve() {
    const matrix=band, rhs=step;
    for (let i=0;i<count;i++) {
      if (held[i] || low[i]===high[i]) continue;
      const base=i*stride, width=Math.min(i,span);
      for (let d=width;d>0;d--) {
        if (held[i-d] || low[i-d]===high[i-d]) continue;
        let v=matrix[base+d];
        const prev=base-d*stride;
        for (let j=d+1;j<=width;j++) v-=matrix[base+j]*matrix[prev+j-d];
        v*=matrix[prev];
        matrix[base+d]=v;
        matrix[base]-=v*v;
        rhs[i]-=v*rhs[i-d];
      }
      matrix[base]=1/Math.sqrt(matrix[base]);
      rhs[i]*=matrix[base];
    }
    for (let i=count-1;i>=0;i--) {
      const base=i*stride, width=Math.min(i,span);
      const d=rhs[i]*matrix[base];
      for (let j=1;j<=width;j++) rhs[i-j]-=d*matrix[base+j];
      rhs[i]=d;
    }
  }
  return {path,linearize,couple,advance};
}
