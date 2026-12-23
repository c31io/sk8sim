// Each temporal row couples adjacent knots. An axis depending on three
// consecutive angles adds two diagonals to the scalar velocity band.
export function trajectory(params,last,hinges=false) {
  const n=params.length, count=(last+1)*n, span=n+(hinges ? 2 : 0), stride=span+1;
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
  }

  // Accumulate J'J and -J'r for the change of a world-space hinge axis.
  // Columns are ordered [previous three (negated), current three].
  function hinge(i,delta,cols,weight) {
    for (let j=0;j<6;j++) {
      const x=i+j%3-(j<3 ? n : 0);
      rhs[x]-=weight*cols[j].dot(delta);
      for (let k=0;k<=j;k++) {
        const y=i+k%3-(k<3 ? n : 0);
        matrix[x*stride+x-y]+=weight*cols[j].dot(cols[k]);
      }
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
      const k=tension*weight*(p.rate ? 1+9*Math.min(1,(d/(p.rate/1.3))**4) : 1);
      rhs[i]-=k*d; rhs[i-n]+=k*d;
      matrix[base]+=k; matrix[base-n*stride]+=k;
      matrix[base+n]-=k;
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
      const base=i*stride, width=Math.min(i,span);
      for (let d=width;d>0;d--) {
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
  return {path,linearize,hinge,advance};
}
