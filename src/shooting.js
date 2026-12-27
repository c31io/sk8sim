// Finite differences on the small control vector, never on every frame.
// The WASM instance owns the bounded normal solve and articulated stencils.
export function shooting(wasm,view) {
  const rows=wasm.rowCount(), columns=wasm.columnCount();
  const jac=view(wasm.jacobian(),rows*columns), errors=view(wasm.errors(),rows);
  const supportSize=wasm.supportSize();
  const bounds=view(wasm.bounds(),columns*2), supports=view(wasm.supports(),wasm.capacity()*3*supportSize);
  const cost=a=>{let s=0;for (const y of a) s+=y*y;return s;};
  let step,demand,effort;
  function driveEffort(start,end) {
    const address=wasm.driveEffort(start,end);
    return effort??=view(address,2*3201);
  }
  function leg(i,t,u,anchor,dx=0,dz=0) {
    const address=wasm.demand(i,t,u,anchor,dx,dz);
    return demand??=view(address,10);
  }
  function shoot(controls,evaluate,passes) {
    const n=controls.length;
    if (n>columns) throw new RangeError('Too many shooting controls');
    const x=Float64Array.from(controls,c=>c.value);
    const trial=new Float64Array(n), r=[], sample=[];
    let damping=1;
    for (let pass=0;pass<passes;pass++) {
      evaluate(x,r,false,pass);
      const before=cost(r);
      errors.set(r);
      for (let j=0;j<n;j++) {
        const {scale,lo,hi}=controls[j], h=.001;
        const value=x[j];
        bounds[2*j]=(lo-value)/scale;
        bounds[2*j+1]=(hi-value)/scale;
        x[j]+=h*scale;
        evaluate(x,sample,true,pass);
        x[j]=value;
        for (let k=0;k<r.length;k++) jac[j*rows+k]=(sample[k]-r[k])/h;
      }
      const address=wasm.direction(n,r.length,damping);
      if (!address) throw new RangeError('Shooting workspace exhausted');
      step??=view(address,columns);
      let gain=0;
      for (let s=1;s>=.0625;s*=.5) {
        for (let i=0;i<n;i++) trial[i]=x[i]+s*step[i]*controls[i].scale;
        evaluate(trial,sample,true,pass);
        gain=before-cost(sample);
        if (gain>0) { x.set(trial); break; }
      }
      damping=gain>0 ? Math.max(.01,damping*.5) : damping*8;
      if (pass>=6 && gain>=0 && gain<1e-6) break;
    }
    evaluate(x,r,false,passes);
    return x;
  }
  return {shoot,leg,driveEffort,supports,supportSize,maxCells:wasm.capacity()/2};
}
