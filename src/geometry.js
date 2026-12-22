// Meters from the center of the deck. The center of mass is 18 mm below it.
export function profile(x,z) {
  const nose = x > 0;
  const bend = Math.max(0, (Math.abs(x)-.211)/(nose ? .204 : .179));
  return (nose ? .052 : .039)*bend**1.55 + .006*(z/.103)**2*(1-bend);
}

export function halfWidth(x) {
  const r = Math.max(0,(Math.abs(x-.0125)-.285)/.1175);
  return .103*Math.sqrt(Math.max(0,1-r*r));
}

export function panels(buffer) {
  const dx = .805/16, h = .0001;
  for (let i = 0; i < 16; i++) {
    const x = -.39 + (i+.5)*dx, dz = halfWidth(x)/2;
    for (let j = 0; j < 4; j++) {
      const z = (j-1.5)*dz;
      const a = (profile(x-h,z)-profile(x+h,z))/(2*h);
      const b = (profile(x,z-h)-profile(x,z+h))/(2*h);
      const length = Math.hypot(a,1,b);
      buffer.set([x,.018+profile(x,z),z,a/length,1/length,b/length,dx*dz*length],(i*4+j)*7);
    }
  }
}
