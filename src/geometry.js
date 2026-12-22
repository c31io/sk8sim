// Metres. A 14" deck wheelbase is measured between the inner bolt
// rows. These trucks add 1.5" per end to the rolling wheelbase.
const inch=.0254;
export const railWidth=4*inch, innerBolt=7*inch, outerBolt=innerBolt+2.125*inch;
export const boltOffset=.8125*inch, mount=(innerBolt+outerBolt)/2;
export const axleX=innerBolt+1.5*inch;
const kickStart=outerBolt+.006;
export function profile(x,z) {
  const nose = x > 0;
  const bend = Math.max(0, (Math.abs(x)-kickStart)/((nose ? .415 : .390)-kickStart));
  return (nose ? .052 : .039)*bend**1.55 + .006*(z/railWidth)**2*(1-bend);
}

export function halfWidth(x) {
  const r = Math.max(0,(Math.abs(x-.0125)-.285)/.1175);
  return railWidth*Math.sqrt(Math.max(0,1-r*r));
}

// Wheel and rounded wood probes, in the same frame as the air panels.
// The C solver pivots each wheel pair about its axle as the trucks steer.
export function contactHull(buffer) {
  let i=0;
  for (const x of [axleX,-axleX]) for (const z of [.076,-.076]) {
    buffer.set([x,-.037,z,.027],i);
    i+=4;
  }
  for (const x of [.415,-.390,kickStart,-kickStart,.33,-.30,.392,-.367]) {
    const width=x===.415 || x===-.390 ? 0 : halfWidth(x);
    const y=.018+profile(x,width);
    buffer.set([x,y,width,.006],i);
    i+=4;
    if (width) {
      buffer.set([x,y,-width,.006],i);
      i+=4;
    }
  }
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
