import { Vector3 } from 'three/webgpu';

// The authored dress has a continuous lining, a split over-skirt, a
// narrower front insert between them, and small trims. Find the pieces
// after welding UV cuts; vertex and material order don't define depth.
function pieces(particles,edges) {
  const links=particles.map(()=>[]);
  for (const {i,j} of edges) {
    links[i].push(j);
    links[j].push(i);
  }
  const groups=[];
  for (const seed of particles) {
    if (seed.piece) continue;
    const group=[seed];
    groups.push(group);
    seed.piece=group;
    for (const node of group) for (const i of links[node.id]) {
      const other=particles[i];
      if (other.piece) continue;
      other.piece=group;
      group.push(other);
    }
  }
  return groups.sort((a,b)=>b.length-a.length);
}

// Fit a local plane to the lining in material coordinates (around the
// waist, up the skirt). The least-squares coefficients depend only on
// the bind mesh. Each frame they give both the point and its tangents,
// even where two fabrics have different triangulations or seam cuts.
function bindPatch(node,lining) {
  const {rest,x,z}=node;
  const patch=[];
  let total=0,u=0,v=0;
  for (const base of lining) {
    const r=base.rest, d2=r.distanceToSquared(rest);
    if (d2>.1**2) continue;
    const w=Math.exp(-d2/(2*.033**2));
    const a=(r.x-rest.x)*z-(r.z-rest.z)*x, b=r.y-rest.y;
    total+=w; u+=w*a; v+=w*b;
    patch.push({point:base.p,depth:(rest.x-r.x)*x+(rest.z-r.z)*z,w,a,b});
  }
  u/=total; v/=total;
  let aa=0,ab=0,bb=0;
  for (const k of patch) {
    k.w/=total; k.a-=u; k.b-=v;
    aa+=k.w*k.a*k.a; ab+=k.w*k.a*k.b; bb+=k.w*k.b*k.b;
  }
  const det=aa*bb-ab*ab;
  let depth=0;
  for (const k of patch) {
    const {a,b,w}=k;
    k.a=w*(a*bb-b*ab)/det;
    k.b=w*(b*aa-a*ab)/det;
    k.w-=k.a*u+k.b*v;
    depth+=k.w*k.depth;
  }
  node.patch=patch;
  node.depth=Math.max(.005,depth);
  node.surface=new Vector3();
}

// Support over the posed fabric, not just bind neighbors: a folded hem
// can reach the waistband. Use a curved contact patch rather than a flat
// plane so a high point doesn't lift the entire panel. Normal distance
// falls off more slowly than tangential distance across the fold.
function support(layer,p,n,height) {
  // Measure normal separation from the current sheet, not the lining
  // buried below it. Otherwise a raised fold loses support as it rises.
  const base=height;
  for (let i=0;i<layer.length;i++) {
    const q=layer[i].surface;
    const x=q.x-p.x,y=q.y-p.y,z=q.z-p.z;
    const d=x*n.x+y*n.y+z*n.z;
    if (d+.009<=height) continue;
    const gap=d+.009-(x*x+y*y+z*z-d*d+.63*(d-base)*(d-base))/.22;
    if (gap>height) height=gap;
  }
  return height;
}

export function dressLayers(particles,edges) {
  const [lining,outer,insert,...trim]=pieces(particles,edges);
  const stack=[lining,insert,outer,trim.flat()];
  for (const node of particles) bindPatch(node,lining);
  const u=new Vector3(),v=new Vector3(),normal=new Vector3(),radial=new Vector3();
  function drape(side,forward,clearLegs,clearHands) {
    for (const layer of stack) for (const node of layer) {
      const {surface:p,patch,x,z}=node;
      p.set(0,0,0);
      if (layer===lining) {
        for (const k of patch) p.addScaledVector(k.point,k.w);
      } else {
        u.set(0,0,0); v.set(0,0,0);
        for (const k of patch) {
          p.addScaledVector(k.point,k.w);
          u.addScaledVector(k.point,k.a);
          v.addScaledVector(k.point,k.b);
        }
        // The tangent plane can turn over in a tight crease. Keep its
        // outward branch, turning upward over the front of the knees.
        normal.crossVectors(u,v).normalize();
        normal.y=Math.max(normal.y,-.1);
        radial.copy(side).multiplyScalar(x).addScaledVector(forward,z);
        radial.y=.32+.55*z+.3*Math.max(0,z);
        radial.normalize();
        // The side pleats double back most sharply; there the radial
        // direction is more reliable than the derivative across a fold.
        normal.addScaledVector(radial,Math.max(.5,1.2+Math.abs(x)-normal.dot(radial))).normalize();
        let h=support(lining,p,normal,node.depth);
        if (layer===outer) h=support(insert,p,normal,h)+.006;
        else if (layer!==insert) h=support(outer,p,normal,h)+.004;
        p.addScaledVector(normal,h);
      }
      clearLegs(p,.115);
    }
    // Compress the whole stack together. Flattening each sheet against
    // the same palm plane would bring the layers back into contact.
    for (const node of particles) clearHands(node.surface,true);
  }
  return {lining,edges:edges.filter(e=>particles[e.i].piece===lining),drape};
}
