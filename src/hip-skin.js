import { MathUtils, Quaternion, Vector3 } from 'three/webgpu';

// Work in the pelvis frame. The skin and fitted fabric share the same
// deformation, including at UV cuts and where the two materials meet.
export function hipSurface(mesh,hipCenter,legs) {
  const {position,shorts,skinIndex,skinWeight,drape}=mesh.geometry.attributes;
  const bones=mesh.skeleton.bones, left=legs[0].hip, right=legs[1].hip;
  const width=left.position.x-right.position.x, waist=-left.position.y;
  const l=new Vector3(left.position.x,0,0), r=new Vector3(right.position.x,0,0);
  const sections=legs.map(({hip},i)=>({pivot:i ? r : l,q:hip.quaternion,inside:new Vector3(),curvature2:0}));
  const nodes=[], samples=[], welded=new Map(), vertices=new Map();
  const faces=[], edges=[], linked=new Set();
  const delta=new Vector3(), other=new Vector3(), turn=new Quaternion();

  function node(i) {
    if (vertices.has(i)) return vertices.get(i);
    const rest=new Vector3().fromBufferAttribute(position,i).sub(hipCenter);
    const key=`${rest.x.toFixed(5)},${rest.y.toFixed(5)},${rest.z.toFixed(5)}`;
    let n=welded.get(key);
    if (!n) {
      // Transport a cross section by a rotation, not by interpolating its
      // skinned endpoints. From the waist to one hip span down the thigh,
      // the common pelvic section splits into two independent leg sections.
      // Uniform angular rate minimizes peak strain on the inside of a tuck.
      const bend=MathUtils.clamp((waist-rest.y)/(waist+width),0,1);
      const span=width*(1-bend);
      const side=span ? MathUtils.smoothstep(rest.x,-span,span) : +(rest.x>0);
      n={id:nodes.length,rest,p:rest.clone(),side,bend,mobility:4*bend*(1-bend)};
      nodes.push(n);
      welded.set(key,n);
    }
    vertices.set(i,n);
    return n;
  }

  for (let i=0;i<position.count;i++) {
    if (!shorts.getX(i) || position.getY(i)<=hipCenter.y-width) continue;
    let a=0,b=0,pelvis=0;
    for (let j=0;j<4;j++) {
      const bone=bones[skinIndex.getComponent(i,j)], weight=skinWeight.getComponent(i,j);
      if (bone===left) a+=weight;
      else if (bone===right) b+=weight;
      else if (bone===left.parent) pelvis+=weight;
    }
    if (!a && !b && position.getY(i)>=hipCenter.y+waist) continue;
    const n=node(i);
    samples.push({i,n,weight:a+b+pelvis,
      a:a && n.rest.clone().sub(l).multiplyScalar(a),b:b && n.rest.clone().sub(r).multiplyScalar(b)});
  }
  const range={start:3*samples[0].i,count:3*(samples.at(-1).i-samples[0].i+1)};

  // Signed tetrahedra about the pelvis center (the common 1/6 cancels).
  // Include a rigid ring at either end. The waist closes to the origin;
  // each open leg must close to its own pivot, not the opposite thigh.
  let volume=0;
  function face(a,b,c,mobility) {
    volume+=a.dot(delta.crossVectors(b,c));
    faces.push({a,b,c,mobility});
  }
  function link(a,b) {
    if (a===b) return;
    if (a.bend===1 && b.bend===1) face(b.p,a.p,a.side ? l : r,0);
    if (!a.mobility && !b.mobility) return;
    const key=Math.min(a.id,b.id)*position.count+Math.max(a.id,b.id);
    if (linked.has(key)) return;
    linked.add(key);
    edges.push({a,b,limit:4*a.rest.distanceToSquared(b.rest)});
  }
  const index=mesh.geometry.index.array;
  for (let i=0;i<index.length;i+=3) {
    const u=index[i],v=index[i+1],w=index[i+2];
    if (!vertices.get(u)?.mobility && !vertices.get(v)?.mobility && !vertices.get(w)?.mobility) continue;
    const a=node(u),b=node(v),c=node(w);
    face(a.p,b.p,c.p,a.mobility+b.mobility+c.mobility);
    link(a,b); link(b,c); link(c,a);
  }

  function rotate(p,{rest,bend,mobility},{pivot,q,inside,curvature2}) {
    p.subVectors(rest,pivot);
    // An inner arc folds back on itself as radius * curvature approaches
    // one. Compress toward the bend axis with a smooth radius limit; the
    // volume solve below redistributes that tissue over the whole shell.
    const d=p.dot(inside);
    if (d>0) p.addScaledVector(inside,d*(1/Math.sqrt(1+mobility*curvature2*d*d)-1));
    p.applyQuaternion(turn.identity().slerp(q,bend)).add(pivot);
  }

  return pelvis=>{
    for (const section of sections) {
      const {q,inside}=section;
      // The component of the rotation axis perpendicular to the bind
      // thigh determines swing. Axial twist alone must not compress it.
      inside.set(q.z,0,-q.x);
      const swing=2*Math.asin(Math.min(1,inside.length()));
      section.curvature2=(swing/(waist+width))**2;
      inside.normalize();
      if (q.w<0) inside.negate();
    }
    for (const n of nodes) {
      const {p,side}=n;
      if (side) rotate(p,n,sections[0]);
      if (side<1) {
        rotate(other,n,sections[1]);
        if (side) p.lerp(other,1-side);
        else p.copy(other);
      }
    }
    // Spread excess tension across the sewn surface when the legs splay.
    // Limit extension to twice the bind length; allow compression in folds.
    for (let pass=0;pass<4;pass++) {
      let taut=false;
      for (const {a,b,limit} of edges) {
        const d2=delta.subVectors(a.p,b.p).lengthSq();
        if (d2<=limit) continue;
        delta.multiplyScalar(.5*(1-Math.sqrt(limit/d2)));
        if (a.mobility) a.p.sub(delta);
        if (b.mobility) b.p.add(delta);
        taut=true;
      }
      if (!taut) break;
    }
    // Restore displaced volume without moving either attachment. Scaling
    // each point by 1 + pressure * mobility multiplies a tetrahedron by
    // the product of its three scales, giving this analytic derivative.
    for (let pass=0;pass<2;pass++) {
      let current=0,slope=0;
      for (const {a,b,c,mobility} of faces) {
        const v=a.dot(delta.crossVectors(b,c));
        current+=v;
        slope+=v*mobility;
      }
      const pressure=(volume-current)/slope;
      for (const {p,mobility} of nodes) p.multiplyScalar(1+pressure*mobility);
    }
    legs[0].depth=legs[1].depth=0;
    for (const {i,n,weight,a,b} of samples) {
      const {rest,p,side}=n;
      const leg=legs[side>.5 ? 0 : 1];
      leg.depth=Math.max(leg.depth,-p.z);
      // Replace only the hip/pelvis part of the PMX blend. Removing the
      // two weighted rotations leaves the original spine motion intact.
      delta.subVectors(p,rest).multiplyScalar(weight);
      if (a) delta.add(a).sub(other.copy(a).applyQuaternion(left.quaternion));
      if (b) delta.add(b).sub(other.copy(b).applyQuaternion(right.quaternion));
      delta.applyQuaternion(pelvis);
      drape.setXYZ(i,delta.x,delta.y,delta.z);
    }
    drape.updateRanges.push(range);
  };
}
