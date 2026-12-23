import assert from 'node:assert/strict';
import { Vector3 } from 'three/webgpu';

// Cut a closed ring in the bind mesh and follow the same material points
// through the bend. A fixed world-space slice can include the opposite leg.
function thighSection(rig,triangles,side,depth) {
  const hip=rig.bind.get(side+'足D'), y=hip.y-depth;
  const segments=[];
  for (const triangle of triangles) {
    if (triangle.some(p=>p.x*hip.x<0)) continue;
    const segment=[];
    for (let j=0;j<3;j++) {
      const a=triangle[j], b=triangle[(j+1)%3];
      if ((a.y<y)===(b.y<y)) continue;
      // Preserve face winding so folded-back portions cancel.
      segment[a.y<y ? 1 : 0]={a,b,t:(y-a.y)/(b.y-a.y)};
    }
    if (segment.length) segments.push(segment);
  }
  const area=new Vector3(), p=new Vector3(), q=new Vector3();
  function measure(center) {
    area.set(0,0,0);
    for (const [start,end] of segments) {
      p.lerpVectors(start.a,start.b,start.t).sub(center);
      q.lerpVectors(end.a,end.b,end.t).sub(center);
      area.add(p.cross(q));
    }
    return area.length()/2;
  }
  const rest=measure(hip);
  assert.ok(rest>0,`${side} thigh section at ${depth} m`);
  const pivot=rig.bones.get(side+'足D'), knee=rig.bones.get(side+'ひざD');
  const center=new Vector3(), axis=new Vector3();
  return label=>{
    center.setFromMatrixPosition(pivot.matrixWorld);
    axis.setFromMatrixPosition(knee.matrixWorld).sub(center);
    // Use the area vector's magnitude: the crease tilts relative to the
    // femur during flexion. Its winding must still face back up the thigh.
    const ratio=measure(center)/rest;
    if (!(area.dot(axis)<0)) assert.fail(`${label}: ${side} thigh section at ${depth} m inverted`);
    if (!(ratio>.75 && ratio<1.25)) assert.fail(
      `${label}: ${side} thigh section ${depth} m below hip retained ${(ratio*100).toFixed(1)}% of bind area`);
  };
}

export function hipGeometry(rig,pmx) {
  const {mesh}=rig, {position,shorts,drape}=mesh.geometry.attributes;
  const hipY=rig.bind.get('左足D').y;
  const patch=new Map();
  for (let i=0;i<position.count;i++) {
    const y=position.getY(i)-hipY;
    if (shorts.getX(i) && y>-.14 && y<.02) patch.set(i,new Vector3().fromBufferAttribute(position,i));
  }
  const triangles=[], edges=[], seen=new Set();
  for (const {indices} of pmx.faces) {
    if (indices.every(i=>patch.has(i))) triangles.push(indices.map(i=>patch.get(i)));
    for (let j=0;j<3;j++) {
      const i=indices[j], k=indices[(j+1)%3];
      const a=patch.get(i), b=patch.get(k);
      if (!a || !b) continue;
      const key=Math.min(i,k)*position.count+Math.max(i,k);
      if (seen.has(key)) continue;
      seen.add(key);
      const length=a.distanceTo(b);
      // Allow a small absolute displacement on short edges at the seam.
      edges.push({i,k,a,b,length,limit:(3*length+.004)**2});
    }
  }
  const sections=['左','右'].flatMap(side=>[.085,.11].map(depth=>thighSection(rig,triangles,side,depth)));
  const offset=new Vector3();
  return function check(label) {
    for (const [i,v] of patch) {
      mesh.applyBoneTransform(i,v.fromBufferAttribute(position,i));
      v.add(offset.fromBufferAttribute(drape,i));
    }
    for (const {i,k,a,b,length,limit} of edges) {
      if (!(a.distanceToSquared(b)<limit)) assert.fail(
        `${label}: fitted hip edge ${i}–${k} stretched from ${length} to ${a.distanceTo(b)} m`);
    }
    for (const section of sections) section(label);
  };
}
