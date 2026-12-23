import assert from 'node:assert/strict';
import { Box3, Ray, Vector3 } from 'three/webgpu';

// Follow the actual PMX triangles, including the sheer overlay. Only
// compare disconnected pieces; a shared edge is a seam, not a crossing.
export function dressGeometry(panels,position,cloth) {
  const roots=new Map(), seams=new Map();
  function root(v) {
    while (roots.has(v)) v=roots.get(v);
    return v;
  }
  function join(a,b) {
    a=root(a); b=root(b);
    if (a!==b) roots.set(b,a);
  }
  for (const [id,v] of cloth) {
    const key=v.fromBufferAttribute(position,id).toArray().map(x=>x.toFixed(4)).join(',');
    if (seams.has(key)) join(seams.get(key),v);
    else seams.set(key,v);
  }
  for (const [a,b,c] of panels) { join(a,b); join(a,c); }
  const pieces=new Map();
  for (const panel of panels) {
    const id=root(panel[0]);
    if (!pieces.has(id)) pieces.set(id,[]);
    pieces.get(id).push(panel);
  }
  assert.ok(pieces.size>=3,'separate lining, insert and outer skirt');

  // Split in bind space once, refit in posed space before each query.
  function tree(faces) {
    const box=new Box3();
    if (faces.length===1) return {box,face:faces[0]};
    for (const face of faces) for (const v of face) box.expandByPoint(v);
    const size=box.getSize(new Vector3());
    const axis=size.x>size.y ? (size.x>size.z ? 'x' : 'z') : (size.y>size.z ? 'y' : 'z');
    faces.sort((a,b)=>a[0][axis]-b[0][axis]);
    const mid=faces.length>>1;
    return {box,left:tree(faces.slice(0,mid)),right:tree(faces.slice(mid))};
  }
  function refit(node) {
    if (node.face) return node.box.setFromPoints(node.face);
    return node.box.copy(refit(node.left)).union(refit(node.right));
  }
  const ray=new Ray(), hit=new Vector3();
  function crosses(face,[a,b,c]) {
    for (let i=0;i<3;i++) {
      const p=face[i],q=face[(i+1)%3];
      ray.origin.copy(p);
      ray.direction.subVectors(q,p);
      if (ray.intersectTriangle(a,b,c,false,hit) && hit.distanceToSquared(p)<p.distanceToSquared(q)) return true;
    }
    return false;
  }
  const ids=new Map([...cloth].map(([i,p])=>[p,i]));
  function check(a,b,label) {
    if (!a.box.intersectsBox(b.box)) return;
    if (a.face && b.face) {
      if (crosses(a.face,b.face) || crosses(b.face,a.face)) assert.fail(
        `${label}: intersecting dress triangles ${a.face.map(v=>ids.get(v))} and ${b.face.map(v=>ids.get(v))}`);
    } else if (a.face || !b.face && b.box.max.x-b.box.min.x>a.box.max.x-a.box.min.x) {
      check(a,b.left,label); check(a,b.right,label);
    } else {
      check(a.left,b,label); check(a.right,b,label);
    }
  }
  const trees=Array.from(pieces.values(),tree);
  return label=>{
    for (let i=0;i<trees.length;i++) {
      refit(trees[i]);
      for (let j=0;j<i;j++) check(trees[i],trees[j],label);
    }
  };
}
