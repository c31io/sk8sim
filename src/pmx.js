import * as T from 'three/webgpu';
import { MMDParser } from '@noname0310/mmd-parser';

const root='/.skater/';
// Match the bind-pose thigh (4.88 PMX units) to the 42 cm femur.
const unit=.42/4.88;

async function materials({materials,textures},geometry) {
  const loader=new T.TextureLoader().setPath(root);
  const maps=new Map();
  let start=0;
  return Promise.all(materials.map(async (m,i)=>{
    const count=3*m.faceCount;
    geometry.addGroup(start,count,i);
    start+=count;
    const [r,g,b,opacity]=m.diffuse;
    // The neutral expression has a hidden decal. The hair shadow is
    // untextured black (its normal-map entry isn't a diffuse texture).
    const shaded=r+g+b>0 && opacity>0 && m.textureIndex>=0;
    let map=null;
    if (shaded) {
      const path=textures[m.textureIndex];
      if (!maps.has(path)) maps.set(path,loader.loadAsync(path));
      map=await maps.get(path);
      map.colorSpace=T.SRGBColorSpace;
      map.flipY=false;
      map.wrapS=map.wrapT=T.RepeatWrapping;
    }
    return new T.MeshLambertMaterial({name:m.name,map,color:new T.Color(r,g,b),
      side:m.flag&1 ? T.DoubleSide : T.FrontSide,visible:opacity>0,
      opacity,transparent:opacity<1,depthWrite:opacity===1,alphaTest:.05});
  }));
}

// The simulation drives world-space joints directly. Collapse the PMX IK,
// twist and decoration chains to their nearest animated ancestor, retaining
// the vertex weights and bind offsets without running a second IK solver.
function skin(pmx,joints) {
  const {vertices,faces,bones}=pmx;
  const drivers=new Map(joints.map((joint,i)=>[joint.name,i]));
  const index=bones.map(b=>{
    while (b && !drivers.has(b.name)) b=bones[b.parentIndex];
    return b ? drivers.get(b.name) : 0;
  });
  const n=vertices.length, geometry=new T.BufferGeometry();
  const positions=new Float32Array(n*3), normals=new Float32Array(n*3), uv=new Float32Array(n*2);
  const indices=new Uint16Array(n*4), weights=new Float32Array(n*4);
  for (let i=0;i<n;i++) {
    const v=vertices[i];
    positions.set(v.position,3*i);
    normals.set(v.normal,3*i);
    uv.set(v.uv,2*i);
    for (let j=0;j<v.skinIndices.length;j++) indices[4*i+j]=index[v.skinIndices[j]];
    weights.set(v.skinWeights,4*i);
  }
  const triangles=new Uint16Array(3*faces.length);
  for (let i=0;i<faces.length;i++) triangles.set(faces[i].indices,3*i);
  geometry.setIndex(new T.BufferAttribute(triangles,1));
  geometry.setAttribute('position',new T.BufferAttribute(positions,3));
  geometry.setAttribute('normal',new T.BufferAttribute(normals,3));
  geometry.setAttribute('uv',new T.BufferAttribute(uv,2));
  geometry.setAttribute('skinIndex',new T.BufferAttribute(indices,4));
  geometry.setAttribute('skinWeight',new T.BufferAttribute(weights,4));
  geometry.scale(unit,unit,unit);
  return geometry;
}

export async function loadSkin(names) {
  const response=await fetch(root+'祀.pmx');
  if (response.status===404 || response.headers.get('content-type')?.includes('text/html')) {
    throw Object.assign(new Error('Missing local model'),{code:'MODEL_MISSING'});
  }
  if (!response.ok) throw new Error(`PMX request failed (${response.status})`);
  const pmx=MMDParser.parsePmx(await response.arrayBuffer(),true);
  const bind=new Map(pmx.bones.map(b=>[b.name,new T.Vector3().fromArray(b.position).multiplyScalar(unit)]));
  const joints=names.map(name=>{
    const bone=new T.Bone();
    bone.name=name;
    bone.position.copy(bind.get(name));
    return bone;
  });
  const geometry=skin(pmx,joints);
  const mesh=new T.SkinnedMesh(geometry,await materials(pmx,geometry));
  mesh.add(...joints);
  mesh.bind(new T.Skeleton(joints));
  // A rest-pose bounding sphere does not follow the moving skater.
  mesh.frustumCulled=false;
  return {mesh,bind,bones:new Map(joints.map(j=>[j.name,j]))};
}
