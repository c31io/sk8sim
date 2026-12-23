import * as T from 'three/webgpu';
import { attribute, positionLocal } from 'three/tsl';
import { MMDParser } from '@noname0310/mmd-parser';
import { height } from './anthropometry.js';

const root='/.skater/';
// Sole to crown in the bind pose, excluding hair and head ornaments.
const unit=height/20.04432;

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
    const params={name:m.name,map,color:new T.Color(r,g,b),
      side:m.flag&1 ? T.DoubleSide : T.FrontSide,visible:opacity>0,
      opacity,transparent:opacity<1,depthWrite:opacity===1,alphaTest:.05};
    if (m.name!=='Cloth1' && m.name!=='Cloth1Alpha') return new T.MeshLambertMaterial(params);
    // The correction is in posed mesh space, after PMX skinning.
    const fabric=new T.MeshLambertNodeMaterial(params);
    fabric.positionNode=positionLocal.add(attribute('drape','vec3'));
    return fabric;
  }));
}

export function skin({vertices,faces}) {
  const n=vertices.length, geometry=new T.BufferGeometry();
  const positions=new Float32Array(n*3), normals=new Float32Array(n*3), uv=new Float32Array(n*2);
  const indices=new Uint16Array(n*4), weights=new Float32Array(n*4);
  for (let i=0;i<n;i++) {
    const v=vertices[i];
    positions.set(v.position,3*i);
    normals.set(v.normal,3*i);
    uv.set(v.uv,2*i);
    for (let j=0;j<v.skinIndices.length;j++) indices[4*i+j]=Math.max(0,v.skinIndices[j]);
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

export async function loadSkin() {
  const response=await fetch(root+'祀.pmx');
  if (response.status===404 || response.headers.get('content-type')?.includes('text/html')) {
    throw Object.assign(new Error('Missing local model'),{code:'MODEL_MISSING'});
  }
  if (!response.ok) throw new Error(`PMX request failed (${response.status})`);
  const pmx=MMDParser.parsePmx(await response.arrayBuffer(),true);
  const geometry=skin(pmx);
  const mesh=new T.SkinnedMesh(geometry,await materials(pmx,geometry));
  return bindSkeleton(pmx,mesh);
}

export function bindSkeleton(pmx,mesh) {
  const bind=new Map(pmx.bones.map(b=>[b.name,new T.Vector3().fromArray(b.position).multiplyScalar(unit)]));
  // PMX pivots are absolute. Keep the full index space, including twist,
  // deformation and cloth joints, and convert to local bind offsets once.
  const joints=pmx.bones.map(({name,parentIndex})=>{
    const bone=new T.Bone();
    bone.name=name;
    bone.position.copy(bind.get(name));
    if (parentIndex>=0) bone.position.sub(bind.get(pmx.bones[parentIndex].name));
    return bone;
  });
  pmx.bones.forEach(({parentIndex},i)=>(parentIndex<0 ? mesh : joints[parentIndex]).add(joints[i]));
  mesh.bind(new T.Skeleton(joints));
  // A rest-pose bounding sphere does not follow the moving skater.
  mesh.frustumCulled=false;
  return {mesh,bind,bones:new Map(joints.map(j=>[j.name,j]))};
}
