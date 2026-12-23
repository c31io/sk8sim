import * as T from 'three/webgpu';
import { attribute, cameraProjectionMatrix, modelViewMatrix, modelViewProjection, normalLocal,
  positionLocal, screenDPR, screenSize, vec4 } from 'three/tsl';
import { MMDParser } from '@noname0310/mmd-parser';
import { height } from './anthropometry.js';
import { studioShading } from './shading.js';

const root='/.skater/';
// Sole to crown in the bind pose, excluding hair and head ornaments.
const unit=height/20.04432;

async function materials({materials,textures},{mesh,bones},safetyPants,key) {
  const loader=new T.TextureLoader().setPath(root);
  const maps=new Map();
  function load(path,color=false) {
    if (!maps.has(path)) maps.set(path,loader.loadAsync(path).then(map=>{
      if (color) map.colorSpace=T.SRGBColorSpace;
      map.flipY=false;
      if (color) map.wrapS=map.wrapT=T.RepeatWrapping;
      return map;
    }));
    return maps.get(path);
  }
  const shade=studioShading(load,bones.get('頭'),safetyPants,key);
  let start=0;
  return Promise.all(materials.map(async (m,i)=>{
    const count=3*m.faceCount;
    mesh.geometry.addGroup(start,count,i);
    start+=count;
    const [r,g,b,opacity]=m.diffuse;
    // The neutral expression has a hidden decal. The hair shadow is
    // untextured black (its normal-map entry isn't a diffuse texture).
    const shaded=r+g+b>0 && opacity>0 && m.textureIndex>=0;
    const [map,colorNode]=shaded ? await Promise.all([
      load(textures[m.textureIndex],true),shade(m.name)
    ]) : [null,null];
    // The visible PMX diffuse maps have no cutouts. Keep the color
    // shader out of the depth-only pass that supplies its own shadows.
    const material=new T.MeshBasicNodeMaterial({name:m.name,map,color:new T.Color(r,g,b),
      side:m.flag&1 ? T.DoubleSide : T.FrontSide,visible:opacity>0,
      opacity,transparent:opacity<1,depthWrite:opacity===1});
    material.colorNode=colorNode;
    // The correction is in posed mesh space, after PMX skinning.
    if (m.name==='Cloth1' || m.name==='Cloth1Alpha') {
      material.positionNode=positionLocal.add(attribute('drape','vec3'));
    }
    return material;
  }));
}

export function skin({vertices,faces,bones}) {
  const n=vertices.length, geometry=new T.BufferGeometry();
  const positions=new Float32Array(n*3), normals=new Float32Array(n*3), uv=new Float32Array(n*2);
  const indices=new Uint16Array(n*4), weights=new Float32Array(n*4);
  // The dress shares Cloth1 with the hip panel but has its own bones.
  const fitted=bones.map(b=>b.name==='下半身' || b.name==='左足D' || b.name==='右足D');
  const shorts=new Float32Array(n);
  for (let i=0;i<n;i++) {
    const v=vertices[i];
    positions.set(v.position,3*i);
    normals.set(v.normal,3*i);
    uv.set(v.uv,2*i);
    for (let j=0;j<v.skinIndices.length;j++) {
      const joint=v.skinIndices[j];
      indices[4*i+j]=Math.max(0,joint);
      if (v.skinWeights[j]>0 && fitted[joint]) shorts[i]=1;
    }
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
  geometry.setAttribute('shorts',new T.BufferAttribute(shorts,1));
  geometry.scale(unit,unit,unit);
  return geometry;
}

// An inverted hull draws ink outside the silhouette, including where a
// limb overlaps the torso. The PMX edge flag omits eye and mouth detail.
function outline(mesh,materials) {
  const normal=modelViewMatrix.mul(vec4(normalLocal,0)).xyz.normalize();
  const pixel=screenDPR.mul(2).div(screenSize);
  // Recess the shell slightly so the backs of thin, double-sided panels
  // don't paint over their own surface. This camera is orthographic.
  const recess=cameraProjectionMatrix.mul(vec4(0,0,-.004,0)).z;
  const ink=materials.map((m,i)=>{
    if (!(m.flag&16) || m.diffuse[3]!==1) return;
    const color=new T.Color().fromArray(m.edgeColor).convertSRGBToLinear();
    const material=new T.MeshBasicNodeMaterial({color,side:T.BackSide});
    material.positionNode=mesh.material[i].positionNode;
    const offset=normal.xy.mul(pixel).mul(2*m.edgeSize);
    material.vertexNode=modelViewProjection.add(vec4(offset,recess,0));
    return material;
  });
  const hull=new T.SkinnedMesh(mesh.geometry,ink);
  hull.bind(mesh.skeleton,mesh.bindMatrix);
  hull.frustumCulled=false;
  mesh.add(hull);
}

export async function loadSkin(safetyPants,key) {
  const response=await fetch(root+'祀.pmx');
  if (response.status===404 || response.headers.get('content-type')?.includes('text/html')) {
    throw Object.assign(new Error('Missing local model'),{code:'MODEL_MISSING'});
  }
  if (!response.ok) throw new Error(`PMX request failed (${response.status})`);
  const pmx=MMDParser.parsePmx(await response.arrayBuffer(),true);
  const mesh=new T.SkinnedMesh(skin(pmx),[]);
  const rig=bindSkeleton(pmx,mesh);
  mesh.material=await materials(pmx,rig,safetyPants,key);
  mesh.castShadow=true;
  outline(mesh,pmx.materials);
  return rig;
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
  const bones=new Map(joints.map(j=>[j.name,j]));
  // The hair bodies are centered halfway down their links, including
  // the final weighted joints with no child. Ignore PMX helper weights.
  const locks=[], hair=new Map();
  for (const {name,boneIndex,position} of pmx.rigidBodies) {
    if (!/^(?:[LMR]_hairE_jnt\d+|(?:[LMR]_hair[A-D]|strand[AB])_\d+_jnt)$/.test(name)) continue;
    const bone=joints[boneIndex];
    const end=new T.Vector3().fromArray(position).multiplyScalar(unit).sub(bind.get(name)).multiplyScalar(2);
    hair.set(bone,{bone,end});
  }
  for (const c of pmx.constraints) {
    const link=hair.get(bones.get(c.name));
    if (!link) continue;
    link.min=c.rotationLimitation1;
    link.max=c.rotationLimitation2;
  }
  for (const root of hair.keys()) {
    if (root.parent!==bones.get('頭')) continue;
    const long=root.name.includes('hairE');
    const links=[];
    // Only alternating joints carry the long hair's skin weights.
    for (let bone=root;bone;) {
      links.push(hair.get(bone));
      bone=bone.children.find(child=>hair.has(child));
      if (long && bone) bone=bone.children.find(child=>hair.has(child));
    }
    for (let i=0;i<links.length-1;i++) {
      links[i].end.subVectors(bind.get(links[i+1].bone.name),bind.get(links[i].bone.name));
    }
    locks.push({root,long,links});
  }
  return {mesh,bind,bones,locks};
}
