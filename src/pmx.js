import * as T from 'three/webgpu';
import { attribute, cameraProjectionMatrix, lightTargetDirection, mix, modelViewMatrix,
  modelViewProjection, normalLocal, normalViewGeometry, positionLocal, screenDPR, screenSize,
  smoothstep, texture, vec3, vec4 } from 'three/tsl';
import { MMDParser } from '@noname0310/mmd-parser';
import { height } from './anthropometry.js';
import { studioShading } from './shading.js';

const root='/.skater/';
// Sole to crown in the bind pose, excluding hair and head ornaments.
const unit=height/20.04432;

async function materials({materials,textures},{mesh,bones},safetyPants,key) {
  // Packed masks store independent RGB data even where A is zero.
  // Decode straight from the PNG without a premultiplied image round trip.
  const loader=new T.ImageBitmapLoader().setPath(root);
  const maps=new Map();
  function load(path,color=false) {
    if (!maps.has(path)) maps.set(path,loader.loadAsync(path).then(image=>{
      const map=new T.Texture(image);
      if (color) {
        map.colorSpace=T.SRGBColorSpace;
        map.wrapS=map.wrapT=T.RepeatWrapping;
      }
      map.flipY=false;
      map.needsUpdate=true;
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
    // The PMX preview flattens the fringe coverage and skin occlusion
    // channels. Their original D maps have the same RGB plus this data.
    const hair=m.name==='发';
    const original=hair || m.name==='肌' || m.name==='面';
    const [map,colorNode]=shaded ? await Promise.all([
      load(original ? textures[m.textureIndex].replace('textures/','other tex/') : textures[m.textureIndex],true),shade(m.name)
    ]) : [null,null];
    // Alpha-to-coverage keeps the overlapping locks depth-sorted without
    // sending the lit color shader through its own shadow pass.
    const material=new T.MeshBasicNodeMaterial({name:m.name,map,color:new T.Color(r,g,b),
      side:m.flag&1 ? T.DoubleSide : T.FrontSide,visible:opacity>0,
      opacity,transparent:opacity<1,depthWrite:opacity===1});
    material.colorNode=colorNode;
    if (hair) {
      // Let a hint of the brow show through the fringe, not the full
      // cheek through a transparent lock. Ink must use the same coverage.
      material.alphaToCoverage=true;
      material.opacityNode=mix(.75,1,smoothstep(.16,.72,texture(map).a));
    }
    if (m.name==='发影' || m.name==='目影') {
      const layer=m.name==='发影' ? 'hairshadow' : 'eyeshadow';
      const mask=await load(`other tex/T_actor_common_${layer}_01_M.png`);
      material.opacityNode=texture(mask).r.mul(opacity);
    }
    // The correction is in posed mesh space, after PMX skinning.
    if (m.name==='Cloth1' || m.name==='Cloth1Alpha' || m.name==='肌') {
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
  geometry.setAttribute('drape',new T.BufferAttribute(new Float32Array(n*3),3).setUsage(T.DynamicDrawUsage));
  geometry.scale(unit,unit,unit);
  return geometry;
}

// Each lock is split into UV islands with different normals on its front
// and back. Extruding those separately opens cracks down the length of the
// lock. Join directions at coincident vertices only for the ink shell.
function inkGeometry(source,hair) {
  const geometry=new T.BufferGeometry();
  geometry.setIndex(source.index);
  geometry.groups=source.groups;
  const {position,normal}=source.attributes;
  const joined=normal.clone();
  geometry.attributes={...source.attributes,normal:joined};
  const seams=new Map(), vertices=new Map();
  const p=new T.Vector3();
  for (let j=hair.start;j<hair.start+hair.count;j++) {
    const i=source.index.getX(j);
    if (vertices.has(i)) continue;
    p.fromBufferAttribute(position,i).multiplyScalar(1e5).round();
    const key=`${p.x},${p.y},${p.z}`;
    let axis=seams.get(key);
    if (!axis) seams.set(key,axis=new T.Vector3());
    axis.add(p.fromBufferAttribute(normal,i));
    vertices.set(i,axis);
  }
  for (const [i,axis] of vertices) {
    if (axis.lengthSq()>.0001) joined.setXYZ(i,axis.x,axis.y,axis.z);
  }
  return geometry;
}

function outline(mesh,materials,key) {
  const normal=modelViewMatrix.mul(vec4(normalLocal,0)).xyz.normalize();
  const pixel=screenDPR.mul(2).div(screenSize);
  const light=lightTargetDirection(key);
  const ink=materials.map((m,i)=>{
    if (!(m.flag&16) || m.diffuse[3]!==1) return;
    const color=new T.Color().fromArray(m.edgeColor).convertSRGBToLinear();
    const material=new T.MeshBasicNodeMaterial({color,side:T.BackSide});
    material.positionNode=mesh.material[i].positionNode;
    // The separation between the fringe and the next lock is often
    // sub-millimetre. A cloth-sized depth bias erases the inner lines.
    const hair=m.name==='发';
    const recess=cameraProjectionMatrix.mul(vec4(0,0,hair ? -.00016 : -.004,0)).z;
    const offset=normal.xy.mul(pixel).mul((hair ? 1.05 : 1.6)*m.edgeSize);
    if (hair) {
      const tint=texture(mesh.material[i].map);
      const lit=normalViewGeometry.dot(light).mul(.5).add(.5);
      material.alphaToCoverage=true;
      material.opacityNode=mesh.material[i].opacityNode;
      material.colorNode=vec4(tint.rgb.mul(mix(vec3(.022,.038,.044),vec3(.19,.21,.16),lit)),1);
    }
    material.vertexNode=modelViewProjection.add(vec4(offset,recess,0));
    return material;
  });
  const hair=mesh.geometry.groups[materials.findIndex(m=>m.name==='发')];
  const hull=new T.SkinnedMesh(inkGeometry(mesh.geometry,hair),ink);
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
  // PMX stores no tangents. Skin the bind-pose UV basis with the locks
  // instead of reconstructing a different strand direction per triangle.
  mesh.geometry.computeTangents();
  mesh.castShadow=true;
  outline(mesh,pmx.materials,key);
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
