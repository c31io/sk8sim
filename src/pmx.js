import * as T from 'three/webgpu';
import { attribute, materialColor, mix, normalView, normalWorld, positionGeometry, positionLocal, positionViewDirection, smoothstep, vec3, vec4 } from 'three/tsl';
import { MMDParser } from '@noname0310/mmd-parser';
import { height } from './anthropometry.js';

const root='/.skater/';
// Sole to crown in the bind pose, excluding hair and head ornaments.
const unit=height/20.04432;

// Studio reference: https://studio.warfarin.wiki/char?id=chr_0036_jsspsi
// A broad two-tone key, soft face fill and a narrow, lit rim. Keep the
// board's physical lighting independent of the operator's shading.
function shade(name,safetyPants) {
  const face=name==='面' || name.startsWith('目') || name==='睫眉' || name==='口内';
  const hair=name==='发';
  const key=normalWorld.y.mul(.7).add(normalView.dot(vec3(-.36,.24,.48)));
  const light=smoothstep(-.09,.09,key);
  const shadow=face ? vec3(.88,.75,.77) : hair ? vec3(.48,.64,.64) : vec3(.48,.51,.62);
  // Use bind height, not posed height, so the teal ends don't change
  // color when lifted by a jump.
  const tint=hair ? mix(vec3(.24,.54,.56),vec3(1),smoothstep(.72,1.45,positionGeometry.y)) : vec3(1);
  let base=materialColor;
  if (name==='肌' || name==='Cloth1') {
    // Fitted shorts span the thigh skin and the sewn-in hip panel.
    // Cut the cuffs in the bind pose so they stay put in a deep tuck.
    const y=positionGeometry.y;
    const covered=safetyPants.and(attribute('shorts','float').greaterThan(.5))
      .and(y.greaterThanEqual(.69)).and(y.lessThan(.95));
    const trim=smoothstep(.695,.697,y).sub(smoothstep(.703,.705,y));
    const fabric=mix(vec3(.78,.90,.89),vec3(.30,.60,.56),trim);
    base=covered.select(vec4(fabric,1),materialColor);
  }
  const lit=base.rgb.mul(tint).mul(mix(shadow,vec3(1.08,1.055,1.015),light));
  const facing=normalView.dot(positionViewDirection).abs();
  const edge=smoothstep(.035,.21,facing);
  const rim=smoothstep(.55,.84,facing.oneMinus()).mul(smoothstep(.25,.85,key));
  const color=lit.mul(mix(face ? .8 : .39,1,edge)).add(vec3(.9,1,.93).mul(rim).mul(hair ? .23 : .085));
  return vec4(color,base.a);
}

async function materials({materials,textures},geometry,safetyPants) {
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
    const material=new T.MeshBasicNodeMaterial(params);
    if (shaded) material.colorNode=shade(m.name,safetyPants);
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

export async function loadSkin(safetyPants) {
  const response=await fetch(root+'祀.pmx');
  if (response.status===404 || response.headers.get('content-type')?.includes('text/html')) {
    throw Object.assign(new Error('Missing local model'),{code:'MODEL_MISSING'});
  }
  if (!response.ok) throw new Error(`PMX request failed (${response.status})`);
  const pmx=MMDParser.parsePmx(await response.arrayBuffer(),true);
  const geometry=skin(pmx);
  const mesh=new T.SkinnedMesh(geometry,await materials(pmx,geometry,safetyPants));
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
