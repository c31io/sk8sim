import * as T from 'three/webgpu';
import { attribute, bool, cameraProjectionMatrix, lightTargetDirection, luminance, mix, modelViewMatrix,
  modelViewProjection, normalLocal, normalViewGeometry, positionLocal, screenDPR, screenSize,
  smoothstep, texture, vec3, vec4 } from 'three/tsl';
import { height } from './anthropometry.js';
import { studioShading } from './shading.js';
import {rigUrl} from './rig-version.js';

const root='/.skater/';
// Sole to crown in the bind pose, excluding hair and head ornaments.
const unit=height/20.04432;

export async function dressMesh({materials,textures},{mesh,bones},safetyPants,key,readImage) {
  // Packed masks store independent RGB data even where A is zero.
  // Decode straight from the PNG without a premultiplied image round trip.
  const maps=new Map();
  function load(path,color=false) {
    if (!maps.has(path)) maps.set(path,readImage(path).then(image=>{
      const map=new T.Texture(image);
      if (color) {
        map.colorSpace=T.SRGBColorSpace;
        map.wrapS=map.wrapT=T.RepeatWrapping;
      } else if (/_R[DS]\.png$|_lut_D\.png$/.test(path)) {
        // Filtering across lighting curves blurs the highlight transitions.
        map.generateMipmaps=false;
        map.minFilter=T.LinearFilter;
      }
      map.flipY=false;
      map.needsUpdate=true;
      return map;
    }));
    return maps.get(path);
  }
  const shade=studioShading(load,bones.get('頭'),safetyPants,key);
  let start=0;
  const [surface,faceInk,clothInk,eyeMask]=await Promise.all([Promise.all(materials.map(makeMaterial)),
    load('other tex/T_actor_jsspsi_face_01_ST.png'),load('other tex/T_actor_jsspsi_cloth_01_ST.png'),
    load('other tex/T_actor_common_eyeshadow_01_M.png')]);
  mesh.material=surface;
  // PMX stores no tangents. Skin the bind-pose UV basis with the locks
  // instead of reconstructing a different strand direction per triangle.
  mesh.geometry.computeTangents();
  const hair=fringe(mesh,eyeMask);
  outline(mesh,materials,key,faceInk,clothInk,hair);

  async function makeMaterial(m,i) {
    const count=3*m.faceCount;
    mesh.geometry.addGroup(start,count,i);
    start+=count;
    if (m.name==='发影' || m.name==='目影') {
      const hair=m.name==='发影';
      const mask=await load(`other tex/T_actor_common_${hair ? 'hair' : 'eye'}shadow_01_M.png`);
      const tint=hair ? vec3(.489,.3977,.3667) : vec3(.0368,.0305,.0277);
      return faceShadow(m.name,skinPixel,texture(mask).r,tint);
    }
    const [r,g,b,opacity]=m.diffuse;
    // The neutral expression has a hidden decal.
    const shaded=r+g+b>0 && opacity>0 && m.textureIndex>=0;
    // Use the original albedo: preview maps discard alpha masks for
    // iris tint, skin occlusion, ornament reflections and fringe coverage.
    const [map,colorNode]=shaded ? await Promise.all([
      load(textures[m.textureIndex].replace('textures/','other tex/'),true),shade(m.name)
    ]) : [null,null];
    const sheer=m.name==='Cloth1Alpha', transparent=sheer || opacity<1;
    const material=new T.MeshBasicNodeMaterial({name:m.name,map,color:new T.Color(r,g,b),
      side:m.flag&1 ? T.DoubleSide : T.FrontSide,visible:opacity>0,
      opacity,transparent,depthWrite:!transparent});
    // Three evaluates transparent colorNode.a while writing the shadow
    // map. Keep light sampling in the camera pass; the map owns coverage.
    if (sheer) material.fragmentNode=vec4(colorNode.rgb,texture(map).a);
    else material.colorNode=colorNode;
    // The correction is in posed mesh space, after PMX skinning.
    if (m.name==='Cloth1' || m.name==='Cloth1Alpha' || m.name==='肌') {
      material.positionNode=positionLocal.add(attribute('drape','vec3'));
    }
    return material;
  }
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

function addLayer(mesh,geometry,material) {
  const layer=new T.SkinnedMesh(geometry,material);
  layer.bind(mesh.skeleton,mesh.bindMatrix);
  layer.frustumCulled=false;
  mesh.add(layer);
  return layer;
}

function groupLayer(mesh,group,material) {
  const geometry=new T.BufferGeometry();
  geometry.attributes=mesh.geometry.attributes;
  geometry.setIndex(mesh.geometry.index);
  geometry.setDrawRange(group.start,group.count);
  return addLayer(mesh,geometry,material);
}

// Only the foremost surface receives a decal. Replacing the stencil on
// depth pass clears it for a raised hand, the back of the head, etc.
const eyePixel=1, skinPixel=2;
const outsideEyes={stencilWrite:true,stencilRef:eyePixel,stencilFunc:T.NotEqualStencilFunc,
  stencilZPass:T.ZeroStencilOp};

function faceShadow(name,receiver,weight,tint) {
  const m=new T.MeshBasicNodeMaterial({name,transparent:true,depthWrite:false,
    blending:T.MultiplyBlending,premultipliedAlpha:true,stencilWrite:true,
    stencilRef:receiver,stencilFunc:T.EqualStencilFunc,stencilWriteMask:0});
  // Studio's constant tints after tone mapping, in linear framebuffer space.
  // These are painted gradients, not geometry that can itself cast shadows.
  m.fragmentNode=vec4(mix(vec3(1),tint,weight),1);
  m.maskShadowNode=bool(false);
  return m;
}

function fringe(mesh,eyeMask) {
  const {geometry,material}=mesh;
  const index=material.findIndex(m=>m.name==='发');
  const lid=geometry.groups[material.findIndex(m=>m.name==='目影')];
  const [hair]=geometry.groups.splice(index,1);
  geometry.groups.push(hair);
  const solid=material[index];
  for (const m of material) {
    if (m.transparent || m===solid) continue;
    m.stencilWrite=true;
    const eye=m.name.startsWith('目') || m.name==='睫眉';
    m.stencilRef=eye ? eyePixel : m.name==='面' ? skinPixel : 0;
    m.stencilZPass=T.ReplaceStencilOp;
  }
  Object.assign(solid,outsideEyes);

  // The same upper-lid mesh crosses both skin and iris. The PMX supplies
  // one gradient; the cool eye pass has a steeper falloff than the skin.
  const weight=smoothstep(.13,.68,texture(eyeMask).r);
  groupLayer(mesh,lid,faceShadow('目影',eyePixel,weight,vec3(.2335,.3039,.3454)));

  // Reuse the shaded hair and the original atlas alpha. A strict depth
  // test keeps hidden eyes hidden, including when orbiting behind Si.
  const blend=new T.MeshBasicNodeMaterial({map:solid.map,transparent:true,depthWrite:true,
    depthFunc:T.LessDepth,stencilWrite:true,stencilRef:eyePixel,stencilFunc:T.EqualStencilFunc,stencilWriteMask:0});
  blend.fragmentNode=vec4(solid.colorNode.rgb,texture(solid.map).a);
  groupLayer(mesh,hair,blend).renderOrder=1;
  return hair;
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

function outline(mesh,materials,key,faceInk,clothInk,hairGroup) {
  const normal=modelViewMatrix.mul(vec4(normalLocal,0)).xyz.normalize();
  const pixel=screenDPR.mul(2).div(screenSize);
  const light=lightTargetDirection(key);
  const ink=materials.map((m,i)=>{
    if (!(m.flag&16) || mesh.material[i].transparent) return;
    const material=new T.MeshBasicNodeMaterial({side:T.BackSide});
    material.positionNode=mesh.material[i].positionNode;
    // The separation between the fringe and the next lock is often
    // sub-millimetre. A cloth-sized depth bias erases the inner lines.
    const hair=m.name==='发';
    const face=m.name==='面', skin=face || m.name==='肌';
    // ST controls width and depth independently, especially around eyes.
    const stroke=face ? texture(faceInk) : m.name==='Cloth1' ? texture(clothInk) : null;
    const depth=hair ? -.00016 : face ? -.0236 : -.001;
    const recess=cameraProjectionMatrix.mul(vec4(0,0,depth,0)).z.mul(stroke ? stroke.g : 1);
    const offset=normal.xy.mul(pixel).mul((hair ? 1.05 : 1.6)*m.edgeSize).mul(stroke ? stroke.r : 1);
    const tint=texture(mesh.material[i].map).rgb;
    const lit=normalViewGeometry.dot(light).mul(.5).add(.5);
    if (hair) {
      Object.assign(material,outsideEyes);
      material.colorNode=vec4(tint.mul(mix(vec3(.022,.038,.044),vec3(.19,.21,.16),lit)),1);
    } else {
      const ink=mix(vec3(luminance(tint)),tint,skin ? 2 : 1.5).max(0);
      const strength=face ? .272 : skin ? .3 : .35;
      material.colorNode=vec4(ink.mul(strength).mul(mix(.35,1,lit)),1);
    }
    material.vertexNode=modelViewProjection.add(vec4(offset,recess,0));
    return material;
  });
  addLayer(mesh,inkGeometry(mesh.geometry,hairGroup),ink);
}

export async function loadSkin(safetyPants,key) {
  // Only the local dev and preview servers mount the original author files.
  const local=['127.0.0.1','localhost','[::1]'].includes(location.hostname);
  const response=local ? await fetch(root+'祀.pmx',{cache:'no-store'}) : await fetch(rigUrl);
  if (response.status===404 || response.headers.get('content-type')?.includes('text/html')) {
    if (!local) throw new Error('The Skater runtime is unavailable on this deployment.');
    throw Object.assign(new Error('Missing local model'),{code:'MODEL_MISSING'});
  }
  if (!response.ok) throw new Error(`Skater request failed (${response.status})`);
  const data=await response.arrayBuffer();
  let pmx,geometry,readImage;
  if (local) {
    const [{MMDParser},face]=await Promise.all([
      import('@noname0310/mmd-parser'),fetch(root+'expressions.json',{cache:'no-store'})
    ]);
    if (!face.ok) throw new Error(`Skater expressions unavailable (${face.status})`);
    pmx=MMDParser.parsePmx(data,true);
    pmx.expressions=await face.json();
    geometry=skin(pmx);
    const loader=new T.ImageBitmapLoader().setPath(root);
    readImage=path=>loader.loadAsync(path);
  } else {
    const {unpackRig}=await import('./runtime-rig.js');
    ({pmx,geometry,readImage}=unpackRig(data));
  }
  const mesh=new T.SkinnedMesh(geometry,[]);
  const rig=bindSkeleton(pmx,mesh);
  rig.expressions=pmx.expressions;
  await dressMesh(pmx,rig,safetyPants,key,readImage);
  mesh.castShadow=true;
  return rig;
}

export function hairJoint(name) {
  return /^(?:[LMR]_hairE_jnt\d+|(?:[LMR]_hair[A-D]|strand[AB])_\d+_jnt)$/.test(name);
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
    if (!hairJoint(name)) continue;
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
