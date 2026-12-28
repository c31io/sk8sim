import {readFile,writeFile} from 'node:fs/promises';
import {createServer} from 'vite';
import {DirectionalLight,SkinnedMesh} from 'three/webgpu';
import {uniform} from 'three/tsl';
import {strToU8,zipSync} from 'fflate';
import {bindSkeleton,dressMesh,hairJoint,skin} from '../src/pmx.js';
import {layout,unpackRig} from '../src/runtime-rig.js';
import {rigFile} from '../src/rig-version.js';
import {expressions} from './expressions.js';

// Like the rig regression suite, resolve the parser's extensionless imports with Vite.
const server=await createServer({configFile:false,server:{middlewareMode:true,hmr:false,watch:null},
  optimizeDeps:{noDiscovery:true},ssr:{noExternal:['@noname0310/mmd-parser']}});
let model;
try {
  const {MMDParser}=await server.ssrLoadModule('@noname0310/mmd-parser');
  const bytes=await readFile('.skater/祀.pmx');
  model=MMDParser.parsePmx(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),true);
} finally {
  await server.close();
}

// Keep joint order for the skin indices and procedural hand/cloth controls.
// Only hair uses rigid-body positions and constraint limits.
const rig={
  expressions:await expressions(),
  bones:model.bones.map(({name,parentIndex,position})=>({name,parentIndex,position})),
  rigidBodies:model.rigidBodies.filter(b=>hairJoint(b.name))
    .map(({name,boneIndex,position})=>({name,boneIndex,position})),
  constraints:model.constraints.filter(c=>hairJoint(c.name))
    .map(({name,rotationLimitation1,rotationLimitation2})=>({name,rotationLimitation1,rotationLimitation2})),
  materials:model.materials.map(({name,faceCount,flag,diffuse,textureIndex,edgeSize})=>
    ({name,faceCount,flag:flag&17,diffuse,textureIndex,edgeSize})),
  textures:[]
};
for (const m of rig.materials) {
  if (m.textureIndex>=0 && m.diffuse[3]>0) rig.textures[m.textureIndex]=model.textures[m.textureIndex];
}
const geometry=skin(model);
const files={index:new Uint8Array(geometry.index.array.buffer)};
for (const name of Object.keys(layout)) files[name]=new Uint8Array(geometry.attributes[name].array.buffer);

// Trace the actual material requests, without a browser, GPU or directory glob.
const images={};
const actor=bindSkeleton(rig,new SkinnedMesh(geometry,[]));
await dressMesh(rig,actor,uniform(true),new DirectionalLight(),async path=>{
  if (!/^other tex\/[\w-]+\.png$/.test(path)) throw new Error('Invalid material path');
  images[path]='map'+Object.keys(images).length;
  return null;
});
for (const [path,id] of Object.entries(images)) {
  files[id]=[new Uint8Array(await readFile('.skater/'+path)),{level:0}];
}
files.manifest=strToU8(JSON.stringify({version:1,credit:'祀 by 茶叶味香皂 · Arknights: Endfield',
  source:'https://www.aplaybox.com/details/model/53A0yW33VBny',rig,images}));
const packed=zipSync(files);
const decoded=unpackRig(packed);
for (const name of ['index',...Object.keys(layout)]) {
  const attr=name==='index' ? decoded.geometry.index : decoded.geometry.attributes[name];
  if (!Buffer.from(attr.array.buffer).equals(files[name])) throw new Error('Round-trip failed: '+name);
}
await writeFile('.skater/'+rigFile,packed);
console.log(`祀 by 茶叶味香皂 · ${Object.keys(images).length} maps · ${packed.length} bytes · .skater/${rigFile}`);
if (process.argv.includes('--upload')) {
  const token=process.env.BLOB_READ_WRITE_TOKEN;
  if (!token) throw new Error('Set BLOB_READ_WRITE_TOKEN in .env.local. See SKATER.md.');
  const {put,get}=await import('@vercel/blob');
  const path='skater/'+rigFile;
  await put(path,Buffer.from(packed),{access:'private',token,addRandomSuffix:false,
    contentType:'application/octet-stream',multipart:true});
  const check=await get(path,{access:'private',token,useCache:false});
  if (!check?.stream || !Buffer.from(await new Response(check.stream).arrayBuffer()).equals(packed)) {
    throw new Error('Private runtime upload could not be verified.');
  }
  console.log('Uploaded and verified private Skater runtime.');
}
