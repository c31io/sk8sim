import { BufferAttribute, BufferGeometry, DynamicDrawUsage } from 'three/webgpu';
import { strFromU8, unzipSync } from 'fflate';

// Already in simulation units. Tangents, drape offsets and the outline
// geometry are built by the same renderer as the local PMX path.
export const layout={position:3,normal:3,uv:2,skinIndex:4,skinWeight:4,shorts:1};

export function unpackRig(data) {
  const files=unzipSync(new Uint8Array(data));
  const {version,rig,images}=JSON.parse(strFromU8(files.manifest));
  if (version!==1) throw new Error('Unsupported Skater runtime version');
  const geometry=new BufferGeometry();
  const count=files.position.byteLength/12;
  for (const [name,size] of Object.entries(layout)) {
    const Type=name==='skinIndex' ? Uint16Array : Float32Array;
    const values=new Type(files[name].buffer);
    if (values.length!==size*count) throw new Error('Invalid Skater geometry');
    geometry.setAttribute(name,new BufferAttribute(values,size));
  }
  geometry.setIndex(new BufferAttribute(new Uint16Array(files.index.buffer),1));
  geometry.setAttribute('drape',new BufferAttribute(new Float32Array(count*3),3).setUsage(DynamicDrawUsage));
  function readImage(path) {
    const bytes=files[images[path]];
    if (!bytes) throw new Error('Missing Skater material map');
    return createImageBitmap(new Blob([bytes],{type:'image/png'}),
      {premultiplyAlpha:'none',colorSpaceConversion:'none'});
  }
  return {pmx:rig,geometry,readImage};
}
