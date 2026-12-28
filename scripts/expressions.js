import {readFile} from 'node:fs/promises';
import {Euler,Quaternion,Vector3} from 'three';

// Studio stores offsets in the parent joint's frame. PMX keeps the pivots
// but has identity bind rotations. In head space (x,y,z) maps to (z,-x,y).
const radians=Math.PI/180;
function rotation(base,dx=0,dy=0,dz=0) {
  const q=new Quaternion().setFromEuler(new Euler((base[3]+dx)*radians,
    -(base[4]+dy)*radians,-(base[5]+dz)*radians,'ZYX'));
  // The change of basis is a reflection, so the rotation axis changes sign.
  return q.set(-q.z,q.x,-q.y,q.w);
}

export async function expressions() {
  const source=await readFile('.skater/409d25bbc9d7dbe7.json','utf8').catch(error=>{
    if (error.code!=='ENOENT') throw error;
  });
  if (source===undefined) return null;
  const {bones,base,ctrls,emotions}=JSON.parse(source);
  function pose(name) {
    const joints={};
    for (const [control,weight] of Object.values(emotions[name].parts).flat()) {
      for (const [i,x,y,z,rx,ry,rz] of ctrls[control]) {
        const offset=new Vector3(z,-x,y).multiplyScalar(weight);
        const turn=rotation(base[i],rx*weight,ry*weight,rz*weight).multiply(rotation(base[i]).invert());
        // Only the lashes in these poses are children of another face control.
        if (bones[i].endsWith('EyelashJoint')) {
          const parent=rotation(base[bones.indexOf(bones[i].replace('EyelashJoint','Joint'))]);
          offset.applyQuaternion(parent);
          turn.premultiply(parent).multiply(parent.invert());
        }
        joints[bones[i]]=[...offset,...turn];
      }
    }
    return joints;
  }
  const span=base[bones.indexOf('browLf05Joint')][2]-base[bones.indexOf('browRt05Joint')][2];
  return {span,serious:pose('seriousa'),confidence:pose('confidencea')};
}
