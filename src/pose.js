import { Quaternion, Vector3 } from 'three/webgpu';

// RecordedPose in body/recording.h. Keep one set of render objects for
// every seek; no solver or time history is needed on the main thread.
export const poseStride=122;
export function poseReader(goofy=false,inspect=false) {
  const body={center:new Vector3(),pelvis:new Vector3(),upper:new Vector3(),
    legP:new Vector3(),upperP:new Vector3(),legL:new Vector3(),upperL:new Vector3(),upperSpin:new Vector3(),legs:[]};
  const rig=body.articulation={root:body.pelvis,chest:new Quaternion(),pelvis:new Quaternion(),neck:new Quaternion(),arms:[],links:[]};
  for (let i=0;i<2;i++) {
    body.legs.push({hip:new Vector3(),knee:new Vector3(),ankle:new Vector3(),heel:new Vector3(),toe:new Vector3()});
    rig.arms.push({upper:new Vector3(),fore:new Vector3(),clavicle:new Quaternion()});
    const link={i,upper:new Quaternion(),lower:new Quaternion(),foot:new Quaternion()};
    if (inspect) Object.assign(link,{flex:{axis:new Vector3()},rig:{ankle:new Vector3()},thigh:new Vector3(),shin:new Vector3()});
    rig.links.push(link);
  }
  let raw,j;
  function vector(v) {
    v.fromArray(raw,j); j+=3;
    if (goofy) v.z=-v.z;
  }
  function axial(v) {
    v.fromArray(raw,j); j+=3;
    if (goofy) { v.x=-v.x; v.y=-v.y; }
  }
  function rotation(q,local=false) {
    q.fromArray(raw,j); j+=4;
    // World Z is lateral; the bind pose and soles use lateral X. Clavicle
    // rotations are relative to the chest, so both their frames use X.
    if (goofy) {
      if (local) q.set(q.x,-q.y,-q.z,q.w);
      else q.set(-q.z,q.w,-q.x,q.y);
    }
  }
  return (soles,data,offset,exchange)=>{
    raw=data; j=offset;
    vector(body.center); vector(body.pelvis); vector(body.upper);
    if (exchange) {
      vector(body.legP); vector(body.upperP);
      axial(body.legL); axial(body.upperL); axial(body.upperSpin);
    } else j+=15;
    rotation(rig.chest); rotation(rig.pelvis); rotation(rig.neck);
    for (let k=0;k<2;k++) {
      const i=goofy ? 1-k : k, l=body.legs[i], arm=rig.arms[i], link=rig.links[i];
      vector(l.hip); vector(l.knee); vector(l.ankle); vector(l.heel); vector(l.toe);
      l.flex=raw[j++]; l.bend=raw[j++]; l.bank=raw[j++]*(goofy ? -1 : 1);
      vector(soles[i].position); vector(arm.upper); vector(arm.fore);
      rotation(arm.clavicle,true); rotation(link.upper); rotation(link.lower); rotation(link.foot);
      soles[i].quaternion.copy(link.foot);
    }
    if (inspect) {
      rig.humerus=raw[j++]; rig.forearm=raw[j++];
      for (const l of rig.links) {
        vector(l.flex.axis); vector(l.rig.ankle); vector(l.thigh); vector(l.shin);
      }
    }
    return body;
  };
}
