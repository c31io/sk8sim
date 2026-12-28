import * as T from 'three/webgpu';
import { axleX, boltOffset, halfWidth, innerBolt, outerBolt, profile, railWidth as half } from './geometry.js';
import { rim } from './sole.js';
import { steering } from './trucks.js';

// Upright blanks: straight rails and elliptical ends, just like halfWidth().
const rail=.285, tip=.1175, ply=.006, radius=.011;

function blank() {
  const shape=new T.Shape();
  shape.absellipse(rail,0,tip,half,-Math.PI/2,Math.PI/2);
  shape.absellipse(-rail,0,tip,half,Math.PI/2,3*Math.PI/2);
  shape.closePath();
  for (const x of [-outerBolt,-innerBolt,innerBolt,outerBolt]) for (const y of [-boltOffset,boltOffset]) {
    const hole=new T.Path();
    hole.absarc(x-.0125,y,.0027,0,2*Math.PI,true);
    shape.holes.push(hole);
  }
  const wood=new T.ExtrudeGeometry(shape,{depth:2*ply,curveSegments:10,bevelEnabled:false});
  const {position,uv}=wood.attributes;
  for (let i=0;i<position.count;i++) uv.setY(i,position.getZ(i)/(2*ply));
  wood.translate(0,0,-ply).rotateY(Math.PI/2);
  return wood;
}

export function makeObstacle(scene) {
  const stack=new T.Group(), gate=new T.Group();
  stack.visible=gate.visible=false;
  scene.add(stack,gate);
  const wood=blank();
  const layers=new T.DataTexture(new Uint8Array([
    80,55,49,255, 243,192,133,255, 142,77,51,255, 243,192,133,255, 98,64,43,255
  ]),1,5);
  layers.colorSpace=T.SRGBColorSpace;
  layers.needsUpdate=true;
  const edge=new T.MeshStandardMaterial({map:layers});
  const faces=[0x434747,0xbfc2bf].map(color=>new T.MeshStandardMaterial({color}));
  for (let i=0;i<4;i++) {
    const deck=new T.Mesh(wood,[faces[i%2],edge]);
    deck.position.y=half*(1+2*i);
    stack.add(deck);
  }
  const metal=new T.MeshStandardMaterial({color:0x404343,metalness:.25});
  const paint=new T.MeshStandardMaterial({color:0xfffa00});
  const top=8*half-radius;
  const bar=new T.Mesh(new T.CylinderGeometry(radius,radius,1,20),paint);
  bar.rotation.x=Math.PI/2;
  bar.position.y=top;
  gate.add(bar);
  const upright=new T.CylinderGeometry(.009,.009,top,16);
  const base=new T.CylinderGeometry(.046,.060,.014,24);
  const ends=[-1,1].map(()=>{
    const post=new T.Group();
    const stem=new T.Mesh(upright,metal), foot=new T.Mesh(base,metal);
    stem.position.y=top/2;
    foot.position.y=.007;
    post.add(stem,foot);
    gate.add(post);
    return post;
  });
  const materials=[...faces,edge,metal,paint];
  return ({obstacle},frame,opacity=1)=>{
    stack.visible=!!obstacle && !obstacle.rod && opacity>0;
    gate.visible=!!obstacle && obstacle.rod && opacity>0;
    if (!obstacle || !opacity) return;
    if (edge.opacity!==opacity) {
      for (const material of materials) {
        material.opacity=opacity;
        if (material.transparent!==(opacity<1)) {
          material.transparent=opacity<1;
          material.depthWrite=!material.transparent;
          material.needsUpdate=true;
        }
      }
    }
    const {x,z,rod,count,span}=obstacle;
    (rod ? gate : stack).position.set(x-frame.x,0,z-frame.z);
    if (rod) {
      ends[0].position.z=-span;
      ends[1].position.z=span;
      bar.scale.y=2*span;
    } else stack.children[3].visible=count===4;
  };
}

// Sample both skins, including the concave center and the upturned tips.
// A spinning deck can present either face to the top of the obstacle.
const skins=[], tires=[], sole=[];
for (let i=0;i<=32;i++) {
  const x=.0125-.4025*Math.cos(Math.PI*i/32);
  for (let j=-2;j<=2;j++) {
    const z=halfWidth(x)*j/2, y=profile(x,z);
    skins.push(x,y-ply,z,x,y+ply,z);
  }
}
// Use the same full cylindrical wheel envelope as the truck clearance test.
for (const z of [-.091,-.061,.061,.091]) for (let i=0;i<24;i++) {
  const a=Math.PI*i/12;
  tires.push(.027*Math.cos(a),.027*Math.sin(a),z);
}
for (const {x,z} of rim) sole.push(x,0,z,x,.048,z);

// Minimize a linearly changing vertical gap against a circular or elliptical
// cap. c and dc are transverse position and travel in units of cap radius.
function closest(c,dc,h,dy,lo,hi) {
  if (!dc) return dy<0 ? hi : lo;
  const u=-Math.sign(dc)*dy/Math.sqrt(dy*dy+(h*dc)**2);
  return Math.max(lo,Math.min(hi,(u-c)/dc));
}

export function obstacleClearance(model) {
  const {at,trick,direction,land,finish,settings,poseAt}=model;
  const rod=trick===0, count=trick<=1 ? 4 : 3, height=count*2*half;
  const f={};
  let peak=-Infinity, apex=land;
  for (let t=Math.min(model.release,land);t<=land;t+=8) {
    at(t,f);
    const y=rod ? f.riderY : f.y;
    if (y>peak) { peak=y; apex=t; }
  }
  at(apex,f);
  const z=f.z, center=direction*f.x;
  // Compare fixed stations at 15 mm intervals in a window around the apex.
  // Measure crossings along the direction of travel.
  const step=.015, mid=28, first=center-mid*step, r=rod ? radius : ply;
  const stations=Array.from({length:2*mid+1},(_,i)=>({x:first+i*step,gap:Infinity,time:apex,board:false}));
  const previous=new Float64Array(skins.length+2*tires.length+2*sole.length);
  const feet=poseAt && [0,1].map(()=>({position:new T.Vector3(),quaternion:new T.Quaternion()}));
  const matrix=new T.Matrix4(), board=new T.Quaternion(), hanger=new T.Quaternion();
  const rotation=new T.Euler(), pivot=new T.Vector3();
  let start=-Infinity, end=Infinity, span=.60, index, time, last=-1;

  // Sweep each material point through the full thickness, rather than testing
  // the whole board at its center crossing or waiting for a sample inside.
  function sweep(points,q,ox,oy,oz,scale=1,hand=1) {
    const shoe=points===sole, under=rod && !shoe;
    const m=matrix.makeRotationFromQuaternion(q).elements;
    for (let j=0;j<points.length;j+=3,index+=3) {
      const a=points[j]*hand, b=points[j+1], c=points[j+2];
      const x=direction*(ox+scale*(a*m[0]+b*m[4]+c*m[8]));
      const y=oy+scale*(a*m[1]+b*m[5]+c*m[9]);
      const lateral=oz-z+scale*(a*m[2]+b*m[6]+c*m[10]);
      const px=previous[index], py=previous[index+1], pz=previous[index+2];
      previous[index]=x; previous[index+1]=y; previous[index+2]=lateral;
      if (time===0) start=Math.max(start,x);
      if (time===finish) end=Math.min(end,x);
      if (last<0) continue;
      const left=Math.min(px,x)-first, right=Math.max(px,x)-first;
      // Keep even the wider post bases outside the swept path.
      if (rod && right>=-.06 && left<=2*mid*step+.06) {
        span=Math.max(span,.12+Math.max(Math.abs(lateral),Math.abs(pz)));
      }
      if (right < -r || left > 2*mid*step+r) continue;
      const low=Math.max(0,Math.ceil((left-r)/step));
      const high=Math.min(2*mid,Math.floor((right+r)/step));
      if (low>high) continue;
      const dx=x-px, dy=under ? py-y : y-py, dz=lateral-pz;
      const gap=under ? height-2*r-py : py-height;
      for (let i=low;i<=high;i++) {
        const s=stations[i], d=px-s.x;
        const lo=dx ? Math.max(0,(-Math.sign(dx)*r-d)/dx) : 0;
        const hi=dx ? Math.min(1,(Math.sign(dx)*r-d)/dx) : 1;
        let u=dy<0 ? hi : lo, relief=0;
        const side=pz+dz*u;
        if (rod || Math.abs(side)>rail) {
          const h=rod ? r : half;
          const offset=rod ? d/r : (pz-Math.sign(side)*rail)/tip;
          const delta=rod ? dx/r : dz/tip;
          u=closest(offset,delta,h,dy,lo,hi);
          const v=offset+u*delta;
          if (!rod && Math.abs(v)>1) continue;
          relief=h*(1-Math.sqrt(Math.max(0,1-v*v)));
        }
        if (!shoe) s.board=true;
        const clearance=gap+dy*u+relief;
        if (clearance<s.gap) {
          s.gap=clearance;
          s.time=Math.round(last+u*(time-last));
        }
      }
    }
  }

  for (time=0;;time=Math.min(finish,time+3)) {
    at(time,f);
    // Skip the approach and roll-away once both bodies are out of reach.
    if (time && time!==finish && Math.abs(direction*f.x-center)>mid*step+.5 &&
        (!poseAt || Math.abs(direction*f.riderX-center)>mid*step+1.1)) {
      last=-1;
      continue;
    }
    index=0;
    board.set(f.qx,f.qy,f.qz,f.qw);
    sweep(skins,board,f.x,f.y,f.z);
    for (let sign=-1;sign<=1;sign+=2) {
      const lean=sign<0 ? f.tailLean : f.noseLean;
      pivot.set(sign*axleX,-.055,0).applyQuaternion(board);
      hanger.setFromEuler(rotation.set(lean,sign*steering*lean,0,'YXZ')).premultiply(board);
      sweep(tires,hanger,f.x+pivot.x,f.y+pivot.y,f.z+pivot.z);
    }
    if (poseAt) {
      poseAt(feet,f,time);
      for (let i=0;i<2;i++) {
        const {position:p,quaternion:q}=feet[i];
        sweep(sole,q,f.x+p.x,p.y,f.z+p.z,settings.shoe,i ? -1 : 1);
      }
    }
    if (time===finish) break;
    last=time;
  }
  let best=null;
  for (const s of stations) {
    if (!s.board || s.x-r<=start || s.x+r>=end) continue;
    if (!best || s.gap>best.gap || (s.gap===best.gap && Math.abs(s.x-center)<Math.abs(best.x-center))) best=s;
  }
  const chosen=best ?? stations[mid];
  const clearance=(best || chosen.gap<0) ? chosen.gap : null;
  return {x:direction*chosen.x,z,height,count,rod,span,clearance,time:clearance===null ? apex : chosen.time};
}
