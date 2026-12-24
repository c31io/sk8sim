import { Quaternion, Shape, Vector3 } from 'three/webgpu';
import { halfWidth, profile } from './geometry.js';

const outline = new Shape();
outline.moveTo(120,9);
outline.bezierCurveTo(199,4,239,67,233,164);
outline.bezierCurveTo(229,239,185,285,192,361);
outline.bezierCurveTo(199,429,219,484,181,533);
outline.bezierCurveTo(145,578,58,565,34,502);
outline.bezierCurveTo(14,450,43,347,31,289);
outline.bezierCurveTo(-7,135,3,26,120,9);
export const outlinePoints=outline.getPoints();

// In shoe lengths from the ball marker: +x outboard, +z toward the toes.
// For a bank toward (cos a, sin a), the lowest point maximizes that projection.
export const rim=outlinePoints.map(({x,y})=>({x:.39*(.5-x/240),z:.28-y/576}));
function support(a) {
  const x=Math.cos(a), z=Math.sin(a);
  const point=rim.reduce((p,q)=>q.x*x+q.z*z>p.x*x+p.z*z ? q : p);
  return {...point,a};
}
export const outside=support(0), forefoot=support(.18), toe=support(.85), heel=support(-.84);

// Signed clearance along the deck normal. Include intersections with the
// rail so a whole segment doesn't disappear as one vertex clears it.
// Optionally return the lever from the ball to the active support point.
const origin=new Vector3(), point=new Vector3(), previous=new Vector3(), crossing=new Vector3();
const relative=new Quaternion();
function separation(p) {
  return p.y-profile(p.x,p.z)-.006;
}
export function rimClearance(position,rotation,inverse,deckY,scale,length,lever,finite=false,blend=0) {
  origin.copy(position);
  origin.y-=deckY;
  origin.applyQuaternion(inverse);
  relative.multiplyQuaternions(inverse,rotation);
  // Loaded paths use the continued profile as a height reference.
  // A free shoe beyond the rail must only hit the actual laminate.
  let gap=finite && Math.abs(origin.z)>halfWidth(origin.x) ? Infinity : separation(origin), inside;
  if (lever) lever.set(0,0,0);
  for (const p of rim) {
    point.set(scale*p.x*length,0,p.z*length).applyQuaternion(relative).add(origin);
    const onDeck=Math.abs(point.z)<=halfWidth(point.x);
    let candidate=onDeck ? point : null;
    if (inside!==undefined && inside!==onDeck) {
      let a=0,b=1;
      for (let n=0;n<12;n++) {
        const mid=(a+b)/2;
        crossing.lerpVectors(previous,point,mid);
        if ((Math.abs(crossing.z)<=halfWidth(crossing.x))===inside) a=mid;
        else b=mid;
      }
      if (!candidate || separation(crossing)<separation(candidate)) candidate=crossing;
    }
    if (candidate) {
      const d=separation(candidate);
      // A free sole approaching the grip can rock from heel to toe in
      // one sample. Round the minimum conservatively and differentiate
      // the same blend for the contact lever. Loaded contacts stay exact.
      if (blend && Math.abs(d-gap)<blend) {
        const w=.5+.5*(gap-d)/blend;
        lever.multiplyScalar(1-w).addScaledVector(candidate,w).addScaledVector(origin,-w);
        gap-=blend*w*w;
      } else if (d<gap) {
        gap=d;
        if (lever) lever.subVectors(candidate,origin);
      }
    }
    previous.copy(point);
    inside=onDeck;
  }
  return gap;
}

// Projection of the farthest outboard point, measured from the ball.
export function leadingEdge(angle) {
  const a=angle*Math.PI/180, p=support(a);
  return p.x*Math.cos(a)+p.z*Math.sin(a);
}
