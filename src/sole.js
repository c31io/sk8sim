import { Shape } from 'three/webgpu';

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
export const outside=support(0), inside=support(Math.PI), toe=support(.84), heel=support(-.84);
