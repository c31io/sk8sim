import { Vector3 } from 'three/webgpu';

// Centered in simulation time, not render frames: seeking, slow motion and
// replay all give the same vector. Never smear grip across a pop or release.
const radius=90;
const weights=Float64Array.from({length:radius+1},(_,i)=>.5+.5*Math.cos(Math.PI*i/radius));

export function steadyGrip(model,ms,frame) {
  const t=Math.round(ms);
  if (t<model.snap) model.gripDirection(t,0,model.snap-1,weights,frame);
  else if (model.landing && t>model.land) model.gripDirection(t,model.land+1,model.finish,weights,frame);
  else return false;
  return true;
}

// Orthographic projection: the solver already reports world forces and the
// rotated moment arms. Only translate the application point, not the force.
export function pushOverlay(svg) {
  const point = new Vector3(), direction = new Vector3();
  const badges = [];
  const arrows = ['L','R'].map(letter => {
    const g = document.createElementNS(svg.namespaceURI,'g');
    g.innerHTML = `<path class="shaft"/>
      <circle class="pin" r="4"/>
      <g class="axial"><circle r="10"/><path d="M-4-4 4 4M4-4-4 4"/><circle r="3"/></g>
      <g class="load"><rect x="-42" y="-12" width="84" height="24" rx="8"/><text y="4"/></g>`;
    svg.append(g);
    const shaft = g.querySelector('.shaft');
    const axial = g.querySelector('.axial');
    const label = g.querySelector('.load');
    const text = g.querySelector('text');
    const badge = {label};
    badges.push(badge);
    return function draw(camera,width,height,center,px,py,pz,fx,fy,fz,gripping) {
      const force = Math.hypot(fx,fy,fz);
      badge.visible = force >= .5;
      g.style.display = badge.visible ? '' : 'none';
      if (!badge.visible) return;
      point.set(px,center+py,pz).project(camera);
      // The recorded push acts on the deck. Its opposite acts on the
      // skater at exactly the same point, even during the lateral flick.
      direction.set(-fx,-fy,-fz).transformDirection(camera.matrixWorldInverse);
      const x = (1+point.x)*width/2, y = (1-point.y)*height/2;
      const planar = Math.hypot(direction.x,direction.y);
      const scale = Math.min(1,width/560+.1);
      const length = scale*(34+Math.min(76,2*Math.sqrt(force))*planar);
      // A tiny screen projection has an ill-conditioned angle. Fade into
      // the axial symbol rather than flipping a full-length arrow around it.
      const blend = gripping ? (planar-.10)/.12 : (planar-.025)/.035;
      const visible = Math.min(1,Math.max(0,blend));
      const dx = visible ? direction.x/planar : 0, dy = visible ? -direction.y/planar : 1;
      g.setAttribute('transform',`translate(${x} ${y})`);
      shaft.style.display = visible ? '' : 'none';
      shaft.style.opacity = visible;
      if (visible) {
        shaft.setAttribute('transform',`rotate(${Math.atan2(dy,dx)*180/Math.PI})`);
        shaft.setAttribute('d',`M${length} 0 l-16 -10 v6 H6 V4 H${length-16} v6 Z`);
      }
      axial.style.display = visible===1 ? 'none' : '';
      axial.style.opacity = 1-visible;
      if (visible<1) {
        axial.querySelector('path').style.display = direction.z<0 ? '' : 'none';
        axial.lastElementChild.style.display = direction.z<0 ? 'none' : '';
      }
      const spacing = length+16+28*Math.abs(dx);
      const labelX=x+visible*dx*spacing;
      const labelY=y-33*(1-visible)+visible*dy*spacing;
      // A short desktop player can put a reaction under the title just
      // like a phone. Ease the badge beside the shaft in the header area.
      const header=width<540 ? 96 : 116;
      const beside=Math.min(1,Math.max(0,(header+12-labelY)/24));
      const lx = Math.min(width-44,Math.max(44,labelX+beside*(x+(x<width/2 ? 51 : -51)-labelX)));
      const ly = Math.min(height-15,Math.max(15,labelY+beside*(Math.max(header,y-18)-labelY)));
      badge.x=x; badge.y=y;
      badge.lx=lx; badge.ly=ly;
      badge.scale=Math.max(.84,scale);
      text.textContent = `${letter} ${Math.round(-fy)} N`;
    };
  });
  return (camera,width,height,f,model,ms) => {
    if (svg.hasAttribute('hidden')) return;
    const gripping=steadyGrip(model,ms,f);
    arrows[0](camera,width,height,f.y,f.leftPointX,f.leftPointY,f.leftPointZ,f.leftForceX,-f.left,f.leftForceZ,gripping);
    arrows[1](camera,width,height,f.y,f.rightPointX,f.rightPointY,f.rightPointZ,f.rightForceX,-f.right,f.rightForceZ,gripping);
    // The two reactions converge. Separate the labels, never the pins
    // or shafts. Keep their order tied to the feet rather than the tips.
    const [a,b]=badges;
    if (a.visible && b.visible && Math.abs(a.ly-b.ly)<30) {
      const left=a.x<b.x ? a : b, right=left===a ? b : a;
      const gap=90*a.scale;
      if (right.lx-left.lx<gap) {
        left.lx=Math.max(44,Math.min(width-44-gap,(left.lx+right.lx-gap)/2));
        right.lx=left.lx+gap;
      }
    }
    for (const b of badges) if (b.visible)
      b.label.setAttribute('transform',`translate(${b.lx-b.x} ${b.ly-b.y}) scale(${b.scale})`);
  };
}
