import { Vector3 } from 'three/webgpu';

export function joules(work) {
  const value=Math.round(work*10)/10;
  return value ? `${value>0?'+':''}${value.toFixed(1)} J` : '0 J';
}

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
  const arrows = ['L','R'].map(letter => {
    const g = document.createElementNS(svg.namespaceURI,'g');
    g.innerHTML = `<path class="shaft"/>
      <circle class="pin" r="4"/>
      <g class="axial"><circle r="10"/><path d="M-4-4 4 4M4-4-4 4"/><circle r="3"/></g>
      <g class="work"><rect x="-42" y="-12" width="84" height="24" rx="8"/><text y="4"/></g>`;
    svg.append(g);
    const shaft = g.querySelector('.shaft');
    const axial = g.querySelector('.axial');
    const label = g.querySelector('.work');
    const text = g.querySelector('text');
    return function draw(camera,width,height,center,px,py,pz,fx,fy,fz,gripping,work) {
      const force = Math.hypot(fx,fy,fz);
      g.style.display = force < .5 ? 'none' : '';
      if (force < .5) return;
      point.set(px,center+py,pz).project(camera);
      direction.set(fx,fy,fz).transformDirection(camera.matrixWorldInverse);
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
        shaft.setAttribute('d',`M-6 0 -22 -10 -22 -4 H${-length} V4 H-22 V10 Z`);
      }
      axial.style.display = visible===1 ? 'none' : '';
      axial.style.opacity = 1-visible;
      if (visible<1) {
        axial.querySelector('path').style.display = direction.z<0 ? '' : 'none';
        axial.lastElementChild.style.display = direction.z<0 ? 'none' : '';
      }
      const spacing = length+16+28*Math.abs(dx);
      const labelX=x-visible*dx*spacing;
      const labelY=y-33*(1-visible)-visible*dy*spacing;
      // At the high end of a phone-size deck, put the badge beside the
      // shaft rather than underneath the trick title.
      const beside = width<540 ? Math.min(1,Math.max(0,(108-labelY)/24)) : 0;
      const lx = Math.min(width-44,Math.max(44,labelX+beside*(x+(x<width/2 ? 51 : -51)-labelX)));
      const ly = Math.min(height-15,Math.max(15,labelY+beside*(Math.max(96,y-18)-labelY)));
      label.setAttribute('transform',`translate(${lx-x} ${ly-y}) scale(${Math.max(.84,scale)})`);
      text.textContent = `${letter} ${joules(work)}`;
    };
  });
  return (camera,width,height,f,model,ms) => {
    if (svg.hasAttribute('hidden')) return;
    const gripping=steadyGrip(model,ms,f);
    arrows[0](camera,width,height,f.y,f.leftPointX,f.leftPointY,f.leftPointZ,f.leftForceX,-f.left,f.leftForceZ,gripping,f.leftWork);
    arrows[1](camera,width,height,f.y,f.rightPointX,f.rightPointY,f.rightPointZ,f.rightForceX,-f.right,f.rightForceZ,gripping,f.rightWork);
  };
}
