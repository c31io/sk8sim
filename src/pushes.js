import { Vector3 } from 'three/webgpu';

// Orthographic projection: the solver already reports world forces and the
// rotated moment arms. Only translate the application point, not the force.
export function pushOverlay(svg) {
  const point = new Vector3(), direction = new Vector3();
  const arrows = ['L','R'].map(letter => {
    const g = document.createElementNS(svg.namespaceURI,'g');
    g.innerHTML = `<path class="shaft"/>
      <circle class="pin" r="4"/>
      <g class="axial"><circle r="10"/><path d="M-4-4 4 4M4-4-4 4"/><circle r="3"/></g>
      <g class="magnitude"><rect x="-35" y="-12" width="70" height="24" rx="8"/><text y="4"/></g>`;
    svg.append(g);
    const shaft = g.querySelector('.shaft');
    const axial = g.querySelector('.axial');
    const label = g.querySelector('.magnitude');
    const text = g.querySelector('text');
    return function draw(camera,width,height,center,px,py,pz,fx,fy,fz) {
      const force = Math.hypot(fx,fy,fz);
      g.style.display = force < .5 ? 'none' : '';
      if (force < .5) return;
      point.set(px,center+py,pz).project(camera);
      direction.set(fx,fy,fz).transformDirection(camera.matrixWorldInverse);
      const x = (1+point.x)*width/2, y = (1-point.y)*height/2;
      const planar = Math.hypot(direction.x,direction.y);
      const scale = Math.min(1,width/560+.1);
      const length = scale*(34+Math.min(76,2*Math.sqrt(force))*planar);
      // Near head-on, avoid inventing a direction from a vanishing projection.
      const headOn = planar < .045;
      const dx = headOn ? 0 : direction.x/planar, dy = headOn ? 1 : -direction.y/planar;
      g.setAttribute('transform',`translate(${x} ${y})`);
      shaft.style.display = headOn ? 'none' : '';
      if (!headOn) {
        shaft.setAttribute('transform',`rotate(${Math.atan2(dy,dx)*180/Math.PI})`);
        shaft.setAttribute('d',`M-6 0 -22 -10 -22 -4 H${-length} V4 H-22 V10 Z`);
      }
      axial.style.display = headOn ? '' : 'none';
      if (headOn) {
        axial.querySelector('path').style.display = direction.z<0 ? '' : 'none';
        axial.lastElementChild.style.display = direction.z<0 ? 'none' : '';
      }
      const spacing = headOn ? 33 : length+16+20*Math.abs(dx);
      // At the high end of a phone-size deck, put the badge beside the
      // shaft rather than underneath the trick title.
      const beside = width<540 && y-dy*spacing<96;
      const lx = Math.min(width-37,Math.max(37,beside ? x+(x<width/2 ? 44 : -44) : x-dx*spacing));
      const ly = Math.min(height-15,Math.max(15,beside ? Math.max(96,y-18) : y-dy*spacing));
      label.setAttribute('transform',`translate(${lx-x} ${ly-y}) scale(${Math.max(.84,scale)})`);
      text.textContent = `${letter}  ${Math.round(force)} N`;
    };
  });
  return (camera,width,height,f) => {
    if (svg.hasAttribute('hidden')) return;
    arrows[0](camera,width,height,f.y,f.leftPointX,f.leftPointY,f.leftPointZ,f.leftForceX,-f.left,f.leftForceZ);
    arrows[1](camera,width,height,f.y,f.rightPointX,f.rightPointY,f.rightPointZ,f.rightForceX,-f.right,f.rightForceZ);
  };
}
