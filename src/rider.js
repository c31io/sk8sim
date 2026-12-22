import { Vector3 } from 'three/webgpu';
import { supportMargin } from './model.js';

// The scene follows the deck center in X/Z, but the path and both angular
// momenta are in world axes. Project them with the same camera as the deck.
export function riderOverlay(svg) {
  const screen=new Vector3(), direction=new Vector3(), board=new Vector3();
  const path=svg.querySelector('polyline'), plumb=svg.querySelector('.plumb');
  const riderDot=svg.querySelector('.rider-dot'), boardDot=svg.querySelector('.board-dot');
  const ground=svg.querySelector('.ground-dot');
  function arrow(selector) {
    const el=svg.querySelector(selector);
    return (camera,x,y,vx,vy,vz,scale)=>{
      const magnitude=Math.hypot(vx,vy,vz);
      const length=scale ? scale*magnitude : 56;
      if (magnitude<.001 || length<2) { el.style.display='none'; return; }
      el.style.display='';
      direction.set(vx,vy,vz).transformDirection(camera.matrixWorldInverse);
      const dx=length*direction.x, dy=-length*direction.y;
      const size=Math.hypot(dx,dy);
      // Dot/cross for a vector pointing out of/into the screen.
      if (size<7) {
        const radius=scale ? 16 : 11;
        el.setAttribute('transform',`translate(${x},${y})`);
        el.setAttribute('fill',scale ? 'none' : 'white');
        el.setAttribute('d',`M-${radius} 0a${radius} ${radius} 0 1 0 ${2*radius} 0a${radius} ${radius} 0 1 0 ${-2*radius} 0`+
          (direction.z>0 ? 'M0 -1v2' : 'M-4 -4l8 8m0 -8l-8 8'));
      } else {
        el.setAttribute('fill','none');
        el.setAttribute('transform',`translate(${x},${y}) rotate(${Math.atan2(dy,dx)*180/Math.PI})`);
        el.setAttribute('d',`M0 0H${size}m-6 -4l6 4-6 4`);
      }
    };
  }
  const horizontal=arrow('.horizontal'), vertical=arrow('.vertical');
  const riderL=arrow('.rider-l'), boardL=arrow('.board-l');
  let pathModel;
  const trail=[];
  const position=document.querySelector('#com-position'), velocity=document.querySelector('#com-velocity');
  const warning=document.querySelector('#support');
  return (camera,width,height,m,f,ms)=>{
    if (pathModel!==m) {
      pathModel=m;
      const sample={};
      trail.length=0;
      for (let t=0;t<m.finish+16;t+=16) {
        m.at(Math.min(t,m.finish),sample);
        trail.push(new Vector3(sample.riderX,sample.riderY,sample.riderZ));
      }
    }
    function project(x,y,z) {
      screen.set(x-f.x,y,z-f.z).project(camera);
      screen.x=(1+screen.x)*width/2;
      screen.y=(1-screen.y)*height/2;
    }
    let points='';
    for (const p of trail) {
      project(p.x,p.y,p.z);
      points+=`${screen.x.toFixed(1)},${screen.y.toFixed(1)} `;
    }
    path.setAttribute('points',points);
    project(f.riderX,f.riderY,f.riderZ);
    const rx=screen.x, ry=screen.y;
    riderDot.setAttribute('transform',`translate(${rx},${ry})`);
    project(f.riderX,0,f.riderZ);
    ground.setAttribute('transform',`translate(${screen.x},${screen.y})`);
    // A frame reports the deck center, 18 mm above the board COM along
    // its local normal, even when the board is upside down.
    board.set(-.036*(f.qx*f.qy-f.qw*f.qz),-.018*(1-2*(f.qx*f.qx+f.qz*f.qz)),-.036*(f.qy*f.qz+f.qw*f.qx));
    const dx=f.riderX-f.x-board.x, dz=f.riderZ-f.z-board.z;
    const offset=Math.hypot(dx,dz);
    const footX=screen.x, footY=screen.y;
    project(f.x+board.x,0,f.z+board.z);
    plumb.setAttribute('d',`M${rx} ${ry}L${footX} ${footY}L${screen.x} ${screen.y}`);
    project(f.x+board.x,f.y+board.y,f.z+board.z);
    const bx=screen.x, by=screen.y;
    boardDot.setAttribute('transform',`translate(${bx},${by})`);
    warning.hidden=ms<m.land || (!m.landing && m.balanceLost===undefined);
    if (!warning.hidden) {
      const margin=supportMargin(f);
      warning.classList.toggle('inside',margin>=0);
      warning.textContent=margin<0 ? 'Outside wheel support' : `${Math.round(1000*margin)} mm inside wheel support`;
    }
    const scale=width<540 ? 12 : 20;
    horizontal(camera,rx,ry,f.riderVx,0,f.riderVz,scale);
    vertical(camera,rx,ry,0,f.riderVy,0,scale);
    riderL(camera,rx,ry,f.riderLx,f.riderLy,f.riderLz,0);
    boardL(camera,bx,by,f.lx,f.ly,f.lz,0);
    position.textContent=`${f.riderY.toFixed(2)} m high · ${Math.round(offset*1000)} mm offset`;
    velocity.textContent=`${Math.hypot(f.riderVx,f.riderVz).toFixed(2)} m/s horizontal · ${f.riderVy.toFixed(2)} vertical`;
  };
}

// Signed components need independent ranges: the two moments of inertia
// and their resulting angular momenta differ by orders of magnitude.
export function momentumPlots(model,{x,bands,ticks}) {
  const fields=['riderLx','riderLy','riderLz','lx','ly','lz'];
  const lines=['','','','','',''], peak=[0,0];
  const f={};
  for (let t=0;t<=model.finish;t++) {
    model.at(t,f);
    const px=x(t).toFixed(2);
    for (let i=0;i<6;i++) {
      const v=f[fields[i]], plot=i<3 ? 0 : 1;
      peak[plot]=Math.max(peak[plot],Math.abs(v));
      lines[i]+=`${t?'L':'M'}${px} ${v.toFixed(4)}`;
    }
  }
  const charts=['Skater','Board'].map((name,i)=>{
    const panel=document.querySelector(i ? '#board-plot' : '#rider-plot');
    const step=peak[i]>10 ? 1 : .1;
    const limit=Number((Math.max(1,Math.ceil(peak[i]/step))*step).toFixed(1));
    let svg=bands+ticks;
    for (const n of [-1,0,1]) {
      const y=58-50*n;
      svg+=`<path d="M37 ${y}H322" stroke="${n?'#e2e4ee':'#b2b7c8'}"/><text x="30" y="${y+4}" text-anchor="end">${limit*n}</text>`;
    }
    svg+=`<g class="traces" transform="translate(0 58) scale(1 ${-50/limit})">`;
    for (let j=0;j<3;j++) svg+=`<path d="${lines[3*i+j]}" vector-effect="non-scaling-stroke"/>`;
    svg+='</g><path class="moment-cursor" d="M0 5V111" stroke="#55546a" stroke-dasharray="3 2"/>';
    panel.innerHTML=`<div><strong>${name}</strong><span class="axes"><b></b><b></b><b></b></span></div>
      <svg role="img" aria-label="${name} angular momentum over elapsed milliseconds" viewBox="0 0 340 136">${svg}</svg>`;
    return {cursor:panel.querySelector('.moment-cursor'),values:panel.querySelectorAll('b')};
  });
  return ms=>{
    model.at(ms,f);
    const move=`translate(${x(ms)},0)`;
    for (let i=0;i<2;i++) {
      charts[i].cursor.setAttribute('transform',move);
      for (let j=0;j<3;j++) charts[i].values[j].textContent=`${'XYZ'[j]} ${f[fields[3*i+j]].toFixed(2)}`;
    }
  };
}
