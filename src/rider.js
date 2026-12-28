import { Quaternion, Vector3 } from 'three/webgpu';
import { supportMargin } from './model.js';
import { channels } from './actuation.js';

function skeleton(svg) {
  const group=svg.querySelector('.skeleton');
  const leg=`<path class="links"/><path class="foot"/>
    <circle class="hip" r="3"/><circle class="knee" r="4"/><circle class="ankle" r="3"/>`;
  group.innerHTML=`<path class="torso"/>
    <g class="left-leg">${leg}</g><g class="right-leg">${leg}</g>
    <path class="upper" d="M0 -7L7 0 0 7 -7 0Z"><title>Upper body COM</title></path>`;
  const torso=group.querySelector('.torso'), upper=group.querySelector('.upper');
  const limbs=Array.from(group.querySelectorAll('g'),g=>({
    links:g.querySelector('.links'), foot:g.querySelector('.foot'),
    hip:g.querySelector('.hip'), knee:g.querySelector('.knee'), ankle:g.querySelector('.ankle')
  }));
  return (body,point)=>{
    if (group.style.display==='none') return;
    const pelvis=point(body.pelvis);
    torso.setAttribute('d',`M${pelvis}L${point(body.upper,upper)}`);
    for (let i=0;i<2;i++) {
      const leg=body.legs[i], limb=limbs[i];
      const hip=point(leg.hip,limb.hip), knee=point(leg.knee,limb.knee), ankle=point(leg.ankle,limb.ankle);
      limb.links.setAttribute('d',`M${pelvis}L${hip} ${knee} ${ankle}`);
      limb.foot.setAttribute('d',`M${point(leg.heel)}L${ankle} ${point(leg.toe)}`);
    }
  };
}

function jointReadout() {
  const panel=document.querySelector('#joints');
  panel.innerHTML=`<table aria-label="Leg joint angles">
    <thead><tr><th>Joint angle</th><th class="left-leg">Left</th><th class="right-leg">Right</th></tr></thead>
    <tbody>
      <tr><th scope="row">Knee flexion</th><td></td><td></td></tr>
      <tr><th scope="row">Ankle bend</th><td></td><td></td></tr>
      <tr><th scope="row">Lateral bank</th><td></td><td></td></tr>
      <tr><th scope="row">Hip · N·m</th><td></td><td></td></tr>
      <tr><th scope="row">Knee · N·m</th><td></td><td></td></tr>
      <tr><th scope="row">Ankle · N·m</th><td></td><td></td></tr>
      <tr><th scope="row">Knee · rad/s</th><td></td><td></td></tr>
      <tr><th scope="row">Ankle · rad/s</th><td></td><td></td></tr>
      <tr class="reaction"><th scope="row">Ankle force · N</th><td></td><td></td></tr>
      <tr><th scope="row">Compression · N</th><td></td><td></td></tr>
      <tr><th scope="row">Shear · N</th><td></td><td></td></tr>
      <tr class="reaction"><th scope="row" title="Positive: point toes down. Negative: lift toes.">Point / lift · %</th><td></td><td></td></tr>
      <tr><th scope="row" title="Positive: turn sole inward. Negative: turn sole outward.">Invert / evert · %</th><td></td><td></td></tr>
      <tr><th scope="row" title="Positive: turn toes inward relative to shin. Negative: turn toes outward.">Toe in / out · %</th><td></td><td></td></tr>
    </tbody>
  </table>
  <div>
  <table id="momentum" aria-label="Angular momentum about the skater COM">
    <thead><tr><th>Angular momentum <span>about COM · kg·m²/s</span></th><th>X</th><th>Y</th><th>Z</th></tr></thead>
    <tbody>
      <tr><th scope="row">Legs</th><td></td><td></td><td></td></tr>
      <tr><th scope="row" class="upper">Upper body</th><td></td><td></td><td></td></tr>
      <tr><th scope="row" class="total">From motion</th><td></td><td></td><td></td></tr>
      <tr><th scope="row">From forces</th><td></td><td></td><td></td></tr>
    </tbody>
  </table>
  <table id="ankle-peaks" aria-label="Peak ankle loads">
    <thead><tr><th>Ankle peaks<span>Seek to peak</span></th><th>Force · N</th><th>Torque · N·m</th></tr></thead>
    <tbody></tbody>
  </table>
  </div>`;
  const [flex,bend,bank,hip,...loads]=panel.querySelectorAll(':scope > table tbody tr');
  const [force,compression,shear,point,invert,twist]=loads.slice(channels.length);
  const [legs,upper,total,external]=panel.querySelectorAll('#momentum tbody tr');
  const state={};
  function value(cell,text) {
    if (cell.textContent!==String(text)) cell.textContent=text;
  }
  function degrees(radians) {
    return `${(Math.round(radians*1800/Math.PI)/10).toFixed(1)}°`;
  }
  function momentum(row,x,y,z) {
    value(row.cells[1],x.toFixed(2));
    value(row.cells[2],y.toFixed(2));
    value(row.cells[3],z.toFixed(2));
  }
  return (body,f,model,time)=>{
    for (let i=0;i<2;i++) {
      const leg=body.legs[i];
      value(flex.cells[i+1],degrees(leg.flex));
      value(bend.cells[i+1],degrees(leg.bend));
      value(bank.cells[i+1],degrees(leg.bank));
      model.joints.read(time,i,state);
      value(hip.cells[i+1],state.hipTorque.toFixed(1));
      value(force.cells[i+1],Math.round(state.ankleForce));
      value(compression.cells[i+1],Math.round(state.ankleCompression));
      value(shear.cells[i+1],Math.round(state.ankleShear));
      value(point.cells[i+1],Math.round(100*state.plantarEffort));
      value(invert.cells[i+1],Math.round(100*state.inversionEffort));
      value(twist.cells[i+1],Math.round(100*state.twistEffort));
      for (let j=0;j<channels.length;j++) {
        const key=channels[j],cell=loads[j].cells[i+1];
        value(cell,state[key].toFixed(1));
        cell.classList.toggle('over',state[key]>model.settings[key]);
      }
    }
    const {legL,upperL}=body;
    momentum(legs,legL.x,legL.y,legL.z);
    momentum(upper,upperL.x,upperL.y,upperL.z);
    momentum(total,legL.x+upperL.x,legL.y+upperL.y,legL.z+upperL.z);
    momentum(external,f.riderLx,f.riderLy,f.riderLz);
  };
}

function axisIndicator(svg) {
  const group=svg.querySelector('.world-axes');
  const axes=Array.from(group.querySelectorAll('g'),(g,i)=>({
    path:g.querySelector('path'),label:g.querySelector('text'),column:4*i
  }));
  const orientation=new Quaternion();
  let w,h;
  return (camera,width,height)=>{
    if (w===width && h===height && orientation.equals(camera.quaternion)) return;
    w=width;
    h=height;
    orientation.copy(camera.quaternion);
    group.setAttribute('transform',`translate(${width-56},${height-56})`);
    const view=camera.matrixWorldInverse.elements;
    for (const {path,label,column:i} of axes) {
      const x=view[i], y=-view[i+1], depth=view[i+2];
      const length=Math.hypot(x,y);
      if (length<.24) {
        path.removeAttribute('transform');
        path.setAttribute('d','M-6 0a6 6 0 1 0 12 0a6 6 0 1 0 -12 0'+
          (depth>0 ? 'M0 -1v2' : 'M-2 -2l4 4m0 -4l-4 4'));
        label.setAttribute('transform','translate(-11,11)');
      } else {
        const r=26*length, k=(r+8)/length;
        path.setAttribute('transform',`rotate(${Math.atan2(y,x)*180/Math.PI})`);
        path.setAttribute('d',`M0 0H${r}m-4 -3l4 3-4 3`);
        label.setAttribute('transform',`translate(${x*k},${y*k})`);
      }
    }
  };
}

// The scene follows the deck center in X/Z, but the path and both angular
// momenta are in world axes. Project them with the same camera as the deck.
export function riderOverlay(svg) {
  const screen=new Vector3(), direction=new Vector3(), board=new Vector3();
  const path=svg.querySelector('polyline'), plumb=svg.querySelector('.plumb');
  const riderDot=svg.querySelector('.rider-dot'), boardDot=svg.querySelector('.board-dot');
  const ground=svg.querySelector('.ground-dot');
  function arrow(selector,fullScale=0) {
    const el=svg.querySelector(selector);
    return (camera,x,y,vx,vy,vz,scale)=>{
      const magnitude=Math.hypot(vx,vy,vz);
      // Gate momentum in 3D, before foreshortening by the camera.
      if (fullScale ? magnitude<.05*fullScale : scale*magnitude<2) {
        el.style.display='none';
        return;
      }
      el.style.display='';
      direction.set(vx,vy,vz).transformDirection(camera.matrixWorldInverse);
      const projection=Math.hypot(direction.x,direction.y);
      const strength=fullScale ? Math.min(1,magnitude/fullScale) : 0;
      // Reserve room for the arrowhead just outside the COM marker.
      const size=fullScale ? 10+70*strength*projection : scale*magnitude*projection;
      if (fullScale ? projection<.25 : size<7) {
        const radius=fullScale ? 7+8*strength : 16;
        el.setAttribute('transform',`translate(${x},${y})`);
        el.setAttribute('fill',fullScale ? 'white' : 'none');
        el.setAttribute('d',`M-${radius} 0a${radius} ${radius} 0 1 0 ${2*radius} 0a${radius} ${radius} 0 1 0 ${-2*radius} 0`+
          (direction.z>0 ? 'M0 -1v2' : 'M-4 -4l8 8m0 -8l-8 8'));
      } else {
        el.setAttribute('fill','none');
        el.setAttribute('transform',`translate(${x},${y}) rotate(${Math.atan2(-direction.y,direction.x)*180/Math.PI})`);
        el.setAttribute('d',`M0 0H${size}m-6 -4l6 4-6 4`);
      }
    };
  }
  const horizontal=arrow('.horizontal'), vertical=arrow('.vertical');
  // Fixed kg·m²/s ranges keep the same movement comparable across tricks.
  const riderL=arrow('.rider-l',20), boardL=arrow('.board-l',2.5);
  let pathModel;
  const trail=[];
  const position=document.querySelector('#com-position'), velocity=document.querySelector('#com-velocity');
  const warning=document.querySelector('#support');
  const pose=skeleton(svg), readout=jointReadout(), axes=axisIndicator(svg);
  return (camera,width,height,m,f,ms,body)=>{
    function tracked(x,y,z) {
      screen.set(x,y,z).project(camera);
      screen.x=(1+screen.x)*width/2;
      screen.y=(1-screen.y)*height/2;
    }
    function project(x,y,z) {
      tracked(x-f.x,y,z-f.z);
    }
    // Joint centers already follow the deck in X/Z, unlike the world trail.
    function point(p,marker) {
      tracked(p.x,p.y,p.z);
      const xy=`${screen.x.toFixed(1)},${screen.y.toFixed(1)}`;
      if (marker) marker.setAttribute('transform',`translate(${xy})`);
      return xy;
    }
    pose(body,point);
    readout(body,f,m,ms);
    // The deck center is 18 mm above the board COM along its local normal.
    board.set(-.036*(f.qx*f.qy-f.qw*f.qz),-.018*(1-2*(f.qx*f.qx+f.qz*f.qz)),-.036*(f.qy*f.qz+f.qw*f.qx));
    const offset=Math.hypot(f.riderX-f.x-board.x,f.riderZ-f.z-board.z);
    warning.hidden=ms<m.land || (!m.landing && m.balanceLost===undefined);
    if (!warning.hidden) {
      const margin=supportMargin(f);
      warning.classList.toggle('inside',margin>=0);
      warning.textContent=margin<0 ? 'Outside wheel support' : `${Math.round(1000*margin)} mm inside wheel support`;
    }
    position.textContent=`${f.riderY.toFixed(2)} m high · ${Math.round(offset*1000)} mm offset`;
    velocity.textContent=`${Math.hypot(f.riderVx,f.riderVz).toFixed(2)} m/s horizontal · ${f.riderVy.toFixed(2)} vertical`;
    if (svg.classList.contains('hide-com')) return;
    axes(camera,width,height);
    if (pathModel!==m) {
      pathModel=m;
      const sample={};
      trail.length=0;
      for (let t=0;t<m.finish+16;t+=16) {
        m.at(Math.min(t,m.finish),sample);
        trail.push(new Vector3(sample.riderX,sample.riderY,sample.riderZ));
      }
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
    const footX=screen.x, footY=screen.y;
    project(f.x+board.x,0,f.z+board.z);
    plumb.setAttribute('d',`M${rx} ${ry}L${footX} ${footY}L${screen.x} ${screen.y}`);
    project(f.x+board.x,f.y+board.y,f.z+board.z);
    const bx=screen.x, by=screen.y;
    boardDot.setAttribute('transform',`translate(${bx},${by})`);
    const scale=width<540 ? 12 : 20;
    horizontal(camera,rx,ry,f.riderVx,0,f.riderVz,scale);
    vertical(camera,rx,ry,0,f.riderVy,0,scale);
    riderL(camera,rx,ry,f.riderLx,f.riderLy,f.riderLz);
    boardL(camera,bx,by,f.lx,f.ly,f.lz);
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
      svg+=`<path d="M37 ${y}H322" stroke="${n?'var(--line)':'#aaa'}"/><text x="30" y="${y+4}" text-anchor="end">${limit*n}</text>`;
    }
    svg+=`<g class="traces" transform="translate(0 58) scale(1 ${-50/limit})">`;
    for (let j=0;j<3;j++) svg+=`<path d="${lines[3*i+j]}" vector-effect="non-scaling-stroke"/>`;
    svg+='</g><path class="moment-cursor" d="M0 5V111" stroke="var(--ink)" stroke-dasharray="3 2"/>';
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
