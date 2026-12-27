import { Vector3 } from 'three/webgpu';
import { mount } from './geometry.js';
import { toe } from './sole.js';

const goals=[
  {key:'loaded',name:'Loaded lead',min:0,max:90},
  {key:'depth',name:'Toe below COM',min:400,max:850},
  {key:'lead',name:'Knee lead',min:-150,max:150},
  {foot:0,name:'Front catch',min:110,max:240},
  {foot:1,name:'Rear catch',min:110,max:240}
];
const mm=x=>`${Math.round(1000*x)} mm`;

// Catch preferences belong to the reference fit. A fixed coordinate is
// the same open-loop override as the corresponding Foot setup slider.
export function conditionEditor(edit,inspect) {
  const panel=document.querySelector('#conditions'), svg=document.querySelector('#condition-overlay');
  const measured=svg.querySelector('.measured'), aim=svg.querySelector('.aim');
  const dot=svg.querySelector('.result-dot'), handle=svg.querySelector('.handle');
  const event=panel.querySelector('#inspect-goal');
  let settings,model,selected=0,time,drag,result;
  const switches=panel.querySelectorAll('input[type=checkbox]');
  for (const input of switches) input.onchange=()=>{
    settings.conditions[input.name]=input.checked;
    // Start the leg-driven experiment without a destination for the
    // guide shoe. Individual follow-through goals remain editable.
    if (input.name==='legPop' && input.checked) {
      settings.conditions.reach=false;
      panel.querySelector('[name=reach]').checked=false;
      for (const [i,{key}] of goals.entries()) if (key==='depth' || key==='lead') {
        settings.conditions[key].mode='auto';
        update(i);
      }
    }
    edit();
  };
  const rows=goals.map(({name,min,max,key},i)=>{
    const row=document.createElement('div');
    row.className='condition';
    row.innerHTML=`<button>${name}</button><select aria-label="${name} mode"><option value="auto">Auto</option><option value="preferred">Preferred</option><option value="fixed">Fixed</option></select>
      <output></output><input type="range" aria-label="${name} target" min="${min}" max="${max}" step="5"><span></span>`;
    if (key==='loaded') row.querySelector('option[value=fixed]').remove();
    panel.querySelector(key==='loaded' ? '#loaded-goals' : key ? '#follow-goals' : '#catch-goals').append(row);
    const button=row.querySelector('button'), mode=row.querySelector('select'), slider=row.querySelector('input');
    button.onclick=()=>inspectGoal(i);
    mode.onchange=()=>change(i,mode.value,Number(slider.value)/1000);
    slider.oninput=()=>change(i,mode.value,Number(slider.value)/1000);
    return {button,mode,slider,target:row.querySelector('output'),actual:row.querySelector('span')};
  });
  function update(i) {
    const {key,foot}=goals[i], {button,mode,slider,target,actual}=rows[i];
    const fixed=key ? null : settings.landing[foot].x;
    const preferred=key ? null : settings.conditions.catch[foot];
    const value=key ? settings.conditions[key].target : fixed??preferred??mount;
    mode.value=key ? settings.conditions[key].mode : fixed!=null ? 'fixed' : preferred!=null ? 'preferred' : 'auto';
    slider.value=Math.round(1000*value);
    slider.disabled=mode.value==='auto';
    slider.style.setProperty('--progress',`${100*(slider.value-slider.min)/(slider.max-slider.min)}%`);
    target.value=slider.disabled ? '—' : mm(value);
    const valueReached=measurement(i);
    actual.textContent=valueReached==null ? 'Not reached' : mm(valueReached);
    button.setAttribute('aria-pressed',i===selected);
  }
  function side(foot=0) { return model.settings.hand<0 ? 1-foot : foot; }
  function measurement(i) {
    const {key,foot}=goals[i];
    if (key==='loaded') return peakTime()<=model.finish ? model.loadedLead : null;
    if (key) return model.flickTime<=model.finish ? model.flick?.[key] : null;
    return model.landing ? Math.abs(model.landing.feet[side(foot)].x) : null;
  }
  function peakTime() { return model.pulses.find(p=>p.onset!==undefined)?.peak; }
  function setEvent() {
    const {key}=goals[selected];
    time=key==='loaded' ? peakTime() : key ? model.flickTime : model.landing && model.land;
    event.disabled=time==null || time>model.finish;
    const label=key==='loaded' ? 'peak load' : key ? 'follow-through' : 'landing';
    event.textContent=event.disabled ? 'Not reached in this run' : `Inspect ${label} · ${time} ms`;
  }
  function select(i) {
    const previous=selected;
    selected=i;
    update(previous); update(i);
    setEvent();
    inspect(!!goals[i].key,time);
  }
  // Lower controls can scroll the draggable ring out of the viewport.
  // Reveal it on an explicit seek, not while editing a slider.
  function inspectGoal(i) {
    select(i);
    if (!event.disabled) svg.parentElement.scrollIntoView({block:'nearest'});
  }
  event.onclick=()=>inspectGoal(selected);
  function change(i,mode,value) {
    const {key,foot}=goals[i];
    if (key) {
      settings.conditions[key]={mode,target:value};
    } else if (mode==='fixed') {
      settings.landing[foot].x=value;
    } else {
      delete settings.landing[foot].x;
      settings.conditions.catch[foot]=mode==='auto' ? null : value;
    }
    edit();
    if (i!==selected || svg.hasAttribute('hidden')) select(i);
    else { update(i); paint(); }
  }

  // Project the measured station and its editable axis through the live
  // orthographic camera. Only a component is prescribed, not a 3D pose.
  const point=new Vector3(),axis=new Vector3(),origin=new Vector3();
  let x,y,dx,dy;
  function paint() {
    const {slider}=rows[selected];
    const value=slider.disabled ? result : Number(slider.value)/1000;
    const tx=x+dx*value,ty=y+dy*value;
    aim.setAttribute('d',`M${x} ${y}L${tx} ${ty}`);
    handle.setAttribute('cx',tx); handle.setAttribute('cy',ty);
    handle.classList.toggle('auto',slider.disabled);
  }
  function draw(camera,w,h,t,body,soles,board) {
    const hidden=panel.hidden || event.disabled || Math.round(t)!==time;
    svg.toggleAttribute('hidden',hidden);
    if (hidden) return;
    const {key,foot}=goals[selected];
    const i=side(foot);
    const sole=soles[i];
    if (key==='lead' || key==='loaded') {
      point.copy(body.legs[i].knee);
      axis.set(1,0,0);
    } else if (key==='depth') {
      point.set((i?-1:1)*toe.x,0,toe.z).multiplyScalar(model.settings.shoe).applyQuaternion(sole.quaternion).add(sole.position);
      axis.set(0,-1,0);
    } else {
      point.copy(sole.position);
      axis.set(foot ? -1 : 1,0,0).applyQuaternion(board.quaternion);
    }
    result=measurement(selected);
    origin.copy(point).addScaledVector(axis,-result);
    axis.add(origin).project(camera);
    origin.project(camera);
    x=(1+origin.x)*w/2; y=(1-origin.y)*h/2;
    dx=(axis.x-origin.x)*w/2; dy=(origin.y-axis.y)*h/2;
    const ax=x+dx*result,ay=y+dy*result;
    measured.setAttribute('d',`M${x} ${y}L${ax} ${ay}`);
    dot.setAttribute('cx',ax); dot.setAttribute('cy',ay);
    paint();
  }
  handle.onpointerdown=e=>{
    if (dx*dx+dy*dy<100) return;
    handle.setPointerCapture(e.pointerId);
    const {slider}=rows[selected];
    const start=slider.disabled ? result : Number(slider.value)/1000;
    drag={start,x:e.clientX,y:e.clientY};
  };
  handle.onlostpointercapture=()=>{ drag=null; };
  handle.onpointermove=e=>{
    if (!drag) return;
    const {mode,slider}=rows[selected];
    const delta=((e.clientX-drag.x)*dx+(e.clientY-drag.y)*dy)/(dx*dx+dy*dy);
    slider.value=(drag.start+delta)*1000;
    change(selected,slider.disabled ? 'preferred' : mode.value,Number(slider.value)/1000);
  };
  return {
    draw,
    open:()=>select(selected),
    setup(inputs,run) {
      settings=inputs; model=run;
      if (!settings.conditions) return;
      for (const input of switches) input.checked=settings.conditions[input.name];
      const pop=panel.querySelector('#pop-angles'), angles=model.popAngles;
      pop.hidden=!angles || model.finish<model.snap+model.popWidth;
      if (!pop.hidden) pop.textContent=`Rear push · ${angles.hip.toFixed(1)}° from hip to pad · ${angles.shin.toFixed(1)}° from shin · ${angles.vertical.toFixed(1)}° from vertical (load-weighted)`;
      const motors=panel.querySelector('#rear-drive'), drive=model.rearDrive;
      motors.hidden=!drive || model.finish<drive.off;
      if (!motors.hidden) motors.textContent=drive.off===model.snap ? 'No rear contact at transfer.' :
        `Rear toe-off ${drive.off} ms · Peak motor moments (N·m): hip ${Math.round(drive.hip)}, knee ${Math.round(drive.knee)}, ankle ${Math.round(drive.ankle)}.`;
      const report=panel.querySelector('#tail-response'), tail=model.tail;
      report.hidden=!tail?.loaded || tail.off>model.finish;
      if (!report.hidden) {
        const signed=value=>`${value>=0 ? '+' : ''}${Math.round(1000*value)}`;
        report.textContent=`Grip ${tail.onset}–${tail.off} ms · ${tail.loaded} ms loaded · ${mm(tail.firstX)} to ${mm(tail.lastX)} from center.`;
        if (model.strike>=0 && model.strike<tail.off)
          report.textContent+=` Tail rise from strike: ${mm(tail.rise)}. Contributions (mm): ground ${signed(tail.impact)}, incoming motion ${signed(tail.entry)}, normal pressure ${signed(tail.pressure)}, friction ${signed(tail.friction)}, rear foot ${signed(tail.pop)}, other ${signed(tail.drift)}.`;
      }
      const readout=panel.querySelector('#recruitment');
      readout.hidden=!model.recruitment;
      if (model.recruitment) {
        const values=model.recruitment.map(p=>p && p.time<=model.finish ?
          `${Math.round(100*p.extension)}% / ${Math.round(100*p.flexion)}%` : '—');
        readout.textContent=`Planned knee extension / flexion · peak ${values[0]} · toe-off ${values[1]} · follow-through ${values[2]}`;
      }
      goals.forEach((_,i)=>update(i));
      setEvent();
      panel.querySelector('#goal-results').textContent=(model.conditionMiss || model.joints.first) && !model.requested ? 'Requested' : 'Recorded';
    },
    get time() { return time; }
  };
}
