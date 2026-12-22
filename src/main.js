import '@fontsource-variable/inter';
import './style.css';
import { createIcons, UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box } from 'lucide';
import { loadModel, preset, tricks, stances, surfaces } from './model.js';
import { createView } from './view.js';

const $ = selector => document.querySelector(selector);
const icons = {UserRound, Info, Footprints, Maximize, Orbit, Play, Pause, RotateCcw,
  ChevronDown, SlidersHorizontal, Activity, ListOrdered, X, Box};
const colors = ['#6b4af3','#f57632'];
const descriptions = ['Jump clear while the board keeps rolling', 'Pop and level the board in the air',
  '360° flip toward the heel side', '360° flip toward the toe side',
  '180° frontside rotation', '180° backside rotation'];

function pictogram(i) {
  const deck = '<path d="M3 18q3 3 7 3h21q4 0 7-3"/><circle cx="11" cy="25" r="1.6"/><circle cx="30" cy="25" r="1.6"/>';
  const up = '<path d="M20 15V3m-5 5 5-5 5 5"/>';
  const roll = '<path d="M14 16C11 3 27-1 27 14c0 6-2 11-8 11m5-4-5 4 5 3"/>';
  const yaw = '<path d="M8 12C0 3 38 1 36 11c-.5 3-6 5-12 5m4-4-4 4 5 3"/>';
  const body = [up+deck, '<g transform="rotate(-23 20 18)">'+deck+'</g><path d="M8 14V4m-4 4 4-4 4 4"/>',
    '<g transform="rotate(-14 20 18) translate(0 -3)">'+deck+'</g>'+roll,
    '<g transform="rotate(14 20 18) translate(0 -3)">'+deck+'</g>'+roll, deck+yaw, deck+yaw][i];
  return `<svg class="pic" viewBox="0 0 41 32" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><g ${i===3 || i===5 ? 'transform="translate(41) scale(-1 1)"' : ''}>${body}</g></svg>`;
}

function buttons(selector, labels, onClick, prefix = () => '') {
  const group = $(selector);
  group.innerHTML = labels.map((label,i) => `<button>${prefix(i)}${label}</button>`).join('');
  const select = value => Array.from(group.children).forEach((button,i) => button.setAttribute('aria-pressed', i === value));
  Array.from(group.children).forEach((button,i) => {
    button.onclick = () => { select(i); onClick(i); };
  });
  return select;
}

function drawForces(model) {
  $('#estimates').innerHTML = model.feet.map((foot,i) => {
    const offset = foot.z === 0 ? 'centered' : `${Math.abs(foot.z)*1000} mm ${foot.z*model.settings.hand < 0 ? 'heel' : 'toe'} side`;
    return `<div class="estimate" style="--color:${colors[i]}"><div class="foot-label"><b>${i?'R':'L'}</b>${i?'Right':'Left'} foot</div>
      <strong>${Math.round(foot.peak)} <span>N</span></strong>
      <span>${Math.round(Math.abs(foot.x)*100)} cm toward ${foot.x>0?'nose':'tail'} · ${offset}</span><span>at ${foot.time} ms</span></div>`;
  }).join('');
  const limit = Math.ceil(Math.max(...model.feet.flatMap(f => [f.peak,f.snap]), ...model.pulses.map(p=>-p.force[1]))/200)*200;
  const maxTime = Math.ceil(Math.max(model.snap+40,model.strike+24)/50)*50;
  const x = t => 37 + 285*t/maxTime;
  const y = n => 111 - n*100/limit;
  const sample = {};
  let svg = '';
  for (let i = 0; i <= 2; i++) {
    const n = limit*i/2;
    svg += `<path d="M37 ${y(n)}H322" stroke="#e2e4ee" stroke-dasharray="${i?'3 3':'none'}"/><text x="29" y="${y(n)+4}" text-anchor="end">${n}</text>`;
  }
  for (let t = 0; t <= maxTime; t += 100) svg += `<text x="${x(t)}" y="130" text-anchor="middle">${t}</text>`;
  model.feet.forEach((foot,i) => {
    let path = '';
    for (let t = 0; t <= maxTime; t += 2) path += `${t?'L':'M'}${x(t).toFixed(1)} ${y(model.at(t,sample)[foot.side]).toFixed(1)}`;
    svg += `<defs><linearGradient id="fill${i}" x2="0" y2="1"><stop stop-color="${colors[i]}" stop-opacity=".19"/><stop offset="1" stop-color="${colors[i]}" stop-opacity=".01"/></linearGradient></defs>
      <path d="${path}H37Z" fill="url(#fill${i})"/><path d="${path}" fill="none" stroke="${colors[i]}" stroke-width="2.3" stroke-linejoin="round"/>
      <circle cx="${x(foot.time)}" cy="${y(foot.peak)}" r="3.7" fill="${colors[i]}" stroke="white" stroke-width="1.5"/>`;
  });
  $('#chart').innerHTML = `<svg role="img" aria-label="Modeled downward force through takeoff" viewBox="0 0 337 136">${svg}<path id="cursor" d="M0 5V111" stroke="#55546a" stroke-dasharray="3 2"/></svg>`;
  const cursor = $('#cursor');
  return t => {
    cursor.style.display = t > maxTime ? 'none' : '';
    cursor.setAttribute('transform', `translate(${x(t)},0)`);
  };
}

function breakdown(m, seek) {
  const pop = m.feet.find(f=>f.pop);
  const guide = m.feet.find(f=>!f.pop);
  const phases = [[0,'Load',`Peak pressure at ${m.feet[0].time} ms. ${Math.round(m.settings.share*100)}% left, ${Math.round((1-m.settings.share)*100)}% right.`]];
  if (pop) {
    phases.push([m.snap,'Pop',`${pop.side} foot · ${Math.round(pop.snap)} N peak over 40 ms on the ${m.end>0?'nose':'tail'}.`]);
    if (m.strike >= 0) {
      const pulse = m.pulses.at(-1);
      const lateral = pulse.force[2]*m.settings.hand;
      const impulse = (-pulse.force[1]*.024*2/Math.PI).toFixed(2);
      phases.push([Math.round(m.strike),'Strike',`${guide.side} foot · ${impulse} N·s down${Math.abs(lateral)>1?`, ${Math.round(Math.abs(lateral))} N peak ${lateral>0?'toe':'heel'} side`:''}.`]);
    } else phases.push([m.snap+40,'Release','No wood strike. No guide impulse applied.']);
  } else {
    phases.push([m.release, 'Lift off', 'Release both feet together. The wheels stay on the ground.']);
    phases.push([Math.round((m.release+m.land)/2), 'Clear', 'The unloaded deck keeps rolling under the jump.']);
  }
  const label = !pop ? 'Rolling' : !m.airborne ? 'No launch' : m.inFlight ? 'Still airborne' : m.wheels ? 'Wheel contact' : 'Deck contact';
  phases.push([m.land, label, !pop ? 'Estimated return time for the jump.' : m.airborne ? `${m.land-m.release} ms clear of the ground.` : 'The deck did not clear the ground.']);
  const angle = r => `${Math.round(r*180/Math.PI)}°`;
  const metrics = [['First contact',label],['Roll',angle(m.roll)],['Pitch',angle(m.pitch)],['Yaw',angle(m.yaw)],['Peak deck center',`${Math.round(m.height*100)} cm`],['Peak air force',`${m.airPeak.toFixed(2)} N`]];
  $('#response').innerHTML = metrics.map(([name,value])=>`<div>${name}<strong>${value}</strong></div>`).join('');
  $('#sequence').innerHTML = phases.map(([t,label,detail]) => `<button><span>${label}</span><time>${t} ms</time><p>${detail}</p></button>`).join('');
  Array.from($('#sequence').children).forEach((b,i) => { b.onclick = () => seek(phases[i][0]); });
  $('#marks').innerHTML = phases.slice(1,-1).map(([t]) => `<b style="left:${100*t/m.land}%"></b>`).join('');
  const last = m.at(m.land);
  $('#run-info').textContent = `${tricks[m.trick]} · ${stances[m.stance]} · ${surfaces[m.surface]}. ${m.direction === 1 ? 'Nose' : 'Tail'} first, ${Math.abs(last.x).toFixed(2)} m along track, ${Math.hypot(last.vx,last.vz).toFixed(2)} m/s horizontal speed at ${m.land} ms. Preparatory impulse above baseline: ${m.jumpImpulse.toFixed(1)} N·s.`;
  return ms => {
    const active = phases.findLastIndex(([t]) => ms >= t);
    Array.from($('#sequence').children).forEach((b,i) => b.classList.toggle('active', i===active));
  };
}

async function init() {
  const views = ['3D','Side','Top'];
  const selectCamera = buttons('#camera', views, i => view.setView(views[i]), i => i ? '' : '<i data-lucide="box"></i>');
  let trick = 2, stance = 0, surface = 0;
  let settings = preset(trick,stance);
  buttons('#tricks',tricks,i => { trick = i; changePreset(); },pictogram)(trick);
  buttons('#stance',stances,i => { stance = i; changePreset(); })(stance);
  buttons('#surface',surfaces,i => { surface = i; setup(); },() => '<span></span>')(surface);
  buttons('#panes',['Forces','Foot setup','Inputs & air'],i=>{
    ['#loads','#placement','#drives'].forEach((id,j)=>$(id).hidden=i!==j);
    $('#revert').hidden=i===0;
    if(i===1) {
      skip(0);
      if($('#feet').getAttribute('aria-pressed')==='false') $('#feet').click();
      view.setView('Top');
    }
  })(0);
  createIcons({icons});
  $('#notes').onclick = () => $('dialog').showModal();
  const [simulate, view] = await Promise.all([
    fetch('/physics.wasm').then(res => res.arrayBuffer()).then(loadModel),
    createView($('canvas'), name => selectCamera(views.indexOf(name))),
  ]);
  let model, curve, phase, frame = 0, ms = 0, previous;
  const slider = $('#time');
  function seek(value) {
    ms = Math.min(value, model.land);
    slider.value = Math.round(ms);
    slider.style.setProperty('--progress', `${100*ms/model.land}%`);
    $('#elapsed').textContent = (ms/1000).toFixed(2);
    curve(ms); phase(ms); view.seek(ms);
  }
  function tick(now) {
    seek(ms + Math.max(0,now-previous)*Number($('#speed').value));
    previous = now;
    if (ms >= model.land) playing(false);
    else frame = requestAnimationFrame(tick);
  }
  function playing(value) {
    cancelAnimationFrame(frame);
    previous = performance.now();
    frame = value ? requestAnimationFrame(tick) : 0;
    $('#play').setAttribute('aria-label', value ? 'Pause' : 'Play');
    $('#play').innerHTML = `<i data-lucide="${value?'pause':'play'}"></i>`;
    createIcons({icons:{Play,Pause},root:$('#play')});
  }
  function skip(t) { playing(false); seek(t); }
  function changePreset(reset=false) {
    const defaults = preset(trick,stance,$('#goofy').checked);
    settings = reset ? defaults : {...defaults,shoe:settings.shoe,air:settings.air,wind:settings.wind,crosswind:settings.crosswind};
    controls();
    setup();
  }
  function controls() {
    $('#lock').checked=settings.fixedSurface!==undefined;
    $('#air').checked=settings.air;
    for (const id of ['#positions','#forces','#wind']) $(id).replaceChildren();
    function slider(group,name,object,key,unit,scale,min,max,step=1) {
      const label = document.createElement('label');
      label.className='setting';
      label.innerHTML=`<span>${name}</span><input type="range" aria-label="${name}" min="${min}" max="${max}" step="${step}" value="${object[key]*scale}"><output></output>`;
      const input = label.querySelector('input');
      const show = () => {
        label.querySelector('output').value=`${input.value}${unit}`;
        input.style.setProperty('--progress',`${(input.value-min)*100/(max-min)}%`);
      };
      input.oninput=()=>{object[key]=Number(input.value)/scale;show();setup();};
      show();
      $(group).append(label);
    }
    slider('#positions','Shoe length',settings,'shoe',' cm',100,22,33,.5);
    for (const foot of settings.feet) {
      const name = foot.side==='left' ? 'Left' : 'Right';
      const sign = Math.sign(foot.x);
      slider('#positions',`${name} · ${sign>0?'nose':'tail'}`,foot,'x',' mm',sign*1000,foot.pop?220:50,foot.pop?(sign>0?380:355):220,5);
      slider('#positions',`${name} · across`,foot,'z',' mm',settings.hand*1000,foot.pop?-60:-85,foot.pop?60:85,5);
      slider('#positions',`${name} · angle`,foot,'angle','°',1,-20,65);
    }
    slider('#forces','Left preload',settings,'share','%',100,30,70);
    if (trick) {
      slider('#forces','Pop force',settings,'popScale','%',100,0,140);
      slider('#forces','Guide force',settings,'guideScale','%',100,0,150);
      if(trick>1) slider('#forces',trick<4?'Flick reach':'Scoop force',settings,'spinScale','%',100,0,140);
    }
    slider('#wind','Tailwind',settings,'wind',' m/s',1,-15,15,.5);
    slider('#wind','Crosswind',settings,'crosswind',' m/s',1,-15,15,.5);
    $('#wind').hidden=!settings.air;
  }
  $('#goofy').onchange=()=>changePreset();
  $('#lock').onchange=e=>{ settings.fixedSurface=e.target.checked ? surface : undefined; setup(); };
  $('#air').onchange=e=>{ settings.air=e.target.checked; $('#wind').hidden=!settings.air; setup(); };
  $('#revert').onclick=()=>changePreset(true);
  function setup() {
    model = simulate(trick, stance, surface, settings);
    $('h1').textContent = tricks[trick];
    $('#description').textContent = descriptions[trick];
    $('#duration').textContent = (model.land/1000).toFixed(2);
    slider.max = model.land;
    view.setup(model);
    curve = drawForces(model);
    phase = breakdown(model,skip);
    skip(0);
  }
  $('#play').onclick = () => {
    if (ms === model.land) seek(0);
    playing(!frame);
  };
  $('#reset').onclick = () => skip(0);
  slider.oninput = () => skip(Number(slider.value));
  $('#feet').onclick = e => {
    const value = e.currentTarget.getAttribute('aria-pressed') !== 'true';
    e.currentTarget.setAttribute('aria-pressed',value);
    view.showFeet(value);
  };
  $('#expand').onclick = () => document.fullscreenElement ? document.exitFullscreen() : $('.player').requestFullscreen();
  controls();
  setup();
  $('#engine').textContent = 'WebGPU · WebAssembly';
  $('#loading').hidden = true;
  $('main').inert = false;
}
$('main').inert = true;
init().catch(error => {
  $('#loading').textContent = error.message;
  $('#engine').textContent = 'Unavailable';
  console.error(error);
});
